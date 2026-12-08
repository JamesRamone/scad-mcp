//! Pure-Rust 1024x768 4-view orthographic software rasterizer (FRONT / RIGHT / TOP / ISO)
//! with per-part categorical colors, backface magenta alert tint, screen-space silhouette
//! and crease edge post-pass, 5x7 bitmap font, axis triads, scale bar, and PNG encoding.

use std::borrow::Cow;
use std::collections::HashMap;

use crate::dfm::transform_mesh;
use crate::stl::{add, cross, dot, norm, normalize, scale, sub, BBox, Mesh, Triangle, Vec3};

pub const QUAD_WIDTH: usize = 1024;
pub const QUAD_HEIGHT: usize = 768;
const PANE_W: usize = 512;
const PANE_H: usize = 384;

const BG_COLOR: [u8; 3] = [243, 245, 248];
const DIVIDER_COLOR: [u8; 3] = [206, 212, 222];
const LABEL_COLOR: [u8; 3] = [38, 46, 58];
const BACKFACE_TINT: [f32; 3] = [235.0, 32.0, 140.0];
const CREASE_COS_THRESHOLD: f32 = 0.866_025_4; // cos(30°)

/// Muted categorical palette for distinct `part()` colors.
const PART_PALETTE: [[u8; 3]; 8] = [
    [94, 145, 198],  // steel blue
    [110, 174, 132], // sage green
    [214, 134, 96],  // warm terracotta
    [154, 130, 194], // slate violet
    [210, 176, 86],  // muted ochre
    [88, 170, 176],  // soft teal
    [198, 118, 142], // dusty rose
    [146, 162, 102], // olive
];

pub fn part_color(idx: usize) -> [u8; 3] {
    PART_PALETTE[idx % PART_PALETTE.len()]
}

pub fn format_scale_mm(mm: f64) -> String {
    if !mm.is_finite() || mm <= 0.0 {
        return "0MM".to_string();
    }
    if mm >= 1.0 {
        format!("{mm:.0}MM")
    } else if mm >= 0.01 {
        format!("{mm:.2}MM")
    } else if mm >= 0.001 {
        format!("{mm:.3}MM")
    } else if mm >= 0.0001 {
        format!("{mm:.4}MM")
    } else {
        format!("{mm:.1e}MM").to_ascii_uppercase()
    }
}

pub fn nice_scale_mm(target: f64) -> f64 {
    if !target.is_finite() || target <= 0.0 {
        return 1.0;
    }
    let exp = target.log10().floor();
    let base = 10.0f64.powf(exp);
    let frac = target / base;
    let nice = if frac < 1.5 {
        1.0
    } else if frac < 3.5 {
        2.0
    } else if frac < 7.5 {
        5.0
    } else {
        10.0
    };
    nice * base
}

pub fn encode_rgb_png(width: u32, height: u32, rgb: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::with_capacity(((width * height) as usize / 4).max(16384));
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        encoder.set_compression(png::Compression::Fast);
        encoder.set_filter(png::FilterType::Sub);
        let mut writer = encoder
            .write_header()
            .map_err(|e| format!("PNG header error: {e}"))?;
        writer
            .write_image_data(rgb)
            .map_err(|e| format!("PNG encode error: {e}"))?;
    }
    Ok(out)
}

#[derive(Clone, Copy)]
struct Pixel {
    depth: f32,
    normal: [f32; 3],
    part_id: u16,
    is_backface: bool,
}

impl Default for Pixel {
    fn default() -> Self {
        Self {
            depth: f32::INFINITY,
            normal: [0.0, 0.0, 0.0],
            part_id: u16::MAX,
            is_backface: false,
        }
    }
}

struct Camera {
    label: &'static str,
    right: Vec3,
    up: Vec3,
    /// Unit vector pointing from scene center TOWARD the camera.
    view_dir: Vec3,
    ox: usize,
    oy: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ViewMode {
    #[default]
    Quad,
    Bottom,
    Exploded,
    Xray,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutPlane {
    pub axis: usize,
    pub offset: f64,
}

#[derive(Debug, Clone, Default)]
pub struct RenderOptions {
    pub view: ViewMode,
    pub cut: Option<CutPlane>,
    pub part_colors: HashMap<String, [u8; 3]>,
    pub badge: Option<String>,
}

fn bboxes_overlap(a: &BBox, b: &BBox) -> bool {
    a.is_valid()
        && b.is_valid()
        && a.min[0] < b.max[0]
        && a.max[0] > b.min[0]
        && a.min[1] < b.max[1]
        && a.max[1] > b.min[1]
        && a.min[2] < b.max[2]
        && a.max[2] > b.min[2]
}

fn explode_parts(parts: &[(String, Mesh)]) -> Vec<(String, Mesh)> {
    let mut asm_bbox = BBox::empty();
    for (_, m) in parts {
        if m.bbox.is_valid() {
            asm_bbox = asm_bbox.union(&m.bbox);
        }
    }
    if !asm_bbox.is_valid() {
        return parts.to_vec();
    }
    let asm_center = asm_bbox.center();
    let diag = norm(asm_bbox.size()).max(10.0);
    let radial: Vec<(String, Mesh)> = parts
        .iter()
        .enumerate()
        .map(|(i, (name, m))| {
            if !m.bbox.is_valid() {
                return (name.clone(), m.clone());
            }
            let dir = sub(m.bbox.center(), asm_center);
            let d = norm(dir);
            let shift = if d > 1e-3 {
                add(scale(dir, 0.55), scale(normalize(dir), 0.14 * diag))
            } else {
                [0.0, 0.0, (i as f64) * 0.18 * diag]
            };
            (
                name.clone(),
                transform_mesh(m, shift, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
            )
        })
        .collect();

    // If any exploded parts still overlap (e.g. concentric/nested PCB inside enclosure),
    // fall back to a clean Z-ordered vertical stack with uniform spacing.
    let mut any_overlap = false;
    'outer: for i in 0..radial.len() {
        for j in (i + 1)..radial.len() {
            if bboxes_overlap(&radial[i].1.bbox, &radial[j].1.bbox) {
                any_overlap = true;
                break 'outer;
            }
        }
    }
    if !any_overlap {
        return radial;
    }

    let mut order: Vec<usize> = (0..parts.len()).collect();
    order.sort_by(|&a, &b| {
        let za = parts[a].1.bbox.min[2];
        let zb = parts[b].1.bbox.min[2];
        za.total_cmp(&zb)
            .then_with(|| parts[a].1.bbox.center()[2].total_cmp(&parts[b].1.bbox.center()[2]))
    });
    let total_h: f64 = parts
        .iter()
        .filter(|(_, m)| m.bbox.is_valid())
        .map(|(_, m)| (m.bbox.max[2] - m.bbox.min[2]).max(1.0))
        .sum();
    let avg_h = total_h / (parts.len().max(1) as f64);
    let gap = (0.35 * avg_h).clamp(4.0, 14.0);

    let mut z_shifts = vec![0.0f64; parts.len()];
    let mut cursor_z = parts[order[0]].1.bbox.min[2];
    for &idx in &order {
        let m = &parts[idx].1;
        if !m.bbox.is_valid() {
            continue;
        }
        z_shifts[idx] = cursor_z - m.bbox.min[2];
        cursor_z += (m.bbox.max[2] - m.bbox.min[2]).max(1.0) + gap;
    }

    parts
        .iter()
        .enumerate()
        .map(|(idx, (name, m))| {
            if !m.bbox.is_valid() {
                return (name.clone(), m.clone());
            }
            (
                name.clone(),
                transform_mesh(
                    m,
                    [0.0, 0.0, z_shifts[idx]],
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                ),
            )
        })
        .collect()
}

fn clip_mesh_plane(mesh: &Mesh, axis: usize, offset: f64) -> Mesh {
    let mut tris = Vec::with_capacity(mesh.triangles.len());
    let mut bbox = BBox::empty();

    for tri in &mesh.triangles {
        if tri.area == 0.0 {
            continue;
        }
        let mut poly: [Vec3; 4] = [[0.0; 3]; 4];
        let mut count = 0usize;
        for i in 0..3 {
            let a = tri.v[i];
            let b = tri.v[(i + 1) % 3];
            let da = a[axis] - offset;
            let db = b[axis] - offset;
            let a_in = da <= 1e-9;
            let b_in = db <= 1e-9;
            if a_in {
                poly[count] = a;
                count += 1;
            }
            if a_in != b_in {
                let t = (da / (da - db)).clamp(0.0, 1.0);
                let p = [
                    a[0] + t * (b[0] - a[0]),
                    a[1] + t * (b[1] - a[1]),
                    a[2] + t * (b[2] - a[2]),
                ];
                poly[count] = p;
                count += 1;
            }
        }
        if count >= 3 {
            let pairs = if count == 3 {
                &[(0, 1, 2)][..]
            } else {
                &[(0, 1, 2), (0, 2, 3)][..]
            };
            for &(i0, i1, i2) in pairs {
                let v0 = poly[i0];
                let v1 = poly[i1];
                let v2 = poly[i2];
                let c = cross(sub(v1, v0), sub(v2, v0));
                let area = 0.5 * norm(c);
                if area > 1e-12 {
                    for v in [v0, v1, v2] {
                        bbox.expand_point(v);
                    }
                    tris.push(Triangle {
                        v: [v0, v1, v2],
                        normal: tri.normal,
                        area,
                        v_idx: [0, 0, 0],
                    });
                }
            }
        }
    }

    Mesh {
        vertices: Vec::new(),
        triangles: tris,
        bbox,
        surface_area: mesh.surface_area,
        signed_volume: mesh.signed_volume,
        topology: mesh.topology.clone(),
        component_points: Vec::new(),
        has_zero_area: false,
    }
}

/// Render a 1024x768 4-view orthographic quad PNG of one or more parts.
#[cfg_attr(not(test), allow(dead_code))]
pub fn render_quad_png(parts: &[(String, Mesh)]) -> Result<Vec<u8>, String> {
    render_quad_png_with_options(parts, &RenderOptions::default())
}

/// Render a 1024x768 4-view orthographic quad PNG with view mode, cutaway, and custom part colors.
pub fn render_quad_png_with_options(
    parts: &[(String, Mesh)],
    opts: &RenderOptions,
) -> Result<Vec<u8>, String> {
    let mut canvas = vec![0u8; QUAD_WIDTH * QUAD_HEIGHT * 3];
    for px in canvas.as_chunks_mut::<3>().0 {
        *px = BG_COLOR;
    }

    let exploded: Cow<'_, [(String, Mesh)]> = if opts.view == ViewMode::Exploded && parts.len() >= 2
    {
        Cow::Owned(explode_parts(parts))
    } else {
        Cow::Borrowed(parts)
    };

    let clipped_storage: Vec<(String, Mesh)>;
    let render_parts: &[(String, Mesh)] = if let Some(cut) = opts.cut {
        clipped_storage = exploded
            .iter()
            .map(|(n, m)| (n.clone(), clip_mesh_plane(m, cut.axis, cut.offset)))
            .collect();
        &clipped_storage
    } else {
        &exploded
    };

    let colors: Vec<[u8; 3]> = render_parts
        .iter()
        .enumerate()
        .map(|(idx, (name, _))| {
            opts.part_colors
                .get(name)
                .copied()
                .unwrap_or_else(|| part_color(idx))
        })
        .collect();

    let mut assembly_bbox = BBox::empty();
    for (_, m) in render_parts {
        if m.bbox.is_valid() {
            assembly_bbox = assembly_bbox.union(&m.bbox);
        }
    }

    let iso_view = normalize([1.0, -1.0, 1.0]);
    let iso_right = normalize(cross(scale(iso_view, -1.0), [0.0, 0.0, 1.0]));
    let iso_up = normalize(cross(iso_view, iso_right));

    let third_cam = if opts.view == ViewMode::Bottom {
        Camera {
            label: "BOTTOM",
            right: [1.0, 0.0, 0.0],
            up: [0.0, -1.0, 0.0],
            view_dir: [0.0, 0.0, -1.0],
            ox: 0,
            oy: PANE_H,
        }
    } else {
        Camera {
            label: "TOP",
            right: [1.0, 0.0, 0.0],
            up: [0.0, 1.0, 0.0],
            view_dir: [0.0, 0.0, 1.0],
            ox: 0,
            oy: PANE_H,
        }
    };

    let cameras = [
        Camera {
            label: "FRONT",
            right: [1.0, 0.0, 0.0],
            up: [0.0, 0.0, 1.0],
            view_dir: [0.0, -1.0, 0.0],
            ox: 0,
            oy: 0,
        },
        Camera {
            label: "RIGHT",
            right: [0.0, 1.0, 0.0],
            up: [0.0, 0.0, 1.0],
            view_dir: [1.0, 0.0, 0.0],
            ox: PANE_W,
            oy: 0,
        },
        third_cam,
        Camera {
            label: "ISO",
            right: iso_right,
            up: iso_up,
            view_dir: iso_view,
            ox: PANE_W,
            oy: PANE_H,
        },
    ];

    let xray = opts.view == ViewMode::Xray;
    let is_cutaway = opts.cut.is_some();
    let badge_ref = opts.badge.as_deref();
    let pane_bytes = PANE_W * PANE_H * 3;
    let pane_bufs: Vec<Vec<u8>> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(cameras.len());
        for (cam_idx, cam) in cameras.iter().enumerate() {
            let bbox_ref = &assembly_bbox;
            let colors_ref = &colors;
            handles.push(scope.spawn(move || {
                let mut pane_rgb = vec![0u8; pane_bytes];
                for px in pane_rgb.as_chunks_mut::<3>().0 {
                    *px = BG_COLOR;
                }
                let mut gbuf = vec![Pixel::default(); PANE_W * PANE_H];
                let mut gbuf2 = if xray {
                    vec![Pixel::default(); PANE_W * PANE_H]
                } else {
                    Vec::new()
                };
                render_pane(
                    &mut pane_rgb,
                    &mut gbuf,
                    if xray { Some(&mut gbuf2) } else { None },
                    render_parts,
                    colors_ref,
                    bbox_ref,
                    cam,
                    cam_idx == 0,
                    cam_idx == 3,
                    is_cutaway,
                    if cam_idx == 3 { badge_ref } else { None },
                );
                pane_rgb
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("render pane worker panicked"))
            .collect()
    });

    for (cam, pane_rgb) in cameras.iter().zip(pane_bufs.iter()) {
        let row_bytes = PANE_W * 3;
        for y in 0..PANE_H {
            let src_off = y * row_bytes;
            let dst_off = ((cam.oy + y) * QUAD_WIDTH + cam.ox) * 3;
            canvas[dst_off..dst_off + row_bytes]
                .copy_from_slice(&pane_rgb[src_off..src_off + row_bytes]);
        }
    }

    // Crisp 1px viewport divider lines
    draw_line(
        &mut canvas,
        QUAD_WIDTH,
        QUAD_HEIGHT,
        PANE_W as i32,
        0,
        PANE_W as i32,
        QUAD_HEIGHT as i32 - 1,
        DIVIDER_COLOR,
    );
    draw_line(
        &mut canvas,
        QUAD_WIDTH,
        QUAD_HEIGHT,
        0,
        PANE_H as i32,
        QUAD_WIDTH as i32 - 1,
        PANE_H as i32,
        DIVIDER_COLOR,
    );

    encode_rgb_png(QUAD_WIDTH as u32, QUAD_HEIGHT as u32, &canvas)
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn shade_pixel_layer(
    gbuf: &[Pixel],
    x: usize,
    y: usize,
    colors: &[[u8; 3]],
    key_f: [f32; 3],
    fill_f: [f32; 3],
    view_f: [f32; 3],
    base_depth_tol: f32,
    is_interior: bool,
    is_cutaway: bool,
) -> [f32; 3] {
    let idx = y * PANE_W + x;
    let p = gbuf[idx];
    let n = if p.is_backface {
        [-p.normal[0], -p.normal[1], -p.normal[2]]
    } else {
        p.normal
    };
    let ndl_key = (n[0] * key_f[0] + n[1] * key_f[1] + n[2] * key_f[2]).max(0.0);
    let ndl_fill = (n[0] * fill_f[0] + n[1] * fill_f[1] + n[2] * fill_f[2]).max(0.0);
    let light = (0.30 + 0.58 * ndl_key + 0.18 * ndl_fill).min(1.08);

    let mut rgb = if p.is_backface {
        if is_cutaway {
            // In cutaway mode, interior backfaces are expected: shade with a darkened,
            // subtly hatched version of the part's own color so multi-part cutaways stay clear.
            let base = colors
                .get(p.part_id as usize)
                .copied()
                .unwrap_or_else(|| part_color(p.part_id as usize));
            let hatch = if (x + y) % 6 < 2 { 0.78 } else { 0.94 };
            let factor = (0.48 + 0.24 * light) * hatch;
            [
                base[0] as f32 * factor,
                base[1] as f32 * factor,
                base[2] as f32 * factor,
            ]
        } else {
            let factor = 0.45 + 0.55 * light;
            [
                BACKFACE_TINT[0] * factor,
                BACKFACE_TINT[1] * factor,
                BACKFACE_TINT[2] * factor,
            ]
        }
    } else {
        let base = colors
            .get(p.part_id as usize)
            .copied()
            .unwrap_or_else(|| part_color(p.part_id as usize));
        [
            base[0] as f32 * light,
            base[1] as f32 * light,
            base[2] as f32 * light,
        ]
    };

    let n_dot_view = (p.normal[0] * view_f[0] + p.normal[1] * view_f[1] + p.normal[2] * view_f[2])
        .abs()
        .max(0.15);
    let depth_jump_thresh = base_depth_tol / n_dot_view;
    let mut is_silhouette = false;
    let mut is_crease = false;

    if is_interior {
        let n_indices = [idx - 1, idx + 1, idx - PANE_W, idx + PANE_W];
        for nidx in n_indices {
            let q = gbuf[nidx];
            if q.part_id == u16::MAX || q.part_id != p.part_id {
                is_silhouette = true;
                break;
            }
            if (q.depth - p.depth).abs() > depth_jump_thresh {
                is_silhouette = true;
                break;
            }
            let ndot =
                p.normal[0] * q.normal[0] + p.normal[1] * q.normal[1] + p.normal[2] * q.normal[2];
            if ndot < CREASE_COS_THRESHOLD {
                is_crease = true;
            }
        }
    } else {
        let neighbors = [
            (x.wrapping_sub(1), y, x > 0),
            (x + 1, y, x + 1 < PANE_W),
            (x, y.wrapping_sub(1), y > 0),
            (x, y + 1, y + 1 < PANE_H),
        ];
        for (nx, ny, valid) in neighbors {
            if !valid {
                is_silhouette = true;
                break;
            }
            let q = gbuf[ny * PANE_W + nx];
            if q.part_id == u16::MAX || q.part_id != p.part_id {
                is_silhouette = true;
                break;
            }
            if (q.depth - p.depth).abs() > depth_jump_thresh {
                is_silhouette = true;
                break;
            }
            let ndot =
                p.normal[0] * q.normal[0] + p.normal[1] * q.normal[1] + p.normal[2] * q.normal[2];
            if ndot < CREASE_COS_THRESHOLD {
                is_crease = true;
            }
        }
    }

    if is_silhouette {
        rgb[0] *= 0.28;
        rgb[1] *= 0.28;
        rgb[2] *= 0.32;
    } else if is_crease {
        rgb[0] *= 0.56;
        rgb[1] *= 0.56;
        rgb[2] *= 0.60;
    }
    rgb
}

#[allow(clippy::too_many_arguments)]
fn render_pane(
    pane_rgb: &mut [u8],
    gbuf: &mut [Pixel],
    mut gbuf2: Option<&mut [Pixel]>,
    parts: &[(String, Mesh)],
    colors: &[[u8; 3]],
    bbox: &BBox,
    cam: &Camera,
    show_scale_bar: bool,
    show_bbox_readout: bool,
    is_cutaway: bool,
    badge: Option<&str>,
) {
    let xray = gbuf2.is_some();
    if bbox.is_valid() {
        let center = bbox.center();
        let corners = [
            [bbox.min[0], bbox.min[1], bbox.min[2]],
            [bbox.max[0], bbox.min[1], bbox.min[2]],
            [bbox.min[0], bbox.max[1], bbox.min[2]],
            [bbox.max[0], bbox.max[1], bbox.min[2]],
            [bbox.min[0], bbox.min[1], bbox.max[2]],
            [bbox.max[0], bbox.min[1], bbox.max[2]],
            [bbox.min[0], bbox.max[1], bbox.max[2]],
            [bbox.max[0], bbox.max[1], bbox.max[2]],
        ];

        let mut u_min = f64::INFINITY;
        let mut u_max = f64::NEG_INFINITY;
        let mut v_min = f64::INFINITY;
        let mut v_max = f64::NEG_INFINITY;

        for c in corners {
            let rel = sub(c, center);
            let u = dot(rel, cam.right);
            let v = dot(rel, cam.up);
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
        }

        let span_u = (u_max - u_min).max(1e-3);
        let span_v = (v_max - v_min).max(1e-3);
        // 10% margin on each side -> fit inside 80% of pane
        let px_per_mm = ((PANE_W as f64 * 0.80) / span_u).min((PANE_H as f64 * 0.80) / span_v);
        let cx = PANE_W as f64 * 0.5;
        let cy = PANE_H as f64 * 0.5;
        let u_mid = 0.5 * (u_min + u_max);
        let v_mid = 0.5 * (v_min + v_max);

        for (pidx, (_, mesh)) in parts.iter().enumerate() {
            let part_id = pidx.min(u16::MAX as usize - 1) as u16;
            if !mesh.vertices.is_empty() {
                let proj: Vec<[f64; 3]> = mesh
                    .vertices
                    .iter()
                    .map(|v| {
                        let rel = [
                            v[0] as f64 - center[0],
                            v[1] as f64 - center[1],
                            v[2] as f64 - center[2],
                        ];
                        let u = dot(rel, cam.right);
                        let vc = dot(rel, cam.up);
                        let d = -dot(rel, cam.view_dir);
                        [
                            cx + (u - u_mid) * px_per_mm,
                            cy - (vc - v_mid) * px_per_mm,
                            d,
                        ]
                    })
                    .collect();
                for tri in &mesh.triangles {
                    if tri.area == 0.0 {
                        continue;
                    }
                    let p0 = proj[tri.v_idx[0] as usize];
                    let p1 = proj[tri.v_idx[1] as usize];
                    let p2 = proj[tri.v_idx[2] as usize];
                    let sx = [p0[0], p1[0], p2[0]];
                    let sy = [p0[1], p1[1], p2[1]];
                    let sz = [p0[2], p1[2], p2[2]];
                    let is_backface = dot(tri.normal, cam.view_dir) < -1e-5;
                    if xray && is_backface {
                        continue;
                    }
                    let n = [
                        tri.normal[0] as f32,
                        tri.normal[1] as f32,
                        tri.normal[2] as f32,
                    ];
                    rasterize_triangle(
                        gbuf,
                        gbuf2.as_deref_mut(),
                        sx,
                        sy,
                        sz,
                        n,
                        part_id,
                        is_backface,
                    );
                }
            } else {
                for tri in &mesh.triangles {
                    if tri.area == 0.0 {
                        continue;
                    }
                    let mut sx = [0.0f64; 3];
                    let mut sy = [0.0f64; 3];
                    let mut sz = [0.0f64; 3];
                    for i in 0..3 {
                        let rel = sub(tri.v[i], center);
                        let u = dot(rel, cam.right);
                        let v = dot(rel, cam.up);
                        let d = -dot(rel, cam.view_dir);
                        sx[i] = cx + (u - u_mid) * px_per_mm;
                        sy[i] = cy - (v - v_mid) * px_per_mm;
                        sz[i] = d;
                    }
                    let is_backface = dot(tri.normal, cam.view_dir) < -1e-5;
                    if xray && is_backface {
                        continue;
                    }
                    let n = [
                        tri.normal[0] as f32,
                        tri.normal[1] as f32,
                        tri.normal[2] as f32,
                    ];
                    rasterize_triangle(
                        gbuf,
                        gbuf2.as_deref_mut(),
                        sx,
                        sy,
                        sz,
                        n,
                        part_id,
                        is_backface,
                    );
                }
            }
        }

        // Camera-space lighting directions transformed to world space for consistent shading
        let key_dir = normalize(add(
            add(scale(cam.right, 0.55), scale(cam.up, 0.70)),
            scale(cam.view_dir, 0.85),
        ));
        let fill_dir = normalize(add(
            add(scale(cam.right, -0.65), scale(cam.up, -0.25)),
            scale(cam.view_dir, 0.50),
        ));
        let key_f = [key_dir[0] as f32, key_dir[1] as f32, key_dir[2] as f32];
        let fill_f = [fill_dir[0] as f32, fill_dir[1] as f32, fill_dir[2] as f32];
        let view_f = [
            cam.view_dir[0] as f32,
            cam.view_dir[1] as f32,
            cam.view_dir[2] as f32,
        ];
        let base_depth_tol = 1.5 / px_per_mm as f32;
        let bg_f = [BG_COLOR[0] as f32, BG_COLOR[1] as f32, BG_COLOR[2] as f32];

        // Shading + screen-space silhouette/crease post-pass
        for y in 0..PANE_H {
            let y_interior = y > 0 && y + 1 < PANE_H;
            for x in 0..PANE_W {
                let p = gbuf[y * PANE_W + x];
                if p.part_id == u16::MAX {
                    continue;
                }
                let is_interior = y_interior && x > 0 && x + 1 < PANE_W;

                let rgb0 = shade_pixel_layer(
                    gbuf,
                    x,
                    y,
                    colors,
                    key_f,
                    fill_f,
                    view_f,
                    base_depth_tol,
                    is_interior,
                    is_cutaway,
                );

                let rgb = if let Some(ref g2) = gbuf2 {
                    let p1 = g2[y * PANE_W + x];
                    if p1.part_id != u16::MAX {
                        let rgb1 = shade_pixel_layer(
                            g2,
                            x,
                            y,
                            colors,
                            key_f,
                            fill_f,
                            view_f,
                            base_depth_tol,
                            is_interior,
                            is_cutaway,
                        );
                        let (w0, w1) = if p1.part_id != p.part_id {
                            (0.32, 0.68)
                        } else {
                            (0.45, 0.55)
                        };
                        [
                            rgb0[0] * w0 + rgb1[0] * w1,
                            rgb0[1] * w0 + rgb1[1] * w1,
                            rgb0[2] * w0 + rgb1[2] * w1,
                        ]
                    } else {
                        [
                            rgb0[0] * 0.50 + bg_f[0] * 0.50,
                            rgb0[1] * 0.50 + bg_f[1] * 0.50,
                            rgb0[2] * 0.50 + bg_f[2] * 0.50,
                        ]
                    }
                } else {
                    rgb0
                };

                let out_idx = (y * PANE_W + x) * 3;
                pane_rgb[out_idx] = rgb[0].clamp(0.0, 255.0) as u8;
                pane_rgb[out_idx + 1] = rgb[1].clamp(0.0, 255.0) as u8;
                pane_rgb[out_idx + 2] = rgb[2].clamp(0.0, 255.0) as u8;
            }
        }

        // Scale bar in bottom-right of FRONT pane
        if show_scale_bar {
            let bar_mm = nice_scale_mm(95.0 / px_per_mm);
            let bar_px = (bar_mm * px_per_mm).round().clamp(16.0, 140.0) as i32;
            let bx1 = PANE_W as i32 - 14;
            let bx0 = bx1 - bar_px;
            let by = PANE_H as i32 - 18;
            draw_rect_filled(pane_rgb, PANE_W, PANE_H, bx0, by, bar_px, 3, LABEL_COLOR);
            draw_rect_filled(pane_rgb, PANE_W, PANE_H, bx0, by - 3, 2, 9, LABEL_COLOR);
            draw_rect_filled(pane_rgb, PANE_W, PANE_H, bx1 - 1, by - 3, 2, 9, LABEL_COLOR);
            let lbl = format_scale_mm(bar_mm);
            draw_text(pane_rgb, PANE_W, PANE_H, bx0, by - 14, &lbl, LABEL_COLOR, 1);
        }

        // BBox dimensions readout in bottom-right of ISO pane
        if show_bbox_readout {
            let sz = bbox.size();
            let readout = format!("{:.1}X{:.1}X{:.1}MM", sz[0], sz[1], sz[2]);
            let tx = PANE_W as i32 - (readout.len() as i32 * 6) - 12;
            let ty = PANE_H as i32 - 18;
            draw_text(pane_rgb, PANE_W, PANE_H, tx, ty, &readout, LABEL_COLOR, 1);

            // Optional view/cut/move mode badge in top-right of ISO pane
            let mut legend_y = 12i32;
            if let Some(b) = badge {
                let upper = b.to_ascii_uppercase();
                let bw = upper.len() as i32 * 6;
                let bx = PANE_W as i32 - bw - 12;
                draw_rect_filled(
                    pane_rgb,
                    PANE_W,
                    PANE_H,
                    bx - 4,
                    legend_y - 3,
                    bw + 8,
                    13,
                    [226, 232, 240],
                );
                draw_text(
                    pane_rgb,
                    PANE_W,
                    PANE_H,
                    bx,
                    legend_y,
                    &upper,
                    LABEL_COLOR,
                    1,
                );
                legend_y += 18;
            }

            // Compact per-part color legend for multi-part assemblies (top-right of ISO)
            if parts.len() > 1 {
                let shown = parts.len().min(6);
                let mut max_lbl_chars = 0usize;
                for (name, _) in parts.iter().take(shown) {
                    max_lbl_chars = max_lbl_chars.max(name.len().min(14));
                }
                let lx = (PANE_W as i32 - (max_lbl_chars as i32 * 6) - 24).max(PANE_W as i32 / 2);
                for (idx, (name, _)) in parts.iter().take(shown).enumerate() {
                    let col = colors.get(idx).copied().unwrap_or_else(|| part_color(idx));
                    let lbl: String = name
                        .chars()
                        .take(14)
                        .collect::<String>()
                        .to_ascii_uppercase();
                    draw_rect_filled(pane_rgb, PANE_W, PANE_H, lx, legend_y, 8, 8, col);
                    draw_text(
                        pane_rgb,
                        PANE_W,
                        PANE_H,
                        lx + 11,
                        legend_y + 1,
                        &lbl,
                        LABEL_COLOR,
                        1,
                    );
                    legend_y += 12;
                }
            }
        }
    }

    // Viewport label (top-left)
    draw_text(pane_rgb, PANE_W, PANE_H, 12, 10, cam.label, LABEL_COLOR, 2);

    // Axis triad (bottom-left of each viewport)
    draw_axis_triad(pane_rgb, cam);
}

fn draw_axis_triad(pane_rgb: &mut [u8], cam: &Camera) {
    let origin_x = 34;
    let origin_y = PANE_H as i32 - 30;
    let len = 20.0;
    let axes: [([f64; 3], [u8; 3], &str); 3] = [
        ([1.0, 0.0, 0.0], [204, 52, 52], "X"),
        ([0.0, 1.0, 0.0], [46, 154, 72], "Y"),
        ([0.0, 0.0, 1.0], [52, 108, 204], "Z"),
    ];
    for (axis, col, lbl) in axes {
        let u = dot(axis, cam.right);
        let v = dot(axis, cam.up);
        let dx = (u * len).round() as i32;
        let dy = -(v * len).round() as i32;
        if dx == 0 && dy == 0 {
            continue;
        }
        let ex = origin_x + dx;
        let ey = origin_y + dy;
        draw_line(pane_rgb, PANE_W, PANE_H, origin_x, origin_y, ex, ey, col);
        draw_line(
            pane_rgb,
            PANE_W,
            PANE_H,
            origin_x + 1,
            origin_y,
            ex + 1,
            ey,
            col,
        );
        let lx = ex + (dx.signum() * 3) - 2;
        let ly = ey + (dy.signum() * 4) - 3;
        draw_text(pane_rgb, PANE_W, PANE_H, lx, ly, lbl, col, 1);
    }
}

#[inline]
fn edge_fn(ax: f64, ay: f64, bx: f64, by: f64, px: f64, py: f64) -> f64 {
    (px - ax) * (by - ay) - (py - ay) * (bx - ax)
}

#[inline]
fn write_gbuf_fragment(gbuf: &mut [Pixel], gbuf2: Option<&mut [Pixel]>, idx: usize, frag: Pixel) {
    let cell0 = &mut gbuf[idx];
    if let Some(g2) = gbuf2 {
        if frag.depth < cell0.depth - 1e-5 {
            let prev = *cell0;
            *cell0 = frag;
            if prev.part_id != u16::MAX && prev.depth - frag.depth > 1e-4 {
                // Prefer keeping an inner surface from a DIFFERENT part in gbuf2
                let prev_diff = prev.part_id != frag.part_id;
                let g2_diff = g2[idx].part_id != u16::MAX && g2[idx].part_id != frag.part_id;
                if (prev_diff && !g2_diff)
                    || (prev_diff == g2_diff && prev.depth < g2[idx].depth - 1e-5)
                {
                    g2[idx] = prev;
                }
            }
        } else if frag.depth > cell0.depth + 1e-4 {
            let frag_diff = frag.part_id != cell0.part_id;
            let g2_diff = g2[idx].part_id != u16::MAX && g2[idx].part_id != cell0.part_id;
            if (frag_diff && !g2_diff)
                || (frag_diff == g2_diff && frag.depth < g2[idx].depth - 1e-5)
            {
                g2[idx] = frag;
            }
        }
    } else if frag.depth < cell0.depth {
        *cell0 = frag;
    }
}

#[allow(clippy::too_many_arguments)]
fn rasterize_edge_gbuf(
    gbuf: &mut [Pixel],
    mut gbuf2: Option<&mut [Pixel]>,
    p0: [f64; 3],
    p1: [f64; 3],
    normal: [f32; 3],
    part_id: u16,
    is_backface: bool,
) {
    let steps = (p1[0] - p0[0])
        .abs()
        .max((p1[1] - p0[1]).abs())
        .ceil()
        .clamp(1.0, (PANE_W + PANE_H) as f64) as usize;
    for s in 0..=steps {
        let t = s as f64 / steps as f64;
        let px = (p0[0] + t * (p1[0] - p0[0])).round() as isize;
        let py = (p0[1] + t * (p1[1] - p0[1])).round() as isize;
        if px < 0 || py < 0 || px >= PANE_W as isize || py >= PANE_H as isize {
            continue;
        }
        let depth = (p0[2] + t * (p1[2] - p0[2])) as f32;
        let idx = py as usize * PANE_W + px as usize;
        write_gbuf_fragment(
            gbuf,
            gbuf2.as_deref_mut(),
            idx,
            Pixel {
                depth,
                normal,
                part_id,
                is_backface,
            },
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn rasterize_triangle(
    gbuf: &mut [Pixel],
    mut gbuf2: Option<&mut [Pixel]>,
    sx: [f64; 3],
    sy: [f64; 3],
    sz: [f64; 3],
    normal: [f32; 3],
    part_id: u16,
    is_backface: bool,
) {
    let tri_min_x = sx[0].min(sx[1]).min(sx[2]);
    let tri_max_x = sx[0].max(sx[1]).max(sx[2]);
    let tri_min_y = sy[0].min(sy[1]).min(sy[2]);
    let tri_max_y = sy[0].max(sy[1]).max(sy[2]);
    let width_px = tri_max_x - tri_min_x;
    let height_px = tri_max_y - tri_min_y;
    let area = edge_fn(sx[0], sy[0], sx[1], sy[1], sx[2], sy[2]);

    // Sub-pixel / thin triangles (< 1 px² area or < 1 px span) can miss pixel centers;
    // rasterize their 3 screen-space edges with depth testing so thin plates/walls render.
    if 0.5 * area.abs() < 1.0 || width_px < 1.0 || height_px < 1.0 {
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            rasterize_edge_gbuf(
                gbuf,
                gbuf2.as_deref_mut(),
                [sx[i], sy[i], sz[i]],
                [sx[j], sy[j], sz[j]],
                normal,
                part_id,
                is_backface,
            );
        }
    }
    if area.abs() < 1e-6 {
        return;
    }

    let min_x = tri_min_x.floor().max(0.0) as usize;
    let max_x = tri_max_x.ceil().min((PANE_W - 1) as f64) as usize;
    let min_y = tri_min_y.floor().max(0.0) as usize;
    let max_y = tri_max_y.ceil().min((PANE_H - 1) as f64) as usize;
    if min_x > max_x || min_y > max_y {
        return;
    }

    let inv_area = 1.0 / area;
    let sign = if area > 0.0 { 1.0 } else { -1.0 };

    // Incremental Pineda half-space edge & depth stepping
    let a0 = sy[2] - sy[1];
    let b0 = -(sx[2] - sx[1]);
    let a1 = sy[0] - sy[2];
    let b1 = -(sx[0] - sx[2]);
    let a2 = sy[1] - sy[0];
    let b2 = -(sx[1] - sx[0]);

    let dz_dx = (a0 * sz[0] + a1 * sz[1] + a2 * sz[2]) * inv_area;
    let dz_dy = (b0 * sz[0] + b1 * sz[1] + b2 * sz[2]) * inv_area;

    let start_px = min_x as f64 + 0.5;
    let start_py = min_y as f64 + 0.5;
    let mut w0_row = edge_fn(sx[1], sy[1], sx[2], sy[2], start_px, start_py);
    let mut w1_row = edge_fn(sx[2], sy[2], sx[0], sy[0], start_px, start_py);
    let mut w2_row = edge_fn(sx[0], sy[0], sx[1], sy[1], start_px, start_py);
    let mut z_row = (w0_row * sz[0] + w1_row * sz[1] + w2_row * sz[2]) * inv_area;

    if let Some(g2) = gbuf2 {
        for y in min_y..=max_y {
            let row = y * PANE_W;
            let mut w0 = w0_row;
            let mut w1 = w1_row;
            let mut w2 = w2_row;
            let mut z = z_row;
            for x in min_x..=max_x {
                if w0 * sign >= -1e-6 && w1 * sign >= -1e-6 && w2 * sign >= -1e-6 {
                    write_gbuf_fragment(
                        gbuf,
                        Some(g2),
                        row + x,
                        Pixel {
                            depth: z as f32,
                            normal,
                            part_id,
                            is_backface,
                        },
                    );
                }
                w0 += a0;
                w1 += a1;
                w2 += a2;
                z += dz_dx;
            }
            w0_row += b0;
            w1_row += b1;
            w2_row += b2;
            z_row += dz_dy;
        }
    } else {
        for y in min_y..=max_y {
            let row = y * PANE_W;
            let mut w0 = w0_row;
            let mut w1 = w1_row;
            let mut w2 = w2_row;
            let mut z = z_row;
            for x in min_x..=max_x {
                if w0 * sign >= -1e-6 && w1 * sign >= -1e-6 && w2 * sign >= -1e-6 {
                    let depth = z as f32;
                    let cell = &mut gbuf[row + x];
                    if depth < cell.depth {
                        *cell = Pixel {
                            depth,
                            normal,
                            part_id,
                            is_backface,
                        };
                    }
                }
                w0 += a0;
                w1 += a1;
                w2 += a2;
                z += dz_dx;
            }
            w0_row += b0;
            w1_row += b1;
            w2_row += b2;
            z_row += dz_dy;
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn draw_rect_filled(
    buf: &mut [u8],
    w: usize,
    h: usize,
    x: i32,
    y: i32,
    rw: i32,
    rh: i32,
    color: [u8; 3],
) {
    let x0 = x.max(0) as usize;
    let y0 = y.max(0) as usize;
    let x1 = (x + rw).min(w as i32).max(0) as usize;
    let y1 = (y + rh).min(h as i32).max(0) as usize;
    for py in y0..y1 {
        for px in x0..x1 {
            let idx = (py * w + px) * 3;
            buf[idx..idx + 3].copy_from_slice(&color);
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn draw_line(
    buf: &mut [u8],
    w: usize,
    h: usize,
    mut x0: i32,
    mut y0: i32,
    x1: i32,
    y1: i32,
    color: [u8; 3],
) {
    let dx = (x1 - x0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let dy = -(y1 - y0).abs();
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx + dy;

    loop {
        if x0 >= 0 && y0 >= 0 && (x0 as usize) < w && (y0 as usize) < h {
            let idx = (y0 as usize * w + x0 as usize) * 3;
            buf[idx..idx + 3].copy_from_slice(&color);
        }
        if x0 == x1 && y0 == y1 {
            break;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x0 += sx;
        }
        if e2 <= dx {
            err += dx;
            y0 += sy;
        }
    }
}

/// Built-in 5x7 bitmap pixel font renderer.
#[allow(clippy::too_many_arguments)]
pub fn draw_text(
    buf: &mut [u8],
    w: usize,
    h: usize,
    x: i32,
    y: i32,
    text: &str,
    color: [u8; 3],
    scale: i32,
) {
    let s = scale.max(1);
    let mut cx = x;
    for ch in text.chars() {
        let glyph = glyph_5x7(ch.to_ascii_uppercase());
        for (row_idx, &bits) in glyph.iter().enumerate() {
            for col_idx in 0..5 {
                if (bits >> (4 - col_idx)) & 1 != 0 {
                    draw_rect_filled(
                        buf,
                        w,
                        h,
                        cx + col_idx * s,
                        y + row_idx as i32 * s,
                        s,
                        s,
                        color,
                    );
                }
            }
        }
        cx += 6 * s;
    }
}

fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x06, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        '<' => [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        _ => [0x00; 7],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stl::{build_mesh_from_f32_triangles, make_box_triangles};

    #[test]
    fn renders_valid_1024x768_quad_png() {
        let base =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [40.0, 30.0, 12.0]));
        let lid = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 12.2],
            [40.0, 30.0, 16.0],
        ));
        let bytes = render_quad_png(&[("base".into(), base), ("lid".into(), lid)])
            .expect("render quad PNG");
        assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");

        // Decode PNG header to confirm exact 1024x768 dimensions
        let decoder = png::Decoder::new(&bytes[..]);
        let reader = decoder.read_info().expect("decode PNG info");
        assert_eq!(reader.info().width, 1024);
        assert_eq!(reader.info().height, 768);
    }

    #[test]
    fn scale_bar_formats_micro_dimensions_without_zero() {
        assert_eq!(format_scale_mm(5.0), "5MM");
        assert_eq!(format_scale_mm(0.05), "0.05MM");
        assert_eq!(format_scale_mm(0.002), "0.002MM");
        assert_eq!(format_scale_mm(0.0002), "0.0002MM");
        assert_ne!(format_scale_mm(0.00002), "0.00MM");
    }

    fn decode_rgb_bytes(png_bytes: &[u8]) -> (usize, usize, Vec<u8>) {
        let decoder = png::Decoder::new(png_bytes);
        let mut reader = decoder.read_info().expect("decode PNG");
        let mut buf = vec![0u8; reader.output_buffer_size()];
        let info = reader.next_frame(&mut buf).expect("PNG frame");
        (
            info.width as usize,
            info.height as usize,
            buf[..info.buffer_size()].to_vec(),
        )
    }

    #[test]
    fn renders_thin_plate_notched_large_cube_and_asymmetric_panes() {
        // 1. Thin 0.3 mm plate is visible in both FRONT and RIGHT views (M6)
        let thin = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 0.0],
            [200.0, 200.0, 0.3],
        ));
        let thin_png = render_quad_png(&[("plate".into(), thin)]).unwrap();
        let (w, _, rgb) = decode_rgb_bytes(&thin_png);
        let count_non_bg = |x0: usize, y0: usize, x1: usize, y1: usize| -> usize {
            let mut cnt = 0;
            for y in y0..y1 {
                for x in x0..x1 {
                    let off = (y * w + x) * 3;
                    if [rgb[off], rgb[off + 1], rgb[off + 2]] != BG_COLOR {
                        cnt += 1;
                    }
                }
            }
            cnt
        };
        assert!(
            count_non_bg(120, 120, 392, 264) > 20,
            "thin plate missing in FRONT"
        );
        assert!(
            count_non_bg(512 + 120, 120, 512 + 392, 264) > 20,
            "thin plate missing in RIGHT"
        );

        // 2. 5 mm deep notch on 200x200x200 cube renders crisp dark rim in FRONT view (M7)
        // Construct front cube with a recessed 100x100x5mm front pocket in pure triangles:
        // Use a simple two-part or multi-box approximation: outer back slab + 4 front frame bars
        let mut notched_tris = make_box_triangles([0.0, 5.0, 0.0], [200.0, 200.0, 200.0]);
        notched_tris.extend(make_box_triangles([0.0, 0.0, 0.0], [50.0, 5.0, 200.0]));
        notched_tris.extend(make_box_triangles([150.0, 0.0, 0.0], [200.0, 5.0, 200.0]));
        notched_tris.extend(make_box_triangles([50.0, 0.0, 0.0], [150.0, 5.0, 50.0]));
        notched_tris.extend(make_box_triangles([50.0, 0.0, 150.0], [150.0, 5.0, 200.0]));
        let notched = build_mesh_from_f32_triangles(&notched_tris);
        let notch_png = render_quad_png(&[("notched".into(), notched)]).unwrap();
        let (nw, _, nrgb) = decode_rgb_bytes(&notch_png);
        let center_off = (192 * nw + 256) * 3;
        let center_lum =
            nrgb[center_off] as i32 + nrgb[center_off + 1] as i32 + nrgb[center_off + 2] as i32;
        let mut dark_rim = 0usize;
        for y in 105..280 {
            for x in 165..347 {
                let off = (y * nw + x) * 3;
                let lum = nrgb[off] as i32 + nrgb[off + 1] as i32 + nrgb[off + 2] as i32;
                if lum < center_lum - 80 {
                    dark_rim += 1;
                }
            }
        }
        assert!(
            dark_rim > 40,
            "expected >40 dark notch rim pixels, got {dark_rim}"
        );

        // 3. Asymmetric box [0..100]x[0..40]x[0..20] has distinct projected aspect in FRONT/RIGHT/TOP
        let asym = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 0.0],
            [100.0, 40.0, 20.0],
        ));
        let asym_png = render_quad_png(&[("asym".into(), asym)]).unwrap();
        let (aw, _, argb) = decode_rgb_bytes(&asym_png);
        let pane_bbox = |ox: usize, oy: usize| -> (usize, usize) {
            let (mut x0, mut y0, mut x1, mut y1) = (PANE_W, PANE_H, 0usize, 0usize);
            for y in 30..(PANE_H - 38) {
                for x in 10..(PANE_W - 10) {
                    // Skip bottom-left axis triad region
                    if x < 68 && y > PANE_H - 68 {
                        continue;
                    }
                    let off = ((oy + y) * aw + (ox + x)) * 3;
                    if [argb[off], argb[off + 1], argb[off + 2]] != BG_COLOR {
                        x0 = x0.min(x);
                        y0 = y0.min(y);
                        x1 = x1.max(x);
                        y1 = y1.max(y);
                    }
                }
            }
            (x1 - x0 + 1, y1 - y0 + 1)
        };
        let (fw, fh) = pane_bbox(0, 0);
        let (rw, rh) = pane_bbox(PANE_W, 0);
        let (tw, th) = pane_bbox(0, PANE_H);
        let f_aspect = fw as f64 / fh as f64;
        let r_aspect = rw as f64 / rh as f64;
        let t_aspect = tw as f64 / th as f64;
        assert!(
            (f_aspect - 5.0).abs() < 0.3,
            "FRONT 100x20 aspect={f_aspect:.2} ({fw}x{fh})"
        );
        assert!(
            (r_aspect - 2.0).abs() < 0.2,
            "RIGHT 40x20 aspect={r_aspect:.2} ({rw}x{rh})"
        );
        assert!(
            (t_aspect - 2.5).abs() < 0.2,
            "TOP 100x40 aspect={t_aspect:.2} ({tw}x{th})"
        );
    }

    #[test]
    fn renders_bottom_exploded_xray_cut_and_custom_colors() {
        let outer =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]));
        let inner =
            build_mesh_from_f32_triangles(&make_box_triangles([6.0, 6.0, 6.0], [14.0, 14.0, 14.0]));
        let parts = vec![
            ("outer".to_string(), outer.clone()),
            ("inner".to_string(), inner.clone()),
        ];

        // 1. Custom color #ff0000 on single part produces red-dominant pixels
        let mut colors = HashMap::new();
        colors.insert("outer".to_string(), [255, 0, 0]);
        let red_png = render_quad_png_with_options(
            &[("outer".to_string(), outer.clone())],
            &RenderOptions {
                view: ViewMode::Quad,
                cut: None,
                part_colors: colors.clone(),
                badge: None,
            },
        )
        .unwrap();
        let (rw, rh, rrgb) = decode_rgb_bytes(&red_png);
        assert_eq!((rw, rh), (QUAD_WIDTH, QUAD_HEIGHT));
        let red_px = rrgb
            .as_chunks::<3>()
            .0
            .iter()
            .filter(|px| px[0] > px[1].saturating_add(60) && px[0] > px[2].saturating_add(60))
            .count();
        assert!(red_px > 5000, "expected >5000 red pixels, got {red_px}");

        // 2. Bottom view differs from Quad in bottom-left pane (BOTTOM vs TOP)
        // Put inner only on bottom half to make TOP vs BOTTOM asymmetric
        let top_part = build_mesh_from_f32_triangles(&make_box_triangles(
            [6.0, 6.0, 15.0],
            [14.0, 14.0, 21.0],
        ));
        let asym_parts = vec![
            ("outer".to_string(), outer.clone()),
            ("cap".to_string(), top_part),
        ];
        let quad_png = render_quad_png(&asym_parts).unwrap();
        let bot_png = render_quad_png_with_options(
            &asym_parts,
            &RenderOptions {
                view: ViewMode::Bottom,
                ..Default::default()
            },
        )
        .unwrap();
        let (_, _, qrgb) = decode_rgb_bytes(&quad_png);
        let (_, _, brgb) = decode_rgb_bytes(&bot_png);
        let mut bl_diffs = 0usize;
        for y in PANE_H..QUAD_HEIGHT {
            for x in 0..PANE_W {
                let off = (y * QUAD_WIDTH + x) * 3;
                if qrgb[off..off + 3] != brgb[off..off + 3] {
                    bl_diffs += 1;
                }
            }
        }
        assert!(bl_diffs > 1000, "BOTTOM pane should differ from TOP pane");

        // 3. Exploded view renders valid 1024x768 PNG
        let exp_png = render_quad_png_with_options(
            &parts,
            &RenderOptions {
                view: ViewMode::Exploded,
                ..Default::default()
            },
        )
        .unwrap();
        let (ew, eh, _) = decode_rgb_bytes(&exp_png);
        assert_eq!((ew, eh), (QUAD_WIDTH, QUAD_HEIGHT));

        // 4. X-ray view reveals nested inner box (differs in center of FRONT pane from solid quad)
        let solid_nested = render_quad_png(&parts).unwrap();
        let xray_nested = render_quad_png_with_options(
            &parts,
            &RenderOptions {
                view: ViewMode::Xray,
                ..Default::default()
            },
        )
        .unwrap();
        let (_, _, srgb) = decode_rgb_bytes(&solid_nested);
        let (_, _, xrgb) = decode_rgb_bytes(&xray_nested);
        let mut center_diffs = 0usize;
        for y in 140..240 {
            for x in 200..312 {
                let off = (y * QUAD_WIDTH + x) * 3;
                if srgb[off..off + 3] != xrgb[off..off + 3] {
                    center_diffs += 1;
                }
            }
        }
        assert!(center_diffs > 500, "Xray should reveal nested inner box");

        // 5. Cutaway plane z=5 clips outer box in FRONT pane
        let cut_png = render_quad_png_with_options(
            &[("outer".to_string(), outer)],
            &RenderOptions {
                view: ViewMode::Quad,
                cut: Some(CutPlane {
                    axis: 2,
                    offset: 5.0,
                }),
                part_colors: HashMap::new(),
                badge: Some("CUT Z=5.0".to_string()),
            },
        )
        .unwrap();
        let (cw, ch, crgb) = decode_rgb_bytes(&cut_png);
        assert_eq!((cw, ch), (QUAD_WIDTH, QUAD_HEIGHT));
        // Top half of FRONT pane (above cut) should be background color
        let mut top_non_bg = 0usize;
        for y in 40..120 {
            for x in 150..360 {
                let off = (y * QUAD_WIDTH + x) * 3;
                if [crgb[off], crgb[off + 1], crgb[off + 2]] != BG_COLOR {
                    top_non_bg += 1;
                }
            }
        }
        assert_eq!(top_non_bg, 0, "cutaway at z=5 should clip upper half");
    }

    #[test]
    fn xray_depth_peeling_is_order_independent_for_coplanar_fragments() {
        // C16: Three fragments F1(1.0), F2(1.00005), F3(5.0) must keep F1 in gbuf and F3 in gbuf2
        // across all 6 draw-order permutations.
        let mk = |depth: f32, part_id: u16| Pixel {
            depth,
            normal: [0.0, 0.0, 1.0],
            part_id,
            is_backface: false,
        };
        let frags = [mk(1.0, 0), mk(1.00005, 1), mk(5.0, 2)];
        let perms = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        for p in perms {
            let mut g0 = [Pixel::default()];
            let mut g2 = [Pixel::default()];
            for &i in &p {
                write_gbuf_fragment(&mut g0, Some(&mut g2), 0, frags[i]);
            }
            assert_eq!(g0[0].part_id, 0, "perm {p:?}: front should be F1");
            assert_eq!(g2[0].part_id, 2, "perm {p:?}: back should be F3, not F2");
        }
    }
}
