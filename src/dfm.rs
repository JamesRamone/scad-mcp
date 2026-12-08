//! DFM analysis (bed contact, floating z_min alert, >45° overhangs) and
//! pure-Rust AABB BVH-accelerated pairwise part clearance, flush contact vs.
//! volumetric collision, and raycast point-in-mesh containment.

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering as AtomicOrdering};

use crate::stl::{
    add, cross, dot, norm_sq, normalize, scale, sub, BBox, FastHashMap, Mesh, Triangle, Vec3,
};

const OVERHANG_NZ_THRESHOLD: f64 = -std::f64::consts::FRAC_1_SQRT_2; // -cos(45°)
const BED_Z_TOL: f64 = 0.05;
const BED_NZ_THRESHOLD: f64 = -0.9;
const PIERCE_TOL: f64 = 1e-4;
const CONTACT_TOL: f64 = 1e-3;

#[derive(Debug, Clone)]
pub struct OrientationHint {
    pub label: &'static str,
    pub overhang_area: f64,
    pub overhang_pct: f64,
    pub bed_contact_area: f64,
}

#[derive(Debug, Clone)]
pub struct DfmMetrics {
    pub bed_contact_area: f64,
    pub z_min: f64,
    pub floating_alert: bool,
    pub overhang_area: f64,
    pub overhang_pct: f64,
    pub min_wall: Option<f64>,
    pub max_bridge: f64,
    pub orientation_hint: Option<OrientationHint>,
}

#[inline]
fn is_bed_contact_tri(tri: &Triangle, z_min: f64) -> bool {
    tri.normal[2] < BED_NZ_THRESHOLD && tri.v.iter().all(|v| (v[2] - z_min).abs() < BED_Z_TOL)
}

#[cfg_attr(not(test), allow(dead_code))]
pub fn compute_dfm(mesh: &Mesh) -> DfmMetrics {
    compute_dfm_internal(mesh, None)
}

pub fn compute_part_dfm(mesh: &Mesh, bvh: &Bvh) -> DfmMetrics {
    compute_dfm_internal(mesh, Some(bvh))
}

fn compute_dfm_internal(mesh: &Mesh, bvh: Option<&Bvh>) -> DfmMetrics {
    if !mesh.bbox.is_valid() || mesh.triangles.is_empty() {
        return DfmMetrics {
            bed_contact_area: 0.0,
            z_min: 0.0,
            floating_alert: false,
            overhang_area: 0.0,
            overhang_pct: 0.0,
            min_wall: None,
            max_bridge: 0.0,
            orientation_hint: None,
        };
    }

    let z_min = mesh.bbox.min[2];
    let floating_alert = z_min.abs() > BED_Z_TOL;
    let mut bed_contact_area = 0.0f64;
    let mut overhang_area = 0.0f64;

    for tri in &mesh.triangles {
        if tri.area == 0.0 {
            continue;
        }
        if is_bed_contact_tri(tri, z_min) {
            bed_contact_area += tri.area;
        } else if tri.normal[2] < OVERHANG_NZ_THRESHOLD {
            overhang_area += tri.area;
        }
    }

    let overhang_pct = if mesh.surface_area > 0.0 {
        100.0 * overhang_area / mesh.surface_area
    } else {
        0.0
    };

    let min_wall = bvh.and_then(|b| compute_min_wall(mesh, b));
    let max_bridge = compute_max_bridge(mesh, z_min);
    let orientation_hint = compute_orientation_hint(mesh, overhang_area);

    DfmMetrics {
        bed_contact_area,
        z_min,
        floating_alert,
        overhang_area,
        overhang_pct,
        min_wall,
        max_bridge,
        orientation_hint,
    }
}

fn compute_min_wall(mesh: &Mesh, bvh: &Bvh) -> Option<f64> {
    if bvh.is_empty() || mesh.triangles.is_empty() {
        return None;
    }

    let non_zero_storage: Vec<usize>;
    let total_non_zero = if mesh.has_zero_area {
        non_zero_storage = mesh
            .triangles
            .iter()
            .enumerate()
            .filter(|(_, t)| t.area > 0.0)
            .map(|(i, _)| i)
            .collect();
        if non_zero_storage.is_empty() {
            return None;
        }
        non_zero_storage.len()
    } else {
        non_zero_storage = Vec::new();
        mesh.triangles.len()
    };

    const MAX_SAMPLES: usize = 4000;
    const WALL_EPS: f64 = 1e-4;
    let n_samples = total_non_zero.min(MAX_SAMPLES);

    let sample_tri_idx = |s: usize| -> usize {
        let pos = if total_non_zero <= MAX_SAMPLES {
            s
        } else {
            (s * total_non_zero) / MAX_SAMPLES
        };
        if mesh.has_zero_area {
            non_zero_storage[pos]
        } else {
            pos
        }
    };

    let eval_sample = |s: usize, current_min: f64| -> Option<f64> {
        let tri_idx = sample_tri_idx(s);
        let tri = &mesh.triangles[tri_idx];
        let c = [
            (tri.v[0][0] + tri.v[1][0] + tri.v[2][0]) / 3.0,
            (tri.v[0][1] + tri.v[1][1] + tri.v[2][1]) / 3.0,
            (tri.v[0][2] + tri.v[1][2] + tri.v[2][2]) / 3.0,
        ];
        let origin = sub(c, scale(tri.normal, WALL_EPS));
        let dir = scale(tri.normal, -1.0);
        let max_t = if current_min.is_finite() {
            (current_min - WALL_EPS).max(0.0)
        } else {
            f64::INFINITY
        };
        bvh.ray_min_wall_hit_bounded(mesh, tri_idx, origin, dir, max_t)
            .map(|t| t + WALL_EPS)
    };

    // Quick sequential warmup across strided samples to establish a tight upper bound
    let mut min_wall = f64::INFINITY;
    let warmup_stride = (n_samples / 64).max(1);
    let mut s = 0;
    while s < n_samples {
        if let Some(wall) = eval_sample(s, min_wall) {
            if wall < min_wall {
                min_wall = wall;
            }
        }
        s += warmup_stride;
    }

    if n_samples < 512 {
        for s in 0..n_samples {
            if s % warmup_stride == 0 {
                continue;
            }
            if let Some(wall) = eval_sample(s, min_wall) {
                if wall < min_wall {
                    min_wall = wall;
                }
            }
        }
    } else {
        let best_bits = AtomicU64::new(min_wall.to_bits());
        let cursor = AtomicUsize::new(0);
        let num_workers = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .clamp(1, 8);
        std::thread::scope(|scope| {
            for _ in 0..num_workers {
                scope.spawn(|| loop {
                    let base = cursor.fetch_add(64, AtomicOrdering::Relaxed);
                    if base >= n_samples {
                        break;
                    }
                    let end = (base + 64).min(n_samples);
                    let mut local_best = f64::from_bits(best_bits.load(AtomicOrdering::Relaxed));
                    for s in base..end {
                        if s % warmup_stride == 0 {
                            continue;
                        }
                        if let Some(wall) = eval_sample(s, local_best) {
                            if wall < local_best {
                                local_best = wall;
                                let mut cur = best_bits.load(AtomicOrdering::Relaxed);
                                while local_best < f64::from_bits(cur) {
                                    match best_bits.compare_exchange_weak(
                                        cur,
                                        local_best.to_bits(),
                                        AtomicOrdering::Relaxed,
                                        AtomicOrdering::Relaxed,
                                    ) {
                                        Ok(_) => break,
                                        Err(next) => cur = next,
                                    }
                                }
                                local_best =
                                    f64::from_bits(best_bits.load(AtomicOrdering::Relaxed));
                            }
                        }
                    }
                });
            }
        });
        min_wall = f64::from_bits(best_bits.load(AtomicOrdering::Relaxed));
    }

    if min_wall.is_finite() {
        Some(min_wall)
    } else {
        None
    }
}

fn point_to_segment_dist_sq_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let len_sq = abx * abx + aby * aby;
    if len_sq <= 1e-24 {
        let dx = p[0] - a[0];
        let dy = p[1] - a[1];
        return dx * dx + dy * dy;
    }
    let t = (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq).clamp(0.0, 1.0);
    let dx = p[0] - (a[0] + t * abx);
    let dy = p[1] - (a[1] + t * aby);
    dx * dx + dy * dy
}

fn compute_max_bridge(mesh: &Mesh, z_min: f64) -> f64 {
    // Only nearly-horizontal downward faces (within ~8° of flat) qualify as bridges;
    // steeper curved overhangs are already reported by overhang(>45°).
    let bridge_tris: Vec<usize> = mesh
        .triangles
        .iter()
        .enumerate()
        .filter(|(_, t)| t.area > 0.0 && t.normal[2] < -0.99 && !is_bed_contact_tri(t, z_min))
        .map(|(i, _)| i)
        .collect();
    if bridge_tris.is_empty() {
        return 0.0;
    }

    let n = bridge_tris.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    fn union(parent: &mut [usize], a: usize, b: usize) {
        let ra = find(parent, a);
        let rb = find(parent, b);
        if ra != rb {
            parent[rb] = ra;
        }
    }

    let mut edge_owner: FastHashMap<u64, usize> =
        FastHashMap::with_capacity_and_hasher(n * 3, Default::default());
    for (local_idx, &tri_idx) in bridge_tris.iter().enumerate() {
        let verts = mesh.triangles[tri_idx].v_idx;
        for e in 0..3 {
            let a = verts[e];
            let b = verts[(e + 1) % 3];
            let (lo, hi) = if a < b { (a, b) } else { (b, a) };
            let key = ((lo as u64) << 32) | (hi as u64);
            if let Some(&prev) = edge_owner.get(&key) {
                union(&mut parent, prev, local_idx);
            } else {
                edge_owner.insert(key, local_idx);
            }
        }
    }

    let mut cluster_tris: FastHashMap<usize, Vec<usize>> = FastHashMap::default();
    for (local_idx, &tri_idx) in bridge_tris.iter().enumerate() {
        let root = find(&mut parent, local_idx);
        cluster_tris.entry(root).or_default().push(tri_idx);
    }

    let mut max_bridge = 0.0f64;
    for tris in cluster_tris.values() {
        let mut pts_map: FastHashMap<u32, [f64; 2]> = FastHashMap::default();
        let mut cluster_area = 0.0f64;
        for &tri_idx in tris {
            let tri = &mesh.triangles[tri_idx];
            cluster_area += tri.area * (-tri.normal[2]).clamp(0.0, 1.0);
            for (vi, v) in tri.v_idx.iter().zip(tri.v.iter()) {
                pts_map.entry(*vi).or_insert([v[0], v[1]]);
            }
        }
        if pts_map.len() < 3 {
            continue;
        }
        let m = pts_map.len() as f64;
        let mut mx = 0.0;
        let mut my = 0.0;
        for p in pts_map.values() {
            mx += p[0];
            my += p[1];
        }
        mx /= m;
        my /= m;

        let mut cxx = 0.0;
        let mut cxy = 0.0;
        let mut cyy = 0.0;
        for p in pts_map.values() {
            let dx = p[0] - mx;
            let dy = p[1] - my;
            cxx += dx * dx;
            cxy += dx * dy;
            cyy += dy * dy;
        }
        let theta = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
        let (st, ct) = theta.sin_cos();

        let mut min_u = f64::INFINITY;
        let mut max_u = f64::NEG_INFINITY;
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        for p in pts_map.values() {
            let u = p[0] * ct + p[1] * st;
            let v = -p[0] * st + p[1] * ct;
            if u < min_u {
                min_u = u;
            }
            if u > max_u {
                max_u = u;
            }
            if v < min_v {
                min_v = v;
            }
            if v > max_v {
                max_v = v;
            }
        }
        let span_u = max_u - min_u;
        let span_v = max_v - min_v;
        let pca_span = span_u.min(span_v);
        let bbox_area = span_u * span_v;
        if bbox_area <= 1e-9 {
            continue;
        }

        // Solid/convex patches (rectangles, circles, slots) use PCA minor span directly.
        // Hollow rings, frames, or thin perimeter strips (e.g. bottom fillet skirts) have
        // low fill ratio, where PCA minor span would falsely report the outer ring width;
        // measure actual inscribed width via distance from interior samples to boundary edges.
        let fill_ratio = cluster_area / bbox_area;
        let span = if fill_ratio >= 0.55 {
            pca_span
        } else {
            let mut edge_counts: FastHashMap<u64, (u32, [f64; 2], [f64; 2])> =
                FastHashMap::with_capacity_and_hasher(tris.len() * 3, Default::default());
            let mut samples: Vec<[f64; 2]> = Vec::with_capacity(tris.len() * 2);
            for &tri_idx in tris {
                let tri = &mesh.triangles[tri_idx];
                samples.push([
                    (tri.v[0][0] + tri.v[1][0] + tri.v[2][0]) / 3.0,
                    (tri.v[0][1] + tri.v[1][1] + tri.v[2][1]) / 3.0,
                ]);
                for e in 0..3 {
                    let i0 = e;
                    let i1 = (e + 1) % 3;
                    let a = tri.v_idx[i0];
                    let b = tri.v_idx[i1];
                    let (lo, hi) = if a < b { (a, b) } else { (b, a) };
                    let key = ((lo as u64) << 32) | (hi as u64);
                    edge_counts
                        .entry(key)
                        .and_modify(|entry| entry.0 += 1)
                        .or_insert((
                            1,
                            [tri.v[i0][0], tri.v[i0][1]],
                            [tri.v[i1][0], tri.v[i1][1]],
                        ));
                }
            }
            let mut boundary_edges: Vec<([f64; 2], [f64; 2])> = Vec::new();
            for &(count, p0, p1) in edge_counts.values() {
                if count == 1 {
                    boundary_edges.push((p0, p1));
                } else {
                    samples.push([0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])]);
                }
            }
            if boundary_edges.is_empty() {
                pca_span
            } else {
                const MAX_BRIDGE_SAMPLES: usize = 512;
                let step = (samples.len() / MAX_BRIDGE_SAMPLES).max(1);
                let mut max_inscribed_r_sq = 0.0f64;
                let mut idx = 0;
                while idx < samples.len() {
                    let p = samples[idx];
                    let mut min_d2 = f64::INFINITY;
                    for &(e0, e1) in &boundary_edges {
                        let d2 = point_to_segment_dist_sq_2d(p, e0, e1);
                        if d2 < min_d2 {
                            min_d2 = d2;
                            if min_d2 <= max_inscribed_r_sq {
                                break;
                            }
                        }
                    }
                    if min_d2.is_finite() && min_d2 > max_inscribed_r_sq {
                        max_inscribed_r_sq = min_d2;
                    }
                    idx += step;
                }
                (2.0 * max_inscribed_r_sq.sqrt()).min(pca_span)
            }
        };

        if span > max_bridge {
            max_bridge = span;
        }
    }

    max_bridge
}

fn compute_orientation_hint(mesh: &Mesh, cur_oh_area: f64) -> Option<OrientationHint> {
    if cur_oh_area < 20.0 || mesh.surface_area <= 0.0 {
        return None;
    }

    const LABELS: [&str; 5] = [
        "flipped 180° (+Z down)",
        "rotated 90° (-X down)",
        "rotated 90° (+X down)",
        "rotated 90° (-Y down)",
        "rotated 90° (+Y down)",
    ];

    let nz_bbox = if mesh.has_zero_area {
        let mut b = BBox::empty();
        for tri in &mesh.triangles {
            if tri.area > 0.0 {
                b.expand_point(tri.v[0]);
                b.expand_point(tri.v[1]);
                b.expand_point(tri.v[2]);
            }
        }
        b
    } else {
        mesh.bbox
    };
    if !nz_bbox.is_valid() {
        return None;
    }

    let z_max = nz_bbox.max[2];
    let x_min = nz_bbox.min[0];
    let x_max = nz_bbox.max[0];
    let y_min = nz_bbox.min[1];
    let y_max = nz_bbox.max[1];

    let mut bed_areas = [0.0f64; 5];
    let mut oh_areas = [0.0f64; 5];
    let bed_nz_pos = -BED_NZ_THRESHOLD; // +0.9
    let oh_nz_pos = -OVERHANG_NZ_THRESHOLD; // +cos(45°)

    for tri in &mesh.triangles {
        if tri.area == 0.0 {
            continue;
        }
        let area = tri.area;
        let [nx, ny, nz] = tri.normal;
        let [v0, v1, v2] = tri.v;

        // 0: +Z down (flipped 180°)
        if nz > bed_nz_pos
            && (z_max - v0[2]).abs() < BED_Z_TOL
            && (z_max - v1[2]).abs() < BED_Z_TOL
            && (z_max - v2[2]).abs() < BED_Z_TOL
        {
            bed_areas[0] += area;
        } else if nz > oh_nz_pos {
            oh_areas[0] += area;
        }

        // 1: -X down
        if -nx > bed_nz_pos
            && (v0[0] - x_min).abs() < BED_Z_TOL
            && (v1[0] - x_min).abs() < BED_Z_TOL
            && (v2[0] - x_min).abs() < BED_Z_TOL
        {
            bed_areas[1] += area;
        } else if -nx > oh_nz_pos {
            oh_areas[1] += area;
        }

        // 2: +X down
        if nx > bed_nz_pos
            && (x_max - v0[0]).abs() < BED_Z_TOL
            && (x_max - v1[0]).abs() < BED_Z_TOL
            && (x_max - v2[0]).abs() < BED_Z_TOL
        {
            bed_areas[2] += area;
        } else if nx > oh_nz_pos {
            oh_areas[2] += area;
        }

        // 3: -Y down
        if -ny > bed_nz_pos
            && (v0[1] - y_min).abs() < BED_Z_TOL
            && (v1[1] - y_min).abs() < BED_Z_TOL
            && (v2[1] - y_min).abs() < BED_Z_TOL
        {
            bed_areas[3] += area;
        } else if -ny > oh_nz_pos {
            oh_areas[3] += area;
        }

        // 4: +Y down
        if ny > bed_nz_pos
            && (y_max - v0[1]).abs() < BED_Z_TOL
            && (y_max - v1[1]).abs() < BED_Z_TOL
            && (y_max - v2[1]).abs() < BED_Z_TOL
        {
            bed_areas[4] += area;
        } else if ny > oh_nz_pos {
            oh_areas[4] += area;
        }
    }

    let mut best: Option<OrientationHint> = None;
    for i in 0..5 {
        let bed_area = bed_areas[i];
        let oh_area = oh_areas[i];
        if bed_area >= 1.0 && (cur_oh_area - oh_area) >= 20.0 && oh_area <= cur_oh_area * 0.5 {
            let pct = 100.0 * oh_area / mesh.surface_area;
            let replace = match &best {
                None => true,
                Some(b) => {
                    oh_area < b.overhang_area - 1e-3
                        || ((oh_area - b.overhang_area).abs() <= 1e-3
                            && bed_area > b.bed_contact_area)
                }
            };
            if replace {
                best = Some(OrientationHint {
                    label: LABELS[i],
                    overhang_area: oh_area,
                    overhang_pct: pct,
                    bed_contact_area: bed_area,
                });
            }
        }
    }

    best
}

#[derive(Debug, Clone)]
pub struct PartPairReport {
    pub part_a: String,
    pub part_b: String,
    pub clearance: f64,
    pub collision: bool,
    pub contained: bool,
    pub contact: bool,
}

impl PartPairReport {
    pub fn format_summary(&self) -> String {
        if self.contained {
            format!(
                "{} <-> {}: clearance=0.00 mm (collision=1, contained)",
                self.part_a, self.part_b
            )
        } else if self.collision {
            format!(
                "{} <-> {}: clearance=0.00 mm (collision=1)",
                self.part_a, self.part_b
            )
        } else if self.contact {
            format!(
                "{} <-> {}: clearance=0.00 mm, contact (collision=0)",
                self.part_a, self.part_b
            )
        } else {
            format!(
                "{} <-> {}: clearance={:.2} mm (collision=0)",
                self.part_a, self.part_b, self.clearance
            )
        }
    }
}

#[derive(Debug, Clone)]
struct BvhNode {
    bbox: BBox,
    /// If `count > 0`, leaf covering `indices[first..first + count]`.
    /// Otherwise, internal node with left child `first` and right child `second`.
    first: u32,
    second: u32,
    count: u32,
}

#[derive(Debug, Clone)]
pub struct Bvh {
    nodes: Vec<BvhNode>,
    indices: Vec<u32>,
}

impl Bvh {
    pub fn build(mesh: &Mesh) -> Self {
        let mut indices: Vec<u32> = mesh
            .triangles
            .iter()
            .enumerate()
            .filter(|(_, t)| t.area > 0.0)
            .map(|(i, _)| i as u32)
            .collect();
        if indices.is_empty() {
            return Self {
                nodes: Vec::new(),
                indices: Vec::new(),
            };
        }
        let tri_bboxes: Vec<BBox> = mesh.triangles.iter().map(triangle_bbox).collect();
        let centroids: Vec<Vec3> = mesh
            .triangles
            .iter()
            .map(|t| {
                [
                    (t.v[0][0] + t.v[1][0] + t.v[2][0]) / 3.0,
                    (t.v[0][1] + t.v[1][1] + t.v[2][1]) / 3.0,
                    (t.v[0][2] + t.v[1][2] + t.v[2][2]) / 3.0,
                ]
            })
            .collect();
        let n = indices.len();
        let mut nodes: Vec<BvhNode> = Vec::with_capacity(2 * n);
        build_recursive(&tri_bboxes, &centroids, &mut indices, 0, n, &mut nodes);
        Self { nodes, indices }
    }

    pub fn build_parallel(parts: &[(String, Mesh)]) -> Vec<Bvh> {
        let total_tris: usize = parts.iter().map(|(_, m)| m.triangles.len()).sum();
        if parts.len() < 2 || total_tris < 2000 {
            return parts.iter().map(|(_, m)| Bvh::build(m)).collect();
        }
        let n = parts.len();
        let workers = std::thread::available_parallelism()
            .map(|x| x.get())
            .unwrap_or(4)
            .clamp(1, 8)
            .min(n);
        let cursor = AtomicUsize::new(0);
        let mut slots: Vec<Option<Bvh>> = vec![None; n];
        let batches: Vec<Vec<(usize, Bvh)>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(workers);
            for _ in 0..workers {
                let cursor_ref = &cursor;
                handles.push(scope.spawn(move || {
                    let mut local = Vec::new();
                    loop {
                        let i = cursor_ref.fetch_add(1, AtomicOrdering::Relaxed);
                        if i >= n {
                            break;
                        }
                        local.push((i, Bvh::build(&parts[i].1)));
                    }
                    local
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().unwrap_or_default())
                .collect()
        });
        for batch in batches {
            for (i, bvh) in batch {
                slots[i] = Some(bvh);
            }
        }
        slots
            .into_iter()
            .map(|s| {
                s.unwrap_or_else(|| Bvh {
                    nodes: Vec::new(),
                    indices: Vec::new(),
                })
            })
            .collect()
    }

    pub fn translate(&self, delta: Vec3) -> Self {
        let mut out = self.clone();
        for node in &mut out.nodes {
            node.bbox.min[0] += delta[0];
            node.bbox.min[1] += delta[1];
            node.bbox.min[2] += delta[2];
            node.bbox.max[0] += delta[0];
            node.bbox.max[1] += delta[1];
            node.bbox.max[2] += delta[2];
        }
        out
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    pub fn root_bbox(&self) -> BBox {
        self.nodes
            .first()
            .map(|n| n.bbox)
            .unwrap_or_else(BBox::empty)
    }

    /// Fast early-exit check whether point `p` is within squared distance `tol_sq` of the mesh surface.
    pub fn is_within_distance_sq(&self, mesh: &Mesh, p: Vec3, tol_sq: f64) -> bool {
        if self.nodes.is_empty() || self.nodes[0].bbox.distance_sq_to_point(p) > tol_sq {
            return false;
        }
        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        let mut overflow = Vec::new();
        while sp > 0 || !overflow.is_empty() {
            let node_idx = if let Some(idx) = overflow.pop() {
                idx
            } else {
                sp -= 1;
                stack[sp]
            };
            let node = &self.nodes[node_idx as usize];
            if node.count > 0 {
                let start = node.first as usize;
                let end = start + node.count as usize;
                for &ti in &self.indices[start..end] {
                    let tri = &mesh.triangles[ti as usize];
                    if point_to_triangle_dist_sq(p, tri.v[0], tri.v[1], tri.v[2]) <= tol_sq {
                        return true;
                    }
                }
                continue;
            }
            let l = node.first;
            let r = node.second;
            let dl = self.nodes[l as usize].bbox.distance_sq_to_point(p);
            let dr = self.nodes[r as usize].bbox.distance_sq_to_point(p);
            let hit_l = dl <= tol_sq;
            let hit_r = dr <= tol_sq;
            let push_node =
                |idx: u32, stack: &mut [u32; 64], sp: &mut usize, overflow: &mut Vec<u32>| {
                    if *sp < 64 {
                        stack[*sp] = idx;
                        *sp += 1;
                    } else {
                        overflow.push(idx);
                    }
                };
            match (hit_l, hit_r) {
                (true, true) => {
                    if dl <= dr {
                        push_node(r, &mut stack, &mut sp, &mut overflow);
                        push_node(l, &mut stack, &mut sp, &mut overflow);
                    } else {
                        push_node(l, &mut stack, &mut sp, &mut overflow);
                        push_node(r, &mut stack, &mut sp, &mut overflow);
                    }
                }
                (true, false) => push_node(l, &mut stack, &mut sp, &mut overflow),
                (false, true) => push_node(r, &mut stack, &mut sp, &mut overflow),
                (false, false) => {}
            }
        }
        false
    }

    pub fn ray_min_wall_hit_bounded(
        &self,
        mesh: &Mesh,
        skip_tri_idx: usize,
        origin: Vec3,
        dir: Vec3,
        max_t: f64,
    ) -> Option<f64> {
        if self.nodes.is_empty() {
            return None;
        }
        let inv_dir = [
            if dir[0].abs() > 1e-12 {
                1.0 / dir[0]
            } else {
                f64::INFINITY
            },
            if dir[1].abs() > 1e-12 {
                1.0 / dir[1]
            } else {
                f64::INFINITY
            },
            if dir[2].abs() > 1e-12 {
                1.0 / dir[2]
            } else {
                f64::INFINITY
            },
        ];
        let mut best_t = max_t;
        let root_enter = ray_bbox_enter(origin, dir, inv_dir, &self.nodes[0].bbox)?;
        if root_enter >= best_t {
            return None;
        }

        let mut stack = [(0u32, 0.0f64); 64];
        stack[0] = (0, root_enter);
        let mut sp = 1usize;
        let mut overflow: Vec<(u32, f64)> = Vec::new();

        while sp > 0 || !overflow.is_empty() {
            let (node_idx, t_enter) = if let Some(item) = overflow.pop() {
                item
            } else {
                sp -= 1;
                stack[sp]
            };
            if t_enter >= best_t {
                continue;
            }
            let node = &self.nodes[node_idx as usize];
            if node.count > 0 {
                let start = node.first as usize;
                let end = start + node.count as usize;
                for &ti in &self.indices[start..end] {
                    let tri_idx = ti as usize;
                    if tri_idx == skip_tri_idx {
                        continue;
                    }
                    let tri = &mesh.triangles[tri_idx];
                    if dot(tri.normal, dir) <= 0.25 {
                        continue;
                    }
                    if let Some(t) = ray_triangle_t(origin, dir, tri.v[0], tri.v[1], tri.v[2]) {
                        if t > 1e-4 && t < best_t {
                            best_t = t;
                        }
                    }
                }
                continue;
            }

            let left = node.first;
            let right = node.second;
            let lt = ray_bbox_enter(origin, dir, inv_dir, &self.nodes[left as usize].bbox)
                .filter(|&t| t < best_t);
            let rt = ray_bbox_enter(origin, dir, inv_dir, &self.nodes[right as usize].bbox)
                .filter(|&t| t < best_t);

            let push_entry = |item: (u32, f64),
                              stack: &mut [(u32, f64); 64],
                              sp: &mut usize,
                              overflow: &mut Vec<(u32, f64)>| {
                if *sp < 64 {
                    stack[*sp] = item;
                    *sp += 1;
                } else {
                    overflow.push(item);
                }
            };
            match (lt, rt) {
                (Some(l), Some(r)) => {
                    if l <= r {
                        push_entry((right, r), &mut stack, &mut sp, &mut overflow);
                        push_entry((left, l), &mut stack, &mut sp, &mut overflow);
                    } else {
                        push_entry((left, l), &mut stack, &mut sp, &mut overflow);
                        push_entry((right, r), &mut stack, &mut sp, &mut overflow);
                    }
                }
                (Some(l), None) => push_entry((left, l), &mut stack, &mut sp, &mut overflow),
                (None, Some(r)) => push_entry((right, r), &mut stack, &mut sp, &mut overflow),
                (None, None) => {}
            }
        }

        if best_t < max_t && best_t.is_finite() {
            Some(best_t)
        } else {
            None
        }
    }

    /// Raycast point-in-mesh parity test using majority vote across 3 fixed
    /// irrational directions to avoid edge/vertex grazing degeneracies.
    pub fn contains_point_strict(&self, mesh: &Mesh, p: Vec3, surface_tol: f64) -> bool {
        if self.nodes.is_empty() || !self.root_bbox().contains_point(p, 0.0) {
            return false;
        }
        if self.is_within_distance_sq(mesh, p, surface_tol * surface_tol) {
            return false;
        }
        const DIRS: [Vec3; 3] = [
            [
                0.916_157_334_932_869_2,
                0.340_252_362_458_786_9,
                0.211_884_739_342_159_8,
            ],
            [
                -0.273_482_911_045_192_4,
                0.892_614_017_823_551_2,
                0.358_398_231_704_912_7,
            ],
            [
                0.312_918_477_204_811_5,
                -0.418_537_190_612_488_3,
                0.852_589_410_937_214_1,
            ],
        ];
        let inv0 = [1.0 / DIRS[0][0], 1.0 / DIRS[0][1], 1.0 / DIRS[0][2]];
        let v0 = self.ray_hit_count(mesh, p, DIRS[0], inv0) & 1;
        let inv1 = [1.0 / DIRS[1][0], 1.0 / DIRS[1][1], 1.0 / DIRS[1][2]];
        let v1 = self.ray_hit_count(mesh, p, DIRS[1], inv1) & 1;
        if v0 == v1 {
            return v0 == 1;
        }
        let inv2 = [1.0 / DIRS[2][0], 1.0 / DIRS[2][1], 1.0 / DIRS[2][2]];
        (self.ray_hit_count(mesh, p, DIRS[2], inv2) & 1) == 1
    }

    fn ray_hit_count(&self, mesh: &Mesh, origin: Vec3, dir: Vec3, inv_dir: Vec3) -> usize {
        if !ray_intersects_bbox(origin, inv_dir, &self.nodes[0].bbox) {
            return 0;
        }
        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        let mut overflow = Vec::new();
        let mut hits = 0usize;

        while sp > 0 || !overflow.is_empty() {
            let node_idx = if let Some(idx) = overflow.pop() {
                idx
            } else {
                sp -= 1;
                stack[sp]
            };
            let node = &self.nodes[node_idx as usize];
            if node.count > 0 {
                let start = node.first as usize;
                let end = start + node.count as usize;
                for &ti in &self.indices[start..end] {
                    let tri = &mesh.triangles[ti as usize];
                    if ray_intersects_triangle(origin, dir, tri.v[0], tri.v[1], tri.v[2]) {
                        hits += 1;
                    }
                }
                continue;
            }
            for child in [node.first, node.second] {
                if ray_intersects_bbox(origin, inv_dir, &self.nodes[child as usize].bbox) {
                    if sp < 64 {
                        stack[sp] = child;
                        sp += 1;
                    } else {
                        overflow.push(child);
                    }
                }
            }
        }
        hits
    }

    /// Best-first branch-and-bound exact minimum triangle-triangle distance.
    pub fn min_distance(&self, mesh_a: &Mesh, other: &Bvh, mesh_b: &Mesh) -> f64 {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return f64::INFINITY;
        }
        let mut heap = BinaryHeap::new();
        let root_d2 = self.nodes[0].bbox.distance_sq_to_bbox(&other.nodes[0].bbox);
        heap.push(HeapPair {
            dist_sq: root_d2,
            a: 0,
            b: 0,
        });

        let mut best_sq = f64::INFINITY;

        while let Some(pair) = heap.pop() {
            if pair.dist_sq >= best_sq {
                break;
            }
            let na = &self.nodes[pair.a];
            let nb = &other.nodes[pair.b];

            if na.count > 0 && nb.count > 0 {
                let a_start = na.first as usize;
                let a_end = a_start + na.count as usize;
                let b_start = nb.first as usize;
                let b_end = b_start + nb.count as usize;
                for &ti_a in &self.indices[a_start..a_end] {
                    let ta = &mesh_a.triangles[ti_a as usize];
                    for &ti_b in &other.indices[b_start..b_end] {
                        let tb = &mesh_b.triangles[ti_b as usize];
                        let d2 = tri_tri_dist_sq(ta, tb);
                        if d2 < best_sq {
                            best_sq = d2;
                            if best_sq == 0.0 {
                                return 0.0;
                            }
                        }
                    }
                }
                continue;
            }

            // Descend the internal node with the larger bounding box (or the only internal node)
            let split_a = if na.count > 0 {
                false
            } else if nb.count > 0 {
                true
            } else {
                bbox_diag_sq(&na.bbox) >= bbox_diag_sq(&nb.bbox)
            };

            if split_a {
                for child in [na.first as usize, na.second as usize] {
                    let d2 = self.nodes[child].bbox.distance_sq_to_bbox(&nb.bbox);
                    if d2 < best_sq {
                        heap.push(HeapPair {
                            dist_sq: d2,
                            a: child,
                            b: pair.b,
                        });
                    }
                }
            } else {
                for child in [nb.first as usize, nb.second as usize] {
                    let d2 = na.bbox.distance_sq_to_bbox(&other.nodes[child].bbox);
                    if d2 < best_sq {
                        heap.push(HeapPair {
                            dist_sq: d2,
                            a: pair.a,
                            b: child,
                        });
                    }
                }
            }
        }

        best_sq.sqrt()
    }

    /// Traverse BVH-vs-BVH to test strict non-coplanar triangle-triangle piercing.
    pub fn has_strict_piercing(&self, mesh_a: &Mesh, other: &Bvh, mesh_b: &Mesh, tol: f64) -> bool {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return false;
        }
        self.pierce_rec(mesh_a, 0, other, mesh_b, 0, tol)
    }

    fn pierce_rec(
        &self,
        mesh_a: &Mesh,
        ia: usize,
        other: &Bvh,
        mesh_b: &Mesh,
        ib: usize,
        tol: f64,
    ) -> bool {
        let na = &self.nodes[ia];
        let nb = &other.nodes[ib];
        if !na.bbox.overlaps(&nb.bbox, 0.0) {
            return false;
        }
        if na.count > 0 && nb.count > 0 {
            let a_start = na.first as usize;
            let a_end = a_start + na.count as usize;
            let b_start = nb.first as usize;
            let b_end = b_start + nb.count as usize;
            for &ti_a in &self.indices[a_start..a_end] {
                let ta = &mesh_a.triangles[ti_a as usize];
                for &ti_b in &other.indices[b_start..b_end] {
                    let tb = &mesh_b.triangles[ti_b as usize];
                    if tri_tri_strict_pierce(ta, tb, tol) {
                        return true;
                    }
                }
            }
            return false;
        }

        let split_a = if na.count > 0 {
            false
        } else if nb.count > 0 {
            true
        } else {
            bbox_diag_sq(&na.bbox) >= bbox_diag_sq(&nb.bbox)
        };

        if split_a {
            self.pierce_rec(mesh_a, na.first as usize, other, mesh_b, ib, tol)
                || self.pierce_rec(mesh_a, na.second as usize, other, mesh_b, ib, tol)
        } else {
            self.pierce_rec(mesh_a, ia, other, mesh_b, nb.first as usize, tol)
                || self.pierce_rec(mesh_a, ia, other, mesh_b, nb.second as usize, tol)
        }
    }
}

#[cfg_attr(not(test), allow(dead_code))]
pub fn analyze_all_part_pairs(parts: &[(String, Mesh)]) -> Vec<PartPairReport> {
    if parts.len() < 2 {
        return Vec::new();
    }
    let bvhs = Bvh::build_parallel(parts);
    analyze_all_part_pairs_with_bvhs(parts, &bvhs)
}

pub fn analyze_all_part_pairs_with_bvhs(
    parts: &[(String, Mesh)],
    bvhs: &[Bvh],
) -> Vec<PartPairReport> {
    if parts.len() < 2 || bvhs.len() != parts.len() {
        return Vec::new();
    }
    let n = parts.len();
    let total_pairs = n * (n - 1) / 2;
    let total_tris: usize = parts.iter().map(|(_, m)| m.triangles.len()).sum();

    if n < 6 && total_tris < 8000 {
        let mut reports = Vec::with_capacity(total_pairs);
        for i in 0..n {
            for j in (i + 1)..n {
                reports.push(analyze_part_pair(
                    &parts[i].0,
                    &parts[i].1,
                    &bvhs[i],
                    &parts[j].0,
                    &parts[j].1,
                    &bvhs[j],
                ));
            }
        }
        return reports;
    }

    let mut pair_indices = Vec::with_capacity(total_pairs);
    for i in 0..n {
        for j in (i + 1)..n {
            pair_indices.push((i, j));
        }
    }

    let workers = std::thread::available_parallelism()
        .map(|x| x.get())
        .unwrap_or(4)
        .clamp(1, 8)
        .min(total_pairs);
    let cursor = AtomicUsize::new(0);
    let pair_ref = &pair_indices;
    let batches: Vec<Vec<(usize, PartPairReport)>> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(workers);
        for _ in 0..workers {
            let cursor_ref = &cursor;
            handles.push(scope.spawn(move || {
                let mut local = Vec::new();
                loop {
                    let idx = cursor_ref.fetch_add(1, AtomicOrdering::Relaxed);
                    if idx >= pair_ref.len() {
                        break;
                    }
                    let (i, j) = pair_ref[idx];
                    let rep = analyze_part_pair(
                        &parts[i].0,
                        &parts[i].1,
                        &bvhs[i],
                        &parts[j].0,
                        &parts[j].1,
                        &bvhs[j],
                    );
                    local.push((idx, rep));
                }
                local
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().unwrap_or_default())
            .collect()
    });

    let mut slots: Vec<Option<PartPairReport>> = vec![None; total_pairs];
    for batch in batches {
        for (idx, rep) in batch {
            slots[idx] = Some(rep);
        }
    }
    slots.into_iter().map(|s| s.unwrap()).collect()
}

#[derive(Debug, Clone)]
pub struct MoveSpec {
    pub part: String,
    pub translate: [f64; 3],
    pub rotate_deg: [f64; 3],
    pub origin: Option<[f64; 3]>,
    pub steps: usize,
}

#[derive(Debug, Clone)]
pub struct MotionSweepReport {
    pub part: String,
    pub translate: [f64; 3],
    pub rotate_deg: [f64; 3],
    pub steps: usize,
    pub min_clearance: f64,
    pub worst_other: String,
    pub worst_step: usize,
    pub collision: bool,
    pub contained: bool,
    pub contact: bool,
    pub transformed_part_mesh: Mesh,
}

fn fmt_num_compact(v: f64) -> String {
    let v = if v.abs() < 1e-9 { 0.0 } else { v };
    if (v - v.round()).abs() < 1e-6 {
        format!("{:.0}", v.round())
    } else {
        let s = format!("{v:.2}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    }
}

fn fmt_vec3_compact(v: [f64; 3]) -> String {
    format!(
        "[{},{},{}]",
        fmt_num_compact(v[0]),
        fmt_num_compact(v[1]),
        fmt_num_compact(v[2])
    )
}

impl MotionSweepReport {
    pub fn format_summary(&self) -> String {
        let has_t = self.translate.iter().any(|&x| x.abs() > 1e-9);
        let has_r = self.rotate_deg.iter().any(|&x| x.abs() > 1e-9);
        let mut motion_parts = Vec::new();
        if has_t || !has_r {
            motion_parts.push(format!("translate={}", fmt_vec3_compact(self.translate)));
        }
        if has_r {
            motion_parts.push(format!("rotate={}", fmt_vec3_compact(self.rotate_deg)));
        }
        let motion_desc = motion_parts.join(" ");
        let step_noun = if self.steps == 1 { "step" } else { "steps" };

        if self.worst_other.is_empty() {
            return format!(
                "MOTION: {} {motion_desc} ({} {step_noun}) -> min_clearance=n/a (no other parts)",
                self.part, self.steps
            );
        }
        let frac = if self.steps > 0 {
            self.worst_step as f64 / self.steps as f64
        } else {
            1.0
        };
        let mut pose_parts = Vec::new();
        if has_t {
            pose_parts.push(format!(
                "pos={}",
                fmt_vec3_compact([
                    self.translate[0] * frac,
                    self.translate[1] * frac,
                    self.translate[2] * frac,
                ])
            ));
        }
        if has_r {
            pose_parts.push(format!(
                "rot={}",
                fmt_vec3_compact([
                    self.rotate_deg[0] * frac,
                    self.rotate_deg[1] * frac,
                    self.rotate_deg[2] * frac,
                ])
            ));
        }
        let pose_str = if !pose_parts.is_empty() && self.steps > 1 && self.worst_step < self.steps {
            format!(" @ {}", pose_parts.join(" "))
        } else {
            String::new()
        };

        if self.collision {
            let contained = if self.contained { " (contained)" } else { "" };
            format!(
                "MOTION: {} {motion_desc} ({} {step_noun}) -> collision=1{contained} vs {} at step {}/{}{pose_str}",
                self.part, self.steps, self.worst_other, self.worst_step, self.steps
            )
        } else {
            let contact = if self.contact { ", contact" } else { "" };
            format!(
                "MOTION: {} {motion_desc} ({} {step_noun}) -> min_clearance={:.2} mm{contact} vs {} (step {}/{}{pose_str}, collision=0)",
                self.part, self.steps, self.min_clearance, self.worst_other, self.worst_step, self.steps
            )
        }
    }
}

/// Precomputed rigid XYZ Euler rotation matrix + offset for fast vertex transformation.
struct RigidTransform {
    rot: [[f64; 3]; 3],
    origin: Vec3,
    shift: Vec3,
    is_pure_translate: bool,
}

impl RigidTransform {
    fn new(translate: Vec3, rotate_deg: Vec3, origin: Vec3) -> Self {
        let rx = rotate_deg[0].to_radians();
        let ry = rotate_deg[1].to_radians();
        let rz = rotate_deg[2].to_radians();
        let is_pure_translate = rx.abs() <= 1e-12 && ry.abs() <= 1e-12 && rz.abs() <= 1e-12;
        if is_pure_translate {
            return Self {
                rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                origin,
                shift: translate,
                is_pure_translate: true,
            };
        }
        let (sx, cx) = if rx.abs() > 1e-12 {
            rx.sin_cos()
        } else {
            (0.0, 1.0)
        };
        let (sy, cy) = if ry.abs() > 1e-12 {
            ry.sin_cos()
        } else {
            (0.0, 1.0)
        };
        let (sz, cz) = if rz.abs() > 1e-12 {
            rz.sin_cos()
        } else {
            (0.0, 1.0)
        };

        // Combined R = Rz * Ry * Rx
        let rot = [
            [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
            [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
            [-sy, cy * sx, cy * cx],
        ];
        Self {
            rot,
            origin,
            shift: add(origin, translate),
            is_pure_translate: false,
        }
    }

    #[inline]
    fn apply(&self, p: Vec3) -> Vec3 {
        if self.is_pure_translate {
            return add(p, self.shift);
        }
        let q = sub(p, self.origin);
        [
            self.rot[0][0] * q[0] + self.rot[0][1] * q[1] + self.rot[0][2] * q[2] + self.shift[0],
            self.rot[1][0] * q[0] + self.rot[1][1] * q[1] + self.rot[1][2] * q[2] + self.shift[1],
            self.rot[2][0] * q[0] + self.rot[2][1] * q[1] + self.rot[2][2] * q[2] + self.shift[2],
        ]
    }
}

pub fn transform_mesh(mesh: &Mesh, translate: Vec3, rotate_deg: Vec3, origin: Vec3) -> Mesh {
    let xform = RigidTransform::new(translate, rotate_deg, origin);
    if xform.is_pure_translate {
        let bbox = if mesh.bbox.is_valid() {
            BBox {
                min: add(mesh.bbox.min, translate),
                max: add(mesh.bbox.max, translate),
            }
        } else {
            BBox::empty()
        };
        let t32 = [
            translate[0] as f32,
            translate[1] as f32,
            translate[2] as f32,
        ];
        let vertices: Vec<[f32; 3]> = mesh
            .vertices
            .iter()
            .map(|v| [v[0] + t32[0], v[1] + t32[1], v[2] + t32[2]])
            .collect();
        let triangles: Vec<Triangle> = mesh
            .triangles
            .iter()
            .map(|t| Triangle {
                v: [
                    add(t.v[0], translate),
                    add(t.v[1], translate),
                    add(t.v[2], translate),
                ],
                normal: t.normal,
                area: t.area,
                v_idx: t.v_idx,
            })
            .collect();
        let component_points: Vec<Vec3> = mesh
            .component_points
            .iter()
            .map(|&p| add(p, translate))
            .collect();
        return Mesh {
            vertices,
            triangles,
            bbox,
            surface_area: mesh.surface_area,
            signed_volume: mesh.signed_volume,
            topology: mesh.topology.clone(),
            component_points,
            has_zero_area: mesh.has_zero_area,
        };
    }

    let mut bbox = BBox::empty();
    let vertices: Vec<[f32; 3]> = mesh
        .vertices
        .iter()
        .map(|v| {
            let p = xform.apply([v[0] as f64, v[1] as f64, v[2] as f64]);
            bbox.expand_point(p);
            [p[0] as f32, p[1] as f32, p[2] as f32]
        })
        .collect();

    let triangles: Vec<Triangle> = mesh
        .triangles
        .iter()
        .map(|t| {
            let v0 = xform.apply(t.v[0]);
            let v1 = xform.apply(t.v[1]);
            let v2 = xform.apply(t.v[2]);
            if mesh.vertices.is_empty() {
                bbox.expand_point(v0);
                bbox.expand_point(v1);
                bbox.expand_point(v2);
            }
            let normal = if t.area > 0.0 {
                normalize(cross(sub(v1, v0), sub(v2, v0)))
            } else {
                [0.0, 0.0, 0.0]
            };
            Triangle {
                v: [v0, v1, v2],
                normal,
                area: t.area,
                v_idx: t.v_idx,
            }
        })
        .collect();

    let component_points: Vec<Vec3> = mesh
        .component_points
        .iter()
        .map(|&p| xform.apply(p))
        .collect();

    Mesh {
        vertices,
        triangles,
        bbox,
        surface_area: mesh.surface_area,
        signed_volume: mesh.signed_volume,
        topology: mesh.topology.clone(),
        component_points,
        has_zero_area: mesh.has_zero_area,
    }
}

#[cfg_attr(not(test), allow(dead_code))]
pub fn analyze_motion_sweep(
    parts: &[(String, Mesh)],
    spec: &MoveSpec,
) -> Result<MotionSweepReport, String> {
    analyze_motion_sweep_with_bvhs(parts, None, spec)
}

pub fn analyze_motion_sweep_with_bvhs(
    parts: &[(String, Mesh)],
    prebuilt_bvhs: Option<&[Bvh]>,
    spec: &MoveSpec,
) -> Result<MotionSweepReport, String> {
    let target_idx = parts
        .iter()
        .position(|(name, _)| name == &spec.part)
        .ok_or_else(|| {
            let avail: Vec<&str> = parts.iter().map(|(n, _)| n.as_str()).collect();
            if avail.is_empty() {
                format!(
                    "move part '{}' not found (model has no tagged part()s)",
                    spec.part
                )
            } else {
                format!(
                    "move part '{}' not found in compiled parts [{}]",
                    spec.part,
                    avail.join(", ")
                )
            }
        })?;

    let steps = spec.steps.clamp(1, 32);
    let target_mesh = &parts[target_idx].1;
    let origin = spec.origin.unwrap_or_else(|| target_mesh.bbox.center());

    let built_bvhs: Vec<Bvh>;
    let all_bvhs: &[Bvh] = match prebuilt_bvhs {
        Some(b) if b.len() == parts.len() => b,
        _ => {
            built_bvhs = Bvh::build_parallel(parts);
            &built_bvhs
        }
    };

    if parts.len() <= 1 {
        let final_mesh = transform_mesh(target_mesh, spec.translate, spec.rotate_deg, origin);
        return Ok(MotionSweepReport {
            part: spec.part.clone(),
            translate: spec.translate,
            rotate_deg: spec.rotate_deg,
            steps,
            min_clearance: f64::INFINITY,
            worst_other: String::new(),
            worst_step: steps,
            collision: false,
            contained: false,
            contact: false,
            transformed_part_mesh: final_mesh,
        });
    }

    let is_pure_translate = spec.rotate_deg.iter().all(|&r| r.abs() <= 1e-12);
    let target_bvh = &all_bvhs[target_idx];

    enum StepOutcome {
        Collided {
            other: String,
            contained: bool,
            mesh: Mesh,
        },
        Clear {
            min_clearance: f64,
            worst_other: String,
            any_contact: bool,
            mesh: Option<Mesh>,
        },
    }

    let eval_step = |k: usize| -> StepOutcome {
        let frac = k as f64 / steps as f64;
        let t_k = scale(spec.translate, frac);
        let r_k = scale(spec.rotate_deg, frac);
        let moved_mesh = transform_mesh(target_mesh, t_k, r_k, origin);
        let moved_bvh = if is_pure_translate {
            target_bvh.translate(t_k)
        } else {
            Bvh::build(&moved_mesh)
        };

        let mut step_min = f64::INFINITY;
        let mut step_other = String::new();
        let mut step_contact = false;
        for (other_idx, (other_name, other_mesh)) in parts.iter().enumerate() {
            if other_idx == target_idx {
                continue;
            }
            let rep = analyze_part_pair(
                &spec.part,
                &moved_mesh,
                &moved_bvh,
                other_name,
                other_mesh,
                &all_bvhs[other_idx],
            );
            if rep.collision {
                return StepOutcome::Collided {
                    other: other_name.clone(),
                    contained: rep.contained,
                    mesh: moved_mesh,
                };
            }
            if rep.clearance < step_min {
                step_min = rep.clearance;
                step_other = other_name.clone();
                step_contact = rep.contact;
            }
        }
        StepOutcome::Clear {
            min_clearance: step_min,
            worst_other: step_other,
            any_contact: step_contact,
            mesh: if k == steps { Some(moved_mesh) } else { None },
        }
    };

    let mut min_clearance = f64::INFINITY;
    let mut worst_other = String::new();
    let mut worst_step = steps;
    let mut any_contact = false;
    let mut collision_pose: Option<(usize, String, bool, Mesh)> = None;
    let mut final_mesh: Option<Mesh> = None;

    let batch_size = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4)
        .clamp(1, 8)
        .min(steps);

    let mut k_start = 1usize;
    while k_start <= steps && collision_pose.is_none() {
        let k_end = (k_start + batch_size - 1).min(steps);
        let outcomes: Vec<(usize, StepOutcome)> = if k_end == k_start {
            vec![(k_start, eval_step(k_start))]
        } else {
            std::thread::scope(|scope| {
                let mut handles = Vec::with_capacity(k_end - k_start + 1);
                for k in k_start..=k_end {
                    handles.push(scope.spawn(move || (k, eval_step(k))));
                }
                handles
                    .into_iter()
                    .map(|h| h.join().expect("sweep step worker panicked"))
                    .collect()
            })
        };

        for (k, outcome) in outcomes {
            match outcome {
                StepOutcome::Collided {
                    other,
                    contained,
                    mesh,
                } => {
                    collision_pose = Some((k, other, contained, mesh));
                    break;
                }
                StepOutcome::Clear {
                    min_clearance: sc,
                    worst_other: so,
                    any_contact: sct,
                    mesh,
                } => {
                    if sc < min_clearance {
                        min_clearance = sc;
                        worst_other = so;
                        worst_step = k;
                        any_contact = sct;
                    }
                    if k == steps {
                        final_mesh = mesh;
                    }
                }
            }
        }
        k_start = k_end + 1;
    }

    if let Some((k, coll_other, contained, pose_mesh)) = collision_pose {
        Ok(MotionSweepReport {
            part: spec.part.clone(),
            translate: spec.translate,
            rotate_deg: spec.rotate_deg,
            steps,
            min_clearance: 0.0,
            worst_other: coll_other,
            worst_step: k,
            collision: true,
            contained,
            contact: false,
            transformed_part_mesh: pose_mesh,
        })
    } else {
        Ok(MotionSweepReport {
            part: spec.part.clone(),
            translate: spec.translate,
            rotate_deg: spec.rotate_deg,
            steps,
            min_clearance,
            worst_other,
            worst_step,
            collision: false,
            contained: false,
            contact: any_contact,
            transformed_part_mesh: final_mesh.expect("final step mesh must exist"),
        })
    }
}

pub fn analyze_part_pair(
    name_a: &str,
    mesh_a: &Mesh,
    bvh_a: &Bvh,
    name_b: &str,
    mesh_b: &Mesh,
    bvh_b: &Bvh,
) -> PartPairReport {
    if bvh_a.is_empty() || bvh_b.is_empty() {
        return PartPairReport {
            part_a: name_a.to_string(),
            part_b: name_b.to_string(),
            clearance: f64::INFINITY,
            collision: false,
            contained: false,
            contact: false,
        };
    }

    // 1. Strict non-coplanar triangle-triangle piercing check
    if bvh_a.has_strict_piercing(mesh_a, bvh_b, mesh_b, PIERCE_TOL) {
        return PartPairReport {
            part_a: name_a.to_string(),
            part_b: name_b.to_string(),
            clearance: 0.0,
            collision: true,
            contained: false,
            contact: false,
        };
    }

    // 2. Exact minimum triangle-triangle distance
    let min_dist = bvh_a.min_distance(mesh_a, bvh_b, mesh_b);

    // 3. When AABBs overlap, distinguish containment / aligned volumetric overlap / flush contact
    if mesh_a.bbox.overlaps(&mesh_b.bbox, PIERCE_TOL) {
        if min_dist > PIERCE_TOL {
            // No surface contact -> check if any component of either part is nested strictly inside the other
            let a_in_b = mesh_a.component_points.iter().any(|&p| {
                mesh_b.bbox.contains_point(p, 0.0)
                    && bvh_b.contains_point_strict(mesh_b, p, PIERCE_TOL)
            });
            let b_in_a = !a_in_b
                && mesh_b.component_points.iter().any(|&p| {
                    mesh_a.bbox.contains_point(p, 0.0)
                        && bvh_a.contains_point_strict(mesh_a, p, PIERCE_TOL)
                });
            if a_in_b || b_in_a {
                return PartPairReport {
                    part_a: name_a.to_string(),
                    part_b: name_b.to_string(),
                    clearance: 0.0,
                    collision: true,
                    contained: true,
                    contact: false,
                };
            }
        } else {
            // Surfaces touch (min_dist <= PIERCE_TOL). Distinguish flush contact from
            // axis-aligned/coplanar volumetric overlap or touching containment.
            if has_volumetric_overlap(mesh_a, bvh_a, mesh_b, bvh_b) {
                return PartPairReport {
                    part_a: name_a.to_string(),
                    part_b: name_b.to_string(),
                    clearance: 0.0,
                    collision: true,
                    contained: false,
                    contact: false,
                };
            }
            return PartPairReport {
                part_a: name_a.to_string(),
                part_b: name_b.to_string(),
                clearance: 0.0,
                collision: false,
                contained: false,
                contact: true,
            };
        }
    }

    let contact = min_dist < CONTACT_TOL;
    PartPairReport {
        part_a: name_a.to_string(),
        part_b: name_b.to_string(),
        clearance: if contact { 0.0 } else { min_dist },
        collision: false,
        contained: false,
        contact,
    }
}

/// Checks whether two touching/overlapping meshes share non-empty interior volume
/// (handles axis-aligned overlapping boxes, coplanar/identical overlaps, and
/// touching nested parts without false positives on flush contact).
fn has_volumetric_overlap(mesh_a: &Mesh, bvh_a: &Bvh, mesh_b: &Mesh, bvh_b: &Bvh) -> bool {
    let overlap_box = BBox {
        min: [
            mesh_a.bbox.min[0].max(mesh_b.bbox.min[0]),
            mesh_a.bbox.min[1].max(mesh_b.bbox.min[1]),
            mesh_a.bbox.min[2].max(mesh_b.bbox.min[2]),
        ],
        max: [
            mesh_a.bbox.max[0].min(mesh_b.bbox.max[0]),
            mesh_a.bbox.max[1].min(mesh_b.bbox.max[1]),
            mesh_a.bbox.max[2].min(mesh_b.bbox.max[2]),
        ],
    };

    let ov_size = overlap_box.size();
    let min_extent = ov_size[0].min(ov_size[1]).min(ov_size[2]);
    let (nudge, local_tol) = if min_extent > 1e-12 {
        let n = (0.25 * min_extent).min(1e-3);
        let t = (0.1 * n).min(PIERCE_TOL);
        (n, t)
    } else {
        (1e-3, PIERCE_TOL)
    };

    // Check vertices inside the overlap region
    for v in &mesh_a.vertices {
        let p = [v[0] as f64, v[1] as f64, v[2] as f64];
        if overlap_box.contains_point(p, local_tol)
            && bvh_b.contains_point_strict(mesh_b, p, local_tol)
        {
            return true;
        }
    }
    for v in &mesh_b.vertices {
        let p = [v[0] as f64, v[1] as f64, v[2] as f64];
        if overlap_box.contains_point(p, local_tol)
            && bvh_a.contains_point_strict(mesh_a, p, local_tol)
        {
            return true;
        }
    }

    // Check triangle centroids & slight inward offsets for aligned / identical faces.
    // Scale the inward nudge per triangle by its minimum altitude so thin sub-features
    // on larger parts never overshoot out the opposite face into empty air.
    let tri_adaptive_nudge_tol = |tri: &Triangle| -> (f64, f64) {
        let max_edge = norm_sq(sub(tri.v[1], tri.v[0]))
            .max(norm_sq(sub(tri.v[2], tri.v[1])))
            .max(norm_sq(sub(tri.v[0], tri.v[2])))
            .sqrt();
        let min_alt = if max_edge > 0.0 {
            (2.0 * tri.area) / max_edge
        } else {
            0.0
        };
        let tn = (0.1 * min_alt).clamp(1e-12, nudge);
        let tt = (0.1 * tn).min(local_tol);
        (tn, tt)
    };

    for tri in &mesh_a.triangles {
        if tri.area == 0.0 {
            continue;
        }
        let c = [
            (tri.v[0][0] + tri.v[1][0] + tri.v[2][0]) / 3.0,
            (tri.v[0][1] + tri.v[1][1] + tri.v[2][1]) / 3.0,
            (tri.v[0][2] + tri.v[1][2] + tri.v[2][2]) / 3.0,
        ];
        if !overlap_box.contains_point(c, CONTACT_TOL) {
            continue;
        }
        let (tn, tt) = tri_adaptive_nudge_tol(tri);
        if bvh_b.contains_point_strict(mesh_b, c, tt) {
            return true;
        }
        let inward = sub(c, scale(tri.normal, tn));
        if bvh_b.contains_point_strict(mesh_b, inward, tt)
            && bvh_a.contains_point_strict(mesh_a, inward, tt)
        {
            return true;
        }
    }
    for tri in &mesh_b.triangles {
        if tri.area == 0.0 {
            continue;
        }
        let c = [
            (tri.v[0][0] + tri.v[1][0] + tri.v[2][0]) / 3.0,
            (tri.v[0][1] + tri.v[1][1] + tri.v[2][1]) / 3.0,
            (tri.v[0][2] + tri.v[1][2] + tri.v[2][2]) / 3.0,
        ];
        if !overlap_box.contains_point(c, CONTACT_TOL) {
            continue;
        }
        let (tn, tt) = tri_adaptive_nudge_tol(tri);
        if bvh_a.contains_point_strict(mesh_a, c, tt) {
            return true;
        }
        let inward = sub(c, scale(tri.normal, tn));
        if bvh_a.contains_point_strict(mesh_a, inward, tt)
            && bvh_b.contains_point_strict(mesh_b, inward, tt)
        {
            return true;
        }
    }

    false
}

fn build_recursive(
    tri_bboxes: &[BBox],
    centroids: &[Vec3],
    indices: &mut [u32],
    start: usize,
    end: usize,
    nodes: &mut Vec<BvhNode>,
) -> usize {
    let node_idx = nodes.len();
    let mut bbox = BBox::empty();
    let mut cbbox = BBox::empty();
    for &ti in &indices[start..end] {
        let i = ti as usize;
        bbox = bbox.union(&tri_bboxes[i]);
        cbbox.expand_point(centroids[i]);
    }
    let count = end - start;
    if count <= 4 {
        nodes.push(BvhNode {
            bbox,
            first: start as u32,
            second: 0,
            count: count as u32,
        });
        return node_idx;
    }

    let csize = cbbox.size();
    let axis = if csize[0] >= csize[1] && csize[0] >= csize[2] {
        0
    } else if csize[1] >= csize[2] {
        1
    } else {
        2
    };

    let split_pos = 0.5 * (cbbox.min[axis] + cbbox.max[axis]);
    let slice = &mut indices[start..end];
    let mut lo = 0usize;
    let mut hi = count;
    while lo < hi {
        if centroids[slice[lo] as usize][axis] < split_pos {
            lo += 1;
        } else {
            hi -= 1;
            slice.swap(lo, hi);
        }
    }
    let mid = if lo == 0 || lo == count {
        slice.select_nth_unstable_by(count / 2, |&a, &b| {
            centroids[a as usize][axis]
                .partial_cmp(&centroids[b as usize][axis])
                .unwrap_or(Ordering::Equal)
        });
        start + count / 2
    } else {
        start + lo
    };

    nodes.push(BvhNode {
        bbox,
        first: 0,
        second: 0,
        count: 0,
    });

    let left = build_recursive(tri_bboxes, centroids, indices, start, mid, nodes);
    let right = build_recursive(tri_bboxes, centroids, indices, mid, end, nodes);
    nodes[node_idx].first = left as u32;
    nodes[node_idx].second = right as u32;
    node_idx
}

#[inline]
fn triangle_bbox(tri: &Triangle) -> BBox {
    let mut b = BBox::empty();
    b.expand_point(tri.v[0]);
    b.expand_point(tri.v[1]);
    b.expand_point(tri.v[2]);
    b
}

#[inline]
fn bbox_diag_sq(b: &BBox) -> f64 {
    let s = b.size();
    s[0] * s[0] + s[1] * s[1] + s[2] * s[2]
}

#[derive(Debug, Clone, Copy)]
struct HeapPair {
    dist_sq: f64,
    a: usize,
    b: usize,
}

impl PartialEq for HeapPair {
    fn eq(&self, other: &Self) -> bool {
        self.dist_sq == other.dist_sq
    }
}

impl Eq for HeapPair {}

impl PartialOrd for HeapPair {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for HeapPair {
    fn cmp(&self, other: &Self) -> Ordering {
        // Min-heap: reverse float comparison
        other
            .dist_sq
            .partial_cmp(&self.dist_sq)
            .unwrap_or(Ordering::Equal)
    }
}

#[inline]
fn ray_intersects_bbox(origin: Vec3, inv_dir: Vec3, bbox: &BBox) -> bool {
    let mut tmin = 0.0f64;
    let mut tmax = f64::INFINITY;
    for i in 0..3 {
        let t1 = (bbox.min[i] - origin[i]) * inv_dir[i];
        let t2 = (bbox.max[i] - origin[i]) * inv_dir[i];
        let lo = t1.min(t2);
        let hi = t1.max(t2);
        tmin = tmin.max(lo);
        tmax = tmax.min(hi);
        if tmax < tmin {
            return false;
        }
    }
    tmax >= 0.0
}

#[inline]
fn ray_intersects_triangle(origin: Vec3, dir: Vec3, v0: Vec3, v1: Vec3, v2: Vec3) -> bool {
    let e1 = sub(v1, v0);
    let e2 = sub(v2, v0);
    let pvec = cross(dir, e2);
    let det = dot(e1, pvec);
    if det.abs() < 1e-14 {
        return false;
    }
    let inv_det = 1.0 / det;
    let tvec = sub(origin, v0);
    let u = dot(tvec, pvec) * inv_det;
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let qvec = cross(tvec, e1);
    let v = dot(dir, qvec) * inv_det;
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    let t = dot(e2, qvec) * inv_det;
    t > 0.0
}

#[inline]
fn ray_bbox_enter(origin: Vec3, dir: Vec3, inv_dir: Vec3, bbox: &BBox) -> Option<f64> {
    let mut tmin = 0.0f64;
    let mut tmax = f64::INFINITY;
    for i in 0..3 {
        if dir[i].abs() <= 1e-12 {
            if origin[i] < bbox.min[i] || origin[i] > bbox.max[i] {
                return None;
            }
            continue;
        }
        let t1 = (bbox.min[i] - origin[i]) * inv_dir[i];
        let t2 = (bbox.max[i] - origin[i]) * inv_dir[i];
        let lo = t1.min(t2);
        let hi = t1.max(t2);
        tmin = tmin.max(lo);
        tmax = tmax.min(hi);
        if tmax < tmin {
            return None;
        }
    }
    if tmax >= 0.0 {
        Some(tmin.max(0.0))
    } else {
        None
    }
}

#[inline]
fn ray_triangle_t(origin: Vec3, dir: Vec3, v0: Vec3, v1: Vec3, v2: Vec3) -> Option<f64> {
    let e1 = sub(v1, v0);
    let e2 = sub(v2, v0);
    let pvec = cross(dir, e2);
    let det = dot(e1, pvec);
    if det.abs() < 1e-14 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = sub(origin, v0);
    let u = dot(tvec, pvec) * inv_det;
    if !(-1e-6..=1.0 + 1e-6).contains(&u) {
        return None;
    }
    let qvec = cross(tvec, e1);
    let v = dot(dir, qvec) * inv_det;
    if v < -1e-6 || u + v > 1.0 + 1e-6 {
        return None;
    }
    let t = dot(e2, qvec) * inv_det;
    if t > 0.0 {
        Some(t)
    } else {
        None
    }
}

#[inline]
fn segment_intersects_triangle(p0: Vec3, p1: Vec3, v0: Vec3, v1: Vec3, v2: Vec3) -> bool {
    let dir = sub(p1, p0);
    let e1 = sub(v1, v0);
    let e2 = sub(v2, v0);
    let pvec = cross(dir, e2);
    let det = dot(e1, pvec);
    if det.abs() < 1e-14 {
        return false;
    }
    let inv_det = 1.0 / det;
    let tvec = sub(p0, v0);
    let u = dot(tvec, pvec) * inv_det;
    if !(-1e-12..=1.0 + 1e-12).contains(&u) {
        return false;
    }
    let qvec = cross(tvec, e1);
    let v = dot(dir, qvec) * inv_det;
    if v < -1e-12 || u + v > 1.0 + 1e-12 {
        return false;
    }
    let t = dot(e2, qvec) * inv_det;
    (0.0..=1.0).contains(&t)
}

/// Strict non-coplanar triangle-triangle piercing test (Möller interval overlap
/// requiring both triangles to strictly straddle each other's plane by `> tol`
/// and the midpoint of the intersection segment to stay `> tol` from all edges).
fn tri_tri_strict_pierce(ta: &Triangle, tb: &Triangle, tol: f64) -> bool {
    if ta.area == 0.0 || tb.area == 0.0 {
        return false;
    }
    let da = [
        dot(sub(ta.v[0], tb.v[0]), tb.normal),
        dot(sub(ta.v[1], tb.v[0]), tb.normal),
        dot(sub(ta.v[2], tb.v[0]), tb.normal),
    ];
    let da_min = da[0].min(da[1]).min(da[2]);
    let da_max = da[0].max(da[1]).max(da[2]);
    if da_min >= -tol || da_max <= tol {
        return false;
    }

    let db = [
        dot(sub(tb.v[0], ta.v[0]), ta.normal),
        dot(sub(tb.v[1], ta.v[0]), ta.normal),
        dot(sub(tb.v[2], ta.v[0]), ta.normal),
    ];
    let db_min = db[0].min(db[1]).min(db[2]);
    let db_max = db[0].max(db[1]).max(db[2]);
    if db_min >= -tol || db_max <= tol {
        return false;
    }

    let line_dir = cross(ta.normal, tb.normal);
    if norm_sq(line_dir) < 1e-18 {
        return false;
    }
    let u = normalize(line_dir);

    let Some((a0, a1, p_a0)) = plane_cut_interval(&ta.v, &da, u) else {
        return false;
    };
    let Some((b0, b1, _)) = plane_cut_interval(&tb.v, &db, u) else {
        return false;
    };
    let ov_lo = a0.max(b0);
    let ov_hi = a1.min(b1);
    if ov_hi - ov_lo <= tol {
        return false;
    }

    // Check 3D midpoint of overlap segment on the plane-intersection line;
    // grazing rotated edges stay within `tol` of an edge of `ta` or `tb`.
    let mid_s = 0.5 * (ov_lo + ov_hi);
    let mid_3d = add(p_a0, scale(u, mid_s - a0));
    let tol_sq = tol * tol;
    for (i, j) in [(0, 1), (1, 2), (2, 0)] {
        if point_to_segment_dist_sq(mid_3d, ta.v[i], ta.v[j]) <= tol_sq
            || point_to_segment_dist_sq(mid_3d, tb.v[i], tb.v[j]) <= tol_sq
        {
            return false;
        }
    }
    true
}

#[inline]
fn point_to_segment_dist_sq(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = sub(b, a);
    let len_sq = norm_sq(ab);
    if len_sq <= 1e-24 {
        return norm_sq(sub(p, a));
    }
    let t = (dot(sub(p, a), ab) / len_sq).clamp(0.0, 1.0);
    norm_sq(sub(p, add(a, scale(ab, t))))
}

fn plane_cut_interval(v: &[Vec3; 3], d: &[f64; 3], axis: Vec3) -> Option<(f64, f64, Vec3)> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut lo_pt = [0.0; 3];
    let mut found = 0;

    for (i, j) in [(0, 1), (1, 2), (2, 0)] {
        let di = d[i];
        let dj = d[j];
        let pt = if di == 0.0 {
            Some(v[i])
        } else if (di < 0.0 && dj > 0.0) || (di > 0.0 && dj < 0.0) {
            let t = di / (di - dj);
            Some(add(v[i], scale(sub(v[j], v[i]), t)))
        } else {
            None
        };
        if let Some(pt) = pt {
            let p = dot(pt, axis);
            if p < lo {
                lo = p;
                lo_pt = pt;
            }
            hi = hi.max(p);
            found += 1;
        }
    }

    if found >= 2 {
        Some((lo, hi, lo_pt))
    } else {
        None
    }
}

/// Exact squared Euclidean distance between two 3D triangles.
fn tri_tri_dist_sq(ta: &Triangle, tb: &Triangle) -> f64 {
    if ta.area == 0.0 || tb.area == 0.0 {
        return f64::INFINITY;
    }
    let a = &ta.v;
    let b = &tb.v;

    // 1. Check edge-vs-triangle piercing (the only intersection case not caught by edge-edge / point-tri)
    for (i, j) in [(0, 1), (1, 2), (2, 0)] {
        if segment_intersects_triangle(a[i], a[j], b[0], b[1], b[2])
            || segment_intersects_triangle(b[i], b[j], a[0], a[1], a[2])
        {
            return 0.0;
        }
    }

    // 2. Minimum of 6 vertex-to-opposite-triangle distances and 9 edge-to-edge distances
    let mut best = f64::INFINITY;
    for i in 0..3 {
        best = best.min(point_to_triangle_dist_sq(a[i], b[0], b[1], b[2]));
        best = best.min(point_to_triangle_dist_sq(b[i], a[0], a[1], a[2]));
        if best == 0.0 {
            return 0.0;
        }
    }
    for (i0, i1) in [(0, 1), (1, 2), (2, 0)] {
        for (j0, j1) in [(0, 1), (1, 2), (2, 0)] {
            best = best.min(segment_to_segment_dist_sq(a[i0], a[i1], b[j0], b[j1]));
            if best == 0.0 {
                return 0.0;
            }
        }
    }
    best
}

/// Exact squared distance from point `p` to triangle `(a, b, c)` (Ericson, RTCD §5.1.5).
fn point_to_triangle_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return norm_sq(ap);
    }

    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return norm_sq(bp);
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let q = add(a, scale(ab, v));
        return norm_sq(sub(p, q));
    }

    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return norm_sq(cp);
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let q = add(a, scale(ac, w));
        return norm_sq(sub(p, q));
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let q = add(b, scale(sub(c, b), w));
        return norm_sq(sub(p, q));
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let q = add(a, add(scale(ab, v), scale(ac, w)));
    norm_sq(sub(p, q))
}

/// Exact squared distance between two 3D line segments `[p1, q1]` and `[p2, q2]` (Ericson, RTCD §5.1.9).
fn segment_to_segment_dist_sq(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> f64 {
    let d1 = sub(q1, p1);
    let d2 = sub(q2, p2);
    let r = sub(p1, p2);
    let a = dot(d1, d1);
    let e = dot(d2, d2);
    let f = dot(d2, r);
    const EPS: f64 = 1e-14;

    let (s, t) = if a <= EPS && e <= EPS {
        (0.0, 0.0)
    } else if a <= EPS {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = dot(d1, r);
        if e <= EPS {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = dot(d1, d2);
            let denom = a * e - b * b;
            let mut s = if denom != 0.0 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };

    let c1 = add(p1, scale(d1, s));
    let c2 = add(p2, scale(d2, t));
    norm_sq(sub(c1, c2))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stl::{build_mesh_from_f32_triangles, make_box_triangles};

    #[test]
    fn dfm_bed_contact_floating_and_overhang() {
        // Box sitting on Z=0: bottom 10x20=200 mm² is bed contact, 0 overhang
        let box_on_bed =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [10.0, 20.0, 5.0]));
        let dfm = compute_dfm(&box_on_bed);
        assert!(!dfm.floating_alert);
        assert!((dfm.bed_contact_area - 200.0).abs() < 1e-5);
        assert!(dfm.overhang_area.abs() < 1e-5);
        assert!(dfm.overhang_pct.abs() < 1e-5);

        // Floating box at Z=2.0 -> floating_alert = true, bed_contact_area still measured from z_min
        let floating =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 2.0], [10.0, 10.0, 12.0]));
        let dfm_f = compute_dfm(&floating);
        assert!(dfm_f.floating_alert);
        assert!((dfm_f.z_min - 2.0).abs() < 1e-5);
        assert!(
            (dfm_f.bed_contact_area - 100.0).abs() < 1e-5,
            "expected bed_contact_area=100.0 measured from z_min, got {}",
            dfm_f.bed_contact_area
        );

        // L-shape / stacked boxes where upper ledge overhangs at Z=5 (horizontal underside at Z=5)
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 5.0]);
        tris.extend(make_box_triangles([0.0, 0.0, 5.0], [20.0, 10.0, 10.0]));
        let mesh = build_mesh_from_f32_triangles(&tris);
        let dfm_oh = compute_dfm(&mesh);
        assert!(!dfm_oh.floating_alert);
        assert!((dfm_oh.bed_contact_area - 100.0).abs() < 1e-4);
        assert!(dfm_oh.overhang_area > 199.0); // underside of upper box is 200 mm² at z=5
        assert!(dfm_oh.overhang_pct > 10.0);
    }

    #[test]
    fn separated_parts_exact_clearance() {
        let a =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]));
        let b = build_mesh_from_f32_triangles(&make_box_triangles(
            [10.25, 0.0, 0.0],
            [20.25, 10.0, 10.0],
        ));
        let reports = analyze_all_part_pairs(&[("a".into(), a), ("b".into(), b)]);
        assert_eq!(reports.len(), 1);
        let r = &reports[0];
        assert!(!r.collision);
        assert!(!r.contained);
        assert!(!r.contact);
        assert!((r.clearance - 0.25).abs() < 1e-4, "got {}", r.clearance);
    }

    #[test]
    fn flush_contact_vs_volumetric_collision() {
        let a =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]));
        let flush = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 10.0],
            [10.0, 10.0, 20.0],
        ));
        let rep_flush =
            analyze_all_part_pairs(&[("base".into(), a.clone()), ("lid".into(), flush)]);
        assert!(
            !rep_flush[0].collision,
            "flush contact must not be collision"
        );
        assert!(rep_flush[0].contact);
        assert!(rep_flush[0].clearance.abs() < 1e-6);

        // Volumetric overlap (axis-aligned partial overlap)
        let overlap =
            build_mesh_from_f32_triangles(&make_box_triangles([5.0, 0.0, 0.0], [15.0, 10.0, 10.0]));
        let rep_col = analyze_all_part_pairs(&[("a".into(), a.clone()), ("b".into(), overlap)]);
        assert!(rep_col[0].collision, "overlapping boxes must be collision");
        assert!(rep_col[0].clearance.abs() < 1e-6);

        // Volumetric piercing (shifted in X, Y, Z)
        let pierce =
            build_mesh_from_f32_triangles(&make_box_triangles([5.0, 5.0, 5.0], [15.0, 15.0, 15.0]));
        let rep_pierce = analyze_all_part_pairs(&[("a".into(), a), ("b".into(), pierce)]);
        assert!(rep_pierce[0].collision);
    }

    #[test]
    fn nested_contained_part_detected() {
        let outer =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]));
        let inner =
            build_mesh_from_f32_triangles(&make_box_triangles([5.0, 5.0, 5.0], [15.0, 15.0, 15.0]));
        let rep = analyze_all_part_pairs(&[("outer".into(), outer), ("inner".into(), inner)]);
        assert!(rep[0].collision);
        assert!(rep[0].contained);
        assert!(rep[0].clearance.abs() < 1e-6);
    }

    #[test]
    fn multicomponent_containment_and_ultrathin_overlap() {
        // Multi-component part where first component is outside and second is nested inside
        let outer =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]));
        let mut multi_tris = make_box_triangles([-40.0, -40.0, 0.0], [-36.0, -36.0, 4.0]);
        multi_tris.extend(make_box_triangles([5.0, 5.0, 5.0], [9.0, 9.0, 9.0]));
        let multi = build_mesh_from_f32_triangles(&multi_tris);
        let rep = analyze_all_part_pairs(&[("outer".into(), outer), ("multi".into(), multi)]);
        assert!(rep[0].collision);
        assert!(rep[0].contained);

        // Identical ultra-thin overlapping plates (0.00018 mm)
        let plate_a = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 0.0],
            [20.0, 20.0, 0.00018],
        ));
        let plate_b = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 0.0],
            [20.0, 20.0, 0.00018],
        ));
        let rep_thin =
            analyze_all_part_pairs(&[("a".into(), plate_a.clone()), ("b".into(), plate_b)]);
        assert!(
            rep_thin[0].collision,
            "ultra-thin overlapping plates must collide"
        );

        // Flush ultra-thin plates must NOT collide
        let plate_flush = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 0.00018],
            [20.0, 20.0, 0.00036],
        ));
        let rep_flush = analyze_all_part_pairs(&[("a".into(), plate_a), ("b".into(), plate_flush)]);
        assert!(!rep_flush[0].collision);
        assert!(rep_flush[0].contact);
    }

    fn rotate_z_tris(
        tris: &[[[f32; 3]; 3]],
        angle_rad: f64,
        tx: f64,
        ty: f64,
    ) -> Vec<[[f32; 3]; 3]> {
        let (s, c) = angle_rad.sin_cos();
        tris.iter()
            .map(|tri| {
                tri.map(|p| {
                    let x = p[0] as f64;
                    let y = p[1] as f64;
                    [
                        (c * x - s * y + tx) as f32,
                        (s * x + c * y + ty) as f32,
                        p[2],
                    ]
                })
            })
            .collect()
    }

    #[test]
    fn crossed_skew_bars_edge_edge_clearance() {
        // Two perpendicular diagonal bars whose closest points lie strictly in the
        // interior of triangle edges (not at vertices or interior faces), catching
        // regressions if segment_to_segment_dist_sq were omitted.
        let bar_a_raw = rotate_z_tris(
            &make_box_triangles([-20.0, -1.0, 0.0], [20.0, 1.0, 2.0]),
            0.35,
            0.0,
            0.0,
        );
        let bar_b_raw = rotate_z_tris(
            &make_box_triangles([-20.0, -1.0, 2.75], [20.0, 1.0, 4.75]),
            -0.85,
            0.0,
            0.0,
        );
        let bar_a = build_mesh_from_f32_triangles(&bar_a_raw);
        let bar_b = build_mesh_from_f32_triangles(&bar_b_raw);
        let rep = analyze_all_part_pairs(&[("a".into(), bar_a), ("b".into(), bar_b)]);
        assert!(!rep[0].collision);
        assert!(
            (rep[0].clearance - 0.75).abs() < 1e-4,
            "expected exact skew edge-edge clearance 0.75, got {}",
            rep[0].clearance
        );
    }

    #[test]
    fn rotated_touching_parts_do_not_false_collide() {
        // Two 45°-rotated 10x10x10 cubes touching along a vertical edge at x=sqrt(50)
        // with f32 coordinate rounding.
        let half_diag = (50.0f64).sqrt();
        let a_raw = rotate_z_tris(
            &make_box_triangles([-5.0, -5.0, 0.0], [5.0, 5.0, 10.0]),
            std::f64::consts::FRAC_PI_4,
            0.0,
            0.0,
        );
        let b_raw = rotate_z_tris(
            &make_box_triangles([-5.0, -5.0, 0.0], [5.0, 5.0, 10.0]),
            std::f64::consts::FRAC_PI_4,
            2.0 * half_diag,
            0.0,
        );
        let a = build_mesh_from_f32_triangles(&a_raw);
        let b = build_mesh_from_f32_triangles(&b_raw);
        let rep = analyze_all_part_pairs(&[("a".into(), a), ("b".into(), b)]);
        assert!(
            !rep[0].collision,
            "touching rotated cubes must not false-collide: {:?}",
            rep[0]
        );
        assert!(rep[0].contact);

        // Also verify grazing rotated tetrahedron face-edge contact with ~5e-5 overlap
        // does not trigger tri_tri_strict_pierce.
        let ta = Triangle {
            v_idx: [0, 1, 2],
            v: [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 10.0, 0.0]],
            normal: [0.0, 0.0, 1.0],
            area: 50.0,
        };
        let tb = Triangle {
            v_idx: [3, 4, 5],
            // Edge from (2, -2, -1) to (8, 0.00012, 1) passes right through ta's edge y=0 at z=0
            v: [[2.0, -2.0, -1.0], [8.0, 0.00012, 1.0], [5.0, -5.0, 1.0]],
            normal: normalize([0.0, -1.0, 1.0]),
            area: 10.0,
        };
        assert!(
            !tri_tri_strict_pierce(&ta, &tb, PIERCE_TOL),
            "grazing edge within PIERCE_TOL must not trigger strict pierce"
        );
    }

    #[test]
    fn randomized_bvh_matches_bruteforce_min_distance() {
        let mut seed = 0x1234_5678_9abc_def0u64;
        let mut next_f32 = |lo: f64, hi: f64| -> f32 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            let u = ((seed >> 11) as f64) / ((1u64 << 53) as f64);
            (lo + u * (hi - lo)) as f32
        };

        for _ in 0..12 {
            let mut tris_a = Vec::new();
            let mut tris_b = Vec::new();
            for i in 0..8 {
                let x = i as f32 * 6.0;
                tris_a.extend(make_box_triangles(
                    [
                        x + next_f32(0.0, 1.5),
                        next_f32(0.0, 5.0),
                        next_f32(0.0, 5.0),
                    ],
                    [
                        x + 3.0 + next_f32(0.0, 1.5),
                        7.0 + next_f32(0.0, 3.0),
                        7.0 + next_f32(0.0, 3.0),
                    ],
                ));
                tris_b.extend(make_box_triangles(
                    [
                        x + next_f32(0.0, 1.5),
                        14.0 + next_f32(0.0, 5.0),
                        next_f32(0.0, 5.0),
                    ],
                    [
                        x + 3.0 + next_f32(0.0, 1.5),
                        21.0 + next_f32(0.0, 3.0),
                        7.0 + next_f32(0.0, 3.0),
                    ],
                ));
            }
            let mesh_a = build_mesh_from_f32_triangles(&rotate_z_tris(&tris_a, 0.4, 0.0, 0.0));
            let mesh_b = build_mesh_from_f32_triangles(&rotate_z_tris(&tris_b, -0.3, 1.0, 2.0));
            let bvh_a = Bvh::build(&mesh_a);
            let bvh_b = Bvh::build(&mesh_b);
            let bvh_dist = bvh_a.min_distance(&mesh_a, &bvh_b, &mesh_b);

            let mut brute_sq = f64::INFINITY;
            for ta in &mesh_a.triangles {
                for tb in &mesh_b.triangles {
                    brute_sq = brute_sq.min(tri_tri_dist_sq(ta, tb));
                }
            }
            let brute_dist = brute_sq.sqrt();
            assert!(
                (bvh_dist - brute_dist).abs() < 1e-9,
                "BVH {bvh_dist} != brute {brute_dist}"
            );
        }
    }

    #[test]
    fn motion_sweep_clears_recess_and_catches_midstroke_collision() {
        let keycap = build_mesh_from_f32_triangles(&make_box_triangles(
            [2.0, 2.0, 10.0],
            [12.0, 12.0, 18.0],
        ));
        let floor_deep =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [14.0, 14.0, 5.5]));
        let floor_shallow =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [14.0, 14.0, 7.5]));

        let spec = MoveSpec {
            part: "keycap".to_string(),
            translate: [0.0, 0.0, -4.0],
            rotate_deg: [0.0, 0.0, 0.0],
            origin: None,
            steps: 4,
        };

        // 1. Deep recess: clears with 0.50 mm at step 4/4
        let rep_clear = analyze_motion_sweep(
            &[
                ("keycap".into(), keycap.clone()),
                ("recess".into(), floor_deep),
            ],
            &spec,
        )
        .expect("sweep clear");
        assert!(!rep_clear.collision);
        assert_eq!(rep_clear.worst_step, 4);
        assert!((rep_clear.min_clearance - 0.5).abs() < 1e-4);
        assert!(rep_clear.format_summary().contains("min_clearance=0.50 mm"));

        // 2. Shallow recess (z_max=7.5): at step 3/4, keycap z_min=10 - 3 = 7.0 < 7.5 -> collision at step 3/4
        let rep_hit = analyze_motion_sweep(
            &[
                ("keycap".into(), keycap.clone()),
                ("recess".into(), floor_shallow),
            ],
            &spec,
        )
        .expect("sweep hit");
        assert!(rep_hit.collision);
        assert_eq!(rep_hit.worst_step, 3);
        assert!(rep_hit
            .format_summary()
            .contains("collision=1 vs recess at step 3/4"));

        // 3. Missing part returns error
        let missing = MoveSpec {
            part: "nonexistent".to_string(),
            ..spec
        };
        assert!(analyze_motion_sweep(&[("keycap".into(), keycap)], &missing).is_err());
    }

    #[test]
    fn dfm_min_wall_max_bridge_and_orientation_hint() {
        // 1. Thin wall (0.5 mm plate) vs 1.0 mm plate
        let wall_1mm =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [20.0, 20.0, 1.0]));
        let bvh_1 = Bvh::build(&wall_1mm);
        let d1 = compute_part_dfm(&wall_1mm, &bvh_1);
        assert!((d1.min_wall.unwrap() - 1.0).abs() < 1e-3);

        let wall_05mm =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [20.0, 20.0, 0.5]));
        let bvh_05 = Bvh::build(&wall_05mm);
        let d05 = compute_part_dfm(&wall_05mm, &bvh_05);
        assert!((d05.min_wall.unwrap() - 0.5).abs() < 1e-3);

        // 2. Horizontal bridge spanning 12 mm (two pillars + top bar above z=0)
        let mut arch_tris = Vec::new();
        arch_tris.extend(make_box_triangles([0.0, 0.0, 0.0], [4.0, 20.0, 10.0]));
        arch_tris.extend(make_box_triangles([16.0, 0.0, 0.0], [20.0, 20.0, 10.0]));
        // Bridge ceiling from x=4..16, y=0..20, z=8..10 -> 12x20 underside at z=8
        arch_tris.extend(make_box_triangles([4.0, 0.0, 8.0], [16.0, 20.0, 10.0]));
        let arch = build_mesh_from_f32_triangles(&arch_tris);
        let bvh_arch = Bvh::build(&arch);
        let d_arch = compute_part_dfm(&arch, &bvh_arch);
        assert!(
            (d_arch.max_bridge - 12.0).abs() < 0.2,
            "expected ~12 mm bridge span, got {}",
            d_arch.max_bridge
        );

        // 3. Upside-down T-cap: narrow stem on bed (4x4 at z=0..5), wide flange on top (20x20 at z=5..8)
        // Underside of flange has ~384 mm² overhang; flipped 180° (+Z down) has 0% overhang!
        let mut cap_tris = Vec::new();
        cap_tris.extend(make_box_triangles([8.0, 8.0, 0.0], [12.0, 12.0, 5.0]));
        cap_tris.extend(make_box_triangles([0.0, 0.0, 5.0], [20.0, 20.0, 8.0]));
        let cap = build_mesh_from_f32_triangles(&cap_tris);
        let bvh_cap = Bvh::build(&cap);
        let d_cap = compute_part_dfm(&cap, &bvh_cap);
        let hint = d_cap.orientation_hint.expect("expected flip-180 hint");
        assert!(
            hint.label.contains("180"),
            "expected 180° flip hint, got {}",
            hint.label
        );
        assert!(
            hint.overhang_pct < 3.0,
            "expected near-zero overhang, got {}",
            hint.overhang_pct
        );
    }

    #[test]
    fn max_bridge_hollow_perimeter_ring_reports_strip_width_not_outer_span() {
        // Construct a 100x70 mm hollow rectangular ring at z=1.0 (above z_min=0)
        // with a 2.0 mm wide downward-facing perimeter strip (analogous to a bottom
        // fillet skirt or thin stepped flange). Outer minor axis is 70 mm, but the
        // true suspended strip width is only ~2 mm (up to 2*sqrt(2) at miter corners).
        let mut tris = Vec::new();
        // Base pad on bed (z=0..1) so z_min=0
        tris.extend(make_box_triangles([-48.0, -33.0, 0.0], [48.0, 33.0, 1.0]));

        let outer = [
            [-50.0f32, -35.0, 1.0],
            [50.0, -35.0, 1.0],
            [50.0, 35.0, 1.0],
            [-50.0, 35.0, 1.0],
        ];
        let inner = [
            [-48.0f32, -33.0, 1.0],
            [48.0, -33.0, 1.0],
            [48.0, 33.0, 1.0],
            [-48.0, 33.0, 1.0],
        ];
        for i in 0..4 {
            let j = (i + 1) % 4;
            // Downward-facing (-Z normal) quad split into 2 triangles
            tris.push([outer[i], inner[i], inner[j]]);
            tris.push([outer[i], inner[j], outer[j]]);
        }
        let mesh = build_mesh_from_f32_triangles(&tris);
        let d = compute_dfm(&mesh);
        assert!(
            d.max_bridge > 1.5 && d.max_bridge < 4.0,
            "expected ~2-2.8 mm strip width, not 70 mm outer span; got {}",
            d.max_bridge
        );
    }

    #[test]
    fn thin_subfeature_overlap_inside_large_aabb_detects_collision() {
        // C6: Two parts whose full AABBs both span [0..20]^3 (overlap_box min_extent = 20)
        // share an identical 0.0005^3 mm overlapping sub-feature at [10,10,10].
        let mut tris_a = make_box_triangles([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]);
        tris_a.extend(make_box_triangles([18.0, 18.0, 18.0], [20.0, 20.0, 20.0]));
        tris_a.extend(make_box_triangles(
            [10.0, 10.0, 10.0],
            [10.0005, 10.0005, 10.0005],
        ));

        let mut tris_b = make_box_triangles([0.0, 18.0, 0.0], [2.0, 20.0, 2.0]);
        tris_b.extend(make_box_triangles([18.0, 0.0, 18.0], [20.0, 2.0, 20.0]));
        tris_b.extend(make_box_triangles(
            [10.0, 10.0, 10.0],
            [10.0005, 10.0005, 10.0005],
        ));

        let a = build_mesh_from_f32_triangles(&tris_a);
        let b = build_mesh_from_f32_triangles(&tris_b);
        let rep = analyze_all_part_pairs(&[("a".into(), a), ("b".into(), b)]);
        assert!(
            rep[0].collision,
            "overlapping thin sub-feature inside large AABB must collide: {:?}",
            rep[0]
        );

        // C7: Overlapping micro-scale 5e-7 mm cubes must also detect collision
        let micro_a =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [5e-7, 5e-7, 5e-7]));
        let micro_b =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [5e-7, 5e-7, 5e-7]));
        let rep_micro = analyze_all_part_pairs(&[("a".into(), micro_a), ("b".into(), micro_b)]);
        assert!(
            rep_micro[0].collision,
            "overlapping micro-scale cubes must collide: {:?}",
            rep_micro[0]
        );
    }
}
