//! Pure-Rust axis-aligned STL cross-section slicer, contour/hole/area analysis,
//! content-hash mesh cache, 800x600 per-part colored PNG renderer, and CLI SVG exporter.

use std::collections::HashMap;
use std::sync::Mutex;

use crate::export::escape_xml;
use crate::render::{
    draw_line, draw_rect_filled, draw_text, encode_rgb_png, format_scale_mm, nice_scale_mm,
    part_color,
};
use crate::stl::{FastHashMap, Mesh};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionAxis {
    X,
    Y,
    Z,
}

impl SectionAxis {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "x" => Ok(Self::X),
            "y" => Ok(Self::Y),
            "z" => Ok(Self::Z),
            other => Err(format!(
                "Invalid section axis '{other}': expected 'x', 'y', or 'z'"
            )),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
        }
    }

    pub fn axis_idx(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }

    /// Returns `(u_idx, v_idx)` matching SPEC.md:
    /// - Z: (u=+X, v=+Y)
    /// - Y: (u=+X, v=+Z)
    /// - X: (u=+Y, v=+Z)
    pub fn uv_indices(self) -> (usize, usize) {
        match self {
            Self::Z => (0, 1),
            Self::Y => (0, 2),
            Self::X => (1, 2),
        }
    }

    pub fn uv_labels(self) -> (&'static str, &'static str) {
        match self {
            Self::Z => ("X", "Y"),
            Self::Y => ("X", "Z"),
            Self::X => ("Y", "Z"),
        }
    }
}

#[derive(Debug, Clone)]
pub struct SliceLoop {
    pub points: Vec<[f64; 2]>,
    pub closed: bool,
}

#[derive(Debug, Clone)]
pub struct PartSlice {
    pub name: String,
    pub loops: Vec<SliceLoop>,
    pub outer_count: usize,
    pub hole_count: usize,
    pub open_chains: usize,
    pub area: f64,
    pub bbox_2d: Option<([f64; 2], [f64; 2])>,
}

#[derive(Debug, Clone)]
pub struct SectionResult {
    pub axis: SectionAxis,
    pub offset: f64,
    pub empty: bool,
    pub within_range: bool,
    pub axis_range: (f64, f64),
    pub parts: Vec<PartSlice>,
    pub total_outer: usize,
    pub total_holes: usize,
    pub total_open_chains: usize,
    pub total_area: f64,
    pub bbox_2d: Option<([f64; 2], [f64; 2])>,
    pub part_colors: HashMap<String, [u8; 3]>,
}

impl SectionResult {
    pub fn format_summary(&self) -> String {
        let (u_lbl, v_lbl) = self.axis.uv_labels();
        if self.empty {
            if self.within_range {
                return format!(
                    "EMPTY_SLICE: plane {}={:.2} mm is tangent or degenerate (no finite-area contour; valid {} range: [{:.2}..{:.2}] mm)",
                    self.axis.label(),
                    self.offset,
                    self.axis.label(),
                    self.axis_range.0,
                    self.axis_range.1
                );
            }
            return format!(
                "EMPTY_SLICE: plane {}={:.2} mm misses mesh (valid {} range: [{:.2}..{:.2}] mm)",
                self.axis.label(),
                self.offset,
                self.axis.label(),
                self.axis_range.0,
                self.axis_range.1
            );
        }
        let mut lines = Vec::new();
        let area_str =
            if self.total_open_chains > 0 && self.total_outer == 0 && self.total_holes == 0 {
                "n/a (open)".to_string()
            } else {
                format!("{:.2} mm²", self.total_area)
            };
        let open_str = if self.total_open_chains > 0 {
            format!(" open_chains={}", self.total_open_chains)
        } else {
            String::new()
        };
        lines.push(format!(
            "SECTION: {}={:.2} mm (axes {}-{}) | contours={} holes={}{open_str} | area={area_str}",
            self.axis.label(),
            self.offset,
            u_lbl,
            v_lbl,
            self.total_outer,
            self.total_holes
        ));
        if let Some((min, max)) = self.bbox_2d {
            lines.push(format!(
                "BBOX_2D: {}=[{:.2}..{:.2}] ({:.2} mm) x {}=[{:.2}..{:.2}] ({:.2} mm)",
                u_lbl,
                min[0],
                max[0],
                max[0] - min[0],
                v_lbl,
                min[1],
                max[1],
                max[1] - min[1]
            ));
        }
        let multi_part = self.parts.len() > 1
            || self.parts.first().map(|p| p.name.as_str()) != Some("model");
        if let Some(loops_line) = format_loop_summaries(&self.parts, multi_part) {
            lines.push(loops_line);
        }
        if multi_part {
            let mut spans = Vec::new();
            for p in &self.parts {
                if let Some((mn, mx)) = p.bbox_2d {
                    let p_area = if p.open_chains > 0 && p.outer_count == 0 && p.hole_count == 0 {
                        "area=n/a (open)".to_string()
                    } else {
                        format!("area={:.1} mm²", p.area)
                    };
                    spans.push(format!(
                        "{}: {p_area} ({}=[{:.1}..{:.1}], {}=[{:.1}..{:.1}])",
                        p.name, u_lbl, mn[0], mx[0], v_lbl, mn[1], mx[1]
                    ));
                } else {
                    spans.push(format!("{}: empty", p.name));
                }
            }
            lines.push(format!("PARTS:   {}", spans.join(" | ")));
        }
        if self.total_open_chains > 0 {
            lines.push(format!(
                "WARN:    mesh slice has {} unclosed/open chain(s); area omits open chains",
                self.total_open_chains
            ));
        }
        lines.join("\n")
    }
}

fn fmt_compact_mm(v: f64) -> String {
    let v = if v.abs() < 0.005 { 0.0 } else { v };
    let s = format!("{v:.2}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed == "-0" {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}

fn format_loop_summaries(parts: &[PartSlice], multi_part: bool) -> Option<String> {
    const MAX_REPORTED_LOOPS: usize = 12;

    struct LoopInfo<'a> {
        part: &'a str,
        is_hole: bool,
        abs_area: f64,
        cu: f64,
        cv: f64,
        w: f64,
        h: f64,
        circular_d: Option<f64>,
    }

    let mut infos: Vec<LoopInfo<'_>> = Vec::new();
    for p in parts {
        for lp in &p.loops {
            if !lp.closed || lp.points.len() < 3 {
                continue;
            }
            let signed_area = polygon_signed_area(&lp.points);
            let abs_area = signed_area.abs();
            if abs_area < 1e-6 {
                continue;
            }
            let mut mn = [f64::INFINITY; 2];
            let mut mx = [f64::NEG_INFINITY; 2];
            for pt in &lp.points {
                mn[0] = mn[0].min(pt[0]);
                mn[1] = mn[1].min(pt[1]);
                mx[0] = mx[0].max(pt[0]);
                mx[1] = mx[1].max(pt[1]);
            }
            let w = mx[0] - mn[0];
            let h = mx[1] - mn[1];
            let cu = 0.5 * (mn[0] + mx[0]);
            let cv = 0.5 * (mn[1] + mx[1]);
            let circular_d = if w > 0.0 && h > 0.0 {
                let aspect_err = (w - h).abs() / w.max(h);
                let d = 0.5 * (w + h);
                let circle_area = std::f64::consts::FRAC_PI_4 * d * d;
                let area_err = (abs_area - circle_area).abs() / circle_area;
                if aspect_err < 0.03 && area_err < 0.05 {
                    Some(d)
                } else {
                    None
                }
            } else {
                None
            };
            infos.push(LoopInfo {
                part: p.name.as_str(),
                is_hole: signed_area < 0.0,
                abs_area,
                cu,
                cv,
                w,
                h,
                circular_d,
            });
        }
    }

    if infos.is_empty() {
        return None;
    }

    // Outers first then holes; within each group, largest area first, then (u, v) order.
    infos.sort_by(|a, b| {
        a.is_hole
            .cmp(&b.is_hole)
            .then_with(|| {
                let area_diff = (a.abs_area - b.abs_area).abs();
                let area_scale = a.abs_area.max(b.abs_area).max(1.0);
                if area_diff / area_scale > 0.02 {
                    b.abs_area.total_cmp(&a.abs_area)
                } else {
                    a.cu.total_cmp(&b.cu).then_with(|| a.cv.total_cmp(&b.cv))
                }
            })
    });

    let total = infos.len();
    let mut entries: Vec<String> = infos
        .iter()
        .take(MAX_REPORTED_LOOPS)
        .map(|info| {
            let kind = if info.is_hole { "hole" } else { "outer" };
            let dim = if let Some(d) = info.circular_d {
                format!("Ø{}", fmt_compact_mm(d))
            } else {
                format!("{}x{}", fmt_compact_mm(info.w), fmt_compact_mm(info.h))
            };
            let prefix = if multi_part {
                format!("{}:", info.part)
            } else {
                String::new()
            };
            format!(
                "{prefix}{kind}({},{},{dim})",
                fmt_compact_mm(info.cu),
                fmt_compact_mm(info.cv)
            )
        })
        .collect();

    if total > MAX_REPORTED_LOOPS {
        entries.push(format!("(+{} more)", total - MAX_REPORTED_LOOPS));
    }

    Some(format!("LOOPS:   {}", entries.join(" | ")))
}

/// Content-hash mesh cache so `eval` followed by `section` avoids re-running OpenSCAD.
#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct CachedBuild {
    pub hash: u64,
    pub parts: Vec<(String, Mesh)>,
    pub part_colors: HashMap<String, [u8; 3]>,
}

#[allow(dead_code)]
pub struct MeshCache {
    inner: Mutex<Option<CachedBuild>>,
}

impl Default for MeshCache {
    fn default() -> Self {
        Self::new()
    }
}

#[allow(dead_code)]
impl MeshCache {
    pub fn new() -> Self {
        Self {
            inner: Mutex::new(None),
        }
    }

    pub fn get(&self, hash: u64) -> Option<CachedBuild> {
        let guard = self.inner.lock().ok()?;
        guard.as_ref().filter(|b| b.hash == hash).cloned()
    }

    pub fn put(&self, build: CachedBuild) {
        if let Ok(mut guard) = self.inner.lock() {
            *guard = Some(build);
        }
    }
}

/// FNV-1a 64-bit hash for content-based mesh caching.
pub fn content_hash(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

#[inline]
fn boundary_tol(bound: f64) -> f64 {
    (bound.abs() * 4.0 * f32::EPSILON as f64).max(1e-6)
}

#[cfg_attr(not(test), allow(dead_code))]
pub fn slice_parts(parts: &[(String, Mesh)], axis: SectionAxis, offset: f64) -> SectionResult {
    slice_parts_with_colors(parts, axis, offset, &HashMap::new())
}

pub fn slice_parts_with_colors(
    parts: &[(String, Mesh)],
    axis: SectionAxis,
    offset: f64,
    part_colors: &HashMap<String, [u8; 3]>,
) -> SectionResult {
    let a_idx = axis.axis_idx();
    let mut range_min = f64::INFINITY;
    let mut range_max = f64::NEG_INFINITY;
    let mut has_valid_bbox = false;
    for (_, mesh) in parts {
        if mesh.bbox.is_valid() {
            has_valid_bbox = true;
            range_min = range_min.min(mesh.bbox.min[a_idx]);
            range_max = range_max.max(mesh.bbox.max[a_idx]);
        }
    }
    if !range_min.is_finite() {
        range_min = 0.0;
        range_max = 0.0;
    }
    let within_range = has_valid_bbox
        && offset >= range_min - boundary_tol(range_min)
        && offset <= range_max + boundary_tol(range_max);

    let mut part_slices = Vec::with_capacity(parts.len());
    let mut total_outer = 0usize;
    let mut total_holes = 0usize;
    let mut total_open_chains = 0usize;
    let mut total_area = 0.0f64;
    let mut global_min = [f64::INFINITY; 2];
    let mut global_max = [f64::NEG_INFINITY; 2];

    for (name, mesh) in parts {
        let ps = slice_single_mesh(name, mesh, axis, offset);
        total_outer += ps.outer_count;
        total_holes += ps.hole_count;
        total_open_chains += ps.open_chains;
        total_area += ps.area;
        if let Some((mn, mx)) = ps.bbox_2d {
            global_min[0] = global_min[0].min(mn[0]);
            global_min[1] = global_min[1].min(mn[1]);
            global_max[0] = global_max[0].max(mx[0]);
            global_max[1] = global_max[1].max(mx[1]);
        }
        part_slices.push(ps);
    }

    let empty = total_outer == 0 && total_holes == 0 && total_open_chains == 0;
    let bbox_2d = if !empty && global_min[0].is_finite() {
        Some((global_min, global_max))
    } else {
        None
    };

    SectionResult {
        axis,
        offset,
        empty,
        within_range,
        axis_range: (range_min, range_max),
        parts: part_slices,
        total_outer,
        total_holes,
        total_open_chains,
        total_area,
        bbox_2d,
        part_colors: part_colors.clone(),
    }
}

pub fn slice_single_mesh(name: &str, mesh: &Mesh, axis: SectionAxis, offset: f64) -> PartSlice {
    let a_idx = axis.axis_idx();
    let (u_idx, v_idx) = axis.uv_indices();

    let min_b = mesh.bbox.min[a_idx];
    let max_b = mesh.bbox.max[a_idx];
    let tol_min = boundary_tol(min_b);
    let tol_max = boundary_tol(max_b);

    if !mesh.bbox.is_valid() || offset < min_b - tol_min || offset > max_b + tol_max {
        return PartSlice {
            name: name.to_string(),
            loops: Vec::new(),
            outer_count: 0,
            hole_count: 0,
            open_chains: 0,
            area: 0.0,
            bbox_2d: None,
        };
    }

    // Make boundary slices at min and max symmetric by nudging inward using f32-aware tolerance
    let span_a = max_b - min_b;
    let effective_offset = if span_a > 1e-5 {
        if (offset - min_b).abs() <= tol_min {
            (min_b + 2.0 * tol_min).min(min_b + 0.25 * span_a)
        } else if (offset - max_b).abs() <= tol_max {
            (max_b - 2.0 * tol_max).max(max_b - 0.25 * span_a)
        } else {
            offset
        }
    } else {
        offset
    };

    let mut segments: Vec<([f64; 2], [f64; 2])> = Vec::new();
    // Right-handed (u, v, a) axes: Z -> (X, Y, Z) [+1], X -> (Y, Z, X) [+1];
    // Y -> (X, Z, Y) is left-handed [-1], so flip topological segment direction.
    let flip_dir = matches!(axis, SectionAxis::Y);

    for tri in &mesh.triangles {
        if tri.area == 0.0 {
            continue;
        }
        // Exact symbolic half-space classification (`raw >= 0.0` vs `raw < 0.0`):
        // avoids arbitrary vertex perturbation and guarantees closed, consistently
        // oriented loops on every watertight mesh, even on symmetry planes (e.g. Y=0).
        let raw = [
            tri.v[0][a_idx] - effective_offset,
            tri.v[1][a_idx] - effective_offset,
            tri.v[2][a_idx] - effective_offset,
        ];
        let pos = [raw[0] >= 0.0, raw[1] >= 0.0, raw[2] >= 0.0];
        let pos_count = usize::from(pos[0]) + usize::from(pos[1]) + usize::from(pos[2]);
        if pos_count == 0 || pos_count == 3 {
            continue;
        }

        let mut p_enter = None; // false -> true crossing
        let mut p_exit = None; // true -> false crossing
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            if pos[i] != pos[j] {
                // Canonical edge order (neg -> pos) so adjacent triangles compute
                // bit-identical intersection coordinates on shared edges.
                let (ni, pi) = if !pos[i] { (i, j) } else { (j, i) };
                let denom = raw[ni] - raw[pi];
                let t = if denom.abs() > 0.0 {
                    (raw[ni] / denom).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let u = tri.v[ni][u_idx] + t * (tri.v[pi][u_idx] - tri.v[ni][u_idx]);
                let v = tri.v[ni][v_idx] + t * (tri.v[pi][v_idx] - tri.v[ni][v_idx]);
                if !pos[i] {
                    p_enter = Some([u, v]);
                } else {
                    p_exit = Some([u, v]);
                }
            }
        }
        let (Some(pe), Some(px)) = (p_enter, p_exit) else {
            continue;
        };

        // For right-handed (u, v, a), (exit -> enter) puts solid interior on LEFT (CCW outer).
        let (p1, p2) = if flip_dir { (pe, px) } else { (px, pe) };
        let du = p2[0] - p1[0];
        let dv = p2[1] - p1[1];
        if du * du + dv * dv < 1e-20 {
            continue;
        }
        segments.push((p1, p2));
    }

    let raw_loops = chain_segments(&segments);
    let mut loops = Vec::new();
    let mut outer_count = 0usize;
    let mut hole_count = 0usize;
    let mut open_chains = 0usize;
    let mut signed_sum = 0.0f64;
    let mut mn = [f64::INFINITY; 2];
    let mut mx = [f64::NEG_INFINITY; 2];

    for (pts, closed) in raw_loops {
        if closed {
            if pts.len() < 3 {
                continue;
            }
            let signed_area = polygon_signed_area(&pts);
            if signed_area.abs() < 1e-6 {
                continue;
            }
            let is_hole = signed_area < 0.0;
            if is_hole {
                hole_count += 1;
            } else {
                outer_count += 1;
            }
            signed_sum += signed_area;
        } else {
            if pts.len() < 2 {
                continue;
            }
            open_chains += 1;
        }
        for p in &pts {
            mn[0] = mn[0].min(p[0]);
            mn[1] = mn[1].min(p[1]);
            mx[0] = mx[0].max(p[0]);
            mx[1] = mx[1].max(p[1]);
        }
        loops.push(SliceLoop {
            points: pts,
            closed,
        });
    }

    let bbox_2d = if !loops.is_empty() && mn[0].is_finite() {
        Some((mn, mx))
    } else {
        None
    };

    PartSlice {
        name: name.to_string(),
        loops,
        outer_count,
        hole_count,
        open_chains,
        area: signed_sum.max(0.0),
        bbox_2d,
    }
}

fn find_adjacent_segment(
    pt: [f64; 2],
    segments: &[([f64; 2], [f64; 2])],
    map: &FastHashMap<(i64, i64), Vec<usize>>,
    used: &[bool],
    match_start: bool,
    grid: f64,
) -> Option<usize> {
    let (qx, qy) = quant(pt, grid);
    let mut best: Option<(usize, f64)> = None;
    for dx in -1..=1 {
        for dy in -1..=1 {
            if let Some(bucket) = map.get(&(qx.saturating_add(dx), qy.saturating_add(dy))) {
                for &cand in bucket {
                    if used[cand] {
                        continue;
                    }
                    let endpoint = if match_start {
                        segments[cand].0
                    } else {
                        segments[cand].1
                    };
                    let d2 = dist_sq_2d(pt, endpoint);
                    if d2 < 1e-6 && best.map(|(_, bd)| d2 < bd).unwrap_or(true) {
                        best = Some((cand, d2));
                    }
                }
            }
        }
    }
    if best.is_none() {
        for (cand, &(s, e)) in segments.iter().enumerate() {
            if used[cand] {
                continue;
            }
            let endpoint = if match_start { s } else { e };
            let d2 = dist_sq_2d(pt, endpoint);
            if d2 < 1e-4 && best.map(|(_, bd)| d2 < bd).unwrap_or(true) {
                best = Some((cand, d2));
            }
        }
    }
    best.map(|(idx, _)| idx)
}

fn chain_segments(segments: &[([f64; 2], [f64; 2])]) -> Vec<(Vec<[f64; 2]>, bool)> {
    if segments.is_empty() {
        return Vec::new();
    }
    const GRID: f64 = 1e4; // 0.0001 mm bucket size
    let mut start_map: FastHashMap<(i64, i64), Vec<usize>> =
        FastHashMap::with_capacity_and_hasher(segments.len(), Default::default());
    let mut end_map: FastHashMap<(i64, i64), Vec<usize>> =
        FastHashMap::with_capacity_and_hasher(segments.len(), Default::default());
    for (idx, &(p1, p2)) in segments.iter().enumerate() {
        start_map.entry(quant(p1, GRID)).or_default().push(idx);
        end_map.entry(quant(p2, GRID)).or_default().push(idx);
    }

    let mut used = vec![false; segments.len()];
    let mut chains = Vec::new();

    for start_idx in 0..segments.len() {
        if used[start_idx] {
            continue;
        }
        used[start_idx] = true;
        let (first_pt, mut cur_end) = segments[start_idx];
        let mut poly = vec![first_pt];
        let mut closed = false;

        loop {
            if poly.len() >= 3 && dist_sq_2d(cur_end, first_pt) < 1e-8 {
                closed = true;
                break;
            }
            poly.push(cur_end);

            if let Some(next_idx) =
                find_adjacent_segment(cur_end, segments, &start_map, &used, true, GRID)
            {
                used[next_idx] = true;
                cur_end = segments[next_idx].1;
            } else {
                if poly.len() >= 3 && dist_sq_2d(cur_end, first_pt) < 1e-4 {
                    closed = true;
                }
                break;
            }
        }

        if !closed {
            // Extend backwards from `poly[0]` so disconnected open segments merge cleanly
            let mut prefix_rev = Vec::new();
            let mut cur_start = poly[0];
            while let Some(prev_idx) =
                find_adjacent_segment(cur_start, segments, &end_map, &used, false, GRID)
            {
                used[prev_idx] = true;
                cur_start = segments[prev_idx].0;
                if poly.len() + prefix_rev.len() >= 3 && dist_sq_2d(cur_start, cur_end) < 1e-4 {
                    closed = true;
                    break;
                }
                prefix_rev.push(cur_start);
            }
            if !prefix_rev.is_empty() {
                prefix_rev.reverse();
                prefix_rev.extend(poly);
                poly = prefix_rev;
            }
        }

        if (closed && poly.len() >= 3) || (!closed && poly.len() >= 2) {
            chains.push((poly, closed));
        }
    }

    chains
}

#[inline]
fn quant(p: [f64; 2], scale: f64) -> (i64, i64) {
    ((p[0] * scale).round() as i64, (p[1] * scale).round() as i64)
}

#[inline]
fn dist_sq_2d(a: [f64; 2], b: [f64; 2]) -> f64 {
    let du = a[0] - b[0];
    let dv = a[1] - b[1];
    du * du + dv * dv
}

fn polygon_signed_area(pts: &[[f64; 2]]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum
}

/// Render an 800x600 per-part colored 2D cross-section PNG.
pub fn render_section_png(result: &SectionResult) -> Result<Vec<u8>, String> {
    const W: usize = 800;
    const H: usize = 600;
    const BG: [u8; 3] = [247, 248, 250];
    let mut buf = vec![0u8; W * H * 3];
    for px in buf.as_chunks_mut::<3>().0 {
        *px = BG;
    }

    let (u_lbl, v_lbl) = result.axis.uv_labels();
    let header = format!(
        "SECTION {}={:.2}MM ({}-{})",
        result.axis.label(),
        result.offset,
        u_lbl,
        v_lbl
    );
    draw_text(&mut buf, W, H, 14, 12, &header, [35, 42, 54], 2);

    if result.empty {
        let msg = if result.within_range {
            format!(
                "TANGENT/DEGENERATE SLICE (RANGE {:.1}..{:.1}MM)",
                result.axis_range.0, result.axis_range.1
            )
        } else {
            format!(
                "EMPTY SLICE (RANGE {:.1}..{:.1}MM)",
                result.axis_range.0, result.axis_range.1
            )
        };
        draw_text(&mut buf, W, H, 14, H as i32 / 2, &msg, [180, 45, 55], 2);
        return encode_rgb_png(W as u32, H as u32, &buf);
    }

    let (mn, mx) = result.bbox_2d.unwrap_or(([0.0, 0.0], [1.0, 1.0]));
    let span_u = (mx[0] - mn[0]).max(1e-3);
    let span_v = (mx[1] - mn[1]).max(1e-3);
    let margin_l = 52.0;
    let margin_r = 28.0;
    let margin_t = 44.0;
    let margin_b = 54.0;
    let plot_w = W as f64 - margin_l - margin_r;
    let plot_h = H as f64 - margin_t - margin_b;
    let scale = (plot_w / span_u).min(plot_h / span_v) * 0.88;
    let cu = 0.5 * (mn[0] + mx[0]);
    let cv = 0.5 * (mn[1] + mx[1]);
    let cx = margin_l + 0.5 * plot_w;
    let cy = margin_t + 0.5 * plot_h;

    let to_px = |u: f64, v: f64| -> (f64, f64) { (cx + (u - cu) * scale, cy - (v - cv) * scale) };

    // Subtle millimeter grid
    let grid_step = nice_scale_mm(span_u.max(span_v) / 6.0);
    let u_start = ((mn[0] - span_u * 0.2) / grid_step).floor() * grid_step;
    let u_end = ((mx[0] + span_u * 0.2) / grid_step).ceil() * grid_step;
    let mut u = u_start;
    for _ in 0..256 {
        if u > u_end + 1e-6 {
            break;
        }
        let (x, _) = to_px(u, cv);
        let xi = x.round() as i32;
        if xi >= margin_l as i32 && xi <= (W as f64 - margin_r) as i32 {
            let color = if u.abs() < 1e-6 {
                [185, 195, 210]
            } else {
                [230, 234, 240]
            };
            draw_line(
                &mut buf,
                W,
                H,
                xi,
                margin_t as i32,
                xi,
                (H as f64 - margin_b) as i32,
                color,
            );
        }
        let next_u = u + grid_step;
        if next_u <= u || !next_u.is_finite() {
            break;
        }
        u = next_u;
    }

    let v_start = ((mn[1] - span_v * 0.2) / grid_step).floor() * grid_step;
    let v_end = ((mx[1] + span_v * 0.2) / grid_step).ceil() * grid_step;
    let mut v = v_start;
    for _ in 0..256 {
        if v > v_end + 1e-6 {
            break;
        }
        let (_, y) = to_px(cu, v);
        let yi = y.round() as i32;
        if yi >= margin_t as i32 && yi <= (H as f64 - margin_b) as i32 {
            let color = if v.abs() < 1e-6 {
                [185, 195, 210]
            } else {
                [230, 234, 240]
            };
            draw_line(
                &mut buf,
                W,
                H,
                margin_l as i32,
                yi,
                (W as f64 - margin_r) as i32,
                yi,
                color,
            );
        }
        let next_v = v + grid_step;
        if next_v <= v || !next_v.is_finite() {
            break;
        }
        v = next_v;
    }

    // Even-odd scanline fill + crisp outline per part
    for (pidx, part) in result.parts.iter().enumerate() {
        if part.loops.is_empty() {
            continue;
        }
        let col = result
            .part_colors
            .get(&part.name)
            .copied()
            .unwrap_or_else(|| part_color(pidx));
        let poly_px: Vec<(Vec<(f64, f64)>, bool)> = part
            .loops
            .iter()
            .map(|lp| {
                (
                    lp.points.iter().map(|p| to_px(p[0], p[1])).collect(),
                    lp.closed,
                )
            })
            .collect();

        // Find vertical pixel range for this part
        let mut y_min = H as i32;
        let mut y_max = 0i32;
        for (poly, closed) in &poly_px {
            if !*closed {
                continue;
            }
            for &(_, y) in poly {
                y_min = y_min.min(y.floor() as i32);
                y_max = y_max.max(y.ceil() as i32);
            }
        }
        y_min = y_min.max(margin_t as i32);
        y_max = y_max.min((H as f64 - margin_b) as i32);

        let mut xs = Vec::new();
        for yi in y_min..=y_max {
            let yf = yi as f64 + 0.5;
            xs.clear();
            for (poly, closed) in &poly_px {
                if !*closed {
                    continue;
                }
                let n = poly.len();
                for i in 0..n {
                    let (x0, y0) = poly[i];
                    let (x1, y1) = poly[(i + 1) % n];
                    if (y0 <= yf && y1 > yf) || (y1 <= yf && y0 > yf) {
                        let t = (yf - y0) / (y1 - y0);
                        xs.push(x0 + t * (x1 - x0));
                    }
                }
            }
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            for pair in xs.as_chunks::<2>().0 {
                let x_start = (pair[0].ceil() as i32).max(margin_l as i32);
                let x_end = (pair[1].floor() as i32).min((W as f64 - margin_r) as i32);
                for xi in x_start..=x_end {
                    let idx = (yi as usize * W + xi as usize) * 3;
                    for c in 0..3 {
                        buf[idx + c] =
                            ((buf[idx + c] as u16 * 65 + col[c] as u16 * 35) / 100) as u8;
                    }
                }
            }
        }

        // Draw crisp 2px outlines
        let stroke = [
            (col[0] as u16 * 70 / 100) as u8,
            (col[1] as u16 * 70 / 100) as u8,
            (col[2] as u16 * 70 / 100) as u8,
        ];
        for (poly, closed) in &poly_px {
            let n = poly.len();
            if n < 2 {
                continue;
            }
            let seg_count = if *closed { n } else { n - 1 };
            for i in 0..seg_count {
                let (x0, y0) = poly[i];
                let (x1, y1) = poly[(i + 1) % n];
                draw_line(
                    &mut buf,
                    W,
                    H,
                    x0.round() as i32,
                    y0.round() as i32,
                    x1.round() as i32,
                    y1.round() as i32,
                    stroke,
                );
                draw_line(
                    &mut buf,
                    W,
                    H,
                    x0.round() as i32 + 1,
                    y0.round() as i32,
                    x1.round() as i32 + 1,
                    y1.round() as i32,
                    stroke,
                );
            }
        }
    }

    // Plot frame border
    let x0 = margin_l as i32;
    let y0 = margin_t as i32;
    let x1 = (W as f64 - margin_r) as i32;
    let y1 = (H as f64 - margin_b) as i32;
    let border = [175, 182, 194];
    draw_line(&mut buf, W, H, x0, y0, x1, y0, border);
    draw_line(&mut buf, W, H, x0, y1, x1, y1, border);
    draw_line(&mut buf, W, H, x0, y0, x0, y1, border);
    draw_line(&mut buf, W, H, x1, y0, x1, y1, border);

    // Axis labels
    draw_text(
        &mut buf,
        W,
        H,
        (x0 + x1) / 2 - 12,
        y1 + 14,
        &format!("+{u_lbl}"),
        [55, 65, 81],
        2,
    );
    draw_text(
        &mut buf,
        W,
        H,
        12,
        (y0 + y1) / 2 - 6,
        &format!("+{v_lbl}"),
        [55, 65, 81],
        2,
    );

    // Scale bar in bottom-right
    let bar_mm = nice_scale_mm(110.0 / scale);
    let bar_px = (bar_mm * scale).round().max(12.0) as i32;
    let bx1 = x1 - 12;
    let bx0 = bx1 - bar_px;
    let by = H as i32 - 22;
    draw_rect_filled(&mut buf, W, H, bx0, by, bar_px, 4, [45, 55, 72]);
    let bar_lbl = format_scale_mm(bar_mm);
    draw_text(&mut buf, W, H, bx0, by - 14, &bar_lbl, [45, 55, 72], 1);

    // Part legend (bottom-left)
    let mut lx = x0;
    for (pidx, part) in result.parts.iter().enumerate() {
        if part.loops.is_empty() {
            continue;
        }
        let col = result
            .part_colors
            .get(&part.name)
            .copied()
            .unwrap_or_else(|| part_color(pidx));
        draw_rect_filled(&mut buf, W, H, lx, H as i32 - 24, 10, 10, col);
        let tag = part.name.to_ascii_uppercase();
        draw_text(
            &mut buf,
            W,
            H,
            lx + 14,
            H as i32 - 22,
            &tag,
            [45, 55, 72],
            1,
        );
        lx += 24 + (tag.len() as i32) * 6;
        if lx > bx0 - 40 {
            break;
        }
    }

    encode_rgb_png(W as u32, H as u32, &buf)
}

/// Export a clean 2D SVG with mm units and corrected +v orientation (CLI-only).
pub fn render_section_svg(result: &SectionResult) -> String {
    let (u_lbl, v_lbl) = result.axis.uv_labels();
    let Some((mn, mx)) = result.bbox_2d else {
        return format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
             <svg xmlns=\"http://www.w3.org/2000/svg\" width=\"100mm\" height=\"40mm\" viewBox=\"0 0 100 40\">\n\
               <text x=\"5\" y=\"22\" font-family=\"monospace\" font-size=\"4\">EMPTY_SLICE ({}={:.2}mm, valid [{:.2}..{:.2}]mm)</text>\n\
             </svg>\n",
            result.axis.label(),
            result.offset,
            result.axis_range.0,
            result.axis_range.1
        );
    };

    let span_u = (mx[0] - mn[0]).max(1.0);
    let span_v = (mx[1] - mn[1]).max(1.0);
    let pad = span_u.max(span_v) * 0.1;
    let w = span_u + 2.0 * pad;
    let h = span_v + 2.0 * pad;
    let u0 = mn[0] - pad;
    let v_top = mx[1] + pad;
    let stroke_w = (span_u.max(span_v) * 0.004).clamp(0.05, 0.5);

    let mut svg = String::new();
    svg.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    svg.push_str(&format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w:.3}mm\" height=\"{h:.3}mm\" viewBox=\"0 0 {w:.3} {h:.3}\">\n"
    ));
    svg.push_str(&format!(
        "  <title>Section {}={:.2} mm ({}-{})</title>\n",
        result.axis.label(),
        result.offset,
        u_lbl,
        v_lbl
    ));
    svg.push_str(&format!(
        "  <rect x=\"0\" y=\"0\" width=\"{w:.3}\" height=\"{h:.3}\" fill=\"#f7f8fa\"/>\n"
    ));

    // Origin axes if within bounds
    if u0 <= 0.0 && 0.0 <= u0 + w {
        let ox = -u0;
        svg.push_str(&format!(
            "  <line x1=\"{ox:.3}\" y1=\"0\" x2=\"{ox:.3}\" y2=\"{h:.3}\" stroke=\"#c5cdd9\" stroke-width=\"{:.3}\"/>\n",
            stroke_w * 0.6
        ));
    }
    if mn[1] - pad <= 0.0 && 0.0 <= v_top {
        let oy = v_top;
        svg.push_str(&format!(
            "  <line x1=\"0\" y1=\"{oy:.3}\" x2=\"{w:.3}\" y2=\"{oy:.3}\" stroke=\"#c5cdd9\" stroke-width=\"{:.3}\"/>\n",
            stroke_w * 0.6
        ));
    }

    for (pidx, part) in result.parts.iter().enumerate() {
        if part.loops.is_empty() {
            continue;
        }
        let c = result
            .part_colors
            .get(&part.name)
            .copied()
            .unwrap_or_else(|| part_color(pidx));
        let fill = format!("#{:02x}{:02x}{:02x}", c[0], c[1], c[2]);
        let stroke = format!(
            "#{:02x}{:02x}{:02x}",
            (c[0] as u16 * 70 / 100) as u8,
            (c[1] as u16 * 70 / 100) as u8,
            (c[2] as u16 * 70 / 100) as u8
        );
        let mut d_closed = String::new();
        let mut d_open = String::new();
        for lp in &part.loops {
            let dst = if lp.closed {
                &mut d_closed
            } else {
                &mut d_open
            };
            for (i, p) in lp.points.iter().enumerate() {
                let sx = p[0] - u0;
                let sy = v_top - p[1];
                if i == 0 {
                    dst.push_str(&format!("M{sx:.4},{sy:.4}"));
                } else {
                    dst.push_str(&format!(" L{sx:.4},{sy:.4}"));
                }
            }
            if lp.closed {
                dst.push_str(" Z ");
            } else {
                dst.push(' ');
            }
        }
        if !d_closed.is_empty() {
            svg.push_str(&format!(
                "  <path id=\"{}\" d=\"{}\" fill=\"{fill}\" fill-opacity=\"0.35\" fill-rule=\"evenodd\" stroke=\"{stroke}\" stroke-width=\"{stroke_w:.3}\"/>\n",
                escape_xml(&part.name),
                d_closed.trim()
            ));
        }
        if !d_open.is_empty() {
            svg.push_str(&format!(
                "  <path id=\"{}-open\" d=\"{}\" fill=\"none\" stroke=\"{stroke}\" stroke-width=\"{stroke_w:.3}\"/>\n",
                escape_xml(&part.name),
                d_open.trim()
            ));
        }
    }

    svg.push_str("</svg>\n");
    svg
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stl::{build_mesh_from_f32_triangles, make_box_triangles};

    fn make_hollow_box_mesh() -> Mesh {
        // Outer box [0..20]x[0..20]x[0..10] with an inverted inner box [5..15]x[5..15]x[0..10]
        // representing an internal 10x10 cavity through Z.
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [20.0, 20.0, 10.0]);
        for mut t in make_box_triangles([5.0, 5.0, 0.0], [15.0, 15.0, 10.0]) {
            t.swap(1, 2); // invert winding for interior hole wall
            tris.push(t);
        }
        build_mesh_from_f32_triangles(&tris)
    }

    #[test]
    fn section_z_x_y_outer_and_hole_area() {
        let hollow = make_hollow_box_mesh();
        let parts = vec![("body".to_string(), hollow)];

        // Z slice at z=5: outer 20x20=400 minus inner 10x10=100 -> 300 mm²
        let res_z = slice_parts(&parts, SectionAxis::Z, 5.0);
        assert!(!res_z.empty);
        assert_eq!(res_z.total_outer, 1);
        assert_eq!(res_z.total_holes, 1);
        assert!(
            (res_z.total_area - 300.0).abs() < 1e-3,
            "got {}",
            res_z.total_area
        );

        // X slice at x=10 (through the cavity): outer 20x10=200 minus inner 10x10=100 -> 100 mm²
        let res_x = slice_parts(&parts, SectionAxis::X, 10.0);
        assert!(!res_x.empty);
        assert!(
            (res_x.total_area - 100.0).abs() < 1e-3,
            "got {}",
            res_x.total_area
        );

        // Y slice at y=2 (solid wall, outside hole [5..15]): 20x10=200 mm²
        let res_y = slice_parts(&parts, SectionAxis::Y, 2.0);
        assert!(!res_y.empty);
        assert_eq!(res_y.total_outer, 1);
        assert_eq!(res_y.total_holes, 0);
        assert!(
            (res_y.total_area - 200.0).abs() < 1e-3,
            "got {}",
            res_y.total_area
        );

        // PNG and SVG generation succeed
        let png = render_section_png(&res_z).expect("section PNG");
        assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
        let svg = render_section_svg(&res_z);
        assert!(svg.contains("<svg"));
        assert!(svg.contains("fill-rule=\"evenodd\""));
    }

    #[test]
    fn empty_slice_reports_valid_range() {
        let cube =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 2.0], [10.0, 10.0, 12.0]));
        let res = slice_parts(&[("cube".into(), cube)], SectionAxis::Z, 25.0);
        assert!(res.empty);
        let summary = res.format_summary();
        assert!(summary.contains("EMPTY_SLICE"));
        assert!(summary.contains("2.00..12.00"));
    }

    #[test]
    fn open_shell_reports_open_chain_and_boundary_is_symmetric() {
        // Open box (missing -X face: remove the 2 triangles on x == 0)
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        tris.retain(|tri| !(tri[0][0] == 0.0 && tri[1][0] == 0.0 && tri[2][0] == 0.0));
        let open_mesh = build_mesh_from_f32_triangles(&tris);
        let open_res = slice_parts(&[("open".into(), open_mesh)], SectionAxis::Z, 5.0);
        assert!(!open_res.empty);
        assert_eq!(open_res.total_outer, 0);
        assert_eq!(open_res.total_open_chains, 1);
        assert_eq!(open_res.total_area, 0.0);
        let summary = open_res.format_summary();
        assert!(summary.contains("open_chains=1"), "{summary}");
        assert!(summary.contains("area=n/a (open)"), "{summary}");
        assert!(render_section_png(&open_res).is_ok());
        let svg = render_section_svg(&open_res);
        assert!(svg.contains("fill=\"none\""), "{svg}");

        // Symmetric boundary slicing at z=0.0 and z=10.0 on a 10x10x10 cube
        let cube =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]));
        let r0 = slice_parts(&[("c".into(), cube.clone())], SectionAxis::Z, 0.0);
        let r10 = slice_parts(&[("c".into(), cube)], SectionAxis::Z, 10.0);
        assert_eq!(r0.empty, r10.empty);
        assert!(!r0.empty);
        assert!((r0.total_area - 100.0).abs() < 1e-2);
        assert!((r10.total_area - 100.0).abs() < 1e-2);
    }

    #[test]
    fn f32_boundary_tolerance_tangent_slice_bbox2d_and_svg_orientation() {
        // 1. cube([10, 10, 100.1]) sliced at z=100.1 must succeed despite f32 rounding (M5)
        let tall = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 0.0],
            [10.0, 10.0, 100.1],
        ));
        let res_tall = slice_parts(&[("tall".into(), tall)], SectionAxis::Z, 100.1);
        assert!(
            !res_tall.empty,
            "expected valid slice at f32-rounded z=100.1"
        );
        assert!((res_tall.total_area - 100.0).abs() < 1e-2);
        let (bmin, bmax) = res_tall.bbox_2d.expect("bbox_2d present");
        assert!((bmin[0] - 0.0).abs() < 1e-4 && (bmax[0] - 10.0).abs() < 1e-4);
        assert!((bmin[1] - 0.0).abs() < 1e-4 && (bmax[1] - 10.0).abs() < 1e-4);

        // 2. Asymmetric box sliced along Y checks bbox_2d and SVG +v orientation (Y: u=+X, v=+Z)
        let asym =
            build_mesh_from_f32_triangles(&make_box_triangles([2.0, 0.0, 5.0], [12.0, 8.0, 25.0]));
        let res_y = slice_parts(&[("asym".into(), asym)], SectionAxis::Y, 4.0);
        assert!(!res_y.empty);
        let (ymin, ymax) = res_y.bbox_2d.unwrap();
        assert!((ymin[0] - 2.0).abs() < 1e-4 && (ymax[0] - 12.0).abs() < 1e-4);
        assert!((ymin[1] - 5.0).abs() < 1e-4 && (ymax[1] - 25.0).abs() < 1e-4);
        let svg = render_section_svg(&res_y);
        // pad = 20 * 0.1 = 2.0, u0 = 0.0, v_top = 27.0 -> Z=25 maps to sy=2.0000, Z=5 maps to sy=22.0000
        assert!(
            svg.contains("width=\"14.000mm\" height=\"24.000mm\""),
            "{svg}"
        );
        assert!(svg.contains(",2.0000") && svg.contains(",22.0000"), "{svg}");

        // 3. Cone apex at z=10.0 is within range [0..10] but degenerate -> tangent message
        let n = 48usize;
        let mut cone_tris = Vec::with_capacity(n * 2);
        let apex = [0.0f32, 0.0, 10.0];
        let base = [0.0f32, 0.0, 0.0];
        for i in 0..n {
            let a0 = (i as f64) * std::f64::consts::TAU / (n as f64);
            let a1 = ((i + 1) % n) as f64 * std::f64::consts::TAU / (n as f64);
            let p0 = [10.0 * a0.cos() as f32, 10.0 * a0.sin() as f32, 0.0];
            let p1 = [10.0 * a1.cos() as f32, 10.0 * a1.sin() as f32, 0.0];
            cone_tris.push([p0, p1, apex]);
            cone_tris.push([p1, p0, base]);
        }
        let cone = build_mesh_from_f32_triangles(&cone_tris);
        let apex_res = slice_parts(&[("cone".into(), cone)], SectionAxis::Z, 10.0);
        assert!(apex_res.empty);
        assert!(apex_res.within_range);
        let summary = apex_res.format_summary();
        assert!(summary.contains("tangent or degenerate"), "{summary}");
        assert!(!summary.contains("misses mesh"), "{summary}");
    }

    #[test]
    fn grid_render_terminates_at_extreme_offset_and_quant_never_overflows() {
        // C17: Open chain at u = 1e14 with tiny span (grid_step < f64 ULP) must terminate cleanly
        let extreme = SectionResult {
            axis: SectionAxis::Z,
            offset: 0.0,
            empty: false,
            within_range: true,
            axis_range: (0.0, 1.0),
            parts: vec![PartSlice {
                name: "far".to_string(),
                loops: vec![SliceLoop {
                    points: vec![[1e14, 0.0], [1e14, 0.001]],
                    closed: false,
                }],
                outer_count: 0,
                hole_count: 0,
                open_chains: 1,
                area: 0.0,
                bbox_2d: Some(([1e14, 0.0], [1e14, 0.001])),
            }],
            total_outer: 0,
            total_holes: 0,
            total_open_chains: 1,
            total_area: 0.0,
            bbox_2d: Some(([1e14, 0.0], [1e14, 0.001])),
            part_colors: HashMap::new(),
        };
        let png = render_section_png(&extreme).expect("extreme-offset section PNG terminates");
        assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");

        // C15: Extreme coordinate segments (> i64::MAX / 1e4) must not panic on bucket neighbor scan
        let chains = chain_segments(&[([1e18, 0.0], [1e18 + 1e12, 0.0])]);
        assert_eq!(chains.len(), 1);
    }

    #[test]
    fn symmetry_plane_cylinder_slice_produces_closed_contour() {
        // Watertight Z-axis cylinder with even segment count so vertices lie directly on Y=0
        let n = 48usize;
        let r = 10.0f64;
        let h = 20.0f32;
        let mut tris = Vec::with_capacity(n * 4);
        let bot_c = [0.0f32, 0.0, 0.0];
        let top_c = [0.0f32, 0.0, h];
        for i in 0..n {
            let a0 = (i as f64) * std::f64::consts::TAU / (n as f64);
            let a1 = ((i + 1) % n) as f64 * std::f64::consts::TAU / (n as f64);
            let b0 = [(r * a0.cos()) as f32, (r * a0.sin()) as f32, 0.0];
            let b1 = [(r * a1.cos()) as f32, (r * a1.sin()) as f32, 0.0];
            let t0 = [b0[0], b0[1], h];
            let t1 = [b1[0], b1[1], h];
            // Side quad (outward CCW)
            tris.push([b0, b1, t1]);
            tris.push([b0, t1, t0]);
            // Bottom cap (downward) and top cap (upward)
            tris.push([b1, b0, bot_c]);
            tris.push([t0, t1, top_c]);
        }
        let cyl = build_mesh_from_f32_triangles(&tris);
        assert!(cyl.topology.watertight);

        let res = slice_parts(&[("cyl".into(), cyl)], SectionAxis::Y, 0.0);
        assert!(!res.empty);
        assert_eq!(res.total_open_chains, 0);
        assert_eq!(res.total_outer, 1);
        assert_eq!(res.total_holes, 0);
        // Cross-section through cylinder axis is a 2*r x h rectangle = 400 mm^2
        assert!(
            (res.total_area - 400.0).abs() < 1e-2,
            "expected area ~400.0, got {}",
            res.total_area
        );
    }
}
