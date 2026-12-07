//! Binary STL parser, canonical exact f32 vertex hashing, manifold & pinch-vertex
//! topology checks, edge-based connected components, and f64 geometric metrics.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};
use std::path::Path;

#[derive(Default)]
pub(crate) struct FxHasher {
    hash: u64,
}

impl FxHasher {
    const K: u64 = 0x517c_c1b7_2722_0a95;

    #[inline]
    fn add(&mut self, val: u64) {
        self.hash = (self.hash.rotate_left(5) ^ val).wrapping_mul(Self::K);
    }
}

impl Hasher for FxHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.hash
    }

    #[inline]
    fn write(&mut self, mut bytes: &[u8]) {
        while bytes.len() >= 8 {
            let (head, rest) = bytes.split_at(8);
            self.add(u64::from_le_bytes(head.try_into().unwrap()));
            bytes = rest;
        }
        if bytes.len() >= 4 {
            let (head, rest) = bytes.split_at(4);
            self.add(u32::from_le_bytes(head.try_into().unwrap()) as u64);
            bytes = rest;
        }
        if bytes.len() >= 2 {
            let (head, rest) = bytes.split_at(2);
            self.add(u16::from_le_bytes(head.try_into().unwrap()) as u64);
            bytes = rest;
        }
        if let Some(&b) = bytes.first() {
            self.add(b as u64);
        }
    }

    #[inline]
    fn write_u32(&mut self, i: u32) {
        self.add(i as u64);
    }

    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.add(i);
    }

    #[inline]
    fn write_usize(&mut self, i: usize) {
        self.add(i as u64);
    }

    #[inline]
    fn write_i64(&mut self, i: i64) {
        self.add(i as u64);
    }
}

pub(crate) type FastHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;

pub type Vec3 = [f64; 3];

#[inline]
pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn norm_sq(a: Vec3) -> f64 {
    dot(a, a)
}

#[inline]
pub fn norm(a: Vec3) -> f64 {
    norm_sq(a).sqrt()
}

#[inline]
pub fn normalize(a: Vec3) -> Vec3 {
    let n = norm(a);
    if n > 0.0 {
        scale(a, 1.0 / n)
    } else {
        [0.0, 0.0, 0.0]
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BBox {
    pub min: Vec3,
    pub max: Vec3,
}

impl BBox {
    pub fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }

    #[inline]
    pub fn is_valid(&self) -> bool {
        self.min[0] <= self.max[0] && self.min[1] <= self.max[1] && self.min[2] <= self.max[2]
    }

    #[inline]
    pub fn expand_point(&mut self, p: Vec3) {
        for i in 0..3 {
            if p[i] < self.min[i] {
                self.min[i] = p[i];
            }
            if p[i] > self.max[i] {
                self.max[i] = p[i];
            }
        }
    }

    #[inline]
    pub fn union(&self, other: &BBox) -> BBox {
        BBox {
            min: [
                self.min[0].min(other.min[0]),
                self.min[1].min(other.min[1]),
                self.min[2].min(other.min[2]),
            ],
            max: [
                self.max[0].max(other.max[0]),
                self.max[1].max(other.max[1]),
                self.max[2].max(other.max[2]),
            ],
        }
    }

    #[inline]
    pub fn size(&self) -> Vec3 {
        if !self.is_valid() {
            return [0.0, 0.0, 0.0];
        }
        [
            self.max[0] - self.min[0],
            self.max[1] - self.min[1],
            self.max[2] - self.min[2],
        ]
    }

    #[inline]
    pub fn center(&self) -> Vec3 {
        [
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        ]
    }

    #[inline]
    pub fn overlaps(&self, other: &BBox, tol: f64) -> bool {
        self.min[0] <= other.max[0] + tol
            && self.max[0] + tol >= other.min[0]
            && self.min[1] <= other.max[1] + tol
            && self.max[1] + tol >= other.min[1]
            && self.min[2] <= other.max[2] + tol
            && self.max[2] + tol >= other.min[2]
    }

    #[inline]
    pub fn contains_point(&self, p: Vec3, tol: f64) -> bool {
        p[0] >= self.min[0] - tol
            && p[0] <= self.max[0] + tol
            && p[1] >= self.min[1] - tol
            && p[1] <= self.max[1] + tol
            && p[2] >= self.min[2] - tol
            && p[2] <= self.max[2] + tol
    }

    #[inline]
    pub fn distance_sq_to_bbox(&self, other: &BBox) -> f64 {
        let mut d2 = 0.0;
        for i in 0..3 {
            if self.max[i] < other.min[i] {
                let d = other.min[i] - self.max[i];
                d2 += d * d;
            } else if other.max[i] < self.min[i] {
                let d = self.min[i] - other.max[i];
                d2 += d * d;
            }
        }
        d2
    }

    #[inline]
    pub fn distance_sq_to_point(&self, p: Vec3) -> f64 {
        let mut d2 = 0.0;
        for i in 0..3 {
            if p[i] < self.min[i] {
                let d = self.min[i] - p[i];
                d2 += d * d;
            } else if p[i] > self.max[i] {
                let d = p[i] - self.max[i];
                d2 += d * d;
            }
        }
        d2
    }
}

/// Canonical exact f32 bit key (mapping -0.0 to +0.0) so vertices at large
/// coordinates (>100 mm) never split across quantization grid boundaries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct VertexKey([u32; 3]);

impl VertexKey {
    #[inline]
    fn from_f32(v: [f32; 3]) -> Self {
        Self([canon_bits(v[0]), canon_bits(v[1]), canon_bits(v[2])])
    }
}

#[inline]
fn canon_bits(x: f32) -> u32 {
    if x == 0.0 {
        0.0f32.to_bits()
    } else {
        x.to_bits()
    }
}

#[inline]
fn canon_f32(x: f32) -> f32 {
    if x == 0.0 {
        0.0
    } else {
        x
    }
}

#[derive(Debug, Clone)]
pub struct Triangle {
    pub v_idx: [u32; 3],
    pub v: [Vec3; 3],
    pub normal: Vec3,
    pub area: f64,
}

#[derive(Debug, Clone, Default)]
pub struct TopologyReport {
    pub watertight: bool,
    pub inverted: bool,
    pub inverted_components: usize,
    pub boundary_edges: usize,
    pub orientation_mismatches: usize,
    pub non_manifold_edges: usize,
    pub pinch_vertices: usize,
    pub non_manifold_total: usize,
    pub connected_components: usize,
    #[cfg_attr(not(test), allow(dead_code))]
    pub degenerate_discarded: usize,
}

#[derive(Debug, Clone)]
pub struct Mesh {
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<Triangle>,
    pub bbox: BBox,
    pub surface_area: f64,
    pub signed_volume: f64,
    pub topology: TopologyReport,
    pub component_points: Vec<Vec3>,
    pub has_zero_area: bool,
}

impl Mesh {
    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }
}

#[cfg_attr(not(test), allow(dead_code))]
pub fn parse_binary_stl_file(path: &Path) -> Result<Mesh, String> {
    let bytes = std::fs::read(path)
        .map_err(|e| format!("Failed to read STL file '{}': {e}", path.display()))?;
    parse_binary_stl(&bytes)
}

pub fn parse_binary_stl(bytes: &[u8]) -> Result<Mesh, String> {
    if bytes.len() < 84 {
        return Err(format!(
            "Invalid binary STL: expected at least 84 bytes, got {} bytes (ASCII or truncated STL)",
            bytes.len()
        ));
    }
    let tri_count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    let expected_len = tri_count
        .checked_mul(50)
        .and_then(|n| n.checked_add(84))
        .ok_or_else(|| "Invalid binary STL: triangle count overflow".to_string())?;
    if bytes.len() != expected_len {
        return Err(format!(
            "Invalid binary STL: header declares {} triangles ({} bytes expected), but file is {} bytes (ASCII or truncated STL)",
            tri_count,
            expected_len,
            bytes.len()
        ));
    }

    let tris = bytes[84..].as_chunks::<50>().0.iter().map(|chunk| {
        // Skip stored 12-byte normal (we always recompute normals in f64)
        let v0 = read_f32x3(&chunk[12..24]);
        let v1 = read_f32x3(&chunk[24..36]);
        let v2 = read_f32x3(&chunk[36..48]);
        [v0, v1, v2]
    });
    Ok(build_mesh_from_iter(tris))
}

/// Merge multiple meshes into a single combined `Mesh` by concatenating their triangles
/// and recomputing deduplicated vertices, bbox, volume, and topology.
pub fn merge_meshes(meshes: &[&Mesh]) -> Mesh {
    let total_tris: usize = meshes.iter().map(|m| m.triangles.len()).sum();
    let mut raw_tris = Vec::with_capacity(total_tris);
    for m in meshes {
        for tri in &m.triangles {
            raw_tris.push([
                m.vertices[tri.v_idx[0] as usize],
                m.vertices[tri.v_idx[1] as usize],
                m.vertices[tri.v_idx[2] as usize],
            ]);
        }
    }
    build_mesh_from_f32_triangles(&raw_tris)
}

#[inline]
fn read_f32x3(chunk: &[u8]) -> [f32; 3] {
    [
        f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]),
        f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]),
        f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]),
    ]
}

pub fn write_binary_stl(mesh: &Mesh) -> Vec<u8> {
    let tri_count = mesh.triangles.len();
    let mut out = Vec::with_capacity(84 + tri_count * 50);
    let mut header = [0u8; 80];
    let tag = b"scad-mcp binary STL";
    header[..tag.len()].copy_from_slice(tag);
    out.extend_from_slice(&header);
    out.extend_from_slice(&(tri_count as u32).to_le_bytes());
    for tri in &mesh.triangles {
        for c in tri.normal {
            out.extend_from_slice(&(c as f32).to_le_bytes());
        }
        for &vi in &tri.v_idx {
            let v = mesh.vertices[vi as usize];
            for c in v {
                out.extend_from_slice(&c.to_le_bytes());
            }
        }
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out
}

/// Build a deduplicated, topology-analyzed `Mesh` from raw f32 triangles.
pub fn build_mesh_from_f32_triangles(raw_tris: &[[[f32; 3]; 3]]) -> Mesh {
    build_mesh_from_iter(raw_tris.iter().copied())
}

fn build_mesh_from_iter<I: ExactSizeIterator<Item = [[f32; 3]; 3]>>(raw_tris: I) -> Mesh {
    let cap = raw_tris.len();
    let mut vert_map: FastHashMap<VertexKey, u32> =
        FastHashMap::with_capacity_and_hasher(cap, Default::default());
    let mut vertices: Vec<[f32; 3]> = Vec::with_capacity(cap / 2 + 16);
    let mut triangles: Vec<Triangle> = Vec::with_capacity(cap);
    let mut bbox = BBox::empty();
    let mut surface_area = 0.0f64;
    let mut signed_vol_6 = 0.0f64;
    let mut ref_origin: Option<Vec3> = None;
    let mut degenerate_discarded = 0usize;
    let mut has_zero_area = false;

    for raw in raw_tris {
        if raw
            .iter()
            .any(|v| !v[0].is_finite() || !v[1].is_finite() || !v[2].is_finite())
        {
            degenerate_discarded += 1;
            continue;
        }
        let k0 = VertexKey::from_f32(raw[0]);
        let k1 = VertexKey::from_f32(raw[1]);
        let k2 = VertexKey::from_f32(raw[2]);
        if k0 == k1 || k1 == k2 || k2 == k0 {
            degenerate_discarded += 1;
            continue;
        }

        let v0 = [raw[0][0] as f64, raw[0][1] as f64, raw[0][2] as f64];
        let v1 = [raw[1][0] as f64, raw[1][1] as f64, raw[1][2] as f64];
        let v2 = [raw[2][0] as f64, raw[2][1] as f64, raw[2][2] as f64];
        let e01 = sub(v1, v0);
        let e02 = sub(v2, v0);
        let e12 = sub(v2, v1);
        let max_edge_sq = norm_sq(e01).max(norm_sq(e02)).max(norm_sq(e12));
        let cr = cross(e01, e02);
        let cr_len = norm(cr);
        if !cr_len.is_finite() || !max_edge_sq.is_finite() {
            degenerate_discarded += 1;
            continue;
        }

        let i0 = get_or_insert_vertex(&mut vert_map, &mut vertices, k0, raw[0]);
        let i1 = get_or_insert_vertex(&mut vert_map, &mut vertices, k1, raw[1]);
        let i2 = get_or_insert_vertex(&mut vert_map, &mut vertices, k2, raw[2]);

        // Keep zero-area distinct-vertex collinear triangles (e.g. Manifold T-junction
        // seam triangles) so edge manifoldness, pinch checks, components, and export
        // remain watertight; skip `area == 0.0` triangles in DFM/BVH/section/render.
        // Use scale-relative collinearity (`cr_len / max_edge^2 < 1e-12`) so valid
        // micro-scale meshes are preserved while macro-scale collinear slivers are dropped.
        let (normal, area) = if cr_len == 0.0 || cr_len < 1e-12 * max_edge_sq {
            has_zero_area = true;
            ([0.0, 0.0, 0.0], 0.0)
        } else {
            (scale(cr, 1.0 / cr_len), 0.5 * cr_len)
        };
        surface_area += area;
        let origin = *ref_origin.get_or_insert(v0);
        let p0 = sub(v0, origin);
        let p1 = sub(v1, origin);
        let p2 = sub(v2, origin);
        signed_vol_6 += dot(p0, cross(p1, p2));
        bbox.expand_point(v0);
        bbox.expand_point(v1);
        bbox.expand_point(v2);

        triangles.push(Triangle {
            v_idx: [i0, i1, i2],
            v: [v0, v1, v2],
            normal,
            area,
        });
    }

    let signed_volume = signed_vol_6 / 6.0;
    let (topology, component_points) = analyze_topology(
        vertices.len(),
        &triangles,
        signed_volume,
        degenerate_discarded,
    );

    Mesh {
        vertices,
        triangles,
        bbox,
        surface_area,
        signed_volume,
        topology,
        component_points,
        has_zero_area,
    }
}

#[inline]
fn get_or_insert_vertex(
    map: &mut FastHashMap<VertexKey, u32>,
    vertices: &mut Vec<[f32; 3]>,
    key: VertexKey,
    v: [f32; 3],
) -> u32 {
    if let Some(&idx) = map.get(&key) {
        idx
    } else {
        let idx = vertices.len() as u32;
        vertices.push([canon_f32(v[0]), canon_f32(v[1]), canon_f32(v[2])]);
        map.insert(key, idx);
        idx
    }
}

struct EdgeInfo {
    fwd: u32,
    rev: u32,
    tris: [u32; 2],
    tri_len: u32,
}

#[inline]
fn pack_edge(lo: u32, hi: u32) -> u64 {
    ((lo as u64) << 32) | (hi as u64)
}

fn analyze_topology(
    num_vertices: usize,
    triangles: &[Triangle],
    signed_volume: f64,
    degenerate_discarded: usize,
) -> (TopologyReport, Vec<Vec3>) {
    if triangles.is_empty() {
        return (
            TopologyReport {
                watertight: false,
                degenerate_discarded,
                ..Default::default()
            },
            Vec::new(),
        );
    }

    let mut edges: FastHashMap<u64, EdgeInfo> =
        FastHashMap::with_capacity_and_hasher(triangles.len() * 3 / 2, Default::default());
    let mut deg: Vec<u32> = vec![0; num_vertices];

    for (ti, tri) in triangles.iter().enumerate() {
        let t = ti as u32;
        let [a, b, c] = tri.v_idx;
        deg[a as usize] += 1;
        deg[b as usize] += 1;
        deg[c as usize] += 1;

        for (u, v) in [(a, b), (b, c), (c, a)] {
            let (lo, hi, is_fwd) = if u < v { (u, v, true) } else { (v, u, false) };
            let entry = edges.entry(pack_edge(lo, hi)).or_insert(EdgeInfo {
                fwd: 0,
                rev: 0,
                tris: [0, 0],
                tri_len: 0,
            });
            if is_fwd {
                entry.fwd += 1;
            } else {
                entry.rev += 1;
            }
            if entry.tri_len < 2 {
                entry.tris[entry.tri_len as usize] = t;
            }
            entry.tri_len += 1;
        }
    }

    let mut boundary_edges = 0usize;
    let mut orientation_mismatches = 0usize;
    let mut non_manifold_edges = 0usize;
    let mut uf = UnionFind::new(triangles.len());

    for info in edges.values() {
        let total = info.fwd + info.rev;
        if total == 1 {
            boundary_edges += 1;
        } else if total == 2 {
            uf.union(info.tris[0], info.tris[1]);
            if !(info.fwd == 1 && info.rev == 1) {
                orientation_mismatches += 1;
            }
        } else {
            non_manifold_edges += 1;
        }
    }

    // Build CSR vertex -> incident triangle list (1 flat Vec instead of N heap Vecs)
    let mut offsets: Vec<u32> = Vec::with_capacity(num_vertices + 1);
    let mut acc = 0u32;
    offsets.push(0);
    for &d in &deg {
        acc += d;
        offsets.push(acc);
    }
    let mut cursor = offsets[..num_vertices].to_vec();
    let mut v_tris_flat = vec![0u32; acc as usize];
    for (ti, tri) in triangles.iter().enumerate() {
        let t = ti as u32;
        for &vi in &tri.v_idx {
            let pos = cursor[vi as usize] as usize;
            v_tris_flat[pos] = t;
            cursor[vi as usize] += 1;
        }
    }

    // O(k) pinch-vertex check:
    // - Fast stack-only bitmask BFS for k <= 32 (covers >99.99% of vertices with zero heap work)
    // - Exact O(k) Union-Find fallback for high-valence vertices (k > 32, e.g. cone apex)
    let mut pinch_vertices = 0usize;
    let mut other_map: FastHashMap<u32, u32> = FastHashMap::default();
    let mut fan_uf = UnionFind::new(0);

    for vi in 0..num_vertices {
        let start = offsets[vi] as usize;
        let end = offsets[vi + 1] as usize;
        let incident = &v_tris_flat[start..end];
        let k = incident.len();
        if k <= 1 {
            continue;
        }
        let v = vi as u32;

        if k <= 32 {
            let mut pairs = [[0u32; 2]; 32];
            for (local_idx, &tri_idx) in incident.iter().enumerate() {
                let tri = triangles[tri_idx as usize].v_idx;
                let [o0, o1] = if tri[0] == v {
                    [tri[1], tri[2]]
                } else if tri[1] == v {
                    [tri[0], tri[2]]
                } else {
                    [tri[0], tri[1]]
                };
                pairs[local_idx] = [o0, o1];
            }

            let mask: u32 = if k == 32 { u32::MAX } else { (1u32 << k) - 1 };
            let mut visited = 1u32;
            let mut queue = [0u32; 64];
            queue[0] = pairs[0][0];
            queue[1] = pairs[0][1];
            let mut q_head = 0usize;
            let mut q_tail = 2usize;

            while q_head < q_tail && visited != mask {
                let u = queue[q_head];
                q_head += 1;
                let mut rem = (!visited) & mask;
                while rem != 0 {
                    let j = rem.trailing_zeros() as usize;
                    rem &= rem - 1;
                    let [a, b] = pairs[j];
                    if a == u {
                        visited |= 1u32 << j;
                        if q_tail < queue.len() {
                            queue[q_tail] = b;
                            q_tail += 1;
                        }
                    } else if b == u {
                        visited |= 1u32 << j;
                        if q_tail < queue.len() {
                            queue[q_tail] = a;
                            q_tail += 1;
                        }
                    }
                }
            }
            if visited != mask {
                pinch_vertices += 1;
            }
            continue;
        }

        other_map.clear();
        fan_uf.reset(k);

        for (local_idx, &tri_idx) in incident.iter().enumerate() {
            let tri = &triangles[tri_idx as usize].v_idx;
            for &u in tri {
                if u != v {
                    if let Some(&prev_idx) = other_map.get(&u) {
                        fan_uf.union(local_idx as u32, prev_idx);
                    } else {
                        other_map.insert(u, local_idx as u32);
                    }
                }
            }
        }

        let root0 = fan_uf.find(0);
        if (1..k).any(|idx| fan_uf.find(idx as u32) != root0) {
            pinch_vertices += 1;
        }
    }

    let connected_components = uf.count_components();
    let non_manifold_total = non_manifold_edges + pinch_vertices;
    let watertight = boundary_edges == 0
        && orientation_mismatches == 0
        && non_manifold_edges == 0
        && pinch_vertices == 0;

    if connected_components == 1 {
        let inverted_components = usize::from(watertight && signed_volume <= 0.0);
        let inverted = watertight && signed_volume <= 0.0;
        return (
            TopologyReport {
                watertight,
                inverted,
                inverted_components,
                boundary_edges,
                orientation_mismatches,
                non_manifold_edges,
                pinch_vertices,
                non_manifold_total,
                connected_components,
                degenerate_discarded,
            },
            vec![triangles[0].v[0]],
        );
    }

    // Assign dense component IDs to collect one representative vertex per component
    // and check per-component signed volume for inverted winding.
    let mut root_to_cid: FastHashMap<u32, usize> =
        FastHashMap::with_capacity_and_hasher(connected_components, Default::default());
    let mut comp_points: Vec<Vec3> = Vec::with_capacity(connected_components);
    let mut comp_origins: Vec<Vec3> = Vec::with_capacity(connected_components);
    let mut comp_vol_6: Vec<f64> = Vec::with_capacity(connected_components);
    let mut comp_bboxes: Vec<BBox> = Vec::with_capacity(connected_components);
    let mut tri_cids: Vec<usize> = Vec::with_capacity(triangles.len());

    for (ti, tri) in triangles.iter().enumerate() {
        let root = uf.find(ti as u32);
        let cid = match root_to_cid.get(&root) {
            Some(&id) => id,
            None => {
                let id = comp_points.len();
                root_to_cid.insert(root, id);
                comp_points.push(tri.v[0]);
                comp_origins.push(tri.v[0]);
                comp_vol_6.push(0.0);
                comp_bboxes.push(BBox::empty());
                id
            }
        };
        tri_cids.push(cid);
        let origin = comp_origins[cid];
        let p0 = sub(tri.v[0], origin);
        let p1 = sub(tri.v[1], origin);
        let p2 = sub(tri.v[2], origin);
        comp_vol_6[cid] += dot(p0, cross(p1, p2));
        comp_bboxes[cid].expand_point(tri.v[0]);
        comp_bboxes[cid].expand_point(tri.v[1]);
        comp_bboxes[cid].expand_point(tri.v[2]);
    }

    let mut inverted_components = 0usize;
    if watertight {
        for cid in 0..comp_vol_6.len() {
            if comp_vol_6[cid] <= 0.0 {
                // An internal void cavity inside a larger positive-volume shell has strictly
                // negative volume (never 0.0) AND lies strictly inside the solid volume of the
                // remaining components (odd ray-parity across all other components), rejecting
                // inverted exterior solids sitting inside concave AABB bays or hollow cavities.
                let has_enclosing_candidate = signed_volume > 0.0
                    && comp_vol_6[cid] < 0.0
                    && (0..comp_vol_6.len()).any(|other| {
                        other != cid
                            && comp_vol_6[other] > -comp_vol_6[cid]
                            && comp_bboxes[other].contains_point(comp_bboxes[cid].min, 0.0)
                            && comp_bboxes[other].contains_point(comp_bboxes[cid].max, 0.0)
                    });
                let is_internal_void = has_enclosing_candidate
                    && point_inside_other_components(
                        comp_points[cid],
                        cid,
                        triangles,
                        &tri_cids,
                        &comp_bboxes,
                    );
                if !is_internal_void {
                    inverted_components += 1;
                }
            }
        }
    }
    let inverted = watertight && (signed_volume <= 0.0 || inverted_components > 0);

    (
        TopologyReport {
            watertight,
            inverted,
            inverted_components,
            boundary_edges,
            orientation_mismatches,
            non_manifold_edges,
            pinch_vertices,
            non_manifold_total,
            connected_components,
            degenerate_discarded,
        },
        comp_points,
    )
}

/// 3-ray majority-vote parity test checking whether `origin` (a vertex on component
/// `skip_cid`) lies strictly inside the solid volume formed by all other components.
fn point_inside_other_components(
    origin: Vec3,
    skip_cid: usize,
    triangles: &[Triangle],
    tri_cids: &[usize],
    comp_bboxes: &[BBox],
) -> bool {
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

    let ray_hits_bbox = |dir_inv: Vec3, bbox: &BBox| -> bool {
        let mut tmin = 0.0f64;
        let mut tmax = f64::INFINITY;
        for i in 0..3 {
            let t1 = (bbox.min[i] - origin[i]) * dir_inv[i];
            let t2 = (bbox.max[i] - origin[i]) * dir_inv[i];
            let lo = t1.min(t2);
            let hi = t1.max(t2);
            tmin = tmin.max(lo);
            tmax = tmax.min(hi);
            if tmax < tmin {
                return false;
            }
        }
        tmax >= 0.0
    };

    let ray_hits_tri = |dir: Vec3, tri: &Triangle| -> bool {
        let e1 = sub(tri.v[1], tri.v[0]);
        let e2 = sub(tri.v[2], tri.v[0]);
        let pvec = cross(dir, e2);
        let det = dot(e1, pvec);
        if det.abs() < 1e-14 {
            return false;
        }
        let inv_det = 1.0 / det;
        let tvec = sub(origin, tri.v[0]);
        let u = dot(tvec, pvec) * inv_det;
        if !(0.0..=1.0).contains(&u) {
            return false;
        }
        let qvec = cross(tvec, e1);
        let v = dot(dir, qvec) * inv_det;
        if v < 0.0 || u + v > 1.0 {
            return false;
        }
        dot(e2, qvec) * inv_det > 0.0
    };

    let parity_for_dir = |dir: Vec3| -> usize {
        let inv = [1.0 / dir[0], 1.0 / dir[1], 1.0 / dir[2]];
        let active: Vec<bool> = comp_bboxes
            .iter()
            .enumerate()
            .map(|(c, bb)| c != skip_cid && ray_hits_bbox(inv, bb))
            .collect();
        let mut hits = 0usize;
        for (tri, &c) in triangles.iter().zip(tri_cids.iter()) {
            if active[c] && tri.area > 0.0 && ray_hits_tri(dir, tri) {
                hits += 1;
            }
        }
        hits & 1
    };

    let v0 = parity_for_dir(DIRS[0]);
    let v1 = parity_for_dir(DIRS[1]);
    if v0 == v1 {
        return v0 == 1;
    }
    parity_for_dir(DIRS[2]) == 1
}

struct UnionFind {
    parent: Vec<u32>,
    rank: Vec<u8>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n as u32).collect(),
            rank: vec![0; n],
        }
    }

    fn reset(&mut self, n: usize) {
        self.parent.clear();
        self.parent.extend(0..n as u32);
        self.rank.clear();
        self.rank.resize(n, 0);
    }

    fn find(&mut self, mut x: u32) -> u32 {
        while self.parent[x as usize] != x {
            let p = self.parent[x as usize] as usize;
            self.parent[x as usize] = self.parent[p];
            x = self.parent[x as usize];
        }
        x
    }

    fn union(&mut self, a: u32, b: u32) {
        let ra = self.find(a) as usize;
        let rb = self.find(b) as usize;
        if ra == rb {
            return;
        }
        if self.rank[ra] < self.rank[rb] {
            self.parent[ra] = rb as u32;
        } else if self.rank[ra] > self.rank[rb] {
            self.parent[rb] = ra as u32;
        } else {
            self.parent[rb] = ra as u32;
            self.rank[ra] += 1;
        }
    }

    fn count_components(&mut self) -> usize {
        let mut count = 0;
        for i in 0..self.parent.len() {
            if self.find(i as u32) == i as u32 {
                count += 1;
            }
        }
        count
    }
}

/// Helper to construct a closed, outward-oriented axis-aligned box as f32 triangles.
#[cfg(test)]
pub fn make_box_triangles(min: [f32; 3], max: [f32; 3]) -> Vec<[[f32; 3]; 3]> {
    let [x0, y0, z0] = min;
    let [x1, y1, z1] = max;
    let p = [
        [x0, y0, z0], // 0
        [x1, y0, z0], // 1
        [x1, y1, z0], // 2
        [x0, y1, z0], // 3
        [x0, y0, z1], // 4
        [x1, y0, z1], // 5
        [x1, y1, z1], // 6
        [x0, y1, z1], // 7
    ];
    let faces = [
        // -Z
        (0, 3, 2),
        (0, 2, 1),
        // +Z
        (4, 5, 6),
        (4, 6, 7),
        // -Y
        (0, 1, 5),
        (0, 5, 4),
        // +Y
        (3, 7, 6),
        (3, 6, 2),
        // -X
        (0, 4, 7),
        (0, 7, 3),
        // +X
        (1, 2, 6),
        (1, 6, 5),
    ];
    faces.iter().map(|&(a, b, c)| [p[a], p[b], p[c]]).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn watertight_cube_metrics() {
        let tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]);
        let mesh = build_mesh_from_f32_triangles(&tris);
        assert!(mesh.topology.watertight);
        assert_eq!(mesh.topology.non_manifold_total, 0);
        assert_eq!(mesh.topology.boundary_edges, 0);
        assert_eq!(mesh.topology.orientation_mismatches, 0);
        assert_eq!(mesh.topology.pinch_vertices, 0);
        assert_eq!(mesh.topology.connected_components, 1);
        assert!((mesh.signed_volume - 6000.0).abs() < 1e-6);
        assert!((mesh.surface_area - 2200.0).abs() < 1e-6);
        assert_eq!(mesh.bbox.size(), [10.0, 20.0, 30.0]);

        // Round-trip binary STL
        let bytes = write_binary_stl(&mesh);
        let reparsed = parse_binary_stl(&bytes).expect("round-trip STL parse");
        assert!(reparsed.topology.watertight);
        assert!((reparsed.signed_volume - 6000.0).abs() < 1e-6);
    }

    #[test]
    fn open_shell_detected() {
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        tris.pop(); // remove one triangle -> 3 boundary edges
        let mesh = build_mesh_from_f32_triangles(&tris);
        assert!(!mesh.topology.watertight);
        assert_eq!(mesh.topology.boundary_edges, 3);
        assert_eq!(mesh.topology.non_manifold_total, 0);
    }

    #[test]
    fn non_manifold_edge_detected() {
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        // Add a fin sharing edge (0,0,0)-(10,0,0) -> edge now has 3 incident triangles
        tris.push([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, -5.0, 0.0]]);
        let mesh = build_mesh_from_f32_triangles(&tris);
        assert!(!mesh.topology.watertight);
        assert!(mesh.topology.non_manifold_edges >= 1);
        assert!(mesh.topology.non_manifold_total >= 1);
    }

    #[test]
    fn pinch_vertex_detected() {
        // Two cubes touching only at a single shared corner vertex (10, 10, 10)
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        tris.extend(make_box_triangles([10.0, 10.0, 10.0], [20.0, 20.0, 20.0]));
        let mesh = build_mesh_from_f32_triangles(&tris);
        assert!(!mesh.topology.watertight);
        assert_eq!(mesh.topology.non_manifold_edges, 0);
        assert_eq!(mesh.topology.pinch_vertices, 1);
        assert_eq!(mesh.topology.non_manifold_total, 1);
        assert_eq!(mesh.topology.connected_components, 2);
    }

    #[test]
    fn degenerate_triangles_filtered() {
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        // Non-finite triangle
        tris.push([[f32::NAN, 0.0, 0.0], [5.0, 0.0, 0.0], [10.0, 0.0, 0.0]]);
        // Duplicate vertex triangle
        tris.push([[1.0, 1.0, 1.0], [1.0, 1.0, 1.0], [2.0, 3.0, 4.0]]);
        let mesh = build_mesh_from_f32_triangles(&tris);
        assert!(mesh.topology.watertight);
        assert_eq!(mesh.topology.degenerate_discarded, 2);
        assert_eq!(mesh.triangles.len(), 12);
    }

    #[test]
    fn collinear_distinct_vertex_seam_triangle_preserves_watertightness() {
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        // Replace -Y triangle (0, 1, 5) with two split triangles at M=[5,0,0] plus a
        // zero-area collinear T-junction seam triangle (0, 1, M).
        let p0 = [0.0, 0.0, 0.0];
        let p1 = [10.0, 0.0, 0.0];
        let p5 = [10.0, 0.0, 10.0];
        let pm = [5.0, 0.0, 0.0];
        let pos = tris
            .iter()
            .position(|&t| t == [p0, p1, p5])
            .expect("find (0,1,5) face");
        tris.remove(pos);
        tris.push([p0, pm, p5]);
        tris.push([pm, p1, p5]);
        tris.push([p0, p1, pm]);

        let mesh = build_mesh_from_f32_triangles(&tris);
        assert!(
            mesh.topology.watertight,
            "seam triangle must keep mesh watertight"
        );
        assert_eq!(mesh.topology.non_manifold_total, 0);
        assert_eq!(mesh.topology.connected_components, 1);
        assert_eq!(mesh.triangles.len(), 14);
        assert!((mesh.signed_volume - 1000.0).abs() < 1e-6);
        let seam = mesh.triangles.last().unwrap();
        assert_eq!(seam.area, 0.0);
        assert_eq!(seam.normal, [0.0, 0.0, 0.0]);
    }

    #[test]
    fn single_flipped_face_keeps_single_component_and_high_valence_fan_passes() {
        // Flipping one triangle on a closed cube causes orientation mismatches
        // without splitting connected_components into 2.
        let mut tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        tris[0].swap(1, 2);
        let flipped = build_mesh_from_f32_triangles(&tris);
        assert!(!flipped.topology.watertight);
        assert!(flipped.topology.orientation_mismatches > 0);
        assert_eq!(flipped.topology.connected_components, 1);

        // High-valence cone apex (k = 3000) is watertight with 0 pinch vertices
        let n = 3000usize;
        let mut cone_tris = Vec::with_capacity(n * 2);
        let apex = [0.0f32, 0.0, 10.0];
        let base_center = [0.0f32, 0.0, 0.0];
        for i in 0..n {
            let a0 = (i as f64) * std::f64::consts::TAU / (n as f64);
            let a1 = ((i + 1) % n) as f64 * std::f64::consts::TAU / (n as f64);
            let p0 = [10.0 * a0.cos() as f32, 10.0 * a0.sin() as f32, 0.0];
            let p1 = [10.0 * a1.cos() as f32, 10.0 * a1.sin() as f32, 0.0];
            cone_tris.push([p0, p1, apex]);
            cone_tris.push([p1, p0, base_center]);
        }
        let cone = build_mesh_from_f32_triangles(&cone_tris);
        assert!(cone.topology.watertight);
        assert_eq!(cone.topology.pinch_vertices, 0);
        assert_eq!(cone.topology.connected_components, 1);
    }

    #[test]
    fn large_coordinate_watertightness() {
        // >200 mm coordinates where 1e-5 quantization would split ULP-adjacent vertices
        let tris = make_box_triangles(
            [250.12346, 310.65433, 215.0001],
            [275.12346, 330.65433, 235.0001],
        );
        let mesh = build_mesh_from_f32_triangles(&tris);
        assert!(mesh.topology.watertight);
        assert_eq!(mesh.topology.non_manifold_total, 0);
        assert_eq!(mesh.topology.connected_components, 1);
    }

    #[test]
    fn ascii_and_truncated_stl_rejected() {
        let ascii = b"solid cube\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid cube\n";
        assert!(parse_binary_stl(ascii).is_err());

        let mesh =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]));
        let mut bytes = write_binary_stl(&mesh);
        bytes.pop();
        assert!(parse_binary_stl(&bytes).is_err());

        // Header starting with "solid" in a valid binary STL MUST still parse!
        let mut solid_header_bin = write_binary_stl(&mesh);
        solid_header_bin[..5].copy_from_slice(b"solid");
        assert!(parse_binary_stl(&solid_header_bin).is_ok());
    }

    #[test]
    fn inverted_winding_and_far_from_origin_volume() {
        // 1. Far-from-origin cube keeps accurate positive signed volume
        let far = build_mesh_from_f32_triangles(&make_box_triangles(
            [10_000.0, 10_000.0, 10_000.0],
            [10_010.0, 10_010.0, 10_010.0],
        ));
        assert!(far.topology.watertight);
        assert!(!far.topology.inverted);
        assert!(
            (far.signed_volume - 1000.0).abs() < 1e-3,
            "vol={}",
            far.signed_volume
        );

        // 2. Inside-out closed cube is watertight but flagged inverted
        let mut inv_tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        for t in &mut inv_tris {
            t.swap(1, 2);
        }
        let inv = build_mesh_from_f32_triangles(&inv_tris);
        assert!(inv.topology.watertight);
        assert!(inv.topology.inverted);
        assert!(inv.signed_volume < 0.0);

        // 3. Sealed hollow box (outer +27000, internal cavity -8000) is valid, NOT inverted
        let mut hollow_tris = make_box_triangles([0.0, 0.0, 0.0], [30.0, 30.0, 30.0]);
        for mut t in make_box_triangles([5.0, 5.0, 5.0], [25.0, 25.0, 25.0]) {
            t.swap(1, 2);
            hollow_tris.push(t);
        }
        let hollow = build_mesh_from_f32_triangles(&hollow_tris);
        assert!(hollow.topology.watertight);
        assert!(!hollow.topology.inverted);
        assert!((hollow.signed_volume - 19000.0).abs() < 1e-3);

        // 4. Disjoint mixed mesh with one normal (+1000) and one inverted (-125) is inverted
        let mut mixed_tris = make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        for mut t in make_box_triangles([20.0, 0.0, 0.0], [25.0, 5.0, 5.0]) {
            t.swap(1, 2);
            mixed_tris.push(t);
        }
        let mixed = build_mesh_from_f32_triangles(&mixed_tris);
        assert!(mixed.topology.watertight);
        assert!(mixed.topology.inverted);
        assert_eq!(mixed.topology.inverted_components, 1);
    }

    #[test]
    fn fx_hasher_and_pinch_vertex_thresholds() {
        let mut map: FastHashMap<u64, u32> = FastHashMap::default();
        for i in 0..64u64 {
            map.insert(i * 131 + 7, i as u32);
        }
        for i in 0..64u64 {
            assert_eq!(map.get(&(i * 131 + 7)), Some(&(i as u32)));
        }

        // Helper: build an open fan of `k` triangles around apex [0, 0, 10]
        let make_fan = |n: usize, pinch: bool| -> Mesh {
            let mut tris = Vec::with_capacity(n + 2);
            let apex = [0.0f32, 0.0, 10.0];
            for i in 0..n {
                let a0 = (i as f64) * std::f64::consts::TAU / (n as f64);
                let a1 = ((i + 1) % n) as f64 * std::f64::consts::TAU / (n as f64);
                let p0 = [10.0 * a0.cos() as f32, 10.0 * a0.sin() as f32, 0.0];
                let p1 = [10.0 * a1.cos() as f32, 10.0 * a1.sin() as f32, 0.0];
                tris.push([p0, p1, apex]);
            }
            if pinch {
                // Separate detached triangle touching only at apex
                tris.push([apex, [20.0, 0.0, 0.0], [20.0, 2.0, 0.0]]);
            }
            build_mesh_from_f32_triangles(&tris)
        };

        // k = 6 (stack bitmask)
        assert_eq!(make_fan(6, false).topology.pinch_vertices, 0);
        assert_eq!(make_fan(5, true).topology.pinch_vertices, 1);
        // k = 32 (stack bitmask boundary, must not shift-overflow)
        assert_eq!(make_fan(32, false).topology.pinch_vertices, 0);
        assert_eq!(make_fan(31, true).topology.pinch_vertices, 1);
        // k = 33 (heap UnionFind fallback)
        assert_eq!(make_fan(33, false).topology.pinch_vertices, 0);
        assert_eq!(make_fan(32, true).topology.pinch_vertices, 1);
    }

    #[test]
    fn inverted_exterior_in_concave_bay_zero_pancake_and_micro_scale_cube() {
        // C1a: Inverted cube sitting in the open-air concave bay of an L-shaped solid's AABB
        // must be flagged inverted (not misclassified as an internal void).
        let mut l_plus_inv = make_box_triangles([0.0, 0.0, 0.0], [20.0, 10.0, 20.0]);
        // Build a clean disjoint L-like positive pair (two disjoint cubes spanning [0..20]^3? No,
        // build an exact 1-component watertight L-prism manually in f32 triangles).
        l_plus_inv.clear();
        let pts: [[f32; 3]; 12] = [
            [0.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
            [20.0, 10.0, 0.0],
            [10.0, 10.0, 0.0],
            [10.0, 20.0, 0.0],
            [0.0, 20.0, 0.0],
            [0.0, 0.0, 20.0],
            [20.0, 0.0, 20.0],
            [20.0, 10.0, 20.0],
            [10.0, 10.0, 20.0],
            [10.0, 20.0, 20.0],
            [0.0, 20.0, 20.0],
        ];
        let mut push_quad = |a: usize, b: usize, c: usize, d: usize| {
            l_plus_inv.push([pts[a], pts[b], pts[c]]);
            l_plus_inv.push([pts[a], pts[c], pts[d]]);
        };
        // Bottom (-Z, outward = CW viewed from +Z)
        push_quad(0, 3, 2, 1);
        push_quad(0, 5, 4, 3);
        // Top (+Z, outward = CCW viewed from +Z)
        push_quad(6, 7, 8, 9);
        push_quad(6, 9, 10, 11);
        // Outer side walls
        for (u, v) in [(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 0)] {
            push_quad(u, v, v + 6, u + 6);
        }
        // Add inverted cube [12..18]x[12..18]x[2..8] inside the open-air bay of the L's AABB
        for mut t in make_box_triangles([12.0, 12.0, 2.0], [18.0, 18.0, 8.0]) {
            t.swap(1, 2);
            l_plus_inv.push(t);
        }
        let mesh = build_mesh_from_f32_triangles(&l_plus_inv);
        assert!(mesh.topology.watertight);
        assert!(
            mesh.topology.inverted,
            "inverted cube in concave AABB bay must be flagged inverted"
        );
        assert_eq!(mesh.topology.inverted_components, 1);

        // C1b: Zero-volume 2-triangle double-sided pancake inside a valid cube must be flagged inverted
        let mut with_pancake = make_box_triangles([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]);
        with_pancake.push([[5.0, 5.0, 5.0], [10.0, 5.0, 5.0], [5.0, 10.0, 5.0]]);
        with_pancake.push([[5.0, 5.0, 5.0], [5.0, 10.0, 5.0], [10.0, 5.0, 5.0]]);
        let pancake_mesh = build_mesh_from_f32_triangles(&with_pancake);
        assert!(pancake_mesh.topology.watertight);
        assert!(pancake_mesh.topology.inverted);
        assert_eq!(pancake_mesh.topology.inverted_components, 1);

        // C7: Valid micro-scale cube (5e-7 mm) retains non-zero area and unit normals
        let micro = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 0.0],
            [5e-7, 5e-7, 5e-7],
        ));
        assert!(micro.topology.watertight);
        assert!(!micro.has_zero_area);
        assert!(micro.surface_area > 0.0);
        assert!(micro.triangles.iter().all(|t| t.area > 0.0));
    }
}
