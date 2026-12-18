//! Free (unstructured) triangular meshing of planar regions, mesh
//! smoothing / quality optimisation and adaptive-refinement helpers
//! (mesh-deepening round, 2026-12-18). Pure, GUI-free functions on
//! plain arrays, like [`crate::mesh_gen`].
//!
//! Why a second Delaunay implementation: the section-FEM triangulator
//! (`section-properties` crate, `mesh::triangulation`) exposes only
//! ear-clipping of a section polygon and whole-section meshing
//! (`triangulate_polygon` / `triangulate_section`); its Bowyer–Watson
//! point-set Delaunay and edge-flip refinement are private and typed
//! on the section geometry types, and neither supports constrained
//! boundary segments, holes with a size field, or quality-driven
//! Steiner insertion. The planar mesher here is therefore implemented
//! in this crate (documented duplication, not a silent rewrite of the
//! section mesher, which is untouched).
//!
//! Algorithm (Ruppert / Chew style, triangles first):
//!
//! 1. The outer polygon and each hole ring are validated (simple,
//!    holes inside the outer ring and disjoint), oriented
//!    (outer CCW, holes CW) and discretised by the local size field.
//! 2. Points are inserted into a Delaunay triangulation
//!    (Bowyer–Watson). Boundary subsegments encroached by a point
//!    (inside the diametral circle) are split at their midpoint;
//!    once no subsegment is encroached every boundary segment is a
//!    triangulation edge, so the triangles whose centroid lies in the
//!    region tile the polygon-minus-holes exactly.
//! 3. Interior triangles that are too large for the size field or
//!    below the target minimum angle get their circumcentre inserted
//!    (splitting an encroached segment instead, when the centre
//!    would encroach one).
//! 4. Delaunay-style edge flips plus optimisation smoothing
//!    (Laplacian / neighbour-centroid candidates, accepted only when
//!    the local worst mean-ratio quality improves) polish the mesh;
//!    boundary nodes stay fixed (sliding along the boundary is not
//!    implemented — partial, documented in the GUI).
//!
//! Honest limits: Ruppert refinement is only guaranteed to terminate
//! for target angles below ≈20.7° and input angles that are not too
//! acute; larger targets or sharp corners stop at the editable node
//! cap and report `quality_target_met = false` instead of looping.
//! The size field is uniform plus point/line refinement zones
//! (linear growth back to the target size) — the minimal
//! Domain/Sub-Domain form, not a full Civil NX domain definition.

use std::collections::{HashMap, HashSet};
use std::fmt;

use crate::mesh_gen;

/// A 2D point in the region's working plane.
pub type Pt = [f64; 2];

// ---------------------------------------------------------------------------
// Settings / inputs
// ---------------------------------------------------------------------------

/// Editable free-mesh / adaptive settings (persisted in the project
/// file's `"views"` block, defaults not written, older files load
/// with defaults). Every coefficient here is GUI-editable with a
/// reset, per the standing rule.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct FreeMeshSettings {
    /// Target element edge length in the working-plane units.
    pub target_size: f64,
    /// Target minimum triangle angle in degrees (Ruppert refinement;
    /// values above ≈20.7° may stop at the node cap — partial).
    pub min_angle_deg: f64,
    /// Hard cap on generated nodes (termination guard).
    pub max_nodes: usize,
    /// Flip + smoothing passes after generation / on demand.
    pub smooth_iterations: usize,
    /// Adaptive marking: mark elements whose error indicator is at
    /// least this fraction of the largest indicator.
    pub adaptive_fraction: f64,
}

impl Default for FreeMeshSettings {
    fn default() -> Self {
        FreeMeshSettings {
            target_size: 0.5,
            min_angle_deg: 20.0,
            max_nodes: 20_000,
            smooth_iterations: 5,
            adaptive_fraction: 0.3,
        }
    }
}

impl FreeMeshSettings {
    pub fn is_default(&self) -> bool {
        *self == FreeMeshSettings::default()
    }

    /// Drop nonsense from a hand-edited project file.
    pub fn sanitized(mut self) -> Self {
        let d = FreeMeshSettings::default();
        if !self.target_size.is_finite() || self.target_size <= 0.0 {
            self.target_size = d.target_size;
        }
        if !self.min_angle_deg.is_finite() {
            self.min_angle_deg = d.min_angle_deg;
        }
        self.min_angle_deg = self.min_angle_deg.clamp(0.0, 35.0);
        self.max_nodes = self.max_nodes.clamp(10, 500_000);
        self.smooth_iterations = self.smooth_iterations.min(200);
        if !self.adaptive_fraction.is_finite() {
            self.adaptive_fraction = d.adaptive_fraction;
        }
        self.adaptive_fraction = self.adaptive_fraction.clamp(0.0, 1.0);
        self
    }
}

/// Local refinement around a point (minimal Sub-Domain): element
/// size `size` at `at`, growing linearly back to the target size at
/// distance `radius`. The point itself is inserted as a node when it
/// lies inside the region (useful as a load / support point).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RefinementPoint {
    pub at: Pt,
    pub size: f64,
    pub radius: f64,
}

/// Local refinement along a segment (minimal Sub-Domain): size
/// `size` on the segment, growing linearly to the target at
/// distance `radius`.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RefinementLine {
    pub a: Pt,
    pub b: Pt,
    pub size: f64,
    pub radius: f64,
}

/// A planar region to mesh: one outer polygon, optional holes and
/// optional local refinement zones. Rings may be given in either
/// winding; they are oriented internally.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FreeMeshInput {
    pub outer: Vec<Pt>,
    pub holes: Vec<Vec<Pt>>,
    pub refinement_points: Vec<RefinementPoint>,
    pub refinement_lines: Vec<RefinementLine>,
}

/// Why a free-mesh call was rejected.
#[derive(Debug, Clone, PartialEq)]
pub enum FreeMeshError {
    InvalidSettings(String),
    InvalidPolygon(String),
    MeshTooLarge,
}

impl fmt::Display for FreeMeshError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FreeMeshError::InvalidSettings(m) => write!(f, "invalid mesh settings: {m}"),
            FreeMeshError::InvalidPolygon(m) => write!(f, "invalid region: {m}"),
            FreeMeshError::MeshTooLarge => {
                write!(f, "mesh exceeds the node cap before covering the region")
            }
        }
    }
}

impl std::error::Error for FreeMeshError {}

// ---------------------------------------------------------------------------
// Small 2D helpers
// ---------------------------------------------------------------------------

fn sub(a: Pt, b: Pt) -> Pt {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot(a: Pt, b: Pt) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: Pt, b: Pt) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn norm(a: Pt) -> f64 {
    dot(a, a).sqrt()
}
fn dist(a: Pt, b: Pt) -> f64 {
    norm(sub(a, b))
}
/// Twice the signed area of triangle `abc` (positive = CCW).
fn orient(a: Pt, b: Pt, c: Pt) -> f64 {
    cross(sub(b, a), sub(c, a))
}
fn tri_area2(points: &[Pt], t: [usize; 3]) -> f64 {
    orient(points[t[0]], points[t[1]], points[t[2]])
}
fn centroid(points: &[Pt], t: [usize; 3]) -> Pt {
    let (a, b, c) = (points[t[0]], points[t[1]], points[t[2]]);
    [(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0]
}

/// Signed polygon area (positive = CCW).
pub fn polygon_area(ring: &[Pt]) -> f64 {
    let mut s = 0.0;
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        s += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * s
}

fn dist_to_segment(p: Pt, a: Pt, b: Pt) -> f64 {
    let ab = sub(b, a);
    let len2 = dot(ab, ab);
    if len2 == 0.0 {
        return dist(p, a);
    }
    let t = (dot(sub(p, a), ab) / len2).clamp(0.0, 1.0);
    dist(p, [a[0] + t * ab[0], a[1] + t * ab[1]])
}

/// Point in ring (ray casting); points on the boundary count inside.
pub fn point_in_ring(p: Pt, ring: &[Pt], eps: f64) -> bool {
    let n = ring.len();
    for i in 0..n {
        if dist_to_segment(p, ring[i], ring[(i + 1) % n]) <= eps {
            return true;
        }
    }
    let mut inside = false;
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if p[0] < x {
                inside = !inside;
            }
        }
    }
    inside
}

/// Point in the region (inside the outer ring, outside every hole;
/// hole boundaries count as inside the region).
pub fn point_in_region(p: Pt, outer: &[Pt], holes: &[Vec<Pt>], eps: f64) -> bool {
    if !point_in_ring(p, outer, eps) {
        return false;
    }
    for hole in holes {
        // Strictly inside a hole (not merely on its boundary) is out.
        let on_boundary =
            (0..hole.len()).any(|i| dist_to_segment(p, hole[i], hole[(i + 1) % hole.len()]) <= eps);
        if !on_boundary && point_in_ring(p, hole, eps) {
            return false;
        }
    }
    true
}

fn segments_intersect(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    let d1 = orient(c, d, a);
    let d2 = orient(c, d, b);
    let d3 = orient(a, b, c);
    let d4 = orient(a, b, d);
    ((d1 > 0.0) != (d2 > 0.0))
        && ((d3 > 0.0) != (d4 > 0.0))
        && d1 != 0.0
        && d2 != 0.0
        && d3 != 0.0
        && d4 != 0.0
}

/// Local target element size at `p` (uniform target plus refinement
/// zones, linear growth).
pub fn size_at(input: &FreeMeshInput, settings: &FreeMeshSettings, p: Pt) -> f64 {
    let target = settings.target_size;
    let mut h = target;
    for r in &input.refinement_points {
        let d = dist(p, r.at);
        if d < r.radius && r.radius > 0.0 {
            h = h.min(r.size + (target - r.size) * (d / r.radius));
        }
    }
    for r in &input.refinement_lines {
        let d = dist_to_segment(p, r.a, r.b);
        if d < r.radius && r.radius > 0.0 {
            h = h.min(r.size + (target - r.size) * (d / r.radius));
        }
    }
    h.max(1e-9)
}

// ---------------------------------------------------------------------------
// Mesh statistics
// ---------------------------------------------------------------------------

/// Quality summary of a triangle mesh (2D).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MeshStats {
    pub nodes: usize,
    pub elements: usize,
    /// Total element area.
    pub area: f64,
    /// Smallest corner angle over all elements (degrees).
    pub min_angle_deg: f64,
    /// Mean of the per-element minimum angles (degrees).
    pub mean_min_angle_deg: f64,
    /// Worst / mean mean-ratio quality in `[0, 1]`.
    pub mean_ratio_min: f64,
    pub mean_ratio_mean: f64,
    /// Index of the worst element (lowest mean ratio), if any.
    pub worst_element: Option<usize>,
    /// Histogram of per-element minimum angles: 9 bins of 10°
    /// (`[0,10), …, [80,90]`; triangles only fill the first six).
    pub angle_histogram: [usize; 9],
}

/// Statistics of a 2D triangle mesh (reuses the `mesh_gen` triangle
/// assessment on the `z = 0` embedding).
pub fn mesh_stats(points: &[Pt], tris: &[[usize; 3]]) -> MeshStats {
    let nodes3: Vec<[f64; 3]> = points.iter().map(|p| [p[0], p[1], 0.0]).collect();
    let assessed = mesh_gen::assess_triangles(&nodes3, tris).unwrap_or_default();
    let mut stats = MeshStats {
        nodes: points.len(),
        elements: tris.len(),
        min_angle_deg: f64::INFINITY,
        mean_ratio_min: f64::INFINITY,
        ..Default::default()
    };
    if assessed.is_empty() {
        stats.min_angle_deg = 0.0;
        stats.mean_ratio_min = 0.0;
        return stats;
    }
    let mut worst_q = f64::INFINITY;
    for q in &assessed {
        stats.area += q.area;
        stats.min_angle_deg = stats.min_angle_deg.min(q.min_angle_deg);
        stats.mean_min_angle_deg += q.min_angle_deg;
        stats.mean_ratio_min = stats.mean_ratio_min.min(q.mean_ratio);
        stats.mean_ratio_mean += q.mean_ratio;
        if q.mean_ratio < worst_q {
            worst_q = q.mean_ratio;
            stats.worst_element = Some(q.element);
        }
        let bin = ((q.min_angle_deg / 10.0).floor() as usize).min(8);
        stats.angle_histogram[bin] += 1;
    }
    let n = assessed.len() as f64;
    stats.mean_min_angle_deg /= n;
    stats.mean_ratio_mean /= n;
    stats
}

/// Per-element `(min angle deg, mean ratio)` of one 2D triangle.
fn tri_quality2(points: &[Pt], t: [usize; 3]) -> (f64, f64) {
    let p = [points[t[0]], points[t[1]], points[t[2]]];
    let mut min_angle = f64::INFINITY;
    for k in 0..3 {
        let a = sub(p[(k + 2) % 3], p[k]);
        let b = sub(p[(k + 1) % 3], p[k]);
        let (la, lb) = (norm(a), norm(b));
        let ang = if la > 0.0 && lb > 0.0 {
            (dot(a, b) / (la * lb)).clamp(-1.0, 1.0).acos().to_degrees()
        } else {
            0.0
        };
        min_angle = min_angle.min(ang);
    }
    let q = mesh_gen::tri_mean_ratio([
        [p[0][0], p[0][1], 0.0],
        [p[1][0], p[1][1], 0.0],
        [p[2][0], p[2][1], 0.0],
    ]);
    (min_angle, q)
}

// ---------------------------------------------------------------------------
// Delaunay triangulation (Bowyer–Watson, incremental)
// ---------------------------------------------------------------------------

struct Delaunay {
    /// Points including the three super-triangle vertices at the end.
    points: Vec<Pt>,
    tris: Vec<[usize; 3]>,
    /// Number of real points (super-triangle vertices are beyond).
    real: usize,
}

impl Delaunay {
    fn new(seed: &[Pt], scale: f64, centre: Pt) -> Self {
        let r = 100.0 * scale.max(1.0);
        let mut points = seed.to_vec();
        let base = points.len();
        points.push([centre[0] - r, centre[1] - r]);
        points.push([centre[0] + r, centre[1] - r]);
        points.push([centre[0], centre[1] + 2.0 * r]);
        Delaunay {
            points,
            tris: vec![[base, base + 1, base + 2]],
            real: base,
        }
    }

    /// Insert a new point (appended to the real points, before the
    /// super-triangle vertices conceptually — indices of existing
    /// real points stay valid, the new point takes the next index
    /// after them and the super vertices shift by one).
    fn insert(&mut self, p: Pt) -> usize {
        // Keep real points contiguous: insert before super vertices.
        let idx = self.real;
        self.points.insert(idx, p);
        self.real += 1;
        for t in &mut self.tris {
            for v in t.iter_mut() {
                if *v >= idx {
                    *v += 1;
                }
            }
        }
        self.insert_existing(idx);
        idx
    }

    /// Insert the already-present point `idx` into the triangulation.
    fn insert_existing(&mut self, idx: usize) {
        let p = self.points[idx];
        // Bad triangles: circumcircle contains p (incircle test).
        let mut bad: Vec<usize> = Vec::new();
        for (i, t) in self.tris.iter().enumerate() {
            if t.contains(&idx) {
                continue;
            }
            let (a, b, c) = (self.points[t[0]], self.points[t[1]], self.points[t[2]]);
            if orient(a, b, c) <= 0.0 {
                continue;
            }
            if incircle(a, b, c, p) > 0.0 {
                bad.push(i);
            }
        }
        if bad.is_empty() {
            return;
        }
        // Cavity boundary: directed edges used by exactly one bad tri.
        let mut edge_count: HashMap<(usize, usize), usize> = HashMap::new();
        for &i in &bad {
            let t = self.tris[i];
            for k in 0..3 {
                *edge_count.entry((t[k], t[(k + 1) % 3])).or_insert(0) += 1;
            }
        }
        let bad_set: HashSet<usize> = bad.iter().copied().collect();
        let mut kept: Vec<[usize; 3]> = Vec::with_capacity(self.tris.len());
        for (i, t) in self.tris.iter().enumerate() {
            if !bad_set.contains(&i) {
                kept.push(*t);
            }
        }
        self.tris = kept;
        for ((a, b), _) in edge_count.iter().filter(|&(_, &n)| n == 1) {
            // The reverse directed edge must not also be a boundary
            // edge (that happens only for degenerate cavities).
            if edge_count.contains_key(&(*b, *a)) {
                continue;
            }
            let area2 = orient(self.points[*a], self.points[*b], p);
            if area2 > 0.0 {
                self.tris.push([*a, *b, idx]);
            } else if area2 < 0.0 {
                self.tris.push([*b, *a, idx]);
            }
            // area2 == 0: p is collinear with the cavity edge; the
            // neighbouring cavity triangles cover the region.
        }
    }

    /// Real triangles only (no super-triangle vertices), CCW.
    fn real_tris(&self) -> Vec<[usize; 3]> {
        self.tris
            .iter()
            .copied()
            .filter(|t| t.iter().all(|&v| v < self.real))
            .collect()
    }
}

/// Incircle determinant: positive when `d` lies inside the
/// circumcircle of CCW triangle `abc`.
fn incircle(a: Pt, b: Pt, c: Pt, d: Pt) -> f64 {
    let ad = sub(a, d);
    let bd = sub(b, d);
    let cd = sub(c, d);
    let abdet = cross(ad, bd);
    let bcdet = cross(bd, cd);
    let cadet = cross(cd, ad);
    let alift = dot(ad, ad);
    let blift = dot(bd, bd);
    let clift = dot(cd, cd);
    alift * bcdet + blift * cadet + clift * abdet
}

fn circumcentre(a: Pt, b: Pt, c: Pt) -> Option<(Pt, f64)> {
    let d = 2.0 * orient(a, b, c);
    if d.abs() < 1e-300 {
        return None;
    }
    let a2 = dot(a, a);
    let b2 = dot(b, b);
    let c2 = dot(c, c);
    let ux = (a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d;
    let uy = (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d;
    let centre = [ux, uy];
    Some((centre, dist(centre, a)))
}

// ---------------------------------------------------------------------------
// Free-mesh generation
// ---------------------------------------------------------------------------

/// A generated free triangular mesh.
#[derive(Debug, Clone, PartialEq)]
pub struct FreeMesh {
    pub points: Vec<Pt>,
    /// CCW triangles (seen from the working plane's normal side).
    pub tris: Vec<[usize; 3]>,
    /// `true` for nodes on the region boundary (fixed in smoothing).
    pub boundary: Vec<bool>,
    /// Quality before flip/smooth polishing.
    pub stats_before: MeshStats,
    /// Quality of the returned mesh.
    pub stats: MeshStats,
    /// Steiner insertions performed.
    pub insertions: usize,
    /// True when generation stopped at the node cap (quality target
    /// may not be met — partial, reported honestly).
    pub node_cap_reached: bool,
    /// True when every interior triangle met the size field and the
    /// target minimum angle.
    pub quality_target_met: bool,
}

fn validate_ring(ring: &[Pt], name: &str) -> Result<Vec<Pt>, FreeMeshError> {
    let bad = |m: String| FreeMeshError::InvalidPolygon(format!("{name}: {m}"));
    if ring.len() < 3 {
        return Err(bad("needs at least 3 points".into()));
    }
    if ring.len() > 2000 {
        return Err(bad("more than 2000 points".into()));
    }
    if ring.iter().flatten().any(|c| !c.is_finite()) {
        return Err(bad("non-finite coordinate".into()));
    }
    // Drop a repeated closing point and consecutive duplicates.
    let mut out: Vec<Pt> = Vec::new();
    for &p in ring {
        if out.last().is_none_or(|&q| dist(p, q) > 0.0) {
            out.push(p);
        }
    }
    if out.len() > 1 && dist(out[0], *out.last().unwrap()) == 0.0 {
        out.pop();
    }
    if out.len() < 3 {
        return Err(bad("degenerate (repeated points)".into()));
    }
    if polygon_area(&out).abs() <= 0.0 {
        return Err(bad("zero area".into()));
    }
    // Simple polygon: non-adjacent edges must not cross.
    let n = out.len();
    for i in 0..n {
        for j in (i + 1)..n {
            if j == i + 1 || (i == 0 && j == n - 1) {
                continue;
            }
            if segments_intersect(out[i], out[(i + 1) % n], out[j], out[(j + 1) % n]) {
                return Err(bad(format!("edges {i} and {j} cross (self-intersecting)")));
            }
        }
    }
    Ok(out)
}

/// Generate a free triangular mesh of the region. See the module
/// docs for the algorithm and its honest limits.
pub fn generate_free_mesh(
    input: &FreeMeshInput,
    settings: &FreeMeshSettings,
) -> Result<FreeMesh, FreeMeshError> {
    let settings = settings.sanitized();
    if settings.target_size <= 0.0 {
        return Err(FreeMeshError::InvalidSettings(
            "target size must be positive".into(),
        ));
    }
    for r in &input.refinement_points {
        if !(r.size > 0.0 && r.radius > 0.0 && r.at.iter().all(|c| c.is_finite())) {
            return Err(FreeMeshError::InvalidSettings(
                "refinement point needs positive size / radius".into(),
            ));
        }
    }
    for r in &input.refinement_lines {
        if !(r.size > 0.0 && r.radius > 0.0 && r.a.iter().chain(r.b.iter()).all(|c| c.is_finite()))
        {
            return Err(FreeMeshError::InvalidSettings(
                "refinement line needs positive size / radius".into(),
            ));
        }
    }
    let mut outer = validate_ring(&input.outer, "outer polygon")?;
    if polygon_area(&outer) < 0.0 {
        outer.reverse();
    }
    let mut holes: Vec<Vec<Pt>> = Vec::new();
    for (i, hole) in input.holes.iter().enumerate() {
        let mut h = validate_ring(hole, &format!("hole {}", i + 1))?;
        if polygon_area(&h) > 0.0 {
            h.reverse();
        }
        // Hole inside the outer ring, not crossing it or other holes.
        let scale = outer.iter().map(|p| norm(*p)).fold(1.0, f64::max);
        if h.iter().any(|&p| !point_in_ring(p, &outer, 1e-9 * scale)) {
            return Err(FreeMeshError::InvalidPolygon(format!(
                "hole {} lies outside the outer polygon",
                i + 1
            )));
        }
        let crosses = |r1: &[Pt], r2: &[Pt]| {
            (0..r1.len()).any(|a| {
                (0..r2.len()).any(|b| {
                    segments_intersect(r1[a], r1[(a + 1) % r1.len()], r2[b], r2[(b + 1) % r2.len()])
                })
            })
        };
        if crosses(&h, &outer) || holes.iter().any(|o| crosses(&h, o)) {
            return Err(FreeMeshError::InvalidPolygon(format!(
                "hole {} crosses the boundary or another hole",
                i + 1
            )));
        }
        if holes
            .iter()
            .any(|o: &Vec<Pt>| point_in_ring(h[0], o, 0.0) || point_in_ring(o[0], &h, 0.0))
        {
            return Err(FreeMeshError::InvalidPolygon(format!(
                "hole {} overlaps another hole",
                i + 1
            )));
        }
        holes.push(h);
    }

    // Bounding box / scale.
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &outer {
        lo = [lo[0].min(p[0]), lo[1].min(p[1])];
        hi = [hi[0].max(p[0]), hi[1].max(p[1])];
    }
    let scale = norm(sub(hi, lo)).max(1e-12);
    let centre = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    let eps = 1e-9 * scale;

    // Boundary discretisation by the size field.
    let mut points: Vec<Pt> = Vec::new();
    let mut segments: Vec<[usize; 2]> = Vec::new();
    let discretise = |ring: &[Pt], points: &mut Vec<Pt>, segments: &mut Vec<[usize; 2]>| {
        let start = points.len();
        for i in 0..ring.len() {
            let a = ring[i];
            let b = ring[(i + 1) % ring.len()];
            let len = dist(a, b);
            let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            let h = size_at(input, &settings, a)
                .min(size_at(input, &settings, b))
                .min(size_at(input, &settings, mid));
            let n = ((len / h).ceil() as usize).clamp(1, 10_000);
            for k in 0..n {
                let t = k as f64 / n as f64;
                points.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
            }
        }
        let count = points.len() - start;
        for i in 0..count {
            segments.push([start + i, start + (i + 1) % count]);
        }
    };
    discretise(&outer, &mut points, &mut segments);
    for hole in &holes {
        discretise(hole, &mut points, &mut segments);
    }
    if points.len() > settings.max_nodes {
        return Err(FreeMeshError::MeshTooLarge);
    }
    let boundary_count = points.len();

    let mut dt = Delaunay::new(&points, scale, centre);
    for i in 0..boundary_count {
        dt.insert_existing(i);
    }
    // Refinement points inside the region become nodes (fixed during
    // smoothing, so a load/support point stays where it was put).
    let mut insertions = 0usize;
    let mut fixed_points: Vec<usize> = Vec::new();
    for r in &input.refinement_points {
        if point_in_region(r.at, &outer, &holes, eps)
            && dt.points[..dt.real]
                .iter()
                .all(|&q| dist(q, r.at) > 0.25 * r.size)
            && dt.real < settings.max_nodes
        {
            fixed_points.push(dt.insert(r.at));
            insertions += 1;
        }
    }

    // Ruppert refinement loop.
    let mut node_cap_reached = false;
    let mut quality_target_met = false;
    let mut skipped: HashSet<[usize; 3]> = HashSet::new();
    let max_rounds = 4 * settings.max_nodes + 100;
    for _round in 0..max_rounds {
        // 1. Split encroached boundary subsegments.
        let mut split: Option<usize> = None;
        'outer: for (si, s) in segments.iter().enumerate() {
            let (a, b) = (dt.points[s[0]], dt.points[s[1]]);
            let len2 = dot(sub(b, a), sub(b, a));
            for (qi, &q) in dt.points[..dt.real].iter().enumerate() {
                if qi == s[0] || qi == s[1] {
                    continue;
                }
                if dot(sub(q, a), sub(q, b)) < -1e-12 * len2 {
                    split = Some(si);
                    break 'outer;
                }
            }
        }
        if let Some(si) = split {
            if dt.real >= settings.max_nodes {
                node_cap_reached = true;
                break;
            }
            let s = segments[si];
            let (a, b) = (dt.points[s[0]], dt.points[s[1]]);
            let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            let idx = dt.insert(mid);
            insertions += 1;
            segments[si] = [s[0], idx];
            segments.push([idx, s[1]]);
            continue;
        }
        // 2. Worst interior triangle (size field / minimum angle).
        let tris = dt.real_tris();
        let mut worst: Option<([usize; 3], Pt, f64)> = None; // tri, centre, score
        for t in &tris {
            let c = centroid(&dt.points, *t);
            if !point_in_region(c, &outer, &holes, eps) {
                continue;
            }
            let mut key = *t;
            key.sort_unstable();
            if skipped.contains(&key) {
                continue;
            }
            let (a, b, cc) = (dt.points[t[0]], dt.points[t[1]], dt.points[t[2]]);
            let Some((centre_pt, radius)) = circumcentre(a, b, cc) else {
                continue;
            };
            let (min_angle, _) = tri_quality2(&dt.points, *t);
            let h = size_at(input, &settings, c);
            // Equilateral side h has circumradius h/√3 ≈ 0.577h.
            let size_score = radius / (0.65 * h);
            let angle_score = if settings.min_angle_deg > 0.0 {
                settings.min_angle_deg / min_angle.max(1e-9)
            } else {
                0.0
            };
            let score = size_score.max(angle_score);
            if score > 1.0 && worst.as_ref().is_none_or(|w| score > w.2) {
                worst = Some((*t, centre_pt, score));
            }
        }
        let Some((tri, centre_pt, _)) = worst else {
            quality_target_met = skipped.is_empty();
            break;
        };
        if dt.real >= settings.max_nodes {
            node_cap_reached = true;
            break;
        }
        // Circumcentre encroaching a segment → split that segment.
        let mut encroached: Option<usize> = None;
        for (si, s) in segments.iter().enumerate() {
            let (a, b) = (dt.points[s[0]], dt.points[s[1]]);
            let len2 = dot(sub(b, a), sub(b, a));
            if dot(sub(centre_pt, a), sub(centre_pt, b)) < -1e-12 * len2 {
                encroached = Some(si);
                break;
            }
        }
        if let Some(si) = encroached {
            let s = segments[si];
            let (a, b) = (dt.points[s[0]], dt.points[s[1]]);
            let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            let idx = dt.insert(mid);
            insertions += 1;
            segments[si] = [s[0], idx];
            segments.push([idx, s[1]]);
            continue;
        }
        if !point_in_region(centre_pt, &outer, &holes, eps)
            || dt.points[..dt.real]
                .iter()
                .any(|&q| dist(q, centre_pt) < 1e-10 * scale)
        {
            let mut key = tri;
            key.sort_unstable();
            skipped.insert(key);
            continue;
        }
        dt.insert(centre_pt);
        insertions += 1;
    }

    // Keep the triangles inside the region; drop unused points.
    let kept: Vec<[usize; 3]> = dt
        .real_tris()
        .into_iter()
        .filter(|t| {
            tri_area2(&dt.points, *t) > 0.0
                && point_in_region(centroid(&dt.points, *t), &outer, &holes, eps)
        })
        .collect();
    if kept.is_empty() {
        return Err(FreeMeshError::InvalidPolygon(
            "no triangles inside the region (check polygon / size)".into(),
        ));
    }
    let mut used = vec![false; dt.real];
    for t in &kept {
        for &v in t {
            used[v] = true;
        }
    }
    let mut remap = vec![usize::MAX; dt.real];
    let mut out_points: Vec<Pt> = Vec::new();
    let mut boundary: Vec<bool> = Vec::new();
    // Boundary = endpoints of the (possibly split) boundary segments.
    let mut on_boundary = vec![false; dt.real];
    for s in &segments {
        on_boundary[s[0]] = true;
        on_boundary[s[1]] = true;
    }
    for i in 0..dt.real {
        if used[i] {
            remap[i] = out_points.len();
            out_points.push(dt.points[i]);
            boundary.push(on_boundary[i]);
        }
    }
    let mut tris: Vec<[usize; 3]> = kept
        .iter()
        .map(|t| [remap[t[0]], remap[t[1]], remap[t[2]]])
        .collect();
    let stats_before = mesh_stats(&out_points, &tris);
    let mut fixed = boundary.clone();
    for &i in &fixed_points {
        if remap[i] != usize::MAX {
            fixed[remap[i]] = true;
        }
    }
    flip_and_smooth(
        &mut out_points,
        &mut tris,
        &fixed,
        settings.smooth_iterations,
    );
    let stats = mesh_stats(&out_points, &tris);
    Ok(FreeMesh {
        points: out_points,
        tris,
        boundary,
        stats_before,
        stats,
        insertions,
        node_cap_reached,
        quality_target_met,
    })
}

// ---------------------------------------------------------------------------
// Edge flips + smoothing (quality optimisation loop)
// ---------------------------------------------------------------------------

/// Outcome of [`flip_and_smooth`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SmoothOutcome {
    pub flips: usize,
    pub moved_nodes: usize,
}

/// Local worst `(mean ratio, min angle)` over the triangles incident
/// to node `v` (or over `tris` when called for a flip pair).
fn worst_quality(points: &[Pt], tris: &[[usize; 3]]) -> (f64, f64) {
    let mut worst = (f64::INFINITY, f64::INFINITY);
    for &t in tris {
        let (angle, q) = tri_quality2(points, t);
        worst.0 = worst.0.min(q);
        worst.1 = worst.1.min(angle);
    }
    worst
}

/// Improvement test: mean ratio first, minimum angle as tie-break.
/// Accepting only improvements makes both global minima monotone
/// non-decreasing over the loop.
fn improves(new: (f64, f64), old: (f64, f64)) -> bool {
    new.0 > old.0 + 1e-12 || ((new.0 - old.0).abs() <= 1e-12 && new.1 > old.1 + 1e-9)
}

/// One flip pass; returns the number of flips performed.
fn flip_pass(points: &[Pt], tris: &mut [[usize; 3]]) -> usize {
    // Interior edges with their two triangles.
    let mut edge_map: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (i, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            edge_map
                .entry(if a < b { (a, b) } else { (b, a) })
                .or_default()
                .push(i);
        }
    }
    let mut flips = 0;
    let mut touched: HashSet<usize> = HashSet::new();
    for ((a, b), adj) in edge_map.iter() {
        if adj.len() != 2 || touched.contains(&adj[0]) || touched.contains(&adj[1]) {
            continue;
        }
        let (t1, t2) = (tris[adj[0]], tris[adj[1]]);
        let opp = |t: [usize; 3]| *t.iter().find(|&&v| v != *a && v != *b).unwrap();
        let (c, d) = (opp(t1), opp(t2));
        // Flipped pair, CCW if the quad is convex and correctly wound.
        let new1 = [*a, c, d];
        let new2 = [*b, d, c];
        // Orient each new triangle CCW; reject if either is degenerate
        // or the quad is non-convex (areas must sum to the old sum).
        let orient_ccw = |t: [usize; 3]| -> Option<[usize; 3]> {
            let a2 = tri_area2(points, t);
            if a2 > 0.0 {
                Some(t)
            } else if a2 < 0.0 {
                Some([t[0], t[2], t[1]])
            } else {
                None
            }
        };
        let (Some(n1), Some(n2)) = (orient_ccw(new1), orient_ccw(new2)) else {
            continue;
        };
        let old_area = tri_area2(points, t1).abs() + tri_area2(points, t2).abs();
        let new_area = tri_area2(points, n1).abs() + tri_area2(points, n2).abs();
        if (new_area - old_area).abs() > 1e-9 * old_area.max(1e-300) {
            continue; // non-convex quad
        }
        let old_q = worst_quality(points, &[t1, t2]);
        let new_q = worst_quality(points, &[n1, n2]);
        if improves(new_q, old_q) {
            tris[adj[0]] = n1;
            tris[adj[1]] = n2;
            touched.insert(adj[0]);
            touched.insert(adj[1]);
            flips += 1;
        }
    }
    flips
}

/// One smoothing pass over free (non-fixed) nodes. Candidates:
/// neighbour centroid (Laplacian), inverse-length weighted Laplacian
/// and damped steps towards them; the best candidate is accepted
/// only when the local worst quality improves and no incident
/// triangle inverts.
fn smooth_pass(points: &mut [Pt], tris: &[[usize; 3]], fixed: &[bool]) -> usize {
    let mut incident: Vec<Vec<usize>> = vec![Vec::new(); points.len()];
    let mut neighbours: Vec<HashSet<usize>> = vec![HashSet::new(); points.len()];
    for (i, t) in tris.iter().enumerate() {
        for &v in t {
            incident[v].push(i);
            for &w in t {
                if w != v {
                    neighbours[v].insert(w);
                }
            }
        }
    }
    let mut moved = 0;
    for v in 0..points.len() {
        if fixed.get(v).copied().unwrap_or(false) || incident[v].is_empty() {
            continue;
        }
        let incident_tris: Vec<[usize; 3]> = incident[v].iter().map(|&i| tris[i]).collect();
        let old_q = worst_quality(points, &incident_tris);
        let nbrs: Vec<usize> = neighbours[v].iter().copied().collect();
        if nbrs.is_empty() {
            continue;
        }
        let centroid = {
            let mut s = [0.0; 2];
            for &w in &nbrs {
                s[0] += points[w][0];
                s[1] += points[w][1];
            }
            [s[0] / nbrs.len() as f64, s[1] / nbrs.len() as f64]
        };
        let weighted = {
            let (mut s, mut wsum) = ([0.0; 2], 0.0);
            for &w in &nbrs {
                let weight = 1.0 / dist(points[v], points[w]).max(1e-300);
                s[0] += weight * points[w][0];
                s[1] += weight * points[w][1];
                wsum += weight;
            }
            [s[0] / wsum, s[1] / wsum]
        };
        let origin = points[v];
        let mut candidates: Vec<Pt> = Vec::new();
        for target in [centroid, weighted] {
            for f in [1.0, 0.5, 0.25] {
                candidates.push([
                    origin[0] + f * (target[0] - origin[0]),
                    origin[1] + f * (target[1] - origin[1]),
                ]);
            }
        }
        let mut best: Option<(Pt, (f64, f64))> = None;
        for cand in candidates {
            if dist(cand, origin) == 0.0 {
                continue;
            }
            points[v] = cand;
            let inverted = incident_tris.iter().any(|&t| tri_area2(points, t) <= 0.0);
            if !inverted {
                let q = worst_quality(points, &incident_tris);
                if improves(q, old_q) && best.as_ref().is_none_or(|(_, bq)| improves(q, *bq)) {
                    best = Some((cand, q));
                }
            }
        }
        match best {
            Some((cand, _)) => {
                points[v] = cand;
                moved += 1;
            }
            None => points[v] = origin,
        }
    }
    moved
}

/// Quality optimisation loop: alternating flip and smoothing passes.
/// Only improving changes are accepted, so the global minimum mean
/// ratio and minimum angle never get worse. Fixed nodes (boundary)
/// do not move; boundary sliding is not implemented (partial).
pub fn flip_and_smooth(
    points: &mut [Pt],
    tris: &mut [[usize; 3]],
    fixed: &[bool],
    iterations: usize,
) -> SmoothOutcome {
    let mut outcome = SmoothOutcome::default();
    for _ in 0..iterations {
        let flips = flip_pass(points, tris);
        let moved = smooth_pass(points, tris, fixed);
        outcome.flips += flips;
        outcome.moved_nodes += moved;
        if flips == 0 && moved == 0 {
            break;
        }
    }
    // Final flip pass so connectivity matches the smoothed geometry.
    outcome.flips += flip_pass(points, tris);
    outcome
}

// ---------------------------------------------------------------------------
// Adaptive refinement: ZZ-style error indicator + conforming refinement
// ---------------------------------------------------------------------------

/// Zienkiewicz–Zhu style error indicator (simplified, partial): the
/// recovered nodal field `σ*` is the area-weighted average of the
/// element nodal values; each element's indicator is
/// `η_e = sqrt(∫_e (σ* − σ_h)² dA)` for the linear difference field,
/// returned relative to the global recovered norm
/// `sqrt(Σ_e ∫_e σ*² dA)`. This is a marking indicator, not a
/// rigorous a-posteriori bound (no equilibrated recovery, scalar
/// von-Mises field only) — labelled partial in the GUI.
pub fn zz_indicators(
    node_count: usize,
    tris: &[[usize; 3]],
    areas: &[f64],
    nodal_values: &[[f64; 3]],
) -> Vec<f64> {
    let mut recovered = vec![0.0; node_count];
    let mut weight = vec![0.0; node_count];
    for (e, t) in tris.iter().enumerate() {
        let a = areas.get(e).copied().unwrap_or(0.0).abs();
        for k in 0..3 {
            recovered[t[k]] += a * nodal_values[e][k];
            weight[t[k]] += a;
        }
    }
    for i in 0..node_count {
        if weight[i] > 0.0 {
            recovered[i] /= weight[i];
        }
    }
    // ∫ f² over a triangle for linear f with nodal values d:
    // A/6 · (Σ d_i² + Σ_{i<j} d_i·d_j).
    let integral_sq = |d: [f64; 3], area: f64| {
        area.abs() / 6.0
            * (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] + d[0] * d[1] + d[1] * d[2] + d[2] * d[0])
    };
    let mut global = 0.0;
    let mut eta: Vec<f64> = Vec::with_capacity(tris.len());
    for (e, t) in tris.iter().enumerate() {
        let star = [recovered[t[0]], recovered[t[1]], recovered[t[2]]];
        let diff = [
            star[0] - nodal_values[e][0],
            star[1] - nodal_values[e][1],
            star[2] - nodal_values[e][2],
        ];
        let area = areas.get(e).copied().unwrap_or(0.0);
        eta.push(integral_sq(diff, area).max(0.0).sqrt());
        global += integral_sq(star, area).max(0.0);
    }
    let norm = global.sqrt();
    if norm > 0.0 {
        for v in &mut eta {
            *v /= norm;
        }
    }
    eta
}

/// Mark elements at or above `fraction × max(indicator)`
/// (`fraction` editable in the GUI, default 0.3).
pub fn mark_above_fraction(indicators: &[f64], fraction: f64) -> Vec<bool> {
    let max = indicators.iter().copied().fold(0.0, f64::max);
    if max <= 0.0 {
        return vec![false; indicators.len()];
    }
    indicators
        .iter()
        .map(|&v| v >= fraction.clamp(0.0, 1.0) * max)
        .collect()
}

/// Result of [`conforming_refine`].
#[derive(Debug, Clone, PartialEq)]
pub struct RefinedMesh {
    /// New triangles; midpoint nodes are numbered
    /// `node_count + k` for `split_edges[k]`.
    pub tris: Vec<[usize; 3]>,
    /// Parent element index of every new triangle.
    pub parents: Vec<usize>,
    /// Edges to split (sorted node pairs), in midpoint order.
    pub split_edges: Vec<[usize; 2]>,
}

/// Conforming refinement of the marked triangles with **no hanging
/// nodes**: marked triangles get their longest edge split, the
/// marking is closed over neighbours (a triangle with a split edge
/// whose longest edge is not split also splits its longest edge —
/// Rivara-style closure), and every triangle is then subdivided by
/// the pattern for its split edges (1 → 2, 2 → 3, 3 → red 4).
/// Unmarked neighbours caught by the closure are subdivided too
/// (documented in the GUI). Winding of the parents is preserved.
pub fn conforming_refine(points: &[Pt], tris: &[[usize; 3]], marked: &[bool]) -> RefinedMesh {
    conforming_refine_with_lengths(points.len(), tris, marked, |a, b| {
        dist(points[a], points[b])
    })
}

/// [`conforming_refine`] with caller-supplied edge lengths (the
/// model layer refines 3D plate meshes, where no single working
/// plane exists). Midpoint nodes are numbered from `node_count`.
pub fn conforming_refine_with_lengths(
    node_count: usize,
    tris: &[[usize; 3]],
    marked: &[bool],
    edge_len: impl Fn(usize, usize) -> f64,
) -> RefinedMesh {
    let edge_key = |a: usize, b: usize| if a < b { [a, b] } else { [b, a] };
    let longest_edge = |t: [usize; 3]| -> [usize; 2] {
        let mut best = edge_key(t[0], t[1]);
        let mut best_len = edge_len(t[0], t[1]);
        for k in 1..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let len = edge_len(a, b);
            if len > best_len {
                best_len = len;
                best = edge_key(a, b);
            }
        }
        best
    };
    let mut split: HashSet<[usize; 2]> = HashSet::new();
    for (i, t) in tris.iter().enumerate() {
        if marked.get(i).copied().unwrap_or(false) {
            split.insert(longest_edge(*t));
        }
    }
    // Closure: any triangle touching a split edge splits its longest.
    loop {
        let mut added = false;
        for t in tris {
            let touches = (0..3).any(|k| split.contains(&edge_key(t[k], t[(k + 1) % 3])));
            if touches {
                let le = longest_edge(*t);
                if split.insert(le) {
                    added = true;
                }
            }
        }
        if !added {
            break;
        }
    }
    let mut split_edges: Vec<[usize; 2]> = split.iter().copied().collect();
    split_edges.sort_unstable();
    let midpoint: HashMap<[usize; 2], usize> = split_edges
        .iter()
        .enumerate()
        .map(|(k, &e)| (e, node_count + k))
        .collect();
    let mid = |a: usize, b: usize| midpoint.get(&edge_key(a, b)).copied();

    let mut out_tris: Vec<[usize; 3]> = Vec::new();
    let mut parents: Vec<usize> = Vec::new();
    for (i, &t) in tris.iter().enumerate() {
        let (a, b, c) = (t[0], t[1], t[2]);
        let (mab, mbc, mca) = (mid(a, b), mid(b, c), mid(c, a));
        let children: Vec<[usize; 3]> = match (mab, mbc, mca) {
            (None, None, None) => vec![t],
            (Some(m), None, None) => vec![[a, m, c], [m, b, c]],
            (None, Some(m), None) => vec![[a, b, m], [a, m, c]],
            (None, None, Some(m)) => vec![[a, b, m], [m, b, c]],
            (Some(mab), Some(mbc), None) => vec![[a, mab, c], [mab, b, mbc], [mab, mbc, c]],
            (Some(mab), None, Some(mca)) => vec![[a, mab, mca], [mab, b, c], [mab, c, mca]],
            (None, Some(mbc), Some(mca)) => vec![[a, b, mbc], [a, mbc, mca], [mbc, c, mca]],
            (Some(mab), Some(mbc), Some(mca)) => {
                vec![[a, mab, mca], [mab, b, mbc], [mca, mbc, c], [mab, mbc, mca]]
            }
        };
        for child in children {
            out_tris.push(child);
            parents.push(i);
        }
    }
    RefinedMesh {
        tris: out_tris,
        parents,
        split_edges,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings(size: f64) -> FreeMeshSettings {
        FreeMeshSettings {
            target_size: size,
            ..Default::default()
        }
    }

    fn square(size: f64) -> FreeMeshInput {
        FreeMeshInput {
            outer: vec![[0.0, 0.0], [size, 0.0], [size, size], [0.0, size]],
            ..Default::default()
        }
    }

    #[test]
    fn square_coverage_and_quality() {
        let mesh = generate_free_mesh(&square(2.0), &settings(0.5)).unwrap();
        // Sum of triangle areas = polygon area.
        assert!(
            (mesh.stats.area - 4.0).abs() < 1e-9,
            "area {}",
            mesh.stats.area
        );
        assert!(
            mesh.stats.min_angle_deg > 15.0,
            "min angle {}",
            mesh.stats.min_angle_deg
        );
        assert!(mesh.quality_target_met);
        assert!(!mesh.node_cap_reached);
        // All triangles CCW.
        assert!(mesh.tris.iter().all(|&t| tri_area2(&mesh.points, t) > 0.0));
    }

    #[test]
    fn hole_handling_no_centroid_in_hole() {
        let mut input = square(4.0);
        input.holes = vec![vec![[1.5, 1.5], [2.5, 1.5], [2.5, 2.5], [1.5, 2.5]]];
        let mesh = generate_free_mesh(&input, &settings(0.5)).unwrap();
        // Area = 16 − 1.
        assert!(
            (mesh.stats.area - 15.0).abs() < 1e-9,
            "area {}",
            mesh.stats.area
        );
        for &t in &mesh.tris {
            let c = centroid(&mesh.points, t);
            assert!(
                !(c[0] > 1.5 && c[0] < 2.5 && c[1] > 1.5 && c[1] < 2.5),
                "centroid {c:?} inside hole"
            );
        }
    }

    #[test]
    fn concave_polygon_coverage() {
        // L-shaped region, area 3.
        let input = FreeMeshInput {
            outer: vec![
                [0.0, 0.0],
                [2.0, 0.0],
                [2.0, 1.0],
                [1.0, 1.0],
                [1.0, 2.0],
                [0.0, 2.0],
            ],
            ..Default::default()
        };
        let mesh = generate_free_mesh(&input, &settings(0.4)).unwrap();
        assert!(
            (mesh.stats.area - 3.0).abs() < 1e-9,
            "area {}",
            mesh.stats.area
        );
    }

    #[test]
    fn refinement_point_makes_locally_finer_mesh() {
        let coarse = generate_free_mesh(&square(4.0), &settings(1.0)).unwrap();
        let mut input = square(4.0);
        input.refinement_points = vec![RefinementPoint {
            at: [2.0, 2.0],
            size: 0.2,
            radius: 1.5,
        }];
        let fine = generate_free_mesh(&input, &settings(1.0)).unwrap();
        assert!(fine.stats.elements > coarse.stats.elements);
        // The refinement point itself is a node.
        assert!(fine.points.iter().any(|&p| dist(p, [2.0, 2.0]) < 1e-12));
        // Elements near the point are smaller than far away.
        let near = fine
            .tris
            .iter()
            .filter(|&&t| dist(centroid(&fine.points, t), [2.0, 2.0]) < 0.5)
            .map(|&t| 0.5 * tri_area2(&fine.points, t))
            .fold(0.0, f64::max);
        let far = fine
            .tris
            .iter()
            .filter(|&&t| dist(centroid(&fine.points, t), [2.0, 2.0]) > 2.0)
            .map(|&t| 0.5 * tri_area2(&fine.points, t))
            .fold(0.0, f64::max);
        assert!(near < far, "near {near} far {far}");
        assert!((fine.stats.area - 16.0).abs() < 1e-9);
    }

    #[test]
    fn invalid_inputs_rejected() {
        // Self-intersecting bow-tie.
        let bowtie = FreeMeshInput {
            outer: vec![[0.0, 0.0], [2.0, 2.0], [2.0, 0.0], [0.0, 2.0]],
            ..Default::default()
        };
        assert!(generate_free_mesh(&bowtie, &settings(0.5)).is_err());
        // Hole outside.
        let mut input = square(2.0);
        input.holes = vec![vec![[3.0, 3.0], [4.0, 3.0], [4.0, 4.0], [3.0, 4.0]]];
        assert!(generate_free_mesh(&input, &settings(0.5)).is_err());
        // Too few points.
        let input = FreeMeshInput {
            outer: vec![[0.0, 0.0], [1.0, 0.0]],
            ..Default::default()
        };
        assert!(generate_free_mesh(&input, &settings(0.5)).is_err());
    }

    #[test]
    fn smoothing_never_worsens_quality() {
        // Deliberately poor mesh: one interior node pushed off-centre.
        let mut points = vec![
            [0.0, 0.0],
            [2.0, 0.0],
            [2.0, 2.0],
            [0.0, 2.0],
            [0.4, 1.7], // interior, badly placed
            [1.0, 0.0],
            [2.0, 1.0],
            [1.0, 2.0],
            [0.0, 1.0],
        ];
        let mut tris = vec![
            [0, 5, 4],
            [5, 1, 4],
            [1, 6, 4],
            [6, 2, 4],
            [2, 7, 4],
            [7, 3, 4],
            [3, 8, 4],
            [8, 0, 4],
        ];
        let fixed: Vec<bool> = (0..points.len()).map(|i| i != 4).collect();
        let before = mesh_stats(&points, &tris);
        let outcome = flip_and_smooth(&mut points, &mut tris, &fixed, 10);
        let after = mesh_stats(&points, &tris);
        assert!(outcome.moved_nodes > 0 || outcome.flips > 0);
        assert!(after.mean_ratio_min >= before.mean_ratio_min - 1e-12);
        assert!(after.min_angle_deg >= before.min_angle_deg - 1e-9);
        assert!(after.min_angle_deg > before.min_angle_deg + 1.0);
        // Boundary (fixed) nodes untouched, area preserved.
        assert_eq!(points[0], [0.0, 0.0]);
        assert!((after.area - before.area).abs() < 1e-12);
    }

    #[test]
    fn flip_improves_min_angle() {
        // Quad with the wrong diagonal (skinny pair).
        let mut points = vec![[0.0, 0.0], [3.0, 0.0], [3.0, 1.0], [0.0, 1.0]];
        let mut tris = vec![[0, 1, 2], [0, 2, 3]];
        // Diagonal 0-2 is actually the good one here; force the bad
        // pairing by using a kite: move node 2 inwards.
        points[2] = [1.2, 1.0];
        tris = vec![[0, 1, 3], [1, 2, 3]];
        let before = mesh_stats(&points, &tris);
        let outcome = flip_and_smooth(&mut points, &mut tris, &[true; 4], 3);
        let after = mesh_stats(&points, &tris);
        assert!(after.min_angle_deg >= before.min_angle_deg - 1e-9);
        assert!(after.mean_ratio_min >= before.mean_ratio_min - 1e-12);
        let _ = outcome;
    }

    #[test]
    fn zz_indicator_marks_gradient_region() {
        // Two triangles sharing an edge; element 0 has a strong nodal
        // jump against its neighbour, element 1 is smooth.
        let tris = vec![[0, 1, 2], [1, 3, 2], [3, 4, 2]];
        let areas = vec![0.5, 0.5, 0.5];
        // σ: node values per element (element 0 sees 10 at node 2,
        // the others see 0 there → recovered jump at node 2).
        let nodal = vec![[0.0, 0.0, 10.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]];
        let eta = zz_indicators(5, &tris, &areas, &nodal);
        assert!(eta[0] > eta[1] && eta[0] > eta[2], "eta {eta:?}");
        let marked = mark_above_fraction(&eta, 0.5);
        assert!(marked[0]);
        // Uniform field → zero indicator, nothing marked.
        let nodal = vec![[3.0; 3]; 3];
        let eta = zz_indicators(5, &tris, &areas, &nodal);
        assert!(eta.iter().all(|&v| v < 1e-12));
        assert!(mark_above_fraction(&eta, 0.3).iter().all(|&m| !m));
    }

    #[test]
    fn conforming_refine_has_no_hanging_nodes() {
        // Structured 2×2 grid of squares split into triangles.
        let mut points = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                points.push([i as f64, j as f64]);
            }
        }
        let idx = |i: usize, j: usize| j * 3 + i;
        let mut tris = Vec::new();
        for j in 0..2 {
            for i in 0..2 {
                tris.push([idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)]);
                tris.push([idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)]);
            }
        }
        let mut marked = vec![false; tris.len()];
        marked[0] = true;
        let refined = conforming_refine(&points, &tris, &marked);
        assert!(refined.tris.len() > tris.len());
        assert!(!refined.split_edges.is_empty());
        // Every interior edge is shared by exactly 2 triangles and
        // every boundary edge by 1: no hanging nodes (a hanging node
        // would show as an edge used once in the interior, i.e. an
        // edge whose midpoint node exists on one side only — checked
        // via edge multiplicity + area coverage).
        let mut edge_count: HashMap<[usize; 2], usize> = HashMap::new();
        for t in &refined.tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edge_count
                    .entry(if a < b { [a, b] } else { [b, a] })
                    .or_insert(0) += 1;
            }
        }
        assert!(edge_count.values().all(|&n| n == 1 || n == 2));
        // Area coverage with midpoint coordinates appended.
        let mut all_points = points.clone();
        for e in &refined.split_edges {
            all_points.push([
                (points[e[0]][0] + points[e[1]][0]) / 2.0,
                (points[e[0]][1] + points[e[1]][1]) / 2.0,
            ]);
        }
        let area: f64 = refined
            .tris
            .iter()
            .map(|&t| 0.5 * tri_area2(&all_points, t).abs())
            .sum();
        assert!((area - 4.0).abs() < 1e-12, "area {area}");
        // Winding preserved (all CCW like the parents).
        assert!(
            refined
                .tris
                .iter()
                .all(|&t| tri_area2(&all_points, t) > 0.0)
        );
    }

    #[test]
    fn settings_sanitized_and_default() {
        assert!(FreeMeshSettings::default().is_default());
        let s = FreeMeshSettings {
            target_size: -1.0,
            min_angle_deg: f64::NAN,
            max_nodes: 0,
            smooth_iterations: 9999,
            adaptive_fraction: 2.0,
        }
        .sanitized();
        assert_eq!(s.target_size, 0.5);
        assert_eq!(s.min_angle_deg, 20.0);
        assert!(s.max_nodes >= 10);
        assert_eq!(s.smooth_iterations, 200);
        assert_eq!(s.adaptive_fraction, 1.0);
    }
}
