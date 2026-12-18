//! Structured mesh generation, mesh quality and beam section stress
//! recovery as pure, GUI-free functions (solids / mesh round).
//!
//! Everything here is dependency-free (`std` only) and operates on plain
//! arrays so the GUI, the model layer and tests can all share it:
//!
//! * nodes are `[f64; 3]` points, connectivity is 0-based `usize` indices;
//! * a quad is ordered counter-clockwise seen from its normal side:
//!   `(0,0), (1,0), (1,1), (0,1)` in its local `(u, v)` parameters;
//! * a hex8 is the bottom quad (counter-clockwise seen from `+w`) followed
//!   by the top quad in the same rotational order:
//!   `(i,j,k), (i+1,j,k), (i+1,j+1,k), (i,j+1,k)` then the `k+1` layer;
//! * a wedge6 is the bottom triangle followed by the top triangle;
//! * grading ("bias") is a geometric spacing ratio per direction:
//!   `1.0` is uniform, `> 1.0` makes spacings grow towards the positive
//!   end of the direction, `< 1.0` makes them shrink towards it.
//!
//! Units are whatever the caller uses, as long as they are consistent
//! (lengths in, stresses = force / length^2 out).

use std::collections::HashMap;
use std::fmt;

/// A 3D point / vector.
pub type Vec3 = [f64; 3];

// ---------------------------------------------------------------------------
// Errors and small vector helpers
// ---------------------------------------------------------------------------

/// Why a mesh-generation / quality / stress call was rejected.
#[derive(Debug, Clone, PartialEq)]
pub enum MeshGenError {
    /// A division / layer count was zero.
    InvalidDivisions,
    /// A bias (geometric grading) ratio was not finite and positive.
    InvalidBias(f64),
    /// A merge tolerance was negative or not finite.
    InvalidTolerance(f64),
    /// A revolve angle was zero or not finite.
    InvalidAngle(f64),
    /// An axis / extrusion vector was zero or not finite.
    DegenerateVector,
    /// A coordinate or force component was not finite.
    NonFiniteInput,
    /// Connectivity referenced a node that does not exist.
    IndexOutOfRange { index: usize, node_count: usize },
    /// The requested mesh is too large to count / allocate.
    MeshTooLarge,
    /// Section properties (area, second moments, torsion constant,
    /// width / depth) were not finite and positive.
    InvalidSection,
    /// No stress points were supplied.
    EmptyStressPoints,
    /// No load combinations were supplied for an envelope.
    EmptyCombinations,
    /// A torsional moment was given but the section has no torsion
    /// constant `J`, so no torsional shear estimate is possible.
    MissingTorsionConstant,
}

impl fmt::Display for MeshGenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MeshGenError::InvalidDivisions => write!(f, "division/layer count must be >= 1"),
            MeshGenError::InvalidBias(r) => {
                write!(f, "bias ratio must be finite and > 0, got {r}")
            }
            MeshGenError::InvalidTolerance(t) => {
                write!(f, "merge tolerance must be finite and >= 0, got {t}")
            }
            MeshGenError::InvalidAngle(a) => {
                write!(f, "revolve angle must be finite and non-zero, got {a}")
            }
            MeshGenError::DegenerateVector => write!(f, "axis/extrusion vector is zero"),
            MeshGenError::NonFiniteInput => write!(f, "input contains a non-finite value"),
            MeshGenError::IndexOutOfRange { index, node_count } => {
                write!(
                    f,
                    "node index {index} out of range (node count {node_count})"
                )
            }
            MeshGenError::MeshTooLarge => write!(f, "requested mesh is too large"),
            MeshGenError::InvalidSection => {
                write!(f, "section properties must be finite and > 0")
            }
            MeshGenError::EmptyStressPoints => write!(f, "no stress points supplied"),
            MeshGenError::EmptyCombinations => write!(f, "no combinations supplied"),
            MeshGenError::MissingTorsionConstant => {
                write!(
                    f,
                    "torsional moment given but section has no torsion constant J"
                )
            }
        }
    }
}

impl std::error::Error for MeshGenError {}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

fn dist(a: Vec3, b: Vec3) -> f64 {
    norm(sub(a, b))
}

fn lerp(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    add(a, scale(sub(b, a), t))
}

fn check_finite_points(points: &[Vec3]) -> Result<(), MeshGenError> {
    if points.iter().flatten().all(|c| c.is_finite()) {
        Ok(())
    } else {
        Err(MeshGenError::NonFiniteInput)
    }
}

fn check_indices<const N: usize>(
    elements: &[[usize; N]],
    node_count: usize,
) -> Result<(), MeshGenError> {
    for element in elements {
        for &index in element {
            if index >= node_count {
                return Err(MeshGenError::IndexOutOfRange { index, node_count });
            }
        }
    }
    Ok(())
}

fn checked_count(factors: &[usize]) -> Result<usize, MeshGenError> {
    factors
        .iter()
        .try_fold(1usize, |acc, &f| acc.checked_mul(f))
        .ok_or(MeshGenError::MeshTooLarge)
}

/// Graded parameter values in `[0, 1]` for `divisions` intervals whose
/// spacings form a geometric progression with ratio `bias`
/// (`spacing[i+1] / spacing[i] == bias`). `bias == 1.0` is uniform.
///
/// Returns `divisions + 1` values, starting at `0.0` and ending at `1.0`.
pub fn graded_parameters(divisions: usize, bias: f64) -> Result<Vec<f64>, MeshGenError> {
    if divisions == 0 {
        return Err(MeshGenError::InvalidDivisions);
    }
    if !bias.is_finite() || bias <= 0.0 {
        return Err(MeshGenError::InvalidBias(bias));
    }
    // Spacing weights bias^i, rescaled so the largest is 1.0: this keeps
    // extreme ratios from overflowing to infinity.
    let weights: Vec<f64> = (0..divisions)
        .map(|i| {
            if bias >= 1.0 {
                bias.powi(i as i32 - (divisions as i32 - 1))
            } else {
                bias.powi(i as i32)
            }
        })
        .collect();
    let total: f64 = weights.iter().sum();
    let mut params = Vec::with_capacity(divisions + 1);
    params.push(0.0);
    let mut acc = 0.0;
    for w in &weights {
        acc += w / total;
        params.push(acc);
    }
    // Pin the end exactly; the accumulated sum may be 0.9999999999.
    if let Some(last) = params.last_mut() {
        *last = 1.0;
    }
    Ok(params)
}

/// Node / element counts, for previews before generating a mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MeshCounts {
    pub node_count: usize,
    pub element_count: usize,
}

// ---------------------------------------------------------------------------
// 1. Structured quad mesh on a quadrilateral region
// ---------------------------------------------------------------------------

/// A structured quad mesh. Node `(i, j)` is at index `j * (nx + 1) + i`.
#[derive(Debug, Clone, PartialEq)]
pub struct QuadMesh {
    pub nodes: Vec<Vec3>,
    pub quads: Vec<[usize; 4]>,
    pub nx: usize,
    pub ny: usize,
}

impl QuadMesh {
    pub fn counts(&self) -> MeshCounts {
        MeshCounts {
            node_count: self.nodes.len(),
            element_count: self.quads.len(),
        }
    }
}

/// Counts for [`generate_quad_mesh`] without generating it.
pub fn quad_mesh_counts(nx: usize, ny: usize) -> Result<MeshCounts, MeshGenError> {
    if nx == 0 || ny == 0 {
        return Err(MeshGenError::InvalidDivisions);
    }
    Ok(MeshCounts {
        node_count: checked_count(&[nx + 1, ny + 1])?,
        element_count: checked_count(&[nx, ny])?,
    })
}

/// Bilinear interpolation of a quad region at parameters `(u, v)`, with
/// corners ordered `(0,0), (1,0), (1,1), (0,1)`.
pub fn bilinear_point(corners: &[Vec3; 4], u: f64, v: f64) -> Vec3 {
    let bottom = lerp(corners[0], corners[1], u);
    let top = lerp(corners[3], corners[2], u);
    lerp(bottom, top, v)
}

/// Structured quad mesh over a (possibly non-planar, but normally planar)
/// quadrilateral region by bilinear interpolation.
///
/// `corners` are ordered counter-clockwise: `(0,0), (1,0), (1,1), (0,1)`.
/// `bias_u` / `bias_v` are geometric grading ratios (see module docs);
/// pass `1.0` for uniform spacing. Generated quads are counter-clockwise
/// with respect to the corner ordering.
pub fn generate_quad_mesh(
    corners: [Vec3; 4],
    nx: usize,
    ny: usize,
    bias_u: f64,
    bias_v: f64,
) -> Result<QuadMesh, MeshGenError> {
    check_finite_points(&corners)?;
    let counts = quad_mesh_counts(nx, ny)?;
    let us = graded_parameters(nx, bias_u)?;
    let vs = graded_parameters(ny, bias_v)?;

    let mut nodes = Vec::with_capacity(counts.node_count);
    for &v in &vs {
        for &u in &us {
            nodes.push(bilinear_point(&corners, u, v));
        }
    }
    let node = |i: usize, j: usize| j * (nx + 1) + i;
    let mut quads = Vec::with_capacity(counts.element_count);
    for j in 0..ny {
        for i in 0..nx {
            quads.push([
                node(i, j),
                node(i + 1, j),
                node(i + 1, j + 1),
                node(i, j + 1),
            ]);
        }
    }
    Ok(QuadMesh {
        nodes,
        quads,
        nx,
        ny,
    })
}

/// Which diagonal splits a quad into two triangles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuadDiagonal {
    /// Diagonal from corner 0 to corner 2.
    Main,
    /// Diagonal from corner 1 to corner 3.
    Anti,
}

/// A triangle mesh (e.g. from splitting a [`QuadMesh`]).
#[derive(Debug, Clone, PartialEq)]
pub struct TriMesh {
    pub nodes: Vec<Vec3>,
    pub tris: Vec<[usize; 3]>,
}

impl TriMesh {
    pub fn counts(&self) -> MeshCounts {
        MeshCounts {
            node_count: self.nodes.len(),
            element_count: self.tris.len(),
        }
    }
}

/// Split every quad of `mesh` into two triangles along `diagonal`,
/// preserving orientation. Nodes are copied unchanged.
pub fn split_quad_mesh_to_tris(mesh: &QuadMesh, diagonal: QuadDiagonal) -> TriMesh {
    let mut tris = Vec::with_capacity(mesh.quads.len() * 2);
    for &[a, b, c, d] in &mesh.quads {
        match diagonal {
            QuadDiagonal::Main => {
                tris.push([a, b, c]);
                tris.push([a, c, d]);
            }
            QuadDiagonal::Anti => {
                tris.push([a, b, d]);
                tris.push([b, c, d]);
            }
        }
    }
    TriMesh {
        nodes: mesh.nodes.clone(),
        tris,
    }
}

// ---------------------------------------------------------------------------
// 2. Structured hex mesh on a box / hexahedral volume
// ---------------------------------------------------------------------------

/// A structured hex8 mesh. Node `(i, j, k)` is at index
/// `(k * (ny + 1) + j) * (nx + 1) + i`.
#[derive(Debug, Clone, PartialEq)]
pub struct HexMesh {
    pub nodes: Vec<Vec3>,
    pub hexes: Vec<[usize; 8]>,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
}

impl HexMesh {
    pub fn counts(&self) -> MeshCounts {
        MeshCounts {
            node_count: self.nodes.len(),
            element_count: self.hexes.len(),
        }
    }
}

/// Counts for the hex generators without generating the mesh.
pub fn hex_mesh_counts(nx: usize, ny: usize, nz: usize) -> Result<MeshCounts, MeshGenError> {
    if nx == 0 || ny == 0 || nz == 0 {
        return Err(MeshGenError::InvalidDivisions);
    }
    Ok(MeshCounts {
        node_count: checked_count(&[nx + 1, ny + 1, nz + 1])?,
        element_count: checked_count(&[nx, ny, nz])?,
    })
}

fn hex_connectivity(nx: usize, ny: usize, nz: usize) -> Vec<[usize; 8]> {
    let node = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
    let mut hexes = Vec::with_capacity(nx * ny * nz);
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                hexes.push([
                    node(i, j, k),
                    node(i + 1, j, k),
                    node(i + 1, j + 1, k),
                    node(i, j + 1, k),
                    node(i, j, k + 1),
                    node(i + 1, j, k + 1),
                    node(i + 1, j + 1, k + 1),
                    node(i, j + 1, k + 1),
                ]);
            }
        }
    }
    hexes
}

/// Structured hex mesh over a parallelepiped: `origin` plus the three full
/// edge vectors `axes[0..3]` (the `u`, `v`, `w` directions). For a
/// positively oriented mesh (positive Jacobian) the axes should form a
/// right-handed triad. `bias` holds one geometric grading ratio per axis.
pub fn generate_hex_mesh_box(
    origin: Vec3,
    axes: [Vec3; 3],
    nx: usize,
    ny: usize,
    nz: usize,
    bias: [f64; 3],
) -> Result<HexMesh, MeshGenError> {
    check_finite_points(&[origin])?;
    check_finite_points(&axes)?;
    let counts = hex_mesh_counts(nx, ny, nz)?;
    let us = graded_parameters(nx, bias[0])?;
    let vs = graded_parameters(ny, bias[1])?;
    let ws = graded_parameters(nz, bias[2])?;

    let mut nodes = Vec::with_capacity(counts.node_count);
    for &w in &ws {
        for &v in &vs {
            for &u in &us {
                nodes.push(add(
                    origin,
                    add(add(scale(axes[0], u), scale(axes[1], v)), scale(axes[2], w)),
                ));
            }
        }
    }
    Ok(HexMesh {
        nodes,
        hexes: hex_connectivity(nx, ny, nz),
        nx,
        ny,
        nz,
    })
}

/// Trilinear interpolation of a hexahedral region at `(u, v, w)`, with
/// corners ordered as a hex8 (bottom quad CCW, then top quad CCW).
pub fn trilinear_point(corners: &[Vec3; 8], u: f64, v: f64, w: f64) -> Vec3 {
    let bottom = bilinear_point(&[corners[0], corners[1], corners[2], corners[3]], u, v);
    let top = bilinear_point(&[corners[4], corners[5], corners[6], corners[7]], u, v);
    lerp(bottom, top, w)
}

/// Structured hex mesh over a general hexahedral region (8 corners in
/// hex8 order) by trilinear interpolation. `bias` holds one geometric
/// grading ratio per parametric direction.
pub fn generate_hex_mesh_corners(
    corners: [Vec3; 8],
    nx: usize,
    ny: usize,
    nz: usize,
    bias: [f64; 3],
) -> Result<HexMesh, MeshGenError> {
    check_finite_points(&corners)?;
    let counts = hex_mesh_counts(nx, ny, nz)?;
    let us = graded_parameters(nx, bias[0])?;
    let vs = graded_parameters(ny, bias[1])?;
    let ws = graded_parameters(nz, bias[2])?;

    let mut nodes = Vec::with_capacity(counts.node_count);
    for &w in &ws {
        for &v in &vs {
            for &u in &us {
                nodes.push(trilinear_point(&corners, u, v, w));
            }
        }
    }
    Ok(HexMesh {
        nodes,
        hexes: hex_connectivity(nx, ny, nz),
        nx,
        ny,
        nz,
    })
}

// ---------------------------------------------------------------------------
// 3. Extrude / revolve a surface mesh into solids
// ---------------------------------------------------------------------------

/// Solids produced by sweeping a surface mesh through several layers:
/// quads become hex8 elements, triangles become wedge6 elements.
///
/// Nodes are layer-major: layer `l` occupies
/// `nodes[l * base_node_count .. (l + 1) * base_node_count]`, a transformed
/// copy of *every* input node (including nodes no element references;
/// [`merge_coincident_nodes`] / [`merge_and_remap`] can clean up).
#[derive(Debug, Clone, PartialEq)]
pub struct LayeredMesh {
    pub nodes: Vec<Vec3>,
    pub hexes: Vec<[usize; 8]>,
    pub wedges: Vec<[usize; 6]>,
    /// Number of swept layers (= divisions along the sweep).
    pub layers: usize,
    /// Nodes per layer (the input node count).
    pub base_node_count: usize,
}

impl LayeredMesh {
    pub fn counts(&self) -> MeshCounts {
        MeshCounts {
            node_count: self.nodes.len(),
            element_count: self.hexes.len() + self.wedges.len(),
        }
    }
}

/// Alias: result of [`extrude_surface_mesh`].
pub type ExtrudedMesh = LayeredMesh;
/// Alias: result of [`revolve_surface_mesh`].
pub type RevolvedMesh = LayeredMesh;

fn build_layered_mesh(
    base_nodes: &[Vec3],
    quads: &[[usize; 4]],
    tris: &[[usize; 3]],
    layer_nodes: Vec<Vec<Vec3>>,
) -> LayeredMesh {
    let base = base_nodes.len();
    let layers = layer_nodes.len() - 1;
    let mut nodes = Vec::with_capacity(base * layer_nodes.len());
    for layer in &layer_nodes {
        nodes.extend_from_slice(layer);
    }
    let mut hexes = Vec::with_capacity(quads.len() * layers);
    let mut wedges = Vec::with_capacity(tris.len() * layers);
    for l in 0..layers {
        let lo = l * base;
        let hi = (l + 1) * base;
        for &[a, b, c, d] in quads {
            hexes.push([
                lo + a,
                lo + b,
                lo + c,
                lo + d,
                hi + a,
                hi + b,
                hi + c,
                hi + d,
            ]);
        }
        for &[a, b, c] in tris {
            wedges.push([lo + a, lo + b, lo + c, hi + a, hi + b, hi + c]);
        }
    }
    LayeredMesh {
        nodes,
        hexes,
        wedges,
        layers,
        base_node_count: base,
    }
}

/// Extrude a quad/triangle surface mesh along `vector` in `layers` steps
/// (geometric grading ratio `bias` along the sweep; `1.0` = uniform).
///
/// Quads become hex8, triangles become wedge6. For positively oriented
/// solids the extrusion vector should point roughly along the surface
/// normal implied by the element ordering; extruding against it produces
/// inverted (negative-Jacobian) elements, which the quality checks flag.
pub fn extrude_surface_mesh(
    nodes: &[Vec3],
    quads: &[[usize; 4]],
    tris: &[[usize; 3]],
    vector: Vec3,
    layers: usize,
    bias: f64,
) -> Result<ExtrudedMesh, MeshGenError> {
    check_finite_points(nodes)?;
    check_finite_points(&[vector])?;
    check_indices(quads, nodes.len())?;
    check_indices(tris, nodes.len())?;
    if norm(vector) == 0.0 {
        return Err(MeshGenError::DegenerateVector);
    }
    let params = graded_parameters(layers, bias)?;
    let layer_nodes: Vec<Vec<Vec3>> = params
        .iter()
        .map(|&t| {
            let offset = scale(vector, t);
            nodes.iter().map(|&p| add(p, offset)).collect()
        })
        .collect();
    Ok(build_layered_mesh(nodes, quads, tris, layer_nodes))
}

/// Revolve a quad/triangle surface mesh about an axis (`axis_point` +
/// `axis_direction`, right-hand rule) through `angle` radians in
/// `divisions` steps (geometric grading ratio `bias`; `1.0` = uniform).
///
/// Quads become hex8, triangles become wedge6. For positively oriented
/// solids the surface normal implied by the element ordering should
/// point along the sweep direction (the direction nodes move as the
/// angle increases); otherwise the elements are inverted. Nodes lying
/// on the axis
/// produce degenerate (collapsed) elements. A full `2 * PI` revolution
/// leaves the last layer coincident with the first; run
/// [`merge_and_remap`] afterwards to weld the seam.
#[allow(clippy::too_many_arguments)]
pub fn revolve_surface_mesh(
    nodes: &[Vec3],
    quads: &[[usize; 4]],
    tris: &[[usize; 3]],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
    divisions: usize,
    bias: f64,
) -> Result<RevolvedMesh, MeshGenError> {
    check_finite_points(nodes)?;
    check_finite_points(&[axis_point, axis_direction])?;
    check_indices(quads, nodes.len())?;
    check_indices(tris, nodes.len())?;
    if !angle.is_finite() || angle == 0.0 {
        return Err(MeshGenError::InvalidAngle(angle));
    }
    let axis_len = norm(axis_direction);
    if axis_len == 0.0 {
        return Err(MeshGenError::DegenerateVector);
    }
    let k = scale(axis_direction, 1.0 / axis_len);
    let params = graded_parameters(divisions, bias)?;
    let layer_nodes: Vec<Vec<Vec3>> = params
        .iter()
        .map(|&t| {
            let theta = angle * t;
            let (sin, cos) = theta.sin_cos();
            nodes
                .iter()
                .map(|&p| {
                    // Rodrigues' rotation formula about the axis line.
                    let v = sub(p, axis_point);
                    let rotated = add(
                        add(scale(v, cos), scale(cross(k, v), sin)),
                        scale(k, dot(k, v) * (1.0 - cos)),
                    );
                    add(axis_point, rotated)
                })
                .collect()
        })
        .collect();
    Ok(build_layered_mesh(nodes, quads, tris, layer_nodes))
}

// ---------------------------------------------------------------------------
// 4. Coincident-node merging
// ---------------------------------------------------------------------------

/// Result of [`merge_coincident_nodes`].
#[derive(Debug, Clone, PartialEq)]
pub struct NodeMerge {
    /// Kept nodes, in order of first occurrence (positions unchanged).
    pub nodes: Vec<Vec3>,
    /// `old_to_new[i]` is the index of input node `i` in `nodes`.
    pub old_to_new: Vec<usize>,
    /// How many input nodes were merged away (`input - kept`).
    pub merged_count: usize,
}

/// Merge nodes that coincide within `tolerance` (Euclidean distance
/// `<= tolerance`; `0.0` merges exactly coincident nodes only).
///
/// Uses a spatial hash grid with cell size `tolerance`, so it is O(n)
/// average instead of O(n^2). The first node of each cluster is kept at
/// its original position. Note the comparison is against kept
/// representatives only, so a chain of nodes each within tolerance of the
/// next but farther than tolerance from the representative is *not*
/// transitively merged; this bounds cluster diameter and is the usual
/// mesh-welding behaviour.
pub fn merge_coincident_nodes(nodes: &[Vec3], tolerance: f64) -> Result<NodeMerge, MeshGenError> {
    if !tolerance.is_finite() || tolerance < 0.0 {
        return Err(MeshGenError::InvalidTolerance(tolerance));
    }
    check_finite_points(nodes)?;

    let mut kept: Vec<Vec3> = Vec::new();
    let mut old_to_new: Vec<usize> = Vec::with_capacity(nodes.len());

    if tolerance == 0.0 {
        // Exact merge: hash the bit patterns (normalising -0.0 to 0.0).
        let mut seen: HashMap<[u64; 3], usize> = HashMap::new();
        for &p in nodes {
            let key = [
                (p[0] + 0.0).to_bits(),
                (p[1] + 0.0).to_bits(),
                (p[2] + 0.0).to_bits(),
            ];
            // -0.0 + 0.0 is still -0.0 in IEEE; normalise explicitly.
            let key = [
                if p[0] == 0.0 { 0 } else { key[0] },
                if p[1] == 0.0 { 0 } else { key[1] },
                if p[2] == 0.0 { 0 } else { key[2] },
            ];
            let index = *seen.entry(key).or_insert_with(|| {
                kept.push(p);
                kept.len() - 1
            });
            old_to_new.push(index);
        }
    } else {
        let cell = |x: f64| -> i64 {
            // Clamp so neighbour offsets can never overflow.
            (x / tolerance).floor().clamp(-4.0e18, 4.0e18) as i64
        };
        let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for &p in nodes {
            let (cx, cy, cz) = (cell(p[0]), cell(p[1]), cell(p[2]));
            // Find the lowest-index representative within tolerance, for
            // deterministic results regardless of hash iteration order.
            let mut best: Option<usize> = None;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(candidates) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                            for &candidate in candidates {
                                if dist(p, kept[candidate]) <= tolerance
                                    && best.is_none_or(|b| candidate < b)
                                {
                                    best = Some(candidate);
                                }
                            }
                        }
                    }
                }
            }
            let index = match best {
                Some(existing) => existing,
                None => {
                    let index = kept.len();
                    kept.push(p);
                    grid.entry((cx, cy, cz)).or_default().push(index);
                    index
                }
            };
            old_to_new.push(index);
        }
    }

    Ok(NodeMerge {
        merged_count: nodes.len() - kept.len(),
        nodes: kept,
        old_to_new,
    })
}

/// Remap element connectivity through `old_to_new` (from
/// [`merge_coincident_nodes`]), dropping elements that become degenerate
/// (a node repeated within one element). Returns the kept elements and
/// how many were dropped.
pub fn remap_elements<const N: usize>(
    elements: &[[usize; N]],
    old_to_new: &[usize],
) -> Result<(Vec<[usize; N]>, usize), MeshGenError> {
    check_indices(elements, old_to_new.len())?;
    let mut kept = Vec::with_capacity(elements.len());
    let mut dropped = 0usize;
    for element in elements {
        let mut mapped = [0usize; N];
        for (slot, &old) in mapped.iter_mut().zip(element.iter()) {
            *slot = old_to_new[old];
        }
        let degenerate = (0..N).any(|i| (i + 1..N).any(|j| mapped[i] == mapped[j]));
        if degenerate {
            dropped += 1;
        } else {
            kept.push(mapped);
        }
    }
    Ok((kept, dropped))
}

/// A mesh after coincident-node merging and connectivity remapping.
#[derive(Debug, Clone, PartialEq)]
pub struct MergedMesh<const N: usize> {
    pub nodes: Vec<Vec3>,
    pub elements: Vec<[usize; N]>,
    pub old_to_new: Vec<usize>,
    pub merged_count: usize,
    /// Elements dropped because merging made them degenerate.
    pub dropped_degenerate: usize,
}

/// Convenience: [`merge_coincident_nodes`] + [`remap_elements`] in one
/// call, for any fixed-size element type (quad `[usize; 4]`, hex
/// `[usize; 8]`, ...).
pub fn merge_and_remap<const N: usize>(
    nodes: &[Vec3],
    elements: &[[usize; N]],
    tolerance: f64,
) -> Result<MergedMesh<N>, MeshGenError> {
    let merge = merge_coincident_nodes(nodes, tolerance)?;
    let (elements, dropped_degenerate) = remap_elements(elements, &merge.old_to_new)?;
    Ok(MergedMesh {
        nodes: merge.nodes,
        elements,
        old_to_new: merge.old_to_new,
        merged_count: merge.merged_count,
        dropped_degenerate,
    })
}

// ---------------------------------------------------------------------------
// 5. Mesh quality
// ---------------------------------------------------------------------------

/// Thresholds deciding whether an element "fails" a quality report.
/// Defaults are typical warning levels, not solver requirements; all
/// fields are caller-editable (quick-wins round: edited in the Mesh
/// Quality dialog and persisted in the project file's `"views"` block,
/// defaults not written, older files load with defaults).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct QualityThresholds {
    /// Maximum aspect ratio (longest / shortest edge). Default `5.0`.
    pub max_aspect_ratio: f64,
    /// Maximum quad equiangle skewness in `[0, 1]` (0 = rectangle).
    /// Default `0.85`.
    pub max_skewness: f64,
    /// Maximum warpage as a fraction of the mean edge length.
    /// Default `0.2`.
    pub max_warpage_ratio: f64,
    /// Minimum quad normalised Jacobian in `[-1, 1]` (1 = locally
    /// rectangular). Default `0.2`.
    pub min_normalized_jacobian: f64,
    /// Minimum hex scaled Jacobian in `[-1, 1]` (1 = cube corner).
    /// Default `0.2`.
    pub min_scaled_jacobian: f64,
    /// Minimum triangle-plate corner angle in degrees (mesh-deepening
    /// round: triangle plates are assessed, no longer counted only).
    /// Default `15.0`. Additive field: older project files load with
    /// the default (`#[serde(default)]` on the struct).
    pub min_tri_angle_deg: f64,
    /// Minimum triangle mean-ratio quality `4√3·A / Σl²` in `[0, 1]`
    /// (1 = equilateral). Default `0.2`.
    pub min_tri_mean_ratio: f64,
}

impl Default for QualityThresholds {
    fn default() -> Self {
        QualityThresholds {
            max_aspect_ratio: 5.0,
            max_skewness: 0.85,
            max_warpage_ratio: 0.2,
            min_normalized_jacobian: 0.2,
            min_scaled_jacobian: 0.2,
            min_tri_angle_deg: 15.0,
            min_tri_mean_ratio: 0.2,
        }
    }
}

impl QualityThresholds {
    /// The unedited defaults (not written to the project file).
    pub fn is_default(&self) -> bool {
        *self == QualityThresholds::default()
    }

    /// Drop nonsense from a hand-edited project file: non-finite values
    /// fall back to the default of that field, the rest are clamped to
    /// the meaningful range of each metric.
    pub fn sanitized(mut self) -> Self {
        let d = QualityThresholds::default();
        let fix = |v: &mut f64, default: f64, lo: f64, hi: f64| {
            *v = if v.is_finite() {
                v.clamp(lo, hi)
            } else {
                default
            };
        };
        fix(&mut self.max_aspect_ratio, d.max_aspect_ratio, 1.0, 1.0e6);
        fix(&mut self.max_skewness, d.max_skewness, 0.0, 1.0);
        fix(&mut self.max_warpage_ratio, d.max_warpage_ratio, 0.0, 1.0e6);
        fix(
            &mut self.min_normalized_jacobian,
            d.min_normalized_jacobian,
            -1.0,
            1.0,
        );
        fix(
            &mut self.min_scaled_jacobian,
            d.min_scaled_jacobian,
            -1.0,
            1.0,
        );
        fix(&mut self.min_tri_angle_deg, d.min_tri_angle_deg, 0.0, 60.0);
        fix(&mut self.min_tri_mean_ratio, d.min_tri_mean_ratio, 0.0, 1.0);
        self
    }
}

/// Quality report over a whole mesh: counts plus the worst elements,
/// sorted worst-first (at most `worst_limit` of them).
#[derive(Debug, Clone, PartialEq)]
pub struct QualityReport<Q> {
    pub thresholds: QualityThresholds,
    pub total_elements: usize,
    /// Elements with a positive Jacobian / volume everywhere sampled.
    pub valid_elements: usize,
    /// Elements that are invalid or violate a threshold.
    pub failing_elements: usize,
    pub worst: Vec<Q>,
}

fn aspect_ratio(edge_lengths: &[f64]) -> f64 {
    let min = edge_lengths.iter().copied().fold(f64::INFINITY, f64::min);
    let max = edge_lengths.iter().copied().fold(0.0, f64::max);
    if min > 0.0 { max / min } else { f64::INFINITY }
}

/// Newell normal (not normalised) of a polygon; direction follows the
/// winding, magnitude is twice the enclosed area for a planar polygon.
fn newell_normal(points: &[Vec3]) -> Vec3 {
    let mut n = [0.0; 3];
    for i in 0..points.len() {
        n = add(n, cross(points[i], points[(i + 1) % points.len()]));
    }
    n
}

/// Out-of-plane distance of a quad: maximum absolute distance of the four
/// corners from the plane through their centroid with the Newell normal.
/// Symmetric in the corners (unlike "distance of the 4th point from the
/// plane of the other three"). Zero for a planar quad; also zero (with
/// the element flagged invalid via its Jacobian) when the Newell normal
/// vanishes and no plane is defined.
fn quad_warpage(points: &[Vec3; 4]) -> f64 {
    let n = newell_normal(points);
    let len = norm(n);
    if len == 0.0 {
        return 0.0;
    }
    let unit = scale(n, 1.0 / len);
    let centroid = scale(points.iter().fold([0.0; 3], |acc, &p| add(acc, p)), 0.25);
    points
        .iter()
        .map(|&p| dot(sub(p, centroid), unit).abs())
        .fold(0.0, f64::max)
}

/// Quality metrics for one quad element.
#[derive(Debug, Clone, PartialEq)]
pub struct QuadQuality {
    /// Index of the element in the input connectivity.
    pub element: usize,
    /// Longest / shortest edge (`INFINITY` if an edge has zero length).
    pub aspect_ratio: f64,
    /// Interior corner angles in degrees, in corner order.
    pub corner_angles_deg: [f64; 4],
    /// Equiangle skewness `max((theta_max-90)/90, (90-theta_min)/90)`:
    /// 0 for a rectangle, approaching 1 for a degenerate quad.
    pub skewness: f64,
    /// Out-of-plane distance (see [`quad_warpage`]); 0 when planar.
    pub warpage: f64,
    /// `warpage / mean edge length` (scale-free).
    pub warpage_ratio: f64,
    /// Signed Jacobian determinant at the 4 corners then the centre, for
    /// the bilinear map from the reference square `[-1, 1]^2`, signed
    /// against the element's Newell normal. A unit square gives `0.25`
    /// everywhere; mixed signs mean a bow-tie / folded element.
    pub jacobians: [f64; 5],
    /// Jacobian normalised by the derivative lengths (sine of the angle
    /// between the parametric tangents): 1 for a locally rectangular map.
    pub normalized_jacobians: [f64; 5],
    pub min_jacobian: f64,
    pub min_normalized_jacobian: f64,
    /// True when every sampled Jacobian is positive.
    pub valid: bool,
}

fn quad_quality_of(element: usize, p: [Vec3; 4]) -> QuadQuality {
    let edges = [
        dist(p[0], p[1]),
        dist(p[1], p[2]),
        dist(p[2], p[3]),
        dist(p[3], p[0]),
    ];
    let mean_edge = edges.iter().sum::<f64>() / 4.0;

    let mut corner_angles_deg = [0.0; 4];
    for i in 0..4 {
        let a = sub(p[(i + 3) % 4], p[i]);
        let b = sub(p[(i + 1) % 4], p[i]);
        let (la, lb) = (norm(a), norm(b));
        corner_angles_deg[i] = if la > 0.0 && lb > 0.0 {
            (dot(a, b) / (la * lb)).clamp(-1.0, 1.0).acos().to_degrees()
        } else {
            0.0
        };
    }
    let theta_min = corner_angles_deg
        .iter()
        .copied()
        .fold(f64::INFINITY, f64::min);
    let theta_max = corner_angles_deg.iter().copied().fold(0.0, f64::max);
    let skewness = ((theta_max - 90.0) / 90.0).max((90.0 - theta_min) / 90.0);

    let warpage = quad_warpage(&p);
    let warpage_ratio = if mean_edge > 0.0 {
        warpage / mean_edge
    } else {
        f64::INFINITY
    };

    let n = newell_normal(&p);
    let n_len = norm(n);
    let unit_n = if n_len > 0.0 {
        scale(n, 1.0 / n_len)
    } else {
        [0.0; 3]
    };
    // Bilinear derivatives on the reference square [-1, 1]^2.
    let sample = |xi: f64, eta: f64| -> (f64, f64) {
        let d_xi = scale(
            add(
                add(scale(p[0], -(1.0 - eta)), scale(p[1], 1.0 - eta)),
                add(scale(p[2], 1.0 + eta), scale(p[3], -(1.0 + eta))),
            ),
            0.25,
        );
        let d_eta = scale(
            add(
                add(scale(p[0], -(1.0 - xi)), scale(p[1], -(1.0 + xi))),
                add(scale(p[2], 1.0 + xi), scale(p[3], 1.0 - xi)),
            ),
            0.25,
        );
        let jac = dot(cross(d_xi, d_eta), unit_n);
        let denom = norm(d_xi) * norm(d_eta);
        let normalized = if denom > 0.0 { jac / denom } else { 0.0 };
        (jac, normalized)
    };
    let samples = [
        sample(-1.0, -1.0),
        sample(1.0, -1.0),
        sample(1.0, 1.0),
        sample(-1.0, 1.0),
        sample(0.0, 0.0),
    ];
    let jacobians = [
        samples[0].0,
        samples[1].0,
        samples[2].0,
        samples[3].0,
        samples[4].0,
    ];
    let normalized_jacobians = [
        samples[0].1,
        samples[1].1,
        samples[2].1,
        samples[3].1,
        samples[4].1,
    ];
    let min_jacobian = jacobians.iter().copied().fold(f64::INFINITY, f64::min);
    let min_normalized_jacobian = normalized_jacobians
        .iter()
        .copied()
        .fold(f64::INFINITY, f64::min);

    QuadQuality {
        element,
        aspect_ratio: aspect_ratio(&edges),
        corner_angles_deg,
        skewness,
        warpage,
        warpage_ratio,
        jacobians,
        normalized_jacobians,
        min_jacobian,
        min_normalized_jacobian,
        valid: min_jacobian > 0.0,
    }
}

impl QuadQuality {
    /// Invalid, or violating one of `thresholds`.
    pub fn fails(&self, thresholds: &QualityThresholds) -> bool {
        !self.valid
            || self.aspect_ratio > thresholds.max_aspect_ratio
            || self.skewness > thresholds.max_skewness
            || self.warpage_ratio > thresholds.max_warpage_ratio
            || self.min_normalized_jacobian < thresholds.min_normalized_jacobian
    }
}

/// Quality metrics for every quad in `quads`.
pub fn assess_quads(
    nodes: &[Vec3],
    quads: &[[usize; 4]],
) -> Result<Vec<QuadQuality>, MeshGenError> {
    check_finite_points(nodes)?;
    check_indices(quads, nodes.len())?;
    Ok(quads
        .iter()
        .enumerate()
        .map(|(i, q)| quad_quality_of(i, [nodes[q[0]], nodes[q[1]], nodes[q[2]], nodes[q[3]]]))
        .collect())
}

/// Quality report for a quad mesh; `worst` is sorted worst-first by
/// normalised Jacobian, then skewness, then aspect ratio, truncated to
/// `worst_limit` entries (`0` keeps only the counts).
pub fn quad_quality_report(
    nodes: &[Vec3],
    quads: &[[usize; 4]],
    thresholds: QualityThresholds,
    worst_limit: usize,
) -> Result<QualityReport<QuadQuality>, MeshGenError> {
    let mut all = assess_quads(nodes, quads)?;
    let valid_elements = all.iter().filter(|q| q.valid).count();
    let failing_elements = all.iter().filter(|q| q.fails(&thresholds)).count();
    all.sort_by(|a, b| {
        a.min_normalized_jacobian
            .partial_cmp(&b.min_normalized_jacobian)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                b.skewness
                    .partial_cmp(&a.skewness)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| {
                b.aspect_ratio
                    .partial_cmp(&a.aspect_ratio)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    all.truncate(worst_limit);
    Ok(QualityReport {
        thresholds,
        total_elements: quads.len(),
        valid_elements,
        failing_elements,
        worst: all,
    })
}

/// The 6 faces of a hex8 in outward orientation (bottom, top, front,
/// back, left, right), as corner-index quadruples.
pub const HEX_FACES: [[usize; 4]; 6] = [
    [0, 3, 2, 1], // bottom (w = 0), outward -w
    [4, 5, 6, 7], // top    (w = 1), outward +w
    [0, 1, 5, 4], // front  (v = 0), outward -v
    [3, 7, 6, 2], // back   (v = 1), outward +v
    [0, 4, 7, 3], // left   (u = 0), outward -u
    [1, 2, 6, 5], // right  (u = 1), outward +u
];

/// The 12 edges of a hex8 as corner-index pairs.
pub const HEX_EDGES: [[usize; 2]; 12] = [
    [0, 1],
    [1, 2],
    [2, 3],
    [3, 0],
    [4, 5],
    [5, 6],
    [6, 7],
    [7, 4],
    [0, 4],
    [1, 5],
    [2, 6],
    [3, 7],
];

/// Free faces of a hex mesh: faces referenced by exactly one element
/// (the "Display Free Face" surface), in outward orientation, in order
/// of first occurrence. A face shared by two hexes (in either winding)
/// is interior and excluded.
pub fn free_faces_hex(hexes: &[[usize; 8]]) -> Vec<[usize; 4]> {
    let mut counts: HashMap<[usize; 4], (usize, [usize; 4])> = HashMap::new();
    let mut order: Vec<[usize; 4]> = Vec::new();
    for hex in hexes {
        for face in HEX_FACES {
            let oriented = [hex[face[0]], hex[face[1]], hex[face[2]], hex[face[3]]];
            let mut key = oriented;
            key.sort_unstable();
            match counts.get_mut(&key) {
                Some(entry) => entry.0 += 1,
                None => {
                    counts.insert(key, (1, oriented));
                    order.push(key);
                }
            }
        }
    }
    order
        .into_iter()
        .filter_map(|key| {
            let (count, oriented) = counts[&key];
            if count == 1 { Some(oriented) } else { None }
        })
        .collect()
}

/// Quality metrics for one hex8 element.
#[derive(Debug, Clone, PartialEq)]
pub struct HexQuality {
    pub element: usize,
    /// Longest / shortest of the 12 edges.
    pub aspect_ratio: f64,
    /// Scaled Jacobian at each corner, in corner order: determinant of
    /// the three parametric edge vectors at the corner divided by their
    /// lengths. 1 for a cube corner, 0 for a flat corner, negative for
    /// an inverted corner.
    pub scaled_jacobians: [f64; 8],
    pub min_scaled_jacobian: f64,
    /// Largest face warpage over the 6 faces (out-of-plane distance).
    pub warped_face_max: f64,
    /// `warped_face_max / mean edge length` (scale-free).
    pub warped_face_ratio: f64,
    /// Signed volume (divergence theorem over the faces, each split on
    /// its 0-2 diagonal; exact for planar faces). Positive for a
    /// correctly oriented element.
    pub volume: f64,
    /// True when every corner scaled Jacobian and the volume are positive.
    pub valid: bool,
}

fn hex_quality_of(element: usize, p: [Vec3; 8]) -> HexQuality {
    let edge_lengths: Vec<f64> = HEX_EDGES.iter().map(|&[a, b]| dist(p[a], p[b])).collect();
    let mean_edge = edge_lengths.iter().sum::<f64>() / edge_lengths.len() as f64;

    // Parametric derivative vectors at each corner: along +u is
    // (neighbour at u=1) - (neighbour at u=0), etc.
    let mut scaled_jacobians = [0.0; 8];
    for (corner, slot) in scaled_jacobians.iter_mut().enumerate() {
        // Corner numbering is not a plain bitfield (corner 2 is u=1, v=1
        // but has bit 0 clear), so use explicit tables.
        const U1: [bool; 8] = [false, true, true, false, false, true, true, false];
        const U_NEIGHBOUR: [usize; 8] = [1, 0, 3, 2, 5, 4, 7, 6];
        const V1: [bool; 8] = [false, false, true, true, false, false, true, true];
        const V_NEIGHBOUR: [usize; 8] = [3, 2, 1, 0, 7, 6, 5, 4];
        let du = if U1[corner] {
            sub(p[corner], p[U_NEIGHBOUR[corner]])
        } else {
            sub(p[U_NEIGHBOUR[corner]], p[corner])
        };
        let dv = if V1[corner] {
            sub(p[corner], p[V_NEIGHBOUR[corner]])
        } else {
            sub(p[V_NEIGHBOUR[corner]], p[corner])
        };
        let dw = if corner < 4 {
            sub(p[corner + 4], p[corner])
        } else {
            sub(p[corner], p[corner - 4])
        };
        let denom = norm(du) * norm(dv) * norm(dw);
        *slot = if denom > 0.0 {
            dot(du, cross(dv, dw)) / denom
        } else {
            0.0
        };
    }
    let min_scaled_jacobian = scaled_jacobians
        .iter()
        .copied()
        .fold(f64::INFINITY, f64::min);

    let warped_face_max = HEX_FACES
        .iter()
        .map(|&f| quad_warpage(&[p[f[0]], p[f[1]], p[f[2]], p[f[3]]]))
        .fold(0.0, f64::max);
    let warped_face_ratio = if mean_edge > 0.0 {
        warped_face_max / mean_edge
    } else {
        f64::INFINITY
    };

    let mut volume = 0.0;
    for &f in &HEX_FACES {
        let (a, b, c, d) = (p[f[0]], p[f[1]], p[f[2]], p[f[3]]);
        volume += dot(a, cross(b, c)) + dot(a, cross(c, d));
    }
    volume /= 6.0;

    HexQuality {
        element,
        aspect_ratio: aspect_ratio(&edge_lengths),
        scaled_jacobians,
        min_scaled_jacobian,
        warped_face_max,
        warped_face_ratio,
        volume,
        valid: min_scaled_jacobian > 0.0 && volume > 0.0,
    }
}

impl HexQuality {
    /// Invalid, or violating one of `thresholds`.
    pub fn fails(&self, thresholds: &QualityThresholds) -> bool {
        !self.valid
            || self.aspect_ratio > thresholds.max_aspect_ratio
            || self.min_scaled_jacobian < thresholds.min_scaled_jacobian
            || self.warped_face_ratio > thresholds.max_warpage_ratio
    }
}

/// Quality metrics for every hex in `hexes`.
pub fn assess_hexes(nodes: &[Vec3], hexes: &[[usize; 8]]) -> Result<Vec<HexQuality>, MeshGenError> {
    check_finite_points(nodes)?;
    check_indices(hexes, nodes.len())?;
    Ok(hexes
        .iter()
        .enumerate()
        .map(|(i, h)| {
            let mut p = [[0.0; 3]; 8];
            for (slot, &index) in p.iter_mut().zip(h.iter()) {
                *slot = nodes[index];
            }
            hex_quality_of(i, p)
        })
        .collect())
}

/// Quality report for a hex mesh; `worst` is sorted worst-first by
/// minimum scaled Jacobian, then aspect ratio, truncated to
/// `worst_limit` entries (`0` keeps only the counts).
pub fn hex_quality_report(
    nodes: &[Vec3],
    hexes: &[[usize; 8]],
    thresholds: QualityThresholds,
    worst_limit: usize,
) -> Result<QualityReport<HexQuality>, MeshGenError> {
    let mut all = assess_hexes(nodes, hexes)?;
    let valid_elements = all.iter().filter(|q| q.valid).count();
    let failing_elements = all.iter().filter(|q| q.fails(&thresholds)).count();
    all.sort_by(|a, b| {
        a.min_scaled_jacobian
            .partial_cmp(&b.min_scaled_jacobian)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                b.aspect_ratio
                    .partial_cmp(&a.aspect_ratio)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    all.truncate(worst_limit);
    Ok(QualityReport {
        thresholds,
        total_elements: hexes.len(),
        valid_elements,
        failing_elements,
        worst: all,
    })
}

/// Quality metrics for one tetrahedron.
#[derive(Debug, Clone, PartialEq)]
pub struct TetQuality {
    pub element: usize,
    /// Signed volume `det(b-a, c-a, d-a) / 6`; positive when `d` lies on
    /// the side of face `abc` towards which its normal points.
    pub volume: f64,
    /// Longest / shortest of the 6 edges (1 for a regular tetrahedron).
    pub aspect_ratio: f64,
    pub min_edge: f64,
    pub max_edge: f64,
    /// True when the signed volume is positive.
    pub valid: bool,
}

impl TetQuality {
    /// Invalid, or violating one of `thresholds` (aspect ratio only —
    /// a tet has no skewness / Jacobian metric here).
    pub fn fails(&self, thresholds: &QualityThresholds) -> bool {
        !self.valid || self.aspect_ratio > thresholds.max_aspect_ratio
    }
}

/// Quality metrics for every tet in `tets`.
pub fn assess_tets(nodes: &[Vec3], tets: &[[usize; 4]]) -> Result<Vec<TetQuality>, MeshGenError> {
    check_finite_points(nodes)?;
    check_indices(tets, nodes.len())?;
    const TET_EDGES: [[usize; 2]; 6] = [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]];
    Ok(tets
        .iter()
        .enumerate()
        .map(|(i, t)| {
            let p = [nodes[t[0]], nodes[t[1]], nodes[t[2]], nodes[t[3]]];
            let volume = dot(sub(p[1], p[0]), cross(sub(p[2], p[0]), sub(p[3], p[0]))) / 6.0;
            let lengths: Vec<f64> = TET_EDGES.iter().map(|&[a, b]| dist(p[a], p[b])).collect();
            TetQuality {
                element: i,
                volume,
                aspect_ratio: aspect_ratio(&lengths),
                min_edge: lengths.iter().copied().fold(f64::INFINITY, f64::min),
                max_edge: lengths.iter().copied().fold(0.0, f64::max),
                valid: volume > 0.0,
            }
        })
        .collect())
}

/// Quality report for a tet mesh; `worst` is sorted worst-first
/// (invalid first, then aspect ratio descending), truncated to
/// `worst_limit` entries (`0` keeps only the counts).
pub fn tet_quality_report(
    nodes: &[Vec3],
    tets: &[[usize; 4]],
    thresholds: QualityThresholds,
    worst_limit: usize,
) -> Result<QualityReport<TetQuality>, MeshGenError> {
    let mut all = assess_tets(nodes, tets)?;
    let valid_elements = all.iter().filter(|q| q.valid).count();
    let failing_elements = all.iter().filter(|q| q.fails(&thresholds)).count();
    all.sort_by(|a, b| {
        a.valid.cmp(&b.valid).then_with(|| {
            b.aspect_ratio
                .partial_cmp(&a.aspect_ratio)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
    });
    all.truncate(worst_limit);
    Ok(QualityReport {
        thresholds,
        total_elements: tets.len(),
        valid_elements,
        failing_elements,
        worst: all,
    })
}

/// Quality metrics for one triangle element (mesh-deepening round:
/// triangle plates were previously counted only, not assessed).
#[derive(Debug, Clone, PartialEq)]
pub struct TriQuality {
    pub element: usize,
    /// Longest / shortest edge (`INFINITY` if an edge has zero length).
    pub aspect_ratio: f64,
    /// Interior corner angles in degrees, in corner order.
    pub corner_angles_deg: [f64; 3],
    pub min_angle_deg: f64,
    pub max_angle_deg: f64,
    /// Mean-ratio quality `4√3·A / (l0² + l1² + l2²)` in `[0, 1]`;
    /// 1 for an equilateral triangle, 0 when degenerate.
    pub mean_ratio: f64,
    /// Triangle area (always non-negative; either winding is valid
    /// for a plate, the normal just flips).
    pub area: f64,
    /// True when the area is positive and every edge has length.
    pub valid: bool,
}

impl TriQuality {
    /// Invalid, or violating one of `thresholds`.
    pub fn fails(&self, thresholds: &QualityThresholds) -> bool {
        !self.valid
            || self.aspect_ratio > thresholds.max_aspect_ratio
            || self.min_angle_deg < thresholds.min_tri_angle_deg
            || self.mean_ratio < thresholds.min_tri_mean_ratio
    }
}

/// Mean-ratio quality of one triangle from its corner points.
pub fn tri_mean_ratio(p: [Vec3; 3]) -> f64 {
    let area = 0.5 * norm(cross(sub(p[1], p[0]), sub(p[2], p[0])));
    let denom = dot(sub(p[1], p[0]), sub(p[1], p[0]))
        + dot(sub(p[2], p[1]), sub(p[2], p[1]))
        + dot(sub(p[0], p[2]), sub(p[0], p[2]));
    if denom > 0.0 {
        4.0 * 3.0_f64.sqrt() * area / denom
    } else {
        0.0
    }
}

/// Quality metrics for every triangle in `tris`.
pub fn assess_triangles(
    nodes: &[Vec3],
    tris: &[[usize; 3]],
) -> Result<Vec<TriQuality>, MeshGenError> {
    check_finite_points(nodes)?;
    check_indices(tris, nodes.len())?;
    Ok(tris
        .iter()
        .enumerate()
        .map(|(i, t)| {
            let p = [nodes[t[0]], nodes[t[1]], nodes[t[2]]];
            let edges = [dist(p[0], p[1]), dist(p[1], p[2]), dist(p[2], p[0])];
            let mut corner_angles_deg = [0.0; 3];
            for k in 0..3 {
                let a = sub(p[(k + 2) % 3], p[k]);
                let b = sub(p[(k + 1) % 3], p[k]);
                let (la, lb) = (norm(a), norm(b));
                corner_angles_deg[k] = if la > 0.0 && lb > 0.0 {
                    (dot(a, b) / (la * lb)).clamp(-1.0, 1.0).acos().to_degrees()
                } else {
                    0.0
                };
            }
            let area = 0.5 * norm(cross(sub(p[1], p[0]), sub(p[2], p[0])));
            TriQuality {
                element: i,
                aspect_ratio: aspect_ratio(&edges),
                corner_angles_deg,
                min_angle_deg: corner_angles_deg
                    .iter()
                    .copied()
                    .fold(f64::INFINITY, f64::min),
                max_angle_deg: corner_angles_deg.iter().copied().fold(0.0, f64::max),
                mean_ratio: tri_mean_ratio(p),
                area,
                valid: area > 0.0 && edges.iter().all(|e| *e > 0.0),
            }
        })
        .collect())
}

/// Quality report for a triangle mesh; `worst` is sorted worst-first
/// by mean ratio, then minimum angle, then aspect ratio, truncated to
/// `worst_limit` entries (`0` keeps only the counts).
pub fn tri_quality_report(
    nodes: &[Vec3],
    tris: &[[usize; 3]],
    thresholds: QualityThresholds,
    worst_limit: usize,
) -> Result<QualityReport<TriQuality>, MeshGenError> {
    let mut all = assess_triangles(nodes, tris)?;
    let valid_elements = all.iter().filter(|q| q.valid).count();
    let failing_elements = all.iter().filter(|q| q.fails(&thresholds)).count();
    all.sort_by(|a, b| {
        a.mean_ratio
            .partial_cmp(&b.mean_ratio)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                a.min_angle_deg
                    .partial_cmp(&b.min_angle_deg)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| {
                b.aspect_ratio
                    .partial_cmp(&a.aspect_ratio)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    all.truncate(worst_limit);
    Ok(QualityReport {
        thresholds,
        total_elements: tris.len(),
        valid_elements,
        failing_elements,
        worst: all,
    })
}

// ---------------------------------------------------------------------------
// 6. Beam section stress recovery
// ---------------------------------------------------------------------------

/// Section properties needed for stress recovery.
///
/// Axes: `x` is the beam axis, `y` / `z` are the section axes forming a
/// right-handed triad with `x`. `iy = integral of z^2 dA` (second moment
/// about the `y` axis), `iz = integral of y^2 dA`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeamSection {
    pub area: f64,
    pub iy: f64,
    pub iz: f64,
    /// Torsion constant `J`. For a circular section this is the polar
    /// second moment; for other shapes it is the (smaller) Saint-Venant
    /// torsion constant. `None` if unknown.
    pub torsion_constant: Option<f64>,
}

impl BeamSection {
    pub fn new(area: f64, iy: f64, iz: f64) -> Self {
        BeamSection {
            area,
            iy,
            iz,
            torsion_constant: None,
        }
    }

    pub fn with_torsion_constant(mut self, j: f64) -> Self {
        self.torsion_constant = Some(j);
        self
    }

    /// Solid rectangle: `width_y` along `y`, `depth_z` along `z`.
    /// `area = width*depth`, `iy = width*depth^3/12`,
    /// `iz = depth*width^3/12`. No torsion constant is filled in: the
    /// rectangle torsion constant is not the polar moment, and the
    /// `T*r/J` shear estimate is poor for rectangles (the true shear
    /// stress vanishes at the corners), so the caller must opt in via
    /// [`BeamSection::with_torsion_constant`].
    pub fn rectangle(width_y: f64, depth_z: f64) -> Self {
        BeamSection {
            area: width_y * depth_z,
            iy: width_y * depth_z.powi(3) / 12.0,
            iz: depth_z * width_y.powi(3) / 12.0,
            torsion_constant: None,
        }
    }

    fn validate(&self) -> Result<(), MeshGenError> {
        let positive = |x: f64| x.is_finite() && x > 0.0;
        if positive(self.area)
            && positive(self.iy)
            && positive(self.iz)
            && self.torsion_constant.is_none_or(positive)
        {
            Ok(())
        } else {
            Err(MeshGenError::InvalidSection)
        }
    }
}

/// Section forces at one beam station.
///
/// Sign convention (right-handed `x` along the beam, `y`, `z` section
/// axes): `n` is positive in tension; `my = integral of z*sigma dA`, so
/// positive `my` causes tensile stress at positive `z`; `mz = integral
/// of -y*sigma dA`, so positive `mz` causes compressive stress at
/// positive `y`; `t` is positive by the right-hand rule about `+x`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SectionForces {
    pub n: f64,
    pub my: f64,
    pub mz: f64,
    pub t: f64,
}

impl SectionForces {
    fn validate(&self) -> Result<(), MeshGenError> {
        if [self.n, self.my, self.mz, self.t]
            .iter()
            .all(|x| x.is_finite())
        {
            Ok(())
        } else {
            Err(MeshGenError::NonFiniteInput)
        }
    }
}

/// A point in the section plane at which stress is recovered.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StressPoint {
    pub y: f64,
    pub z: f64,
}

impl StressPoint {
    pub fn new(y: f64, z: f64) -> Self {
        StressPoint { y, z }
    }

    /// Distance from the section centroid (the `r` in `T*r/J`).
    pub fn radius(&self) -> f64 {
        self.y.hypot(self.z)
    }
}

impl From<[f64; 2]> for StressPoint {
    fn from([y, z]: [f64; 2]) -> Self {
        StressPoint { y, z }
    }
}

/// The four corner stress points of a `width_y` x `depth_z` rectangle,
/// counter-clockwise in the `y`-`z` plane starting at `(+y, +z)`:
/// `(+y,+z), (-y,+z), (-y,-z), (+y,-z)`.
pub fn corner_stress_points(width_y: f64, depth_z: f64) -> Result<[StressPoint; 4], MeshGenError> {
    if !(width_y.is_finite() && width_y > 0.0 && depth_z.is_finite() && depth_z > 0.0) {
        return Err(MeshGenError::InvalidSection);
    }
    let (hy, hz) = (width_y / 2.0, depth_z / 2.0);
    Ok([
        StressPoint::new(hy, hz),
        StressPoint::new(-hy, hz),
        StressPoint::new(-hy, -hz),
        StressPoint::new(hy, -hz),
    ])
}

/// Recovered stress at one stress point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointStress {
    pub point: StressPoint,
    /// Normal stress `sigma = N/A + My*z/Iy - Mz*y/Iz`
    /// (tensile positive; see [`SectionForces`] for the convention).
    pub sigma: f64,
    /// Torsional shear estimate `tau = T*r/J`, signed with `T`.
    /// **Partial / approximate:** exact only for circular sections. For
    /// non-circular sections `J` must be the Saint-Venant torsion
    /// constant and even then `T*r/J` is only a rough magnitude (e.g.
    /// the true shear stress at a rectangle corner is zero, not
    /// maximal). `None` when the section has no torsion constant.
    pub tau_torsion: Option<f64>,
    /// `sqrt(sigma^2 + 3*tau^2)`; equals `|sigma|` when there is no
    /// torsional shear.
    pub von_mises: f64,
}

/// The extreme (max or min) normal stress over a set of stress points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StressExtreme {
    pub point_index: usize,
    pub sigma: f64,
}

/// Result of [`recover_section_stress`].
#[derive(Debug, Clone, PartialEq)]
pub struct SectionStressResult {
    pub points: Vec<PointStress>,
    pub max_sigma: StressExtreme,
    pub min_sigma: StressExtreme,
}

/// Recover normal (and estimated torsional shear) stress at `points`
/// from section forces:
///
/// ```text
/// sigma = N/A + My*z/Iy - Mz*y/Iz
/// tau   = T*r/J          (estimate; exact only for circular sections)
/// ```
///
/// See [`SectionForces`] for the sign convention and
/// [`PointStress::tau_torsion`] for the torsion caveat. A non-zero `t`
/// with no torsion constant on the section is an error rather than a
/// silently dropped shear.
pub fn recover_section_stress(
    forces: &SectionForces,
    section: &BeamSection,
    points: &[StressPoint],
) -> Result<SectionStressResult, MeshGenError> {
    section.validate()?;
    forces.validate()?;
    if points.is_empty() {
        return Err(MeshGenError::EmptyStressPoints);
    }
    if points.iter().any(|p| !p.y.is_finite() || !p.z.is_finite()) {
        return Err(MeshGenError::NonFiniteInput);
    }
    if forces.t != 0.0 && section.torsion_constant.is_none() {
        return Err(MeshGenError::MissingTorsionConstant);
    }

    let mut recovered = Vec::with_capacity(points.len());
    for &point in points {
        let sigma = forces.n / section.area + forces.my * point.z / section.iy
            - forces.mz * point.y / section.iz;
        let tau_torsion = section
            .torsion_constant
            .map(|j| forces.t * point.radius() / j);
        let tau = tau_torsion.unwrap_or(0.0);
        recovered.push(PointStress {
            point,
            sigma,
            tau_torsion,
            von_mises: (sigma * sigma + 3.0 * tau * tau).sqrt(),
        });
    }
    let extreme = |want_max: bool| -> StressExtreme {
        let mut best = StressExtreme {
            point_index: 0,
            sigma: recovered[0].sigma,
        };
        for (i, p) in recovered.iter().enumerate().skip(1) {
            if (want_max && p.sigma > best.sigma) || (!want_max && p.sigma < best.sigma) {
                best = StressExtreme {
                    point_index: i,
                    sigma: p.sigma,
                };
            }
        }
        best
    };
    Ok(SectionStressResult {
        max_sigma: extreme(true),
        min_sigma: extreme(false),
        points: recovered,
    })
}

/// One named load combination's section forces, for envelopes.
#[derive(Debug, Clone, PartialEq)]
pub struct NamedSectionForces {
    pub name: String,
    pub forces: SectionForces,
}

/// Per-point stress envelope over several combinations.
#[derive(Debug, Clone, PartialEq)]
pub struct PointStressEnvelope {
    pub point: StressPoint,
    pub max_sigma: f64,
    pub max_combination_index: usize,
    pub max_combination_name: String,
    pub min_sigma: f64,
    pub min_combination_index: usize,
    pub min_combination_name: String,
    /// Largest `|tau|` over the combinations and its combination, when
    /// torsional shear could be estimated.
    pub max_abs_tau: Option<(f64, usize, String)>,
}

/// Envelope of [`recover_section_stress`] over `combinations`: for each
/// stress point, the maximum and minimum normal stress and which
/// combination controls each. Ties keep the earliest combination.
pub fn section_stress_envelope(
    combinations: &[NamedSectionForces],
    section: &BeamSection,
    points: &[StressPoint],
) -> Result<Vec<PointStressEnvelope>, MeshGenError> {
    if combinations.is_empty() {
        return Err(MeshGenError::EmptyCombinations);
    }
    let mut envelope: Vec<PointStressEnvelope> = Vec::new();
    for (combo_index, combo) in combinations.iter().enumerate() {
        let result = recover_section_stress(&combo.forces, section, points)?;
        if combo_index == 0 {
            envelope = result
                .points
                .iter()
                .map(|p| PointStressEnvelope {
                    point: p.point,
                    max_sigma: p.sigma,
                    max_combination_index: 0,
                    max_combination_name: combo.name.clone(),
                    min_sigma: p.sigma,
                    min_combination_index: 0,
                    min_combination_name: combo.name.clone(),
                    max_abs_tau: p.tau_torsion.map(|tau| (tau.abs(), 0, combo.name.clone())),
                })
                .collect();
            continue;
        }
        for (slot, p) in envelope.iter_mut().zip(result.points.iter()) {
            if p.sigma > slot.max_sigma {
                slot.max_sigma = p.sigma;
                slot.max_combination_index = combo_index;
                slot.max_combination_name = combo.name.clone();
            }
            if p.sigma < slot.min_sigma {
                slot.min_sigma = p.sigma;
                slot.min_combination_index = combo_index;
                slot.min_combination_name = combo.name.clone();
            }
            if let Some(tau) = p.tau_torsion {
                let better = slot
                    .max_abs_tau
                    .as_ref()
                    .is_none_or(|(current, _, _)| tau.abs() > *current);
                if better {
                    slot.max_abs_tau = Some((tau.abs(), combo_index, combo.name.clone()));
                }
            }
        }
    }
    Ok(envelope)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    fn unit_square_corners() -> [Vec3; 4] {
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
    }

    fn unit_cube() -> HexMesh {
        generate_hex_mesh_box(
            [0.0, 0.0, 0.0],
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            1,
            1,
            1,
            [1.0, 1.0, 1.0],
        )
        .unwrap()
    }

    #[test]
    fn quad_mesh_counts_and_connectivity() {
        let mesh = generate_quad_mesh(unit_square_corners(), 4, 3, 1.0, 1.0).unwrap();
        assert_eq!(
            mesh.counts(),
            MeshCounts {
                node_count: 20,
                element_count: 12
            }
        );
        assert_eq!(quad_mesh_counts(4, 3).unwrap(), mesh.counts());
        // First quad CCW, node (i, j) at j * (nx + 1) + i.
        assert_eq!(mesh.quads[0], [0, 1, 6, 5]);
        assert!(approx(mesh.nodes[6][0], 0.25) && approx(mesh.nodes[6][1], 1.0 / 3.0));
        // Triangle split doubles the element count, keeps nodes.
        let tris = split_quad_mesh_to_tris(&mesh, QuadDiagonal::Main);
        assert_eq!(tris.counts().element_count, 24);
        assert_eq!(tris.tris[0], [0, 1, 6]);
        assert_eq!(tris.tris[1], [0, 6, 5]);
        let anti = split_quad_mesh_to_tris(&mesh, QuadDiagonal::Anti);
        assert_eq!(anti.tris[0], [0, 1, 5]);
        assert!(generate_quad_mesh(unit_square_corners(), 0, 3, 1.0, 1.0).is_err());
    }

    #[test]
    fn bias_grading_monotonic_spacing() {
        // Ratio 2: spacings double each step (1/7, 2/7, 4/7 of the span).
        let params = graded_parameters(3, 2.0).unwrap();
        assert!(approx(params[0], 0.0) && approx(params[3], 1.0));
        assert!(approx(params[1], 1.0 / 7.0));
        assert!(approx(params[2], 3.0 / 7.0));
        let spacings: Vec<f64> = params.windows(2).map(|w| w[1] - w[0]).collect();
        assert!(spacings[0] < spacings[1] && spacings[1] < spacings[2]);
        // Ratio < 1 shrinks towards the positive end.
        let params = graded_parameters(3, 0.5).unwrap();
        let spacings: Vec<f64> = params.windows(2).map(|w| w[1] - w[0]).collect();
        assert!(spacings[0] > spacings[1] && spacings[1] > spacings[2]);
        // Uniform and invalid ratios.
        assert_eq!(graded_parameters(2, 1.0).unwrap(), vec![0.0, 0.5, 1.0]);
        assert!(graded_parameters(2, 0.0).is_err());
        assert!(graded_parameters(2, -1.0).is_err());
        // Bias shows up in node positions along u.
        let mesh = generate_quad_mesh(unit_square_corners(), 3, 1, 2.0, 1.0).unwrap();
        assert!(approx(mesh.nodes[1][0], 1.0 / 7.0));
        assert!(approx(mesh.nodes[2][0], 3.0 / 7.0));
    }

    #[test]
    fn hex_mesh_counts_box_and_corners_agree() {
        let boxed = generate_hex_mesh_box(
            [0.0, 0.0, 0.0],
            [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            2,
            3,
            4,
            [1.0, 1.0, 1.0],
        )
        .unwrap();
        assert_eq!(
            boxed.counts(),
            MeshCounts {
                node_count: 3 * 4 * 5,
                element_count: 24
            }
        );
        assert_eq!(hex_mesh_counts(2, 3, 4).unwrap(), boxed.counts());
        // First hex: bottom quad CCW then the k+1 layer.
        assert_eq!(boxed.hexes[0], [0, 1, 4, 3, 12, 13, 16, 15]);

        let corners = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [2.0, 0.0, 1.0],
            [2.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let from_corners = generate_hex_mesh_corners(corners, 2, 3, 4, [1.0, 1.0, 1.0]).unwrap();
        assert_eq!(from_corners.nodes, boxed.nodes);
        assert_eq!(from_corners.hexes, boxed.hexes);
    }

    #[test]
    fn extrude_and_revolve_counts() {
        let quad = generate_quad_mesh(unit_square_corners(), 2, 2, 1.0, 1.0).unwrap();
        let extruded =
            extrude_surface_mesh(&quad.nodes, &quad.quads, &[], [0.0, 0.0, 3.0], 3, 1.0).unwrap();
        assert_eq!(extruded.nodes.len(), 9 * 4);
        assert_eq!(extruded.hexes.len(), 4 * 3);
        assert!(extruded.wedges.is_empty());
        // Top layer sits at z = 3.
        assert!(approx(extruded.nodes[27][2], 3.0));
        // Extruded unit hexes are valid with positive volume.
        let quality = assess_hexes(&extruded.nodes, &extruded.hexes).unwrap();
        assert!(quality.iter().all(|q| q.valid && q.volume > 0.0));

        // Triangles extrude to wedges.
        let tris = split_quad_mesh_to_tris(&quad, QuadDiagonal::Main);
        let wedges =
            extrude_surface_mesh(&tris.nodes, &[], &tris.tris, [0.0, 0.0, 1.0], 2, 1.0).unwrap();
        assert_eq!(wedges.wedges.len(), 8 * 2);
        assert_eq!(wedges.wedges[0], [0, 1, 4, 9, 10, 13]);

        // Revolve a quad strip about the z axis by 90 degrees. The quad
        // is ordered so its normal (+y at the start) aligns with the
        // sweep direction, giving positively oriented hexes.
        let strip_nodes = vec![
            [1.0, 0.0, 0.0],
            [1.0, 0.0, 1.0],
            [2.0, 0.0, 1.0],
            [2.0, 0.0, 0.0],
        ];
        let revolved = revolve_surface_mesh(
            &strip_nodes,
            &[[0, 1, 2, 3]],
            &[],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            std::f64::consts::FRAC_PI_2,
            4,
            1.0,
        )
        .unwrap();
        assert_eq!(revolved.nodes.len(), 4 * 5);
        assert_eq!(revolved.hexes.len(), 4);
        // Last layer: (1,0,0) rotated +90 deg about z is (0,1,0).
        let last = revolved.nodes[16];
        assert!(approx(last[0], 0.0) && approx(last[1], 1.0) && approx(last[2], 0.0));
        let quality = assess_hexes(&revolved.nodes, &revolved.hexes).unwrap();
        assert!(quality.iter().all(|q| q.valid));
    }

    #[test]
    fn merge_tolerance_behaviour() {
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.000_5, 0.0, 0.0], // within 1e-3 of node 1
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0], // exact duplicate of node 0
        ];
        let merged = merge_coincident_nodes(&nodes, 1e-3).unwrap();
        assert_eq!(merged.nodes.len(), 3);
        assert_eq!(merged.merged_count, 2);
        assert_eq!(merged.old_to_new, vec![0, 1, 1, 2, 0]);
        // Kept position is the first occurrence, unmoved.
        assert_eq!(merged.nodes[1], [1.0, 0.0, 0.0]);

        // Tighter tolerance keeps the near-duplicate.
        let merged = merge_coincident_nodes(&nodes, 1e-4).unwrap();
        assert_eq!(merged.nodes.len(), 4);
        assert_eq!(merged.merged_count, 1);
        // Zero tolerance merges exact duplicates only.
        let merged = merge_coincident_nodes(&nodes, 0.0).unwrap();
        assert_eq!(merged.merged_count, 1);
        assert!(merge_coincident_nodes(&nodes, -1.0).is_err());

        // Remapping drops elements that collapse.
        let quads = [[0, 1, 2, 3], [0, 1, 3, 4]];
        let mesh = merge_and_remap(&nodes, &quads, 1e-3).unwrap();
        assert_eq!(mesh.dropped_degenerate, 2);
        assert!(mesh.elements.is_empty());
        // A quad that survives remapping.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
        ];
        let mesh = merge_and_remap(&nodes, &[[0, 4, 2, 3]], 0.0).unwrap();
        assert_eq!(mesh.elements, vec![[0, 1, 2, 3]]);
        assert_eq!(mesh.dropped_degenerate, 0);
    }

    #[test]
    fn quad_quality_perfect_and_distorted() {
        let nodes = unit_square_corners().to_vec();
        let q = assess_quads(&nodes, &[[0, 1, 2, 3]]).unwrap().remove(0);
        assert!(approx(q.aspect_ratio, 1.0));
        assert!(q.corner_angles_deg.iter().all(|&a| approx(a, 90.0)));
        assert!(approx(q.skewness, 0.0));
        assert!(approx(q.warpage, 0.0));
        // Unit square on the [-1,1]^2 reference: Jacobian 0.25 everywhere.
        assert!(q.jacobians.iter().all(|&j| approx(j, 0.25)));
        assert!(q.normalized_jacobians.iter().all(|&j| approx(j, 1.0)));
        assert!(q.valid);

        // Trapezoid (0,0),(2,0),(1,1),(0,1): angles 90/45/135/90,
        // skewness 0.5, aspect 2, still valid.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let q = assess_quads(&nodes, &[[0, 1, 2, 3]]).unwrap().remove(0);
        assert!(approx(q.aspect_ratio, 2.0));
        assert!(approx(q.corner_angles_deg[1], 45.0));
        assert!(approx(q.corner_angles_deg[2], 135.0));
        assert!(approx(q.skewness, 0.5));
        assert!(q.valid && q.min_jacobian > 0.0);

        // Warped quad: one corner lifted by 1. Newell-plane distance of
        // every corner is 0.5/sqrt(6) = 0.204124...
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 0.0],
        ];
        let q = assess_quads(&nodes, &[[0, 1, 2, 3]]).unwrap().remove(0);
        assert!(approx(q.warpage, 0.5 / 6.0_f64.sqrt()));

        // Bow-tie is invalid (mixed Jacobian signs).
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let q = assess_quads(&nodes, &[[0, 1, 2, 3]]).unwrap().remove(0);
        assert!(!q.valid);
    }

    #[test]
    fn hex_quality_perfect_sheared_and_inverted() {
        let cube = unit_cube();
        let q = assess_hexes(&cube.nodes, &cube.hexes).unwrap().remove(0);
        assert!(approx(q.aspect_ratio, 1.0));
        assert!(q.scaled_jacobians.iter().all(|&j| approx(j, 1.0)));
        assert!(approx(q.min_scaled_jacobian, 1.0));
        assert!(approx(q.warped_face_max, 0.0));
        assert!(approx(q.volume, 1.0));
        assert!(q.valid);

        // Shear x' = x + 0.5 z: scaled Jacobian 1/sqrt(1.25) at every
        // corner, aspect sqrt(1.25), volume unchanged.
        let sheared: Vec<Vec3> = cube
            .nodes
            .iter()
            .map(|p| [p[0] + 0.5 * p[2], p[1], p[2]])
            .collect();
        let q = assess_hexes(&sheared, &cube.hexes).unwrap().remove(0);
        assert!(approx(q.min_scaled_jacobian, 1.0 / 1.25_f64.sqrt()));
        assert!(approx(q.aspect_ratio, 1.25_f64.sqrt()));
        assert!(approx(q.volume, 1.0));
        assert!(q.valid);

        // Swapping bottom and top inverts the element. (Global node ids
        // are row-major, so derive the swap from the actual connectivity
        // rather than assuming ids 0..8 are in element-local order.)
        let h = cube.hexes[0];
        let inverted = [[h[4], h[5], h[6], h[7], h[0], h[1], h[2], h[3]]];
        let q = assess_hexes(&cube.nodes, &inverted).unwrap().remove(0);
        assert!(approx(q.min_scaled_jacobian, -1.0));
        assert!(approx(q.volume, -1.0));
        assert!(!q.valid);
    }

    #[test]
    fn tet_quality_regular_and_flat() {
        // Regular tetrahedron, edge 1: volume 1/(6*sqrt(2)), aspect 1.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.5, 3.0_f64.sqrt() / 2.0, 0.0],
            [0.5, 3.0_f64.sqrt() / 6.0, (2.0_f64 / 3.0).sqrt()],
        ];
        let q = assess_tets(&nodes, &[[0, 1, 2, 3]]).unwrap().remove(0);
        assert!(approx(q.volume, 1.0 / (6.0 * 2.0_f64.sqrt())));
        assert!(approx(q.aspect_ratio, 1.0));
        assert!(q.valid);

        // Flat tet: tiny volume, large aspect.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 0.01],
        ];
        let q = assess_tets(&nodes, &[[0, 1, 2, 3]]).unwrap().remove(0);
        assert!(approx(q.volume, 0.01 / 6.0));
        assert!(q.aspect_ratio > 100.0);
    }

    #[test]
    fn free_faces_one_and_two_hexes() {
        let cube = unit_cube();
        let faces = free_faces_hex(&cube.hexes);
        assert_eq!(faces.len(), 6);
        // Bottom / top faces with outward (-z / +z) winding. Global ids
        // are row-major: bottom corners are 0,1,3,2 in element order.
        assert!(faces.contains(&[0, 2, 3, 1]));
        assert!(faces.contains(&[4, 5, 7, 6]));

        // Two hexes side by side share one face: 6 + 6 - 2 = 10 free.
        let two = generate_hex_mesh_box(
            [0.0, 0.0, 0.0],
            [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            2,
            1,
            1,
            [1.0, 1.0, 1.0],
        )
        .unwrap();
        assert_eq!(free_faces_hex(&two.hexes).len(), 10);
    }

    #[test]
    fn quality_report_worst_first_and_thresholds() {
        // One perfect quad, one very skewed quad.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [3.0, 0.0, 0.0],
            [4.0, 0.0, 0.0],
            [4.9, 0.1, 0.0],
            [3.9, 0.1, 0.0],
        ];
        let report = quad_quality_report(
            &nodes,
            &[[0, 1, 2, 3], [4, 5, 6, 7]],
            QualityThresholds::default(),
            10,
        )
        .unwrap();
        assert_eq!(report.total_elements, 2);
        assert_eq!(report.valid_elements, 2);
        assert_eq!(report.failing_elements, 1);
        assert_eq!(report.worst[0].element, 1);
        assert_eq!(report.worst[1].element, 0);

        // Hex report on a 2x1x1 box: both perfect, none failing.
        let two = generate_hex_mesh_box(
            [0.0, 0.0, 0.0],
            [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            2,
            1,
            1,
            [1.0, 1.0, 1.0],
        )
        .unwrap();
        let report =
            hex_quality_report(&two.nodes, &two.hexes, QualityThresholds::default(), 1).unwrap();
        assert_eq!(report.failing_elements, 0);
        assert_eq!(report.worst.len(), 1);
    }

    /// Quick-wins round: edited thresholds flip pass/fail on a distorted
    /// element, and the thresholds persist (partial JSON = defaults for
    /// the missing fields; nonsense is sanitised).
    #[test]
    fn edited_thresholds_flip_pass_fail_and_persist() {
        // A 6:1 rectangle: aspect 6 > default 5 (fails), skewness 0,
        // Jacobian 1 — only the aspect threshold decides.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [6.0, 0.0, 0.0],
            [6.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let quads = [[0, 1, 2, 3]];
        let q = assess_quads(&nodes, &quads).unwrap().remove(0);
        assert!(q.valid && (q.aspect_ratio - 6.0).abs() < 1e-12);
        assert!(q.fails(&QualityThresholds::default()));
        let relaxed = QualityThresholds {
            max_aspect_ratio: 10.0,
            ..Default::default()
        };
        assert!(!q.fails(&relaxed));
        let report = quad_quality_report(&nodes, &quads, relaxed, 10).unwrap();
        assert_eq!(report.failing_elements, 0);
        // Tightening another threshold flips it back.
        let strict = QualityThresholds {
            max_aspect_ratio: 10.0,
            min_normalized_jacobian: 1.0,
            ..Default::default()
        };
        assert!(!q.fails(&strict), "Jacobian is exactly 1");
        let strict = QualityThresholds {
            max_skewness: -0.1,
            ..relaxed
        };
        assert!(q.fails(&strict));

        // Persistence shape: round-trip, missing fields = defaults.
        let json = serde_json::to_string(&relaxed).unwrap();
        let back: QualityThresholds = serde_json::from_str(&json).unwrap();
        assert_eq!(back, relaxed);
        let partial: QualityThresholds =
            serde_json::from_str(r#"{"max_aspect_ratio": 8.0}"#).unwrap();
        assert_eq!(partial.max_aspect_ratio, 8.0);
        assert_eq!(
            partial.max_skewness,
            QualityThresholds::default().max_skewness
        );
        assert!(QualityThresholds::default().is_default());
        assert!(!relaxed.is_default());
        // Hand-edited nonsense is clamped / defaulted, never propagated.
        let bad = QualityThresholds {
            max_aspect_ratio: f64::NAN,
            max_skewness: 7.0,
            min_scaled_jacobian: -3.0,
            ..Default::default()
        }
        .sanitized();
        assert_eq!(bad.max_aspect_ratio, 5.0);
        assert_eq!(bad.max_skewness, 1.0);
        assert_eq!(bad.min_scaled_jacobian, -1.0);
    }

    #[test]
    fn section_stress_rectangle_hand_calc() {
        // Rectangle width_y = 0.2, depth_z = 0.4:
        // A = 0.08, Iy = 0.2*0.4^3/12, Iz = 0.4*0.2^3/12.
        let section = BeamSection::rectangle(0.2, 0.4);
        assert!(approx(section.area, 0.08));
        assert!(approx(section.iy, 0.2 * 0.064 / 12.0));
        assert!(approx(section.iz, 0.4 * 0.008 / 12.0));

        // N = 80 -> N/A = 1000.
        // My = 32/3 -> My*z/Iy at z = +0.2 is +2000.
        // Mz = 8/3  -> -Mz*y/Iz at y = +0.1 is -1000.
        let forces = SectionForces {
            n: 80.0,
            my: 32.0 / 3.0,
            mz: 8.0 / 3.0,
            t: 0.0,
        };
        let corners = corner_stress_points(0.2, 0.4).unwrap();
        assert_eq!(corners[0], StressPoint::new(0.1, 0.2));
        let result = recover_section_stress(&forces, &section, &corners).unwrap();
        // (+y,+z): 1000 + 2000 - 1000; (-y,+z): 1000 + 2000 + 1000;
        // (-y,-z): 1000 - 2000 + 1000; (+y,-z): 1000 - 2000 - 1000.
        let expected = [2000.0, 4000.0, 0.0, -2000.0];
        for (point, &want) in result.points.iter().zip(expected.iter()) {
            assert!(
                (point.sigma - want).abs() < 1e-6,
                "sigma {} != {want}",
                point.sigma
            );
            assert_eq!(point.tau_torsion, None);
            assert!(approx(point.von_mises, want.abs()));
        }
        assert_eq!(result.max_sigma.point_index, 1);
        assert!(approx(result.max_sigma.sigma, 4000.0));
        assert_eq!(result.min_sigma.point_index, 3);
        assert!(approx(result.min_sigma.sigma, -2000.0));
    }

    #[test]
    fn section_stress_torsion_estimate() {
        // Point (0.03, 0.04) has r = 0.05; T = 100, J = 0.001 gives
        // tau = T*r/J = 5000. Pure torsion: von Mises = sqrt(3)*tau.
        let section = BeamSection::new(0.01, 1.0e-4, 1.0e-4).with_torsion_constant(0.001);
        let forces = SectionForces {
            n: 0.0,
            my: 0.0,
            mz: 0.0,
            t: 100.0,
        };
        let result =
            recover_section_stress(&forces, &section, &[StressPoint::new(0.03, 0.04)]).unwrap();
        let point = result.points[0];
        assert!(approx(point.sigma, 0.0));
        assert!(approx(point.tau_torsion.unwrap(), 5000.0));
        assert!(approx(point.von_mises, 3.0_f64.sqrt() * 5000.0));

        // Torque without a torsion constant is an error, not silent zero.
        let no_j = BeamSection::new(0.01, 1.0e-4, 1.0e-4);
        assert_eq!(
            recover_section_stress(&forces, &no_j, &[StressPoint::new(0.03, 0.04)]),
            Err(MeshGenError::MissingTorsionConstant)
        );
    }

    #[test]
    fn section_stress_envelope_controlling_combos() {
        let section = BeamSection::rectangle(0.2, 0.4);
        let corners = corner_stress_points(0.2, 0.4).unwrap();
        let combos = vec![
            NamedSectionForces {
                name: "axial".to_string(),
                forces: SectionForces {
                    n: 80.0,
                    ..Default::default()
                },
            },
            NamedSectionForces {
                name: "bending".to_string(),
                forces: SectionForces {
                    my: 32.0 / 3.0,
                    ..Default::default()
                },
            },
            NamedSectionForces {
                name: "reverse".to_string(),
                forces: SectionForces {
                    n: -80.0,
                    my: -32.0 / 3.0,
                    ..Default::default()
                },
            },
        ];
        let envelope = section_stress_envelope(&combos, &section, &corners).unwrap();
        assert_eq!(envelope.len(), 4);
        // Corner 0 (+y,+z): axial 1000, bending +2000, reverse -3000.
        let corner0 = &envelope[0];
        assert!(approx(corner0.max_sigma, 2000.0));
        assert_eq!(corner0.max_combination_name, "bending");
        assert!(approx(corner0.min_sigma, -3000.0));
        assert_eq!(corner0.min_combination_index, 2);
        // Corner 2 (-y,-z): axial 1000, bending -2000, reverse +1000;
        // the max tie keeps the earliest combination.
        let corner2 = &envelope[2];
        assert!(approx(corner2.max_sigma, 1000.0));
        assert_eq!(corner2.max_combination_name, "axial");
        assert!(approx(corner2.min_sigma, -2000.0));
        assert_eq!(corner2.min_combination_name, "bending");

        assert!(section_stress_envelope(&[], &section, &corners).is_err());
        assert!(recover_section_stress(&SectionForces::default(), &section, &[]).is_err());
    }
}
