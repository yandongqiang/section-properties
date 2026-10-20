//! Flat four-node shell elements.
//!
//! A [`Shell`] is a quadrilateral Mindlin plate element carrying both
//! membrane and bending action.  It references four nodes, a [`Material`] (for
//! `E` and `ν`) and a thickness; it does **not** reference a section — a flat
//! shell's in-plane stiffness is `E·t` and its bending stiffness `E·t³/12`,
//! so a section's `A/Iy/Iz/J` are meaningless for it.
//!
//! # Node order and the positive normal
//!
//! `nodes` is ordered **counter-clockwise seen from the element's positive
//! normal**.  The normal follows from the node order by the right-hand rule
//! (the same convention the analysis crate's `add_shell_quad4` documents), so
//! reversing the order reverses the normal — and with it the direction of a
//! positive [pressure load](crate::ShellLoad).
//!
//! # Geometry rules (see [`validate_quad_geometry`])
//!
//! * adjacent nodes must not coincide (edge length > [`crate::ZERO_LENGTH_TOLERANCE_M`]);
//! * the quad must have non-zero area and must not be collapsed onto a line
//!   (collinear nodes);
//! * the four nodes must be coplanar within [`COPLANARITY_TOLERANCE`] of the
//!   quad's diagonal, so a warped quad is rejected rather than silently
//!   flattened;
//! * the winding must not cross itself (a "bow-tie" node order is rejected).
//!
//! # Units (SI)
//!
//! Coordinates are metres and `thickness` is metres.  `shear_correction` is
//! dimensionless and defaults to `5/6`, the standard Mindlin value.

use crate::ids::{MaterialId, NodeId, ShellId};
use crate::ZERO_LENGTH_TOLERANCE_M;
use serde::{Deserialize, Serialize};

/// Default shear correction factor for a Mindlin plate (`5/6`).
pub const DEFAULT_SHEAR_CORRECTION: f64 = 5.0 / 6.0;

/// Largest out-of-plane node deviation, relative to the longer quad diagonal,
/// that is still accepted as "planar".
///
/// A flat shell element is formulated in a planar local frame, so the
/// undeformed quad is projected onto a plane.  Allowing `1e-6 ×` the diagonal
/// (1 µm per metre of element size) absorbs floating-point noise and the tiny
/// warp of a nominally flat panel without accepting a genuinely warped
/// (non-planar) quad, which would make the projection direction ambiguous.
pub const COPLANARITY_TOLERANCE: f64 = 1.0e-6;

/// Relative tolerance for the zero-area and self-intersection tests: the
/// 2-D cross products are compared against `1e-12 ×` the quad's projected
/// area (the same order as the analysis crate's own degeneracy bound).
const GEOMETRY_RELATIVE_TOLERANCE: f64 = 1.0e-12;

fn default_shear() -> f64 {
    DEFAULT_SHEAR_CORRECTION
}

/// A flat four-node shell element.
///
/// See the [module documentation](self) for the node-order convention and the
/// geometry rules.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Shell {
    /// Stable shell id, from the model's `next_shell` counter.
    pub id: ShellId,
    /// Corner nodes, counter-clockwise seen from the positive normal.
    pub nodes: [NodeId; 4],
    /// Material supplying `E` and `ν`.
    pub material: MaterialId,
    /// Thickness in metres.
    pub thickness: f64,
    /// Mindlin shear correction factor, in `(0, 1]`.  Defaults to `5/6`.
    #[serde(default = "default_shear")]
    pub shear_correction: f64,
    /// Optional user-facing name.
    #[serde(default)]
    pub name: Option<String>,
}

impl Shell {
    /// Creates an unnamed shell with the default shear correction factor and
    /// no name.
    ///
    /// References and geometry are not checked here: building/importing may
    /// temporarily leave the model invalid, and [`crate::Model::validate`] is
    /// the integrity boundary.
    pub fn new(id: ShellId, nodes: [NodeId; 4], material: MaterialId, thickness: f64) -> Self {
        Self {
            id,
            nodes,
            material,
            thickness,
            shear_correction: default_shear(),
            name: None,
        }
    }

    /// Sets the shear correction factor.
    pub fn with_shear_correction(mut self, shear_correction: f64) -> Self {
        self.shear_correction = shear_correction;
        self
    }

    /// Sets the optional name.
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }

    /// True when every corner is a distinct node id.
    pub fn nodes_are_distinct(&self) -> bool {
        for (i, a) in self.nodes.iter().enumerate() {
            if self.nodes[i + 1..].contains(a) {
                return false;
            }
        }
        true
    }
}

/// Largest out-of-plane deviation of the quad's corners from its average
/// plane, and the tolerance that deviation is compared with — both in metres.
///
/// The plane is the one through the first corner whose normal is the cross
/// product of the two diagonals (the same diagonal cross product the analysis
/// crate's shell `local_frame` uses).  The tolerance is
/// [`COPLANARITY_TOLERANCE`]` ×` the longer diagonal.
///
/// This is the single implementation of the planarity measure: both
/// [`validate_quad_geometry`] and the schema's `Model::validate` use it, so the
/// app and the model cannot disagree about whether a quad is warped.
pub fn quad_coplanarity(coords: &[[f64; 3]; 4]) -> (f64, f64) {
    let diagonal_a = sub(coords[2], coords[0]);
    let diagonal_b = sub(coords[3], coords[1]);
    let normal_raw = cross(diagonal_a, diagonal_b);
    let normal_length = vector_length(normal_raw);
    let span = vector_length(diagonal_a).max(vector_length(diagonal_b));
    if normal_length == 0.0 {
        // Degenerate quad: there is no plane, but there is also no deviation.
        return (0.0, COPLANARITY_TOLERANCE * span);
    }
    let normal = scale(normal_raw, 1.0 / normal_length);
    let mut deviation: f64 = 0.0;
    for corner in &coords[1..] {
        deviation = deviation.max(dot(sub(*corner, coords[0]), normal).abs());
    }
    (deviation, COPLANARITY_TOLERANCE * span)
}

/// Validates the geometry of a four-node quad from its corner coordinates in
/// element order (counter-clockwise seen from the positive normal).
///
/// Returns a short human-readable reason on failure.  The checks, in order,
/// are the ones listed in the [module documentation](self):
///
/// 1. no adjacent nodes coincide (`≤ ZERO_LENGTH_TOLERANCE_M`);
/// 2. non-zero area — the cross product of the two diagonals,
///    `(p2 − p0) × (p3 − p1)`, which is the same test the analysis crate's
///    shell `local_frame` performs, must exceed
///    `1e-12 ×` the squared diagonal;
/// 3. coplanarity — every node must lie within
///    [`COPLANARITY_TOLERANCE`]` ×` the longer diagonal of the average plane
///    through node 0;
/// 4. no self-intersecting winding — the two pairs of opposite edges must not
///    cross in the projected plane (2-D orientation/cross-product test with a
///    `1e-12 × area` threshold).
pub fn validate_quad_geometry(coords: &[[f64; 3]; 4]) -> Result<(), &'static str> {
    // 1. Edges must have length.
    for i in 0..4 {
        if vector_length(sub(coords[(i + 1) % 4], coords[i])) <= ZERO_LENGTH_TOLERANCE_M {
            return Err("two adjacent nodes coincide");
        }
    }

    // 2. Non-zero area, via the diagonal cross product.
    let diagonal_a = sub(coords[2], coords[0]);
    let diagonal_b = sub(coords[3], coords[1]);
    let normal_raw = cross(diagonal_a, diagonal_b);
    let normal_length = vector_length(normal_raw);
    let span = vector_length(diagonal_a).max(vector_length(diagonal_b));
    if normal_length <= GEOMETRY_RELATIVE_TOLERANCE * span * span {
        return Err("quad has zero area or collinear nodes");
    }
    let normal = scale(normal_raw, 1.0 / normal_length);

    // 3. Coplanarity against the average plane through node 0.
    let (deviation, tolerance) = quad_coplanarity(coords);
    if deviation > tolerance {
        return Err("quad is warped (its four nodes are not coplanar)");
    }

    // 4. Project onto the plane and reject a self-intersecting winding.
    let ex = scale(diagonal_a, 1.0 / vector_length(diagonal_a));
    let ey = cross(normal, ex);
    let projected: [[f64; 2]; 4] = std::array::from_fn(|i| {
        let d = sub(coords[i], coords[0]);
        [dot(d, ex), dot(d, ey)]
    });

    let twice_area = (0..4)
        .map(|i| {
            let a = projected[i];
            let b = projected[(i + 1) % 4];
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>();
    let area = 0.5 * twice_area.abs();
    let threshold = GEOMETRY_RELATIVE_TOLERANCE * area.max(span * span);
    if area <= GEOMETRY_RELATIVE_TOLERANCE * span * span {
        return Err("quad has zero area");
    }
    let crosses_once = segments_cross(
        projected[0],
        projected[1],
        projected[2],
        projected[3],
        threshold,
    ) || segments_cross(
        projected[1],
        projected[2],
        projected[3],
        projected[0],
        threshold,
    );
    if crosses_once {
        return Err("quad winds on itself (self-intersecting node order)");
    }

    Ok(())
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(v: [f64; 3], factor: f64) -> [f64; 3] {
    [v[0] * factor, v[1] * factor, v[2] * factor]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vector_length(v: [f64; 3]) -> f64 {
    v[0].hypot(v[1]).hypot(v[2])
}

/// 2-D cross product `(b − a) × (c − a)` — positive for a left turn.
fn orientation(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// True when segments `ab` and `cd` cross **properly**: each segment's
/// endpoints lie strictly on opposite sides of the other.  Endpoints touching
/// or overlapping do not count — those quads are already caught by the area
/// and edge-length checks.
fn segments_cross(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2], eps: f64) -> bool {
    let d1 = orientation(a, b, c);
    let d2 = orientation(a, b, d);
    let d3 = orientation(c, d, a);
    let d4 = orientation(c, d, b);
    opposite(d1, d2, eps) && opposite(d3, d4, eps)
}

fn opposite(first: f64, second: f64, eps: f64) -> bool {
    (first > eps && second < -eps) || (first < -eps && second > eps)
}
