//! Solid continuum elements: the four-node tetrahedron (`Tet4`) and the
//! eight-node hexahedron (`Hex8`).
//!
//! A solid references its nodes and a [`Material`] (for `E` and `ν`); like a
//! shell it references **no section** — a continuum element's stiffness comes
//! from the material and the geometry alone.
//!
//! # Node order conventions
//!
//! The orders below are the ones the analysis crate's
//! `add_solid_tet4` / `add_solid_hex8` document, so a model element crosses
//! the bridge without any reordering.
//!
//! * **Tet4** — nodes `0-1-2` are ordered **counter-clockwise seen from node
//!   3** (right-hand rule).  Equivalently: the signed volume
//!   `det[p1−p0, p2−p0, p3−p0] / 6` is **positive**.  Swapping any two nodes
//!   inverts the element (negative volume), which validation rejects.
//! * **Hex8** — the **bottom face counter-clockwise**, then the **top face in
//!   the same order**: `(-1,-1,-1)`, `(1,-1,-1)`, `(1,1,-1)`, `(-1,1,-1)`,
//!   `(-1,-1,1)`, `(1,-1,1)`, `(1,1,1)`, `(-1,1,1)` in natural coordinates.
//!   Every face is therefore wound **outward** (counter-clockwise seen from
//!   outside the element).
//!
//! # Geometry rules (see [`validate_tet4_geometry`] / [`validate_hex8_geometry`])
//!
//! * **Tet4**: the signed volume must exceed [`SOLID_VOLUME_TOLERANCE_M3`] —
//!   a flat or inverted tetrahedron is rejected;
//! * **Hex8**: each of the six faces must be a non-degenerate quad wound
//!   **outward** (its right-hand-rule normal points away from the element
//!   centroid), and the Jacobian must be **positive at the element centre**.
//!
//! These are the *model-level* checks; they are deliberately cheaper than the
//! analysis crate's (which additionally tests the Jacobian at all eight 2×2×2
//! Gauss points).  The solver re-validates rigorously when the element is
//! added, so the schema layer rejects gross errors early without ever
//! accepting an element the solver would refuse.
//!
//! # Units (SI)
//!
//! Coordinates are metres; volumes are cubic metres.

use crate::ids::{MaterialId, NodeId, SolidId};
use serde::{Deserialize, Serialize};

/// Smallest accepted `Tet4` signed volume, in m³.
///
/// The analysis crate rejects a tetrahedron whose volume is at or below
/// `1e-14` m³ (`solid::validate_element_geometry`); this is the same bound, so
/// the schema cannot accept an element the solver would refuse (or refuse one
/// it would accept).
pub const SOLID_VOLUME_TOLERANCE_M3: f64 = 1.0e-14;

/// `1/√3` — the 2-point Gauss abscissa (the analysis crate's `G`).
const G: f64 = 0.577_350_269_189_625_7;

/// `Hex8` natural-node sign pattern; index order matches the documented node
/// order (the analysis crate's `HEX_SIGNS`).
const HEX_SIGNS: [[f64; 3]; 8] = [
    [-1.0, -1.0, -1.0],
    [1.0, -1.0, -1.0],
    [1.0, 1.0, -1.0],
    [-1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0],
    [1.0, -1.0, 1.0],
    [1.0, 1.0, 1.0],
    [-1.0, 1.0, 1.0],
];

/// The six `Hex8` faces as node-index quads in **outward-wound** order
/// (counter-clockwise seen from outside the element).
///
/// With the documented node order these are the bottom face (`−z`), top face
/// (`+z`), front (`−y`), right (`+x`), back (`+y`) and left (`−x`); the
/// right-hand-rule normal of each winding points out of the element.
const HEX8_FACES: [[usize; 4]; 6] = [
    [0, 3, 2, 1], // bottom, normal −z
    [4, 5, 6, 7], // top,    normal +z
    [0, 1, 5, 4], // front,  normal −y
    [1, 2, 6, 5], // right,  normal +x
    [2, 3, 7, 6], // back,   normal +y
    [3, 0, 4, 7], // left,   normal −x
];

/// A four-node tetrahedron (`Tet4`) solid element.
///
/// See the [module documentation](self) for the node-order convention and the
/// geometry rules.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SolidTet4 {
    /// Stable solid id, from the model's `next_solid` counter.
    pub id: SolidId,
    /// Corner nodes, counter-clockwise seen from node 3 (positive volume).
    pub nodes: [NodeId; 4],
    /// Material supplying `E` and `ν`.
    pub material: MaterialId,
    /// Optional user-facing name.
    #[serde(default)]
    pub name: Option<String>,
}

impl SolidTet4 {
    /// Creates an unnamed tetrahedron.
    ///
    /// References and geometry are not checked here: building/importing may
    /// temporarily leave the model invalid, and [`crate::Model::validate`] is
    /// the integrity boundary.
    pub fn new(id: SolidId, nodes: [NodeId; 4], material: MaterialId) -> Self {
        Self {
            id,
            nodes,
            material,
            name: None,
        }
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

/// An eight-node hexahedron (`Hex8`) solid element.
///
/// See the [module documentation](self) for the node-order convention and the
/// geometry rules.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SolidHex8 {
    /// Stable solid id, from the model's `next_solid` counter.
    pub id: SolidId,
    /// Corner nodes: bottom face counter-clockwise, then the top face in the
    /// same order.
    pub nodes: [NodeId; 8],
    /// Material supplying `E` and `ν`.
    pub material: MaterialId,
    /// Optional user-facing name.
    #[serde(default)]
    pub name: Option<String>,
}

impl SolidHex8 {
    /// Creates an unnamed hexahedron.
    ///
    /// References and geometry are not checked here: building/importing may
    /// temporarily leave the model invalid, and [`crate::Model::validate`] is
    /// the integrity boundary.
    pub fn new(id: SolidId, nodes: [NodeId; 8], material: MaterialId) -> Self {
        Self {
            id,
            nodes,
            material,
            name: None,
        }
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

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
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

/// Determinant of a 3×3 row-major matrix, in the analysis crate's operation
/// order (so identical inputs give bit-identical determinants).
fn det3(m: [[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// Signed volume of a `Tet4` from its corner coordinates in element order.
///
/// `V = det[p1−p0, p2−p0, p3−p0] / 6`: positive for the documented
/// (right-handed) node order, negative for an inverted element, zero for a
/// flat one.  The determinant uses the same cofactor expansion as the
/// analysis crate.
pub fn tet4_signed_volume(coords: &[[f64; 3]; 4]) -> f64 {
    let j = [
        [
            coords[1][0] - coords[0][0],
            coords[2][0] - coords[0][0],
            coords[3][0] - coords[0][0],
        ],
        [
            coords[1][1] - coords[0][1],
            coords[2][1] - coords[0][1],
            coords[3][1] - coords[0][1],
        ],
        [
            coords[1][2] - coords[0][2],
            coords[2][2] - coords[0][2],
            coords[3][2] - coords[0][2],
        ],
    ];
    det3(j) / 6.0
}

/// Shape-function natural derivatives of a `Hex8` at `(ξ, η, ζ)` — the
/// analysis crate's `hex8_shape` derivative block.
fn hex8_dn(xi: f64, eta: f64, zeta: f64) -> [[f64; 3]; 8] {
    let mut dn = [[0.0; 3]; 8];
    for i in 0..8 {
        let [sx, sy, sz] = HEX_SIGNS[i];
        dn[i][0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
        dn[i][1] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
        dn[i][2] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
    }
    dn
}

/// Jacobian matrix `J[r][c] = Σ_i dN_i/dξ_r · x_i[c]` of a `Hex8` at
/// `(ξ, η, ζ)` — the analysis crate's `hex8_b` Jacobian block.
fn hex8_jacobian(coords: &[[f64; 3]; 8], xi: f64, eta: f64, zeta: f64) -> [[f64; 3]; 3] {
    let dn = hex8_dn(xi, eta, zeta);
    let mut j = [[0.0; 3]; 3];
    for i in 0..8 {
        for r in 0..3 {
            for c in 0..3 {
                j[r][c] += dn[i][r] * coords[i][c];
            }
        }
    }
    j
}

/// Volume of a `Hex8` (m³): the sum of the Jacobian determinants over the
/// eight 2×2×2 Gauss points — exactly the integral
/// `Σ_gp detJ(gp)` behind the analysis crate's consistent body load, so a
/// total-force load divided by this volume reproduces the intended force.
pub fn hex8_volume(coords: &[[f64; 3]; 8]) -> f64 {
    let mut volume = 0.0;
    for &[sx, sy, sz] in &HEX_SIGNS {
        volume += det3(hex8_jacobian(coords, G * sx, G * sy, G * sz));
    }
    volume
}

/// Validates the geometry of a `Tet4` from its corner coordinates in element
/// order.
///
/// The signed volume must exceed [`SOLID_VOLUME_TOLERANCE_M3`] — the same
/// bound the analysis crate applies — so a flat (zero-volume) or inverted
/// (negative-volume) tetrahedron is rejected.
pub fn validate_tet4_geometry(coords: &[[f64; 3]; 4]) -> Result<(), &'static str> {
    let volume = tet4_signed_volume(coords);
    if volume <= SOLID_VOLUME_TOLERANCE_M3 {
        return Err(
            "tetrahedron has non-positive volume: the node order is inverted \
             or the element is degenerate",
        );
    }
    Ok(())
}

/// Validates the geometry of a `Hex8` from its corner coordinates in element
/// order.
///
/// Two checks, both of which an inverted or tangled element fails:
///
/// 1. **Faces** — each of the six faces, in the outward-wound order of
///    [`HEX8_FACES`], must have non-zero area and its right-hand-rule normal
///    must point away from the element centroid;
/// 2. **Centre Jacobian** — `det J` at the element centre `(0, 0, 0)` must be
///    positive.
///
/// The analysis crate additionally tests the Jacobian at all eight Gauss
/// points when the element is added; this is the cheap model-level filter.
pub fn validate_hex8_geometry(coords: &[[f64; 3]; 8]) -> Result<(), &'static str> {
    // 1. Outward-wound, non-degenerate faces.
    let mut centroid = [0.0; 3];
    for corner in coords {
        for axis in 0..3 {
            centroid[axis] += corner[axis] / 8.0;
        }
    }
    for face in HEX8_FACES {
        let quad = [
            coords[face[0]],
            coords[face[1]],
            coords[face[2]],
            coords[face[3]],
        ];
        // Diagonal cross product: the same area/normal measure the shell
        // module uses for a quad.
        let normal = cross(sub(quad[2], quad[0]), sub(quad[3], quad[1]));
        let area = 0.5 * (normal[0].hypot(normal[1]).hypot(normal[2]));
        if area <= 0.0 {
            return Err("hexahedron has a collapsed (zero-area) face");
        }
        let mut face_centroid = [0.0; 3];
        for corner in &quad {
            for axis in 0..3 {
                face_centroid[axis] += corner[axis] / 4.0;
            }
        }
        let outward = sub(face_centroid, centroid);
        if dot(normal, outward) <= 0.0 {
            return Err(
                "hexahedron is inverted: a face is wound inward (its normal \
                 points into the element)",
            );
        }
    }

    // 2. Positive Jacobian at the element centre.
    if det3(hex8_jacobian(coords, 0.0, 0.0, 0.0)) <= 0.0 {
        return Err("hexahedron has a non-positive Jacobian at its centre");
    }

    Ok(())
}
