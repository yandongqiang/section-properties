//! Flat shell elements (membrane + plate) for the 3-D frame solver.
//!
//! A [`ShellElement3D`] is a 3- or 4-node **flat** facet element with six
//! DOFs per node `[ux, uy, uz, rx, ry, rz]` (the same DOFs as the frame
//! members of [`FrameModel3D`](crate::FrameModel3D)), so shells and members
//! share nodes directly.  The element stiffness is the uncoupled sum of a
//! membrane part and a plate-bending part formulated in the element's local
//! frame; there is no membrane–bending coupling (flat, mid-surface
//! reference, homogeneous isotropic material).
//!
//! # Formulations
//!
//! **Membrane** (`u`, `v`, drilling `θz`), both shapes:
//! Allman-type interpolation — the in-plane displacement field of the
//! 8-node serendipity quadrilateral (6-node triangle) whose mid-side
//! displacements are expressed through the corner drilling rotations,
//! `u_k = ½(u_i+u_j) + (l_ij/8)(θ_i−θ_j)·n_ij` (`n_ij` = in-plane left
//! normal of edge `i→j`) — plus the Hughes–Brezzi drilling penalty
//! `½ γ t ∫ (ω(u) − θ)² dA`, `ω = ½(v,x − u,y)`, `θ` interpolated
//! bi-/linearly, `γ = α·G`.  The quadrilateral is the element of
//! Ibrahimbegović, Taylor & Wilson (1990); the triangle is Allman's (1984)
//! with the same penalty.  `α` is [`ShellElement3D::drilling_factor`]
//! (default [`DEFAULT_DRILLING_FACTOR`]).  The membrane passes the
//! constant-stress patch test on distorted meshes for any `α`.
//!
//! **Plate**, [`ShellFormulation::Thin`] (Kirchhoff): DKQ (Batoz & Ben Tahar
//! 1982) / DKT (Batoz, Bathe & Ho 1980) — rotations interpolated with the
//! serendipity (quadratic) functions, mid-side rotations eliminated by the
//! discrete Kirchhoff constraints along the edges.  No transverse-shear
//! energy; the shear forces `Qx`, `Qy` are recovered from the moment
//! gradient (`Qx = Mx,x + Mxy,y`, `Qy = Mxy,x + My,y`, element-constant,
//! least-squares fit of the Gauss-point moments).
//!
//! **Plate**, [`ShellFormulation::Thick`] (Reissner–Mindlin): MITC4
//! (Dvorkin & Bathe 1984; Bathe & Dvorkin 1985) — bilinear `w`, `β`,
//! covariant transverse shear tied at the four edge mid-points — and, for
//! triangles, MITC3 (Lee & Bathe 2004): linear `w`, `β`, constant
//! tangential shear along each edge.  Shear correction factor 5/6.
//!
//! # Local frame and warping
//!
//! Local `z` is the facet normal: `(p3−p1)×(p4−p2)` for a quadrilateral
//! (mean plane of a warped quad), `(p2−p1)×(p3−p1)` for a triangle, so the
//! node order (counter-clockwise seen from `+z`) defines the top face.
//! Local `x` is the projection onto the facet plane of
//! [`local_x_ref`](ShellElement3D::local_x_ref) when given, otherwise of the
//! edge `p1→p2`; `y = z × x`.  The origin is the node centroid.  Nodes of a
//! warped quadrilateral are projected onto the mean plane (no rigid-link
//! warping correction); [`ShellGeometry::warpage`] reports the warping
//! metric `max|h_i| / √A` (`h_i` = node distance from the mean plane).
//!
//! # Sign conventions (element local axes)
//!
//! - `Nx, Ny, Nxy` = `∫σ dz` (force / length, tension positive).
//! - `Mx, My, Mxy` = `∫σ z dz` (moment / length); positive `Mx` puts the
//!   top face (`z = +t/2`) in tension.
//! - `Qx, Qy` = `∫τ_xz dz`, `∫τ_yz dz`.
//! - Fibre stresses `σ = N/t ± 6M/t²` (top `+`), von Mises
//!   `√(σx² − σxσy + σy² + 3τxy²)` (plane stress at the faces).
//!
//! # Loads and mass
//!
//! Uniform pressure / traction and self-weight are lumped with the
//! bi-/linear translational shape functions (`F_i = q ∫N_i dA`) — exact for
//! MITC4/MITC3 and the usual practice for DKQ/DKT, whose interior
//! deflection is not uniquely defined.  Mass: lumped (equal shares) or
//! consistent (bi-/linear `N_i N_j`) translational mass `ρ t`, rotary
//! inertia `ρ t³/12` per rotation (drilling included).

use crate::beam_fem::FemError;

/// Default drilling penalty factor `α` (`γ = α·G`), as recommended by
/// Hughes & Brezzi (1989) and Ibrahimbegović et al. (1990).
pub const DEFAULT_DRILLING_FACTOR: f64 = 1.0;

/// Transverse-shear correction factor of the Mindlin formulation.
pub const SHEAR_CORRECTION: f64 = 5.0 / 6.0;

/// Plate-bending formulation of a shell element.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ShellFormulation {
    /// Reissner–Mindlin (transverse shear deformable): MITC4 / MITC3.
    Thick,
    /// Kirchhoff (no shear deformation): DKQ / DKT.
    #[default]
    Thin,
}

/// Direction of a uniform shell surface load.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShellLoadDir {
    /// Normal pressure along the element local `+z` (per true area).
    LocalZ,
    /// Global `X` traction per true area.
    GlobalX,
    /// Global `Y` traction per true area.
    GlobalY,
    /// Global `Z` traction per true area.
    GlobalZ,
    /// Global `Z` traction per **projected** (horizontal, XY-plane) area —
    /// e.g. snow: the value is multiplied by `|n_z|`.
    ProjectedGlobalZ,
}

/// A shell load stored in the model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ShellLoad {
    /// Uniform surface load `p` (force / area) on one shell.
    Pressure {
        /// Shell index.
        shell: usize,
        /// Intensity (force / area).
        p: f64,
        /// Direction.
        dir: ShellLoadDir,
    },
    /// Self-weight of every shell: `ρ·t·g` per area, `g` the acceleration
    /// vector in global axes (e.g. `[0, 0, -9.80665]`).
    SelfWeight {
        /// Gravity acceleration vector (global).
        gravity: [f64; 3],
    },
}

/// A 3- or 4-node flat shell element (see the [module docs](self)).
#[derive(Debug, Clone, PartialEq)]
pub struct ShellElement3D {
    nodes: [usize; 4],
    n: usize,
    thickness: f64,
    e: f64,
    nu: f64,
    density: f64,
    formulation: ShellFormulation,
    drilling_factor: f64,
    local_x_ref: Option<[f64; 3]>,
}

/// Geometry of a flat shell facet in its local frame.
#[derive(Debug, Clone, PartialEq)]
pub struct ShellGeometry {
    /// Rows: local `x`, `y`, `z` axes in global coordinates.
    pub axes: [[f64; 3]; 3],
    /// Local origin (node centroid), global coordinates.
    pub origin: [f64; 3],
    /// Projected local `(x, y)` coordinates of the nodes.
    pub local_xy: Vec<[f64; 2]>,
    /// Projected area.
    pub area: f64,
    /// Warping metric `max|h_i| / √A` (0 for flat facets / triangles).
    pub warpage: f64,
}

/// Stress resultants per unit length at a point (element local axes).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ShellStressResultants {
    /// Membrane force `Nx`.
    pub nx: f64,
    /// Membrane force `Ny`.
    pub ny: f64,
    /// Membrane shear `Nxy`.
    pub nxy: f64,
    /// Bending moment `Mx` (top face in tension when positive).
    pub mx: f64,
    /// Bending moment `My`.
    pub my: f64,
    /// Twisting moment `Mxy`.
    pub mxy: f64,
    /// Transverse shear `Qx`.
    pub qx: f64,
    /// Transverse shear `Qy`.
    pub qy: f64,
}

/// In-plane fibre stresses at a face.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ShellFibreStress {
    /// `σx`.
    pub sx: f64,
    /// `σy`.
    pub sy: f64,
    /// `τxy`.
    pub txy: f64,
    /// von Mises equivalent stress (plane stress).
    pub von_mises: f64,
}

/// Results at one point (centroid or node) of a shell.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ShellPointResult {
    /// Stress resultants.
    pub resultants: ShellStressResultants,
    /// Top face (`z = +t/2`) stresses.
    pub top: ShellFibreStress,
    /// Bottom face (`z = −t/2`) stresses.
    pub bottom: ShellFibreStress,
}

/// A scalar shell result component (for contours / nodal averaging).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ShellComponent {
    /// `Nx`.
    Nx,
    /// `Ny`.
    Ny,
    /// `Nxy`.
    Nxy,
    /// `Mx`.
    Mx,
    /// `My`.
    My,
    /// `Mxy`.
    Mxy,
    /// `Qx`.
    Qx,
    /// `Qy`.
    Qy,
    /// Top `σx`.
    SxTop,
    /// Top `σy`.
    SyTop,
    /// Top `τxy`.
    TxyTop,
    /// Top von Mises.
    VonMisesTop,
    /// Bottom `σx`.
    SxBottom,
    /// Bottom `σy`.
    SyBottom,
    /// Bottom `τxy`.
    TxyBottom,
    /// Bottom von Mises.
    VonMisesBottom,
    /// `max(top, bottom)` von Mises.
    VonMisesMax,
}

impl ShellComponent {
    /// All components, in declaration order.
    pub const ALL: [ShellComponent; 17] = [
        Self::Nx,
        Self::Ny,
        Self::Nxy,
        Self::Mx,
        Self::My,
        Self::Mxy,
        Self::Qx,
        Self::Qy,
        Self::SxTop,
        Self::SyTop,
        Self::TxyTop,
        Self::VonMisesTop,
        Self::SxBottom,
        Self::SyBottom,
        Self::TxyBottom,
        Self::VonMisesBottom,
        Self::VonMisesMax,
    ];
}

impl ShellStressResultants {
    /// Fibre stresses at the top (`top = true`) or bottom face.
    pub fn fibre_stress(&self, thickness: f64, top: bool) -> ShellFibreStress {
        let s = if top { 1.0 } else { -1.0 };
        let t2 = thickness * thickness;
        let sx = self.nx / thickness + s * 6.0 * self.mx / t2;
        let sy = self.ny / thickness + s * 6.0 * self.my / t2;
        let txy = self.nxy / thickness + s * 6.0 * self.mxy / t2;
        let von_mises = (sx * sx - sx * sy + sy * sy + 3.0 * txy * txy)
            .max(0.0)
            .sqrt();
        ShellFibreStress {
            sx,
            sy,
            txy,
            von_mises,
        }
    }
}

impl ShellPointResult {
    /// Build from resultants (computes the face stresses).
    pub fn from_resultants(r: ShellStressResultants, thickness: f64) -> Self {
        Self {
            resultants: r,
            top: r.fibre_stress(thickness, true),
            bottom: r.fibre_stress(thickness, false),
        }
    }

    /// Value of one component.
    pub fn value(&self, c: ShellComponent) -> f64 {
        let r = &self.resultants;
        match c {
            ShellComponent::Nx => r.nx,
            ShellComponent::Ny => r.ny,
            ShellComponent::Nxy => r.nxy,
            ShellComponent::Mx => r.mx,
            ShellComponent::My => r.my,
            ShellComponent::Mxy => r.mxy,
            ShellComponent::Qx => r.qx,
            ShellComponent::Qy => r.qy,
            ShellComponent::SxTop => self.top.sx,
            ShellComponent::SyTop => self.top.sy,
            ShellComponent::TxyTop => self.top.txy,
            ShellComponent::VonMisesTop => self.top.von_mises,
            ShellComponent::SxBottom => self.bottom.sx,
            ShellComponent::SyBottom => self.bottom.sy,
            ShellComponent::TxyBottom => self.bottom.txy,
            ShellComponent::VonMisesBottom => self.bottom.von_mises,
            ShellComponent::VonMisesMax => self.top.von_mises.max(self.bottom.von_mises),
        }
    }
}

/// Linear combination `Σ fᵢ·rᵢ` of shell results of the same model
/// (load-case superposition).  Resultants are combined linearly; the face
/// stresses (including von Mises, which is not linear) are recomputed from
/// the combined resultants.  Returns an empty vector when the inputs do not
/// describe the same elements.
pub fn combine_shell_results(items: &[(&[ShellResult], f64)]) -> Vec<ShellResult> {
    let Some((first, _)) = items.first() else {
        return Vec::new();
    };
    if items.iter().any(|(r, _)| r.len() != first.len()) {
        return Vec::new();
    }
    let add = |a: &mut ShellStressResultants, b: &ShellStressResultants, f: f64| {
        a.nx += f * b.nx;
        a.ny += f * b.ny;
        a.nxy += f * b.nxy;
        a.mx += f * b.mx;
        a.my += f * b.my;
        a.mxy += f * b.mxy;
        a.qx += f * b.qx;
        a.qy += f * b.qy;
    };
    let mut out: Vec<ShellResult> = first.to_vec();
    for (e, o) in out.iter_mut().enumerate() {
        let mut c = ShellStressResultants::default();
        let mut nodal = vec![ShellStressResultants::default(); o.at_nodes.len()];
        for (r, f) in items {
            let src = &r[e];
            if src.nodes != o.nodes || src.at_nodes.len() != nodal.len() {
                return Vec::new();
            }
            add(&mut c, &src.at_centroid.resultants, *f);
            for (n, p) in nodal.iter_mut().zip(&src.at_nodes) {
                add(n, &p.resultants, *f);
            }
        }
        o.at_centroid = ShellPointResult::from_resultants(c, o.thickness);
        for (p, n) in o.at_nodes.iter_mut().zip(nodal) {
            *p = ShellPointResult::from_resultants(n, o.thickness);
        }
    }
    out
}

/// Results of one shell element.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ShellResult {
    /// Element node indices (3 or 4).
    pub nodes: Vec<usize>,
    /// Rows: local `x`, `y`, `z` axes (global coordinates) — the axes of
    /// every value below.
    pub local_axes: [[f64; 3]; 3],
    /// Node centroid (global).
    pub centroid: [f64; 3],
    /// Thickness.
    pub thickness: f64,
    /// Warping metric of the facet (see [`ShellGeometry::warpage`]).
    pub warpage: f64,
    /// Values at the element centre.
    pub at_centroid: ShellPointResult,
    /// Values at the nodes (same order as `nodes`), extrapolated from the
    /// Gauss points.
    pub at_nodes: Vec<ShellPointResult>,
}

// ---------------------------------------------------------------------------
// Small vector helpers
// ---------------------------------------------------------------------------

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
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}
fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

// ---------------------------------------------------------------------------
// Shape functions and quadrature
// ---------------------------------------------------------------------------

/// Evaluated shape functions at one natural point.
struct ShapeEval {
    /// Bi-/linear corner functions and their Cartesian derivatives.
    nl: Vec<f64>,
    nlx: Vec<f64>,
    nly: Vec<f64>,
    /// Cartesian derivatives of the serendipity / quadratic functions
    /// (corners then mid-sides).
    nhx: Vec<f64>,
    nhy: Vec<f64>,
    /// Jacobian `J = [[x,ξ, y,ξ], [x,η, y,η]]`, its inverse and determinant.
    j: [[f64; 2]; 2],
    jinv: [[f64; 2]; 2],
    det: f64,
}

const QUAD_XI: [f64; 4] = [-1.0, 1.0, 1.0, -1.0];
const QUAD_ETA: [f64; 4] = [-1.0, -1.0, 1.0, 1.0];

fn edges(n: usize) -> &'static [(usize, usize)] {
    if n == 4 {
        &[(0, 1), (1, 2), (2, 3), (3, 0)]
    } else {
        &[(0, 1), (1, 2), (2, 0)]
    }
}

/// Linear (natural) derivatives of the corner functions.
fn lin_shape(n: usize, xi: f64, eta: f64) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    if n == 4 {
        let mut nl = vec![0.0; 4];
        let mut dx = vec![0.0; 4];
        let mut de = vec![0.0; 4];
        for i in 0..4 {
            let (a, b) = (QUAD_XI[i], QUAD_ETA[i]);
            nl[i] = 0.25 * (1.0 + a * xi) * (1.0 + b * eta);
            dx[i] = 0.25 * a * (1.0 + b * eta);
            de[i] = 0.25 * b * (1.0 + a * xi);
        }
        (nl, dx, de)
    } else {
        (
            vec![1.0 - xi - eta, xi, eta],
            vec![-1.0, 1.0, 0.0],
            vec![-1.0, 0.0, 1.0],
        )
    }
}

/// Quadratic (natural) shape functions: serendipity Q8 / T6.
fn high_shape(n: usize, xi: f64, eta: f64) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    if n == 4 {
        let mut nh = vec![0.0; 8];
        let mut dx = vec![0.0; 8];
        let mut de = vec![0.0; 8];
        for i in 0..4 {
            let (a, b) = (QUAD_XI[i], QUAD_ETA[i]);
            nh[i] = 0.25 * (1.0 + a * xi) * (1.0 + b * eta) * (a * xi + b * eta - 1.0);
            dx[i] = 0.25 * a * (1.0 + b * eta) * (2.0 * a * xi + b * eta);
            de[i] = 0.25 * b * (1.0 + a * xi) * (a * xi + 2.0 * b * eta);
        }
        // mid-sides 4 (0,-1), 5 (1,0), 6 (0,1), 7 (-1,0)
        nh[4] = 0.5 * (1.0 - xi * xi) * (1.0 - eta);
        dx[4] = -xi * (1.0 - eta);
        de[4] = -0.5 * (1.0 - xi * xi);
        nh[5] = 0.5 * (1.0 + xi) * (1.0 - eta * eta);
        dx[5] = 0.5 * (1.0 - eta * eta);
        de[5] = -eta * (1.0 + xi);
        nh[6] = 0.5 * (1.0 - xi * xi) * (1.0 + eta);
        dx[6] = -xi * (1.0 + eta);
        de[6] = 0.5 * (1.0 - xi * xi);
        nh[7] = 0.5 * (1.0 - xi) * (1.0 - eta * eta);
        dx[7] = -0.5 * (1.0 - eta * eta);
        de[7] = -eta * (1.0 - xi);
        (nh, dx, de)
    } else {
        let l = [1.0 - xi - eta, xi, eta];
        let dl = [[-1.0, -1.0], [1.0, 0.0], [0.0, 1.0]];
        let mut nh = vec![0.0; 6];
        let mut dx = vec![0.0; 6];
        let mut de = vec![0.0; 6];
        for i in 0..3 {
            nh[i] = l[i] * (2.0 * l[i] - 1.0);
            dx[i] = (4.0 * l[i] - 1.0) * dl[i][0];
            de[i] = (4.0 * l[i] - 1.0) * dl[i][1];
        }
        for (k, &(i, j)) in edges(3).iter().enumerate() {
            nh[3 + k] = 4.0 * l[i] * l[j];
            dx[3 + k] = 4.0 * (l[j] * dl[i][0] + l[i] * dl[j][0]);
            de[3 + k] = 4.0 * (l[j] * dl[i][1] + l[i] * dl[j][1]);
        }
        (nh, dx, de)
    }
}

fn eval_shape(xy: &[[f64; 2]], xi: f64, eta: f64) -> Result<ShapeEval, FemError> {
    let n = xy.len();
    let (nl, lx, le) = lin_shape(n, xi, eta);
    let mut j = [[0.0; 2]; 2];
    for i in 0..n {
        j[0][0] += lx[i] * xy[i][0];
        j[0][1] += lx[i] * xy[i][1];
        j[1][0] += le[i] * xy[i][0];
        j[1][1] += le[i] * xy[i][1];
    }
    let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
    if !(det > 0.0 && det.is_finite()) {
        return Err(FemError::InvalidModel(format!(
            "shell element has a non-positive Jacobian ({det:e}): distorted, \
             non-convex or clockwise facet"
        )));
    }
    let jinv = [
        [j[1][1] / det, -j[0][1] / det],
        [-j[1][0] / det, j[0][0] / det],
    ];
    let cart = |dx: &[f64], de: &[f64]| -> (Vec<f64>, Vec<f64>) {
        let gx = dx
            .iter()
            .zip(de)
            .map(|(a, b)| jinv[0][0] * a + jinv[0][1] * b)
            .collect();
        let gy = dx
            .iter()
            .zip(de)
            .map(|(a, b)| jinv[1][0] * a + jinv[1][1] * b)
            .collect();
        (gx, gy)
    };
    let (nlx, nly) = cart(&lx, &le);
    let (_, hx, he) = high_shape(n, xi, eta);
    let (nhx, nhy) = cart(&hx, &he);
    Ok(ShapeEval {
        nl,
        nlx,
        nly,
        nhx,
        nhy,
        j,
        jinv,
        det,
    })
}

/// Gauss points `(ξ, η, w)`: 2×2 for quads, 3-point (interior) for
/// triangles; ordered so that point `g` is nearest corner `g`.
fn gauss(n: usize) -> Vec<(f64, f64, f64)> {
    if n == 4 {
        let a = 1.0 / 3f64.sqrt();
        (0..4)
            .map(|i| (QUAD_XI[i] * a, QUAD_ETA[i] * a, 1.0))
            .collect()
    } else {
        vec![
            (1.0 / 6.0, 1.0 / 6.0, 1.0 / 6.0),
            (2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0),
            (1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0),
        ]
    }
}

fn centre(n: usize) -> (f64, f64) {
    if n == 4 {
        (0.0, 0.0)
    } else {
        (1.0 / 3.0, 1.0 / 3.0)
    }
}

/// Extrapolation weights `w[corner][gp]` from the Gauss points to corners.
fn extrapolation(n: usize) -> Vec<Vec<f64>> {
    if n == 4 {
        let s = 3f64.sqrt();
        (0..4)
            .map(|i| {
                let (a, b) = (QUAD_XI[i] * s, QUAD_ETA[i] * s);
                (0..4)
                    .map(|g| 0.25 * (1.0 + a * QUAD_XI[g]) * (1.0 + b * QUAD_ETA[g]))
                    .collect()
            })
            .collect()
    } else {
        let (p, m) = (5.0 / 3.0, -1.0 / 3.0);
        vec![vec![p, m, m], vec![m, p, m], vec![m, m, p]]
    }
}

// ---------------------------------------------------------------------------
// Strain-displacement rows (local DOF order 6·i + [u, v, w, θx, θy, θz])
// ---------------------------------------------------------------------------

/// Field coefficients: `field = Σ_dof d · Σ_f c[dof][f] N_f` (high order).
struct FieldCoeffs {
    a: Vec<Vec<f64>>,
    b: Vec<Vec<f64>>,
}

/// Allman-type membrane field `u` (`a`) and `v` (`b`).
fn allman_coeffs(xy: &[[f64; 2]]) -> FieldCoeffs {
    let n = xy.len();
    let nf = 2 * n;
    let mut cu = vec![vec![0.0; nf]; 6 * n];
    let mut cv = vec![vec![0.0; nf]; 6 * n];
    for i in 0..n {
        cu[6 * i][i] = 1.0;
        cv[6 * i + 1][i] = 1.0;
    }
    for (k, &(i, j)) in edges(n).iter().enumerate() {
        let m = n + k;
        let dx = xy[j][0] - xy[i][0];
        let dy = xy[j][1] - xy[i][1];
        for a in [i, j] {
            cu[6 * a][m] += 0.5;
            cv[6 * a + 1][m] += 0.5;
        }
        // (θi − θj)/8 · (−dy, dx)
        cu[6 * i + 5][m] -= dy / 8.0;
        cu[6 * j + 5][m] += dy / 8.0;
        cv[6 * i + 5][m] += dx / 8.0;
        cv[6 * j + 5][m] -= dx / 8.0;
    }
    FieldCoeffs { a: cu, b: cv }
}

/// Discrete-Kirchhoff rotation field `βx` (`a`) and `βy` (`b`)
/// (`βx = θy`, `βy = −θx` at the corners).
fn dk_coeffs(xy: &[[f64; 2]]) -> FieldCoeffs {
    let n = xy.len();
    let nf = 2 * n;
    let mut bx = vec![vec![0.0; nf]; 6 * n];
    let mut by = vec![vec![0.0; nf]; 6 * n];
    for i in 0..n {
        bx[6 * i + 4][i] = 1.0;
        by[6 * i + 3][i] = -1.0;
    }
    for (k, &(i, j)) in edges(n).iter().enumerate() {
        let m = n + k;
        let dx = xy[j][0] - xy[i][0];
        let dy = xy[j][1] - xy[i][1];
        let l = dx.hypot(dy);
        let (sx, sy) = (dx / l, dy / l);
        // βs_k = −3/(2l)(w_j − w_i) − ¼(βs_i + βs_j); βn_k = ½(βn_i + βn_j)
        // βs = θy·sx − θx·sy ; βn (n = (−sy, sx)) = −θy·sy − θx·sx.
        let mut cs = vec![0.0; 6 * n];
        let mut cn = vec![0.0; 6 * n];
        cs[6 * i + 2] += 1.5 / l;
        cs[6 * j + 2] -= 1.5 / l;
        for a in [i, j] {
            cs[6 * a + 4] -= 0.25 * sx;
            cs[6 * a + 3] += 0.25 * sy;
            cn[6 * a + 4] -= 0.5 * sy;
            cn[6 * a + 3] -= 0.5 * sx;
        }
        for d in 0..6 * n {
            bx[d][m] = cs[d] * sx - cn[d] * sy;
            by[d][m] = cs[d] * sy + cn[d] * sx;
        }
    }
    FieldCoeffs { a: bx, b: by }
}

fn comb(c: &[Vec<f64>], f: &[f64]) -> Vec<f64> {
    c.iter()
        .map(|row| row.iter().zip(f).map(|(a, b)| a * b).sum())
        .collect()
}

/// Membrane strain rows `[εx, εy, γxy]` and the drilling penalty row
/// `ω − θ` at a point.
fn membrane_rows(c: &FieldCoeffs, s: &ShapeEval, n: usize) -> ([Vec<f64>; 3], Vec<f64>) {
    let ux = comb(&c.a, &s.nhx);
    let uy = comb(&c.a, &s.nhy);
    let vx = comb(&c.b, &s.nhx);
    let vy = comb(&c.b, &s.nhy);
    let gxy: Vec<f64> = uy.iter().zip(&vx).map(|(a, b)| a + b).collect();
    let mut pen: Vec<f64> = vx.iter().zip(&uy).map(|(a, b)| 0.5 * (a - b)).collect();
    for i in 0..n {
        pen[6 * i + 5] -= s.nl[i];
    }
    ([ux, vy, gxy], pen)
}

/// Curvature rows `[κx, κy, κxy]` (`κ = [βx,x, βy,y, βx,y + βy,x]`).
fn curvature_rows(
    form: ShellFormulation,
    dk: &FieldCoeffs,
    s: &ShapeEval,
    n: usize,
) -> [Vec<f64>; 3] {
    match form {
        ShellFormulation::Thin => {
            let bxx = comb(&dk.a, &s.nhx);
            let bxy = comb(&dk.a, &s.nhy);
            let byx = comb(&dk.b, &s.nhx);
            let byy = comb(&dk.b, &s.nhy);
            let kxy = bxy.iter().zip(&byx).map(|(a, b)| a + b).collect();
            [bxx, byy, kxy]
        }
        ShellFormulation::Thick => {
            let mut kx = vec![0.0; 6 * n];
            let mut ky = vec![0.0; 6 * n];
            let mut kxy = vec![0.0; 6 * n];
            for i in 0..n {
                kx[6 * i + 4] += s.nlx[i];
                ky[6 * i + 3] -= s.nly[i];
                kxy[6 * i + 4] += s.nly[i];
                kxy[6 * i + 3] -= s.nlx[i];
            }
            [kx, ky, kxy]
        }
    }
}

/// Covariant transverse shear rows `[e_ξ, e_η]` of the displacement-based
/// bi-/linear field at a natural point.
fn covariant_shear(xy: &[[f64; 2]], xi: f64, eta: f64) -> Result<[Vec<f64>; 2], FemError> {
    let n = xy.len();
    let s = eval_shape(xy, xi, eta)?;
    let (_, dxi, deta) = lin_shape(n, xi, eta);
    let mut er = vec![0.0; 6 * n];
    let mut es = vec![0.0; 6 * n];
    for i in 0..n {
        er[6 * i + 2] += dxi[i];
        er[6 * i + 4] += s.j[0][0] * s.nl[i];
        er[6 * i + 3] -= s.j[0][1] * s.nl[i];
        es[6 * i + 2] += deta[i];
        es[6 * i + 4] += s.j[1][0] * s.nl[i];
        es[6 * i + 3] -= s.j[1][1] * s.nl[i];
    }
    Ok([er, es])
}

/// MITC tying data: covariant rows at the tying points.
struct Tying {
    rows: Vec<[Vec<f64>; 2]>,
}

fn tying(xy: &[[f64; 2]]) -> Result<Tying, FemError> {
    let pts: &[(f64, f64)] = if xy.len() == 4 {
        // A (0,1), C (0,−1), D (1,0), B (−1,0)
        &[(0.0, 1.0), (0.0, -1.0), (1.0, 0.0), (-1.0, 0.0)]
    } else {
        // (1) (½,0), (2) (0,½), (3) (½,½)
        &[(0.5, 0.0), (0.0, 0.5), (0.5, 0.5)]
    };
    let rows = pts
        .iter()
        .map(|&(a, b)| covariant_shear(xy, a, b))
        .collect::<Result<_, _>>()?;
    Ok(Tying { rows })
}

/// Assumed Cartesian shear rows `[γxz, γyz]` at a point.
fn assumed_shear(t: &Tying, s: &ShapeEval, xi: f64, eta: f64, n: usize) -> [Vec<f64>; 2] {
    let nd = 6 * n;
    let mut er = vec![0.0; nd];
    let mut es = vec![0.0; nd];
    if n == 4 {
        let (a, c, d, b) = (&t.rows[0], &t.rows[1], &t.rows[2], &t.rows[3]);
        for k in 0..nd {
            er[k] = 0.5 * (1.0 + eta) * a[0][k] + 0.5 * (1.0 - eta) * c[0][k];
            es[k] = 0.5 * (1.0 + xi) * d[1][k] + 0.5 * (1.0 - xi) * b[1][k];
        }
    } else {
        let (p1, p2, p3) = (&t.rows[0], &t.rows[1], &t.rows[2]);
        for k in 0..nd {
            // c = (e_s² − e_r¹) − (e_s³ − e_r³): constant tangential shear
            // along each edge (derived; see module docs).
            let c = (p2[1][k] - p1[0][k]) - (p3[1][k] - p3[0][k]);
            er[k] = p1[0][k] + c * eta;
            es[k] = p2[1][k] - c * xi;
        }
    }
    let gx = (0..nd)
        .map(|k| s.jinv[0][0] * er[k] + s.jinv[0][1] * es[k])
        .collect();
    let gy = (0..nd)
        .map(|k| s.jinv[1][0] * er[k] + s.jinv[1][1] * es[k])
        .collect();
    [gx, gy]
}

fn add_btdb(k: &mut [Vec<f64>], rows: &[&[f64]], d: &[[f64; 3]; 3], w: f64) {
    let m = rows.len();
    let nd = k.len();
    // db[r] = Σ_c d[r][c]·rows[c]
    let mut db = vec![vec![0.0; nd]; m];
    for r in 0..m {
        for c in 0..m {
            if d[r][c] != 0.0 {
                for (x, y) in db[r].iter_mut().zip(rows[c]) {
                    *x += d[r][c] * y;
                }
            }
        }
    }
    for r in 0..m {
        for a in 0..nd {
            let ba = rows[r][a];
            if ba == 0.0 {
                continue;
            }
            let wa = w * ba;
            for (kab, dbb) in k[a].iter_mut().zip(&db[r]) {
                *kab += wa * dbb;
            }
        }
    }
}

fn apply(rows: &[Vec<f64>], u: &[f64]) -> Vec<f64> {
    rows.iter()
        .map(|r| r.iter().zip(u).map(|(a, b)| a * b).sum())
        .collect()
}

// ---------------------------------------------------------------------------
// Element
// ---------------------------------------------------------------------------

impl ShellElement3D {
    fn build(
        nodes: &[usize],
        thickness: f64,
        e: f64,
        nu: f64,
        density: f64,
        formulation: ShellFormulation,
    ) -> Result<Self, FemError> {
        if !(thickness.is_finite() && thickness > 0.0) {
            return Err(FemError::InvalidInput(format!(
                "shell thickness must be finite and > 0, got {thickness}"
            )));
        }
        if !(e.is_finite() && e > 0.0) {
            return Err(FemError::InvalidInput(format!(
                "shell elastic modulus must be finite and > 0, got {e}"
            )));
        }
        if !(nu.is_finite() && (0.0..0.5).contains(&nu)) {
            return Err(FemError::InvalidInput(format!(
                "shell Poisson ratio must satisfy 0 ≤ ν < 0.5, got {nu}"
            )));
        }
        if !(density.is_finite() && density >= 0.0) {
            return Err(FemError::InvalidInput(format!(
                "shell density must be finite and ≥ 0, got {density}"
            )));
        }
        for a in 0..nodes.len() {
            for b in a + 1..nodes.len() {
                if nodes[a] == nodes[b] {
                    return Err(FemError::InvalidInput(format!(
                        "shell element repeats node {}",
                        nodes[a]
                    )));
                }
            }
        }
        let mut nn = [0usize; 4];
        nn[..nodes.len()].copy_from_slice(nodes);
        if nodes.len() == 3 {
            nn[3] = nn[2];
        }
        Ok(Self {
            nodes: nn,
            n: nodes.len(),
            thickness,
            e,
            nu,
            density,
            formulation,
            drilling_factor: DEFAULT_DRILLING_FACTOR,
            local_x_ref: None,
        })
    }

    /// 4-node quadrilateral (nodes counter-clockwise seen from the top face).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for `t ≤ 0`, `E ≤ 0`, `ν ∉ [0, 0.5)`,
    /// `ρ < 0`, non-finite values or repeated nodes.
    #[allow(non_snake_case)]
    pub fn quad(
        nodes: [usize; 4],
        thickness: f64,
        E: f64,
        nu: f64,
        density: f64,
        formulation: ShellFormulation,
    ) -> Result<Self, FemError> {
        Self::build(&nodes, thickness, E, nu, density, formulation)
    }

    /// 3-node triangle (nodes counter-clockwise seen from the top face).
    ///
    /// # Errors
    ///
    /// As [`quad`](Self::quad).
    #[allow(non_snake_case)]
    pub fn tri(
        nodes: [usize; 3],
        thickness: f64,
        E: f64,
        nu: f64,
        density: f64,
        formulation: ShellFormulation,
    ) -> Result<Self, FemError> {
        Self::build(&nodes, thickness, E, nu, density, formulation)
    }

    /// Set the drilling penalty factor `α` (`γ = α·G`, must be `> 0`).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for `α ≤ 0` or non-finite.
    pub fn with_drilling_factor(mut self, alpha: f64) -> Result<Self, FemError> {
        if !(alpha.is_finite() && alpha > 0.0) {
            return Err(FemError::InvalidInput(format!(
                "drilling factor must be finite and > 0, got {alpha}"
            )));
        }
        self.drilling_factor = alpha;
        Ok(self)
    }

    /// Set the reference direction of local `x` (projected onto the facet;
    /// falls back to edge `1→2` when (nearly) normal to it).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for a zero or non-finite vector.
    pub fn with_local_x(mut self, dir: [f64; 3]) -> Result<Self, FemError> {
        let l = norm(dir);
        if !(l.is_finite() && l > 0.0) {
            return Err(FemError::InvalidInput(
                "local x reference must be a nonzero vector".into(),
            ));
        }
        self.local_x_ref = Some(dir);
        Ok(self)
    }

    /// Node indices (3 or 4).
    pub fn nodes(&self) -> &[usize] {
        &self.nodes[..self.n]
    }
    /// `true` for a 3-node triangle.
    pub fn is_triangle(&self) -> bool {
        self.n == 3
    }
    /// Thickness.
    pub fn thickness(&self) -> f64 {
        self.thickness
    }
    /// Elastic modulus.
    #[allow(non_snake_case)]
    pub fn E(&self) -> f64 {
        self.e
    }
    /// Poisson ratio.
    pub fn nu(&self) -> f64 {
        self.nu
    }
    /// Shear modulus `E / (2(1+ν))`.
    #[allow(non_snake_case)]
    pub fn G(&self) -> f64 {
        self.e / (2.0 * (1.0 + self.nu))
    }
    /// Mass density (mass / volume).
    pub fn density(&self) -> f64 {
        self.density
    }
    /// Plate formulation.
    pub fn formulation(&self) -> ShellFormulation {
        self.formulation
    }
    /// Drilling penalty factor `α`.
    pub fn drilling_factor(&self) -> f64 {
        self.drilling_factor
    }
    /// Local `x` reference direction, if set.
    pub fn local_x_ref(&self) -> Option<[f64; 3]> {
        self.local_x_ref
    }

    fn check_coords(&self, coords: &[[f64; 3]]) -> Result<(), FemError> {
        if coords.len() != self.n {
            return Err(FemError::InvalidInput(format!(
                "shell element needs {} node coordinates, got {}",
                self.n,
                coords.len()
            )));
        }
        if coords.iter().flatten().any(|v| !v.is_finite()) {
            return Err(FemError::InvalidInput(
                "shell node coordinates must be finite".into(),
            ));
        }
        Ok(())
    }

    /// Local frame, projected coordinates, area and warpage.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for a degenerate (zero-area, collinear),
    /// non-convex or self-intersecting facet.
    pub fn geometry(&self, coords: &[[f64; 3]]) -> Result<ShellGeometry, FemError> {
        self.check_coords(coords)?;
        let n = self.n;
        let mut c = [0.0; 3];
        for p in coords {
            for k in 0..3 {
                c[k] += p[k] / n as f64;
            }
        }
        let size = (0..n)
            .map(|i| norm(sub(coords[(i + 1) % n], coords[i])))
            .fold(0.0, f64::max);
        if size == 0.0 {
            return Err(FemError::InvalidModel(
                "shell element has coincident nodes".into(),
            ));
        }
        let nrm = if n == 4 {
            cross(sub(coords[2], coords[0]), sub(coords[3], coords[1]))
        } else {
            cross(sub(coords[1], coords[0]), sub(coords[2], coords[0]))
        };
        let ln = norm(nrm);
        if ln.is_nan() || ln <= 1e-10 * size * size {
            return Err(FemError::InvalidModel(
                "shell element is degenerate (zero area / collinear nodes)".into(),
            ));
        }
        let ez = scale(nrm, 1.0 / ln);
        let edge = sub(coords[1], coords[0]);
        let project = |r: [f64; 3]| -> Option<[f64; 3]> {
            let p = sub(r, scale(ez, dot(r, ez)));
            let l = norm(p);
            (l > 1e-6 * norm(r)).then(|| scale(p, 1.0 / l))
        };
        let ex = self
            .local_x_ref
            .and_then(project)
            .or_else(|| project(edge))
            .ok_or_else(|| {
                FemError::InvalidModel("shell edge 1→2 is normal to the facet".into())
            })?;
        let ey = cross(ez, ex);
        let mut local_xy = Vec::with_capacity(n);
        let mut hmax = 0.0f64;
        for p in coords {
            let d = sub(*p, c);
            local_xy.push([dot(d, ex), dot(d, ey)]);
            hmax = hmax.max(dot(d, ez).abs());
        }
        let mut area = 0.0;
        for i in 0..n {
            let (a, b) = (local_xy[i], local_xy[(i + 1) % n]);
            area += 0.5 * (a[0] * b[1] - b[0] * a[1]);
        }
        if area.is_nan() || area <= 1e-10 * size * size {
            return Err(FemError::InvalidModel(
                "shell element has non-positive area".into(),
            ));
        }
        if n == 4 {
            for i in 0..4 {
                let a = local_xy[i];
                let b = local_xy[(i + 1) % 4];
                let d = local_xy[(i + 2) % 4];
                let cr = (b[0] - a[0]) * (d[1] - b[1]) - (b[1] - a[1]) * (d[0] - b[0]);
                if cr <= 1e-10 * size * size {
                    return Err(FemError::InvalidModel(format!(
                        "shell quadrilateral is non-convex or degenerate at node {}",
                        self.nodes[(i + 1) % 4]
                    )));
                }
            }
        }
        Ok(ShellGeometry {
            axes: [ex, ey, ez],
            origin: c,
            local_xy,
            area,
            warpage: hmax / area.sqrt(),
        })
    }

    fn d_membrane(&self) -> [[f64; 3]; 3] {
        let c = self.e * self.thickness / (1.0 - self.nu * self.nu);
        [
            [c, c * self.nu, 0.0],
            [c * self.nu, c, 0.0],
            [0.0, 0.0, c * (1.0 - self.nu) / 2.0],
        ]
    }
    fn d_bending(&self) -> [[f64; 3]; 3] {
        let c = self.e * self.thickness.powi(3) / (12.0 * (1.0 - self.nu * self.nu));
        [
            [c, c * self.nu, 0.0],
            [c * self.nu, c, 0.0],
            [0.0, 0.0, c * (1.0 - self.nu) / 2.0],
        ]
    }

    /// Element stiffness in the **local** frame (`6n × 6n`, DOF order
    /// `6·i + [u, v, w, θx, θy, θz]`).
    ///
    /// # Errors
    ///
    /// Invalid geometry (non-positive Jacobian).
    pub fn local_stiffness(&self, geom: &ShellGeometry) -> Result<Vec<Vec<f64>>, FemError> {
        let xy = &geom.local_xy;
        let n = self.n;
        let nd = 6 * n;
        let mut k = vec![vec![0.0; nd]; nd];
        let dm = self.d_membrane();
        let db = self.d_bending();
        let gamma = self.drilling_factor * self.G() * self.thickness;
        let ds = SHEAR_CORRECTION * self.G() * self.thickness;
        let al = allman_coeffs(xy);
        let dk = dk_coeffs(xy);
        let ty = if self.formulation == ShellFormulation::Thick {
            Some(tying(xy)?)
        } else {
            None
        };
        let pen_d = [[gamma, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]];
        let shear_d = [[ds, 0.0, 0.0], [0.0, ds, 0.0], [0.0, 0.0, 0.0]];
        for (xi, eta, w) in gauss(n) {
            let s = eval_shape(xy, xi, eta)?;
            let wt = w * s.det;
            let (m, pen) = membrane_rows(&al, &s, n);
            add_btdb(&mut k, &[&m[0], &m[1], &m[2]], &dm, wt);
            add_btdb(&mut k, &[&pen], &pen_d, wt);
            let kb = curvature_rows(self.formulation, &dk, &s, n);
            add_btdb(&mut k, &[&kb[0], &kb[1], &kb[2]], &db, wt);
            if let Some(t) = &ty {
                let g = assumed_shear(t, &s, xi, eta, n);
                add_btdb(&mut k, &[&g[0], &g[1]], &shear_d, wt);
            }
        }
        // Symmetrise round-off.
        for a in 0..nd {
            for b in a + 1..nd {
                let v = 0.5 * (k[a][b] + k[b][a]);
                k[a][b] = v;
                k[b][a] = v;
            }
        }
        Ok(k)
    }

    /// Element stiffness in **global** axes (`6n × 6n`, DOF order
    /// `6·i + [ux, uy, uz, rx, ry, rz]`), `Tᵀ K_local T`.
    ///
    /// # Errors
    ///
    /// Invalid geometry.
    pub fn global_stiffness(&self, coords: &[[f64; 3]]) -> Result<Vec<Vec<f64>>, FemError> {
        let g = self.geometry(coords)?;
        let kl = self.local_stiffness(&g)?;
        Ok(rotate_to_global(&kl, &g.axes))
    }

    /// Consistent equivalent nodal loads (global, `6n`) of a uniform
    /// surface load `p` in direction `dir`.
    ///
    /// # Errors
    ///
    /// Invalid geometry or non-finite `p`.
    pub fn pressure_loads(
        &self,
        coords: &[[f64; 3]],
        p: f64,
        dir: ShellLoadDir,
    ) -> Result<Vec<f64>, FemError> {
        if !p.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "shell pressure must be finite, got {p}"
            )));
        }
        let g = self.geometry(coords)?;
        let q = match dir {
            ShellLoadDir::LocalZ => scale(g.axes[2], p),
            ShellLoadDir::GlobalX => [p, 0.0, 0.0],
            ShellLoadDir::GlobalY => [0.0, p, 0.0],
            ShellLoadDir::GlobalZ => [0.0, 0.0, p],
            ShellLoadDir::ProjectedGlobalZ => [0.0, 0.0, p * g.axes[2][2].abs()],
        };
        self.traction_loads(&g, q)
    }

    /// Equivalent nodal loads (global, `6n`) of the self-weight `ρ·t·g`.
    ///
    /// # Errors
    ///
    /// Invalid geometry or non-finite gravity.
    pub fn self_weight_loads(
        &self,
        coords: &[[f64; 3]],
        gravity: [f64; 3],
    ) -> Result<Vec<f64>, FemError> {
        if gravity.iter().any(|v| !v.is_finite()) {
            return Err(FemError::InvalidInput(
                "gravity vector must be finite".into(),
            ));
        }
        let g = self.geometry(coords)?;
        self.traction_loads(&g, scale(gravity, self.density * self.thickness))
    }

    fn traction_loads(&self, g: &ShellGeometry, q: [f64; 3]) -> Result<Vec<f64>, FemError> {
        let n = self.n;
        let mut f = vec![0.0; 6 * n];
        for (xi, eta, w) in gauss(n) {
            let s = eval_shape(&g.local_xy, xi, eta)?;
            for i in 0..n {
                for k in 0..3 {
                    f[6 * i + k] += q[k] * s.nl[i] * w * s.det;
                }
            }
        }
        Ok(f)
    }

    /// Lumped nodal areas `A_i = ∫N_i dA` (B1a surface springs): the
    /// shape-function tributary area of every node, integrated with the
    /// same Gauss rule / projected geometry as [`Self::pressure_loads`]
    /// so a uniform pressure `p` gives nodal loads `p·A_i` and
    /// `ΣA_i` is the (projected) facet area.  A triangle gives `A/3`
    /// per node; a distorted quad gives unequal shares (not `A/4`).
    ///
    /// # Errors
    ///
    /// Invalid geometry (see [`Self::geometry`]).
    pub fn lumped_areas(&self, coords: &[[f64; 3]]) -> Result<Vec<f64>, FemError> {
        let g = self.geometry(coords)?;
        let mut a = vec![0.0; self.n];
        for (xi, eta, w) in gauss(self.n) {
            let s = eval_shape(&g.local_xy, xi, eta)?;
            for i in 0..self.n {
                a[i] += s.nl[i] * w * s.det;
            }
        }
        Ok(a)
    }

    /// Mass matrix (global axes, `6n × 6n`): translational `ρt`, rotary
    /// `ρt³/12` on all three rotations; lumped (equal shares) or consistent
    /// (bi-/linear `N_i N_j`).  Isotropic per node, hence frame invariant.
    ///
    /// # Errors
    ///
    /// Invalid geometry.
    pub fn mass_matrix(
        &self,
        coords: &[[f64; 3]],
        consistent: bool,
    ) -> Result<Vec<Vec<f64>>, FemError> {
        let g = self.geometry(coords)?;
        let n = self.n;
        let nd = 6 * n;
        let mt = self.density * self.thickness;
        let mr = self.density * self.thickness.powi(3) / 12.0;
        let mut m = vec![vec![0.0; nd]; nd];
        if consistent {
            for (xi, eta, w) in gauss(n) {
                let s = eval_shape(&g.local_xy, xi, eta)?;
                for i in 0..n {
                    for j in 0..n {
                        let v = s.nl[i] * s.nl[j] * w * s.det;
                        for k in 0..3 {
                            m[6 * i + k][6 * j + k] += mt * v;
                            m[6 * i + 3 + k][6 * j + 3 + k] += mr * v;
                        }
                    }
                }
            }
        } else {
            let share = g.area / n as f64;
            for i in 0..n {
                for k in 0..3 {
                    m[6 * i + k][6 * i + k] = mt * share;
                    m[6 * i + 3 + k][6 * i + 3 + k] = mr * share;
                }
            }
        }
        Ok(m)
    }

    /// Stress resultants and fibre stresses from the element's **global**
    /// nodal displacements `u` (`6n`, `[ux, uy, uz, rx, ry, rz]` per node).
    ///
    /// # Errors
    ///
    /// Invalid geometry or wrong `u` length.
    pub fn recover(&self, coords: &[[f64; 3]], u: &[f64]) -> Result<ShellResult, FemError> {
        let n = self.n;
        if u.len() != 6 * n {
            return Err(FemError::InvalidInput(format!(
                "shell recovery needs {} displacements, got {}",
                6 * n,
                u.len()
            )));
        }
        let g = self.geometry(coords)?;
        let r = &g.axes;
        let mut ul = vec![0.0; 6 * n];
        for b in 0..2 * n {
            for a in 0..3 {
                ul[3 * b + a] = (0..3).map(|c| r[a][c] * u[3 * b + c]).sum();
            }
        }
        let xy = &g.local_xy;
        let al = allman_coeffs(xy);
        let dk = dk_coeffs(xy);
        let ty = if self.formulation == ShellFormulation::Thick {
            Some(tying(xy)?)
        } else {
            None
        };
        let dm = self.d_membrane();
        let db = self.d_bending();
        let ds = SHEAR_CORRECTION * self.G() * self.thickness;
        let mv = |d: &[[f64; 3]; 3], e: &[f64]| -> [f64; 3] {
            let mut o = [0.0; 3];
            for (a, oa) in o.iter_mut().enumerate() {
                *oa = (0..3).map(|c| d[a][c] * e[c]).sum();
            }
            o
        };
        let at = |xi: f64, eta: f64| -> Result<(ShellStressResultants, [f64; 2]), FemError> {
            let s = eval_shape(xy, xi, eta)?;
            let (m, _) = membrane_rows(&al, &s, n);
            let nn = mv(&dm, &apply(&m, &ul));
            let kb = curvature_rows(self.formulation, &dk, &s, n);
            let mm = mv(&db, &apply(&kb, &ul));
            let q = match &ty {
                Some(t) => {
                    let gs = assumed_shear(t, &s, xi, eta, n);
                    let gv = apply(&gs, &ul);
                    [ds * gv[0], ds * gv[1]]
                }
                None => [0.0, 0.0],
            };
            let xg = (0..n).map(|i| s.nl[i] * xy[i][0]).sum::<f64>();
            let yg = (0..n).map(|i| s.nl[i] * xy[i][1]).sum::<f64>();
            Ok((
                ShellStressResultants {
                    nx: nn[0],
                    ny: nn[1],
                    nxy: nn[2],
                    mx: mm[0],
                    my: mm[1],
                    mxy: mm[2],
                    qx: q[0],
                    qy: q[1],
                },
                [xg, yg],
            ))
        };
        let gps = gauss(n);
        let mut at_gp = Vec::with_capacity(gps.len());
        let mut pos = Vec::with_capacity(gps.len());
        for &(xi, eta, _) in &gps {
            let (v, p) = at(xi, eta)?;
            at_gp.push(v);
            pos.push(p);
        }
        let (cx, ce) = centre(n);
        let (mut cen, _) = at(cx, ce)?;
        if self.formulation == ShellFormulation::Thin {
            // Q from the moment gradient (least-squares linear fit).
            let fit = |vals: &[f64]| -> [f64; 2] { linear_fit_gradient(&pos, vals) };
            let mx: Vec<f64> = at_gp.iter().map(|v| v.mx).collect();
            let my: Vec<f64> = at_gp.iter().map(|v| v.my).collect();
            let mxy: Vec<f64> = at_gp.iter().map(|v| v.mxy).collect();
            let (gmx, gmy, gmxy) = (fit(&mx), fit(&my), fit(&mxy));
            let qx = gmx[0] + gmxy[1];
            let qy = gmxy[0] + gmy[1];
            for v in at_gp.iter_mut().chain(std::iter::once(&mut cen)) {
                v.qx = qx;
                v.qy = qy;
            }
        }
        let ex = extrapolation(n);
        let at_nodes = ex
            .iter()
            .map(|w| {
                let mut r = ShellStressResultants::default();
                for (wg, v) in w.iter().zip(&at_gp) {
                    r.nx += wg * v.nx;
                    r.ny += wg * v.ny;
                    r.nxy += wg * v.nxy;
                    r.mx += wg * v.mx;
                    r.my += wg * v.my;
                    r.mxy += wg * v.mxy;
                    r.qx += wg * v.qx;
                    r.qy += wg * v.qy;
                }
                ShellPointResult::from_resultants(r, self.thickness)
            })
            .collect();
        Ok(ShellResult {
            nodes: self.nodes().to_vec(),
            local_axes: g.axes,
            centroid: g.origin,
            thickness: self.thickness,
            warpage: g.warpage,
            at_centroid: ShellPointResult::from_resultants(cen, self.thickness),
            at_nodes,
        })
    }
}

/// Gradient `[∂v/∂x, ∂v/∂y]` of the least-squares plane through
/// `(pos[i], vals[i])`.
fn linear_fit_gradient(pos: &[[f64; 2]], vals: &[f64]) -> [f64; 2] {
    let m = pos.len() as f64;
    let (mx, my, mv) = (
        pos.iter().map(|p| p[0]).sum::<f64>() / m,
        pos.iter().map(|p| p[1]).sum::<f64>() / m,
        vals.iter().sum::<f64>() / m,
    );
    let (mut sxx, mut sxy, mut syy, mut sxv, mut syv) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (p, v) in pos.iter().zip(vals) {
        let (dx, dy, dv) = (p[0] - mx, p[1] - my, v - mv);
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
        sxv += dx * dv;
        syv += dy * dv;
    }
    let det = sxx * syy - sxy * sxy;
    if det.abs() < 1e-300 {
        return [0.0, 0.0];
    }
    [(syy * sxv - sxy * syv) / det, (sxx * syv - sxy * sxv) / det]
}

/// `Tᵀ K T` with `T = diag(R, R, …)` (rows of `R` = local axes).
fn rotate_to_global(kl: &[Vec<f64>], r: &[[f64; 3]; 3]) -> Vec<Vec<f64>> {
    let nd = kl.len();
    let nb = nd / 3;
    // A = K T (block columns), then Tᵀ A.
    let mut a = vec![vec![0.0; nd]; nd];
    for row in 0..nd {
        for b in 0..nb {
            for c in 0..3 {
                a[row][3 * b + c] = (0..3).map(|k| kl[row][3 * b + k] * r[k][c]).sum();
            }
        }
    }
    let mut out = vec![vec![0.0; nd]; nd];
    for b in 0..nb {
        for c in 0..3 {
            for col in 0..nd {
                out[3 * b + c][col] = (0..3).map(|k| r[k][c] * a[3 * b + k][col]).sum();
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Post-processing helpers
// ---------------------------------------------------------------------------

/// Nodal average of a shell component over all shells meeting at each node
/// (`NaN` for nodes without shells).  Values are in each element's local
/// axes: average only meshes with consistently oriented local axes (use
/// [`ShellElement3D::with_local_x`]) or restrict to a coplanar group with
/// [`nodal_averaged_shell_results_in`].
pub fn nodal_averaged_shell_results(
    result: &crate::FrameAnalysisResult3D,
    component: ShellComponent,
) -> Vec<f64> {
    let all: Vec<usize> = (0..result.shell_results.len()).collect();
    nodal_averaged_shell_results_in(result, component, &all)
}

/// [`nodal_averaged_shell_results`] restricted to the shells in `shells`
/// (indices out of range are ignored).
pub fn nodal_averaged_shell_results_in(
    result: &crate::FrameAnalysisResult3D,
    component: ShellComponent,
    shells: &[usize],
) -> Vec<f64> {
    let mut sum = vec![0.0; result.n_nodes];
    let mut cnt = vec![0usize; result.n_nodes];
    for &s in shells {
        let Some(sr) = result.shell_results.get(s) else {
            continue;
        };
        for (node, pr) in sr.nodes.iter().zip(&sr.at_nodes) {
            if *node < sum.len() {
                sum[*node] += pr.value(component);
                cnt[*node] += 1;
            }
        }
    }
    sum.iter()
        .zip(&cnt)
        .map(|(s, &c)| if c > 0 { s / c as f64 } else { f64::NAN })
        .collect()
}

/// Groups of edge/node-connected shells whose normals lie within
/// `angle_tol_deg` of the group's first shell (orientation ignored).
pub fn coplanar_shell_groups(
    result: &crate::FrameAnalysisResult3D,
    angle_tol_deg: f64,
) -> Vec<Vec<usize>> {
    let ns = result.shell_results.len();
    let cos_tol = angle_tol_deg.to_radians().cos();
    let mut by_node: std::collections::HashMap<usize, Vec<usize>> =
        std::collections::HashMap::new();
    for (i, s) in result.shell_results.iter().enumerate() {
        for &n in &s.nodes {
            by_node.entry(n).or_default().push(i);
        }
    }
    let mut group = vec![usize::MAX; ns];
    let mut out = Vec::new();
    for seed in 0..ns {
        if group[seed] != usize::MAX {
            continue;
        }
        let gid = out.len();
        let nz = result.shell_results[seed].local_axes[2];
        let mut members = vec![seed];
        group[seed] = gid;
        let mut stack = vec![seed];
        while let Some(s) = stack.pop() {
            for n in &result.shell_results[s].nodes {
                for &o in by_node.get(n).into_iter().flatten() {
                    if group[o] == usize::MAX
                        && dot(nz, result.shell_results[o].local_axes[2]).abs() >= cos_tol
                    {
                        group[o] = gid;
                        members.push(o);
                        stack.push(o);
                    }
                }
            }
        }
        members.sort_unstable();
        out.push(members);
    }
    out
}
