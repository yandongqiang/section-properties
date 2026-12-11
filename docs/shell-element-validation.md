# Flat shell element — formulation and validation

Crate: `structural-analysis` · module `shell` (element) + `frame3d_shell.rs`
(integration into `FrameModel3D`) · tests `tests/shell_benchmarks.rs`.

All numbers below are copied from
`cargo test -p structural-analysis --release --test shell_benchmarks -- --nocapture --test-threads 1`
(Linux, 2026-12-11). References are literature values and have **not** been
tuned. "err %" = 100·(FE − ref)/ref.

## 1. Formulation

A `ShellElement3D` is a flat 3- or 4-node facet with the frame solver's six
DOFs per node `[ux, uy, uz, rx, ry, rz]`; shells and frame members share nodes.
Element stiffness = membrane + plate bending (uncoupled: flat, mid-surface
reference, homogeneous isotropic material), formed in the element local frame
and rotated with `Tᵀ K T`.

| part | quadrilateral | triangle |
|---|---|---|
| membrane + drilling | Allman-type field: 8-node serendipity displacement with mid-side values from the corner drilling rotations, `u_k = ½(u_i+u_j) + (l/8)(θ_i−θ_j)·n_ij`; Hughes–Brezzi penalty `½γt∫(ω(u)−θ)²dA`, `γ = α·G`, 2×2 Gauss (Ibrahimbegović, Taylor & Wilson 1990 type) | Allman (1984) 6-node field + the same penalty, 3-point rule |
| plate, `Thin` (Kirchhoff) | DKQ (Batoz & Ben Tahar 1982), 2×2 Gauss | DKT (Batoz, Bathe & Ho 1980), 3-point rule |
| plate, `Thick` (Mindlin) | MITC4 (Dvorkin & Bathe 1984; Bathe & Dvorkin 1985): bilinear `w`, `β`; covariant shear tied at edge mid-points A, B, C, D; 2×2 Gauss | MITC3 (Lee & Bathe 2004 *type*): linear `w`, `β`; assumed shear `e_r = e_r¹ + c·s`, `e_s = e_s² − c·r`, `c = (e_s² − e_r¹) − (e_s³ − e_r³)`, tying points (½,0), (0,½), (½,½) |

* Drilling factor `α` = `ShellElement3D::drilling_factor()`, default
  `DEFAULT_DRILLING_FACTOR = 1.0` (`γ = G`, the value recommended by Hughes &
  Brezzi and used by Ibrahimbegović et al.); configurable with
  `with_drilling_factor(α)`. The patch tests are exact for any `α`; the
  cantilever results change < 0.05 % between `α = 1` and `α = 0.01`.
* DK elements: mid-side rotations eliminated with the discrete Kirchhoff
  conditions (`βs_k = −3(w_j−w_i)/(2l) − (βs_i+βs_j)/4`, `βn_k = (βn_i+βn_j)/2`),
  derived here from the edge constraint `∫(w,s + βs) ds = 0`, not copied from
  the coefficient tables of the papers. `Qx, Qy` of thin elements come from the
  moment gradient (`Qx = Mx,x + Mxy,y`, `Qy = Mxy,x + My,y`) of a least-squares
  plane through the Gauss-point moments (element-constant).
* MITC3: the shear-tying coefficient `c` was **derived** here from the MITC3
  principle (constant tangential shear along each edge, equal to its mid-edge
  value) rather than checked against the original paper's expression; it
  passes the bending patch test and the rigid-body test (below) and does not
  shear-lock, but convergence is slow (as expected for a linear triangle).
* Shear correction factor 5/6.
* Local frame: `z` = facet normal (`(p3−p1)×(p4−p2)` for quads — the mean
  plane of a warped quad — or `(p2−p1)×(p3−p1)`); node order counter-clockwise
  seen from `+z` defines the top face. `x` = projection of `local_x_ref`
  (`with_local_x`) or of edge 1→2. Warped quads are projected onto the mean
  plane **without** a rigid-link warping correction;
  `ShellGeometry::warpage = max|h_i|/√A` is reported (also in `ShellResult`).
  Non-convex / degenerate facets are rejected.
* Loads: uniform pressure/traction (`LocalZ`, `GlobalX/Y/Z` per true area,
  `ProjectedGlobalZ` per horizontal projected area) and self-weight `ρ t g`
  are lumped with the bi-/linear translational functions `F_i = q∫N_i dA`
  (exact for MITC; common practice for DK, whose interior `w` is undefined).
* Mass: lumped (equal shares) or consistent (bi-/linear `N_iN_j`)
  translational `ρt`; rotary inertia `ρt³/12` on all three rotations
  (drilling included). Shell mass is **assembled automatically** into
  `FrameModel3D::mass_matrix` (hence `modal_analysis`, response spectrum,
  Sturm checks) from the shell density, honouring `MassInput::consistent` and
  `MassInput::directions`.
* Stress recovery: `Nx, Ny, Nxy, Mx, My, Mxy, Qx, Qy` per unit length in the
  element local axes at the centre and at the nodes (extrapolated from the
  Gauss points: bilinear for 2×2, linear for the 3-point rule). Fibre stresses
  `σ = N/t ± 6M/t²` (top `+`), `τxy`, plane-stress von Mises.
  `Mx = ∫σx z dz`: positive puts the top face in tension.

## 2. Validation

### Rigid-body modes (free element, distorted and tilted in 3-D)

| element | formulation | zero eigenvalues | 7th / max |
|---|---|---|---|
| quad t=0.01 | Thin | 6 | 1.210e-6 |
| quad t=0.2 | Thin | 6 | 4.842e-4 |
| quad t=0.01 | Thick | 6 | 1.370e-6 |
| quad t=0.2 | Thick | 6 | 5.473e-4 |
| tri t=0.01 | Thin | 6 | 2.529e-6 |
| tri t=0.2 | Thin | 6 | 1.011e-3 |
| tri t=0.01 | Thick | 6 | 3.287e-6 |
| tri t=0.2 | Thick | 6 | 1.314e-3 |

Exactly six zero eigenvalues (threshold 1e-10·λmax), no negative eigenvalues,
and the six exact rigid-body vectors satisfy `|K r| < 1e-9 λmax`. No spurious
zero-energy modes.

### (a) Patch tests — MacNeal & Harder 5-element patch (0.24 × 0.12), also split into 10 triangles

Membrane, `u = 1e-3(x + y/2)`, `v = 1e-3(y + x/2)` on the boundary:

| mesh | formulation | max interior disp error | max N error (rel) |
|---|---|---|---|
| 5 quad α=1 | Thin | 2.7e-14 | 2.1e-14 |
| 5 quad α=0.001 | Thin | 3.7e-14 | 2.5e-14 |
| 5 quad α=1 | Thick | 2.7e-14 | 2.1e-14 |
| 5 quad α=0.001 | Thick | 3.7e-14 | 2.5e-14 |
| 10 tri α=1 | Thin | 1.7e-14 | 3.4e-14 |
| 10 tri α=0.001 | Thin | 1.8e-14 | 3.4e-14 |
| 10 tri α=1 | Thick | 1.7e-14 | 3.4e-14 |
| 10 tri α=0.001 | Thick | 1.8e-14 | 3.4e-14 |

Plate, `w = 1e-3(x² + xy + y²)/2` (t = 0.001):

| mesh | formulation | max interior w/θ error (rel) | max M error (rel) | max \|Q\| / (D·1e-3) |
|---|---|---|---|---|
| 5 quad | Thin (DKQ) | 5.2e-14 | 3.1e-13 | 1.7e-12 |
| 5 quad | Thick (MITC4) | 1.3e-11 | 3.0e-11 | 1.6e-9 |
| 10 tri | Thin (DKT) | 5.1e-14 | 2.4e-13 | 2.3e-11 |
| 10 tri | Thick (MITC3) | 3.1e-14 | 1.4e-13 | 4.7e-8 |

**All patch tests pass to round-off** (asserted < 1e-8).

### (b) Simply supported square plate, uniform q, L/t = 100, ν = 0.3

Reference (Timoshenko & Woinowsky-Krieger, Table 8): `w = 0.00406 qa⁴/D`,
`Mx = 0.0479 qa²` at the centre. Full plate, nodal-averaged centre moment.
Triangle meshes use alternating diagonals.

| mesh | element | w coef | err % | Mx coef | err % |
|---|---|---|---|---|---|
| 4×4 | DKQ | 0.004046 | -0.35 | 0.05006 | +4.50 |
| 8×8 | DKQ | 0.004060 | +0.00 | 0.04839 | +1.01 |
| 16×16 | DKQ | 0.004062 | +0.05 | 0.04801 | +0.23 |
| 4×4 | MITC4 | 0.003973 | -2.15 | 0.04773 | -0.35 |
| 8×8 | MITC4 | 0.004047 | -0.33 | 0.04793 | +0.07 |
| 16×16 | MITC4 | 0.004065 | +0.13 | 0.04794 | +0.09 |
| 4×4 | DKT | 0.003891 | -4.16 | 0.05158 | +7.69 |
| 8×8 | DKT | 0.004009 | -1.25 | 0.04890 | +2.09 |
| 16×16 | DKT | 0.004048 | -0.29 | 0.04814 | +0.50 |
| 4×4 | MITC3 | 0.002937 | -27.66 | 0.03032 | -36.70 |
| 8×8 | MITC3 | 0.003780 | -6.89 | 0.04315 | -9.91 |
| 16×16 | MITC3 | 0.004000 | -1.48 | 0.04678 | -2.34 |

(MITC4 at L/t = 100 includes the small Mindlin shear deflection.)

### (c) Clamped square plate, L/t = 100

Reference: `w = 0.00126 qa⁴/D`, `M_centre = 0.0231 qa²`, edge mid-point
`M = −0.0513 qa²`.

| mesh | element | w coef | err % | M centre | err % | M edge | err % |
|---|---|---|---|---|---|---|---|
| 4×4 | DKQ | 0.001461 | +15.92 | 0.02873 | +24.39 | -0.04862 | -5.23 |
| 8×8 | DKQ | 0.001319 | +4.72 | 0.02433 | +5.33 | -0.05069 | -1.19 |
| 16×16 | DKQ | 0.001279 | +1.52 | 0.02326 | +0.69 | -0.05117 | -0.26 |
| 4×4 | MITC4 | 0.001213 | -3.70 | 0.02517 | +8.97 | -0.01936 | -62.26 |
| 8×8 | MITC4 | 0.001253 | -0.54 | 0.02331 | +0.91 | -0.03093 | -39.72 |
| 16×16 | MITC4 | 0.001264 | +0.33 | 0.02301 | -0.40 | -0.03957 | -22.87 |
| 4×4 | DKT | 0.001388 | +10.20 | 0.02835 | +22.74 | -0.04460 | -13.07 |
| 8×8 | DKT | 0.001298 | +2.98 | 0.02464 | +6.66 | -0.04977 | -2.98 |
| 16×16 | DKT | 0.001274 | +1.10 | 0.02334 | +1.06 | -0.05100 | -0.59 |
| 4×4 | MITC3 | 0.000021 | -98.33 | 0.00034 | -98.55 | -0.00023 | -99.55 |
| 8×8 | MITC3 | 0.000982 | -22.10 | 0.01693 | -26.71 | -0.01982 | -61.36 |
| 16×16 | MITC3 | 0.001218 | -3.34 | 0.02191 | -5.17 | -0.03691 | -28.05 |

DKQ is flexible (converges from above), as is known for this element.
**MITC edge moments are poor**: the MITC curvature is constant across the
element in the direction normal to the edge, so the extrapolated "edge" value
is the moment ~h/2 inside the clamped edge (O(h) convergence). Use DK
elements, finer meshes or a smoothed recovery when clamped-edge moments
matter. MITC3 on the coarse 4×4 clamped mesh is essentially rigid (very few
free DOFs with linear rotations).

### (d) Shear locking — SS plate, L/t = 1000

| mesh | element | w coef | vs Kirchhoff % | vs DK same mesh % |
|---|---|---|---|---|
| 4×4 | MITC4 | 0.003969 | -2.24 | -1.90 |
| 8×8 | MITC4 | 0.004041 | -0.46 | -0.46 |
| 16×16 | MITC4 | 0.004057 | -0.07 | -0.11 |
| 4×4 | MITC3 | 0.002930 | -27.84 | -24.71 |
| 8×8 | MITC3 | 0.003771 | -7.11 | -5.94 |
| 16×16 | MITC3 | 0.003989 | -1.75 | -1.47 |

Errors are the same as at L/t = 100 (table b): **no shear locking**. MITC3 is
slow-converging but its error does not grow with L/t.

### (e) In-plane bending (drilling membrane)

Slender cantilever L = 10, h = 1, E = 1e7, ν = 0.25, tip shear (consistent
edge distribution), end fully fixed. Reference: Timoshenko beam
`δ = PL³/3EI + PL/(κGA)`, κ = 5/6 (an engineering reference; the 2-D
elasticity solution with a clamped end differs slightly).

| mesh | drilling α | tip δ | err % |
|---|---|---|---|
| 10×1 | 1 | 3.765445e-3 | -6.56 |
| 20×2 | 1 | 3.949957e-3 | -1.99 |
| 40×4 | 1 | 4.003632e-3 | -0.65 |
| 10×1 | 0.01 | 3.765607e-3 | -6.56 |
| 20×2 | 0.01 | 3.951232e-3 | -1.95 |
| 40×4 | 0.01 | 4.004675e-3 | -0.63 |

Cook's membrane (E = 1, ν = 1/3, t = 1, F = 1), vertical displacement at
C = (48, 52) (mid-point of the loaded edge). Reference 23.96 (literature
fine-mesh value; published band 23.90–23.96; not re-derived).

| mesh | v_C | err % |
|---|---|---|
| 2×2 | 20.8364 | -13.04 |
| 4×4 | 22.7619 | -5.00 |
| 8×8 | 23.5230 | -1.82 |
| 16×16 | 23.8075 | -0.64 |
| 32×32 | 23.9066 | -0.22 |

Monotone convergence from below.

### (f) Scordelis–Lo roof

R = 25, L = 50, 40°, t = 0.25, E = 4.32e8, ν = 0, gravity 90 per area;
quarter model N×N; diaphragms `u_y = u_z = 0`. Reference (MacNeal & Harder
1985) vertical mid-side free-edge displacement 0.3024.

| mesh | element | u_z | err % |
|---|---|---|---|
| 4×4 | DKQ+Allman | -0.31738 | +4.95 |
| 8×8 | DKQ+Allman | -0.30402 | +0.54 |
| 16×16 | DKQ+Allman | -0.30136 | -0.34 |
| 4×4 | MITC4+Allman | -0.31645 | +4.65 |
| 8×8 | MITC4+Allman | -0.30401 | +0.53 |
| 16×16 | MITC4+Allman | -0.30169 | -0.23 |

### (g) Pinched cylinder with end diaphragms

R = 300, L = 600, t = 3, E = 3e6, ν = 0.3, P = 1; one-eighth model N×N.
Reference radial displacement under the load 1.8248e-5.

| mesh | element | w under load | err % |
|---|---|---|---|
| 4×4 | DKQ+Allman | 1.15504e-5 | -36.70 |
| 8×8 | DKQ+Allman | 1.72646e-5 | -5.39 |
| 16×16 | DKQ+Allman | 1.85162e-5 | +1.47 |
| 32×32 | DKQ+Allman | 1.84362e-5 | +1.03 |
| 4×4 | MITC4+Allman | 6.71295e-6 | -63.21 |
| 8×8 | MITC4+Allman | 1.35067e-5 | -25.98 |
| 16×16 | MITC4+Allman | 1.69478e-5 | -7.13 |
| 32×32 | MITC4+Allman | 1.80400e-5 | -1.14 |

Flat facets converge slowly here (membrane locking of curved geometry
approximated by flat facets + point load); DKQ overshoots by ~1 % from 16×16.

### (h) Mixed beam + shell, and integration checks

4×2 shell plate + an extra cantilevering triangle, frame edge beam with member
loads, a rigid link to a node above the plate with a nodal load, a support on
skewed node local axes, a ground spring, pressure (`LocalZ`, `GlobalX`,
`ProjectedGlobalZ`, `GlobalZ`) and self-weight:

| formulation | relative equilibrium error (forces & moments) |
|---|---|
| Thin | 5.09e-16 |
| Thick | 7.16e-15 |

Global equilibrium `Σ(R + F + spring forces) = 0` (forces and moments about
the origin, relative to Σ|F| + Σ|R|) is asserted < 1e-9 in **every** benchmark
above; the observed values are 1e-16 … 3e-12.

Other checks: a tilted plate (arbitrary 3-D rotation, `LocalZ` load, skewed
node axes on the boundary) reproduces the flat-plate deflection and moment to
1e-9; SS plate (16×16 DKQ, lumped mass) fundamental frequency 308.02 rad/s vs
Kirchhoff 308.95 rad/s (−0.30 %) through `modal_analysis`; mass matrix total
equals `ρtA` (lumped and consistent); warpage metric; input validation.

### Summary of claims (asserted tolerances)

| benchmark | claim |
|---|---|
| rigid-body modes | exactly 6 zero eigenvalues, all four element types |
| patch tests (membrane, plate) | exact (< 1e-8), all four element types, distorted mesh |
| SS plate 16×16 | DKQ, MITC4, DKT: w < 1 %, Mx < 1.5 %; MITC3: w < 3 %, Mx < 6 % |
| clamped plate 16×16 | DKQ/MITC4/DKT: w < 2 %, M centre < 3 %; DK edge M < 3 %; MITC edge M < 40 % only (see note); MITC3 w < 5 %, M centre < 8 % |
| shear locking, L/t = 1000, 16×16 | MITC4 < 2 %, MITC3 < 5 % from Kirchhoff |
| slender cantilever 40×4 | < 3 % from Timoshenko beam |
| Cook's membrane 32×32 | < 1 % |
| Scordelis–Lo 16×16 | < 3 % (observed −0.34 / −0.23 %) |
| pinched cylinder 32×32 | < 5 % and error(32) < error(8) (observed +1.03 / −1.14 %) |
| equilibrium, all benchmarks | < 1e-9 relative |

## 3. API (summary)

```rust
// structural_analysis::shell (re-exported at the crate root)
pub const DEFAULT_DRILLING_FACTOR: f64;          // 1.0
pub const SHEAR_CORRECTION: f64;                 // 5/6
pub enum ShellFormulation { Thick, Thin }        // Default: Thin
pub enum ShellLoadDir { LocalZ, GlobalX, GlobalY, GlobalZ, ProjectedGlobalZ }
pub enum ShellLoad { Pressure { shell, p, dir }, SelfWeight { gravity } }
pub struct ShellElement3D { /* private */ }
impl ShellElement3D {
    pub fn quad(nodes: [usize; 4], thickness: f64, E: f64, nu: f64, density: f64, formulation: ShellFormulation) -> Result<Self, FemError>;
    pub fn tri(nodes: [usize; 3], thickness: f64, E: f64, nu: f64, density: f64, formulation: ShellFormulation) -> Result<Self, FemError>;
    pub fn with_drilling_factor(self, alpha: f64) -> Result<Self, FemError>;
    pub fn with_local_x(self, dir: [f64; 3]) -> Result<Self, FemError>;
    // accessors: nodes(), is_triangle(), thickness(), E(), nu(), G(), density(),
    //            formulation(), drilling_factor(), local_x_ref()
    pub fn geometry(&self, coords: &[[f64; 3]]) -> Result<ShellGeometry, FemError>;
    pub fn local_stiffness(&self, geom: &ShellGeometry) -> Result<Vec<Vec<f64>>, FemError>;
    pub fn global_stiffness(&self, coords: &[[f64; 3]]) -> Result<Vec<Vec<f64>>, FemError>;
    pub fn pressure_loads(&self, coords: &[[f64; 3]], p: f64, dir: ShellLoadDir) -> Result<Vec<f64>, FemError>;
    pub fn self_weight_loads(&self, coords: &[[f64; 3]], gravity: [f64; 3]) -> Result<Vec<f64>, FemError>;
    pub fn mass_matrix(&self, coords: &[[f64; 3]], consistent: bool) -> Result<Vec<Vec<f64>>, FemError>;
    pub fn recover(&self, coords: &[[f64; 3]], u: &[f64]) -> Result<ShellResult, FemError>;
}
pub struct ShellGeometry { pub axes, pub origin, pub local_xy, pub area, pub warpage }
pub struct ShellStressResultants { pub nx, ny, nxy, mx, my, mxy, qx, qy: f64 }
pub struct ShellFibreStress { pub sx, sy, txy, von_mises: f64 }
pub struct ShellPointResult { pub resultants, pub top, pub bottom }   // value(ShellComponent)
pub struct ShellResult { pub nodes: Vec<usize>, pub local_axes: [[f64;3];3], pub centroid: [f64;3],
                         pub thickness: f64, pub warpage: f64, pub at_centroid: ShellPointResult,
                         pub at_nodes: Vec<ShellPointResult> }
pub enum ShellComponent { Nx, Ny, Nxy, Mx, My, Mxy, Qx, Qy, SxTop, SyTop, TxyTop, VonMisesTop,
                          SxBottom, SyBottom, TxyBottom, VonMisesBottom, VonMisesMax }
pub fn nodal_averaged_shell_results(result: &FrameAnalysisResult3D, component: ShellComponent) -> Vec<f64>;
pub fn nodal_averaged_shell_results_in(result: &FrameAnalysisResult3D, component: ShellComponent, shells: &[usize]) -> Vec<f64>;
pub fn coplanar_shell_groups(result: &FrameAnalysisResult3D, angle_tol_deg: f64) -> Vec<Vec<usize>>;

// FrameModel3D
pub fn add_shell(&mut self, shell: ShellElement3D) -> Result<usize, FemError>;
pub fn n_shells(&self) -> usize;
pub fn shell(&self, idx: usize) -> Option<&ShellElement3D>;
pub fn shells(&self) -> &[ShellElement3D];
pub fn shell_coords(&self, shell: &ShellElement3D) -> Vec<[f64; 3]>;
pub fn shell_geometry(&self, idx: usize) -> Result<ShellGeometry, FemError>;
pub fn add_shell_pressure(&mut self, shell: usize, p: f64, dir: ShellLoadDir) -> Result<(), FemError>;
pub fn add_shell_self_weight(&mut self, gravity: [f64; 3]) -> Result<(), FemError>;
pub fn shell_loads(&self) -> &[ShellLoad];
pub fn clear_shell_loads(&mut self);
pub fn shell_results(&self, displacements: &[f64]) -> Result<Vec<ShellResult>, FemError>;

// FrameAnalysisResult3D (now also #[derive(Default)])
pub shell_results: Vec<ShellResult>,
```

## 4. Limitations

* Linear, small-displacement only: **no geometric nonlinearity**; shells add
  no geometric stiffness, so **buckling / P-Δ ignore shell `K_G`** (the
  shells' elastic stiffness is included).
* Dynamics: shell mass **is** assembled into `mass_matrix` / modal analysis
  (density-based, always on when `density > 0`); no damping model of its own,
  no time-history integration.
* Homogeneous isotropic material only — no composite / layered / orthotropic
  shells, no thermal loads, no offsets (eccentric mid-surface), no
  membrane–bending coupling.
* Flat facets: curved shells are faceted; warped quads are projected without a
  warping correction (check `warpage`; keep it small, e.g. < 0.01–0.05).
* Loads: uniform pressure / traction and self-weight only (no edge loads,
  hydrostatic or point loads inside the element — use nodal loads).
* Construction-stage analysis rejects models with shells (clear error).
  `moving::InfluenceTable::to_result` and `stage::StagedResult::to_result`
  leave `shell_results` empty; recompute with
  `FrameModel3D::shell_results(&displacements)` (exact for linear
  combinations, not for SRSS/CQC envelopes). Results from envelope/SRSS code
  in the app that clone a template result will carry stale `shell_results`.
* Stress resultants are in **element local axes**; nodal averaging across
  elements is meaningful only with consistently oriented local axes
  (`with_local_x`) and within coplanar groups (`coplanar_shell_groups`).
* MITC element moments next to clamped edges converge slowly (see c); MITC3
  is a low-accuracy triangle — prefer quads (or DKT for thin triangles).
* Thin-element transverse shear is element-constant (moment-gradient
  recovery).
* Only checked on Linux; not run on Windows.

## 5. References

* D. J. Allman, "A compatible triangular element including vertex rotations
  for plane elasticity analysis", *Computers & Structures* 19 (1984) 1–8.
* T. J. R. Hughes, F. Brezzi, "On drilling degrees of freedom", *CMAME* 72
  (1989) 105–121.
* A. Ibrahimbegović, R. L. Taylor, E. L. Wilson, "A robust quadrilateral
  membrane finite element with drilling degrees of freedom", *IJNME* 30
  (1990) 445–457.
* J.-L. Batoz, K.-J. Bathe, L.-W. Ho, "A study of three-node triangular plate
  bending elements", *IJNME* 15 (1980) 1771–1812.
* J.-L. Batoz, M. Ben Tahar, "Evaluation of a new quadrilateral thin plate
  bending element", *IJNME* 18 (1982) 1655–1677.
* E. N. Dvorkin, K.-J. Bathe, "A continuum mechanics based four-node shell
  element for general nonlinear analysis", *Engineering Computations* 1
  (1984) 77–88; K.-J. Bathe, E. N. Dvorkin, *IJNME* 21 (1985) 367–383.
* P.-S. Lee, K.-J. Bathe, "Development of MITC isotropic triangular shell
  finite elements", *Computers & Structures* 82 (2004) 945–962.
* R. H. MacNeal, R. L. Harder, "A proposed standard set of problems to test
  finite element accuracy", *Finite Elements in Analysis and Design* 1 (1985)
  3–20 (patch test, Scordelis–Lo, pinched cylinder references).
* R. D. Cook, "Improved two-dimensional finite element", *J. Struct. Div.
  ASCE* 100 (1974) 1851–1863 (Cook's membrane).
* S. Timoshenko, S. Woinowsky-Krieger, *Theory of Plates and Shells*, 2nd ed.,
  McGraw-Hill, 1959 (plate coefficients).

The papers were **not** re-read against originals for this implementation;
formulas were derived from the element principles stated above (and are
validated by the tests), and the bibliographic details and benchmark
reference values are cited from memory / secondary sources. The Cook's
membrane reference point (mid-point of the loaded edge, 23.96, band
23.90–23.96) was cross-checked against a public verification page.
