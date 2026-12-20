//! Fibre (fiber) section model + hysteresis laws (F2 nonlinear
//! deepening round).
//!
//! # Section model
//!
//! A section is a set of point fibres at cross-section coordinates
//! `(y, z)` (local member axes: `y` is the strong-bending depth
//! direction, bending about local `z`; `z` is the width direction,
//! bending about local `y`).  Plane sections remain plane: with
//! section deformation `e = [eps0, ky, kz]` (axial strain at the
//! centroid, curvature about `y`, curvature about `z`) the fibre
//! strain is `eps = eps0 + z*ky - y*kz`, and the section forces are
//! `s = [N, My, Mz] = sum A_i * sigma_i * [1, z_i, -y_i]`, so the
//! elastic tangent is `diag(EA, E*Iy, E*Iz)` with
//! `Iy = sum A z^2`, `Iz = sum A y^2` — the same sign convention as
//! the frame element stiffness (`theta_z = +dv/dx`,
//! `theta_y = -dw/dx`).
//!
//! # Constitutive laws (all parameters GUI-editable, partial)
//!
//! * Concrete: Kent–Park-style parabola in compression
//!   (`sigma = -fcc*(2x - x^2)`, `x = |eps|/eps_cc`) with a linear
//!   descending branch to `residual_ratio*fcc` at `eps_cu`, then a
//!   residual plateau.  Confinement is a Mander-lite factor `K >= 1`:
//!   `fcc = K*fck`, `eps_cc = eps_c0*(1 + 5*(K - 1))`,
//!   `eps_cu,eff = eps_cu*(1 + 5*(K - 1))` (partial — no stirrup
//!   geometry is read).  Tension is linear to `ft` then linear
//!   softening to zero at `tension_ultimate_factor*ft/Ec`.
//!   Unloading/reloading follows the secant line between the
//!   compressive and tensile strain extremes reached so far
//!   (no residual-strain / crack-closing model — partial).
//! * Steel: bilinear with kinematic hardening (return mapping,
//!   hardening ratio `b = E_t/E`), or Giuffré–Menegotto–Pinto with
//!   curvature parameter `R0` and isotropic-hardening coefficient
//!   `a1` (partial: `a2..a4` degradation terms are not modelled).
//!
//! Material state is explicit: [`FibreSection::eval`] is a pure
//! function of the committed states and the trial deformation, and
//! returns trial states the caller commits on convergence.  That is
//! what lets the Newton solver in [`super::nonlinear`] evaluate
//! residuals at trial points without corrupting history.
//!
//! # Hysteresis laws (concentrated hinges)
//!
//! [`HysteresisParams`] selects the moment–rotation rule used with a
//! [`super::nonlinear::HingeBackbone`]: total-deformation backbone
//! (the pre-F2 behaviour), bilinear kinematic, Clough
//! (stiffness-degrading, peak-oriented) or Takeda (degrading
//! unloading + pinching reload).  Evaluation simulates the monotonic
//! segment from the last committed point in substeps, so it is again
//! a pure function of committed state + trial rotation.
//!
//! # Honest limits (partial)
//!
//! * No bond slip, no shear–flexure interaction, no confinement from
//!   actual transverse reinforcement, no concrete residual strain.
//! * Fibre element (in [`super::nonlinear`]) is displacement-based
//!   with Gauss–Lobatto integration; shear and torsion stay elastic.
//! * Default material values are generic (C30-ish concrete, HRB400-
//!   ish steel) and partial — not verified against a standard table.

use super::FemError;
use super::nonlinear::HingeBackbone;

// ---------------------------------------------------------------------------
// Material parameters
// ---------------------------------------------------------------------------

/// Concrete constitutive parameters (SI: Pa, strain dimensionless).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConcreteParams {
    /// Characteristic compressive strength fck (Pa), > 0.
    pub fck: f64,
    /// Elastic modulus Ec (Pa) — tension branch + unloading secant
    /// reference.  The compression parabola's initial tangent is
    /// `2*fcc/eps_cc`, independent of Ec (Kent–Park form).
    pub ec: f64,
    /// Strain at peak compressive stress (magnitude), > 0.
    pub eps_c0: f64,
    /// Ultimate compressive strain (magnitude), >= eps_c0.
    pub eps_cu: f64,
    /// Tensile strength ft (Pa), >= 0 (0 = no tension).
    pub ft: f64,
    /// Confinement factor K >= 1 (Mander-lite, partial).
    pub confinement: f64,
    /// Residual compressive stress at eps_cu as a ratio of fcc.
    pub residual_ratio: f64,
    /// Tension softening end strain as a multiple of ft/Ec (>= 1).
    pub tension_ultimate_factor: f64,
}

impl Default for ConcreteParams {
    fn default() -> Self {
        Self {
            fck: 30.0e6,
            ec: 30.0e9,
            eps_c0: 0.002,
            eps_cu: 0.0035,
            ft: 2.0e6,
            confinement: 1.0,
            residual_ratio: 0.2,
            tension_ultimate_factor: 10.0,
        }
    }
}

impl ConcreteParams {
    /// Confined peak stress fcc = K*fck.
    pub fn fcc(&self) -> f64 {
        self.confinement * self.fck
    }
    /// Confined peak strain (Mander-lite).
    pub fn eps_cc(&self) -> f64 {
        self.eps_c0 * (1.0 + 5.0 * (self.confinement - 1.0))
    }
    /// Confined ultimate strain (same Mander-lite scaling, partial).
    pub fn eps_cu_eff(&self) -> f64 {
        self.eps_cu * (1.0 + 5.0 * (self.confinement - 1.0))
    }

    /// # Errors
    /// [`FemError::InvalidInput`] for non-finite / out-of-range values.
    pub fn validate(&self) -> Result<(), FemError> {
        let ok = [
            self.fck,
            self.ec,
            self.eps_c0,
            self.eps_cu,
            self.ft,
            self.confinement,
            self.residual_ratio,
            self.tension_ultimate_factor,
        ]
        .iter()
        .all(|v| v.is_finite())
            && self.fck > 0.0
            && self.ec > 0.0
            && self.eps_c0 > 0.0
            && self.eps_cu >= self.eps_c0
            && self.ft >= 0.0
            && self.confinement >= 1.0
            && (0.0..=1.0).contains(&self.residual_ratio)
            && self.tension_ultimate_factor >= 1.0;
        if ok {
            Ok(())
        } else {
            Err(FemError::InvalidInput(format!(
                "invalid concrete params (fck={}, ec={}, eps_c0={}, eps_cu={}, ft={}, confinement={}, residual_ratio={}, tension_ultimate_factor={})",
                self.fck,
                self.ec,
                self.eps_c0,
                self.eps_cu,
                self.ft,
                self.confinement,
                self.residual_ratio,
                self.tension_ultimate_factor
            )))
        }
    }

    /// Monotonic backbone stress (Pa) and tangent (Pa) at strain
    /// `eps` (compression negative).  Assumes validated parameters.
    pub fn backbone(&self, eps: f64) -> (f64, f64) {
        if eps < 0.0 {
            let mag = -eps;
            let (fcc, ecc, ecu) = (self.fcc(), self.eps_cc(), self.eps_cu_eff());
            if mag <= ecc {
                let x = mag / ecc;
                (-fcc * (2.0 * x - x * x), fcc * (2.0 - 2.0 * x) / ecc)
            } else if mag <= ecu {
                let slope = (1.0 - self.residual_ratio) * fcc / (ecu - ecc).max(1e-12);
                (-fcc + slope * (mag - ecc), -slope)
            } else {
                (-self.residual_ratio * fcc, 0.0)
            }
        } else if self.ft <= 0.0 {
            (0.0, 0.0)
        } else {
            let eps_t = self.ft / self.ec;
            let eps_tu = eps_t * self.tension_ultimate_factor;
            if eps <= eps_t {
                (self.ec * eps, self.ec)
            } else if eps <= eps_tu {
                let slope = -self.ft / (eps_tu - eps_t).max(1e-12);
                (self.ft + slope * (eps - eps_t), slope)
            } else {
                (0.0, 0.0)
            }
        }
    }
}

/// Which steel law a fibre uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SteelModel {
    /// Bilinear, kinematic hardening (return mapping).
    #[default]
    BilinearKinematic,
    /// Giuffré–Menegotto–Pinto (partial: no a2..a4 degradation).
    MenegottoPinto,
}

/// Steel constitutive parameters (SI).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteelParams {
    /// Yield strength fy (Pa), > 0.
    pub fy: f64,
    /// Elastic modulus Es (Pa), > 0.
    pub es: f64,
    /// Hardening ratio b = E_t/Es in [0, 1).
    pub hardening_ratio: f64,
    pub model: SteelModel,
    /// Menegotto–Pinto initial curvature parameter R0 (> 0).
    pub mp_r0: f64,
    /// Menegotto–Pinto isotropic hardening coefficient a1 (>= 0).
    pub mp_a1: f64,
}

impl Default for SteelParams {
    fn default() -> Self {
        Self {
            fy: 400.0e6,
            es: 200.0e9,
            hardening_ratio: 0.01,
            model: SteelModel::BilinearKinematic,
            mp_r0: 20.0,
            mp_a1: 0.0,
        }
    }
}

impl SteelParams {
    /// Yield strain fy/Es.
    pub fn eps_y(&self) -> f64 {
        self.fy / self.es
    }

    /// # Errors
    /// [`FemError::InvalidInput`] for non-finite / out-of-range values.
    pub fn validate(&self) -> Result<(), FemError> {
        let ok = [
            self.fy,
            self.es,
            self.hardening_ratio,
            self.mp_r0,
            self.mp_a1,
        ]
        .iter()
        .all(|v| v.is_finite())
            && self.fy > 0.0
            && self.es > 0.0
            && (0.0..1.0).contains(&self.hardening_ratio)
            && self.mp_r0 > 0.0
            && self.mp_a1 >= 0.0;
        if ok {
            Ok(())
        } else {
            Err(FemError::InvalidInput(format!(
                "invalid steel params (fy={}, es={}, hardening_ratio={}, mp_r0={}, mp_a1={})",
                self.fy, self.es, self.hardening_ratio, self.mp_r0, self.mp_a1
            )))
        }
    }
}

/// Fibre material: concrete or steel with its parameters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FibreMaterial {
    Concrete(ConcreteParams),
    Steel(SteelParams),
}

impl FibreMaterial {
    /// # Errors
    /// Propagates the parameter validation error.
    pub fn validate(&self) -> Result<(), FemError> {
        match self {
            FibreMaterial::Concrete(p) => p.validate(),
            FibreMaterial::Steel(p) => p.validate(),
        }
    }
    /// Initial elastic modulus (concrete: parabola initial tangent).
    pub fn initial_modulus(&self) -> f64 {
        match self {
            FibreMaterial::Concrete(p) => 2.0 * p.fcc() / p.eps_cc(),
            FibreMaterial::Steel(p) => p.es,
        }
    }
}

/// Committed history of one fibre.  One struct for both materials;
/// unused fields stay at their defaults.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MaterialState {
    /// Most compressive strain reached (<= 0; concrete).
    pub eps_min: f64,
    /// Most tensile strain reached (>= 0; concrete).
    pub eps_max: f64,
    /// Plastic strain (steel bilinear).
    pub eps_p: f64,
    /// Backstress alpha (steel bilinear, Pa).
    pub backstress: f64,
    /// Last committed strain / stress (Menegotto–Pinto reversal
    /// detection and branch anchoring).
    pub eps_last: f64,
    pub sig_last: f64,
    /// Menegotto–Pinto reversal point and asymptote intersection.
    pub eps_rev: f64,
    pub sig_rev: f64,
    pub eps_asy: f64,
    pub sig_asy: f64,
    /// Largest |eps| reached (MP isotropic hardening / R update).
    pub eps_abs_max: f64,
    /// MP branch direction (+1 loading tension, -1 compression).
    pub mp_dir: f64,
}

impl Default for MaterialState {
    fn default() -> Self {
        Self {
            eps_min: 0.0,
            eps_max: 0.0,
            eps_p: 0.0,
            backstress: 0.0,
            eps_last: 0.0,
            sig_last: 0.0,
            eps_rev: 0.0,
            sig_rev: 0.0,
            eps_asy: 0.0,
            sig_asy: 0.0,
            eps_abs_max: 0.0,
            mp_dir: 1.0,
        }
    }
}

impl MaterialState {
    /// True when the fibre has yielded / cracked / crushed past its
    /// elastic range (status reporting only).
    pub fn yielded(&self, mat: &FibreMaterial) -> bool {
        match mat {
            FibreMaterial::Concrete(p) => {
                self.eps_min < -p.eps_cc() || (p.ft > 0.0 && self.eps_max > p.ft / p.ec)
            }
            FibreMaterial::Steel(p) => self.eps_abs_max > p.eps_y() || self.eps_p != 0.0,
        }
    }
}

/// Evaluate one fibre at trial strain `eps` from committed `state`.
/// Returns `(stress Pa, tangent Pa, trial state)`.  Pure.
pub fn material_eval(
    mat: &FibreMaterial,
    state: &MaterialState,
    eps: f64,
) -> (f64, f64, MaterialState) {
    let mut st = *state;
    st.eps_abs_max = st.eps_abs_max.max(eps.abs());
    let (sig, tan) = match mat {
        FibreMaterial::Concrete(p) => concrete_eval(p, &mut st, eps),
        FibreMaterial::Steel(p) => match p.model {
            SteelModel::BilinearKinematic => steel_bilinear_eval(p, &mut st, eps),
            SteelModel::MenegottoPinto => steel_mp_eval(p, &mut st, eps),
        },
    };
    st.eps_last = eps;
    st.sig_last = sig;
    (sig, tan, st)
}

fn concrete_eval(p: &ConcreteParams, st: &mut MaterialState, eps: f64) -> (f64, f64) {
    if eps <= st.eps_min || eps >= st.eps_max {
        // On (or beyond) the backbone extreme: monotonic branch.
        st.eps_min = st.eps_min.min(eps);
        st.eps_max = st.eps_max.max(eps);
        p.backbone(eps)
    } else {
        // Unloading / reloading: secant line between the two strain
        // extremes (partial: no residual strain, no crack closing).
        let (s_min, _) = p.backbone(st.eps_min);
        let (s_max, _) = p.backbone(st.eps_max);
        let span = st.eps_max - st.eps_min;
        if span <= 0.0 {
            return p.backbone(eps);
        }
        let slope = (s_max - s_min) / span;
        (s_min + slope * (eps - st.eps_min), slope.max(0.0))
    }
}

fn steel_bilinear_eval(p: &SteelParams, st: &mut MaterialState, eps: f64) -> (f64, f64) {
    // Return mapping, kinematic hardening modulus H = E*b/(1-b) so
    // the plastic tangent is exactly b*E.
    let e = p.es;
    let b = p.hardening_ratio;
    let h = if b > 0.0 { e * b / (1.0 - b) } else { 0.0 };
    let sig_trial = e * (eps - st.eps_p);
    let xi = sig_trial - st.backstress;
    if xi.abs() <= p.fy {
        (sig_trial, e)
    } else {
        let s = xi.signum();
        let d_gamma = (xi.abs() - p.fy) / (e + h);
        st.eps_p += d_gamma * s;
        st.backstress += h * d_gamma * s;
        (e * (eps - st.eps_p), b * e)
    }
}

fn steel_mp_eval(p: &SteelParams, st: &mut MaterialState, eps: f64) -> (f64, f64) {
    // Giuffré–Menegotto–Pinto branch: normalised coordinates about
    // the asymptote intersection (eps_asy, sig_asy) of the elastic
    // line through the reversal point and the hardening asymptote.
    // Partial: R stays at R0 (no a2..a4 Bauschinger degradation);
    // isotropic hardening shifts the asymptote stress by
    // a1*fy*max(0, |eps_max|/eps_y - 1) capped at a1*fy*... kept
    // simple and labelled.
    let e = p.es;
    let b = p.hardening_ratio;
    let ey = p.eps_y();
    let dir = if eps >= st.eps_last { 1.0 } else { -1.0 };
    let virgin = st.eps_rev == 0.0 && st.sig_rev == 0.0 && st.eps_abs_max <= eps.abs();
    if virgin || dir != st.mp_dir {
        // New branch anchored at the last committed point (origin
        // for the virgin branch).
        st.eps_rev = st.eps_last;
        st.sig_rev = st.sig_last;
        st.mp_dir = dir;
        let iso = p.mp_a1 * p.fy * (st.eps_abs_max / ey - 1.0).clamp(0.0, 1.0);
        let sig_y = dir * (p.fy + iso);
        // Asymptote: hardening line through (dir*ey, sig_y) with
        // slope b*E; elastic line through reversal with slope E.
        // Intersection solves sig_rev + E*(x - eps_rev) =
        // sig_y + b*E*(x - dir*ey).
        let denom = e * (1.0 - b);
        let x = if denom > 0.0 {
            (sig_y - b * e * dir * ey - st.sig_rev + e * st.eps_rev) / denom
        } else {
            dir * ey
        };
        st.eps_asy = x;
        st.sig_asy = st.sig_rev + e * (x - st.eps_rev);
    }
    let de = st.eps_asy - st.eps_rev;
    let ds = st.sig_asy - st.sig_rev;
    if de.abs() < 1e-14 || ds.abs() < 1e-9 {
        return (e * eps, e);
    }
    let x = (eps - st.eps_rev) / de;
    let r = p.mp_r0;
    let denom = (1.0 + x.abs().powf(r)).powf(1.0 / r);
    let y = b * x + (1.0 - b) * x / denom;
    // dy/dx = b + (1-b) * (1+|x|^R)^(-1/R - 1)
    let dy = b + (1.0 - b) * (1.0 + x.abs().powf(r)).powf(-1.0 / r - 1.0);
    (st.sig_rev + y * ds, dy * ds / de)
}

// ---------------------------------------------------------------------------
// Fibre section
// ---------------------------------------------------------------------------

/// One point fibre.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fibre {
    /// Depth-direction coordinate (m).
    pub y: f64,
    /// Width-direction coordinate (m).
    pub z: f64,
    /// Fibre area (m²), > 0.
    pub area: f64,
    pub material: FibreMaterial,
}

/// A discretised cross-section.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FibreSection {
    pub fibres: Vec<Fibre>,
}

/// Section evaluation result.
#[derive(Debug, Clone, PartialEq)]
pub struct SectionEval {
    /// `[N, My, Mz]` (N, N·m, N·m; N tension positive).
    pub forces: [f64; 3],
    /// Tangent `d forces / d [eps0, ky, kz]`.
    pub tangent: [[f64; 3]; 3],
    /// Trial material states, aligned with the fibres.
    pub states: Vec<MaterialState>,
    /// Most compressive / tensile fibre strain in this evaluation.
    pub eps_min: f64,
    pub eps_max: f64,
}

impl FibreSection {
    /// # Errors
    /// [`FemError::InvalidInput`] for an empty section, a
    /// non-positive fibre area, non-finite coordinates, or invalid
    /// material parameters.
    pub fn validate(&self) -> Result<(), FemError> {
        if self.fibres.is_empty() {
            return Err(FemError::InvalidInput("fibre section is empty".into()));
        }
        for (i, f) in self.fibres.iter().enumerate() {
            if !f.y.is_finite() || !f.z.is_finite() || !f.area.is_finite() || f.area <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "fibre {i}: bad geometry (y={}, z={}, area={})",
                    f.y, f.z, f.area
                )));
            }
            f.material.validate()?;
        }
        Ok(())
    }

    /// Virgin (zero-history) material states.
    pub fn virgin_states(&self) -> Vec<MaterialState> {
        vec![MaterialState::default(); self.fibres.len()]
    }

    /// Gross area / centroid / second moments of the fibre layout
    /// (geometric, material-independent): `(A, y_bar, z_bar, Iy, Iz)`
    /// about the centroid.
    pub fn geometry(&self) -> (f64, f64, f64, f64, f64) {
        let a: f64 = self.fibres.iter().map(|f| f.area).sum();
        if a <= 0.0 {
            return (0.0, 0.0, 0.0, 0.0, 0.0);
        }
        let yb = self.fibres.iter().map(|f| f.area * f.y).sum::<f64>() / a;
        let zb = self.fibres.iter().map(|f| f.area * f.z).sum::<f64>() / a;
        let iy = self
            .fibres
            .iter()
            .map(|f| f.area * (f.z - zb).powi(2))
            .sum();
        let iz = self
            .fibres
            .iter()
            .map(|f| f.area * (f.y - yb).powi(2))
            .sum();
        (a, yb, zb, iy, iz)
    }

    /// Depth extent in y and width extent in z `(y_min, y_max, z_min, z_max)`
    /// of fibre centroids.
    pub fn extents(&self) -> (f64, f64, f64, f64) {
        let mut e = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for f in &self.fibres {
            e.0 = e.0.min(f.y);
            e.1 = e.1.max(f.y);
            e.2 = e.2.min(f.z);
            e.3 = e.3.max(f.z);
        }
        e
    }

    /// State determination at deformation `[eps0, ky, kz]` from
    /// committed `states` (length must match the fibre count; a
    /// short slice is padded with virgin states).  Pure.
    pub fn eval(&self, deform: [f64; 3], states: &[MaterialState]) -> SectionEval {
        let mut forces = [0.0; 3];
        let mut tangent = [[0.0; 3]; 3];
        let mut out_states = Vec::with_capacity(self.fibres.len());
        let (mut eps_min, mut eps_max) = (f64::INFINITY, f64::NEG_INFINITY);
        for (i, f) in self.fibres.iter().enumerate() {
            let st = states.get(i).copied().unwrap_or_default();
            let eps = deform[0] + f.z * deform[1] - f.y * deform[2];
            eps_min = eps_min.min(eps);
            eps_max = eps_max.max(eps);
            let (sig, tan, trial) = material_eval(&f.material, &st, eps);
            out_states.push(trial);
            let g = [1.0, f.z, -f.y];
            for r in 0..3 {
                forces[r] += f.area * sig * g[r];
                for c in 0..3 {
                    tangent[r][c] += f.area * tan * g[r] * g[c];
                }
            }
        }
        SectionEval {
            forces,
            tangent,
            states: out_states,
            eps_min,
            eps_max,
        }
    }
}

// ---------------------------------------------------------------------------
// Section generators (geometry -> fibres)
// ---------------------------------------------------------------------------

/// Which generator shape a fibre section definition uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FibreShape {
    /// Rectangular RC: concrete grid + rebar layers top/bottom/sides.
    #[default]
    RcRectangle,
    /// Circular RC: concrete grid clipped to the circle + ring bars.
    RcCircle,
    /// Steel I/H: flange + web fibre grids.
    SteelI,
    /// Steel rectangular box (hollow).
    SteelBox,
    /// Steel circular tube.
    SteelTube,
}

/// Geometry + discretisation for [`generate_section`].  `depth` is
/// the y extent, `width` the z extent (for circles/tubes `depth` is
/// the diameter and `width` is ignored).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FibreGeometry {
    pub shape: FibreShape,
    pub depth: f64,
    pub width: f64,
    /// Cover to rebar centroid (RC) (m).
    pub cover: f64,
    /// Flange thickness (steel I/box) / wall thickness (tube) (m).
    pub flange_t: f64,
    /// Web thickness (steel I/box side walls) (m).
    pub web_t: f64,
    /// Rebar diameter (m).
    pub bar_dia: f64,
    /// Bars in each of the top / bottom layers (RC rectangle).
    pub bars_layer: usize,
    /// Intermediate side bars per side (RC rectangle).
    pub bars_side: usize,
    /// Ring bars (RC circle).
    pub bars_ring: usize,
    /// Concrete/steel grid divisions along depth / width.
    pub grid_y: usize,
    pub grid_z: usize,
}

impl Default for FibreGeometry {
    fn default() -> Self {
        Self {
            shape: FibreShape::RcRectangle,
            depth: 0.6,
            width: 0.3,
            cover: 0.04,
            flange_t: 0.016,
            web_t: 0.010,
            bar_dia: 0.020,
            bars_layer: 3,
            bars_side: 0,
            bars_ring: 8,
            grid_y: 20,
            grid_z: 6,
        }
    }
}

impl FibreGeometry {
    /// # Errors
    /// [`FemError::InvalidInput`] for non-positive dimensions,
    /// cover/thickness that does not fit, or empty grids.
    pub fn validate(&self) -> Result<(), FemError> {
        let dims_ok = [
            self.depth,
            self.width,
            self.cover,
            self.flange_t,
            self.web_t,
            self.bar_dia,
        ]
        .iter()
        .all(|v| v.is_finite())
            && self.depth > 0.0
            && self.width > 0.0
            && self.cover >= 0.0
            && self.flange_t > 0.0
            && self.web_t > 0.0
            && self.bar_dia >= 0.0
            && self.grid_y >= 1
            && self.grid_z >= 1;
        let fit_ok = match self.shape {
            FibreShape::RcRectangle => {
                2.0 * self.cover < self.depth && 2.0 * self.cover < self.width
            }
            FibreShape::RcCircle => 2.0 * self.cover < self.depth,
            FibreShape::SteelI | FibreShape::SteelBox => {
                2.0 * self.flange_t < self.depth && self.web_t < self.width
            }
            FibreShape::SteelTube => 2.0 * self.flange_t < self.depth,
        };
        if dims_ok && fit_ok {
            Ok(())
        } else {
            Err(FemError::InvalidInput(format!(
                "invalid fibre geometry (depth={}, width={}, cover={}, flange_t={}, web_t={}, bar_dia={}, grid={}x{})",
                self.depth,
                self.width,
                self.cover,
                self.flange_t,
                self.web_t,
                self.bar_dia,
                self.grid_y,
                self.grid_z
            )))
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn grid_rect(
    fibres: &mut Vec<Fibre>,
    y0: f64,
    y1: f64,
    z0: f64,
    z1: f64,
    ny: usize,
    nz: usize,
    mat: FibreMaterial,
) {
    let (ny, nz) = (ny.max(1), nz.max(1));
    let dy = (y1 - y0) / ny as f64;
    let dz = (z1 - z0) / nz as f64;
    for i in 0..ny {
        for j in 0..nz {
            fibres.push(Fibre {
                y: y0 + (i as f64 + 0.5) * dy,
                z: z0 + (j as f64 + 0.5) * dz,
                area: dy * dz,
                material: mat,
            });
        }
    }
}

/// Build a fibre section from geometry + materials.  Rebar fibres
/// replace (overlap) the concrete at their location — the concrete
/// area under bars is not subtracted (standard fibre practice,
/// partial note).
///
/// # Errors
/// [`FemError::InvalidInput`] from geometry/material validation.
pub fn generate_section(
    g: &FibreGeometry,
    concrete: ConcreteParams,
    steel: SteelParams,
) -> Result<FibreSection, FemError> {
    g.validate()?;
    concrete.validate()?;
    steel.validate()?;
    let cm = FibreMaterial::Concrete(concrete);
    let sm = FibreMaterial::Steel(steel);
    let mut fibres = Vec::new();
    let (h, w) = (g.depth, g.width);
    match g.shape {
        FibreShape::RcRectangle => {
            grid_rect(
                &mut fibres,
                -h / 2.0,
                h / 2.0,
                -w / 2.0,
                w / 2.0,
                g.grid_y,
                g.grid_z,
                cm,
            );
            if g.bar_dia > 0.0 {
                let ab = std::f64::consts::PI * g.bar_dia * g.bar_dia / 4.0;
                let yb = h / 2.0 - g.cover;
                let zb = w / 2.0 - g.cover;
                for &yy in &[yb, -yb] {
                    for i in 0..g.bars_layer.max(1) {
                        let zz = if g.bars_layer <= 1 {
                            0.0
                        } else {
                            -zb + 2.0 * zb * i as f64 / (g.bars_layer - 1) as f64
                        };
                        fibres.push(Fibre {
                            y: yy,
                            z: zz,
                            area: ab,
                            material: sm,
                        });
                    }
                }
                for &zz in &[zb, -zb] {
                    for i in 0..g.bars_side {
                        let yy = -yb + 2.0 * yb * (i + 1) as f64 / (g.bars_side + 1) as f64;
                        fibres.push(Fibre {
                            y: yy,
                            z: zz,
                            area: ab,
                            material: sm,
                        });
                    }
                }
            }
        }
        FibreShape::RcCircle => {
            let r = h / 2.0;
            let (ny, nz) = (g.grid_y.max(2), g.grid_z.max(2));
            let dy = h / ny as f64;
            let dz = h / nz as f64;
            for i in 0..ny {
                for j in 0..nz {
                    let y = -r + (i as f64 + 0.5) * dy;
                    let z = -r + (j as f64 + 0.5) * dz;
                    if y * y + z * z <= r * r {
                        fibres.push(Fibre {
                            y,
                            z,
                            area: dy * dz,
                            material: cm,
                        });
                    }
                }
            }
            if g.bar_dia > 0.0 && g.bars_ring > 0 {
                let ab = std::f64::consts::PI * g.bar_dia * g.bar_dia / 4.0;
                let rb = r - g.cover;
                for i in 0..g.bars_ring {
                    let a = 2.0 * std::f64::consts::PI * i as f64 / g.bars_ring as f64;
                    fibres.push(Fibre {
                        y: rb * a.cos(),
                        z: rb * a.sin(),
                        area: ab,
                        material: sm,
                    });
                }
            }
        }
        FibreShape::SteelI => {
            let tf = g.flange_t;
            // Flanges span the width (z), sit at y = ±(h/2 - tf/2).
            let nf = (g.grid_y / 6).max(1);
            grid_rect(
                &mut fibres,
                h / 2.0 - tf,
                h / 2.0,
                -w / 2.0,
                w / 2.0,
                nf,
                g.grid_z,
                sm,
            );
            grid_rect(
                &mut fibres,
                -h / 2.0,
                -h / 2.0 + tf,
                -w / 2.0,
                w / 2.0,
                nf,
                g.grid_z,
                sm,
            );
            grid_rect(
                &mut fibres,
                -h / 2.0 + tf,
                h / 2.0 - tf,
                -g.web_t / 2.0,
                g.web_t / 2.0,
                g.grid_y,
                1,
                sm,
            );
        }
        FibreShape::SteelBox => {
            let tf = g.flange_t;
            let nf = (g.grid_y / 6).max(1);
            grid_rect(
                &mut fibres,
                h / 2.0 - tf,
                h / 2.0,
                -w / 2.0,
                w / 2.0,
                nf,
                g.grid_z,
                sm,
            );
            grid_rect(
                &mut fibres,
                -h / 2.0,
                -h / 2.0 + tf,
                -w / 2.0,
                w / 2.0,
                nf,
                g.grid_z,
                sm,
            );
            for &zc in &[w / 2.0 - g.web_t / 2.0, -w / 2.0 + g.web_t / 2.0] {
                grid_rect(
                    &mut fibres,
                    -h / 2.0 + tf,
                    h / 2.0 - tf,
                    zc - g.web_t / 2.0,
                    zc + g.web_t / 2.0,
                    g.grid_y,
                    1,
                    sm,
                );
            }
        }
        FibreShape::SteelTube => {
            let r_out = h / 2.0;
            let r_in = r_out - g.flange_t;
            let (ny, nz) = (g.grid_y.max(4), g.grid_z.max(4));
            let dy = h / ny as f64;
            let dz = h / nz as f64;
            for i in 0..ny {
                for j in 0..nz {
                    let y = -r_out + (i as f64 + 0.5) * dy;
                    let z = -r_out + (j as f64 + 0.5) * dz;
                    let r2 = y * y + z * z;
                    if r2 <= r_out * r_out && r2 >= r_in * r_in {
                        fibres.push(Fibre {
                            y,
                            z,
                            area: dy * dz,
                            material: sm,
                        });
                    }
                }
            }
        }
    }
    let section = FibreSection { fibres };
    section.validate()?;
    Ok(section)
}

// ---------------------------------------------------------------------------
// Moment-curvature and P-M interaction
// ---------------------------------------------------------------------------

/// One point of a moment–curvature curve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MPhiPoint {
    /// Curvature (1/m), signed as swept.
    pub phi: f64,
    /// Moment about the swept axis (N·m).
    pub moment: f64,
    /// Axial force actually achieved (N; target unless not converged).
    pub axial: f64,
    /// Centroid axial strain solving the axial target.
    pub eps0: f64,
    pub eps_min: f64,
    pub eps_max: f64,
}

/// Moment–curvature result.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MPhiCurve {
    pub points: Vec<MPhiPoint>,
    /// First steel-yield point `(phi_y, M_y)` if reached.
    pub yield_point: Option<[f64; 2]>,
    /// Peak |moment| point `(phi, M)`.
    pub peak_point: Option<[f64; 2]>,
    /// Ultimate point: first point where the extreme compressive
    /// strain reaches the concrete eps_cu (or the last point).
    pub ultimate_point: Option<[f64; 2]>,
    /// Initial (first-segment) stiffness M/phi (N·m²).
    pub initial_stiffness: f64,
    pub warnings: Vec<String>,
}

/// Solve `eps0` so the section axial force equals `n_target` at
/// curvature `phi` about `axis` (1 = y, 2 = z), from committed
/// `states`.  Newton with bisection fallback; returns
/// `(eps0, eval)`.
fn solve_eps0(
    section: &FibreSection,
    axis: usize,
    phi: f64,
    n_target: f64,
    states: &[MaterialState],
    eps0_guess: f64,
) -> (f64, SectionEval) {
    let deform = |e0: f64| {
        if axis == 1 {
            [e0, phi, 0.0]
        } else {
            [e0, 0.0, phi]
        }
    };
    let mut eps0 = eps0_guess;
    let mut ev = section.eval(deform(eps0), states);
    for _ in 0..50 {
        let r = ev.forces[0] - n_target;
        if r.abs() <= 1.0 + 1e-9 * n_target.abs() {
            return (eps0, ev);
        }
        let k = ev.tangent[0][0];
        if k.abs() < 1.0 {
            break;
        }
        let step = (r / k).clamp(-0.01, 0.01);
        eps0 -= step;
        ev = section.eval(deform(eps0), states);
    }
    // Bisection fallback on a wide bracket.
    let (mut lo, mut hi) = (-0.05, 0.05);
    let flo = section.eval(deform(lo), states).forces[0] - n_target;
    let fhi = section.eval(deform(hi), states).forces[0] - n_target;
    if flo * fhi <= 0.0 {
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            let fm = section.eval(deform(mid), states).forces[0] - n_target;
            if flo * fm <= 0.0 {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        eps0 = 0.5 * (lo + hi);
        ev = section.eval(deform(eps0), states);
    }
    (eps0, ev)
}

/// Moment–curvature curve at constant axial force `n_target` (N,
/// tension positive), sweeping curvature about `axis` (1 = y,
/// 2 = z) from 0 to `phi_max` (signed) in `steps` increments.
/// Material states are committed along the sweep (monotonic path).
///
/// # Errors
/// [`FemError::InvalidInput`] for a bad section / axis / sweep.
pub fn moment_curvature(
    section: &FibreSection,
    axis: usize,
    n_target: f64,
    phi_max: f64,
    steps: usize,
) -> Result<MPhiCurve, FemError> {
    section.validate()?;
    if !(1..=2).contains(&axis) || steps == 0 || !phi_max.is_finite() || phi_max == 0.0 {
        return Err(FemError::InvalidInput(
            "moment-curvature needs axis 1|2, steps >= 1, phi_max != 0".into(),
        ));
    }
    let mut curve = MPhiCurve::default();
    let mut states = section.virgin_states();
    let mut eps0 = 0.0;
    let steel_yield: Vec<Option<f64>> = section
        .fibres
        .iter()
        .map(|f| match f.material {
            FibreMaterial::Steel(p) => Some(p.eps_y()),
            FibreMaterial::Concrete(_) => None,
        })
        .collect();
    let eps_cu = section
        .fibres
        .iter()
        .filter_map(|f| match f.material {
            FibreMaterial::Concrete(p) => Some(p.eps_cu_eff()),
            FibreMaterial::Steel(_) => None,
        })
        .fold(f64::INFINITY, f64::min);
    for s in 0..=steps {
        let phi = phi_max * s as f64 / steps as f64;
        let (e0, ev) = solve_eps0(section, axis, phi, n_target, &states, eps0);
        eps0 = e0;
        if (ev.forces[0] - n_target).abs() > 100.0 + 1e-6 * n_target.abs() {
            curve.warnings.push(format!(
                "axial target not met at phi={phi:.5}: N={:.0} vs target {n_target:.0} (partial)",
                ev.forces[0]
            ));
        }
        let moment = ev.forces[axis];
        curve.points.push(MPhiPoint {
            phi,
            moment,
            axial: ev.forces[0],
            eps0: e0,
            eps_min: ev.eps_min,
            eps_max: ev.eps_max,
        });
        if curve.yield_point.is_none() && s > 0 {
            let yielded = section.fibres.iter().enumerate().any(|(i, f)| {
                steel_yield[i].is_some_and(|ey| {
                    let eps = e0 + f.z * if axis == 1 { phi } else { 0.0 }
                        - f.y * if axis == 2 { phi } else { 0.0 };
                    eps.abs() >= ey
                })
            });
            if yielded {
                curve.yield_point = Some([phi, moment]);
            }
        }
        if curve.ultimate_point.is_none() && ev.eps_min <= -eps_cu {
            curve.ultimate_point = Some([phi, moment]);
        }
        states = ev.states;
    }
    if let Some(p) = curve.points.iter().max_by(|a, b| {
        a.moment
            .abs()
            .partial_cmp(&b.moment.abs())
            .unwrap_or(std::cmp::Ordering::Equal)
    }) {
        curve.peak_point = Some([p.phi, p.moment]);
    }
    if curve.ultimate_point.is_none() && eps_cu.is_finite() {
        curve.warnings.push(
            "extreme compressive strain did not reach eps_cu within phi_max — no ultimate point (partial)"
                .into(),
        );
    }
    if curve.points.len() > 1 && curve.points[1].phi != 0.0 {
        curve.initial_stiffness = curve.points[1].moment / curve.points[1].phi;
    }
    Ok(curve)
}

/// P–M interaction result (uniaxial, about one axis).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PmCurve {
    /// `(N, M)` points (N tension positive), swept from pure
    /// compression through balanced to pure tension.
    pub points: Vec<[f64; 2]>,
    /// Pure compression capacity (N, negative) at uniform peak strain.
    pub n_compression: f64,
    /// Pure tension capacity (N, positive).
    pub n_tension: f64,
    /// Balanced-ish point: maximum |M| on the sweep `(N, M)`.
    pub balanced: Option<[f64; 2]>,
    pub warnings: Vec<String>,
}

/// Uniaxial P–M interaction curve about `axis` (1 = y, 2 = z):
/// strain profiles with the extreme compressive fibre at the
/// concrete eps_cu (or steel yield strain for all-steel sections),
/// sweeping the neutral-axis position; plus pure compression /
/// tension endpoints.  Virgin material states (monotonic profiles).
///
/// # Errors
/// [`FemError::InvalidInput`] for a bad section / axis.
pub fn pm_interaction(
    section: &FibreSection,
    axis: usize,
    steps: usize,
) -> Result<PmCurve, FemError> {
    section.validate()?;
    if !(1..=2).contains(&axis) || steps < 4 {
        return Err(FemError::InvalidInput(
            "P-M needs axis 1|2 and steps >= 4".into(),
        ));
    }
    let states = section.virgin_states();
    let coord = |f: &Fibre| if axis == 1 { f.z } else { -f.y };
    // Strain eps = eps0 + coord*phi.  Extreme compression at
    // coord_min (for phi > 0) set to -eps_lim.
    let cmin = section
        .fibres
        .iter()
        .map(coord)
        .fold(f64::INFINITY, f64::min);
    let cmax = section
        .fibres
        .iter()
        .map(coord)
        .fold(f64::NEG_INFINITY, f64::max);
    let eps_lim = section
        .fibres
        .iter()
        .filter_map(|f| match f.material {
            FibreMaterial::Concrete(p) => Some(p.eps_cu_eff()),
            FibreMaterial::Steel(_) => None,
        })
        .fold(f64::INFINITY, f64::min);
    let eps_lim = if eps_lim.is_finite() { eps_lim } else { 0.01 };
    let mut out = PmCurve::default();
    // Pure compression: uniform strain at the concrete peak (or
    // -eps_lim for steel), pure tension at +0.01 (steel yield cap
    // reached well before; concrete tension is gone).
    let eps_peak = section
        .fibres
        .iter()
        .filter_map(|f| match f.material {
            FibreMaterial::Concrete(p) => Some(p.eps_cc()),
            FibreMaterial::Steel(_) => None,
        })
        .fold(f64::INFINITY, f64::min);
    let eps_comp = if eps_peak.is_finite() {
        -eps_peak
    } else {
        -eps_lim
    };
    let ev_c = section.eval([eps_comp, 0.0, 0.0], &states);
    out.n_compression = ev_c.forces[0];
    let ev_t = section.eval([0.01, 0.0, 0.0], &states);
    out.n_tension = ev_t.forces[0];
    out.points.push([out.n_compression, ev_c.forces[axis]]);
    // Sweep phi from small (near-uniform compression at eps_lim) to
    // large (deep tension).  Log spacing in the NA depth ratio.
    let depth = (cmax - cmin).max(1e-9);
    for s in 0..steps {
        let t = s as f64 / (steps - 1) as f64;
        // Neutral-axis depth ratio c/depth from 3.0 down to 0.02.
        let ratio = 3.0 * (0.02f64 / 3.0).powf(t);
        let c = ratio * depth;
        let phi = eps_lim / c;
        let eps0 = -eps_lim - cmin * phi;
        let deform = if axis == 1 {
            [eps0, phi, 0.0]
        } else {
            [eps0, 0.0, phi]
        };
        let ev = section.eval(deform, &states);
        out.points.push([ev.forces[0], ev.forces[axis]]);
    }
    out.points.push([out.n_tension, ev_t.forces[axis]]);
    out.balanced = out
        .points
        .iter()
        .max_by(|a, b| {
            a[1].abs()
                .partial_cmp(&b[1].abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .copied();
    out.warnings.push(
        "P-M sweep caps the extreme compressive strain at eps_cu; pure compression point is at uniform peak strain (partial)"
            .into(),
    );
    Ok(out)
}

// ---------------------------------------------------------------------------
// Hinge hysteresis laws
// ---------------------------------------------------------------------------

/// Which moment–rotation hysteresis rule a hinge uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HysteresisModel {
    /// Total-deformation backbone (pre-F2 behaviour): unloading
    /// retraces the backbone, no energy dissipation.
    #[default]
    Backbone,
    /// Bilinear kinematic hardening (return mapping on the backbone
    /// yield point; softening branch not followed — partial).
    BilinearKinematic,
    /// Clough stiffness-degrading, peak-oriented reloading.
    Clough,
    /// Takeda: degrading unloading + pinching reload toward the
    /// previous extreme (partial simplification).
    Takeda,
}

/// Hysteresis parameters (GUI-editable; defaults partial).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HysteresisParams {
    pub model: HysteresisModel,
    /// Unloading stiffness degradation exponent alpha:
    /// `k_un = k_h * (theta_y / theta_max)^alpha`.
    pub alpha: f64,
    /// Takeda pinching: reload passes through
    /// `(pinch_theta * theta_target, pinch_moment * M_target)`.
    pub pinch_theta: f64,
    pub pinch_moment: f64,
}

impl Default for HysteresisParams {
    fn default() -> Self {
        Self {
            model: HysteresisModel::Backbone,
            alpha: 0.4,
            pinch_theta: 0.5,
            pinch_moment: 0.25,
        }
    }
}

impl HysteresisParams {
    /// # Errors
    /// [`FemError::InvalidInput`] for out-of-range parameters.
    pub fn validate(&self) -> Result<(), FemError> {
        let ok = [self.alpha, self.pinch_theta, self.pinch_moment]
            .iter()
            .all(|v| v.is_finite())
            && (0.0..=2.0).contains(&self.alpha)
            && (0.0..=1.0).contains(&self.pinch_theta)
            && (0.0..=1.0).contains(&self.pinch_moment);
        if ok {
            Ok(())
        } else {
            Err(FemError::InvalidInput(format!(
                "invalid hysteresis params (alpha={}, pinch_theta={}, pinch_moment={})",
                self.alpha, self.pinch_theta, self.pinch_moment
            )))
        }
    }
}

/// Committed hysteresis history of one hinge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HysteresisState {
    /// Last committed rotation / moment.
    pub theta: f64,
    pub moment: f64,
    /// Positive / negative rotation extremes and their moments.
    pub theta_pos: f64,
    pub moment_pos: f64,
    pub theta_neg: f64,
    pub moment_neg: f64,
    /// Plastic rotation + backstress (bilinear kinematic).
    pub theta_p: f64,
    pub backstress: f64,
    /// Accumulated dissipated energy (J).
    pub dissipated: f64,
    /// Branch mode: 0 backbone, 1 unloading, 2 reloading.
    pub mode: u8,
    /// Unloading stiffness of the current branch.
    pub k_unload: f64,
    /// Reload target point.
    pub target_theta: f64,
    pub target_moment: f64,
    /// Reload anchor (zero-crossing / pinching start point).
    pub anchor_theta: f64,
    pub anchor_moment: f64,
    /// Last movement direction (+1 / -1 / 0).
    pub dir: f64,
}

impl Default for HysteresisState {
    fn default() -> Self {
        Self {
            theta: 0.0,
            moment: 0.0,
            theta_pos: 0.0,
            moment_pos: 0.0,
            theta_neg: 0.0,
            moment_neg: 0.0,
            theta_p: 0.0,
            backstress: 0.0,
            dissipated: 0.0,
            mode: 0,
            k_unload: 0.0,
            target_theta: 0.0,
            target_moment: 0.0,
            anchor_theta: 0.0,
            anchor_moment: 0.0,
            dir: 0.0,
        }
    }
}

/// Hysteresis evaluation result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HysteresisEval {
    pub moment: f64,
    pub tangent: f64,
    pub state: HysteresisState,
}

fn unloading_stiffness(bb: &HingeBackbone, params: &HysteresisParams, theta_max: f64) -> f64 {
    let kh = bb.elastic_stiffness();
    let ratio = (bb.theta_y / theta_max.abs().max(bb.theta_y)).powf(params.alpha);
    (kh * ratio).max(kh * 1e-7)
}

/// Evaluate the hinge law at trial rotation `theta` from committed
/// `state`.  Pure: the monotonic segment from the committed point is
/// simulated in substeps; committing the returned state advances
/// history.  Assumes a validated backbone/params.
pub fn hysteresis_eval(
    bb: &HingeBackbone,
    params: &HysteresisParams,
    state: &HysteresisState,
    theta: f64,
) -> HysteresisEval {
    match params.model {
        HysteresisModel::Backbone => {
            let (moment, tangent) = bb.moment_tangent(theta);
            let mut st = *state;
            st.theta = theta;
            st.moment = moment;
            if theta > st.theta_pos {
                st.theta_pos = theta;
                st.moment_pos = moment;
            }
            if theta < st.theta_neg {
                st.theta_neg = theta;
                st.moment_neg = moment;
            }
            HysteresisEval {
                moment,
                tangent,
                state: st,
            }
        }
        HysteresisModel::BilinearKinematic => {
            let kh = bb.elastic_stiffness();
            let hard = bb.hardening().min(0.99 * kh);
            let h = if hard > 0.0 {
                hard * kh / (kh - hard)
            } else {
                0.0
            };
            let mut st = *state;
            let m_trial = kh * (theta - st.theta_p);
            let xi = m_trial - st.backstress;
            let (moment, tangent) = if xi.abs() <= bb.my {
                (m_trial, kh)
            } else {
                let s = xi.signum();
                let d_gamma = (xi.abs() - bb.my) / (kh + h);
                st.theta_p += d_gamma * s;
                st.backstress += h * d_gamma * s;
                // Plastic dissipation: My * |d theta_p|.
                st.dissipated += bb.my * d_gamma;
                (kh * (theta - st.theta_p), hard.max(kh * 1e-7))
            };
            st.theta = theta;
            st.moment = moment;
            if theta > st.theta_pos {
                st.theta_pos = theta;
                st.moment_pos = moment;
            }
            if theta < st.theta_neg {
                st.theta_neg = theta;
                st.moment_neg = moment;
            }
            HysteresisEval {
                moment,
                tangent,
                state: st,
            }
        }
        HysteresisModel::Clough | HysteresisModel::Takeda => {
            clough_takeda_eval(bb, params, state, theta)
        }
    }
}

fn clough_takeda_eval(
    bb: &HingeBackbone,
    params: &HysteresisParams,
    state: &HysteresisState,
    theta: f64,
) -> HysteresisEval {
    let kh = bb.elastic_stiffness();
    let mut st = *state;
    let total = theta - st.theta;
    if total == 0.0 {
        let (_, tangent) = bb.moment_tangent(theta);
        return HysteresisEval {
            moment: st.moment,
            tangent,
            state: st,
        };
    }
    let dir = total.signum();
    // Substep so branch switches (zero crossing, target reach,
    // backbone re-entry) are located reasonably; dissipation is the
    // trapezoidal work minus the change in stored elastic energy
    // M^2/(2 kh) (approximation, partial).
    let n_sub = 40usize;
    let stored0 = st.moment * st.moment / (2.0 * kh);
    let mut work = 0.0;
    let mut tangent = kh;
    for i in 1..=n_sub {
        let th = state.theta + total * i as f64 / n_sub as f64;
        let prev_theta = st.theta;
        let prev_moment = st.moment;
        // Reversal detection against the committed direction.
        if st.dir != 0.0 && dir != st.dir && st.mode == 0 && st.theta.abs() > bb.theta_y {
            st.mode = 1;
            st.k_unload = unloading_stiffness(bb, params, st.theta);
            st.anchor_theta = st.theta;
            st.anchor_moment = st.moment;
        } else if st.dir != 0.0 && dir != st.dir && st.mode != 0 {
            // Inner-loop reversal (partial: no nested-loop memory):
            // unload from here with degraded stiffness.
            st.mode = 1;
            st.k_unload = unloading_stiffness(
                bb,
                params,
                if dir > 0.0 {
                    st.theta_neg
                } else {
                    st.theta_pos
                },
            );
            st.anchor_theta = st.theta;
            st.anchor_moment = st.moment;
        }
        st.dir = dir;
        let beyond = (dir > 0.0 && th >= st.theta_pos.max(bb.theta_y))
            || (dir < 0.0 && th <= st.theta_neg.min(-bb.theta_y));
        if beyond && (st.mode == 0 || (th - st.target_theta) * dir >= 0.0) {
            st.mode = 0;
        }
        let (moment, tan) = match st.mode {
            0 => bb.moment_tangent(th),
            1 => {
                let m = st.anchor_moment + st.k_unload * (th - st.anchor_theta);
                if m * dir >= 0.0 && prev_moment * dir < 0.0 || m == 0.0 {
                    // Crossed zero: start reloading toward the
                    // extreme in the movement direction (or the
                    // yield point if never yielded that way).
                    let (tt, tm) = if dir > 0.0 {
                        if st.theta_pos > bb.theta_y {
                            (st.theta_pos, st.moment_pos)
                        } else {
                            (bb.theta_y, bb.my)
                        }
                    } else if st.theta_neg < -bb.theta_y {
                        (st.theta_neg, st.moment_neg)
                    } else {
                        (-bb.theta_y, -bb.my)
                    };
                    st.mode = 2;
                    st.target_theta = tt;
                    st.target_moment = tm;
                    // Anchor at the zero crossing.
                    let frac = if (m - prev_moment).abs() > 0.0 {
                        (0.0 - prev_moment) / (m - prev_moment)
                    } else {
                        0.0
                    };
                    st.anchor_theta = prev_theta + frac.clamp(0.0, 1.0) * (th - prev_theta);
                    st.anchor_moment = 0.0;
                    reload_moment(bb, params, &st, th)
                } else {
                    (m, st.k_unload)
                }
            }
            _ => reload_moment(bb, params, &st, th),
        };
        work += 0.5 * (prev_moment + moment) * (th - prev_theta);
        st.theta = th;
        st.moment = moment;
        tangent = tan;
        if th > st.theta_pos {
            st.theta_pos = th;
            st.moment_pos = moment;
        }
        if th < st.theta_neg {
            st.theta_neg = th;
            st.moment_neg = moment;
        }
    }
    let stored1 = st.moment * st.moment / (2.0 * kh);
    st.dissipated += (work - (stored1 - stored0)).max(0.0);
    HysteresisEval {
        moment: st.moment,
        tangent,
        state: st,
    }
}

/// Reload branch moment: straight line anchor -> target (Clough), or
/// two-segment pinching line through the pinch point (Takeda).
fn reload_moment(
    bb: &HingeBackbone,
    params: &HysteresisParams,
    st: &HysteresisState,
    theta: f64,
) -> (f64, f64) {
    let kh = bb.elastic_stiffness();
    let (at, am) = (st.anchor_theta, st.anchor_moment);
    let (tt, tm) = (st.target_theta, st.target_moment);
    if params.model == HysteresisModel::Takeda {
        let pt = params.pinch_theta * tt;
        let pm = params.pinch_moment * tm;
        // Pinch point only makes sense between anchor and target.
        let between = (pt - at) * (tt - pt) > 0.0;
        if between {
            if (theta - pt) * (tt - at) <= 0.0 {
                let slope = (pm - am) / (pt - at);
                return (am + slope * (theta - at), slope.max(kh * 1e-7));
            }
            let slope = (tm - pm) / (tt - pt);
            return (pm + slope * (theta - pt), slope.max(kh * 1e-7));
        }
    }
    if (tt - at).abs() < 1e-14 {
        return (tm, kh);
    }
    let slope = (tm - am) / (tt - at);
    (am + slope * (theta - at), slope.max(kh * 1e-7))
}

/// Cyclic hinge protocol: triangular rotation history
/// `0 -> +A -> -A -> +A ...` for `cycles` full cycles, returning
/// `(theta, moment)` samples and the dissipated energy of the last
/// full cycle (J).  Used by the GUI preview and benchmarks.
pub fn hysteresis_loop(
    bb: &HingeBackbone,
    params: &HysteresisParams,
    amplitude: f64,
    cycles: usize,
    points_per_leg: usize,
) -> (Vec<[f64; 2]>, f64) {
    let mut st = HysteresisState::default();
    let mut out = vec![[0.0, 0.0]];
    let legs: Vec<f64> = {
        let mut v = vec![amplitude];
        for _ in 0..cycles {
            v.push(-amplitude);
            v.push(amplitude);
        }
        v
    };
    let mut diss_at_cycle_start = 0.0;
    for (li, &target) in legs.iter().enumerate() {
        if li == legs.len().saturating_sub(2) {
            diss_at_cycle_start = st.dissipated;
        }
        let from = st.theta;
        for i in 1..=points_per_leg.max(1) {
            let th = from + (target - from) * i as f64 / points_per_leg.max(1) as f64;
            let ev = hysteresis_eval(bb, params, &st, th);
            st = ev.state;
            out.push([th, ev.moment]);
        }
    }
    (out, (st.dissipated - diss_at_cycle_start).max(0.0))
}

// ---------------------------------------------------------------------------
// Gauss-Lobatto integration + fibre beam-column element
// ---------------------------------------------------------------------------

/// Gauss–Lobatto points/weights on [-1, 1] for `n` points
/// (2..=12): endpoints plus roots of P'_{n-1}, weights
/// `2/(n(n-1) P_{n-1}(x)^2)`.
pub fn gauss_lobatto(n: usize) -> Vec<(f64, f64)> {
    assert!((2..=12).contains(&n), "gauss_lobatto n in 2..=12");
    fn legendre(n: usize, x: f64) -> (f64, f64) {
        // (P_n(x), P'_n(x)) by recurrence.
        if n == 0 {
            return (1.0, 0.0);
        }
        let (mut p0, mut p1) = (1.0, x);
        for k in 2..=n {
            let p = ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64;
            p0 = p1;
            p1 = p;
        }
        let dp = if (1.0 - x * x).abs() < 1e-14 {
            // Limit at endpoints.
            let s = if x > 0.0 { 1.0 } else { -1.0 };
            s * (n * (n + 1)) as f64 / 2.0 * if n % 2 == 1 { 1.0 } else { s }
        } else {
            n as f64 * (p0 - x * p1) / (1.0 - x * x)
        };
        (p1, dp)
    }
    let mut pts = vec![-1.0];
    for i in 1..n - 1 {
        // Initial guess: Chebyshev-like spacing, Newton on P'_{n-1}.
        let mut x = -((std::f64::consts::PI * i as f64 / (n - 1) as f64).cos());
        for _ in 0..50 {
            let (_, dp) = legendre(n - 1, x);
            // P'' from the Legendre ODE: (1-x^2)P'' - 2x P' + n(n-1)P = 0.
            let (p, _) = legendre(n - 1, x);
            let ddp = (2.0 * x * dp - ((n - 1) * n) as f64 * p) / (1.0 - x * x).max(1e-14);
            if ddp.abs() < 1e-14 {
                break;
            }
            let dx = dp / ddp;
            x -= dx;
            if dx.abs() < 1e-14 {
                break;
            }
        }
        pts.push(x.clamp(-1.0, 1.0));
    }
    pts.push(1.0);
    pts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    pts.iter()
        .map(|&x| {
            let (p, _) = legendre(n - 1, x);
            (x, 2.0 / ((n * (n - 1)) as f64 * p * p))
        })
        .collect()
}

/// Fibre beam-column element evaluation result (local coordinates).
#[derive(Debug, Clone, PartialEq)]
pub struct FibreElementEval {
    /// Local internal force vector (12).
    pub force: [f64; 12],
    /// Local tangent stiffness (12x12).
    pub tangent: [[f64; 12]; 12],
    /// Trial material states per integration point.
    pub states: Vec<Vec<MaterialState>>,
    /// Section forces `[N, My, Mz]` per integration point.
    pub section_forces: Vec<[f64; 3]>,
    /// Section deformations `[eps0, ky, kz]` per integration point.
    pub section_deforms: Vec<[f64; 3]>,
}

/// Displacement-based fibre element: Hermitian transverse shape
/// functions, linear axial, Gauss–Lobatto integration along the
/// length.  Local DOFs `[u,v,w,rx,ry,rz]` at each end; torsion and
/// shear carry no force here (the solver keeps those elastic).
/// Pure function of committed per-IP states + local displacements.
pub fn fibre_element_eval(
    section: &FibreSection,
    length: f64,
    ip_count: usize,
    local_disp: &[f64; 12],
    states: &[Vec<MaterialState>],
) -> FibreElementEval {
    let gl = gauss_lobatto(ip_count.clamp(2, 12));
    let mut force = [0.0; 12];
    let mut tangent = [[0.0; 12]; 12];
    let mut out_states = Vec::with_capacity(gl.len());
    let mut section_forces = Vec::with_capacity(gl.len());
    let mut section_deforms = Vec::with_capacity(gl.len());
    let l = length;
    for (ip, (xi_gl, w_gl)) in gl.iter().enumerate() {
        let xi = 0.5 * (xi_gl + 1.0); // 0..1 along the element
        let w = 0.5 * w_gl * l; // dx weight
        // B matrix rows: eps0, ky, kz as functions of local DOFs.
        let mut b = [[0.0; 12]; 3];
        b[0][0] = -1.0 / l;
        b[0][6] = 1.0 / l;
        // kz = v'' (v: DOFs 1,7; theta_z = +dv/dx: DOFs 5,11)
        b[2][1] = (-6.0 + 12.0 * xi) / (l * l);
        b[2][5] = (-4.0 + 6.0 * xi) / l;
        b[2][7] = (6.0 - 12.0 * xi) / (l * l);
        b[2][11] = (-2.0 + 6.0 * xi) / l;
        // ky = -w'' (w: DOFs 2,8; theta_y = -dw/dx: DOFs 4,10)
        b[1][2] = (6.0 - 12.0 * xi) / (l * l);
        b[1][4] = (-4.0 + 6.0 * xi) / l;
        b[1][8] = (-6.0 + 12.0 * xi) / (l * l);
        b[1][10] = (-2.0 + 6.0 * xi) / l;
        let deform = [
            b[0].iter().zip(local_disp).map(|(c, d)| c * d).sum(),
            b[1].iter().zip(local_disp).map(|(c, d)| c * d).sum(),
            b[2].iter().zip(local_disp).map(|(c, d)| c * d).sum(),
        ];
        let ip_states: &[MaterialState] = states.get(ip).map_or(&[], |v| v.as_slice());
        let ev = section.eval(deform, ip_states);
        out_states.push(ev.states);
        section_forces.push(ev.forces);
        section_deforms.push(deform);
        for r in 0..12 {
            let mut fr = 0.0;
            for k in 0..3 {
                fr += b[k][r] * ev.forces[k];
            }
            force[r] += w * fr;
            for c in 0..12 {
                let mut krc = 0.0;
                for k in 0..3 {
                    for m in 0..3 {
                        krc += b[k][r] * ev.tangent[k][m] * b[m][c];
                    }
                }
                tangent[r][c] += w * krc;
            }
        }
    }
    FibreElementEval {
        force,
        tangent,
        states: out_states,
        section_forces,
        section_deforms,
    }
}

#[cfg(test)]
#[path = "fibre_tests.rs"]
mod tests;
