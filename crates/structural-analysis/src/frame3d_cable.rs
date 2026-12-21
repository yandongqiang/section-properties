//! Civil NX P10: cable elements, geometric nonlinear cable analysis,
//! Unknown Load Factor and suspension-bridge form finding.
//!
//! * [`ernst_modulus`] — equivalent (sag-corrected) modulus of a straight
//!   cable treated as a truss: `E_eq = E / (1 + (γ·L_h)²·E / (12·σ³))`
//!   (H. J. Ernst, 1965).  Used for **linear** analysis of cable elements.
//! * [`Catenary`] — the elastic catenary element (Irvine 1981; Jayaraman &
//!   Knudson 1981): exact end forces of an extensible cable of unstressed
//!   length `L0` under its own weight, with the tangent stiffness from the
//!   inverse of the analytic flexibility matrix.  Used for **geometric
//!   nonlinear** analysis.
//! * [`solve_cable_nonlinear`] — Newton–Raphson with load steps for a frame
//!   (beams linear, optional P-Δ of the beam axial forces) plus nonlinear
//!   cables (tension-only truss with updated geometry, or elastic
//!   catenary).
//! * [`solve_unknown_load_factors`] — Civil NX *Unknown Load Factor*:
//!   minimise `Σ wᵢ·xᵢ²` subject to linear equality / inequality
//!   constraints on responses `r = r₀ + Σ xᵢ·rᵢ` and factor bounds
//!   (primal active-set QP; equality-only problems reduce to the linear
//!   KKT system).
//! * [`funicular_shape`] — suspension main-cable shape under hanger point
//!   loads and a uniform load per horizontal length: `y(x) = y_chord(x) −
//!   M(x)/H` with `H = M(x_c)/f` from the sag `f` at a control point
//!   (uniform only: `H = wL²/(8f)`).

// `!(x > 0.0)` is deliberate throughout: it also rejects NaN inputs.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::{FrameAnalysisResult3D, FrameModel3D, FrameSolver3D, member_axial_forces};
use crate::beam_fem::FemError;
use section_properties::fea::{SparseMatrix, solver::SolverRegistry};

// ---------------------------------------------------------------------------
// Ernst equivalent modulus
// ---------------------------------------------------------------------------

/// Ernst equivalent modulus `E / (1 + (γ·L_h)²·E / (12·σ³))`.
///
/// `e` modulus (Pa), `gamma` specific weight of the cable (N/m³ = weight per
/// length / area), `lh` horizontal projection of the chord (m), `sigma`
/// cable stress (Pa, > 0).  Returns `e` when `sigma ≤ 0` would make the
/// formula meaningless (slack cable): callers treat that as "no tension".
pub fn ernst_modulus(e: f64, gamma: f64, lh: f64, sigma: f64) -> f64 {
    if !(sigma > 0.0) {
        return e;
    }
    e / (1.0 + (gamma * lh).powi(2) * e / (12.0 * sigma.powi(3)))
}

// ---------------------------------------------------------------------------
// Elastic catenary
// ---------------------------------------------------------------------------

/// Elastic catenary between two points: end `j` at `(lh, ly)` from end `i`
/// (`ly` positive up, gravity −y), unstressed length `l0`, axial rigidity
/// `ea`, weight per unstressed length `w`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Catenary {
    pub l0: f64,
    pub ea: f64,
    pub w: f64,
}

/// Solved catenary: forces *on the cable* at end j, `(F1 horizontal toward
/// +lh, F2 vertical up)`, end tensions and the 2×2 tangent stiffness
/// `∂(F1, F2)/∂(lh, ly)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatenaryState {
    pub f1: f64,
    pub f2: f64,
    pub t_i: f64,
    pub t_j: f64,
    pub k: [[f64; 2]; 2],
    pub iterations: usize,
}

impl Catenary {
    /// Chord projections and flexibility `∂(lh, ly)/∂(F1, F2)` for forces.
    pub fn geometry(&self, f1: f64, f2: f64) -> ([f64; 2], [[f64; 2]; 2]) {
        let (l0, ea, w) = (self.l0, self.ea, self.w);
        let b = f2 - w * l0;
        let t2 = (f1 * f1 + f2 * f2).sqrt();
        let t1 = (f1 * f1 + b * b).sqrt();
        // Cancellation-free forms (taut cables, H/w ≫ chord): with
        // a = F2/F1, c = B/F1 and a − c = wL0/F1,
        //   asinh a − asinh c = asinh(a√(1+c²) − c√(1+a²)),
        //   (T2 − T1)/w = L0 (F2 + B)/(T1 + T2),
        //   F2/T2 − B/T1 = F1² wL0 (F2 + B) / ((F2 T1 + B T2) T1 T2).
        let (a, c) = (f2 / f1, b / f1);
        let (p, q) = (a * (1.0 + c * c).sqrt(), c * (1.0 + a * a).sqrt());
        let arg = if a * c > 0.0 {
            (w * l0 / f1) * (a + c) / (p + q)
        } else {
            p - q
        };
        let ash = arg.asinh();
        let sdiff = if f2 * b > 0.0 {
            f1 * f1 * w * l0 * (f2 + b) / ((f2 * t1 + b * t2) * t1 * t2)
        } else {
            f2 / t2 - b / t1
        };
        let lh = f1 * l0 / ea + f1 / w * ash;
        let ly = f2 * l0 / ea - w * l0 * l0 / (2.0 * ea) + l0 * (f2 + b) / (t1 + t2);
        let a11 = l0 / ea + (ash - sdiff) / w;
        let a12 = -f1 * l0 * (f2 + b) / ((t1 + t2) * t1 * t2);
        let a22 = l0 / ea + sdiff / w;
        ([lh, ly], [[a11, a12], [a12, a22]])
    }

    /// Peyrot & Goulois starting values.
    pub fn initial_guess(&self, lh: f64, ly: f64) -> (f64, f64) {
        let chord2 = lh * lh + ly * ly;
        let lam = if self.l0 * self.l0 <= chord2 {
            0.2
        } else {
            (3.0 * ((self.l0 * self.l0 - ly * ly) / (lh * lh) - 1.0))
                .sqrt()
                .max(1e-3)
        };
        let f1 = (self.w * lh / (2.0 * lam)).abs().max(1e-9);
        let f2 = 0.5 * self.w * (ly * lam.cosh() / lam.sinh() + self.l0);
        (f1, f2)
    }

    /// Solve the end forces for the chord `(lh, ly)` by Newton iteration on
    /// the compatibility equations, starting from `guess` (or the Peyrot
    /// values).
    ///
    /// # Errors
    ///
    /// Non-positive inputs or no convergence in 100 iterations.
    pub fn solve(
        &self,
        lh: f64,
        ly: f64,
        guess: Option<(f64, f64)>,
    ) -> Result<CatenaryState, FemError> {
        if !(self.l0 > 0.0 && self.ea > 0.0 && self.w > 0.0 && lh > 0.0) {
            return Err(FemError::InvalidInput(format!(
                "catenary needs L0, EA, w, lh > 0 (L0 {}, EA {}, w {}, lh {lh})",
                self.l0, self.ea, self.w
            )));
        }
        match self.solve_from(
            lh,
            ly,
            guess
                .filter(|g| g.0 > 0.0)
                .unwrap_or_else(|| self.initial_guess(lh, ly)),
        ) {
            Ok(s) => Ok(s),
            // A stale previous state can lie outside the convergence basin.
            Err(e) if guess.is_some() => self
                .solve_from(lh, ly, self.initial_guess(lh, ly))
                .map_err(|_| e),
            Err(e) => Err(e),
        }
    }

    fn solve_from(&self, lh: f64, ly: f64, start: (f64, f64)) -> Result<CatenaryState, FemError> {
        let (mut f1, mut f2) = start;
        let scale = lh.abs() + ly.abs();
        let mut best: Option<(f64, CatenaryState)> = None;
        for it in 0..100 {
            let ([gh, gy], a) = self.geometry(f1, f2);
            let (rh, ry) = (gh - lh, gy - ly);
            let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
            let k = [
                [a[1][1] / det, -a[0][1] / det],
                [-a[1][0] / det, a[0][0] / det],
            ];
            if (rh.abs() + ry.abs()) <= 1e-12 * scale {
                let b = f2 - self.w * self.l0;
                return Ok(CatenaryState {
                    f1,
                    f2,
                    t_i: (f1 * f1 + b * b).sqrt(),
                    t_j: (f1 * f1 + f2 * f2).sqrt(),
                    k,
                    iterations: it,
                });
            }
            let res = rh.abs() + ry.abs();
            if res.is_finite() && best.as_ref().is_none_or(|(r, _)| res < *r) {
                let b = f2 - self.w * self.l0;
                best = Some((
                    res,
                    CatenaryState {
                        f1,
                        f2,
                        t_i: (f1 * f1 + b * b).sqrt(),
                        t_j: (f1 * f1 + f2 * f2).sqrt(),
                        k,
                        iterations: it,
                    },
                ));
            }
            let mut d1 = -(k[0][0] * rh + k[0][1] * ry);
            let mut d2 = -(k[1][0] * rh + k[1][1] * ry);
            // Very taut cables: the residual stagnates at the round-off of
            // the H/w terms; accept a converged force increment.
            if it > 3 && d1.abs() <= 1e-13 * f1 && d2.abs() <= 1e-13 * (f1 + f2.abs()) {
                let b = f2 - self.w * self.l0;
                return Ok(CatenaryState {
                    f1,
                    f2,
                    t_i: (f1 * f1 + b * b).sqrt(),
                    t_j: (f1 * f1 + f2 * f2).sqrt(),
                    k,
                    iterations: it,
                });
            }
            // Keep F1 positive (damped step).
            while f1 + d1 <= 0.0 {
                d1 *= 0.5;
                d2 *= 0.5;
            }
            f1 += d1;
            f2 += d2;
        }
        // Round-off floor of very taut cables (H/w ≫ chord).
        if let Some((r, st)) = best
            && r <= 1e-9 * scale
        {
            return Ok(st);
        }
        Err(FemError::SolverError {
            source: section_properties::fea::solver::SolverError::SingularMatrix("catenary".into()),
            message: "elastic catenary did not converge".into(),
        })
    }

    /// Height of the cable below the chord at horizontal position `x`
    /// (0 ≤ x ≤ lh) of a solved state, by integrating along the unstressed
    /// coordinate (Lagrangian s from end i).
    pub fn profile(&self, st: &CatenaryState, n: usize) -> Vec<(f64, f64)> {
        // Forces at i on the cable: (−F1, −(F2 − wL0)); tension components
        // along s from i: H = F1, V(s) = (F2 − wL0) + w s.
        let (h, w, ea) = (st.f1, self.w, self.ea);
        let v0 = st.f2 - w * self.l0;
        (0..=n)
            .map(|k| {
                let s = self.l0 * k as f64 / n as f64;
                let v = v0 + w * s;
                let x = h * s / ea + h / w * ((v / h).asinh() - (v0 / h).asinh());
                let y = (v0 * s + 0.5 * w * s * s) / ea
                    + ((h * h + v * v).sqrt() - (h * h + v0 * v0).sqrt()) / w;
                (x, y)
            })
            .collect()
    }

    /// Unstressed length giving the horizontal force `h_target` on the chord
    /// `(lh, ly)` (bisection: H decreases monotonically with L0).
    ///
    /// # Errors
    ///
    /// Invalid input or a target outside the reachable range.
    pub fn l0_for_horizontal(
        ea: f64,
        w: f64,
        lh: f64,
        ly: f64,
        h_target: f64,
    ) -> Result<f64, FemError> {
        Self::l0_by(ea, w, lh, ly, h_target, |s| s.f1)
    }

    /// Unstressed length giving the tension `t_target` at end i.
    ///
    /// # Errors
    ///
    /// As [`l0_for_horizontal`](Self::l0_for_horizontal).
    pub fn l0_for_tension_i(
        ea: f64,
        w: f64,
        lh: f64,
        ly: f64,
        t_target: f64,
    ) -> Result<f64, FemError> {
        Self::l0_by(ea, w, lh, ly, t_target, |s| s.t_i)
    }

    fn l0_by(
        ea: f64,
        w: f64,
        lh: f64,
        ly: f64,
        target: f64,
        f: impl Fn(&CatenaryState) -> f64,
    ) -> Result<f64, FemError> {
        if !(target > 0.0) {
            return Err(FemError::InvalidInput("target force must be > 0".into()));
        }
        let chord = (lh * lh + ly * ly).sqrt();
        let val = |l0: f64| -> Result<f64, FemError> {
            Ok(f(&Catenary { l0, ea, w }.solve(lh, ly, None)?))
        };
        // Bracket: start just below the elastic estimate and widen (a
        // strongly over-stretched trial is avoided — its catenary is
        // needlessly ill-conditioned).
        let mut lo = chord / (1.0 + 4.0 * target / ea);
        let mut hi = chord * 1.5;
        while val(lo)? < target {
            lo = chord - 2.0 * (chord - lo);
            if lo < 0.5 * chord {
                return Err(FemError::InvalidInput(format!(
                    "force {target} N not reachable for this chord"
                )));
            }
        }
        if val(hi)? > target {
            return Err(FemError::InvalidInput(format!(
                "force {target} N not reachable for this chord"
            )));
        }
        hi = hi.max(lo);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if val(mid)? > target {
                lo = mid;
            } else {
                hi = mid;
            }
            if hi - lo < 1e-13 * chord {
                break;
            }
        }
        Ok(0.5 * (lo + hi))
    }
}

// ---------------------------------------------------------------------------
// Nonlinear cable analysis
// ---------------------------------------------------------------------------

/// Cable formulation in the nonlinear analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CableFormulation {
    /// Straight tension-only truss with updated geometry (weight lumped at
    /// the ends).
    Truss,
    /// Elastic catenary (weight intrinsic); vertical / weightless cables
    /// fall back to the truss.
    #[default]
    Catenary,
}

/// A cable element for [`solve_cable_nonlinear`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CableElement3D {
    pub node_i: usize,
    pub node_j: usize,
    /// Axial rigidity E·A (N).
    pub ea: f64,
    /// Weight per unstressed length (N/m), acting along the negative
    /// vertical axis ([`CableNlOptions::vertical_axis`]).
    pub w: f64,
    /// Unstressed length (m).
    pub l0: f64,
    pub formulation: CableFormulation,
}

/// Newton–Raphson control.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CableNlOptions {
    pub load_steps: usize,
    pub max_iterations: usize,
    /// Relative residual-force tolerance.
    pub tolerance: f64,
    /// Add the geometric stiffness of the beam axial forces (P-Δ outer
    /// iterations).
    pub beam_geometric: bool,
    /// Global vertical axis (cable weight acts along its negative
    /// direction): `1` = Y (default of this solver, Y-up models) or `2` = Z
    /// (Z-up models, e.g. the Civil NX app).  Z-up is evaluated by an exact
    /// signed axis permutation of the Y-up formulation, so a model rotated
    /// from Y-up to Z-up gives the same cable state (to round-off of the
    /// global solve, whose DOF order differs).
    pub vertical_axis: usize,
}

impl Default for CableNlOptions {
    fn default() -> Self {
        Self {
            load_steps: 5,
            max_iterations: 50,
            tolerance: 1e-8,
            beam_geometric: true,
            vertical_axis: 1,
        }
    }
}

/// Cable force output.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CableForce {
    /// Tension at end i / end j (N).
    pub t_i: f64,
    pub t_j: f64,
    /// Horizontal component (N).
    pub h: f64,
    /// Deformed chord length (m).
    pub chord: f64,
    pub slack: bool,
}

/// Result of [`solve_cable_nonlinear`].
#[derive(Debug, Clone)]
pub struct CableNlResult {
    /// Beam results (displacements of every node, reactions including the
    /// cable forces at supports, beam end forces).
    pub result: FrameAnalysisResult3D,
    pub cables: Vec<CableForce>,
    /// Newton iterations per load step (last outer P-Δ pass).
    pub iterations: Vec<usize>,
    /// Residual history (relative) of the last step.
    pub history: Vec<f64>,
    pub converged: bool,
}

struct CableEval {
    /// Internal force (force the nodes apply to the cable) at i / j.
    g: [[f64; 3]; 2],
    /// 3×3 block K such that element K = [[K, −K], [−K, K]].
    k: [[f64; 3]; 3],
    force: CableForce,
    state: Option<(f64, f64)>,
}

/// Signed permutation between a model frame with vertical axis `v` and the
/// Y-up reference frame of the cable formulation: `to_ref` maps model →
/// reference, `from_ref` reference → model.  For `v = 2` (Z-up) this is the
/// rotation (x, y, z)_Z-up → (x, z, −y)_Y-up and its inverse; exact (only
/// sign changes and swaps).
fn to_ref(v: usize, p: [f64; 3]) -> [f64; 3] {
    if v == 2 { [p[0], p[2], -p[1]] } else { p }
}
fn from_ref(v: usize, p: [f64; 3]) -> [f64; 3] {
    if v == 2 { [p[0], -p[2], p[1]] } else { p }
}

/// [`eval_cable`] in a model frame with vertical axis `v`.
fn eval_cable_v(
    v: usize,
    c: &CableElement3D,
    catenary: bool,
    xi: [f64; 3],
    xj: [f64; 3],
    wscale: f64,
    guess: Option<(f64, f64)>,
) -> Result<CableEval, FemError> {
    let mut ev = eval_cable(c, catenary, to_ref(v, xi), to_ref(v, xj), wscale, guess)?;
    if v == 2 {
        ev.g = [from_ref(v, ev.g[0]), from_ref(v, ev.g[1])];
        // k_model = P · k_ref · Pᵀ, P[:, j] = from_ref(e_j) (signed
        // permutation, so every entry is a copy or a negation).
        let e = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let pc = [from_ref(v, e[0]), from_ref(v, e[1]), from_ref(v, e[2])];
        let p = |a: usize, i: usize| pc[i][a];
        let kr = ev.k;
        let mut km = [[0.0; 3]; 3];
        for (a, row) in km.iter_mut().enumerate() {
            for (b, val) in row.iter_mut().enumerate() {
                for (i, kri) in kr.iter().enumerate() {
                    for (j, k) in kri.iter().enumerate() {
                        let f = p(a, i) * p(b, j);
                        if f != 0.0 {
                            *val += f * k;
                        }
                    }
                }
            }
        }
        ev.k = km;
    }
    Ok(ev)
}

/// Whether a cable uses the catenary formulation: decided once from the
/// reference geometry (a switch during the iterations would move the
/// cable weight between distributed and lumped); near-vertical cables
/// (horizontal projection < 1e-3 of the chord, e.g. hangers) use the truss.
fn uses_catenary(c: &CableElement3D, xi: [f64; 3], xj: [f64; 3]) -> bool {
    let d = [xj[0] - xi[0], xj[1] - xi[1], xj[2] - xi[2]];
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let lh = (d[0] * d[0] + d[2] * d[2]).sqrt();
    c.formulation == CableFormulation::Catenary && c.w > 0.0 && lh > 1e-3 * l
}

fn eval_cable(
    c: &CableElement3D,
    catenary: bool,
    xi: [f64; 3],
    xj: [f64; 3],
    wscale: f64,
    guess: Option<(f64, f64)>,
) -> Result<CableEval, FemError> {
    let d = [xj[0] - xi[0], xj[1] - xi[1], xj[2] - xi[2]];
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if !(l > 0.0) {
        return Err(FemError::InvalidModel("cable of zero length".into()));
    }
    let lh = (d[0] * d[0] + d[2] * d[2]).sqrt();
    let w = c.w * wscale;
    if catenary && w > 0.0 && lh > 0.0 {
        let cat = Catenary {
            l0: c.l0,
            ea: c.ea,
            w,
        };
        let st = cat.solve(lh, d[1], guess)?;
        let h = [d[0] / lh, 0.0, d[2] / lh];
        let mut k = [[0.0; 3]; 3];
        let up = [0.0, 1.0, 0.0];
        for a in 0..3 {
            for b in 0..3 {
                let ph = if a == b && a != 1 { 1.0 } else { 0.0 };
                k[a][b] = st.k[0][0] * h[a] * h[b]
                    + st.k[0][1] * h[a] * up[b]
                    + st.k[1][0] * up[a] * h[b]
                    + st.k[1][1] * up[a] * up[b]
                    + st.f1 / lh * (ph - h[a] * h[b]);
            }
        }
        let gj = [st.f1 * h[0], st.f2, st.f1 * h[2]];
        let gi = [-gj[0], w * c.l0 - st.f2, -gj[2]];
        return Ok(CableEval {
            g: [gi, gj],
            k,
            force: CableForce {
                t_i: st.t_i,
                t_j: st.t_j,
                h: st.f1,
                chord: l,
                slack: false,
            },
            state: Some((st.f1, st.f2)),
        });
    }
    let e = [d[0] / l, d[1] / l, d[2] / l];
    let t_raw = c.ea * (l - c.l0) / c.l0;
    let slack = t_raw <= 0.0;
    let t = t_raw.max(0.0);
    let ka = c.ea / c.l0 * if slack { 1e-9 } else { 1.0 };
    let mut k = [[0.0; 3]; 3];
    for a in 0..3 {
        for b in 0..3 {
            let id = if a == b { 1.0 } else { 0.0 };
            k[a][b] = ka * e[a] * e[b] + t / l * (id - e[a] * e[b]);
        }
    }
    let gj = [t * e[0], t * e[1], t * e[2]];
    Ok(CableEval {
        g: [[-gj[0], -gj[1], -gj[2]], gj],
        k,
        force: CableForce {
            t_i: t,
            t_j: t,
            h: t * (e[0] * e[0] + e[2] * e[2]).sqrt(),
            chord: l,
            slack,
        },
        state: None,
    })
}

/// Geometric nonlinear static analysis of `model` (beams, supports, loads;
/// cables **not** included as members) with the nonlinear `cables`.
///
/// Beams stay linear (optionally with the P-Δ geometric stiffness of their
/// axial forces, updated in outer iterations); cables follow their deformed
/// geometry exactly.  Loads (and the cable weight) are applied in
/// `load_steps` equal increments with full Newton iterations per step.
/// Rotational DOFs of nodes touched only by cables are restrained.
///
/// # Errors
///
/// Invalid cables, rigid links or node local axes on cable nodes (not
/// supported — partial), a singular tangent or no convergence.
pub fn solve_cable_nonlinear(
    model: &FrameModel3D,
    cables: &[CableElement3D],
    opts: &CableNlOptions,
) -> Result<CableNlResult, FemError> {
    let nn = model.nodes.len();
    for (k, c) in cables.iter().enumerate() {
        if c.node_i >= nn || c.node_j >= nn || c.node_i == c.node_j {
            return Err(FemError::InvalidModel(format!("cable {k}: bad nodes")));
        }
        if !(c.ea > 0.0 && c.l0 > 0.0 && c.w >= 0.0)
            || !c.ea.is_finite()
            || !c.l0.is_finite()
            || !c.w.is_finite()
        {
            return Err(FemError::InvalidInput(format!(
                "cable {k}: EA, L0 must be > 0 and w ≥ 0"
            )));
        }
        if model
            .node_axes
            .iter()
            .any(|(n, _)| *n == c.node_i || *n == c.node_j)
        {
            return Err(FemError::InvalidModel(format!(
                "cable {k}: node local axes on cable nodes are not supported in the nonlinear analysis"
            )));
        }
    }
    let n_mem = model.members.len();
    let mut axial: Option<Vec<f64>> = None;
    let mut u: Vec<f64> = vec![0.0; model.n_dof()];
    let mut states: Vec<Option<(f64, f64)>> = vec![None; cables.len()];
    let outer = if opts.beam_geometric && n_mem > 0 {
        8
    } else {
        1
    };
    let mut last: Option<CableNlResult> = None;
    for pass in 0..outer {
        let solver = FrameSolver3D::from_model_with_axial(model, axial.as_deref())?;
        if solver.dependent.iter().any(|d| d.is_some()) {
            return Err(FemError::InvalidModel(
                "rigid links are not supported in the nonlinear cable analysis".into(),
            ));
        }
        let n = solver.n_dof;
        let mut kb = solver.k_global.clone();
        kb.compress();
        let diag: Vec<f64> = (0..n).map(|i| kb.get(i, i)).collect();
        // Free DOFs: not fixed, and not a rotation of a cable-only node.
        let mut fixed = solver.fixed_dofs.clone();
        for i in 0..n {
            if i % 6 >= 3 && diag[i] == 0.0 {
                fixed[i] = true;
            }
        }
        let free: Vec<usize> = (0..n).filter(|&i| !fixed[i]).collect();
        let mut g2f = vec![usize::MAX; n];
        for (k, &i) in free.iter().enumerate() {
            g2f[i] = k;
        }
        let coords: Vec<[f64; 3]> = model.nodes.iter().map(|p| [p.x, p.y, p.z]).collect();
        // Lumped weight of truss-formulated cables (external, −vertical).
        let mut f_cw = vec![0.0; n];
        let vax = if opts.vertical_axis == 2 { 2 } else { 1 };
        let cat_of: Vec<bool> = cables
            .iter()
            .map(|c| {
                uses_catenary(
                    c,
                    to_ref(vax, coords[c.node_i]),
                    to_ref(vax, coords[c.node_j]),
                )
            })
            .collect();
        for (c, &cat) in cables.iter().zip(&cat_of) {
            if !cat {
                f_cw[c.node_i * 6 + vax] -= 0.5 * c.w * c.l0;
                f_cw[c.node_j * 6 + vax] -= 0.5 * c.w * c.l0;
            }
        }
        let registry = SolverRegistry::default();
        let mut iterations = Vec::new();
        let mut history = Vec::new();
        let mut converged = true;
        let steps = opts.load_steps.max(1);
        let mut evals: Vec<CableEval> = Vec::new();
        for step in 1..=steps {
            let lam = step as f64 / steps as f64;
            let fref: f64 = solver
                .f_global
                .iter()
                .zip(&f_cw)
                .map(|(a, b)| (lam * (a + b)).powi(2))
                .sum::<f64>()
                .sqrt()
                + cables.iter().map(|c| lam * c.w * c.l0).sum::<f64>();
            let fref = fref.max(1.0);
            for i in 0..n {
                if solver.fixed_dofs[i] {
                    u[i] = lam * solver.prescribed_values[i].unwrap_or(0.0);
                } else if fixed[i] {
                    u[i] = 0.0;
                }
            }
            let mut step_conv = false;
            let mut its = 0;
            history.clear();
            for it in 0..opts.max_iterations.max(1) {
                its = it + 1;
                evals.clear();
                for (k, c) in cables.iter().enumerate() {
                    let pos = |nd: usize| {
                        [
                            coords[nd][0] + u[nd * 6],
                            coords[nd][1] + u[nd * 6 + 1],
                            coords[nd][2] + u[nd * 6 + 2],
                        ]
                    };
                    let ev = eval_cable_v(
                        vax,
                        c,
                        cat_of[k],
                        pos(c.node_i),
                        pos(c.node_j),
                        lam,
                        states[k],
                    )?;
                    states[k] = ev.state;
                    evals.push(ev);
                }
                let ku = kb.matvec(&u);
                let mut r = vec![0.0; free.len()];
                for (k, &i) in free.iter().enumerate() {
                    r[k] = lam * (solver.f_global[i] + f_cw[i]) - ku[i];
                }
                for (c, ev) in cables.iter().zip(&evals) {
                    for (end, nd) in [c.node_i, c.node_j].into_iter().enumerate() {
                        for (a, ga) in ev.g[end].iter().enumerate() {
                            let gi = nd * 6 + a;
                            if g2f[gi] != usize::MAX {
                                r[g2f[gi]] -= ga;
                            }
                        }
                    }
                }
                let rn = r.iter().map(|v| v * v).sum::<f64>().sqrt() / fref;
                history.push(rn);
                if rn <= opts.tolerance {
                    step_conv = true;
                    break;
                }
                // Tangent.
                let mut kt = SparseMatrix::new(free.len());
                let (rp, cols, vals) = kb.csr_data();
                for (k, &i) in free.iter().enumerate() {
                    for idx in rp[i]..rp[i + 1] {
                        let j = cols[idx];
                        if g2f[j] != usize::MAX {
                            kt.add(k, g2f[j], vals[idx]);
                        }
                    }
                }
                for (c, ev) in cables.iter().zip(&evals) {
                    let nodes = [c.node_i, c.node_j];
                    for (ea, na) in nodes.iter().enumerate() {
                        for (eb, nb) in nodes.iter().enumerate() {
                            let s = if ea == eb { 1.0 } else { -1.0 };
                            for a in 0..3 {
                                for b in 0..3 {
                                    let (ga, gb) = (g2f[na * 6 + a], g2f[nb * 6 + b]);
                                    if ga != usize::MAX && gb != usize::MAX {
                                        kt.add(ga, gb, s * ev.k[a][b]);
                                    }
                                }
                            }
                        }
                    }
                }
                kt.compress();
                let mut lin = registry
                    .create_selected(&kt, &solver.solver_selection)
                    .map_err(FemError::from)?;
                lin.factor(&kt)?;
                let du = lin.solve(&r)?;
                if du.iter().any(|v| !v.is_finite()) {
                    return Err(FemError::InvalidModel(
                        "nonlinear cable analysis: singular tangent".into(),
                    ));
                }
                for (k, &i) in free.iter().enumerate() {
                    u[i] += du[k];
                }
            }
            iterations.push(its);
            converged &= step_conv;
        }
        // Recover beams with the final displacements.
        let mut res = solver.recover(u.clone(), true)?;
        // The beam load vector carries no cable weight (lumped `f_cw`
        // and catenary self-weight act outside it), so the recovered
        // applied resultant would understate the true applied load.
        res.applied_resultant = None;
        // Reactions at restrained DOFs: add the cable forces and the lumped
        // cable weight (R = K·u + g − f).
        for (c, ev) in cables.iter().zip(&evals) {
            for (end, nd) in [c.node_i, c.node_j].into_iter().enumerate() {
                for (a, ga) in ev.g[end].iter().enumerate() {
                    let gi = nd * 6 + a;
                    if solver.fixed_dofs[gi] {
                        res.reactions[gi] += ga;
                    }
                }
            }
        }
        for i in 0..n {
            if solver.fixed_dofs[i] {
                res.reactions[i] -= f_cw[i];
            }
        }
        let new_axial = member_axial_forces(&res);
        let out = CableNlResult {
            result: res,
            cables: evals.iter().map(|e| e.force).collect(),
            iterations,
            history: history.clone(),
            converged,
        };
        let done = match &axial {
            None => !opts.beam_geometric || n_mem == 0,
            Some(a) => {
                let num: f64 = a
                    .iter()
                    .zip(&new_axial)
                    .map(|(x, y)| (x - y).powi(2))
                    .sum::<f64>()
                    .sqrt();
                let den: f64 = new_axial.iter().map(|y| y * y).sum::<f64>().sqrt().max(1.0);
                num / den < 1e-8
            }
        };
        last = Some(out);
        if done || pass + 1 == outer {
            break;
        }
        axial = Some(new_axial);
    }
    last.ok_or_else(|| FemError::InvalidModel("no nonlinear pass".into()))
}

// ---------------------------------------------------------------------------
// Unknown Load Factor
// ---------------------------------------------------------------------------

/// Constraint type of an Unknown Load Factor response.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum UlfBound {
    /// r = v
    Equal(f64),
    /// r ≤ v
    Upper(f64),
    /// r ≥ v
    Lower(f64),
    /// lo ≤ r ≤ hi
    Range(f64, f64),
}

/// One constrained response: `r(x) = base + Σ coeffs[i]·x[i]`.
#[derive(Debug, Clone, PartialEq)]
pub struct UlfConstraint {
    pub base: f64,
    pub coeffs: Vec<f64>,
    pub bound: UlfBound,
}

/// Solution of [`solve_unknown_load_factors`].
#[derive(Debug, Clone, PartialEq)]
pub struct UlfSolution {
    pub factors: Vec<f64>,
    /// Response values at the solution (constraint order).
    pub responses: Vec<f64>,
    pub objective: f64,
    pub iterations: usize,
}

/// Rows with `‖Z-component‖ ≤ this × ‖row‖` are treated as fixed by the
/// equality constraints (see [`solve_unknown_load_factors`]).
const ULF_FIXED_ROW_REL: f64 = 1e-7;
/// Relative feasibility tolerance of the Unknown Load Factor solution.
const ULF_FEAS_REL: f64 = 1e-7;

/// Minimise `Σ wᵢ·xᵢ²` subject to the response constraints and the factor
/// bounds `lo_i ≤ x_i ≤ hi_i` (`None` = unbounded) — Civil NX *Unknown
/// Load Factor* with the "square" objective.
///
/// With `y = √W·x` the problem is a *least-distance program*
/// `min ‖y‖ s.t. G·y ≥ h`, solved exactly by the Lawson–Hanson LDP
/// algorithm through one non-negative least-squares problem (NNLS,
/// Householder least squares in the inner loop).  Equalities enter as two
/// opposite inequalities.  P10b: replaces the P10 primal active-set
/// method, which could stop with a false "infeasible" on feasible
/// problems when its working set became linearly dependent.
///
/// # Errors
///
/// Inconsistent sizes, non-positive weights, an infeasible constraint set
/// or no NNLS termination.
pub fn solve_unknown_load_factors(
    weights: &[f64],
    bounds: &[(Option<f64>, Option<f64>)],
    constraints: &[UlfConstraint],
) -> Result<UlfSolution, FemError> {
    let n = weights.len();
    if bounds.len() != n || constraints.iter().any(|c| c.coeffs.len() != n) {
        return Err(FemError::InvalidInput(
            "unknown load factor: inconsistent sizes".into(),
        ));
    }
    if weights.iter().any(|w| !(w.is_finite() && *w > 0.0)) {
        return Err(FemError::InvalidInput(
            "unknown load factor: weights must be > 0".into(),
        ));
    }
    // Rows a·x ≤ b.
    let mut rows: Vec<(Vec<f64>, f64)> = Vec::new();
    for c in constraints {
        let neg: Vec<f64> = c.coeffs.iter().map(|v| -v).collect();
        match c.bound {
            UlfBound::Equal(v) => {
                rows.push((c.coeffs.clone(), v - c.base));
                rows.push((neg, c.base - v));
            }
            UlfBound::Upper(v) => rows.push((c.coeffs.clone(), v - c.base)),
            UlfBound::Lower(v) => rows.push((neg, c.base - v)),
            UlfBound::Range(lo, hi) => {
                rows.push((c.coeffs.clone(), hi - c.base));
                rows.push((neg, c.base - lo));
            }
        }
    }
    for (i, (lo, hi)) in bounds.iter().enumerate() {
        let mut e = vec![0.0; n];
        e[i] = 1.0;
        if let Some(h) = hi {
            rows.push((e.clone(), *h));
        }
        if let Some(l) = lo {
            e[i] = -1.0;
            rows.push((e, -*l));
        }
    }
    let sw: Vec<f64> = weights.iter().map(|w| w.sqrt()).collect();
    let to_y = |a: &[f64]| -> Vec<f64> { a.iter().zip(&sw).map(|(v, s)| v / s).collect() };
    // Equalities E·y = f, eliminated exactly: y = y_p + Z·z with y_p the
    // minimum-norm solution (in the row space of E, ⟂ Z), so
    // ‖y‖² = ‖y_p‖² + ‖z‖² and the rest is an LDP in z.
    let eq: Vec<(Vec<f64>, f64)> = constraints
        .iter()
        .filter_map(|c| match c.bound {
            UlfBound::Equal(v) => Some((to_y(&c.coeffs), v - c.base)),
            _ => None,
        })
        .collect();
    let (q1, z) = row_space_split(n, &eq.iter().map(|e| e.0.clone()).collect::<Vec<_>>());
    let mut y_p = vec![0.0; n];
    if !q1.is_empty() {
        // (E·Q1)·c = f in least squares; y_p = Q1·c.
        let eq1: Vec<Vec<f64>> = q1
            .iter()
            .map(|q| eq.iter().map(|(e, _)| dot(e, q)).collect())
            .collect();
        let refs: Vec<&Vec<f64>> = eq1.iter().collect();
        let f: Vec<f64> = eq.iter().map(|e| e.1).collect();
        let c = householder_lstsq(&refs, &f);
        for (q, cv) in q1.iter().zip(&c) {
            for k in 0..n {
                y_p[k] += cv * q[k];
            }
        }
    }
    // Inequalities a·x ≤ b (equalities excluded) → G·z ≥ h in z.
    let yp_norm = dot(&y_p, &y_p).sqrt();
    let mut g: Vec<(Vec<f64>, f64)> = Vec::new();
    let mut push_ineq = |a: &[f64], b: f64| -> Result<(), FemError> {
        let ay = to_y(a);
        let gz: Vec<f64> = z.iter().map(|zc| -dot(&ay, zc)).collect();
        let h = -(b - dot(&ay, &y_p));
        let nr = gz.iter().map(|v| v * v).sum::<f64>().sqrt();
        // A row whose component in the free space Z is tiny *relative to
        // the row itself* is fixed by the equalities: its value is
        // `dot(ay, y_p)` up to rounding.  Comparing with an absolute or
        // `1 + |a|` threshold let ~1e-12-relative noise from the upstream
        // FE solve (libm / platform differences) decide whether such a row
        // entered the LDP — with a noise direction and `|h|/nr ≈ 1e16`,
        // which wrecked the NNLS conditioning and gave false infeasibility
        // on Windows/CI.  Such rows are checked here against a relative
        // tolerance and again by the final feasibility check.
        let na = ay.iter().map(|v| v * v).sum::<f64>().sqrt();
        if nr <= ULF_FIXED_ROW_REL * na {
            let scale = 1.0 + b.abs() + dot(&ay, &y_p).abs() + na * yp_norm;
            if h > ULF_FEAS_REL * scale {
                return Err(FemError::InvalidInput(
                    "unknown load factor: the constraints cannot be met together with the factor bounds (infeasible)".into(),
                ));
            }
            return Ok(());
        }
        g.push((gz.iter().map(|v| v / nr).collect(), h / nr));
        Ok(())
    };
    for c in constraints {
        let neg: Vec<f64> = c.coeffs.iter().map(|v| -v).collect();
        match c.bound {
            UlfBound::Equal(_) => {}
            UlfBound::Upper(v) => push_ineq(&c.coeffs, v - c.base)?,
            UlfBound::Lower(v) => push_ineq(&neg, c.base - v)?,
            UlfBound::Range(lo, hi) => {
                push_ineq(&c.coeffs, hi - c.base)?;
                push_ineq(&neg, c.base - lo)?;
            }
        }
    }
    for (i, (lo, hi)) in bounds.iter().enumerate() {
        let mut e = vec![0.0; n];
        e[i] = 1.0;
        if let Some(h) = hi {
            push_ineq(&e, *h)?;
        }
        if let Some(l) = lo {
            e[i] = -1.0;
            push_ineq(&e, -*l)?;
        }
    }
    let (zs, iterations) = least_distance(z.len(), &g)?;
    let mut y = y_p.clone();
    for (zc, zv) in z.iter().zip(&zs) {
        for k in 0..n {
            y[k] += zv * zc[k];
        }
    }
    let mut x: Vec<f64> = y.iter().zip(&sw).map(|(v, s)| v / s).collect();
    // The LDP works in the rotated basis `y = y_p + Z·z`, so every computed
    // component carries rounding of order `ε·‖x‖`, not `ε·|xᵢ|`: a factor
    // sitting on its bound (typically 0) comes out as e.g. −2e-6 when the
    // other factors are ~1e4.  Snap such round-off violations onto the
    // bound — a genuine violation is far larger than `ULF_FEAS_REL·‖x‖`.
    let xnorm = x.iter().map(|v| v * v).sum::<f64>().sqrt();
    let snap = ULF_FEAS_REL * (1.0 + xnorm);
    for (xi, (lo, hi)) in x.iter_mut().zip(bounds) {
        if let Some(l) = lo {
            if *xi < *l && *l - *xi <= snap {
                *xi = *l;
            }
        }
        if let Some(h) = hi {
            if *xi > *h && *xi - *h <= snap {
                *xi = *h;
            }
        }
    }
    // Feasibility check, relative to the data and to the round-off the
    // rotated-basis solve can leave in `a·x` (≈ ε·cond·‖a‖·‖x‖).
    for (a, b) in &rows {
        let lhs: f64 = a.iter().zip(&x).map(|(p, q)| p * q).sum();
        let na = a.iter().map(|v| v * v).sum::<f64>().sqrt();
        let scale =
            1.0 + b.abs() + a.iter().zip(&x).map(|(p, q)| (p * q).abs()).sum::<f64>() + na * xnorm;
        if lhs - b > ULF_FEAS_REL * scale {
            return Err(FemError::InvalidInput(
                "unknown load factor: the constraints cannot be met together with the factor bounds (infeasible)".into(),
            ));
        }
    }
    let responses = constraints
        .iter()
        .map(|c| c.base + c.coeffs.iter().zip(&x).map(|(p, q)| p * q).sum::<f64>())
        .collect();
    Ok(UlfSolution {
        objective: weights.iter().zip(&x).map(|(w, v)| w * v * v).sum(),
        factors: x,
        responses,
        iterations,
    })
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(p, q)| p * q).sum()
}

/// Orthonormal basis of the row space of `rows` (`Q1`, rank r) and of its
/// orthogonal complement (`Z`, n − r vectors) — modified Gram–Schmidt with
/// re-orthogonalisation.
fn row_space_split(n: usize, rows: &[Vec<f64>]) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let mut q1: Vec<Vec<f64>> = Vec::new();
    let orth = |v: &mut Vec<f64>, basis: &[Vec<f64>]| {
        for _ in 0..2 {
            for q in basis {
                let d = dot(v, q);
                for k in 0..v.len() {
                    v[k] -= d * q[k];
                }
            }
        }
    };
    for r in rows {
        let nr0 = dot(r, r).sqrt();
        let mut v = r.clone();
        orth(&mut v, &q1);
        let nr = dot(&v, &v).sqrt();
        if nr > 1e-9 * nr0.max(1e-300) {
            q1.push(v.iter().map(|x| x / nr).collect());
        }
    }
    let mut all = q1.clone();
    let mut z = Vec::new();
    for k in 0..n {
        if all.len() >= n {
            break;
        }
        let mut v = vec![0.0; n];
        v[k] = 1.0;
        orth(&mut v, &all);
        let nr = dot(&v, &v).sqrt();
        if nr > 1e-8 {
            let u: Vec<f64> = v.iter().map(|x| x / nr).collect();
            all.push(u.clone());
            z.push(u);
        }
    }
    (q1, z)
}

/// Lawson–Hanson least-distance programming: `min ‖y‖` s.t. `G·y ≥ h`
/// (rows `(g, h)`).  Returns `(y, NNLS iterations)`.
pub(crate) fn least_distance(
    n: usize,
    g: &[(Vec<f64>, f64)],
) -> Result<(Vec<f64>, usize), FemError> {
    let m = g.len();
    if m == 0 || g.iter().all(|(_, h)| *h <= 0.0) {
        return Ok((vec![0.0; n], 0));
    }
    // The LDP is homogeneous (z = s·z' solves G·z' ≥ h/s), so scale h to
    // O(1): with ‖z‖ ≫ 1 the Lawson–Hanson residual component r[n] is
    // ~1/(1 + ‖z‖²) and drowns in round-off, which reported false
    // infeasibility (e.g. factor bounds ~3e4 shifted into the problem).
    let hs = g.iter().fold(0.0f64, |m, (_, h)| m.max(h.abs()));
    let hs = if hs.is_finite() && hs > 0.0 { hs } else { 1.0 };
    // E = [Gᵀ; hᵀ/s] ((n+1) × m), f = e_{n+1}.
    let col = |j: usize| -> Vec<f64> {
        let mut c = g[j].0.clone();
        c.push(g[j].1 / hs);
        c
    };
    let cols: Vec<Vec<f64>> = (0..m).map(col).collect();
    let mut f = vec![0.0; n + 1];
    f[n] = 1.0;
    let (u, it) = nnls(&cols, &f)?;
    let mut r = f.iter().map(|v| -v).collect::<Vec<f64>>();
    for (j, c) in cols.iter().enumerate() {
        if u[j] != 0.0 {
            for k in 0..=n {
                r[k] += c[k] * u[j];
            }
        }
    }
    let rn = r.iter().map(|v| v * v).sum::<f64>().sqrt();
    if rn < 1e-12 || r[n].abs() < 1e-14 {
        return Err(FemError::InvalidInput(
            "unknown load factor: the constraints cannot be met together with the factor bounds (infeasible)".into(),
        ));
    }
    Ok(((0..n).map(|k| -r[k] / r[n] * hs).collect(), it))
}

/// Lawson–Hanson non-negative least squares `min ‖E·u − f‖, u ≥ 0` with
/// `E` given by columns.
fn nnls(cols: &[Vec<f64>], f: &[f64]) -> Result<(Vec<f64>, usize), FemError> {
    let m = cols.len();
    let rows = f.len();
    let mut u = vec![0.0; m];
    let mut passive = vec![false; m];
    let mut excluded = vec![false; m];
    let tol = 1e-12;
    let resid = |u: &[f64]| -> Vec<f64> {
        let mut r = f.to_vec();
        for (j, c) in cols.iter().enumerate() {
            if u[j] != 0.0 {
                for k in 0..rows {
                    r[k] -= c[k] * u[j];
                }
            }
        }
        r
    };
    let max_it = 30 * (m + rows) + 100;
    let mut it = 0;
    loop {
        let r = resid(&u);
        let w: Vec<f64> = cols
            .iter()
            .map(|c| c.iter().zip(&r).map(|(a, b)| a * b).sum())
            .collect();
        let cand = (0..m)
            .filter(|&j| !passive[j] && !excluded[j] && w[j] > tol)
            .max_by(|&a, &b| w[a].total_cmp(&w[b]));
        let Some(t) = cand else { break };
        passive[t] = true;
        let mut first = true;
        loop {
            it += 1;
            if it > max_it {
                return Err(FemError::InvalidInput(
                    "unknown load factor: NNLS did not terminate".into(),
                ));
            }
            let pidx: Vec<usize> = (0..m).filter(|&j| passive[j]).collect();
            let sub: Vec<&Vec<f64>> = pidx.iter().map(|&j| &cols[j]).collect();
            let z = householder_lstsq(&sub, f);
            if first {
                first = false;
                // Lawson–Hanson safeguard: the entering column must get a
                // positive coefficient (else it is dependent / round-off) —
                // exclude it until the solution changes.
                let kt = pidx.iter().position(|&j| j == t).unwrap_or(0);
                if z[kt] <= tol {
                    passive[t] = false;
                    excluded[t] = true;
                    break;
                }
                excluded.iter_mut().for_each(|e| *e = false);
            }
            if z.iter().all(|v| *v > tol) {
                for (k, &j) in pidx.iter().enumerate() {
                    u[j] = z[k];
                }
                break;
            }
            let mut alpha = f64::INFINITY;
            for (k, &j) in pidx.iter().enumerate() {
                if z[k] <= tol {
                    let d = u[j] - z[k];
                    if d > 0.0 {
                        alpha = alpha.min(u[j] / d);
                    }
                }
            }
            if !alpha.is_finite() {
                alpha = 0.0;
            }
            for (k, &j) in pidx.iter().enumerate() {
                u[j] += alpha * (z[k] - u[j]);
                if u[j] <= tol {
                    u[j] = 0.0;
                    passive[j] = false;
                }
            }
            if !passive.iter().any(|p| *p) {
                break;
            }
        }
    }
    Ok((u, it))
}

/// Least squares `min ‖A·z − f‖` (A by columns) via Householder QR;
/// dependent columns get `z = 0`.
fn householder_lstsq(cols: &[&Vec<f64>], f: &[f64]) -> Vec<f64> {
    let rows = f.len();
    let k = cols.len();
    let mut a: Vec<Vec<f64>> = cols.iter().map(|c| (*c).clone()).collect();
    let mut b = f.to_vec();
    let scale = a
        .iter()
        .flat_map(|c| c.iter())
        .fold(0.0f64, |m, v| m.max(v.abs()))
        .max(1e-300);
    let mut diag_ok = vec![true; k];
    let mut r = 0;
    for j in 0..k {
        if r >= rows {
            diag_ok[j] = false;
            continue;
        }
        let norm = a[j][r..].iter().map(|v| v * v).sum::<f64>().sqrt();
        if norm <= 1e-12 * scale {
            diag_ok[j] = false;
            continue;
        }
        let alpha = if a[j][r] > 0.0 { -norm } else { norm };
        let mut v: Vec<f64> = a[j][r..].to_vec();
        v[0] -= alpha;
        let vn = v.iter().map(|x| x * x).sum::<f64>();
        if vn > 0.0 {
            for c in a.iter_mut().skip(j) {
                let d: f64 = c[r..].iter().zip(&v).map(|(p, q)| p * q).sum::<f64>() * 2.0 / vn;
                for (x, vv) in c[r..].iter_mut().zip(&v) {
                    *x -= d * vv;
                }
            }
            let d: f64 = b[r..].iter().zip(&v).map(|(p, q)| p * q).sum::<f64>() * 2.0 / vn;
            for (x, vv) in b[r..].iter_mut().zip(&v) {
                *x -= d * vv;
            }
        }
        r += 1;
    }
    // Back substitution on the independent columns.
    let mut z = vec![0.0; k];
    let ind: Vec<usize> = (0..k).filter(|&j| diag_ok[j]).collect();
    for (row, &j) in ind.iter().enumerate().rev() {
        let mut s = b[row];
        for &jj in ind.iter().skip(row + 1) {
            s -= a[jj][row] * z[jj];
        }
        z[j] = s / a[j][row];
    }
    z
}

// ---------------------------------------------------------------------------
// Suspension form finding
// ---------------------------------------------------------------------------

/// Funicular (parabolic for uniform load) shape of a main cable of span
/// `span` between supports at heights 0 and `dy`, under point loads
/// `(x, P)` (downward, N) and a uniform load `w` per horizontal length.
/// The horizontal force follows from the sag `sag` below the chord at
/// `x_control`.  Returns `(H, y(x) at each requested x)`.
///
/// # Errors
///
/// Non-positive span / sag, control point outside the span, or loads that
/// give no sag at the control point.
pub fn funicular_shape(
    span: f64,
    dy: f64,
    w: f64,
    loads: &[(f64, f64)],
    x_control: f64,
    sag: f64,
    xs: &[f64],
) -> Result<(f64, Vec<f64>), FemError> {
    if !(span > 0.0 && sag > 0.0 && (0.0..=span).contains(&x_control)) {
        return Err(FemError::InvalidInput(
            "span, sag must be > 0 and the control point inside the span".into(),
        ));
    }
    // Simple-beam moment of the loads.
    let moment = |x: f64| -> f64 {
        let mut m = 0.5 * w * x * (span - x);
        for &(a, p) in loads {
            m += if x <= a {
                p * (span - a) * x / span
            } else {
                p * a * (span - x) / span
            };
        }
        m
    };
    let mc = moment(x_control);
    if !(mc > 0.0) {
        return Err(FemError::InvalidInput(
            "loads produce no sag at the control point".into(),
        ));
    }
    let h = mc / sag;
    let ys = xs.iter().map(|&x| dy * x / span - moment(x) / h).collect();
    Ok((h, ys))
}

#[cfg(test)]
#[path = "frame3d_cable_tests.rs"]
mod tests;

#[path = "frame3d_ulf_lp.rs"]
mod ulf_lp;
pub use ulf_lp::{UlfObjective, solve_ulf};
