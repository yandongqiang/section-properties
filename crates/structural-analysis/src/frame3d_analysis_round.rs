//! Analysis round (2026-12): time-history (Newmark-β direct + modal
//! superposition), harmonic steady-state response and event-driven
//! lumped-hinge pushover for [`FrameModel3D`].
//!
//! # Methods and honest limits
//!
//! * **Direct integration** — Newmark-β on the reduced (free, independent)
//!   DOFs with a dense effective-stiffness Cholesky factorisation, so the
//!   free-DOF count is capped ([`MAX_DENSE_DOF`]); Rayleigh damping
//!   `C = α·M + β·K`.  Ground acceleration enters as `−M·r·a_g(t)` with the
//!   rigid-body influence vector `r`; a nodal force pattern scaled by a
//!   time function is the alternative excitation.  Linear only — material
//!   nonlinearity in time history is *not* modelled (partial).
//! * **Modal superposition** — per-mode SDOF Newmark integration with a
//!   uniform modal damping ratio ζ, reconstructed on all DOFs.
//! * **Harmonic** — modal steady state: complex modal amplitudes
//!   `q_i(ω) = Γ_i·A / (ω_i² − ω² + 2iζω_iω)` for ground-acceleration
//!   amplitude `A` (force-pattern amplitude likewise via `φ_iᵀp`).
//! * **Pushover** — displacement-controlled Newton iteration with
//!   lumped rotational hinge springs in series with every member end
//!   (augmented DOFs), bilinear backbone `(θ_y, M_y) → (θ_u, M_u)` then
//!   perfectly plastic; gravity preload, hinge sequence and capacity
//!   curve out.  Frame members only (shells/links/springs not carried,
//!   warned); no FEMA 356 hinge table is verified here (partial).

use super::dynamics::{MassInput, modal_analysis_with};
use super::{EigenOptions, FemError, FrameModel3D, FrameSolver3D};
use section_properties::fea::SparseMatrix;

/// Free-DOF cap of the dense direct-integration factorisation.
pub const MAX_DENSE_DOF: usize = 2400;
/// Step cap of one time-history run (memory guard for stored histories).
pub const MAX_STEPS: usize = 200_000;

// ---------------------------------------------------------------------------
// Dense helpers
// ---------------------------------------------------------------------------

fn dense(a: &SparseMatrix) -> Vec<Vec<f64>> {
    let (rp, cols, vals) = a.csr_data();
    let mut out = vec![vec![0.0; a.n]; a.n];
    for i in 0..a.n {
        for idx in rp[i]..rp[i + 1] {
            out[i][cols[idx]] += vals[idx];
        }
    }
    out
}

fn matvec(a: &[Vec<f64>], x: &[f64]) -> Vec<f64> {
    a.iter()
        .map(|row| row.iter().zip(x).map(|(v, x)| v * x).sum())
        .collect()
}

/// Cholesky factor `L` of a symmetric positive-definite dense matrix.
fn cholesky(a: &[Vec<f64>]) -> Result<Vec<Vec<f64>>, FemError> {
    let n = a.len();
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i][j];
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if !(s > 0.0) || !s.is_finite() {
                    return Err(FemError::InvalidModel(
                        "effective stiffness is not positive definite (mechanism or massless DOFs?)"
                            .into(),
                    ));
                }
                l[i][j] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    Ok(l)
}

fn chol_solve(l: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let n = l.len();
    let mut y = vec![0.0; n];
    for i in 0..n {
        let mut s = b[i];
        for k in 0..i {
            s -= l[i][k] * y[k];
        }
        y[i] = s / l[i][i];
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut s = y[i];
        for k in (i + 1)..n {
            s -= l[k][i] * x[k];
        }
        x[i] = s / l[i][i];
    }
    x
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

// ---------------------------------------------------------------------------
// Time history
// ---------------------------------------------------------------------------

/// Excitation of a time-history / harmonic run.
#[derive(Debug, Clone)]
pub enum ThExcitation {
    /// Ground acceleration `accel` (m/s²) along global direction `dir`
    /// (normalised internally), one value per time step.
    Ground { dir: [f64; 3], accel: Vec<f64> },
    /// Nodal force pattern (full 6-per-node vector, N / N·m) scaled by
    /// `scale`, one value per time step.
    Force { pattern: Vec<f64>, scale: Vec<f64> },
}

impl ThExcitation {
    /// Ground-acceleration vector at sample value `s` (PP2a: stored
    /// with the result so absolute acceleration can be recovered;
    /// zero for force excitation).
    pub(crate) fn ground_vector(&self, s: f64) -> [f64; 3] {
        match self {
            ThExcitation::Ground { dir, .. } => {
                let nrm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
                let d = if nrm > 0.0 {
                    [dir[0] / nrm, dir[1] / nrm, dir[2] / nrm]
                } else {
                    [1.0, 0.0, 0.0]
                };
                [d[0] * s, d[1] * s, d[2] * s]
            }
            ThExcitation::Force { .. } => [0.0; 3],
        }
    }

    fn series(&self) -> &[f64] {
        match self {
            ThExcitation::Ground { accel, .. } => accel,
            ThExcitation::Force { scale, .. } => scale,
        }
    }
}

/// Newmark-β / damping options.  Defaults: average acceleration
/// (γ = 1/2, β = 1/4, unconditionally stable, no numerical damping).
#[derive(Debug, Clone)]
pub struct TimeHistoryOptions {
    /// Time step (s).
    pub dt: f64,
    pub gamma: f64,
    pub beta: f64,
    /// Rayleigh coefficients `[α, β]` of `C = α·M + β·K` (direct method).
    pub rayleigh: [f64; 2],
    /// Modal damping ratio ζ (modal superposition / harmonic).
    pub zeta: f64,
    /// Initial displacement (full vector; empty = zero).
    pub initial_disp: Vec<f64>,
    /// Initial velocity (full vector; empty = zero).
    pub initial_vel: Vec<f64>,
}

impl Default for TimeHistoryOptions {
    fn default() -> Self {
        Self {
            dt: 0.01,
            gamma: 0.5,
            beta: 0.25,
            rayleigh: [0.0, 0.0],
            zeta: 0.05,
            initial_disp: Vec::new(),
            initial_vel: Vec::new(),
        }
    }
}

/// Rayleigh `[α, β]` giving damping ratio `zeta` at circular frequencies
/// `w1` and `w2`: α = 2ζω1ω2/(ω1+ω2), β = 2ζ/(ω1+ω2).
pub fn rayleigh_from_freqs(zeta: f64, w1: f64, w2: f64) -> [f64; 2] {
    let s = w1 + w2;
    if s <= 0.0 {
        return [0.0, 0.0];
    }
    [2.0 * zeta * w1 * w2 / s, 2.0 * zeta / s]
}

/// Stored histories of one time-history run (full 6-per-node vectors).
#[derive(Debug, Clone, Default)]
pub struct TimeHistoryResult {
    pub times: Vec<f64>,
    pub disp: Vec<Vec<f64>>,
    pub vel: Vec<Vec<f64>>,
    pub accel: Vec<Vec<f64>>,
    /// Base shear per global direction (N): `r_dᵀ·M·a_abs`.
    pub base_shear: Vec<[f64; 3]>,
    /// Ground-acceleration vector per sample (m/s², PP2a).  `accel`
    /// is **relative** acceleration; absolute acceleration of a
    /// translational DOF is `accel + ground_accel[dir]`.  Zero for
    /// force excitation.
    pub ground_accel: Vec<[f64; 3]>,
    /// Peak |displacement| over all DOFs and steps, and its time.
    pub peak_disp: f64,
    pub peak_time: f64,
}

fn check_options(opts: &TimeHistoryOptions, n_steps: usize) -> Result<(), FemError> {
    if !(opts.dt > 0.0) || !opts.dt.is_finite() {
        return Err(FemError::InvalidInput("time step dt must be > 0".into()));
    }
    if !(2..=MAX_STEPS).contains(&n_steps) {
        return Err(FemError::InvalidInput(format!(
            "time history needs 2..={MAX_STEPS} samples, got {n_steps}"
        )));
    }
    if !(opts.beta > 0.0) || !opts.gamma.is_finite() {
        return Err(FemError::InvalidInput(
            "Newmark beta must be > 0 and gamma finite".into(),
        ));
    }
    Ok(())
}

/// Reduced K, M and the free-DOF map of a model.
struct ReducedSystem {
    k: Vec<Vec<f64>>,
    m: Vec<Vec<f64>>,
    free: Vec<usize>,
    n_dof: usize,
    /// Influence vectors (full) for TX/TY/TZ.
    influence: [Vec<f64>; 3],
}

fn reduced_system(
    model: &FrameModel3D,
    mass: &MassInput,
) -> Result<(FrameSolver3D, ReducedSystem), FemError> {
    let solver = FrameSolver3D::from_model(model)?;
    let red = solver.reduced();
    if red.free.len() > MAX_DENSE_DOF {
        return Err(FemError::InvalidInput(format!(
            "direct integration is dense: {} free DOFs exceed the {MAX_DENSE_DOF} cap — use modal superposition",
            red.free.len()
        )));
    }
    let k = dense(&red.matrix(&solver.k_global_full()));
    let m_full = model.mass_matrix(mass)?;
    let m = dense(&red.matrix(&m_full));
    let infl = model.influence_vectors();
    Ok((
        solver,
        ReducedSystem {
            k,
            m,
            free: red.free.clone(),
            n_dof: model.n_dof(),
            influence: [infl[0].clone(), infl[1].clone(), infl[2].clone()],
        },
    ))
}

impl ReducedSystem {
    fn restrict(&self, full: &[f64]) -> Vec<f64> {
        self.free
            .iter()
            .map(|&g| full.get(g).copied().unwrap_or(0.0))
            .collect()
    }
    fn expand(&self, x: &[f64]) -> Vec<f64> {
        let mut u = vec![0.0; self.n_dof];
        for (fi, &g) in self.free.iter().enumerate() {
            u[g] = x[fi];
        }
        u
    }
}

/// Load vector (reduced) of the excitation at sample value `s`, plus the
/// ground-acceleration vector (reduced) for absolute-acceleration recovery.
fn excitation_load(sys: &ReducedSystem, exc: &ThExcitation, s: f64) -> (Vec<f64>, Vec<f64>) {
    match exc {
        ThExcitation::Ground { dir, .. } => {
            let nrm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
            let d = if nrm > 0.0 {
                [dir[0] / nrm, dir[1] / nrm, dir[2] / nrm]
            } else {
                [1.0, 0.0, 0.0]
            };
            let mut r_full = vec![0.0; sys.n_dof];
            for a in 0..3 {
                for (i, v) in sys.influence[a].iter().enumerate() {
                    r_full[i] += d[a] * v;
                }
            }
            let r = sys.restrict(&r_full);
            let mr = matvec(&sys.m, &r);
            (
                mr.iter().map(|v| -v * s).collect(),
                r.iter().map(|v| v * s).collect(),
            )
        }
        ThExcitation::Force { pattern, .. } => {
            let p = sys.restrict(pattern);
            (p.iter().map(|v| v * s).collect(), vec![0.0; sys.free.len()])
        }
    }
}

fn finish_result(
    sys: &ReducedSystem,
    dt: f64,
    disp_r: Vec<Vec<f64>>,
    vel_r: Vec<Vec<f64>>,
    accel_r: Vec<Vec<f64>>,
    ground_r: &[Vec<f64>],
    ground_accel: Vec<[f64; 3]>,
) -> TimeHistoryResult {
    let mut out = TimeHistoryResult::default();
    for (i, u) in disp_r.iter().enumerate() {
        out.times.push(i as f64 * dt);
        let full = sys.expand(u);
        for &v in &full {
            if v.abs() > out.peak_disp {
                out.peak_disp = v.abs();
                out.peak_time = i as f64 * dt;
            }
        }
        out.disp.push(full);
        out.vel.push(sys.expand(&vel_r[i]));
        out.accel.push(sys.expand(&accel_r[i]));
        // Base shear r_dᵀ M a_abs (a_abs = a_rel + ground).
        let a_abs: Vec<f64> = accel_r[i]
            .iter()
            .zip(&ground_r[i])
            .map(|(a, g)| a + g)
            .collect();
        let ma = matvec(&sys.m, &a_abs);
        let mut bs = [0.0; 3];
        for d in 0..3 {
            let r = sys.restrict(&sys.influence[d]);
            bs[d] = dot(&r, &ma);
        }
        out.base_shear.push(bs);
    }
    out.ground_accel = ground_accel;
    out
}

/// Direct Newmark-β integration of `M·ü + C·u̇ + K·u = f(t)` with
/// Rayleigh damping.  Linear; see module docs for limits.
///
/// # Errors
/// Invalid options, singular / oversized system, zero mass.
pub fn time_history_direct(
    model: &FrameModel3D,
    mass: &MassInput,
    exc: &ThExcitation,
    opts: &TimeHistoryOptions,
) -> Result<TimeHistoryResult, FemError> {
    let series = exc.series();
    check_options(opts, series.len())?;
    let (_solver, sys) = reduced_system(model, mass)?;
    let n = sys.free.len();
    if n == 0 {
        return Err(FemError::InvalidModel("no free DOFs".into()));
    }
    let (dt, gam, bet) = (opts.dt, opts.gamma, opts.beta);
    let [alpha, beta_r] = opts.rayleigh;
    // C = αM + βK; effective stiffness K̂ = K + a0·M + a1·C.
    let a0 = 1.0 / (bet * dt * dt);
    let a1 = gam / (bet * dt);
    let a2 = 1.0 / (bet * dt);
    let a3 = 1.0 / (2.0 * bet) - 1.0;
    let a4 = gam / bet - 1.0;
    let a5 = dt * (gam / (2.0 * bet) - 1.0);
    let a6 = dt * (1.0 - gam);
    let a7 = gam * dt;
    let mut k_hat = vec![vec![0.0; n]; n];
    let mut c_mat = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..n {
            c_mat[i][j] = alpha * sys.m[i][j] + beta_r * sys.k[i][j];
            k_hat[i][j] = sys.k[i][j] + a0 * sys.m[i][j] + a1 * c_mat[i][j];
        }
    }
    let l = cholesky(&k_hat)?;
    // Mass factorisation for the initial acceleration (M may be singular
    // for massless rotational DOFs: regularise with a tiny diagonal).
    let m_reg: Vec<Vec<f64>> = (0..n)
        .map(|i| {
            (0..n)
                .map(|j| {
                    sys.m[i][j]
                        + if i == j {
                            1e-12 * (1.0 + sys.m[i][i].abs())
                        } else {
                            0.0
                        }
                })
                .collect()
        })
        .collect();
    let l_m = cholesky(&m_reg)?;

    let mut u = sys.restrict(&opts.initial_disp);
    let mut v = sys.restrict(&opts.initial_vel);
    let (f0, g0) = excitation_load(&sys, exc, series[0]);
    let rhs0: Vec<f64> = (0..n)
        .map(|i| f0[i] - dot(&c_mat[i], &v) - dot(&sys.k[i], &u))
        .collect();
    let mut acc = chol_solve(&l_m, &rhs0);

    let mut disp_r = vec![u.clone()];
    let mut vel_r = vec![v.clone()];
    let mut accel_r = vec![acc.clone()];
    let mut ground_r = vec![g0];
    for &s in &series[1..] {
        let (f, g) = excitation_load(&sys, exc, s);
        // f̂ = f + M(a0 u + a2 v + a3 a) + C(a1 u + a4 v + a5 a)
        let mu: Vec<f64> = (0..n)
            .map(|i| a0 * u[i] + a2 * v[i] + a3 * acc[i])
            .collect();
        let cu: Vec<f64> = (0..n)
            .map(|i| a1 * u[i] + a4 * v[i] + a5 * acc[i])
            .collect();
        let mm = matvec(&sys.m, &mu);
        let cm = matvec(&c_mat, &cu);
        let f_hat: Vec<f64> = (0..n).map(|i| f[i] + mm[i] + cm[i]).collect();
        let u_new = chol_solve(&l, &f_hat);
        let acc_new: Vec<f64> = (0..n)
            .map(|i| a0 * (u_new[i] - u[i]) - a2 * v[i] - a3 * acc[i])
            .collect();
        let v_new: Vec<f64> = (0..n)
            .map(|i| v[i] + a6 * acc[i] + a7 * acc_new[i])
            .collect();
        u = u_new;
        v = v_new;
        acc = acc_new;
        disp_r.push(u.clone());
        vel_r.push(v.clone());
        accel_r.push(acc.clone());
        ground_r.push(g);
    }
    Ok(finish_result(
        &sys,
        dt,
        disp_r,
        vel_r,
        accel_r,
        &ground_r,
        series.iter().map(|&s| exc.ground_vector(s)).collect(),
    ))
}

/// Modal-superposition time history: `n_modes` modes, uniform modal
/// damping `opts.zeta`, per-mode SDOF Newmark integration (zero initial
/// conditions; initial displacement is projected modally).
///
/// # Errors
/// As [`time_history_direct`], plus eigen-solver failures.
pub fn time_history_modal(
    model: &FrameModel3D,
    mass: &MassInput,
    exc: &ThExcitation,
    n_modes: usize,
    opts: &TimeHistoryOptions,
) -> Result<TimeHistoryResult, FemError> {
    let series = exc.series();
    check_options(opts, series.len())?;
    let (solver, sys) = reduced_system(model, mass)?;
    let modal = modal_analysis_with(&solver, mass, n_modes.max(1), EigenOptions::default())?;
    let n = sys.free.len();
    let (dt, gam, bet) = (opts.dt, opts.gamma, opts.beta);
    // Modal load factor per mode: ground −Γ_d, force φᵀp.
    let shapes_r: Vec<Vec<f64>> = modal.shapes.iter().map(|s| sys.restrict(s)).collect();
    let load_factor: Vec<f64> = match exc {
        ThExcitation::Ground { dir, .. } => {
            let nrm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2])
                .sqrt()
                .max(1e-300);
            modal
                .participation
                .iter()
                .map(|p| -(p[0] * dir[0] + p[1] * dir[1] + p[2] * dir[2]) / nrm)
                .collect()
        }
        ThExcitation::Force { pattern, .. } => {
            let p = sys.restrict(pattern);
            shapes_r.iter().map(|phi| dot(phi, &p)).collect()
        }
    };
    let u0 = sys.restrict(&opts.initial_disp);
    let v0 = sys.restrict(&opts.initial_vel);
    let mut disp_r = vec![vec![0.0; n]; series.len()];
    let mut vel_r = vec![vec![0.0; n]; series.len()];
    let mut accel_r = vec![vec![0.0; n]; series.len()];
    for (mi, &w) in modal.omega.iter().enumerate() {
        if w <= 0.0 {
            continue;
        }
        let phi = &shapes_r[mi];
        // Modal initial conditions q0 = φᵀM u0 (mass-normalised shapes).
        let mu0 = matvec(&sys.m, &u0);
        let mv0 = matvec(&sys.m, &v0);
        let mut q = dot(phi, &mu0);
        let mut qd = dot(phi, &mv0);
        let c = 2.0 * opts.zeta * w;
        let k = w * w;
        let lf = load_factor[mi];
        let mut qdd = lf * series[0] - c * qd - k * q;
        let k_hat = k + 1.0 / (bet * dt * dt) + gam * c / (bet * dt);
        for (step, &s) in series.iter().enumerate() {
            if step > 0 {
                let f_hat = lf * s
                    + (q / (bet * dt * dt) + qd / (bet * dt) + qdd * (1.0 / (2.0 * bet) - 1.0))
                    + c * (gam * q / (bet * dt)
                        + qd * (gam / bet - 1.0)
                        + qdd * dt * (gam / (2.0 * bet) - 1.0));
                let q_new = f_hat / k_hat;
                let qdd_new = (q_new - q) / (bet * dt * dt)
                    - qd / (bet * dt)
                    - qdd * (1.0 / (2.0 * bet) - 1.0);
                qd += dt * (1.0 - gam) * qdd + gam * dt * qdd_new;
                q = q_new;
                qdd = qdd_new;
            }
            for i in 0..n {
                disp_r[step][i] += phi[i] * q;
                vel_r[step][i] += phi[i] * qd;
                accel_r[step][i] += phi[i] * qdd;
            }
        }
    }
    let ground_r: Vec<Vec<f64>> = series
        .iter()
        .map(|&s| excitation_load(&sys, exc, s).1)
        .collect();
    Ok(finish_result(
        &sys,
        dt,
        disp_r,
        vel_r,
        accel_r,
        &ground_r,
        series.iter().map(|&s| exc.ground_vector(s)).collect(),
    ))
}

// ---------------------------------------------------------------------------
// Harmonic response
// ---------------------------------------------------------------------------

/// Steady-state harmonic result: per frequency, full-DOF displacement
/// amplitude and phase (rad, response lagging the excitation).
#[derive(Debug, Clone, Default)]
pub struct HarmonicResult {
    pub freqs_hz: Vec<f64>,
    pub amplitude: Vec<Vec<f64>>,
    pub phase: Vec<Vec<f64>>,
    /// Peak amplitude over all DOFs per frequency.
    pub peak: Vec<f64>,
    /// Resonance frequencies (Hz): local maxima of `peak`.
    pub resonances_hz: Vec<f64>,
}

/// Modal steady-state harmonic sweep.  `exc` carries the amplitude:
/// ground acceleration amplitude (m/s²) or force-pattern amplitude
/// (the first series value is the amplitude).
///
/// # Errors
/// Invalid frequencies, eigen failures.
pub fn harmonic_response(
    model: &FrameModel3D,
    mass: &MassInput,
    exc: &ThExcitation,
    freqs_hz: &[f64],
    n_modes: usize,
    zeta: f64,
) -> Result<HarmonicResult, FemError> {
    if freqs_hz.is_empty() || freqs_hz.iter().any(|f| !f.is_finite() || *f < 0.0) {
        return Err(FemError::InvalidInput(
            "harmonic frequencies must be finite and ≥ 0".into(),
        ));
    }
    if !(zeta > 0.0 && zeta < 1.0) {
        return Err(FemError::InvalidInput(
            "harmonic damping ratio zeta must be in (0, 1)".into(),
        ));
    }
    let amp = exc.series().first().copied().unwrap_or(1.0);
    let (solver, sys) = reduced_system(model, mass)?;
    let modal = modal_analysis_with(&solver, mass, n_modes.max(1), EigenOptions::default())?;
    let shapes_r: Vec<Vec<f64>> = modal.shapes.iter().map(|s| sys.restrict(s)).collect();
    let load_factor: Vec<f64> = match exc {
        ThExcitation::Ground { dir, .. } => {
            let nrm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2])
                .sqrt()
                .max(1e-300);
            modal
                .participation
                .iter()
                .map(|p| -(p[0] * dir[0] + p[1] * dir[1] + p[2] * dir[2]) / nrm * amp)
                .collect()
        }
        ThExcitation::Force { pattern, .. } => {
            let p = sys.restrict(pattern);
            shapes_r.iter().map(|phi| dot(phi, &p) * amp).collect()
        }
    };
    let n = sys.free.len();
    let mut out = HarmonicResult {
        freqs_hz: freqs_hz.to_vec(),
        ..Default::default()
    };
    for &f in freqs_hz {
        let w = 2.0 * std::f64::consts::PI * f;
        let mut re = vec![0.0; n];
        let mut im = vec![0.0; n];
        for (mi, &wi) in modal.omega.iter().enumerate() {
            if wi <= 0.0 {
                continue;
            }
            // q = lf / (wi² − w² + 2iζ·wi·w)
            let (dr, di) = (wi * wi - w * w, 2.0 * zeta * wi * w);
            let den = dr * dr + di * di;
            if den <= 0.0 {
                continue;
            }
            let (qr, qi) = (load_factor[mi] * dr / den, -load_factor[mi] * di / den);
            for i in 0..n {
                re[i] += shapes_r[mi][i] * qr;
                im[i] += shapes_r[mi][i] * qi;
            }
        }
        let amp_r: Vec<f64> = (0..n)
            .map(|i| (re[i] * re[i] + im[i] * im[i]).sqrt())
            .collect();
        let phase_r: Vec<f64> = (0..n).map(|i| (-im[i]).atan2(re[i])).collect();
        out.peak.push(amp_r.iter().copied().fold(0.0, f64::max));
        out.amplitude.push(sys.expand(&amp_r));
        out.phase.push(sys.expand(&phase_r));
    }
    for i in 1..out.peak.len().saturating_sub(1) {
        if out.peak[i] >= out.peak[i - 1] && out.peak[i] >= out.peak[i + 1] && out.peak[i] > 0.0 {
            out.resonances_hz.push(out.freqs_hz[i]);
        }
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// Pushover
// ---------------------------------------------------------------------------

/// One formed plastic hinge.
#[derive(Debug, Clone)]
pub struct HingeEvent {
    pub member: usize,
    /// 0 = i end, 1 = j end.
    pub end: usize,
    /// Local bending axis: 1 = y, 2 = z.
    pub axis: usize,
    /// Load factor λ at formation.
    pub lambda: f64,
    /// Control displacement (m) at formation.
    pub control_disp: f64,
    /// Yield moment reached (N·m).
    pub moment: f64,
}

/// Pushover input.  `pattern` is the lateral nodal-force pattern (full
/// vector); λ scales it.  `gravity` is a constant preload pattern.
/// Hinges are rotational springs in series with every member end
/// (both bending axes) with a bilinear backbone: elastic stiffness
/// `M_y/θ_y`, yield at `(θ_y, M_y)`, hardening to `(θ_u, M_u)`, then
/// perfectly plastic.  Defaults are labelled partial in the GUI — no
/// FEMA 356 hinge table is verified here.
#[derive(Debug, Clone)]
pub struct PushoverOptions {
    pub pattern: Vec<f64>,
    pub gravity: Vec<f64>,
    /// Global DOF index (6·node + component) of the control displacement.
    pub control_dof: usize,
    /// Target control displacement (m, sign follows the pattern).
    pub target_disp: f64,
    /// Yield moment per member (N·m); empty = `yield_moment` for all.
    pub yield_moments: Vec<f64>,
    pub yield_moment: f64,
    /// Ultimate moment (N·m); 0 = 1.1·M_y.
    pub ultimate_moment: f64,
    /// Yield rotation θ_y (rad) of the hinge spring.
    pub theta_y: f64,
    /// Ultimate rotation θ_u (rad).
    pub theta_u: f64,
    /// Displacement increments to the target.
    pub steps: usize,
}

impl Default for PushoverOptions {
    fn default() -> Self {
        Self {
            pattern: Vec::new(),
            gravity: Vec::new(),
            control_dof: 0,
            target_disp: 0.1,
            yield_moments: Vec::new(),
            yield_moment: 1.0e5,
            ultimate_moment: 0.0,
            theta_y: 0.005,
            theta_u: 0.02,
            steps: 50,
        }
    }
}

/// Pushover capacity curve and hinge sequence.
#[derive(Debug, Clone, Default)]
pub struct PushoverResult {
    /// `(control displacement m, base shear N)` points.
    pub curve: Vec<[f64; 2]>,
    /// Full displacement vector (length `n_dof`, global DOF order) of
    /// every curve point, aligned with [`curve`](Self::curve): the
    /// initial zero vector, then each converged step (restrained DOFs
    /// carry their prescribed value).  For deformation animation.
    pub displacements: Vec<Vec<f64>>,
    pub hinges: Vec<HingeEvent>,
    /// True when Newton failed / the tangent went singular (mechanism)
    /// before the target displacement.
    pub mechanism: bool,
    /// Peak |base shear| on the curve (N).
    pub peak_shear: f64,
    /// Final control displacement reached (m).
    pub final_disp: f64,
    pub warnings: Vec<String>,
}

/// Dense Gaussian elimination with partial pivoting.
fn gauss_solve(a: &mut [Vec<f64>], b: &mut [f64]) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let piv = (col..n).max_by(|&i, &j| {
            a[i][col]
                .abs()
                .partial_cmp(&a[j][col].abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        })?;
        if a[piv][col].abs() < 1e-300 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for row in (col + 1)..n {
            let f = a[row][col] / a[col][col];
            if f != 0.0 {
                for k in col..n {
                    a[row][k] -= f * a[col][k];
                }
                b[row] -= f * b[col];
            }
        }
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut s = b[i];
        for k in (i + 1)..n {
            s -= a[i][k] * x[k];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

struct Hinge {
    member: usize,
    end: usize,
    axis: usize,
    node: usize,
    /// Local axis row (direction cosines) for the node rotation.
    row: [f64; 3],
    /// Augmented DOF index of the element-end rotation.
    aug: usize,
    my: f64,
    mu: f64,
    theta_y: f64,
    theta_u: f64,
    yielded: bool,
}

impl Hinge {
    /// Backbone moment and tangent stiffness at spring rotation `theta`.
    fn backbone(&self, theta: f64) -> (f64, f64) {
        let kh = self.my / self.theta_y;
        let a = theta.abs();
        let s = theta.signum();
        if a <= self.theta_y {
            (kh * theta, kh)
        } else if a <= self.theta_u {
            let hard = if self.theta_u > self.theta_y {
                ((self.mu - self.my) / (self.theta_u - self.theta_y)).max(0.0)
            } else {
                0.0
            };
            // Tiny residual tangent (1e-7·kh) regularises the Newton
            // system once every spring at a node has yielded; it does
            // not measurably change the capacity curve.
            (
                s * (self.my + hard * (a - self.theta_y)),
                hard.max(kh * 1e-7),
            )
        } else {
            (s * self.mu, kh * 1e-7)
        }
    }
}

/// Displacement-controlled lumped-hinge pushover (see module docs).
/// Frame members only: shells, links and node springs of the model are
/// not carried into the tangent (reported as a warning); member loads
/// other than the two nodal patterns are ignored.
///
/// # Errors
/// Invalid options or a singular elastic tangent.
pub fn pushover(model: &FrameModel3D, opts: &PushoverOptions) -> Result<PushoverResult, FemError> {
    if opts.pattern.iter().all(|v| *v == 0.0) {
        return Err(FemError::InvalidInput(
            "pushover load pattern is zero".into(),
        ));
    }
    if opts.control_dof >= model.n_dof() {
        return Err(FemError::InvalidInput(
            "pushover control DOF out of range".into(),
        ));
    }
    if !(opts.theta_y > 0.0) || !(opts.theta_u >= opts.theta_y) || opts.steps == 0 {
        return Err(FemError::InvalidInput(
            "pushover needs 0 < θy ≤ θu and steps ≥ 1".into(),
        ));
    }
    let yield_of = |mi: usize| -> f64 {
        opts.yield_moments
            .get(mi)
            .copied()
            .filter(|v| *v > 0.0)
            .unwrap_or(opts.yield_moment)
    };
    if !(yield_of(0) > 0.0) {
        return Err(FemError::InvalidInput(
            "pushover yield moment must be > 0".into(),
        ));
    }
    let mut result = PushoverResult::default();
    if !model.shells.is_empty() || !model.links.is_empty() || !model.springs.is_empty() {
        result.warnings.push(
            "pushover tangent carries frame members only — shells/links/springs ignored (partial)"
                .into(),
        );
    }
    if !model.node_axes.is_empty() {
        result
            .warnings
            .push("pushover ignores node local axes (partial)".into());
    }
    let n_dof = model.n_dof();
    // Hinges at every member end / bending axis not already released.
    let mut hinges: Vec<Hinge> = Vec::new();
    let mut hinge_aug: Vec<[Option<usize>; 4]> = vec![[None; 4]; model.n_members()];
    for (mi, m) in model.members.iter().enumerate() {
        let pi = model.nodes[m.node_i].coords();
        let pj = model.nodes[m.node_j].coords();
        let axes = m.local_axes(pi, pj)?;
        let rel = m.releases().array();
        for end in 0..2 {
            for axis in 1..=2usize {
                if rel[end * 3 + axis] {
                    continue;
                }
                let aug = n_dof + hinges.len();
                hinge_aug[mi][end * 2 + (axis - 1)] = Some(aug);
                let my = yield_of(mi);
                hinges.push(Hinge {
                    member: mi,
                    end,
                    axis,
                    node: if end == 0 { m.node_i } else { m.node_j },
                    row: [axes.0, axes.1, axes.2][axis],
                    aug,
                    my,
                    mu: if opts.ultimate_moment > 0.0 {
                        opts.ultimate_moment.max(my)
                    } else {
                        1.1 * my
                    },
                    theta_y: opts.theta_y,
                    theta_u: opts.theta_u,
                    yielded: false,
                });
            }
        }
    }
    let n_aug = n_dof + hinges.len();
    if n_aug > MAX_DENSE_DOF {
        return Err(FemError::InvalidInput(format!(
            "pushover is dense: {n_aug} DOFs exceed the {MAX_DENSE_DOF} cap"
        )));
    }
    // Elastic augmented stiffness: element local stiffness with the
    // hinged end rotations mapped to their augmented DOFs.
    let mut k_el = vec![vec![0.0; n_aug]; n_aug];
    for (mi, m) in model.members.iter().enumerate() {
        let pi = model.nodes[m.node_i].coords();
        let pj = model.nodes[m.node_j].coords();
        let k_loc = m.stiffness_with_releases(pi, pj)?;
        let t = m.transformation_matrix(pi, pj)?;
        // Local DOF → list of (augmented DOF, coefficient): normally the
        // transformation row over global DOFs; a hinged rotation is the
        // augmented DOF itself.
        let nodes = [m.node_i, m.node_j];
        let mut map: [Vec<(usize, f64)>; 12] = Default::default();
        for end in 0..2 {
            for comp in 0..6 {
                let ld = end * 6 + comp;
                let hinge = if comp >= 4 {
                    hinge_aug[mi][end * 2 + (comp - 4)]
                } else {
                    None
                };
                if let Some(aug) = hinge {
                    map[ld] = vec![(aug, 1.0)];
                } else {
                    // T row ld over the element global DOFs.
                    let mut v = Vec::new();
                    for end2 in 0..2 {
                        for comp2 in 0..6 {
                            let c = t[ld][end2 * 6 + comp2];
                            if c != 0.0 {
                                v.push((6 * nodes[end2] + comp2, c));
                            }
                        }
                    }
                    map[ld] = v;
                }
            }
        }
        for a in 0..12 {
            for b in 0..12 {
                if k_loc[a][b] == 0.0 {
                    continue;
                }
                for &(ga, ca) in &map[a] {
                    for &(gb, cb) in &map[b] {
                        k_el[ga][gb] += ca * k_loc[a][b] * cb;
                    }
                }
            }
        }
    }
    // Free DOFs: not fixed, plus all augmented hinge DOFs.
    let mut fixed = vec![false; n_aug];
    for &(node, dof, _) in &model.fixed_dofs {
        fixed[6 * node + dof] = true;
    }
    if fixed[opts.control_dof] {
        return Err(FemError::InvalidInput(
            "pushover control DOF is restrained".into(),
        ));
    }
    let free: Vec<usize> = (0..n_aug).filter(|&i| !fixed[i]).collect();
    let mut g2f = vec![None; n_aug];
    for (fi, &g) in free.iter().enumerate() {
        g2f[g] = Some(fi);
    }
    let nf = free.len();
    let k_free: Vec<Vec<f64>> = free
        .iter()
        .map(|&i| free.iter().map(|&j| k_el[i][j]).collect())
        .collect();
    let restrict = |full: &[f64]| -> Vec<f64> {
        free.iter()
            .map(|&g| full.get(g).copied().unwrap_or(0.0))
            .collect()
    };
    let pattern = restrict(&opts.pattern);
    let gravity = restrict(&opts.gravity);
    let control_f = g2f[opts.control_dof].unwrap();
    let comp = opts.control_dof % 6;
    let pattern_shear: f64 = (0..model.n_nodes())
        .map(|n| opts.pattern.get(6 * n + comp).copied().unwrap_or(0.0))
        .sum();

    // Hinge spring kinematics in free-DOF space: θ = aᵀu with
    // a = row over node rotations − e_aug.
    let hinge_vec: Vec<Vec<(usize, f64)>> = hinges
        .iter()
        .map(|h| {
            let mut v: Vec<(usize, f64)> = Vec::new();
            for d in 0..3 {
                if h.row[d] != 0.0 {
                    if let Some(fi) = g2f[6 * h.node + 3 + d] {
                        v.push((fi, h.row[d]));
                    }
                }
            }
            if let Some(fi) = g2f[h.aug] {
                v.push((fi, -1.0));
            }
            v
        })
        .collect();

    let residual = |u: &[f64], lambda: f64, hinges: &[Hinge]| -> Vec<f64> {
        let mut r = matvec(&k_free, u);
        for i in 0..nf {
            r[i] -= gravity[i] + lambda * pattern[i];
        }
        for (h, a) in hinges.iter().zip(&hinge_vec) {
            let theta: f64 = a.iter().map(|&(fi, c)| c * u[fi]).sum();
            let (moment, _) = h.backbone(theta);
            for &(fi, c) in a {
                r[fi] += c * moment;
            }
        }
        r
    };

    let mut u = vec![0.0; nf];
    let mut lambda = 0.0f64;
    result.curve.push([0.0, 0.0]);
    result.displacements.push(vec![0.0; n_dof]);
    // Adaptive sub-stepping: a failed increment is halved (hinge kinks
    // and the post-collapse plateau need smaller steps than the elastic
    // range).
    let mut pending: Vec<f64> = (1..=opts.steps)
        .rev()
        .map(|step| opts.target_disp * step as f64 / opts.steps as f64)
        .collect();
    'steps: while let Some(target) = pending.pop() {
        let saved_u = u.clone();
        let saved_lambda = lambda;
        let mut converged = false;
        for _iter in 0..60 {
            let r = residual(&u, lambda, &hinges);
            let err = (u[control_f] - target).abs();
            let rnorm = r.iter().map(|v| v * v).sum::<f64>().sqrt();
            let scale = 1.0
                + gravity.iter().map(|v| v.abs()).sum::<f64>()
                + lambda.abs() * pattern.iter().map(|v| v.abs()).sum::<f64>();
            if err < 1e-12 && rnorm < 1e-8 * scale {
                converged = true;
                break;
            }
            // Tangent + displacement-control border.
            let mut a_mat = vec![vec![0.0; nf + 1]; nf + 1];
            for i in 0..nf {
                a_mat[i][..nf].copy_from_slice(&k_free[i]);
                a_mat[i][nf] = -pattern[i];
            }
            for (h, a) in hinges.iter().zip(&hinge_vec) {
                let theta: f64 = a.iter().map(|&(fi, c)| c * u[fi]).sum();
                let (_, kt) = h.backbone(theta);
                for &(fi, ci) in a {
                    for &(fj, cj) in a {
                        a_mat[fi][fj] += kt * ci * cj;
                    }
                }
            }
            a_mat[nf][control_f] = 1.0;
            let mut b: Vec<f64> = r.iter().map(|v| -v).collect();
            b.push(target - u[control_f]);
            let Some(dx) = gauss_solve(&mut a_mat, &mut b) else {
                break;
            };
            if dx.iter().any(|v| !v.is_finite()) {
                break;
            }
            // Backtracking line search on the residual norm (the hinge
            // backbone kink otherwise makes Newton oscillate).
            let merit = |u: &[f64], lambda: f64| -> f64 {
                let r = residual(u, lambda, &hinges);
                r.iter().map(|v| v * v).sum::<f64>().sqrt() + 1.0e6 * (u[control_f] - target).abs()
            };
            let m0 = merit(&u, lambda);
            let mut step_scale = 1.0;
            loop {
                let u_try: Vec<f64> = (0..nf).map(|i| u[i] + step_scale * dx[i]).collect();
                let l_try = lambda + step_scale * dx[nf];
                if merit(&u_try, l_try) <= m0 || step_scale < 1e-4 {
                    u = u_try;
                    lambda = l_try;
                    break;
                }
                step_scale *= 0.5;
            }
        }
        if !converged {
            let from = saved_u[control_f];
            if (target - from).abs() > (opts.target_disp / opts.steps as f64).abs() * 1e-4
                && pending.len() < 100_000
            {
                u = saved_u;
                lambda = saved_lambda;
                pending.push(target);
                pending.push(0.5 * (from + target));
                continue 'steps;
            }
            result.mechanism = true;
            result.warnings.push(format!(
                "pushover stopped at displacement {from:.6} m (mechanism or no convergence)"
            ));
            break 'steps;
        }
        let disp = u[control_f];
        let shear = lambda * pattern_shear;
        result.curve.push([disp, shear]);
        // Full displacement snapshot aligned with the curve point.
        let mut full = vec![0.0; n_dof];
        for &(node, dof, value) in &model.fixed_dofs {
            full[6 * node + dof] = value;
        }
        for (fi, &g) in free.iter().enumerate() {
            if g < n_dof {
                full[g] = u[fi];
            }
        }
        result.displacements.push(full);
        result.peak_shear = result.peak_shear.max(shear.abs());
        result.final_disp = disp;
        for (h, a) in hinges.iter_mut().zip(&hinge_vec) {
            let theta: f64 = a.iter().map(|&(fi, c)| c * u[fi]).sum();
            if !h.yielded && theta.abs() >= h.theta_y {
                h.yielded = true;
                result.hinges.push(HingeEvent {
                    member: h.member,
                    end: h.end,
                    axis: h.axis,
                    lambda,
                    control_disp: disp,
                    moment: h.my,
                });
            }
            if theta.abs() > h.theta_u && !result.warnings.iter().any(|w| w.contains("θu")) {
                result.warnings.push(format!(
                    "hinge rotation exceeds θu = {} rad (member {}, end {})",
                    h.theta_u, h.member, h.end
                ));
            }
        }
    }
    Ok(result)
}

/// Capacity-spectrum conversion (ATC-40 style): curve `(Δ, V)` →
/// `(Sd, Sa)` with `Sd = Δ/(Γ·φ_roof)`, `Sa = V/(α·W)` (Sa in g when
/// `weight` is in N and the result is divided by g by the caller).
pub fn capacity_spectrum(
    curve: &[[f64; 2]],
    gamma_phi_roof: f64,
    alpha_weight: f64,
) -> Vec<[f64; 2]> {
    if gamma_phi_roof == 0.0 || alpha_weight == 0.0 {
        return Vec::new();
    }
    curve
        .iter()
        .map(|p| [p[0] / gamma_phi_roof, p[1] / alpha_weight])
        .collect()
}

/// Performance point: first intersection of the capacity spectrum with a
/// demand spectrum given as `(Sd, Sa)` points (both ascending in Sd).
/// Returns `(Sd, Sa)` or `None` when they do not cross.
pub fn performance_point(capacity: &[[f64; 2]], demand: &[[f64; 2]]) -> Option<[f64; 2]> {
    let interp = |pts: &[[f64; 2]], x: f64| -> Option<f64> {
        if pts.is_empty() || x < pts[0][0] || x > pts[pts.len() - 1][0] {
            return None;
        }
        for w in pts.windows(2) {
            if x >= w[0][0] && x <= w[1][0] {
                let t = if w[1][0] > w[0][0] {
                    (x - w[0][0]) / (w[1][0] - w[0][0])
                } else {
                    0.0
                };
                return Some(w[0][1] + t * (w[1][1] - w[0][1]));
            }
        }
        pts.last().map(|p| p[1])
    };
    // Scan the union of abscissae for a sign change of capacity − demand.
    let mut xs: Vec<f64> = capacity.iter().chain(demand).map(|p| p[0]).collect();
    xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    xs.dedup();
    let mut prev: Option<(f64, f64)> = None;
    for x in xs {
        let (Some(c), Some(d)) = (interp(capacity, x), interp(demand, x)) else {
            continue;
        };
        let diff = c - d;
        if diff == 0.0 {
            return Some([x, c]);
        }
        if let Some((px, pd)) = prev {
            if pd.signum() != diff.signum() {
                let t = pd / (pd - diff);
                let x_star = px + t * (x - px);
                if let Some(c) = interp(capacity, x_star) {
                    return Some([x_star, c]);
                }
            }
        }
        prev = Some((x, diff));
    }
    None
}

#[cfg(test)]
#[path = "frame3d_analysis_round_tests.rs"]
mod tests;
