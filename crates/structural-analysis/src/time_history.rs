//! **Time-history** (transient dynamic) analysis for 3-D frames.
//!
//! Solves the equation of motion
//!
//! ```text
//! M ü + C u̇ + K u = −M I ü_g(t)
//! ```
//!
//! by **Newmark-β direct integration**, where:
//!
//! - `M` — lumped mass matrix (diagonal, translational only)
//! - `C = α_R M + β_R K` — Rayleigh damping
//! - `K` — elastic stiffness (with boundary conditions)
//! - `I` — influence vector (1 for DOFs in the ground-motion direction)
//! - `ü_g(t)` — ground acceleration time history
//!
//! Rotational DOFs carry no mass and are removed by **static condensation**
//! (Guyan reduction), exactly as in [`modal`](crate::modal).
//!
//! ## Newmark-β parameters
//!
//! | β | γ | Method | Stability |
//! |---|---|--------|-----------|
//! | 1/4 | 1/2 | Constant acceleration | Unconditionally stable |
//! | 1/6 | 1/2 | Linear acceleration | Stable for dt/T ≤ 0.551 |
//! | 0 | 1/2 | Central difference | Stable for dt/T ≤ 1/√π |
//!
//! The defaults (β = 1/4, γ = 1/2) are unconditionally stable and
//! second-order accurate with no numerical damping.

use crate::beam_fem::FemError;
use crate::frame3d::FrameModel3D;
use crate::modal::assemble_lumped_mass;
use section_properties::fea::SparseMatrix;

// ---------------------------------------------------------------------------
// Ground motion
// ---------------------------------------------------------------------------

/// Ground acceleration time history for a single excitation direction.
#[derive(Debug, Clone)]
pub struct GroundMotion {
    /// Time points (s), monotonically increasing.
    pub times: Vec<f64>,
    /// Ground acceleration (m/s²) at each time point.
    pub accelerations: Vec<f64>,
    /// Excitation direction: 0 = X, 1 = Y, 2 = Z.
    pub direction: usize,
}

impl GroundMotion {
    /// Create a ground motion from raw data.
    pub fn new(times: Vec<f64>, accelerations: Vec<f64>, direction: usize) -> Self {
        Self {
            times,
            accelerations,
            direction,
        }
    }

    /// Built-in synthetic ground motion resembling a moderate earthquake.
    ///
    /// Uses a modulated multi-frequency sinusoid with a ramp-up and
    /// exponential decay envelope.  The result is deterministic (no RNG).
    ///
    /// - `pga` — peak ground acceleration (m/s²)
    /// - `dt` — time step (s)
    /// - `total_time` — duration (s)
    /// - `dominant_freq` — dominant frequency (Hz)
    /// - `direction` — 0 = X, 1 = Y, 2 = Z
    pub fn synthetic(
        pga: f64,
        dt: f64,
        total_time: f64,
        dominant_freq: f64,
        direction: usize,
    ) -> Self {
        let n_steps = (total_time / dt).ceil() as usize;
        let mut times = Vec::with_capacity(n_steps + 1);
        let mut accels = Vec::with_capacity(n_steps + 1);
        let omega = 2.0 * std::f64::consts::PI * dominant_freq;
        let tau = total_time / 4.0;

        for i in 0..=n_steps {
            let t = i as f64 * dt;
            let ramp = 1.0 - (-t / (tau * 0.15)).exp();
            let decay = (-t / tau).exp();
            let envelope = ramp * decay;
            let ag = pga
                * envelope
                * (0.60 * (omega * t).sin()
                    + 0.30 * (2.0 * omega * t + 0.5).sin()
                    + 0.10 * (3.0 * omega * t + 1.2).sin());
            times.push(t);
            accels.push(ag);
        }
        Self {
            times,
            accelerations: accels,
            direction,
        }
    }

    /// Number of time points.
    pub fn n_points(&self) -> usize {
        self.times.len()
    }

    /// Peak ground acceleration (absolute value).
    pub fn pga(&self) -> f64 {
        self.accelerations
            .iter()
            .map(|a| a.abs())
            .fold(0.0_f64, f64::max)
    }

    /// Linearly interpolate the ground acceleration at time `t`.
    fn interpolate(&self, t: f64) -> f64 {
        if self.times.is_empty() {
            return 0.0;
        }
        if t <= self.times[0] {
            return self.accelerations[0];
        }
        if t >= *self.times.last().unwrap() {
            return *self.accelerations.last().unwrap();
        }
        let idx = self
            .times
            .partition_point(|&tk| tk < t)
            .saturating_sub(1);
        let t0 = self.times[idx];
        let t1 = self.times[idx + 1];
        let a0 = self.accelerations[idx];
        let a1 = self.accelerations[idx + 1];
        if t1 > t0 {
            a0 + (a1 - a0) * (t - t0) / (t1 - t0)
        } else {
            a0
        }
    }
}

// ---------------------------------------------------------------------------
// Rayleigh damping
// ---------------------------------------------------------------------------

/// Rayleigh damping model: `C = α M + β K`.
#[derive(Debug, Clone, Copy)]
pub struct RayleighDamping {
    /// Mass-proportional coefficient α.
    pub alpha: f64,
    /// Stiffness-proportional coefficient β.
    pub beta: f64,
}

impl RayleighDamping {
    /// No damping.
    pub const NONE: Self = Self {
        alpha: 0.0,
        beta: 0.0,
    };

    /// Compute α and β from two modal frequencies and damping ratios.
    ///
    /// Solves the 2×2 system:
    /// ```text
    /// ζ₁ = α/(2ω₁) + βω₁/2
    /// ζ₂ = α/(2ω₂) + βω₂/2
    /// ```
    ///
    /// where `omega1`, `omega2` are **circular** frequencies (rad/s) and
    /// `zeta1`, `zeta2` are damping ratios (e.g. 0.05 for 5 %).
    pub fn from_two_modes(
        omega1: f64,
        zeta1: f64,
        omega2: f64,
        zeta2: f64,
    ) -> Result<Self, FemError> {
        if omega1 <= 0.0 || omega2 <= 0.0 || (omega1 - omega2).abs() < 1e-12 {
            return Err(FemError::InvalidInput(
                "two distinct positive frequencies are required for Rayleigh damping".to_string(),
            ));
        }
        let w1sq = omega1 * omega1;
        let w2sq = omega2 * omega2;
        let alpha = 2.0 * omega1 * omega2 * (zeta2 * omega1 - zeta1 * omega2) / (w1sq - w2sq);
        let beta = 2.0 * (zeta1 * omega1 - zeta2 * omega2) / (w1sq - w2sq);
        Ok(Self { alpha, beta })
    }
}

impl Default for RayleighDamping {
    fn default() -> Self {
        Self::NONE
    }
}

// ---------------------------------------------------------------------------
// Result
// ---------------------------------------------------------------------------

/// Result of a time-history analysis.
///
/// Stores the full nodal displacement time history (3 translational DOFs per
/// node at each step), plus peak values for quick inspection.
#[derive(Debug, Clone)]
pub struct TimeHistoryResult {
    /// Time at each step (s).
    pub times: Vec<f64>,
    /// Nodal displacements `[n_steps][n_nodes][3]` (ux, uy, uz in m).
    pub nodal_displacements: Vec<Vec<[f64; 3]>>,
    /// Peak absolute displacement per node `[n_nodes][3]`.
    pub peak_displacement: Vec<[f64; 3]>,
    /// Time step used (s).
    pub dt: f64,
    /// Total duration (s).
    pub total_time: f64,
    /// Number of nodes.
    pub n_nodes: usize,
    /// Number of time steps.
    pub n_steps: usize,
    /// Excitation direction (0=X, 1=Y, 2=Z).
    pub direction: usize,
    /// Peak ground acceleration (m/s²).
    pub pga: f64,
    /// Rayleigh damping coefficients used.
    pub damping: RayleighDamping,
    /// Newmark-β used.
    pub beta: f64,
    /// Newmark-γ used.
    pub gamma: f64,
}

// ---------------------------------------------------------------------------
// LU factorisation (partial pivoting, reusable)
// ---------------------------------------------------------------------------

struct Lu {
    lu: Vec<f64>,
    piv: Vec<usize>,
    n: usize,
}

impl Lu {
    fn factorize(a: &[f64], n: usize) -> Result<Self, FemError> {
        let mut lu = a.to_vec();
        let mut piv: Vec<usize> = (0..n).collect();
        for col in 0..n {
            let mut pivot = col;
            let mut best = lu[col * n + col].abs();
            for r in col + 1..n {
                let v = lu[r * n + col].abs();
                if v > best {
                    best = v;
                    pivot = r;
                }
            }
            if best <= 1e-300 {
                return Err(FemError::InvalidModel(
                    "effective stiffness is singular — check supports and mass".to_string(),
                ));
            }
            if pivot != col {
                for k in 0..n {
                    lu.swap(col * n + k, pivot * n + k);
                }
                piv.swap(col, pivot);
            }
            let d = lu[col * n + col];
            for r in col + 1..n {
                let f = lu[r * n + col] / d;
                lu[r * n + col] = f;
                for k in col + 1..n {
                    lu[r * n + k] -= f * lu[col * n + k];
                }
            }
        }
        Ok(Self { lu, piv, n })
    }

    fn solve(&self, b: &[f64]) -> Vec<f64> {
        let n = self.n;
        let mut x = vec![0.0; n];
        for i in 0..n {
            x[i] = b[self.piv[i]];
        }
        for i in 1..n {
            for j in 0..i {
                x[i] -= self.lu[i * n + j] * x[j];
            }
        }
        for i in (0..n).rev() {
            for j in i + 1..n {
                x[i] -= self.lu[i * n + j] * x[j];
            }
            x[i] /= self.lu[i * n + i];
        }
        x
    }
}

// ---------------------------------------------------------------------------
// Solver
// ---------------------------------------------------------------------------

/// Solve the time-history response of `model` to `ground_motion` using
/// Newmark-β direct integration with Rayleigh damping.
///
/// # Parameters
///
/// - `model` — 3-D frame model with mass (`member_mass_per_length` / nodal
///   masses) already set
/// - `ground_motion` — ground acceleration time history
/// - `damping` — Rayleigh damping coefficients
/// - `beta` — Newmark-β (default 0.25)
/// - `gamma` — Newmark-γ (default 0.5)
/// - `dt` — time step (s); if `None`, uses the ground-motion sampling
///
/// # Errors
///
/// [`FemError::InvalidModel`] for an empty model, a model with shell/solid
/// elements, or a singular stiffness; [`FemError::InvalidInput`] for invalid
/// parameters.
pub fn solve_time_history(
    model: &FrameModel3D,
    ground_motion: &GroundMotion,
    damping: &RayleighDamping,
    beta: f64,
    gamma: f64,
    dt: Option<f64>,
) -> Result<TimeHistoryResult, FemError> {
    if beta <= 0.0 || beta > 0.5 {
        return Err(FemError::InvalidInput(
            "Newmark beta must be in (0, 0.5]".to_string(),
        ));
    }
    if gamma < 0.0 || gamma > 1.0 {
        return Err(FemError::InvalidInput(
            "Newmark gamma must be in [0, 1]".to_string(),
        ));
    }
    if model.n_nodes() == 0 {
        return Err(FemError::InvalidModel("model has no nodes".to_string()));
    }
    if model.n_shells() > 0 {
        return Err(FemError::InvalidModel(format!(
            "time-history analysis does not support shell elements, but the model has {} shell(s)",
            model.n_shells()
        )));
    }
    if model.n_solids() > 0 {
        return Err(FemError::InvalidModel(format!(
            "time-history analysis does not support solid elements, but the model has {} solid(s)",
            model.n_solids()
        )));
    }
    if model.n_members() == 0 {
        return Err(FemError::InvalidModel("model has no members".to_string()));
    }
    if ground_motion.times.len() < 2 {
        return Err(FemError::InvalidInput(
            "ground motion must have at least 2 time points".to_string(),
        ));
    }
    let dir = ground_motion.direction;
    if dir > 2 {
        return Err(FemError::InvalidInput(format!(
            "ground motion direction must be 0 (X), 1 (Y), or 2 (Z), got {dir}"
        )));
    }

    let dt = dt.unwrap_or_else(|| {
        let n = ground_motion.times.len();
        (ground_motion.times[n - 1] - ground_motion.times[0]) / (n - 1) as f64
    });
    if dt <= 0.0 {
        return Err(FemError::InvalidInput("time step must be positive".to_string()));
    }

    let total_time = ground_motion.times[ground_motion.times.len() - 1] - ground_motion.times[0];
    let n_steps = (total_time / dt).round() as usize;
    if n_steps == 0 {
        return Err(FemError::InvalidInput(
            "total time is shorter than one step".to_string(),
        ));
    }

    let n_nodes = model.n_nodes();
    let n = model.n_dof();

    // --- Assemble global stiffness (same pattern as modal.rs). -------------
    let mut k = SparseMatrix::new(n);
    let mass = assemble_lumped_mass(model);
    for mi in 0..model.n_members() {
        let m = model.member(mi).expect("member index in range");
        let ni = m.node_i();
        let nj = m.node_j();
        let pi = model.node(ni).expect("node index in range").coords();
        let pj = model.node(nj).expect("node index in range").coords();
        let ke = m.global_stiffness(pi, pj)?;
        let map = [
            model.dof_index(ni, 0),
            model.dof_index(ni, 1),
            model.dof_index(ni, 2),
            model.dof_index(ni, 3),
            model.dof_index(ni, 4),
            model.dof_index(ni, 5),
            model.dof_index(nj, 0),
            model.dof_index(nj, 1),
            model.dof_index(nj, 2),
            model.dof_index(nj, 3),
            model.dof_index(nj, 4),
            model.dof_index(nj, 5),
        ];
        for a in 0..12 {
            for b in 0..12 {
                if ke[a][b] != 0.0 {
                    k.add(map[a], map[b], ke[a][b]);
                }
            }
        }
    }
    k.compress();

    // --- Reduce to free DOFs. ----------------------------------------------
    let fixed = model.restrained_dof_mask();
    let mut free_of_global = vec![-1_i64; n];
    let mut free_global: Vec<usize> = Vec::new();
    for g in 0..n {
        if !fixed[g] {
            free_of_global[g] = free_global.len() as i64;
            free_global.push(g);
        }
    }
    let nf = free_global.len();
    if nf == 0 {
        return Err(FemError::InvalidModel(
            "model has no free DOF (fully restrained)".to_string(),
        ));
    }

    let row_ptr = k.row_ptr();
    let csr_cols = k.csr_cols();
    let csr_vals = k.csr_vals();
    let mut k_ff = vec![0.0_f64; nf * nf];
    for (fi, &gi) in free_global.iter().enumerate() {
        for idx in row_ptr[gi]..row_ptr[gi + 1] {
            let fj = free_of_global[csr_cols[idx]];
            if fj >= 0 {
                k_ff[fi * nf + fj as usize] += csr_vals[idx];
            }
        }
    }

    // --- Split free DOFs into dynamic (mass > 0) and static (mass == 0). ----
    let mut dyn_free: Vec<usize> = Vec::new();
    let mut stat_free: Vec<usize> = Vec::new();
    for (fi, &gi) in free_global.iter().enumerate() {
        if mass[gi] > 0.0 {
            dyn_free.push(fi);
        } else {
            stat_free.push(fi);
        }
    }
    let nd = dyn_free.len();
    let ns = stat_free.len();
    if nd == 0 {
        return Err(FemError::InvalidModel(
            "no mass is defined (set member mass per length or nodal masses)".to_string(),
        ));
    }

    // --- Static condensation (Guyan): K* = K_dd − K_ds K_ss⁻¹ K_sd. --------
    let mut y = vec![0.0_f64; ns * nd];
    let mut k_star = vec![0.0_f64; nd * nd];
    for (i, &di) in dyn_free.iter().enumerate() {
        for (j, &dj) in dyn_free.iter().enumerate() {
            k_star[i * nd + j] = k_ff[di * nf + dj];
        }
    }
    if ns > 0 {
        let mut k_ss = vec![0.0_f64; ns * ns];
        for (i, &si) in stat_free.iter().enumerate() {
            for (j, &sj) in stat_free.iter().enumerate() {
                k_ss[i * ns + j] = k_ff[si * nf + sj];
            }
        }
        let mut rhs = vec![0.0_f64; ns * nd];
        for (i, &si) in stat_free.iter().enumerate() {
            for (j, &dj) in dyn_free.iter().enumerate() {
                rhs[i * nd + j] = k_ff[si * nf + dj];
            }
        }
        let y_solved = gaussian_solve(&k_ss, ns, rhs, nd).ok_or_else(|| {
            FemError::InvalidModel(
                "condensed (massless) stiffness is singular — check supports".to_string(),
            )
        })?;
        y = y_solved;
        for i in 0..nd {
            let di = dyn_free[i];
            for j in 0..nd {
                let mut s = 0.0;
                for (r, &sr) in stat_free.iter().enumerate() {
                    s += k_ff[di * nf + sr] * y[r * nd + j];
                }
                k_star[i * nd + j] -= s;
            }
        }
    }

    // --- Symmetrise K* (guards against round-off). -------------------------
    for i in 0..nd {
        for j in 0..i {
            let avg = 0.5 * (k_star[i * nd + j] + k_star[j * nd + i]);
            k_star[i * nd + j] = avg;
            k_star[j * nd + i] = avg;
        }
    }

    // --- Reduced mass diagonal (dynamic DOFs only). ------------------------
    let m_star: Vec<f64> = dyn_free
        .iter()
        .map(|&fi| mass[free_global[fi]])
        .collect();

    // --- Influence vector in reduced space. --------------------------------
    // I[global_dof] = 1 if the dof is a translation in the ground-motion dir.
    let influence_d: Vec<f64> = dyn_free
        .iter()
        .map(|&fi| {
            let gi = free_global[fi];
            let dof = gi % 6;
            if dof == dir {
                1.0
            } else {
                0.0
            }
        })
        .collect();

    // --- Newmark-β constants. ----------------------------------------------
    let a0 = 1.0 / (beta * dt * dt);
    let a1 = gamma / (beta * dt);
    let a2 = 1.0 / (beta * dt);
    let a3 = 1.0 / (2.0 * beta) - 1.0;
    let a4 = gamma / beta - 1.0;
    let a5 = dt * (gamma / (2.0 * beta) - 1.0);
    let a6 = dt * (1.0 - gamma);
    let a7 = gamma * dt;

    // --- Effective stiffness: K_eff = K* + a1 C* + a0 M*. -----------------
    //     C* = α_R M* + β_R K*
    //     K_eff = (1 + a1 β_R) K* + (a1 α_R + a0) M*
    let c_k = 1.0 + a1 * damping.beta;
    let c_m = a1 * damping.alpha + a0;
    let mut k_eff = vec![0.0_f64; nd * nd];
    for i in 0..nd {
        for j in 0..nd {
            k_eff[i * nd + j] = c_k * k_star[i * nd + j];
        }
        k_eff[i * nd + i] += c_m * m_star[i];
    }

    // --- Factorise K_eff once. ---------------------------------------------
    let lu = Lu::factorize(&k_eff, nd)?;

    // --- Time integration loop. --------------------------------------------
    let mut u = vec![0.0_f64; nd]; // displacement
    let mut v = vec![0.0_f64; nd]; // velocity
    let mut a = vec![0.0_f64; nd]; // acceleration

    // Initial acceleration: a₀ = M⁻¹ (−M I ü_g(0)) = −I ü_g(0)
    let ag0 = ground_motion.interpolate(0.0);
    for i in 0..nd {
        a[i] = -influence_d[i] * ag0;
    }

    let mut times_out = Vec::with_capacity(n_steps + 1);
    let mut nodal_disp_history = Vec::with_capacity(n_steps + 1);
    let mut peak_disp = vec![[0.0_f64; 3]; n_nodes];

    let t0 = ground_motion.times[0];
    for step in 0..=n_steps {
        let t = t0 + step as f64 * dt;

        // Recover full displacement field from reduced u_d.
        let u_full = recover_full_displacement(
            &u,
            &dyn_free,
            &stat_free,
            &free_global,
            &y,
            ns,
            nd,
            nf,
            n,
            n_nodes,
        );

        // Track peaks.
        for node in 0..n_nodes {
            for d in 0..3 {
                let abs_d = u_full[node][d].abs();
                if abs_d > peak_disp[node][d] {
                    peak_disp[node][d] = abs_d;
                }
            }
        }

        times_out.push(t);
        nodal_disp_history.push(u_full);

        if step == n_steps {
            break;
        }

        // Ground acceleration at t + dt.
        let ag_next = ground_motion.interpolate(t + dt);

        // Effective force:
        //   F_eff = −M* I ü_g(t+dt)
        //         + M* (a0 u + a2 v + a3 a)
        //         + C* (a1 u + a4 v + a5 a)
        let mut f_eff = vec![0.0_f64; nd];
        for i in 0..nd {
            // Inertial force from ground motion.
            f_eff[i] -= m_star[i] * influence_d[i] * ag_next;

            // M* contribution.
            let m_term = m_star[i] * (a0 * u[i] + a2 * v[i] + a3 * a[i]);
            f_eff[i] += m_term;

            // C* = α_R M* + β_R K* contribution.
            // C* (a1 u + a4 v + a5 a) = α_R M* (…) + β_R K* (…)
            let c_m_term = damping.alpha * m_star[i] * (a1 * u[i] + a4 * v[i] + a5 * a[i]);
            f_eff[i] += c_m_term;
        }
        // β_R K* (a1 u + a4 v + a5 a) — matrix-vector product.
        if damping.beta != 0.0 {
            let mut kv = vec![0.0_f64; nd];
            for i in 0..nd {
                let mut s = 0.0;
                for j in 0..nd {
                    s += k_star[i * nd + j] * (a1 * u[j] + a4 * v[j] + a5 * a[j]);
                }
                kv[i] = s;
            }
            for i in 0..nd {
                f_eff[i] += damping.beta * kv[i];
            }
        }

        // Solve K_eff Δu = F_eff.
        let du = lu.solve(&f_eff);

        // Update acceleration, velocity, displacement.
        let a_new: Vec<f64> = (0..nd).map(|i| a0 * du[i] - a2 * v[i] - a3 * a[i]).collect();
        let v_new: Vec<f64> = (0..nd).map(|i| v[i] + a6 * a[i] + a7 * a_new[i]).collect();
        let u_new: Vec<f64> = (0..nd).map(|i| u[i] + du[i]).collect();

        a = a_new;
        v = v_new;
        u = u_new;
    }

    Ok(TimeHistoryResult {
        times: times_out,
        nodal_displacements: nodal_disp_history,
        peak_displacement: peak_disp,
        dt,
        total_time,
        n_nodes,
        n_steps,
        direction: dir,
        pga: ground_motion.pga(),
        damping: *damping,
        beta,
        gamma,
    })
}

/// Recover the full nodal displacement field `[n_nodes][3]` from the reduced
/// dynamic displacement vector `u_d`.
///
/// Static DOFs are recovered via `u_s = −K_ss⁻¹ K_sd u_d = −Y u_d`
/// (Guyan expansion).  Restrained DOFs are zero.
fn recover_full_displacement(
    u_d: &[f64],
    dyn_free: &[usize],
    stat_free: &[usize],
    free_global: &[usize],
    y: &[f64],
    ns: usize,
    nd: usize,
    _nf: usize,
    n_dof: usize,
    n_nodes: usize,
) -> Vec<[f64; 3]> {
    // Build full DOF displacement vector.
    let mut u_full = vec![0.0_f64; n_dof];

    // Dynamic DOFs.
    for (i, &fi) in dyn_free.iter().enumerate() {
        let gi = free_global[fi];
        u_full[gi] = u_d[i];
    }

    // Static DOFs: u_s = −Y u_d.
    if ns > 0 {
        for (si, &fi) in stat_free.iter().enumerate() {
            let gi = free_global[fi];
            let mut s = 0.0;
            for j in 0..nd {
                s += y[si * nd + j] * u_d[j];
            }
            u_full[gi] = -s;
        }
    }

    // Extract nodal translations.
    let mut nodal = vec![[0.0_f64; 3]; n_nodes];
    for node in 0..n_nodes {
        for d in 0..3 {
            let dof = node * 6 + d;
            if dof < n_dof {
                nodal[node][d] = u_full[dof];
            }
        }
    }
    nodal
}

/// Solve `A X = B` by Gaussian elimination with partial pivoting.
///
/// `a` is row-major `n×n`; `b` is row-major `n×nrhs`.  Returns `None` if `A`
/// is singular.
fn gaussian_solve(a: &[f64], n: usize, mut b: Vec<f64>, nrhs: usize) -> Option<Vec<f64>> {
    let mut a = a.to_vec();
    for col in 0..n {
        let mut pivot = col;
        let mut best = a[col * n + col].abs();
        for r in col + 1..n {
            let v = a[r * n + col].abs();
            if v > best {
                best = v;
                pivot = r;
            }
        }
        if best <= 1e-300 {
            return None;
        }
        if pivot != col {
            for k in 0..n {
                a.swap(col * n + k, pivot * n + k);
            }
            for k in 0..nrhs {
                b.swap(col * nrhs + k, pivot * nrhs + k);
            }
        }
        let d = a[col * n + col];
        for r in col + 1..n {
            let f = a[r * n + col] / d;
            if f != 0.0 {
                for k in col..n {
                    a[r * n + k] -= f * a[col * n + k];
                }
                for k in 0..nrhs {
                    b[r * nrhs + k] -= f * b[col * nrhs + k];
                }
            }
        }
    }
    for col in (0..n).rev() {
        let d = a[col * n + col];
        for k in 0..nrhs {
            b[col * nrhs + k] /= d;
        }
        for r in 0..col {
            let f = a[r * n + col];
            if f != 0.0 {
                for k in 0..nrhs {
                    b[r * nrhs + k] -= f * b[col * nrhs + k];
                }
            }
        }
    }
    Some(b)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::FrameSection3D;
    use crate::shell::ShellMaterial;

    /// Simple cantilever column with a tip mass, excited in X.
    fn cantilever_with_tip_mass() -> FrameModel3D {
        let mut model = FrameModel3D::new();
        let e = 200e9;
        let nu = 0.3;
        let g = e / (2.0 * (1.0 + nu));
        let rho = 7850.0;

        // 3 m column, 0.1 × 0.1 m section.
        let area = 0.01;
        let iy = 0.1_f64.powi(3) * 0.1 / 12.0;
        let iz = iy;
        let j = iy + iz;
        let section = FrameSection3D::new(e, g, area, iy, iz, j).unwrap();

        let base = model.add_node(0.0, 0.0, 0.0).unwrap();
        let tip = model.add_node(0.0, 0.0, 3.0).unwrap();

        model.add_member(base, tip, section, [1.0, 0.0, 0.0]).unwrap();

        // Fixed base.
        model.fix_node(base).unwrap();

        // Tip mass: 1000 kg.
        model.add_nodal_mass(tip, 1000.0).unwrap();

        // Member mass per length (steel column).
        model.set_member_mass_per_length(0, rho * area).unwrap();

        model
    }

    #[test]
    fn synthetic_ground_motion_has_correct_length() {
        let gm = GroundMotion::synthetic(3.0, 0.01, 5.0, 2.0, 0);
        assert_eq!(gm.n_points(), 501);
        assert!((gm.times[0] - 0.0).abs() < 1e-12);
        assert!((gm.times[500] - 5.0).abs() < 0.01);
    }

    #[test]
    fn synthetic_ground_motion_pga_is_bounded() {
        let gm = GroundMotion::synthetic(3.0, 0.01, 10.0, 2.0, 0);
        // PGA should not exceed the specified value (envelope ≤ 1).
        assert!(gm.pga() <= 3.0 + 1e-10);
        assert!(gm.pga() > 0.0);
    }

    #[test]
    fn ground_motion_interpolation() {
        let gm = GroundMotion::new(
            vec![0.0, 0.1, 0.2, 0.3],
            vec![0.0, 1.0, 2.0, 3.0],
            0,
        );
        assert!((gm.interpolate(0.05) - 0.5).abs() < 1e-12);
        assert!((gm.interpolate(0.15) - 1.5).abs() < 1e-12);
        assert!((gm.interpolate(-1.0) - 0.0).abs() < 1e-12);
        assert!((gm.interpolate(1.0) - 3.0).abs() < 1e-12);
    }

    #[test]
    fn rayleigh_damping_from_two_modes() {
        // ω₁ = 2π, ω₂ = 4π, ζ₁ = ζ₂ = 5%
        let omega1 = 2.0 * std::f64::consts::PI;
        let omega2 = 4.0 * std::f64::consts::PI;
        let zeta = 0.05;
        let rd = RayleighDamping::from_two_modes(omega1, zeta, omega2, zeta).unwrap();
        // Check: ζ₁ = α/(2ω₁) + βω₁/2
        let z1_check = rd.alpha / (2.0 * omega1) + rd.beta * omega1 / 2.0;
        let z2_check = rd.alpha / (2.0 * omega2) + rd.beta * omega2 / 2.0;
        assert!((z1_check - zeta).abs() < 1e-10, "zeta1 = {z1_check}");
        assert!((z2_check - zeta).abs() < 1e-10, "zeta2 = {z2_check}");
    }

    #[test]
    fn rayleigh_damping_rejects_equal_frequencies() {
        let result = RayleighDamping::from_two_modes(1.0, 0.05, 1.0, 0.05);
        assert!(result.is_err());
    }

    #[test]
    fn lu_solve_matches_gaussian() {
        // 3×3 system
        let a = vec![4.0, 1.0, 2.0, 1.0, 3.0, 1.0, 2.0, 1.0, 5.0];
        let b = vec![1.0, 2.0, 3.0];
        let lu = Lu::factorize(&a, 3).unwrap();
        let x = lu.solve(&b);
        // Check residual A x ≈ b
        let r0 = a[0] * x[0] + a[1] * x[1] + a[2] * x[2];
        let r1 = a[3] * x[0] + a[4] * x[1] + a[5] * x[2];
        let r2 = a[6] * x[0] + a[7] * x[1] + a[8] * x[2];
        assert!((r0 - 1.0).abs() < 1e-10, "r0 = {r0}");
        assert!((r1 - 2.0).abs() < 1e-10, "r1 = {r1}");
        assert!((r2 - 3.0).abs() < 1e-10, "r2 = {r2}");
    }

    #[test]
    fn time_history_cantilever_produces_results() {
        let model = cantilever_with_tip_mass();
        let gm = GroundMotion::synthetic(2.0, 0.005, 2.0, 2.0, 0);
        let result = solve_time_history(
            &model,
            &gm,
            &RayleighDamping::NONE,
            0.25,
            0.5,
            Some(0.005),
        )
        .unwrap();

        assert_eq!(result.n_nodes, 2);
        assert!(result.n_steps > 0);
        assert_eq!(result.nodal_displacements.len(), result.times.len());
        // Base node should have ~zero displacement (fixed).
        assert!(result.peak_displacement[0][0] < 1e-8);
        // Tip should have non-zero X displacement (excitation in X).
        assert!(result.peak_displacement[1][0] > 0.0, "tip X displacement should be non-zero");
    }

    #[test]
    fn time_history_rejects_shells() {
        let mut model = FrameModel3D::new();
        let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = model.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = model.add_node(1.0, 1.0, 0.0).unwrap();
        let n3 = model.add_node(0.0, 1.0, 0.0).unwrap();
        let mat = ShellMaterial::new(200e9, 0.3).unwrap();
        let _ = model.add_shell_quad4([n0, n1, n2, n3], mat, 0.01);
        let gm = GroundMotion::synthetic(1.0, 0.01, 1.0, 2.0, 0);
        let result = solve_time_history(
            &model,
            &gm,
            &RayleighDamping::NONE,
            0.25,
            0.5,
            None,
        );
        assert!(result.is_err());
    }

    #[test]
    fn time_history_rejects_no_mass() {
        let mut model = FrameModel3D::new();
        let e = 200e9;
        let g = e / 2.6;
        let section = FrameSection3D::new(e, g, 0.01, 1e-5, 1e-5, 2e-5).unwrap();
        let base = model.add_node(0.0, 0.0, 0.0).unwrap();
        let tip = model.add_node(0.0, 0.0, 3.0).unwrap();
        model.add_member(base, tip, section, [1.0, 0.0, 0.0]).unwrap();
        model.fix_node(base).unwrap();
        // No mass set.
        let gm = GroundMotion::synthetic(1.0, 0.01, 1.0, 2.0, 0);
        let result = solve_time_history(
            &model,
            &gm,
            &RayleighDamping::NONE,
            0.25,
            0.5,
            None,
        );
        assert!(result.is_err());
    }

    #[test]
    fn time_history_with_rayleigh_damping() {
        let model = cantilever_with_tip_mass();
        let gm = GroundMotion::synthetic(2.0, 0.005, 2.0, 2.0, 0);

        // Use moderate damping.
        let omega1 = 2.0 * std::f64::consts::PI * 2.0;
        let omega2 = 2.0 * std::f64::consts::PI * 4.0;
        let damping = RayleighDamping::from_two_modes(omega1, 0.05, omega2, 0.05).unwrap();

        let result = solve_time_history(
            &model,
            &gm,
            &damping,
            0.25,
            0.5,
            Some(0.005),
        )
        .unwrap();

        // With damping, the response should be finite and bounded.
        assert!(result.peak_displacement[1][0].is_finite());
        assert!(result.peak_displacement[1][0] > 0.0);
    }
}
