//! Steady-state harmonic response analysis of 3-D frame structures.
//!
//! Solves the complex dynamic equilibrium
//!
//! ```text
//! (K + iωC − ω²M) u(ω) = f
//! ```
//!
//! at a user-specified set of frequencies, where `K` is the global stiffness,
//! `M` is the lumped mass diagonal, `C = αM + βK` is Rayleigh damping, and `f`
//! is the real load vector from a [`FrameLoadCase3D`].  The result is the
//! complex displacement vector at each frequency, from which amplitude and
//! phase are extracted.
//!
//! The complex linear system is solved with an inline complex LU
//! factorisation with partial pivoting — no external complex-arithmetic
//! dependency is required.
//!
//! # Limitations
//!
//! Like [`crate::modal`], harmonic response uses a lumped mass matrix and does
//! not support shell or solid elements (they carry no lumped mass).

use crate::frame3d::FrameModel3D;
use crate::loadcase3d::FrameLoadCase3D;
use crate::modal::assemble_lumped_mass;
use crate::time_history::RayleighDamping;
use section_properties::fea::SparseMatrix;

// ---------------------------------------------------------------------------
// Complex scalar arithmetic (minimal, allocation-free)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
struct Complex {
    re: f64,
    im: f64,
}

impl Complex {
    const ZERO: Self = Self { re: 0.0, im: 0.0 };

    #[inline]
    fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self {
            re: self.re - rhs.re,
            im: self.im - rhs.im,
        }
    }

    #[inline]
    fn mul(self, rhs: Self) -> Self {
        Self {
            re: self.re * rhs.re - self.im * rhs.im,
            im: self.re * rhs.im + self.im * rhs.re,
        }
    }

    #[inline]
    fn div(self, rhs: Self) -> Self {
        let denom = rhs.re * rhs.re + rhs.im * rhs.im;
        Self {
            re: (self.re * rhs.re + self.im * rhs.im) / denom,
            im: (self.im * rhs.re - self.re * rhs.im) / denom,
        }
    }

    #[inline]
    fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }
}

// ---------------------------------------------------------------------------
// Complex LU factorisation with partial pivoting
// ---------------------------------------------------------------------------

struct ComplexLu {
    lu: Vec<Complex>,
    piv: Vec<usize>,
    n: usize,
}

impl ComplexLu {
    fn factorize(a: &[Complex], n: usize) -> Result<Self, String> {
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
                return Err(format!(
                    "complex dynamic stiffness is singular at column {col} — \
                     the frequency is likely at or very near a resonance with \
                     insufficient damping"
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
                let f = lu[r * n + col].div(d);
                lu[r * n + col] = f;
                for k in col + 1..n {
                    lu[r * n + k] = lu[r * n + k].sub(f.mul(lu[col * n + k]));
                }
            }
        }
        Ok(Self { lu, piv, n })
    }

    fn solve(&self, b: &[Complex]) -> Vec<Complex> {
        let n = self.n;
        let mut x = vec![Complex::ZERO; n];
        for i in 0..n {
            x[i] = b[self.piv[i]];
        }
        for i in 1..n {
            for j in 0..i {
                x[i] = x[i].sub(self.lu[i * n + j].mul(x[j]));
            }
        }
        for i in (0..n).rev() {
            for j in i + 1..n {
                x[i] = x[i].sub(self.lu[i * n + j].mul(x[j]));
            }
            x[i] = x[i].div(self.lu[i * n + i]);
        }
        x
    }
}

// ---------------------------------------------------------------------------
// Input / Result
// ---------------------------------------------------------------------------

/// Input parameters for a steady-state harmonic response sweep.
#[derive(Debug, Clone)]
pub struct HarmonicResponseInput {
    /// Start frequency (Hz).
    pub f_start: f64,
    /// End frequency (Hz).
    pub f_end: f64,
    /// Number of frequency intervals (≥ 1).  The sweep produces
    /// `n_steps + 1` points inclusive of both `f_start` and `f_end`.
    pub n_steps: usize,
    /// Rayleigh damping coefficients (`C = αM + βK`).
    pub damping: RayleighDamping,
    /// The load case whose assembled force vector drives the response.
    pub load_case: FrameLoadCase3D,
}

impl HarmonicResponseInput {
    /// Create a new input with the given frequency range, step count, and
    /// load case.  Damping defaults to none.
    pub fn new(f_start: f64, f_end: f64, n_steps: usize, load_case: FrameLoadCase3D) -> Self {
        Self {
            f_start,
            f_end,
            n_steps,
            damping: RayleighDamping::NONE,
            load_case,
        }
    }

    /// Set Rayleigh damping.
    pub fn with_damping(mut self, damping: RayleighDamping) -> Self {
        self.damping = damping;
        self
    }

    /// Return the list of frequencies (Hz) in the sweep.
    pub fn frequencies(&self) -> Vec<f64> {
        if self.n_steps == 0 {
            return Vec::new();
        }
        if self.n_steps == 1 {
            return vec![self.f_start, self.f_end];
        }
        let dt = (self.f_end - self.f_start) / self.n_steps as f64;
        (0..=self.n_steps)
            .map(|i| self.f_start + dt * i as f64)
            .collect()
    }
}

/// Result of a steady-state harmonic response analysis.
///
/// For each frequency step the complex displacement vector is decomposed into
/// amplitude and phase per DOF.
#[derive(Debug, Clone)]
pub struct HarmonicResponseResult3D {
    /// Frequencies (Hz) at which the response was computed.
    pub frequencies: Vec<f64>,
    /// Circular frequencies ω = 2πf (rad/s).
    pub circular_frequencies: Vec<f64>,
    /// For each frequency step: displacement amplitude per DOF
    /// (`|u| = √(Re² + Im²)`), length `n_dof` per step.
    pub displacement_amplitudes: Vec<Vec<f64>>,
    /// For each frequency step: displacement phase (radians) per DOF
    /// (`atan2(Im, Re)`), length `n_dof` per step.
    pub displacement_phases: Vec<Vec<f64>>,
    /// For each frequency step: real part of the displacement vector.
    pub displacements_real: Vec<Vec<f64>>,
    /// For each frequency step: imaginary part of the displacement vector.
    pub displacements_imag: Vec<Vec<f64>>,
    /// Number of DOFs in the full system (`6 * n_nodes` for frame models).
    pub n_dof: usize,
    /// Number of nodes.
    pub n_nodes: usize,
}

impl HarmonicResponseResult3D {
    /// Displacement amplitude at a given step for a specific node and DOF.
    ///
    /// `dof` is 0–5 (ux, uy, uz, rx, ry, rz).  Returns `None` if out of range.
    pub fn amplitude(&self, step: usize, node: usize, dof: usize) -> Option<f64> {
        let idx = node * 6 + dof;
        self.displacement_amplitudes
            .get(step)
            .and_then(|v| v.get(idx).copied())
    }

    /// Displacement phase (radians) at a given step for a specific node and DOF.
    pub fn phase(&self, step: usize, node: usize, dof: usize) -> Option<f64> {
        let idx = node * 6 + dof;
        self.displacement_phases
            .get(step)
            .and_then(|v| v.get(idx).copied())
    }

    /// Maximum displacement amplitude across all frequencies and DOFs.
    pub fn peak_amplitude(&self) -> f64 {
        self.displacement_amplitudes
            .iter()
            .flat_map(|v| v.iter().copied())
            .fold(0.0_f64, f64::max)
    }
}

// ---------------------------------------------------------------------------
// Solver
// ---------------------------------------------------------------------------

/// Solve the steady-state harmonic response of `model` over a frequency sweep.
///
/// Assembles the global stiffness `K` and lumped mass `M`, then for each
/// frequency ω in the sweep solves the complex system
///
/// ```text
/// (K − ω²M + iω(βK + αM)) u = f
/// ```
///
/// where `f` is the load vector from `input.load_case` and `C = αM + βK` is
/// Rayleigh damping.
///
/// # Errors
///
/// Returns an error if the model has no nodes/members, contains shells or
/// solids, has no free DOFs, or the dynamic stiffness is singular at any
/// frequency (resonance with insufficient damping).
pub fn solve_harmonic_response(
    model: &FrameModel3D,
    input: &HarmonicResponseInput,
) -> Result<HarmonicResponseResult3D, crate::FemError> {
    if model.n_nodes() == 0 {
        return Err(crate::FemError::InvalidModel("model has no nodes".to_string()));
    }
    if model.n_shells() > 0 {
        return Err(crate::FemError::InvalidModel(format!(
            "harmonic response does not support shell elements, but the model has {} shell(s)",
            model.n_shells()
        )));
    }
    if model.n_solids() > 0 {
        return Err(crate::FemError::InvalidModel(format!(
            "harmonic response does not support solid elements, but the model has {} solid(s)",
            model.n_solids()
        )));
    }
    if model.n_members() == 0 {
        return Err(crate::FemError::InvalidModel("model has no members".to_string()));
    }
    if input.n_steps == 0 {
        return Err(crate::FemError::InvalidInput(
            "n_steps must be at least 1".to_string(),
        ));
    }
    if input.f_start < 0.0 || input.f_end < 0.0 {
        return Err(crate::FemError::InvalidInput(
            "frequencies must be non-negative".to_string(),
        ));
    }

    let n = model.n_dof();

    // ── Assemble global stiffness (sparse, members only — like modal.rs) ──
    let mut k = SparseMatrix::new(n);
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

    // ── Assemble lumped mass diagonal ─────────────────────────────────
    let mass = assemble_lumped_mass(model);

    // ── Reduce to free DOFs ───────────────────────────────────────────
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
        return Err(crate::FemError::InvalidModel(
            "model has no free DOF (fully restrained)".to_string(),
        ));
    }

    // Extract K_ff as a dense row-major matrix.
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

    // Extract M_ff (diagonal).
    let m_ff: Vec<f64> = free_global.iter().map(|&g| mass[g]).collect();

    // ── Assemble the load vector for the specified load case ──────────
    let dof_map = model.dof_map();
    let (f_global, _equiv) = model.assemble_load_vector(
        &input.load_case.nodal_forces,
        &input.load_case.member_loads,
        &input.load_case.shell_loads,
        &input.load_case.shell_body_loads,
        &input.load_case.solid_loads,
        &dof_map,
    )?;
    let f_ff: Vec<f64> = free_global.iter().map(|&g| f_global[g]).collect();

    // ── Frequency sweep ───────────────────────────────────────────────
    let freqs = input.frequencies();
    let n_freq = freqs.len();
    let mut circular_freqs = Vec::with_capacity(n_freq);
    let mut amps = Vec::with_capacity(n_freq);
    let mut phases = Vec::with_capacity(n_freq);
    let mut disps_re = Vec::with_capacity(n_freq);
    let mut disps_im = Vec::with_capacity(n_freq);

    let alpha = input.damping.alpha;
    let beta = input.damping.beta;

    for &f_hz in &freqs {
        let omega = 2.0 * std::f64::consts::PI * f_hz;
        let omega_sq = omega * omega;
        circular_freqs.push(omega);

        // Z(ω) = (K − ω²M) + iω(βK + αM)
        let mut z = vec![Complex::ZERO; nf * nf];
        for i in 0..nf {
            for j in 0..nf {
                let kij = k_ff[i * nf + j];
                let mij = if i == j { m_ff[i] } else { 0.0 };
                let re = kij - omega_sq * mij;
                let im = omega * (beta * kij + alpha * mij);
                z[i * nf + j] = Complex::new(re, im);
            }
        }

        let lu = ComplexLu::factorize(&z, nf).map_err(crate::FemError::InvalidInput)?;
        let b: Vec<Complex> = f_ff.iter().map(|&v| Complex::new(v, 0.0)).collect();
        let u = lu.solve(&b);

        let mut amp = vec![0.0_f64; n];
        let mut phs = vec![0.0_f64; n];
        let mut full_re = vec![0.0_f64; n];
        let mut full_im = vec![0.0_f64; n];
        for (fi, &gi) in free_global.iter().enumerate() {
            let re = u[fi].re;
            let im = u[fi].im;
            amp[gi] = re.hypot(im);
            phs[gi] = im.atan2(re);
            full_re[gi] = re;
            full_im[gi] = im;
        }
        amps.push(amp);
        phases.push(phs);
        disps_re.push(full_re);
        disps_im.push(full_im);
    }

    Ok(HarmonicResponseResult3D {
        frequencies: freqs,
        circular_frequencies: circular_freqs,
        displacement_amplitudes: amps,
        displacement_phases: phases,
        displacements_real: disps_re,
        displacements_imag: disps_im,
        n_dof: n,
        n_nodes: model.n_nodes(),
    })
}

// ---------------------------------------------------------------------------
// FrameModel3D convenience method
// ---------------------------------------------------------------------------

impl FrameModel3D {
    /// Run a steady-state harmonic response sweep.
    ///
    /// Convenience wrapper around [`solve_harmonic_response`].
    pub fn harmonic_response(
        &self,
        input: &HarmonicResponseInput,
    ) -> Result<HarmonicResponseResult3D, crate::FemError> {
        solve_harmonic_response(self, input)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::{Dof3D, FrameSection3D};
    use crate::loadcase3d::FrameLoadCase3D;
    use crate::shell::ShellMaterial;

    /// A simple cantilever: one member fixed at node 0, free at node 1.
    fn cantilever() -> FrameModel3D {
        let mut model = FrameModel3D::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(2.0, 0.0, 0.0).unwrap();
        // Steel tube: outer radius 24 mm, inner radius 20 mm.
        // A = π(r_o² − r_i²) = π(0.024² − 0.020²) ≈ 5.53e-4 m²
        // I = π/4(r_o⁴ − r_i⁴) ≈ 6.04e-8 m⁴
        // J = 2I for a circular tube
        let area = std::f64::consts::PI * (0.024_f64.powi(2) - 0.020_f64.powi(2));
        let iy = std::f64::consts::PI / 4.0 * (0.024_f64.powi(4) - 0.020_f64.powi(4));
        let iz = iy;
        let j = 2.0 * iy;
        let section = FrameSection3D::new(200e9, 200e9 / (2.0 * (1.0 + 0.3)), area, iy, iz, j)
            .unwrap();
        model.add_member(a, b, section, [0.0, 0.0, 1.0]).unwrap();
        // Fix node 0 (all 6 DOFs).
        for &dof in Dof3D::ALL.iter() {
            model.fix_dof(a, dof, 0.0).unwrap();
        }
        // Set mass per length (ρA ≈ 7850 × 5.53e-4 ≈ 4.34 kg/m).
        model.set_member_mass_per_length(0, 7850.0 * area).unwrap();
        model
    }

    /// A 3-node cantilever (2 members) for richer modal content.
    fn multi_node_cantilever() -> FrameModel3D {
        let mut model = FrameModel3D::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let c = model.add_node(2.0, 0.0, 0.0).unwrap();
        let area = std::f64::consts::PI * (0.024_f64.powi(2) - 0.020_f64.powi(2));
        let iy = std::f64::consts::PI / 4.0 * (0.024_f64.powi(4) - 0.020_f64.powi(4));
        let iz = iy;
        let j = 2.0 * iy;
        let section = FrameSection3D::new(200e9, 200e9 / (2.0 * (1.0 + 0.3)), area, iy, iz, j)
            .unwrap();
        model.add_member(a, b, section, [0.0, 0.0, 1.0]).unwrap();
        model.add_member(b, c, section, [0.0, 0.0, 1.0]).unwrap();
        for &dof in Dof3D::ALL.iter() {
            model.fix_dof(a, dof, 0.0).unwrap();
        }
        let mass_per_len = 7850.0 * area;
        model.set_member_mass_per_length(0, mass_per_len).unwrap();
        model.set_member_mass_per_length(1, mass_per_len).unwrap();
        model
    }

    #[test]
    fn single_frequency_matches_static_at_zero_hz() {
        let model = cantilever();
        let mut lc = FrameLoadCase3D::new("harmonic");
        lc.add_nodal_load(1, 1, -1000.0).unwrap();
        let input = HarmonicResponseInput::new(0.0, 0.0, 1, lc.clone());
        let result = solve_harmonic_response(&model, &input).unwrap();
        // At 0 Hz the dynamic stiffness reduces to K, so the result must
        // match the static solution from solve_case.
        let case_result = model.prepare().unwrap().solve_case(&lc).unwrap();
        let static_uy = case_result.result.displacement(1, Dof3D::Uy).unwrap();
        let harmonic_re = result.displacements_real[0][6 * 1 + 1];
        assert!(
            (harmonic_re - static_uy).abs() < 1e-8,
            "at 0 Hz harmonic Re(u) = {harmonic_re:.6e} should match static {static_uy:.6e}"
        );
        let harmonic_im = result.displacements_imag[0][6 * 1 + 1];
        assert!(
            harmonic_im.abs() < 1e-8,
            "at 0 Hz with no damping, Im(u) = {harmonic_im:.6e} should be ~0"
        );
    }

    #[test]
    fn amplitude_is_non_negative() {
        let model = cantilever();
        let mut lc = FrameLoadCase3D::new("harmonic");
        lc.add_nodal_load(1, 1, -1000.0).unwrap();
        let input = HarmonicResponseInput::new(0.0, 50.0, 20, lc);
        let result = solve_harmonic_response(&model, &input).unwrap();
        for step in &result.displacement_amplitudes {
            for &a in step {
                assert!(a >= 0.0, "amplitude must be non-negative");
            }
        }
    }

    #[test]
    fn frequency_sweep_is_inclusive_and_evenly_spaced() {
        let model = cantilever();
        let lc = FrameLoadCase3D::new("harmonic");
        let input = HarmonicResponseInput::new(5.0, 25.0, 4, lc);
        let freqs = input.frequencies();
        assert_eq!(freqs.len(), 5);
        assert!((freqs[0] - 5.0).abs() < 1e-12);
        assert!((freqs[4] - 25.0).abs() < 1e-12);
        let df = freqs[1] - freqs[0];
        for w in freqs.windows(2) {
            assert!((w[1] - w[0] - df).abs() < 1e-12);
        }
    }

    #[test]
    fn zero_steps_is_rejected() {
        let model = cantilever();
        let lc = FrameLoadCase3D::new("harmonic");
        let input = HarmonicResponseInput::new(0.0, 10.0, 0, lc);
        assert!(solve_harmonic_response(&model, &input).is_err());
    }

    #[test]
    fn negative_frequency_is_rejected() {
        let model = cantilever();
        let lc = FrameLoadCase3D::new("harmonic");
        let input = HarmonicResponseInput::new(-1.0, 10.0, 5, lc);
        assert!(solve_harmonic_response(&model, &input).is_err());
    }

    #[test]
    fn no_nodes_is_rejected() {
        let model = FrameModel3D::new();
        let lc = FrameLoadCase3D::new("harmonic");
        let input = HarmonicResponseInput::new(0.0, 10.0, 5, lc);
        assert!(solve_harmonic_response(&model, &input).is_err());
    }

    #[test]
    fn shell_model_is_rejected() {
        let mut model = FrameModel3D::new();
        let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = model.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = model.add_node(1.0, 1.0, 0.0).unwrap();
        let n3 = model.add_node(0.0, 1.0, 0.0).unwrap();
        let mat = ShellMaterial::new(200e9, 0.3).unwrap();
        model.add_shell_quad4([n0, n1, n2, n3], mat, 0.01).unwrap();
        let lc = FrameLoadCase3D::new("harmonic");
        let input = HarmonicResponseInput::new(0.0, 10.0, 5, lc);
        let err = solve_harmonic_response(&model, &input).unwrap_err();
        assert!(err.to_string().contains("shell"));
    }

    #[test]
    fn damping_reduces_resonance_peak() {
        let model = multi_node_cantilever();
        let mut lc = FrameLoadCase3D::new("harmonic");
        lc.add_nodal_load(2, 1, -1000.0).unwrap();
        let input_no_damp = HarmonicResponseInput::new(0.0, 200.0, 400, lc.clone());
        let result_no_damp = solve_harmonic_response(&model, &input_no_damp).unwrap();
        let modal = model.modal(3).unwrap();
        let w1 = modal.circular_frequency(0).unwrap();
        let w2 = modal.circular_frequency(2).unwrap();
        assert!(w1 > 0.0 && w2 > 0.0 && (w1 - w2).abs() > 1e-6, "need 2 distinct modes (w1={w1}, w2={w2})");
        let damping = RayleighDamping::from_two_modes(w1, 0.05, w2, 0.05).unwrap();
        let input_damp = HarmonicResponseInput::new(0.0, 200.0, 400, lc).with_damping(damping);
        let result_damp = solve_harmonic_response(&model, &input_damp).unwrap();
        let peak_no_damp = result_no_damp.peak_amplitude();
        let peak_damp = result_damp.peak_amplitude();
        assert!(
            peak_damp < peak_no_damp,
            "damped peak ({peak_damp:.6e}) should be < undamped peak ({peak_no_damp:.6e})"
        );
    }

    #[test]
    fn convenience_method_works() {
        let model = cantilever();
        let mut lc = FrameLoadCase3D::new("harmonic");
        lc.add_nodal_load(1, 1, -100.0).unwrap();
        let input = HarmonicResponseInput::new(0.0, 20.0, 10, lc);
        let result = model.harmonic_response(&input).unwrap();
        assert_eq!(result.n_nodes, 2);
        assert_eq!(result.frequencies.len(), 11);
    }

    #[test]
    fn amplitude_and_phase_extractors() {
        let model = cantilever();
        let mut lc = FrameLoadCase3D::new("harmonic");
        lc.add_nodal_load(1, 1, -1000.0).unwrap();
        let input = HarmonicResponseInput::new(0.0, 30.0, 5, lc);
        let result = solve_harmonic_response(&model, &input).unwrap();
        let amp = result.amplitude(0, 1, 1).unwrap();
        assert!(amp > 0.0, "tip Uy amplitude should be positive");
        assert!(result.amplitude(100, 0, 0).is_none());
        assert!(result.phase(0, 100, 0).is_none());
    }

    #[test]
    fn circular_frequencies_match_2pi_f() {
        let model = cantilever();
        let lc = FrameLoadCase3D::new("harmonic");
        let input = HarmonicResponseInput::new(1.0, 10.0, 9, lc);
        let result = solve_harmonic_response(&model, &input).unwrap();
        for (f, &w) in result.frequencies.iter().zip(&result.circular_frequencies) {
            assert!((w - 2.0 * std::f64::consts::PI * f).abs() < 1e-10);
        }
    }
}
