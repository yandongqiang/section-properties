//! Analysis round (2026-12): time-history, pushover and harmonic
//! analysis settings + runners, code auto load combinations
//! (GB 50068-2018 / ASCE 7), lateral-load generators (GB 50009 wind /
//! GB 50011 equivalent lateral force) and the HL-93 / EN 1991-2 LM1 /
//! AS 5100 vehicle library presets.
//!
//! Honest status: the integrators are verified against analytic SDOF
//! solutions and hand calculations (see structural-analysis tests).
//! Code values (combination factors, wind/seismic coefficients, vehicle
//! axle loads, hinge backbone defaults) come from secondary sources and
//! are labelled **partial / verified-secondary** in the GUI; every value
//! is GUI-editable with reset.  Nonlinear time history beyond the
//! pushover hinges, FEMA 356 hinge tables and the full wind/seismic
//! code procedures are not modelled.

use serde::{Deserialize, Serialize};
use structural_analysis::{
    EigenOptions, FrameSolver3D, HarmonicResult, PushoverOptions, PushoverResult, ThExcitation,
    TimeHistoryOptions, TimeHistoryResult, capacity_spectrum, harmonic_response,
    modal_analysis_with, performance_point, pushover, rayleigh_from_freqs, time_history_direct,
    time_history_modal,
};

use crate::edit_model::{ComboTerm, EditModel, LoadCaseId, NodalLoadSpec, NodeId};
use crate::moving::{Vehicle, VehicleKind};
use crate::nonlinear::{NonlinearOutput, NonlinearThOutput, run_nonlinear_th};
use nx_i18n::trf;

// ---------------------------------------------------------------------------
// Settings (persisted in LoadsData::analysis_round)
// ---------------------------------------------------------------------------

/// Ground-motion source of the time-history dialog.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum GroundSource {
    /// Built-in synthetic record (deterministic filtered noise).
    #[default]
    Synthetic,
    /// Imported CSV/txt acceleration record (path in the dialog).
    File,
}

/// Time-history settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ThSettings {
    /// 0 = direct Newmark, 1 = modal superposition,
    /// 2 = nonlinear direct (F4: hinges/fibre/gaps/devices).
    pub method: u8,
    /// Excitation direction 0/1/2 = X/Y/Z.
    pub dir: u8,
    pub dt: f64,
    pub duration: f64,
    pub gamma: f64,
    pub beta: f64,
    pub zeta: f64,
    /// Peak ground acceleration scale (m/s²) for the synthetic record /
    /// file scaling target when `scale_to_pga` is on.
    pub pga: f64,
    pub scale_to_pga: bool,
    pub n_modes: u32,
    pub source: GroundSource,
    pub record_path: String,
    /// Output node id (0 = highest node).
    pub out_node: u32,
    /// PP2a spectrum view: channel index into
    /// `signal::ThChannel::ALL` (default absolute acceleration).
    #[serde(default = "default_fft_channel")]
    pub fft_channel: u8,
    /// PP2a: Hann window on the FFT (default on).
    #[serde(default = "yes")]
    pub fft_hann: bool,
    /// PP2a: demean before the FFT (default on).
    #[serde(default = "yes")]
    pub fft_demean: bool,
    /// PP2a: FFT plot upper frequency (Hz); 0 = Nyquist.
    #[serde(default)]
    pub fft_f_max: f64,
    /// PP2a floor response spectrum: SDOF damping ratio.
    #[serde(default = "default_floor_zeta")]
    pub floor_zeta: f64,
    /// PP2a floor response spectrum period grid (s, log-spaced).
    #[serde(default = "default_floor_t_min")]
    pub floor_t_min: f64,
    #[serde(default = "default_floor_t_max")]
    pub floor_t_max: f64,
    #[serde(default = "default_floor_count")]
    pub floor_count: u32,
}

fn yes() -> bool {
    true
}
fn default_fft_channel() -> u8 {
    3 // AccelAbs
}
fn default_floor_zeta() -> f64 {
    0.05
}
fn default_floor_t_min() -> f64 {
    0.02
}
fn default_floor_t_max() -> f64 {
    5.0
}
fn default_floor_count() -> u32 {
    100
}

impl Default for ThSettings {
    fn default() -> Self {
        Self {
            method: 0,
            dir: 0,
            dt: 0.01,
            duration: 10.0,
            gamma: 0.5,
            beta: 0.25,
            zeta: 0.05,
            pga: 2.0,
            scale_to_pga: true,
            n_modes: 12,
            source: GroundSource::Synthetic,
            record_path: String::new(),
            out_node: 0,
            fft_channel: default_fft_channel(),
            fft_hann: true,
            fft_demean: true,
            fft_f_max: 0.0,
            floor_zeta: default_floor_zeta(),
            floor_t_min: default_floor_t_min(),
            floor_t_max: default_floor_t_max(),
            floor_count: default_floor_count(),
        }
    }
}

/// Harmonic settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct HarmonicSettings {
    pub dir: u8,
    pub f_min: f64,
    pub f_max: f64,
    pub n_freq: u32,
    pub zeta: f64,
    /// Ground acceleration amplitude (m/s²).
    pub amplitude: f64,
    pub n_modes: u32,
    pub out_node: u32,
}

impl Default for HarmonicSettings {
    fn default() -> Self {
        Self {
            dir: 0,
            f_min: 0.1,
            f_max: 10.0,
            n_freq: 200,
            zeta: 0.02,
            amplitude: 1.0,
            n_modes: 12,
            out_node: 0,
        }
    }
}

/// Pushover settings.  Backbone defaults are partial (no verified
/// FEMA 356 table); every value is GUI-editable.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PushoverSettings {
    /// Lateral direction 0/1 = X/Y.
    pub dir: u8,
    /// 0 = mass×height pattern, 1 = uniform pattern.
    pub pattern: u8,
    /// Gravity load case id for the preload (u32::MAX = none).
    pub gravity_case: u32,
    pub target_disp: f64,
    pub steps: u32,
    /// Yield moment M_y (kN·m).
    pub yield_moment_knm: f64,
    /// Ultimate moment M_u (kN·m); 0 = 1.1·M_y.
    pub ultimate_moment_knm: f64,
    pub theta_y: f64,
    pub theta_u: f64,
    /// Control node id (0 = highest node).
    pub control_node: u32,
    /// Demand spectrum for the performance point: Ca / Cv (ATC-40,
    /// partial defaults) and effective weight factor α.
    pub demand_ca: f64,
    pub demand_cv: f64,
    /// F2: run the pushover with fibre elements (section +
    /// assignment from the Nonlinear dialog settings) instead of
    /// lumped hinges, via the nonlinear solver.
    pub use_fibre: bool,
}

impl Default for PushoverSettings {
    fn default() -> Self {
        Self {
            dir: 0,
            pattern: 0,
            gravity_case: 0,
            target_disp: 0.15,
            steps: 50,
            yield_moment_knm: 100.0,
            ultimate_moment_knm: 0.0,
            theta_y: 0.005,
            theta_u: 0.02,
            control_node: 0,
            demand_ca: 0.16,
            demand_cv: 0.24,
            use_fibre: false,
        }
    }
}

/// Load-case type for auto combinations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CaseType {
    Dead,
    Live,
    Wind,
    Seismic,
    Snow,
    Other,
}

impl CaseType {
    pub const ALL: [CaseType; 6] = [
        CaseType::Dead,
        CaseType::Live,
        CaseType::Wind,
        CaseType::Seismic,
        CaseType::Snow,
        CaseType::Other,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            CaseType::Dead => "Dead (D/G)",
            CaseType::Live => "Live (L/Q)",
            CaseType::Wind => "Wind (W)",
            CaseType::Seismic => "Seismic (E)",
            CaseType::Snow => "Snow (S)",
            CaseType::Other => "Other",
        }
    }
    /// Guess from the case name (DL/LL/WL/EQ…); the GUI mapping overrides.
    pub fn guess(name: &str) -> CaseType {
        let n = name.to_ascii_uppercase();
        if n.contains("EQ") || n.contains("SEIS") || n == "E" || n.contains("地震") {
            CaseType::Seismic
        } else if n.contains("WIND") || n == "WL" || n == "W" || n.contains("风") {
            CaseType::Wind
        } else if n.contains("SNOW") || n == "SL" || n.contains("雪") {
            CaseType::Snow
        } else if n.contains("LIVE") || n == "LL" || n == "L" || n.contains("活") {
            CaseType::Live
        } else if n.contains("DEAD") || n == "DL" || n == "D" || n == "G" || n.contains("恒") {
            CaseType::Dead
        } else {
            CaseType::Other
        }
    }
}

/// Auto-combination factors (GUI-editable; defaults partial /
/// verified-secondary — see module docs).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AutoComboSettings {
    /// 0 = GB 50068-2018, 1 = ASCE 7 LRFD, 2 = ASCE 7 ASD.
    pub code: u8,
    /// GB: γG unfavourable / favourable.
    pub gb_gamma_g: f64,
    pub gb_gamma_g_fav: f64,
    /// GB: γQ.
    pub gb_gamma_q: f64,
    /// GB: combination value coefficient ψc (live / wind / snow).
    pub gb_psi_live: f64,
    pub gb_psi_wind: f64,
    pub gb_psi_snow: f64,
    /// GB seismic combination: γG / γEh / ψ (gravity representative).
    pub gb_seis_gamma_g: f64,
    pub gb_seis_gamma_e: f64,
    pub gb_seis_psi: f64,
    /// ASCE: live-load factor in combos with W/E (0.5, or 1.0 for
    /// garages / public assembly — editable).
    pub asce_live_factor: f64,
    /// Case-type overrides `(case id, type)`.
    pub case_types: Vec<(u32, CaseType)>,
}

impl Default for AutoComboSettings {
    fn default() -> Self {
        Self {
            code: 0,
            gb_gamma_g: 1.3,
            gb_gamma_g_fav: 1.0,
            gb_gamma_q: 1.5,
            gb_psi_live: 0.7,
            gb_psi_wind: 0.6,
            gb_psi_snow: 0.7,
            gb_seis_gamma_g: 1.2,
            gb_seis_gamma_e: 1.3,
            gb_seis_psi: 0.5,
            asce_live_factor: 0.5,
            case_types: Vec::new(),
        }
    }
}

/// Lateral-load generator settings (partial defaults, all editable).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LateralSettings {
    /// 0 = GB 50009 wind, 1 = GB 50011 seismic ELF.
    pub kind: u8,
    /// Direction 0/1 = X/Y.
    pub dir: u8,
    /// Wind: basic wind pressure w0 (kN/m²).
    pub w0_knm2: f64,
    /// Wind: shape coefficient μs, gust factor βz, loaded width (m).
    pub mu_s: f64,
    pub beta_z: f64,
    pub width: f64,
    /// Wind: μz height exponent (terrain B ≈ 0.30, partial).
    pub mu_z_exp: f64,
    /// Seismic: αmax, Tg (s), damping ζ, period T1 (s; 0 = modal).
    pub alpha_max: f64,
    pub tg: f64,
    pub zeta: f64,
    pub period: f64,
    /// Seismic: equivalent-weight factor (0.85) and height exponent k.
    pub eq_factor: f64,
    pub height_exp: f64,
}

impl Default for LateralSettings {
    fn default() -> Self {
        Self {
            kind: 0,
            dir: 0,
            w0_knm2: 0.45,
            mu_s: 1.3,
            beta_z: 1.0,
            width: 12.0,
            mu_z_exp: 0.30,
            alpha_max: 0.16,
            tg: 0.40,
            zeta: 0.05,
            period: 0.0,
            eq_factor: 0.85,
            height_exp: 1.0,
        }
    }
}

/// All analysis-round settings.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct AnalysisRoundData {
    pub th: ThSettings,
    pub harmonic: HarmonicSettings,
    pub pushover: PushoverSettings,
    pub auto_combo: AutoComboSettings,
    pub lateral: LateralSettings,
}

impl AnalysisRoundData {
    pub fn is_default(&self) -> bool {
        self == &Self::default()
    }
}

// ---------------------------------------------------------------------------
// Ground motion
// ---------------------------------------------------------------------------

/// Deterministic synthetic ground acceleration (m/s²): filtered noise
/// (sum of decaying sinusoids, fixed seed) scaled to `pga`, with a
/// build-up/decay envelope.  For method checking, not a design record.
pub fn synthetic_record(dt: f64, duration: f64, pga: f64) -> Vec<f64> {
    let n = ((duration / dt).round() as usize).max(2) + 1;
    // LCG phases/frequencies, fixed seed → reproducible.
    let mut seed = 0x2545_F491_4F6C_DD1Du64;
    let mut rnd = move || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((seed >> 11) as f64) / (1u64 << 53) as f64
    };
    let comps: Vec<(f64, f64, f64)> = (0..40)
        .map(|_| {
            let f = 0.3 + 9.7 * rnd();
            let amp = 1.0 / (1.0 + f);
            let phase = 2.0 * std::f64::consts::PI * rnd();
            (f, amp, phase)
        })
        .collect();
    let mut out: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 * dt;
            let env = (t / (0.15 * duration)).min(1.0)
                * (-((t - 0.35 * duration).max(0.0)) / (0.35 * duration)).exp();
            env * comps
                .iter()
                .map(|(f, a, p)| a * (2.0 * std::f64::consts::PI * f * t + p).sin())
                .sum::<f64>()
        })
        .collect();
    let peak = out.iter().map(|v| v.abs()).fold(0.0, f64::max);
    if peak > 0.0 {
        for v in &mut out {
            *v *= pga / peak;
        }
    }
    out
}

/// Parse an acceleration record: one column (accel, dt from the dialog)
/// or two columns (time, accel; dt detected).  Comment lines (`#`, `;`,
/// `%`) and non-numeric headers are skipped.  Returns `(dt, accel)`.
pub fn parse_record(text: &str, fallback_dt: f64) -> Result<(f64, Vec<f64>), String> {
    let mut times = Vec::new();
    let mut accel = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with(['#', ';', '%']) {
            continue;
        }
        let nums: Vec<f64> = line
            .split(|c: char| c == ',' || c == '\t' || c.is_whitespace())
            .filter(|s| !s.is_empty())
            .filter_map(|s| s.parse::<f64>().ok())
            .collect();
        match nums.len() {
            0 => continue,
            1 => accel.push(nums[0]),
            _ => {
                times.push(nums[0]);
                accel.push(nums[1]);
            }
        }
    }
    if accel.len() < 2 {
        return Err(trf!(
            "acceleration record: fewer than 2 numeric samples",
            "加速度记录：数值采样少于 2 个"
        ));
    }
    let dt = if times.len() == accel.len() && times.len() > 1 {
        let d = (times[times.len() - 1] - times[0]) / (times.len() - 1) as f64;
        if d > 0.0 { d } else { fallback_dt }
    } else {
        fallback_dt
    };
    Ok((dt, accel))
}

// ---------------------------------------------------------------------------
// Runners on the edit model
// ---------------------------------------------------------------------------

fn highest_node(model: &EditModel) -> Option<usize> {
    model
        .nodes()
        .iter()
        .enumerate()
        .max_by(|a, b| {
            a.1.z
                .partial_cmp(&b.1.z)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
}

fn node_index(model: &EditModel, id: u32) -> usize {
    if id != 0 {
        if let Some(i) = model.node_index(NodeId(id)) {
            return i;
        }
    }
    highest_node(model).unwrap_or(0)
}

/// Output bundle of one analysis-round run (job payload / GUI state).
#[derive(Debug, Clone)]
pub enum AnalysisRoundOutput {
    TimeHistory {
        result: Box<TimeHistoryResult>,
        node: usize,
        dir: usize,
        method: u8,
    },
    Harmonic {
        result: Box<HarmonicResult>,
        node: usize,
        dir: usize,
    },
    Nonlinear {
        output: Box<NonlinearOutput>,
    },
    NonlinearTimeHistory {
        output: Box<NonlinearThOutput>,
        node: usize,
        dir: usize,
    },
    Optimize {
        proposal: Box<crate::section_optimize::OptimizeProposal>,
    },
    Pushover {
        result: Box<PushoverResult>,
        /// Capacity spectrum (Sd m, Sa g) and performance point.
        capacity: Vec<[f64; 2]>,
        demand: Vec<[f64; 2]>,
        performance: Option<[f64; 2]>,
    },
}

impl AnalysisRoundOutput {
    pub fn summary(&self) -> String {
        match self {
            AnalysisRoundOutput::TimeHistory { result, method, .. } => trf!(
                "Time history ({}): {} steps, peak |u| = {:.4} m at t = {:.2} s",
                "时程分析（{}）：{} 步，峰值 |u| = {:.4} m，t = {:.2} s",
                if *method == 0 {
                    "Newmark direct"
                } else {
                    "modal"
                },
                result.times.len(),
                result.peak_disp,
                result.peak_time
            ),
            AnalysisRoundOutput::Harmonic { result, .. } => trf!(
                "Harmonic sweep: {} frequencies, resonances at {:?} Hz",
                "谐响应扫频：{} 个频率，共振频率 {:?} Hz",
                result.freqs_hz.len(),
                result
                    .resonances_hz
                    .iter()
                    .map(|f| format!("{f:.2}"))
                    .collect::<Vec<_>>()
            ),
            AnalysisRoundOutput::Nonlinear { output } => output.summary(),
            AnalysisRoundOutput::NonlinearTimeHistory { output, .. } => output.summary(),
            AnalysisRoundOutput::Optimize { proposal } => proposal.summary(),
            AnalysisRoundOutput::Pushover {
                result,
                performance,
                ..
            } => trf!(
                "Pushover: {} hinges, peak base shear {:.1} kN at {:.3} m{}",
                "推覆分析：{} 个铰，峰值基底剪力 {:.1} kN，位移 {:.3} m{}",
                result.hinges.len(),
                result.peak_shear / 1000.0,
                result.final_disp,
                match performance {
                    Some(p) => format!(", performance point Sd={:.3} m Sa={:.3} g", p[0], p[1]),
                    None => String::new(),
                }
            ),
        }
    }
}

/// Run the time-history analysis from the stored settings.  `record`
/// overrides the synthetic record when the source is a file (the GUI
/// reads the file; the runner stays IO-free).
pub fn run_time_history(
    model: &EditModel,
    record: Option<(f64, Vec<f64>)>,
) -> Result<AnalysisRoundOutput, String> {
    let s = model.loads().analysis_round.th.clone();
    let first = model
        .load_cases()
        .first()
        .ok_or_else(|| trf!("no load case", "没有荷载工况"))?
        .id;
    let frame = model
        .to_frame_model_for_case(first)
        .map_err(|e| e.message())?;
    let mass = model.mass_input()?;
    let (dt, mut accel) = match (s.source, record) {
        (GroundSource::File, Some((dt, a))) => (dt, a),
        (GroundSource::File, None) => {
            return Err(trf!(
                "ground-motion file not read — check the record path",
                "地震波文件未读取——请检查记录路径"
            ));
        }
        _ => (s.dt, synthetic_record(s.dt, s.duration, s.pga)),
    };
    if s.scale_to_pga {
        let peak = accel.iter().map(|v| v.abs()).fold(0.0, f64::max);
        if peak > 0.0 && (peak - s.pga).abs() > 1e-12 {
            for v in &mut accel {
                *v *= s.pga / peak;
            }
        }
    }
    let dir = (s.dir.min(2)) as usize;
    if s.method == 2 {
        let output = run_nonlinear_th(model, dt, accel, dir, s.gamma, s.beta, s.zeta)?;
        return Ok(AnalysisRoundOutput::NonlinearTimeHistory {
            output: Box::new(output),
            node: node_index(model, s.out_node),
            dir,
        });
    }
    let mut d = [0.0; 3];
    d[dir] = 1.0;
    let exc = ThExcitation::Ground { dir: d, accel };
    // Rayleigh anchored at modes 1 and 2 (direct method).
    let solver = FrameSolver3D::from_model(&frame).map_err(|e| format!("{e}"))?;
    let rayleigh = match modal_analysis_with(&solver, &mass, 2, EigenOptions::default()) {
        Ok(m) if m.omega.len() >= 2 => rayleigh_from_freqs(s.zeta, m.omega[0], m.omega[1]),
        Ok(m) if m.omega.len() == 1 => rayleigh_from_freqs(s.zeta, m.omega[0], m.omega[0]),
        _ => [0.0, 0.0],
    };
    let opts = TimeHistoryOptions {
        dt,
        gamma: s.gamma,
        beta: s.beta,
        rayleigh,
        zeta: s.zeta,
        ..Default::default()
    };
    let result = if s.method == 0 {
        time_history_direct(&frame, &mass, &exc, &opts)
    } else {
        time_history_modal(&frame, &mass, &exc, s.n_modes as usize, &opts)
    }
    .map_err(|e| format!("{e}"))?;
    Ok(AnalysisRoundOutput::TimeHistory {
        node: node_index(model, s.out_node),
        dir,
        method: s.method,
        result: Box::new(result),
    })
}

/// Run the harmonic sweep from the stored settings.
pub fn run_harmonic(model: &EditModel) -> Result<AnalysisRoundOutput, String> {
    let s = model.loads().analysis_round.harmonic.clone();
    let first = model
        .load_cases()
        .first()
        .ok_or_else(|| trf!("no load case", "没有荷载工况"))?
        .id;
    let frame = model
        .to_frame_model_for_case(first)
        .map_err(|e| e.message())?;
    let mass = model.mass_input()?;
    let dir = (s.dir.min(2)) as usize;
    let mut d = [0.0; 3];
    d[dir] = 1.0;
    let exc = ThExcitation::Ground {
        dir: d,
        accel: vec![s.amplitude],
    };
    let n = s.n_freq.max(2) as usize;
    let freqs: Vec<f64> = (0..n)
        .map(|i| s.f_min + (s.f_max - s.f_min) * i as f64 / (n - 1) as f64)
        .collect();
    let result = harmonic_response(&frame, &mass, &exc, &freqs, s.n_modes as usize, s.zeta)
        .map_err(|e| format!("{e}"))?;
    Ok(AnalysisRoundOutput::Harmonic {
        node: node_index(model, s.out_node),
        dir,
        result: Box::new(result),
    })
}

/// Nodal mass per node (kg) from the mass input (line masses lumped half
/// to each end + nodal masses), for patterns and lateral generators.
pub fn nodal_masses(model: &EditModel) -> Result<Vec<f64>, String> {
    let mass = model.mass_input()?;
    let mut out = vec![0.0; model.n_nodes()];
    for (mi, m) in model.members().iter().enumerate() {
        let mbar = mass.member_line_mass.get(mi).copied().unwrap_or(0.0);
        if mbar == 0.0 {
            continue;
        }
        let len = model.member_length(m.id).unwrap_or(0.0);
        if let (Some(i), Some(j)) = (model.node_index(m.node_i), model.node_index(m.node_j)) {
            out[i] += 0.5 * mbar * len;
            out[j] += 0.5 * mbar * len;
        }
    }
    for &(node, v) in &mass.nodal {
        if node < out.len() {
            out[node] += v[0].max(v[1]).max(v[2]);
        }
    }
    Ok(out)
}

/// Run the pushover analysis from the stored settings.
pub fn run_pushover(model: &EditModel) -> Result<AnalysisRoundOutput, String> {
    let s = model.loads().analysis_round.pushover.clone();
    let first = model
        .load_cases()
        .first()
        .ok_or_else(|| trf!("no load case", "没有荷载工况"))?
        .id;
    let frame = model
        .to_frame_model_for_case(first)
        .map_err(|e| e.message())?;
    let dir = (s.dir.min(1)) as usize;
    let masses = nodal_masses(model)?;
    let z_min = model
        .nodes()
        .iter()
        .map(|n| n.z)
        .fold(f64::INFINITY, f64::min);
    let mut pattern = vec![0.0; frame.n_dof()];
    let mut total = 0.0;
    for (i, node) in model.nodes().iter().enumerate() {
        let w = if s.pattern == 0 {
            masses[i] * (node.z - z_min).max(0.0)
        } else {
            masses[i]
        };
        pattern[6 * i + dir] = w;
        total += w;
    }
    if total <= 0.0 {
        return Err(trf!(
            "pushover pattern is zero — define masses (Structure Type / nodal masses)",
            "推覆荷载模式为零——请先定义质量（结构类型/节点质量）"
        ));
    }
    for v in &mut pattern {
        *v /= total;
    }
    // Gravity preload from the chosen case's load vector.
    let gravity =
        if s.gravity_case != u32::MAX && model.load_case(LoadCaseId(s.gravity_case)).is_some() {
            let gframe = model
                .to_frame_model_for_case(LoadCaseId(s.gravity_case))
                .map_err(|e| e.message())?;
            FrameSolver3D::from_model(&gframe)
                .map_err(|e| format!("{e}"))?
                .load_vector_global()
        } else {
            Vec::new()
        };
    let control = node_index(model, s.control_node);
    if s.use_fibre {
        // F2 fibre pushover: displacement-controlled nonlinear run
        // with the fibre definition/assignment from the nonlinear
        // settings; pattern is normalised (sum = 1) so lambda is
        // the base shear.
        let nl = model.loads().nonlinear.clone();
        if nl.fibre.assign_mode == 0 {
            return Err(trf!(
                "fibre pushover is on but fibre assignment is off — enable it in the Fibre Section dialog",
                "已开启纤维推覆，但纤维指定为关闭——请在纤维截面对话框中启用"
            ));
        }
        let section = nl.fibre.build_section()?;
        let mut fibres = Vec::new();
        let wanted: Vec<usize> = if nl.fibre.assign_mode == 1 {
            (0..model.members().len()).collect()
        } else {
            nl.fibre
                .member_ids
                .iter()
                .filter_map(|id| model.member_index(crate::edit_model::MemberId(*id)))
                .collect()
        };
        for mi in wanted {
            if model.members()[mi].releases.iter().any(|r| *r)
                || fibres
                    .iter()
                    .any(|f: &structural_analysis::FibreAssignment| f.member == mi)
            {
                continue;
            }
            fibres.push(structural_analysis::FibreAssignment {
                member: mi,
                section: section.clone(),
                ip_count: nl.fibre.ip_count.clamp(2, 12) as usize,
                sub_elements: nl.fibre.sub_elements.clamp(1, 16) as usize,
            });
        }
        if fibres.is_empty() {
            return Err(trf!(
                "fibre pushover: no eligible members (all released or not found)",
                "纤维推覆：没有可用单元（全部释放或未找到）"
            ));
        }
        let opts = structural_analysis::NonlinearOptions {
            pattern,
            gravity,
            control_dof: 6 * control + dir,
            target_disp: s.target_disp,
            steps: s.steps.max(1) as usize,
            control: structural_analysis::ControlMode::Displacement,
            fibres,
            hysteresis: nl.hysteresis.params(),
            ..Default::default()
        };
        let r = structural_analysis::nonlinear_frame(&frame, &opts).map_err(|e| format!("{e}"))?;
        let mut warnings = r.warnings.clone();
        warnings.push(trf!(
            "fibre pushover via the nonlinear solver (displacement-based fibre elements, partial); hinge sequence not reported",
            "纤维推覆经非线性求解器计算（位移型纤维单元，partial）；不报告铰序"
        ));
        let result = PushoverResult {
            curve: r.curve.clone(),
            displacements: r.displacements.clone(),
            hinges: Vec::new(),
            mechanism: r.mechanism,
            peak_shear: r.curve.iter().map(|p| p[1].abs()).fold(0.0, f64::max),
            final_disp: r.final_disp,
            warnings,
        };
        let weight: f64 = masses.iter().sum::<f64>() * crate::edit_model::GRAVITY;
        let capacity = capacity_spectrum(&result.curve, 1.3, 0.8 * weight);
        let demand: Vec<[f64; 2]> = (0..=40)
            .map(|i| {
                let sd = 0.005 + i as f64 * 0.01;
                let sa = (2.5 * s.demand_ca).min(
                    s.demand_cv * s.demand_cv / (4.0 * std::f64::consts::PI.powi(2) * sd.max(1e-6))
                        * 9.80665,
                );
                [sd, sa]
            })
            .collect();
        let performance = performance_point(&capacity, &demand);
        return Ok(AnalysisRoundOutput::Pushover {
            result: Box::new(result),
            capacity,
            demand,
            performance,
        });
    }
    let opts = PushoverOptions {
        pattern,
        gravity,
        control_dof: 6 * control + dir,
        target_disp: s.target_disp,
        yield_moment: s.yield_moment_knm * 1000.0,
        ultimate_moment: s.ultimate_moment_knm * 1000.0,
        theta_y: s.theta_y,
        theta_u: s.theta_u,
        steps: s.steps.max(1) as usize,
        ..Default::default()
    };
    let result = pushover(&frame, &opts).map_err(|e| format!("{e}"))?;
    // Capacity spectrum: Γ·φ_roof ≈ 1.3, α·W ≈ 0.8·W (ATC-40 typical,
    // partial); demand from Ca/Cv.
    let weight: f64 = masses.iter().sum::<f64>() * crate::edit_model::GRAVITY;
    let capacity = capacity_spectrum(&result.curve, 1.3, 0.8 * weight);
    let demand: Vec<[f64; 2]> = (0..=40)
        .map(|i| {
            let sd = 0.005 + i as f64 * 0.01;
            // ATC-40 demand: Sa = min(2.5·Ca, Cv²/(4π²·Sd))… simplified
            // constant-velocity branch Sa = Cv/(2π·√(Sd·g))·g — kept as
            // the editable Ca/Cv shape below (partial).
            let sa = (2.5 * s.demand_ca).min(
                s.demand_cv * s.demand_cv / (4.0 * std::f64::consts::PI.powi(2) * sd.max(1e-6))
                    * 9.80665,
            );
            [sd, sa]
        })
        .collect();
    let performance = performance_point(&capacity, &demand);
    Ok(AnalysisRoundOutput::Pushover {
        result: Box::new(result),
        capacity,
        demand,
        performance,
    })
}

// ---------------------------------------------------------------------------
// CSV export
// ---------------------------------------------------------------------------

/// CSV of a time-history output (selected node/direction + base
/// shear).  PP2a: the acceleration columns are split into relative
/// (what the solver stores), absolute (relative + ground) and the
/// ground excitation itself — the old single `accel_m_s2` column was
/// relative acceleration and read as absolute.
pub fn th_csv(result: &TimeHistoryResult, node: usize, dir: usize) -> String {
    let mut out = String::from(
        "time_s,disp_m,vel_m_s,accel_rel_m_s2,accel_abs_m_s2,ground_accel_m_s2,base_shear_x_N,base_shear_y_N,base_shear_z_N\n",
    );
    for i in 0..result.times.len() {
        let dof = 6 * node + dir;
        let rel = result.accel[i].get(dof).copied().unwrap_or(0.0);
        let ground = result.ground_accel.get(i).map_or(0.0, |g| g[dir.min(2)]);
        out.push_str(&format!(
            "{:.6},{:.8e},{:.8e},{:.8e},{:.8e},{:.8e},{:.3},{:.3},{:.3}\n",
            result.times[i],
            result.disp[i].get(dof).copied().unwrap_or(0.0),
            result.vel[i].get(dof).copied().unwrap_or(0.0),
            rel,
            rel + ground,
            ground,
            result.base_shear[i][0],
            result.base_shear[i][1],
            result.base_shear[i][2]
        ));
    }
    out
}

/// CSV of a nonlinear time-history output (F4).
pub fn nonlinear_th_csv(out: &NonlinearThOutput, node: usize, dir: usize) -> String {
    let r = &out.result;
    let mut s = String::from(
        "time_s,disp_m,vel_m_s,accel_rel_m_s2,accel_abs_m_s2,ground_accel_m_s2,base_shear_x_N,base_shear_y_N,base_shear_z_N\n",
    );
    for i in 0..r.times.len() {
        let dof = 6 * node + dir;
        let rel = r.accel[i].get(dof).copied().unwrap_or(0.0);
        let ground = r.ground_accel.get(i).map_or(0.0, |g| g[dir.min(2)]);
        s.push_str(&format!(
            "{:.6},{:.8e},{:.8e},{:.8e},{:.8e},{:.8e},{:.3},{:.3},{:.3}\n",
            r.times[i],
            r.disp[i].get(dof).copied().unwrap_or(0.0),
            r.vel[i].get(dof).copied().unwrap_or(0.0),
            rel,
            rel + ground,
            ground,
            r.base_shear[i][0],
            r.base_shear[i][1],
            r.base_shear[i][2]
        ));
    }
    s.push_str("\ndevice_id,dir,deform_mm,force_kN,peak_deform_mm,peak_force_kN,dissipated_J\n");
    for d in &out.devices {
        s.push_str(&format!(
            "{},{},{:.3},{:.3},{:.3},{:.3},{:.1}\n",
            d.device_id,
            d.dir,
            d.deform_mm,
            d.force_kn,
            d.peak_deform_mm,
            d.peak_force_kn,
            d.dissipated_j
        ));
    }
    if !out.hysteresis.is_empty() {
        s.push('\n');
        s.push_str(&crate::nonlinear::hysteresis_csv(out));
    }
    s
}

/// CSV of a harmonic output (selected node/direction amplitude/phase).
pub fn harmonic_csv(result: &HarmonicResult, node: usize, dir: usize) -> String {
    let mut out = String::from("freq_hz,amplitude_m,phase_rad,peak_amplitude_m\n");
    for i in 0..result.freqs_hz.len() {
        let dof = 6 * node + dir;
        out.push_str(&format!(
            "{:.6},{:.8e},{:.6},{:.8e}\n",
            result.freqs_hz[i],
            result.amplitude[i].get(dof).copied().unwrap_or(0.0),
            result.phase[i].get(dof).copied().unwrap_or(0.0),
            result.peak[i]
        ));
    }
    out
}

/// CSV of a pushover capacity curve + hinge sequence.
pub fn pushover_csv(result: &PushoverResult) -> String {
    let mut out = String::from("control_disp_m,base_shear_N\n");
    for p in &result.curve {
        out.push_str(&format!("{:.8e},{:.3}\n", p[0], p[1]));
    }
    out.push_str("\nhinge,member,end,axis,lambda,control_disp_m,yield_moment_Nm\n");
    for (i, h) in result.hinges.iter().enumerate() {
        out.push_str(&format!(
            "{},{},{},{},{:.3},{:.8e},{:.1}\n",
            i + 1,
            h.member,
            h.end,
            h.axis,
            h.lambda,
            h.control_disp,
            h.moment
        ));
    }
    out
}

// ---------------------------------------------------------------------------
// Auto load combinations
// ---------------------------------------------------------------------------

/// One generated combination (preview before applying).
#[derive(Debug, Clone, PartialEq)]
pub struct GeneratedCombo {
    pub name: String,
    pub terms: Vec<(u32, f64)>,
}

fn cases_of(model: &EditModel, s: &AutoComboSettings, kind: CaseType) -> Vec<u32> {
    model
        .load_cases()
        .iter()
        .filter(|c| {
            let t = s
                .case_types
                .iter()
                .find(|(id, _)| *id == c.id.0)
                .map(|(_, t)| *t)
                .unwrap_or_else(|| CaseType::guess(&c.name));
            t == kind
        })
        .map(|c| c.id.0)
        .collect()
}

/// Generate code combinations from the typed load cases.  Factors are
/// the editable settings; defaults partial / verified-secondary.
pub fn generate_combinations(model: &EditModel) -> Vec<GeneratedCombo> {
    let s = &model.loads().analysis_round.auto_combo;
    let d = cases_of(model, s, CaseType::Dead);
    let l = cases_of(model, s, CaseType::Live);
    let w = cases_of(model, s, CaseType::Wind);
    let e = cases_of(model, s, CaseType::Seismic);
    let sn = cases_of(model, s, CaseType::Snow);
    let mut out: Vec<GeneratedCombo> = Vec::new();
    let mut push = |name: String, terms: Vec<(u32, f64)>| {
        let terms: Vec<(u32, f64)> = terms.into_iter().filter(|(_, f)| *f != 0.0).collect();
        if !terms.is_empty() {
            out.push(GeneratedCombo { name, terms });
        }
    };
    let scale =
        |cases: &[u32], f: f64| -> Vec<(u32, f64)> { cases.iter().map(|&c| (c, f)).collect() };
    match s.code {
        0 => {
            // GB 50068-2018 fundamental combinations (partial defaults):
            // γG·G + γQ·Q1 + ΣγQ·ψc·Qi, each variable action leading.
            let vars: Vec<(&[u32], f64, &str)> = vec![
                (&l, s.gb_psi_live, "L"),
                (&w, s.gb_psi_wind, "W"),
                (&sn, s.gb_psi_snow, "S"),
            ];
            for (lead, _, lname) in &vars {
                if lead.is_empty() {
                    continue;
                }
                let mut terms = scale(&d, s.gb_gamma_g);
                terms.extend(scale(lead, s.gb_gamma_q));
                for (other, psi, _) in &vars {
                    if !std::ptr::eq(*other, *lead) {
                        terms.extend(scale(other, s.gb_gamma_q * psi));
                    }
                }
                push(format!("GB-ULS-{lname}"), terms);
            }
            // Favourable permanent action.
            let mut terms = scale(&d, s.gb_gamma_g_fav);
            terms.extend(scale(&l, s.gb_gamma_q));
            terms.extend(scale(&w, s.gb_gamma_q * s.gb_psi_wind));
            push("GB-ULS-fav".into(), terms);
            // Seismic combination γG·G + γEh·E + ψ·L (GB 50011 style).
            if !e.is_empty() {
                let mut terms = scale(&d, s.gb_seis_gamma_g);
                terms.extend(scale(&e, s.gb_seis_gamma_e));
                terms.extend(scale(&l, s.gb_seis_psi));
                push("GB-SEIS".into(), terms);
                let mut terms = scale(&d, s.gb_seis_gamma_g);
                terms.extend(scale(&e, -s.gb_seis_gamma_e));
                terms.extend(scale(&l, s.gb_seis_psi));
                push("GB-SEIS-neg".into(), terms);
            }
            // Serviceability: characteristic / quasi-permanent.
            let mut terms = scale(&d, 1.0);
            terms.extend(scale(&l, 1.0));
            terms.extend(scale(&w, s.gb_psi_wind));
            push("GB-SLS-char".into(), terms);
            let mut terms = scale(&d, 1.0);
            terms.extend(scale(&l, s.gb_psi_live));
            push("GB-SLS-quasi".into(), terms);
        }
        1 => {
            // ASCE 7 LRFD (partial defaults, editable live factor).
            let lf = s.asce_live_factor;
            push("ASCE-LRFD-1".into(), scale(&d, 1.4));
            let mut t = scale(&d, 1.2);
            t.extend(scale(&l, 1.6));
            t.extend(scale(&sn, 0.5));
            push("ASCE-LRFD-2".into(), t);
            let mut t = scale(&d, 1.2);
            t.extend(scale(&sn, 1.6));
            t.extend(scale(&l, 1.0));
            push("ASCE-LRFD-3".into(), t);
            let mut t = scale(&d, 1.2);
            t.extend(scale(&w, 1.0));
            t.extend(scale(&l, lf));
            t.extend(scale(&sn, 0.5));
            push("ASCE-LRFD-4".into(), t);
            let mut t = scale(&d, 1.2);
            t.extend(scale(&e, 1.0));
            t.extend(scale(&l, lf));
            t.extend(scale(&sn, 0.2));
            push("ASCE-LRFD-5".into(), t);
            let mut t = scale(&d, 0.9);
            t.extend(scale(&w, 1.0));
            push("ASCE-LRFD-6".into(), t);
            let mut t = scale(&d, 0.9);
            t.extend(scale(&e, 1.0));
            push("ASCE-LRFD-7".into(), t);
        }
        _ => {
            // ASCE 7 ASD.
            push("ASCE-ASD-1".into(), scale(&d, 1.0));
            let mut t = scale(&d, 1.0);
            t.extend(scale(&l, 1.0));
            push("ASCE-ASD-2".into(), t);
            let mut t = scale(&d, 1.0);
            t.extend(scale(&sn, 1.0));
            push("ASCE-ASD-3".into(), t);
            let mut t = scale(&d, 1.0);
            t.extend(scale(&l, 0.75));
            t.extend(scale(&w, 0.75 * 0.6));
            push("ASCE-ASD-4".into(), t);
            let mut t = scale(&d, 1.0);
            t.extend(scale(&w, 0.6));
            push("ASCE-ASD-5".into(), t);
            let mut t = scale(&d, 1.0);
            t.extend(scale(&e, 0.7));
            push("ASCE-ASD-6".into(), t);
            let mut t = scale(&d, 0.6);
            t.extend(scale(&w, 0.6));
            push("ASCE-ASD-7".into(), t);
            let mut t = scale(&d, 0.6);
            t.extend(scale(&e, 0.7));
            push("ASCE-ASD-8".into(), t);
        }
    }
    out
}

/// Apply generated combinations (skipping names that already exist).
/// Returns how many were added.  Undoable via the caller's snapshot.
pub fn apply_combinations(
    model: &mut EditModel,
    combos: &[GeneratedCombo],
) -> Result<usize, String> {
    let mut added = 0;
    for c in combos {
        if model.combinations().iter().any(|x| x.name == c.name) {
            continue;
        }
        let id = model
            .add_load_combination(&c.name)
            .map_err(|e| e.message())?;
        let terms: Vec<ComboTerm> = c
            .terms
            .iter()
            .map(|&(case, factor)| ComboTerm {
                case: LoadCaseId(case),
                factor,
            })
            .collect();
        model
            .set_combination_terms(id, terms)
            .map_err(|e| e.message())?;
        added += 1;
    }
    Ok(added)
}

// ---------------------------------------------------------------------------
// Lateral load generators
// ---------------------------------------------------------------------------

/// Storey levels: nodes grouped by height (1 cm tolerance), ascending.
fn levels(model: &EditModel) -> Vec<(f64, Vec<usize>)> {
    let mut out: Vec<(f64, Vec<usize>)> = Vec::new();
    for (i, n) in model.nodes().iter().enumerate() {
        if let Some(l) = out.iter_mut().find(|(z, _)| (z - n.z).abs() < 0.01) {
            l.1.push(i);
        } else {
            out.push((n.z, vec![i]));
        }
    }
    out.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    out
}

/// Wind storey forces (GB 50009 basic): w_k = βz·μs·μz·w0,
/// μz = max(1, (z/10)^exp) (terrain-B style, partial), force per level
/// = w_k × width × tributary height.  Returns `(level z, force N)`.
pub fn wind_storey_forces(model: &EditModel) -> Vec<(f64, f64)> {
    let s = &model.loads().analysis_round.lateral;
    let lv = levels(model);
    let z0 = lv.first().map(|l| l.0).unwrap_or(0.0);
    lv.iter()
        .enumerate()
        .map(|(i, (z, _))| {
            let h = z - z0;
            let trib = if lv.len() == 1 {
                h.max(1.0)
            } else if i == 0 {
                0.5 * (lv[1].0 - z)
            } else if i == lv.len() - 1 {
                0.5 * (z - lv[i - 1].0)
            } else {
                0.5 * (lv[i + 1].0 - lv[i - 1].0)
            };
            let mu_z = (h / 10.0).powf(s.mu_z_exp).max(1.0);
            let wk = s.beta_z * s.mu_s * mu_z * s.w0_knm2 * 1000.0; // N/m²
            (*z, wk * s.width * trib)
        })
        .collect()
}

/// Seismic equivalent-lateral-force storey forces (GB 50011):
/// F_Ek = α(T1)·c·G_eq, F_i = F_Ek·G_i·H_i^k / ΣG_j·H_j^k.
/// Returns `(level z, force N, alpha, period)`.
#[allow(clippy::type_complexity)]
pub fn seismic_storey_forces(model: &EditModel) -> Result<(Vec<(f64, f64)>, f64, f64), String> {
    let s = model.loads().analysis_round.lateral.clone();
    let masses = nodal_masses(model)?;
    let lv = levels(model);
    let z0 = lv.first().map(|l| l.0).unwrap_or(0.0);
    let period = if s.period > 0.0 {
        s.period
    } else {
        // First modal period when available.
        let first = model
            .load_cases()
            .first()
            .ok_or_else(|| trf!("no load case", "没有荷载工况"))?
            .id;
        let frame = model
            .to_frame_model_for_case(first)
            .map_err(|e| e.message())?;
        let mass = model.mass_input()?;
        let solver = FrameSolver3D::from_model(&frame).map_err(|e| format!("{e}"))?;
        match modal_analysis_with(&solver, &mass, 1, EigenOptions::default()) {
            Ok(m) if !m.period.is_empty() => m.period[0],
            _ => 0.5,
        }
    };
    // GB 50011 §5.1.5 α(T) with editable αmax / Tg / ζ (same shape as
    // dynamics::gb50011_alpha, which takes them from tables).
    let (am, tg, z) = (s.alpha_max, s.tg.max(0.01), s.zeta);
    let gamma = 0.9 + (0.05 - z) / (0.3 + 6.0 * z);
    let eta1 = (0.02 + (0.05 - z) / (4.0 + 32.0 * z)).max(0.0);
    let eta2 = (1.0 + (0.05 - z) / (0.08 + 1.6 * z)).max(0.55);
    let alpha = if period < 0.1 {
        am * (0.45 + (10.0 * eta2 - 4.5) * period)
    } else if period <= tg {
        eta2 * am
    } else if period <= 5.0 * tg {
        (tg / period).powf(gamma) * eta2 * am
    } else {
        (eta2 * 0.2f64.powf(gamma) - eta1 * (period - 5.0 * tg)) * am
    };
    let g = crate::edit_model::GRAVITY;
    let level_weight: Vec<f64> = lv
        .iter()
        .map(|(_, nodes)| nodes.iter().map(|&i| masses[i]).sum::<f64>() * g)
        .collect();
    let total: f64 = level_weight.iter().sum();
    if total <= 0.0 {
        return Err(trf!(
            "seismic generator: total weight is zero — define masses first",
            "地震生成器：总重力为零——请先定义质量"
        ));
    }
    let f_ek = alpha * s.eq_factor * total;
    let denom: f64 = lv
        .iter()
        .zip(&level_weight)
        .map(|((z, _), w)| w * (z - z0).max(0.0).powf(s.height_exp))
        .sum();
    let forces: Vec<(f64, f64)> = lv
        .iter()
        .zip(&level_weight)
        .map(|((z, _), w)| {
            let f = if denom > 0.0 {
                f_ek * w * (z - z0).max(0.0).powf(s.height_exp) / denom
            } else {
                0.0
            };
            (*z, f)
        })
        .collect();
    Ok((forces, alpha, period))
}

/// Generate the lateral load case from the settings (new case, nodal
/// loads distributed over each level's nodes by mass, equal share when
/// massless).  Returns the case name.  Undoable via caller's snapshot.
pub fn generate_lateral_case(model: &mut EditModel) -> Result<String, String> {
    let s = model.loads().analysis_round.lateral.clone();
    let forces = if s.kind == 0 {
        wind_storey_forces(model)
    } else {
        seismic_storey_forces(model)?.0
    };
    let base = if s.kind == 0 { "WIND-GEN" } else { "SEIS-GEN" };
    let mut name = base.to_string();
    let mut k = 2;
    while model.load_cases().iter().any(|c| c.name == name) {
        name = format!("{base}-{k}");
        k += 1;
    }
    let case = model.add_load_case(&name).map_err(|e| e.message())?;
    let masses = nodal_masses(model).unwrap_or_else(|_| vec![0.0; model.n_nodes()]);
    let lv = levels(model);
    let dir = (s.dir.min(1)) as usize;
    model.set_active_case(case).map_err(|e| e.message())?;
    for ((z, nodes), (_, force)) in lv.iter().zip(&forces) {
        let _ = z;
        if *force == 0.0 || nodes.is_empty() {
            continue;
        }
        let msum: f64 = nodes.iter().map(|&i| masses[i]).sum();
        for &i in nodes {
            let share = if msum > 0.0 {
                masses[i] / msum
            } else {
                1.0 / nodes.len() as f64
            };
            let mut f = [0.0; 6];
            f[dir] = force * share;
            let id = model.nodes()[i].id;
            model
                .set_nodal_load(id, NodalLoadSpec::new(f[0], f[1], f[2], 0.0, 0.0, 0.0))
                .map_err(|e| e.message())?;
        }
    }
    Ok(name)
}

// ---------------------------------------------------------------------------
// Vehicle library presets (partial / verified-secondary, editable after
// insertion through the existing vehicle dialog)
// ---------------------------------------------------------------------------

/// One library preset: name, kind, note (verification status).
pub struct VehiclePreset {
    pub name: &'static str,
    pub kind: VehicleKind,
    pub note: &'static str,
}

/// HL-93 / EN 1991-2 LM1 / AS 5100 SM1600 presets.  Axle trains and
/// lane loads are separate entries (the moving-load engine takes one
/// vehicle per case; combine truck + lane by superposition of cases —
/// partial).  Values from secondary sources, labelled partial.
pub fn vehicle_presets() -> Vec<VehiclePreset> {
    let truck = |axles: &[(f64, f64)]| VehicleKind::UserTruck {
        axles: axles.iter().map(|&(d, p)| [d, p * 1000.0]).collect(),
    };
    let lane = |q_knm: f64| VehicleKind::UserLane {
        q: q_knm * 1000.0,
        p: 0.0,
        p_shear: 0.0,
    };
    vec![
        VehiclePreset {
            name: "HL-93 design truck",
            kind: truck(&[(0.0, 35.0), (4.3, 145.0), (4.3, 145.0)]),
            note: "AASHTO LRFD 3.6.1.2 (secondary): 35/145/145 kN, rear spacing 4.3–9.0 m variable (4.3 used, editable); IM 33% not included",
        },
        VehiclePreset {
            name: "HL-93 design tandem",
            kind: truck(&[(0.0, 110.0), (1.2, 110.0)]),
            note: "AASHTO LRFD 3.6.1.2 (secondary): 2×110 kN at 1.2 m; IM 33% not included",
        },
        VehiclePreset {
            name: "HL-93 lane load",
            kind: lane(9.3),
            note: "AASHTO LRFD 3.6.1.2 (secondary): 9.3 kN/m over 3.0 m lane",
        },
        VehiclePreset {
            name: "EN LM1 lane 1 tandem",
            kind: truck(&[(0.0, 300.0), (1.2, 300.0)]),
            note: "EN 1991-2 Table 4.2 (secondary): Q1k = 300 kN/axle; αQ = 1",
        },
        VehiclePreset {
            name: "EN LM1 lane 1 UDL",
            kind: lane(27.0),
            note: "EN 1991-2 Table 4.2 (secondary): q1k = 9 kN/m² × 3 m lane = 27 kN/m",
        },
        VehiclePreset {
            name: "EN LM1 lane 2 tandem",
            kind: truck(&[(0.0, 200.0), (1.2, 200.0)]),
            note: "EN 1991-2 Table 4.2 (secondary): Q2k = 200 kN/axle",
        },
        VehiclePreset {
            name: "EN LM1 lane 2/3 UDL",
            kind: lane(7.5),
            note: "EN 1991-2 Table 4.2 (secondary): qk = 2.5 kN/m² × 3 m lane = 7.5 kN/m",
        },
        VehiclePreset {
            name: "EN LM1 lane 3 tandem",
            kind: truck(&[(0.0, 100.0), (1.2, 100.0)]),
            note: "EN 1991-2 Table 4.2 (secondary): Q3k = 100 kN/axle",
        },
        VehiclePreset {
            name: "AS 5100 M1600 axle group",
            kind: truck(&[(0.0, 360.0), (1.25, 360.0), (3.75, 360.0), (1.25, 360.0)]),
            note: "AS 5100.2 SM1600/M1600 (partial — figure values from secondary excerpts, spacing unverified): 360 kN axles; lane UDL 6 kN/m separate",
        },
        VehiclePreset {
            name: "AS 5100 M1600 lane UDL",
            kind: lane(6.0),
            note: "AS 5100.2 (secondary): M1600 lane UDL 6 kN/m",
        },
        VehiclePreset {
            name: "AS 5100 S1600 axle group",
            kind: truck(&[(0.0, 240.0), (1.25, 240.0), (3.75, 240.0), (1.25, 240.0)]),
            note: "AS 5100.2 S1600 (partial — spacing unverified): 240 kN axles; lane UDL 24 kN/m separate",
        },
        VehiclePreset {
            name: "AS 5100 S1600 lane UDL",
            kind: lane(24.0),
            note: "AS 5100.2 (secondary): S1600 lane UDL 24 kN/m, DLA = 0",
        },
    ]
}

/// Insert a preset into the moving-load vehicle library (unique name).
/// Returns the vehicle name.  Undoable via the caller's snapshot.
pub fn add_vehicle_preset(model: &mut EditModel, preset: &VehiclePreset) -> Result<String, String> {
    let mut name = preset.name.to_string();
    let mut k = 2;
    while model.loads().moving.vehicles.iter().any(|v| v.name == name) {
        name = format!("{}-{k}", preset.name);
        k += 1;
    }
    let id =
        crate::moving::MovingLoadData::next_id(model.loads().moving.vehicles.iter().map(|v| v.id));
    let vehicle = Vehicle {
        id,
        name: name.clone(),
        kind: preset.kind.clone(),
    };
    model
        .edit_loads(|d| d.moving.vehicles.push(vehicle))
        .map_err(|e| e.message())?;
    Ok(name)
}

#[cfg(test)]
#[path = "analysis_round_tests.rs"]
mod tests;
