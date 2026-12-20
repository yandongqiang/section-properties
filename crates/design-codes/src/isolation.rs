//! Isolation & energy-dissipation （隔震 / 消能减震） device models and
//! checks, GB 50011 / JGJ 297 style (F3 design-deepening round, 2026-12).
//!
//! Pure functions: equivalent-linearisation of lead-rubber bearings
//! （铅芯橡胶支座）, friction-pendulum bearings （摩擦摆支座）, viscous
//! dampers （黏滞阻尼器） and metallic dampers （金属阻尼器）; a GB-style
//! design response spectrum; an iterated isolation check (period,
//! equivalent damping, 减震系数 β, bearing displacement / shear strain,
//! vertical compressive and tensile stress); performance-based drift
//! rows （小震 / 中震 / 大震） and a bridge-bearing E1/E2 check.
//!
//! **Units:** SI (m, N, Pa, s) at this layer unless a name says `_mpa`;
//! ratios are dimensionless.  Displacement `d` may be signed where a
//! backbone force is returned; equivalent-linearisation uses `|d|`.
//!
//! Verification status: **all code values are partial** — transcribed
//! from secondary sources / memory of GB 50011 and JGJ 297 without the
//! printed standards at hand.  No clause numbers are cited anywhere in
//! this module (they could not be verified); every limit / shape
//! coefficient is a GUI-editable [`Coefficients`] field with the default
//! shown, see [`Coefficients::provenance`].  Device default parameters
//! are illustrative catalogue-scale values, not code values.
//!
//! Modelling notes (honest limits):
//! - Bilinear devices (LRB / metallic): `K_eff = K_d + Q_d/D` past yield,
//!   `ζ_eff = 2·Q_d·(D−D_y)/(π·K_eff·D²)`, loop energy `4·Q_d·(D−D_y)`.
//!   Consistency of the backbone with `Q_d` needs `Q_d ≈ (k1−k2)·d_y`;
//!   the defaults satisfy this exactly, edited values may not.
//! - FPS: `K_eff = W/R + μW/D`, friction treated like a `Q_d = μW`
//!   bilinear device with the (small) yield displacement `d_y`.
//! - Viscous damper: `F = C·|v|^α` (capped at `f_max` when positive),
//!   cycle energy approximated as `π·F·D` (exact for a linear viscous
//!   damper under harmonic motion with `v = ωD`).  Its equivalent
//!   damping ratio is system-dependent, so `zeta_eff` is reported as 0
//!   and the caller combines `energy_per_cycle` with the system
//!   stiffness (`ζ = E/(2π·K_sys·D²)`); [`check_isolation`] therefore
//!   does not credit viscous-damper energy into `zeta_total` (partial).
//! - 减震系数 β is simplified to the spectral ratio
//!   `α_iso/α_fixed` at the two periods (the code definition is a
//!   storey-shear ratio; partial).
//! - Tensile stress is a plain average `uplift/(n·A)`; no overturning
//!   distribution over bearings is attempted (partial).

use crate::time_dependent::{ParamInfo, VerificationStatus};
use std::f64::consts::PI;

const SRC: &str = "GB 50011 / JGJ 297 isolation & damping value from secondary sources / memory — partial, re-check against the printed standard";

/// Cap on a single device's equivalent damping ratio from the
/// equivalent-linearisation formulas (partial, guards the `D → D_y`
/// singularity of the bilinear expression).
const ZETA_DEVICE_CAP: f64 = 0.50;

// ── Device kinds ─────────────────────────────────────────────────────────

/// Isolation / energy-dissipation device type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceKind {
    /// 铅芯橡胶支座 (lead-rubber bearing, bilinear).
    LeadRubber,
    /// 摩擦摆支座 (friction-pendulum bearing).
    FrictionPendulum,
    /// 黏滞阻尼器 (viscous damper, velocity-dependent).
    ViscousDamper,
    /// 金属阻尼器 (metallic / yielding damper, bilinear).
    MetallicDamper,
}

impl DeviceKind {
    pub const ALL: [DeviceKind; 4] = [
        DeviceKind::LeadRubber,
        DeviceKind::FrictionPendulum,
        DeviceKind::ViscousDamper,
        DeviceKind::MetallicDamper,
    ];

    pub fn from_index(i: usize) -> DeviceKind {
        DeviceKind::ALL[i.min(3)]
    }
    pub fn label_en(&self) -> &'static str {
        match self {
            DeviceKind::LeadRubber => "Lead-rubber bearing",
            DeviceKind::FrictionPendulum => "Friction pendulum bearing",
            DeviceKind::ViscousDamper => "Viscous damper",
            DeviceKind::MetallicDamper => "Metallic damper",
        }
    }
    pub fn label(&self) -> &'static str {
        match self {
            DeviceKind::LeadRubber => "铅芯橡胶支座",
            DeviceKind::FrictionPendulum => "摩擦摆支座",
            DeviceKind::ViscousDamper => "黏滞阻尼器",
            DeviceKind::MetallicDamper => "金属阻尼器",
        }
    }
}

// ── Device parameters / response ─────────────────────────────────────────

/// Parameters of one device.  Only the fields relevant to `kind` are
/// read; the rest are carried so the GUI can switch kind without losing
/// edited values.  Defaults are a catalogue-scale LRB (illustrative,
/// partial — not code values) with `qd = (k1 − k2)·dy` exactly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeviceParams {
    pub kind: DeviceKind,
    /// Initial (pre-yield) stiffness k1 (N/m), bilinear devices.
    pub k1: f64,
    /// Post-yield stiffness k2 = K_d (N/m), bilinear devices.
    pub k2: f64,
    /// Characteristic strength Q_d (N), bilinear devices.
    pub qd: f64,
    /// Yield displacement D_y (m); for FPS the small slip displacement.
    pub dy: f64,
    /// FPS sliding-surface radius R (m).
    pub radius: f64,
    /// FPS friction coefficient μ.
    pub mu: f64,
    /// FPS vertical load carried by one bearing W (N).
    pub weight: f64,
    /// Viscous coefficient C in `F = C·|v|^α` (N/(m/s)^α).
    pub c_damp: f64,
    /// Viscous velocity exponent α.
    pub alpha_exp: f64,
    /// Force cap (N); `<= 0` means no cap.  Applied to viscous force.
    pub f_max: f64,
}

impl Default for DeviceParams {
    fn default() -> Self {
        DeviceParams {
            kind: DeviceKind::LeadRubber,
            k1: 11.0e6,
            k2: 1.0e6,
            qd: 100.0e3,
            dy: 0.01,
            radius: 2.0,
            mu: 0.05,
            weight: 5.0e6,
            c_damp: 200.0e3,
            alpha_exp: 0.3,
            f_max: 0.0,
        }
    }
}

/// Equivalent-linearised device response at a displacement amplitude.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeviceResponse {
    /// Secant / effective stiffness K_eff (N/m).
    pub k_eff: f64,
    /// Equivalent viscous damping ratio ζ_eff of the device alone
    /// (0 for a viscous damper — see module docs).
    pub zeta_eff: f64,
    /// Force magnitude at displacement `d` (N).
    pub force_at_d: f64,
    /// Hysteretic energy dissipated per cycle (J).
    pub energy_per_cycle: f64,
    /// Period elongation `sqrt(k_ref/K_eff)` relative to the device's
    /// initial stiffness `k_ref` (k1 bilinear; `W/R + μW/dy` FPS;
    /// 1.0 viscous).  A device-level indicator, not T_iso/T_fixed.
    pub period_factor: f64,
}

/// Bilinear equivalent linearisation shared by LRB / metallic (`qd`,
/// `k2`, `dy` as given) and FPS (`qd = μW`, `k2 = W/R`).
fn bilinear_response(k_ref: f64, k2: f64, qd: f64, dy: f64, d_abs: f64) -> DeviceResponse {
    let dy = dy.max(0.0);
    if d_abs <= dy || d_abs <= 0.0 {
        // Elastic (pre-yield / pre-slip): secant is the initial slope.
        let k_eff = if dy > 0.0 { k_ref } else { k2 };
        return DeviceResponse {
            k_eff,
            zeta_eff: 0.0,
            force_at_d: k_eff * d_abs,
            energy_per_cycle: 0.0,
            period_factor: 1.0,
        };
    }
    let k_eff = k2 + qd / d_abs;
    let zeta = if k_eff > 0.0 {
        (2.0 * qd * (d_abs - dy) / (PI * k_eff * d_abs * d_abs)).clamp(0.0, ZETA_DEVICE_CAP)
    } else {
        0.0
    };
    DeviceResponse {
        k_eff,
        zeta_eff: zeta,
        force_at_d: k_eff * d_abs,
        energy_per_cycle: 4.0 * qd * (d_abs - dy),
        period_factor: if k_eff > 0.0 && k_ref > 0.0 {
            (k_ref / k_eff).sqrt()
        } else {
            1.0
        },
    }
}

/// Equivalent-linearised response of one device at displacement
/// amplitude `d` (m, sign ignored) and velocity amplitude `velocity`
/// (m/s, only used by the viscous damper).
pub fn device_response(p: &DeviceParams, d: f64, velocity: f64) -> DeviceResponse {
    let d_abs = d.abs();
    match p.kind {
        DeviceKind::LeadRubber | DeviceKind::MetallicDamper => {
            bilinear_response(p.k1, p.k2, p.qd, p.dy, d_abs)
        }
        DeviceKind::FrictionPendulum => {
            let k_pend = if p.radius > 0.0 {
                p.weight / p.radius
            } else {
                0.0
            };
            let qd = p.mu * p.weight;
            let dy = if p.dy > 0.0 { p.dy } else { 0.001 };
            let k_ref = k_pend + qd / dy;
            bilinear_response(k_ref, k_pend, qd, dy, d_abs)
        }
        DeviceKind::ViscousDamper => {
            let mut force = p.c_damp * velocity.abs().powf(p.alpha_exp);
            if p.f_max > 0.0 {
                force = force.min(p.f_max);
            }
            DeviceResponse {
                // Secant F/D as a stiffness indicator only (guard D→0).
                k_eff: if d_abs > 1.0e-9 { force / d_abs } else { 0.0 },
                zeta_eff: 0.0,
                force_at_d: force,
                // Approx. π·F·D (exact for linear viscous, v = ωD).
                energy_per_cycle: PI * force * d_abs,
                period_factor: 1.0,
            }
        }
    }
}

/// Backbone (monotonic) force at signed displacement `d` (N, sign
/// follows `d`).  A viscous damper has no static backbone and returns
/// 0 — use [`device_response`] with a velocity instead.
pub fn bilinear_force(p: &DeviceParams, d: f64) -> f64 {
    let d_abs = d.abs();
    let mag = match p.kind {
        DeviceKind::LeadRubber | DeviceKind::MetallicDamper => {
            if d_abs <= p.dy {
                p.k1 * d_abs
            } else {
                p.k1 * p.dy + p.k2 * (d_abs - p.dy)
            }
        }
        DeviceKind::FrictionPendulum => {
            let k_pend = if p.radius > 0.0 {
                p.weight / p.radius
            } else {
                0.0
            };
            let qd = p.mu * p.weight;
            let dy = if p.dy > 0.0 { p.dy } else { 0.001 };
            if d_abs <= dy {
                (k_pend + qd / dy) * d_abs
            } else {
                qd + k_pend * d_abs
            }
        }
        DeviceKind::ViscousDamper => 0.0,
    };
    mag.copysign(d)
}

// ── Coefficients ─────────────────────────────────────────────────────────

/// Every code value used below, GUI-editable.  Defaults are the
/// (partial, secondary-source) GB 50011 / JGJ 297 style values; no
/// clause numbers are cited (unverified — see module docs).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// Gravitational acceleration g (m/s²).
    pub gravity: f64,
    /// Bearing rubber shear-strain limit γ_lim (rare earthquake, partial).
    pub shear_strain_limit: f64,
    /// Factor on the shear-strain displacement capacity
    /// `γ_lim·t_r` giving the bearing displacement limit (1.0 = no
    /// extra margin, partial).
    pub disp_limit_factor: f64,
    /// Bearing vertical compressive-stress limit (MPa, partial).
    pub pressure_limit_mpa: f64,
    /// Bearing tensile-stress limit (MPa, partial).
    pub tensile_limit_mpa: f64,
    /// 减震系数 β upper limit at the design level (partial).
    pub beta_max: f64,
    /// 减震系数 β upper limit at the rare level (partial; reported for
    /// the GUI, [`check_isolation`] rows use `beta_max`).
    pub beta_limit_rare: f64,
    /// Cap on total equivalent damping ratio credited in the spectrum
    /// (partial).
    pub damping_cap: f64,
    /// Performance drift limit denominator, frequent earthquake 小震
    /// (limit = 1/this, partial).
    pub perf_drift_freq: f64,
    /// Performance drift limit denominator, moderate earthquake 中震
    /// (partial).
    pub perf_drift_moderate: f64,
    /// Performance drift limit denominator, rare earthquake 大震
    /// (partial).
    pub perf_drift_rare: f64,
    /// Bridge bearing E1 displacement demand factor (partial).
    pub e1_disp_factor: f64,
    /// Bridge bearing E2 displacement demand factor (partial).
    pub e2_disp_factor: f64,
    // GB-style spectrum shape (all partial).
    /// Reference damping ratio ζ_ref of the spectrum shape.
    pub spec_zeta_ref: f64,
    /// Base of the curved-branch decay exponent γ.
    pub spec_gamma_base: f64,
    /// Base of the long-period straight-branch slope η1.
    pub spec_eta1_base: f64,
    /// Floor of the plateau factor η2.
    pub spec_eta2_min: f64,
    /// End of the rising branch (s).
    pub spec_rise_time_s: f64,
    /// α/αmax at T = 0 on the rising branch.
    pub spec_rise_start_factor: f64,
    /// Long-period branch starts at this multiple of Tg.
    pub spec_long_period_factor: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Coefficients {
            gravity: 9.81,
            shear_strain_limit: 2.5,
            disp_limit_factor: 1.0,
            pressure_limit_mpa: 15.0,
            tensile_limit_mpa: 1.0,
            beta_max: 0.5,
            beta_limit_rare: 0.5,
            damping_cap: 0.30,
            perf_drift_freq: 550.0,
            perf_drift_moderate: 250.0,
            perf_drift_rare: 50.0,
            e1_disp_factor: 1.0,
            e2_disp_factor: 1.0,
            spec_zeta_ref: 0.05,
            spec_gamma_base: 0.9,
            spec_eta1_base: 0.02,
            spec_eta2_min: 0.55,
            spec_rise_time_s: 0.1,
            spec_rise_start_factor: 0.45,
            spec_long_period_factor: 5.0,
        }
    }
}

impl Coefficients {
    /// Provenance of every coefficient (all partial — see module docs).
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Coefficients::default();
        let p = |key, label, unit, default| ParamInfo {
            key,
            label,
            unit,
            default,
            status: VerificationStatus::Partial,
            source: SRC,
        };
        vec![
            p("gravity", "重力加速度 g", "m/s²", d.gravity),
            p(
                "shear_strain_limit",
                "支座剪应变限值 γ（罕遇）",
                "",
                d.shear_strain_limit,
            ),
            p(
                "disp_limit_factor",
                "支座位移限值系数（×γ限·tr）",
                "",
                d.disp_limit_factor,
            ),
            p(
                "pressure_limit_mpa",
                "支座竖向压应力限值",
                "MPa",
                d.pressure_limit_mpa,
            ),
            p(
                "tensile_limit_mpa",
                "支座拉应力限值",
                "MPa",
                d.tensile_limit_mpa,
            ),
            p("beta_max", "减震系数 β 上限（设防）", "", d.beta_max),
            p(
                "beta_limit_rare",
                "减震系数 β 上限（罕遇）",
                "",
                d.beta_limit_rare,
            ),
            p("damping_cap", "等效阻尼比上限", "", d.damping_cap),
            p(
                "perf_drift_freq",
                "性能目标层间位移角分母 小震",
                "",
                d.perf_drift_freq,
            ),
            p(
                "perf_drift_moderate",
                "性能目标层间位移角分母 中震",
                "",
                d.perf_drift_moderate,
            ),
            p(
                "perf_drift_rare",
                "性能目标层间位移角分母 大震",
                "",
                d.perf_drift_rare,
            ),
            p(
                "e1_disp_factor",
                "桥梁支座 E1 位移需求系数",
                "",
                d.e1_disp_factor,
            ),
            p(
                "e2_disp_factor",
                "桥梁支座 E2 位移需求系数",
                "",
                d.e2_disp_factor,
            ),
            p(
                "spec_zeta_ref",
                "反应谱基准阻尼比 ζref",
                "",
                d.spec_zeta_ref,
            ),
            p(
                "spec_gamma_base",
                "反应谱衰减指数 γ 基数",
                "",
                d.spec_gamma_base,
            ),
            p(
                "spec_eta1_base",
                "反应谱长周期斜率 η1 基数",
                "",
                d.spec_eta1_base,
            ),
            p("spec_eta2_min", "反应谱 η2 下限", "", d.spec_eta2_min),
            p(
                "spec_rise_time_s",
                "反应谱上升段终点",
                "s",
                d.spec_rise_time_s,
            ),
            p(
                "spec_rise_start_factor",
                "反应谱 T=0 时 α/αmax",
                "",
                d.spec_rise_start_factor,
            ),
            p(
                "spec_long_period_factor",
                "反应谱长周期段起点（×Tg）",
                "",
                d.spec_long_period_factor,
            ),
        ]
    }
}

// ── Check rows ───────────────────────────────────────────────────────────

/// One demand-vs-limit check row.  `ratio = value/limit`, `ok` when
/// `ratio <= 1`.
#[derive(Debug, Clone, PartialEq)]
pub struct CheckRow {
    pub name: String,
    pub value: f64,
    pub limit: f64,
    pub ratio: f64,
    pub ok: bool,
}

fn row(name: &str, value: f64, limit: f64) -> CheckRow {
    let ratio = if limit > 0.0 {
        value / limit
    } else if value > 0.0 {
        f64::INFINITY
    } else {
        0.0
    };
    CheckRow {
        name: name.to_string(),
        value,
        limit,
        ratio,
        ok: ratio <= 1.0,
    }
}

// ── Spectrum ─────────────────────────────────────────────────────────────

/// GB-style design response spectrum ordinate α(T) (dimensionless,
/// `S_a/g`), partial shape:
///
/// - rising branch `T < T_rise`: linear from
///   `spec_rise_start_factor·αmax` to `η2·αmax`;
/// - plateau `T_rise <= T < Tg`: `η2·αmax`;
/// - curved branch `Tg <= T < k·Tg`: `(Tg/T)^γ·η2·αmax`;
/// - long-period branch `T >= k·Tg`:
///   `[η2·(1/k)^γ − η1·(T − k·Tg)]·αmax`, floored at 0,
///
/// with `k = spec_long_period_factor`,
/// `γ = spec_gamma_base + (ζref−ζ)/(0.3+6ζ)`,
/// `η1 = max(0, spec_eta1_base + (ζref−ζ)/(4+32ζ))`,
/// `η2 = max(spec_eta2_min, 1 + (ζref−ζ)/(0.08+1.6ζ))`
/// (denominator constants partial, from secondary sources).
pub fn spectrum_alpha(alpha_max: f64, t: f64, tg: f64, zeta: f64, coeff: &Coefficients) -> f64 {
    let tg = tg.max(0.05);
    let t = t.max(0.0);
    let zeta = zeta.clamp(0.0, 0.5);
    let dz = coeff.spec_zeta_ref - zeta;
    let gamma = (coeff.spec_gamma_base + dz / (0.3 + 6.0 * zeta)).clamp(0.5, 1.5);
    let eta1 = (coeff.spec_eta1_base + dz / (4.0 + 32.0 * zeta)).max(0.0);
    let eta2 = (1.0 + dz / (0.08 + 1.6 * zeta)).max(coeff.spec_eta2_min);
    let k = coeff.spec_long_period_factor.max(1.0);
    let factor = if t < coeff.spec_rise_time_s {
        let s = if coeff.spec_rise_time_s > 0.0 {
            t / coeff.spec_rise_time_s
        } else {
            1.0
        };
        coeff.spec_rise_start_factor + (eta2 - coeff.spec_rise_start_factor) * s
    } else if t < tg {
        eta2
    } else if t < k * tg {
        (tg / t).powf(gamma) * eta2
    } else {
        (eta2 * (1.0 / k).powf(gamma) - eta1 * (t - k * tg)).max(0.0)
    };
    factor * alpha_max
}

// ── Isolation check ──────────────────────────────────────────────────────

/// Inputs for [`check_isolation`].  `design_disp_m > 0` seeds the
/// displacement iteration; `rare_disp_m <= 0` falls back to the iterated
/// demand for the rare-level rows.  `uplift_n` is the total tensile /
/// uplift force over all bearings (0 = no tension).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IsolationInput {
    /// Total gravity weight above the isolation layer (N).
    pub total_weight_n: f64,
    /// Number of bearings / devices in parallel.
    pub n_bearings: usize,
    /// Bearing plan area, one bearing (m²).
    pub bearing_area_m2: f64,
    /// Total rubber thickness t_r, one bearing (m).
    pub rubber_thickness_m: f64,
    /// Design-level displacement estimate (m), iteration seed.
    pub design_disp_m: f64,
    /// Rare-level bearing displacement demand (m); `<= 0` = use the
    /// iterated demand.
    pub rare_disp_m: f64,
    /// Fixed-base (non-isolated) fundamental period (s).
    pub period_fixed_s: f64,
    /// Spectrum αmax at the level being checked.
    pub alpha_max: f64,
    /// Characteristic period Tg (s).
    pub tg_s: f64,
    /// Structural (superstructure) damping ratio.
    pub zeta_struct: f64,
    /// Total uplift / tensile force over all bearings (N).
    pub uplift_n: f64,
}

impl Default for IsolationInput {
    fn default() -> Self {
        IsolationInput {
            total_weight_n: 20.0e6,
            n_bearings: 20,
            bearing_area_m2: 0.5,
            rubber_thickness_m: 0.15,
            design_disp_m: 0.2,
            rare_disp_m: 0.35,
            period_fixed_s: 0.8,
            alpha_max: 0.16,
            tg_s: 0.45,
            zeta_struct: 0.05,
            uplift_n: 0.0,
        }
    }
}

/// Results of [`check_isolation`].
#[derive(Debug, Clone, PartialEq)]
pub struct IsolationResults {
    /// Total effective stiffness of the isolation layer (N/m).
    pub k_total: f64,
    /// Isolated fundamental period (s).
    pub period_iso_s: f64,
    /// Total equivalent damping ratio (structural + device, uncapped;
    /// the spectrum credits at most `damping_cap`).
    pub zeta_total: f64,
    /// Spectrum ordinate at the isolated period / capped damping.
    pub alpha_iso: f64,
    /// Spectrum ordinate at the fixed-base period / structural damping.
    pub alpha_fixed: f64,
    /// 减震系数 β = α_iso/α_fixed (simplified, partial).
    pub beta: f64,
    /// Iterated displacement demand D (m).
    pub disp_demand_m: f64,
    pub rows: Vec<CheckRow>,
}

/// Iterated equivalent-linearisation isolation check: starting from the
/// design displacement, update `K_eff(D)`, `ζ(D)`, `T`, `α(T, ζ)` and
/// `D = α·g·(T/2π)²` (relaxed fixed-point, at most 50 iterations) until
/// the displacement demand is consistent, then emit the limit rows.
pub fn check_isolation(
    input: &IsolationInput,
    device: &DeviceParams,
    coeff: &Coefficients,
) -> IsolationResults {
    let g = if coeff.gravity > 0.0 {
        coeff.gravity
    } else {
        9.81
    };
    let n = input.n_bearings.max(1) as f64;
    let mass = input.total_weight_n / g;

    let mut d = if input.design_disp_m > 0.0 {
        input.design_disp_m
    } else {
        0.1
    };
    let mut period = if input.period_fixed_s > 0.0 {
        input.period_fixed_s
    } else {
        2.0
    };
    let mut k_total = 0.0;
    let mut zeta_total = input.zeta_struct;
    let mut alpha_iso = 0.0;
    for _ in 0..50 {
        let velocity = 2.0 * PI / period * d;
        let resp = device_response(device, d, velocity);
        k_total = n * resp.k_eff;
        if k_total <= 0.0 || mass <= 0.0 {
            break;
        }
        period = 2.0 * PI * (mass / k_total).sqrt();
        zeta_total = input.zeta_struct + resp.zeta_eff;
        let zeta_credited = zeta_total.min(coeff.damping_cap);
        alpha_iso = spectrum_alpha(input.alpha_max, period, input.tg_s, zeta_credited, coeff);
        let d_new = (alpha_iso * g * (period / (2.0 * PI)).powi(2)).clamp(1.0e-4, 2.0);
        let d_next = 0.5 * (d + d_new);
        let converged = (d_next - d).abs() < 1.0e-6;
        d = d_next;
        if converged {
            break;
        }
    }

    let alpha_fixed = spectrum_alpha(
        input.alpha_max,
        input.period_fixed_s,
        input.tg_s,
        input.zeta_struct,
        coeff,
    );
    let beta = if alpha_fixed > 0.0 {
        alpha_iso / alpha_fixed
    } else {
        0.0
    };

    let rare_disp = if input.rare_disp_m > 0.0 {
        input.rare_disp_m
    } else {
        d
    };
    let disp_limit = coeff.disp_limit_factor * coeff.shear_strain_limit * input.rubber_thickness_m;
    let shear_strain = if input.rubber_thickness_m > 0.0 {
        rare_disp / input.rubber_thickness_m
    } else {
        f64::INFINITY
    };
    let area_total = n * input.bearing_area_m2;
    let pressure_mpa = if area_total > 0.0 {
        input.total_weight_n / area_total / 1.0e6
    } else {
        f64::INFINITY
    };
    let tensile_mpa = if area_total > 0.0 {
        input.uplift_n.max(0.0) / area_total / 1.0e6
    } else {
        0.0
    };

    let rows = vec![
        row("减震系数 β", beta, coeff.beta_max),
        row("支座位移（罕遇）", rare_disp, disp_limit),
        row("橡胶剪应变 γ", shear_strain, coeff.shear_strain_limit),
        row(
            "竖向压应力 σc (MPa)",
            pressure_mpa,
            coeff.pressure_limit_mpa,
        ),
        row("拉应力 σt (MPa)", tensile_mpa, coeff.tensile_limit_mpa),
        row("等效阻尼比 ζ", zeta_total, coeff.damping_cap),
    ];

    IsolationResults {
        k_total,
        period_iso_s: period,
        zeta_total,
        alpha_iso,
        alpha_fixed,
        beta,
        disp_demand_m: d,
        rows,
    }
}

// ── Performance-based drift rows ─────────────────────────────────────────

/// Performance-based inter-storey drift rows for 小震 / 中震 / 大震.
/// `drifts` are drift **ratios** (e.g. `1.0/600.0`), checked against
/// `1/perf_drift_*` limits (partial).
pub fn performance_summary(drifts: [f64; 3], coeff: &Coefficients) -> Vec<CheckRow> {
    let names = [
        "层间位移角 小震（多遇）",
        "层间位移角 中震（设防）",
        "层间位移角 大震（罕遇）",
    ];
    let denominators = [
        coeff.perf_drift_freq,
        coeff.perf_drift_moderate,
        coeff.perf_drift_rare,
    ];
    (0..3)
        .map(|i| {
            let limit = if denominators[i] > 0.0 {
                1.0 / denominators[i]
            } else {
                0.0
            };
            row(names[i], drifts[i].abs(), limit)
        })
        .collect()
}

// ── Bridge bearing E1/E2 ─────────────────────────────────────────────────

/// Bridge bearing check at the E1 / E2 earthquake levels: factored
/// displacement demands (`e*_disp_factor × disp`, partial) and raw
/// force demands against the bearing capacities (m / N).
pub fn bridge_bearing_check(
    e1_disp: f64,
    e2_disp: f64,
    capacity_disp: f64,
    e1_force: f64,
    e2_force: f64,
    capacity_force: f64,
    coeff: &Coefficients,
) -> Vec<CheckRow> {
    vec![
        row(
            "桥梁支座位移 E1",
            coeff.e1_disp_factor * e1_disp.abs(),
            capacity_disp,
        ),
        row(
            "桥梁支座位移 E2",
            coeff.e2_disp_factor * e2_disp.abs(),
            capacity_disp,
        ),
        row("桥梁支座力 E1", e1_force.abs(), capacity_force),
        row("桥梁支座力 E2", e2_force.abs(), capacity_force),
    ]
}

#[cfg(test)]
#[path = "isolation_tests.rs"]
mod tests;
