//! F3 design deepening: seismic isolation / damping （隔震减震）,
//! performance-based summary and bridge bearing E1/E2 checks.
//!
//! Devices themselves live in `BoundaryData::seismic_devices` (they
//! enter the linear solver at equivalent stiffness); this module holds
//! the design-check input ([`IsolationData`], saved in
//! `LoadsData::isolation`) and runs the equivalent-linearisation
//! checks of `design_codes::isolation` (GB 50011 / JGJ 297 style,
//! **all coefficients partial**, secondary sources, GUI-editable with
//! defaults and reset — never clause-numbered here).

use design_codes::isolation::{
    CheckRow, Coefficients, DeviceParams, IsolationInput, IsolationResults, bridge_bearing_check,
    check_isolation, performance_summary,
};
use nx_i18n::trf;
use serde::{Deserialize, Serialize};

use crate::boundary::SeismicDevice;
use crate::edit_model::EditModel;

macro_rules! coeff_mirror {
    ([$($f:ident),* $(,)?]) => {
        /// Serde mirror of `design_codes::isolation::Coefficients`.
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct IsolationCoeffMirror { $(pub $f: f64,)* }
        impl Default for IsolationCoeffMirror {
            fn default() -> Self { Self::from(Coefficients::default()) }
        }
        impl From<Coefficients> for IsolationCoeffMirror {
            fn from(c: Coefficients) -> Self { Self { $($f: c.$f,)* } }
        }
        impl IsolationCoeffMirror {
            pub fn to_crate(&self) -> Coefficients {
                Coefficients { $($f: self.$f,)* }
            }
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
        }
    };
}

coeff_mirror!([
    gravity,
    shear_strain_limit,
    disp_limit_factor,
    pressure_limit_mpa,
    tensile_limit_mpa,
    beta_max,
    beta_limit_rare,
    damping_cap,
    perf_drift_freq,
    perf_drift_moderate,
    perf_drift_rare,
    e1_disp_factor,
    e2_disp_factor,
    spec_zeta_ref,
    spec_gamma_base,
    spec_eta1_base,
    spec_eta2_min,
    spec_rise_time_s,
    spec_rise_start_factor,
    spec_long_period_factor,
]);

/// Isolation / damping design input (persisted, additive).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct IsolationData {
    pub coeff: IsolationCoeffMirror,
    /// Device kind index for the check (0 LRB, 1 FPS, 2 viscous,
    /// 3 metallic); parameters below mirror one representative device.
    pub kind: usize,
    pub k1: f64,
    pub k2: f64,
    pub qd: f64,
    pub dy: f64,
    pub radius: f64,
    pub mu: f64,
    pub weight: f64,
    pub c_damp: f64,
    pub alpha_exp: f64,
    pub f_max: f64,
    /// Total gravity weight above the isolation layer (N).
    pub total_weight_n: f64,
    /// Number of bearings / devices.
    pub n_bearings: usize,
    /// One bearing plan area (m²).
    pub bearing_area_m2: f64,
    /// Total rubber thickness (m).
    pub rubber_thickness_m: f64,
    /// Design displacement seed (m).
    pub design_disp_m: f64,
    /// Rare-earthquake displacement (m); 0 = iterated demand.
    pub rare_disp_m: f64,
    /// Fixed-base fundamental period (s).
    pub period_fixed_s: f64,
    /// Spectrum alpha-max at the check level.
    pub alpha_max: f64,
    /// Characteristic period Tg (s).
    pub tg_s: f64,
    /// Structural damping ratio.
    pub zeta_struct: f64,
    /// Total uplift / tensile force on bearings (N).
    pub uplift_n: f64,
    /// Performance drift demands （小震/中震/大震） as ratios (1/600 …);
    /// 0 = skip that level in the summary rows (still shown, ratio 0).
    pub perf_drifts: [f64; 3],
    /// Bridge bearing E1/E2 demands and capacities.
    pub bridge_e1_disp_m: f64,
    pub bridge_e2_disp_m: f64,
    pub bridge_capacity_disp_m: f64,
    pub bridge_e1_force_n: f64,
    pub bridge_e2_force_n: f64,
    pub bridge_capacity_force_n: f64,
}

impl Default for IsolationData {
    fn default() -> Self {
        let p = DeviceParams::default();
        IsolationData {
            coeff: IsolationCoeffMirror::default(),
            kind: 0,
            k1: p.k1,
            k2: p.k2,
            qd: p.qd,
            dy: p.dy,
            radius: p.radius,
            mu: p.mu,
            weight: p.weight,
            c_damp: p.c_damp,
            alpha_exp: p.alpha_exp,
            f_max: p.f_max,
            total_weight_n: 80.0e6,
            n_bearings: 16,
            bearing_area_m2: 0.64,
            rubber_thickness_m: 0.16,
            design_disp_m: 0.20,
            rare_disp_m: 0.0,
            period_fixed_s: 0.8,
            alpha_max: 0.90,
            tg_s: 0.45,
            zeta_struct: 0.05,
            perf_drifts: [1.0 / 600.0, 1.0 / 300.0, 1.0 / 80.0],
            uplift_n: 0.0,
            bridge_e1_disp_m: 0.05,
            bridge_e2_disp_m: 0.18,
            bridge_capacity_disp_m: 0.25,
            bridge_e1_force_n: 800.0e3,
            bridge_e2_force_n: 1600.0e3,
            bridge_capacity_force_n: 2000.0e3,
        }
    }
}

impl IsolationData {
    pub fn is_default(&self) -> bool {
        *self == IsolationData::default()
    }
    pub fn device_params(&self) -> DeviceParams {
        DeviceParams {
            kind: design_codes::isolation::DeviceKind::from_index(self.kind),
            k1: self.k1,
            k2: self.k2,
            qd: self.qd,
            dy: self.dy,
            radius: self.radius,
            mu: self.mu,
            weight: self.weight,
            c_damp: self.c_damp,
            alpha_exp: self.alpha_exp,
            f_max: self.f_max,
        }
    }
    /// Copy parameters from a placed device (GUI "from device").
    pub fn adopt_device(&mut self, d: &SeismicDevice) {
        self.kind = d.kind;
        self.k1 = d.k1;
        self.k2 = d.k2;
        self.qd = d.qd;
        self.dy = d.dy;
        self.radius = d.radius;
        self.mu = d.mu;
        self.weight = d.weight;
        self.c_damp = d.c_damp;
        self.alpha_exp = d.alpha_exp;
        self.f_max = d.f_max;
        self.design_disp_m = d.design_disp;
    }
    pub fn validate(&self) -> Result<(), String> {
        let pos = [
            (self.total_weight_n, "total weight"),
            (self.bearing_area_m2, "bearing area"),
            (self.rubber_thickness_m, "rubber thickness"),
            (self.period_fixed_s, "fixed-base period"),
            (self.alpha_max, "alpha-max"),
            (self.tg_s, "Tg"),
        ];
        for (v, what) in pos {
            if !v.is_finite() || v <= 0.0 {
                return Err(trf!("{what} must be positive", "{what} 必须为正"));
            }
        }
        if self.n_bearings == 0 {
            return Err(trf!(
                "number of bearings must be at least 1",
                "支座数量至少为 1"
            ));
        }
        Ok(())
    }
}

/// Full F3 check outcome: isolation rows + performance + bridge rows.
#[derive(Debug, Clone, PartialEq)]
pub struct IsolationOutcome {
    pub iso: IsolationResults,
    pub performance: Vec<CheckRow>,
    pub bridge: Vec<CheckRow>,
}

impl IsolationOutcome {
    pub fn all_rows(&self) -> impl Iterator<Item = &CheckRow> {
        self.iso
            .rows
            .iter()
            .chain(&self.performance)
            .chain(&self.bridge)
    }
    pub fn n_ng(&self) -> usize {
        self.all_rows().filter(|r| !r.ok).count()
    }
    pub fn report_markdown(&self, data: &IsolationData) -> String {
        let mut s = String::new();
        s.push_str("# 隔震减震验算 Isolation / damping check (F3, partial)\n\n");
        s.push_str(
            "> 全部系数为 partial（二手来源，GB 50011 / JGJ 297 风格等效线性化），\
             请按规范原文与产品检测报告复核。All coefficients partial; \
             equivalent-linearisation, re-check against the printed standard \
             and device test reports.\n\n",
        );
        s.push_str(&format!(
            "- 装置 device: {} × {}\n- 隔震周期 T_iso = {:.3} s（固定基础 {:.3} s）\n\
             - 等效阻尼 ζ = {:.3}\n- α_iso = {:.4}，α_fixed = {:.4}，减震系数 β = {:.3}\n\
             - 位移需求 D = {:.3} m\n\n",
            data.device_params().kind.label(),
            data.n_bearings,
            self.iso.period_iso_s,
            data.period_fixed_s,
            self.iso.zeta_total,
            self.iso.alpha_iso,
            self.iso.alpha_fixed,
            self.iso.beta,
            self.iso.disp_demand_m,
        ));
        s.push_str(
            "| 验算 check | 值 value | 限值 limit | 比值 ratio | 结果 |\n|---|---|---|---|---|\n",
        );
        for r in self.all_rows() {
            s.push_str(&format!(
                "| {} | {:.4} | {:.4} | {:.3} | {} |\n",
                r.name,
                r.value,
                r.limit,
                r.ratio,
                if r.ok { "OK" } else { "NG" }
            ));
        }
        s
    }
}

/// Run the F3 checks from stored input (no solver run needed).
pub fn run(data: &IsolationData) -> Result<IsolationOutcome, String> {
    data.validate()?;
    let coeff = data.coeff.to_crate();
    let input = IsolationInput {
        total_weight_n: data.total_weight_n,
        n_bearings: data.n_bearings,
        bearing_area_m2: data.bearing_area_m2,
        rubber_thickness_m: data.rubber_thickness_m,
        design_disp_m: data.design_disp_m,
        rare_disp_m: data.rare_disp_m,
        period_fixed_s: data.period_fixed_s,
        alpha_max: data.alpha_max,
        tg_s: data.tg_s,
        zeta_struct: data.zeta_struct,
        uplift_n: data.uplift_n,
    };
    let iso = check_isolation(&input, &data.device_params(), &coeff);
    let performance = performance_summary(data.perf_drifts, &coeff);
    let bridge = bridge_bearing_check(
        data.bridge_e1_disp_m,
        data.bridge_e2_disp_m,
        data.bridge_capacity_disp_m,
        data.bridge_e1_force_n,
        data.bridge_e2_force_n,
        data.bridge_capacity_force_n,
        &coeff,
    );
    Ok(IsolationOutcome {
        iso,
        performance,
        bridge,
    })
}

/// Demo: seismic demo frame with four LRB devices under the columns
/// (screenshot / checklist staging, debug scenarios).
pub fn isolation_demo_model() -> EditModel {
    let mut m = crate::seismic_design::seismic_demo_frame();
    // Place devices between the lowest nodes and new base nodes 0.4 m
    // below, if the demo frame shape allows; failure is non-fatal for
    // a demo (the check itself is input-driven).
    let lowest: Vec<(u32, f64, f64, f64)> = {
        let zmin = m.nodes().iter().map(|n| n.z).fold(f64::INFINITY, f64::min);
        m.nodes()
            .iter()
            .filter(|n| (n.z - zmin).abs() < 1e-9)
            .map(|n| (n.id.0, n.x, n.y, n.z))
            .collect()
    };
    let mut devices = Vec::new();
    for (i, (id, x, y, z)) in lowest.iter().take(8).enumerate() {
        if let Ok(base) = m.add_node(*x, *y, z - 0.4) {
            devices.push(SeismicDevice {
                id: (i + 1) as u32,
                node_i: base.0,
                node_j: *id,
                ..SeismicDevice::default()
            });
        }
    }
    let _ = m.edit_boundary(|b| b.seismic_devices = devices);
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_check_runs_and_reports() {
        let d = IsolationData::default();
        let out = run(&d).unwrap();
        assert!(out.iso.period_iso_s > d.period_fixed_s);
        assert!(out.iso.beta < 1.0);
        assert_eq!(out.performance.len(), 3);
        assert_eq!(out.bridge.len(), 4);
        let md = out.report_markdown(&d);
        assert!(md.contains("partial") && md.contains("β"));
    }

    #[test]
    fn data_round_trip_and_validation() {
        let mut d = IsolationData::default();
        assert!(d.is_default());
        d.n_bearings = 0;
        assert!(run(&d).is_err());
        let s = serde_json::to_string(&IsolationData::default()).unwrap();
        let back: IsolationData = serde_json::from_str(&s).unwrap();
        assert_eq!(back, IsolationData::default());
        // Old files without the field deserialize via LoadsData default.
        let loads: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
        assert!(loads.isolation.is_default());
    }

    #[test]
    fn demo_model_has_devices() {
        let m = isolation_demo_model();
        assert!(!m.boundary().seismic_devices.is_empty());
        assert!(m.boundary().seismic_devices[0].k_eff() > 0.0);
    }
}
