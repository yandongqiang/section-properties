//! Civil NX P8: time-dependent materials (creep / shrinkage / strength
//! development) and prestress tendons (property, profile, losses).
//!
//! Every code-derived value is stored here with its code default and is
//! editable in the GUI (yan 2026-12-09: "这几个取值均需要能通过gui修改");
//! the crate structs in `structural_analysis::{time_dependent, prestress}`
//! carry the formulas and the provenance (status / source) shown next to
//! each value.

use design_codes::prestress::{
    AnchorSetMethod, AnchorType, CreepShrinkageLossParams, DuctFrictionTable, DuctType,
    ElasticShorteningParams, FrictionCoefficients, JackingEnds, JackingProcedure, QuadSegment,
    RangePick, RelaxationClass, RelaxationParams, StrandProperties, TendonLossInput,
    TendonProfile as CrateProfile, tendon_instant_losses,
};
use design_codes::time_dependent::{
    CebFip1990CreepShrinkage, CementClass, CreepShrinkageCoefficients, Jtg3362CreepShrinkage,
    JtgMethod, ProductCreepModel,
};
use serde::{Deserialize, Serialize};
use structural_analysis::FrameModel3D;
use structural_analysis::stage::{StageTendon, TendonSpan, tendon_packet};

use crate::edit_model::{EditModel, MemberId};
use crate::stage::ConstructionData;
use nx_i18n::trf;

macro_rules! mirror {
    ($name:ident, $crate_ty:ty, [$($f:ident),* $(,)?]) => {
        /// Serde mirror of the crate coefficient struct (code defaults).
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct $name { $(pub $f: f64,)* }
        impl Default for $name {
            fn default() -> Self { Self::from(<$crate_ty>::default()) }
        }
        impl From<$crate_ty> for $name {
            fn from(c: $crate_ty) -> Self { Self { $($f: c.$f,)* } }
        }
        impl $name {
            pub fn apply(&self, c: &mut $crate_ty) { $(c.$f = self.$f;)* }
            /// `(key, value)` mutable access for the GUI grid.
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
            pub fn field(&self, key: &str) -> Option<f64> {
                match key { $(stringify!($f) => Some(self.$f),)* _ => None }
            }
        }
    };
}

mirror!(
    CoeffSet,
    CreepShrinkageCoefficients,
    [
        rh0,
        h0,
        t1,
        fcm0,
        phi_rh_a,
        phi_rh_n,
        beta_fcm_a,
        beta_fcm_n,
        beta_t0_a,
        beta_t0_n,
        beta_c_n,
        beta_h_a,
        beta_h_b,
        beta_h_n,
        beta_h_c,
        beta_h_max,
        eps_s_a,
        eps_s_b,
        eps_s_c,
        eps_s_scale,
        beta_rh_a,
        beta_rh_n,
        beta_s_a,
        beta_s_hn,
        beta_s_n,
    ]
);
mirror!(
    RelaxSet,
    RelaxationParams,
    [
        psi_one_time,
        psi_overstress,
        zeta_normal,
        zeta_low,
        a,
        b,
        bar_one_time,
        bar_overstress,
    ]
);
mirror!(
    Loss6Set,
    CreepShrinkageLossParams,
    [factor, rho_factor, sigma_pc_limit_ratio]
);

/// Creep / shrinkage code of a time-dependent material.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum TdCode {
    /// JTG 3362-2018 Appendix C (CEB-FIP 1990 basis).
    #[default]
    Jtg3362,
    /// CEB-FIP Model Code 1990.
    CebFip1990,
}

impl TdCode {
    pub const fn label(self) -> &'static str {
        match self {
            TdCode::Jtg3362 => "China (JTG 3362-2018)",
            TdCode::CebFip1990 => "CEB-FIP (1990)",
        }
    }
}

/// A time-dependent material (Civil NX *Time Dependent Material —
/// Creep/Shrinkage* + *Comp. Strength*).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TdMaterial {
    pub name: String,
    pub code: TdCode,
    /// JTG: Formula instead of the staged tables C.1.2 / C.2.2.
    pub jtg_formula: bool,
    /// JTG grade fcu,k (MPa).
    pub fcu_k: f64,
    /// JTG fck (MPa, Table 3.1.3) / MC90 fck (cylinder, MPa).
    pub fck: f64,
    /// Relative humidity (%).
    pub rh: f64,
    /// Notional size h = 2A/u (mm).
    pub h_mm: f64,
    /// Age at the start of shrinkage ts (d).
    pub ts: f64,
    /// Fly ash content (%), JTG C.2.4.
    pub fly_ash: f64,
    /// Cement class 0..3 = SL, N, R, RS (MC90; strength development).
    pub cement: u8,
    /// Shared CEB-FIP family coefficients.
    pub coeffs: CoeffSet,
    /// JTG: fcm = a·fcu,k + b.
    pub fcm_a: f64,
    pub fcm_b: f64,
    /// JTG βsc.
    pub beta_sc: f64,
    /// JTG RH buckets: split, representative low / high.
    pub rh_split: f64,
    pub rh_rep_low: f64,
    pub rh_rep_high: f64,
    /// JTG ≥C50 reduction √(ref/fck)^n.
    pub hs_correction: bool,
    pub hs_fcu_threshold: f64,
    pub hs_ref_fck: f64,
    pub hs_exponent: f64,
    /// JTG Table C.1.2 εcs0 (×1e-3) [40–70 %, 70–99 %].
    pub eps_cs0_table: [f64; 2],
    /// JTG Table C.2.2 φ0 [t0 row][bucket·4 + h col].
    pub phi0_table: [[f64; 8]; 6],
    /// MC90 fcm = fck + Δf.
    pub delta_f: f64,
    /// Strength / modulus development: MC90 s for SL, N, R, RS.
    pub s_cement: [f64; 4],
    /// Use the modulus development E(t) = βcc(t)^0.5·E28 (otherwise E28).
    pub modulus_development: bool,
    /// P9: notional size per element from its section, h = 2A/u (u =
    /// outer perimeter + `inner_perimeter_factor` × inner perimeter);
    /// elements without a section polygon keep `h_mm`.  Files saved
    /// before P9 load with this off (their manual h is kept).
    #[serde(default = "no")]
    pub h_auto: bool,
    /// P9: share of the inner (cell) perimeter counted as exposed to the
    /// atmosphere.  JTG 3362 Annex C only says "perimeter in contact with
    /// the atmosphere" — 1.0 is the literal reading (partial); 0.5 is
    /// common practice for closed cells.
    pub inner_perimeter_factor: f64,
}

fn no() -> bool {
    false
}

/// Provenance of the P9 notional-size inputs.
pub fn notional_size_provenance() -> Vec<design_codes::time_dependent::ParamInfo> {
    vec![design_codes::time_dependent::ParamInfo {
        key: "inner_perimeter_factor",
        label: "箱形截面内周长计入系数（JTG 3362 附录 C 仅规定 u 为与大气接触的周长；1.0 = 字面理解，常用 0.5）",
        unit: "",
        default: 1.0,
        status: design_codes::time_dependent::VerificationStatus::Partial,
        source: "JTG 3362-2018 Appendix C (C.1.1 / C.2.1: h = 2A/u, u = perimeter in contact with the atmosphere; Table C.2.2 note: mean A and u for variable sections) — inner-cell share not specified",
    }]
}

impl Default for TdMaterial {
    fn default() -> Self {
        let j = Jtg3362CreepShrinkage::default();
        let m = CebFip1990CreepShrinkage::default();
        Self {
            name: "TD-C50".into(),
            code: TdCode::Jtg3362,
            jtg_formula: false,
            fcu_k: j.fcu_k,
            fck: j.fck,
            rh: j.rh,
            h_mm: j.h_mm,
            ts: j.ts,
            fly_ash: 0.0,
            cement: 1,
            coeffs: CoeffSet::from(j.coeffs),
            fcm_a: j.fcm_a,
            fcm_b: j.fcm_b,
            beta_sc: j.beta_sc,
            rh_split: j.rh_split,
            rh_rep_low: j.rh_rep_low,
            rh_rep_high: j.rh_rep_high,
            hs_correction: j.hs_correction,
            hs_fcu_threshold: j.hs_fcu_threshold,
            hs_ref_fck: j.hs_ref_fck,
            hs_exponent: j.hs_exponent,
            eps_cs0_table: j.eps_cs0_table,
            phi0_table: j.phi0_table,
            delta_f: m.delta_f,
            s_cement: m.s_cement,
            modulus_development: true,
            h_auto: true,
            inner_perimeter_factor: 1.0,
        }
    }
}

impl TdMaterial {
    /// Code defaults for a new material of `code` (keeps the name and the
    /// member-specific inputs RH, h, ts, grade).
    pub fn reset_coefficients(&mut self) {
        let d = TdMaterial {
            name: self.name.clone(),
            code: self.code,
            fcu_k: self.fcu_k,
            fck: self.fck,
            rh: self.rh,
            h_mm: self.h_mm,
            ts: self.ts,
            fly_ash: self.fly_ash,
            cement: self.cement,
            jtg_formula: self.jtg_formula,
            h_auto: self.h_auto,
            inner_perimeter_factor: self.inner_perimeter_factor,
            ..TdMaterial::default()
        };
        *self = d;
    }

    pub fn jtg(&self) -> Jtg3362CreepShrinkage {
        let mut j = Jtg3362CreepShrinkage::default();
        self.coeffs.apply(&mut j.coeffs);
        j.method = if self.jtg_formula {
            JtgMethod::Formula
        } else {
            JtgMethod::StagedTable
        };
        j.fcu_k = self.fcu_k;
        j.fck = self.fck;
        j.rh = self.rh;
        j.h_mm = self.h_mm;
        j.ts = self.ts;
        j.fly_ash_percent = self.fly_ash;
        j.fcm_a = self.fcm_a;
        j.fcm_b = self.fcm_b;
        j.beta_sc = self.beta_sc;
        j.rh_split = self.rh_split;
        j.rh_rep_low = self.rh_rep_low;
        j.rh_rep_high = self.rh_rep_high;
        j.hs_correction = self.hs_correction;
        j.hs_fcu_threshold = self.hs_fcu_threshold;
        j.hs_ref_fck = self.hs_ref_fck;
        j.hs_exponent = self.hs_exponent;
        j.eps_cs0_table = self.eps_cs0_table;
        j.phi0_table = self.phi0_table;
        j
    }

    pub fn mc90(&self) -> CebFip1990CreepShrinkage {
        let mut m = CebFip1990CreepShrinkage::default();
        self.coeffs.apply(&mut m.coeffs);
        m.fck = self.fck;
        m.delta_f = self.delta_f;
        m.rh = self.rh;
        m.h_mm = self.h_mm;
        m.ts = self.ts;
        m.cement = match self.cement {
            0 => CementClass::Sl,
            2 => CementClass::R,
            3 => CementClass::Rs,
            _ => CementClass::N,
        };
        m.s_cement = self.s_cement;
        m
    }

    /// φ(t, t0) referred to E28 (ages in days).
    pub fn creep(&self, t: f64, t0: f64) -> f64 {
        match self.code {
            TdCode::Jtg3362 => self.jtg().creep_coefficient(t, t0),
            TdCode::CebFip1990 => self.mc90().creep_coefficient(t, t0),
        }
    }

    /// Total shrinkage εcs(t, ts), positive = shortening.
    pub fn shrinkage(&self, t: f64) -> f64 {
        match self.code {
            TdCode::Jtg3362 => self.jtg().shrinkage_total(t),
            TdCode::CebFip1990 => self.mc90().shrinkage_total(t),
        }
    }

    /// E(t)/E28 (MC90 βcc(t)^0.5; JTG gives no development → MC90 form,
    /// partial).
    pub fn modulus_ratio(&self, t: f64) -> f64 {
        if !self.modulus_development {
            return 1.0;
        }
        let m = self.mc90();
        m.ec_at(t) / m.ec28()
    }

    pub fn validate(&self) -> Result<(), String> {
        let pos = |n: &str, v: f64| {
            if v.is_finite() && v > 0.0 {
                Ok(())
            } else {
                Err(trf!("{n} must be > 0", "{n} 必须 > 0"))
            }
        };
        pos("h", self.h_mm)?;
        if !(0.0..=1.0).contains(&self.inner_perimeter_factor) {
            return Err("inner perimeter factor must be within [0, 1]".into());
        }
        pos("ts", self.ts)?;
        pos("fck", self.fck)?;
        if !(self.rh > 0.0 && self.rh < 100.0) {
            return Err("RH must be within (0, 100) %".into());
        }
        if self.code == TdCode::Jtg3362 {
            pos("fcu,k", self.fcu_k)?;
        }
        let c = &self.coeffs;
        for (k, v) in [("RH0", c.rh0), ("h0", c.h0), ("t1", c.t1), ("fcm0", c.fcm0)] {
            pos(k, v)?;
        }
        Ok(())
    }

    /// Provenance rows `(key, label, status, source)` of the active code.
    pub fn provenance(&self) -> Vec<design_codes::time_dependent::ParamInfo> {
        let mut v = CreepShrinkageCoefficients::provenance();
        v.extend(match self.code {
            TdCode::Jtg3362 => Jtg3362CreepShrinkage::provenance(),
            TdCode::CebFip1990 => CebFip1990CreepShrinkage::provenance(),
        });
        v
    }
}

// ── Tendons ─────────────────────────────────────────────────────────────

/// Tendon property (Civil NX *Tendon Property*, internal post-tensioned).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TendonProperty {
    pub name: String,
    /// Total strand area Ap of one tendon (m²).
    pub area: f64,
    /// Duct diameter (m, display only).
    pub duct_d: f64,
    /// Duct type, index into `DuctType::ALL` (Table 6.2.2).
    pub duct: u8,
    /// fpk (MPa), Ep (MPa).
    pub fpk: f64,
    pub ep: f64,
    /// σcon / fpk (≤ 0.75 internal, §6.1.4).
    pub con_ratio: f64,
    /// Friction μ, κ (1/m) — default from Table 6.2.2 for the duct.
    pub mu: f64,
    pub kappa: f64,
    /// Anchor type, index into the anchorage table (Table 6.2.3).
    pub anchor: u8,
    /// Anchorage slip ΣΔl at the start / end (mm).
    pub slip_start: f64,
    pub slip_end: f64,
    /// Low relaxation (ζ = 0.3) vs normal (ζ = 1.0).
    pub low_relaxation: bool,
    /// Overstress jacking (ψ = 0.9).
    pub overstress: bool,
    pub relax: RelaxSet,
    /// Relaxation development Table C.3.1: ratio at 2, 10, 20, 30, 40 d.
    pub relax_time_ratio: [f64; 5],
    pub loss6: Loss6Set,
    /// P9: σpc of σl6 includes the permanent loads (the cases of the
    /// stage load groups, solved on the final structure) at the tendon
    /// level — JTG 3362 §6.2.7 "the influence of member self-weight may be
    /// considered".  Default off (prestress alone).
    pub sigma_pc_permanent: bool,
    /// Number of jacking batches m (σl4 = (m−1)/2·αEp·Δσpc, App. H).
    pub batches: u32,
    /// Appendix H divisor 2.
    pub es_divisor: f64,
    /// F4: station-varying time-dependent losses (sigma_pc, concrete
    /// age and relaxation evaluated per station/span, each span
    /// carries its own remaining-force curve into the staged
    /// solver).  `true` restores the pre-F4 uniform fraction.
    pub uniform_time_losses: bool,
}

pub const ANCHOR_TYPES: [(AnchorType, &str); 8] = [
    (AnchorType::SteelCone, "Steel cone"),
    (AnchorType::WedgeWithPressure, "Wedge, with top pressure"),
    (
        AnchorType::WedgeWithoutPressure,
        "Wedge, without top pressure",
    ),
    (AnchorType::ButtonHead, "Button head"),
    (AnchorType::AddedPad, "Added pad"),
    (AnchorType::NutGap, "Nut gap"),
    (AnchorType::CementJoint, "Cement mortar joint"),
    (AnchorType::EpoxyJoint, "Epoxy joint"),
];

pub const DUCT_TYPES: [&str; 7] = [
    "Corrugated metal",
    "Corrugated plastic",
    "Iron sheet",
    "Steel pipe",
    "Removable core",
    "External, steel tube",
    "External, HDPE",
];

impl Default for TendonProperty {
    fn default() -> Self {
        let s = StrandProperties::default();
        let r = RelaxationParams::default();
        let f = DuctFrictionTable::default().coefficients(
            DuctType::CorrugatedMetal,
            false,
            false,
            RangePick::Upper,
        );
        let slip = design_codes::prestress::AnchorSlipTable::default();
        Self {
            name: "15.2-12".into(),
            // 12 strands Φs15.2: 12 × 140 mm².
            area: 12.0 * 140.0e-6,
            duct_d: 0.09,
            duct: 0,
            fpk: s.fpk,
            ep: s.ep,
            con_ratio: s.con_ratio_internal,
            mu: f.mu,
            kappa: f.k,
            anchor: 2,
            slip_start: slip.slip(AnchorType::WedgeWithoutPressure),
            slip_end: slip.slip(AnchorType::WedgeWithoutPressure),
            low_relaxation: true,
            overstress: false,
            relax: RelaxSet::from(r),
            relax_time_ratio: r.time_ratio,
            loss6: Loss6Set::default(),
            sigma_pc_permanent: false,
            batches: 1,
            es_divisor: ElasticShorteningParams::default().h_divisor,
            uniform_time_losses: false,
        }
    }
}

impl TendonProperty {
    /// Table 6.2.2 μ, κ of the duct type.
    pub fn table_friction(&self) -> FrictionCoefficients {
        let d = DuctType::ALL[(self.duct as usize).min(6)];
        DuctFrictionTable::default().coefficients(d, false, false, RangePick::Upper)
    }

    /// Table 6.2.3 slip of the anchor type (mm).
    pub fn table_slip(&self) -> f64 {
        design_codes::prestress::AnchorSlipTable::default()
            .slip(ANCHOR_TYPES[(self.anchor as usize).min(7)].0)
    }

    pub fn sigma_con(&self) -> f64 {
        self.con_ratio * self.fpk
    }

    fn relaxation(&self) -> RelaxationParams {
        let mut r = RelaxationParams::default();
        self.relax.apply(&mut r);
        r.time_ratio = self.relax_time_ratio;
        r
    }

    pub fn validate(&self) -> Result<(), String> {
        let n = &self.name;
        for (k, v) in [
            ("area", self.area),
            ("fpk", self.fpk),
            ("Ep", self.ep),
            ("σcon/fpk", self.con_ratio),
        ] {
            if !(v.is_finite() && v > 0.0) {
                return Err(trf!(
                    "Tendon property '{n}': {k} must be > 0",
                    "钢束特性值“{n}”：{k} 必须 > 0"
                ));
            }
        }
        for (k, v) in [
            ("μ", self.mu),
            ("κ", self.kappa),
            ("slip", self.slip_start),
            ("slip", self.slip_end),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                return Err(trf!(
                    "Tendon property '{n}': {k} must be ≥ 0",
                    "钢束特性值“{n}”：{k} 必须 ≥ 0"
                ));
            }
        }
        let lim = StrandProperties::default();
        if self.con_ratio > lim.con_ratio_internal + lim.overstress_allowance + 1e-12 {
            return Err(trf!(
                "Tendon property '{n}': σcon = {:.3}·fpk exceeds 0.75 + 0.05 (§6.1.4)",
                "钢束特性值“{n}”：σcon = {:.3}·fpk 超过 0.75 + 0.05（§6.1.4）",
                self.con_ratio
            ));
        }
        Ok(())
    }
}

/// Curve through the profile points.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum ProfileCurve {
    /// Straight segments between the points.
    Straight,
    /// One parabola through each consecutive point triple (odd count).
    #[default]
    Parabolic,
}

/// Tendon profile (Civil NX *Tendon Profile*, 2-D along an element chain).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TendonProfileDef {
    pub name: String,
    pub property: String,
    /// Ordered element chain.
    pub members: Vec<u32>,
    /// Eccentricity axis: 2 = local z (default; Civil NX: section depth ∥
    /// local z, positive up at β = 0), 1 = local y.
    pub axis: u8,
    /// `(x along the chain from its start, eccentricity)` (m).
    pub points: Vec<[f64; 2]>,
    pub curve: ProfileCurve,
    /// 0 = start, 1 = end, 2 = both.
    pub jacking: u8,
}

impl Default for TendonProfileDef {
    fn default() -> Self {
        Self {
            name: "T1".into(),
            property: String::new(),
            members: Vec::new(),
            axis: 2,
            points: Vec::new(),
            curve: ProfileCurve::Parabolic,
            jacking: 0,
        }
    }
}

/// Stage tendons, their names and the loss table rows.
pub type StageTendonSet = (Vec<StageTendon>, Vec<String>, Vec<TendonLossRow>);

/// Tendon input.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct TendonData {
    pub properties: Vec<TendonProperty>,
    pub profiles: Vec<TendonProfileDef>,
}

/// One row of the tendon loss table.
#[derive(Debug, Clone, PartialEq)]
pub struct TendonLossRow {
    pub tendon: String,
    pub x: f64,
    /// Stresses (Pa): after friction, after anchorage set, after elastic
    /// shortening, final (after relaxation and creep/shrinkage at the end
    /// of the last stage).
    pub after_friction: f64,
    pub after_anchorage: f64,
    pub after_es: f64,
    pub final_stress: f64,
    /// Losses σl1, σl2, σl4, σl5, σl6 (Pa).
    pub losses: [f64; 5],
}

/// Geometry of a profile along its chain: per member `(model index,
/// start x, length)`.
pub fn chain_geometry(
    model: &EditModel,
    p: &TendonProfileDef,
) -> Result<Vec<(usize, f64, f64)>, String> {
    let chain = model
        .member_chain(&p.members.iter().map(|&m| MemberId(m)).collect::<Vec<_>>())
        .map_err(|e| trf!("Tendon '{}': {}", "钢束“{}”：{}", p.name, e.message()))?;
    let mut x = 0.0;
    let mut out = Vec::new();
    for (mid, forward) in chain {
        if !forward {
            return Err(trf!(
                "Tendon '{}': element {} points against the chain direction",
                "钢束“{}”：单元 {} 与链方向相反",
                p.name,
                mid.0
            ));
        }
        let i = model.member_index(mid).ok_or("element vanished")?;
        let m = &model.members()[i];
        let (a, b) = (
            model.node(m.node_i).ok_or("node")?,
            model.node(m.node_j).ok_or("node")?,
        );
        let l = (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z);
        out.push((i, x, l));
        x += l;
    }
    Ok(out)
}

impl TendonProfileDef {
    /// Crate profile (x along the chain; eccentricity in `y`).
    pub fn crate_profile(&self) -> Result<CrateProfile, String> {
        let p = &self.points;
        if p.len() < 2 {
            return Err(trf!(
                "Tendon '{}': at least 2 profile points",
                "钢束“{}”：至少 2 个布置形状点",
                self.name
            ));
        }
        if p.windows(2).any(|w| w[1][0] <= w[0][0]) {
            return Err(trf!(
                "Tendon '{}': profile x must increase",
                "钢束“{}”：布置形状 x 必须递增",
                self.name
            ));
        }
        Ok(match self.curve {
            ProfileCurve::Straight => {
                CrateProfile::polyline(&p.iter().map(|q| (q[0], q[1], 0.0)).collect::<Vec<_>>())
            }
            ProfileCurve::Parabolic => {
                if p.len().is_multiple_of(2) {
                    return Err(trf!(
                        "Tendon '{}': parabolic profile needs an odd number of points (triples)",
                        "钢束“{}”：抛物线布置形状需要奇数个点（三点一组）",
                        self.name
                    ));
                }
                CrateProfile::new(
                    p.windows(3)
                        .step_by(2)
                        .map(|w| {
                            QuadSegment::parabola_3pt(
                                w[0][0], w[0][1], w[1][0], w[1][1], w[2][0], w[2][1], 0.0,
                            )
                        })
                        .collect(),
                )
            }
        })
    }
}

impl TendonData {
    pub fn is_empty(&self) -> bool {
        self.properties.is_empty() && self.profiles.is_empty()
    }

    pub fn property(&self, name: &str) -> Option<&TendonProperty> {
        self.properties.iter().find(|p| p.name == name)
    }

    pub fn validate(&self, model: &EditModel) -> Result<(), String> {
        for p in &self.properties {
            p.validate()?;
        }
        for t in &self.profiles {
            if self.property(&t.property).is_none() {
                return Err(trf!(
                    "Tendon '{}': property '{}' does not exist",
                    "钢束“{}”：钢束特性值“{}”不存在",
                    t.name,
                    t.property
                ));
            }
            if !(t.axis == 1 || t.axis == 2) {
                return Err(trf!(
                    "Tendon '{}': axis must be local y or z",
                    "钢束“{}”：轴必须为局部 y 或 z",
                    t.name
                ));
            }
            let geo = chain_geometry(model, t)?;
            let len: f64 = geo.iter().map(|g| g.2).sum();
            let prof = t.crate_profile()?;
            if prof.x_start() < -1e-9 || prof.x_end() > len + 1e-6 {
                return Err(trf!(
                    "Tendon '{}': profile x ∈ [{:.3}, {:.3}] m lies outside the chain (0 … {len:.3} m)",
                    "钢束“{}”：布置形状 x ∈ [{:.3}, {:.3}] m 超出单元链范围（0 … {len:.3} m）",
                    t.name,
                    prof.x_start(),
                    prof.x_end()
                ));
            }
        }
        Ok(())
    }

    /// Immediate + time-dependent losses and the staged-solver tendons.
    /// Returns `(tendons, names, loss rows)`.
    pub fn stage_tendons(
        &self,
        model: &EditModel,
        base: &FrameModel3D,
        cs: &ConstructionData,
    ) -> Result<StageTendonSet, String> {
        let mut out = Vec::new();
        let mut names = Vec::new();
        let mut rows = Vec::new();
        let mut perm: Option<Vec<[f64; 12]>> = None;
        // Stage start times and member cast times (for the concrete age at
        // stressing and the creep / shrinkage loss).
        let mut t = 0.0;
        let mut stressed_at: std::collections::HashMap<&str, f64> = Default::default();
        let mut cast: std::collections::HashMap<u32, f64> = Default::default();
        let group_members = |g: &str| -> Vec<u32> {
            cs.structure_groups
                .iter()
                .filter(|s| s.name == g)
                .flat_map(|s| s.ids.clone())
                .collect()
        };
        for s in &cs.stages {
            for a in &s.elements_on {
                for m in group_members(&a.group) {
                    cast.entry(m).or_insert(t - a.age);
                }
            }
            for n in &s.tendons_on {
                stressed_at.entry(n.as_str()).or_insert(t);
            }
            t += s.duration;
        }
        let t_end = t;
        let first_age = cs
            .stages
            .first()
            .and_then(|s| s.elements_on.first())
            .map_or(28.0, |a| a.age);
        for p in &self.profiles {
            let prop = self
                .property(&p.property)
                .ok_or("tendon property vanished")?;
            let geo = chain_geometry(model, p)?;
            let prof = p.crate_profile()?;
            let (x0, x1) = (prof.x_start(), prof.x_end());
            // Stations: profile ends, member ends, 8 per member.
            let mut st: Vec<f64> = vec![x0, x1];
            for &(_, xs, l) in &geo {
                for k in 0..=8 {
                    st.push(xs + l * k as f64 / 8.0);
                }
            }
            st.retain(|x| *x >= x0 - 1e-9 && *x <= x1 + 1e-9);
            st.sort_by(f64::total_cmp);
            st.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
            let input = TendonLossInput {
                sigma_con: prop.sigma_con(),
                friction: FrictionCoefficients {
                    mu: prop.mu,
                    k: prop.kappa,
                },
                slip_start_mm: prop.slip_start,
                slip_end_mm: prop.slip_end,
                ep: prop.ep,
                jacking: match p.jacking {
                    1 => JackingEnds::End,
                    2 => JackingEnds::Both,
                    _ => JackingEnds::Start,
                },
                anchor_method: AnchorSetMethod::MirrorNumerical,
                ..TendonLossInput::default()
            };
            let res = tendon_instant_losses(&prof, &input, &st);
            let sig_at = |x: f64| -> f64 {
                let s = &res.stations;
                let k = s.partition_point(|q| q.x < x).min(s.len() - 1);
                if k == 0 {
                    return s[0].sigma_after_anchorage;
                }
                let (a, b) = (&s[k - 1], &s[k]);
                let w = if b.x > a.x {
                    (x - a.x) / (b.x - a.x)
                } else {
                    0.0
                };
                a.sigma_after_anchorage + w * (b.sigma_after_anchorage - a.sigma_after_anchorage)
            };
            // Section / concrete at the tendon (first member).
            let m0 = &model.members()[geo[0].0];
            let sec = m0.section;
            let (area, inertia) = (sec.area(), if p.axis == 1 { sec.iz() } else { sec.iy() });
            let ec = sec.E() / 1e6; // MPa
            let alpha = prop.ep / ec;
            let mean_sig: f64 = res
                .stations
                .iter()
                .map(|q| q.sigma_after_anchorage)
                .sum::<f64>()
                / res.stations.len() as f64;
            let mean_e2: f64 =
                st.iter().map(|&x| prof.eval(x).y.powi(2)).sum::<f64>() / st.len() as f64;
            let pe = mean_sig * 1e6 * prop.area; // N
            // σpc at the tendon level from prestress alone (partial) and,
            // optionally, the permanent loads (P9).
            let sigma_pc_prestress = (pe / area + pe * mean_e2 / inertia) / 1e6;
            let mut sigma_pc = sigma_pc_prestress;
            if prop.sigma_pc_permanent {
                if perm.is_none() {
                    perm = Some(permanent_forces(model, cs)?);
                }
                let pf = perm.as_ref().expect("set above");
                let mut acc = (0.0, 0usize);
                for &(mi, xs, l) in &geo {
                    let Some(f) = pf.get(mi) else { continue };
                    let msec = model.members()[mi].section;
                    let (a_m, i_m) = (msec.area(), if p.axis == 1 { msec.iz() } else { msec.iy() });
                    for (x, n_t, msag) in [
                        (xs, -f[0], if p.axis == 1 { -f[5] } else { f[4] }),
                        (xs + l, f[6], if p.axis == 1 { f[11] } else { -f[10] }),
                    ] {
                        if x < x0 - 1e-9 || x > x1 + 1e-9 {
                            continue;
                        }
                        // Compression positive: Nc/A + M·e/I (e signed).
                        acc.0 += (-n_t / a_m + msag * prof.eval(x).y / i_m) / 1e6;
                        acc.1 += 1;
                    }
                }
                if acc.1 > 0 {
                    sigma_pc += acc.0 / acc.1 as f64;
                }
            }
            let l4 = ElasticShorteningParams {
                h_divisor: prop.es_divisor,
            }
            .post_tension_simplified(
                alpha,
                prop.batches as usize,
                sigma_pc / prop.batches.max(1) as f64,
            );
            let sigma_pe0 = (mean_sig - l4).max(1.0);
            // Time-dependent losses.
            let ts = stressed_at.get(p.name.as_str()).copied().unwrap_or(0.0);
            let td_eff = cs.member_td(model, m0).map(|(t, _)| t);
            let td = td_eff.as_ref();
            let cast0 = cast.get(&m0.id.0).copied().unwrap_or(-first_age);
            let age0 = (ts - cast0).max(1.0);
            let (rho, rho_ps) = design_codes::prestress::reinforcement_ratios(
                prop.area,
                0.0,
                mean_e2.sqrt(),
                0.0,
                area,
                inertia,
            );
            let relax = prop.relaxation();
            let l6p = {
                let mut c = CreepShrinkageLossParams::default();
                prop.loss6.apply(&mut c);
                c
            };
            let l5_final = relax.strand_loss(
                sigma_pe0,
                prop.fpk,
                if prop.overstress {
                    JackingProcedure::Overstress
                } else {
                    JackingProcedure::OneTime
                },
                if prop.low_relaxation {
                    RelaxationClass::Low
                } else {
                    RelaxationClass::Normal
                },
            );
            let fcu_prime = td.map_or(0.0, |t| t.fcu_k);
            let time_loss = |days: f64| -> (f64, f64) {
                let l5 = l5_final * relax.time_ratio_at(days);
                let l6 = td.map_or(0.0, |t| {
                    let a = age0 + days;
                    let eps = (t.shrinkage(a) - t.shrinkage(age0)).max(0.0);
                    l6p.loss(
                        prop.ep,
                        eps,
                        alpha,
                        sigma_pc,
                        t.creep(a, age0),
                        rho,
                        rho_ps,
                        fcu_prime,
                    )
                });
                (l5, l6)
            };
            // F4 station-varying time-dependent losses: sigma_pc,
            // concrete age at stressing and relaxation follow the
            // local eccentricity / section / cast time (the permanent
            // -load share of sigma_pc stays the mean value, partial).
            let permanent_share = sigma_pc - sigma_pc_prestress;
            let member_at = |x: f64| -> usize {
                geo.iter()
                    .position(|&(_, xs, l)| x <= xs + l + 1e-9)
                    .unwrap_or(geo.len() - 1)
            };
            let sigma_pc_at = |x: f64| -> f64 {
                let (mi, _, _) = geo[member_at(x)];
                let msec = model.members()[mi].section;
                let (a_m, i_m) = (msec.area(), if p.axis == 1 { msec.iz() } else { msec.iy() });
                let pe_x = (sig_at(x) - l4).max(0.0) * 1e6 * prop.area;
                let e = prof.eval(x).y;
                (pe_x / a_m + pe_x * e * e / i_m) / 1e6 + permanent_share
            };
            let time_loss_at = |days: f64, x: f64| -> (f64, f64) {
                if prop.uniform_time_losses {
                    return time_loss(days);
                }
                let (mi, _, _) = geo[member_at(x)];
                let member = &model.members()[mi];
                let age_x = (ts - cast.get(&member.id.0).copied().unwrap_or(-first_age)).max(1.0);
                let sig_pe0_x = (sig_at(x) - l4).max(1.0);
                let l5 = relax.strand_loss(
                    sig_pe0_x,
                    prop.fpk,
                    if prop.overstress {
                        JackingProcedure::Overstress
                    } else {
                        JackingProcedure::OneTime
                    },
                    if prop.low_relaxation {
                        RelaxationClass::Low
                    } else {
                        RelaxationClass::Normal
                    },
                ) * relax.time_ratio_at(days);
                let td_x = cs.member_td(model, member).map(|(t, _)| t);
                let l6 = td_x.as_ref().map_or(0.0, |t| {
                    let a = age_x + days;
                    let eps = (t.shrinkage(a) - t.shrinkage(age_x)).max(0.0);
                    l6p.loss(
                        prop.ep,
                        eps,
                        alpha,
                        sigma_pc_at(x),
                        t.creep(a, age_x),
                        rho,
                        rho_ps,
                        t.fcu_k,
                    )
                });
                (l5, l6)
            };
            let samples = [
                1.0, 2.0, 5.0, 10.0, 20.0, 30.0, 40.0, 60.0, 90.0, 180.0, 365.0, 730.0, 1825.0,
                3650.0, 10000.0, 36500.0,
            ];
            let remaining: Vec<(f64, f64)> = samples
                .iter()
                .map(|&d| {
                    let (l5, l6) = time_loss(d);
                    (d, ((sigma_pe0 - l5 - l6) / sigma_pe0).max(0.0))
                })
                .collect();
            for s in &res.stations {
                let (l5e, l6e) = time_loss_at((t_end - ts).max(0.0), s.x);
                let after_es = s.sigma_after_anchorage - l4;
                rows.push(TendonLossRow {
                    tendon: p.name.clone(),
                    x: s.x,
                    after_friction: s.sigma_after_friction * 1e6,
                    after_anchorage: s.sigma_after_anchorage * 1e6,
                    after_es: after_es * 1e6,
                    final_stress: (after_es - l5e - l6e) * 1e6,
                    losses: [s.loss_friction, s.loss_anchorage, l4, l5e, l6e].map(|v| v * 1e6),
                });
            }
            // Equivalent loads at the transfer force (after friction,
            // anchorage and elastic shortening).  F4: each span also
            // gets its own packet + remaining-fraction curve from the
            // station-varying losses at its midpoint (uniform mode
            // keeps the single mean curve).
            let es_frac = sigma_pe0 / mean_sig.max(1.0);
            let mut spans = Vec::new();
            let mut span_mids: Vec<f64> = Vec::new();
            for &(mi, xs, l) in &geo {
                let (a, b) = (xs.max(x0), (xs + l).min(x1));
                if b - a <= 1e-9 {
                    continue;
                }
                if (a - xs).abs() > 1e-6 || (b - xs - l).abs() > 1e-6 {
                    return Err(trf!(
                        "Tendon '{}': the profile must start and end at element nodes (element {})",
                        "钢束“{}”：布置形状必须起止于单元节点（单元 {}）",
                        p.name,
                        model.members()[mi].id.0
                    ));
                }
                let e = [prof.eval(a).y, prof.eval((a + b) / 2.0).y, prof.eval(b).y];
                let pw = if prop.uniform_time_losses {
                    [sig_at(a), sig_at(b)].map(|s| s * 1e6 * prop.area * es_frac)
                } else {
                    [sig_at(a) - l4, sig_at(b) - l4].map(|s| s.max(0.0) * 1e6 * prop.area)
                };
                span_mids.push((a + b) / 2.0);
                spans.push(TendonSpan {
                    member: mi,
                    dir: p.axis as usize,
                    e,
                    p: pw,
                });
            }
            let loads = tendon_packet(base, &spans)
                .map_err(|e| trf!("Tendon '{}': {e}", "钢束“{}”：{e}", p.name))?;
            let (span_loads, span_remaining) = if prop.uniform_time_losses {
                (Vec::new(), Vec::new())
            } else {
                let mut sl = Vec::new();
                let mut sr = Vec::new();
                for (span, &mid) in spans.iter().zip(&span_mids) {
                    sl.push(
                        tendon_packet(base, std::slice::from_ref(span))
                            .map_err(|e| trf!("Tendon '{}': {e}", "钢束“{}”：{e}", p.name))?,
                    );
                    let sig_pe0_mid = (sig_at(mid) - l4).max(1.0);
                    sr.push(
                        samples
                            .iter()
                            .map(|&d| {
                                let (l5, l6) = time_loss_at(d, mid);
                                (d, ((sig_pe0_mid - l5 - l6) / sig_pe0_mid).max(0.0))
                            })
                            .collect::<Vec<_>>(),
                    );
                }
                (sl, sr)
            };
            out.push(StageTendon {
                loads,
                remaining,
                span_loads,
                span_remaining,
            });
            names.push(p.name.clone());
        }
        Ok((out, names, rows))
    }
}

/// P9: summed member end forces (local, 12 per member) of the static load
/// cases used by the stage load groups, solved on the complete structure.
fn permanent_forces(model: &EditModel, cs: &ConstructionData) -> Result<Vec<[f64; 12]>, String> {
    let mut cases: Vec<u32> = cs
        .load_groups
        .iter()
        .flat_map(|g| g.cases.clone())
        .collect();
    cases.sort_unstable();
    cases.dedup();
    let mut sum = vec![[0.0; 12]; model.members().len()];
    for c in cases {
        let fm = model
            .to_frame_model_for_case(crate::edit_model::LoadCaseId(c))
            .map_err(|e| e.message())?;
        let r = fm
            .solve()
            .map_err(|e| trf!("σpc permanent loads: {e}", "σpc 永久荷载：{e}"))?;
        for (s, f) in sum.iter_mut().zip(&r.member_end_forces) {
            for k in 0..12 {
                s[k] += f[k];
            }
        }
    }
    Ok(sum)
}
