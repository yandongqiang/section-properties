//! Steel–concrete composite bridge girder design core （钢混组合梁）,
//! JTG/T D64-01 / GB 50917 *style* (composite round, 2026-12).
//!
//! Pure functions on one composite section (steel I or box girder + concrete
//! deck): effective deck width estimate, transformed-section properties
//! (steel alone / short-term / creep-adjusted long-term), staged stress
//! accumulation (erection → wet deck → superimposed dead → live), shrinkage
//! redistribution and temperature-gradient stresses, plastic flexural
//! capacity with full / partial shear connection and a simplified hogging
//! capacity, web shear, construction-stage lateral-torsional buckling,
//! headed-stud shear connection, deck longitudinal shear and a fatigue
//! stress-range ratio.  The app collects section / force data and loops
//! over design positions; nothing here knows about the model or a GUI.
//!
//! **Units:** N, mm, MPa (= N/mm²), N·mm.  Moments are *sagging positive*
//! (deck in compression); stresses are **compression positive** (tension
//! negative), following [`crate::psc_design`].  `y` is measured upward from
//! the steel bottom fibre.  Concrete stresses are always the *actual*
//! concrete stress (steel-equivalent transformed stress divided by the
//! modular ratio `n`).
//!
//! **Verification status: every coefficient is partial.**  The formulas are
//! the well-known analogues shared by JTG/T D64-01 《公路钢混组合桥梁设计与
//! 施工规范》, GB 50917 《钢-混凝土组合桥梁设计规范》, GB 50017 composite-beam
//! provisions and EN 1994-2, transcribed from secondary sources / memory
//! without the printed standards at hand.  Clause numbers are therefore
//! deliberately *not* cited; each value lives in [`CompositeCoefficients`]
//! with its provenance ([`CompositeCoefficients::provenance`]) so the GUI
//! can edit / reset it, and the defaults must be re-checked by the user
//! against the printed text.
//!
//! Honest simplifications (all labelled at the function): haunch concrete
//! counts in the elastic transformed section (width = top-flange width) but
//! is neglected in the plastic stress block; the deck is uncracked in
//! sagging service checks and fully cracked (reinforcement only) in
//! hogging; partial shear connection interpolates between the steel-alone
//! and full-composite plastic moments; web shear buckling, deck punching,
//! stud group / edge effects and construction-stage local buckling are not
//! modelled.

use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC: &str = "JTG/T D64-01 / GB 50917 / GB 50017 composite-beam style formula from secondary sources / memory — partial, re-check against the printed standard";
const SRC_EC4: &str = "EN 1994-2 analogue from secondary sources / memory — partial, re-check against the printed standard";
const SRC_MECH: &str =
    "structural mechanics (transformed section / AAEM ageing) — method exact, input values partial";

// ── Coefficients ─────────────────────────────────────────────────────────

/// Every code-derived coefficient of this module (GUI-editable, defaults
/// are the style-analogue values, all partial — see module docs).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompositeCoefficients {
    /// Effective width candidate `span / eff_width_span_divisor` (6).
    pub eff_width_span_divisor: f64,
    /// Effective width candidate `b_top + mult · t_c` (12, i.e. 6·t_c a side).
    pub eff_width_deck_thickness_mult: f64,
    /// Creep coefficient φ for the long-term modular ratio / AAEM (2.0).
    pub creep_phi: f64,
    /// Ageing coefficient χ in `n_L = n_0·(1 + φ·χ)` (0.8).
    pub aging_chi: f64,
    /// Shrinkage strain magnitude ε_sh (positive shortening, 300 µε).
    pub shrinkage_strain: f64,
    /// Thermal expansion coefficient α (1e-5 /°C).
    pub thermal_alpha: f64,
    /// Concrete stress-block intensity factor on `f_cd` (1.0; `f_cd` is
    /// already a design value).
    pub stress_block_factor: f64,
    /// Partial-connection interpolation exponent:
    /// `M = M_steel + η^exp·(M_full − M_steel)` (1.0 = linear).
    pub partial_connection_exponent: f64,
    /// Web shear capacity factor on `f_y/√3 · A_w` (1.0).
    pub web_shear_coeff: f64,
    /// LTB moment-gradient factor C1 on the elastic critical moment (1.0).
    pub ltb_mcr_coeff: f64,
    /// LTB reduction-curve imperfection factor α_LT (0.34, curve b style).
    pub ltb_alpha: f64,
    /// Steel Poisson ratio ν for `G = E_s/(2(1+ν))` (0.3).
    pub poisson_ratio: f64,
    /// Stud concrete-crushing coefficient: `P = c·A_s·√(E_c·f_ck)` (0.43).
    pub stud_concrete_coeff: f64,
    /// Stud steel coefficient: `P = c·A_s·f_u` (0.7).
    pub stud_steel_coeff: f64,
    /// Stud resistance factor dividing the min of the two modes (1.0;
    /// set e.g. 1.25 for an EN 1994-2 γ_V style margin).
    pub stud_resistance_factor: f64,
    /// Max longitudinal stud spacing as a multiple of deck thickness (6).
    pub stud_max_spacing_deck_mult: f64,
    /// Max longitudinal stud spacing, absolute cap (800 mm).
    pub stud_max_spacing_abs: f64,
    /// Deck longitudinal-shear concrete term factor on `f_td·t_c` per
    /// shear plane (1.0).
    pub deck_shear_concrete_coeff: f64,
    /// Deck longitudinal-shear transverse-reinforcement term factor (1.0).
    pub deck_shear_reinf_coeff: f64,
    /// Fatigue detail category Δσ_C at the reference cycles (80 MPa,
    /// headed-stud style default).
    pub fatigue_detail_category: f64,
    /// Fatigue reference cycles N_C (2e6).
    pub fatigue_ref_cycles: f64,
    /// Fatigue S–N slope exponent m in `(N_C/N)^(1/m)` (3).
    pub fatigue_slope_exponent: f64,
    /// Fatigue resistance factor γ_Mf dividing the allowable range (1.0).
    pub fatigue_gamma: f64,
}

impl Default for CompositeCoefficients {
    fn default() -> Self {
        Self {
            eff_width_span_divisor: 6.0,
            eff_width_deck_thickness_mult: 12.0,
            creep_phi: 2.0,
            aging_chi: 0.8,
            shrinkage_strain: 3.0e-4,
            thermal_alpha: 1.0e-5,
            stress_block_factor: 1.0,
            partial_connection_exponent: 1.0,
            web_shear_coeff: 1.0,
            ltb_mcr_coeff: 1.0,
            ltb_alpha: 0.34,
            poisson_ratio: 0.3,
            stud_concrete_coeff: 0.43,
            stud_steel_coeff: 0.7,
            stud_resistance_factor: 1.0,
            stud_max_spacing_deck_mult: 6.0,
            stud_max_spacing_abs: 800.0,
            deck_shear_concrete_coeff: 1.0,
            deck_shear_reinf_coeff: 1.0,
            fatigue_detail_category: 80.0,
            fatigue_ref_cycles: 2.0e6,
            fatigue_slope_exponent: 3.0,
            fatigue_gamma: 1.0,
        }
    }
}

impl CompositeCoefficients {
    /// Provenance of every coefficient.  All entries are
    /// [`VerificationStatus::Partial`]: style analogues from secondary
    /// sources, no clause precision claimed.
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Self::default();
        let p = |key, label, unit, default, source| ParamInfo {
            key,
            label,
            unit,
            default,
            status: VerificationStatus::Partial,
            source,
        };
        vec![
            p(
                "eff_width_span_divisor",
                "有效宽度 跨度除数 L/6",
                "",
                d.eff_width_span_divisor,
                SRC,
            ),
            p(
                "eff_width_deck_thickness_mult",
                "有效宽度 12·tc 系数",
                "",
                d.eff_width_deck_thickness_mult,
                SRC,
            ),
            p("creep_phi", "徐变系数 φ", "", d.creep_phi, SRC_MECH),
            p("aging_chi", "老化系数 χ", "", d.aging_chi, SRC_MECH),
            p(
                "shrinkage_strain",
                "收缩应变 εsh",
                "",
                d.shrinkage_strain,
                SRC_MECH,
            ),
            p(
                "thermal_alpha",
                "线膨胀系数 α",
                "1/°C",
                d.thermal_alpha,
                SRC,
            ),
            p(
                "stress_block_factor",
                "混凝土应力块系数",
                "",
                d.stress_block_factor,
                SRC,
            ),
            p(
                "partial_connection_exponent",
                "部分连接插值指数",
                "",
                d.partial_connection_exponent,
                SRC_EC4,
            ),
            p(
                "web_shear_coeff",
                "腹板抗剪系数",
                "",
                d.web_shear_coeff,
                SRC,
            ),
            p(
                "ltb_mcr_coeff",
                "整体稳定 C1 系数",
                "",
                d.ltb_mcr_coeff,
                SRC_EC4,
            ),
            p("ltb_alpha", "整体稳定曲线 αLT", "", d.ltb_alpha, SRC_EC4),
            p(
                "poisson_ratio",
                "钢材泊松比 ν",
                "",
                d.poisson_ratio,
                SRC_MECH,
            ),
            p(
                "stud_concrete_coeff",
                "栓钉混凝土项系数 0.43",
                "",
                d.stud_concrete_coeff,
                SRC,
            ),
            p(
                "stud_steel_coeff",
                "栓钉钢材项系数 0.7",
                "",
                d.stud_steel_coeff,
                SRC,
            ),
            p(
                "stud_resistance_factor",
                "栓钉抗力系数",
                "",
                d.stud_resistance_factor,
                SRC,
            ),
            p(
                "stud_max_spacing_deck_mult",
                "栓钉最大间距 6·tc 系数",
                "",
                d.stud_max_spacing_deck_mult,
                SRC_EC4,
            ),
            p(
                "stud_max_spacing_abs",
                "栓钉最大间距上限",
                "mm",
                d.stud_max_spacing_abs,
                SRC_EC4,
            ),
            p(
                "deck_shear_concrete_coeff",
                "桥面板纵向抗剪混凝土项系数",
                "",
                d.deck_shear_concrete_coeff,
                SRC_EC4,
            ),
            p(
                "deck_shear_reinf_coeff",
                "桥面板纵向抗剪钢筋项系数",
                "",
                d.deck_shear_reinf_coeff,
                SRC_EC4,
            ),
            p(
                "fatigue_detail_category",
                "疲劳细节类别 ΔσC",
                "MPa",
                d.fatigue_detail_category,
                SRC_EC4,
            ),
            p(
                "fatigue_ref_cycles",
                "疲劳参考循环次数 NC",
                "",
                d.fatigue_ref_cycles,
                SRC_EC4,
            ),
            p(
                "fatigue_slope_exponent",
                "疲劳 S-N 斜率指数 m",
                "",
                d.fatigue_slope_exponent,
                SRC_EC4,
            ),
            p(
                "fatigue_gamma",
                "疲劳抗力系数 γMf",
                "",
                d.fatigue_gamma,
                SRC_EC4,
            ),
        ]
    }
}

// ── Section input ────────────────────────────────────────────────────────

/// One steel plate (flange), mm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plate {
    pub width: f64,
    pub thickness: f64,
}

impl Plate {
    pub fn area(&self) -> f64 {
        self.width * self.thickness
    }
}

/// Steel I / box girder + concrete deck, the single section input of this
/// module.  Geometry stacks upward from the steel bottom fibre: bottom
/// flange, web(s), top flange, haunch （承托， optional), deck.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompositeSection {
    pub top_flange: Plate,
    /// Clear web height between flanges (mm).
    pub web_height: f64,
    pub web_thickness: f64,
    /// 1 = I girder, 2 = box girder.
    pub web_count: u32,
    pub bottom_flange: Plate,
    /// Effective deck width b_eff (mm) — see [`effective_width`].
    pub deck_beff: f64,
    /// Deck thickness t_c (mm).
    pub deck_thickness: f64,
    /// Haunch height between steel top and deck soffit (mm, 0 = none).
    /// Elastic width taken as the top-flange width; neglected in ULS.
    pub haunch_height: f64,
    /// Steel modulus E_s (MPa).
    pub es: f64,
    /// Steel yield strength f_y (MPa, design or characteristic per caller).
    pub fy: f64,
    /// Concrete modulus E_c (MPa).
    pub ec: f64,
    /// Concrete axial compressive strength characteristic f_ck (MPa).
    pub fck: f64,
    /// Concrete axial compressive strength design f_cd (MPa).
    pub fcd: f64,
    /// Concrete cube strength characteristic f_cu,k (MPa).
    pub fcu_k: f64,
    /// Concrete axial tensile strength design f_td (MPa; deck shear).
    pub ftd: f64,
}

impl CompositeSection {
    /// Steel girder depth h_s (mm).
    pub fn steel_depth(&self) -> f64 {
        self.bottom_flange.thickness + self.web_height + self.top_flange.thickness
    }
    /// Deck soffit elevation above the steel bottom (mm).
    pub fn deck_bottom_y(&self) -> f64 {
        self.steel_depth() + self.haunch_height
    }
    /// Total composite depth (mm).
    pub fn total_depth(&self) -> f64 {
        self.deck_bottom_y() + self.deck_thickness
    }
    /// Steel area A_a (mm²).
    pub fn steel_area(&self) -> f64 {
        self.top_flange.area()
            + self.bottom_flange.area()
            + self.web_count as f64 * self.web_height * self.web_thickness
    }
    /// Deck area within the effective width (mm², haunch excluded).
    pub fn deck_area(&self) -> f64 {
        self.deck_beff * self.deck_thickness
    }
    /// Web shear area A_w (mm²).
    pub fn web_area(&self) -> f64 {
        self.web_count as f64 * self.web_height * self.web_thickness
    }
    /// Short-term modular ratio n_0 = E_s/E_c.
    pub fn modular_ratio_short(&self) -> f64 {
        self.es / self.ec
    }
    /// Long-term (creep-adjusted) modular ratio n_L = n_0·(1 + φ·χ).
    pub fn modular_ratio_long(&self, coeff: &CompositeCoefficients) -> f64 {
        self.modular_ratio_short() * (1.0 + coeff.creep_phi * coeff.aging_chi)
    }

    /// Basic sanity of the inputs (positive dimensions / strengths,
    /// 1 or 2 webs).  Calculation functions assume a valid section.
    pub fn validate(&self) -> Result<(), &'static str> {
        let pos = [
            self.top_flange.width,
            self.top_flange.thickness,
            self.web_height,
            self.web_thickness,
            self.bottom_flange.width,
            self.bottom_flange.thickness,
            self.deck_beff,
            self.deck_thickness,
            self.es,
            self.fy,
            self.ec,
            self.fck,
            self.fcd,
            self.fcu_k,
            self.ftd,
        ];
        if pos.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err("composite section: dimensions and strengths must be positive");
        }
        if !self.haunch_height.is_finite() || self.haunch_height < 0.0 {
            return Err("composite section: haunch height must be >= 0");
        }
        if self.web_count != 1 && self.web_count != 2 {
            return Err("composite section: web_count must be 1 (I) or 2 (box)");
        }
        Ok(())
    }

    /// Steel rectangles `(width, y_bottom, y_top)`; the web rectangle
    /// carries the combined width of all webs (exact for vertical bending).
    fn steel_rects(&self) -> [(f64, f64, f64); 3] {
        let tb = self.bottom_flange.thickness;
        let tt = self.top_flange.thickness;
        [
            (self.bottom_flange.width, 0.0, tb),
            (
                self.web_count as f64 * self.web_thickness,
                tb,
                tb + self.web_height,
            ),
            (
                self.top_flange.width,
                tb + self.web_height,
                tb + self.web_height + tt,
            ),
        ]
    }
}

// ── Effective width ──────────────────────────────────────────────────────

/// Which candidate governed the effective-width estimate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EffectiveWidthGoverning {
    /// `span / divisor`.
    Span,
    /// Girder spacing.
    Spacing,
    /// `b_top + mult · t_c`.
    DeckThickness,
    /// Physical deck width available to this girder.
    PhysicalWidth,
}

/// Inputs of the effective-width estimate (mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EffectiveWidthInput {
    /// Span (or effective length L_e for continuous spans), mm.
    pub span: f64,
    /// Girder spacing (centre to centre), mm.
    pub girder_spacing: f64,
    /// Physical deck width tributary to the girder, mm.
    pub deck_width: f64,
}

/// Effective-width estimate with all candidates exposed for the GUI.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EffectiveWidth {
    pub beff: f64,
    pub governing: EffectiveWidthGoverning,
    pub by_span: f64,
    pub by_spacing: f64,
    pub by_deck_thickness: f64,
    pub by_physical_width: f64,
}

/// Span-based effective deck width estimate (partial, GB 50017 / GB 50917
/// style): `b_eff = min(L/6, spacing, b_top + 12·t_c, physical width)`,
/// floored at the top-flange width (but never above the physical width).
/// Coefficients are editable; the caller may of course override `b_eff`
/// directly on [`CompositeSection`].
pub fn effective_width(
    sec: &CompositeSection,
    input: &EffectiveWidthInput,
    coeff: &CompositeCoefficients,
) -> EffectiveWidth {
    let by_span = input.span / coeff.eff_width_span_divisor;
    let by_spacing = input.girder_spacing;
    let by_deck_thickness =
        sec.top_flange.width + coeff.eff_width_deck_thickness_mult * sec.deck_thickness;
    let by_physical_width = input.deck_width;
    let candidates = [
        (by_span, EffectiveWidthGoverning::Span),
        (by_spacing, EffectiveWidthGoverning::Spacing),
        (by_deck_thickness, EffectiveWidthGoverning::DeckThickness),
        (by_physical_width, EffectiveWidthGoverning::PhysicalWidth),
    ];
    let (min_v, governing) = candidates
        .iter()
        .fold(candidates[0], |acc, c| if c.0 < acc.0 { *c } else { acc });
    let floor = sec.top_flange.width.min(by_physical_width);
    EffectiveWidth {
        beff: min_v.max(floor),
        governing,
        by_span,
        by_spacing,
        by_deck_thickness,
        by_physical_width,
    }
}

// ── Transformed section ──────────────────────────────────────────────────

/// Which section state a set of properties / stresses refers to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionKind {
    /// Steel girder alone (erection, wet deck).
    SteelAlone,
    /// Composite, short-term modular ratio n_0 = E_s/E_c (live load).
    CompositeShortTerm,
    /// Composite, creep-adjusted n_L = n_0·(1 + φ·χ) (superimposed dead,
    /// shrinkage).
    CompositeLongTerm,
}

/// Transformed-section properties, steel-equivalent (deck width divided by
/// the modular ratio).  `y` from the steel bottom fibre.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TransformedProps {
    pub kind: SectionKind,
    /// Modular ratio n (`None` for steel alone).
    pub modular_ratio: Option<f64>,
    /// Steel-equivalent area (mm²).
    pub area: f64,
    /// Centroid / neutral-axis elevation ȳ (mm from steel bottom).
    pub centroid_y: f64,
    /// Second moment of area about the neutral axis (mm⁴, steel-equivalent).
    pub inertia: f64,
    /// Section modulus at the steel bottom fibre, I/ȳ (mm³).
    pub w_steel_bottom: f64,
    /// Section modulus at the steel top fibre (mm³, magnitude).
    pub w_steel_top: f64,
    /// Steel-equivalent modulus at the deck soffit (mm³, magnitude);
    /// actual concrete stress = M / (n · w).  `None` for steel alone.
    pub w_deck_bottom: Option<f64>,
    /// Steel-equivalent modulus at the deck top (mm³, magnitude).
    pub w_deck_top: Option<f64>,
    /// First moment of the transformed deck (+ haunch) about the neutral
    /// axis Q_c (mm³) — interface shear flow `q = V·Q_c/I`.  0 steel alone.
    pub q_deck: f64,
}

/// All three section states plus neutral-axis migration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionSet {
    pub steel: TransformedProps,
    pub short_term: TransformedProps,
    pub long_term: TransformedProps,
    /// NA rise from steel alone to short-term composite (mm, + upward).
    pub na_migration_steel_to_short: f64,
    /// NA drop from short-term to long-term composite as creep sheds deck
    /// stiffness (mm, negative = downward).
    pub na_migration_short_to_long: f64,
}

fn rect_props(rects: &[(f64, f64, f64)]) -> (f64, f64, f64) {
    let area: f64 = rects.iter().map(|(w, y1, y2)| w * (y2 - y1)).sum();
    let first: f64 = rects
        .iter()
        .map(|(w, y1, y2)| w * (y2 - y1) * (y1 + y2) / 2.0)
        .sum();
    let ybar = first / area;
    let inertia: f64 = rects
        .iter()
        .map(|(w, y1, y2)| {
            let h = y2 - y1;
            w * h.powi(3) / 12.0 + w * h * ((y1 + y2) / 2.0 - ybar).powi(2)
        })
        .sum();
    (area, ybar, inertia)
}

/// Transformed properties for one section state.  The haunch enters with
/// the top-flange width (documented simplification).
pub fn transformed(
    sec: &CompositeSection,
    kind: SectionKind,
    coeff: &CompositeCoefficients,
) -> TransformedProps {
    let n = match kind {
        SectionKind::SteelAlone => None,
        SectionKind::CompositeShortTerm => Some(sec.modular_ratio_short()),
        SectionKind::CompositeLongTerm => Some(sec.modular_ratio_long(coeff)),
    };
    let mut rects: Vec<(f64, f64, f64)> = sec.steel_rects().to_vec();
    let mut deck_rects: Vec<(f64, f64, f64)> = Vec::new();
    if let Some(n) = n {
        if sec.haunch_height > 0.0 {
            deck_rects.push((
                sec.top_flange.width / n,
                sec.steel_depth(),
                sec.deck_bottom_y(),
            ));
        }
        deck_rects.push((sec.deck_beff / n, sec.deck_bottom_y(), sec.total_depth()));
        rects.extend(deck_rects.iter().copied());
    }
    let (area, ybar, inertia) = rect_props(&rects);
    let q_deck: f64 = deck_rects
        .iter()
        .map(|(w, y1, y2)| w * (y2 - y1) * ((y1 + y2) / 2.0 - ybar))
        .sum();
    let w_at = |y: f64| inertia / (y - ybar).abs();
    TransformedProps {
        kind,
        modular_ratio: n,
        area,
        centroid_y: ybar,
        inertia,
        w_steel_bottom: w_at(0.0),
        w_steel_top: w_at(sec.steel_depth()),
        w_deck_bottom: n.map(|_| w_at(sec.deck_bottom_y())),
        w_deck_top: n.map(|_| w_at(sec.total_depth())),
        q_deck,
    }
}

/// Steel-alone / short-term / long-term properties in one call.
pub fn section_set(sec: &CompositeSection, coeff: &CompositeCoefficients) -> SectionSet {
    let steel = transformed(sec, SectionKind::SteelAlone, coeff);
    let short_term = transformed(sec, SectionKind::CompositeShortTerm, coeff);
    let long_term = transformed(sec, SectionKind::CompositeLongTerm, coeff);
    SectionSet {
        na_migration_steel_to_short: short_term.centroid_y - steel.centroid_y,
        na_migration_short_to_long: long_term.centroid_y - short_term.centroid_y,
        steel,
        short_term,
        long_term,
    }
}

// ── Fibre stresses ───────────────────────────────────────────────────────

/// Stresses at the four extreme fibres (MPa, **compression positive**).
/// Deck stresses are actual concrete stresses; 0 before the deck acts.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FibreStresses {
    pub steel_bottom: f64,
    pub steel_top: f64,
    pub deck_bottom: f64,
    pub deck_top: f64,
}

impl std::ops::Add for FibreStresses {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            steel_bottom: self.steel_bottom + rhs.steel_bottom,
            steel_top: self.steel_top + rhs.steel_top,
            deck_bottom: self.deck_bottom + rhs.deck_bottom,
            deck_top: self.deck_top + rhs.deck_top,
        }
    }
}

impl FibreStresses {
    /// Largest steel stress magnitude (MPa).
    pub fn max_steel_abs(&self) -> f64 {
        self.steel_bottom.abs().max(self.steel_top.abs())
    }
    /// Largest deck stress magnitude (MPa).
    pub fn max_deck_abs(&self) -> f64 {
        self.deck_bottom.abs().max(self.deck_top.abs())
    }
}

/// Elastic fibre stresses from a sagging-positive moment on one section
/// state: `σ(y) = M·(y − ȳ)/I` (compression positive), concrete divided
/// by the modular ratio.
pub fn moment_stresses(
    sec: &CompositeSection,
    props: &TransformedProps,
    moment: f64,
) -> FibreStresses {
    let s = |y: f64, n: f64| moment * (y - props.centroid_y) / props.inertia / n;
    let (deck_bottom, deck_top) = match props.modular_ratio {
        Some(n) => (s(sec.deck_bottom_y(), n), s(sec.total_depth(), n)),
        None => (0.0, 0.0),
    };
    FibreStresses {
        steel_bottom: s(0.0, 1.0),
        steel_top: s(sec.steel_depth(), 1.0),
        deck_bottom,
        deck_top,
    }
}

// ── Shrinkage ────────────────────────────────────────────────────────────

/// Shrinkage redistribution result (AAEM estimate, partial).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShrinkageResult {
    /// Shrinkage strain magnitude used (positive shortening).
    pub eps_sh: f64,
    /// Age-adjusted effective concrete modulus E_c/(1 + χ·φ) (MPa).
    pub ec_eff: f64,
    /// Modular ratio at E_c,eff, equal to n_L.
    pub modular_ratio: f64,
    /// Restraint force magnitude F = ε_sh·E_c,eff·A_c (N, deck tension).
    pub restraint_force: f64,
    /// Eccentricity of the deck centroid above the long-term NA (mm).
    pub eccentricity: f64,
    /// Equivalent moment on the composite section, −F·e (N·mm, hogging).
    pub equivalent_moment: f64,
    /// Self-equilibrating fibre stresses (deck tension, steel compression
    /// + hogging bending for a deck above the NA).
    pub stresses: FibreStresses,
}

/// Shrinkage redistribution by the age-adjusted effective modulus method:
/// the deck's free shortening ε_sh is restrained, giving a deck tensile
/// stress `−ε_sh·E_c,eff` relieved by the compressive force `F` applied at
/// the deck centroid to the long-term transformed section (axial +
/// hogging moment `−F·e`).  Haunch shrinkage is neglected.
pub fn shrinkage_stresses(
    sec: &CompositeSection,
    coeff: &CompositeCoefficients,
) -> ShrinkageResult {
    let props = transformed(sec, SectionKind::CompositeLongTerm, coeff);
    let ec_eff = sec.ec / (1.0 + coeff.aging_chi * coeff.creep_phi);
    let n = sec.es / ec_eff;
    let eps = coeff.shrinkage_strain;
    let force = eps * ec_eff * sec.deck_area();
    let deck_centroid_y = sec.deck_bottom_y() + sec.deck_thickness / 2.0;
    let eccentricity = deck_centroid_y - props.centroid_y;
    let moment = -force * eccentricity;
    // Compressive force F at the deck centroid on the transformed section.
    let s = |y: f64, nn: f64| {
        (force / props.area + moment * (y - props.centroid_y) / props.inertia) / nn
    };
    let deck_restraint = -eps * ec_eff;
    ShrinkageResult {
        eps_sh: eps,
        ec_eff,
        modular_ratio: n,
        restraint_force: force,
        eccentricity,
        equivalent_moment: moment,
        stresses: FibreStresses {
            steel_bottom: s(0.0, 1.0),
            steel_top: s(sec.steel_depth(), 1.0),
            deck_bottom: deck_restraint + s(sec.deck_bottom_y(), n),
            deck_top: deck_restraint + s(sec.total_depth(), n),
        },
    }
}

// ── Temperature gradient ─────────────────────────────────────────────────

/// Temperature-gradient input.  The gradient is linear *through the deck*
/// from the steel temperature at the deck soffit to `delta_t` hotter
/// (positive) at the deck top; the steel is isothermal.  A gradient linear
/// over the whole depth would be stress-free in a free beam, so the
/// deck-only gradient is the meaningful self-equilibrating case (partial
/// simplification of the code temperature profiles).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TemperatureGradient {
    /// Deck-top minus steel temperature (°C, + = deck hotter).
    pub delta_t: f64,
    /// Curvature restraint 0 (free, simply supported) … 1 (curvature fully
    /// prevented, continuous-beam secondary effect bound).
    pub curvature_restraint: f64,
}

/// Temperature-gradient stress result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TemperatureResult {
    /// Free thermal curvature of the composite section (1/mm, + sagging
    /// curvature sign of the strain gradient b in ε = a + b·(y − ȳ)).
    pub free_curvature: f64,
    /// Self-equilibrating (+ restraint) fibre stresses, compression +.
    pub stresses: FibreStresses,
}

/// Self-equilibrating temperature stresses on the short-term composite
/// section: with free strain `α·T(y)`, compatibility `ε = a + b·(y − ȳ)`
/// and zero resultant force/moment give `a`, `b` from the thermal force
/// and moment integrals; `σ = −E·(ε − αT)` (compression positive).  The
/// curvature is then scaled by `(1 − restraint)`.
pub fn temperature_stresses(
    sec: &CompositeSection,
    grad: &TemperatureGradient,
    coeff: &CompositeCoefficients,
) -> TemperatureResult {
    let props = transformed(sec, SectionKind::CompositeShortTerm, coeff);
    let ybar = props.centroid_y;
    let alpha = coeff.thermal_alpha;
    // Thermal force / moment integrals over the deck only (steel T = 0):
    // T(y) = ΔT·(y − y_db)/t_c on [y_db, y_db + t_c].
    let y_db = sec.deck_bottom_y();
    let tc = sec.deck_thickness;
    let k = sec.ec * sec.deck_beff * alpha * grad.delta_t / tc;
    // ∫(y−y_db)dy and ∫(y−y_db)(y−ȳ)dy over the deck.
    let int1 = tc * tc / 2.0;
    let int2 = tc.powi(3) / 3.0 + (y_db - ybar) * tc * tc / 2.0;
    let n_t = k * int1;
    let m_t = k * int2;
    let a = n_t / (sec.es * props.area);
    let b = m_t / (sec.es * props.inertia);
    let restraint = grad.curvature_restraint.clamp(0.0, 1.0);
    let b_eff = b * (1.0 - restraint);
    let temp = |y: f64| {
        if y <= y_db {
            0.0
        } else {
            grad.delta_t * (y - y_db) / tc
        }
    };
    let s = |y: f64, e: f64| -e * (a + b_eff * (y - ybar) - alpha * temp(y));
    TemperatureResult {
        free_curvature: b,
        stresses: FibreStresses {
            steel_bottom: s(0.0, sec.es),
            steel_top: s(sec.steel_depth(), sec.es),
            deck_bottom: s(y_db, sec.ec),
            deck_top: s(sec.total_depth(), sec.ec),
        },
    }
}

// ── Staged accumulation ──────────────────────────────────────────────────

/// Construction / service stage moments (N·mm, sagging positive), e.g.
/// midspan moments of a simply supported girder per stage.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct StageMoments {
    /// M1 steel erection (self-weight), steel alone.
    pub m_steel_erection: f64,
    /// M2 wet deck (+ formwork), steel alone.
    pub m_wet_deck: f64,
    /// M3 superimposed dead load, long-term composite.
    pub m_superimposed_dead: f64,
    /// M4 live load, short-term composite.
    pub m_live: f64,
}

/// One stage's stress increment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StageStress {
    pub label: &'static str,
    pub kind: SectionKind,
    pub moment: f64,
    pub stresses: FibreStresses,
}

/// Staged accumulation result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StagedResult {
    pub stages: [StageStress; 4],
    /// Sum of the four mechanical stages.
    pub cumulative_mechanical: FibreStresses,
    /// Shrinkage redistribution (see [`shrinkage_stresses`]).
    pub shrinkage: ShrinkageResult,
    /// Mechanical + shrinkage (temperature added by the caller via
    /// [`temperature_stresses`] if wanted).
    pub cumulative_total: FibreStresses,
}

/// Accumulate the four stage moments on their respective section states
/// and add shrinkage redistribution.
pub fn staged_stresses(
    sec: &CompositeSection,
    moments: &StageMoments,
    coeff: &CompositeCoefficients,
) -> StagedResult {
    let set = section_set(sec, coeff);
    let stage = |label, kind, props: &TransformedProps, moment| StageStress {
        label,
        kind,
        moment,
        stresses: moment_stresses(sec, props, moment),
    };
    let stages = [
        stage(
            "钢梁架设",
            SectionKind::SteelAlone,
            &set.steel,
            moments.m_steel_erection,
        ),
        stage(
            "湿混凝土",
            SectionKind::SteelAlone,
            &set.steel,
            moments.m_wet_deck,
        ),
        stage(
            "二期恒载",
            SectionKind::CompositeLongTerm,
            &set.long_term,
            moments.m_superimposed_dead,
        ),
        stage(
            "活载",
            SectionKind::CompositeShortTerm,
            &set.short_term,
            moments.m_live,
        ),
    ];
    let cumulative_mechanical = stages
        .iter()
        .fold(FibreStresses::default(), |acc, s| acc + s.stresses);
    let shrinkage = shrinkage_stresses(sec, coeff);
    StagedResult {
        stages,
        cumulative_mechanical,
        cumulative_total: cumulative_mechanical + shrinkage.stresses,
        shrinkage,
    }
}

// ── Plastic flexural capacity ────────────────────────────────────────────

/// Where the plastic neutral axis falls (sagging).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlasticNaCase {
    InDeck,
    InTopFlange,
    InWeb,
    InBottomFlange,
}

/// Full-shear-connection plastic moment result (sagging).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlasticMoment {
    /// Plastic moment capacity (N·mm, sagging positive).
    pub moment_capacity: f64,
    /// Plastic neutral-axis elevation (mm from steel bottom).
    pub na_y: f64,
    /// Plastic neutral-axis depth from the deck top (mm).
    pub na_depth_from_deck_top: f64,
    pub case: PlasticNaCase,
    /// Concrete compression force in the stress block (N).
    pub concrete_force: f64,
    /// Steel compression force above the NA (N).
    pub steel_compression_force: f64,
    /// Steel tension force below the NA (N).
    pub steel_tension_force: f64,
    /// Longitudinal shear force to transfer over one shear span for full
    /// connection, `min(f_cd·b_eff·t_c, f_y·A_a)` (N) — equals the actual
    /// concrete force at equilibrium.
    pub longitudinal_shear_force: f64,
}

/// Steel area above / below elevation `na_y` and their first moments about
/// `na_y` (magnitudes), splitting rectangles at the NA.
fn steel_split(sec: &CompositeSection, na_y: f64) -> (f64, f64, f64, f64) {
    let (mut a_above, mut a_below, mut m_above, mut m_below) = (0.0, 0.0, 0.0, 0.0);
    for (w, y1, y2) in sec.steel_rects() {
        if y2 <= na_y {
            let a = w * (y2 - y1);
            a_below += a;
            m_below += a * (na_y - (y1 + y2) / 2.0);
        } else if y1 >= na_y {
            let a = w * (y2 - y1);
            a_above += a;
            m_above += a * ((y1 + y2) / 2.0 - na_y);
        } else {
            let a_lo = w * (na_y - y1);
            let a_hi = w * (y2 - na_y);
            a_below += a_lo;
            m_below += a_lo * (na_y - y1) / 2.0;
            a_above += a_hi;
            m_above += a_hi * (y2 - na_y) / 2.0;
        }
    }
    (a_above, a_below, m_above, m_below)
}

fn bisect<F: Fn(f64) -> f64>(f: F, mut lo: f64, mut hi: f64) -> f64 {
    // f(lo) and f(hi) of opposite sign (or zero); 200 iterations is far
    // past f64 resolution on millimetre scales.
    let flo = f(lo);
    for _ in 0..200 {
        let mid = (lo + hi) / 2.0;
        if (f(mid) > 0.0) == (flo > 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    (lo + hi) / 2.0
}

/// Plastic moment capacity with full shear connection (sagging): uniform
/// concrete stress block `factor·f_cd` over `b_eff` down to the NA
/// (capped at the deck thickness; haunch neglected), steel at `±f_y`.
/// The NA is solved by equilibrium bisection, so the deck / top-flange /
/// web / bottom-flange cases are all covered by one path.
pub fn plastic_moment_full(sec: &CompositeSection, coeff: &CompositeCoefficients) -> PlasticMoment {
    let h = sec.total_depth();
    let block = coeff.stress_block_factor * sec.fcd * sec.deck_beff;
    let concrete_force = |na_y: f64| block * (h - na_y).clamp(0.0, sec.deck_thickness);
    // Residual compression − tension; decreasing in na_y, + at 0, − at h.
    let residual = |na_y: f64| {
        let (a_above, a_below, _, _) = steel_split(sec, na_y);
        concrete_force(na_y) + sec.fy * (a_above - a_below)
    };
    let na_y = bisect(residual, 0.0, h);
    let (a_above, a_below, m_above, m_below) = steel_split(sec, na_y);
    let cc = concrete_force(na_y);
    let block_depth = (h - na_y).clamp(0.0, sec.deck_thickness);
    let cc_lever = h - block_depth / 2.0 - na_y;
    let moment_capacity = cc * cc_lever + sec.fy * (m_above + m_below);
    let case = if na_y >= sec.deck_bottom_y() {
        PlasticNaCase::InDeck
    } else if na_y >= sec.steel_depth() - sec.top_flange.thickness {
        PlasticNaCase::InTopFlange
    } else if na_y >= sec.bottom_flange.thickness {
        PlasticNaCase::InWeb
    } else {
        PlasticNaCase::InBottomFlange
    };
    PlasticMoment {
        moment_capacity,
        na_y,
        na_depth_from_deck_top: h - na_y,
        case,
        concrete_force: cc,
        steel_compression_force: sec.fy * a_above,
        steel_tension_force: sec.fy * a_below,
        longitudinal_shear_force: (coeff.stress_block_factor
            * sec.fcd
            * sec.deck_beff
            * sec.deck_thickness)
            .min(sec.fy * sec.steel_area()),
    }
}

/// Steel-alone plastic moment (equal-area NA), the η = 0 anchor of partial
/// shear connection and the LTB reference moment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteelPlasticMoment {
    pub moment_capacity: f64,
    /// Plastic section modulus Z_pl (mm³).
    pub plastic_modulus: f64,
    /// Plastic NA elevation (mm from steel bottom).
    pub na_y: f64,
}

pub fn steel_plastic_moment(sec: &CompositeSection) -> SteelPlasticMoment {
    let na_y = bisect(
        |y| {
            let (a_above, a_below, _, _) = steel_split(sec, y);
            a_below - a_above
        },
        0.0,
        sec.steel_depth(),
    );
    let (_, _, m_above, m_below) = steel_split(sec, na_y);
    let plastic_modulus = m_above + m_below;
    SteelPlasticMoment {
        moment_capacity: sec.fy * plastic_modulus,
        plastic_modulus,
        na_y,
    }
}

/// Partial-shear-connection capacity result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PartialConnectionMoment {
    /// Degree of shear connection η used (clamped 0…1).
    pub eta: f64,
    pub moment_capacity: f64,
    pub moment_steel_alone: f64,
    pub moment_full_connection: f64,
}

/// Plastic moment with partial shear connection (partial simplification):
/// interpolation `M = M_steel + η^exp·(M_full − M_steel)` between the
/// steel-alone and full-composite plastic moments (EN 1994-2 style
/// degree-of-connection idea; the exponent is editable, 1 = linear).
pub fn plastic_moment_partial(
    sec: &CompositeSection,
    eta: f64,
    coeff: &CompositeCoefficients,
) -> PartialConnectionMoment {
    let eta = eta.clamp(0.0, 1.0);
    let m_steel = steel_plastic_moment(sec).moment_capacity;
    let m_full = plastic_moment_full(sec, coeff).moment_capacity;
    PartialConnectionMoment {
        eta,
        moment_capacity: m_steel + eta.powf(coeff.partial_connection_exponent) * (m_full - m_steel),
        moment_steel_alone: m_steel,
        moment_full_connection: m_full,
    }
}

/// Degree of shear connection from the studs provided in one shear span:
/// `η = n·P_Rd / V_l` (clamped reporting left to the caller).
pub fn degree_of_connection(
    studs_in_shear_span: f64,
    stud_capacity: f64,
    longitudinal_shear_force: f64,
) -> f64 {
    if longitudinal_shear_force <= 0.0 {
        return 0.0;
    }
    studs_in_shear_span * stud_capacity / longitudinal_shear_force
}

/// Hogging plastic capacity input: deck cracked, longitudinal
/// reinforcement carries the deck tension.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HoggingInput {
    /// Longitudinal reinforcement area in the effective deck width (mm²).
    pub rebar_area: f64,
    /// Reinforcement design yield strength f_sd (MPa).
    pub rebar_fsd: f64,
    /// Reinforcement elevation above the steel bottom (mm).
    pub rebar_y: f64,
}

/// Simplified hogging capacity result (partial).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HoggingMoment {
    /// Hogging moment capacity magnitude (N·mm, positive number).
    pub moment_capacity: f64,
    pub na_y: f64,
    /// Reinforcement tension force used (N).
    pub rebar_force: f64,
    /// False when the reinforcement force exceeds what the steel section
    /// can balance (`A_s·f_sd > f_y·A_a`): the NA sits at the steel top
    /// and the rebar force is capped — add steel or reduce rebar.
    pub rebar_yields: bool,
}

/// Simplified hogging plastic capacity: concrete tension neglected,
/// reinforcement at `f_sd`, steel at `±f_y` split by the NA (bottom in
/// compression).  No local-buckling / effective-width reduction of the
/// steel compression flange — partial, check separately.
pub fn plastic_moment_hogging(sec: &CompositeSection, input: &HoggingInput) -> HoggingMoment {
    let t_r = input.rebar_area * input.rebar_fsd;
    let max_balance = sec.fy * sec.steel_area();
    let (na_y, rebar_force, rebar_yields) = if t_r >= max_balance {
        (sec.steel_depth(), max_balance, false)
    } else {
        // f(y) = f_y·(A_below − A_above) − T_r, increasing in y.
        let na_y = bisect(
            |y| {
                let (a_above, a_below, _, _) = steel_split(sec, y);
                sec.fy * (a_below - a_above) - t_r
            },
            0.0,
            sec.steel_depth(),
        );
        (na_y, t_r, true)
    };
    let (_, _, m_above, m_below) = steel_split(sec, na_y);
    HoggingMoment {
        moment_capacity: sec.fy * (m_above + m_below)
            + rebar_force * (input.rebar_y - na_y).max(0.0),
        na_y,
        rebar_force,
        rebar_yields,
    }
}

// ── Web shear & construction-stage LTB ───────────────────────────────────

/// Web shear capacity result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WebShear {
    pub web_area: f64,
    /// Shear yield stress f_y/√3 (MPa).
    pub shear_yield_stress: f64,
    /// Capacity `coeff · f_y/√3 · A_w` (N).
    pub capacity: f64,
}

/// Steel web shear capacity (von Mises shear yield on the web area,
/// partial): no shear-buckling reduction — stiffened/unstiffened web
/// buckling must be checked separately for slender webs.
pub fn web_shear_capacity(sec: &CompositeSection, coeff: &CompositeCoefficients) -> WebShear {
    let tau_y = sec.fy / 3.0_f64.sqrt();
    WebShear {
        web_area: sec.web_area(),
        shear_yield_stress: tau_y,
        capacity: coeff.web_shear_coeff * tau_y * sec.web_area(),
    }
}

/// Construction-stage lateral-torsional buckling result (steel alone,
/// before the deck hardens / braces the top flange).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LtbCheck {
    /// Minor-axis second moment I_y of the steel section (mm⁴).
    pub iy: f64,
    /// Torsion constant J (mm⁴; open-section sum for I, Bredt for box).
    pub torsion_j: f64,
    /// Warping constant C_w (mm⁶, flange-couple approximation).
    pub warping_cw: f64,
    /// Elastic critical moment M_cr (N·mm).
    pub m_cr: f64,
    /// Relative slenderness λ_LT = √(M_pl,steel / M_cr).
    pub lambda_lt: f64,
    /// Reduction factor χ_LT (EN 1993-1-1 curve style, partial).
    pub chi_lt: f64,
    /// Buckling resistance moment χ_LT·M_pl,steel (N·mm).
    pub moment_capacity: f64,
}

/// LTB helper for the unbraced steel girder (partial): classical
/// `M_cr = C1·π/L_b·√(E·I_y·G·J + (πE/L_b)²·I_y·C_w)` with plate-derived
/// I_y / J / C_w (box webs assumed at the top-flange edges; Bredt J for
/// the closed box), then an EN 1993-1-1 style χ_LT curve.  Load-height,
/// monosymmetry and restraint effects are not modelled.
pub fn ltb_check(
    sec: &CompositeSection,
    unbraced_length: f64,
    coeff: &CompositeCoefficients,
) -> LtbCheck {
    let (bt, tt) = (sec.top_flange.width, sec.top_flange.thickness);
    let (bb, tb) = (sec.bottom_flange.width, sec.bottom_flange.thickness);
    let (hw, tw) = (sec.web_height, sec.web_thickness);
    let iy_top = tt * bt.powi(3) / 12.0;
    let iy_bot = tb * bb.powi(3) / 12.0;
    // Webs: single web on the centreline; box webs at the top-flange edges.
    let web_offset = if sec.web_count == 2 {
        (bt / 2.0 - tw / 2.0).max(0.0)
    } else {
        0.0
    };
    let iy_web = sec.web_count as f64 * (hw * tw.powi(3) / 12.0 + hw * tw * web_offset.powi(2));
    let iy = iy_top + iy_bot + iy_web;
    let torsion_j = if sec.web_count == 2 {
        // Bredt: J = 4·A_m² / ∮ ds/t.
        let a_m = ((bt + bb) / 2.0 - tw).max(0.0) * (hw + (tt + tb) / 2.0);
        let loop_int = bt / tt + bb / tb + 2.0 * hw / tw;
        4.0 * a_m * a_m / loop_int
    } else {
        (bt * tt.powi(3) + bb * tb.powi(3) + hw * tw.powi(3)) / 3.0
    };
    // Flange-couple warping constant, flange centroid distance h_f.
    let h_f = hw + (tt + tb) / 2.0;
    let warping_cw = if iy_top + iy_bot > 0.0 {
        iy_top * iy_bot / (iy_top + iy_bot) * h_f * h_f
    } else {
        0.0
    };
    let g = sec.es / (2.0 * (1.0 + coeff.poisson_ratio));
    let lb = unbraced_length.max(1.0);
    let m_cr = coeff.ltb_mcr_coeff * std::f64::consts::PI / lb
        * (sec.es * iy * g * torsion_j
            + (std::f64::consts::PI * sec.es / lb).powi(2) * iy * warping_cw)
            .sqrt();
    let m_pl = steel_plastic_moment(sec).moment_capacity;
    let lambda_lt = (m_pl / m_cr).sqrt();
    let phi = 0.5 * (1.0 + coeff.ltb_alpha * (lambda_lt - 0.2) + lambda_lt * lambda_lt);
    let chi_lt = if lambda_lt <= 0.2 {
        1.0
    } else {
        (1.0 / (phi + (phi * phi - lambda_lt * lambda_lt).max(0.0).sqrt())).min(1.0)
    };
    LtbCheck {
        iy,
        torsion_j,
        warping_cw,
        m_cr,
        lambda_lt,
        chi_lt,
        moment_capacity: chi_lt * m_pl,
    }
}

// ── Headed studs ─────────────────────────────────────────────────────────

/// Headed-stud input.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StudInput {
    /// Shank diameter d (mm).
    pub diameter: f64,
    /// Stud steel ultimate strength f_u (MPa).
    pub fu: f64,
}

impl StudInput {
    pub fn area(&self) -> f64 {
        std::f64::consts::PI * self.diameter * self.diameter / 4.0
    }
}

/// Which stud failure mode governs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StudGoverning {
    ConcreteCrushing,
    SteelShear,
}

/// Single-stud shear capacity result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StudCapacity {
    pub area: f64,
    /// Concrete mode `c_c·A_s·√(E_c·f_ck)` before the resistance factor (N).
    pub concrete_mode: f64,
    /// Steel mode `c_s·A_s·f_u` before the resistance factor (N).
    pub steel_mode: f64,
    /// Design capacity `min(modes) / resistance_factor` (N).
    pub capacity: f64,
    pub governing: StudGoverning,
}

/// Single headed-stud shear capacity (GB 50017 / GB 50917 style, partial):
/// `P = min(0.43·A_s·√(E_c·f_ck), 0.7·A_s·f_u) / factor`.
pub fn stud_capacity(
    sec: &CompositeSection,
    stud: &StudInput,
    coeff: &CompositeCoefficients,
) -> StudCapacity {
    let area = stud.area();
    let concrete_mode = coeff.stud_concrete_coeff * area * (sec.ec * sec.fck).sqrt();
    let steel_mode = coeff.stud_steel_coeff * area * stud.fu;
    let (min_mode, governing) = if concrete_mode <= steel_mode {
        (concrete_mode, StudGoverning::ConcreteCrushing)
    } else {
        (steel_mode, StudGoverning::SteelShear)
    };
    StudCapacity {
        area,
        concrete_mode,
        steel_mode,
        capacity: min_mode / coeff.stud_resistance_factor,
        governing,
    }
}

/// Elastic horizontal shear flow at the steel–deck interface
/// `q = V·Q_c/I` (N/mm) for the given section state (0 for steel alone).
pub fn shear_flow(props: &TransformedProps, shear_force: f64) -> f64 {
    shear_force * props.q_deck / props.inertia
}

/// Studs required over one shear span for full connection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RequiredStuds {
    /// Exact (fractional) count `V_l / P_Rd`.
    pub exact: f64,
    /// Rounded-up count.
    pub count: u32,
}

pub fn required_studs(longitudinal_shear_force: f64, stud_capacity: f64) -> RequiredStuds {
    let exact = if stud_capacity > 0.0 {
        longitudinal_shear_force / stud_capacity
    } else {
        f64::INFINITY
    };
    RequiredStuds {
        exact,
        count: exact.ceil().max(0.0) as u32,
    }
}

/// Stud spacing check against an elastic shear-flow demand.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StudSpacingCheck {
    /// Demand shear flow q (N/mm).
    pub q_demand: f64,
    /// Provided capacity per unit length `n_row·P_Rd/s` (N/mm).
    pub q_capacity: f64,
    /// Demand / capacity (≤ 1 passes).
    pub ratio: f64,
    /// Maximum permitted spacing `min(mult·t_c, cap)` (mm).
    pub max_spacing: f64,
    pub spacing_ok: bool,
}

pub fn stud_spacing_check(
    sec: &CompositeSection,
    q_demand: f64,
    studs_per_row: u32,
    spacing: f64,
    stud_capacity: f64,
    coeff: &CompositeCoefficients,
) -> StudSpacingCheck {
    let q_capacity = if spacing > 0.0 {
        studs_per_row as f64 * stud_capacity / spacing
    } else {
        0.0
    };
    let max_spacing =
        (coeff.stud_max_spacing_deck_mult * sec.deck_thickness).min(coeff.stud_max_spacing_abs);
    StudSpacingCheck {
        q_demand,
        q_capacity,
        ratio: if q_capacity > 0.0 {
            q_demand.abs() / q_capacity
        } else {
            f64::INFINITY
        },
        max_spacing,
        spacing_ok: spacing <= max_spacing,
    }
}

// ── Deck longitudinal shear ──────────────────────────────────────────────

/// Deck longitudinal-shear input (per shear plane).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeckShearInput {
    /// Total interface shear flow q (N/mm).
    pub q_demand: f64,
    /// Number of longitudinal shear planes (2 for an I girder flange,
    /// one each side; caller sets for boxes / edge girders).
    pub shear_planes: f64,
    /// Transverse reinforcement crossing one plane per unit length
    /// (mm²/mm).
    pub transverse_reinf_per_length: f64,
    /// Transverse reinforcement design yield strength (MPa).
    pub reinf_fsd: f64,
}

/// Deck longitudinal-shear result (partial estimate).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeckShearCheck {
    /// Demand per plane `q / planes` (N/mm).
    pub v_demand_per_plane: f64,
    /// Capacity per plane `c_c·f_td·t_c + c_s·(A_sv/s)·f_sd` (N/mm).
    pub v_capacity_per_plane: f64,
    pub ratio: f64,
}

/// Longitudinal shear in the deck along the flange-edge planes
/// (EN 1994-2 style shear-friction estimate, partial): concrete term
/// `f_td·t_c` plus transverse reinforcement crossing the plane.
pub fn deck_longitudinal_shear(
    sec: &CompositeSection,
    input: &DeckShearInput,
    coeff: &CompositeCoefficients,
) -> DeckShearCheck {
    let planes = input.shear_planes.max(1.0);
    let v_demand = input.q_demand.abs() / planes;
    let v_capacity = coeff.deck_shear_concrete_coeff * sec.ftd * sec.deck_thickness
        + coeff.deck_shear_reinf_coeff * input.transverse_reinf_per_length * input.reinf_fsd;
    DeckShearCheck {
        v_demand_per_plane: v_demand,
        v_capacity_per_plane: v_capacity,
        ratio: if v_capacity > 0.0 {
            v_demand / v_capacity
        } else {
            f64::INFINITY
        },
    }
}

// ── Fatigue ──────────────────────────────────────────────────────────────

/// Fatigue stress-range check result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FatigueCheck {
    pub delta_sigma: f64,
    /// Allowable stress range at the given cycles (MPa).
    pub allowable: f64,
    /// Δσ / allowable (≤ 1 passes).
    pub ratio: f64,
}

/// Fatigue check against an editable detail category (partial):
/// `Δσ_allow = Δσ_C·(N_C/N)^(1/m)/γ_Mf`; pass `cycles = None` to check
/// directly against the detail category.
pub fn fatigue_check(
    delta_sigma: f64,
    cycles: Option<f64>,
    coeff: &CompositeCoefficients,
) -> FatigueCheck {
    let slope_factor = match cycles {
        Some(n) if n > 0.0 => {
            (coeff.fatigue_ref_cycles / n).powf(1.0 / coeff.fatigue_slope_exponent)
        }
        _ => 1.0,
    };
    let allowable = coeff.fatigue_detail_category * slope_factor / coeff.fatigue_gamma;
    FatigueCheck {
        delta_sigma,
        allowable,
        ratio: if allowable > 0.0 {
            delta_sigma.abs() / allowable
        } else {
            f64::INFINITY
        },
    }
}

/// Stud shank shear-stress range from a shear-flow range:
/// `Δτ = Δq·s/(n_row·A_s)` (MPa), for use with [`fatigue_check`].
pub fn stud_stress_range(delta_q: f64, spacing: f64, studs_per_row: u32, stud: &StudInput) -> f64 {
    if studs_per_row == 0 {
        return f64::INFINITY;
    }
    delta_q.abs() * spacing / (studs_per_row as f64 * stud.area())
}

#[cfg(test)]
#[path = "composite_tests.rs"]
mod tests;
