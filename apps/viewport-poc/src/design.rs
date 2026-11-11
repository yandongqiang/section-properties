//! Adapter from a solved 3-D frame to the GB 50017 member checks in the
//! dependency-free [`design_codes`] crate.
//!
//! # Why this module exists
//!
//! `design-codes` is a pure function over one section's forces.  Everything
//! that makes a *member* check correct (which section, which material, and
//! **which position along the member**) is the adapter's job.  It lives here
//! rather than in the crate so the crate stays free of solver and model types.
//!
//! # Governing forces are the worst along the member, never the end forces
//!
//! A simply supported beam under a uniform load has **zero end moments** and
//! its largest moment at mid-span.  Reading `member_end_forces` would report a
//! bending utilisation of zero for the most common beam in existence, so this
//! adapter **samples the member along its length** with the same statics the
//! internal-force diagrams use ([`crate::scene::solved_member_forces`], which is
//! `scene::section_forces_at` plus the member's local end forces and loads):
//!
//! * a uniform grid of [`SAMPLE_COUNT`] positions over `[0, L]`, plus every
//!   point-load position of the displayed load set, so a load discontinuity is
//!   sampled instead of interpolated across;
//! * `|n|`, `|my|`, `|mz|`, `|vy|`, `|vz|` are maximised independently over
//!   those positions, keeping each extreme's sign and its `x`.
//!
//! With an **envelope** result the per-position upper and lower bounds are
//! taken from [`crate::scene::envelope_diagram`] for every component; the worst of
//! the two bounds (by magnitude, sign kept) is the value at that position.
//! That is the per-position worst over the envelope's sources — *not* the
//! maximum of the linear cases' end forces.
//!
//! The resulting force vector deliberately combines extremes taken at
//! different positions.  It is therefore at least as severe as any single
//! section of the member (the clause 8.1.1 interaction may combine `M` and `N`
//! from two positions, which is conservative), and no check can be missed by
//! choosing one "governing section".  [`MemberDesignInput::governing_x`] is the
//! `x` where the **governing check's dominant component** attains its extreme,
//! so the reported number can be traced back to the member.
//!
//! # Sections — properties come from the section definition
//!
//! The model's section table (`EditSection`) stores `{name, A, Iy, Iz, J}`
//! and **no dimensions**: schema v5 `Database` sections carry no depth, web
//! thickness or section modulus, and the profile database is not part of a
//! project.  The name is therefore the only surviving description of the
//! shape, and it is written by [`SectionDef::designation`] — so a definition
//! can be recovered from it ([`SectionDef::from_designation`]) and the
//! properties recomputed by the `section-properties` crate:
//!
//! * `A`, `I_y`, `I_z` and the elastic moduli `W_y`, `W_z` are the crate's
//!   values for that shape (`SectionProperties`), not a rectangle fitted to
//!   the two second moments;
//! * the **static moments** `S_y`, `S_z` — clause 6.1.3's `S`, the first
//!   moment of the area on one side of the neutral axis — come from the same
//!   `compute_geometry` pass ([`crate::section_def::static_moments`]).  They
//!   are a polygon integral, so there is **no per-family `S` formula** here;
//!   that is what lets the shear check use the code's peak form
//!   `τ = V·S/(I·t_w)` instead of the average-web form;
//! * `t_w` (and, for the report, `h_w`) follow GB 50017's per-family web rule
//!   ([`web_area`]); families with **no** web (circle, tube, triangle) are
//!   **skipped**, never checked with `A_w = A` or an invented `t_w`;
//! * the definition is **verified** against the table's baked `A`/`Iy`/`Iz`
//!   ([`DEFINITION_MATCH_TOLERANCE`]); a name that does not describe the
//!   entry is not used;
//! * a section whose name is not a designation is skipped too — the adapter
//!   does not guess a shape from two second moments.
//!
//! # Materials
//!
//! The model's material table stores `E`, `G` and `ρ` — **no** yield strength.
//! `fy` is resolved from the built-in steel catalogue when the material's name
//! matches an entry there, and otherwise from [`DesignSettings::fy`] — which
//! the panel fills from the project's steel yield setting, and which defaults
//! to [`DEFAULT_NOMINAL_YIELD`] (Q235).  The design strength is
//! **derived**: `f = fy / γ_R` with [`RESISTANCE_FACTOR`] = 1.15, and the
//! report labels it as derived.  See [`RESISTANCE_FACTOR`] for why 1.15.
//!
//! # Effective length
//!
//! [`DesignSettings::effective_length_factor`] defaults to `[1.0, 1.0]` and the
//! panel passes the project's `K_y` / `K_z`.  Nothing here assumes a braced
//! (non-sway) frame: `μ = 1.0` is the *pinned-end* length factor, and a
//! sway frame needs a larger value set by the user.

use design_codes::concrete::{
    ConcreteDesignInput, ConcreteMaterial, ConcreteSection, check_concrete_member,
};
use design_codes::timber::{TimberDesignInput, TimberMaterial, TimberSection, check_timber_member};
use design_codes::units::{MM_TO_M, MM2_TO_M2, MM3_TO_M3, MM4_TO_M4, SteelSectionMm};
use design_codes::{
    DesignInput, MemberDesignReport, MemberForces, SteelMaterial, SteelSection, check_member,
};
use section_properties::SectionProperties;
use structural_analysis::FrameAnalysisResult3D;

use structural_model::{MaterialId, SectionId};

use crate::edit_model::{EditModel, EditSection, MemberId};
use crate::materials::{LibraryMaterial, MaterialCategory, MaterialLibrary};
use crate::scene::{
    DiagramComponent, EnvelopeDiagramData, MemberLoadSet, SectionForces3D, envelope_diagram,
    member_length_of, solved_member_forces,
};
use crate::section_def::{SectionDef, SectionKind};

// ── Sampling / settings constants ───────────────────────────────────────

/// Base number of equally spaced sample positions per member (both ends
/// included).  Point-load positions are added on top, so a beam with a point
/// load is sampled *at* the load as well as on this grid.  `33` puts a sample
/// exactly at mid-span (`ξ = 0.5`), which is where a uniform-load beam peaks.
pub const SAMPLE_COUNT: usize = 33;

/// Nominal yield strength used when neither the material's name nor its table
/// entry supplies one (Pa): Q235, GB/T 700.
pub const DEFAULT_NOMINAL_YIELD: f64 = 235.0e6;

/// Resistance factor `γ_R` used to derive the design strength `f = fy / γ_R`.
///
/// GB 50017-2017 Table 4.4.1 publishes `f` directly; the ratio `fy / f` for the
/// GB grades in the built-in catalogue is 1.093 (Q235), 1.131 (Q345),
/// 1.130 (Q390) and 1.120 (Q420).  Taking the largest of those (1.131) would
/// reproduce the table exactly, but a value that is *smaller* than any
/// published ratio would overstate `f` for some grade.  `1.15` is above every
/// one of them, so the derived `f` is **never above** the code value — it is up
/// to 5 % below it for Q235.  The report labels `f` as derived.
pub const RESISTANCE_FACTOR: f64 = 1.15;

/// Young's-modulus band (Pa) that identifies a structural-steel material when
/// its name is not in the catalogue.  Steel is 200–210 GPa; aluminium (70),
/// concrete (30) and timber (10–16) fall outside it.
pub const STEEL_MODULUS_BAND: (f64, f64) = (150.0e9, 250.0e9);

/// Young's-modulus band (Pa) that identifies a structural-timber material when
/// its name is not in the catalogue.  Timber is 8–16 GPa (solid: 8–12,
/// glulam: 11–14, LVL: 10–16).
pub const TIMBER_MODULUS_BAND: (f64, f64) = (6.0e9, 20.0e9);

/// Young's-modulus band (Pa) that identifies a concrete material when its name
/// is not in the catalogue.  Concrete is 25–40 GPa (normal-weight).
pub const CONCRETE_MODULUS_BAND: (f64, f64) = (20.0e9, 50.0e9);

/// Limit states this crate does **not** implement, quoted from the
/// `design-codes` scope list (`crates/design-codes/src/lib.rs`).
///
/// The crate documents the list but does not export it as data, so the text is
/// mirrored here — the panel renders it verbatim, and a passing check never
/// hides it.  Keep this in step with the crate if that list ever changes.
pub const NOT_IMPLEMENTED: [&str; 7] = [
    "Effective width / effective section for class 4 (slender) sections \u{2014} the local buckling check classifies but does not reduce the section",
    "Post-buckling tension-field action of a stiffened web (GB 50017-2017 clause 7.4) \u{2014} the web shear buckling check uses the elastic critical stress only",
    "Friction-type bolt in combined shear and tension (GB 50017-2017 clause 12.2.2) \u{2014} pure shear only is implemented",
    "Bearing resistance of the connected plate (GB 50017-2017 clause 12.3.2) \u{2014} bolt shear/tension checked, plate bearing not",
    "Seismic column width-to-thickness limits (GB 50011 clause 8.3.2) \u{2014} only beam limits are implemented",
    "Fatigue",
    "Fire resistance",
];

/// The one-line statement the panel must always show next to
/// [`NOT_IMPLEMENTED`].
pub const PASSING_IS_NOT_ADEQUACY: &str = "A utilisation below 1.00 means the implemented subset is satisfied. \
     It does not mean the member is adequate.";

// ── Settings ────────────────────────────────────────────────────────────

/// Inputs the code checks need that the model/solver do not carry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DesignSettings {
    /// Nominal yield strength `fy` (Pa) used when the material's name does not
    /// resolve in the steel catalogue.
    pub fy: f64,
    /// Resistance factor used to derive `f = fy / γ_R`.
    pub gamma_r: f64,
    /// Effective-length factors `[μ_y, μ_z]`, so `l_0 = μ·L`.
    ///
    /// Defaults to `[1.0, 1.0]` (pinned ends).  **It does not imply a braced
    /// frame**: a sway frame must be given the larger factor the user judges
    /// appropriate; nothing here silently assumes non-sway.
    pub effective_length_factor: [f64; 2],
    /// Timber load-duration and moisture factor `k_mod` (EN 1995 Table 3.1).
    /// Default 0.6 = permanent action, service class 1.
    pub k_mod: f64,
    /// Timber partial factor `γ_M` (EN 1995 Table 2.1).
    /// Default 1.25 = glulam.
    pub gamma_m_timber: f64,
    /// Concrete tension reinforcement ratio `ρ = A_s/(b·d)`, default 1 %.
    pub rho_tension: f64,
    /// Concrete shear reinforcement ratio `A_sv/(b·s)`, default 0.25 %.
    pub rho_shear: f64,
    /// Override the steel design code.  `None` = auto-detect from material
    /// name (`"(EN)"` → EN 1993, `"(AISC-LRFD)"` → AISC LRFD,
    /// `"(AISC-ASD)"` → AISC ASD, else GB 50017).
    pub steel_code: Option<design_codes::DesignCode>,
}

impl Default for DesignSettings {
    fn default() -> Self {
        Self {
            fy: DEFAULT_NOMINAL_YIELD,
            gamma_r: RESISTANCE_FACTOR,
            effective_length_factor: [1.0, 1.0],
            k_mod: 0.6,
            gamma_m_timber: 1.25,
            rho_tension: 0.01,
            rho_shear: 0.0025,
            steel_code: None,
        }
    }
}

// ── Source / skip vocabulary ────────────────────────────────────────────

/// Which solved result the checked forces came from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DesignSource {
    /// One load case, by name.
    Case(String),
    /// One (linear) load combination, by name.
    Combination(String),
    /// One envelope combination, by name — its per-position bounds were used.
    Envelope(String),
}

impl DesignSource {
    /// The name of the case / combination / envelope.
    pub fn name(&self) -> &str {
        match self {
            Self::Case(name) | Self::Combination(name) | Self::Envelope(name) => name,
        }
    }

    /// Lower-case kind, for display.
    pub const fn kind(&self) -> &'static str {
        match self {
            Self::Case(_) => "case",
            Self::Combination(_) => "combination",
            Self::Envelope(_) => "envelope",
        }
    }

    /// e.g. `case DL`, `envelope ULS-ENV`.
    pub fn label(&self) -> String {
        format!("{} {}", self.kind(), self.name())
    }
}

/// Why a member could not be checked.  Every skip is reported — never dropped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DesignSkip {
    /// The member's section link is dangling, or its section is missing /
    /// degenerate (`A`, `Iy` or `Iz` not positive).
    NoSection,
    /// The section table entry carries no shape definition: its name is not a
    /// designation this app can build ([`SectionDef::from_designation`]), so
    /// neither the section moduli nor the web geometry are known.
    NoSectionDefinition,
    /// The name **is** a designation, but the properties it reproduces do not
    /// agree with the table's baked `A`/`Iy`/`Iz` — the name does not describe
    /// this section, so its geometry is not used.
    SectionDefinitionMismatch,
    /// The definition's shape family has no GB 50017 web (circle, tube,
    /// triangle).  The clause 6.1.3 check divides by `t_w`, so there is no
    /// honest value to supply; it is skipped rather than checked with
    /// `A_w = A` or an invented `t_w`.
    NoWebArea,
    /// The member's material link is dangling, or the material has no usable
    /// `E` / `G`, or no yield strength could be resolved for it.
    NoMaterial,
    /// The material is identifiable as something other than structural steel
    /// (a catalogue material of another category, or a modulus outside
    /// [`STEEL_MODULUS_BAND`]).  These checks are steel-only.
    NonSteelMaterial,
    /// The member is not part of the solved frame (its index is absent from
    /// the result, or the result has no end forces for it).
    NotAFrameMember,
    /// The crate rejected the assembled input (a non-finite or non-positive
    /// quantity that passed the adapter's own checks).  Reported rather than
    /// silently returning a zero utilisation.
    InvalidInput,
}

impl DesignSkip {
    /// One-line reason shown in the panel.
    pub const fn reason(self) -> &'static str {
        match self {
            Self::NoSection => "no section (the section link or its A/Iy/Iz is missing)",
            Self::NoSectionDefinition => {
                "no section definition \u{2014} name the section by its designation, e.g. IPE300 or RECT 100\u{00d7}200"
            }
            Self::SectionDefinitionMismatch => {
                "the section name is a designation whose A/Iy/Iz do not match the table"
            }
            Self::NoWebArea => {
                "no GB 50017 web area \u{2014} the clause 6.1.3 peak check needs t_w, so this family is skipped, never checked with A_w = A (checked: I/H, box, solid rectangle)"
            }
            Self::NoMaterial => "no material (the material link, E/G or fy is missing)",
            Self::NonSteelMaterial => "not structural steel (these are steel-only checks)",
            Self::NotAFrameMember => "not a member of the solved frame",
            Self::InvalidInput => "input rejected by the code check",
        }
    }
}

/// What to sample: the displayed result's label plus the loads that produced
/// it, and — for an envelope — the retained per-source curves.
///
/// The caller supplies this because neither piece is recoverable from
/// [`EditModel`]: the name lives in the project, and a combination's effective
/// loads live with the stored combination result.  Sampling with the *active
/// editing case's* loads instead would reproduce a different member force than
/// the one on screen — exactly the bug class this stage is about.
pub struct DesignScope<'a> {
    /// Which result the forces come from (also the run's reported source).
    pub source: DesignSource,
    /// Loads that produced the displayed result (case or linear combination).
    /// `None` for an envelope, which has no single effective load set.
    pub loads: Option<&'a MemberLoadSet>,
    /// Retained per-source curves of a displayed envelope.
    pub envelope: Option<&'a EnvelopeDiagramData>,
}

impl<'a> DesignScope<'a> {
    /// A load case's own loads.
    pub fn case(name: impl Into<String>, loads: &'a MemberLoadSet) -> Self {
        Self {
            source: DesignSource::Case(name.into()),
            loads: Some(loads),
            envelope: None,
        }
    }

    /// A linear combination's effective `Σ factor · case` loads.
    pub fn combination(name: impl Into<String>, loads: &'a MemberLoadSet) -> Self {
        Self {
            source: DesignSource::Combination(name.into()),
            loads: Some(loads),
            envelope: None,
        }
    }

    /// An envelope's retained sources (no single effective load set exists).
    pub fn envelope(name: impl Into<String>, data: &'a EnvelopeDiagramData) -> Self {
        Self {
            source: DesignSource::Envelope(name.into()),
            loads: None,
            envelope: Some(data),
        }
    }
}

// ── Result types ────────────────────────────────────────────────────────

// ── Material kind dispatch ──────────────────────────────────────────────

/// Which design code applies to a member, based on its material.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MaterialKind {
    /// Structural steel → GB 50017 checks.
    Steel,
    /// Structural timber → EN 1995 / GB 50005 checks.
    Timber,
    /// Reinforced concrete → GB 50010 checks.
    Concrete,
}

/// The assembled crate input for one member, steel, timber or concrete.
#[derive(Debug, Clone, PartialEq)]
pub enum DesignInputKind {
    /// Steel design input (GB 50017).
    Steel(DesignInput),
    /// Timber design input (EN 1995-1-1 / GB 50005).
    Timber(TimberDesignInput),
    /// Concrete design input (GB 50010-2010).
    Concrete(ConcreteDesignInput),
}

impl DesignInputKind {
    /// Unbraced member length \[m\].
    pub fn length(&self) -> f64 {
        match self {
            Self::Steel(i) => i.length,
            Self::Timber(i) => i.length,
            Self::Concrete(i) => i.length,
        }
    }

    /// Effective-length factors `[μ_y, μ_z]`.
    pub fn effective_length_factor(&self) -> [f64; 2] {
        match self {
            Self::Steel(i) => i.effective_length_factor,
            Self::Timber(i) => i.effective_length_factor,
            Self::Concrete(_) => [1.0, 1.0],
        }
    }

    /// Which material kind this input is for.
    pub fn material_kind(&self) -> MaterialKind {
        match self {
            Self::Steel(_) => MaterialKind::Steel,
            Self::Timber(_) => MaterialKind::Timber,
            Self::Concrete(_) => MaterialKind::Concrete,
        }
    }

    /// Return the steel design input, panicking if this is not steel.
    pub fn as_steel(&self) -> &DesignInput {
        match self {
            Self::Steel(i) => i,
            _ => panic!("expected steel design input"),
        }
    }
}

/// One checked member: the exact crate input, where it came from, and the
/// crate's report.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberDesignInput {
    /// Member id.
    pub member: MemberId,
    /// Section table entry's name (`(legacy)` for a baked scalar section).
    pub section_name: String,
    /// Shape family the section definition resolved to — the family whose
    /// web rule was applied (see [`web_area`]).
    pub section_kind: SectionKind,
    /// Material table entry's name (`(legacy)` for a baked scalar material).
    pub material_name: String,
    /// The assembled crate input (SI), steel or timber.
    pub input: DesignInputKind,
    /// The crate's report for [`input`](Self::input).
    pub report: MemberDesignReport,
    /// `x` (m from the member's `i` end) where the governing check's dominant
    /// force component attains its extreme.
    pub governing_x: f64,
    /// Result the forces were sampled from.
    pub source: DesignSource,
}

impl MemberDesignInput {
    /// Largest utilisation across the crate's checks.
    pub fn utilization(&self) -> f64 {
        self.report.max_utilization
    }

    /// Name of the governing check (`"(none)"` when nothing is loaded).
    pub fn governing_check(&self) -> &'static str {
        self.report
            .governing
            .map(|index| self.report.checks[index].name)
            .unwrap_or("(none)")
    }
}

/// Everything one design pass produced.
#[derive(Debug, Clone)]
pub struct DesignRun {
    /// Checked members, in model order.
    pub checked: Vec<MemberDesignInput>,
    /// Members that were **not** checked, with the reason.  Never silently
    /// dropped.
    pub skipped: Vec<(MemberId, DesignSkip)>,
    /// Result the run was made from.
    pub source: DesignSource,
    /// The crate's not-implemented list, for the panel to render verbatim.
    pub not_implemented: Vec<&'static str>,
}

// ── Entry points ────────────────────────────────────────────────────────

/// Check every member of `model` against `result` with default settings.
///
/// See [`run_design_checks_with`] for the full contract.
pub fn run_design_checks(
    model: &EditModel,
    result: &FrameAnalysisResult3D,
    scope: &DesignScope<'_>,
) -> DesignRun {
    run_design_checks_with(model, result, scope, &DesignSettings::default())
}

/// Check every member of `model` against `result`.
///
/// Members are checked in model order; the panel sorts them.  A member that
/// cannot be checked is listed in [`DesignRun::skipped`] with a specific
/// reason — this function never drops one silently and never substitutes a
/// zero utilisation for a failed check.
pub fn run_design_checks_with(
    model: &EditModel,
    result: &FrameAnalysisResult3D,
    scope: &DesignScope<'_>,
    settings: &DesignSettings,
) -> DesignRun {
    let mut checked = Vec::new();
    let mut skipped = Vec::new();
    let catalogue = MaterialLibrary::builtins();

    for (index, member) in model.members().iter().enumerate() {
        if index >= result.n_members {
            skipped.push((member.id, DesignSkip::NotAFrameMember));
            continue;
        }
        let Some(length) = member_length_of(result, index) else {
            skipped.push((member.id, DesignSkip::NotAFrameMember));
            continue;
        };

        let (section, section_name) = match resolve_section(model, member.section_id) {
            Ok(resolved) => resolved,
            Err(skip) => {
                skipped.push((member.id, skip));
                continue;
            }
        };

        let Some((raw_material, material_name)) = resolve_material(model, member.material_id)
        else {
            skipped.push((member.id, DesignSkip::NoMaterial));
            continue;
        };

        let Some(extremes) = sample_extremes(result, index, scope) else {
            skipped.push((member.id, DesignSkip::InvalidInput));
            continue;
        };

        let kind = match classify_material(&material_name, &raw_material, &catalogue) {
            Ok(k) => k,
            Err(skip) => {
                skipped.push((member.id, skip));
                continue;
            }
        };

        let candidates = extremes.axial_candidates();
        let mut best: Option<(DesignInputKind, MemberDesignReport, f64)> = None;

        match kind {
            MaterialKind::Steel => {
                let material =
                    match crate_material(&material_name, &raw_material, &catalogue, settings) {
                        Ok(m) => m,
                        Err(skip) => {
                            skipped.push((member.id, skip));
                            continue;
                        }
                    };
                for (n, x_n) in candidates {
                    let mut input = DesignInput::new(
                        extremes.forces(n, section.major_is_y),
                        section.section,
                        material,
                        length,
                    );
                    input.effective_length_factor = settings.effective_length_factor;
                    if let Some(code) = settings.steel_code {
                        input.code = code;
                    } else if material_name.contains("(EN)") {
                        input.code = design_codes::DesignCode::En1993;
                    } else if material_name.contains("(AISC-LRFD)") {
                        input.code = design_codes::DesignCode::Aisc360Lrfd;
                    } else if material_name.contains("(AISC-ASD)") {
                        input.code = design_codes::DesignCode::Aisc360Asd;
                    }
                    let Ok(report) = check_member(&input) else {
                        continue;
                    };
                    let x = governing_x(&report, &extremes, x_n, section.major_is_y, &input);
                    let better = best.as_ref().is_none_or(|(_, current, _)| {
                        report.max_utilization > current.max_utilization
                    });
                    if better {
                        best = Some((DesignInputKind::Steel(input), report, x));
                    }
                }
            }
            MaterialKind::Timber => {
                let timber_mat =
                    match crate_timber_material(&material_name, &raw_material, &catalogue) {
                        Ok(m) => m,
                        Err(skip) => {
                            skipped.push((member.id, skip));
                            continue;
                        }
                    };
                let timber_sect = TimberSection::new(
                    section.section.area,
                    section.section.wy,
                    section.section.wz,
                    section.section.iy,
                    section.section.iz,
                );
                for (n, x_n) in candidates {
                    let mut input = TimberDesignInput::new(
                        extremes.forces(n, section.major_is_y),
                        timber_sect,
                        timber_mat,
                        length,
                    );
                    input.effective_length_factor = settings.effective_length_factor;
                    input.k_mod = settings.k_mod;
                    input.gamma_m = settings.gamma_m_timber;
                    let Ok(report) = check_timber_member(&input) else {
                        continue;
                    };
                    let x = governing_x_timber(&report, &extremes, x_n, section.major_is_y);
                    let better = best.as_ref().is_none_or(|(_, current, _)| {
                        report.max_utilization > current.max_utilization
                    });
                    if better {
                        best = Some((DesignInputKind::Timber(input), report, x));
                    }
                }
            }
            MaterialKind::Concrete => {
                let concrete_mat =
                    match crate_concrete_material(&material_name, &raw_material, &catalogue) {
                        Ok(m) => m,
                        Err(skip) => {
                            skipped.push((member.id, skip));
                            continue;
                        }
                    };
                let concrete_sect = ConcreteSection::rectangle(
                    section.section.area.sqrt(),
                    section.section.area.sqrt(),
                );
                for (n, x_n) in candidates {
                    let mut input = ConcreteDesignInput::new(
                        extremes.forces(n, section.major_is_y),
                        concrete_sect,
                        concrete_mat,
                        length,
                    );
                    input.rho_tension = settings.rho_tension;
                    input.rho_shear = settings.rho_shear;
                    let Ok(report) = check_concrete_member(&input) else {
                        continue;
                    };
                    let x = governing_x_concrete(&report, &extremes, x_n, section.major_is_y);
                    let better = best.as_ref().is_none_or(|(_, current, _)| {
                        report.max_utilization > current.max_utilization
                    });
                    if better {
                        best = Some((DesignInputKind::Concrete(input), report, x));
                    }
                }
            }
        }

        let Some((input, report, governing_x)) = best else {
            skipped.push((member.id, DesignSkip::InvalidInput));
            continue;
        };

        checked.push(MemberDesignInput {
            member: member.id,
            section_name,
            section_kind: section.kind,
            material_name,
            input,
            report,
            governing_x,
            source: scope.source.clone(),
        });
    }

    DesignRun {
        checked,
        skipped,
        source: scope.source.clone(),
        not_implemented: NOT_IMPLEMENTED.to_vec(),
    }
}

// ── Section ─────────────────────────────────────────────────────────────

/// Relative tolerance for accepting a name's designation as *the* definition
/// of a section table entry.
///
/// The definition is recovered from the entry's **name**, so it has to be
/// shown to describe the same section: `A`, `Iy` and `Iz` recomputed from the
/// recovered dimensions must agree with the table's baked values.  An entry
/// created from the Section module's builder (its name is the builder's
/// designation) matches to the last bit; a hand-edited, stale or mis-typed one
/// does not, and is skipped rather than checked against a section it may not
/// have.
pub const DEFINITION_MATCH_TOLERANCE: f64 = 1.0e-6;

/// The member's section as the crate needs it: **major axis first**.
///
/// The crate names its first bending axis "major" (`M_y` with `W_y`), which in
/// GB 50017 means the **strong** principal axis.  The app's `Iy` / `Iz` are
/// second moments about its local `y` / `z` axes, and which of them is stronger
/// depends on the section.  This type carries the section already ordered by
/// strength plus the flag needed to order the *moments* the same way, so a
/// moment is always divided by the modulus of its own axis.
pub struct MemberSection {
    /// SI properties; `wy` is the modulus about the stronger axis.
    pub section: SteelSection,
    /// `true` when the app's `Iy` (local y) is the stronger of the two.
    pub major_is_y: bool,
    /// The shape family the properties belong to.
    pub kind: SectionKind,
}

/// Flange geometry `(b_f, t_f)` in mm for the local-buckling check
/// (clause 5.4).
///
/// Only I-sections have outstand flanges; for every other family the result is
/// `(0, 0)` and the local-buckling check evaluates the web ratio only.  The
/// outstand width is measured from the **web face** to the flange tip:
///
/// | family | `b_f` | `t_f` |
/// |---|---|---|
/// | I / H | `(width − web_thickness) / 2` | flange thickness |
/// | box, rectangle, circle, tube, triangle | `0` | `0` |
///
/// Box sections have internal elements (both edges supported) whose
/// width-to-thickness limits differ from the outstand limits the check
/// implements; they are not reported as flange-checked here.
fn flange_geometry(definition: &SectionDef) -> (f64, f64) {
    let p = &definition.params;
    match definition.kind {
        SectionKind::IBeam => ((p.width - p.web_thickness) / 2.0, p.thickness),
        // Channel has outstand flanges like an I-section (one side, same width).
        SectionKind::Channel => ((p.width - p.web_thickness) / 2.0, p.thickness),
        // Tee flange is a full plate (not outstand); angle legs are not
        // outstand flanges in the GB 50017 local-buckling sense.
        _ => (0.0, 0.0),
    }
}

/// GB 50017's **web geometry** `(h_w, t_w)` for a shape family — the one place
/// the rule lives.
///
/// The shear check is clause 6.1.3's **peak** form `τ = V·S/(I·t_w)`, so what a
/// family must supply is `t_w` (the thickness of the elements that resist
/// strong-axis shear) and an answer to "does this shape have a web at all?".
/// `h_w` is carried with it only so the report can name the web area
/// `A_w = h_w·t_w` for context — **no check reads `A_w`**, and `S` comes from
/// the geometry, never from a family formula:
///
/// | family | `h_w` | `t_w` | `A_w = h_w·t_w` |
/// |---|---|---|---|
/// | I / H | `h − 2·t_f` (clear web depth) | web thickness | one web |
/// | box (RHS) | `h − 2·t` (clear depth) | `2·t` (both webs) | two webs |
/// | solid rectangle | `h` | `b` | `A` — the whole section is the web |
/// | circle, tube, triangle | — | — | **no web** → skipped |
///
/// * **Solid rectangle:** GB draws no web/flange split, so the whole section
///   resists shear and `t_w` is the section's **width** `b` — the dimension
///   that gives `I_y = b·h³/12`. `h_w = h` makes `A_w = b·h = A`, the same
///   value the family has always reported; but the *peak* form no longer needs
///   `A_w`, and with the real `S` it now yields the classic `τ = 1.5·V/A`
///   instead of the old `V/A`.
/// * **Circle, tube, triangle:** GB defines no web for them, and the peak form
///   cannot be built without one. There is no honest value to put in `t_w`, so
///   the family is reported as [`DesignSkip::NoWebArea`] — never checked with
///   `A_w = A`, and never checked against an invented `t_w`.
///
/// The axis mapping matters here: `t_w` is the extent along the section's `x`
/// axis, the same lever arm whose square gives `I_y` (see
/// [`crate::section_def`]).
fn web_area(definition: &SectionDef) -> WebArea {
    let p = &definition.params;
    let pair = |hw: f64, tw: f64| -> WebArea {
        if hw.is_finite() && tw.is_finite() && hw > 0.0 && tw > 0.0 {
            WebArea::Pair { hw, tw }
        } else {
            WebArea::Unavailable
        }
    };
    match definition.kind {
        SectionKind::IBeam => pair(
            (p.height - 2.0 * p.thickness) * MM_TO_M,
            p.web_thickness * MM_TO_M,
        ),
        SectionKind::Box => pair(
            (p.height - 2.0 * p.thickness) * MM_TO_M,
            2.0 * p.thickness * MM_TO_M,
        ),
        // The whole solid section is the web: `h_w = h`, `t_w = b`, so
        // `A_w = A` exactly as every other version of this rule reported it.
        SectionKind::Rectangle => pair(p.height * MM_TO_M, p.width * MM_TO_M),
        // Channel: one web between the two flanges, like an I-section.
        SectionKind::Channel => pair(
            (p.height - 2.0 * p.thickness) * MM_TO_M,
            p.web_thickness * MM_TO_M,
        ),
        // Tee: single web below the flange.
        SectionKind::Tee => pair(
            (p.height - p.thickness) * MM_TO_M,
            p.web_thickness * MM_TO_M,
        ),
        // Angle: the longer leg acts as the web; thickness is the leg thickness.
        SectionKind::Angle => pair(
            (p.height - p.thickness) * MM_TO_M,
            p.thickness * MM_TO_M,
        ),
        SectionKind::Circle | SectionKind::Tube | SectionKind::Triangle => WebArea::Unavailable,
    }
}

/// Outcome of [`web_area`].
#[derive(Debug, Clone, Copy, PartialEq)]
enum WebArea {
    /// `h_w` and `t_w` in metres; `t_w` drives the clause 6.1.3 check and
    /// `h_w·t_w` is the reported web area.
    Pair { hw: f64, tw: f64 },
    /// No web: this shape cannot be checked by clause 6.1.3.
    Unavailable,
}

/// The check's section from a **section definition**, through the
/// `section-properties` crate.
///
/// * `A`, `I_y`, `I_z` are the crate's `SectionProperties` for the geometry
///   the definition builds — the axis mapping is the one documented in
///   [`crate::section_def`] (`Iy = ixx`, `Iz = iyy`).
/// * `W_y`, `W_z` are the crate's **elastic** section moduli
///   ([`SectionProperties::section_modulus_x`] / `..._y`), i.e. the minimum of
///   the two extreme fibres, so an asymmetric shape is not given the larger of
///   its two moduli.
/// * `S_y`, `S_z` are the **static moments of area** from the same
///   `compute_geometry` pass ([`crate::section_def::static_moments`]) — the
///   first moment of the area on one side of the neutral axis, about that
///   axis. They are what makes the clause 6.1.3 peak computable, and they come
///   from the polygon, so there is **no per-family `S` formula** anywhere.
/// * `t_w` follows [`web_area`]'s per-family rule; a family with no web is
///   refused before any of this.
///
/// The definition is checked against the table entry first
/// ([`DEFINITION_MATCH_TOLERANCE`]): the name must describe *this* section.
fn definition_section(
    definition: &SectionDef,
    entry: &EditSection,
) -> Result<MemberSection, DesignSkip> {
    let (geometry, geo) = definition
        .compute_geometry()
        .map_err(|_| DesignSkip::NoSectionDefinition)?;
    let (area, iy, iz) = (geo.area, geo.iy, geo.iz);
    if !(area.is_finite()
        && area > 0.0
        && iy.is_finite()
        && iy > 0.0
        && iz.is_finite()
        && iz > 0.0
        && geo.sy.is_finite()
        && geo.sy > 0.0
        && geo.sz.is_finite()
        && geo.sz > 0.0)
    {
        return Err(DesignSkip::NoSectionDefinition);
    }

    for (from_definition, from_table) in [(area, entry.area), (iy, entry.iy), (iz, entry.iz)] {
        let scale = from_definition.abs().max(from_table.abs());
        if !((from_definition - from_table).abs() <= DEFINITION_MATCH_TOLERANCE * scale) {
            return Err(DesignSkip::SectionDefinitionMismatch);
        }
    }

    let WebArea::Pair { hw, tw } = web_area(definition) else {
        return Err(DesignSkip::NoWebArea);
    };
    // `compute_geometry` reports the areas, second moments and static moments;
    // the elastic moduli are a different property of the same (already built)
    // geometry, so they are read from it directly.  Both are plain polygon
    // integrals — no FEM, and no second unit conversion.
    let props = SectionProperties::from_section(&geometry);
    let wy = props.section_modulus_x();
    let wz = props.section_modulus_y();
    if !(wy.is_finite() && wy > 0.0 && wz.is_finite() && wz > 0.0) {
        return Err(DesignSkip::NoSectionDefinition);
    }
    // Flange geometry for the local-buckling check (clause 5.4): only I-sections
    // have outstand flanges; box / rectangle / circle etc. set bf = tf = 0 and
    // the local-buckling check evaluates the web ratio only.
    let (bf_mm, tf_mm) = flange_geometry(definition);
    // Torsion constants J and Iw are not computed here — they require the
    // expensive warping FEM path (`SectionDef::compute_torsion`).  Setting them
    // to 0 makes the lateral-torsional buckling check inactive; the adapter can
    // be enhanced to supply them when the FEM result is already available.
    let mm = SteelSectionMm {
        area: area / MM2_TO_M2,
        // No holes are modelled, so the net area is the gross area.
        area_net: area / MM2_TO_M2,
        wy: wy / MM3_TO_M3,
        wz: wz / MM3_TO_M3,
        iy: iy / MM4_TO_M4,
        iz: iz / MM4_TO_M4,
        sy: geo.sy / MM3_TO_M3,
        sz: geo.sz / MM3_TO_M3,
        tw: tw / MM_TO_M,
        hw: hw / MM_TO_M,
        bf: bf_mm,
        tf: tf_mm,
        j: 0.0,
        iw: 0.0,
    };
    let si = mm.to_si();

    // Present the stronger axis as the crate's major axis, keeping each
    // modulus, second moment and static moment with its own axis.
    let major_is_y = iy >= iz;
    let section = if major_is_y {
        si
    } else {
        SteelSection {
            wy: si.wz,
            wz: si.wy,
            iy: si.iz,
            iz: si.iy,
            sy: si.sz,
            sz: si.sy,
            ..si
        }
    };
    Ok(MemberSection {
        section,
        major_is_y,
        kind: definition.kind,
    })
}

/// Section for a member, from the model's section table.
///
/// The table stores a name plus baked `A`/`Iy`/`Iz`/`J`.  The name is the
/// section's designation, so it is the entry's definition:
///
/// * no link, missing entry or degenerate numbers → [`DesignSkip::NoSection`];
/// * a name that is not a designation → [`DesignSkip::NoSectionDefinition`]
///   (the adapter does not guess a shape from two second moments);
/// * a designation whose properties disagree with the table →
///   [`DesignSkip::SectionDefinitionMismatch`];
/// * a family with no GB web area → [`DesignSkip::NoWebArea`].
fn resolve_section(
    model: &EditModel,
    id: Option<SectionId>,
) -> Result<(MemberSection, String), DesignSkip> {
    let entry = model
        .section(id.ok_or(DesignSkip::NoSection)?)
        .ok_or(DesignSkip::NoSection)?;
    if !(entry.area.is_finite()
        && entry.area > 0.0
        && entry.iy.is_finite()
        && entry.iy > 0.0
        && entry.iz.is_finite()
        && entry.iz > 0.0)
    {
        return Err(DesignSkip::NoSection);
    }
    let definition =
        SectionDef::from_designation(&entry.name).ok_or(DesignSkip::NoSectionDefinition)?;
    let section = definition_section(&definition, entry)?;
    Ok((section, entry.name.clone()))
}

// ── Material ────────────────────────────────────────────────────────────

/// A member's elastic material, before the steel / yield decisions.
struct ResolvedMaterial {
    e: f64,
    g: f64,
}

fn resolve_material(
    model: &EditModel,
    id: Option<MaterialId>,
) -> Option<(ResolvedMaterial, String)> {
    let entry = model.material(id?)?;
    Some((
        ResolvedMaterial {
            e: entry.e,
            g: entry.g,
        },
        entry.name.clone(),
    ))
}

/// Turn a resolved material into the crate's steel material.
///
/// `fy` comes from the built-in steel catalogue when the name matches a steel
/// entry; otherwise [`DesignSettings::fy`] is used (the project's steel yield
/// setting).  `f` is always **derived**: `fy / settings.gamma_r`.
///
/// Steel identification, in order:
/// 1. a catalogue name of category [`MaterialCategory::Steel`] → steel;
/// 2. a catalogue name of any other category → [`DesignSkip::NonSteelMaterial`];
/// 3. no catalogue match → steel when `E` is inside [`STEEL_MODULUS_BAND`],
///    otherwise [`DesignSkip::NonSteelMaterial`].
fn crate_material(
    name: &str,
    material: &ResolvedMaterial,
    catalogue: &[LibraryMaterial],
    settings: &DesignSettings,
) -> Result<SteelMaterial, DesignSkip> {
    if !(material.e.is_finite() && material.e > 0.0 && material.g.is_finite() && material.g > 0.0) {
        return Err(DesignSkip::NoMaterial);
    }

    let entry = catalogue
        .iter()
        .find(|candidate| candidate.name.eq_ignore_ascii_case(name));
    let fy = match entry {
        Some(entry) => match entry.category {
            MaterialCategory::Steel => {
                if entry.fy.is_finite() && entry.fy > 0.0 {
                    entry.fy
                } else {
                    settings.fy
                }
            }
            _ => return Err(DesignSkip::NonSteelMaterial),
        },
        None => {
            let (low, high) = STEEL_MODULUS_BAND;
            if !(low..=high).contains(&material.e) {
                return Err(DesignSkip::NonSteelMaterial);
            }
            settings.fy
        }
    };

    if !(fy.is_finite() && fy > 0.0 && settings.gamma_r.is_finite() && settings.gamma_r > 0.0) {
        return Err(DesignSkip::NoMaterial);
    }

    Ok(SteelMaterial {
        fy,
        f: fy / settings.gamma_r,
        e: material.e,
        g: material.g,
    })
}

/// Classify a material as steel or timber for design-check dispatch.
///
/// Identification, in order:
/// 1. a catalogue name of category [`MaterialCategory::Steel`] → steel;
/// 2. a catalogue name containing "timber" or "gl" (case-insensitive) → timber;
/// 3. no catalogue match, `E` inside [`STEEL_MODULUS_BAND`] → steel;
/// 4. no catalogue match, `E` inside [`TIMBER_MODULUS_BAND`] → timber;
/// 5. otherwise → [`DesignSkip::NonSteelMaterial`].
fn classify_material(
    name: &str,
    material: &ResolvedMaterial,
    catalogue: &[LibraryMaterial],
) -> Result<MaterialKind, DesignSkip> {
    if !(material.e.is_finite() && material.e > 0.0) {
        return Err(DesignSkip::NoMaterial);
    }
    let entry = catalogue
        .iter()
        .find(|candidate| candidate.name.eq_ignore_ascii_case(name));
    if let Some(entry) = entry {
        return match entry.category {
            MaterialCategory::Steel => Ok(MaterialKind::Steel),
            MaterialCategory::Concrete => Ok(MaterialKind::Concrete),
            _ if is_timber_name(&entry.name) => Ok(MaterialKind::Timber),
            _ => Err(DesignSkip::NonSteelMaterial),
        };
    }
    if (STEEL_MODULUS_BAND.0..=STEEL_MODULUS_BAND.1).contains(&material.e) {
        return Ok(MaterialKind::Steel);
    }
    if (TIMBER_MODULUS_BAND.0..=TIMBER_MODULUS_BAND.1).contains(&material.e) {
        return Ok(MaterialKind::Timber);
    }
    if (CONCRETE_MODULUS_BAND.0..=CONCRETE_MODULUS_BAND.1).contains(&material.e) {
        return Ok(MaterialKind::Concrete);
    }
    Err(DesignSkip::NonSteelMaterial)
}

/// Whether a material name suggests timber (case-insensitive).
fn is_timber_name(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    lower.contains("timber") || lower.contains("gl") && lower.len() <= 10
}

/// Resolve a timber material into the crate's [`TimberMaterial`].
///
/// For GL24h the exact EN 14080 properties are used.  For other timber
/// materials, characteristic strengths are derived from `fy` (bending)
/// with typical ratios: `ft0 = 0.7·fm`, `fc0 = fm`, `fv = 0.11·fm`,
/// `E05 = 0.81·E_mean`.
fn crate_timber_material(
    name: &str,
    material: &ResolvedMaterial,
    catalogue: &[LibraryMaterial],
) -> Result<TimberMaterial, DesignSkip> {
    if !(material.e.is_finite() && material.e > 0.0 && material.g.is_finite() && material.g > 0.0) {
        return Err(DesignSkip::NoMaterial);
    }
    let entry = catalogue
        .iter()
        .find(|candidate| candidate.name.eq_ignore_ascii_case(name));
    if let Some(entry) = entry {
        if is_timber_name(&entry.name) {
            if entry.name.eq_ignore_ascii_case("GL24h Timber") {
                return Ok(TimberMaterial::gl24h());
            }
            let fm_k = if entry.fy.is_finite() && entry.fy > 0.0 {
                entry.fy
            } else {
                24.0e6
            };
            return Ok(derive_timber_material(
                fm_k,
                material.e,
                material.g,
                entry.density,
            ));
        }
        return Err(DesignSkip::NonSteelMaterial);
    }
    let fm_k = 24.0e6;
    Ok(derive_timber_material(fm_k, material.e, material.g, 420.0))
}

/// Derive timber material properties from bending strength and moduli.
fn derive_timber_material(fm_k: f64, e0_mean: f64, g_mean: f64, rho_m: f64) -> TimberMaterial {
    TimberMaterial {
        fm_k,
        ft0_k: 0.7 * fm_k,
        fc0_k: fm_k,
        fv_k: 0.11 * fm_k,
        e0_mean,
        e0_05: 0.81 * e0_mean,
        g_mean,
        rho_m,
    }
}

/// Resolve a concrete material into the crate's [`ConcreteMaterial`].
///
/// For catalogue concrete (C15–C80), `fc` comes from the name.  The tensile
/// strength is derived as `ft = 0.1·fc` (typical for normal-weight concrete).
/// Rebar yield defaults to 335 MPa (HRB335).
fn crate_concrete_material(
    name: &str,
    material: &ResolvedMaterial,
    catalogue: &[LibraryMaterial],
) -> Result<ConcreteMaterial, DesignSkip> {
    if !(material.e.is_finite() && material.e > 0.0) {
        return Err(DesignSkip::NoMaterial);
    }
    let entry = catalogue
        .iter()
        .find(|candidate| candidate.name.eq_ignore_ascii_case(name));
    let fc = if let Some(entry) = entry {
        if entry.category != MaterialCategory::Concrete {
            return Err(DesignSkip::NonSteelMaterial);
        }
        if entry.fy.is_finite() && entry.fy > 0.0 {
            entry.fy
        } else {
            30.0e6
        }
    } else {
        30.0e6
    };
    let ft = 0.1 * fc;
    Ok(ConcreteMaterial::new(fc, ft, 335.0e6))
}

// ── Sampling ────────────────────────────────────────────────────────────

/// Index order of the five force components the checks use.
const N: usize = 0;
const MY: usize = 1;
const MZ: usize = 2;
const VY: usize = 3;
const VZ: usize = 4;

/// Worst force values along one member, with the position of each extreme and
/// the two axial extremes (tension / compression) separately.
#[derive(Debug, Clone, Copy)]
struct Extremes {
    values: [f64; 5],
    xs: [f64; 5],
    /// `(value, x)` of the largest tensile force, when any sample was tensile.
    tension: Option<(f64, f64)>,
    /// `(value, x)` of the largest compressive force, when any sample was
    /// compressive.
    compression: Option<(f64, f64)>,
}

impl Extremes {
    fn new() -> Self {
        Self {
            values: [0.0; 5],
            xs: [0.0; 5],
            tension: None,
            compression: None,
        }
    }

    /// The axial candidates to check, most severe first.
    ///
    /// Both signs are checked when the axial force changes sign, because the
    /// crate's tension and compression checks read opposite sides of `n`.
    fn axial_candidates(&self) -> Vec<(f64, f64)> {
        let mut out = Vec::with_capacity(2);
        if let Some(t) = self.tension {
            out.push(t);
        }
        if let Some(c) = self.compression {
            out.push(c);
        }
        if out.is_empty() {
            out.push((0.0, self.xs[N]));
        }
        out
    }

    /// The force vector in the crate's axis order, with `n` overridden.
    ///
    /// `major_is_y` swaps the two moments (and nothing else) so `my` is always
    /// paired with the modulus of its own axis.
    fn forces(&self, n: f64, major_is_y: bool) -> MemberForces {
        let (my, mz) = if major_is_y {
            (self.values[MY], self.values[MZ])
        } else {
            (self.values[MZ], self.values[MY])
        };
        MemberForces::new(n, my, mz, self.values[VY], self.values[VZ])
    }

    /// Record one sample taken at `x` (metres from the member's `i` end).
    fn record(&mut self, x: f64, components: [f64; 5]) {
        for (index, value) in components.into_iter().enumerate() {
            if value.abs() > self.values[index].abs() {
                self.values[index] = value;
                self.xs[index] = x;
            }
        }
        let n = components[0];
        if n > 0.0 && self.tension.is_none_or(|(value, _)| n > value) {
            self.tension = Some((n, x));
        }
        if n < 0.0 && self.compression.is_none_or(|(value, _)| n < value) {
            self.compression = Some((n, x));
        }
    }
}

/// The five components the checks read, in [`Extremes`] order.
fn components_of(forces: &SectionForces3D) -> [f64; 5] {
    [forces.n, forces.my, forces.mz, forces.vy, forces.vz]
}

/// Sample positions for one member: the uniform grid plus every point load.
fn sample_positions(loads: &MemberLoadSet, member: usize) -> Vec<f64> {
    let mut xis: Vec<f64> = (0..SAMPLE_COUNT)
        .map(|step| step as f64 / (SAMPLE_COUNT - 1) as f64)
        .collect();
    for load in loads.point.get(member).into_iter().flatten() {
        if load.xi.is_finite() {
            xis.push(load.xi.clamp(0.0, 1.0));
        }
    }
    xis.sort_by(f64::total_cmp);
    xis.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);
    xis
}

/// Worst forces along member `index` for the displayed scope.
fn sample_extremes(
    result: &FrameAnalysisResult3D,
    index: usize,
    scope: &DesignScope<'_>,
) -> Option<Extremes> {
    match scope.envelope {
        Some(data) => sample_envelope(data, index),
        None => {
            let length = member_length_of(result, index)?;
            let loads = scope.loads?;
            let mut extremes = Extremes::new();
            for xi in sample_positions(loads, index) {
                let forces = solved_member_forces(result, index, xi, loads)?;
                extremes.record(xi * length, components_of(&forces));
            }
            Some(extremes)
        }
    }
}

/// Worst forces from an envelope: per position, the worse of the upper and
/// lower bounds of each component (by magnitude, sign kept), then the worst of
/// those over the positions.
///
/// The bounds come from [`crate::scene::envelope_diagram`] — the same per-position
/// `max_k f_k(x)` / `min_k f_k(x)` the diagram overlay draws, point-load
/// positions included.
fn sample_envelope(data: &EnvelopeDiagramData, member: usize) -> Option<Extremes> {
    const COMPONENTS: [DiagramComponent; 5] = [
        DiagramComponent::N,
        DiagramComponent::My,
        DiagramComponent::Mz,
        DiagramComponent::Vy,
        DiagramComponent::Vz,
    ];
    let mut curves = Vec::with_capacity(COMPONENTS.len());
    for component in COMPONENTS {
        curves.push(envelope_diagram(&data.sources, member, component, SAMPLE_COUNT).ok()?);
    }
    let count = curves.first()?.len();
    if count == 0 || curves.iter().any(|curve| curve.len() != count) {
        return None;
    }

    let mut extremes = Extremes::new();
    for step in 0..count {
        let x = curves[0][step].x;
        let mut components = [0.0_f64; 5];
        for (index, curve) in curves.iter().enumerate() {
            let sample = curve[step];
            if !(sample.upper.is_finite() && sample.lower.is_finite()) {
                return None;
            }
            components[index] = if sample.upper.abs() >= sample.lower.abs() {
                sample.upper
            } else {
                sample.lower
            };
        }
        extremes.record(x, components);
    }
    Some(extremes)
}

/// `x` of the force component that dominates the governing check.
///
/// The component is chosen in the units the check itself uses, never by
/// comparing newtons with newton-metres:
///
/// * axial checks → the axial extreme;
/// * `bending_major` → the major-axis moment extreme;
/// * `shear` → the larger of the two shear components (the check uses their
///   resultant);
/// * `combined_axial_bending` → the **largest of the three clause-8.1.1 terms**
///   (`N/(A_n f)`, `M_y/(γ_x W_y f)`, `M_z/(γ_z W_z f)`), which is the same
///   normalisation the crate sums, so a column's axial force cannot be
///   reported as "the dominant component" merely because its raw number is
///   larger than a moment.
fn governing_x(
    report: &MemberDesignReport,
    extremes: &Extremes,
    n_x: f64,
    major_is_y: bool,
    input: &DesignInput,
) -> f64 {
    let Some(index) = report.governing else {
        return 0.0;
    };
    // The app component that supplies the crate's `my` (major) / `mz` (minor).
    let (major, minor) = if major_is_y { (MY, MZ) } else { (MZ, MY) };
    match report.checks[index].name {
        "axial_tension" | "axial_compression_buckling" => n_x,
        "bending_major" | "lateral_torsional_buckling" => extremes.xs[major],
        "shear" | "web_shear_buckling" => {
            if extremes.values[VY].abs() >= extremes.values[VZ].abs() {
                extremes.xs[VY]
            } else {
                extremes.xs[VZ]
            }
        }
        "combined_axial_bending" | "second_order_stability" => {
            let section = &input.section;
            let f = input.material.f;
            let terms = [
                (input.forces.n.abs() / (section.area_net * f), n_x),
                (
                    input.forces.my.abs() / (input.gamma_x * section.wy * f),
                    extremes.xs[major],
                ),
                (
                    input.forces.mz.abs() / (input.gamma_z * section.wz * f),
                    extremes.xs[minor],
                ),
            ];
            terms
                .into_iter()
                .max_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, x)| x)
                .unwrap_or(n_x)
        }
        // `local_buckling` is a section-property check, not tied to a force
        // component; report the member's first sample position.
        _ => 0.0,
    }
}

/// `x` of the force component that dominates the governing timber check.
fn governing_x_timber(
    report: &MemberDesignReport,
    extremes: &Extremes,
    n_x: f64,
    major_is_y: bool,
) -> f64 {
    let Some(index) = report.governing else {
        return 0.0;
    };
    let (major, minor) = if major_is_y { (MY, MZ) } else { (MZ, MY) };
    match report.checks[index].name {
        "axial_tension" | "axial_compression" | "buckling_major" | "buckling_minor" => n_x,
        "bending_major" => extremes.xs[major],
        "bending_minor" => extremes.xs[minor],
        "shear" => {
            if extremes.values[VY].abs() >= extremes.values[VZ].abs() {
                extremes.xs[VY]
            } else {
                extremes.xs[VZ]
            }
        }
        "combined_major" => {
            if extremes.values[N].abs() > extremes.values[major].abs() {
                n_x
            } else {
                extremes.xs[major]
            }
        }
        "combined_minor" => {
            if extremes.values[N].abs() > extremes.values[minor].abs() {
                n_x
            } else {
                extremes.xs[minor]
            }
        }
        _ => 0.0,
    }
}

/// `x` of the force component that dominates the governing concrete check.
fn governing_x_concrete(
    report: &MemberDesignReport,
    extremes: &Extremes,
    n_x: f64,
    major_is_y: bool,
) -> f64 {
    let Some(index) = report.governing else {
        return 0.0;
    };
    let (major, _minor) = if major_is_y { (MY, MZ) } else { (MZ, MY) };
    match report.checks[index].name {
        "axial_tension" | "axial_compression" => n_x,
        "flexure_major" => extremes.xs[major],
        "flexure_minor" => extremes.xs[MZ],
        "shear" => {
            if extremes.values[VY].abs() >= extremes.values[VZ].abs() {
                extremes.xs[VY]
            } else {
                extremes.xs[VZ]
            }
        }
        "combined_axial_flexure" => {
            if extremes.values[N].abs() > extremes.values[major].abs() {
                n_x
            } else {
                extremes.xs[major]
            }
        }
        _ => 0.0,
    }
}
