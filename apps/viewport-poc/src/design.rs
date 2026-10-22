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
//! * the definition is **verified** against the table's baked `A`/`Iy`/`Iz`
//!   ([`DEFINITION_MATCH_TOLERANCE`]); a name that does not describe the
//!   entry is not used;
//! * the shear area `A_w` follows GB 50017's web area per shape family
//!   ([`web_area`]); families with no web area (circle, tube, triangle) are
//!   **skipped**, never checked with `A_w = A`;
//! * a section whose name is not a designation is skipped too — the adapter
//!   does not guess a shape from two second moments.
//!
//! The former equivalent-solid-rectangle derivation survives only for the
//! **solid rectangle** family, where it is exact (`W = 2I/d = b·h²/6`,
//! `A_w = A`); its numbers are bit-identical to the pre-definition ones.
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

use design_codes::units::{SteelSectionMm, MM2_TO_M2, MM3_TO_M3, MM4_TO_M4, MM_TO_M};
use design_codes::{
    check_member, DesignInput, MemberDesignReport, MemberForces, SteelMaterial, SteelSection,
};
use section_properties::SectionProperties;
use structural_analysis::FrameAnalysisResult3D;

use structural_model::{MaterialId, SectionId};

use crate::edit_model::{EditModel, EditSection, MemberId};
use crate::materials::{LibraryMaterial, MaterialCategory, MaterialLibrary};
use crate::scene::{
    envelope_diagram, member_length_of, solved_member_forces, DiagramComponent, EnvelopeDiagramData,
    MemberLoadSet, SectionForces3D,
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

/// Limit states this crate does **not** implement, quoted from the
/// `design-codes` scope list (`crates/design-codes/src/lib.rs`).
///
/// The crate documents the list but does not export it as data, so the text is
/// mirrored here — the panel renders it verbatim, and a passing check never
/// hides it.  Keep this in step with the crate if that list ever changes.
pub const NOT_IMPLEMENTED: [&str; 7] = [
    "Local buckling / class 4 (slender) sections \u{2014} no effective width or effective section is computed",
    "Lateral-torsional buckling of unrestrained beams \u{2014} the bending check is a cross-section strength check only",
    "Overall stability of compression members in biaxial bending with second-order effects (GB 50017-2017 clause 8.2)",
    "Seismic detailing and capacity design (GB 50011)",
    "Connection design (welds, bolts, base plates, splices)",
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
}

impl Default for DesignSettings {
    fn default() -> Self {
        Self {
            fy: DEFAULT_NOMINAL_YIELD,
            gamma_r: RESISTANCE_FACTOR,
            effective_length_factor: [1.0, 1.0],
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
    /// neither the section moduli nor the web area are known.
    NoSectionDefinition,
    /// The name **is** a designation, but the properties it reproduces do not
    /// agree with the table's baked `A`/`Iy`/`Iz` — the name does not describe
    /// this section, so its geometry is not used.
    SectionDefinitionMismatch,
    /// The definition's shape family has no GB 50017 web area (circle, tube,
    /// triangle).  Checking it would require inventing an `A_w`, so it is
    /// skipped instead.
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
                "the shape family has no GB 50017 web area (checked: I/H, box, solid rectangle)"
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

/// One checked member: the exact crate input, where it came from, and the
/// crate's report.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberDesignInput {
    /// Member id.
    pub member: MemberId,
    /// Section table entry's name (`(legacy)` for a baked scalar section).
    pub section_name: String,
    /// Shape family the section definition resolved to — the family whose
    /// `A_w` rule was applied (see [`web_area`]).
    pub section_kind: SectionKind,
    /// Material table entry's name (`(legacy)` for a baked scalar material).
    pub material_name: String,
    /// The assembled crate input (SI).
    pub input: DesignInput,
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

        let Some((raw_material, material_name)) = resolve_material(model, member.material_id) else {
            skipped.push((member.id, DesignSkip::NoMaterial));
            continue;
        };
        let material = match crate_material(&material_name, &raw_material, &catalogue, settings) {
            Ok(material) => material,
            Err(skip) => {
                skipped.push((member.id, skip));
                continue;
            }
        };

        let Some(extremes) = sample_extremes(result, index, scope) else {
            skipped.push((member.id, DesignSkip::InvalidInput));
            continue;
        };

        // The crate splits tension from compression on the sign of `n`, so a
        // member whose axial force changes sign is checked at **both** extremes
        // and the worse report wins.  Everything else is already the
        // magnitude-worst value.
        let candidates = extremes.axial_candidates();
        let mut best: Option<(DesignInput, MemberDesignReport, f64)> = None;
        for (n, x_n) in candidates {
            let mut input =
                DesignInput::new(extremes.forces(n, section.major_is_y), section.section, material, length);
            input.effective_length_factor = settings.effective_length_factor;
            let Ok(report) = check_member(&input) else {
                continue;
            };
            let x = governing_x(&report, &extremes, x_n, section.major_is_y, &input);
            let better = best
                .as_ref()
                .is_none_or(|(_, current, _)| report.max_utilization > current.max_utilization);
            if better {
                best = Some((input, report, x));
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

/// The **solid-rectangle** geometry: the exact-rectangle expressions.
///
/// ```text
/// d_y = √(12·I_y / A)        W_y = 2·I_y / d_y
/// d_z = √(12·I_z / A)        W_z = 2·I_z / d_z
/// h_w = max(d_y, d_z)        t_w = A / h_w
/// ```
///
/// For a rectangle `d_y` *is* the height, so this is not an approximation:
/// `2·I/d = b·h²/6` exactly (to rounding), and `h_w·t_w = A`.  It is therefore
/// **exact for the one family it is still used for**, and only that family:
/// the checks' other sections take their moduli from the section definition
/// (see [`definition_section`]).  It is no longer a general fallback — using it
/// for a thin-walled profile under-estimates `W` (conservative for bending) but
/// sets `A_w = A`, which over-states the web area and under-reports shear
/// utilisation.
///
/// Units are converted **only** by [`SteelSectionMm::to_si`] (the crate's
/// single conversion boundary); the metre → millimetre factors used to build
/// the description are the crate's own constants.
pub fn member_section(area: f64, iy: f64, iz: f64) -> Option<MemberSection> {
    if !(area.is_finite() && area > 0.0 && iy.is_finite() && iy > 0.0 && iz.is_finite() && iz > 0.0)
    {
        return None;
    }
    let d_y = (12.0 * iy / area).sqrt();
    let d_z = (12.0 * iz / area).sqrt();
    let hw = d_y.max(d_z);
    if !(d_y.is_finite() && d_z.is_finite() && hw > 0.0) {
        return None;
    }
    let wy = 2.0 * iy / d_y;
    let wz = 2.0 * iz / d_z;
    let tw = area / hw;

    let mm = SteelSectionMm {
        area: area / MM2_TO_M2,
        // No holes are modelled, so the net area is the gross area.
        area_net: area / MM2_TO_M2,
        wy: wy / MM3_TO_M3,
        wz: wz / MM3_TO_M3,
        iy: iy / MM4_TO_M4,
        iz: iz / MM4_TO_M4,
        tw: tw / MM_TO_M,
        hw: hw / MM_TO_M,
    };
    let si = mm.to_si();

    // Present the stronger axis as the crate's major axis, keeping each
    // modulus with its own second moment.
    let major_is_y = iy >= iz;
    let section = if major_is_y {
        si
    } else {
        SteelSection {
            wy: si.wz,
            wz: si.wy,
            ..si
        }
    };
    Some(MemberSection {
        section,
        major_is_y,
        kind: SectionKind::Rectangle,
    })
}

/// GB 50017's shear area `A_w` for a shape family — **the one place the rule
/// lives**.
///
/// GB 50017-2017 clause 6.1.3 takes `A_w` as the **web area**.  The crate's
/// shear check is the web-area form `V / (A_w·f_v)` with `A_w = h_w·t_w`
/// (`design_codes::SteelSection::web_area`), so each family is reduced to the
/// pair `(h_w, t_w)` whose product is its total web area:
///
/// | family | `h_w` | `t_w` | `A_w` |
/// |---|---|---|---|
/// | I / H | `h − 2·t_f` (clear web depth) | web thickness | one web |
/// | box (RHS) | `h − 2·t` (clear depth) | `2·t` (both webs) | two webs |
/// | solid rectangle | exact-rectangle `h_w` | exact-rectangle `t_w` | `A` |
/// | circle, tube, triangle | — | — | **none** |
///
/// * **Solid rectangle:** GB has no web/flange split, so the web *is* the
///   section and `A_w = A = b·h`.  (This is GB's web-area convention, not
///   EC3's `A_v = 5/6·A`.)  The pair is the one [`member_section`] derives, so
///   the rectangle's numbers are unchanged by this module's definition path.
/// * **Circle, tube, triangle:** GB defines no web area for them, and the
///   crate's form cannot express the parabolic peak (`4V/3A` for a circle,
///   `3V/2A` for a triangle).  There is no honest value to put in `A_w`, so
///   the family is reported as [`DesignSkip::NoWebArea`] — never checked with
///   `A_w = A`.
fn web_area(definition: &SectionDef) -> WebArea {
    let p = &definition.params;
    match definition.kind {
        SectionKind::IBeam => {
            let hw = (p.height - 2.0 * p.thickness) * MM_TO_M;
            let tw = p.web_thickness * MM_TO_M;
            if hw.is_finite() && tw.is_finite() && hw > 0.0 && tw > 0.0 {
                WebArea::Pair { hw, tw }
            } else {
                WebArea::Unavailable
            }
        }
        SectionKind::Box => {
            let hw = (p.height - 2.0 * p.thickness) * MM_TO_M;
            let tw = 2.0 * p.thickness * MM_TO_M;
            if hw.is_finite() && tw.is_finite() && hw > 0.0 && tw > 0.0 {
                WebArea::Pair { hw, tw }
            } else {
                WebArea::Unavailable
            }
        }
        // Same pair as `member_section`, so `A_w = h_w·t_w = A` exactly as
        // before this module computed anything from a definition.
        SectionKind::Rectangle => WebArea::SolidRectangle,
        SectionKind::Circle | SectionKind::Tube | SectionKind::Triangle => WebArea::Unavailable,
    }
}

/// Outcome of [`web_area`].
#[derive(Debug, Clone, Copy, PartialEq)]
enum WebArea {
    /// `h_w` and `t_w` in metres; their product is the family's web area.
    Pair { hw: f64, tw: f64 },
    /// The solid rectangle: [`member_section`]'s exact pair, `A_w = A`.
    SolidRectangle,
    /// No GB 50017 web area for this family.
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
/// * `A_w` follows [`web_area`]'s per-family rule.
///
/// The definition is checked against the table entry first
/// ([`DEFINITION_MATCH_TOLERANCE`]): the name must describe *this* section.
fn definition_section(
    definition: &SectionDef,
    entry: &EditSection,
) -> Result<MemberSection, DesignSkip> {
    let geometry = definition
        .build_section()
        .map_err(|_| DesignSkip::NoSectionDefinition)?;
    let props = SectionProperties::try_from_section(&geometry)
        .map_err(|_| DesignSkip::NoSectionDefinition)?;
    let (area, iy, iz) = (props.area, props.ix, props.iy);
    if !(area.is_finite()
        && area > 0.0
        && iy.is_finite()
        && iy > 0.0
        && iz.is_finite()
        && iz > 0.0)
    {
        return Err(DesignSkip::NoSectionDefinition);
    }

    for (from_definition, from_table) in [(area, entry.area), (iy, entry.iy), (iz, entry.iz)] {
        let scale = from_definition.abs().max(from_table.abs());
        if !((from_definition - from_table).abs() <= DEFINITION_MATCH_TOLERANCE * scale) {
            return Err(DesignSkip::SectionDefinitionMismatch);
        }
    }

    match web_area(definition) {
        WebArea::SolidRectangle => member_section(area, iy, iz).ok_or(DesignSkip::NoSectionDefinition),
        WebArea::Unavailable => Err(DesignSkip::NoWebArea),
        WebArea::Pair { hw, tw } => {
            let wy = props.section_modulus_x();
            let wz = props.section_modulus_y();
            if !(wy.is_finite() && wy > 0.0 && wz.is_finite() && wz > 0.0) {
                return Err(DesignSkip::NoSectionDefinition);
            }
            let mm = SteelSectionMm {
                area: area / MM2_TO_M2,
                // No holes are modelled, so the net area is the gross area.
                area_net: area / MM2_TO_M2,
                wy: wy / MM3_TO_M3,
                wz: wz / MM3_TO_M3,
                iy: iy / MM4_TO_M4,
                iz: iz / MM4_TO_M4,
                tw: tw / MM_TO_M,
                hw: hw / MM_TO_M,
            };
            let si = mm.to_si();

            // Present the stronger axis as the crate's major axis, keeping
            // each modulus with its own second moment.
            let major_is_y = iy >= iz;
            let section = if major_is_y {
                si
            } else {
                SteelSection {
                    wy: si.wz,
                    wz: si.wy,
                    ..si
                }
            };
            Ok(MemberSection {
                section,
                major_is_y,
                kind: definition.kind,
            })
        }
    }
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
    let (major, minor) = if major_is_y {
        (MY, MZ)
    } else {
        (MZ, MY)
    };
    match report.checks[index].name {
        "axial_tension" | "axial_compression_buckling" => n_x,
        "bending_major" => extremes.xs[major],
        "shear" => {
            if extremes.values[VY].abs() >= extremes.values[VZ].abs() {
                extremes.xs[VY]
            } else {
                extremes.xs[VZ]
            }
        }
        "combined_axial_bending" => {
            let section = &input.section;
            let f = input.material.f;
            let terms = [
                (
                    input.forces.n.abs() / (section.area_net * f),
                    n_x,
                ),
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
        _ => 0.0,
    }
}
