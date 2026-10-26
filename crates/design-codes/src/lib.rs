//! # design-codes
//!
//! Member design checks expressed as **pure functions**: every input is a plain
//! number, every output is a utilisation ratio. The crate has no dependencies —
//! in particular it does not depend on `structural-analysis` (no solver types)
//! or on `section-properties` (no geometry types). The adapter that maps a
//! solved member and a `section-properties` section into a [`DesignInput`]
//! belongs to a later stage.
//!
//! ```rust
//! use design_codes::*;
//!
//! let input = DesignInput::new(
//!     MemberForces { n: 1.0e6, ..Default::default() },
//!     SteelSection {
//!         area: 1.0e-2, area_net: 1.0e-2,
//!         wy: 1.0e-3, wz: 2.0e-4,
//!         iy: 1.0e-4, iz: 2.0e-5,
//!         sy: 8.0e-4, sz: 2.0e-4,
//!         tw: 0.01, hw: 0.4,
//!     },
//!     SteelMaterial { fy: 235.0e6, f: 215.0e6, e: 206.0e9, g: 79.0e9 },
//!     4.0,
//! );
//! let report = check_member(&input).unwrap();
//! assert!(report.max_utilization > 0.0);
//! ```
//!
//! # Units
//!
//! **Everything inside this crate is strictly SI:**
//!
//! | Quantity | Unit |
//! |---|---|
//! | length, width, thickness | m |
//! | area | m² |
//! | section modulus, static moment of area | m³ |
//! | second moment of area | m⁴ |
//! | force | N |
//! | moment | N·m |
//! | stress, modulus of elasticity | Pa |
//!
//! This repository's section data is frequently millimetre-based. The **only**
//! place non-SI input is accepted is [`SteelSectionMm::to_si`]; every other
//! entry point assumes SI already. Keeping the conversion in one function (and
//! testing it) is deliberate: a mixed-unit slip in a design check is both
//! silent and catastrophic.
//!
//! # Scope: limit states NOT implemented
//!
//! This is a documented subset of GB 50017-2017, not a complete member design.
//! The following limit states are deliberately **not** implemented, and no
//! result from this crate may be read as covering them:
//!
//! - **Local buckling / class 4 (slender) sections.** No effective width or
//!   effective section is computed. [`SteelSection::area`] must already be the
//!   effective area when the section is slender; this crate does not classify
//!   sections and does not decide that for you.
//! - **Lateral-torsional buckling of unrestrained beams.** The bending check is
//!   a cross-section strength check only; there is no `φ_b` stability reduction.
//! - **Web shear buckling, and the post-buckling strength of a stiffened web.**
//!   The shear check is the elastic peak `τ = V·S/(I·t_w)` with `f_v` as
//!   tabulated. Neither a shear-buckling reduction nor a tension-field /
//!   post-buckling capacity (GB 50017-2017 clause 6.4, and the stiffened-web
//!   rules of 7.4) is implemented, so a slender or stiffened web is checked
//!   with more strength than the code allows it.
//! - **Overall stability of compression members in biaxial bending with
//!   second-order effects** (GB 50017-2017 clause 8.2). The combined check here
//!   is the cross-section interaction of clause 8.1.1.
//! - **Seismic detailing and capacity design** (GB 50011).
//! - **Connection design** (welds, bolts, base plates, splices).
//! - **Fatigue.**
//! - **Fire resistance.**
//!
//! A passing report therefore does **not** mean the member is adequate; it
//! means the implemented subset is satisfied. Requests for an unimplemented
//! limit state are rejected with [`DesignError::UnimplementedLimitState`] rather
//! than silently returning a pass — see [`DesignOptions`].
//!
//! # Stated assumptions
//!
//! Beyond the scope list above, these are the assumptions a report rests on:
//!
//! - **`f_v = 0.58 f` is an approximation of a tabulated value.** GB 50017-2017
//!   Table 4.4.1 publishes `f_v` in its own column; the two differ by
//!   −0.92 % … +1.94 %, and `0.58 f` is the *higher* one in 18 of the 21 rows.
//!   The tabulated row cannot be selected because [`SteelMaterial`] carries
//!   neither the grade nor the plate thickness, so the ratio is kept as an
//!   explicit assumption. [`gb50017::SHEAR_STRENGTH_RATIO`] and
//!   [`gb50017::TABLE_4_4_1`] carry the audit trail.
//! - **The shear check is a strong-axis form applied to the resultant** of both
//!   shear components, and it **requires a web** — see [`gb50017::shear`].
//! - **Forces are already factored** and `f` already carries `γ_R`; neither is
//!   reduced again.
//!
//! # Safety factors
//!
//! [`MemberForces`] are **already factored design values** (`γ_G G + γ_Q Q` as
//! appropriate) and [`SteelMaterial::f`] is the **design strength** (GB 50017
//! Table 4.4.1, already reduced by the resistance factor `γ_R`). The values in
//! [`SafetyFactors`] are therefore *recorded for traceability and reporting
//! only*; [`check_member`] does **not** apply them again, because doing so would
//! double-count. This is the one explicit choice made by this crate.

#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod gb50017;
pub mod units;

use core::fmt;

/// A design code whose member checks are available.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DesignCode {
    /// GB 50017-2017, *Standard for design of steel structures* (subset).
    #[default]
    Gb50017,
}

impl fmt::Display for DesignCode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Gb50017 => f.write_str("GB 50017-2017"),
        }
    }
}

/// Member end forces at the section being checked, in SI.
///
/// Sign convention: `n > 0` is tension, `n < 0` is compression. Moments and
/// shears are used by magnitude (the worst fibre / worst sign is assumed).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MemberForces {
    /// Axial force \[N\], positive in tension.
    pub n: f64,
    /// Bending moment about the major (strong) axis \[N·m\].
    pub my: f64,
    /// Bending moment about the minor (weak) axis \[N·m\].
    pub mz: f64,
    /// Shear force along the major-axis direction \[N\].
    pub vy: f64,
    /// Shear force along the minor-axis direction \[N\].
    pub vz: f64,
}

impl MemberForces {
    /// Construct from SI values (N, N·m).
    pub fn new(n: f64, my: f64, mz: f64, vy: f64, vz: f64) -> Self {
        Self { n, my, mz, vy, vz }
    }
}

/// Section properties needed by the implemented checks, **strictly SI**.
///
/// Lengths are m, areas m², section moduli m³, second moments m⁴.
/// Use [`units::SteelSectionMm::to_si`] to convert a millimetre-based section.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SteelSection {
    /// Gross area `A` \[m²\].
    pub area: f64,
    /// Net area `A_n` at holes \[m²\]; set equal to `area` when there are none.
    pub area_net: f64,
    /// Section modulus about the major axis `W_y` \[m³\].
    pub wy: f64,
    /// Section modulus about the minor axis `W_z` \[m³\].
    pub wz: f64,
    /// Second moment of area about the major axis `I_y` \[m⁴\]. The radius of
    /// gyration is derived as `√(I_y/A)`; do not pass a radius here.
    pub iy: f64,
    /// Second moment of area about the minor axis `I_z` \[m⁴\]. The radius of
    /// gyration is derived as `√(I_z/A)`; do not pass a radius here.
    pub iz: f64,
    /// Static moment of area on one side of the neutral axis, about that axis:
    /// clause 6.1.3's `S` for bending about the major axis \[m³\].
    ///
    /// Define it as `∫∫ (y ≥ y_NA) (y − y_NA) dA`, i.e. the first moment of
    /// the area **above** the neutral axis — half of the whole-section
    /// first moment for a doubly symmetric section. It is what makes
    /// `V·S/(I·t_w)` the peak web shear stress, so it must be the same lever
    /// arm whose square gives [`iy`](Self::iy).
    pub sy: f64,
    /// Static moment of area on one side of the neutral axis, about that axis:
    /// clause 6.1.3's `S` for bending about the minor axis \[m³\], lever arm
    /// `x`. Carried so a minor-axis check needs no new plumbing; the
    /// implemented [`shear`](gb50017::shear) uses [`sy`](Self::sy).
    pub sz: f64,
    /// Web thickness `t_w` \[m\]. **Required** by the shear check: a section
    /// without a web cannot be described to this crate.
    pub tw: f64,
    /// Web depth between flange roots `h_w` \[m\].
    pub hw: f64,
}

impl SteelSection {
    /// Construct from SI values. `area_net` is passed explicitly; use `area`
    /// for it when the member has no holes.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        area: f64,
        area_net: f64,
        wy: f64,
        wz: f64,
        iy: f64,
        iz: f64,
        sy: f64,
        sz: f64,
        tw: f64,
        hw: f64,
    ) -> Self {
        Self {
            area,
            area_net,
            wy,
            wz,
            iy,
            iz,
            sy,
            sz,
            tw,
            hw,
        }
    }

    /// Web area `A_w = h_w · t_w` \[m²\] — **descriptive only**.
    ///
    /// **No implemented check uses it.** [`gb50017::shear`] is clause 6.1.3's
    /// peak form `τ = V·S/(I·t_w)`, which needs `S` and `t_w`, not the web
    /// area. It is kept because `h_w`/`t_w` describe the section, the adapter
    /// uses them to decide whether a web exists at all (and refuses when it
    /// does not), and the report renders the web area.
    ///
    /// The removed average-web form `V/(A_w·f_v)` was *not* conservative for
    /// every shape — see [`gb50017::shear`] for why `A_w` cannot be used as a
    /// substitute for `S`.
    pub fn web_area(&self) -> f64 {
        self.hw * self.tw
    }
}

/// Steel material properties, SI (Pa).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SteelMaterial {
    /// Nominal yield strength `f_y` \[Pa\]. Used **only** for the normalized
    /// slenderness `λ_n = (λ/π)·√(f_y/E)`.
    ///
    /// This is *not* the design strength; for Q235 use `235e6` here and
    /// [`SteelMaterial::f`] `= 215e6` (GB 50017 Table 4.4.1, `t ≤ 16 mm`).
    pub fy: f64,
    /// Design strength `f` \[Pa\], GB 50017 Table 4.4.1. Already includes the
    /// resistance factor `γ_R`; the checks do not reduce it further.
    pub f: f64,
    /// Modulus of elasticity `E` \[Pa\].
    pub e: f64,
    /// Shear modulus `G` \[Pa\]. Not used by the implemented checks; reserved
    /// for torsion / lateral-torsional buckling in a later stage.
    pub g: f64,
}

impl SteelMaterial {
    /// Construct from SI values (Pa).
    pub fn new(fy: f64, f: f64, e: f64, g: f64) -> Self {
        Self { fy, f, e, g }
    }
}

/// Load-side partial factors, recorded but **not applied**.
///
/// The API takes already-factored design forces, so applying these again would
/// double-count. Defaults follow GB 50068-2018 / GB 50017-2017:
/// `γ_G = 1.3` (permanent), `γ_Q = 1.5` (variable).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SafetyFactors {
    /// Partial factor for permanent actions.
    pub gamma_g: f64,
    /// Partial factor for variable actions.
    pub gamma_q: f64,
}

impl Default for SafetyFactors {
    fn default() -> Self {
        Self {
            gamma_g: 1.3,
            gamma_q: 1.5,
        }
    }
}

/// Limit states that this version does not implement.
///
/// The flags exist so that a caller cannot silently ask for a limit state that
/// is missing: setting any of them makes [`check_member`] return
/// [`DesignError::UnimplementedLimitState`]. See the crate-level scope list.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DesignOptions {
    /// Request plate local buckling / class 4 effective-section treatment.
    /// **Not implemented** — returns an error.
    pub check_local_buckling: bool,
    /// Request lateral-torsional buckling of an unrestrained beam.
    /// **Not implemented** — returns an error.
    pub check_lateral_torsional_buckling: bool,
    /// Request seismic detailing / capacity design (GB 50011).
    /// **Not implemented** — returns an error.
    pub check_seismic: bool,
}

/// One limit-state check.
#[derive(Debug, Clone, PartialEq)]
pub struct CheckResult {
    /// Stable machine-readable name, e.g. `"axial_tension"`.
    pub name: &'static str,
    /// `demand / capacity`. Unity is the limit.
    pub utilization: f64,
    /// Resistance in the check's own unit (N, N·m, or 1.0 for the
    /// dimensionless interaction).
    pub capacity: f64,
    /// Action in the same unit as `capacity`.
    pub demand: f64,
    /// True for exactly one check: the one with the largest utilisation, when
    /// that utilisation is positive.
    pub governing: bool,
    /// Human-readable clause reference, formula and substituted numbers.
    pub detail: String,
}

/// Result of a full member check.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberDesignReport {
    /// All implemented checks, in a stable order.
    pub checks: Vec<CheckResult>,
    /// Largest utilisation across `checks` (0.0 when all demands are zero).
    pub max_utilization: f64,
    /// Index into `checks` of the governing check, or `None` when nothing is
    /// loaded (maximum utilisation is zero).
    pub governing: Option<usize>,
}

/// Why a member check could not be produced.
#[derive(Debug, Clone, PartialEq)]
pub enum DesignError {
    /// An input that must be finite was NaN or infinite.
    NotFinite {
        /// Name of the offending input.
        field: &'static str,
    },
    /// An input that must be strictly positive was zero or negative.
    NonPositive {
        /// Name of the offending input.
        field: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// The request asked for a limit state this crate does not implement.
    UnimplementedLimitState {
        /// The limit state that was refused.
        limit_state: &'static str,
    },
}

impl fmt::Display for DesignError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFinite { field } => {
                write!(f, "design-codes: `{field}` must be finite")
            }
            Self::NonPositive { field, value } => {
                write!(f, "design-codes: `{field}` must be positive, got {value:e}")
            }
            Self::UnimplementedLimitState { limit_state } => write!(
                f,
                "design-codes: limit state `{limit_state}` is not implemented in this version; \
                 refusing to return a check that would silently omit a governing limit state"
            ),
        }
    }
}

impl std::error::Error for DesignError {}

/// All inputs for one member check.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DesignInput {
    /// Code to apply.
    pub code: DesignCode,
    /// Factored design forces.
    pub forces: MemberForces,
    /// Section properties, SI.
    pub section: SteelSection,
    /// Material, SI.
    pub material: SteelMaterial,
    /// Unbraced / member length used for slenderness \[m\].
    pub length: f64,
    /// Effective-length factors `[μ_y, μ_z]` such that `l_0 = μ · L`.
    pub effective_length_factor: [f64; 2],
    /// Load-side factors, recorded only (forces are pre-factored).
    pub gamma: SafetyFactors,
    /// Plastic adaptation factor about the major axis, default `1.05`
    /// (GB 50017-2017 clause 6.1.2 for I-sections).
    pub gamma_x: f64,
    /// Plastic adaptation factor about the minor axis, default `1.05`.
    /// Clause 6.1.2 permits `1.20` for weak-axis I-section bending; `1.05` is
    /// the conservative default. Override here if that is appropriate.
    pub gamma_z: f64,
    /// Requests for limit states outside this version's scope.
    pub options: DesignOptions,
}

impl DesignInput {
    /// Construct with the usual defaults: `GB 50017`, `μ_y = μ_z = 1.0`,
    /// `γ_x = γ_z = 1.05`, default [`SafetyFactors`], no unimplemented checks.
    pub fn new(
        forces: MemberForces,
        section: SteelSection,
        material: SteelMaterial,
        length: f64,
    ) -> Self {
        Self {
            code: DesignCode::Gb50017,
            forces,
            section,
            material,
            length,
            effective_length_factor: [1.0, 1.0],
            gamma: SafetyFactors::default(),
            gamma_x: 1.05,
            gamma_z: 1.05,
            options: DesignOptions::default(),
        }
    }
}

impl Default for DesignInput {
    /// Zero forces and zero section/material: useful only as a base for struct
    /// update syntax. [`check_member`] rejects it as invalid.
    fn default() -> Self {
        Self::new(
            MemberForces::default(),
            SteelSection::default(),
            SteelMaterial::default(),
            0.0,
        )
    }
}

/// Run every implemented check for `input`.
///
/// # Errors
///
/// Returns [`DesignError::UnimplementedLimitState`] if `input.options` requests
/// a limit state outside this version's scope, and a validation error if any
/// required quantity is non-finite or non-positive. Zero *forces* are valid and
/// produce zero utilisations.
pub fn check_member(input: &DesignInput) -> Result<MemberDesignReport, DesignError> {
    validate(input)?;
    match input.code {
        DesignCode::Gb50017 => Ok(gb50017::check(input)),
    }
}

fn require_finite(field: &'static str, value: f64) -> Result<(), DesignError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(DesignError::NotFinite { field })
    }
}

fn require_positive(field: &'static str, value: f64) -> Result<(), DesignError> {
    require_finite(field, value)?;
    if value > 0.0 {
        Ok(())
    } else {
        Err(DesignError::NonPositive { field, value })
    }
}

fn validate(input: &DesignInput) -> Result<(), DesignError> {
    let o = &input.options;
    for (requested, name) in [
        (
            o.check_local_buckling,
            "local buckling / class 4 effective section",
        ),
        (
            o.check_lateral_torsional_buckling,
            "lateral-torsional buckling of an unrestrained beam",
        ),
        (o.check_seismic, "seismic detailing / capacity design"),
    ] {
        if requested {
            return Err(DesignError::UnimplementedLimitState { limit_state: name });
        }
    }

    require_positive("section.area", input.section.area)?;
    require_positive("section.area_net", input.section.area_net)?;
    require_positive("section.wy", input.section.wy)?;
    require_positive("section.wz", input.section.wz)?;
    require_positive("section.iy", input.section.iy)?;
    require_positive("section.iz", input.section.iz)?;
    require_positive("section.sy", input.section.sy)?;
    require_positive("section.sz", input.section.sz)?;
    // `tw` and `hw` are what make the section have a web at all; the shear
    // check divides by `tw`, and a section with no web must never reach here.
    require_positive("section.tw", input.section.tw)?;
    require_positive("section.hw", input.section.hw)?;

    require_positive("material.fy", input.material.fy)?;
    require_positive("material.f", input.material.f)?;
    require_positive("material.e", input.material.e)?;

    require_positive("length", input.length)?;
    require_positive(
        "effective_length_factor[0]",
        input.effective_length_factor[0],
    )?;
    require_positive(
        "effective_length_factor[1]",
        input.effective_length_factor[1],
    )?;
    require_positive("gamma_x", input.gamma_x)?;
    require_positive("gamma_z", input.gamma_z)?;
    require_positive("gamma.gamma_g", input.gamma.gamma_g)?;
    require_positive("gamma.gamma_q", input.gamma.gamma_q)?;

    require_finite("forces.n", input.forces.n)?;
    require_finite("forces.my", input.forces.my)?;
    require_finite("forces.mz", input.forces.mz)?;
    require_finite("forces.vy", input.forces.vy)?;
    require_finite("forces.vz", input.forces.vz)?;
    Ok(())
}
