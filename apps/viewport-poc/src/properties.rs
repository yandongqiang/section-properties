//! Civil NX roadmap phase P3: the **Properties** library — materials,
//! sections (DB / User / Value), PSC box / T / I sections, tapered sections
//! and tapered section groups.
//!
//! All values are SI (m, Pa, kg/m³, 1/K).  Section geometry is built as
//! crate [`Section`] polygons and integrated by the `section-properties`
//! crate ([`SectionProperties`]); nothing here re-derives area or second
//! moments.  The only closed-form code is the **torsion-constant estimate**
//! (circle / tube exact, Roark rectangles for open profiles, Bredt–Batho
//! shear-flow for single and multi-cell boxes), because the crate's warping
//! FEM takes seconds to minutes per section (measured: IPE300 ≈ 90 s in a
//! release build, a PSC 1-cell box ≈ 2 s).  The FEM stays available as an
//! explicit, background *Refine J* action in the GUI ([`refine_j_fem`]).
//!
//! # Axis convention
//!
//! As in [`crate::section_def`]: the section is drawn in the crate's x–y
//! plane with y up; member **Iy = crate Ixx** (strong axis for an upright I)
//! and member **Iz = crate Iyy**.
//!
//! # Data provenance
//!
//! [`MATERIAL_DB`] rows carry a [`DbQuality`] and a source note.  Values
//! that were checked against the published standard text are `Verified`;
//! rows whose numbers come from well-known code values but were not
//! re-checked against the standard here are `Partial`.  [`DB_SHAPES`]
//! lists the crate's steel-shape tables per family with the same flag
//! (the crate's GB/T 706 I-beam rows disagree with Table A.1 of the
//! standard, see [`DbFamily::quality`]).

use serde::{Deserialize, Serialize};

use section_properties::section_library::ParametricSection;
use section_properties::section_library::steel::{
    AngleSection, ChannelSection, ISection, RectangularHollowSection, TeeSection,
};
use section_properties::section_library::primitive::{
    CircularHollowSection, CircularSection, RectangularSection,
};
use section_properties::{Point, Polygon, Section, SectionProperties, WarpingProperties};
use nx_i18n::trf;

// ── IDs ─────────────────────────────────────────────────────────────────

/// Stable material number (Civil NX numbers materials from 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct MaterialId(pub u32);

/// Stable section number (Civil NX numbers sections from 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct SectionId(pub u32);

// ── Materials ───────────────────────────────────────────────────────────

/// Material type, as in the Civil NX *Material Data* dialog.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum MaterialType {
    #[default]
    Steel,
    Concrete,
    /// User-defined (any isotropic elastic material).
    User,
}

impl MaterialType {
    pub const ALL: [MaterialType; 3] = [MaterialType::Steel, MaterialType::Concrete, MaterialType::User];

    pub const fn label(self) -> &'static str {
        match self {
            MaterialType::Steel => "Steel",
            MaterialType::Concrete => "Concrete",
            MaterialType::User => "User Defined",
        }
    }
}

/// How far a database row was checked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DbQuality {
    /// Checked against the published standard text.
    Verified,
    /// Code values not re-checked against the standard text here.
    Partial,
    /// Known or suspected discrepancies with the standard.
    Unverified,
}

impl DbQuality {
    pub const fn label(self) -> &'static str {
        match self {
            DbQuality::Verified => "verified",
            DbQuality::Partial => "partial",
            DbQuality::Unverified => "unverified",
        }
    }
}

/// A user material (one row of the Civil NX *Material* table).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialProp {
    pub id: MaterialId,
    pub name: String,
    pub kind: MaterialType,
    /// Standard the values come from (`"User"` for user-defined).
    pub standard: String,
    /// Grade within the standard (`"S355"`, `"C50"`, …).
    pub grade: String,
    /// Young's modulus (Pa).
    pub e: f64,
    /// Poisson's ratio.
    pub nu: f64,
    /// Shear modulus (Pa).  Usually `E / 2(1 + ν)`; JTG 3362 uses 0.4 Ec.
    pub g: f64,
    /// Mass density (kg/m³).
    pub density: f64,
    /// Thermal expansion coefficient (1/K).
    pub alpha: f64,
    /// Characteristic strength (Pa): yield fy for steel, fck for concrete;
    /// `0` when not applicable.
    pub strength: f64,
    /// Placeholder for the creep / shrinkage phase (Civil NX *Time
    /// Dependent Material*): stored and shown, not used by the solver.
    #[serde(default)]
    pub time_dependent: Option<TimeDependentPlaceholder>,
}

/// Time-dependent material link (placeholder for the construction-stage /
/// creep phase).  Only the chosen model and its basic inputs are stored.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TimeDependentPlaceholder {
    /// Creep / shrinkage model name (e.g. `"JTG 3362-2018"`, `"CEB-FIP 1990"`).
    pub model: String,
    /// Relative humidity (%).
    pub humidity: f64,
    /// Age of concrete at the start of shrinkage (days).
    pub shrinkage_age: f64,
}

impl MaterialProp {
    /// A user-defined material with `G = E / 2(1 + ν)`.
    pub fn user(id: MaterialId, name: &str, e: f64, nu: f64, density: f64) -> Self {
        MaterialProp {
            id,
            name: name.into(),
            kind: MaterialType::User,
            standard: "User".into(),
            grade: String::new(),
            e,
            nu,
            g: e / (2.0 * (1.0 + nu)),
            density,
            alpha: 1.2e-5,
            strength: 0.0,
            time_dependent: None,
        }
    }

    /// Material from a database row.
    pub fn from_db(id: MaterialId, row: &MaterialDbRow) -> Self {
        MaterialProp {
            id,
            name: row.grade.to_string(),
            kind: row.kind,
            standard: row.standard.to_string(),
            grade: row.grade.to_string(),
            e: row.e,
            nu: row.nu,
            g: row.g(),
            density: row.density,
            alpha: row.alpha,
            strength: row.strength,
            time_dependent: None,
        }
    }

    /// Validate the elastic constants.
    pub fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() {
            return Err("material name is empty".into());
        }
        for (l, v) in [("E", self.e), ("G", self.g), ("density", self.density)] {
            if !v.is_finite() || v <= 0.0 {
                return Err(trf!("{l} must be positive", "{l} 必须为正值"));
            }
        }
        if !self.nu.is_finite() || self.nu <= -1.0 || self.nu >= 0.5 {
            return Err("Poisson's ratio must be in (-1, 0.5)".into());
        }
        if !self.alpha.is_finite() || !self.strength.is_finite() || self.strength < 0.0 {
            return Err("thermal coefficient / strength must be finite".into());
        }
        Ok(())
    }
}

/// One row of the bundled material database.
#[derive(Debug, Clone, Copy)]
pub struct MaterialDbRow {
    pub standard: &'static str,
    pub grade: &'static str,
    pub kind: MaterialType,
    pub e: f64,
    pub nu: f64,
    /// `G / E` when the standard prescribes it (JTG: 0.4), else `None`
    /// (`G = E / 2(1 + ν)`).
    pub g_ratio: Option<f64>,
    pub density: f64,
    pub alpha: f64,
    pub strength: f64,
    pub quality: DbQuality,
    pub source: &'static str,
    /// Further code values shown in the dialog, `(symbol, MPa)` — e.g.
    /// `fck`, `ftk`, `fc`, `ft` for GB 50010 concrete, `fyk`, `fy`, `fy'`
    /// for rebar.
    pub design: &'static [(&'static str, f64)],
    /// Thickness-dependent steel design strengths (JTG D64).
    pub bands: &'static [SteelBand],
}

/// One thickness band of a steel design-strength table.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteelBand {
    /// Upper thickness bound of the band (mm, inclusive).
    pub t_max_mm: f64,
    /// Tension / compression / bending design strength fd (MPa).
    pub fd: f64,
    /// Shear design strength fvd (MPa).
    pub fvd: f64,
}

impl MaterialDbRow {
    /// Design strength fd for a plate of thickness `t_mm` (JTG D64 bands).
    pub fn fd_for_thickness(&self, t_mm: f64) -> Option<f64> {
        self.bands.iter().find(|b| t_mm <= b.t_max_mm).map(|b| b.fd)
    }

    pub fn g(&self) -> f64 {
        match self.g_ratio {
            Some(r) => r * self.e,
            None => self.e / (2.0 * (1.0 + self.nu)),
        }
    }
}

const MPA: f64 = 1.0e6;
const GPA: f64 = 1.0e9;

macro_rules! steel {
    ($std:expr, $g:expr, $e:expr, $fy:expr, $q:expr, $src:expr) => {
        MaterialDbRow {
            standard: $std,
            grade: $g,
            kind: MaterialType::Steel,
            e: $e,
            nu: 0.3,
            g_ratio: None,
            density: 7850.0,
            alpha: 1.2e-5,
            strength: $fy * MPA,
            quality: $q,
            source: $src,
            design: &[],
            bands: &[],
        }
    };
}

macro_rules! gb50010 {
    ($g:expr, $ec:expr, $fck:expr, $ftk:expr, $fc:expr, $ft:expr) => {
        MaterialDbRow {
            standard: "GB 50010-2010",
            grade: $g,
            kind: MaterialType::Concrete,
            e: $ec * 1.0e4 * MPA,
            nu: 0.2,
            g_ratio: Some(0.4),
            density: 2500.0,
            alpha: 1.0e-5,
            strength: $fck * MPA,
            quality: DbQuality::Verified,
            source: GB50010_C,
            design: &[("fck", $fck), ("ftk", $ftk), ("fc", $fc), ("ft", $ft)],
            bands: &[],
        }
    };
}

macro_rules! gb50010_bar {
    ($g:expr, $es:expr, $fyk:expr, $fstk:expr, $fy:expr, $fyc:expr) => {
        MaterialDbRow {
            standard: "GB 50010-2010 rebar",
            grade: $g,
            kind: MaterialType::Steel,
            e: $es * 1.0e5 * MPA,
            nu: 0.3,
            g_ratio: None,
            density: 7850.0,
            alpha: 1.2e-5,
            strength: $fyk * MPA,
            quality: DbQuality::Verified,
            source: GB50010_S,
            design: &[("fyk", $fyk), ("fstk", $fstk), ("fy", $fy), ("fy'", $fyc)],
            bands: &[],
        }
    };
}

macro_rules! jtg_d64 {
    ($g:expr, $fy:expr, $q:expr, $bands:expr, $fcd:expr) => {
        MaterialDbRow {
            standard: "JTG D64-2015",
            grade: $g,
            kind: MaterialType::Steel,
            e: 2.06e5 * MPA,
            nu: 0.3,
            g_ratio: Some(0.79 / 2.06),
            density: 7850.0,
            alpha: 1.2e-5,
            strength: $fy * MPA,
            quality: $q,
            source: JTG_D64,
            design: $fcd,
            bands: $bands,
        }
    };
}

const GB50010_C: &str = "GB 50010-2010 (2015 ed.) Tables 4.1.3-1/-2 (fck, ftk), 4.1.4-1/-2 (fc, ft), 4.1.5 (Ec); Gc = 0.4 Ec and νc = 0.2 (4.1.5), αc = 1e-5 (4.1.8); density 2500 kg/m³ assumed. Checked against the published Chinese text and the 2015 English edition";
const GB50010_S: &str = "GB 50010-2010 (2015 ed.) Tables 4.2.2-1 (fyk, fstk), 4.2.3-1 (fy, fy'), 4.2.5 (Es). Checked against the published Chinese text";
const JTG_D64: &str = "JTG D64-2015 Table 3.2.1 thickness bands (fd, fvd, fcd) and 3.2.4 (E 2.06e5 MPa, G 0.79e5 MPa, α 12e-6, 7850 kg/m³), taken from DB13/T 2372-2016 Tables 10–11 which reproduce JTG D64 — the JTG text itself was not available, so partial; ν = 0.3 assumed (E/2G−1 = 0.30)";
const JTG_D64_NOMINAL: &str = "JTG D64-2015 grade: E 2.06e5 MPa, G 0.79e5 MPa; strength = nominal yield only — the Table 3.2.1 design values for this grade could not be verified from a public copy (enter fd manually)";

const Q235_D64: &[SteelBand] = &[
    SteelBand { t_max_mm: 16.0, fd: 190.0, fvd: 110.0 },
    SteelBand { t_max_mm: 40.0, fd: 180.0, fvd: 105.0 },
    SteelBand { t_max_mm: 100.0, fd: 170.0, fvd: 100.0 },
];
const Q345_D64: &[SteelBand] = &[
    SteelBand { t_max_mm: 16.0, fd: 275.0, fvd: 160.0 },
    SteelBand { t_max_mm: 40.0, fd: 270.0, fvd: 155.0 },
    SteelBand { t_max_mm: 63.0, fd: 260.0, fvd: 150.0 },
    SteelBand { t_max_mm: 80.0, fd: 250.0, fvd: 145.0 },
    SteelBand { t_max_mm: 100.0, fd: 245.0, fvd: 140.0 },
];

macro_rules! jtg {
    ($g:expr, $ec:expr, $fck:expr) => {
        MaterialDbRow {
            standard: "JTG 3362-2018",
            grade: $g,
            kind: MaterialType::Concrete,
            e: $ec * 1.0e4 * MPA,
            nu: 0.2,
            g_ratio: Some(0.4),
            density: 2500.0,
            alpha: 1.0e-5,
            strength: $fck * MPA,
            quality: DbQuality::Verified,
            source: "JTG 3362-2018 Tables 3.1.3 (fck) and 3.1.5 (Ec); Gc = 0.4 Ec, ν = 0.2 (3.1.6); density 2500 kg/m³ assumed",
            design: &[],
            bands: &[],
        }
    };
}

macro_rules! en_c {
    ($g:expr, $ecm:expr, $fck:expr) => {
        MaterialDbRow {
            standard: "EN 1992-1-1",
            grade: $g,
            kind: MaterialType::Concrete,
            e: $ecm * GPA,
            nu: 0.2,
            g_ratio: None,
            density: 2500.0,
            alpha: 1.0e-5,
            strength: $fck * MPA,
            quality: DbQuality::Partial,
            source: "EN 1992-1-1 Table 3.1 (fck, Ecm); ν = 0.2, α = 10e-6 (3.1.3); not re-checked against the standard text",
            design: &[],
            bands: &[],
        }
    };
}

const GB_STEEL: &str = "GB 50017-2017 Table 4.4.8: E = 206 GPa, ν 0.3, ρ 7850, α 12e-6; strength = nominal yield of the grade (t ≤ 16 mm). E confirmed via published GB 50017 verification examples; grade table not re-checked";
const EN_STEEL: &str = "EN 1993-1-1 3.2.6 (E 210 GPa, ν 0.3, α 12e-6) and Table 3.1 (fy, t ≤ 40 mm); not re-checked against the standard text";
const ASTM_STEEL: &str = "AISC 360 E = 29 000 ksi; ASTM minimum Fy; 490 lb/ft³; not re-checked against the standard text";

/// The bundled material database.
pub const MATERIAL_DB: &[MaterialDbRow] = &[
    // GB 50017-2017 (Q345 is the GB 50017-2017 grade name; GB/T 1591-2018 renamed it Q355).
    steel!("GB 50017-2017", "Q235", 206.0 * GPA, 235.0, DbQuality::Partial, GB_STEEL),
    steel!("GB 50017-2017", "Q345", 206.0 * GPA, 345.0, DbQuality::Partial, GB_STEEL),
    steel!("GB 50017-2017", "Q355", 206.0 * GPA, 355.0, DbQuality::Partial, GB_STEEL),
    steel!("GB 50017-2017", "Q390", 206.0 * GPA, 390.0, DbQuality::Partial, GB_STEEL),
    steel!("GB 50017-2017", "Q420", 206.0 * GPA, 420.0, DbQuality::Partial, GB_STEEL),
    steel!("GB 50017-2017", "Q460", 206.0 * GPA, 460.0, DbQuality::Partial, GB_STEEL),
    // JTG 3362-2018 — checked against the Ministry of Transport English edition.
    jtg!("C25", 2.80, 16.7),
    jtg!("C30", 3.00, 20.1),
    jtg!("C35", 3.15, 23.4),
    jtg!("C40", 3.25, 26.8),
    jtg!("C45", 3.35, 29.6),
    jtg!("C50", 3.45, 32.4),
    jtg!("C55", 3.55, 35.5),
    jtg!("C60", 3.60, 38.5),
    jtg!("C65", 3.65, 41.5),
    jtg!("C70", 3.70, 44.5),
    jtg!("C75", 3.75, 47.4),
    jtg!("C80", 3.80, 50.2),
    // GB 50010-2010 (2015 ed.) concrete C15–C80: Ec ×1e4 MPa, fck, ftk, fc, ft.
    gb50010!("C15", 2.20, 10.0, 1.27, 7.2, 0.91),
    gb50010!("C20", 2.55, 13.4, 1.54, 9.6, 1.10),
    gb50010!("C25", 2.80, 16.7, 1.78, 11.9, 1.27),
    gb50010!("C30", 3.00, 20.1, 2.01, 14.3, 1.43),
    gb50010!("C35", 3.15, 23.4, 2.20, 16.7, 1.57),
    gb50010!("C40", 3.25, 26.8, 2.39, 19.1, 1.71),
    gb50010!("C45", 3.35, 29.6, 2.51, 21.1, 1.80),
    gb50010!("C50", 3.45, 32.4, 2.64, 23.1, 1.89),
    gb50010!("C55", 3.55, 35.5, 2.74, 25.3, 1.96),
    gb50010!("C60", 3.60, 38.5, 2.85, 27.5, 2.04),
    gb50010!("C65", 3.65, 41.5, 2.93, 29.7, 2.09),
    gb50010!("C70", 3.70, 44.5, 2.99, 31.8, 2.14),
    gb50010!("C75", 3.75, 47.4, 3.05, 33.8, 2.18),
    gb50010!("C80", 3.80, 50.2, 3.11, 35.9, 2.22),
    // GB 50010-2010 (2015 ed.) ordinary rebar: Es ×1e5, fyk, fstk, fy, fy'.
    gb50010_bar!("HPB300", 2.10, 300.0, 420.0, 270.0, 270.0),
    gb50010_bar!("HRB335", 2.00, 335.0, 455.0, 300.0, 300.0),
    gb50010_bar!("HRB400", 2.00, 400.0, 540.0, 360.0, 360.0),
    gb50010_bar!("HRBF400", 2.00, 400.0, 540.0, 360.0, 360.0),
    gb50010_bar!("RRB400", 2.00, 400.0, 540.0, 360.0, 360.0),
    gb50010_bar!("HRB500", 2.00, 500.0, 630.0, 435.0, 435.0),
    gb50010_bar!("HRBF500", 2.00, 500.0, 630.0, 435.0, 435.0),
    // JTG D64-2015 bridge steel (fd by thickness).
    jtg_d64!("Q235", 235.0, DbQuality::Partial, Q235_D64, &[("fcd", 280.0)]),
    jtg_d64!("Q345", 345.0, DbQuality::Partial, Q345_D64, &[("fcd", 355.0)]),
    MaterialDbRow { source: JTG_D64_NOMINAL, ..jtg_d64!("Q370", 370.0, DbQuality::Partial, &[], &[]) },
    MaterialDbRow { source: JTG_D64_NOMINAL, ..jtg_d64!("Q420", 420.0, DbQuality::Partial, &[], &[]) },
    // EN 1993-1-1
    steel!("EN 1993-1-1", "S235", 210.0 * GPA, 235.0, DbQuality::Partial, EN_STEEL),
    steel!("EN 1993-1-1", "S275", 210.0 * GPA, 275.0, DbQuality::Partial, EN_STEEL),
    steel!("EN 1993-1-1", "S355", 210.0 * GPA, 355.0, DbQuality::Partial, EN_STEEL),
    steel!("EN 1993-1-1", "S460", 210.0 * GPA, 460.0, DbQuality::Partial, EN_STEEL),
    // EN 1992-1-1
    en_c!("C25/30", 31.0, 25.0),
    en_c!("C30/37", 33.0, 30.0),
    en_c!("C35/45", 34.0, 35.0),
    en_c!("C40/50", 35.0, 40.0),
    en_c!("C45/55", 36.0, 45.0),
    en_c!("C50/60", 37.0, 50.0),
    // ASTM (AISC)
    steel!("ASTM", "A36", 199.95 * GPA, 248.2, DbQuality::Partial, ASTM_STEEL),
    steel!("ASTM", "A572-50", 199.95 * GPA, 344.7, DbQuality::Partial, ASTM_STEEL),
    steel!("ASTM", "A992", 199.95 * GPA, 344.7, DbQuality::Partial, ASTM_STEEL),
];

/// Distinct standards of [`MATERIAL_DB`] for `kind`, in table order.
pub fn material_standards(kind: MaterialType) -> Vec<&'static str> {
    let mut v: Vec<&'static str> = Vec::new();
    for r in MATERIAL_DB.iter().filter(|r| r.kind == kind) {
        if !v.contains(&r.standard) {
            v.push(r.standard);
        }
    }
    v
}

/// Grades of one standard.
pub fn material_grades(standard: &str) -> Vec<&'static MaterialDbRow> {
    MATERIAL_DB.iter().filter(|r| r.standard == standard).collect()
}

/// Look up one database row.
pub fn material_db_lookup(standard: &str, grade: &str) -> Option<&'static MaterialDbRow> {
    MATERIAL_DB
        .iter()
        .find(|r| r.standard == standard && r.grade.eq_ignore_ascii_case(grade))
}

// ── Section shapes ──────────────────────────────────────────────────────

/// Families of the crate's steel-shape tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DbFamily {
    /// IPE / HEA / HEB (EN 10365) and W (approximate metric).
    EnI,
    /// UK UB / UC (BS 4-1).
    UkI,
    /// GB/T 706-2016 hot-rolled I-beams.
    GbI,
    /// GB/T 11263-2017 HW / HM / HN.
    GbH,
    /// UPN channels.
    EnChannel,
    /// GB/T 706-2016 channels.
    GbChannel,
    /// Angles: EN 10056 L and GB/T 706 unequal-leg LUA (Table A.4 not
    /// verified).
    Angle,
    /// GB/T 706-2016 equal-leg angles (Table A.3, verified).
    GbAngle,
}

impl DbFamily {
    pub const ALL: [DbFamily; 8] = [
        DbFamily::EnI,
        DbFamily::UkI,
        DbFamily::GbI,
        DbFamily::GbH,
        DbFamily::EnChannel,
        DbFamily::GbChannel,
        DbFamily::GbAngle,
        DbFamily::Angle,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            DbFamily::EnI => "EN  IPE / HEA / HEB / W",
            DbFamily::UkI => "BS  UB / UC",
            DbFamily::GbI => "GB/T 706  I (工字钢)",
            DbFamily::GbH => "GB/T 11263  HW / HM / HN",
            DbFamily::EnChannel => "EN  UPN",
            DbFamily::GbChannel => "GB/T 706  C (槽钢)",
            DbFamily::GbAngle => "GB/T 706  ∠ equal (等边角钢)",
            DbFamily::Angle => "EN L / GB LUA angles",
        }
    }

    /// How far the crate table for this family was checked.  Since P4 the
    /// GB/T 706 I / channel / equal-angle rows and the GB/T 11263 HW/HM/HN
    /// rows are rebuilt from the standards' tables, with the 1:6 / 1:10
    /// tapered flanges and r / r1 modelled, and tested against the tabulated
    /// A, Ix, Iy, Wx, ix (see `section_library::gb_steel`).  The unequal
    /// angles (Table A.4) could not be verified.
    pub const fn quality(self) -> DbQuality {
        match self {
            DbFamily::EnI | DbFamily::UkI | DbFamily::EnChannel => DbQuality::Partial,
            DbFamily::GbI | DbFamily::GbH | DbFamily::GbChannel | DbFamily::GbAngle => DbQuality::Verified,
            DbFamily::Angle => DbQuality::Unverified,
        }
    }

    /// Quality of one designation: legacy keys of the GB families that are
    /// not sizes of the standard (`I600A`, `C75`, `HM100X100`, `LA35X3` …)
    /// still resolve for old files but are reported unverified.
    pub fn designation_quality(self, designation: &str) -> DbQuality {
        use section_properties::section_library::gb_steel::is_gb_standard_designation;
        match self {
            DbFamily::GbI | DbFamily::GbH | DbFamily::GbChannel | DbFamily::GbAngle => {
                if is_gb_standard_designation(designation) {
                    DbQuality::Verified
                } else {
                    DbQuality::Unverified
                }
            }
            DbFamily::Angle if is_gb_standard_designation(designation) => DbQuality::Verified,
            f => f.quality(),
        }
    }

    /// Designations of this family accepted by the crate.
    pub fn designations(self) -> &'static [&'static str] {
        DB_SHAPES
            .iter()
            .find(|(f, _)| *f == self)
            .map(|(_, v)| *v)
            .unwrap_or(&[])
    }
}

/// Designations accepted by the crate's `from_designation` tables
/// (a representative subset per family; every entry is tested to resolve).
pub const DB_SHAPES: &[(DbFamily, &[&str])] = &[
    (
        DbFamily::EnI,
        &[
            "IPE80", "IPE100", "IPE120", "IPE140", "IPE160", "IPE180", "IPE200", "IPE220", "IPE240",
            "IPE270", "IPE300", "IPE330", "IPE360", "IPE400", "IPE450", "IPE500", "IPE550", "IPE600",
            "HEA100", "HEA120", "HEA140", "HEA160", "HEA180", "HEA200", "HEA220", "HEA240", "HEA260",
            "HEA280", "HEA300", "HEA320", "HEA340", "HEA360", "HEA400", "HEA450", "HEA500", "HEA550",
            "HEA600", "HEB100", "HEB120", "HEB140", "HEB160", "HEB180", "HEB200", "HEB220", "HEB240",
            "HEB260", "HEB280", "HEB300", "HEB320", "HEB340", "HEB360", "HEB400", "HEB450", "HEB500",
            "HEB550", "HEB600", "W150X14", "W200X19", "W250X28", "W310X39", "W360X51", "W410X60",
            "W460X74", "W530X92", "W610X113",
        ],
    ),
    (
        DbFamily::UkI,
        &[
            "UB152X89X16", "UB178X102X19", "UB203X102X23", "UB254X102X25", "UB254X146X31",
            "UB305X102X28", "UB305X127X37", "UB305X165X40", "UB356X127X39", "UB406X140X39",
            "UB406X178X54", "UB457X152X52", "UB457X191X67", "UB533X210X82", "UB610X229X101",
            "UB686X254X125", "UB762X267X134", "UB838X292X176", "UB914X305X201", "UC152X152X23",
            "UC152X152X30", "UC152X152X37", "UC203X203X46", "UC203X203X52", "UC203X203X60",
            "UC203X203X71", "UC203X203X86", "UC254X254X73", "UC254X254X89", "UC254X254X107",
            "UC254X254X132", "UC254X254X167", "UC305X305X97", "UC305X305X118", "UC305X305X137",
            "UC305X305X158", "UC305X305X198", "UC305X305X240", "UC305X305X283",
        ],
    ),
    (
        DbFamily::GbI,
        &[
            "I10", "I12", "I12.6", "I14", "I16", "I18", "I20a", "I20b", "I22a", "I22b", "I24a",
            "I24b", "I25a", "I25b", "I27a", "I27b", "I28a", "I28b", "I30a", "I30b", "I30c", "I32a",
            "I32b", "I32c", "I36a", "I36b", "I36c", "I40a", "I40b", "I40c", "I45a", "I45b", "I45c",
            "I50a", "I50b", "I50c", "I55a", "I55b", "I55c", "I56a", "I56b", "I56c", "I63a", "I63b",
            "I63c",
        ],
    ),
    (
        DbFamily::GbH,
        &[
            "HW100X100X6X8", "HW125X125X6.5X9", "HW150X150X7X10", "HW175X175X7.5X11",
            "HW200X200X8X12", "HW200X204X12X12", "HW244X252X11X11", "HW250X250X9X14",
            "HW250X255X14X14", "HW294X302X12X12", "HW300X300X10X15", "HW300X305X15X15",
            "HW338X351X13X13", "HW344X348X10X16", "HW344X354X16X16", "HW350X350X12X19",
            "HW350X357X19X19", "HW388X402X15X15", "HW394X398X11X18", "HW394X405X18X18",
            "HW400X400X13X21", "HW400X408X21X21", "HW414X405X18X28", "HW428X407X20X35",
            "HW458X417X30X50", "HW498X432X45X70", "HW492X465X15X20", "HW502X465X15X25",
            "HW502X470X20X25", "HM148X100X6X9", "HM194X150X6X9", "HM244X175X7X11",
            "HM294X200X8X12", "HM298X201X9X14", "HM340X250X9X14", "HM390X300X10X16",
            "HM440X300X11X18", "HM482X300X11X15", "HM488X300X11X18", "HM544X300X11X15",
            "HM550X300X11X18", "HM582X300X12X17", "HM588X300X12X20", "HM594X302X14X23",
            "HN100X50X5X7", "HN125X60X6X8", "HN150X75X5X7", "HN175X90X5X8", "HN198X99X4.5X7",
            "HN200X100X5.5X8", "HN248X124X5X8", "HN250X125X6X9", "HN298X149X5.5X8",
            "HN300X150X6.5X9", "HN346X174X6X9", "HN350X175X7X11", "HN400X150X8X13",
            "HN396X199X7X11", "HN400X200X8X13", "HN446X150X7X12", "HN450X151X8X14",
            "HN446X199X8X12", "HN450X200X9X14", "HN496X199X9X14", "HN500X200X10X16",
            "HN506X201X11X19", "HN546X199X9X14", "HN550X200X10X16", "HN596X199X10X15",
            "HN600X200X11X17", "HN606X201X12X20", "HN646X299X10X15", "HN650X300X11X17",
            "HN656X301X12X20", "HN692X300X13X20", "HN700X300X13X24", "HN734X299X12X16",
            "HN742X300X13X20", "HN750X300X13X24", "HN758X303X16X28", "HN792X300X14X22",
            "HN800X300X14X26", "HN834X298X14X19", "HN842X299X15X23", "HN850X300X16X27",
            "HN858X301X17X31", "HN890X299X15X23", "HN900X300X16X28", "HN912X302X18X34",
            "HN970X297X16X21", "HN980X298X17X26", "HN990X298X17X31", "HN1000X300X19X36",
            "HN1008X302X21X40",
        ],
    ),
    (
        DbFamily::EnChannel,
        &[
            "UPN50", "UPN65", "UPN80", "UPN100", "UPN120", "UPN140", "UPN160", "UPN180", "UPN200",
            "UPN220", "UPN240", "UPN260", "UPN280", "UPN300", "UPN320", "UPN350", "UPN380", "UPN400",
        ],
    ),
    (
        DbFamily::GbChannel,
        &[
            "[5", "[6.3", "[6.5", "[8", "[10", "[12", "[12.6", "[14a", "[14b", "[16a", "[16b",
            "[18a", "[18b", "[20a", "[20b", "[22a", "[22b", "[24a", "[24b", "[24c", "[25a", "[25b",
            "[25c", "[27a", "[27b", "[27c", "[28a", "[28b", "[28c", "[30a", "[30b", "[30c", "[32a",
            "[32b", "[32c", "[36a", "[36b", "[36c", "[40a", "[40b", "[40c",
        ],
    ),
    (
        DbFamily::Angle,
        &[
            "L50X50X5", "L60X60X6", "L70X70X7", "L80X80X8", "L90X90X9", "L100X100X10",
            "L120X120X12", "L150X150X15", "L200X200X20", "L100X65X8", "L150X90X10", "L200X100X12",
            "LUA63X40X6", "LUA100X63X8", "LUA125X80X10", "LUA160X100X12", "LUA200X125X16",
        ],
    ),
    (
        DbFamily::GbAngle,
        &[
            "∠20×3", "∠20×4", "∠25×3", "∠25×4", "∠30×3", "∠30×4", "∠36×3", "∠36×4", "∠36×5",
            "∠40×3", "∠40×4", "∠40×5", "∠45×3", "∠45×4", "∠45×5", "∠45×6", "∠50×3", "∠50×4",
            "∠50×5", "∠50×6", "∠56×3", "∠56×4", "∠56×5", "∠56×6", "∠56×7", "∠56×8", "∠60×5",
            "∠60×6", "∠60×7", "∠60×8", "∠63×4", "∠63×5", "∠63×6", "∠63×7", "∠63×8", "∠63×10",
            "∠70×4", "∠70×5", "∠70×6", "∠70×7", "∠70×8", "∠75×5", "∠75×6", "∠75×7", "∠75×8",
            "∠75×9", "∠75×10", "∠80×5", "∠80×6", "∠80×7", "∠80×8", "∠80×9", "∠80×10", "∠90×6",
            "∠90×7", "∠90×8", "∠90×9", "∠90×10", "∠90×12", "∠100×6", "∠100×7", "∠100×8", "∠100×9",
            "∠100×10", "∠100×12", "∠100×14", "∠100×16", "∠110×7", "∠110×8", "∠110×10", "∠110×12",
            "∠110×14", "∠125×8", "∠125×10", "∠125×12", "∠125×14", "∠125×16", "∠140×10", "∠140×12",
            "∠140×14", "∠140×16", "∠150×8", "∠150×10", "∠150×12", "∠150×14", "∠150×15", "∠150×16",
            "∠160×10", "∠160×12", "∠160×14", "∠160×16", "∠180×12", "∠180×14", "∠180×16", "∠180×18",
            "∠200×14", "∠200×16", "∠200×18", "∠200×20", "∠200×24", "∠220×16", "∠220×18", "∠220×20",
            "∠220×22", "∠220×24", "∠220×26", "∠250×18", "∠250×20", "∠250×22", "∠250×24", "∠250×26",
            "∠250×28", "∠250×30", "∠250×32", "∠250×35",
        ],
    ),
];

/// Parametric (Civil NX *User*) steel / solid shapes.  Dimensions in m.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum UserShape {
    SolidRect { b: f64, h: f64 },
    SolidCircle { d: f64 },
    Pipe { d: f64, t: f64 },
    /// Rectangular box: width, height, web and flange thickness.
    Box { b: f64, h: f64, tw: f64, tf: f64 },
    /// Doubly-symmetric I / H.
    I { h: f64, b: f64, tw: f64, tf: f64 },
    Channel { h: f64, b: f64, tw: f64, tf: f64 },
    /// Angle with legs h (vertical) and b (horizontal), thickness t.
    Angle { h: f64, b: f64, t: f64 },
    /// T: overall height, flange width, web and flange thickness.
    Tee { h: f64, b: f64, tw: f64, tf: f64 },
}

impl UserShape {
    pub const KINDS: [&'static str; 8] = [
        "Solid Rectangle",
        "Solid Round",
        "Pipe",
        "Box",
        "I-Section (H)",
        "Channel",
        "Angle",
        "T-Section",
    ];

    /// Default shape of kind index `k` (see [`UserShape::KINDS`]).
    pub fn default_of(k: usize) -> UserShape {
        match k {
            0 => UserShape::SolidRect { b: 0.3, h: 0.5 },
            1 => UserShape::SolidCircle { d: 0.5 },
            2 => UserShape::Pipe { d: 0.3, t: 0.01 },
            3 => UserShape::Box { b: 0.3, h: 0.4, tw: 0.012, tf: 0.016 },
            4 => UserShape::I { h: 0.4, b: 0.2, tw: 0.008, tf: 0.013 },
            5 => UserShape::Channel { h: 0.2, b: 0.075, tw: 0.007, tf: 0.011 },
            6 => UserShape::Angle { h: 0.1, b: 0.1, t: 0.01 },
            _ => UserShape::Tee { h: 0.2, b: 0.2, tw: 0.008, tf: 0.012 },
        }
    }

    pub fn kind_index(&self) -> usize {
        match self {
            UserShape::SolidRect { .. } => 0,
            UserShape::SolidCircle { .. } => 1,
            UserShape::Pipe { .. } => 2,
            UserShape::Box { .. } => 3,
            UserShape::I { .. } => 4,
            UserShape::Channel { .. } => 5,
            UserShape::Angle { .. } => 6,
            UserShape::Tee { .. } => 7,
        }
    }

    /// Named dimensions (label, value) for editing; same order as
    /// [`UserShape::set_dims`].
    pub fn dims(&self) -> Vec<(&'static str, f64)> {
        match *self {
            UserShape::SolidRect { b, h } => vec![("B", b), ("H", h)],
            UserShape::SolidCircle { d } => vec![("D", d)],
            UserShape::Pipe { d, t } => vec![("D", d), ("tw", t)],
            UserShape::Box { b, h, tw, tf } => vec![("B", b), ("H", h), ("tw", tw), ("tf", tf)],
            UserShape::I { h, b, tw, tf }
            | UserShape::Channel { h, b, tw, tf }
            | UserShape::Tee { h, b, tw, tf } => vec![("H", h), ("B", b), ("tw", tw), ("tf", tf)],
            UserShape::Angle { h, b, t } => vec![("H", h), ("B", b), ("t", t)],
        }
    }

    /// Replace the dimensions in [`UserShape::dims`] order.
    pub fn set_dims(&mut self, v: &[f64]) {
        let g = |i: usize| v.get(i).copied().unwrap_or(0.0);
        *self = match self {
            UserShape::SolidRect { .. } => UserShape::SolidRect { b: g(0), h: g(1) },
            UserShape::SolidCircle { .. } => UserShape::SolidCircle { d: g(0) },
            UserShape::Pipe { .. } => UserShape::Pipe { d: g(0), t: g(1) },
            UserShape::Box { .. } => UserShape::Box { b: g(0), h: g(1), tw: g(2), tf: g(3) },
            UserShape::I { .. } => UserShape::I { h: g(0), b: g(1), tw: g(2), tf: g(3) },
            UserShape::Channel { .. } => UserShape::Channel { h: g(0), b: g(1), tw: g(2), tf: g(3) },
            UserShape::Tee { .. } => UserShape::Tee { h: g(0), b: g(1), tw: g(2), tf: g(3) },
            UserShape::Angle { .. } => UserShape::Angle { h: g(0), b: g(1), t: g(2) },
        };
    }
}

/// Civil NX *Value* section: properties typed in directly.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ValueSection {
    pub area: f64,
    pub iy: f64,
    pub iz: f64,
    pub j: f64,
    /// Overall depth / width, for drawing a placeholder outline only.
    pub depth: f64,
    pub width: f64,
}

impl Default for ValueSection {
    fn default() -> Self {
        ValueSection {
            area: 0.01,
            iy: 1.0e-4,
            iz: 5.0e-5,
            j: 2.0e-5,
            depth: 0.3,
            width: 0.2,
        }
    }
}

/// PSC (prestressed concrete) section types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PscKind {
    /// Single-cell box (PSC-1Cell).
    OneCell,
    /// Two-cell box (PSC-2Cell).
    TwoCell,
    /// n-cell box (PSC-nCell).
    NCell,
    /// T girder (PSC-T).
    T,
    /// I girder (PSC-I).
    I,
}

impl PscKind {
    pub const ALL: [PscKind; 5] = [PscKind::OneCell, PscKind::TwoCell, PscKind::NCell, PscKind::T, PscKind::I];

    pub const fn label(self) -> &'static str {
        match self {
            PscKind::OneCell => "PSC-1Cell",
            PscKind::TwoCell => "PSC-2Cell",
            PscKind::NCell => "PSC-nCell",
            PscKind::T => "PSC-T",
            PscKind::I => "PSC-I",
        }
    }
}

/// Parametric PSC section (m).  Box types use every field; T / I use the
/// subset documented per field.  The section is symmetric about its
/// vertical axis.
///
/// ```text
///  |<------------------ b_top ------------------>|
///  +---------------------------------------------+  -
///  |cant. tip t_cant       top slab t_top        |  |
///   \_______      ________________     _______/     |
///           |    |  cell (haunch) |   |             h
///           |    |________________|   |             |
///           |_________________________|  t_bot      |
///           |<------- b_bot -------->|              -
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PscParams {
    pub kind: PscKind,
    /// Number of cells (box types; forced to 1 / 2 for 1Cell / 2Cell).
    pub cells: u32,
    /// Overall depth.
    pub h: f64,
    /// Top-flange (deck) width.
    pub b_top: f64,
    /// Bottom width (box: bottom slab; I: bottom flange; T: unused).
    pub b_bot: f64,
    /// Top slab / top flange thickness.
    pub t_top: f64,
    /// Bottom slab / bottom flange thickness (T: unused).
    pub t_bot: f64,
    /// Web thickness (every web).
    pub t_web: f64,
    /// Cantilever tip thickness (box only; `≤ t_top`, root = `t_top`).
    pub t_cant: f64,
    /// 45° haunch size at the cell's top corners (box only, 0 = none).
    pub haunch: f64,
}

impl PscParams {
    /// Representative defaults per type (a 3 m deep highway box etc.).
    pub fn default_of(kind: PscKind) -> PscParams {
        match kind {
            PscKind::OneCell | PscKind::TwoCell | PscKind::NCell => PscParams {
                kind,
                cells: match kind {
                    PscKind::TwoCell => 2,
                    PscKind::NCell => 3,
                    _ => 1,
                },
                h: 2.5,
                b_top: if kind == PscKind::OneCell { 12.0 } else { 16.0 },
                b_bot: if kind == PscKind::OneCell { 6.5 } else { 11.0 },
                t_top: 0.28,
                t_bot: 0.25,
                t_web: 0.45,
                t_cant: 0.2,
                haunch: 0.3,
            },
            PscKind::T => PscParams {
                kind,
                cells: 0,
                h: 1.8,
                b_top: 2.4,
                b_bot: 0.0,
                t_top: 0.2,
                t_bot: 0.0,
                t_web: 0.2,
                t_cant: 0.0,
                haunch: 0.0,
            },
            PscKind::I => PscParams {
                kind,
                cells: 0,
                h: 1.6,
                b_top: 0.8,
                b_bot: 0.6,
                t_top: 0.18,
                t_bot: 0.22,
                t_web: 0.2,
                t_cant: 0.0,
                haunch: 0.0,
            },
        }
    }

    fn n_cells(&self) -> u32 {
        match self.kind {
            PscKind::OneCell => 1,
            PscKind::TwoCell => 2,
            PscKind::NCell => self.cells.max(1),
            _ => 0,
        }
    }

    fn validate(&self) -> Result<(), String> {
        let pos = |l: &str, v: f64| {
            if v.is_finite() && v > 0.0 {
                Ok(())
            } else {
                Err(trf!("{l} must be positive", "{l} 必须为正值"))
            }
        };
        pos("H", self.h)?;
        pos("B top", self.b_top)?;
        pos("t top", self.t_top)?;
        pos("t web", self.t_web)?;
        match self.kind {
            PscKind::OneCell | PscKind::TwoCell | PscKind::NCell => {
                pos("B bottom", self.b_bot)?;
                pos("t bottom", self.t_bot)?;
                pos("t cantilever", self.t_cant)?;
                if self.b_bot > self.b_top {
                    return Err("bottom width exceeds the deck width".into());
                }
                if self.t_cant > self.t_top {
                    return Err("cantilever tip thicker than the top slab".into());
                }
                if self.t_top + self.t_bot >= self.h {
                    return Err("slabs leave no cell height".into());
                }
                let n = self.n_cells() as f64;
                let clear = (self.b_bot - (n + 1.0) * self.t_web) / n;
                if clear <= 0.0 {
                    return Err("webs leave no cell width".into());
                }
                if self.haunch < 0.0 || 2.0 * self.haunch >= clear.min(self.h - self.t_top - self.t_bot) {
                    return Err("haunch too large for the cell".into());
                }
                if self.cells > 20 {
                    return Err("at most 20 cells".into());
                }
            }
            PscKind::T => {
                if self.t_web > self.b_top || self.t_top >= self.h {
                    return Err("web wider than the flange or flange deeper than H".into());
                }
            }
            PscKind::I => {
                pos("B bottom", self.b_bot)?;
                pos("t bottom", self.t_bot)?;
                if self.t_web > self.b_top.min(self.b_bot) || self.t_top + self.t_bot >= self.h {
                    return Err("inconsistent I-girder dimensions".into());
                }
            }
        }
        Ok(())
    }

    /// Named dimensions for the editor (label, value).
    pub fn dims(&self) -> Vec<(&'static str, f64)> {
        match self.kind {
            PscKind::T => vec![("H", self.h), ("B top", self.b_top), ("t top", self.t_top), ("t web", self.t_web)],
            PscKind::I => vec![
                ("H", self.h),
                ("B top", self.b_top),
                ("t top", self.t_top),
                ("B bottom", self.b_bot),
                ("t bottom", self.t_bot),
                ("t web", self.t_web),
            ],
            _ => vec![
                ("H", self.h),
                ("B top", self.b_top),
                ("B bottom", self.b_bot),
                ("t top", self.t_top),
                ("t bottom", self.t_bot),
                ("t web", self.t_web),
                ("t cantilever", self.t_cant),
                ("haunch", self.haunch),
            ],
        }
    }

    /// Replace the dimensions in [`PscParams::dims`] order.
    pub fn set_dims(&mut self, v: &[f64]) {
        let g = |i: usize| v.get(i).copied().unwrap_or(0.0);
        match self.kind {
            PscKind::T => {
                self.h = g(0);
                self.b_top = g(1);
                self.t_top = g(2);
                self.t_web = g(3);
            }
            PscKind::I => {
                self.h = g(0);
                self.b_top = g(1);
                self.t_top = g(2);
                self.b_bot = g(3);
                self.t_bot = g(4);
                self.t_web = g(5);
            }
            _ => {
                self.h = g(0);
                self.b_top = g(1);
                self.b_bot = g(2);
                self.t_top = g(3);
                self.t_bot = g(4);
                self.t_web = g(5);
                self.t_cant = g(6);
                self.haunch = g(7);
            }
        }
    }
}

/// Moment-of-inertia variation along a tapered member (Civil NX: Linear /
/// Parabolic / Cubic for Iyy and Izz).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Variation {
    #[default]
    Linear,
    Parabolic,
    Cubic,
}

impl Variation {
    pub const ALL: [Variation; 3] = [Variation::Linear, Variation::Parabolic, Variation::Cubic];

    pub const fn label(self) -> &'static str {
        match self {
            Variation::Linear => "Linear",
            Variation::Parabolic => "Parabolic",
            Variation::Cubic => "Cubic",
        }
    }

    pub const fn order(self) -> i32 {
        match self {
            Variation::Linear => 1,
            Variation::Parabolic => 2,
            Variation::Cubic => 3,
        }
    }

    /// `I(x) = (Ii^(1/n) + (Ij^(1/n) − Ii^(1/n))·x)^n`, `x ∈ [0, 1]`.
    pub fn interpolate(self, ii: f64, ij: f64, x: f64) -> f64 {
        let n = self.order() as f64;
        let (a, b) = (ii.powf(1.0 / n), ij.powf(1.0 / n));
        (a + (b - a) * x).powf(n)
    }
}

/// A section's shape definition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum SectionShape {
    /// Standard steel shape from the crate tables.
    Db { family: DbFamily, designation: String },
    User(UserShape),
    Value(ValueSection),
    Psc(PscParams),
    /// Tapered: i- and j-end shapes (same kind) with Iy / Iz variation.
    Tapered {
        i: Box<SectionShape>,
        j: Box<SectionShape>,
        y_var: Variation,
        z_var: Variation,
    },
}

impl SectionShape {
    /// Civil NX section-type column (`"DB"`, `"User"`, …).
    pub fn type_label(&self) -> &'static str {
        match self {
            SectionShape::Db { .. } => "DB",
            SectionShape::User(_) => "User",
            SectionShape::Value(_) => "Value",
            SectionShape::Psc(_) => "PSC",
            SectionShape::Tapered { .. } => "Tapered",
        }
    }

    /// Shape column (`"H"`, `"Box"`, `"PSC-1Cell"`, …).
    pub fn shape_label(&self) -> String {
        match self {
            SectionShape::Db { designation, .. } => designation.clone(),
            SectionShape::User(u) => UserShape::KINDS[u.kind_index()].to_string(),
            SectionShape::Value(_) => "Value".into(),
            SectionShape::Psc(p) => p.kind.label().into(),
            SectionShape::Tapered { i, .. } => format!("Tapered {}", i.shape_label()),
        }
    }
}

/// How the torsion constant `J` was obtained.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum JMethod {
    /// Exact closed form (circle, tube).
    Exact,
    /// Thin / thick-walled estimate (Roark rectangles, Bredt–Batho cells).
    #[default]
    Estimate,
    /// Crate warping FEM (*Refine J*).
    Fem,
    /// Typed in (Value section).
    User,
    /// Equivalent prismatic value of a tapered section.
    Tapered,
}

impl JMethod {
    pub const fn label(self) -> &'static str {
        match self {
            JMethod::Exact => "exact",
            JMethod::Estimate => "estimate",
            JMethod::Fem => "FEM",
            JMethod::User => "user",
            JMethod::Tapered => "i-end (tapered)",
        }
    }
}

/// Computed properties of a section (SI, member axes).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct SectionValues {
    pub area: f64,
    /// Strong-axis second moment (member Iy = crate Ixx).
    pub iy: f64,
    /// Weak-axis second moment (member Iz = crate Iyy).
    pub iz: f64,
    pub j: f64,
    pub j_method: JMethod,
    /// Centroid measured from the top-left of the bounding box (m).
    pub cy: f64,
    pub cz: f64,
    pub depth: f64,
    pub width: f64,
}

/// A section (one row of the Civil NX *Section* table).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SectionProp {
    pub id: SectionId,
    pub name: String,
    pub shape: SectionShape,
    /// Cached computed values (recomputed on every edit; `J` may have been
    /// refined by the FEM, which is kept until the shape changes).
    pub values: SectionValues,
}

impl SectionProp {
    /// Build a section and compute its values.
    pub fn new(id: SectionId, name: &str, shape: SectionShape) -> Result<Self, String> {
        let values = compute(&shape)?;
        Ok(SectionProp {
            id,
            name: name.into(),
            shape,
            values,
        })
    }
}

// ── Geometry ────────────────────────────────────────────────────────────

fn poly(pts: &[(f64, f64)]) -> Polygon {
    Polygon::new(pts.iter().map(|&(x, y)| Point::new(x, y)).collect())
}

fn require(cond: bool, msg: &str) -> Result<(), String> {
    if cond { Ok(()) } else { Err(msg.to_string()) }
}

fn positive(vals: &[(&str, f64)]) -> Result<(), String> {
    for (l, v) in vals {
        if !v.is_finite() || *v <= 0.0 {
            return Err(trf!("{l} must be positive", "{l} 必须为正值"));
        }
    }
    Ok(())
}

/// Crate geometry of a DB shape.
pub fn db_section(family: DbFamily, designation: &str) -> Result<Section, String> {
    let d = designation.trim();
    let missing = || format!("'{d}' is not in the section database");
    Ok(match family {
        DbFamily::EnI | DbFamily::UkI | DbFamily::GbI | DbFamily::GbH => {
            ISection::from_designation(d).ok_or_else(missing)?.build()
        }
        DbFamily::EnChannel | DbFamily::GbChannel => {
            ChannelSection::from_designation(d).ok_or_else(missing)?.build()
        }
        DbFamily::Angle | DbFamily::GbAngle => AngleSection::from_designation(d).ok_or_else(missing)?.build(),
    })
}

/// Crate geometry of a parametric user shape (validated first: the crate
/// constructors panic on bad input).
pub fn user_section(u: &UserShape) -> Result<Section, String> {
    Ok(match *u {
        UserShape::SolidRect { b, h } => {
            positive(&[("B", b), ("H", h)])?;
            RectangularSection::new(b, h).build()
        }
        UserShape::SolidCircle { d } => {
            positive(&[("D", d)])?;
            CircularSection::new(d / 2.0).build()
        }
        UserShape::Pipe { d, t } => {
            positive(&[("D", d), ("t", t)])?;
            require(2.0 * t < d, "wall thickness must be less than D/2")?;
            CircularHollowSection::new(d / 2.0, d / 2.0 - t).build()
        }
        UserShape::Box { b, h, tw, tf } => {
            positive(&[("B", b), ("H", h), ("tw", tw), ("tf", tf)])?;
            require(2.0 * tw < b && 2.0 * tf < h, "walls leave no hollow")?;
            if (tw - tf).abs() < 1e-12 {
                RectangularHollowSection::new(b, h, tw, 0.0, 0.0).build()
            } else {
                let (x, y) = (b / 2.0, h / 2.0);
                Section::new(
                    poly(&[(-x, -y), (x, -y), (x, y), (-x, y)]),
                    vec![poly(&[(-x + tw, -y + tf), (x - tw, -y + tf), (x - tw, y - tf), (-x + tw, y - tf)])],
                )
            }
        }
        UserShape::I { h, b, tw, tf } => {
            positive(&[("H", h), ("B", b), ("tw", tw), ("tf", tf)])?;
            require(tw < b && 2.0 * tf < h, "inconsistent I dimensions")?;
            ISection::new(h, b, tw, tf, 0.0).build()
        }
        UserShape::Channel { h, b, tw, tf } => {
            positive(&[("H", h), ("B", b), ("tw", tw), ("tf", tf)])?;
            require(tw < b && 2.0 * tf < h, "inconsistent channel dimensions")?;
            ChannelSection::new(h, b, tw, tf, 0.0, 0.0).build()
        }
        UserShape::Angle { h, b, t } => {
            positive(&[("H", h), ("B", b), ("t", t)])?;
            require(t < h && t < b, "thickness must be less than the legs")?;
            AngleSection::new(h, b, t, 0.0, 0.0).build()
        }
        UserShape::Tee { h, b, tw, tf } => {
            positive(&[("H", h), ("B", b), ("tw", tw), ("tf", tf)])?;
            require(tw < b && tf < h, "inconsistent T dimensions")?;
            TeeSection::new(h, b, tw, tf, 0.0).build()
        }
    })
}

/// Crate geometry of a PSC section (top of deck at y = 0, axis x = 0).
pub fn psc_section(p: &PscParams) -> Result<Section, String> {
    p.validate()?;
    let (h, bt, bb) = (p.h, p.b_top / 2.0, p.b_bot / 2.0);
    match p.kind {
        PscKind::T => {
            let w = p.t_web / 2.0;
            Ok(Section::new(
                poly(&[(-bt, 0.0), (bt, 0.0), (bt, -p.t_top), (w, -p.t_top), (w, -h), (-w, -h), (-w, -p.t_top), (-bt, -p.t_top)]),
                vec![],
            ))
        }
        PscKind::I => {
            let w = p.t_web / 2.0;
            let yb = -h + p.t_bot;
            Ok(Section::new(
                poly(&[
                    (-bt, 0.0), (bt, 0.0), (bt, -p.t_top), (w, -p.t_top), (w, yb), (bb, yb), (bb, -h),
                    (-bb, -h), (-bb, yb), (-w, yb), (-w, -p.t_top), (-bt, -p.t_top),
                ]),
                vec![],
            ))
        }
        _ => {
            let outer = poly(&[
                (-bt, 0.0), (bt, 0.0), (bt, -p.t_cant), (bb, -p.t_top), (bb, -h), (-bb, -h), (-bb, -p.t_top), (-bt, -p.t_cant),
            ]);
            let n = p.n_cells();
            let clear = (p.b_bot - (n as f64 + 1.0) * p.t_web) / n as f64;
            let (yt, yb) = (-p.t_top, -h + p.t_bot);
            let c = p.haunch;
            let mut holes = Vec::new();
            for k in 0..n {
                let x0 = -bb + p.t_web + k as f64 * (clear + p.t_web);
                let x1 = x0 + clear;
                holes.push(if c > 0.0 {
                    poly(&[(x0, yb), (x1, yb), (x1, yt - c), (x1 - c, yt), (x0 + c, yt), (x0, yt - c)])
                } else {
                    poly(&[(x0, yb), (x1, yb), (x1, yt), (x0, yt)])
                });
            }
            Ok(Section::new(outer, holes))
        }
    }
}

/// Crate geometry of a non-tapered, non-value shape (`None` for Value).
pub fn shape_section(shape: &SectionShape) -> Result<Option<Section>, String> {
    Ok(match shape {
        SectionShape::Db { family, designation } => Some(db_section(*family, designation)?),
        SectionShape::User(u) => Some(user_section(u)?),
        SectionShape::Psc(p) => Some(psc_section(p)?),
        SectionShape::Value(_) => None,
        SectionShape::Tapered { i, .. } => shape_section(i)?,
    })
}

/// Preview loops (outer first, then holes) in metres.  A Value section is
/// drawn as its depth × width box.
pub fn preview_loops(shape: &SectionShape) -> Vec<Vec<[f64; 2]>> {
    match shape {
        SectionShape::Value(v) => {
            let (x, y) = (v.width / 2.0, v.depth / 2.0);
            vec![vec![[-x, -y], [x, -y], [x, y], [-x, y]]]
        }
        _ => shape_section(shape)
            .ok()
            .flatten()
            .map(|s| crate::section_def::outline(&s))
            .unwrap_or_default(),
    }
}

// ── Torsion estimate ────────────────────────────────────────────────────

/// Roark: `J = a b³ [1/3 − 0.21 (b/a)(1 − b⁴ / 12a⁴)]`, `a ≥ b`.
pub fn j_rect(p: f64, q: f64) -> f64 {
    let (a, b) = if p >= q { (p, q) } else { (q, p) };
    if a <= 0.0 || b <= 0.0 {
        return 0.0;
    }
    a * b.powi(3) * (1.0 / 3.0 - 0.21 * (b / a) * (1.0 - b.powi(4) / (12.0 * a.powi(4))))
}

/// Bredt–Batho torsion constant of `n` equal cells side by side, on the
/// wall mid-lines: `hm` cell height, `wm` cell width (web centre to web
/// centre), slab thicknesses `t_top`/`t_bot`, web `t_web`.
///
/// Unit twist and unit G: for cell i, `q_i·δ_ii − q_{i−1}·δ_w − q_{i+1}·δ_w = 2 A`,
/// `δ_ii = wm/t_top + wm/t_bot + 2·hm/t_web`, `δ_w = hm/t_web`;
/// `J = 2 Σ q_i A`.
pub fn j_multicell(n: usize, hm: f64, wm: f64, t_top: f64, t_bot: f64, t_web: f64) -> f64 {
    if n == 0 {
        return 0.0;
    }
    let a = hm * wm;
    let dii = wm / t_top + wm / t_bot + 2.0 * hm / t_web;
    let dw = hm / t_web;
    // Tridiagonal solve (Thomas): -dw q_{i-1} + dii q_i - dw q_{i+1} = 2A.
    let mut c = vec![0.0; n];
    let mut d = vec![0.0; n];
    for i in 0..n {
        let (bi, ai, ci) = (dii, if i > 0 { -dw } else { 0.0 }, if i + 1 < n { -dw } else { 0.0 });
        let denom = bi - ai * if i > 0 { c[i - 1] } else { 0.0 };
        c[i] = ci / denom;
        d[i] = (2.0 * a - ai * if i > 0 { d[i - 1] } else { 0.0 }) / denom;
    }
    let mut q = vec![0.0; n];
    for i in (0..n).rev() {
        q[i] = d[i] - if i + 1 < n { c[i] * q[i + 1] } else { 0.0 };
    }
    2.0 * a * q.iter().sum::<f64>()
}

/// Torsion constant estimate for a shape (`None` → no estimate).
fn j_estimate(shape: &SectionShape) -> Option<(f64, JMethod)> {
    use std::f64::consts::PI;
    let open_i = |h: f64, b: f64, tw: f64, tf: f64| 2.0 * j_rect(b, tf) + j_rect(h - 2.0 * tf, tw);
    match shape {
        SectionShape::User(u) => Some(match *u {
            UserShape::SolidRect { b, h } => (j_rect(b, h), JMethod::Estimate),
            UserShape::SolidCircle { d } => (PI * d.powi(4) / 32.0, JMethod::Exact),
            UserShape::Pipe { d, t } => (PI * (d.powi(4) - (d - 2.0 * t).powi(4)) / 32.0, JMethod::Exact),
            UserShape::Box { b, h, tw, tf } => (j_multicell(1, h - tf, b - tw, tf, tf, tw), JMethod::Estimate),
            UserShape::I { h, b, tw, tf } => (open_i(h, b, tw, tf), JMethod::Estimate),
            UserShape::Channel { h, b, tw, tf } => (2.0 * j_rect(b, tf) + j_rect(h - 2.0 * tf, tw), JMethod::Estimate),
            UserShape::Angle { h, b, t } => (j_rect(h, t) + j_rect(b - t, t), JMethod::Estimate),
            UserShape::Tee { h, b, tw, tf } => (j_rect(b, tf) + j_rect(h - tf, tw), JMethod::Estimate),
        }),
        SectionShape::Db { family, designation } => {
            let d = designation.as_str();
            match family {
                DbFamily::EnI | DbFamily::UkI | DbFamily::GbI | DbFamily::GbH => {
                    let s = ISection::from_designation(d)?;
                    Some((open_i(s.height, s.flange_width, s.web_thickness, s.flange_thickness), JMethod::Estimate))
                }
                DbFamily::EnChannel | DbFamily::GbChannel => {
                    let s = ChannelSection::from_designation(d)?;
                    Some((open_i(s.height, s.flange_width, s.web_thickness, s.flange_thickness), JMethod::Estimate))
                }
                DbFamily::Angle | DbFamily::GbAngle => {
                    let s = AngleSection::from_designation(d)?;
                    Some((j_rect(s.leg_a, s.thickness) + j_rect(s.leg_b - s.thickness, s.thickness), JMethod::Estimate))
                }
            }
        }
        SectionShape::Psc(p) => Some(match p.kind {
            PscKind::T => (j_rect(p.b_top, p.t_top) + j_rect(p.h - p.t_top, p.t_web), JMethod::Estimate),
            PscKind::I => (
                j_rect(p.b_top, p.t_top) + j_rect(p.b_bot, p.t_bot) + j_rect(p.h - p.t_top - p.t_bot, p.t_web),
                JMethod::Estimate,
            ),
            _ => {
                let n = p.n_cells() as usize;
                let hm = p.h - p.t_top / 2.0 - p.t_bot / 2.0;
                let wm = (p.b_bot - p.t_web) / n as f64;
                let cells = j_multicell(n, hm, wm, p.t_top, p.t_bot, p.t_web);
                // Open cantilevers (mean thickness) add Σ b t³ / 3.
                let cant = (p.b_top - p.b_bot) / 2.0;
                let tm = (p.t_top + p.t_cant) / 2.0;
                (cells + 2.0 * j_rect(cant, tm), JMethod::Estimate)
            }
        }),
        SectionShape::Value(_) | SectionShape::Tapered { .. } => None,
    }
}

// ── Computation ─────────────────────────────────────────────────────────

/// Integrate a crate section (A, Iy, Iz, centroid, bounding box).
fn integrate(section: &Section) -> Result<SectionValues, String> {
    let area = section.area();
    if !area.is_finite() || area <= 0.0 {
        return Err(trf!("section has non-positive area ({area:.3e} m²)", "截面面积非正（{area:.3e} m²）"));
    }
    let g = SectionProperties::from_section(section);
    let c = section
        .try_centroid()
        .ok_or_else(|| "cannot locate the centroid".to_string())?;
    let (xmin, xmax, ymin, ymax) = section.bounds();
    Ok(SectionValues {
        area: g.area,
        iy: g.ix,
        iz: g.iy,
        j: 0.0,
        j_method: JMethod::Estimate,
        cy: c.x - xmin,
        cz: ymax - c.y,
        depth: ymax - ymin,
        width: xmax - xmin,
    })
}

/// Compute the values of a shape (fast: polygon integration + J estimate).
pub fn compute(shape: &SectionShape) -> Result<SectionValues, String> {
    match shape {
        SectionShape::Value(v) => {
            positive(&[("A", v.area), ("Iy", v.iy), ("Iz", v.iz), ("J", v.j)])?;
            Ok(SectionValues {
                area: v.area,
                iy: v.iy,
                iz: v.iz,
                j: v.j,
                j_method: JMethod::User,
                cy: v.width / 2.0,
                cz: v.depth / 2.0,
                depth: v.depth,
                width: v.width,
            })
        }
        SectionShape::Tapered { i, j, y_var, z_var } => {
            if std::mem::discriminant(&**i) != std::mem::discriminant(&**j)
                || matches!(**i, SectionShape::Tapered { .. })
            {
                return Err("i and j sections of a tapered section must be the same (non-tapered) type".into());
            }
            // The solver has a real non-prismatic element (P4): the section
            // row carries the i-end values; `EditModel::member_taper` adds the
            // j end and the Iy / Iz variation for the analysis.
            let vi = compute(i)?;
            compute(j)?;
            let _ = (y_var, z_var);
            Ok(SectionValues { j_method: JMethod::Tapered, ..vi })
        }
        _ => {
            let section = shape_section(shape)?.ok_or("no geometry")?;
            let mut v = integrate(&section)?;
            let (j, m) = j_estimate(shape).ok_or("no torsion estimate")?;
            if !j.is_finite() || j <= 0.0 {
                return Err("torsion estimate failed".into());
            }
            v.j = j;
            v.j_method = m;
            Ok(v)
        }
    }
}

/// Slow, exact-in-the-limit torsion constant by the crate's warping FEM.
/// Seconds to minutes; the GUI runs it on a worker thread.
pub fn refine_j_fem(shape: &SectionShape, nu: f64) -> Result<f64, String> {
    let section = match shape {
        SectionShape::Value(_) | SectionShape::Tapered { .. } => {
            return Err("Refine J needs a geometric (non-tapered) section".into());
        }
        _ => shape_section(shape)?.ok_or("no geometry")?,
    };
    WarpingProperties::try_from_section(&section, nu)
        .map(|w| w.j)
        .map_err(|e| trf!("warping FEM failed: {e}", "翘曲有限元计算失败：{e}"))
}

// ── Tapered section group ───────────────────────────────────────────────

/// A Civil NX *Tapered Section Group*: a chain of elements whose section
/// varies from `i` to `j` with `d(t) = d_i + (d_j − d_i)·t^exponent`,
/// optionally symmetric about mid-chain (haunches at both ends).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TaperedGroup {
    pub name: String,
    /// Elements in chain order.
    pub members: Vec<u32>,
    /// i-end and j-end shapes (same kind; User I / Box or PSC).
    pub i: SectionShape,
    pub j: SectionShape,
    pub exponent: f64,
    pub symmetric: bool,
    /// Generated tapered sections, one per element.
    pub sections: Vec<SectionId>,
}

/// Interpolate every dimension of two same-kind shapes at `t ∈ [0, 1]`.
pub fn interpolate_shape(i: &SectionShape, j: &SectionShape, t: f64) -> Result<SectionShape, String> {
    let mix = |a: &[(&str, f64)], b: &[(&str, f64)]| -> Vec<f64> {
        a.iter().zip(b).map(|((_, x), (_, y))| x + (y - x) * t).collect()
    };
    match (i, j) {
        (SectionShape::User(a), SectionShape::User(b)) if a.kind_index() == b.kind_index() => {
            let mut s = a.clone();
            s.set_dims(&mix(&a.dims(), &b.dims()));
            Ok(SectionShape::User(s))
        }
        (SectionShape::Psc(a), SectionShape::Psc(b)) if a.kind == b.kind && a.cells == b.cells => {
            let mut s = a.clone();
            s.set_dims(&mix(&a.dims(), &b.dims()));
            Ok(SectionShape::Psc(s))
        }
        (SectionShape::Value(a), SectionShape::Value(b)) => Ok(SectionShape::Value(ValueSection {
            area: a.area + (b.area - a.area) * t,
            iy: a.iy + (b.iy - a.iy) * t,
            iz: a.iz + (b.iz - a.iz) * t,
            j: a.j + (b.j - a.j) * t,
            depth: a.depth + (b.depth - a.depth) * t,
            width: a.width + (b.width - a.width) * t,
        })),
        _ => Err("i and j shapes must be the same User / PSC / Value kind".into()),
    }
}

/// Chain parameter of each element end for a group of `lengths`, mapped
/// by the exponent / symmetry: returns `n + 1` values in `[0, 1]`.
pub fn group_parameters(lengths: &[f64], exponent: f64, symmetric: bool) -> Vec<f64> {
    let total: f64 = lengths.iter().sum();
    let mut s = vec![0.0];
    let mut acc = 0.0;
    for l in lengths {
        acc += l;
        s.push(if total > 0.0 { acc / total } else { 0.0 });
    }
    s.into_iter()
        .map(|u| {
            // Symmetric: i-shape at both ends, j-shape at mid-chain.
            let u = if symmetric { 1.0 - (2.0 * u - 1.0).abs() } else { u };
            u.clamp(0.0, 1.0).powf(exponent.max(1e-6))
        })
        .collect()
}

// ── Tests ───────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, rel: f64) -> bool {
        (a - b).abs() <= rel * a.abs().max(b.abs())
    }

    #[test]
    fn material_db_lookups() {
        let q = material_db_lookup("GB 50017-2017", "Q355").unwrap();
        assert_eq!(q.e, 206.0e9);
        assert_eq!(q.strength, 355.0e6);
        let c50 = material_db_lookup("JTG 3362-2018", "c50").unwrap();
        assert!(close(c50.e, 3.45e10, 1e-12));
        assert!(close(c50.g(), 0.4 * 3.45e10, 1e-12));
        assert_eq!(c50.quality, DbQuality::Verified);
        let s355 = material_db_lookup("EN 1993-1-1", "S355").unwrap();
        assert!(close(s355.g(), 210e9 / 2.6, 1e-12));
        assert!(material_db_lookup("EN 1993-1-1", "S999").is_none());
        assert_eq!(
            material_standards(MaterialType::Concrete),
            vec!["JTG 3362-2018", "GB 50010-2010", "EN 1992-1-1"]
        );
        assert_eq!(material_grades("JTG 3362-2018").len(), 12);
        for r in MATERIAL_DB {
            MaterialProp::from_db(MaterialId(1), r).validate().unwrap();
        }
    }

    #[test]
    fn every_db_designation_resolves() {
        for (family, list) in DB_SHAPES {
            for d in *list {
                let s = SectionShape::Db { family: *family, designation: d.to_string() };
                let v = compute(&s).unwrap_or_else(|e| panic!("{d}: {e}"));
                assert!(v.area > 0.0 && v.iy > 0.0 && v.iz > 0.0 && v.j > 0.0, "{d}");
            }
        }
    }

    #[test]
    fn db_ipe300_matches_crate_and_published_area() {
        let v = compute(&SectionShape::Db { family: DbFamily::EnI, designation: "IPE300".into() }).unwrap();
        let crate_p = SectionProperties::from_section(&ISection::from_designation("IPE300").unwrap().build());
        assert!(close(v.area, crate_p.area, 1e-12));
        assert!(close(v.iy, crate_p.ix, 1e-12));
        // Published EN value A = 53.81 cm², Iy = 8356 cm⁴ (fillets included).
        assert!(close(v.area, 53.81e-4, 0.01), "A = {}", v.area);
        assert!(close(v.iy, 8356e-8, 0.01), "Iy = {}", v.iy);
    }

    #[test]
    fn gb_i20a_matches_gb706_table_a1() {
        // GB/T 706-2016 Table A.1: I20a A = 35.55 cm², Ix = 2370 cm⁴,
        // Iy = 158 cm⁴ (1:6 tapered flanges, r = 9, r1 = 4.5 mm).
        for key in ["I20a", "I200A"] {
            let v = compute(&SectionShape::Db { family: DbFamily::GbI, designation: key.into() }).unwrap();
            assert!(close(v.area, 35.55e-4, 0.01), "{key} A = {}", v.area);
            assert!(close(v.iy, 2370e-8, 0.015), "{key} Iy = {}", v.iy);
            assert!(close(v.iz, 158e-8, 0.02), "{key} Iz = {}", v.iz);
        }
        assert_eq!(DbFamily::GbI.quality(), DbQuality::Verified);
        assert_eq!(DbFamily::GbChannel.quality(), DbQuality::Verified);
        assert_eq!(DbFamily::GbH.quality(), DbQuality::Verified);
        // Non-standard legacy keys stay resolvable but are reported.
        assert!(!section_properties::section_library::gb_steel::is_gb_standard_designation("I600A"));
    }

    #[test]
    fn gb50010_and_jtg_d64_rows() {
        let c30 = material_db_lookup("GB 50010-2010", "C30").unwrap();
        assert!(close(c30.e, 3.0e10, 1e-12));
        assert!(close(c30.g(), 1.2e10, 1e-12));
        assert_eq!(c30.design, &[("fck", 20.1), ("ftk", 2.01), ("fc", 14.3), ("ft", 1.43)]);
        assert_eq!(material_grades("GB 50010-2010").len(), 14);
        let bar = material_db_lookup("GB 50010-2010 rebar", "HRB400").unwrap();
        assert!(close(bar.e, 2.0e11, 1e-12));
        let q345 = material_db_lookup("JTG D64-2015", "Q345").unwrap();
        assert_eq!(q345.fd_for_thickness(16.0), Some(275.0));
        assert_eq!(q345.fd_for_thickness(50.0), Some(260.0));
        assert_eq!(q345.fd_for_thickness(120.0), None);
        assert!(close(q345.g(), 0.79e11, 1e-9));
        assert!(material_db_lookup("JTG D64-2015", "Q420").unwrap().bands.is_empty());
    }

    #[test]
    fn user_shapes_match_hand_values() {
        let r = compute(&SectionShape::User(UserShape::SolidRect { b: 0.3, h: 0.5 })).unwrap();
        assert!(close(r.area, 0.15, 1e-12));
        assert!(close(r.iy, 0.3 * 0.5f64.powi(3) / 12.0, 1e-9));
        assert!(close(r.iz, 0.5 * 0.3f64.powi(3) / 12.0, 1e-9));
        // Roark, a/b = 5/3: β ≈ 0.209 → J = β a b³.
        assert!(close(r.j, j_rect(0.5, 0.3), 1e-12));
        assert!(close(r.j, 0.5 * 0.027 * 0.2087, 0.01));

        let i = compute(&SectionShape::User(UserShape::I { h: 0.4, b: 0.2, tw: 0.008, tf: 0.013 })).unwrap();
        let hand_a = 2.0 * 0.2 * 0.013 + (0.4 - 0.026) * 0.008;
        assert!(close(i.area, hand_a, 1e-9));
        let hand_iy = (0.2 * 0.4f64.powi(3) - (0.2 - 0.008) * (0.4f64 - 0.026).powi(3)) / 12.0;
        assert!(close(i.iy, hand_iy, 1e-6));
        let thin = (2.0 * 0.2 * 0.013f64.powi(3) + 0.374 * 0.008f64.powi(3)) / 3.0;
        assert!(close(i.j, thin, 0.06), "J {} vs thin-walled {}", i.j, thin);

        let p = compute(&SectionShape::User(UserShape::Pipe { d: 0.3, t: 0.01 })).unwrap();
        assert_eq!(p.j_method, JMethod::Exact);
        assert!(close(p.j, p.iy + p.iz, 0.01));

        let bx = compute(&SectionShape::User(UserShape::Box { b: 0.3, h: 0.4, tw: 0.012, tf: 0.016 })).unwrap();
        let hand = (0.3 * 0.4f64.powi(3) - 0.276 * 0.368f64.powi(3)) / 12.0;
        assert!(close(bx.iy, hand, 1e-9));
        // Bredt single cell: 4 Am² / Σ s/t.
        let (hm, wm): (f64, f64) = (0.4 - 0.016, 0.3 - 0.012);
        let bredt = 4.0 * (hm * wm).powi(2) / (2.0 * wm / 0.016 + 2.0 * hm / 0.012);
        assert!(close(bx.j, bredt, 1e-9));

        for k in 0..UserShape::KINDS.len() {
            compute(&SectionShape::User(UserShape::default_of(k))).unwrap();
        }
        assert!(compute(&SectionShape::User(UserShape::Pipe { d: 0.1, t: 0.06 })).is_err());
    }

    #[test]
    fn value_section_passes_through() {
        let v = compute(&SectionShape::Value(ValueSection::default())).unwrap();
        assert_eq!(v.area, 0.01);
        assert_eq!(v.j_method, JMethod::User);
        assert!(compute(&SectionShape::Value(ValueSection { j: 0.0, ..Default::default() })).is_err());
    }

    #[test]
    fn psc_box_geometry_matches_hand_area_and_centroid() {
        let p = PscParams { haunch: 0.0, ..PscParams::default_of(PscKind::OneCell) };
        let v = compute(&SectionShape::Psc(p.clone())).unwrap();
        // Hand area: deck incl. cantilevers + webs + bottom slab.
        let cant = (p.b_top - p.b_bot) / 2.0;
        let a_cant = 2.0 * cant * (p.t_top + p.t_cant) / 2.0;
        let a_core = p.b_bot * p.h - (p.b_bot - 2.0 * p.t_web) * (p.h - p.t_top - p.t_bot);
        assert!(close(v.area, a_cant + a_core, 1e-9), "{} vs {}", v.area, a_cant + a_core);
        assert!(close(v.width, p.b_top, 1e-12) && close(v.depth, p.h, 1e-12));
        assert!(v.cz > 0.0 && v.cz < p.h / 2.0, "box centroid sits high: {}", v.cz);
        // Symmetric: centroid on the axis.
        assert!(close(v.cy, p.b_top / 2.0, 1e-9));

        // Two-cell: one more web than one-cell of the same outline.
        let two = PscParams { kind: PscKind::TwoCell, cells: 2, ..p.clone() };
        let v2 = compute(&SectionShape::Psc(two)).unwrap();
        let extra = p.t_web * (p.h - p.t_top - p.t_bot);
        assert!(close(v2.area - v.area, extra, 1e-6));
        // n-cell torsion grows with internal webs but stays near the 1-cell
        // value (internal webs carry little shear flow).
        assert!(v2.j > v.j * 0.95 && v2.j < v.j * 1.3);
        for k in PscKind::ALL {
            compute(&SectionShape::Psc(PscParams::default_of(k))).unwrap();
        }
        let bad = PscParams { b_bot: 20.0, ..PscParams::default_of(PscKind::OneCell) };
        assert!(compute(&SectionShape::Psc(bad)).is_err());
    }

    #[test]
    fn multicell_bredt_reduces_to_single_cell() {
        let j1 = j_multicell(1, 2.0, 5.0, 0.3, 0.25, 0.4);
        let bredt = 4.0 * (2.0f64 * 5.0).powi(2) / (5.0 / 0.3 + 5.0 / 0.25 + 2.0 * 2.0 / 0.4);
        assert!(close(j1, bredt, 1e-12));
        // Two identical cells joined by a shared web: stiffer than two
        // separate cells' sum minus nothing — check against a direct solve.
        let (hm, wm, t1, t2, tw): (f64, f64, f64, f64, f64) = (2.0, 2.5, 0.3, 0.25, 0.4);
        let a = hm * wm;
        let dii = wm / t1 + wm / t2 + 2.0 * hm / tw;
        let dw = hm / tw;
        let q = 2.0 * a / (dii - dw);
        assert!(close(j_multicell(2, hm, wm, t1, t2, tw), 4.0 * q * a, 1e-12));
    }

    #[test]
    fn tapered_interpolation() {
        assert!(close(Variation::Linear.interpolate(1.0, 3.0, 0.5), 2.0, 1e-12));
        // Parabolic: sqrt varies linearly.
        assert!(close(Variation::Parabolic.interpolate(1.0, 9.0, 0.5), 4.0, 1e-12));
        assert!(close(Variation::Cubic.interpolate(1.0, 27.0, 0.5), 8.0, 1e-12));
        let sh = SectionShape::Tapered {
            i: Box::new(SectionShape::User(UserShape::I { h: 0.6, b: 0.2, tw: 0.01, tf: 0.015 })),
            j: Box::new(SectionShape::User(UserShape::I { h: 0.3, b: 0.2, tw: 0.01, tf: 0.015 })),
            y_var: Variation::Cubic,
            z_var: Variation::Linear,
        };
        let v = compute(&sh).unwrap();
        assert_eq!(v.j_method, JMethod::Tapered);
        // Since P4 the row carries the i-end values (the solver element is
        // genuinely non-prismatic).
        let vi = compute(&SectionShape::User(UserShape::I { h: 0.6, b: 0.2, tw: 0.01, tf: 0.015 })).unwrap();
        assert!(close(v.iy, vi.iy, 1e-12) && close(v.area, vi.area, 1e-12));
        let mixed = SectionShape::Tapered {
            i: Box::new(SectionShape::User(UserShape::SolidRect { b: 0.3, h: 0.5 })),
            j: Box::new(SectionShape::Value(ValueSection::default())),
            y_var: Variation::Linear,
            z_var: Variation::Linear,
        };
        assert!(compute(&mixed).is_err());
    }

    #[test]
    fn tapered_group_parameters_and_shape_interpolation() {
        let t = group_parameters(&[1.0, 1.0, 2.0], 1.0, false);
        assert_eq!(t, vec![0.0, 0.25, 0.5, 1.0]);
        let s = group_parameters(&[1.0, 1.0, 1.0, 1.0], 2.0, true);
        assert!(close(s[2], 1.0, 1e-12) && s[0] == 0.0 && s[4] == 0.0);
        assert!(close(s[1], 0.25, 1e-12));
        let i = SectionShape::Psc(PscParams::default_of(PscKind::OneCell));
        let mut jp = PscParams::default_of(PscKind::OneCell);
        jp.h = 5.0;
        let j = SectionShape::Psc(jp);
        match interpolate_shape(&i, &j, 0.5).unwrap() {
            SectionShape::Psc(p) => assert!(close(p.h, 3.75, 1e-12)),
            _ => unreachable!(),
        }
        let other = SectionShape::Psc(PscParams::default_of(PscKind::T));
        assert!(interpolate_shape(&i, &other, 0.5).is_err());
    }

    #[test]
    fn serde_round_trip() {
        let s = SectionProp::new(SectionId(3), "Box", SectionShape::Psc(PscParams::default_of(PscKind::NCell))).unwrap();
        let text = serde_json::to_string(&s).unwrap();
        let back: SectionProp = serde_json::from_str(&text).unwrap();
        assert_eq!(back, s);
        let m = MaterialProp::from_db(MaterialId(1), material_db_lookup("JTG 3362-2018", "C50").unwrap());
        let back: MaterialProp = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
        assert_eq!(back, m);
    }
}
