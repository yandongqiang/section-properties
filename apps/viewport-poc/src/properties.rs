//! Civil NX roadmap phase P3: the **Properties** library — materials,
//! sections (DB / User / Value), PSC box / T / I sections, tapered sections
//! and tapered section groups.
//!
//! Crate-restructure round: the pure cross-section part (shape definitions,
//! geometry builders, torsion estimates, property integration) lives in
//! [`section_properties::civil::shapes`] and is re-exported here, so every
//! `properties::…` path is unchanged.  This module keeps the model-side
//! records: material / section IDs, materials and the material database,
//! the section table row [`SectionProp`] and [`TaperedGroup`].
//!
//! All values are SI (m, Pa, kg/m³, 1/K).
//!
//! # Data provenance
//!
//! [`MATERIAL_DB`] rows carry a [`DbQuality`] and a source note.  Values
//! that were checked against the published standard text are `Verified`;
//! rows whose numbers come from well-known code values but were not
//! re-checked against the standard here are `Partial`.

use serde::{Deserialize, Serialize};

use nx_i18n::trf;
pub use section_properties::civil::shapes::*;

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

// ── Section table ───────────────────────────────────────────────────────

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
    fn serde_round_trip() {
        let s = SectionProp::new(SectionId(3), "Box", SectionShape::Psc(PscParams::default_of(PscKind::NCell))).unwrap();
        let text = serde_json::to_string(&s).unwrap();
        let back: SectionProp = serde_json::from_str(&text).unwrap();
        assert_eq!(back, s);
        let m = MaterialProp::from_db(MaterialId(1), material_db_lookup("JTG 3362-2018", "C50").unwrap());
        let back: MaterialProp = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
        assert_eq!(back, m);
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
}
