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

pub use design_codes::materials::*;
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
    /// Shear areas used when *Consider shear deformation* is on.
    #[serde(default, skip_serializing_if = "ShearAreaMode::is_auto")]
    pub shear: ShearAreaMode,
}

/// Per-section effective shear areas for the Timoshenko beam (Civil NX
/// *Effective Shear Area* / *Consider Shear Deformation* per section).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub enum ShearAreaMode {
    /// Computed: the warping FEM areas after *Refine*, otherwise the
    /// engineering estimate ([`crate::properties::shear_area_estimate`]).
    #[default]
    Auto,
    /// Shear deformation neglected for this section (Euler–Bernoulli).
    Off,
    /// User areas `(Asy, Asz)` in m² (`0` = rigid in that direction).
    User { asy: f64, asz: f64 },
}

impl ShearAreaMode {
    pub fn is_auto(&self) -> bool {
        *self == ShearAreaMode::Auto
    }
}

impl SectionProp {
    /// Effective shear areas `(Asy, Asz)` of this section in `Auto` /
    /// `User` / `Off` mode (the global option is applied by the caller).
    pub fn shear_areas(&self) -> [f64; 2] {
        match self.shear {
            ShearAreaMode::Off => [0.0; 2],
            ShearAreaMode::User { asy, asz } => [asy.max(0.0), asz.max(0.0)],
            ShearAreaMode::Auto => {
                if self.values.asy > 0.0 || self.values.asz > 0.0 {
                    [self.values.asy, self.values.asz]
                } else {
                    shear_area_estimate(&self.shape).map_or([0.0; 2], |(a, b)| [a, b])
                }
            }
        }
    }

    /// Build a section and compute its values.
    pub fn new(id: SectionId, name: &str, shape: SectionShape) -> Result<Self, String> {
        let values = compute(&shape)?;
        Ok(SectionProp {
            id,
            name: name.into(),
            shape,
            values,
            shear: ShearAreaMode::Auto,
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
        let s = SectionProp::new(
            SectionId(3),
            "Box",
            SectionShape::Psc(PscParams::default_of(PscKind::NCell)),
        )
        .unwrap();
        let text = serde_json::to_string(&s).unwrap();
        let back: SectionProp = serde_json::from_str(&text).unwrap();
        assert_eq!(back, s);
        let m = MaterialProp::from_db(
            MaterialId(1),
            material_db_lookup("JTG 3362-2018", "C50").unwrap(),
        );
        let back: MaterialProp = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
        assert_eq!(back, m);
    }
}
