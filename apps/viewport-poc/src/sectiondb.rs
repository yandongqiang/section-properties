//! `D:\code\sectiondb` profile library.
//!
//! The database is a set of JSON files, each holding one family of
//! hot-rolled / cold-formed profiles (GB, EN, US and JIS series).  A record
//! carries its designation (`NAME`) plus the shape's dimensions and the
//! published area / inertia values (in **cm²**, **cm⁴**, **mm** and
//! **kg/m** — the drawing conventions of those standards).
//!
//! ```text
//! 国标H型钢.json → { A: 26.35, B: 100, H: 148, Ix: 995.3, Iy: 150.3,
//!                   NAME: "HM148X100", Tf: 9, Tw: 6, W: 20.7 }
//! ```
//!
//! Loading is *lazy and tolerant*: an unreadable / foreign file is skipped
//! rather than failing the whole library, so a partial checkout still works.
//! Values are converted to SI (**m²**, **m⁴**, **kg/m**) on ingest so the rest
//! of the app never sees the catalogue's units.

use std::path::{Path, PathBuf};

/// One profile from the database.
#[derive(Debug, Clone, PartialEq)]
pub struct SectionProfile {
    /// Family (file stem) the profile belongs to, e.g. `国标H型钢`.
    pub family: String,
    /// Designation, e.g. `HM148X100`.
    pub name: String,
    /// Cross-sectional area (m²).
    pub area: f64,
    /// Second moment about the major axis (m⁴).
    pub ix: f64,
    /// Second moment about the minor axis (m⁴).
    pub iy: f64,
    /// Overall depth (mm) when known.
    pub height: f64,
    /// Flange width (mm) when known.
    pub width: f64,
    /// Mass per unit length (kg/m).
    pub mass: f64,
}

impl SectionProfile {
    /// Radius of gyration about the major axis (m).
    pub fn ix_radius(&self) -> f64 {
        if self.area > 0.0 {
            (self.ix / self.area).sqrt()
        } else {
            0.0
        }
    }

    /// Radius of gyration about the minor axis (m).
    pub fn iy_radius(&self) -> f64 {
        if self.area > 0.0 {
            (self.iy / self.area).sqrt()
        } else {
            0.0
        }
    }

    /// Elastic section modulus about the major axis (m³).
    pub fn wx(&self) -> f64 {
        if self.height > 0.0 {
            self.ix / (self.height * 0.5e-3)
        } else {
            0.0
        }
    }

    /// Elastic section modulus about the minor axis (m³).
    pub fn wy(&self) -> f64 {
        if self.width > 0.0 {
            self.iy / (self.width * 0.5e-3)
        } else {
            0.0
        }
    }
}

/// A family of profiles (one JSON file).
#[derive(Debug, Clone, PartialEq)]
pub struct SectionFamily {
    /// Family name (file stem).
    pub name: String,
    /// Profiles in file order.
    pub profiles: Vec<SectionProfile>,
}

/// The loaded database: every family found under the root.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SectionDb {
    /// Families, sorted by name for a stable picker.
    pub families: Vec<SectionFamily>,
    /// Diagnostics for files that could not be read.
    pub skipped: Vec<String>,
}

impl SectionDb {
    /// Load the database rooted at `root`.
    ///
    /// Missing root → an empty database with one diagnostic (the app keeps
    /// its built-in library instead of failing).
    pub fn load(root: &Path) -> Self {
        let mut db = Self::default();
        let entries = match std::fs::read_dir(root) {
            Ok(e) => e,
            Err(e) => {
                db.skipped.push(format!("{}: {e}", root.display()));
                return db;
            }
        };
        let mut paths: Vec<PathBuf> = entries
            .filter_map(|e| e.ok())
            .map(|e| e.path())
            .filter(|p| {
                p.extension()
                    .map(|x| x.eq_ignore_ascii_case("json"))
                    .unwrap_or(false)
            })
            .collect();
        paths.sort();
        for path in paths {
            match parse_family(&path) {
                Ok(family) => {
                    if family.profiles.is_empty() {
                        db.skipped.push(format!("{}: no profiles", path.display()));
                    } else {
                        db.families.push(family);
                    }
                }
                Err(e) => db.skipped.push(format!("{}: {e}", path.display())),
            }
        }
        db
    }

    /// Total profile count across all families.
    pub fn n_profiles(&self) -> usize {
        self.families.iter().map(|f| f.profiles.len()).sum()
    }

    /// `true` when no family could be read.
    pub fn is_empty(&self) -> bool {
        self.families.is_empty()
    }

    /// Find a profile by designation across all families.
    pub fn find(&self, name: &str) -> Option<&SectionProfile> {
        self.families
            .iter()
            .flat_map(|f| f.profiles.iter())
            .find(|p| p.name.eq_ignore_ascii_case(name))
    }

    /// Text filter across family + designation.
    pub fn search(&self, query: &str) -> Vec<&SectionProfile> {
        let q = query.trim().to_lowercase();
        let mut hits: Vec<&SectionProfile> = self
            .families
            .iter()
            .flat_map(|f| f.profiles.iter())
            .filter(|p| {
                q.is_empty()
                    || p.name.to_lowercase().contains(&q)
                    || p.family.to_lowercase().contains(&q)
            })
            .collect();
        hits.truncate(500);
        hits
    }
}

/// Parse one family file.
///
/// Tolerant by design: a record is skipped when it has no `NAME` or no
/// positive area, and unknown keys are ignored.  Numeric fields are read
/// case-insensitively where the catalogues disagree (`h` vs `H`).
fn parse_family(path: &Path) -> Result<SectionFamily, String> {
    let family = path
        .file_stem()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_default();
    let raw = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let value: serde_json::Value =
        serde_json::from_str(&raw).map_err(|e| format!("invalid JSON: {e}"))?;
    let records = value
        .as_array()
        .ok_or_else(|| "expected a JSON array of profiles".to_string())?;

    let mut profiles = Vec::new();
    for record in records {
        let Some(profile) = parse_record(record, &family) else {
            continue;
        };
        profiles.push(profile);
    }
    Ok(SectionFamily {
        name: family,
        profiles,
    })
}

/// Parse a single profile record, or `None` when unusable.
fn parse_record(record: &serde_json::Value, family: &str) -> Option<SectionProfile> {
    let name = record
        .get("NAME")
        .and_then(|v| v.as_str())?
        .trim()
        .to_string();
    if name.is_empty() {
        return None;
    }
    let num = |key: &str| -> Option<f64> {
        let v = record.get(key).or_else(|| {
            // Case-insensitive fallback (`h` vs `H`, `w` vs `W`, …).
            record
                .as_object()?
                .iter()
                .find(|(k, _)| k.eq_ignore_ascii_case(key))
                .map(|(_, v)| v)
        })?;
        v.as_f64()
    };

    // Catalogue units: A in cm², Ix/Iy in cm⁴, H/B in mm, W in kg/m.
    let area_cm2 = num("A").unwrap_or(0.0);
    if area_cm2 <= 0.0 {
        return None;
    }
    let area = area_cm2 * 1.0e-4;
    let ix = num("Ix").unwrap_or(0.0) * 1.0e-8;
    let iy = num("Iy").unwrap_or(0.0) * 1.0e-8;
    let height = num("H").or_else(|| num("B")).unwrap_or(0.0);
    let width = num("B").or_else(|| num("b")).unwrap_or(0.0);
    let mass = num("W").unwrap_or(0.0);

    Some(SectionProfile {
        family: family.to_string(),
        name,
        area,
        ix,
        iy,
        height,
        width,
        mass,
    })
}

/// Default database root (`D:\code\sectiondb`).
pub fn default_root() -> PathBuf {
    // Overridable for tests / other machines.
    if let Ok(p) = std::env::var("SECTION_DB_DIR") {
        return PathBuf::from(p);
    }
    PathBuf::from(r"D:\code\sectiondb")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write_db(dir: &Path, content: &str) {
        std::fs::create_dir_all(dir).unwrap();
        std::fs::write(dir.join("test_family.json"), content).unwrap();
    }

    #[test]
    fn parses_a_gb_h_family_record() {
        let dir = std::env::temp_dir().join("sectiondb_test_gb");
        let _ = std::fs::remove_dir_all(&dir);
        write_db(
            &dir,
            r#"[{"A": 26.35, "B": 100, "H": 148, "Ix": 995.3, "Iy": 150.3,
                  "NAME": "HM148X100", "W": 20.7}]"#,
        );
        let db = SectionDb::load(&dir);
        assert_eq!(db.families.len(), 1);
        assert_eq!(db.n_profiles(), 1);
        let p = db.find("hm148x100").expect("lookup is case-insensitive");
        // cm² → m² and cm⁴ → m⁴.
        assert!((p.area - 26.35e-4).abs() < 1e-12);
        assert!((p.ix - 995.3e-8).abs() < 1e-16);
        assert!((p.iy - 150.3e-8).abs() < 1e-15);
        assert_eq!(p.height, 148.0);
        assert_eq!(p.width, 100.0);
        assert_eq!(p.mass, 20.7);
        // A real H-section's major-axis radius of gyration is ~6 cm.
        assert!((p.ix_radius() - 0.0614).abs() < 0.005);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn skips_unusable_records_and_files() {
        let dir = std::env::temp_dir().join("sectiondb_test_skip");
        let _ = std::fs::remove_dir_all(&dir);
        write_db(
            &dir,
            r#"[{"A": 10.0, "NAME": "ok1"}, {"A": 0.0, "NAME": "zero-area"},
                  {"A": 5.0, "NAME": ""}, {"A": 5.0}]"#,
        );
        std::fs::write(dir.join("broken.json"), "not json").unwrap();
        let db = SectionDb::load(&dir);
        assert_eq!(db.n_profiles(), 1);
        assert_eq!(db.families[0].profiles[0].name, "ok1");
        assert_eq!(db.skipped.len(), 1, "the broken file is reported");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn missing_root_is_diagnosed_not_fatal() {
        let db = SectionDb::load(Path::new(r"D:\definitely\not\here"));
        assert!(db.is_empty());
        assert_eq!(db.skipped.len(), 1);
    }

    #[test]
    fn search_matches_family_and_designation() {
        let dir = std::env::temp_dir().join("sectiondb_test_search");
        let _ = std::fs::remove_dir_all(&dir);
        write_db(
            &dir,
            r#"[{"A": 10.0, "NAME": "L50x5"}, {"A": 12.0, "NAME": "L60x6"}]"#,
        );
        let db = SectionDb::load(&dir);
        assert_eq!(db.search("L60").len(), 1);
        assert_eq!(db.search("nothing").len(), 0);
        assert_eq!(db.search("").len(), 2, "empty query lists all");
        assert_eq!(db.search("test_family").len(), 2, "family filter");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
