//! Extensible material library.
//!
//! A flat, serializable catalogue of engineering materials — built-in entries
//! (Chinese GB steel / concrete, EN steel, aluminium, and a small "other /
//! composite" set) plus any materials the user saves.  Only the user entries
//! are persisted (in the app settings file, under the additive `"materials"`
//! key); the built-ins are code constants so they can be improved with the
//! solver without touching saved data.
//!
//! All values are SI: Pa, kg/m³.

use serde::{Deserialize, Serialize};

/// Grouping shown in the library browser.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MaterialCategory {
    /// Structural steel (GB/T 700, GB/T 1591, EN 10025).
    Steel,
    /// Normal-weight concrete (GB 50010, EN 1992).
    Concrete,
    /// Wrought aluminium alloys.
    Aluminium,
    /// Other / composite engineering materials (timber, titanium, …).
    Composite,
    /// Materials saved by the user.
    UserDefined,
}

impl MaterialCategory {
    /// Every category, in browser order.
    pub const ALL: [MaterialCategory; 5] = [
        MaterialCategory::Steel,
        MaterialCategory::Concrete,
        MaterialCategory::Aluminium,
        MaterialCategory::Composite,
        MaterialCategory::UserDefined,
    ];

    /// English label.
    pub const fn label(self) -> &'static str {
        match self {
            MaterialCategory::Steel => "Steel",
            MaterialCategory::Concrete => "Concrete",
            MaterialCategory::Aluminium => "Aluminium",
            MaterialCategory::Composite => "Other / Composite",
            MaterialCategory::UserDefined => "User-defined",
        }
    }

    /// Chinese label.
    pub const fn label_zh(self) -> &'static str {
        match self {
            MaterialCategory::Steel => "钢材",
            MaterialCategory::Concrete => "混凝土",
            MaterialCategory::Aluminium => "铝合金",
            MaterialCategory::Composite => "其他/组合",
            MaterialCategory::UserDefined => "用户定义",
        }
    }
}

/// One catalogue entry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LibraryMaterial {
    /// Unique display name (also the lookup key).
    pub name: String,
    /// Category for grouping.
    pub category: MaterialCategory,
    /// Young's modulus `E` (Pa).
    pub e: f64,
    /// Poisson's ratio `ν`.
    pub nu: f64,
    /// Density `ρ` (kg/m³).
    pub density: f64,
    /// Characteristic / yield strength (Pa); `0` when not applicable.
    #[serde(default)]
    pub fy: f64,
    /// Explicit shear modulus `G` (Pa), when it is **not** `E/(2(1+ν))`
    /// (orthotropic materials such as glulam).  `None` → isotropic.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub g: Option<f64>,
}

impl LibraryMaterial {
    /// Build an isotropic entry (`G` derived from `E`, `ν`).
    pub fn new(
        name: impl Into<String>,
        category: MaterialCategory,
        e: f64,
        nu: f64,
        density: f64,
        fy: f64,
    ) -> Self {
        Self {
            name: name.into(),
            category,
            e,
            nu,
            density,
            fy,
            g: None,
        }
    }

    /// Explicit shear modulus (Pa): the stored override, else the isotropic
    /// relation `E / (2(1+ν))`.
    pub fn shear(&self) -> f64 {
        self.g.unwrap_or_else(|| self.e / (2.0 * (1.0 + self.nu)))
    }

    /// Whether the entry is physically admissible (mirrors
    /// [`section_properties`](Material::is_valid) rules, minus strength).
    pub fn is_valid(&self) -> bool {
        self.e.is_finite()
            && self.e > 0.0
            && self.nu.is_finite()
            && self.nu > -1.0
            && self.nu < 0.5
            && self.density.is_finite()
            && self.density >= 0.0
            && self.shear().is_finite()
            && self.shear() > 0.0
    }
}

/// The library: built-ins are implicit, only user entries are stored.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MaterialLibrary {
    /// User-saved materials (persisted).
    #[serde(default)]
    pub user: Vec<LibraryMaterial>,
}

impl MaterialLibrary {
    /// The built-in catalogue (code constants; not persisted).
    pub fn builtins() -> Vec<LibraryMaterial> {
        let mut v = Vec::new();

        // ── Steel: GB/T 700 (Q235) and GB/T 1591 (Q345 / Q390 / Q420) ──
        // E = 206 GPa, ν = 0.3, ρ = 7850 kg/m³ for structural steel.
        for (name, fy) in [
            ("Q235", 235e6),
            ("Q345", 345e6),
            ("Q390", 390e6),
            ("Q420", 420e6),
        ] {
            v.push(LibraryMaterial::new(
                name,
                MaterialCategory::Steel,
                206e9,
                0.3,
                7850.0,
                fy,
            ));
        }
        // ── Steel: EN 10025 (S235 / S275 / S355 / S460) ──
        for (name, fy) in [
            ("S235 (EN)", 235e6),
            ("S275 (EN)", 275e6),
            ("S355 (EN)", 355e6),
            ("S460 (EN)", 460e6),
        ] {
            v.push(LibraryMaterial::new(
                name,
                MaterialCategory::Steel,
                200e9,
                0.3,
                7850.0,
                fy,
            ));
        }

        // ── Concrete: GB 50010-2010, E_c (GPa) and f_ck,triangular (N/mm²) ──
        // ν = 0.2, ρ = 2400 kg/m³ (normal-weight).
        const CONCRETE: [(&str, f64, f64); 14] = [
            ("C15", 22e9, 10.0e6),
            ("C20", 25.5e9, 13.4e6),
            ("C25", 28e9, 16.7e6),
            ("C30", 30e9, 20.1e6),
            ("C35", 31.5e9, 23.4e6),
            ("C40", 32.5e9, 26.8e6),
            ("C45", 33.5e9, 29.6e6),
            ("C50", 34.5e9, 32.4e6),
            ("C55", 35.5e9, 35.5e6),
            ("C60", 36e9, 38.5e6),
            ("C65", 36.5e9, 41.5e6),
            ("C70", 37e9, 44.5e6),
            ("C75", 37.5e9, 47.4e6),
            ("C80", 38e9, 50.2e6),
        ];
        for (name, e, fck) in CONCRETE {
            v.push(LibraryMaterial::new(
                name,
                MaterialCategory::Concrete,
                e,
                0.2,
                2400.0,
                fck,
            ));
        }

        // ── Aluminium alloys ──
        v.push(LibraryMaterial::new(
            "6061-T6 Al",
            MaterialCategory::Aluminium,
            68.9e9,
            0.33,
            2700.0,
            276e6,
        ));
        v.push(LibraryMaterial::new(
            "6063-T5 Al",
            MaterialCategory::Aluminium,
            68.3e9,
            0.33,
            2700.0,
            145e6,
        ));
        v.push(LibraryMaterial::new(
            "7075-T6 Al",
            MaterialCategory::Aluminium,
            71.7e9,
            0.33,
            2810.0,
            503e6,
        ));

        // ── Other / composite: orthotropic timber and titanium ──
        // GL24h keeps its separately specified shear modulus (EN 14080).
        let mut glulam = LibraryMaterial::new(
            "GL24h Timber",
            MaterialCategory::Composite,
            11.6e9,
            0.35,
            420.0,
            24e6,
        );
        glulam.g = Some(0.725e9);
        v.push(glulam);
        v.push(LibraryMaterial::new(
            "Ti-6Al-4V",
            MaterialCategory::Composite,
            113.8e9,
            0.342,
            4430.0,
            880e6,
        ));

        v
    }

    /// Built-ins followed by the user entries.
    pub fn all(&self) -> Vec<LibraryMaterial> {
        let mut v = Self::builtins();
        v.extend(self.user.iter().cloned());
        v
    }

    /// Add (or replace, by name) a user material.
    pub fn add(&mut self, m: LibraryMaterial) {
        if let Some(slot) = self.user.iter_mut().find(|u| u.name == m.name) {
            *slot = m;
        } else {
            self.user.push(m);
        }
    }

    /// Remove a user material by name; returns whether one was removed.
    pub fn remove(&mut self, name: &str) -> bool {
        let before = self.user.len();
        self.user.retain(|u| u.name != name);
        self.user.len() != before
    }

    /// Whether a name is already taken (built-in or user).
    pub fn name_taken(&self, name: &str) -> bool {
        self.all().iter().any(|m| m.name == name)
    }

    /// All entries in a category.
    pub fn in_category(&self, cat: MaterialCategory) -> Vec<LibraryMaterial> {
        self.all()
            .into_iter()
            .filter(|m| m.category == cat)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtins_cover_every_category() {
        let lib = MaterialLibrary::default();
        for cat in MaterialCategory::ALL {
            if cat == MaterialCategory::UserDefined {
                continue;
            }
            assert!(
                !lib.in_category(cat).is_empty(),
                "category {} has no built-ins",
                cat.label()
            );
        }
    }

    #[test]
    fn builtins_are_physically_valid() {
        for m in MaterialLibrary::builtins() {
            assert!(m.is_valid(), "{} is not valid", m.name);
        }
    }

    #[test]
    fn gb_steel_and_concrete_present() {
        let lib = MaterialLibrary::default();
        let names: Vec<String> = lib.all().into_iter().map(|m| m.name).collect();
        for want in ["Q235", "Q345", "Q390", "Q420", "C30", "C80"] {
            assert!(names.iter().any(|n| n == want), "missing {want}");
        }
    }

    #[test]
    fn glulam_keeps_orthotropic_shear_modulus() {
        let g = MaterialLibrary::builtins()
            .into_iter()
            .find(|m| m.name == "GL24h Timber")
            .unwrap();
        assert!((g.shear() - 0.725e9).abs() < 1e3);
        // The isotropic formula would be ~6× larger.
        let iso = g.e / (2.0 * (1.0 + g.nu));
        assert!(g.shear() < iso / 3.0);
    }

    #[test]
    fn add_replaces_by_name_and_remove_works() {
        let mut lib = MaterialLibrary::default();
        lib.add(LibraryMaterial::new(
            "MySteel",
            MaterialCategory::UserDefined,
            210e9,
            0.3,
            7850.0,
            355e6,
        ));
        assert_eq!(lib.user.len(), 1);
        // Same name → replace, not duplicate.
        lib.add(LibraryMaterial::new(
            "MySteel",
            MaterialCategory::UserDefined,
            205e9,
            0.29,
            7850.0,
            350e6,
        ));
        assert_eq!(lib.user.len(), 1);
        assert!((lib.user[0].e - 205e9).abs() < 1.0);
        assert!(lib.name_taken("MySteel"));
        assert!(lib.remove("MySteel"));
        assert!(!lib.remove("MySteel"));
        assert!(lib.user.is_empty());
    }

    #[test]
    fn library_round_trips_through_json() {
        let mut lib = MaterialLibrary::default();
        lib.add(LibraryMaterial::new(
            "Custom1",
            MaterialCategory::UserDefined,
            100e9,
            0.25,
            3000.0,
            250e6,
        ));
        let json = serde_json::to_string(&lib).unwrap();
        let back: MaterialLibrary = serde_json::from_str(&json).unwrap();
        assert_eq!(lib, back);
    }

    #[test]
    fn empty_library_serialises_to_empty_list_only() {
        // A default library must not emit a `g` field (skip_serializing_if).
        let mut m = LibraryMaterial::new("x", MaterialCategory::UserDefined, 1.0, 0.0, 0.0, 0.0);
        m.g = None;
        let s = serde_json::to_string(&m).unwrap();
        assert!(!s.contains("\"g\""));
    }
}
