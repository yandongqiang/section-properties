//! Display unit system (Civil NX *Project › Unit System*).
//!
//! The engineering model is always stored in SI base units (N, m, Pa,
//! kg/m³).  A [`UnitSystem`] only changes how values are **shown** and how
//! typed values are **interpreted**: every UI entry point converts with
//! [`UnitSystem::to_display`] / [`UnitSystem::from_display`] at the edge, so
//! the solver, persistence and analysis never see display units.

use serde::{Deserialize, Serialize};

/// Force unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum ForceUnit {
    #[default]
    N,
    KN,
    Kgf,
    Tonf,
    Lbf,
    Kips,
}

impl ForceUnit {
    pub const ALL: [ForceUnit; 6] = [
        ForceUnit::N,
        ForceUnit::KN,
        ForceUnit::Kgf,
        ForceUnit::Tonf,
        ForceUnit::Lbf,
        ForceUnit::Kips,
    ];

    /// Newtons per one unit.
    pub fn factor(self) -> f64 {
        match self {
            ForceUnit::N => 1.0,
            ForceUnit::KN => 1.0e3,
            ForceUnit::Kgf => 9.806_65,
            ForceUnit::Tonf => 9_806.65,
            ForceUnit::Lbf => 4.448_221_615_260_5,
            ForceUnit::Kips => 4_448.221_615_260_5,
        }
    }

    pub fn symbol(self) -> &'static str {
        match self {
            ForceUnit::N => "N",
            ForceUnit::KN => "kN",
            ForceUnit::Kgf => "kgf",
            ForceUnit::Tonf => "tonf",
            ForceUnit::Lbf => "lbf",
            ForceUnit::Kips => "kips",
        }
    }
}

/// Length unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum LengthUnit {
    #[default]
    M,
    Cm,
    Mm,
    Ft,
    In,
}

impl LengthUnit {
    pub const ALL: [LengthUnit; 5] = [
        LengthUnit::M,
        LengthUnit::Cm,
        LengthUnit::Mm,
        LengthUnit::Ft,
        LengthUnit::In,
    ];

    /// Metres per one unit.
    pub fn factor(self) -> f64 {
        match self {
            LengthUnit::M => 1.0,
            LengthUnit::Cm => 0.01,
            LengthUnit::Mm => 0.001,
            LengthUnit::Ft => 0.3048,
            LengthUnit::In => 0.0254,
        }
    }

    pub fn symbol(self) -> &'static str {
        match self {
            LengthUnit::M => "m",
            LengthUnit::Cm => "cm",
            LengthUnit::Mm => "mm",
            LengthUnit::Ft => "ft",
            LengthUnit::In => "in",
        }
    }
}

/// Temperature unit (stored for thermal loads; no model data uses it yet).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum TemperatureUnit {
    #[default]
    Celsius,
    Fahrenheit,
}

impl TemperatureUnit {
    pub const ALL: [TemperatureUnit; 2] = [TemperatureUnit::Celsius, TemperatureUnit::Fahrenheit];

    pub fn symbol(self) -> &'static str {
        match self {
            TemperatureUnit::Celsius => "[C]",
            TemperatureUnit::Fahrenheit => "[F]",
        }
    }

    /// Convert an absolute temperature in °C to this unit.
    pub fn from_celsius(self, c: f64) -> f64 {
        match self {
            TemperatureUnit::Celsius => c,
            TemperatureUnit::Fahrenheit => c * 9.0 / 5.0 + 32.0,
        }
    }

    /// Convert an absolute temperature in this unit to °C.
    pub fn to_celsius(self, t: f64) -> f64 {
        match self {
            TemperatureUnit::Celsius => t,
            TemperatureUnit::Fahrenheit => (t - 32.0) * 5.0 / 9.0,
        }
    }
}

/// Heat (energy) unit (stored for heat-of-hydration; no model data uses it yet).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum HeatUnit {
    Cal,
    #[default]
    Kcal,
    J,
    KJ,
    Btu,
}

impl HeatUnit {
    pub const ALL: [HeatUnit; 5] = [
        HeatUnit::Cal,
        HeatUnit::Kcal,
        HeatUnit::J,
        HeatUnit::KJ,
        HeatUnit::Btu,
    ];

    /// Joules per one unit.
    pub fn factor(self) -> f64 {
        match self {
            HeatUnit::Cal => 4.184,
            HeatUnit::Kcal => 4_184.0,
            HeatUnit::J => 1.0,
            HeatUnit::KJ => 1.0e3,
            HeatUnit::Btu => 1_055.055_852_62,
        }
    }

    pub fn symbol(self) -> &'static str {
        match self {
            HeatUnit::Cal => "cal",
            HeatUnit::Kcal => "kcal",
            HeatUnit::J => "J",
            HeatUnit::KJ => "kJ",
            HeatUnit::Btu => "Btu",
        }
    }
}

/// Physical quantity kind, used to pick the conversion factor and label.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Quantity {
    /// Coordinates, lengths, displacements.
    Length,
    Force,
    /// Force × length.
    Moment,
    /// Force / length (distributed loads).
    ForcePerLength,
    /// Force / length² (modulus, stress).
    Stress,
    /// Length².
    Area,
    /// Length⁴ (second moment, torsion constant).
    Inertia,
    /// Force × length² (flexural / torsional rigidity).
    Rigidity,
    /// Rotation angle in radians; never converted.
    Rotation,
    /// Mass density; always kg/m³ (mass units are not part of Civil NX's
    /// unit dialog).
    Density,
    /// Dimensionless (ratios, xi, factors).
    None,
}

/// The current display unit system.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct UnitSystem {
    pub force: ForceUnit,
    pub length: LengthUnit,
    pub temperature: TemperatureUnit,
    pub heat: HeatUnit,
}

impl UnitSystem {
    /// Pure SI (N, m) — the default and the internal storage system.
    pub const SI: UnitSystem = UnitSystem {
        force: ForceUnit::N,
        length: LengthUnit::M,
        temperature: TemperatureUnit::Celsius,
        heat: HeatUnit::Kcal,
    };

    pub fn new(force: ForceUnit, length: LengthUnit) -> Self {
        Self {
            force,
            length,
            ..Self::SI
        }
    }

    /// SI value represented by one display unit of `q`.
    pub fn factor(&self, q: Quantity) -> f64 {
        let f = self.force.factor();
        let l = self.length.factor();
        match q {
            Quantity::Length => l,
            Quantity::Force => f,
            Quantity::Moment => f * l,
            Quantity::ForcePerLength => f / l,
            Quantity::Stress => f / (l * l),
            Quantity::Area => l * l,
            Quantity::Inertia => l * l * l * l,
            Quantity::Rigidity => f * l * l,
            Quantity::Rotation | Quantity::Density | Quantity::None => 1.0,
        }
    }

    /// SI → display.
    pub fn to_display(&self, q: Quantity, si: f64) -> f64 {
        si / self.factor(q)
    }

    /// Display → SI.
    pub fn from_display(&self, q: Quantity, shown: f64) -> f64 {
        shown * self.factor(q)
    }

    /// Unit label such as `"kN·m"` or `"kN/m²"`.
    pub fn label(&self, q: Quantity) -> String {
        let f = self.force.symbol();
        let l = self.length.symbol();
        match q {
            Quantity::Length => l.to_string(),
            Quantity::Force => f.to_string(),
            Quantity::Moment => format!("{f}·{l}"),
            Quantity::ForcePerLength => format!("{f}/{l}"),
            Quantity::Stress => format!("{f}/{l}²"),
            Quantity::Area => format!("{l}²"),
            Quantity::Inertia => format!("{l}⁴"),
            Quantity::Rigidity => format!("{f}·{l}²"),
            Quantity::Rotation => "rad".to_string(),
            Quantity::Density => "kg/m³".to_string(),
            Quantity::None => String::new(),
        }
    }

    /// Column header `"<name> (<unit>)"`, or just the name when dimensionless.
    pub fn header(&self, name: &str, q: Quantity) -> String {
        // Column names are UI text: translated here (no-op in English).
        let name = crate::i18n::tr(name);
        let u = self.label(q);
        if u.is_empty() {
            name.to_string()
        } else {
            format!("{name} ({u})")
        }
    }

    /// Short status-bar summary, e.g. `"kN · m"`.
    pub fn summary(&self) -> String {
        format!("{} · {}", self.force.symbol(), self.length.symbol())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0)
    }

    #[test]
    fn si_is_identity() {
        let u = UnitSystem::SI;
        for q in [
            Quantity::Length,
            Quantity::Force,
            Quantity::Moment,
            Quantity::Stress,
            Quantity::Inertia,
        ] {
            assert_eq!(u.to_display(q, 12.5), 12.5);
        }
    }

    #[test]
    fn kn_mm_conversions() {
        let u = UnitSystem::new(ForceUnit::KN, LengthUnit::Mm);
        assert!(close(u.to_display(Quantity::Length, 1.5), 1500.0));
        assert!(close(u.to_display(Quantity::Force, 2500.0), 2.5));
        // 1 kN·m = 1e6 N·mm = 1000 kN·mm
        assert!(close(u.to_display(Quantity::Moment, 1000.0), 1000.0));
        // 200 GPa = 200 kN/mm²
        assert!(close(u.to_display(Quantity::Stress, 200e9), 200.0));
        // 1 N/m = 1e-6 kN/mm
        assert!(close(u.to_display(Quantity::ForcePerLength, 1.0), 1e-6));
        assert!(close(u.to_display(Quantity::Area, 1e-4), 100.0));
        assert!(close(u.to_display(Quantity::Inertia, 1e-8), 1e4));
        assert_eq!(u.label(Quantity::Moment), "kN·mm");
        assert_eq!(u.label(Quantity::Stress), "kN/mm²");
        assert_eq!(u.header("X", Quantity::Length), "X (mm)");
    }

    #[test]
    fn round_trip_every_unit_and_quantity() {
        for f in ForceUnit::ALL {
            for l in LengthUnit::ALL {
                let u = UnitSystem::new(f, l);
                for q in [
                    Quantity::Length,
                    Quantity::Force,
                    Quantity::Moment,
                    Quantity::ForcePerLength,
                    Quantity::Stress,
                    Quantity::Area,
                    Quantity::Inertia,
                    Quantity::Rigidity,
                    Quantity::Density,
                ] {
                    let si = 123.456;
                    assert!(close(u.from_display(q, u.to_display(q, si)), si));
                }
            }
        }
    }

    #[test]
    fn imperial_and_kgf() {
        let u = UnitSystem::new(ForceUnit::Kips, LengthUnit::Ft);
        assert!(close(u.to_display(Quantity::Length, 0.3048), 1.0));
        assert!(close(u.to_display(Quantity::Force, 4448.2216152605), 1.0));
        let t = UnitSystem::new(ForceUnit::Tonf, LengthUnit::M);
        assert!(close(t.to_display(Quantity::Force, 9806.65), 1.0));
        assert!(close(
            TemperatureUnit::Fahrenheit.from_celsius(100.0),
            212.0
        ));
        assert!(close(TemperatureUnit::Fahrenheit.to_celsius(32.0), 0.0));
        assert!(close(
            HeatUnit::Kcal.factor() / HeatUnit::Cal.factor(),
            1000.0
        ));
    }

    #[test]
    fn serde_defaults_to_si() {
        let u: UnitSystem = serde_json::from_str("{}").unwrap();
        assert_eq!(u, UnitSystem::SI);
        let k = UnitSystem::new(ForceUnit::KN, LengthUnit::Mm);
        let s = serde_json::to_string(&k).unwrap();
        assert_eq!(serde_json::from_str::<UnitSystem>(&s).unwrap(), k);
    }
}
