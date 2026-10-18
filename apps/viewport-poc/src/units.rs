//! Unit system (MIDAS Gen "Unit System" parity).
//!
//! The **model is SI internally** — metres, newtons, joules, degrees Celsius
//! — exactly like the rest of the app.  A [`UnitSystem`] only changes how
//! those values are *displayed and typed*: every input field converts from
//! the active unit into SI on write and from SI into the active unit on
//! read.  Nothing in the solver, the model or the file format depends on the
//! choice.
//!
//! The three quantity groups the dialog exposes are **length**, **force
//! (mass)** and **heat (energy)** — the same three columns as MIDAS Gen —
//! plus a temperature group for the thermal dialogs.
//!
//! ```text
//! length   m   cm   mm   ft   in
//! force    N   kN   kgf  tonf lbf  kips      (mass in parentheses)
//! heat     cal kcal  J    kJ   Btu
//! temp     摄氏 (℃)    华氏 (℉)
//! ```

/// Length units, with their exact conversion to metres.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LengthUnit {
    /// Metre (`m`) — the SI base unit.
    M,
    /// Centimetre (`cm`).
    Cm,
    /// Millimetre (`mm`).
    Mm,
    /// Foot (`ft`).
    Ft,
    /// Inch (`in`).
    In,
}

impl LengthUnit {
    /// All units in dialog order.
    pub const ALL: [LengthUnit; 5] = [
        LengthUnit::M,
        LengthUnit::Cm,
        LengthUnit::Mm,
        LengthUnit::Ft,
        LengthUnit::In,
    ];

    /// Metres per unit.
    pub const fn to_m(self) -> f64 {
        match self {
            LengthUnit::M => 1.0,
            LengthUnit::Cm => 1.0e-2,
            LengthUnit::Mm => 1.0e-3,
            LengthUnit::Ft => 0.3048,
            LengthUnit::In => 0.0254,
        }
    }

    /// Convert a value in this unit to metres.
    pub fn to_metres(self, v: f64) -> f64 {
        v * self.to_m()
    }

    /// Convert metres to a value in this unit.
    pub fn from_metres(self, m: f64) -> f64 {
        m / self.to_m()
    }

    /// Dialog / status label.
    pub const fn label(self) -> &'static str {
        match self {
            LengthUnit::M => "m",
            LengthUnit::Cm => "cm",
            LengthUnit::Mm => "mm",
            LengthUnit::Ft => "ft",
            LengthUnit::In => "in",
        }
    }

    /// Whether the unit is metric (m / cm / mm).
    pub const fn is_metric(self) -> bool {
        matches!(self, LengthUnit::M | LengthUnit::Cm | LengthUnit::Mm)
    }
}

/// Force units, with their exact conversion to newtons.
///
/// The parenthesised name in the dialog is the matching **mass** unit
/// (`kg`, `ton`, `lb`, `kips/g`) — MIDAS Gen shows both because the force
/// and mass columns share one selector in a gravity field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ForceUnit {
    /// Newton (`N`), mass `kg`.
    N,
    /// Kilonewton (`kN`), mass `ton`.
    Kn,
    /// Kilogram-force (`kgf`), mass `kg`.
    Kgf,
    /// Tonne-force (`tonf`), mass `ton`.
    Tonf,
    /// Pound-force (`lbf`), mass `lb`.
    Lbf,
    /// Kilopound-force (`kips`), mass `kips/g`.
    Kips,
}

impl ForceUnit {
    /// All units in dialog order.
    pub const ALL: [ForceUnit; 6] = [
        ForceUnit::N,
        ForceUnit::Kn,
        ForceUnit::Kgf,
        ForceUnit::Tonf,
        ForceUnit::Lbf,
        ForceUnit::Kips,
    ];

    /// Newtons per unit.
    pub const fn to_n(self) -> f64 {
        match self {
            ForceUnit::N => 1.0,
            ForceUnit::Kn => 1.0e3,
            ForceUnit::Kgf => 9.806_65,
            ForceUnit::Tonf => 9.806_65e3,
            ForceUnit::Lbf => 4.448_221_615_260_5,
            ForceUnit::Kips => 4.448_221_615_260_5e3,
        }
    }

    /// Convert a value in this unit to newtons.
    pub fn to_newtons(self, v: f64) -> f64 {
        v * self.to_n()
    }

    /// Convert newtons to a value in this unit.
    pub fn from_newtons(self, n: f64) -> f64 {
        n / self.to_n()
    }

    /// Dialog / status label (`kN`, `kgf`, …).
    pub const fn label(self) -> &'static str {
        match self {
            ForceUnit::N => "N",
            ForceUnit::Kn => "kN",
            ForceUnit::Kgf => "kgf",
            ForceUnit::Tonf => "tonf",
            ForceUnit::Lbf => "lbf",
            ForceUnit::Kips => "kips",
        }
    }

    /// The matching mass label, shown in parentheses in the dialog.
    pub const fn mass_label(self) -> &'static str {
        match self {
            ForceUnit::N | ForceUnit::Kgf => "kg",
            ForceUnit::Kn | ForceUnit::Tonf => "ton",
            ForceUnit::Lbf => "lb",
            ForceUnit::Kips => "kips/g",
        }
    }
}

/// Heat / energy units, with their exact conversion to joules.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnergyUnit {
    /// Calorie (`cal`).
    Cal,
    /// Kilocalorie (`kcal`).
    Kcal,
    /// Joule (`J`) — the SI base unit.
    J,
    /// Kilojoule (`kJ`).
    Kj,
    /// British thermal unit (`Btu`).
    Btu,
}

impl EnergyUnit {
    /// All units in dialog order.
    pub const ALL: [EnergyUnit; 5] = [
        EnergyUnit::Cal,
        EnergyUnit::Kcal,
        EnergyUnit::J,
        EnergyUnit::Kj,
        EnergyUnit::Btu,
    ];

    /// Joules per unit.
    pub const fn to_j(self) -> f64 {
        match self {
            EnergyUnit::Cal => 4.184,
            EnergyUnit::Kcal => 4.184e3,
            EnergyUnit::J => 1.0,
            EnergyUnit::Kj => 1.0e3,
            EnergyUnit::Btu => 1_055.055_852_62,
        }
    }

    /// Convert a value in this unit to joules.
    pub fn to_joules(self, v: f64) -> f64 {
        v * self.to_j()
    }

    /// Convert joules to a value in this unit.
    pub fn from_joules(self, j: f64) -> f64 {
        j / self.to_j()
    }

    /// Dialog / status label.
    pub const fn label(self) -> &'static str {
        match self {
            EnergyUnit::Cal => "cal",
            EnergyUnit::Kcal => "kcal",
            EnergyUnit::J => "J",
            EnergyUnit::Kj => "kJ",
            EnergyUnit::Btu => "Btu",
        }
    }
}

/// Temperature units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TempUnit {
    /// Degrees Celsius (`℃`), the app's internal unit.
    Celsius,
    /// Degrees Fahrenheit (`℉`).
    Fahrenheit,
}

impl TempUnit {
    /// All units in dialog order.
    pub const ALL: [TempUnit; 2] = [TempUnit::Celsius, TempUnit::Fahrenheit];

    /// Convert a value in this unit to degrees Celsius.
    pub fn to_celsius(self, v: f64) -> f64 {
        match self {
            TempUnit::Celsius => v,
            TempUnit::Fahrenheit => (v - 32.0) * 5.0 / 9.0,
        }
    }

    /// Convert degrees Celsius to a value in this unit.
    pub fn from_celsius(self, c: f64) -> f64 {
        match self {
            TempUnit::Celsius => c,
            TempUnit::Fahrenheit => c * 9.0 / 5.0 + 32.0,
        }
    }

    /// Dialog / status label.
    pub const fn label(self) -> &'static str {
        match self {
            TempUnit::Celsius => "摄氏 (℃)",
            TempUnit::Fahrenheit => "华氏 (℉)",
        }
    }

    /// Short label for the status bar.
    pub const fn short(self) -> &'static str {
        match self {
            TempUnit::Celsius => "℃",
            TempUnit::Fahrenheit => "℉",
        }
    }
}

/// The active unit system: one selection per quantity.
///
/// This is **display state only** — the model, the solver and the project
/// file stay SI regardless of what is selected here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnitSystem {
    /// Length unit for coordinates, lengths and section dimensions.
    pub length: LengthUnit,
    /// Force unit for loads and reactions.
    pub force: ForceUnit,
    /// Heat / energy unit for the thermal surfaces.
    pub energy: EnergyUnit,
    /// Temperature unit for the thermal surfaces.
    pub temperature: TempUnit,
}

impl Default for UnitSystem {
    fn default() -> Self {
        Self::SI
    }
}

impl UnitSystem {
    /// The default (SI) system: `m`, `N`, `J`, `℃`.
    pub const SI: UnitSystem = UnitSystem {
        length: LengthUnit::M,
        force: ForceUnit::N,
        energy: EnergyUnit::J,
        temperature: TempUnit::Celsius,
    };

    /// Length label for field captions (`m`, `mm`, …).
    pub const fn length_label(self) -> &'static str {
        self.length.label()
    }

    /// Force label for field captions (`N`, `kN`, …).
    pub const fn force_label(self) -> &'static str {
        self.force.label()
    }

    /// Metres → display value.
    pub fn len(self, metres: f64) -> f64 {
        self.length.from_metres(metres)
    }

    /// Display value → metres.
    pub fn metres(self, v: f64) -> f64 {
        self.length.to_metres(v)
    }

    /// Newtons → display value.
    pub fn force(self, newtons: f64) -> f64 {
        self.force.from_newtons(newtons)
    }

    /// Display value → newtons.
    pub fn newtons(self, v: f64) -> f64 {
        self.force.to_newtons(v)
    }

    /// Joules → display value.
    pub fn energy(self, joules: f64) -> f64 {
        self.energy.from_joules(joules)
    }

    /// Display value → joules.
    pub fn joules(self, v: f64) -> f64 {
        self.energy.to_joules(v)
    }

    /// Celsius → display value.
    pub fn temp(self, celsius: f64) -> f64 {
        self.temperature.from_celsius(celsius)
    }

    /// Display value → Celsius.
    pub fn celsius(self, v: f64) -> f64 {
        self.temperature.to_celsius(v)
    }

    /// Force-per-length label (`N/m`, `kN/m`, …) for distributed loads.
    pub fn force_per_length_label(self) -> String {
        format!("{}/{}", self.force.label(), self.length.label())
    }

    /// Moment label (`N·m`, `kN·mm`, …) — force × length.
    pub fn moment_label(self) -> String {
        format!("{}\u{00b7}{}", self.force.label(), self.length.label())
    }

    /// Convert a moment value (SI `N·m`) into the display unit.
    ///
    /// A moment is force × length, so the factor is the product of both.
    pub fn moment(self, newton_metres: f64) -> f64 {
        newton_metres / (self.force.to_n() * self.length.to_m())
    }

    /// Convert a displayed moment value back into SI `N·m`.
    pub fn newton_metres(self, v: f64) -> f64 {
        v * self.force.to_n() * self.length.to_m()
    }

    /// Convert a force-per-length value (SI `N/m`) into the display unit.
    pub fn force_per_length(self, newtons_per_metre: f64) -> f64 {
        newtons_per_metre / (self.force.to_n() / self.length.to_m())
    }

    /// Convert a displayed force-per-length value back into SI `N/m`.
    pub fn newtons_per_metre(self, v: f64) -> f64 {
        v * (self.force.to_n() / self.length.to_m())
    }

    /// Area label (`m²`, `mm²`, …).
    pub fn area_label(self) -> String {
        format!("{}²", self.length.label())
    }

    /// Second moment of area label (`m⁴`, `mm⁴`, …).
    pub fn inertia_label(self) -> String {
        format!("{}⁴", self.length.label())
    }

    /// `true` when the system is the SI default.
    pub fn is_si(self) -> bool {
        self == Self::SI
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn length_round_trips() {
        for unit in LengthUnit::ALL {
            for v in [0.0, 1.0, 12.5, -3.25] {
                let m = unit.to_metres(v);
                assert!((unit.from_metres(m) - v).abs() < 1e-12 * (1.0 + v.abs()));
            }
        }
        // Exact anchors: 1 in = 0.0254 m, 1 ft = 12 in.
        assert!((LengthUnit::In.to_metres(1.0) - 0.0254).abs() < 1e-15);
        assert!((LengthUnit::Ft.to_metres(1.0) - 12.0 * 0.0254).abs() < 1e-15);
    }

    #[test]
    fn force_round_trips() {
        for unit in ForceUnit::ALL {
            for v in [0.0, 1.0, 250.0, -9.5] {
                let n = unit.to_newtons(v);
                assert!((unit.from_newtons(n) - v).abs() < 1e-12 * (1.0 + v.abs()));
            }
        }
        // 1 kip = 1000 lbf; 1 tonf = 1000 kgf.
        assert!(
            (ForceUnit::Kips.to_newtons(1.0) - 1000.0 * ForceUnit::Lbf.to_newtons(1.0)).abs()
                < 1e-9
        );
        assert!(
            (ForceUnit::Tonf.to_newtons(1.0) - 1000.0 * ForceUnit::Kgf.to_newtons(1.0)).abs()
                < 1e-9
        );
    }

    #[test]
    fn energy_and_temperature_round_trip() {
        for unit in EnergyUnit::ALL {
            let j = unit.to_joules(3.0);
            assert!((unit.from_joules(j) - 3.0).abs() < 1e-12);
        }
        // 1 kcal = 1000 cal; water's freezing point is 32 ℉.
        assert!(
            (EnergyUnit::Kcal.to_joules(1.0) - 1000.0 * EnergyUnit::Cal.to_joules(1.0)).abs()
                < 1e-9
        );
        assert!((TempUnit::Fahrenheit.to_celsius(32.0)).abs() < 1e-12);
        assert!((TempUnit::Fahrenheit.from_celsius(0.0) - 32.0).abs() < 1e-12);
    }

    #[test]
    fn derived_labels_follow_the_selection() {
        let si = UnitSystem::SI;
        assert_eq!(si.moment_label(), "N\u{00b7}m");
        assert_eq!(si.force_per_length_label(), "N/m");
        assert_eq!(si.area_label(), "m²");
        assert_eq!(si.inertia_label(), "m⁴");

        let kn_mm = UnitSystem {
            length: LengthUnit::Mm,
            force: ForceUnit::Kn,
            ..UnitSystem::SI
        };
        assert_eq!(kn_mm.moment_label(), "kN\u{00b7}mm");
        assert_eq!(kn_mm.force_per_length_label(), "kN/mm");
        assert_eq!(kn_mm.area_label(), "mm²");
    }

    #[test]
    fn derived_conversions_are_products_of_the_factors() {
        // 1 N·m in kN·mm is 1 kN·mm (1 N = 1e-3 kN, 1 m = 1e3 mm).
        let kn_mm = UnitSystem {
            length: LengthUnit::Mm,
            force: ForceUnit::Kn,
            ..UnitSystem::SI
        };
        assert!((kn_mm.moment(1.0) - 1.0).abs() < 1e-15);
        assert!((kn_mm.newton_metres(1.0) - 1.0).abs() < 1e-15);
        // 1 N/m in kN/m is 1e-3.
        let kn_m = UnitSystem {
            length: LengthUnit::M,
            force: ForceUnit::Kn,
            ..UnitSystem::SI
        };
        assert!((kn_m.force_per_length(1.0) - 1.0e-3).abs() < 1e-18);
        assert!((kn_m.newtons_per_metre(1.0e-3) - 1.0).abs() < 1e-15);
    }

    #[test]
    fn si_is_the_default() {
        assert!(UnitSystem::default().is_si());
        assert_eq!(UnitSystem::default().length_label(), "m");
        assert_eq!(UnitSystem::default().force_label(), "N");
    }
}
