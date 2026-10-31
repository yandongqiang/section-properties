//! Standard design-vehicle presets for bridge loading codes.
//!
//! Each [`VehiclePreset`] variant corresponds to a specific design vehicle
//! from a major bridge design code.  The preset provides the axle layout
//! (point loads) and, where applicable, a companion uniform lane load.
//!
//! # Supported codes
//!
//! | Preset | Code | Description |
//! |--------|------|-------------|
//! | `Hl93Truck` | AASHTO LRFD | HL-93 design truck (3 axles, 325 kN) |
//! | `Hl93Tandem` | AASHTO LRFD | HL-93 design tandem (2 axles, 220 kN) |
//! | `En1991Lm1Tandem` | EN 1991-2 | LM1 tandem (TS, 2 × 300 kN) |
//! | `GbHighwayI` | JTG D60-2015 | 公路-Ⅰ级 concentrated load (P = 360 kN) |
//! | `GbFatigueTruck` | JTG D60-2015 | 公路-Ⅰ级 standard fatigue vehicle |
//! | `As5100M1600` | AS 5100.2 | M1600 design truck (4 axles) |
//!
//! # Units
//!
//! Axle magnitudes are in **Newtons (N)** and offsets in **metres (m)**,
//! matching [`crate::moving_load::Axle`].  The uniform lane load, when
//! present, is in **N/m**.

use crate::moving_load::{Axle, Vehicle};
use crate::FemError;

/// A standard design-vehicle preset from a major bridge loading code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VehiclePreset {
    /// AASHTO LRFD HL-93 design truck: 35 + 145 + 145 kN, variable axle
    /// spacing (4.3 m front, 9.0 m rear — the code's maximum).
    Hl93Truck,
    /// AASHTO LRFD HL-93 design tandem: 2 × 110 kN, 1.2 m spacing.
    Hl93Tandem,
    /// EN 1991-2 Load Model 1 tandem (TS): 2 × 300 kN, 1.2 m spacing
    /// (α_Q1 = 1.0 for Load Class 1).
    En1991Lm1Tandem,
    /// JTG D60-2015 公路-Ⅰ级 concentrated load: P = 360 kN (single axle).
    /// Used together with the 10.5 kN/m uniform lane load.
    GbHighwayI,
    /// JTG D60-2015 公路-Ⅰ级 standard fatigue vehicle: a 4-axle truck
    /// with the axle weights and spacings specified in the code.
    GbFatigueTruck,
    /// AS 5100.2 M1600 design truck: 60 + 120 + 120 + 60 kN.
    As5100M1600,
}

/// The companion uniform lane load (if any) for a preset.
///
/// Most design vehicles are paired with a uniformly distributed load that
/// occupies the same lane.  The uniform load is **not** part of the moving
/// [`Vehicle`] — it is a static load applied to the lane members — but it
/// is provided here so the UI can display (and optionally apply) it.
#[derive(Debug, Clone, PartialEq)]
pub struct StandardLoad {
    /// The moving point-load vehicle.
    pub vehicle: Vehicle,
    /// Companion uniform lane load in **N/m**, or `None` when the preset
    /// is a pure vehicle (e.g. the fatigue truck).
    pub uniform_load: Option<f64>,
}

impl VehiclePreset {
    /// All presets in display order.
    pub const ALL: [VehiclePreset; 6] = [
        VehiclePreset::Hl93Truck,
        VehiclePreset::Hl93Tandem,
        VehiclePreset::En1991Lm1Tandem,
        VehiclePreset::GbHighwayI,
        VehiclePreset::GbFatigueTruck,
        VehiclePreset::As5100M1600,
    ];

    /// Human-readable label for the preset menu.
    pub const fn label(self) -> &'static str {
        match self {
            VehiclePreset::Hl93Truck => "AASHTO HL-93 Truck",
            VehiclePreset::Hl93Tandem => "AASHTO HL-93 Tandem",
            VehiclePreset::En1991Lm1Tandem => "EN 1991 LM1 Tandem (TS)",
            VehiclePreset::GbHighwayI => "JTG D60 \u{516c}\u{8def}-\u{2160}\u{7ea7} (P=360 kN)",
            VehiclePreset::GbFatigueTruck => "JTG D60 \u{516c}\u{8def}-\u{2160}\u{7ea7} Fatigue",
            VehiclePreset::As5100M1600 => "AS 5100 M1600 Truck",
        }
    }

    /// One-line description of the vehicle.
    pub const fn description(self) -> &'static str {
        match self {
            VehiclePreset::Hl93Truck => "35+145+145 kN, 4.3+9.0 m spacing",
            VehiclePreset::Hl93Tandem => "2\u{00d7}110 kN, 1.2 m spacing",
            VehiclePreset::En1991Lm1Tandem => "2\u{00d7}300 kN, 1.2 m spacing (\u{03b1}Q1=1.0)",
            VehiclePreset::GbHighwayI => "P=360 kN + q=10.5 kN/m lane load",
            VehiclePreset::GbFatigueTruck => "4-axle fatigue vehicle (200 kN total)",
            VehiclePreset::As5100M1600 => "60+120+120+60 kN, 3.0+1.2+3.0 m",
        }
    }

    /// The companion uniform lane load in **N/m**, or `None`.
    pub const fn uniform_load_n_per_m(self) -> Option<f64> {
        match self {
            VehiclePreset::Hl93Truck | VehiclePreset::Hl93Tandem => Some(9_300.0),
            VehiclePreset::En1991Lm1Tandem => Some(9_000.0),
            VehiclePreset::GbHighwayI => Some(10_500.0),
            VehiclePreset::GbFatigueTruck => None,
            VehiclePreset::As5100M1600 => None,
        }
    }

    /// Axle layout as `(offset_m, magnitude_N)` pairs, suitable for the
    /// viewport-poc `MovingLoadState.axles` field.
    pub fn axle_list(self) -> Vec<(f64, f64)> {
        match self {
            VehiclePreset::Hl93Truck => {
                vec![(0.0, 35_000.0), (4.3, 145_000.0), (13.3, 145_000.0)]
            }
            VehiclePreset::Hl93Tandem => vec![(0.0, 110_000.0), (1.2, 110_000.0)],
            VehiclePreset::En1991Lm1Tandem => vec![(0.0, 300_000.0), (1.2, 300_000.0)],
            VehiclePreset::GbHighwayI => vec![(0.0, 360_000.0)],
            VehiclePreset::GbFatigueTruck => {
                vec![
                    (0.0, 20_000.0),
                    (1.8, 80_000.0),
                    (5.8, 80_000.0),
                    (7.6, 20_000.0),
                ]
            }
            VehiclePreset::As5100M1600 => {
                vec![
                    (0.0, 60_000.0),
                    (3.0, 120_000.0),
                    (4.2, 120_000.0),
                    (7.2, 60_000.0),
                ]
            }
        }
    }

    /// Build the full [`StandardLoad`] (vehicle + optional uniform load).
    pub fn build(self) -> Result<StandardLoad, FemError> {
        let axles: Vec<Axle> = self
            .axle_list()
            .into_iter()
            .map(|(offset, magnitude)| Axle::new(offset, magnitude))
            .collect::<Result<Vec<_>, _>>()?;
        let vehicle = Vehicle::new(axles)?;
        Ok(StandardLoad {
            vehicle,
            uniform_load: self.uniform_load_n_per_m(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_presets_build_valid_vehicles() {
        for &preset in &VehiclePreset::ALL {
            let load = preset.build().expect("preset must build");
            assert!(!load.vehicle.axles().is_empty());
            assert!(load.vehicle.total_load() > 0.0);
        }
    }

    #[test]
    fn hl93_truck_has_three_axles_total_325kn() {
        let load = VehiclePreset::Hl93Truck.build().unwrap();
        assert_eq!(load.vehicle.axles().len(), 3);
        assert!((load.vehicle.total_load() - 325_000.0).abs() < 1.0);
    }

    #[test]
    fn hl93_tandem_has_two_axles_total_220kn() {
        let load = VehiclePreset::Hl93Tandem.build().unwrap();
        assert_eq!(load.vehicle.axles().len(), 2);
        assert!((load.vehicle.total_load() - 220_000.0).abs() < 1.0);
    }

    #[test]
    fn en1991_lm1_tandem_has_two_axles_total_600kn() {
        let load = VehiclePreset::En1991Lm1Tandem.build().unwrap();
        assert_eq!(load.vehicle.axles().len(), 2);
        assert!((load.vehicle.total_load() - 600_000.0).abs() < 1.0);
    }

    #[test]
    fn gb_highway_i_is_single_360kn_axle() {
        let load = VehiclePreset::GbHighwayI.build().unwrap();
        assert_eq!(load.vehicle.axles().len(), 1);
        assert!((load.vehicle.total_load() - 360_000.0).abs() < 1.0);
    }

    #[test]
    fn gb_highway_i_has_lane_load() {
        assert_eq!(VehiclePreset::GbHighwayI.uniform_load_n_per_m(), Some(10_500.0));
    }

    #[test]
    fn hl93_has_lane_load() {
        assert_eq!(VehiclePreset::Hl93Truck.uniform_load_n_per_m(), Some(9_300.0));
        assert_eq!(VehiclePreset::Hl93Tandem.uniform_load_n_per_m(), Some(9_300.0));
    }

    #[test]
    fn en1991_has_lane_load() {
        assert_eq!(
            VehiclePreset::En1991Lm1Tandem.uniform_load_n_per_m(),
            Some(9_000.0)
        );
    }

    #[test]
    fn fatigue_truck_has_no_lane_load() {
        assert_eq!(VehiclePreset::GbFatigueTruck.uniform_load_n_per_m(), None);
    }

    #[test]
    fn gb_fatigue_truck_has_four_axles() {
        let load = VehiclePreset::GbFatigueTruck.build().unwrap();
        assert_eq!(load.vehicle.axles().len(), 4);
    }

    #[test]
    fn as5100_m1600_has_four_axles_total_360kn() {
        let load = VehiclePreset::As5100M1600.build().unwrap();
        assert_eq!(load.vehicle.axles().len(), 4);
        assert!((load.vehicle.total_load() - 360_000.0).abs() < 1.0);
    }

    #[test]
    fn axle_list_matches_build() {
        for &preset in &VehiclePreset::ALL {
            let list = preset.axle_list();
            let load = preset.build().unwrap();
            assert_eq!(list.len(), load.vehicle.axles().len());
            for (i, &(offset, mag)) in list.iter().enumerate() {
                assert!((load.vehicle.axles()[i].offset() - offset).abs() < 1e-12);
                assert!((load.vehicle.axles()[i].magnitude() - mag).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn all_labels_are_nonempty() {
        for &preset in &VehiclePreset::ALL {
            assert!(!preset.label().is_empty());
            assert!(!preset.description().is_empty());
        }
    }
}
