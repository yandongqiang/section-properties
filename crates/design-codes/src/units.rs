//! The single millimetre → SI conversion boundary.
//!
//! Section data in this repository is often millimetre-based while all design
//! arithmetic is strictly SI. Rather than scattering `1e-3` factors through the
//! checks, **all** section conversion happens in [`SteelSectionMm::to_si`].
//! Nothing else in this crate applies a length unit conversion.
//!
//! Conversion factors (exact, by definition of the SI prefixes):
//!
//! | Quantity | mm unit | SI unit | factor |
//! |---|---|---|---|
//! | length | mm | m | `1e-3` |
//! | area | mm² | m² | `1e-6` |
//! | section modulus | mm³ | m³ | `1e-9` |
//! | second moment of area | mm⁴ | m⁴ | `1e-12` |
//! | torsion constant | mm⁴ | m⁴ | `1e-12` |
//! | warping constant | mm⁶ | m⁶ | `1e-18` |

use crate::SteelSection;

/// Millimetres per metre.
pub const MM_PER_M: f64 = 1.0e3;
/// Square millimetres per square metre (`1e-6` m² per mm²).
pub const MM2_TO_M2: f64 = 1.0e-6;
/// Cubic millimetres per cubic metre (`1e-9` m³ per mm³).
pub const MM3_TO_M3: f64 = 1.0e-9;
/// Millimetres to the fourth per metre to the fourth (`1e-12` m⁴ per mm⁴).
pub const MM4_TO_M4: f64 = 1.0e-12;
/// Millimetres to the sixth per metre to the sixth (`1e-18` m⁶ per mm⁶).
pub const MM6_TO_M6: f64 = 1.0e-18;
/// Millimetres to metres.
pub const MM_TO_M: f64 = 1.0e-3;

/// Section properties expressed in millimetres, for input at the boundary.
///
/// Construct this from a millimetre-based section (for example the values
/// printed in a steel section catalogue), then call [`Self::to_si`] exactly
/// once. Do not pass these numbers to [`crate::check_member`] directly.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SteelSectionMm {
    /// Gross area `A` \[mm²\].
    pub area: f64,
    /// Net area `A_n` \[mm²\].
    pub area_net: f64,
    /// Section modulus about the major axis `W_y` \[mm³\].
    pub wy: f64,
    /// Section modulus about the minor axis `W_z` \[mm³\].
    pub wz: f64,
    /// Second moment of area about the major axis `I_y` \[mm⁴\].
    pub iy: f64,
    /// Second moment of area about the minor axis `I_z` \[mm⁴\].
    pub iz: f64,
    /// Static moment of area about the major-axis neutral axis `S_y` \[mm³\].
    pub sy: f64,
    /// Static moment of area about the minor-axis neutral axis `S_z` \[mm³\].
    pub sz: f64,
    /// Web thickness `t_w` \[mm\].
    pub tw: f64,
    /// Web depth between flange roots `h_w` \[mm\].
    pub hw: f64,
    /// Half flange width `b_f` \[mm\]. `0.0` for sections without flanges.
    pub bf: f64,
    /// Flange thickness `t_f` \[mm\]. `0.0` for sections without flanges.
    pub tf: f64,
    /// St. Venant torsion constant `J` \[mm⁴\]. `0.0` when not available.
    pub j: f64,
    /// Warping constant `I_w` \[mm⁶\]. `0.0` when not available.
    pub iw: f64,
}

impl SteelSectionMm {
    /// Construct from millimetre values.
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
        bf: f64,
        tf: f64,
        j: f64,
        iw: f64,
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
            bf,
            tf,
            j,
            iw,
        }
    }

    /// Convert every field to SI (m, m², m³, m⁴, m⁶).
    ///
    /// This is the **only** function in the crate that converts section units.
    #[must_use]
    pub fn to_si(self) -> SteelSection {
        SteelSection {
            area: self.area * MM2_TO_M2,
            area_net: self.area_net * MM2_TO_M2,
            wy: self.wy * MM3_TO_M3,
            wz: self.wz * MM3_TO_M3,
            iy: self.iy * MM4_TO_M4,
            iz: self.iz * MM4_TO_M4,
            sy: self.sy * MM3_TO_M3,
            sz: self.sz * MM3_TO_M3,
            tw: self.tw * MM_TO_M,
            hw: self.hw * MM_TO_M,
            bf: self.bf * MM_TO_M,
            tf: self.tf * MM_TO_M,
            j: self.j * MM4_TO_M4,
            iw: self.iw * MM6_TO_M6,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn factors_are_the_expected_powers_of_ten() {
        assert_eq!(MM_TO_M, 1.0e-3);
        assert_eq!(MM2_TO_M2, 1.0e-6);
        assert_eq!(MM3_TO_M3, 1.0e-9);
        assert_eq!(MM4_TO_M4, 1.0e-12);
    }

    #[test]
    fn each_dimension_converts_with_its_own_power() {
        let si = SteelSectionMm::new(
            1.0e6, 1.0e6, 1.0e9, 1.0e9, 1.0e12, 1.0e12, 5.0e8, 2.0e8, 1.0e3, 1.0e3, 75.0, 10.0,
            1.0e12, 1.0e18,
        )
        .to_si();
        assert_eq!(si.area, 1.0);
        assert_eq!(si.area_net, 1.0);
        assert_eq!(si.wy, 1.0);
        assert_eq!(si.wz, 1.0);
        assert_eq!(si.iy, 1.0);
        assert_eq!(si.iz, 1.0);
        // The static moments are mm³ like the moduli, so they use the *same*
        // factor — a m³/mm³ slip would scale `V·S/(I·t_w)` by 1000.
        assert_eq!(si.sy, 0.5);
        assert_eq!(si.sz, 0.2);
        assert_eq!(si.tw, 1.0);
        assert_eq!(si.hw, 1.0);
        // New fields: bf/tf are lengths (mm→m), J is mm⁴→m⁴, Iw is mm⁶→m⁶.
        assert_eq!(si.bf, 0.075);
        assert_eq!(si.tf, 0.01);
        assert_eq!(si.j, 1.0);
        assert_eq!(si.iw, 1.0);
    }
}
