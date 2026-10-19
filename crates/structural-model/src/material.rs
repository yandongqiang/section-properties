//! Materials and their constitutive constants.

use crate::ids::MaterialId;
use serde::{Deserialize, Serialize};

/// An isotropic linear-elastic material.
///
/// All values are SI:
///
/// | Field | Unit |
/// |---|---|
/// | `e` | Pa |
/// | `nu` | – |
/// | `rho` | kg/m³ |
/// | `g` | Pa |
/// | `thermal_expansion` | 1/K |
///
/// If `g` is `None`, the shear modulus is derived as
/// `E / (2 * (1 + nu))`. That rule is implemented by
/// [`Material::shear_modulus`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Material {
    pub id: MaterialId,
    pub name: String,
    /// Young's modulus in Pa.
    pub e: f64,
    /// Poisson's ratio.
    pub nu: f64,
    /// Mass density in kg/m³.
    pub rho: f64,
    /// Optional explicit shear modulus in Pa.
    ///
    /// When `None`, use [`Material::shear_modulus`] to derive it from `E` and `nu`.
    #[serde(default)]
    pub g: Option<f64>,
    /// Coefficient of thermal expansion in 1/K. `0.0` means unspecified.
    #[serde(default)]
    pub thermal_expansion: f64,
}

impl Material {
    /// Creates a material with an explicit id, no explicit `G`, and zero
    /// thermal expansion.
    pub fn new(id: MaterialId, name: impl Into<String>, e: f64, nu: f64, rho: f64) -> Self {
        Self {
            id,
            name: name.into(),
            e,
            nu,
            rho,
            g: None,
            thermal_expansion: 0.0,
        }
    }

    /// Sets an explicit shear modulus, overriding the derived value.
    pub fn with_shear_modulus(mut self, g: f64) -> Self {
        self.g = Some(g);
        self
    }

    /// Sets the coefficient of thermal expansion in 1/K.
    pub fn with_thermal_expansion(mut self, alpha: f64) -> Self {
        self.thermal_expansion = alpha;
        self
    }

    /// Returns the explicit shear modulus when present, otherwise
    /// `E / (2 * (1 + nu))`.
    pub fn shear_modulus(&self) -> f64 {
        self.g.unwrap_or_else(|| self.e / (2.0 * (1.0 + self.nu)))
    }
}
