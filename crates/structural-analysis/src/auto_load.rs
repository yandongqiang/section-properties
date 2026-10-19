//! Code-based automatic lateral load generation.
//!
//! This module generates **story-level lateral forces** from building codes and
//! converts them into global nodal loads on a [`FrameModel3D`].  Two families
//! are provided:
//!
//! - [`SeismicLoad`] — equivalent lateral force (ELF) seismic base shear and
//!   vertical distribution, supporting ASCE 7 and GB 50011 (Chinese code).
//! - [`WindLoad`] — static wind pressure at each story.
//!
//! Both types are *pure* load generators: they compute scalar story forces and
//! do not touch a model.  [`apply_lateral_forces`] maps those forces onto
//! nodes of a [`FrameModel3D`] along a chosen global axis.
//!
//! # Units
//!
//! The library is unit-agnostic.  With SI inputs (heights in m, weights in N,
//! speeds in m/s, air density in kg/m³, areas in m²) the resulting forces are
//! in N.
//!
//! # Conventions
//!
//! - Stories are listed from the **bottom to the top**; `height` is the
//!   elevation of the story above the base.
//! - `weight` is the seismic/gravity weight attributed to that story.
//! - Story forces act horizontally; the direction is chosen at application
//!   time via [`GlobalAxis`].
//!
//! # Example
//!
//! ```
//! # use structural_analysis::{Story, SeismicLoad, SeismicCode};
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let stories = vec![
//!     Story::new(3.0, 1.0e6)?,
//!     Story::new(6.0, 1.0e6)?,
//! ];
//! let seismic = SeismicLoad::new(
//!     stories,
//!     0.4,                       // fundamental period T (s)
//!     1.0,                       // importance factor Ie
//!     8.0,                       // response modification R
//!     SeismicCode::Asce7 { sds: 1.0, sd1: None },
//! );
//! let v = seismic.base_shear();
//! let forces = seismic.story_forces();
//! assert!((forces.iter().sum::<f64>() - v).abs() < 1e-6);
//! # Ok(())
//! # }
//! ```

use crate::beam_fem::FemError;
use crate::frame3d::FrameModel3D;

// ---------------------------------------------------------------------------
// GlobalAxis
// ---------------------------------------------------------------------------

/// A global coordinate axis, used to orient lateral (story) forces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GlobalAxis {
    /// Global X.
    X,
    /// Global Y.
    Y,
    /// Global Z.
    Z,
}

impl GlobalAxis {
    /// Return `(fx, fy, fz)`, with `force` applied along this axis.
    pub fn components(self, force: f64) -> (f64, f64, f64) {
        match self {
            Self::X => (force, 0.0, 0.0),
            Self::Y => (0.0, force, 0.0),
            Self::Z => (0.0, 0.0, force),
        }
    }
}

// ---------------------------------------------------------------------------
// Story
// ---------------------------------------------------------------------------

/// One building story: an elevation and the weight attributed to it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Story {
    height: f64,
    weight: f64,
}

impl Story {
    /// Create a story at `height` (elevation above the base) carrying `weight`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `height` is non-finite or negative, or if
    /// `weight` is non-finite or negative.
    pub fn new(height: f64, weight: f64) -> Result<Self, FemError> {
        if !height.is_finite() || height < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "story height must be finite and non-negative, got {height}"
            )));
        }
        if !weight.is_finite() || weight < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "story weight must be finite and non-negative, got {weight}"
            )));
        }
        Ok(Self { height, weight })
    }

    /// Elevation of the story above the base.
    pub fn height(&self) -> f64 {
        self.height
    }

    /// Weight attributed to the story.
    pub fn weight(&self) -> f64 {
        self.weight
    }
}

// ---------------------------------------------------------------------------
// SeismicLoad
// ---------------------------------------------------------------------------

/// Seismic design code selector for [`SeismicLoad`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SeismicCode {
    /// ASCE 7 equivalent lateral force procedure.
    ///
    /// `sds` is the design spectral response acceleration at short periods
    /// (in units of g).  `sd1`, when supplied, is the design spectral response
    /// acceleration at a period of 1 s and enables the period-dependent upper
    /// bound `Cs ≤ SD1 / (T · (R / Ie))`.
    Asce7 {
        /// Design short-period spectral acceleration (g).
        sds: f64,
        /// Design 1-second spectral acceleration (g), optional.
        sd1: Option<f64>,
    },
    /// GB 50011 equivalent lateral force procedure.
    ///
    /// `alpha1` is the seismic influence coefficient at the fundamental period
    /// (from the design spectrum); the caller evaluates it from the site
    /// parameters.
    Gb50011 {
        /// Seismic influence coefficient at the fundamental period.
        alpha1: f64,
    },
}

/// Equivalent lateral force (ELF) seismic load.
///
/// Computes the base shear and its vertical distribution over the stories.
/// See the [module documentation](self) for conventions.
#[derive(Debug, Clone)]
pub struct SeismicLoad {
    stories: Vec<Story>,
    period: f64,
    importance_factor: f64,
    response_modification: f64,
    code: SeismicCode,
}

impl SeismicLoad {
    /// Create a seismic ELF load.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `stories` is empty, if `period` is
    /// non-finite or negative, if `importance_factor` is non-finite or
    /// non-positive, if `response_modification` is non-finite or non-positive,
    /// or if the code parameters are out of range.
    pub fn new(
        stories: Vec<Story>,
        period: f64,
        importance_factor: f64,
        response_modification: f64,
        code: SeismicCode,
    ) -> Self {
        Self {
            stories,
            period,
            importance_factor,
            response_modification,
            code,
        }
    }

    /// Total seismic weight `W = Σ wi`.
    pub fn total_weight(&self) -> f64 {
        self.stories.iter().map(|s| s.weight).sum()
    }

    /// The stories, bottom to top.
    pub fn stories(&self) -> &[Story] {
        &self.stories
    }

    /// Validate the parameters.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] on any invalid field.
    pub fn validate(&self) -> Result<(), FemError> {
        if self.stories.is_empty() {
            return Err(FemError::InvalidInput(
                "seismic load requires at least one story".to_string(),
            ));
        }
        if !self.period.is_finite() || self.period < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "period must be finite and non-negative, got {}",
                self.period
            )));
        }
        if !self.importance_factor.is_finite() || self.importance_factor <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "importance factor must be finite and positive, got {}",
                self.importance_factor
            )));
        }
        if !self.response_modification.is_finite() || self.response_modification <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "response modification factor must be finite and positive, got {}",
                self.response_modification
            )));
        }
        match self.code {
            SeismicCode::Asce7 { sds, sd1 } => {
                if !sds.is_finite() || sds < 0.0 {
                    return Err(FemError::InvalidInput(format!(
                        "SDS must be finite and non-negative, got {sds}"
                    )));
                }
                if let Some(sd1) = sd1 {
                    if !sd1.is_finite() || sd1 < 0.0 {
                        return Err(FemError::InvalidInput(format!(
                            "SD1 must be finite and non-negative, got {sd1}"
                        )));
                    }
                }
            }
            SeismicCode::Gb50011 { alpha1 } => {
                if !alpha1.is_finite() || alpha1 < 0.0 {
                    return Err(FemError::InvalidInput(format!(
                        "seismic influence coefficient alpha1 must be finite and \
                         non-negative, got {alpha1}"
                    )));
                }
            }
        }
        Ok(())
    }

    /// Seismic response coefficient `Cs`.
    ///
    /// For [`SeismicCode::Asce7`] this is `Cs = SDS / (R / Ie)`, capped by the
    /// period-dependent bound when `SD1` is supplied, and floored at
    /// `max(0.044 · SDS · Ie, 0.01)`.  For [`SeismicCode::Gb50011`] the
    /// coefficient is `alpha1`.
    pub fn response_coefficient(&self) -> f64 {
        match self.code {
            SeismicCode::Gb50011 { alpha1 } => alpha1,
            SeismicCode::Asce7 { sds, sd1 } => {
                let r_i = self.response_modification / self.importance_factor;
                let mut cs = sds / r_i;
                if let Some(sd1) = sd1 {
                    if self.period > 0.0 {
                        cs = cs.min(sd1 / (self.period * r_i));
                    }
                }
                let cs_min = (0.044 * sds * self.importance_factor).max(0.01);
                cs.max(cs_min)
            }
        }
    }

    /// Effective seismic weight `Geq` used in the base shear.
    ///
    /// For [`SeismicCode::Asce7`] this is the full seismic weight `W`.  For
    /// [`SeismicCode::Gb50011`] it is `0.85 · W` for multi-story buildings and
    /// `W` for a single story.
    pub fn effective_weight(&self) -> f64 {
        let w = self.total_weight();
        match self.code {
            SeismicCode::Asce7 { .. } => w,
            SeismicCode::Gb50011 { .. } => {
                if self.stories.len() >= 2 {
                    0.85 * w
                } else {
                    w
                }
            }
        }
    }

    /// Base shear `V = Cs · Geq`.
    pub fn base_shear(&self) -> f64 {
        let cs = match self.code {
            SeismicCode::Gb50011 { alpha1 } => alpha1,
            SeismicCode::Asce7 { .. } => self.response_coefficient(),
        };
        cs * self.effective_weight()
    }

    /// Vertical distribution exponent `k`.
    ///
    /// `k = 1` for `T ≤ 0.5 s`, `k = 2` for `T ≥ 2.5 s`, interpolated linearly
    /// in between.
    pub fn distribution_exponent(&self) -> f64 {
        let t = self.period;
        if t <= 0.5 {
            1.0
        } else if t >= 2.5 {
            2.0
        } else {
            1.0 + (t - 0.5) / 2.0
        }
    }

    /// Story force `Fx`, bottom to top.
    ///
    /// `Fx = wx·hx^k / Σ wi·hi^k · V`.  If all `hi` are zero (or the
    /// denominator vanishes) the base shear is distributed uniformly by weight;
    /// if the total weight is also zero every force is zero.
    pub fn story_forces(&self) -> Vec<f64> {
        let v = self.base_shear();
        let k = self.distribution_exponent();
        let denom: f64 = self
            .stories
            .iter()
            .map(|s| s.weight * s.height.powf(k))
            .sum();
        if denom > 0.0 {
            self.stories
                .iter()
                .map(|s| s.weight * s.height.powf(k) / denom * v)
                .collect()
        } else {
            let w = self.total_weight();
            if w > 0.0 {
                self.stories.iter().map(|s| s.weight / w * v).collect()
            } else {
                vec![0.0; self.stories.len()]
            }
        }
    }
}

// ---------------------------------------------------------------------------
// WindLoad
// ---------------------------------------------------------------------------

/// One story's wind-loading data.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindStory {
    exposure_coefficient: f64,
    tributary_area: f64,
}

impl WindStory {
    /// Create a wind story.
    ///
    /// `exposure_coefficient` is the combined height/exposure coefficient `μz`
    /// (or `Kz`) for the story; `tributary_area` is the windward area assigned
    /// to the story (width × influence height), in m².
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if either value is non-finite or negative.
    pub fn new(exposure_coefficient: f64, tributary_area: f64) -> Result<Self, FemError> {
        if !exposure_coefficient.is_finite() || exposure_coefficient < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "exposure coefficient must be finite and non-negative, got {exposure_coefficient}"
            )));
        }
        if !tributary_area.is_finite() || tributary_area < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "tributary area must be finite and non-negative, got {tributary_area}"
            )));
        }
        Ok(Self {
            exposure_coefficient,
            tributary_area,
        })
    }

    /// Combined height/exposure coefficient.
    pub fn exposure_coefficient(&self) -> f64 {
        self.exposure_coefficient
    }

    /// Windward tributary area.
    pub fn tributary_area(&self) -> f64 {
        self.tributary_area
    }
}

/// Static wind load.
///
/// The reference (velocity) pressure is `w0 = 0.5 · ρ · v²`; the story
/// pressure is `w = μs · μz · w0`, and the story force is `F = w · A`.
#[derive(Debug, Clone)]
pub struct WindLoad {
    stories: Vec<WindStory>,
    basic_speed: f64,
    air_density: f64,
    shape_coefficient: f64,
}

impl WindLoad {
    /// Create a static wind load.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `stories` is empty, or if `basic_speed`,
    /// `air_density`, or `shape_coefficient` is non-finite or negative.
    pub fn new(
        stories: Vec<WindStory>,
        basic_speed: f64,
        air_density: f64,
        shape_coefficient: f64,
    ) -> Self {
        Self {
            stories,
            basic_speed,
            air_density,
            shape_coefficient,
        }
    }

    /// The wind stories, bottom to top.
    pub fn stories(&self) -> &[WindStory] {
        &self.stories
    }

    /// Validate the parameters.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] on any invalid field.
    pub fn validate(&self) -> Result<(), FemError> {
        if self.stories.is_empty() {
            return Err(FemError::InvalidInput(
                "wind load requires at least one story".to_string(),
            ));
        }
        if !self.basic_speed.is_finite() || self.basic_speed < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "basic wind speed must be finite and non-negative, got {}",
                self.basic_speed
            )));
        }
        if !self.air_density.is_finite() || self.air_density < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "air density must be finite and non-negative, got {}",
                self.air_density
            )));
        }
        if !self.shape_coefficient.is_finite() || self.shape_coefficient < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "shape coefficient must be finite and non-negative, got {}",
                self.shape_coefficient
            )));
        }
        Ok(())
    }

    /// Reference velocity pressure `w0 = 0.5 · ρ · v²`.
    pub fn reference_pressure(&self) -> f64 {
        0.5 * self.air_density * self.basic_speed * self.basic_speed
    }

    /// Story forces `F = μs · μz · w0 · A`, bottom to top.
    pub fn story_forces(&self) -> Vec<f64> {
        let w0 = self.reference_pressure();
        self.stories
            .iter()
            .map(|s| self.shape_coefficient * s.exposure_coefficient * w0 * s.tributary_area)
            .collect()
    }

    /// Total base shear `Σ F`.
    pub fn base_shear(&self) -> f64 {
        self.story_forces().iter().sum()
    }
}

// ---------------------------------------------------------------------------
// Application helper
// ---------------------------------------------------------------------------

/// Apply scalar story forces as global nodal loads on a [`FrameModel3D`].
///
/// Each `(node_idx, force)` pair adds `force` along `axis` at `node_idx`.
/// Returns the total applied force along `axis`.
///
/// # Errors
///
/// [`FemError::InvalidNode`] if any `node_idx` is out of bounds;
/// [`FemError::InvalidInput`] if any `force` is non-finite.
pub fn apply_lateral_forces(
    model: &mut FrameModel3D,
    node_forces: &[(usize, f64)],
    axis: GlobalAxis,
) -> Result<f64, FemError> {
    let mut total = 0.0;
    for &(node_idx, force) in node_forces {
        if !force.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "lateral force must be finite, got {force}"
            )));
        }
        let (fx, fy, fz) = axis.components(force);
        model.add_nodal_load(node_idx, fx, fy, fz, 0.0, 0.0, 0.0)?;
        total += force;
    }
    Ok(total)
}

/// Pair computed story forces with node indices and apply them.
///
/// `story_nodes` maps each story (bottom to top) to the node index that
/// receives its force; it must have the same length as `forces`.
///
/// # Errors
///
/// [`FemError::InvalidInput`] if the lengths differ;
/// [`FemError::InvalidNode`] if any node index is out of bounds.
pub fn apply_story_forces(
    model: &mut FrameModel3D,
    story_nodes: &[usize],
    forces: &[f64],
    axis: GlobalAxis,
) -> Result<f64, FemError> {
    if story_nodes.len() != forces.len() {
        return Err(FemError::InvalidInput(format!(
            "story node count ({}) must match force count ({})",
            story_nodes.len(),
            forces.len()
        )));
    }
    let paired: Vec<(usize, f64)> = story_nodes
        .iter()
        .copied()
        .zip(forces.iter().copied())
        .collect();
    apply_lateral_forces(model, &paired, axis)
}
