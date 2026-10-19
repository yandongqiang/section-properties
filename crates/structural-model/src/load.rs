//! Load cases and load combinations.
//!
//! This module defines load *identity and reference structure*: [`LoadCase`]
//! names a case and [`LoadCombination`] combines cases with factors. The
//! magnitudes attached to nodes and members live in [`crate::loads`], keyed by
//! [`LoadCaseId`].

use crate::ids::{LoadCaseId, LoadCombinationId};
use serde::{Deserialize, Serialize};

/// Building-oriented load case kind (MIDAS Gen style).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LoadCaseKind {
    Dead,
    Live,
    Wind,
    Seismic,
    Snow,
    Temperature,
    Other,
}

/// How a combination is evaluated.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CombinationKind {
    /// Algebraic linear combination.
    Linear,
    /// Envelope of the component cases (min/max).
    Envelope,
}

/// A named load case.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoadCase {
    pub id: LoadCaseId,
    pub name: String,
    pub kind: LoadCaseKind,
    /// Optional self-weight multiplier. `None` excludes self weight from the case.
    #[serde(default)]
    pub self_weight: Option<f64>,
}

impl LoadCase {
    /// Creates a load case with self weight excluded.
    pub fn new(id: LoadCaseId, name: impl Into<String>, kind: LoadCaseKind) -> Self {
        Self {
            id,
            name: name.into(),
            kind,
            self_weight: None,
        }
    }

    /// Sets the self-weight multiplier.
    pub fn with_self_weight(mut self, factor: f64) -> Self {
        self.self_weight = Some(factor);
        self
    }
}

/// A named combination of load cases.
///
/// `terms` is a list of `(LoadCaseId, factor)` pairs, serialised as
/// `[case_id, factor]` arrays. Referential integrity is checked by
/// [`crate::Model::validate`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoadCombination {
    pub id: LoadCombinationId,
    pub name: String,
    pub kind: CombinationKind,
    #[serde(default)]
    pub terms: Vec<(LoadCaseId, f64)>,
}

impl LoadCombination {
    /// Creates a combination.
    pub fn new(
        id: LoadCombinationId,
        name: impl Into<String>,
        kind: CombinationKind,
        terms: Vec<(LoadCaseId, f64)>,
    ) -> Self {
        Self {
            id,
            name: name.into(),
            kind,
            terms,
        }
    }
}
