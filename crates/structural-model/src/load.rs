//! Load cases and load combinations.
//!
//! This module defines load *identity and reference structure*: [`LoadCase`]
//! names a case and [`LoadCombination`] combines cases with factors (or names
//! the cases/combinations an envelope extremises). The magnitudes attached to
//! nodes and members live in [`crate::loads`], keyed by [`LoadCaseId`].

use crate::ids::{LoadCaseId, LoadCombinationId};
use serde::{Deserialize, Serialize};
use std::fmt;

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
    /// Optional self-weight multiplier. `None` excludes self weight from the
    /// case.
    ///
    /// The multiplier scales the weight of **every element that has a
    /// material density**: frame members (`ρ·A·g` per unit length), shells
    /// (`ρ·t·g` per unit area, along gravity — a body load, not a pressure
    /// along the element normal) and solids (`ρ·g` per unit volume).  See the
    /// crate documentation for the density rules.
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

/// One source of an [`CombinationKind::Envelope`] combination.
///
/// An envelope is unweighted: each source contributes its own solved result
/// and the envelope takes the per-component minimum and maximum over them.
/// A source is either a load case or another — **linear** — combination.
///
/// # JSON
///
/// The enum is externally tagged, so the JSON is self-describing and compact:
///
/// ```json
/// {"case": 3}
/// {"combination": 2}
/// ```
///
/// # Schema evolution
///
/// `EnvelopeSource` was added to schema v5 without a version bump. It only
/// ever appears inside [`LoadCombination::envelope_sources`], which defaults
/// to an empty list, so documents written before it have no such key and
/// still load. Linear combinations never write the key, which keeps their
/// JSON byte-identical to pre-change files.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EnvelopeSource {
    /// A load case.
    Case(LoadCaseId),
    /// Another combination, which must be [`CombinationKind::Linear`].
    Combination(LoadCombinationId),
}

impl EnvelopeSource {
    /// The raw id of the referenced entity (case or combination).
    pub fn id(self) -> u64 {
        match self {
            Self::Case(case) => case.0,
            Self::Combination(combination) => combination.0,
        }
    }
}

impl fmt::Display for EnvelopeSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Case(case) => write!(f, "case {case}"),
            Self::Combination(combination) => write!(f, "combination {combination}"),
        }
    }
}

/// A named combination of load cases.
///
/// # Kinds and the two reference lists
///
/// * [`CombinationKind::Linear`] uses [`terms`](Self::terms): a list of
///   `(LoadCaseId, factor)` pairs, serialised as `[case_id, factor]` arrays.
///   `terms` is unchanged by the introduction of envelope sources and keeps
///   its exact JSON shape, so existing linear combinations serialise
///   byte-identically.
/// * [`CombinationKind::Envelope`] uses
///   [`envelope_sources`](Self::envelope_sources): an ordered, unweighted
///   list of [`EnvelopeSource`]s. Source order is the envelope's tie-break
///   priority.
///
/// The two lists are **mutually exclusive**:
///
/// * a linear combination must have an empty `envelope_sources`;
/// * an envelope must have an empty `terms` and at least one source.
///
/// Envelopes do not nest: a [`EnvelopeSource::Combination`] must name a
/// linear combination, never another envelope, and never the envelope itself.
/// Duplicate sources are rejected (a repeat can never change an extremum) and
/// every referenced case/combination must exist.
///
/// Referential integrity is checked by [`crate::Model::validate`]; the
/// constructors here do not check references.
///
/// # Schema evolution
///
/// `envelope_sources` was added to schema v5 without a version bump, as an
/// optional field:
///
/// * it is `#[serde(default)]`, so pre-change documents (no key) load with an
///   empty list;
/// * it is skipped when empty, so linear combinations keep their old JSON —
///   no key is added, and round-tripping an old file is byte-identical;
/// * pre-change envelope combinations stored their factor-1 case list in
///   `terms`. [`crate::ModelFile::from_json`] upgrades that legacy shape to
///   `envelope_sources` on read (see [`crate::persistence`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoadCombination {
    pub id: LoadCombinationId,
    pub name: String,
    pub kind: CombinationKind,
    #[serde(default)]
    pub terms: Vec<(LoadCaseId, f64)>,
    /// Envelope sources; empty (and omitted from JSON) for linear
    /// combinations. See the type documentation for the exclusivity rules.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub envelope_sources: Vec<EnvelopeSource>,
}

impl LoadCombination {
    /// Creates a combination with no envelope sources.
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
            envelope_sources: Vec::new(),
        }
    }

    /// Creates an envelope combination from its ordered sources.
    pub fn new_envelope(
        id: LoadCombinationId,
        name: impl Into<String>,
        envelope_sources: Vec<EnvelopeSource>,
    ) -> Self {
        Self {
            id,
            name: name.into(),
            kind: CombinationKind::Envelope,
            terms: Vec::new(),
            envelope_sources,
        }
    }

    /// Sets the envelope sources, returning `self` (builder style).
    ///
    /// Only the list is set; validation of the combination rules happens in
    /// [`crate::Model::validate`].
    pub fn with_envelope_sources(mut self, envelope_sources: Vec<EnvelopeSource>) -> Self {
        self.envelope_sources = envelope_sources;
        self
    }
}
