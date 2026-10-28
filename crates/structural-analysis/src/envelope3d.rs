//! Load envelopes over already-solved 3-D frame results.
//!
//! An **envelope** is not a load: it is a per-component extremum over a set of
//! *solved* sources.  [`PreparedFrameAnalysis3D::solve_envelope`] solves each
//! source once (one back-substitution per source, sharing the single
//! factorisation `prepare` performed) and keeps, for every scalar of every
//! result vector, the maximum, the minimum, and the index of the source that
//! produced it.
//!
//! # Sources
//!
//! A source is either a load case ([`EnvelopeSource::Case`]) or a **linear**
//! load combination ([`EnvelopeSource::Combination`]), both named by their
//! position in the slices handed to `solve_envelope`.  There is no
//! envelope-of-envelope: [`FrameLoadCombination3D`] terms index *cases* only,
//! so a nested envelope cannot be expressed by these types at all.  (The app
//! layer carries the linear/envelope distinction and rejects nesting where it
//! can be expressed; see the app's `EditModel`.)
//!
//! # Tie-break
//!
//! When two sources produce the same extreme value for a component, the
//! **earliest** source — the lowest index in `envelope.sources` — is the
//! governing one, for both the maximum and the minimum.  Values are compared
//! with `>` / `<` (never `>=` / `<=`), so the first source to reach an extreme
//! keeps it.
//!
//! # Index layout
//!
//! [`EnvelopeGoverning`] holds one index per scalar, in the same order as the
//! corresponding [`FrameAnalysisResult3D`] vector:
//!
//! | field                  | length                     |
//! |------------------------|----------------------------|
//! | `displacements`        | `n_nodes × 6`              |
//! | `reactions`            | `n_nodes × 6`              |
//! | `member_end_forces`    | `n_members × 12`           |
//! | `spring_forces`        | `n_springs × 6`            |
//! | `ground_spring_forces` | `n_ground_springs`         |
//!
//! Each entry indexes `envelope.sources`, **not** a case or combination
//! directly.

use crate::beam_fem::FemError;
use crate::frame3d::{FrameAnalysisResult3D, PreparedFrameAnalysis3D};
use crate::loadcase3d::{FrameLoadCase3D, FrameLoadCombination3D};

/// Where one envelope member comes from.
///
/// The index is a position in the `cases` / `combos` slice passed to
/// [`PreparedFrameAnalysis3D::solve_envelope`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EnvelopeSource {
    /// `cases[index]`.
    Case(usize),
    /// `combos[index]` — a **linear** combination.
    Combination(usize),
}

/// A named set of sources to take per-component extrema over.
///
/// Construction is unchecked with respect to the case/combination counts
/// (an envelope does not know them); ranges are validated by
/// [`PreparedFrameAnalysis3D::solve_envelope`], which names the offending
/// index.
#[derive(Debug, Clone, Default)]
pub struct FrameEnvelope3D {
    /// Envelope name (used in reports).
    pub name: String,
    /// Sources in priority order — ties are won by the earliest entry.
    pub sources: Vec<EnvelopeSource>,
}

impl FrameEnvelope3D {
    /// Create an empty envelope with the given name.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            sources: Vec::new(),
        }
    }

    /// Append a source.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `source` is already present: a repeated
    /// source can never change an extremum, and it would double the solve cost
    /// for nothing.  Case / combination **index ranges** are checked at solve
    /// time, where the counts are known.
    pub fn add_source(&mut self, source: EnvelopeSource) -> Result<(), FemError> {
        if self.sources.contains(&source) {
            return Err(FemError::InvalidInput(format!(
                "load envelope '{}' already lists source {source:?}",
                self.name
            )));
        }
        self.sources.push(source);
        Ok(())
    }
}

/// Per-component source index for one extremum (maximum or minimum).
///
/// One `usize` per scalar, indexing [`FrameEnvelope3D::sources`].  See the
/// module docs for the exact lengths.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct EnvelopeGoverning {
    /// One index per displacement scalar (`n_nodes × 6`).
    pub displacements: Vec<usize>,
    /// One index per reaction scalar (`n_nodes × 6`).
    pub reactions: Vec<usize>,
    /// One index per member end force (`n_members × 12`).
    pub member_end_forces: Vec<usize>,
    /// One index per elastic-link local force (`n_springs × 6`).
    pub spring_forces: Vec<usize>,
    /// One index per grounded-spring force.
    pub ground_spring_forces: Vec<usize>,
}

impl EnvelopeGoverning {
    /// Number of governed scalars across all five vectors.
    pub fn len(&self) -> usize {
        self.displacements.len()
            + self.reactions.len()
            + self.member_end_forces.len()
            + self.spring_forces.len()
            + self.ground_spring_forces.len()
    }

    /// `true` when there is nothing to govern (a model with no results).
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// A solved envelope: per-component extrema plus their governing sources.
///
/// `max` and `min` are ordinary [`FrameAnalysisResult3D`] values — each
/// component is a **copy** of the corresponding component of the governing
/// source, so `max[i] >= min[i]` always holds and both equal the source value
/// exactly (tolerance 0).
#[derive(Debug, Clone)]
pub struct FrameEnvelopeResult3D {
    /// The envelope that produced this result.
    pub envelope: FrameEnvelope3D,
    /// Per-component maximum.
    pub max: FrameAnalysisResult3D,
    /// Per-component minimum.
    pub min: FrameAnalysisResult3D,
    /// Source index of each maximum component.
    pub governing_max: EnvelopeGoverning,
    /// Source index of each minimum component.
    pub governing_min: EnvelopeGoverning,
}

impl PreparedFrameAnalysis3D<'_> {
    /// Solve an envelope over `cases` and linear `combos`.
    ///
    /// Each source costs **one** back-substitution on the factorisation
    /// `prepare` already built — a `Combination(j)` source is merged into one
    /// right-hand side, exactly as [`Self::solve_combination`] does — so an
    /// envelope over `K` sources costs at most `K` solves and never
    /// re-factorises.
    ///
    /// # Errors
    ///
    /// - [`FemError::InvalidInput`] when the envelope has no sources, when a
    ///   `Case(i)` / `Combination(j)` index is out of range, when the source
    ///   results disagree on the vector layout (they come from one prepared
    ///   analysis, so this indicates a caller error), or when a participating
    ///   combination is itself invalid;
    /// - any error from [`Self::solve_case`] / [`Self::solve_combination`].
    pub fn solve_envelope(
        &self,
        envelope: &FrameEnvelope3D,
        cases: &[FrameLoadCase3D],
        combos: &[FrameLoadCombination3D],
    ) -> Result<FrameEnvelopeResult3D, FemError> {
        if envelope.sources.is_empty() {
            return Err(FemError::InvalidInput(format!(
                "load envelope '{}' has no sources",
                envelope.name
            )));
        }

        // One back-substitution per source.
        let mut results = Vec::with_capacity(envelope.sources.len());
        for (slot, source) in envelope.sources.iter().enumerate() {
            let result = match *source {
                EnvelopeSource::Case(index) => {
                    let case = cases.get(index).ok_or_else(|| {
                        FemError::InvalidInput(format!(
                            "load envelope '{}' source {slot} references case {index} but \
                             only {} cases were supplied",
                            envelope.name,
                            cases.len()
                        ))
                    })?;
                    self.solve_case(case)?.result
                }
                EnvelopeSource::Combination(index) => {
                    let combo = combos.get(index).ok_or_else(|| {
                        FemError::InvalidInput(format!(
                            "load envelope '{}' source {slot} references combination {index} \
                             but only {} combinations were supplied",
                            envelope.name,
                            combos.len()
                        ))
                    })?;
                    self.solve_combination(combo, cases)?.result
                }
            };
            results.push(result);
        }

        let first = &results[0];
        for (slot, result) in results.iter().enumerate().skip(1) {
            check_layout(&envelope.name, slot, first, result)?;
        }

        let mut displacements = Extremum::new(&first.displacements);
        let mut reactions = Extremum::new(&first.reactions);
        let mut end_forces = Extremum::new(&flatten(&first.member_end_forces));
        let mut spring_forces = Extremum::new(&flatten(&first.spring_forces));
        let mut ground_springs = Extremum::new(&first.ground_spring_forces);

        for (slot, result) in results.iter().enumerate().skip(1) {
            displacements.update(slot, &result.displacements);
            reactions.update(slot, &result.reactions);
            end_forces.update(slot, &flatten(&result.member_end_forces));
            spring_forces.update(slot, &flatten(&result.spring_forces));
            ground_springs.update(slot, &result.ground_spring_forces);
        }

        let Extremum {
            max: displacement_max,
            min: displacement_min,
            governing_max: displacement_governing_max,
            governing_min: displacement_governing_min,
        } = displacements;
        let Extremum {
            max: reaction_max,
            min: reaction_min,
            governing_max: reaction_governing_max,
            governing_min: reaction_governing_min,
        } = reactions;
        let Extremum {
            max: end_force_max,
            min: end_force_min,
            governing_max: end_force_governing_max,
            governing_min: end_force_governing_min,
        } = end_forces;
        let Extremum {
            max: spring_max,
            min: spring_min,
            governing_max: spring_governing_max,
            governing_min: spring_governing_min,
        } = spring_forces;
        let Extremum {
            max: ground_max,
            min: ground_min,
            governing_max: ground_governing_max,
            governing_min: ground_governing_min,
        } = ground_springs;

        let node_coords = first.node_coords.clone();
        let member_nodes = first.member_nodes.clone();
        let member_ref_vecs = first.member_ref_vecs.clone();
        let constrained_dofs = first.constrained_dofs.clone();

        let max = FrameAnalysisResult3D {
            displacements: displacement_max,
            reactions: reaction_max,
            member_end_forces: unflatten(&end_force_max),
            spring_forces: unflatten(&spring_max),
            ground_spring_forces: ground_max,
            node_coords: node_coords.clone(),
            member_nodes: member_nodes.clone(),
            member_ref_vecs: member_ref_vecs.clone(),
            constrained_dofs: constrained_dofs.clone(),
            n_nodes: first.n_nodes,
            n_members: first.n_members,
        };
        let min = FrameAnalysisResult3D {
            displacements: displacement_min,
            reactions: reaction_min,
            member_end_forces: unflatten(&end_force_min),
            spring_forces: unflatten(&spring_min),
            ground_spring_forces: ground_min,
            node_coords,
            member_nodes,
            member_ref_vecs,
            constrained_dofs,
            n_nodes: first.n_nodes,
            n_members: first.n_members,
        };

        Ok(FrameEnvelopeResult3D {
            envelope: envelope.clone(),
            max,
            min,
            governing_max: EnvelopeGoverning {
                displacements: displacement_governing_max,
                reactions: reaction_governing_max,
                member_end_forces: end_force_governing_max,
                spring_forces: spring_governing_max,
                ground_spring_forces: ground_governing_max,
            },
            governing_min: EnvelopeGoverning {
                displacements: displacement_governing_min,
                reactions: reaction_governing_min,
                member_end_forces: end_force_governing_min,
                spring_forces: spring_governing_min,
                ground_spring_forces: ground_governing_min,
            },
        })
    }
}

impl FrameEnvelopeResult3D {
    /// Compute an envelope from already-solved source results.
    ///
    /// Unlike [`PreparedFrameAnalysis3D::solve_envelope`], this does **not**
    /// solve any sources — it takes pre-solved
    /// [`FrameAnalysisResult3D`] values (one per source in `envelope.sources`,
    /// in the same order) and computes the per-component extrema.  This is
    /// intended for analysis types such as P-Delta that cannot share a single
    /// factorisation across sources.
    ///
    /// `source_results.len()` must equal `envelope.sources.len()`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] when the envelope has no sources, when the
    /// result count does not match the source count, or when the source
    /// results disagree on the vector layout.
    pub fn from_results(
        envelope: &FrameEnvelope3D,
        source_results: &[FrameAnalysisResult3D],
    ) -> Result<Self, FemError> {
        if envelope.sources.is_empty() {
            return Err(FemError::InvalidInput(format!(
                "load envelope '{}' has no sources",
                envelope.name
            )));
        }
        if source_results.len() != envelope.sources.len() {
            return Err(FemError::InvalidInput(format!(
                "load envelope '{}' has {} sources but {} results were supplied",
                envelope.name,
                envelope.sources.len(),
                source_results.len()
            )));
        }

        let first = &source_results[0];
        for (slot, result) in source_results.iter().enumerate().skip(1) {
            check_layout(&envelope.name, slot, first, result)?;
        }

        let mut displacements = Extremum::new(&first.displacements);
        let mut reactions = Extremum::new(&first.reactions);
        let mut end_forces = Extremum::new(&flatten(&first.member_end_forces));
        let mut spring_forces = Extremum::new(&flatten(&first.spring_forces));
        let mut ground_springs = Extremum::new(&first.ground_spring_forces);

        for (slot, result) in source_results.iter().enumerate().skip(1) {
            displacements.update(slot, &result.displacements);
            reactions.update(slot, &result.reactions);
            end_forces.update(slot, &flatten(&result.member_end_forces));
            spring_forces.update(slot, &flatten(&result.spring_forces));
            ground_springs.update(slot, &result.ground_spring_forces);
        }

        let Extremum {
            max: displacement_max,
            min: displacement_min,
            governing_max: displacement_governing_max,
            governing_min: displacement_governing_min,
        } = displacements;
        let Extremum {
            max: reaction_max,
            min: reaction_min,
            governing_max: reaction_governing_max,
            governing_min: reaction_governing_min,
        } = reactions;
        let Extremum {
            max: end_force_max,
            min: end_force_min,
            governing_max: end_force_governing_max,
            governing_min: end_force_governing_min,
        } = end_forces;
        let Extremum {
            max: spring_max,
            min: spring_min,
            governing_max: spring_governing_max,
            governing_min: spring_governing_min,
        } = spring_forces;
        let Extremum {
            max: ground_max,
            min: ground_min,
            governing_max: ground_governing_max,
            governing_min: ground_governing_min,
        } = ground_springs;

        let node_coords = first.node_coords.clone();
        let member_nodes = first.member_nodes.clone();
        let member_ref_vecs = first.member_ref_vecs.clone();
        let constrained_dofs = first.constrained_dofs.clone();

        let max = FrameAnalysisResult3D {
            displacements: displacement_max,
            reactions: reaction_max,
            member_end_forces: unflatten(&end_force_max),
            spring_forces: unflatten(&spring_max),
            ground_spring_forces: ground_max,
            node_coords: node_coords.clone(),
            member_nodes: member_nodes.clone(),
            member_ref_vecs: member_ref_vecs.clone(),
            constrained_dofs: constrained_dofs.clone(),
            n_nodes: first.n_nodes,
            n_members: first.n_members,
        };
        let min = FrameAnalysisResult3D {
            displacements: displacement_min,
            reactions: reaction_min,
            member_end_forces: unflatten(&end_force_min),
            spring_forces: unflatten(&spring_min),
            ground_spring_forces: ground_min,
            node_coords,
            member_nodes,
            member_ref_vecs,
            constrained_dofs,
            n_nodes: first.n_nodes,
            n_members: first.n_members,
        };

        Ok(FrameEnvelopeResult3D {
            envelope: envelope.clone(),
            max,
            min,
            governing_max: EnvelopeGoverning {
                displacements: displacement_governing_max,
                reactions: reaction_governing_max,
                member_end_forces: end_force_governing_max,
                spring_forces: spring_governing_max,
                ground_spring_forces: ground_governing_max,
            },
            governing_min: EnvelopeGoverning {
                displacements: displacement_governing_min,
                reactions: reaction_governing_min,
                member_end_forces: end_force_governing_min,
                spring_forces: spring_governing_min,
                ground_spring_forces: ground_governing_min,
            },
        })
    }
}

/// Running per-component maximum/minimum of one flat vector.
struct Extremum {
    max: Vec<f64>,
    min: Vec<f64>,
    governing_max: Vec<usize>,
    governing_min: Vec<usize>,
}

impl Extremum {
    /// Start from source 0: every component is trivially its own extreme.
    fn new(values: &[f64]) -> Self {
        Self {
            max: values.to_vec(),
            min: values.to_vec(),
            governing_max: vec![0; values.len()],
            governing_min: vec![0; values.len()],
        }
    }

    /// Fold source `slot` in.  Strict comparisons keep the **earliest**
    /// source on a tie.
    fn update(&mut self, slot: usize, values: &[f64]) {
        for (i, &value) in values.iter().enumerate() {
            if value > self.max[i] {
                self.max[i] = value;
                self.governing_max[i] = slot;
            }
            if value < self.min[i] {
                self.min[i] = value;
                self.governing_min[i] = slot;
            }
        }
    }
}

/// Row-major flattening of a per-member vector.
fn flatten<const N: usize>(rows: &[[f64; N]]) -> Vec<f64> {
    rows.iter().flatten().copied().collect()
}

/// Inverse of [`flatten`]; the length is a multiple of `N` by construction.
fn unflatten<const N: usize>(flat: &[f64]) -> Vec<[f64; N]> {
    flat.chunks_exact(N)
        .map(|chunk| {
            let mut row = [0.0; N];
            row.copy_from_slice(chunk);
            row
        })
        .collect()
}

/// Reject sources whose result vectors cannot be compared component-wise.
fn check_layout(
    envelope: &str,
    slot: usize,
    reference: &FrameAnalysisResult3D,
    other: &FrameAnalysisResult3D,
) -> Result<(), FemError> {
    if reference.n_nodes != other.n_nodes || reference.n_members != other.n_members {
        return Err(FemError::InvalidInput(format!(
            "load envelope '{envelope}' source {slot} describes a different structure \
             ({} nodes / {} members) than source 0 ({} nodes / {} members)",
            other.n_nodes, other.n_members, reference.n_nodes, reference.n_members
        )));
    }
    for (label, got, want) in [
        (
            "displacements",
            other.displacements.len(),
            reference.displacements.len(),
        ),
        (
            "reactions",
            other.reactions.len(),
            reference.reactions.len(),
        ),
        (
            "member_end_forces",
            other.member_end_forces.len(),
            reference.member_end_forces.len(),
        ),
        (
            "spring_forces",
            other.spring_forces.len(),
            reference.spring_forces.len(),
        ),
        (
            "ground_spring_forces",
            other.ground_spring_forces.len(),
            reference.ground_spring_forces.len(),
        ),
    ] {
        if got != want {
            return Err(FemError::InvalidInput(format!(
                "load envelope '{envelope}' source {slot} has {got} {label}, source 0 has \
                 {want}; sources must come from the same structure"
            )));
        }
    }
    Ok(())
}
