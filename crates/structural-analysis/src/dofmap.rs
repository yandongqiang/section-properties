//! Per-node **DOF registry** for the mixed 3-D assembly.
//!
//! [`FrameModel3D`](crate::FrameModel3D) can carry three families of elements
//! that do not all need the same nodal freedoms:
//!
//! - **6-DOF elements** — frame members (Euler–Bernoulli), flat shells
//!   (membrane + Mindlin bending) and two-node springs need
//!   `[ux, uy, uz, rx, ry, rz]` at every node they touch.
//! - **3-DOF elements** — solid continuum elements (`Tet4`, `Hex8`) need only
//!   `[ux, uy, uz]`: a continuum element has no rotational degrees of freedom.
//!
//! This module is the registry that lets both families share one global
//! equation system.
//!
//! # Node DOF sets
//!
//! Every node carries one of two DOF sets ([`NodeDofSet`]):
//!
//! | set | DOFs | needed by |
//! |---|---|---|
//! | [`NodeDofSet::Full`] | `[ux, uy, uz, rx, ry, rz]` (6) | members, shells, springs |
//! | [`NodeDofSet::TranslationsOnly`] | `[ux, uy, uz]` (3) | solids |
//!
//! A node's set is the **union** of what its incident elements need, established
//! as elements are added to the model:
//!
//! - A node starts `Full` (that is the frame/shell world, and it keeps today's
//!   `6·node + dof` numbering alive for every model without solids).
//! - Adding a solid to a node that is still `Full`-by-default claims it as
//!   [`NodeDofSet::TranslationsOnly`] — the solid only ever uses the
//!   translational subset.
//! - Adding a solid to a node that a member / shell / spring already uses
//!   keeps the node `Full`: the element union is 6 DOFs and the solid simply
//!   scatters its translations into the first three of them.
//! - Adding a **frame member or shell** to a node a solid has already claimed
//!   is a [`FemError::InvalidModel`] *DOF conflict*: the element would silently
//!   lose its rotational coupling.  (Two-node **springs** are exempt — an
//!   elastic link is a "soft bolt"; the node becomes `Full` and the
//!   solver-boundary rotational-restraint check in
//!   [`FrameModel3D`](crate::FrameModel3D) then verifies the rotations are
//!   actually held.)
//!
//! Loads, prescribed displacements and ground springs may only reference DOFs
//! the node actually carries: a moment or a rotational restraint on a
//! translations-only node is rejected, because that DOF does not exist.
//!
//! # Numbering
//!
//! The registry produces a [`DofMap`]: `(node, dof) → global equation index`.
//!
//! **Identity case.** When every node is [`NodeDofSet::Full`] — i.e. every
//! model built from frames, shells and springs, which is every model that
//! existed before solids — the map is exactly
//!
//! ```text
//! index(node, dof) = 6·node + dof
//! ```
//!
//! and `n_global = 6·n_nodes`.  This is not an approximation: it is what the
//! numbering rule below degenerates to, and it is why adding solid support
//! leaves every pre-existing result **bit-identical** (the global vector, the
//! assembled matrix, the factorisation and the recovered reactions all keep
//! their old indices and their old summation order).
//!
//! **Compacted case.** As soon as at least one node is
//! [`NodeDofSet::TranslationsOnly`], a compaction pass runs.  The numbering is
//! fully deterministic:
//!
//! 1. nodes are visited in **index order** (`0, 1, 2, …`);
//! 2. within a node, DOFs are visited in the canonical order
//!    `[ux, uy, uz, rx, ry, rz]`;
//! 3. only the DOFs the node actually carries are numbered;
//! 4. a single running counter assigns consecutive global indices.
//!
//! So a translations-only node contributes exactly three consecutive indices
//! and a full node six, and the counter never skips a value.  Example —
//! `node 0` full, `node 1` translations-only, `node 2` full:
//!
//! ```text
//! node 0 : ux→0  uy→1  uz→2  rx→3  ry→4  rz→5
//! node 1 : ux→6  uy→7  uz→8            (rx, ry, rz do not exist)
//! node 2 : ux→9  uy→10 uz→11 rx→12 ry→13 rz→14
//! n_global = 15
//! ```
//!
//! The same model always produces the same map (it is a pure function of the
//! node DOF sets), so results are reproducible run to run.
//!
//! # Result layout vs. system layout
//!
//! Two layouts exist and they are deliberately different:
//!
//! - the **system layout** is the compacted numbering above — the size and
//!   index space of the assembled stiffness matrix and load vector;
//! - the **result layout** is always the full `6·node + dof` vector of
//!   [`FrameAnalysisResult3D`](crate::FrameAnalysisResult3D).  Rotational
//!   slots of a translations-only node are exactly `0.0` (the DOF does not
//!   exist).  [`DofMap::expand`] performs the system → result expansion; for
//!   the identity map it is a straight copy.

use crate::beam_fem::FemError;
use crate::frame3d::Dof3D;

/// DOF count of a [`NodeDofSet::Full`] node.
pub const FULL_NODE_DOFS: usize = 6;

/// DOF count of a [`NodeDofSet::TranslationsOnly`] node.
pub const TRANSLATIONS_ONLY_NODE_DOFS: usize = 3;

/// The degree-of-freedom set carried by one node.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum NodeDofSet {
    /// Translations **and** rotations: `[ux, uy, uz, rx, ry, rz]`.
    ///
    /// Needed by frame members, flat shells and two-node springs.
    Full,
    /// Translations only: `[ux, uy, uz]`.
    ///
    /// Sufficient for — and claimed by — solid continuum elements.
    TranslationsOnly,
}

impl NodeDofSet {
    /// Number of DOFs the set carries (6 or 3).
    pub const fn count(self) -> usize {
        match self {
            NodeDofSet::Full => FULL_NODE_DOFS,
            NodeDofSet::TranslationsOnly => TRANSLATIONS_ONLY_NODE_DOFS,
        }
    }

    /// Whether the set carries the rotational DOFs `rx, ry, rz`.
    pub const fn is_full(self) -> bool {
        matches!(self, NodeDofSet::Full)
    }

    /// Whether the set is the translations-only set of a solid node.
    pub const fn is_translations_only(self) -> bool {
        matches!(self, NodeDofSet::TranslationsOnly)
    }

    /// Whether DOF index `dof` (0–5) exists in this set.
    pub const fn has(self, dof: usize) -> bool {
        dof < self.count()
    }
}

/// Registry mapping `(node, dof)` pairs to global equation indices.
///
/// Built from the per-node DOF sets of a model — see the
/// [module documentation](self) for the numbering rule, the identity case and
/// the deterministic compaction.
///
/// ```
/// use structural_analysis::{DofMap, NodeDofSet};
///
/// // All-full model: the map is the identity `6·node + dof`.
/// let id = DofMap::from_sets(&[NodeDofSet::Full; 3]);
/// assert!(!id.is_compacted());
/// assert_eq!(id.n_global(), 18);
/// assert_eq!(id.index(2, 5), 17);
///
/// // Node 1 translations-only: the compaction pass runs.
/// let m = DofMap::from_sets(&[
///     NodeDofSet::Full,
///     NodeDofSet::TranslationsOnly,
///     NodeDofSet::Full,
/// ]);
/// assert!(m.is_compacted());
/// assert_eq!(m.n_global(), 15);
/// assert_eq!(m.index(1, 2), 8);
/// assert!(!m.has_dof(1, 3));
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DofMap {
    /// DOF count per node (3 or 6), in node order.
    counts: Vec<usize>,
    /// First global index of each node; `offsets[n_nodes] == n_global`.
    offsets: Vec<usize>,
    /// Total number of global equations.
    n_global: usize,
    /// True when at least one node carries only 3 DOFs.
    compacted: bool,
}

impl DofMap {
    /// Build a map from per-node DOF **counts** (each must be 3 or 6).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if any count is neither 3 nor 6.
    pub fn new(counts: &[usize]) -> Result<Self, FemError> {
        for (node, &c) in counts.iter().enumerate() {
            if c != TRANSLATIONS_ONLY_NODE_DOFS && c != FULL_NODE_DOFS {
                return Err(FemError::InvalidInput(format!(
                    "node {node} has {c} DOFs; a node carries either 3 (translations only) \
                     or 6 (translations + rotations)"
                )));
            }
        }
        Ok(Self::from_counts(counts))
    }

    /// Build a map from per-node DOF **sets** (infallible).
    pub fn from_sets(sets: &[NodeDofSet]) -> Self {
        let counts: Vec<usize> = sets.iter().map(|s| s.count()).collect();
        Self::from_counts(&counts)
    }

    /// The identity map: every node full, `index(n, d) == 6·n + d`.
    pub fn identity(n_nodes: usize) -> Self {
        Self::from_counts(&vec![FULL_NODE_DOFS; n_nodes])
    }

    fn from_counts(counts: &[usize]) -> Self {
        let mut offsets = Vec::with_capacity(counts.len() + 1);
        let mut acc = 0usize;
        offsets.push(0);
        for &c in counts {
            acc += c;
            offsets.push(acc);
        }
        let compacted = counts
            .iter()
            .any(|&c| c == TRANSLATIONS_ONLY_NODE_DOFS);
        Self {
            counts: counts.to_vec(),
            offsets,
            n_global: acc,
            compacted,
        }
    }

    /// Number of nodes covered by the map.
    pub fn n_nodes(&self) -> usize {
        self.counts.len()
    }

    /// Total number of global equations (the system size).
    pub fn n_global(&self) -> usize {
        self.n_global
    }

    /// Whether the compaction pass is active (some node carries only 3 DOFs).
    pub fn is_compacted(&self) -> bool {
        self.compacted
    }

    /// Whether the map is the identity `6·node + dof` (no 3-DOF node exists).
    pub fn is_identity(&self) -> bool {
        !self.compacted
    }

    /// DOF count of `node` (3 or 6).
    ///
    /// # Panics
    ///
    /// Panics if `node` is out of range.
    pub fn node_dof_count(&self, node: usize) -> usize {
        self.counts[node]
    }

    /// Whether `(node, dof)` exists in this map.
    pub fn has_dof(&self, node: usize, dof: usize) -> bool {
        node < self.counts.len() && dof < self.counts[node]
    }

    /// Global index of `(node, dof)`.
    ///
    /// # Panics
    ///
    /// Debug-builds panic if the DOF does not exist; use
    /// [`checked_index`](Self::checked_index) for a fallible lookup.
    pub fn index(&self, node: usize, dof: usize) -> usize {
        debug_assert!(
            self.has_dof(node, dof),
            "node {node} does not carry DOF {dof}"
        );
        self.offsets[node] + dof
    }

    /// Global index of `(node, dof)`, or a clear error if the DOF does not
    /// exist (a rotational DOF of a translations-only node, or an
    /// out-of-range node / DOF).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if the node does not carry that DOF;
    /// [`FemError::InvalidInput`] for an out-of-range node or DOF index.
    pub fn checked_index(&self, node: usize, dof: usize) -> Result<usize, FemError> {
        if node >= self.counts.len() {
            return Err(FemError::InvalidInput(format!(
                "node {node} out of range (map covers {} nodes)",
                self.counts.len()
            )));
        }
        if dof >= FULL_NODE_DOFS {
            return Err(FemError::InvalidInput(format!(
                "dof index {dof} out of range (expected 0..=5)"
            )));
        }
        if dof >= self.counts[node] {
            return Err(FemError::InvalidModel(format!(
                "node {node} does not carry DOF {dof} ({}): it has {} DOF(s) \
                 (translations only, claimed by solid elements)",
                dof_name(dof),
                self.counts[node]
            )));
        }
        Ok(self.offsets[node] + dof)
    }

    /// Expand a **system-layout** vector into the full `6·node + dof` result
    /// layout.
    ///
    /// Slots of DOFs that do not exist (the rotations of a translations-only
    /// node) are filled with `0.0`.  For the identity map this is a straight
    /// copy: `expand(v)[6·n + d] == v[6·n + d]` for every node and DOF.
    ///
    /// # Panics
    ///
    /// Panics if `system.len() != n_global()`.
    pub fn expand(&self, system: &[f64]) -> Vec<f64> {
        assert_eq!(
            system.len(),
            self.n_global,
            "system vector has {} entries, but the map covers {}",
            system.len(),
            self.n_global
        );
        let mut full = vec![0.0; self.counts.len() * FULL_NODE_DOFS];
        for (node, &count) in self.counts.iter().enumerate() {
            for dof in 0..count {
                full[FULL_NODE_DOFS * node + dof] = system[self.offsets[node] + dof];
            }
        }
        full
    }

    /// The global indices of a node's DOFs, in canonical order
    /// (`ux, uy, uz[, rx, ry, rz]`).
    pub fn node_indices(&self, node: usize) -> Vec<usize> {
        (0..self.counts[node])
            .map(|dof| self.offsets[node] + dof)
            .collect()
    }

    /// Reverse lookup: the `(node, dof)` that owns global index `idx`.
    ///
    /// # Panics
    ///
    /// Panics if `idx` is not a valid global index.
    pub fn owner(&self, idx: usize) -> (usize, usize) {
        assert!(idx < self.n_global, "global index {idx} out of range");
        // The last node whose offset is <= idx.
        let node = match self.offsets[..self.offsets.len() - 1].binary_search(&idx) {
            Ok(n) => n,
            Err(n) => n - 1,
        };
        (node, idx - self.offsets[node])
    }
}

/// Human-readable name of DOF index `dof` (0–5).
fn dof_name(dof: usize) -> &'static str {
    if dof < FULL_NODE_DOFS {
        Dof3D::ALL[dof].name()
    } else {
        "?"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_map_is_six_node_plus_dof() {
        let m = DofMap::identity(4);
        assert!(!m.is_compacted());
        assert!(m.is_identity());
        assert_eq!(m.n_global(), 24);
        for n in 0..4 {
            assert_eq!(m.node_dof_count(n), 6);
            for d in 0..6 {
                assert_eq!(m.index(n, d), 6 * n + d);
            }
        }
    }

    #[test]
    fn compacted_numbering_is_deterministic_and_gapless() {
        let sets = [
            NodeDofSet::Full,
            NodeDofSet::TranslationsOnly,
            NodeDofSet::TranslationsOnly,
            NodeDofSet::Full,
        ];
        let a = DofMap::from_sets(&sets);
        let b = DofMap::from_sets(&sets);
        assert_eq!(a, b, "the map is a pure function of the node sets");
        assert!(a.is_compacted());
        // Full, 3, 3, Full → 6 + 3 + 3 + 6 = 18 equations.
        assert_eq!(a.n_global(), 18);
        // Every index 0..n_global is used exactly once, in node/DOF order.
        let mut seen = Vec::new();
        for n in 0..a.n_nodes() {
            for d in 0..a.node_dof_count(n) {
                seen.push(a.index(n, d));
            }
        }
        assert_eq!(seen, (0..18).collect::<Vec<_>>());
        // Spot-check the documented layout.
        assert_eq!(a.index(0, 5), 5);
        assert_eq!(a.index(1, 0), 6);
        assert_eq!(a.index(1, 2), 8);
        assert_eq!(a.index(2, 2), 11);
        assert_eq!(a.index(3, 5), 17);
        assert!(!a.has_dof(1, 3));
        assert!(a.has_dof(3, 3));
    }

    #[test]
    fn new_rejects_invalid_counts() {
        assert!(DofMap::new(&[6, 6]).is_ok());
        assert!(DofMap::new(&[3, 6]).is_ok());
        assert!(DofMap::new(&[4]).is_err());
        assert!(DofMap::new(&[0]).is_err());
    }

    #[test]
    fn checked_index_reports_missing_dofs() {
        let m = DofMap::from_sets(&[NodeDofSet::TranslationsOnly]);
        assert!(m.checked_index(0, 2).is_ok());
        let err = m.checked_index(0, 3).unwrap_err();
        let msg = err.to_string();
        assert!(msg.contains("node 0"), "{msg}");
        assert!(msg.contains("rx"), "{msg}");
        assert!(msg.contains("translations only"), "{msg}");
        assert!(m.checked_index(5, 0).is_err());
        assert!(m.checked_index(0, 6).is_err());
    }

    #[test]
    fn expand_fills_absent_dofs_with_zero() {
        let m = DofMap::from_sets(&[NodeDofSet::TranslationsOnly, NodeDofSet::Full]);
        let system = vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
        let full = m.expand(&system);
        assert_eq!(full.len(), 12);
        assert_eq!(&full[0..3], &[1.0, 2.0, 3.0]);
        assert_eq!(&full[3..6], &[0.0, 0.0, 0.0], "absent rotations are zero");
        assert_eq!(&full[6..12], &[4.0, 5.0, 6.0, 7.0, 8.0, 9.0]);
    }

    #[test]
    fn expand_of_identity_map_is_a_copy() {
        let m = DofMap::identity(3);
        let system: Vec<f64> = (0..18).map(|i| i as f64 * 1.25 - 3.0).collect();
        assert_eq!(m.expand(&system), system);
    }
}
