//! Selection state for the viewport.
//!
//! Uses stable [`NodeId`] / [`MemberId`] / [`PlateId`] identifiers that
//! survive model edits (deletion and re-creation).
//!
//! Two representations live here:
//!
//! * [`SelectionState`] — the legacy **single**-entity view (`None` / `Node` /
//!   `Member` / `Plate`).  It is still the currency of the per-entity panels
//!   (the quick edit popup, the context menu, the section module, the force
//!   diagrams) and is the type every external call site already speaks.
//! * [`SelectionSet`] — the authoritative **multi**-selection.  It holds an
//!   ordered set of nodes, members and plates plus a *primary* (last-clicked)
//!   entity, so a single-entity caller can keep working via
//!   [`SelectionSet::primary`] / [`SelectionSet::single`].
//!
//! Plates joined the selection in the interaction & selection round
//! (2026-12).  The selection is view state only: it is never saved.

use std::collections::HashSet;

use crate::edit_model::{MemberId, NodeId};

/// Stable plate identifier (the plate number, `EditPlate::id`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PlateId(pub u32);

/// Stable solid identifier (the solid number, `EditSolid::id`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SolidId(pub u32);

/// Currently selected entity (legacy single-entity view).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SelectionState {
    /// Nothing selected.
    #[default]
    None,
    /// Node selected by stable ID.
    Node(NodeId),
    /// Member selected by stable ID.
    Member(MemberId),
    /// Plate element selected by its number.
    Plate(PlateId),
    /// Solid element selected by its number.
    Solid(SolidId),
}

impl SelectionState {
    /// Returns `true` if a node is selected.
    pub fn is_node(&self) -> bool {
        matches!(self, Self::Node(_))
    }

    /// Returns `true` if a member is selected.
    pub fn is_member(&self) -> bool {
        matches!(self, Self::Member(_))
    }

    /// Returns `true` if a plate is selected.
    pub fn is_plate(&self) -> bool {
        matches!(self, Self::Plate(_))
    }

    /// Returns `true` if a solid is selected.
    pub fn is_solid(&self) -> bool {
        matches!(self, Self::Solid(_))
    }

    /// Selected node ID, or `None`.
    pub fn node_id(&self) -> Option<NodeId> {
        match self {
            Self::Node(id) => Some(*id),
            _ => None,
        }
    }

    /// Selected member ID, or `None`.
    pub fn member_id(&self) -> Option<MemberId> {
        match self {
            Self::Member(id) => Some(*id),
            _ => None,
        }
    }

    /// Selected plate ID, or `None`.
    pub fn plate_id(&self) -> Option<PlateId> {
        match self {
            Self::Plate(id) => Some(*id),
            _ => None,
        }
    }

    /// Selected solid ID, or `None`.
    pub fn solid_id(&self) -> Option<SolidId> {
        match self {
            Self::Solid(id) => Some(*id),
            _ => None,
        }
    }
}

/// How a region / filter selection combines with the current selection.
///
/// Region gestures (box, polygon) use the modifiers: plain = replace,
/// Shift or Ctrl/Cmd = add, Ctrl/Cmd+Shift = subtract.  Selection dialogs
/// (by ID, by property, by plane) offer the same three modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CombineMode {
    #[default]
    Replace,
    Add,
    Subtract,
}

impl CombineMode {
    pub const ALL: [CombineMode; 3] = [
        CombineMode::Replace,
        CombineMode::Add,
        CombineMode::Subtract,
    ];

    /// Mode from the modifier keys of a region gesture.
    pub fn from_modifiers(shift: bool, command: bool) -> Self {
        match (shift, command) {
            (true, true) => CombineMode::Subtract,
            (true, false) | (false, true) => CombineMode::Add,
            (false, false) => CombineMode::Replace,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            CombineMode::Replace => "Replace selection",
            CombineMode::Add => "Add to selection",
            CombineMode::Subtract => "Remove from selection",
        }
    }
}

// ── Multi-selection ───────────────────────────────────────────────────

/// An ordered multi-selection of nodes, members and plates.
///
/// Entities are stored in insertion order (deduplicated through a hash
/// index); the [`primary`](Self::primary) entity is the most recently added
/// one and drives every single-entity panel (inspector detail view, force
/// diagrams, section binding).  When exactly one entity is selected,
/// [`single`](Self::single) returns it and behaviour matches the former
/// single-selection model exactly.
#[derive(Debug, Clone, Default)]
pub struct SelectionSet {
    nodes: Vec<NodeId>,
    members: Vec<MemberId>,
    plates: Vec<PlateId>,
    solids: Vec<SolidId>,
    node_ix: HashSet<NodeId>,
    member_ix: HashSet<MemberId>,
    plate_ix: HashSet<PlateId>,
    solid_ix: HashSet<SolidId>,
    primary: Option<SelectionState>,
}

impl PartialEq for SelectionSet {
    fn eq(&self, o: &Self) -> bool {
        self.nodes == o.nodes
            && self.members == o.members
            && self.plates == o.plates
            && self.solids == o.solids
            && self.primary == o.primary
    }
}
impl Eq for SelectionSet {}

impl SelectionSet {
    /// Build a set holding a single entity (`SelectionState::None` yields an
    /// empty set).
    pub fn from_single(state: SelectionState) -> Self {
        let mut set = Self::default();
        set.set_single(state);
        set
    }

    /// `true` when nothing is selected.
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
            && self.members.is_empty()
            && self.plates.is_empty()
            && self.solids.is_empty()
    }

    /// Total number of selected entities (nodes + members + plates + solids).
    pub fn len(&self) -> usize {
        self.nodes.len() + self.members.len() + self.plates.len() + self.solids.len()
    }

    /// Number of selected nodes.
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Number of selected members.
    pub fn member_count(&self) -> usize {
        self.members.len()
    }

    /// Number of selected plates.
    pub fn plate_count(&self) -> usize {
        self.plates.len()
    }

    /// Number of selected solids.
    pub fn solid_count(&self) -> usize {
        self.solids.len()
    }

    /// Selected node IDs, in insertion order.
    pub fn nodes(&self) -> &[NodeId] {
        &self.nodes
    }

    /// Selected member IDs, in insertion order.
    pub fn members(&self) -> &[MemberId] {
        &self.members
    }

    /// Selected plate IDs, in insertion order.
    pub fn plates(&self) -> &[PlateId] {
        &self.plates
    }

    /// Selected solid IDs, in insertion order.
    pub fn solids(&self) -> &[SolidId] {
        &self.solids
    }

    /// Is this node selected?
    pub fn contains_node(&self, id: NodeId) -> bool {
        self.node_ix.contains(&id)
    }

    /// Is this member selected?
    pub fn contains_member(&self, id: MemberId) -> bool {
        self.member_ix.contains(&id)
    }

    /// Is this plate selected?
    pub fn contains_plate(&self, id: PlateId) -> bool {
        self.plate_ix.contains(&id)
    }

    /// Is this solid selected?
    pub fn contains_solid(&self, id: SolidId) -> bool {
        self.solid_ix.contains(&id)
    }

    /// Is this entity selected?  `SelectionState::None` is never contained.
    pub fn contains_state(&self, state: SelectionState) -> bool {
        match state {
            SelectionState::Node(id) => self.contains_node(id),
            SelectionState::Member(id) => self.contains_member(id),
            SelectionState::Plate(id) => self.contains_plate(id),
            SelectionState::Solid(id) => self.contains_solid(id),
            SelectionState::None => false,
        }
    }

    /// The most recently added entity, or `SelectionState::None` when empty.
    ///
    /// This is the "primary"/last-clicked entity that the single-entity panels
    /// consume.
    pub fn primary(&self) -> SelectionState {
        self.primary.unwrap_or(SelectionState::None)
    }

    /// The selected entity **only** when exactly one entity is selected.
    pub fn single(&self) -> Option<SelectionState> {
        if self.len() == 1 {
            match self.primary {
                Some(SelectionState::None) | None => None,
                other => other,
            }
        } else {
            None
        }
    }

    /// Remove every entity.
    pub fn clear(&mut self) {
        self.nodes.clear();
        self.members.clear();
        self.plates.clear();
        self.solids.clear();
        self.node_ix.clear();
        self.member_ix.clear();
        self.plate_ix.clear();
        self.solid_ix.clear();
        self.primary = None;
    }

    /// Replace the whole selection with a single entity (`None` clears).
    pub fn set_single(&mut self, state: SelectionState) {
        self.clear();
        self.add_state(state);
    }

    /// Add a node (idempotent); it becomes the primary.
    pub fn add_node(&mut self, id: NodeId) {
        if self.node_ix.insert(id) {
            self.nodes.push(id);
        }
        self.primary = Some(SelectionState::Node(id));
    }

    /// Add a member (idempotent); it becomes the primary.
    pub fn add_member(&mut self, id: MemberId) {
        if self.member_ix.insert(id) {
            self.members.push(id);
        }
        self.primary = Some(SelectionState::Member(id));
    }

    /// Add a plate (idempotent); it becomes the primary.
    pub fn add_plate(&mut self, id: PlateId) {
        if self.plate_ix.insert(id) {
            self.plates.push(id);
        }
        self.primary = Some(SelectionState::Plate(id));
    }

    /// Add a solid (idempotent); it becomes the primary.
    pub fn add_solid(&mut self, id: SolidId) {
        if self.solid_ix.insert(id) {
            self.solids.push(id);
        }
        self.primary = Some(SelectionState::Solid(id));
    }

    /// Add an entity (idempotent).  `None` is a no-op.
    pub fn add_state(&mut self, state: SelectionState) {
        match state {
            SelectionState::Node(id) => self.add_node(id),
            SelectionState::Member(id) => self.add_member(id),
            SelectionState::Plate(id) => self.add_plate(id),
            SelectionState::Solid(id) => self.add_solid(id),
            SelectionState::None => {}
        }
    }

    /// Remove an entity if present.  If it was the primary, the primary falls
    /// back to the last remaining entity.
    pub fn remove_state(&mut self, state: SelectionState) {
        match state {
            SelectionState::Node(id) => {
                if self.node_ix.remove(&id) {
                    self.nodes.retain(|&n| n != id);
                }
            }
            SelectionState::Member(id) => {
                if self.member_ix.remove(&id) {
                    self.members.retain(|&m| m != id);
                }
            }
            SelectionState::Plate(id) => {
                if self.plate_ix.remove(&id) {
                    self.plates.retain(|&p| p != id);
                }
            }
            SelectionState::Solid(id) => {
                if self.solid_ix.remove(&id) {
                    self.solids.retain(|&p| p != id);
                }
            }
            SelectionState::None => return,
        }
        if self.primary == Some(state) {
            self.primary = self.last();
        }
    }

    /// Add the entity if absent, remove it if present (Shift+click).
    pub fn toggle_state(&mut self, state: SelectionState) {
        if self.contains_state(state) {
            self.remove_state(state);
        } else {
            self.add_state(state);
        }
    }

    /// Extend with many entities (each becomes the primary in turn).
    pub fn extend_states(&mut self, states: impl IntoIterator<Item = SelectionState>) {
        for s in states {
            self.add_state(s);
        }
    }

    /// Remove many entities in one pass (O(n) — used by region subtract).
    pub fn remove_states(&mut self, states: impl IntoIterator<Item = SelectionState>) {
        let mut any = false;
        for s in states {
            any |= match s {
                SelectionState::Node(id) => self.node_ix.remove(&id),
                SelectionState::Member(id) => self.member_ix.remove(&id),
                SelectionState::Plate(id) => self.plate_ix.remove(&id),
                SelectionState::Solid(id) => self.solid_ix.remove(&id),
                SelectionState::None => false,
            };
        }
        if any {
            let (ni, mi, pi, si) = (
                &self.node_ix,
                &self.member_ix,
                &self.plate_ix,
                &self.solid_ix,
            );
            self.nodes.retain(|n| ni.contains(n));
            self.members.retain(|m| mi.contains(m));
            self.plates.retain(|p| pi.contains(p));
            self.solids.retain(|p| si.contains(p));
            match self.primary {
                Some(p) if self.contains_state(p) => {}
                _ => self.primary = self.last(),
            }
        }
    }

    /// Combine `hits` into the selection according to `mode`.
    pub fn combine(&mut self, mode: CombineMode, hits: impl IntoIterator<Item = SelectionState>) {
        match mode {
            CombineMode::Replace => {
                self.clear();
                self.extend_states(hits);
            }
            CombineMode::Add => self.extend_states(hits),
            CombineMode::Subtract => self.remove_states(hits),
        }
    }

    /// Iterate over the selected entities (nodes, then members, then plates).
    pub fn iter(&self) -> impl Iterator<Item = SelectionState> + '_ {
        self.nodes
            .iter()
            .copied()
            .map(SelectionState::Node)
            .chain(self.members.iter().copied().map(SelectionState::Member))
            .chain(self.plates.iter().copied().map(SelectionState::Plate))
            .chain(self.solids.iter().copied().map(SelectionState::Solid))
    }

    /// Drop entities that fail their predicate (used to prune deleted IDs).
    /// The primary is kept if it survives, otherwise it falls back to the last
    /// remaining entity (or `None`).
    pub fn retain<FN, FM, FP, FS>(&mut self, node_ok: FN, member_ok: FM, plate_ok: FP, solid_ok: FS)
    where
        FN: Fn(NodeId) -> bool,
        FM: Fn(MemberId) -> bool,
        FP: Fn(PlateId) -> bool,
        FS: Fn(SolidId) -> bool,
    {
        self.nodes.retain(|&n| node_ok(n));
        self.members.retain(|&m| member_ok(m));
        self.plates.retain(|&p| plate_ok(p));
        self.solids.retain(|&p| solid_ok(p));
        self.node_ix = self.nodes.iter().copied().collect();
        self.member_ix = self.members.iter().copied().collect();
        self.plate_ix = self.plates.iter().copied().collect();
        self.solid_ix = self.solids.iter().copied().collect();
        match self.primary {
            Some(p) if self.contains_state(p) => {}
            _ => self.primary = self.last(),
        }
    }

    /// Last remaining entity (plates, then members, then nodes — matching
    /// the reverse of the iteration order).
    fn last(&self) -> Option<SelectionState> {
        if let Some(&p) = self.solids.last() {
            Some(SelectionState::Solid(p))
        } else if let Some(&p) = self.plates.last() {
            Some(SelectionState::Plate(p))
        } else if let Some(&m) = self.members.last() {
            Some(SelectionState::Member(m))
        } else {
            self.nodes.last().copied().map(SelectionState::Node)
        }
    }
}

// ── Box-select hit test ───────────────────────────────────────────────

/// Largest a rubber-band drag may be and still count as a click (points).
pub const BOX_SELECT_CLICK_TOLERANCE: f64 = 4.0;

/// A screen-space axis-aligned rectangle (viewport-local points), normalised so
/// `min ≤ max` on both axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScreenRect {
    pub min: [f64; 2],
    pub max: [f64; 2],
}

impl ScreenRect {
    /// Build from two opposite corners (order independent).
    pub fn from_corners(a: [f64; 2], b: [f64; 2]) -> Self {
        Self {
            min: [a[0].min(b[0]), a[1].min(b[1])],
            max: [a[0].max(b[0]), a[1].max(b[1])],
        }
    }

    /// Width in points.
    pub fn width(&self) -> f64 {
        self.max[0] - self.min[0]
    }

    /// Height in points.
    pub fn height(&self) -> f64 {
        self.max[1] - self.min[1]
    }

    /// `true` when the rectangle is too small to be a deliberate box select —
    /// the caller should treat it as a click instead.
    pub fn is_click(&self) -> bool {
        self.width() < BOX_SELECT_CLICK_TOLERANCE && self.height() < BOX_SELECT_CLICK_TOLERANCE
    }

    /// Is the point inside (edges inclusive)?
    pub fn contains(&self, p: [f64; 2]) -> bool {
        p[0] >= self.min[0] && p[0] <= self.max[0] && p[1] >= self.min[1] && p[1] <= self.max[1]
    }

    /// A node whose projection `p` falls inside the rectangle is selected.
    pub fn hits_point(&self, p: [f64; 2]) -> bool {
        self.contains(p)
    }

    /// A member is selected when **both** projected endpoints fall inside the
    /// rectangle (its projection is treated as its two end points).
    pub fn hits_segment(&self, a: [f64; 2], b: [f64; 2]) -> bool {
        self.contains(a) && self.contains(b)
    }
}

/// A screen region a box or polygon selection tests projected nodes
/// against (viewport-local points).
#[derive(Debug, Clone, PartialEq)]
pub enum ScreenRegion {
    Rect(ScreenRect),
    /// Closed polygon (≥ 3 vertices), with its bounds for a quick reject.
    Polygon {
        pts: Vec<[f64; 2]>,
        min: [f64; 2],
        max: [f64; 2],
    },
}

impl ScreenRegion {
    /// Polygon region; `None` for fewer than 3 vertices.
    pub fn polygon(pts: Vec<[f64; 2]>) -> Option<Self> {
        if pts.len() < 3 {
            return None;
        }
        let (min, max) = structural_model::select::polygon_bounds(&pts)?;
        Some(ScreenRegion::Polygon { pts, min, max })
    }

    /// Is the projected point inside?
    pub fn contains(&self, p: [f64; 2]) -> bool {
        match self {
            ScreenRegion::Rect(r) => r.contains(p),
            ScreenRegion::Polygon { pts, min, max } => {
                p[0] >= min[0]
                    && p[0] <= max[0]
                    && p[1] >= min[1]
                    && p[1] <= max[1]
                    && structural_model::select::point_in_polygon(p, pts)
            }
        }
    }
}

/// Selection filter (GUI round G3): restricts **click, box and polygon**
/// selection to the chosen entity types.  Session-only view state
/// (never persisted, so a forgotten filter cannot survive a restart),
/// default = all four types allowed.  Select-all / invert / by-number /
/// by-property are deliberately **not** filtered (explicit commands).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SelectionFilter {
    pub nodes: bool,
    pub members: bool,
    pub plates: bool,
    pub solids: bool,
}

impl Default for SelectionFilter {
    fn default() -> Self {
        Self {
            nodes: true,
            members: true,
            plates: true,
            solids: true,
        }
    }
}

impl SelectionFilter {
    /// `true` when the filter restricts nothing.
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Type-level test.
    pub fn allows_type(&self, state: SelectionState) -> bool {
        match state {
            SelectionState::None => false,
            SelectionState::Node(_) => self.nodes,
            SelectionState::Member(_) => self.members,
            SelectionState::Plate(_) => self.plates,
            SelectionState::Solid(_) => self.solids,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_to_none() {
        assert_eq!(SelectionState::default(), SelectionState::None);
    }

    #[test]
    fn selection_filter_defaults_and_type_rules() {
        let f = SelectionFilter::default();
        assert!(f.is_default());
        assert!(f.allows_type(SelectionState::Node(NodeId(1))));
        assert!(f.allows_type(SelectionState::Member(MemberId(1))));
        assert!(f.allows_type(SelectionState::Plate(PlateId(1))));
        assert!(f.allows_type(SelectionState::Solid(SolidId(1))));
        assert!(!f.allows_type(SelectionState::None));
        // Plates only.
        let f = SelectionFilter {
            nodes: false,
            members: false,
            solids: false,
            ..f
        };
        assert!(!f.is_default());
        assert!(f.allows_type(SelectionState::Plate(PlateId(1))));
        assert!(!f.allows_type(SelectionState::Node(NodeId(1))));
    }

    #[test]
    fn node_helpers() {
        let s = SelectionState::Node(NodeId(3));
        assert!(s.is_node());
        assert!(!s.is_member());
        assert_eq!(s.node_id(), Some(NodeId(3)));
        assert_eq!(s.member_id(), None);
    }

    #[test]
    fn member_helpers() {
        let s = SelectionState::Member(MemberId(5));
        assert!(!s.is_node());
        assert!(s.is_member());
        assert_eq!(s.node_id(), None);
        assert_eq!(s.member_id(), Some(MemberId(5)));
    }

    // ── SelectionSet ────────────────────────────────────────────────────

    #[test]
    fn set_defaults_to_empty() {
        let set = SelectionSet::default();
        assert!(set.is_empty());
        assert_eq!(set.len(), 0);
        assert_eq!(set.primary(), SelectionState::None);
        assert_eq!(set.single(), None);
    }

    #[test]
    fn set_single_roundtrip() {
        let set = SelectionSet::from_single(SelectionState::Node(NodeId(2)));
        assert_eq!(set.len(), 1);
        assert!(set.contains_node(NodeId(2)));
        assert_eq!(set.primary(), SelectionState::Node(NodeId(2)));
        assert_eq!(set.single(), Some(SelectionState::Node(NodeId(2))));

        // A `None` single selection is empty.
        let none = SelectionSet::from_single(SelectionState::None);
        assert!(none.is_empty());
        assert_eq!(none.single(), None);
    }

    #[test]
    fn set_add_is_idempotent_and_sets_primary() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_node(NodeId(1));
        set.add_member(MemberId(7));
        assert_eq!(set.node_count(), 1);
        assert_eq!(set.member_count(), 1);
        assert_eq!(set.len(), 2);
        // The most recently added entity is primary.
        assert_eq!(set.primary(), SelectionState::Member(MemberId(7)));
        // Order is preserved: nodes then members.
        let states: Vec<_> = set.iter().collect();
        assert_eq!(
            states,
            vec![
                SelectionState::Node(NodeId(1)),
                SelectionState::Member(MemberId(7))
            ]
        );
    }

    #[test]
    fn set_single_is_none_when_multiple() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_node(NodeId(2));
        assert_eq!(set.single(), None);
        // `primary` still resolves (last-clicked).
        assert_eq!(set.primary(), SelectionState::Node(NodeId(2)));
    }

    #[test]
    fn set_toggle_roundtrip() {
        let mut set = SelectionSet::default();
        set.toggle_state(SelectionState::Node(NodeId(3)));
        assert!(set.contains_node(NodeId(3)));
        set.toggle_state(SelectionState::Node(NodeId(3)));
        assert!(!set.contains_node(NodeId(3)));
        assert!(set.is_empty());
        assert_eq!(set.primary(), SelectionState::None);
    }

    #[test]
    fn set_remove_primary_falls_back() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_member(MemberId(2));
        assert_eq!(set.primary(), SelectionState::Member(MemberId(2)));
        set.remove_state(SelectionState::Member(MemberId(2)));
        // Falls back to the only remaining entity.
        assert_eq!(set.primary(), SelectionState::Node(NodeId(1)));
        assert_eq!(set.len(), 1);
    }

    #[test]
    fn set_remove_absent_is_noop() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.remove_state(SelectionState::Member(MemberId(9)));
        assert_eq!(set.len(), 1);
        assert_eq!(set.primary(), SelectionState::Node(NodeId(1)));
        // Removing `None` never touches anything.
        set.remove_state(SelectionState::None);
        assert_eq!(set.len(), 1);
    }

    #[test]
    fn set_clear() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_member(MemberId(2));
        set.clear();
        assert!(set.is_empty());
        assert_eq!(set.primary(), SelectionState::None);
    }

    #[test]
    fn set_set_single_replaces() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_member(MemberId(2));
        set.set_single(SelectionState::Member(MemberId(5)));
        assert_eq!(set.len(), 1);
        assert!(!set.contains_node(NodeId(1)));
        assert!(set.contains_member(MemberId(5)));
        assert_eq!(set.single(), Some(SelectionState::Member(MemberId(5))));
    }

    #[test]
    fn set_extend_states() {
        let mut set = SelectionSet::default();
        set.extend_states([
            SelectionState::Node(NodeId(1)),
            SelectionState::Member(MemberId(2)),
            SelectionState::Node(NodeId(1)),
        ]);
        assert_eq!(set.node_count(), 1);
        assert_eq!(set.member_count(), 1);
        assert_eq!(set.len(), 2);
    }

    #[test]
    fn set_retain_prunes_deleted_ids() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_node(NodeId(2));
        set.add_member(MemberId(3));
        set.add_member(MemberId(4));
        // Node 1 and member 4 were deleted; node 2 is primary.
        set.remove_state(SelectionState::Member(MemberId(4)));
        set.add_node(NodeId(2)); // re-add → primary = Node(2)
        assert_eq!(set.primary(), SelectionState::Node(NodeId(2)));

        set.retain(|n| n == NodeId(2), |m| m == MemberId(3), |_| true, |_| true);
        assert!(!set.contains_node(NodeId(1)));
        assert!(set.contains_node(NodeId(2)));
        assert!(set.contains_member(MemberId(3)));
        assert!(!set.contains_member(MemberId(4)));
        assert_eq!(set.primary(), SelectionState::Node(NodeId(2)));
    }

    #[test]
    fn set_retain_drops_deleted_primary() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_node(NodeId(2));
        // Primary is Node(2); delete it and keep Node(1).
        set.retain(|n| n == NodeId(1), |_| false, |_| false, |_| false);
        assert_eq!(set.len(), 1);
        assert_eq!(set.primary(), SelectionState::Node(NodeId(1)));
    }

    #[test]
    fn set_retain_to_empty_clears_primary() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_member(MemberId(2));
        set.retain(|_| false, |_| false, |_| false, |_| false);
        assert!(set.is_empty());
        assert_eq!(set.primary(), SelectionState::None);
    }

    #[test]
    fn set_contains_state() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_member(MemberId(2));
        assert!(set.contains_state(SelectionState::Node(NodeId(1))));
        assert!(set.contains_state(SelectionState::Member(MemberId(2))));
        assert!(!set.contains_state(SelectionState::Node(NodeId(9))));
        assert!(!set.contains_state(SelectionState::None));
    }

    // ── ScreenRect (box-select math) ────────────────────────────────────

    #[test]
    fn screen_rect_normalises_corners() {
        let r = ScreenRect::from_corners([10.0, 40.0], [30.0, 20.0]);
        assert_eq!(r.min, [10.0, 20.0]);
        assert_eq!(r.max, [30.0, 40.0]);
        assert_eq!(r.width(), 20.0);
        assert_eq!(r.height(), 20.0);
    }

    #[test]
    fn screen_rect_contains_inclusive() {
        let r = ScreenRect::from_corners([0.0, 0.0], [10.0, 10.0]);
        assert!(r.contains([0.0, 0.0]));
        assert!(r.contains([10.0, 10.0]));
        assert!(r.contains([5.0, 5.0]));
        assert!(!r.contains([-0.1, 5.0]));
        assert!(!r.contains([5.0, 10.1]));
    }

    #[test]
    fn screen_rect_hit_predicates() {
        let r = ScreenRect::from_corners([0.0, 0.0], [10.0, 10.0]);
        // Node: point inside.
        assert!(r.hits_point([5.0, 5.0]));
        assert!(!r.hits_point([15.0, 5.0]));
        // Member: both endpoints inside.
        assert!(r.hits_segment([1.0, 1.0], [9.0, 9.0]));
        assert!(!r.hits_segment([1.0, 1.0], [11.0, 9.0]));
        assert!(!r.hits_segment([1.0, 1.0], [5.0, -1.0]));
    }

    #[test]
    fn screen_rect_is_click_for_degenerate_boxes() {
        let r = ScreenRect::from_corners([5.0, 5.0], [6.0, 6.0]);
        assert!(r.is_click());
        let r = ScreenRect::from_corners([5.0, 5.0], [50.0, 6.0]);
        assert!(!r.is_click());
    }

    // ── Plates (interaction & selection round) ──────────────────────────

    #[test]
    fn plates_in_the_set() {
        let mut set = SelectionSet::default();
        set.add_node(NodeId(1));
        set.add_plate(PlateId(4));
        set.add_plate(PlateId(4));
        assert_eq!(set.plate_count(), 1);
        assert_eq!(set.len(), 2);
        assert_eq!(set.primary(), SelectionState::Plate(PlateId(4)));
        assert!(set.contains_state(SelectionState::Plate(PlateId(4))));
        assert_eq!(set.iter().last(), Some(SelectionState::Plate(PlateId(4))));
        set.toggle_state(SelectionState::Plate(PlateId(4)));
        assert_eq!(set.primary(), SelectionState::Node(NodeId(1)));
        let single = SelectionSet::from_single(SelectionState::Plate(PlateId(9)));
        assert_eq!(single.single(), Some(SelectionState::Plate(PlateId(9))));
        assert!(SelectionState::Plate(PlateId(9)).is_plate());
        assert_eq!(
            SelectionState::Plate(PlateId(9)).plate_id(),
            Some(PlateId(9))
        );
    }

    #[test]
    fn plates_retain_and_subtract() {
        let mut set = SelectionSet::default();
        set.extend_states([
            SelectionState::Plate(PlateId(1)),
            SelectionState::Plate(PlateId(2)),
            SelectionState::Member(MemberId(3)),
        ]);
        set.retain(|_| true, |_| true, |p| p != PlateId(2), |_| true);
        assert_eq!(set.plates(), &[PlateId(1)]);
        assert_eq!(set.primary(), SelectionState::Member(MemberId(3)));
        set.combine(
            CombineMode::Subtract,
            [
                SelectionState::Member(MemberId(3)),
                SelectionState::Node(NodeId(7)),
            ],
        );
        assert_eq!(set.len(), 1);
        assert_eq!(set.primary(), SelectionState::Plate(PlateId(1)));
        set.combine(CombineMode::Add, [SelectionState::Node(NodeId(7))]);
        assert_eq!(set.len(), 2);
        set.combine(CombineMode::Replace, [SelectionState::Node(NodeId(8))]);
        assert_eq!(set.single(), Some(SelectionState::Node(NodeId(8))));
    }

    #[test]
    fn set_solid_roundtrip() {
        let mut set = SelectionSet::default();
        set.add_solid(SolidId(4));
        set.add_solid(SolidId(4));
        set.add_plate(PlateId(1));
        assert_eq!(set.solid_count(), 1);
        assert_eq!(set.solids(), &[SolidId(4)]);
        assert!(set.contains_solid(SolidId(4)));
        assert!(set.contains_state(SelectionState::Solid(SolidId(4))));
        assert_eq!(set.len(), 2);
        set.remove_state(SelectionState::Plate(PlateId(1)));
        assert_eq!(set.primary(), SelectionState::Solid(SolidId(4)));
        assert_eq!(set.single(), Some(SelectionState::Solid(SolidId(4))));
        assert!(SelectionState::Solid(SolidId(4)).is_solid());
        assert_eq!(
            SelectionState::Solid(SolidId(4)).solid_id(),
            Some(SolidId(4))
        );
        set.retain(|_| true, |_| true, |_| true, |_| false);
        assert!(set.is_empty());
    }

    #[test]
    fn combine_mode_from_modifiers() {
        assert_eq!(
            CombineMode::from_modifiers(false, false),
            CombineMode::Replace
        );
        assert_eq!(CombineMode::from_modifiers(true, false), CombineMode::Add);
        assert_eq!(CombineMode::from_modifiers(false, true), CombineMode::Add);
        assert_eq!(
            CombineMode::from_modifiers(true, true),
            CombineMode::Subtract
        );
    }

    #[test]
    fn set_equality_ignores_index_but_not_order() {
        let mut a = SelectionSet::default();
        a.add_node(NodeId(1));
        a.add_node(NodeId(2));
        let mut b = SelectionSet::default();
        b.add_node(NodeId(1));
        b.add_node(NodeId(2));
        assert_eq!(a, b);
        b.remove_state(SelectionState::Node(NodeId(2)));
        assert_ne!(a, b);
    }

    #[test]
    fn polygon_region() {
        let tri = ScreenRegion::polygon(vec![[0.0, 0.0], [10.0, 0.0], [0.0, 10.0]]).unwrap();
        assert!(tri.contains([2.0, 2.0]));
        assert!(!tri.contains([8.0, 8.0]));
        assert!(!tri.contains([-1.0, 2.0]));
        assert!(ScreenRegion::polygon(vec![[0.0, 0.0], [1.0, 1.0]]).is_none());
        let r = ScreenRegion::Rect(ScreenRect::from_corners([0.0, 0.0], [5.0, 5.0]));
        assert!(r.contains([5.0, 0.0]));
    }
}
