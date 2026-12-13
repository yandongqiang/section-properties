//! Multi-selection **batch edit** (Civil NX: edit the properties of many
//! selected objects at once).  GUI-free.
//!
//! * [`summarize`] reports, per field, whether the selected objects share a
//!   value ([`Common::Same`]) or differ ([`Common::Multiple`]) — the
//!   inspector shows the latter as “Multiple”.
//! * [`BatchEdit`] holds only the fields the user actually changed; every
//!   other field is left untouched on every object.
//! * [`EditModel::apply_batch`] validates everything first and applies the
//!   whole batch atomically (on error the model is unchanged) with a single
//!   revision bump, so the caller commits it as **one undo step**.
//! * [`filter_targets`] narrows a selection (by kind / material / section /
//!   structure group / plate thickness) for the *Batch Modify* dialog.
//!
//! The result of a batch equals the result of the equivalent sequence of
//! single edits (`assign_properties`, `change_member_params`,
//! `translate_nodes`, `set_support`, plate edits) — see the tests.

use std::collections::{HashMap, HashSet};

use super::{EditError, EditModel, MemberId, NodeId, SupportSpec};
use crate::plate::PlateKind;
use crate::project::{Vec3, cross, length, normalize, sub};
use crate::properties::{MaterialId, SectionId};
use crate::select::Matched;
use nx_i18n::trf;

/// Whether the selected objects share a value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Common<T> {
    /// No object of the kind is selected.
    Empty,
    /// Every selected object has this value.
    Same(T),
    /// The selected objects differ.
    Multiple,
}

impl<T: PartialEq + Copy> Common<T> {
    fn push(&mut self, v: T) {
        *self = match *self {
            Common::Empty => Common::Same(v),
            Common::Same(a) if a == v => Common::Same(a),
            _ => Common::Multiple,
        };
    }
    /// The shared value, if any.
    pub fn same(self) -> Option<T> {
        match self {
            Common::Same(v) => Some(v),
            _ => None,
        }
    }
    pub fn is_multiple(self) -> bool {
        matches!(self, Common::Multiple)
    }
}

/// β angles closer than this (degrees) count as equal in the summary.
pub const BETA_TOL: f64 = 1e-9;

/// Per-field common values of a selection.
#[derive(Debug, Clone, PartialEq)]
pub struct BatchSummary {
    pub nodes: usize,
    pub members: usize,
    pub plates: usize,
    pub member_material: Common<Option<MaterialId>>,
    pub member_section: Common<Option<SectionId>>,
    /// β rounded to [`BETA_TOL`] (degrees).
    pub member_beta: Common<f64>,
    /// `[rx_i, ry_i, rz_i, rx_j, ry_j, rz_j]`.
    pub member_releases: [Common<bool>; 6],
    /// Members belonging to a tapered section group.
    pub tapered_members: usize,
    pub node_support: Common<Option<SupportSpec>>,
    pub plate_thickness: Common<f64>,
    pub plate_material: Common<Option<u32>>,
    pub plate_kind: Common<PlateKind>,
}

/// Summarize the selected objects (unknown IDs are ignored).
pub fn summarize(model: &EditModel, t: &Matched) -> BatchSummary {
    let mut s = BatchSummary {
        nodes: 0,
        members: 0,
        plates: 0,
        member_material: Common::Empty,
        member_section: Common::Empty,
        member_beta: Common::Empty,
        member_releases: [Common::Empty; 6],
        tapered_members: 0,
        node_support: Common::Empty,
        plate_thickness: Common::Empty,
        plate_material: Common::Empty,
        plate_kind: Common::Empty,
    };
    let tapered = tapered_member_set(model);
    let mset: HashSet<MemberId> = t.members.iter().copied().collect();
    let pos: HashMap<NodeId, Vec3> = if mset.is_empty() {
        HashMap::new()
    } else {
        model
            .nodes
            .iter()
            .map(|n| (n.id, [n.x, n.y, n.z]))
            .collect()
    };
    for m in model.members.iter().filter(|m| mset.contains(&m.id)) {
        s.members += 1;
        s.member_material.push(m.material);
        s.member_section.push(m.section_id);
        let beta = match (pos.get(&m.node_i), pos.get(&m.node_j)) {
            (Some(a), Some(b)) => super::civil_nx_beta(sub(*b, *a), m.ref_vec),
            _ => None,
        };
        if let Some(b) = beta {
            let r = (b / BETA_TOL).round() * BETA_TOL;
            // −0 and 0 are the same angle.
            s.member_beta.push(if r == 0.0 { 0.0 } else { r });
        }
        for (k, c) in s.member_releases.iter_mut().enumerate() {
            c.push(m.releases[k]);
        }
        if tapered.contains(&m.id.0) {
            s.tapered_members += 1;
        }
    }
    let sup: HashMap<NodeId, SupportSpec> = model.supports.iter().copied().collect();
    let nset: HashSet<NodeId> = t.nodes.iter().copied().collect();
    for n in model.nodes.iter().filter(|n| nset.contains(&n.id)) {
        s.nodes += 1;
        s.node_support
            .push(sup.get(&n.id).copied().filter(|sp| !sp.is_free()));
    }
    let pset: HashSet<u32> = t.plates.iter().copied().collect();
    for p in model.plates.plates.iter().filter(|p| pset.contains(&p.id)) {
        s.plates += 1;
        s.plate_thickness.push(p.thickness);
        s.plate_material.push(p.material);
        s.plate_kind.push(p.kind);
    }
    s
}

fn tapered_member_set(model: &EditModel) -> HashSet<u32> {
    model
        .tapered_groups
        .iter()
        .flat_map(|g| g.members.iter().copied())
        .collect()
}

/// How a batch changes node supports.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SupportChange {
    /// Replace each node's support with this one.
    Replace(SupportSpec),
    /// Add these constraints to each node's existing support (DOFs already
    /// constrained keep their prescribed value).
    Merge(SupportSpec),
    /// Remove the support.
    Clear,
}

/// The fields a batch changes.  `None` = leave unchanged.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BatchEdit {
    // ── members ──
    pub member_material: Option<MaterialId>,
    pub member_section: Option<SectionId>,
    /// Civil NX β angle (degrees), applied from each member's own axis.
    pub member_beta: Option<f64>,
    /// Per release DOF: `Some(on)` sets it, `None` keeps it.
    pub member_releases: [Option<bool>; 6],
    /// Also assign `member_section` to members of a tapered group
    /// (default off: they are skipped and reported, because their section is
    /// generated by the group).
    pub override_tapered: bool,
    // ── nodes ──
    /// Global SI offset (the UI converts UCS / display units).
    pub node_offset: Option<Vec3>,
    pub node_support: Option<SupportChange>,
    // ── plates ──
    pub plate_thickness: Option<f64>,
    /// `Some(None)` = the default plate material.
    pub plate_material: Option<Option<u32>>,
    pub plate_kind: Option<PlateKind>,
}

impl BatchEdit {
    pub fn touches_members(&self) -> bool {
        self.member_material.is_some()
            || self.member_section.is_some()
            || self.member_beta.is_some()
            || self.member_releases.iter().any(|r| r.is_some())
    }
    pub fn touches_nodes(&self) -> bool {
        self.node_offset.is_some() || self.node_support.is_some()
    }
    pub fn touches_plates(&self) -> bool {
        self.plate_thickness.is_some() || self.plate_material.is_some() || self.plate_kind.is_some()
    }
    /// No field changed.
    pub fn is_empty(&self) -> bool {
        !(self.touches_members() || self.touches_nodes() || self.touches_plates())
    }
}

/// What a batch did.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BatchReport {
    /// Objects whose data actually changed.
    pub changed_nodes: usize,
    pub changed_members: usize,
    pub changed_plates: usize,
    /// Tapered-group members skipped by a section assignment.
    pub skipped_tapered: Vec<MemberId>,
}

impl BatchReport {
    pub fn changed(&self) -> usize {
        self.changed_nodes + self.changed_members + self.changed_plates
    }
}

fn op(s: String) -> EditError {
    EditError::InvalidOperation(s)
}

impl EditModel {
    /// Apply `edit` to the targets (atomic, one revision bump; see the
    /// module docs).  Fields that do not apply to a kind are ignored for it.
    /// Returns what changed; an unchanged model is not an error (the caller
    /// then records no undo step).
    pub fn apply_batch(&mut self, t: &Matched, edit: &BatchEdit) -> Result<BatchReport, EditError> {
        if edit.is_empty() {
            return Err(op(trf!("nothing to change", "没有要修改的项")));
        }
        if t.is_empty() {
            return Err(op(trf!("nothing selected", "未选择对象")));
        }
        // ── validate references and values first ──
        if let Some(mid) = edit.member_material {
            self.material(mid)
                .ok_or_else(|| op(trf!("material {} not found", "未找到材料 {}", mid.0)))?;
        }
        if let Some(sid) = edit.member_section {
            self.section_prop(sid)
                .ok_or_else(|| op(trf!("section {} not found", "未找到截面 {}", sid.0)))?;
        }
        if let Some(b) = edit.member_beta
            && !b.is_finite()
        {
            return Err(EditError::InvalidRefVec(trf!(
                "β must be finite",
                "β 必须为有限数"
            )));
        }
        if let Some(d) = edit.node_offset
            && !d.iter().all(|c| c.is_finite())
        {
            return Err(EditError::NonFiniteCoordinate);
        }
        if let Some(h) = edit.plate_thickness
            && !(h.is_finite() && h > 0.0)
        {
            return Err(op(trf!(
                "plate thickness must be positive",
                "板厚必须为正数"
            )));
        }
        if let Some(Some(mid)) = edit.plate_material {
            self.material(MaterialId(mid))
                .ok_or_else(|| op(trf!("material {} not found", "未找到材料 {}", mid)))?;
        }
        let node_idx: HashMap<NodeId, usize> = self
            .nodes
            .iter()
            .enumerate()
            .map(|(i, n)| (n.id, i))
            .collect();
        for id in &t.nodes {
            if !node_idx.contains_key(id) {
                return Err(EditError::NodeNotFound(*id));
            }
        }
        let mset: HashSet<MemberId> = t.members.iter().copied().collect();
        if mset.len() != self.members.iter().filter(|m| mset.contains(&m.id)).count() {
            let have: HashSet<MemberId> = self.members.iter().map(|m| m.id).collect();
            let missing = t
                .members
                .iter()
                .find(|m| !have.contains(m))
                .copied()
                .unwrap_or(MemberId(0));
            return Err(EditError::MemberNotFound(missing));
        }
        let pset: HashSet<u32> = t.plates.iter().copied().collect();
        if pset.len()
            != self
                .plates
                .plates
                .iter()
                .filter(|p| pset.contains(&p.id))
                .count()
        {
            let have: HashSet<u32> = self.plates.plates.iter().map(|p| p.id).collect();
            let missing = t
                .plates
                .iter()
                .find(|p| !have.contains(p))
                .copied()
                .unwrap_or(0);
            return Err(op(trf!("plate {} not found", "未找到板单元 {}", missing)));
        }

        // ── apply on a working copy (atomic) ──
        let mut w = self.clone();
        let mut rep = BatchReport::default();
        let mut changed_m: HashSet<MemberId> = HashSet::new();

        // Nodes first: β is then taken from the members' final axes.
        if !t.nodes.is_empty() {
            if let Some(d) = edit.node_offset
                && length(d) > 0.0
            {
                let moved: HashSet<NodeId> = t.nodes.iter().copied().collect();
                for n in w.nodes.iter_mut().filter(|n| moved.contains(&n.id)) {
                    n.x += d[0];
                    n.y += d[1];
                    n.z += d[2];
                }
                let pos: HashMap<NodeId, Vec3> =
                    w.nodes.iter().map(|n| (n.id, [n.x, n.y, n.z])).collect();
                for m in w.members.iter_mut() {
                    let (a, b) = (pos[&m.node_i], pos[&m.node_j]);
                    let axis = sub(b, a);
                    if length(axis) < 1e-12 {
                        return Err(EditError::ZeroLengthMember);
                    }
                    if moved.contains(&m.node_i) || moved.contains(&m.node_j) {
                        m.ref_vec = fix_ref_vec(axis, m.ref_vec);
                    }
                }
                rep.changed_nodes = moved.len();
            }
            if let Some(ch) = edit.node_support {
                let mut sup: HashMap<NodeId, usize> = w
                    .supports
                    .iter()
                    .enumerate()
                    .map(|(i, (n, _))| (*n, i))
                    .collect();
                let mut n_changed: HashSet<NodeId> = HashSet::new();
                let mut remove: HashSet<NodeId> = HashSet::new();
                for &id in &t.nodes {
                    let cur = sup.get(&id).map(|&i| w.supports[i].1);
                    let new = match ch {
                        SupportChange::Replace(s) => Some(s),
                        SupportChange::Merge(s) => {
                            let mut d = cur.unwrap_or_default().dofs();
                            for (k, v) in s.dofs().iter().enumerate() {
                                if d[k].is_none() {
                                    d[k] = *v;
                                }
                            }
                            Some(SupportSpec::custom(d))
                        }
                        SupportChange::Clear => None,
                    }
                    .filter(|s| !s.is_free());
                    if new == cur.filter(|s| !s.is_free()) && !(new.is_none() && cur.is_some()) {
                        continue;
                    }
                    match (new, sup.get(&id)) {
                        (Some(s), Some(&i)) => w.supports[i].1 = s,
                        (Some(s), None) => {
                            sup.insert(id, w.supports.len());
                            w.supports.push((id, s));
                        }
                        (None, Some(_)) => {
                            remove.insert(id);
                        }
                        (None, None) => continue,
                    }
                    n_changed.insert(id);
                }
                if !remove.is_empty() {
                    w.supports.retain(|(n, _)| !remove.contains(n));
                }
                if edit.node_offset.is_none_or(|d| length(d) == 0.0) {
                    rep.changed_nodes = n_changed.len();
                } else {
                    rep.changed_nodes = rep.changed_nodes.max(n_changed.len());
                }
            }
        }

        if !mset.is_empty() && edit.touches_members() {
            let tapered = tapered_member_set(&w);
            let pos: HashMap<NodeId, Vec3> =
                w.nodes.iter().map(|n| (n.id, [n.x, n.y, n.z])).collect();
            let (mats, secs) = (w.materials.clone(), w.sections.clone());
            for m in w.members.iter_mut().filter(|m| mset.contains(&m.id)) {
                let before = (
                    m.material,
                    m.section_id,
                    m.ref_vec,
                    m.releases,
                    sec_key(&m.section),
                    m.density,
                );
                let mut relink = false;
                if let Some(mid) = edit.member_material {
                    m.material = Some(mid);
                    relink = true;
                }
                if let Some(sid) = edit.member_section {
                    if tapered.contains(&m.id.0) && !edit.override_tapered {
                        rep.skipped_tapered.push(m.id);
                    } else {
                        m.section_id = Some(sid);
                        relink = true;
                    }
                }
                if relink {
                    Self::sync_member(m, &mats, &secs)?;
                }
                if let Some(b) = edit.member_beta {
                    let axis = sub(pos[&m.node_j], pos[&m.node_i]);
                    m.ref_vec = super::civil_nx_ref_vec(axis, b).ok_or_else(|| {
                        EditError::InvalidRefVec(format!("β must be finite (element M{})", m.id.0))
                    })?;
                }
                for (k, r) in edit.member_releases.iter().enumerate() {
                    if let Some(on) = r {
                        m.releases[k] = *on;
                    }
                }
                let after = (
                    m.material,
                    m.section_id,
                    m.ref_vec,
                    m.releases,
                    sec_key(&m.section),
                    m.density,
                );
                if before != after {
                    changed_m.insert(m.id);
                }
            }
            rep.changed_members = changed_m.len();
        }

        if !pset.is_empty() && edit.touches_plates() {
            for p in w.plates.plates.iter_mut().filter(|p| pset.contains(&p.id)) {
                let before = (p.thickness, p.material, p.kind);
                if let Some(h) = edit.plate_thickness {
                    p.thickness = h;
                }
                if let Some(mat) = edit.plate_material {
                    p.material = mat;
                }
                if let Some(k) = edit.plate_kind {
                    p.kind = k;
                }
                if before != (p.thickness, p.material, p.kind) {
                    rep.changed_plates += 1;
                }
            }
        }

        if rep.changed() > 0 {
            w.bump_revision();
            w.revision = w.revision.max(self.revision + 1);
            *self = w;
        }
        Ok(rep)
    }
}

fn sec_key(s: &structural_analysis::FrameSection3D) -> [u64; 6] {
    [s.E(), s.G(), s.area(), s.iy(), s.iz(), s.j()].map(f64::to_bits)
}

/// Keep a reference vector valid after a member's axis changed (same rule
/// as the node transform operations).
fn fix_ref_vec(axis: Vec3, rv: Vec3) -> Vec3 {
    let a = normalize(axis);
    let r = normalize(rv);
    if length(r) == 0.0 || length(cross(a, r)) < 1e-6 {
        if length(cross(a, [0.0, 0.0, 1.0])) < 1e-6 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        }
    } else {
        rv
    }
}

// ── filter (Batch Modify dialog) ─────────────────────────────────────

/// Narrow a selection.  Every *active* criterion must hold; a criterion
/// that does not apply to an object's kind excludes that object (e.g. a
/// section filter keeps only members).
#[derive(Debug, Clone, PartialEq)]
pub struct BatchFilter {
    pub nodes: bool,
    pub members: bool,
    pub plates: bool,
    /// Members and plates with this material (`Some(None)` = none assigned).
    pub material: Option<Option<MaterialId>>,
    /// Members with this section.
    pub section: Option<SectionId>,
    /// Members in this structure group.
    pub structure_group: Option<String>,
    /// Plates of this thickness (± `thickness_tol`, metres).
    pub thickness: Option<f64>,
    pub thickness_tol: f64,
}

/// Default thickness match tolerance (m) — a GUI default, editable.
pub const DEFAULT_THICKNESS_TOL: f64 = 1e-6;

impl Default for BatchFilter {
    fn default() -> Self {
        Self {
            nodes: true,
            members: true,
            plates: true,
            material: None,
            section: None,
            structure_group: None,
            thickness: None,
            thickness_tol: DEFAULT_THICKNESS_TOL,
        }
    }
}

/// Apply a [`BatchFilter`] to a selection (result sorted ascending).
pub fn filter_targets(model: &EditModel, sel: &Matched, f: &BatchFilter) -> Matched {
    let mut out = Matched::default();
    let node_crit = f.material.is_some()
        || f.section.is_some()
        || f.structure_group.is_some()
        || f.thickness.is_some();
    if f.nodes && !node_crit {
        let have: HashSet<NodeId> = model.nodes.iter().map(|n| n.id).collect();
        out.nodes = sel
            .nodes
            .iter()
            .copied()
            .filter(|n| have.contains(n))
            .collect();
    }
    if f.members && f.thickness.is_none() {
        let group: Option<HashSet<u32>> = f.structure_group.as_ref().map(|name| {
            model
                .construction()
                .structure_groups
                .iter()
                .find(|g| &g.name == name)
                .map(|g| g.ids.iter().copied().collect())
                .unwrap_or_default()
        });
        let s: HashSet<MemberId> = sel.members.iter().copied().collect();
        out.members = model
            .members
            .iter()
            .filter(|m| s.contains(&m.id))
            .filter(|m| f.material.is_none_or(|x| m.material == x))
            .filter(|m| f.section.is_none_or(|x| m.section_id == Some(x)))
            .filter(|m| group.as_ref().is_none_or(|g| g.contains(&m.id.0)))
            .map(|m| m.id)
            .collect();
    }
    if f.plates && f.section.is_none() && f.structure_group.is_none() {
        let s: HashSet<u32> = sel.plates.iter().copied().collect();
        let tol = f.thickness_tol.max(0.0);
        out.plates = model
            .plates
            .plates
            .iter()
            .filter(|p| s.contains(&p.id))
            .filter(|p| f.material.is_none_or(|x| p.material == x.map(|m| m.0)))
            .filter(|p| f.thickness.is_none_or(|h| (p.thickness - h).abs() <= tol))
            .map(|p| p.id)
            .collect();
    }
    out.nodes.sort_unstable();
    out.members.sort_unstable();
    out.plates.sort_unstable();
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::{CopyMode, ElementParamChange};
    use crate::persistence::serialize_project;
    use crate::properties::{MaterialProp, SectionShape, UserShape, Variation};

    fn rect(h: f64, b: f64) -> SectionShape {
        SectionShape::User(UserShape::I {
            h,
            b,
            tw: 0.012,
            tf: 0.02,
        })
    }

    /// A 10×10 grid of nodes with 100+ members, two materials / sections and
    /// a row of plates.
    fn grid() -> (
        EditModel,
        Vec<MemberId>,
        MaterialId,
        MaterialId,
        SectionId,
        SectionId,
    ) {
        let mut m = EditModel::new();
        let mut ids = vec![];
        for j in 0..11 {
            for i in 0..11 {
                ids.push(m.add_node(i as f64, j as f64, 0.0).unwrap());
            }
        }
        let at = |i: usize, j: usize| ids[j * 11 + i];
        let mut mem = vec![];
        for j in 0..11 {
            for i in 0..10 {
                mem.push(m.add_member(at(i, j), at(i + 1, j)).unwrap());
            }
        }
        for j in 0..10 {
            let up = m.add_node(0.0, j as f64, 3.0).unwrap();
            mem.push(m.add_member(at(0, j), up).unwrap());
        }
        let ma = m
            .add_material(MaterialProp::user(MaterialId(1), "A", 2.0e11, 0.3, 7850.0))
            .unwrap();
        let mb = m
            .add_material(MaterialProp::user(MaterialId(2), "B", 3.0e10, 0.2, 2500.0))
            .unwrap();
        let sa = m.add_section("S1", rect(0.5, 0.2)).unwrap();
        let sb = m.add_section("S2", rect(0.6, 0.3)).unwrap();
        for j in 0..3 {
            m.add_plate(&[at(0, j), at(1, j), at(1, j + 1), at(0, j + 1)])
                .unwrap();
        }
        (m, mem, ma, mb, sa, sb)
    }

    fn targets(members: &[MemberId]) -> Matched {
        Matched {
            members: members.to_vec(),
            ..Default::default()
        }
    }

    #[test]
    fn batch_section_material_beta_equals_sequential_single_edits_on_100_members() {
        let (m0, mem, ma, _mb, _sa, sb) = grid();
        assert!(mem.len() >= 100);
        let sel: Vec<MemberId> = mem[..100].to_vec();
        let mut batch = m0.clone();
        let rep = batch
            .apply_batch(
                &targets(&sel),
                &BatchEdit {
                    member_material: Some(ma),
                    member_section: Some(sb),
                    member_beta: Some(30.0),
                    member_releases: [None, Some(true), None, None, None, Some(true)],
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(rep.changed_members, 100);
        let mut seq = m0.clone();
        for &id in &sel {
            seq.assign_properties(&[id], Some(ma), Some(sb)).unwrap();
            let mut r = seq.member_releases(id).unwrap();
            r[1] = true;
            r[5] = true;
            seq.change_member_params(
                &[id],
                &ElementParamChange {
                    beta: Some(30.0),
                    releases: Some(r),
                    ..Default::default()
                },
            )
            .unwrap();
        }
        assert_eq!(batch.fingerprint(), seq.fingerprint());
        assert_eq!(
            serialize_project(&batch).unwrap(),
            serialize_project(&seq).unwrap()
        );
        // And identical analysis results.
        let fb = batch.to_frame_model().unwrap();
        let fs = seq.to_frame_model().unwrap();
        assert_eq!(format!("{fb:?}"), format!("{fs:?}"));
    }

    #[test]
    fn node_offset_and_support_equal_single_edits() {
        let (m0, _, _, _, _, _) = grid();
        let nodes: Vec<NodeId> = m0.nodes().iter().take(30).map(|n| n.id).collect();
        let mut batch = m0.clone();
        let t = Matched {
            nodes: nodes.clone(),
            ..Default::default()
        };
        let rep = batch
            .apply_batch(
                &t,
                &BatchEdit {
                    node_offset: Some([0.25, -0.5, 1.0]),
                    node_support: Some(SupportChange::Replace(SupportSpec::pinned())),
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(rep.changed_nodes, 30);
        let mut seq = m0.clone();
        seq.translate_nodes(&nodes, [0.25, -0.5, 1.0], CopyMode::Move)
            .unwrap();
        for &n in &nodes {
            seq.set_support(n, SupportSpec::pinned()).unwrap();
        }
        assert_eq!(
            serialize_project(&batch).unwrap(),
            serialize_project(&seq).unwrap()
        );
    }

    #[test]
    fn support_merge_and_clear() {
        let (mut m, _, _, _, _, _) = grid();
        let n = m.nodes()[0].id;
        m.set_support(
            n,
            SupportSpec::custom([Some(0.01), None, None, None, None, None]),
        )
        .unwrap();
        let t = Matched {
            nodes: vec![n],
            ..Default::default()
        };
        m.apply_batch(
            &t,
            &BatchEdit {
                node_support: Some(SupportChange::Merge(SupportSpec::pinned())),
                ..Default::default()
            },
        )
        .unwrap();
        // Existing prescribed value kept, others added.
        assert_eq!(
            m.support(n).unwrap().dofs(),
            [Some(0.01), Some(0.0), Some(0.0), None, None, None]
        );
        let r = m
            .apply_batch(
                &t,
                &BatchEdit {
                    node_support: Some(SupportChange::Clear),
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(r.changed_nodes, 1);
        assert!(m.support(n).is_none());
        // Clearing again changes nothing.
        let r = m
            .apply_batch(
                &t,
                &BatchEdit {
                    node_support: Some(SupportChange::Clear),
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(r.changed(), 0);
    }

    #[test]
    fn plates_batch_and_noop_and_atomic_error() {
        let (mut m, mem, _, mb, _, _) = grid();
        let plates: Vec<u32> = m.plates().plates.iter().map(|p| p.id).collect();
        let t = Matched {
            plates: plates.clone(),
            members: vec![mem[0]],
            ..Default::default()
        };
        let before = serialize_project(&m).unwrap();
        // Invalid thickness: nothing changes.
        assert!(
            m.apply_batch(
                &t,
                &BatchEdit {
                    plate_thickness: Some(-1.0),
                    ..Default::default()
                }
            )
            .is_err()
        );
        // Missing section: nothing changes even though plates are valid.
        assert!(
            m.apply_batch(
                &t,
                &BatchEdit {
                    plate_thickness: Some(0.3),
                    member_section: Some(SectionId(999)),
                    ..Default::default()
                }
            )
            .is_err()
        );
        assert_eq!(serialize_project(&m).unwrap(), before);
        let rev = m.revision();
        let r = m
            .apply_batch(
                &t,
                &BatchEdit {
                    plate_thickness: Some(0.35),
                    plate_material: Some(Some(mb.0)),
                    plate_kind: Some(PlateKind::Thick),
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!((r.changed_plates, r.changed_members), (3, 0));
        assert_eq!(m.revision(), rev + 1, "one revision bump");
        for p in &m.plates().plates {
            assert_eq!(
                (p.thickness, p.material, p.kind),
                (0.35, Some(mb.0), PlateKind::Thick)
            );
        }
        // Same edit again: no change, no revision bump.
        let r = m
            .apply_batch(
                &t,
                &BatchEdit {
                    plate_thickness: Some(0.35),
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(r.changed(), 0);
        assert_eq!(m.revision(), rev + 1);
    }

    #[test]
    fn summary_reports_same_and_multiple() {
        let (mut m, mem, ma, mb, _, _) = grid();
        m.assign_properties(&mem[..5], Some(ma), None).unwrap();
        m.assign_properties(&mem[5..10], Some(mb), None).unwrap();
        let s = summarize(&m, &targets(&mem[..5]));
        assert_eq!(s.members, 5);
        assert_eq!(s.member_material, Common::Same(Some(ma)));
        assert_eq!(s.member_beta, Common::Same(0.0));
        assert_eq!(s.member_releases[0], Common::Same(false));
        assert!(s.member_material.same().is_some());
        let s = summarize(&m, &targets(&mem[..10]));
        assert!(s.member_material.is_multiple());
        assert_eq!(s.plate_thickness, Common::Empty);
        let all = Matched {
            nodes: m.nodes().iter().map(|n| n.id).collect(),
            plates: m.plates().plates.iter().map(|p| p.id).collect(),
            ..Default::default()
        };
        let s = summarize(&m, &all);
        assert_eq!(s.node_support, Common::Same(None));
        assert_eq!(s.plate_kind, Common::Same(PlateKind::Thin));
    }

    #[test]
    fn tapered_members_skipped_unless_overridden() {
        let (mut m, mem, _, _, _, sb) = grid();
        // Members 0..3 form a chain along the first row.
        m.create_tapered_group(
            "T",
            &mem[..3],
            rect(0.6, 0.3),
            rect(0.9, 0.3),
            1.0,
            false,
            Variation::Linear,
            Variation::Linear,
        )
        .unwrap();
        let sel = targets(&mem[..5]);
        assert_eq!(summarize(&m, &sel).tapered_members, 3);
        let mut a = m.clone();
        let r = a
            .apply_batch(
                &sel,
                &BatchEdit {
                    member_section: Some(sb),
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(r.skipped_tapered, mem[..3].to_vec());
        assert_eq!(r.changed_members, 2);
        let r = m
            .apply_batch(
                &sel,
                &BatchEdit {
                    member_section: Some(sb),
                    override_tapered: true,
                    ..Default::default()
                },
            )
            .unwrap();
        assert!(r.skipped_tapered.is_empty());
        assert_eq!(r.changed_members, 5);
    }

    #[test]
    fn offset_creating_zero_length_member_is_rejected_atomically() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        let before = serialize_project(&m).unwrap();
        let t = Matched {
            nodes: vec![b],
            ..Default::default()
        };
        let e = m.apply_batch(
            &t,
            &BatchEdit {
                node_offset: Some([-1.0, 0.0, 0.0]),
                ..Default::default()
            },
        );
        assert_eq!(e, Err(EditError::ZeroLengthMember));
        assert_eq!(serialize_project(&m).unwrap(), before);
    }

    #[test]
    fn filter_narrows_selection() {
        let (mut m, mem, ma, mb, sa, _) = grid();
        m.assign_properties(&mem[..4], Some(ma), Some(sa)).unwrap();
        m.assign_properties(&mem[4..8], Some(mb), None).unwrap();
        let sel = Matched {
            nodes: m.nodes().iter().take(5).map(|n| n.id).collect(),
            members: mem[..10].to_vec(),
            plates: m.plates().plates.iter().map(|p| p.id).collect(),
        };
        let all = filter_targets(&m, &sel, &BatchFilter::default());
        assert_eq!(all.len(), sel.len());
        let f = BatchFilter {
            material: Some(Some(mb)),
            ..Default::default()
        };
        let r = filter_targets(&m, &sel, &f);
        assert!(r.nodes.is_empty(), "material criterion excludes nodes");
        assert_eq!(r.members, mem[4..8].to_vec());
        assert!(r.plates.is_empty());
        let f = BatchFilter {
            section: Some(sa),
            ..Default::default()
        };
        assert_eq!(filter_targets(&m, &sel, &f).members, mem[..4].to_vec());
        let f = BatchFilter {
            thickness: Some(crate::plate::DEFAULT_THICKNESS),
            ..Default::default()
        };
        let r = filter_targets(&m, &sel, &f);
        assert_eq!((r.members.len(), r.plates.len()), (0, 3));
        let f = BatchFilter {
            members: false,
            plates: false,
            ..Default::default()
        };
        assert_eq!(filter_targets(&m, &sel, &f).nodes.len(), 5);
    }

    #[test]
    fn perf_5000_objects() {
        let mut m = EditModel::new();
        let n = 71usize;
        let mut ids = vec![];
        for j in 0..n {
            for i in 0..n {
                ids.push(m.add_node(i as f64, j as f64, 0.0).unwrap());
            }
        }
        let mut mem = vec![];
        for j in 0..n {
            for i in 0..n - 1 {
                mem.push(m.add_member(ids[j * n + i], ids[j * n + i + 1]).unwrap());
            }
        }
        let sec = m.add_section("S", rect(0.6, 0.3)).unwrap();
        let mat = m
            .add_material(MaterialProp::user(MaterialId(1), "A", 2.0e11, 0.3, 7850.0))
            .unwrap();
        let t = Matched {
            members: mem.clone(),
            nodes: ids.clone(),
            ..Default::default()
        };
        assert!(t.len() >= 5000);
        let t0 = std::time::Instant::now();
        let r = m
            .apply_batch(
                &t,
                &BatchEdit {
                    member_material: Some(mat),
                    member_section: Some(sec),
                    member_beta: Some(15.0),
                    node_support: Some(SupportChange::Replace(SupportSpec::pinned())),
                    ..Default::default()
                },
            )
            .unwrap();
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        let t1 = std::time::Instant::now();
        let s = summarize(&m, &t);
        let ms_sum = t1.elapsed().as_secs_f64() * 1e3;
        eprintln!(
            "batch edit {} objects ({} members, {} nodes): {ms:.1} ms; summary {ms_sum:.1} ms",
            t.len(),
            mem.len(),
            ids.len()
        );
        assert_eq!(r.changed_members, mem.len());
        assert_eq!(s.member_section, Common::Same(Some(sec)));
    }
}
