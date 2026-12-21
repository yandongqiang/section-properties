//! Civil NX *Node / Element* modeling operations on [`EditModel`].
//!
//! Every operation bumps the revision once on success.  On error the model
//! may be partially modified, so callers always run ops on a clone and
//! commit it through the undo history only on success — one undo step each.
//! All geometry is in global SI coordinates; the UI converts UCS / display
//! units before calling.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use super::{EditError, EditMember, EditModel, EditNode, MemberId, MemberPointLoad3D, NodeId};
use crate::project::{Vec3, add, cross, dot, length, normalize, scale, sub};
use nx_i18n::trf;

/// Default coincidence tolerance (m) for merging / reusing nodes.
pub const MERGE_TOL: f64 = 1e-6;

/// Move the selection or create copies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CopyMode {
    /// Move the entities in place.
    Move,
    /// Create `times` successive copies (copy k uses k × the transform).
    Copy { times: u32 },
    /// Like [`CopyMode::Copy`], but newly created nodes also receive the
    /// source node's support and nodal loads, and copied elements their
    /// member loads (Civil NX *copy node / element attributes*).  Nodal load
    /// vectors are rotated with the transform; member loads are local and are
    /// copied unchanged.  Existing (reused) nodes are never overwritten.
    CopyWithAttributes { times: u32 },
}

impl CopyMode {
    /// `(times, carry attributes)` for a copy, `None` for a move.
    fn copies(self) -> Option<(u32, bool)> {
        match self {
            CopyMode::Move => None,
            CopyMode::Copy { times } => Some((times, false)),
            CopyMode::CopyWithAttributes { times } => Some((times, true)),
        }
    }
}

/// Sort order for renumbering (Civil NX *Renumbering*: primary axis first).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NumberingOrder {
    Xyz,
    Yxz,
    Zxy,
}

impl NumberingOrder {
    pub const ALL: [NumberingOrder; 3] = [
        NumberingOrder::Xyz,
        NumberingOrder::Yxz,
        NumberingOrder::Zxy,
    ];

    pub fn label(self) -> &'static str {
        match self {
            NumberingOrder::Xyz => "X → Y → Z",
            NumberingOrder::Yxz => "Y → X → Z",
            NumberingOrder::Zxy => "Z → X → Y",
        }
    }

    fn key(self, p: Vec3) -> [f64; 3] {
        match self {
            NumberingOrder::Xyz => [p[0], p[1], p[2]],
            NumberingOrder::Yxz => [p[1], p[0], p[2]],
            NumberingOrder::Zxy => [p[2], p[0], p[1]],
        }
    }
}

/// *Change Element Parameters*: each `Some` field is applied to every
/// selected element.
#[derive(Debug, Clone, Default)]
pub struct ElementParamChange {
    /// Swap the i / j ends (direction reversal).
    pub reverse: bool,
    pub ref_vec: Option<[f64; 3]>,
    /// Civil NX β angle (degrees); sets the reference vector from each
    /// element's own axis (applied after `reverse`, overrides `ref_vec`).
    pub beta: Option<f64>,
    pub density: Option<f64>,
    pub releases: Option<[bool; 6]>,
    /// Copy the section of this element onto the others.
    pub section_from: Option<MemberId>,
}

/// An affine point transform plus its linear part for direction vectors.
#[derive(Clone, Copy)]
struct Xform {
    m: [[f64; 3]; 3],
    t: Vec3,
}

impl Xform {
    fn identity() -> Self {
        Xform {
            m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [0.0; 3],
        }
    }
    fn translation(d: Vec3) -> Self {
        Xform {
            t: d,
            ..Self::identity()
        }
    }
    fn lin(&self, v: Vec3) -> Vec3 {
        [dot(self.m[0], v), dot(self.m[1], v), dot(self.m[2], v)]
    }
    fn apply(&self, p: Vec3) -> Vec3 {
        add(self.lin(p), self.t)
    }
    /// `self ∘ other`.
    fn then(&self, other: &Xform) -> Xform {
        // other first, then self.
        let mut m = [[0.0; 3]; 3];
        for (r, row) in m.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                *cell = (0..3).map(|k| self.m[r][k] * other.m[k][c]).sum();
            }
        }
        Xform {
            m,
            t: self.apply(other.t),
        }
    }
    /// Rotation by `deg` about the axis through `center` along `axis`.
    fn rotation(center: Vec3, axis: Vec3, deg: f64) -> Result<Self, EditError> {
        let a = normalize(axis);
        if length(a) == 0.0 || !deg.is_finite() || !center.iter().all(|c| c.is_finite()) {
            return Err(EditError::InvalidOperation(
                "rotation axis must be a non-zero finite vector".into(),
            ));
        }
        let (s, c) = deg.to_radians().sin_cos();
        let [x, y, z] = a;
        let t = 1.0 - c;
        let m = [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ];
        let r = Xform { m, t: [0.0; 3] };
        Ok(Xform {
            m,
            t: sub(center, r.lin(center)),
        })
    }
    /// Reflection in the plane through `point` with normal `normal`.
    fn mirror(point: Vec3, normal: Vec3) -> Result<Self, EditError> {
        let n = normalize(normal);
        if length(n) == 0.0 || !point.iter().all(|c| c.is_finite()) {
            return Err(EditError::InvalidOperation(
                "mirror plane normal must be non-zero".into(),
            ));
        }
        let mut m = [[0.0; 3]; 3];
        for (r, row) in m.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                *cell = if r == c { 1.0 } else { 0.0 } - 2.0 * n[r] * n[c];
            }
        }
        let x = Xform { m, t: [0.0; 3] };
        Ok(Xform {
            m,
            t: sub(point, x.lin(point)),
        })
    }
    fn power(&self, k: u32) -> Xform {
        let mut out = Xform::identity();
        for _ in 0..k {
            out = self.then(&out);
        }
        out
    }
}

fn pos(n: &EditNode) -> Vec3 {
    [n.x, n.y, n.z]
}

fn check_vec(v: Vec3, what: &str) -> Result<(), EditError> {
    if v.iter().all(|c| c.is_finite()) {
        Ok(())
    } else {
        Err(EditError::InvalidOperation(trf!(
            "{what} must be finite",
            "{what} 必须为有限值"
        )))
    }
}

fn check_times(mode: CopyMode) -> Result<(), EditError> {
    match mode.copies() {
        Some((0, _)) => Err(EditError::InvalidOperation(
            "number of copies must be at least 1".into(),
        )),
        Some((times, _)) if times > 1000 => {
            Err(EditError::InvalidOperation("at most 1000 copies".into()))
        }
        _ => Ok(()),
    }
}

impl EditModel {
    // ── helpers ───────────────────────────────────────────────────────

    pub(super) fn node_pos(&self, id: NodeId) -> Result<Vec3, EditError> {
        self.node(id).map(pos).ok_or(EditError::NodeNotFound(id))
    }

    fn find_node_at(&self, p: Vec3, tol: f64) -> Option<NodeId> {
        self.nodes
            .iter()
            .find(|n| length(sub(pos(n), p)) <= tol)
            .map(|n| n.id)
    }

    fn push_node(&mut self, p: Vec3) -> NodeId {
        let id = NodeId(self.next_node_id);
        self.next_node_id += 1;
        self.nodes.push(EditNode {
            id,
            x: p[0],
            y: p[1],
            z: p[2],
        });
        id
    }

    /// Existing node within [`MERGE_TOL`] or a new one.
    pub(super) fn node_at_or_new(&mut self, p: Vec3) -> NodeId {
        self.find_node_at(p, MERGE_TOL)
            .unwrap_or_else(|| self.push_node(p))
    }

    fn has_member_between(&self, a: NodeId, b: NodeId) -> bool {
        self.members
            .iter()
            .any(|m| (m.node_i == a && m.node_j == b) || (m.node_i == b && m.node_j == a))
    }

    pub(super) fn push_member_like(
        &mut self,
        proto: &EditMember,
        i: NodeId,
        j: NodeId,
        ref_vec: Vec3,
    ) -> MemberId {
        let id = MemberId(self.next_member_id);
        self.next_member_id += 1;
        self.members.push(EditMember {
            id,
            node_i: i,
            node_j: j,
            ref_vec,
            section: proto.section,
            density: proto.density,
            releases: proto.releases,
            material: proto.material,
            section_id: proto.section_id,
        });
        id
    }

    /// Copy `src`'s support and nodal loads onto the new node `dst`
    /// (load vectors rotated by the linear part of `x`).
    fn carry_node_attributes(&mut self, src: NodeId, dst: NodeId, x: &Xform) {
        if let Some(spec) = self
            .supports
            .iter()
            .find(|(n, _)| *n == src)
            .map(|(_, s)| *s)
        {
            self.supports.push((dst, spec));
        }
        let loads: Vec<_> = self
            .nodal_loads
            .iter()
            .filter(|(n, _, _)| *n == src)
            .map(|(_, l, c)| (*l, *c))
            .collect();
        for (l, c) in loads {
            let f = x.lin([l.fx, l.fy, l.fz]);
            let m = x.lin([l.mx, l.my, l.mz]);
            self.nodal_loads.push((
                dst,
                super::NodalLoadSpec {
                    fx: f[0],
                    fy: f[1],
                    fz: f[2],
                    mx: m[0],
                    my: m[1],
                    mz: m[2],
                },
                c,
            ));
        }
    }

    /// Copy the (local) member loads of `src` onto the new member `dst`.
    fn carry_member_loads(&mut self, src: MemberId, dst: MemberId) {
        let uni: Vec<_> = self
            .member_uniform_loads
            .iter()
            .filter(|(m, _, _)| *m == src)
            .map(|(_, l, c)| (dst, *l, *c))
            .collect();
        self.member_uniform_loads.extend(uni);
        let pts: Vec<_> = self
            .member_point_loads
            .iter()
            .filter(|(m, _, _)| *m == src)
            .map(|(_, l, c)| (dst, *l, *c))
            .collect();
        self.member_point_loads.extend(pts);
    }

    fn member_nodes_of(&self, ids: &[MemberId]) -> Result<Vec<NodeId>, EditError> {
        let mut set = BTreeSet::new();
        for &id in ids {
            let m = self.member(id).ok_or(EditError::MemberNotFound(id))?;
            set.insert(m.node_i);
            set.insert(m.node_j);
        }
        Ok(set.into_iter().collect())
    }

    /// A member's ref vector must not end up parallel to its axis.
    fn fix_ref_vec(axis: Vec3, rv: Vec3) -> Vec3 {
        let a = normalize(axis);
        let r = normalize(rv);
        if length(r) == 0.0 || length(cross(a, r)) < 1e-6 {
            // Parallel: fall back like Civil NX's beta=0 convention.
            if length(cross(a, [0.0, 0.0, 1.0])) < 1e-6 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            }
        } else {
            rv
        }
    }

    fn validate_members_geometry(&self) -> Result<(), EditError> {
        for m in &self.members {
            let a = self.node_pos(m.node_i)?;
            let b = self.node_pos(m.node_j)?;
            if length(sub(b, a)) < 1e-12 {
                return Err(EditError::ZeroLengthMember);
            }
        }
        Ok(())
    }

    // ── nodes: translate / rotate / mirror / scale ──────────────────────

    fn transform_nodes(
        &mut self,
        ids: &[NodeId],
        x: Xform,
        mode: CopyMode,
    ) -> Result<Vec<NodeId>, EditError> {
        if ids.is_empty() {
            return Err(EditError::InvalidOperation("no nodes selected".into()));
        }
        check_times(mode)?;
        let pts: Vec<Vec3> = ids
            .iter()
            .map(|&id| self.node_pos(id))
            .collect::<Result<_, _>>()?;
        let mut created = Vec::new();
        match mode {
            CopyMode::Move => {
                for (&id, p) in ids.iter().zip(&pts) {
                    let q = x.apply(*p);
                    check_vec(q, "transformed coordinates")?;
                    let n = self.nodes.iter_mut().find(|n| n.id == id).unwrap();
                    n.x = q[0];
                    n.y = q[1];
                    n.z = q[2];
                }
                self.validate_members_geometry()?;
                // Moving a member's end rotates its axis; keep ref vecs valid.
                let moved: BTreeSet<NodeId> = ids.iter().copied().collect();
                let affected: Vec<MemberId> = self
                    .members
                    .iter()
                    .filter(|m| moved.contains(&m.node_i) || moved.contains(&m.node_j))
                    .map(|m| m.id)
                    .collect();
                for mid in affected {
                    let m = self.member(mid).unwrap();
                    let axis = sub(self.node_pos(m.node_j)?, self.node_pos(m.node_i)?);
                    let rv = Self::fix_ref_vec(axis, m.ref_vec);
                    self.members
                        .iter_mut()
                        .find(|m| m.id == mid)
                        .unwrap()
                        .ref_vec = rv;
                }
            }
            CopyMode::Copy { times } | CopyMode::CopyWithAttributes { times } => {
                let carry = matches!(mode, CopyMode::CopyWithAttributes { .. });
                for k in 1..=times {
                    let xk = x.power(k);
                    for (&src, p) in ids.iter().zip(&pts) {
                        let q = xk.apply(*p);
                        check_vec(q, "transformed coordinates")?;
                        if self.find_node_at(q, MERGE_TOL).is_none() {
                            let nid = self.push_node(q);
                            if carry {
                                self.carry_node_attributes(src, nid, &xk);
                            }
                            created.push(nid);
                        }
                    }
                }
            }
        }
        self.bump_revision();
        Ok(created)
    }

    /// *Translate Nodes*: move by `delta` or create copies at k·`delta`.
    /// Copies that land on an existing node are skipped.  Returns new IDs.
    pub fn translate_nodes(
        &mut self,
        ids: &[NodeId],
        delta: Vec3,
        mode: CopyMode,
    ) -> Result<Vec<NodeId>, EditError> {
        check_vec(delta, "translation")?;
        if length(delta) == 0.0 {
            return Err(EditError::InvalidOperation(
                "translation distance is zero".into(),
            ));
        }
        self.transform_nodes(ids, Xform::translation(delta), mode)
    }

    /// *Rotate Nodes* about the axis through `center` (angle in degrees).
    pub fn rotate_nodes(
        &mut self,
        ids: &[NodeId],
        center: Vec3,
        axis: Vec3,
        angle_deg: f64,
        mode: CopyMode,
    ) -> Result<Vec<NodeId>, EditError> {
        self.transform_nodes(ids, Xform::rotation(center, axis, angle_deg)?, mode)
    }

    /// *Mirror Nodes* in a plane.  `Copy` creates one mirrored copy.
    pub fn mirror_nodes(
        &mut self,
        ids: &[NodeId],
        point: Vec3,
        normal: Vec3,
        copy: bool,
    ) -> Result<Vec<NodeId>, EditError> {
        let mode = if copy {
            CopyMode::Copy { times: 1 }
        } else {
            CopyMode::Move
        };
        self.transform_nodes(ids, Xform::mirror(point, normal)?, mode)
    }

    /// *Scale Nodes* about `center` with per-axis factors (move only).
    pub fn scale_nodes(
        &mut self,
        ids: &[NodeId],
        center: Vec3,
        factors: Vec3,
    ) -> Result<(), EditError> {
        check_vec(factors, "scale factors")?;
        check_vec(center, "scale centre")?;
        let m = [
            [factors[0], 0.0, 0.0],
            [0.0, factors[1], 0.0],
            [0.0, 0.0, factors[2]],
        ];
        let x0 = Xform { m, t: [0.0; 3] };
        let x = Xform {
            m,
            t: sub(center, x0.lin(center)),
        };
        self.transform_nodes(ids, x, CopyMode::Move).map(|_| ())
    }

    /// *Divide Nodes*: create `n - 1` equally spaced nodes between `a` and `b`.
    pub fn divide_nodes(&mut self, a: NodeId, b: NodeId, n: u32) -> Result<Vec<NodeId>, EditError> {
        if !(2..=1000).contains(&n) {
            return Err(EditError::InvalidOperation(
                "number of divisions must be 2–1000".into(),
            ));
        }
        let pa = self.node_pos(a)?;
        let pb = self.node_pos(b)?;
        if length(sub(pb, pa)) < 1e-12 {
            return Err(EditError::InvalidOperation("the two nodes coincide".into()));
        }
        let mut out = Vec::new();
        for k in 1..n {
            let t = f64::from(k) / f64::from(n);
            let p = crate::project::lerp(pa, pb, t);
            if self.find_node_at(p, MERGE_TOL).is_none() {
                out.push(self.push_node(p));
            }
        }
        self.bump_revision();
        Ok(out)
    }

    /// *Merge Nodes*: collapse nodes (all when `ids` is `None`) closer than
    /// `tol`.  The lowest ID survives; supports, nodal loads and members are
    /// re-pointed (same-case nodal loads are summed), members that become
    /// zero-length or duplicate are removed.  Returns the removed node IDs.
    pub fn merge_nodes(
        &mut self,
        ids: Option<&[NodeId]>,
        tol: f64,
    ) -> Result<Vec<NodeId>, EditError> {
        if !(tol.is_finite() && tol >= 0.0) {
            return Err(EditError::InvalidOperation(
                "tolerance must be a non-negative number".into(),
            ));
        }
        let mut cand: Vec<(NodeId, Vec3)> = match ids {
            Some(ids) => ids
                .iter()
                .map(|&id| Ok((id, self.node_pos(id)?)))
                .collect::<Result<_, EditError>>()?,
            None => self.nodes.iter().map(|n| (n.id, pos(n))).collect(),
        };
        cand.sort_by_key(|(id, _)| id.0);
        let mut remap: HashMap<NodeId, NodeId> = HashMap::new();
        for i in 0..cand.len() {
            if remap.contains_key(&cand[i].0) {
                continue;
            }
            for j in i + 1..cand.len() {
                if !remap.contains_key(&cand[j].0) && length(sub(cand[j].1, cand[i].1)) <= tol {
                    remap.insert(cand[j].0, cand[i].0);
                }
            }
        }
        if remap.is_empty() {
            return Ok(Vec::new());
        }
        self.apply_node_merge(&remap);
        let mut removed: Vec<NodeId> = remap.keys().copied().collect();
        removed.sort_by_key(|n| n.0);
        self.bump_revision();
        Ok(removed)
    }

    /// Re-point everything from `remap` keys to values and drop the keys.
    fn apply_node_merge(&mut self, remap: &HashMap<NodeId, NodeId>) {
        let r = |n: NodeId| *remap.get(&n).unwrap_or(&n);
        self.plates.remap_nodes(|n| r(NodeId(n)).0);
        self.solids.remap_nodes(|n| r(NodeId(n)).0);
        for m in &mut self.members {
            m.node_i = r(m.node_i);
            m.node_j = r(m.node_j);
        }
        // Drop collapsed and duplicate members (keep the lowest ID).
        let mut seen: BTreeSet<(u32, u32)> = BTreeSet::new();
        let mut order: Vec<usize> = (0..self.members.len()).collect();
        order.sort_by_key(|&i| self.members[i].id.0);
        let mut keep = vec![false; self.members.len()];
        for i in order {
            let m = &self.members[i];
            if m.node_i == m.node_j {
                continue;
            }
            let key = (m.node_i.0.min(m.node_j.0), m.node_i.0.max(m.node_j.0));
            if seen.insert(key) {
                keep[i] = true;
            }
        }
        let dropped: BTreeSet<MemberId> = self
            .members
            .iter()
            .zip(&keep)
            .filter(|(_, k)| !**k)
            .map(|(m, _)| m.id)
            .collect();
        let mut k = keep.into_iter();
        self.members.retain(|_| k.next().unwrap());
        self.member_uniform_loads
            .retain(|(m, _, _)| !dropped.contains(m));
        self.member_point_loads
            .retain(|(m, _, _)| !dropped.contains(m));
        // Supports: survivor keeps its own, else inherits the first merged one.
        let mut supports = Vec::new();
        for (n, s) in self.supports.drain(..) {
            let t = r(n);
            if !supports.iter().any(|(x, _)| *x == t) {
                supports.push((t, s));
            } else if n == t {
                // The survivor's own support wins.
                if let Some(e) = supports.iter_mut().find(|(x, _)| *x == t) {
                    e.1 = s;
                }
            }
        }
        self.supports = supports;
        // Nodal loads: sum per (node, case).
        let mut loads: Vec<(NodeId, super::NodalLoadSpec, super::LoadCaseId)> = Vec::new();
        for (n, l, c) in self.nodal_loads.drain(..) {
            let t = r(n);
            if let Some(e) = loads.iter_mut().find(|(x, _, cc)| *x == t && *cc == c) {
                e.1.fx += l.fx;
                e.1.fy += l.fy;
                e.1.fz += l.fz;
                e.1.mx += l.mx;
                e.1.my += l.my;
                e.1.mz += l.mz;
            } else {
                loads.push((t, l, c));
            }
        }
        self.nodal_loads = loads;
        self.nodes.retain(|n| !remap.contains_key(&n.id));
    }

    // ── elements: translate / rotate / mirror ───────────────────────────

    fn transform_members(
        &mut self,
        ids: &[MemberId],
        x: Xform,
        mode: CopyMode,
    ) -> Result<Vec<MemberId>, EditError> {
        if ids.is_empty() {
            return Err(EditError::InvalidOperation("no elements selected".into()));
        }
        check_times(mode)?;
        let nodes = self.member_nodes_of(ids)?;
        match mode {
            CopyMode::Move => {
                // Move the elements' nodes, then rotate their ref vectors.
                let protos: Vec<(MemberId, Vec3)> = ids
                    .iter()
                    .map(|&id| (id, self.member(id).unwrap().ref_vec))
                    .collect();
                self.transform_nodes(&nodes, x, CopyMode::Move)?;
                for (id, rv) in protos {
                    let m = self.member(id).unwrap();
                    let axis = sub(self.node_pos(m.node_j)?, self.node_pos(m.node_i)?);
                    let nrv = Self::fix_ref_vec(axis, x.lin(rv));
                    self.members
                        .iter_mut()
                        .find(|m| m.id == id)
                        .unwrap()
                        .ref_vec = nrv;
                }
                Ok(Vec::new())
            }
            CopyMode::Copy { times } | CopyMode::CopyWithAttributes { times } => {
                let carry = matches!(mode, CopyMode::CopyWithAttributes { .. });
                let protos: Vec<EditMember> = ids
                    .iter()
                    .map(|&id| self.member(id).unwrap().clone())
                    .collect();
                let pts: HashMap<NodeId, Vec3> = nodes
                    .iter()
                    .map(|&n| (n, self.node_pos(n).unwrap()))
                    .collect();
                let mut created = Vec::new();
                for k in 1..=times {
                    let xk = x.power(k);
                    let mut map: HashMap<NodeId, NodeId> = HashMap::new();
                    for &n in &nodes {
                        let q = xk.apply(pts[&n]);
                        check_vec(q, "transformed coordinates")?;
                        let existed = self.find_node_at(q, MERGE_TOL);
                        let nid = existed.unwrap_or_else(|| self.push_node(q));
                        if carry && existed.is_none() {
                            self.carry_node_attributes(n, nid, &xk);
                        }
                        map.insert(n, nid);
                    }
                    for p in &protos {
                        let (i, j) = (map[&p.node_i], map[&p.node_j]);
                        if i == j || self.has_member_between(i, j) {
                            continue;
                        }
                        let axis = sub(self.node_pos(j)?, self.node_pos(i)?);
                        let rv = Self::fix_ref_vec(axis, xk.lin(p.ref_vec));
                        let nid = self.push_member_like(p, i, j, rv);
                        if carry {
                            self.carry_member_loads(p.id, nid);
                        }
                        created.push(nid);
                    }
                }
                self.bump_revision();
                Ok(created)
            }
        }
    }

    /// *Translate Elements*: move, or copy k times by k·`delta` (copied
    /// elements keep section / density / releases; loads are not copied;
    /// coincident nodes are reused so copies connect).
    pub fn translate_members(
        &mut self,
        ids: &[MemberId],
        delta: Vec3,
        mode: CopyMode,
    ) -> Result<Vec<MemberId>, EditError> {
        check_vec(delta, "translation")?;
        if length(delta) == 0.0 {
            return Err(EditError::InvalidOperation(
                "translation distance is zero".into(),
            ));
        }
        self.transform_members(ids, Xform::translation(delta), mode)
    }

    /// *Rotate Elements* about an axis (degrees).
    pub fn rotate_members(
        &mut self,
        ids: &[MemberId],
        center: Vec3,
        axis: Vec3,
        angle_deg: f64,
        mode: CopyMode,
    ) -> Result<Vec<MemberId>, EditError> {
        self.transform_members(ids, Xform::rotation(center, axis, angle_deg)?, mode)
    }

    /// *Mirror Elements* in a plane (`copy` = one mirrored copy).
    pub fn mirror_members(
        &mut self,
        ids: &[MemberId],
        point: Vec3,
        normal: Vec3,
        copy: bool,
    ) -> Result<Vec<MemberId>, EditError> {
        let mode = if copy {
            CopyMode::Copy { times: 1 }
        } else {
            CopyMode::Move
        };
        self.transform_members(ids, Xform::mirror(point, normal)?, mode)
    }

    // ── elements: divide / merge / intersect ───────────────────────────

    /// Split member `id` at the sorted interior parameters `ts` (0 < t < 1),
    /// using `nodes[k]` as the node at `ts[k]`.  The first piece keeps the
    /// original ID; end releases go to the outer ends; uniform loads are
    /// copied to every piece; point loads move to the piece containing them.
    pub(super) fn split_member_at(
        &mut self,
        id: MemberId,
        ts: &[f64],
        nodes: &[NodeId],
    ) -> Vec<MemberId> {
        let proto = self.member(id).unwrap().clone();
        let mut ends: Vec<NodeId> = vec![proto.node_i];
        ends.extend_from_slice(nodes);
        ends.push(proto.node_j);
        let mut bounds = vec![0.0];
        bounds.extend_from_slice(ts);
        bounds.push(1.0);
        let n = ends.len() - 1;
        let mut ids = vec![id];
        {
            let m = self.members.iter_mut().find(|m| m.id == id).unwrap();
            m.node_j = ends[1];
            if n > 1 {
                m.releases[3..6].fill(false);
            }
        }
        for k in 1..n {
            let nid = self.push_member_like(&proto, ends[k], ends[k + 1], proto.ref_vec);
            let m = self.members.iter_mut().find(|m| m.id == nid).unwrap();
            for r in 0..3 {
                if k == n - 1 {
                    m.releases[r] = false; // i-end releases only on the first piece
                } else {
                    m.releases[r] = false;
                    m.releases[r + 3] = false;
                }
            }
            ids.push(nid);
        }
        // Uniform loads (local, per length) apply to every piece.
        let uni: Vec<_> = self
            .member_uniform_loads
            .iter()
            .filter(|(m, _, _)| *m == id)
            .cloned()
            .collect();
        for (_, l, c) in &uni {
            for &pid in &ids[1..] {
                self.member_uniform_loads.push((pid, *l, *c));
            }
        }
        // Point loads re-parametrised onto their piece.
        for e in self
            .member_point_loads
            .iter_mut()
            .filter(|(m, _, _)| *m == id)
        {
            let xi = e.1.xi;
            let k = (0..n)
                .find(|&k| xi <= bounds[k + 1] + 1e-12)
                .unwrap_or(n - 1);
            let span = bounds[k + 1] - bounds[k];
            e.0 = ids[k];
            e.1 = MemberPointLoad3D {
                xi: ((xi - bounds[k]) / span).clamp(0.0, 1.0),
                ..e.1
            };
        }
        // B1b: every piece inherits the soil-spring definition of
        // the split pile segment (regeneration after Divide).
        for def in &mut self.boundary.soil_springs {
            if let Some(at) = def.members.iter().position(|&m| m == id.0) {
                def.members.splice(at..=at, ids.iter().map(|m| m.0));
            }
        }
        ids
    }

    /// *Divide Elements*: split each element into `n` equal parts.
    /// Returns all resulting piece IDs (originals included).
    pub fn divide_members(&mut self, ids: &[MemberId], n: u32) -> Result<Vec<MemberId>, EditError> {
        if ids.is_empty() {
            return Err(EditError::InvalidOperation("no elements selected".into()));
        }
        if !(2..=1000).contains(&n) {
            return Err(EditError::InvalidOperation(
                "number of divisions must be 2–1000".into(),
            ));
        }
        let mut out = Vec::new();
        for &id in ids {
            let m = self
                .member(id)
                .ok_or(EditError::MemberNotFound(id))?
                .clone();
            let a = self.node_pos(m.node_i)?;
            let b = self.node_pos(m.node_j)?;
            let ts: Vec<f64> = (1..n).map(|k| f64::from(k) / f64::from(n)).collect();
            let nodes: Vec<NodeId> = ts
                .iter()
                .map(|&t| self.node_at_or_new(crate::project::lerp(a, b, t)))
                .collect();
            if nodes.contains(&m.node_i) || nodes.contains(&m.node_j) {
                return Err(EditError::InvalidOperation(trf!(
                    "element M{} is too short to divide",
                    "单元 M{} 太短，无法分割",
                    id.0
                )));
            }
            out.extend(self.split_member_at(id, &ts, &nodes));
        }
        self.bump_revision();
        Ok(out)
    }

    /// *Merge Elements*: join chains of collinear selected elements that
    /// meet at a node used by no other element.  The lowest-ID element of
    /// each pair survives; the intermediate node is removed if nothing else
    /// uses it.  Elements must share section, density and ref vector, and
    /// have equal uniform loads.  Returns the removed element IDs.
    pub fn merge_members(&mut self, ids: &[MemberId]) -> Result<Vec<MemberId>, EditError> {
        self.merge_members_with_tol(ids, 0.0)
    }

    /// *Merge Elements* with a GUI-editable collinearity tolerance:
    /// chains whose direction change is at most `angle_tol_deg`
    /// degrees merge (0 = the strict default).  The merged element
    /// keeps the outer end nodes, so a tolerated kink is straightened.
    pub fn merge_members_with_tol(
        &mut self,
        ids: &[MemberId],
        angle_tol_deg: f64,
    ) -> Result<Vec<MemberId>, EditError> {
        if !(angle_tol_deg.is_finite() && (0.0..=45.0).contains(&angle_tol_deg)) {
            return Err(EditError::InvalidOperation(
                "collinearity tolerance must be 0–45 degrees".into(),
            ));
        }
        let sin_tol = angle_tol_deg.to_radians().sin().max(1e-6);
        for &id in ids {
            self.member(id).ok_or(EditError::MemberNotFound(id))?;
        }
        let mut sel: BTreeSet<MemberId> = ids.iter().copied().collect();
        let mut removed = Vec::new();
        loop {
            let mut found = None;
            'outer: for &a in &sel {
                for &b in &sel {
                    if a.0 >= b.0 {
                        continue;
                    }
                    if let Some(pair) = self.mergeable(a, b, sin_tol) {
                        found = Some(pair);
                        break 'outer;
                    }
                }
            }
            let Some((a, b, shared)) = found else { break };
            self.merge_pair(a, b, shared);
            sel.remove(&b);
            removed.push(b);
        }
        if removed.is_empty() {
            return Err(EditError::InvalidOperation(
                "no collinear, connected elements with matching properties to merge".into(),
            ));
        }
        self.bump_revision();
        Ok(removed)
    }

    fn mergeable(
        &self,
        a: MemberId,
        b: MemberId,
        sin_tol: f64,
    ) -> Option<(MemberId, MemberId, NodeId)> {
        let ma = self.member(a)?;
        let mb = self.member(b)?;
        let shared = [ma.node_i, ma.node_j]
            .into_iter()
            .find(|n| *n == mb.node_i || *n == mb.node_j)?;
        let degree = self
            .members
            .iter()
            .filter(|m| m.node_i == shared || m.node_j == shared)
            .count();
        if degree != 2
            || self.has_support(shared)
            || self.nodal_loads.iter().any(|(n, _, _)| *n == shared)
        {
            return None;
        }
        // Same orientation only (a → shared → b or b → shared → a), so
        // local load components need no change; reverse first otherwise.
        let chain = (ma.node_j == shared && mb.node_i == shared)
            || (mb.node_j == shared && ma.node_i == shared);
        if !chain {
            return None;
        }
        let other = |m: &EditMember| {
            if m.node_i == shared {
                m.node_j
            } else {
                m.node_i
            }
        };
        let (pa, ps, pb) = (
            self.node_pos(other(ma)).ok()?,
            self.node_pos(shared).ok()?,
            self.node_pos(other(mb)).ok()?,
        );
        let u = normalize(sub(ps, pa));
        let v = normalize(sub(pb, ps));
        if length(cross(u, v)) > sin_tol || dot(u, v) <= 0.0 {
            return None;
        }
        let same_sec = ma.section.area() == mb.section.area()
            && ma.section.iy() == mb.section.iy()
            && ma.section.iz() == mb.section.iz()
            && ma.section.j() == mb.section.j()
            && ma.section.E() == mb.section.E()
            && ma.density == mb.density;
        if !same_sec
            || length(cross(normalize(ma.ref_vec), normalize(mb.ref_vec))) > sin_tol.max(1e-9)
        {
            return None;
        }
        let ua: Vec<_> = self
            .member_uniform_loads
            .iter()
            .filter(|(m, _, _)| *m == a)
            .map(|(_, l, c)| (*l, *c))
            .collect();
        let ub: Vec<_> = self
            .member_uniform_loads
            .iter()
            .filter(|(m, _, _)| *m == b)
            .map(|(_, l, c)| (*l, *c))
            .collect();
        if ua.len() != ub.len() || !ua.iter().all(|x| ub.contains(x)) {
            return None;
        }
        Some((a, b, shared))
    }

    fn merge_pair(&mut self, a: MemberId, b: MemberId, shared: NodeId) {
        let ma = self.member(a).unwrap().clone();
        let mb = self.member(b).unwrap().clone();
        let (first, last) = if ma.node_j == shared {
            (&ma, &mb)
        } else {
            (&mb, &ma)
        };
        let (i, j) = (first.node_i, last.node_j);
        let pi = self.node_pos(i).unwrap();
        let total = length(sub(self.node_pos(j).unwrap(), pi));
        // Point loads: global position along the chain → merged xi.
        let mut moved = Vec::new();
        for (k, e) in self.member_point_loads.iter().enumerate() {
            if e.0 == a || e.0 == b {
                let m = if e.0 == a { &ma } else { &mb };
                let p = crate::project::lerp(
                    self.node_pos(m.node_i).unwrap(),
                    self.node_pos(m.node_j).unwrap(),
                    e.1.xi,
                );
                moved.push((k, (length(sub(p, pi)) / total).clamp(0.0, 1.0)));
            }
        }
        for (k, xi) in moved {
            self.member_point_loads[k].0 = a;
            self.member_point_loads[k].1.xi = xi;
        }
        self.member_uniform_loads.retain(|(m, _, _)| *m != b);
        let r = [
            first.releases[0],
            first.releases[1],
            first.releases[2],
            last.releases[3],
            last.releases[4],
            last.releases[5],
        ];
        let m = self.members.iter_mut().find(|m| m.id == a).unwrap();
        m.node_i = i;
        m.node_j = j;
        m.releases = r;
        self.members.retain(|m| m.id != b);
        self.nodes.retain(|n| n.id != shared);
        // B1b: the merged element keeps the soil-spring definition
        // (b's membership transfers to a; if a already belongs to
        // another definition, b's is dropped rather than doubling
        // the soil stiffness — reassign explicitly if needed).
        let a_claimed = self
            .boundary
            .soil_springs
            .iter()
            .any(|d| d.members.contains(&a.0));
        for def in &mut self.boundary.soil_springs {
            if def.members.contains(&b.0) {
                if def.members.contains(&a.0) || a_claimed {
                    def.members.retain(|&m| m != b.0);
                } else if let Some(at) = def.members.iter().position(|&m| m == b.0) {
                    def.members[at] = a.0;
                }
            }
        }
        self.boundary.soil_springs.retain(|d| !d.members.is_empty());
    }

    /// *Intersect Elements*: split selected elements at their mutual
    /// crossing points (within `tol`), inserting shared nodes.  Returns the
    /// number of new intersection nodes.
    pub fn intersect_members(&mut self, ids: &[MemberId], tol: f64) -> Result<usize, EditError> {
        if ids.len() < 2 {
            return Err(EditError::InvalidOperation(
                "select at least two elements".into(),
            ));
        }
        let segs: Vec<(MemberId, Vec3, Vec3)> = ids
            .iter()
            .map(|&id| {
                let m = self.member(id).ok_or(EditError::MemberNotFound(id))?;
                Ok((id, self.node_pos(m.node_i)?, self.node_pos(m.node_j)?))
            })
            .collect::<Result<_, EditError>>()?;
        let mut cuts: BTreeMap<u32, Vec<(f64, Vec3)>> = BTreeMap::new();
        let eps = 1e-9;
        for x in 0..segs.len() {
            for y in x + 1..segs.len() {
                let (ia, a0, a1) = segs[x];
                let (ib, b0, b1) = segs[y];
                let Some((s, t, p, q)) = closest_params(a0, a1, b0, b1) else {
                    continue;
                };
                if length(sub(p, q)) > tol
                    || !(-eps..=1.0 + eps).contains(&s)
                    || !(-eps..=1.0 + eps).contains(&t)
                {
                    continue;
                }
                let pt = scale(add(p, q), 0.5);
                if s > eps && s < 1.0 - eps {
                    cuts.entry(ia.0).or_default().push((s, pt));
                }
                if t > eps && t < 1.0 - eps {
                    cuts.entry(ib.0).or_default().push((t, pt));
                }
            }
        }
        if cuts.is_empty() {
            return Err(EditError::InvalidOperation(
                "the selected elements do not intersect".into(),
            ));
        }
        let before = self.nodes.len();
        for (mid, mut list) in cuts {
            list.sort_by(|a, b| a.0.total_cmp(&b.0));
            list.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-9);
            let ts: Vec<f64> = list.iter().map(|c| c.0).collect();
            let nodes: Vec<NodeId> = list.iter().map(|c| self.node_at_or_new(c.1)).collect();
            self.split_member_at(MemberId(mid), &ts, &nodes);
        }
        self.bump_revision();
        Ok(self.nodes.len() - before)
    }

    // ── numbering ─────────────────────────────────────────────────────

    /// Apply a node ID permutation everywhere.
    fn remap_node_ids(&mut self, map: &HashMap<NodeId, NodeId>) {
        let r = |n: NodeId| *map.get(&n).unwrap_or(&n);
        self.plates.remap_nodes(|n| r(NodeId(n)).0);
        self.solids.remap_nodes(|n| r(NodeId(n)).0);
        for n in &mut self.nodes {
            n.id = r(n.id);
        }
        for m in &mut self.members {
            m.node_i = r(m.node_i);
            m.node_j = r(m.node_j);
        }
        for s in &mut self.supports {
            s.0 = r(s.0);
        }
        for l in &mut self.nodal_loads {
            l.0 = r(l.0);
        }
        self.nodes.sort_by_key(|n| n.id.0);
        self.next_node_id = self.nodes.iter().map(|n| n.id.0 + 1).max().unwrap_or(0);
    }

    fn remap_member_ids(&mut self, map: &HashMap<MemberId, MemberId>) {
        let r = |m: MemberId| *map.get(&m).unwrap_or(&m);
        for m in &mut self.members {
            m.id = r(m.id);
        }
        for l in &mut self.member_uniform_loads {
            l.0 = r(l.0);
        }
        for l in &mut self.member_point_loads {
            l.0 = r(l.0);
        }
        // B1b: soil-spring definitions follow member renumbering.
        for def in &mut self.boundary.soil_springs {
            for m in &mut def.members {
                *m = r(MemberId(*m)).0;
            }
        }
        self.members.sort_by_key(|m| m.id.0);
        self.next_member_id = self.members.iter().map(|m| m.id.0 + 1).max().unwrap_or(0);
    }

    /// *Renumbering* (nodes): reassign IDs `start, start+1, …` in coordinate
    /// order.  Returns the old → new map.
    pub fn renumber_nodes(&mut self, order: NumberingOrder, start: u32) -> HashMap<NodeId, NodeId> {
        let mut v: Vec<(NodeId, [f64; 3])> = self
            .nodes
            .iter()
            .map(|n| (n.id, order.key(pos(n))))
            .collect();
        v.sort_by(|a, b| {
            a.1[0]
                .total_cmp(&b.1[0])
                .then(a.1[1].total_cmp(&b.1[1]))
                .then(a.1[2].total_cmp(&b.1[2]))
                .then(a.0.0.cmp(&b.0.0))
        });
        let map: HashMap<NodeId, NodeId> = v
            .iter()
            .enumerate()
            .map(|(k, (id, _))| (*id, NodeId(start + k as u32)))
            .collect();
        self.apply_node_renumber(map)
    }

    /// *Renumbering* (elements) by midpoint coordinate order.
    pub fn renumber_members(
        &mut self,
        order: NumberingOrder,
        start: u32,
    ) -> HashMap<MemberId, MemberId> {
        let mut v: Vec<(MemberId, [f64; 3])> = self
            .members
            .iter()
            .map(|m| {
                let a = self.node_pos(m.node_i).unwrap_or([0.0; 3]);
                let b = self.node_pos(m.node_j).unwrap_or([0.0; 3]);
                (m.id, order.key(scale(add(a, b), 0.5)))
            })
            .collect();
        v.sort_by(|a, b| {
            a.1[0]
                .total_cmp(&b.1[0])
                .then(a.1[1].total_cmp(&b.1[1]))
                .then(a.1[2].total_cmp(&b.1[2]))
                .then(a.0.0.cmp(&b.0.0))
        });
        let map: HashMap<MemberId, MemberId> = v
            .iter()
            .enumerate()
            .map(|(k, (id, _))| (*id, MemberId(start + k as u32)))
            .collect();
        self.apply_member_renumber(map)
    }

    /// *Compact Node Numbers*: close gaps, keeping relative order.
    pub fn compact_node_ids(&mut self, start: u32) -> HashMap<NodeId, NodeId> {
        let mut ids: Vec<NodeId> = self.nodes.iter().map(|n| n.id).collect();
        ids.sort_by_key(|n| n.0);
        let map = ids
            .iter()
            .enumerate()
            .map(|(k, id)| (*id, NodeId(start + k as u32)))
            .collect();
        self.apply_node_renumber(map)
    }

    /// *Compact Element Numbers*.
    pub fn compact_member_ids(&mut self, start: u32) -> HashMap<MemberId, MemberId> {
        let mut ids: Vec<MemberId> = self.members.iter().map(|m| m.id).collect();
        ids.sort_by_key(|m| m.0);
        let map = ids
            .iter()
            .enumerate()
            .map(|(k, id)| (*id, MemberId(start + k as u32)))
            .collect();
        self.apply_member_renumber(map)
    }

    fn apply_node_renumber(&mut self, map: HashMap<NodeId, NodeId>) -> HashMap<NodeId, NodeId> {
        let changed = map.iter().any(|(a, b)| a != b)
            || self.next_node_id != map.values().map(|n| n.0 + 1).max().unwrap_or(0);
        if changed {
            self.remap_node_ids(&map);
            self.bump_revision();
        }
        map
    }

    fn apply_member_renumber(
        &mut self,
        map: HashMap<MemberId, MemberId>,
    ) -> HashMap<MemberId, MemberId> {
        let changed = map.iter().any(|(a, b)| a != b)
            || self.next_member_id != map.values().map(|m| m.0 + 1).max().unwrap_or(0);
        if changed {
            self.remap_member_ids(&map);
            self.bump_revision();
        }
        map
    }

    // ── element parameters / clean-up ─────────────────────────────────

    /// *Check and Remove Duplicate Elements*: members sharing both end
    /// nodes (either direction); the lowest ID survives.
    pub fn remove_duplicate_members(&mut self) -> Vec<MemberId> {
        let before: BTreeSet<MemberId> = self.members.iter().map(|m| m.id).collect();
        self.apply_node_merge(&HashMap::new());
        let after: BTreeSet<MemberId> = self.members.iter().map(|m| m.id).collect();
        let removed: Vec<MemberId> = before.difference(&after).copied().collect();
        if !removed.is_empty() {
            self.bump_revision();
        }
        removed
    }

    /// *Change Element Parameters*.
    pub fn change_member_params(
        &mut self,
        ids: &[MemberId],
        change: &ElementParamChange,
    ) -> Result<(), EditError> {
        if ids.is_empty() {
            return Err(EditError::InvalidOperation("no elements selected".into()));
        }
        let section = match change.section_from {
            Some(src) => {
                let m = self.member(src).ok_or(EditError::MemberNotFound(src))?;
                Some((m.section, m.material, m.section_id))
            }
            None => None,
        };
        if let Some(d) = change.density
            && !(d.is_finite() && d > 0.0)
        {
            return Err(EditError::InvalidDensity);
        }
        for &id in ids {
            self.member(id).ok_or(EditError::MemberNotFound(id))?;
            if change.reverse {
                let m = self.members.iter_mut().find(|m| m.id == id).unwrap();
                std::mem::swap(&mut m.node_i, &mut m.node_j);
                let r = m.releases;
                m.releases = [r[3], r[4], r[5], r[0], r[1], r[2]];
                // Local x (and hence z = x × ref) flips; local y is unchanged.
                for e in self.member_point_loads.iter_mut().filter(|e| e.0 == id) {
                    e.1.xi = 1.0 - e.1.xi;
                    e.1.fx = -e.1.fx;
                    e.1.fz = -e.1.fz;
                }
                for e in self.member_uniform_loads.iter_mut().filter(|e| e.0 == id) {
                    e.1.qx = -e.1.qx;
                    e.1.qz = -e.1.qz;
                }
            }
            if let Some(rv) = change.ref_vec {
                let m = self.member(id).unwrap();
                let axis = sub(self.node_pos(m.node_j)?, self.node_pos(m.node_i)?);
                if !rv.iter().all(|c| c.is_finite())
                    || length(cross(normalize(axis), normalize(rv))) < 1e-6
                {
                    return Err(EditError::InvalidRefVec(format!(
                        "parallel to element M{} axis or zero",
                        id.0
                    )));
                }
            }
            let beta_rv = match change.beta {
                Some(b) => {
                    let m = self.member(id).unwrap();
                    let axis = sub(self.node_pos(m.node_j)?, self.node_pos(m.node_i)?);
                    Some(super::civil_nx_ref_vec(axis, b).ok_or_else(|| {
                        EditError::InvalidRefVec(format!("β must be finite (element M{})", id.0))
                    })?)
                }
                None => None,
            };
            let m = self.members.iter_mut().find(|m| m.id == id).unwrap();
            if let Some(rv) = beta_rv.or(change.ref_vec) {
                m.ref_vec = rv;
            }
            if let Some(d) = change.density {
                m.density = d;
                // Density now differs from the material's: detach.
                m.material = None;
            }
            if let Some(r) = change.releases {
                m.releases = r;
            }
            if let Some((s, mat, sec)) = section {
                m.section = s;
                m.material = mat;
                m.section_id = sec;
            }
        }
        self.bump_revision();
        Ok(())
    }
}

/// Closest points between segments `a0a1` and `b0b1` as line parameters
/// (unclamped `s`, `t`); `None` for parallel lines.
// ── MODELING M2: unified selection editing ──────────────────────────────
//
// Reference behaviour follows the MIDAS Civil NX *Copy / Mirror* and
// Tekla array / mirror convention approved for the M2 round: one
// selection (nodes + members + plates + solids) is moved or copied by a
// single transform, with property / boundary / load carry-over as
// explicit options.  Exact defaults are a GUI choice, status **partial**,
// and every value is GUI-editable with a reset in the dialog.

/// A mixed selection for [`EditModel::transform_selection`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct EditSelection {
    pub nodes: Vec<NodeId>,
    pub members: Vec<MemberId>,
    /// Plate numbers (`EditPlate::id`).
    pub plates: Vec<u32>,
    /// Solid numbers (`EditSolid::id`).
    pub solids: Vec<u32>,
}

impl EditSelection {
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
            && self.members.is_empty()
            && self.plates.is_empty()
            && self.solids.is_empty()
    }
    pub fn total(&self) -> usize {
        self.nodes.len() + self.members.len() + self.plates.len() + self.solids.len()
    }
}

/// What a copy carries over (M2).  All GUI-editable; defaults are a GUI
/// choice, status **partial**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CopyOptions {
    /// Section / material / density / releases (members), thickness /
    /// material / kind (plates), material / integration (solids).
    /// Off = model defaults on the copies.
    pub properties: bool,
    /// Supports of copied nodes (existing reused nodes are never
    /// overwritten).  Oblique mirror planes keep the global-axis
    /// constraint pattern unchanged (partial).
    pub boundary: bool,
    /// Nodal / member / plate-pressure / solid-pressure loads.
    /// Vectors are transformed (moments as pseudovectors; member local
    /// `qz`/`fz` flip under a reflection).
    pub loads: bool,
    /// A copied node this close (m) to an existing node reuses it, so
    /// arrays connect to the existing model.
    pub coincident_tol: f64,
}

impl CopyOptions {
    pub const DEFAULTS_STATUS: &'static str = "partial";
}

impl Default for CopyOptions {
    fn default() -> Self {
        Self {
            properties: true,
            boundary: true,
            loads: true,
            coincident_tol: MERGE_TOL,
        }
    }
}

/// One geometric transform of a selection (global SI coordinates).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TransformSpec {
    /// Linear array step / move vector (m).
    Translate { delta: Vec3 },
    /// Polar array step / rotate about the axis through `center`.
    Rotate {
        center: Vec3,
        axis: Vec3,
        angle_deg: f64,
    },
    /// Reflect in the plane through `point` with normal `normal`
    /// (XY plane = normal Z, XZ = normal Y, YZ = normal X; the plane
    /// offset is encoded in `point`).
    Mirror { point: Vec3, normal: Vec3 },
    /// Per-axis scale about `center` (negative factors reflect).
    Scale { center: Vec3, factors: Vec3 },
}

/// Move the selection, or create `times` successive copies (copy k
/// uses the k-th power of the transform: k·delta, k·angle, …).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransformMode {
    Move,
    Copy { times: u32 },
}

/// Entities created by a copy (empty for a move).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TransformOutcome {
    pub nodes: Vec<NodeId>,
    pub members: Vec<MemberId>,
    pub plates: Vec<u32>,
    pub solids: Vec<u32>,
    /// Copies skipped because an identical entity already existed.
    pub skipped_duplicates: usize,
}

impl TransformOutcome {
    pub fn created(&self) -> usize {
        self.nodes.len() + self.members.len() + self.plates.len() + self.solids.len()
    }
}

/// Which end of a member an extend / trim moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MemberEnd {
    I,
    J,
}

/// Where [`EditModel::extend_trim_member`] puts the moved end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ExtendTarget {
    /// Intersect the member axis with a plane (extend or trim,
    /// whichever the intersection implies).
    Plane { point: Vec3, normal: Vec3 },
    /// Move the end along the axis: positive extends outward,
    /// negative trims inward (m).
    Distance(f64),
    /// Project a point onto the member axis.
    Point(Vec3),
    /// Closest point on this member's axis to another member's axis.
    Element(MemberId),
}

impl Xform {
    fn det(&self) -> f64 {
        let m = &self.m;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }
    fn from_spec(spec: &TransformSpec) -> Result<Self, EditError> {
        match *spec {
            TransformSpec::Translate { delta } => {
                check_vec(delta, "translation")?;
                if length(delta) == 0.0 {
                    return Err(EditError::InvalidOperation(
                        "translation distance is zero".into(),
                    ));
                }
                Ok(Self::translation(delta))
            }
            TransformSpec::Rotate {
                center,
                axis,
                angle_deg,
            } => {
                if angle_deg == 0.0 {
                    return Err(EditError::InvalidOperation("rotation angle is zero".into()));
                }
                Self::rotation(center, axis, angle_deg)
            }
            TransformSpec::Mirror { point, normal } => Self::mirror(point, normal),
            TransformSpec::Scale { center, factors } => {
                check_vec(factors, "scale factors")?;
                check_vec(center, "scale centre")?;
                if factors.contains(&0.0) {
                    return Err(EditError::InvalidOperation(
                        "scale factors must be non-zero".into(),
                    ));
                }
                let m = [
                    [factors[0], 0.0, 0.0],
                    [0.0, factors[1], 0.0],
                    [0.0, 0.0, factors[2]],
                ];
                let x0 = Xform { m, t: [0.0; 3] };
                Ok(Xform {
                    m,
                    t: sub(center, x0.lin(center)),
                })
            }
        }
    }
}

/// Node-index permutation restoring solid orientation after a
/// reflection (det < 0): swap the two layers (Hex8 / Wedge6) or two
/// base corners (Tet4 / Tet10, mid-edge nodes follow).
fn solid_mirror_perm(kind: crate::solid::SolidKind, n: usize) -> Vec<usize> {
    use crate::solid::SolidKind as K;
    let swap: &[(usize, usize)] = match kind {
        K::Hex8 => &[(0, 4), (1, 5), (2, 6), (3, 7)],
        K::Wedge6 => &[(0, 3), (1, 4), (2, 5)],
        K::Tet4 => &[(1, 2)],
        K::Tet10 => &[(1, 2), (4, 6), (8, 9)],
    };
    let mut perm: Vec<usize> = (0..n).collect();
    for &(a, b) in swap {
        if a < n && b < n {
            perm.swap(a, b);
        }
    }
    perm
}

impl EditModel {
    /// Nodes touched by a selection (selected nodes plus every
    /// member / plate / solid node), validated and deduplicated.
    fn selection_nodes(&self, sel: &EditSelection) -> Result<Vec<NodeId>, EditError> {
        let mut set = BTreeSet::new();
        for &n in &sel.nodes {
            self.node_pos(n)?;
            set.insert(n);
        }
        for &id in &sel.members {
            let m = self.member(id).ok_or(EditError::MemberNotFound(id))?;
            set.insert(m.node_i);
            set.insert(m.node_j);
        }
        for &id in &sel.plates {
            let p = self.plates.plate(id).ok_or_else(|| {
                EditError::InvalidOperation(trf!("plate {} does not exist", "板单元 {} 不存在", id))
            })?;
            for &n in &p.nodes {
                self.node_pos(NodeId(n))?;
                set.insert(NodeId(n));
            }
        }
        for &id in &sel.solids {
            let s = self.solids.solid(id).ok_or_else(|| {
                EditError::InvalidOperation(trf!(
                    "solid {} does not exist",
                    "实体单元 {} 不存在",
                    id
                ))
            })?;
            for &n in &s.nodes {
                self.node_pos(NodeId(n))?;
                set.insert(NodeId(n));
            }
        }
        Ok(set.into_iter().collect())
    }

    /// Ghost-preview segments (member axes + plate edges) of a
    /// transform, without mutating the model.  The dialog draws these
    /// and shows the dry-run counts; Apply commits one undo step.
    pub fn transform_preview_segments(
        &self,
        sel: &EditSelection,
        spec: &TransformSpec,
        mode: TransformMode,
    ) -> Result<Vec<(Vec3, Vec3)>, EditError> {
        let x = Xform::from_spec(spec)?;
        self.selection_nodes(sel)?;
        let times = match mode {
            TransformMode::Move => 1,
            TransformMode::Copy { times } => times.clamp(1, 1000),
        };
        let mut segs = Vec::new();
        for k in 1..=times {
            let xk = x.power(k);
            for &id in &sel.members {
                let m = self.member(id).unwrap();
                segs.push((
                    xk.apply(self.node_pos(m.node_i)?),
                    xk.apply(self.node_pos(m.node_j)?),
                ));
            }
            for &id in &sel.plates {
                let p = self.plates.plate(id).unwrap();
                let pts: Vec<Vec3> = p
                    .nodes
                    .iter()
                    .map(|&n| Ok(xk.apply(self.node_pos(NodeId(n))?)))
                    .collect::<Result<_, EditError>>()?;
                for i in 0..pts.len() {
                    segs.push((pts[i], pts[(i + 1) % pts.len()]));
                }
            }
            if segs.len() > 200_000 {
                break;
            }
        }
        Ok(segs)
    }

    /// Move or copy a whole mixed selection by one transform (M2:
    /// linear / polar array, mirror keep-or-delete original,
    /// move / rotate / scale).  Run on a clone and commit through the
    /// undo history: one undo step.  Moving a member's nodes also
    /// moves unselected entities sharing those nodes (MIDAS/Tekla
    /// behaviour).  A reflection reverses plate winding and permutes
    /// solid connectivity so orientations stay valid.
    pub fn transform_selection(
        &mut self,
        sel: &EditSelection,
        spec: &TransformSpec,
        mode: TransformMode,
        opts: CopyOptions,
    ) -> Result<TransformOutcome, EditError> {
        if sel.is_empty() {
            return Err(EditError::InvalidOperation(
                "nothing selected: select nodes, elements, plates or solids first".into(),
            ));
        }
        if !(opts.coincident_tol.is_finite() && opts.coincident_tol >= 0.0) {
            return Err(EditError::InvalidOperation(
                "coincident tolerance must be a non-negative number".into(),
            ));
        }
        let x = Xform::from_spec(spec)?;
        let nodes = self.selection_nodes(sel)?;
        let mut out = TransformOutcome::default();
        match mode {
            TransformMode::Move => {
                let pts: Vec<Vec3> = nodes
                    .iter()
                    .map(|&n| self.node_pos(n))
                    .collect::<Result<_, _>>()?;
                for (&id, p) in nodes.iter().zip(&pts) {
                    let q = x.apply(*p);
                    check_vec(q, "transformed coordinates")?;
                    let n = self.nodes.iter_mut().find(|n| n.id == id).unwrap();
                    n.x = q[0];
                    n.y = q[1];
                    n.z = q[2];
                }
                self.validate_members_geometry()?;
                if x.det() < 0.0 {
                    for &id in &sel.plates {
                        if let Some(p) = self.plates.plates.iter_mut().find(|p| p.id == id) {
                            p.nodes.reverse();
                        }
                    }
                    for &id in &sel.solids {
                        if let Some(s) = self.solids.solids.iter_mut().find(|s| s.id == id) {
                            let perm = solid_mirror_perm(s.kind, s.nodes.len());
                            let old = s.nodes.clone();
                            for (i, &src) in perm.iter().enumerate() {
                                s.nodes[i] = old[src];
                            }
                        }
                    }
                    // B1a: mirroring in a horizontal plane puts the
                    // soil on the other side of a GlobalZ definition
                    // whose plates all moved (partial: a definition
                    // only partly in the selection keeps its flip —
                    // split it first).
                    if let TransformSpec::Mirror { normal, .. } = spec
                        && length(cross(normalize(*normal), [0.0, 0.0, 1.0])) < 1e-9
                    {
                        for def in &mut self.boundary.surface_springs {
                            if def.direction == crate::boundary::SurfaceSpringDirection::GlobalZ
                                && def.plates.iter().all(|p| sel.plates.contains(p))
                            {
                                def.flip = !def.flip;
                            }
                        }
                    }
                }
                // Keep ref vectors valid on every member touching a
                // moved node (transformed, then de-paralleled).
                let moved: BTreeSet<NodeId> = nodes.iter().copied().collect();
                let affected: Vec<(MemberId, Vec3)> = self
                    .members
                    .iter()
                    .filter(|m| moved.contains(&m.node_i) || moved.contains(&m.node_j))
                    .map(|m| (m.id, m.ref_vec))
                    .collect();
                for (mid, rv) in affected {
                    let m = self.member(mid).unwrap();
                    let axis = sub(self.node_pos(m.node_j)?, self.node_pos(m.node_i)?);
                    let nrv = Self::fix_ref_vec(axis, x.lin(rv));
                    self.members
                        .iter_mut()
                        .find(|m| m.id == mid)
                        .unwrap()
                        .ref_vec = nrv;
                }
            }
            TransformMode::Copy { times } => {
                if times == 0 || times > 1000 {
                    return Err(EditError::InvalidOperation(
                        "number of copies must be 1–1000".into(),
                    ));
                }
                if matches!(spec, TransformSpec::Mirror { .. }) && times != 1 {
                    return Err(EditError::InvalidOperation(
                        "mirror creates exactly one copy".into(),
                    ));
                }
                // Prototypes are snapshotted so copies never copy copies.
                let member_protos: Vec<EditMember> = sel
                    .members
                    .iter()
                    .map(|&id| self.member(id).unwrap().clone())
                    .collect();
                let plate_protos: Vec<crate::plate::EditPlate> = sel
                    .plates
                    .iter()
                    .map(|&id| self.plates.plate(id).unwrap().clone())
                    .collect();
                let solid_protos: Vec<crate::solid::EditSolid> = sel
                    .solids
                    .iter()
                    .map(|&id| self.solids.solid(id).unwrap().clone())
                    .collect();
                let pts: HashMap<NodeId, Vec3> = nodes
                    .iter()
                    .map(|&n| (n, self.node_pos(n).unwrap()))
                    .collect();
                // B1a: surface-spring definitions follow copied plates
                // under `opts.boundary` (the pressure-load opts
                // pattern; springs are boundary data).  Snapshot so
                // copies never copy copies.
                let surface_protos = if opts.boundary {
                    self.boundary.surface_springs.clone()
                } else {
                    Vec::new()
                };
                // B1b: soil-spring definitions follow copied pile
                // members under the same `opts.boundary`.
                let soil_protos = if opts.boundary {
                    self.boundary.soil_springs.clone()
                } else {
                    Vec::new()
                };
                for k in 1..=times {
                    let xk = x.power(k);
                    let flip = xk.det() < 0.0;
                    let mut map: HashMap<NodeId, NodeId> = HashMap::new();
                    for &n in &nodes {
                        let q = xk.apply(pts[&n]);
                        check_vec(q, "transformed coordinates")?;
                        let existed = self.find_node_at(q, opts.coincident_tol);
                        let nid = existed.unwrap_or_else(|| self.push_node(q));
                        if existed.is_none() {
                            out.nodes.push(nid);
                            self.carry_node_attrs_m2(n, nid, &xk, opts);
                        }
                        map.insert(n, nid);
                    }
                    let mut member_map: HashMap<MemberId, MemberId> = HashMap::new();
                    for p in &member_protos {
                        let (i, j) = (map[&p.node_i], map[&p.node_j]);
                        if i == j || self.has_member_between(i, j) {
                            out.skipped_duplicates += 1;
                            continue;
                        }
                        let axis = sub(self.node_pos(j)?, self.node_pos(i)?);
                        let rv = Self::fix_ref_vec(axis, xk.lin(p.ref_vec));
                        let nid = if opts.properties {
                            self.push_member_like(p, i, j, rv)
                        } else {
                            let id = MemberId(self.next_member_id);
                            self.next_member_id += 1;
                            self.members.push(EditMember {
                                id,
                                node_i: i,
                                node_j: j,
                                ref_vec: rv,
                                section: super::default_section(),
                                density: super::DEFAULT_DENSITY,
                                releases: [false; 6],
                                material: None,
                                section_id: None,
                            });
                            id
                        };
                        if opts.loads {
                            self.carry_member_loads_m2(p.id, nid, flip);
                        }
                        member_map.insert(p.id, nid);
                        out.members.push(nid);
                    }
                    let mut plate_map: HashMap<u32, u32> = HashMap::new();
                    for p in &plate_protos {
                        let mut ns: Vec<u32> = p.nodes.iter().map(|&n| map[&NodeId(n)].0).collect();
                        if flip {
                            ns.reverse();
                        }
                        let mut key = ns.clone();
                        key.sort_unstable();
                        key.dedup();
                        let dup = key.len() != ns.len()
                            || self.plates.plates.iter().any(|q| {
                                let mut qk = q.nodes.clone();
                                qk.sort_unstable();
                                qk == key
                            });
                        if dup {
                            out.skipped_duplicates += 1;
                            continue;
                        }
                        let id = self.plates.alloc_id();
                        self.plates.plates.push(crate::plate::EditPlate {
                            id,
                            nodes: ns,
                            thickness: if opts.properties {
                                p.thickness
                            } else {
                                crate::plate::DEFAULT_THICKNESS
                            },
                            material: if opts.properties { p.material } else { None },
                            kind: if opts.properties {
                                p.kind
                            } else {
                                Default::default()
                            },
                        });
                        if opts.loads {
                            let loads: Vec<_> = self
                                .plates
                                .pressures
                                .iter()
                                .filter(|l| l.plate == p.id)
                                .map(|l| {
                                    let mut l = *l;
                                    l.plate = id;
                                    // Global-direction pressure flips
                                    // when the reflection normal is
                                    // parallel to its axis (oblique
                                    // planes keep it: partial).
                                    if flip {
                                        if let TransformSpec::Mirror { normal, .. } = spec {
                                            let axis = match l.dir {
                                                crate::plate::PressureDir::GlobalX => {
                                                    Some([1.0, 0.0, 0.0])
                                                }
                                                crate::plate::PressureDir::GlobalY => {
                                                    Some([0.0, 1.0, 0.0])
                                                }
                                                crate::plate::PressureDir::GlobalZ => {
                                                    Some([0.0, 0.0, 1.0])
                                                }
                                                crate::plate::PressureDir::LocalZ => None,
                                            };
                                            if let Some(a) = axis {
                                                let n = normalize(*normal);
                                                if length(cross(n, a)) < 1e-9 {
                                                    l.p = -l.p;
                                                }
                                            }
                                        }
                                    }
                                    l
                                })
                                .collect();
                            self.plates.pressures.extend(loads);
                        }
                        plate_map.insert(p.id, id);
                        out.plates.push(id);
                    }
                    // B1a: cloned definitions for the copied plates.
                    // PlateNormal needs no adjustment (the reversed
                    // winding under a reflection keeps local +z on
                    // the transformed soil side); GlobalZ toggles
                    // `flip` when mirrored in a horizontal plane.
                    for def in &surface_protos {
                        let plates: Vec<u32> = def
                            .plates
                            .iter()
                            .filter_map(|p| plate_map.get(p).copied())
                            .collect();
                        if plates.is_empty() {
                            continue;
                        }
                        let mut nd = def.clone();
                        nd.id = self.boundary.alloc_surface_spring_id();
                        nd.name = if def.name.is_empty() {
                            format!("Surface spring {} (copy)", def.id)
                        } else if times > 1 {
                            format!("{} (copy {})", def.name, k)
                        } else {
                            format!("{} (copy)", def.name)
                        };
                        nd.plates = plates;
                        if flip
                            && def.direction == crate::boundary::SurfaceSpringDirection::GlobalZ
                            && let TransformSpec::Mirror { normal, .. } = spec
                            && length(cross(normalize(*normal), [0.0, 0.0, 1.0])) < 1e-9
                        {
                            nd.flip = !nd.flip;
                        }
                        self.boundary.surface_springs.push(nd);
                    }
                    // B1b: cloned definitions for the copied piles.
                    // ground_z follows the transformed elevation
                    // (exact for translation / horizontal mirror;
                    // b0x/b0y are not swapped under rotation —
                    // partial, edit after a 90° copy).
                    for def in &soil_protos {
                        let members: Vec<u32> = def
                            .members
                            .iter()
                            .filter_map(|m| member_map.get(&MemberId(*m)).map(|n| n.0))
                            .collect();
                        if members.is_empty() {
                            continue;
                        }
                        let mut nd = def.clone();
                        nd.id = self.boundary.alloc_soil_spring_id();
                        nd.name = if def.name.is_empty() {
                            format!("Soil spring {} (copy)", def.id)
                        } else if times > 1 {
                            format!("{} (copy {})", def.name, k)
                        } else {
                            format!("{} (copy)", def.name)
                        };
                        nd.members = members;
                        nd.ground_z = xk.apply([0.0, 0.0, def.ground_z])[2];
                        self.boundary.soil_springs.push(nd);
                    }
                    for p in &solid_protos {
                        let mut ns: Vec<u32> = p.nodes.iter().map(|&n| map[&NodeId(n)].0).collect();
                        let perm = if flip {
                            solid_mirror_perm(p.kind, ns.len())
                        } else {
                            (0..ns.len()).collect()
                        };
                        if flip {
                            let old = ns.clone();
                            for (i, &src) in perm.iter().enumerate() {
                                ns[i] = old[src];
                            }
                        }
                        let mut key = ns.clone();
                        key.sort_unstable();
                        key.dedup();
                        let dup = key.len() != ns.len()
                            || self.solids.solids.iter().any(|q| {
                                let mut qk = q.nodes.clone();
                                qk.sort_unstable();
                                qk == key
                            });
                        if dup {
                            out.skipped_duplicates += 1;
                            continue;
                        }
                        let id = self.solids.alloc_id();
                        self.solids.solids.push(crate::solid::EditSolid {
                            id,
                            kind: p.kind,
                            nodes: ns,
                            material: if opts.properties { p.material } else { None },
                            integration: if opts.properties {
                                p.integration
                            } else {
                                Default::default()
                            },
                        });
                        if opts.loads {
                            // Face pressures follow the connectivity
                            // permutation to the corresponding face.
                            let faces = p.kind.faces();
                            let loads: Vec<_> = self
                                .solids
                                .pressures
                                .iter()
                                .filter(|l| l.solid == p.id)
                                .map(|l| {
                                    let mut l = *l;
                                    l.solid = id;
                                    if flip {
                                        if let Some(old_face) = faces.get(l.face as usize) {
                                            let mut want: Vec<usize> = old_face
                                                .iter()
                                                .map(|&ix| {
                                                    perm.iter()
                                                        .position(|&src| src == ix)
                                                        .unwrap_or(ix)
                                                })
                                                .collect();
                                            want.sort_unstable();
                                            if let Some(nf) = faces.iter().position(|f| {
                                                let mut fk = f.to_vec();
                                                fk.sort_unstable();
                                                fk == want
                                            }) {
                                                l.face = nf as u32;
                                            }
                                        }
                                    }
                                    l
                                })
                                .collect();
                            self.solids.pressures.extend(loads);
                        }
                        out.solids.push(id);
                    }
                }
                if out.created() == 0 {
                    // Every copy coincided with an existing entity:
                    // report the skipped count, change nothing (no
                    // revision bump, so Apply is a no-op upstream).
                    return Ok(out);
                }
            }
        }
        self.bump_revision();
        Ok(out)
    }

    /// Boundary / nodal-load carry-over with the M2 options split.
    fn carry_node_attrs_m2(&mut self, src: NodeId, dst: NodeId, x: &Xform, opts: CopyOptions) {
        if opts.boundary {
            if let Some(spec) = self
                .supports
                .iter()
                .find(|(n, _)| *n == src)
                .map(|(_, s)| *s)
            {
                self.supports.push((dst, spec));
            }
        }
        if opts.loads {
            let loads: Vec<_> = self
                .nodal_loads
                .iter()
                .filter(|(n, _, _)| *n == src)
                .map(|(_, l, c)| (*l, *c))
                .collect();
            for (l, c) in loads {
                let f = x.lin([l.fx, l.fy, l.fz]);
                // Moments are pseudovectors: det · M · m.
                let m0 = x.lin([l.mx, l.my, l.mz]);
                let s = x.det().signum();
                self.nodal_loads.push((
                    dst,
                    super::NodalLoadSpec {
                        fx: f[0],
                        fy: f[1],
                        fz: f[2],
                        mx: s * m0[0],
                        my: s * m0[1],
                        mz: s * m0[2],
                    },
                    c,
                ));
            }
        }
    }

    /// Member-load carry-over; under a reflection the local frame's
    /// z flips, so `qz` / `fz` change sign.
    fn carry_member_loads_m2(&mut self, src: MemberId, dst: MemberId, flip: bool) {
        let s = if flip { -1.0 } else { 1.0 };
        let uni: Vec<_> = self
            .member_uniform_loads
            .iter()
            .filter(|(m, _, _)| *m == src)
            .map(|(_, l, c)| {
                let mut l = *l;
                l.qz *= s;
                (dst, l, *c)
            })
            .collect();
        self.member_uniform_loads.extend(uni);
        let pts: Vec<_> = self
            .member_point_loads
            .iter()
            .filter(|(m, _, _)| *m == src)
            .map(|(_, l, c)| {
                let mut l = *l;
                l.fz *= s;
                (dst, l, *c)
            })
            .collect();
        self.member_point_loads.extend(pts);
    }

    /// *Split Elements at Ratio*: split each element at `ratio`
    /// (0 < ratio < 1) of its length from node i.  Loads and releases
    /// follow [`EditModel::divide_members`].
    pub fn split_members_at_ratio(
        &mut self,
        ids: &[MemberId],
        ratio: f64,
    ) -> Result<Vec<MemberId>, EditError> {
        if ids.is_empty() {
            return Err(EditError::InvalidOperation("no elements selected".into()));
        }
        if !(ratio.is_finite() && ratio > 0.0 && ratio < 1.0) {
            return Err(EditError::InvalidOperation(
                "split ratio must be between 0 and 1 (exclusive)".into(),
            ));
        }
        let mut out = Vec::new();
        for &id in ids {
            let m = self
                .member(id)
                .ok_or(EditError::MemberNotFound(id))?
                .clone();
            let a = self.node_pos(m.node_i)?;
            let b = self.node_pos(m.node_j)?;
            let node = self.node_at_or_new(crate::project::lerp(a, b, ratio));
            if node == m.node_i || node == m.node_j {
                return Err(EditError::InvalidOperation(trf!(
                    "element M{} is too short to split at this ratio",
                    "单元 M{} 太短，无法按此比例分割",
                    id.0
                )));
            }
            out.extend(self.split_member_at(id, &[ratio], &[node]));
        }
        self.bump_revision();
        Ok(out)
    }

    /// *Split Element at Point*: split at the projection of `point`
    /// onto the element axis (must fall strictly inside).
    pub fn split_member_at_point(
        &mut self,
        id: MemberId,
        point: Vec3,
    ) -> Result<Vec<MemberId>, EditError> {
        check_vec(point, "split point")?;
        let m = self
            .member(id)
            .ok_or(EditError::MemberNotFound(id))?
            .clone();
        let a = self.node_pos(m.node_i)?;
        let b = self.node_pos(m.node_j)?;
        let ab = sub(b, a);
        let len2 = dot(ab, ab);
        if len2 < 1e-24 {
            return Err(EditError::ZeroLengthMember);
        }
        let t = dot(sub(point, a), ab) / len2;
        if !(t > 1e-9 && t < 1.0 - 1e-9) {
            return Err(EditError::InvalidOperation(
                "the split point projects outside the element".into(),
            ));
        }
        self.split_members_at_ratio(&[id], t)
    }

    /// *Extend / Trim Element*: move one end along the member axis to
    /// a plane / by a signed distance / to a projected point / to the
    /// closest point of another element's axis.  The moved end gets a
    /// new (or coincident existing) node, so connected entities
    /// sharing the old end node are not dragged along.  Point-load
    /// positions are re-parametrised; uniform loads are unchanged.
    pub fn extend_trim_member(
        &mut self,
        id: MemberId,
        end: MemberEnd,
        target: ExtendTarget,
    ) -> Result<NodeId, EditError> {
        let m = self
            .member(id)
            .ok_or(EditError::MemberNotFound(id))?
            .clone();
        let a = self.node_pos(m.node_i)?;
        let b = self.node_pos(m.node_j)?;
        let ab = sub(b, a);
        let len = length(ab);
        if len < 1e-12 {
            return Err(EditError::ZeroLengthMember);
        }
        let dir = scale(ab, 1.0 / len);
        // Signed position of the new end along the axis, metres from a.
        let s_new = match target {
            ExtendTarget::Distance(d) => {
                if !d.is_finite() || d == 0.0 {
                    return Err(EditError::InvalidOperation(
                        "extend / trim distance must be non-zero".into(),
                    ));
                }
                match end {
                    MemberEnd::J => len + d,
                    MemberEnd::I => -d,
                }
            }
            ExtendTarget::Point(p) => {
                check_vec(p, "target point")?;
                dot(sub(p, a), dir)
            }
            ExtendTarget::Plane { point, normal } => {
                check_vec(point, "plane point")?;
                let n = normalize(normal);
                if length(n) == 0.0 {
                    return Err(EditError::InvalidOperation(
                        "plane normal must be non-zero".into(),
                    ));
                }
                let denom = dot(dir, n);
                if denom.abs() < 1e-12 {
                    return Err(EditError::InvalidOperation(
                        "the element axis is parallel to the plane".into(),
                    ));
                }
                dot(sub(point, a), n) / denom
            }
            ExtendTarget::Element(other) => {
                if other == id {
                    return Err(EditError::InvalidOperation(
                        "choose a different element as the target".into(),
                    ));
                }
                let o = self
                    .member(other)
                    .ok_or(EditError::MemberNotFound(other))?
                    .clone();
                let (c, d) = (self.node_pos(o.node_i)?, self.node_pos(o.node_j)?);
                let (s, _, _, _) = closest_params(a, b, c, d).ok_or_else(|| {
                    EditError::InvalidOperation("the element axes are parallel".into())
                })?;
                s * len
            }
        };
        let (s_i, s_j) = match end {
            MemberEnd::I => (s_new, len),
            MemberEnd::J => (0.0, s_new),
        };
        if s_j - s_i < 1e-9 {
            return Err(EditError::InvalidOperation(
                "the target would collapse or reverse the element".into(),
            ));
        }
        let p_new = add(a, scale(dir, s_new));
        check_vec(p_new, "target coordinates")?;
        let node = self.node_at_or_new(p_new);
        let (ni, nj) = match end {
            MemberEnd::I => (node, m.node_j),
            MemberEnd::J => (m.node_i, node),
        };
        if ni == nj {
            return Err(EditError::ZeroLengthMember);
        }
        if self.members.iter().any(|o| {
            o.id != id && ((o.node_i == ni && o.node_j == nj) || (o.node_i == nj && o.node_j == ni))
        }) {
            return Err(EditError::DuplicateMember);
        }
        // Re-parametrise point loads onto the new span.
        for e in self
            .member_point_loads
            .iter_mut()
            .filter(|(mm, _, _)| *mm == id)
        {
            e.1.xi = ((e.1.xi * len - s_i) / (s_j - s_i)).clamp(0.0, 1.0);
        }
        let mm = self.members.iter_mut().find(|o| o.id == id).unwrap();
        mm.node_i = ni;
        mm.node_j = nj;
        self.bump_revision();
        Ok(node)
    }
}

fn closest_params(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> Option<(f64, f64, Vec3, Vec3)> {
    let d1 = sub(a1, a0);
    let d2 = sub(b1, b0);
    let r = sub(a0, b0);
    let a = dot(d1, d1);
    let e = dot(d2, d2);
    let b = dot(d1, d2);
    let c = dot(d1, r);
    let f = dot(d2, r);
    let den = a * e - b * b;
    if den.abs() < 1e-12 * a * e {
        return None;
    }
    let s = (b * f - c * e) / den;
    let t = (a * f - b * c) / den;
    Some((s, t, add(a0, scale(d1, s)), add(b0, scale(d2, t))))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::{MemberUniformLoad3D, NodalLoadSpec, SupportSpec};

    fn line() -> (EditModel, NodeId, NodeId, MemberId) {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let e = m.add_member(a, b).unwrap();
        (m, a, b, e)
    }

    fn p(m: &EditModel, n: NodeId) -> Vec3 {
        m.node_pos(n).unwrap()
    }

    fn near(a: Vec3, b: Vec3) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn translate_nodes_move_and_copy() {
        let (mut m, a, b, _) = line();
        let r0 = m.revision();
        m.translate_nodes(&[b], [0.0, 1.0, 0.0], CopyMode::Move)
            .unwrap();
        assert!(near(p(&m, b), [4.0, 1.0, 0.0]));
        assert_eq!(m.revision(), r0 + 1);
        let new = m
            .translate_nodes(&[a], [1.0, 0.0, 0.0], CopyMode::Copy { times: 3 })
            .unwrap();
        assert_eq!(new.len(), 3);
        assert!(near(p(&m, new[2]), [3.0, 0.0, 0.0]));
        assert!(m.translate_nodes(&[a], [0.0; 3], CopyMode::Move).is_err());
        assert!(
            m.translate_nodes(&[a], [1.0, 0.0, 0.0], CopyMode::Copy { times: 0 })
                .is_err()
        );
    }

    #[test]
    fn moving_node_onto_partner_is_rejected() {
        let (mut m, _, b, _) = line();
        assert_eq!(
            m.clone()
                .translate_nodes(&[b], [-4.0, 0.0, 0.0], CopyMode::Move),
            Err(EditError::ZeroLengthMember)
        );
        let _ = &mut m;
    }

    #[test]
    fn rotate_and_mirror_nodes() {
        let (mut m, _, b, _) = line();
        m.rotate_nodes(&[b], [0.0; 3], [0.0, 0.0, 1.0], 90.0, CopyMode::Move)
            .unwrap();
        assert!(near(p(&m, b), [0.0, 4.0, 0.0]));
        let c = m
            .mirror_nodes(&[b], [0.0; 3], [0.0, 1.0, 0.0], true)
            .unwrap();
        assert!(near(p(&m, c[0]), [0.0, -4.0, 0.0]));
        m.scale_nodes(&[b], [0.0; 3], [1.0, 0.5, 1.0]).unwrap();
        assert!(near(p(&m, b), [0.0, 2.0, 0.0]));
    }

    #[test]
    fn divide_nodes_between_two_nodes() {
        let (mut m, a, b, _) = line();
        let n = m.divide_nodes(a, b, 4).unwrap();
        assert_eq!(n.len(), 3);
        assert!(near(p(&m, n[1]), [2.0, 0.0, 0.0]));
        assert!(m.divide_nodes(a, b, 1).is_err());
    }

    #[test]
    fn divide_member_keeps_id_releases_and_loads() {
        let (mut m, _, _, e) = line();
        m.set_member_releases(e, [true, false, false, false, false, true])
            .unwrap();
        m.set_member_uniform_load(e, MemberUniformLoad3D::new(0.0, -5.0, 0.0))
            .unwrap();
        m.add_member_point_load(e, MemberPointLoad3D::new(0.75, 0.0, -10.0, 0.0))
            .unwrap();
        let pieces = m.divide_members(&[e], 2).unwrap();
        assert_eq!(pieces.len(), 2);
        assert_eq!(pieces[0], e);
        assert_eq!(m.members().len(), 2);
        assert_eq!(
            m.member_releases(pieces[0]).unwrap(),
            [true, false, false, false, false, false]
        );
        assert_eq!(
            m.member_releases(pieces[1]).unwrap(),
            [false, false, false, false, false, true]
        );
        assert_eq!(m.member_uniform_loads_all().len(), 2);
        let pl = m
            .member_point_loads
            .iter()
            .find(|x| x.0 == pieces[1])
            .unwrap();
        assert!((pl.1.xi - 0.5).abs() < 1e-12);
        let mid = m.member(e).unwrap().node_j;
        assert!(near(p(&m, mid), [2.0, 0.0, 0.0]));
    }

    #[test]
    fn merge_members_undoes_divide() {
        let (mut m, a, b, e) = line();
        m.add_member_point_load(e, MemberPointLoad3D::new(0.75, 0.0, -10.0, 0.0))
            .unwrap();
        let pieces = m.divide_members(&[e], 4).unwrap();
        let removed = m.merge_members(&pieces).unwrap();
        assert_eq!(removed.len(), 3);
        assert_eq!(m.members().len(), 1);
        assert_eq!(m.nodes().len(), 2);
        let mm = m.member(e).unwrap();
        assert_eq!((mm.node_i, mm.node_j), (a, b));
        let pl = m.member_point_loads.iter().find(|x| x.0 == e).unwrap();
        assert!((pl.1.xi - 0.75).abs() < 1e-12);
    }

    #[test]
    fn merge_rejects_non_collinear() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(1.0, 1.0, 0.0).unwrap();
        let e1 = m.add_member(a, b).unwrap();
        let e2 = m.add_member(b, c).unwrap();
        assert!(m.merge_members(&[e1, e2]).is_err());
    }

    #[test]
    fn merge_nodes_remaps_and_drops_collapsed_members() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(1.0 + 1e-9, 0.0, 0.0).unwrap();
        let d = m.add_node(2.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        let e2 = m.add_member(c, d).unwrap();
        m.set_support(c, SupportSpec::pinned()).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(1.0, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        m.set_nodal_load(c, NodalLoadSpec::new(2.0, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let removed = m.merge_nodes(None, 1e-6).unwrap();
        assert_eq!(removed, vec![c]);
        assert_eq!(m.member(e2).unwrap().node_i, b);
        assert!(m.has_support(b));
        assert_eq!(m.nodal_load(b).unwrap().fx, 3.0);
        // Nothing to merge → no change.
        let r = m.revision();
        assert!(m.merge_nodes(None, 1e-6).unwrap().is_empty());
        assert_eq!(m.revision(), r);
    }

    #[test]
    fn translate_and_rotate_members_copy_connects() {
        let (mut m, _, _, e) = line();
        let new = m
            .translate_members(&[e], [0.0, 0.0, 3.0], CopyMode::Copy { times: 2 })
            .unwrap();
        assert_eq!(new.len(), 2);
        assert_eq!(m.nodes().len(), 6);
        // Rotate copy around the end node: the shared node is reused.
        let (mut r, _, b, e) = line();
        let c = r
            .rotate_members(
                &[e],
                p(&r, b),
                [0.0, 0.0, 1.0],
                90.0,
                CopyMode::Copy { times: 1 },
            )
            .unwrap();
        assert_eq!(c.len(), 1);
        assert_eq!(r.nodes().len(), 3);
        let mm = r.member(c[0]).unwrap();
        assert!(mm.node_i == b || mm.node_j == b);
        // Move: vertical member rotated keeps a valid ref vec.
        r.rotate_members(&[e], [0.0; 3], [0.0, 1.0, 0.0], -90.0, CopyMode::Move)
            .unwrap();
        let mm = r.member(e).unwrap();
        let axis = sub(p(&r, mm.node_j), p(&r, mm.node_i));
        assert!(length(cross(normalize(axis), normalize(mm.ref_vec))) > 1e-3);
    }

    #[test]
    fn mirror_members_copy() {
        let mut m = EditModel::new();
        let a = m.add_node(1.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 2.0, 0.0).unwrap();
        let e = m.add_member(a, b).unwrap();
        let c = m
            .mirror_members(&[e], [0.0; 3], [1.0, 0.0, 0.0], true)
            .unwrap();
        let mm = m.member(c[0]).unwrap();
        assert!(near(p(&m, mm.node_i), [-1.0, 0.0, 0.0]));
    }

    #[test]
    fn intersect_crossing_members() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(2.0, 0.0, 0.0).unwrap();
        let c = m.add_node(1.0, -1.0, 0.0).unwrap();
        let d = m.add_node(1.0, 1.0, 0.0).unwrap();
        let e1 = m.add_member(a, b).unwrap();
        let e2 = m.add_member(c, d).unwrap();
        assert_eq!(m.intersect_members(&[e1, e2], 1e-6).unwrap(), 1);
        assert_eq!(m.members().len(), 4);
        let x = m.member(e1).unwrap().node_j;
        assert!(near(p(&m, x), [1.0, 0.0, 0.0]));
        assert_eq!(m.member(e2).unwrap().node_j, x);
        // Parallel members don't intersect.
        let (mut l, _, _, e) = line();
        let e3 = l
            .translate_members(&[e], [0.0, 1.0, 0.0], CopyMode::Copy { times: 1 })
            .unwrap()[0];
        assert!(l.intersect_members(&[e, e3], 1e-6).is_err());
    }

    #[test]
    fn renumber_and_compact() {
        let mut m = EditModel::new();
        let a = m.add_node(5.0, 0.0, 0.0).unwrap();
        let tmp = m.add_node(9.0, 9.0, 9.0).unwrap();
        let b = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.delete_node(tmp).unwrap();
        let e = m.add_member(a, b).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        let map = m.compact_node_ids(1);
        assert_eq!(map[&a], NodeId(1));
        assert_eq!(map[&b], NodeId(2));
        assert_eq!(m.next_node_id(), 3);
        assert!(m.has_support(NodeId(2)));
        let map = m.renumber_nodes(NumberingOrder::Xyz, 1);
        assert_eq!(map[&NodeId(2)], NodeId(1)); // x = 0 comes first
        let mm = m.member(e).unwrap();
        assert_eq!((mm.node_i, mm.node_j), (NodeId(2), NodeId(1)));
        assert!(m.has_support(NodeId(1)));
        let r = m.revision();
        m.renumber_nodes(NumberingOrder::Xyz, 1);
        assert_eq!(m.revision(), r, "already numbered → no-op");
        let mm = m.compact_member_ids(1);
        assert_eq!(mm[&e], MemberId(1));
        assert!(m.member(MemberId(1)).is_some());
        m.renumber_members(NumberingOrder::Yxz, 10);
        assert!(m.member(MemberId(10)).is_some());
    }

    #[test]
    fn reverse_and_change_params() {
        let (mut m, a, b, e) = line();
        m.set_member_releases(e, [true, false, false, false, false, false])
            .unwrap();
        m.add_member_point_load(e, MemberPointLoad3D::new(0.25, 1.0, 2.0, 3.0))
            .unwrap();
        m.change_member_params(
            &[e],
            &ElementParamChange {
                reverse: true,
                density: Some(2500.0),
                ..Default::default()
            },
        )
        .unwrap();
        let mm = m.member(e).unwrap();
        assert_eq!((mm.node_i, mm.node_j), (b, a));
        assert_eq!(mm.releases, [false, false, false, true, false, false]);
        assert_eq!(mm.density, 2500.0);
        let pl = m.member_point_loads.iter().find(|x| x.0 == e).unwrap().1;
        assert_eq!((pl.xi, pl.fx, pl.fy, pl.fz), (0.75, -1.0, 2.0, -3.0));
        assert!(
            m.change_member_params(
                &[e],
                &ElementParamChange {
                    ref_vec: Some([1.0, 0.0, 0.0]),
                    ..Default::default()
                }
            )
            .is_err()
        );
        assert!(
            m.change_member_params(
                &[e],
                &ElementParamChange {
                    density: Some(-1.0),
                    ..Default::default()
                }
            )
            .is_err()
        );
    }

    #[test]
    fn remove_duplicates_after_node_merge() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.add_member(a, c).unwrap();
        // Merging collapses the two members into one.
        m.merge_nodes(None, 1e-6).unwrap();
        assert_eq!(m.members().len(), 1);
        assert!(m.remove_duplicate_members().is_empty());
    }

    // ── MODELING M2 ────────────────────────────────────────────────────

    fn frame() -> (EditModel, Vec<NodeId>, Vec<MemberId>) {
        // One bay: two columns + beam, supports + loads on the left.
        let mut m = EditModel::new();
        let n: Vec<NodeId> = [
            (0.0, 0.0, 0.0),
            (6.0, 0.0, 0.0),
            (0.0, 0.0, 3.0),
            (6.0, 0.0, 3.0),
        ]
        .iter()
        .map(|&(x, y, z)| m.add_node(x, y, z).unwrap())
        .collect();
        let e = vec![
            m.add_member(n[0], n[2]).unwrap(),
            m.add_member(n[1], n[3]).unwrap(),
            m.add_member(n[2], n[3]).unwrap(),
        ];
        m.set_support(n[0], SupportSpec::fixed()).unwrap();
        m.set_nodal_load(
            n[2],
            NodalLoadSpec {
                fx: 1000.0,
                mz: 500.0,
                ..Default::default()
            },
        )
        .unwrap();
        m.set_member_uniform_load(e[2], MemberUniformLoad3D::new(0.0, 0.0, -9000.0))
            .unwrap();
        (m, n, e)
    }

    #[test]
    fn linear_array_copies_selection_with_options() {
        let (mut m, n, e) = frame();
        let sel = EditSelection {
            members: e.clone(),
            ..Default::default()
        };
        let r0 = m.revision();
        let out = m
            .transform_selection(
                &sel,
                &TransformSpec::Translate {
                    delta: [0.0, 5.0, 0.0],
                },
                TransformMode::Copy { times: 2 },
                CopyOptions::default(),
            )
            .unwrap();
        assert_eq!(m.revision(), r0 + 1, "one undo step");
        assert_eq!(out.members.len(), 6);
        assert_eq!(out.nodes.len(), 8);
        assert_eq!(m.members().len(), 9);
        // Boundary + loads carried: 2 copied supports, nodal loads.
        assert_eq!(m.supports().len(), 3);
        assert_eq!(m.nodal_loads.len(), 3);
        assert_eq!(m.member_uniform_loads.len(), 3);
        let _ = n;
        // Options off: no boundary / loads on the next array.
        let out = m
            .transform_selection(
                &sel,
                &TransformSpec::Translate {
                    delta: [0.0, -5.0, 0.0],
                },
                TransformMode::Copy { times: 1 },
                CopyOptions {
                    boundary: false,
                    loads: false,
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(out.members.len(), 3);
        assert_eq!(m.supports().len(), 3);
        assert_eq!(m.nodal_loads.len(), 3);
        // Coincident copy: nothing created, duplicates reported.
        let mut m2 = m.clone();
        let rev = m2.revision();
        let out = m2
            .transform_selection(
                &sel,
                &TransformSpec::Translate {
                    delta: [0.0, 5.0, 0.0],
                },
                TransformMode::Copy { times: 1 },
                CopyOptions::default(),
            )
            .unwrap();
        assert_eq!(out.created(), 0);
        assert_eq!(out.skipped_duplicates, 3);
        assert_eq!(m2.revision(), rev);
    }

    #[test]
    fn polar_array_and_mirror_keep_or_delete() {
        let (mut m, _n, e) = frame();
        let sel = EditSelection {
            members: vec![e[1]], // right column at x=6
            ..Default::default()
        };
        let out = m
            .transform_selection(
                &sel,
                &TransformSpec::Rotate {
                    center: [0.0; 3],
                    axis: [0.0, 0.0, 1.0],
                    angle_deg: 90.0,
                },
                TransformMode::Copy { times: 1 },
                CopyOptions::default(),
            )
            .unwrap();
        assert_eq!(out.members.len(), 1);
        let cm = m.member(out.members[0]).unwrap();
        assert!(near(p(&m, cm.node_i), [0.0, 6.0, 0.0]));
        assert!(near(p(&m, cm.node_j), [0.0, 6.0, 3.0]));
        // Mirror keep original (copy) across YZ plane x=3: right column
        // lands on the left column (duplicate skipped, nodes reused).
        let out = m
            .transform_selection(
                &sel,
                &TransformSpec::Mirror {
                    point: [3.0, 0.0, 0.0],
                    normal: [1.0, 0.0, 0.0],
                },
                TransformMode::Copy { times: 1 },
                CopyOptions::default(),
            )
            .unwrap();
        assert_eq!(out.skipped_duplicates, 1);
        assert!(out.members.is_empty());
        // Mirror delete original (move) across XZ plane y=2.
        m.transform_selection(
            &sel,
            &TransformSpec::Mirror {
                point: [0.0, 2.0, 0.0],
                normal: [0.0, 1.0, 0.0],
            },
            TransformMode::Move,
            CopyOptions::default(),
        )
        .unwrap();
        let cm = m.member(e[1]).unwrap();
        assert!(near(p(&m, cm.node_i), [6.0, 4.0, 0.0]));
        // Mirror with times != 1 rejected.
        assert!(
            m.clone()
                .transform_selection(
                    &sel,
                    &TransformSpec::Mirror {
                        point: [0.0; 3],
                        normal: [1.0, 0.0, 0.0]
                    },
                    TransformMode::Copy { times: 2 },
                    CopyOptions::default(),
                )
                .is_err()
        );
    }

    #[test]
    fn mirror_plate_winding_and_load_signs() {
        let mut m = EditModel::new();
        let n: Vec<NodeId> = [
            (0.0, 0.0, 0.0),
            (4.0, 0.0, 0.0),
            (4.0, 3.0, 0.0),
            (0.0, 3.0, 0.0),
        ]
        .iter()
        .map(|&(x, y, z)| m.add_node(x, y, z).unwrap())
        .collect();
        let plate = m.add_plate(&n).unwrap();
        let beam = m.add_member(n[0], n[1]).unwrap();
        m.set_member_uniform_load(beam, MemberUniformLoad3D::new(0.0, 0.0, -100.0))
            .unwrap();
        m.set_nodal_load(
            n[0],
            NodalLoadSpec {
                fx: 10.0,
                mz: 20.0,
                ..Default::default()
            },
        )
        .unwrap();
        let sel = EditSelection {
            members: vec![beam],
            plates: vec![plate],
            ..Default::default()
        };
        // Mirror across YZ (x=10): copies at x in [16,20].
        let out = m
            .transform_selection(
                &sel,
                &TransformSpec::Mirror {
                    point: [10.0, 0.0, 0.0],
                    normal: [1.0, 0.0, 0.0],
                },
                TransformMode::Copy { times: 1 },
                CopyOptions::default(),
            )
            .unwrap();
        assert_eq!(out.plates.len(), 1);
        let cp = m.plates.plate(out.plates[0]).unwrap();
        // Winding reversed vs the mapped order, normal stays +Z:
        // signed area of the copy is positive like the original.
        let pts: Vec<Vec3> = cp.nodes.iter().map(|&id| p(&m, NodeId(id))).collect();
        let mut area2 = 0.0;
        for i in 0..pts.len() {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
            area2 += a[0] * b[1] - b[0] * a[1];
        }
        assert!(area2 > 0.0, "plate normal flipped: {area2}");
        // Member local qz flips under reflection; nodal fx flips,
        // moment mz (pseudovector, det=-1) keeps sign here:
        // M=diag(-1,1,1), det*M*m = -(-0,0,20) = (0,0,-20)... mz=-20.
        let q = m
            .member_uniform_loads
            .iter()
            .find(|(id, _, _)| *id == out.members[0])
            .unwrap()
            .1;
        assert_eq!(q.qz, 100.0);
        let copied_node = m.member(out.members[0]).unwrap().node_i;
        let nl = m
            .nodal_loads
            .iter()
            .find(|(id, _, _)| *id == copied_node)
            .unwrap()
            .1;
        assert_eq!((nl.fx, nl.mz), (-10.0, -20.0));
    }

    #[test]
    fn move_rotate_scale_selection() {
        let (mut m, n, e) = frame();
        let sel = EditSelection {
            members: e.clone(),
            ..Default::default()
        };
        m.transform_selection(
            &sel,
            &TransformSpec::Scale {
                center: [0.0; 3],
                factors: [2.0, 1.0, 0.5],
            },
            TransformMode::Move,
            CopyOptions::default(),
        )
        .unwrap();
        assert!(near(p(&m, n[3]), [12.0, 0.0, 1.5]));
        assert!(
            m.clone()
                .transform_selection(
                    &sel,
                    &TransformSpec::Scale {
                        center: [0.0; 3],
                        factors: [0.0, 1.0, 1.0]
                    },
                    TransformMode::Move,
                    CopyOptions::default(),
                )
                .is_err()
        );
        assert!(
            m.clone()
                .transform_selection(
                    &EditSelection::default(),
                    &TransformSpec::Translate {
                        delta: [1.0, 0.0, 0.0]
                    },
                    TransformMode::Move,
                    CopyOptions::default(),
                )
                .is_err()
        );
        // Preview segments: 3 members x 2 copies, no mutation.
        let rev = m.revision();
        let segs = m
            .transform_preview_segments(
                &sel,
                &TransformSpec::Translate {
                    delta: [0.0, 5.0, 0.0],
                },
                TransformMode::Copy { times: 2 },
            )
            .unwrap();
        assert_eq!(segs.len(), 6);
        assert_eq!(m.revision(), rev);
    }

    #[test]
    fn split_at_ratio_and_point() {
        let (mut m, _a, _b, e) = line();
        m.set_member_uniform_load(e, MemberUniformLoad3D::new(0.0, -5.0, 0.0))
            .unwrap();
        let pieces = m.split_members_at_ratio(&[e], 0.25).unwrap();
        assert_eq!(pieces.len(), 2);
        assert!((m.member_length(pieces[0]).unwrap() - 1.0).abs() < 1e-9);
        assert!((m.member_length(pieces[1]).unwrap() - 3.0).abs() < 1e-9);
        assert_eq!(m.member_uniform_loads.len(), 2);
        assert!(m.split_members_at_ratio(&[e], 1.0).is_err());
        assert!(m.split_members_at_ratio(&[e], 0.0).is_err());
        // At point (projection).
        let (mut m, _a, _b, e) = line();
        let pieces = m.split_member_at_point(e, [3.0, 2.0, 0.0]).unwrap();
        assert!((m.member_length(pieces[0]).unwrap() - 3.0).abs() < 1e-9);
        assert!(m.split_member_at_point(e, [9.0, 0.0, 0.0]).is_err());
    }

    #[test]
    fn extend_trim_plane_distance_element() {
        let (mut m, a, b, e) = line(); // (0,0,0)-(4,0,0)
        m.add_member_point_load(e, MemberPointLoad3D::new(0.5, 0.0, -10.0, 0.0))
            .unwrap();
        // Extend j by 2 m: length 6, point load xi 2/6.
        let node = m
            .extend_trim_member(e, MemberEnd::J, ExtendTarget::Distance(2.0))
            .unwrap();
        assert!(near(p(&m, node), [6.0, 0.0, 0.0]));
        assert!((m.member_length(e).unwrap() - 6.0).abs() < 1e-9);
        let pl = m.member_point_loads.iter().find(|x| x.0 == e).unwrap().1;
        assert!((pl.xi - 1.0 / 3.0).abs() < 1e-9);
        // Old end node b is untouched (not dragged).
        assert!(near(p(&m, b), [4.0, 0.0, 0.0]));
        // Trim i to plane x=1.
        m.extend_trim_member(
            e,
            MemberEnd::I,
            ExtendTarget::Plane {
                point: [1.0, 0.0, 0.0],
                normal: [1.0, 0.0, 0.0],
            },
        )
        .unwrap();
        assert!((m.member_length(e).unwrap() - 5.0).abs() < 1e-9);
        assert!(near(p(&m, a), [0.0, 0.0, 0.0]));
        // Parallel plane and collapsing target rejected.
        assert!(
            m.clone()
                .extend_trim_member(
                    e,
                    MemberEnd::J,
                    ExtendTarget::Plane {
                        point: [0.0; 3],
                        normal: [0.0, 1.0, 0.0]
                    }
                )
                .is_err()
        );
        assert!(
            m.clone()
                .extend_trim_member(e, MemberEnd::J, ExtendTarget::Distance(-99.0))
                .is_err()
        );
        // To another element's axis: vertical member at x=8.
        let c = m.add_node(8.0, 0.0, -1.0).unwrap();
        let d = m.add_node(8.0, 0.0, 1.0).unwrap();
        let v = m.add_member(c, d).unwrap();
        m.extend_trim_member(e, MemberEnd::J, ExtendTarget::Element(v))
            .unwrap();
        assert!((m.member_length(e).unwrap() - 7.0).abs() < 1e-9);
    }

    #[test]
    fn merge_members_angle_tolerance() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        // 2-degree kink at b.
        let c = m
            .add_node(
                4.0 + 4.0 * 2f64.to_radians().cos(),
                4.0 * 2f64.to_radians().sin(),
                0.0,
            )
            .unwrap();
        let e1 = m.add_member(a, b).unwrap();
        let e2 = m.add_member(b, c).unwrap();
        assert!(m.clone().merge_members(&[e1, e2]).is_err());
        let removed = m.merge_members_with_tol(&[e1, e2], 3.0).unwrap();
        assert_eq!(removed, vec![e2]);
        assert_eq!(m.members().len(), 1);
        assert!(m.merge_members_with_tol(&[e1], 99.0).is_err());
    }
}
