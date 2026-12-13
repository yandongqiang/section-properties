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
                    if let Some(pair) = self.mergeable(a, b) {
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

    fn mergeable(&self, a: MemberId, b: MemberId) -> Option<(MemberId, MemberId, NodeId)> {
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
        if length(cross(u, v)) > 1e-6 || dot(u, v) <= 0.0 {
            return None;
        }
        let same_sec = ma.section.area() == mb.section.area()
            && ma.section.iy() == mb.section.iy()
            && ma.section.iz() == mb.section.iz()
            && ma.section.j() == mb.section.j()
            && ma.section.E() == mb.section.E()
            && ma.density == mb.density;
        if !same_sec || length(cross(normalize(ma.ref_vec), normalize(mb.ref_vec))) > 1e-9 {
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
}
