//! Load magnitudes attached to nodes and members.
//!
//! These types complement the load *identity* in [`crate::load`]: a
//! [`NodalLoad`] or [`MemberLoad`] carries a [`LoadCaseId`] and a stable
//! [`LoadId`]. Ids come from one monotonic counter, so a `LoadId` is unique
//! across both load kinds and is never reused after removal.
//!
//! # Units (SI)
//!
//! * Nodal forces are newtons (N) and moments newton-metres (N·m).
//! * Member distributed intensities are newtons per metre (N/m).
//! * Member point loads are newtons (N).
//! * Solid body loads are newtons (N) in total, along a unit direction.
//!
//! # Local axes
//!
//! Member loads in local directions use the member's local triad:
//!
//! * local **x** runs from the start (i) node to the end (j) node;
//! * local **y** and local **z** are perpendicular to x and form a
//!   right-handed triad, `x̂ × ŷ = ẑ`;
//! * at `Member::beta = 0` local y is the transverse direction closest to
//!   global +Z (for a member parallel to global Z the reference direction is
//!   global +X); a positive beta rotates y and z about local +x by the
//!   right-hand rule.
//!
//! Global directions are the model axes: X/Y horizontal, Z up.
//!
//! # Load direction and sign
//!
//! A [`LoadDirection`] names the axis along which the load acts. A positive
//! scalar acts in the positive direction of that axis; a negative scalar acts
//! in the opposite direction. For a [`MemberLoadKind::Trapezoid`] the `start`
//! intensity applies at `x = 0` (node i) and `end` at `x = L` (node j).
//!
//! # Projection
//!
//! [`MemberLoadKind::Uniform`] and [`MemberLoadKind::Trapezoid`] accept an
//! optional [`LoadProjection`]. `None` means the intensity is measured per
//! metre of member length. `Some(XY)` means it is measured per metre of the
//! member chord projected onto the global XY plane, so the total load is
//! `intensity × projected length`; `XZ` and `YZ` are analogous. Projection is
//! a meshing-independent way to express loads such as "floor load per plan
//! metre" on an inclined member. Point loads have no projection: they are
//! located by a fraction of the member length.
//!
//! # Point position
//!
//! [`MemberLoadKind::Point`] stores `position` as a dimensionless fraction of
//! the member chord: `0.0` at the start (i) node and `1.0` at the end (j)
//! node. Fractions (rather than a length) are invariant under node-coordinate
//! edits and match the element-level `xi` convention used by the analysis
//! crate.
//!
//! Area loads are modelled as **uniform pressure on a flat shell**
//! ([`ShellLoad`]).  A pressure acts along the element's positive local normal
//! in N/m² of the undeformed (flat reference) surface; see
//! [`crate::Shell`] for the node-order convention that fixes the normal.
//!
//! Solid elements carry **body loads** ([`SolidLoad`]): a total force in
//! newtons along a unit direction, which the analysis bridge distributes over
//! the element as an equivalent force per unit volume.

use crate::ids::{LoadCaseId, LoadId, MemberId, NodeId, ShellId, SolidId};
use serde::{Deserialize, Serialize};

/// A concentrated load applied to a node.
///
/// `values` is `[Fx, Fy, Fz, Mx, My, Mz]` in **global** axes, in N and N·m.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodalLoad {
    /// Stable load id (shared with member loads).
    pub id: LoadId,
    /// Loaded node.
    pub node: NodeId,
    /// Load case the load belongs to.
    pub case: LoadCaseId,
    /// `[Fx, Fy, Fz, Mx, My, Mz]`, global axes, N and N·m.
    pub values: [f64; 6],
}

impl NodalLoad {
    /// Creates a nodal load. References are not checked here; validation is
    /// the integrity boundary.
    pub fn new(id: LoadId, node: NodeId, case: LoadCaseId, values: [f64; 6]) -> Self {
        Self {
            id,
            node,
            case,
            values,
        }
    }
}

/// Axis and coordinate system in which a member load acts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LoadDirection {
    /// Along the member local +x axis (start to end).
    LocalX,
    /// Along the member local +y axis.
    LocalY,
    /// Along the member local +z axis.
    LocalZ,
    /// Along the global +X axis.
    GlobalX,
    /// Along the global +Y axis.
    GlobalY,
    /// Along the global +Z axis.
    GlobalZ,
}

impl LoadDirection {
    /// True for the three local-axis directions.
    pub fn is_local(self) -> bool {
        matches!(
            self,
            LoadDirection::LocalX | LoadDirection::LocalY | LoadDirection::LocalZ
        )
    }
}

/// Global plane onto which a distributed member load is projected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "UPPERCASE")]
pub enum LoadProjection {
    /// Intensity per metre of the projection onto the global XY plane.
    Xy,
    /// Intensity per metre of the projection onto the global XZ plane.
    Xz,
    /// Intensity per metre of the projection onto the global YZ plane.
    Yz,
}

/// The shape and magnitude of a member load.
///
/// Intensities are N/m for [`MemberLoadKind::Uniform`] and
/// [`MemberLoadKind::Trapezoid`], and N for [`MemberLoadKind::Point`]. See the
/// module documentation for local axes, sign and projection conventions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum MemberLoadKind {
    /// Constant intensity along the member (N/m).
    Uniform {
        /// Intensity in N/m, positive along `direction`.
        intensity: f64,
        /// Axis along which the load acts.
        direction: LoadDirection,
        /// Optional global projection plane. `None` measures per metre of
        /// member length.
        #[serde(default)]
        projection: Option<LoadProjection>,
    },
    /// Linearly varying intensity from the start to the end (N/m).
    Trapezoid {
        /// Intensity at the start (i) end, `x = 0`, in N/m.
        start: f64,
        /// Intensity at the end (j) end, `x = L`, in N/m.
        end: f64,
        /// Axis along which the load acts.
        direction: LoadDirection,
        /// Optional global projection plane. `None` measures per metre of
        /// member length.
        #[serde(default)]
        projection: Option<LoadProjection>,
    },
    /// Concentrated force at a fraction of the member length (N).
    Point {
        /// Force in N, positive along `direction`.
        intensity: f64,
        /// Dimensionless position along the member: 0 at the start node, 1 at
        /// the end node.
        position: f64,
        /// Axis along which the load acts.
        direction: LoadDirection,
    },
    /// Thermal load on a member in local coordinates.
    Temperature {
        /// Uniform temperature change ΔT in K.
        delta_t: f64,
        /// Temperature gradient dT/dy in K/m (bending about local z).
        #[serde(default)]
        grad_y: f64,
        /// Temperature gradient dT/dz in K/m (bending about local y).
        #[serde(default)]
        grad_z: f64,
    },
}

impl MemberLoadKind {
    /// A uniform load measured per metre of member length.
    pub fn uniform(intensity: f64, direction: LoadDirection) -> Self {
        Self::Uniform {
            intensity,
            direction,
            projection: None,
        }
    }

    /// A uniform load measured per metre of the projected length.
    pub fn uniform_projected(
        intensity: f64,
        direction: LoadDirection,
        projection: LoadProjection,
    ) -> Self {
        Self::Uniform {
            intensity,
            direction,
            projection: Some(projection),
        }
    }

    /// A trapezoidal load measured per metre of member length.
    pub fn trapezoid(start: f64, end: f64, direction: LoadDirection) -> Self {
        Self::Trapezoid {
            start,
            end,
            direction,
            projection: None,
        }
    }

    /// A trapezoidal load measured per metre of the projected length.
    pub fn trapezoid_projected(
        start: f64,
        end: f64,
        direction: LoadDirection,
        projection: LoadProjection,
    ) -> Self {
        Self::Trapezoid {
            start,
            end,
            direction,
            projection: Some(projection),
        }
    }

    /// A point load at `position` (fraction of the member length).
    pub fn point(intensity: f64, position: f64, direction: LoadDirection) -> Self {
        Self::Point {
            intensity,
            position,
            direction,
        }
    }
}

/// A load applied along a member, belonging to one load case.
///
/// `kind` is flattened into the JSON object, so a uniform load serialises as
/// `{"id": 1, "member": 1, "case": 1, "type": "uniform", ...}`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MemberLoad {
    /// Stable load id (shared with nodal loads).
    pub id: LoadId,
    /// Loaded member.
    pub member: MemberId,
    /// Load case the load belongs to.
    pub case: LoadCaseId,
    /// Shape and magnitude of the load.
    #[serde(flatten)]
    pub kind: MemberLoadKind,
}

impl MemberLoad {
    /// Creates a member load. References are not checked here; validation is
    /// the integrity boundary.
    pub fn new(id: LoadId, member: MemberId, case: LoadCaseId, kind: MemberLoadKind) -> Self {
        Self {
            id,
            member,
            case,
            kind,
        }
    }
}

/// A uniform pressure load on a flat shell, belonging to one load case.
///
/// `pressure` is in N/m² on the element's **flat reference surface** (the
/// undeformed quad) and is positive along the element's **positive local
/// normal** — the right-hand-rule normal of the shell's counter-clockwise node
/// order.  Reversing the shell's node order therefore reverses the load
/// direction; a negative pressure acts against the normal.
///
/// The load is not a follower pressure: linear static analysis does not update
/// the geometry, so the direction stays fixed at the undeformed configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShellLoad {
    /// Stable load id (shared with nodal and member loads).
    pub id: LoadId,
    /// Loaded shell.
    pub shell: ShellId,
    /// Load case the load belongs to.
    pub case: LoadCaseId,
    /// Pressure in N/m², positive along the element's positive local normal.
    pub pressure: f64,
}

impl ShellLoad {
    /// Creates a shell pressure load. References and magnitudes are not checked
    /// here; validation is the integrity boundary.
    pub fn new(id: LoadId, shell: ShellId, case: LoadCaseId, pressure: f64) -> Self {
        Self {
            id,
            shell,
            case,
            pressure,
        }
    }
}

/// A uniform **body load** on a solid element, belonging to one load case.
///
/// `magnitude` is the **total force** in newtons, signed along `direction`
/// (a unit vector, normalised on construction): the load applied to the
/// element is `magnitude · direction`.  The analysis bridge distributes it
/// over the element as the equivalent body force
/// (`magnitude / volume` N/m³), which the solver turns into consistent nodal
/// loads acting at the element's centroid.
///
/// The load is not a follower load: linear static analysis does not update
/// the geometry, so the direction stays fixed at the undeformed configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SolidLoad {
    /// Stable load id (shared with nodal, member and shell loads).
    pub id: LoadId,
    /// Loaded solid element (a `Tet4` or a `Hex8`).
    pub solid: SolidId,
    /// Load case the load belongs to.
    pub case: LoadCaseId,
    /// Unit vector giving the load axis (normalised on construction).
    pub direction: [f64; 3],
    /// Total force in N, positive along `direction`.
    pub magnitude: f64,
}

impl SolidLoad {
    /// Creates a solid body load.  `direction` is **normalised** here; a
    /// zero or non-finite direction cannot be normalised and is stored as
    /// given — [`crate::Model::validate`] rejects it.  References and
    /// magnitudes are not checked here; validation is the integrity boundary.
    pub fn new(
        id: LoadId,
        solid: SolidId,
        case: LoadCaseId,
        direction: [f64; 3],
        magnitude: f64,
    ) -> Self {
        Self {
            id,
            solid,
            case,
            direction: unit_or_raw(direction),
            magnitude,
        }
    }
}

/// Unit-normalises `direction`; a zero or non-finite vector has no direction
/// and is returned unchanged for validation to reject.
pub(crate) fn unit_or_raw(direction: [f64; 3]) -> [f64; 3] {
    if !direction.iter().all(|component| component.is_finite()) {
        return direction;
    }
    let norm = direction[0].hypot(direction[1]).hypot(direction[2]);
    if norm == 0.0 {
        return direction;
    }
    [
        direction[0] / norm,
        direction[1] / norm,
        direction[2] / norm,
    ]
}

/// All load magnitudes in a model, split by target kind.
///
/// Insertion order is preserved. Every vector shares one [`LoadId`] namespace.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Loads {
    #[serde(default)]
    nodal: Vec<NodalLoad>,
    #[serde(default)]
    member: Vec<MemberLoad>,
    #[serde(default)]
    shell: Vec<ShellLoad>,
    #[serde(default)]
    solid: Vec<SolidLoad>,
}

impl Loads {
    /// Creates an empty load collection.
    pub fn new() -> Self {
        Self::default()
    }

    /// True when no load of any kind exists.
    pub fn is_empty(&self) -> bool {
        self.nodal.is_empty()
            && self.member.is_empty()
            && self.shell.is_empty()
            && self.solid.is_empty()
    }

    /// Total number of loads of all kinds.
    pub fn len(&self) -> usize {
        self.nodal.len() + self.member.len() + self.shell.len() + self.solid.len()
    }

    /// All nodal loads, in insertion order.
    pub fn nodal(&self) -> &[NodalLoad] {
        &self.nodal
    }

    /// All member loads, in insertion order.
    pub fn member(&self) -> &[MemberLoad] {
        &self.member
    }

    /// All shell pressure loads, in insertion order.
    pub fn shell(&self) -> &[ShellLoad] {
        &self.shell
    }

    /// All solid body loads, in insertion order.
    pub fn solid(&self) -> &[SolidLoad] {
        &self.solid
    }

    /// Finds a nodal load by id.
    pub fn nodal_load(&self, id: LoadId) -> Option<&NodalLoad> {
        self.nodal.iter().find(|load| load.id == id)
    }

    /// Finds a member load by id.
    pub fn member_load(&self, id: LoadId) -> Option<&MemberLoad> {
        self.member.iter().find(|load| load.id == id)
    }

    /// Finds a shell pressure load by id.
    pub fn shell_load(&self, id: LoadId) -> Option<&ShellLoad> {
        self.shell.iter().find(|load| load.id == id)
    }

    /// Finds a solid body load by id.
    pub fn solid_load(&self, id: LoadId) -> Option<&SolidLoad> {
        self.solid.iter().find(|load| load.id == id)
    }

    /// All load ids of every kind, nodal first, solid last.
    pub fn ids(&self) -> impl Iterator<Item = LoadId> + '_ {
        self.nodal
            .iter()
            .map(|load| load.id)
            .chain(self.member.iter().map(|load| load.id))
            .chain(self.shell.iter().map(|load| load.id))
            .chain(self.solid.iter().map(|load| load.id))
    }

    pub(crate) fn contains_id(&self, id: LoadId) -> bool {
        self.ids().any(|existing| existing == id)
    }

    pub(crate) fn push_nodal(&mut self, load: NodalLoad) {
        self.nodal.push(load);
    }

    pub(crate) fn push_member(&mut self, load: MemberLoad) {
        self.member.push(load);
    }

    pub(crate) fn push_shell(&mut self, load: ShellLoad) {
        self.shell.push(load);
    }

    pub(crate) fn push_solid(&mut self, load: SolidLoad) {
        self.solid.push(load);
    }

    pub(crate) fn edit_nodal(&mut self, id: LoadId, edit: impl FnOnce(&mut NodalLoad)) -> bool {
        let Some(load) = self.nodal.iter_mut().find(|load| load.id == id) else {
            return false;
        };
        edit(load);
        true
    }

    pub(crate) fn edit_member(&mut self, id: LoadId, edit: impl FnOnce(&mut MemberLoad)) -> bool {
        let Some(load) = self.member.iter_mut().find(|load| load.id == id) else {
            return false;
        };
        edit(load);
        true
    }

    pub(crate) fn edit_shell(&mut self, id: LoadId, edit: impl FnOnce(&mut ShellLoad)) -> bool {
        let Some(load) = self.shell.iter_mut().find(|load| load.id == id) else {
            return false;
        };
        edit(load);
        true
    }

    pub(crate) fn edit_solid(&mut self, id: LoadId, edit: impl FnOnce(&mut SolidLoad)) -> bool {
        let Some(load) = self.solid.iter_mut().find(|load| load.id == id) else {
            return false;
        };
        edit(load);
        true
    }

    pub(crate) fn remove_nodal(&mut self, id: LoadId) -> bool {
        let Some(index) = self.nodal.iter().position(|load| load.id == id) else {
            return false;
        };
        self.nodal.remove(index);
        true
    }

    pub(crate) fn remove_member(&mut self, id: LoadId) -> bool {
        let Some(index) = self.member.iter().position(|load| load.id == id) else {
            return false;
        };
        self.member.remove(index);
        true
    }

    pub(crate) fn remove_shell(&mut self, id: LoadId) -> bool {
        let Some(index) = self.shell.iter().position(|load| load.id == id) else {
            return false;
        };
        self.shell.remove(index);
        true
    }

    pub(crate) fn remove_solid(&mut self, id: LoadId) -> bool {
        let Some(index) = self.solid.iter().position(|load| load.id == id) else {
            return false;
        };
        self.solid.remove(index);
        true
    }

    pub(crate) fn remove_nodal_on_node(&mut self, node: NodeId) {
        self.nodal.retain(|load| load.node != node);
    }

    pub(crate) fn retain_member_loads(&mut self, keep: impl FnMut(&MemberLoad) -> bool) {
        self.member.retain(keep);
    }

    pub(crate) fn retain_shell_loads(&mut self, keep: impl FnMut(&ShellLoad) -> bool) {
        self.shell.retain(keep);
    }

    pub(crate) fn retain_solid_loads(&mut self, keep: impl FnMut(&SolidLoad) -> bool) {
        self.solid.retain(keep);
    }

    pub(crate) fn remove_for_case(&mut self, case: LoadCaseId) {
        self.nodal.retain(|load| load.case != case);
        self.member.retain(|load| load.case != case);
        self.shell.retain(|load| load.case != case);
        self.solid.retain(|load| load.case != case);
    }
}
