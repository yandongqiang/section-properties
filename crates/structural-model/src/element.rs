//! Members (frame/truss elements) and their local-axis data.

use crate::ids::{MaterialId, MemberId, NodeId, SectionId};
use crate::node::Node;
use serde::{Deserialize, Serialize};

/// Type of a one-dimensional member.
///
/// The enum keeps the schema open for shell/solid element variants later; this
/// stage implements frame and truss members only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ElementKind {
    /// Frame member carrying axial, shear, bending and torsional action.
    Frame,
    /// Truss member carrying axial action only.
    Truss,
}

/// Six end-release flags for each member end, in [`crate::Dof::ALL`] order.
///
/// `true` means the degree of freedom is released at that end.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub struct EndReleases {
    /// Releases at the start (i) end.
    #[serde(default)]
    pub i: [bool; 6],
    /// Releases at the end (j) end.
    #[serde(default)]
    pub j: [bool; 6],
}

/// Rigid end offsets in local member coordinates, in metres.
///
/// Component order is `[local x, local y, local z]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct RigidEndOffsets {
    /// Offset at the start (i) end.
    #[serde(default)]
    pub i: [f64; 3],
    /// Offset at the end (j) end.
    #[serde(default)]
    pub j: [f64; 3],
}

/// A frame or truss member.
///
/// The member stores references to its section and material rather than baked
/// stiffness values, so editing a section or material affects every member
/// that references it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Member {
    pub id: MemberId,
    pub kind: ElementKind,
    pub start: NodeId,
    pub end: NodeId,
    pub section: SectionId,
    pub material: MaterialId,
    /// Local-axis rotation (beta angle) in radians.
    ///
    /// Used only when [`Member::ref_vec`] is `None`; a present `ref_vec`
    /// takes precedence over this angle.
    #[serde(default)]
    pub beta: f64,
    /// Optional local-axis reference vector in global coordinates.
    ///
    /// When present this is the exact orientation reference the application
    /// stores, and it takes precedence over [`Member::beta`].  It must be
    /// finite, non-zero, and not parallel to the member axis (validation
    /// rejects violations).  Magnitude is not significant: only the direction
    /// defines the local axes.
    #[serde(default)]
    pub ref_vec: Option<[f64; 3]>,
    /// Optional end releases. `None` means both ends are fully continuous.
    #[serde(default)]
    pub releases: Option<EndReleases>,
    /// Optional rigid end offsets. `None` means no offsets.
    #[serde(default)]
    pub offsets: Option<RigidEndOffsets>,
    /// Optional end-j section for tapered (non-prismatic) members.
    ///
    /// References a second entry in the section table.  `None` means the
    /// member is uniform (constant `section` along its length).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_j: Option<SectionId>,
}

impl Member {
    /// Creates a frame member with zero beta angle, no reference vector, no
    /// releases and no offsets.
    pub fn new(
        id: MemberId,
        start: NodeId,
        end: NodeId,
        section: SectionId,
        material: MaterialId,
    ) -> Self {
        Self {
            id,
            kind: ElementKind::Frame,
            start,
            end,
            section,
            material,
            beta: 0.0,
            ref_vec: None,
            releases: None,
            offsets: None,
            section_j: None,
        }
    }

    /// Sets the exact local-axis reference vector (takes precedence over
    /// [`Member::beta`]).
    pub fn with_ref_vec(mut self, ref_vec: [f64; 3]) -> Self {
        self.ref_vec = Some(ref_vec);
        self
    }

    /// Sets the element kind.
    pub fn with_kind(mut self, kind: ElementKind) -> Self {
        self.kind = kind;
        self
    }

    /// Euclidean length between the supplied end nodes, in metres.
    pub fn length(&self, start: &Node, end: &Node) -> f64 {
        let dx = end.x - start.x;
        let dy = end.y - start.y;
        let dz = end.z - start.z;
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}
