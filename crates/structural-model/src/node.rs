//! Nodes, stories and nodal boundary conditions.

use crate::ids::{NodeId, StoryId};
use serde::{Deserialize, Serialize};

/// A named horizontal level in a building.
///
/// `elevation` is in metres. Stories are optional metadata for nodes; this
/// stage only stores the relationship, it does not generate or constrain nodes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Story {
    pub id: StoryId,
    pub name: String,
    /// Elevation in metres.
    pub elevation: f64,
}

impl Story {
    /// Creates a story with an explicit id.
    pub fn new(id: StoryId, name: impl Into<String>, elevation: f64) -> Self {
        Self {
            id,
            name: name.into(),
            elevation,
        }
    }
}

/// One of the six nodal degrees of freedom.
///
/// The order is also the order of the arrays in [`NodeSupport`]:
/// `UX, UY, UZ, RX, RY, RZ`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Dof {
    /// Translation along global X.
    Ux,
    /// Translation along global Y.
    Uy,
    /// Translation along global Z.
    Uz,
    /// Rotation about global X.
    Rx,
    /// Rotation about global Y.
    Ry,
    /// Rotation about global Z.
    Rz,
}

impl Dof {
    /// All degrees of freedom in array order.
    pub const ALL: [Dof; 6] = [Dof::Ux, Dof::Uy, Dof::Uz, Dof::Rx, Dof::Ry, Dof::Rz];

    /// Position of this degree of freedom in the 6-element arrays.
    pub const fn index(self) -> usize {
        match self {
            Dof::Ux => 0,
            Dof::Uy => 1,
            Dof::Uz => 2,
            Dof::Rx => 3,
            Dof::Ry => 4,
            Dof::Rz => 5,
        }
    }

    /// Short human-readable name (`"UX"`, `"RZ"`, …).
    pub const fn name(self) -> &'static str {
        match self {
            Dof::Ux => "UX",
            Dof::Uy => "UY",
            Dof::Uz => "UZ",
            Dof::Rx => "RX",
            Dof::Ry => "RY",
            Dof::Rz => "RZ",
        }
    }
}

impl From<Dof> for usize {
    fn from(dof: Dof) -> Self {
        dof.index()
    }
}

/// Nodal boundary conditions: six restraint flags plus optional spring stiffness.
///
/// A degree of freedom may be restrained, sprung, both, or neither. Spring
/// stiffnesses are in N/m for translations and N·m/rad for rotations.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct NodeSupport {
    /// Restraint flags in [`Dof::ALL`] order.
    #[serde(default)]
    pub restrained: [bool; 6],
    /// Optional spring stiffness in [`Dof::ALL`] order.
    #[serde(default)]
    pub springs: [Option<f64>; 6],
}

impl Default for NodeSupport {
    fn default() -> Self {
        Self::free()
    }
}

impl NodeSupport {
    /// No restraints and no springs.
    pub const fn free() -> Self {
        Self {
            restrained: [false; 6],
            springs: [None; 6],
        }
    }

    /// All six degrees of freedom restrained.
    pub const fn fixed() -> Self {
        Self {
            restrained: [true; 6],
            springs: [None; 6],
        }
    }

    /// Restrains one additional degree of freedom.
    pub fn restrain(mut self, dof: Dof) -> Self {
        self.restrained[dof.index()] = true;
        self
    }

    /// Adds a spring at one degree of freedom.
    pub fn with_spring(mut self, dof: Dof, stiffness: f64) -> Self {
        self.springs[dof.index()] = Some(stiffness);
        self
    }

    /// Whether the degree of freedom is restrained.
    pub fn is_restrained(&self, dof: Dof) -> bool {
        self.restrained[dof.index()]
    }

    /// Spring stiffness at the degree of freedom, if any.
    pub fn spring(&self, dof: Dof) -> Option<f64> {
        self.springs[dof.index()]
    }
}

/// A structural node in global coordinates.
///
/// Coordinates are in metres; rotations are not stored on nodes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Node {
    pub id: NodeId,
    /// Global X coordinate in metres.
    pub x: f64,
    /// Global Y coordinate in metres.
    pub y: f64,
    /// Global Z coordinate in metres.
    pub z: f64,
    /// Optional storey membership.
    #[serde(default)]
    pub story: Option<StoryId>,
    /// Boundary conditions.
    #[serde(default)]
    pub support: NodeSupport,
}

impl Node {
    /// Creates a node with an explicit id and free supports.
    pub fn new(id: NodeId, x: f64, y: f64, z: f64) -> Self {
        Self {
            id,
            x,
            y,
            z,
            story: None,
            support: NodeSupport::free(),
        }
    }
}
