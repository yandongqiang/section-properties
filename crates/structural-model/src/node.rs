//! Nodes, stories and nodal boundary conditions.

use crate::ids::{NodeId, SpringId, StoryId};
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

/// A grounded spring attached to one degree of freedom of a node.
///
/// `stiffness` is in N/m for translations ([`Dof::Ux`], [`Dof::Uy`],
/// [`Dof::Uz`]) and N·m/rad for rotations ([`Dof::Rx`], [`Dof::Ry`],
/// [`Dof::Rz`]).  `name` is optional descriptive metadata.
///
/// Ids are allocated from the model's `next_spring` counter and are unique
/// across the whole model (not just within one node).  Several springs may
/// act on the same DOF of the same node; their stiffnesses add in the
/// analysis (each is an independent grounded spring).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeSpring {
    /// Stable spring id.
    pub id: SpringId,
    /// Degree of freedom the spring grounds.
    pub dof: Dof,
    /// Stiffness in N/m (translation) or N·m/rad (rotation).
    pub stiffness: f64,
    /// Optional descriptive name.
    #[serde(default)]
    pub name: Option<String>,
}

impl NodeSpring {
    /// Creates a spring with an explicit id and no name.
    pub fn new(id: SpringId, dof: Dof, stiffness: f64) -> Self {
        Self {
            id,
            dof,
            stiffness,
            name: None,
        }
    }

    /// Attaches a descriptive name.
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }
}

/// Nodal boundary conditions: restraints, prescribed displacements and
/// grounded springs.
///
/// # Restraints and prescribed displacements
///
/// `restrained[i]` fixes degree of freedom `i` (in [`Dof::ALL`] order).
/// `prescribed[i]` is the **non-zero support displacement/rotation** applied
/// to that degree of freedom, in SI units: metres for translations and radians
/// for rotations.  It is only meaningful when `restrained[i]` is `true`; a
/// non-zero `prescribed` value on an unrestrained DOF is a validation error
/// (a zero value is the default and is always allowed).
///
/// # Springs
///
/// [`NodeSupport::springs`] holds any number of grounded springs.  A DOF may
/// be restrained, sprung, both, or neither.  Multiple springs may share one
/// DOF; each keeps its own stable [`SpringId`].  Spring stiffnesses are in
/// N/m for translations and N·m/rad for rotations.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeSupport {
    /// Restraint flags in [`Dof::ALL`] order.
    #[serde(default)]
    pub restrained: [bool; 6],
    /// Prescribed support displacements/rotations in [`Dof::ALL`] order.
    ///
    /// SI: metres for translations, radians for rotations.  Non-zero values
    /// require the corresponding `restrained` flag to be `true`.
    #[serde(default)]
    pub prescribed: [f64; 6],
    /// Grounded springs attached to this node.
    #[serde(default)]
    pub springs: Vec<NodeSpring>,
}

impl Default for NodeSupport {
    fn default() -> Self {
        Self::free()
    }
}

impl NodeSupport {
    /// No restraints, no prescribed displacements and no springs.
    pub const fn free() -> Self {
        Self {
            restrained: [false; 6],
            prescribed: [0.0; 6],
            springs: Vec::new(),
        }
    }

    /// All six degrees of freedom restrained to zero.
    pub const fn fixed() -> Self {
        Self {
            restrained: [true; 6],
            prescribed: [0.0; 6],
            springs: Vec::new(),
        }
    }

    /// Restrains one additional degree of freedom.
    pub fn restrain(mut self, dof: Dof) -> Self {
        self.restrained[dof.index()] = true;
        self
    }

    /// Prescribes a non-zero displacement on an already-restrained DOF.
    ///
    /// This does **not** set the restraint flag; combine it with
    /// [`NodeSupport::restrain`] (or [`NodeSupport::fixed`]).
    pub fn prescribe(mut self, dof: Dof, value: f64) -> Self {
        self.prescribed[dof.index()] = value;
        self
    }

    /// Adds a grounded spring.
    pub fn with_spring(mut self, spring: NodeSpring) -> Self {
        self.springs.push(spring);
        self
    }

    /// Whether the degree of freedom is restrained.
    pub fn is_restrained(&self, dof: Dof) -> bool {
        self.restrained[dof.index()]
    }

    /// The prescribed displacement/rotation at `dof` (zero when unset).
    pub fn prescribed(&self, dof: Dof) -> f64 {
        self.prescribed[dof.index()]
    }

    /// All springs acting on `dof`, in storage order.
    pub fn springs_on(&self, dof: Dof) -> impl Iterator<Item = &NodeSpring> {
        self.springs.iter().filter(move |spring| spring.dof == dof)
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
