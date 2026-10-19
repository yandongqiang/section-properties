//! Two-node elastic connectors ("elastic links").
//!
//! A [`Connector`] joins two [`crate::Node`]s with a diagonal stiffness in its
//! own local axes.  It carries no mass and no section/material reference: it is
//! a spring, not a frame member.
//!
//! # Relationship to the application's connector type
//!
//! This type mirrors `viewport_poc::edit_model::EditSpring` (the app's
//! two-node connector) so the schema-v5 bridge can carry it losslessly:
//!
//! | App (`EditSpring`) | Schema v5 (`Connector`) |
//! |---|---|
//! | `id: ConnectorId(u32)` | `id: ConnectorId(u64)` |
//! | `node_i`, `node_j` | `start`, `end` |
//! | `stiffness: SpringStiffness` | `stiffness: [f64; 6]` |
//! | `ref_vec: [f64; 3]` | `ref_vec: [f64; 3]` |
//! | — (no name) | `name: Option<String>` |
//!
//! `SpringStiffness` is a struct with six named fields; here the same six
//! values are stored in [`STIFFNESS_COMPONENTS`] order, which is exactly
//! `SpringStiffness::diagonal()` / `[x, y, z, rx, ry, rz]`.
//!
//! Grounded springs are **not** connectors in schema v5: they are represented
//! by [`crate::NodeSupport::springs`] as [`crate::NodeSpring`] values with
//! their own model-wide [`crate::SpringId`] space.  The app shares one id
//! counter between its links and grounded springs; the bridge preserves both
//! id spaces exactly.
//!
//! # Units (SI)
//!
//! `axial`, `shear_y` and `shear_z` are N/m.  `torsion`, `bending_y` and
//! `bending_z` are N·m/rad.  `ref_vec` is a direction only (magnitude is not
//! significant), in global axes.

use crate::ids::{ConnectorId, NodeId};
use serde::{Deserialize, Serialize};

/// Names of the six diagonal stiffness components, in array order.
pub const STIFFNESS_COMPONENTS: [&str; 6] = [
    "axial",
    "shear_y",
    "shear_z",
    "torsion",
    "bending_y",
    "bending_z",
];

fn default_ref_vec() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

/// A two-node elastic link with a diagonal stiffness in its local axes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Connector {
    pub id: ConnectorId,
    /// Node at the start (local +x points from `start` to `end`).
    pub start: NodeId,
    /// Node at the end.
    pub end: NodeId,
    /// Diagonal stiffness `[axial, shear_y, shear_z, torsion, bending_y,
    /// bending_z]` in the connector's local axes.
    #[serde(default)]
    pub stiffness: [f64; 6],
    /// Orientation reference vector used to build the local axes.
    #[serde(default = "default_ref_vec")]
    pub ref_vec: [f64; 3],
    /// Optional user-facing name.
    #[serde(default)]
    pub name: Option<String>,
}

impl Connector {
    /// Creates an unnamed connector with the default reference vector
    /// `[0, 0, 1]`.
    pub fn new(id: ConnectorId, start: NodeId, end: NodeId, stiffness: [f64; 6]) -> Self {
        Self {
            id,
            start,
            end,
            stiffness,
            ref_vec: default_ref_vec(),
            name: None,
        }
    }

    /// Sets the orientation reference vector.
    pub fn with_ref_vec(mut self, ref_vec: [f64; 3]) -> Self {
        self.ref_vec = ref_vec;
        self
    }

    /// Sets the optional name.
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }

    /// The six stiffness components paired with their names, in array order.
    pub fn stiffness_components(&self) -> [(&'static str, f64); 6] {
        std::array::from_fn(|index| (STIFFNESS_COMPONENTS[index], self.stiffness[index]))
    }
}
