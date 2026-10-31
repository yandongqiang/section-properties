//! Rigid master–slave link: a kinematic constraint tying one node's 6 DOFs
//! to another's through a rigid-body transformation.

use serde::{Deserialize, Serialize};

use crate::ids::{ConnectorId, NodeId};

/// A rigid link between a master node and a slave node.
///
/// The slave node's displacements are fully determined by the master's:
/// `t_s = t_m + θ_m × r`, `θ_s = θ_m`, where `r` is the lever arm
/// `slave_position − master_position` (computed from node coordinates at
/// solve time).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigidLink {
    pub id: ConnectorId,
    pub master: NodeId,
    pub slave: NodeId,
    #[serde(default)]
    pub name: Option<String>,
}

impl RigidLink {
    /// Create a new rigid link.
    pub fn new(id: ConnectorId, master: NodeId, slave: NodeId) -> Self {
        Self {
            id,
            master,
            slave,
            name: None,
        }
    }

    /// Set the optional name.
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }
}
