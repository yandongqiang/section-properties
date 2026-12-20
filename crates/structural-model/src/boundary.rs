//! Civil NX roadmap phase P4: the **Boundary** tab data — point / general
//! springs, elastic and rigid links, beam end offsets and node local axes.
//!
//! Supports with prescribed values (support settlement) and beam end
//! releases already live on [`crate::edit_model::SupportSpec`] /
//! [`crate::edit_model::EditMember`].  Everything here is plain data stored
//! in [`crate::edit_model::EditModel`], persisted additively in the project
//! file and handed to the `structural-analysis` solver by
//! `EditModel::to_frame_model_for_case`.
//!
//! Units are SI: N/m, N·m/rad, m.

use nx_i18n::trf;
use serde::{Deserialize, Serialize};

/// Direction restriction of a spring / link (Civil NX *Type*).  The solver
/// is linear: `CompressionOnly` / `TensionOnly` are stored and shown but
/// analysed as linear (flagged in the UI).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SpringKind {
    #[default]
    Linear,
    CompressionOnly,
    TensionOnly,
}

impl SpringKind {
    pub const ALL: [SpringKind; 3] = [
        SpringKind::Linear,
        SpringKind::CompressionOnly,
        SpringKind::TensionOnly,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            SpringKind::Linear => "Linear",
            SpringKind::CompressionOnly => "Comp.-only",
            SpringKind::TensionOnly => "Tens.-only",
        }
    }

    pub fn to_solver(self) -> structural_analysis::SpringDirection {
        match self {
            SpringKind::Linear => structural_analysis::SpringDirection::Linear,
            SpringKind::CompressionOnly => structural_analysis::SpringDirection::CompressionOnly,
            SpringKind::TensionOnly => structural_analysis::SpringDirection::TensionOnly,
        }
    }
}

/// Civil NX *Point Spring Supports*: six diagonal stiffnesses at a node
/// (in the node local axes when the node has them, else global).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PointSpring {
    pub node: u32,
    /// `[SDx, SDy, SDz, SRx, SRy, SRz]`.
    pub k: [f64; 6],
    #[serde(default)]
    pub kind: SpringKind,
}

/// Civil NX *General Spring Supports*: a full symmetric 6×6 matrix.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeneralSpring {
    pub node: u32,
    pub k: [[f64; 6]; 6],
}

/// Civil NX *Elastic Link* (General type): six springs between two nodes
/// in the link's local axes (x from i to j), acting at mid-length.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ElasticLink {
    pub id: u32,
    pub node_i: u32,
    pub node_j: u32,
    /// `[SDx, SDy, SDz, SRx, SRy, SRz]`.
    pub k: [f64; 6],
    /// Reference vector for the link's local z (as for beams).
    #[serde(default = "default_ref")]
    pub ref_vec: [f64; 3],
    #[serde(default)]
    pub kind: SpringKind,
}

fn default_ref() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

/// F3 seismic isolation / damping device between two nodes (Civil NX
/// *Seismic Device*, partial): lead-rubber bearing, friction pendulum,
/// viscous damper or metallic damper.  The linear solver sees the
/// equivalent stiffness at `design_disp` (see
/// `design_codes::isolation::device_response`); the bilinear backbone
/// itself is used by the isolation design check, not yet by the
/// nonlinear solver (partial, labelled in the UI).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SeismicDevice {
    pub id: u32,
    pub node_i: u32,
    pub node_j: u32,
    /// Index into `design_codes::isolation::DeviceKind::ALL`.
    pub kind: usize,
    /// Initial (elastic) horizontal stiffness k1 (N/m).
    pub k1: f64,
    /// Post-yield stiffness k2 / Kd (N/m).
    pub k2: f64,
    /// Characteristic strength Qd (N).
    pub qd: f64,
    /// Yield displacement (m).
    pub dy: f64,
    /// Friction-pendulum radius (m).
    pub radius: f64,
    /// Friction coefficient (friction pendulum).
    pub mu: f64,
    /// Vertical load carried (N; friction pendulum / checks).
    pub weight: f64,
    /// Viscous coefficient C (N/(m/s)^alpha).
    pub c_damp: f64,
    /// Viscous velocity exponent alpha.
    pub alpha_exp: f64,
    /// Force cap (N; 0 = none).
    pub f_max: f64,
    /// Vertical stiffness (N/m) handed to the solver along i→j.
    pub k_vertical: f64,
    /// Rotational stiffness factor: solver rotational springs are
    /// `rot_factor * k_eff` (N·m/rad per N/m, GUI-editable partial).
    pub rot_factor: f64,
    /// Design displacement (m) for equivalent linearization.
    pub design_disp: f64,
    /// Design velocity (m/s) for viscous devices.
    pub design_vel: f64,
}

impl Default for SeismicDevice {
    fn default() -> Self {
        SeismicDevice {
            id: 1,
            node_i: 0,
            node_j: 0,
            kind: 0,
            k1: 11.0e6,
            k2: 1.0e6,
            qd: 100.0e3,
            dy: 0.01,
            radius: 2.0,
            mu: 0.05,
            weight: 5.0e6,
            c_damp: 200.0e3,
            alpha_exp: 0.3,
            f_max: 0.0,
            k_vertical: 2.0e9,
            rot_factor: 1.0,
            design_disp: 0.20,
            design_vel: 0.5,
        }
    }
}

impl SeismicDevice {
    pub fn params(&self) -> design_codes::isolation::DeviceParams {
        design_codes::isolation::DeviceParams {
            kind: design_codes::isolation::DeviceKind::from_index(self.kind),
            k1: self.k1,
            k2: self.k2,
            qd: self.qd,
            dy: self.dy,
            radius: self.radius,
            mu: self.mu,
            weight: self.weight,
            c_damp: self.c_damp,
            alpha_exp: self.alpha_exp,
            f_max: self.f_max,
        }
    }
    /// Equivalent horizontal stiffness at the design displacement.
    pub fn k_eff(&self) -> f64 {
        design_codes::isolation::device_response(&self.params(), self.design_disp, self.design_vel)
            .k_eff
    }
    /// Solver spring set `[SDx, SDy, SDz, SRx, SRy, SRz]` in link axes
    /// (x from i to j, normally vertical for a bearing).
    pub fn solver_k(&self) -> [f64; 6] {
        let kh = self.k_eff().max(0.0);
        let kr = kh * self.rot_factor.max(0.0);
        [self.k_vertical.max(0.0), kh, kh, kr, kr, kr]
    }
}

/// Civil NX *Rigid Link*: slaves follow the master's rigid-body motion in
/// the selected DOFs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigidLink {
    pub master: u32,
    pub slaves: Vec<u32>,
    /// `[DX, DY, DZ, RX, RY, RZ]` coupled.
    pub dofs: [bool; 6],
}

/// Coordinate system of a beam end offset (Civil NX *Beam End Offsets*).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum OffsetCoord {
    /// Lengths `rᵢ`, `rⱼ` along the element axis (`i[0]`, `j[0]` used).
    #[default]
    Element,
    /// Global offset vectors from each node.
    Global,
}

/// Rigid end zones of a beam.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EndOffset {
    pub member: u32,
    #[serde(default)]
    pub coord: OffsetCoord,
    /// i-end offset: length (Element) or global vector (Global).
    pub i: [f64; 3],
    /// j-end offset.
    pub j: [f64; 3],
}

impl EndOffset {
    /// Global offset vectors for a member from `pi` to `pj`.
    pub fn global_vectors(&self, pi: [f64; 3], pj: [f64; 3]) -> [[f64; 3]; 2] {
        match self.coord {
            OffsetCoord::Global => [self.i, self.j],
            OffsetCoord::Element => {
                let d = [pj[0] - pi[0], pj[1] - pi[1], pj[2] - pi[2]];
                let l = d[0].hypot(d[1]).hypot(d[2]).max(1e-300);
                let x = [d[0] / l, d[1] / l, d[2] / l];
                [
                    [x[0] * self.i[0], x[1] * self.i[0], x[2] * self.i[0]],
                    [-x[0] * self.j[0], -x[1] * self.j[0], -x[2] * self.j[0]],
                ]
            }
        }
    }

    /// Total offset length along the member (for validation).
    pub fn lengths(&self, pi: [f64; 3], pj: [f64; 3]) -> (f64, f64) {
        let [a, b] = self.global_vectors(pi, pj);
        (a[0].hypot(a[1]).hypot(a[2]), b[0].hypot(b[1]).hypot(b[2]))
    }
}

/// Civil NX *Node Local Axis* (angle type): rotations about global X, Y, Z
/// (degrees, applied in that order).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeAxes {
    pub node: u32,
    /// `[αX, αY, αZ]` in degrees.
    pub angles_deg: [f64; 3],
}

impl NodeAxes {
    /// Rows = local x, y, z axes in global coordinates.
    pub fn matrix(&self) -> [[f64; 3]; 3] {
        let [a, b, c] = self.angles_deg.map(f64::to_radians);
        let rx = [
            [1.0, 0.0, 0.0],
            [0.0, a.cos(), -a.sin()],
            [0.0, a.sin(), a.cos()],
        ];
        let ry = [
            [b.cos(), 0.0, b.sin()],
            [0.0, 1.0, 0.0],
            [-b.sin(), 0.0, b.cos()],
        ];
        let rz = [
            [c.cos(), -c.sin(), 0.0],
            [c.sin(), c.cos(), 0.0],
            [0.0, 0.0, 1.0],
        ];
        let mul = |p: [[f64; 3]; 3], q: [[f64; 3]; 3]| {
            let mut o = [[0.0; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    o[i][j] = (0..3).map(|k| p[i][k] * q[k][j]).sum();
                }
            }
            o
        };
        // Rotation of the axes: columns of Rz·Ry·Rx are the local axes.
        let r = mul(rz, mul(ry, rx));
        [
            [r[0][0], r[1][0], r[2][0]],
            [r[0][1], r[1][1], r[2][1]],
            [r[0][2], r[1][2], r[2][2]],
        ]
    }
}

/// All P4 boundary data of a model.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct BoundaryData {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub point_springs: Vec<PointSpring>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub general_springs: Vec<GeneralSpring>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub elastic_links: Vec<ElasticLink>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rigid_links: Vec<RigidLink>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub end_offsets: Vec<EndOffset>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub node_axes: Vec<NodeAxes>,
    /// F3 seismic isolation / damping devices (partial).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub seismic_devices: Vec<SeismicDevice>,
}

impl BoundaryData {
    pub fn is_empty(&self) -> bool {
        self == &BoundaryData::default()
    }

    /// Next free elastic-link number (Civil NX numbers from 1).
    pub fn next_link_id(&self) -> u32 {
        self.elastic_links.iter().map(|l| l.id).max().unwrap_or(0) + 1
    }

    /// Drop everything that references node `n`.
    pub fn remove_node(&mut self, n: u32) {
        self.point_springs.retain(|s| s.node != n);
        self.general_springs.retain(|s| s.node != n);
        self.elastic_links
            .retain(|l| l.node_i != n && l.node_j != n);
        for r in &mut self.rigid_links {
            r.slaves.retain(|s| *s != n);
        }
        self.rigid_links
            .retain(|r| r.master != n && !r.slaves.is_empty());
        self.node_axes.retain(|a| a.node != n);
        self.seismic_devices
            .retain(|d| d.node_i != n && d.node_j != n);
    }

    /// Drop everything that references member `m`.
    pub fn remove_member(&mut self, m: u32) {
        self.end_offsets.retain(|o| o.member != m);
    }

    /// Validate values and references (`nodes` / `members` are the ids
    /// that exist).
    pub fn validate(&self, nodes: &[u32], members: &[u32]) -> Result<(), String> {
        let node = |n: u32| {
            if nodes.contains(&n) {
                Ok(())
            } else {
                Err(trf!("node {n} does not exist", "节点 {n} 不存在"))
            }
        };
        let fin = |v: &[f64], what: &str| {
            if v.iter().all(|x| x.is_finite() && *x >= 0.0) {
                Ok(())
            } else {
                Err(trf!(
                    "{what}: stiffnesses must be finite and ≥ 0",
                    "{what}：刚度必须为有限值且 ≥ 0"
                ))
            }
        };
        for s in &self.point_springs {
            node(s.node)?;
            fin(&s.k, "point spring")?;
        }
        for s in &self.general_springs {
            node(s.node)?;
            for a in 0..6 {
                if s.k[a][a] < 0.0 {
                    return Err("general spring: diagonal must be ≥ 0".into());
                }
                for b in 0..6 {
                    if !s.k[a][b].is_finite()
                        || (s.k[a][b] - s.k[b][a]).abs() > 1e-9 * (s.k[a][b].abs() + 1.0)
                    {
                        return Err("general spring matrix must be finite and symmetric".into());
                    }
                }
            }
        }
        let mut ids = std::collections::HashSet::new();
        for l in &self.elastic_links {
            node(l.node_i)?;
            node(l.node_j)?;
            if l.node_i == l.node_j {
                return Err(trf!(
                    "elastic link {}: i and j must differ",
                    "弹性连接 {}：i 端和 j 端节点必须不同",
                    l.id
                ));
            }
            if !ids.insert(l.id) {
                return Err(trf!(
                    "duplicate elastic link number {}",
                    "弹性连接编号 {} 重复",
                    l.id
                ));
            }
            fin(&l.k, "elastic link")?;
        }
        for r in &self.rigid_links {
            node(r.master)?;
            if r.slaves.is_empty() {
                return Err(trf!(
                    "rigid link at master {} has no slave",
                    "主节点 {} 处的刚性连接没有从属节点",
                    r.master
                ));
            }
            for &s in &r.slaves {
                node(s)?;
                if s == r.master {
                    return Err("rigid link slave equals master".into());
                }
            }
        }
        for o in &self.end_offsets {
            if !members.contains(&o.member) {
                return Err(trf!(
                    "element {} does not exist",
                    "单元 {} 不存在",
                    o.member
                ));
            }
            if o.i.iter().chain(&o.j).any(|v| !v.is_finite()) {
                return Err("end offsets must be finite".into());
            }
            if o.coord == OffsetCoord::Element && (o.i[0] < 0.0 || o.j[0] < 0.0) {
                return Err("element-axis end offsets must be ≥ 0".into());
            }
        }
        let mut dev_ids = std::collections::HashSet::new();
        for d in &self.seismic_devices {
            node(d.node_i)?;
            node(d.node_j)?;
            if d.node_i == d.node_j {
                return Err(trf!(
                    "seismic device {}: i and j must differ",
                    "减隔震装置 {}：i 端和 j 端节点必须不同",
                    d.id
                ));
            }
            if !dev_ids.insert(d.id) {
                return Err(trf!(
                    "duplicate seismic device number {}",
                    "减隔震装置编号 {} 重复",
                    d.id
                ));
            }
            fin(
                &[
                    d.k1,
                    d.k2,
                    d.qd,
                    d.dy,
                    d.radius,
                    d.mu,
                    d.weight,
                    d.c_damp,
                    d.alpha_exp,
                    d.f_max,
                    d.k_vertical,
                    d.rot_factor,
                    d.design_disp,
                    d.design_vel,
                ],
                "seismic device",
            )?;
        }
        for a in &self.node_axes {
            node(a.node)?;
            if a.angles_deg.iter().any(|v| !v.is_finite()) {
                return Err("node axis angles must be finite".into());
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn node_axes_matrix_is_orthonormal_and_rotates_about_z() {
        let a = NodeAxes {
            node: 1,
            angles_deg: [0.0, 0.0, 90.0],
        };
        let r = a.matrix();
        let close = |x: f64, y: f64| (x - y).abs() < 1e-12;
        assert!(close(r[0][1], 1.0) && close(r[1][0], -1.0) && close(r[2][2], 1.0));
        let b = NodeAxes {
            node: 1,
            angles_deg: [30.0, -20.0, 45.0],
        }
        .matrix();
        for i in 0..3 {
            for j in 0..3 {
                let d: f64 = (0..3).map(|k| b[i][k] * b[j][k]).sum();
                assert!(close(d, if i == j { 1.0 } else { 0.0 }));
            }
        }
    }

    #[test]
    fn element_offsets_follow_the_axis() {
        let o = EndOffset {
            member: 1,
            coord: OffsetCoord::Element,
            i: [0.5, 0.0, 0.0],
            j: [0.25, 0.0, 0.0],
        };
        let [a, b] = o.global_vectors([0.0, 0.0, 0.0], [0.0, 4.0, 0.0]);
        assert_eq!(a, [0.0, 0.5, 0.0]);
        assert_eq!(b, [0.0, -0.25, 0.0]);
    }

    #[test]
    fn remove_node_cleans_references() {
        let mut d = BoundaryData {
            point_springs: vec![PointSpring {
                node: 1,
                k: [1.0; 6],
                kind: SpringKind::Linear,
            }],
            rigid_links: vec![RigidLink {
                master: 2,
                slaves: vec![1, 3],
                dofs: [true; 6],
            }],
            elastic_links: vec![ElasticLink {
                id: 1,
                node_i: 1,
                node_j: 4,
                k: [1.0; 6],
                ref_vec: default_ref(),
                kind: SpringKind::Linear,
            }],
            ..Default::default()
        };
        d.remove_node(1);
        assert!(d.point_springs.is_empty() && d.elastic_links.is_empty());
        assert_eq!(d.rigid_links[0].slaves, vec![3]);
        assert!(d.validate(&[2, 3], &[]).is_ok());
        assert!(BoundaryData::default().is_empty());
    }
}
