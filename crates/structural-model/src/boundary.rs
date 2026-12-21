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

/// Direction restriction of a spring / link (Civil NX *Type*).  Manual
/// point / general springs and elastic links: `CompressionOnly` /
/// `TensionOnly` are stored and shown but analysed as linear (flagged
/// in the UI; generic one-sided iteration is B2).  Generated surface
/// springs (B1a) are the exception: their one-sided kind is iterated
/// for real in the linear static cases (see
/// [`crate::surface_spring`]).  Generated soil springs (B1b) default
/// to `Linear` (soil on both sides of the pile); a one-sided kind
/// there is likewise stored but analysed as linear (B2).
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
    /// B1a: one-sided type (older files default to Linear).  Manual
    /// general springs are still analysed as linear (B2); the field
    /// exists so inclined surface springs keep their kind through
    /// the general-spring assembly path.
    #[serde(default)]
    pub kind: SpringKind,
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

/// Direction of a surface (face) spring definition (B1a, Civil NX
/// *Surface Spring Supports*).  The unit vector `n` always points
/// **from the soil into the structure**: penetration is `δ = −n·u`,
/// a compression-only spring is active iff `n·u < 0`, and the soil
/// pressure (compression positive) is `p = −k_s·(n·u)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SurfaceSpringDirection {
    /// `n = +Z` (raft on soil below; `flip` gives `n = −Z`).
    #[default]
    GlobalZ,
    /// `n` = plate local +z from the node winding (`flip` reverses
    /// it).  The winding therefore pins the soil side: for a
    /// retaining wall wound with local +z towards the retained soil,
    /// set `flip` so `n` points from the soil into the wall.
    PlateNormal,
}

impl SurfaceSpringDirection {
    pub const ALL: [SurfaceSpringDirection; 2] = [
        SurfaceSpringDirection::GlobalZ,
        SurfaceSpringDirection::PlateNormal,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            SurfaceSpringDirection::GlobalZ => "Global Z",
            SurfaceSpringDirection::PlateNormal => "Plate normal (local +z)",
        }
    }
}

/// Default subgrade modulus `k_s` of a new surface-spring definition
/// (N/m³; the "general soil" preset tier — partial/secondary, see
/// [`crate::surface_spring::KS_PRESETS`]).
pub const DEFAULT_KS: f64 = 2.0e7;

/// Civil NX *Surface Spring Supports* (B1a): a Winkler face spring on
/// a set of plates.  Expansion (per definition / plate / node, at
/// assembly time) gives a rank-1 normal spring `k_i = k_s·A_i` with
/// `A_i = ∫N_i dA` the lumped nodal area — see
/// [`crate::surface_spring`].  Tangential (friction) springs are not
/// generated (partial, labelled in the UI).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SurfaceSpringDef {
    pub id: u32,
    pub name: String,
    /// Plate ids carrying the spring.  A plate may belong to at most
    /// one definition (overlap is hard-rejected in validation).
    pub plates: Vec<u32>,
    /// Subgrade modulus `k_s` (N/m³), GUI-editable.
    pub ks: f64,
    pub direction: SurfaceSpringDirection,
    /// Reverse `n` (soil on the other side).
    pub flip: bool,
    /// Default compression-only: foundation contact cannot pull.
    pub kind: SpringKind,
}

impl Default for SurfaceSpringDef {
    fn default() -> Self {
        SurfaceSpringDef {
            id: 0,
            name: String::new(),
            plates: Vec::new(),
            ks: DEFAULT_KS,
            direction: SurfaceSpringDirection::GlobalZ,
            flip: false,
            kind: SpringKind::CompressionOnly,
        }
    }
}

/// B1a compression-only iteration control for generated surface
/// springs (GUI-editable, stored with the project).  Default **on**:
/// a foundation spring that pulls is the misleading case, so the
/// one-sided behaviour is the default whenever face springs exist;
/// models without face springs are unaffected.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SurfaceSpringControl {
    /// Iterate the one-sided generated springs per load case.
    pub enabled: bool,
    /// Iteration cap per load case.
    pub max_iterations: usize,
    /// Relative displacement-change tolerance (secondary acceptance
    /// when the active set oscillates within the band, see
    /// `app_state::compute_analysis`).
    pub tolerance: f64,
    /// Stiffness factor kept by a lifted spring.
    pub slack_factor: f64,
    /// Hysteresis band on `n·u` (m): an active spring lifts only
    /// above `+band`, a lifted one re-engages only below `−band`.
    pub disp_band: f64,
}

impl Default for SurfaceSpringControl {
    fn default() -> Self {
        SurfaceSpringControl {
            enabled: true,
            max_iterations: 20,
            tolerance: 1e-6,
            slack_factor: 1e-6,
            disp_band: 1e-9,
        }
    }
}

impl SurfaceSpringControl {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(1..=1000).contains(&self.max_iterations) {
            return Err(trf!(
                "surface spring control: 1–1000 iterations per load case",
                "面弹簧控制：每工况迭代次数须为 1–1000"
            ));
        }
        if !(self.tolerance.is_finite() && self.tolerance > 0.0) {
            return Err(trf!(
                "surface spring control: tolerance must be > 0",
                "面弹簧控制：容差必须 > 0"
            ));
        }
        if !(self.slack_factor.is_finite() && self.slack_factor > 0.0 && self.slack_factor < 1.0) {
            return Err(trf!(
                "surface spring control: slack stiffness factor must be in (0, 1)",
                "面弹簧控制：脱开刚度系数必须在 (0, 1) 内"
            ));
        }
        if !(self.disp_band.is_finite() && self.disp_band >= 0.0) {
            return Err(trf!(
                "surface spring control: displacement band must be ≥ 0",
                "面弹簧控制：位移容差带必须 ≥ 0"
            ));
        }
        Ok(())
    }
}

/// Default m coefficient of a new soil-spring definition (N/m⁴;
/// the "general soil" preset tier — partial/secondary, see
/// [`crate::soil_spring::M_PRESETS`]).
pub const DEFAULT_M: f64 = 1.0e7;

/// Default calculated pile width `b0` of a new soil-spring
/// definition (m, both horizontal directions).
pub const DEFAULT_B0: f64 = 1.0;

/// Civil NX *Soil Spring* (B1b): pile soil springs by the m-method.
/// A definition names a set of pile members (one or more connected
/// chains — a pile group may share one definition); at assembly
/// every pile node below `ground_z` gets horizontal springs
/// `Kx = kh·b0x·L`, `Ky = kh·b0y·L` with `kh = m·z`
/// (`z = ground_z − node_z` the depth, `L` the tributary length
/// along the chain) — see [`crate::soil_spring`].  The springs act
/// in the **global** X/Y directions (pile-side soil on both sides,
/// hence `Linear` by default); vertical pile-tip / shaft springs
/// stay manual point springs (partial, labelled in the UI).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SoilSpringDef {
    pub id: u32,
    pub name: String,
    /// Pile member ids.  A member may belong to at most one
    /// definition (overlap is hard-rejected in validation).
    pub members: Vec<u32>,
    /// m coefficient (N/m⁴), GUI-editable: `kh = m·z`.
    pub m: f64,
    /// Calculated pile width for the global-X springs (m).
    pub b0_x: f64,
    /// Calculated pile width for the global-Y springs (m).
    pub b0_y: f64,
    /// Width conversion factor applied to both `b0` values
    /// (GUI-editable partial coefficient, default 1.0: no
    /// code conversion is baked in).
    pub b0_factor: f64,
    /// Ground-surface elevation (m, global Z); nodes at or above
    /// it get no spring (free length of a high pile cap).
    pub ground_z: f64,
    /// Default Linear (soil on both sides of the pile).  A
    /// one-sided kind is stored but analysed as linear (generic
    /// one-sided iteration is B2), flagged in the UI.
    pub kind: SpringKind,
}

impl Default for SoilSpringDef {
    fn default() -> Self {
        SoilSpringDef {
            id: 0,
            name: String::new(),
            members: Vec::new(),
            m: DEFAULT_M,
            b0_x: DEFAULT_B0,
            b0_y: DEFAULT_B0,
            b0_factor: 1.0,
            ground_z: 0.0,
            kind: SpringKind::Linear,
        }
    }
}

impl SoilSpringDef {
    /// Effective calculated widths `(b0x, b0y)` after the factor.
    pub fn b0_eff(&self) -> (f64, f64) {
        (self.b0_x * self.b0_factor, self.b0_y * self.b0_factor)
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
    /// B1a surface (face) spring definitions.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub surface_springs: Vec<SurfaceSpringDef>,
    /// Next surface-spring definition number (never reused).
    #[serde(default, skip_serializing_if = "is_zero_u32")]
    pub next_surface_spring_id: u32,
    /// B1a one-sided iteration control (default on).
    #[serde(default, skip_serializing_if = "SurfaceSpringControl::is_default")]
    pub surface_spring_control: SurfaceSpringControl,
    /// B1b soil-spring (m-method) definitions.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub soil_springs: Vec<SoilSpringDef>,
    /// Next soil-spring definition number (never reused).
    #[serde(default, skip_serializing_if = "is_zero_u32")]
    pub next_soil_spring_id: u32,
}

fn is_zero_u32(v: &u32) -> bool {
    *v == 0
}

impl BoundaryData {
    pub fn is_empty(&self) -> bool {
        self == &BoundaryData::default()
    }

    /// Next free elastic-link number (Civil NX numbers from 1).
    pub fn next_link_id(&self) -> u32 {
        self.elastic_links.iter().map(|l| l.id).max().unwrap_or(0) + 1
    }

    /// Allocate a surface-spring definition number (never reused,
    /// even after the highest-numbered definition is deleted).
    pub fn alloc_surface_spring_id(&mut self) -> u32 {
        let id = self
            .next_surface_spring_id
            .max(self.surface_springs.iter().map(|d| d.id).max().unwrap_or(0) + 1)
            .max(1);
        self.next_surface_spring_id = id + 1;
        id
    }

    /// Drop plates `ids` from every surface-spring definition;
    /// definitions left empty are removed (B1a reference upkeep).
    pub fn remove_plates(&mut self, ids: &[u32]) {
        if ids.is_empty() || self.surface_springs.is_empty() {
            return;
        }
        for d in &mut self.surface_springs {
            d.plates.retain(|p| !ids.contains(p));
        }
        self.surface_springs.retain(|d| !d.plates.is_empty());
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

    /// Allocate a soil-spring definition number (never reused).
    pub fn alloc_soil_spring_id(&mut self) -> u32 {
        let id = self
            .next_soil_spring_id
            .max(self.soil_springs.iter().map(|d| d.id).max().unwrap_or(0) + 1)
            .max(1);
        self.next_soil_spring_id = id + 1;
        id
    }

    /// Drop members `ids` from every soil-spring definition;
    /// definitions left empty are removed (B1b reference upkeep).
    pub fn remove_soil_members(&mut self, ids: &[u32]) {
        if ids.is_empty() || self.soil_springs.is_empty() {
            return;
        }
        for d in &mut self.soil_springs {
            d.members.retain(|m| !ids.contains(m));
        }
        self.soil_springs.retain(|d| !d.members.is_empty());
    }

    /// Drop everything that references member `m`.
    pub fn remove_member(&mut self, m: u32) {
        self.end_offsets.retain(|o| o.member != m);
        self.remove_soil_members(&[m]);
    }

    /// Validate values and references (`nodes` / `members` / `plates`
    /// are the ids that exist).
    pub fn validate(&self, nodes: &[u32], members: &[u32], plates: &[u32]) -> Result<(), String> {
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
        // B1a surface springs: references exist, ks > 0, and a plate
        // belongs to at most one definition (double subgrade stiffness
        // on one plate is almost certainly a mistake — hard reject).
        self.surface_spring_control.validate()?;
        let mut def_ids = std::collections::HashSet::new();
        let mut claimed: std::collections::HashMap<u32, u32> = std::collections::HashMap::new();
        for d in &self.surface_springs {
            if d.id == 0 || !def_ids.insert(d.id) {
                return Err(trf!(
                    "duplicate or zero surface spring number {}",
                    "面弹簧编号 {} 重复或为零",
                    d.id
                ));
            }
            if self.next_surface_spring_id != 0 && d.id >= self.next_surface_spring_id {
                return Err(trf!(
                    "surface spring {}: number not below the next free number",
                    "面弹簧 {}：编号不小于下一个可用编号",
                    d.id
                ));
            }
            if !(d.ks.is_finite() && d.ks > 0.0) {
                return Err(trf!(
                    "surface spring {}: subgrade modulus ks must be > 0",
                    "面弹簧 {}：基床系数 ks 必须 > 0",
                    d.id
                ));
            }
            if d.plates.is_empty() {
                return Err(trf!(
                    "surface spring {} has no plates",
                    "面弹簧 {} 没有板单元",
                    d.id
                ));
            }
            for &p in &d.plates {
                if !plates.contains(&p) {
                    return Err(trf!(
                        "surface spring {}: plate {} does not exist",
                        "面弹簧 {}：板单元 {} 不存在",
                        d.id,
                        p
                    ));
                }
                if let Some(&other) = claimed.get(&p) {
                    return Err(trf!(
                        "plate {} is in both surface spring {} and {} — a plate carries one face spring (delete it from one definition)",
                        "板单元 {} 同时属于面弹簧 {} 和 {}——一块板只能属于一个面弹簧定义（请从其中一个定义中移除）",
                        p,
                        other,
                        d.id
                    ));
                }
                claimed.insert(p, d.id);
            }
        }
        // B1b soil springs (m-method): references exist, m / b0 /
        // factor > 0, ground_z finite, and a member belongs to at
        // most one definition (double soil stiffness on one pile
        // segment is almost certainly a mistake — hard reject).
        let mut soil_ids = std::collections::HashSet::new();
        let mut claimed_m: std::collections::HashMap<u32, u32> = std::collections::HashMap::new();
        for d in &self.soil_springs {
            if d.id == 0 || !soil_ids.insert(d.id) {
                return Err(trf!(
                    "duplicate or zero soil spring number {}",
                    "土弹簧编号 {} 重复或为零",
                    d.id
                ));
            }
            if self.next_soil_spring_id != 0 && d.id >= self.next_soil_spring_id {
                return Err(trf!(
                    "soil spring {}: number not below the next free number",
                    "土弹簧 {}：编号不小于下一个可用编号",
                    d.id
                ));
            }
            if !(d.m.is_finite() && d.m > 0.0) {
                return Err(trf!(
                    "soil spring {}: m coefficient must be > 0",
                    "土弹簧 {}：m 系数必须 > 0",
                    d.id
                ));
            }
            if !(d.b0_x.is_finite() && d.b0_x > 0.0 && d.b0_y.is_finite() && d.b0_y > 0.0) {
                return Err(trf!(
                    "soil spring {}: calculated width b0 must be > 0",
                    "土弹簧 {}：计算宽度 b0 必须 > 0",
                    d.id
                ));
            }
            if !(d.b0_factor.is_finite() && d.b0_factor > 0.0) {
                return Err(trf!(
                    "soil spring {}: b0 factor must be > 0",
                    "土弹簧 {}：b0 系数必须 > 0",
                    d.id
                ));
            }
            if !d.ground_z.is_finite() {
                return Err(trf!(
                    "soil spring {}: ground elevation must be finite",
                    "土弹簧 {}：地面标高必须为有限值",
                    d.id
                ));
            }
            if d.members.is_empty() {
                return Err(trf!(
                    "soil spring {} has no elements",
                    "土弹簧 {} 没有单元",
                    d.id
                ));
            }
            for &mm in &d.members {
                if !members.contains(&mm) {
                    return Err(trf!(
                        "soil spring {}: element {} does not exist",
                        "土弹簧 {}：单元 {} 不存在",
                        d.id,
                        mm
                    ));
                }
                if let Some(&other) = claimed_m.get(&mm) {
                    return Err(trf!(
                        "element {} is in both soil spring {} and {} — an element carries one soil-spring definition (delete it from one definition)",
                        "单元 {} 同时属于土弹簧 {} 和 {}——一个单元只能属于一个土弹簧定义（请从其中一个定义中移除）",
                        mm,
                        other,
                        d.id
                    ));
                }
                claimed_m.insert(mm, d.id);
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
        assert!(d.validate(&[2, 3], &[], &[]).is_ok());
        assert!(BoundaryData::default().is_empty());
    }
}
