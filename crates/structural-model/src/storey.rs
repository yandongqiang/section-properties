//! Roadmap round 3: **storey / grid system + load completion**.
//!
//! Civil NX counterparts: *Define Grid* (View), *Define Floor Load Type /
//! Assign Floor Loads*, *Define Plane Load Type / Assign Plane Loads*,
//! *Hydrostatic Pressure*, *Define Pressure Load Type* (Load), *Bill of
//! Material* (Project) — plus storey data feeding the GB 50011 drift /
//! shear-weight checks, group temperature and settlement-group loads.
//!
//! Everything is plain data in [`StoreyData`], nested in
//! [`crate::loads::LoadsData`] so it persists additively in the project
//! file (absent field = empty, older files open unchanged) and every GUI
//! edit is one undo step through the caller's snapshot.  Units are SI.
//!
//! Conventions (GUI choices, labelled partial where Civil NX behaviour
//! could not be verified):
//! * A storey has a **base elevation** and a **height**; its floor level
//!   is `elevation + height`.  Nodes belong to the storey whose
//!   `[elevation, elevation + height)` band contains their z (top floor
//!   nodes belong to the top storey), unless a manual override says
//!   otherwise.  Members belong to the band of their midpoint, likewise
//!   overridable.
//! * A rigid-diaphragm storey couples its floor-level nodes in-plane
//!   (UX, UY, RZ) through exact rigid links at solve time — the master
//!   is the floor node nearest the centroid.  Vertical / out-of-plane
//!   behaviour stays flexible (partial: no diaphragm mass lumping, no
//!   semi-rigid option).
//! * Floor-load distribution to beams uses 45° tributary / yield-line
//!   geometry (partial estimate); the total load is conserved exactly.
//! * Plane / hydrostatic / earth pressures are lumped to plate nodes by
//!   tributary area (`p(node) · A / n`); the resultant of a linear
//!   pressure field is exact, its line of action is approximate
//!   (partial).
//! * Floor-load use-category values and earth-pressure coefficients are
//!   editable GUI defaults, **not** verified code values (partial).

use nx_i18n::trf;
use serde::{Deserialize, Serialize};

use crate::edit_model::{EditModel, MemberId, NodeId};
use crate::properties::MaterialType;

/// One storey (floor) of the building.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StoreyDef {
    pub id: u32,
    pub name: String,
    /// Base elevation (m).
    pub elevation: f64,
    /// Storey height (m); floor level = elevation + height.
    pub height: f64,
    /// Rigid in-plane diaphragm at the floor level.
    #[serde(default)]
    pub rigid_diaphragm: bool,
}

impl StoreyDef {
    pub fn floor_z(&self) -> f64 {
        self.elevation + self.height
    }
}

/// Grid-line family: `X` = line `x = position` running along Y,
/// `Y` = line `y = position` running along X, `Radial` = ray from the
/// origin at `position` degrees (partial: snap only, no arc grids).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum GridKind {
    #[default]
    X,
    Y,
    Radial,
}

impl GridKind {
    pub const ALL: [GridKind; 3] = [GridKind::X, GridKind::Y, GridKind::Radial];
    pub const fn label(self) -> &'static str {
        match self {
            GridKind::X => "X grid (x = const)",
            GridKind::Y => "Y grid (y = const)",
            GridKind::Radial => "Radial grid (angle)",
        }
    }
}

/// One named grid line (Civil NX *Define Grid*).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GridLine {
    pub id: u32,
    pub label: String,
    #[serde(default)]
    pub kind: GridKind,
    /// Coordinate (m) for X/Y grids, angle (deg) for radial grids.
    pub position: f64,
}

/// How a floor panel's area load reaches the supporting beams.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FloorDistribution {
    /// 45° tributary areas (triangular / trapezoidal edge loads).
    #[default]
    Tributary,
    /// One-way: spans in X, carried by the Y-running edge beams.
    OneWayX,
    /// One-way: spans in Y, carried by the X-running edge beams.
    OneWayY,
    /// Two-way yield-line estimate (45° pattern, editable factor,
    /// renormalised so the total load is conserved; partial).
    TwoWayYield,
    /// Pressure on the plates inside the panel (nodal lumping).
    PlatePressure,
}

impl FloorDistribution {
    pub const ALL: [FloorDistribution; 5] = [
        FloorDistribution::Tributary,
        FloorDistribution::OneWayX,
        FloorDistribution::OneWayY,
        FloorDistribution::TwoWayYield,
        FloorDistribution::PlatePressure,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            FloorDistribution::Tributary => "Tributary (45°)",
            FloorDistribution::OneWayX => "One-way (span X)",
            FloorDistribution::OneWayY => "One-way (span Y)",
            FloorDistribution::TwoWayYield => "Two-way yield-line (partial)",
            FloorDistribution::PlatePressure => "Plate pressure",
        }
    }
}

/// Which part of a floor load an assignment applies (pattern loading
/// splits dead and live parts across generated cases).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FloorPart {
    #[default]
    Both,
    DeadOnly,
    LiveOnly,
}

impl FloorPart {
    pub const ALL: [FloorPart; 3] = [FloorPart::Both, FloorPart::DeadOnly, FloorPart::LiveOnly];
    pub const fn label(self) -> &'static str {
        match self {
            FloorPart::Both => "Dead + live",
            FloorPart::DeadOnly => "Dead only",
            FloorPart::LiveOnly => "Live only",
        }
    }
}

/// Civil NX *Define Floor Load Type*: dead / live area loads (Pa).
/// Use-category presets are editable GUI defaults (partial — check
/// against the governing load code before design use).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FloorLoadType {
    pub id: u32,
    pub name: String,
    pub use_category: String,
    /// Dead (finishing) area load, Pa (positive = downward).
    pub dead: f64,
    /// Live area load, Pa (positive = downward).
    pub live: f64,
}

impl FloorLoadType {
    /// Editable use-category presets (partial GUI defaults).
    pub fn presets() -> Vec<FloorLoadType> {
        let rows = [
            ("Office", "Office", 1500.0, 2000.0),
            ("Residential", "Residential", 1500.0, 2000.0),
            ("Corridor", "Corridor / stairs", 1500.0, 3500.0),
            ("Retail", "Retail", 1500.0, 3500.0),
            ("Parking", "Parking", 1000.0, 4000.0),
            ("Roof (inaccessible)", "Roof", 1000.0, 500.0),
            ("Roof (accessible)", "Roof", 1500.0, 2000.0),
        ];
        rows.into_iter()
            .enumerate()
            .map(|(i, (name, cat, dead, live))| FloorLoadType {
                id: i as u32 + 1,
                name: name.into(),
                use_category: cat.into(),
                dead,
                live,
            })
            .collect()
    }
}

/// Civil NX *Assign Floor Loads*: one rectangular panel at floor level.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FloorLoadAssign {
    pub id: u32,
    pub type_id: u32,
    /// Storey the panel belongs to (its floor level sets `z` when the
    /// GUI assigns it; `None` = free panel).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub storey: Option<u32>,
    /// Panel rectangle `[x1, y1, x2, y2]` (m, x1 < x2, y1 < y2).
    pub rect: [f64; 4],
    /// Floor elevation (m).
    pub z: f64,
    #[serde(default)]
    pub distribution: FloorDistribution,
    /// Load case receiving the dead part.
    pub dead_case: u32,
    /// Load case receiving the live part.
    pub live_case: u32,
    #[serde(default)]
    pub part: FloorPart,
}

/// Plane-load family (Civil NX *Define Plane Load Type* / *Hydrostatic
/// Pressure* / earth pressure).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PlaneKind {
    #[default]
    Uniform,
    /// Linear between `p0` at `coord0` and `p1` at `coord1` along `axis`.
    Trapezoidal,
    /// `p = ρ·g·max(0, surface_z − z)`.
    Hydrostatic,
    /// `p = Ka·(γ·max(0, surface_z − z) + surcharge)` (partial).
    Earth,
}

impl PlaneKind {
    pub const ALL: [PlaneKind; 4] = [
        PlaneKind::Uniform,
        PlaneKind::Trapezoidal,
        PlaneKind::Hydrostatic,
        PlaneKind::Earth,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            PlaneKind::Uniform => "Uniform pressure",
            PlaneKind::Trapezoidal => "Trapezoidal pressure",
            PlaneKind::Hydrostatic => "Hydrostatic pressure",
            PlaneKind::Earth => "Earth pressure (partial)",
        }
    }
}

/// One plane / pressure load on a set of plates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlaneLoad {
    pub id: u32,
    pub name: String,
    pub case: u32,
    pub plates: Vec<u32>,
    #[serde(default)]
    pub kind: PlaneKind,
    /// Load direction (unit vector, global).  Pressure acts along it.
    pub dir: [f64; 3],
    /// Uniform pressure / trapezoidal start pressure (Pa).
    pub p0: f64,
    /// Trapezoidal end pressure (Pa).
    #[serde(default)]
    pub p1: f64,
    /// Trapezoidal variation axis (0 = X, 1 = Y, 2 = Z).
    #[serde(default)]
    pub axis: u8,
    #[serde(default)]
    pub coord0: f64,
    #[serde(default)]
    pub coord1: f64,
    /// Water surface / ground surface elevation (m).
    #[serde(default)]
    pub surface_z: f64,
    /// Fluid density (kg/m³, hydrostatic; default water 1000).
    #[serde(default = "default_rho")]
    pub rho: f64,
    /// Active earth-pressure coefficient Ka (editable, partial).
    #[serde(default = "default_ka")]
    pub ka: f64,
    /// Soil unit weight γ (N/m³, editable, partial).
    #[serde(default = "default_gamma")]
    pub gamma: f64,
    /// Surface surcharge (Pa, earth pressure).
    #[serde(default)]
    pub surcharge: f64,
}

fn default_rho() -> f64 {
    1000.0
}
fn default_ka() -> f64 {
    0.33
}
fn default_gamma() -> f64 {
    18000.0
}

impl PlaneLoad {
    pub fn new(id: u32, case: u32) -> Self {
        PlaneLoad {
            id,
            name: format!("PL{id}"),
            case,
            plates: Vec::new(),
            kind: PlaneKind::Uniform,
            dir: [0.0, 0.0, -1.0],
            p0: 1000.0,
            p1: 1000.0,
            axis: 2,
            coord0: 0.0,
            coord1: 1.0,
            surface_z: 0.0,
            rho: default_rho(),
            ka: default_ka(),
            gamma: default_gamma(),
            surcharge: 0.0,
        }
    }

    /// Pressure (Pa) at a global point.
    pub fn pressure_at(&self, p: [f64; 3]) -> f64 {
        match self.kind {
            PlaneKind::Uniform => self.p0,
            PlaneKind::Trapezoidal => {
                let c = p[(self.axis.min(2)) as usize];
                let span = self.coord1 - self.coord0;
                let t = if span.abs() < 1e-12 {
                    0.0
                } else {
                    ((c - self.coord0) / span).clamp(0.0, 1.0)
                };
                self.p0 + t * (self.p1 - self.p0)
            }
            PlaneKind::Hydrostatic => {
                self.rho * crate::edit_model::GRAVITY * (self.surface_z - p[2]).max(0.0)
            }
            PlaneKind::Earth => {
                self.ka * (self.gamma * (self.surface_z - p[2]).max(0.0) + self.surcharge)
            }
        }
    }

    /// Unit load direction (falls back to −Z for a zero vector).
    pub fn unit_dir(&self) -> [f64; 3] {
        let n = self.dir[0].hypot(self.dir[1]).hypot(self.dir[2]);
        if n < 1e-12 {
            [0.0, 0.0, -1.0]
        } else {
            self.dir.map(|c| c / n)
        }
    }
}

/// Group temperature load: uniform ΔT plus a through-depth gradient
/// (local z) applied to a member set in one load case.  Expands to the
/// existing element-temperature / gradient solver path.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TempGroup {
    pub id: u32,
    pub name: String,
    pub case: u32,
    pub members: Vec<u32>,
    /// Uniform temperature change ΔT (K).
    pub dt: f64,
    /// Gradient ΔT between +z and −z faces (K); 0 = none.
    #[serde(default)]
    pub dt_grad: f64,
    /// Section depth for the gradient (m).
    #[serde(default)]
    pub h: f64,
}

/// Settlement group: one specified-displacement pattern applied to a
/// node set in one load case (DOFs must be restrained, as for the
/// per-node specified displacements).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SettlementGroup {
    pub id: u32,
    pub name: String,
    pub case: u32,
    pub nodes: Vec<u32>,
    /// `[Dx, Dy, Dz, Rx, Ry, Rz]` (m, rad); `None` = not specified.
    pub disp: [Option<f64>; 6],
}

/// Bill-of-material coefficients (all GUI-editable, partial defaults).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BomParams {
    /// Steel density for weight take-off (kg/m³).
    pub steel_density: f64,
    /// Rebar density (kg/m³).
    pub rebar_density: f64,
    /// Tendon strand density (kg/m³).
    pub tendon_density: f64,
    /// Anchorage / lap extra length factor on rebar (≥ 1).
    pub rebar_lap_factor: f64,
    /// Stirrup / tie estimate as a fraction of longitudinal rebar mass.
    pub stirrup_ratio: f64,
    /// Waste / contingency factor on concrete volume (≥ 1).
    pub concrete_waste: f64,
    /// Waste factor on steel weight (≥ 1).
    pub steel_waste: f64,
    /// Assumed longitudinal rebar ratio for concrete members without
    /// design As (As = ratio · A_section, both faces combined).
    pub default_rebar_ratio: f64,
    /// Headed-stud unit weight (kg each).
    pub stud_weight: f64,
}

impl Default for BomParams {
    fn default() -> Self {
        BomParams {
            steel_density: 7850.0,
            rebar_density: 7850.0,
            tendon_density: 7850.0,
            rebar_lap_factor: 1.05,
            stirrup_ratio: 0.25,
            concrete_waste: 1.03,
            steel_waste: 1.02,
            default_rebar_ratio: 0.01,
            stud_weight: 0.6,
        }
    }
}

impl BomParams {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
}

/// All round-3 data of a model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StoreyData {
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub storeys: Vec<StoreyDef>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub grids: Vec<GridLine>,
    /// Manual node → storey overrides `(node, storey)`.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub node_storey: Vec<(u32, u32)>,
    /// Manual member → storey overrides `(member, storey)`.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub member_storey: Vec<(u32, u32)>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub floor_types: Vec<FloorLoadType>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub floor_loads: Vec<FloorLoadAssign>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub plane_loads: Vec<PlaneLoad>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub temp_groups: Vec<TempGroup>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub settlement_groups: Vec<SettlementGroup>,
    #[serde(skip_serializing_if = "BomParams::is_default")]
    pub bom: BomParams,
    /// Two-way yield-line peak factor (editable, partial; the pattern
    /// is renormalised so total load is conserved).
    #[serde(default = "default_one", skip_serializing_if = "is_one")]
    pub yield_factor: f64,
}

impl Default for StoreyData {
    fn default() -> Self {
        StoreyData {
            storeys: Vec::new(),
            grids: Vec::new(),
            node_storey: Vec::new(),
            member_storey: Vec::new(),
            floor_types: Vec::new(),
            floor_loads: Vec::new(),
            plane_loads: Vec::new(),
            temp_groups: Vec::new(),
            settlement_groups: Vec::new(),
            bom: BomParams::default(),
            yield_factor: 1.0,
        }
    }
}

fn default_one() -> f64 {
    1.0
}
fn is_one(v: &f64) -> bool {
    *v == 1.0
}

impl StoreyData {
    pub fn is_default(&self) -> bool {
        *self == StoreyData::default()
    }

    pub fn storey(&self, id: u32) -> Option<&StoreyDef> {
        self.storeys.iter().find(|s| s.id == id)
    }

    pub fn floor_type(&self, id: u32) -> Option<&FloorLoadType> {
        self.floor_types.iter().find(|t| t.id == id)
    }

    /// Storeys sorted by base elevation.
    pub fn sorted_storeys(&self) -> Vec<&StoreyDef> {
        let mut v: Vec<&StoreyDef> = self.storeys.iter().collect();
        v.sort_by(|a, b| {
            a.elevation
                .partial_cmp(&b.elevation)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        v
    }

    fn next_id(ids: impl Iterator<Item = u32>) -> u32 {
        ids.max().unwrap_or(0) + 1
    }
    pub fn next_storey_id(&self) -> u32 {
        Self::next_id(self.storeys.iter().map(|s| s.id))
    }
    pub fn next_grid_id(&self) -> u32 {
        Self::next_id(self.grids.iter().map(|g| g.id))
    }
    pub fn next_floor_type_id(&self) -> u32 {
        Self::next_id(self.floor_types.iter().map(|t| t.id))
    }
    pub fn next_floor_load_id(&self) -> u32 {
        Self::next_id(self.floor_loads.iter().map(|l| l.id))
    }
    pub fn next_plane_load_id(&self) -> u32 {
        Self::next_id(self.plane_loads.iter().map(|l| l.id))
    }
    pub fn next_temp_group_id(&self) -> u32 {
        Self::next_id(self.temp_groups.iter().map(|g| g.id))
    }
    pub fn next_settlement_group_id(&self) -> u32 {
        Self::next_id(self.settlement_groups.iter().map(|g| g.id))
    }

    /// Auto storey of a point at height `z`: the band containing it
    /// (top floor nodes belong to the top storey; points below the
    /// lowest base belong to the lowest storey, points above the top
    /// floor to the top storey).
    pub fn storey_at_z(&self, z: f64) -> Option<u32> {
        let sorted = self.sorted_storeys();
        let first = sorted.first()?;
        if z < first.elevation {
            return Some(first.id);
        }
        for s in &sorted {
            if z < s.floor_z() - 1e-9 {
                return Some(s.id);
            }
        }
        sorted.last().map(|s| s.id)
    }

    /// Storey of a node: manual override, else by elevation band.
    pub fn node_storey_of(&self, model: &EditModel, node: u32) -> Option<u32> {
        if let Some((_, s)) = self.node_storey.iter().find(|(n, _)| *n == node)
            && self.storey(*s).is_some()
        {
            return Some(*s);
        }
        let n = model.node(NodeId(node))?;
        self.storey_at_z(n.z)
    }

    /// Storey of a member: manual override, else by midpoint band.
    pub fn member_storey_of(&self, model: &EditModel, member: u32) -> Option<u32> {
        if let Some((_, s)) = self.member_storey.iter().find(|(m, _)| *m == member)
            && self.storey(*s).is_some()
        {
            return Some(*s);
        }
        let m = model.member(MemberId(member))?;
        let a = model.node(m.node_i)?;
        let b = model.node(m.node_j)?;
        // A horizontal member at a floor level belongs to the storey
        // below that floor (its beams), not the band above.
        if (a.z - b.z).abs() < 0.01
            && let Some(s) = self
                .storeys
                .iter()
                .find(|s| (s.floor_z() - a.z).abs() < 0.01)
        {
            return Some(s.id);
        }
        self.storey_at_z(0.5 * (a.z + b.z))
    }

    /// Nodes assigned to a storey (override or band).
    pub fn nodes_of_storey(&self, model: &EditModel, storey: u32) -> Vec<u32> {
        model
            .nodes()
            .iter()
            .filter(|n| self.node_storey_of(model, n.id.0) == Some(storey))
            .map(|n| n.id.0)
            .collect()
    }

    /// Members assigned to a storey (override or band).
    pub fn members_of_storey(&self, model: &EditModel, storey: u32) -> Vec<u32> {
        model
            .members()
            .iter()
            .filter(|m| self.member_storey_of(model, m.id.0) == Some(storey))
            .map(|m| m.id.0)
            .collect()
    }

    /// Storey of a plate: a horizontal plate at a floor level belongs
    /// to the storey below that floor (its slab), otherwise the band
    /// of its centroid.  Used by the M3 rule selector.
    pub fn plate_storey_of(&self, model: &EditModel, plate: u32) -> Option<u32> {
        let p = model.plates().plate(plate)?;
        let zs: Vec<f64> = p
            .nodes
            .iter()
            .filter_map(|n| model.node(NodeId(*n)).map(|n| n.z))
            .collect();
        if zs.is_empty() {
            return None;
        }
        let (lo, hi) = (
            zs.iter().copied().fold(f64::MAX, f64::min),
            zs.iter().copied().fold(f64::MIN, f64::max),
        );
        if hi - lo < 0.01
            && let Some(s) = self
                .storeys
                .iter()
                .find(|s| (s.floor_z() - lo).abs() < 0.01)
        {
            return Some(s.id);
        }
        self.storey_at_z(zs.iter().sum::<f64>() / zs.len() as f64)
    }

    /// Floor-level nodes of a storey (z at the floor level, or manually
    /// assigned to the storey) — the diaphragm / drift node set.
    pub fn floor_nodes(&self, model: &EditModel, storey: u32) -> Vec<u32> {
        let Some(s) = self.storey(storey) else {
            return Vec::new();
        };
        let fz = s.floor_z();
        model
            .nodes()
            .iter()
            .filter(|n| {
                (n.z - fz).abs() < 0.01
                    || self
                        .node_storey
                        .iter()
                        .any(|(nn, ss)| *nn == n.id.0 && *ss == storey)
            })
            .map(|n| n.id.0)
            .collect()
    }

    /// Drift levels for the seismic checks: `(level z, node indices in
    /// model order)` from the defined storeys — base of the lowest
    /// storey plus every floor level.  `None` when no storeys are
    /// defined (the caller falls back to elevation grouping).
    pub fn drift_levels(&self, model: &EditModel) -> Option<Vec<(f64, Vec<usize>)>> {
        if self.storeys.is_empty() {
            return None;
        }
        let sorted = self.sorted_storeys();
        let mut levels: Vec<(f64, Vec<usize>)> = Vec::new();
        // Base level: nodes at the lowest base elevation.
        let z0 = sorted[0].elevation;
        let base: Vec<usize> = model
            .nodes()
            .iter()
            .enumerate()
            .filter(|(_, n)| (n.z - z0).abs() < 0.01)
            .map(|(i, _)| i)
            .collect();
        levels.push((z0, base));
        for s in &sorted {
            let fz = s.floor_z();
            if levels.iter().any(|(z, _)| (z - fz).abs() < 0.01) {
                continue;
            }
            let nodes: Vec<usize> = model
                .nodes()
                .iter()
                .enumerate()
                .filter(|(_, n)| (n.z - fz).abs() < 0.01)
                .map(|(i, _)| i)
                .collect();
            levels.push((fz, nodes));
        }
        levels.retain(|(_, nodes)| !nodes.is_empty());
        if levels.len() < 2 {
            return None;
        }
        Some(levels)
    }

    pub fn remove_node(&mut self, n: u32) {
        self.node_storey.retain(|(x, _)| *x != n);
        for g in &mut self.settlement_groups {
            g.nodes.retain(|x| *x != n);
        }
        self.settlement_groups.retain(|g| !g.nodes.is_empty());
    }

    pub fn remove_member(&mut self, m: u32) {
        self.member_storey.retain(|(x, _)| *x != m);
        for g in &mut self.temp_groups {
            g.members.retain(|x| *x != m);
        }
        self.temp_groups.retain(|g| !g.members.is_empty());
    }

    pub fn remove_case(&mut self, case: u32) {
        self.floor_loads
            .retain(|l| l.dead_case != case && l.live_case != case);
        self.plane_loads.retain(|l| l.case != case);
        self.temp_groups.retain(|g| g.case != case);
        self.settlement_groups.retain(|g| g.case != case);
    }

    pub fn remove_plate(&mut self, plate: u32) {
        for l in &mut self.plane_loads {
            l.plates.retain(|p| *p != plate);
        }
        self.plane_loads.retain(|l| !l.plates.is_empty());
    }

    /// Number of round-3 load items in a load case.
    pub fn n_in_case(&self, case: u32) -> usize {
        self.floor_loads
            .iter()
            .filter(|l| l.dead_case == case || l.live_case == case)
            .count()
            + self.plane_loads.iter().filter(|l| l.case == case).count()
            + self.temp_groups.iter().filter(|g| g.case == case).count()
            + self
                .settlement_groups
                .iter()
                .filter(|g| g.case == case)
                .count()
    }

    pub fn validate(
        &self,
        nodes: &[u32],
        members: &[u32],
        cases: &[u32],
        plates: &[u32],
    ) -> Result<(), String> {
        let fin = |v: f64, what: &str| {
            if v.is_finite() {
                Ok(())
            } else {
                Err(trf!(
                    "{what}: values must be finite",
                    "{what}：数值必须为有限值"
                ))
            }
        };
        let mut seen = std::collections::HashSet::new();
        for s in &self.storeys {
            fin(s.elevation, "storey")?;
            fin(s.height, "storey")?;
            if s.height <= 0.0 {
                return Err(trf!(
                    "storey {}: height must be positive",
                    "楼层 {}：层高必须为正",
                    s.name
                ));
            }
            if !seen.insert(s.id) {
                return Err(trf!("duplicate storey id {}", "楼层编号 {} 重复", s.id));
            }
        }
        for g in &self.grids {
            fin(g.position, "grid line")?;
        }
        for (n, s) in &self.node_storey {
            if !nodes.contains(n) {
                return Err(trf!("node {n} does not exist", "节点 {n} 不存在"));
            }
            if self.storey(*s).is_none() {
                return Err(trf!("storey {s} does not exist", "楼层 {s} 不存在"));
            }
        }
        for (m, s) in &self.member_storey {
            if !members.contains(m) {
                return Err(trf!("element {m} does not exist", "单元 {m} 不存在"));
            }
            if self.storey(*s).is_none() {
                return Err(trf!("storey {s} does not exist", "楼层 {s} 不存在"));
            }
        }
        for t in &self.floor_types {
            fin(t.dead, "floor load type")?;
            fin(t.live, "floor load type")?;
        }
        for l in &self.floor_loads {
            if self.floor_type(l.type_id).is_none() {
                return Err(trf!(
                    "floor load type {} does not exist",
                    "楼面荷载类型 {} 不存在",
                    l.type_id
                ));
            }
            for c in [l.dead_case, l.live_case] {
                if !cases.contains(&c) {
                    return Err(trf!(
                        "load case #{c} does not exist",
                        "荷载工况 #{c} 不存在"
                    ));
                }
            }
            if let Some(s) = l.storey
                && self.storey(s).is_none()
            {
                return Err(trf!("storey {s} does not exist", "楼层 {s} 不存在"));
            }
            for v in l.rect.iter().chain([&l.z]) {
                fin(*v, "floor load")?;
            }
            if l.rect[2] <= l.rect[0] || l.rect[3] <= l.rect[1] {
                return Err(trf!(
                    "floor load {}: panel rectangle needs x1 < x2 and y1 < y2",
                    "楼面荷载 {}：板区矩形需满足 x1 < x2 且 y1 < y2",
                    l.id
                ));
            }
        }
        for l in &self.plane_loads {
            if !cases.contains(&l.case) {
                return Err(trf!(
                    "load case #{} does not exist",
                    "荷载工况 #{} 不存在",
                    l.case
                ));
            }
            for p in &l.plates {
                if !plates.contains(p) {
                    return Err(trf!("plate {p} does not exist", "板单元 {p} 不存在"));
                }
            }
            for v in [
                l.p0,
                l.p1,
                l.coord0,
                l.coord1,
                l.surface_z,
                l.rho,
                l.ka,
                l.gamma,
                l.surcharge,
            ] {
                fin(v, "plane load")?;
            }
            if l.kind == PlaneKind::Hydrostatic && l.rho <= 0.0 {
                return Err(trf!(
                    "hydrostatic load {}: density must be positive",
                    "静水压力 {}：密度必须为正",
                    l.id
                ));
            }
            if l.kind == PlaneKind::Earth && (l.ka < 0.0 || l.gamma < 0.0) {
                return Err(trf!(
                    "earth pressure {}: Ka and gamma must be ≥ 0",
                    "土压力 {}：Ka 与重度必须 ≥ 0",
                    l.id
                ));
            }
        }
        for g in &self.temp_groups {
            if !cases.contains(&g.case) {
                return Err(trf!(
                    "load case #{} does not exist",
                    "荷载工况 #{} 不存在",
                    g.case
                ));
            }
            for m in &g.members {
                if !members.contains(m) {
                    return Err(trf!("element {m} does not exist", "单元 {m} 不存在"));
                }
            }
            fin(g.dt, "temperature group")?;
            fin(g.dt_grad, "temperature group")?;
            if g.dt_grad != 0.0 && g.h <= 0.0 {
                return Err(trf!(
                    "temperature group {}: gradient needs a positive depth",
                    "温度组 {}：梯度需要正的截面高度",
                    g.id
                ));
            }
        }
        for g in &self.settlement_groups {
            if !cases.contains(&g.case) {
                return Err(trf!(
                    "load case #{} does not exist",
                    "荷载工况 #{} 不存在",
                    g.case
                ));
            }
            for n in &g.nodes {
                if !nodes.contains(n) {
                    return Err(trf!("node {n} does not exist", "节点 {n} 不存在"));
                }
            }
            if g.disp.iter().flatten().any(|v| !v.is_finite()) {
                return Err(trf!(
                    "settlement group {}: values must be finite",
                    "沉降组 {}：数值必须为有限值",
                    g.id
                ));
            }
        }
        fin(self.yield_factor, "yield-line factor")?;
        if self.yield_factor <= 0.0 {
            return Err(trf!(
                "yield-line factor must be positive",
                "屈服线系数必须为正"
            ));
        }
        Ok(())
    }
}

// ── Floor-load distribution arithmetic ───────────────────────────────────

/// Panel edge receiving a distributed line load.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanelEdge {
    /// Edge at x = x1, running along Y.
    XMin,
    /// Edge at x = x2, running along Y.
    XMax,
    /// Edge at y = y1, running along X.
    YMin,
    /// Edge at y = y2, running along X.
    YMax,
}

/// Distributed line load on one panel edge: piecewise-linear profile
/// `(xi along the edge 0..1, q N/m downward positive)`.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeLoad {
    pub edge: PanelEdge,
    pub profile: Vec<(f64, f64)>,
}

impl EdgeLoad {
    /// Total load carried by this edge (N) for edge length `len`.
    pub fn total(&self, len: f64) -> f64 {
        self.profile
            .windows(2)
            .map(|w| 0.5 * (w[0].1 + w[1].1) * (w[1].0 - w[0].0) * len)
            .sum()
    }
    pub fn peak(&self) -> f64 {
        self.profile.iter().map(|p| p.1).fold(0.0, f64::max)
    }
}

/// Distribute area load `q` (Pa, downward positive) on an `lx × ly`
/// panel to its four edges.  The total is conserved exactly
/// (`Σ = q·lx·ly`) for every mode; `PlatePressure` returns no edge
/// loads (the load goes to the plates instead).
///
/// 45° tributary / yield-line geometry: with `s = min(lx, ly)`, the
/// short edges carry a triangle of peak `q·s/2`, the long edges a
/// trapezoid of the same peak with plateau length `long − s`.  The
/// yield-line mode scales the peaks by `yield_factor` and renormalises
/// to conserve the total (partial estimate).
pub fn distribute_floor(
    lx: f64,
    ly: f64,
    q: f64,
    mode: FloorDistribution,
    yield_factor: f64,
) -> Vec<EdgeLoad> {
    if lx <= 0.0 || ly <= 0.0 || q == 0.0 {
        return Vec::new();
    }
    let uniform = |edge, w: f64| EdgeLoad {
        edge,
        profile: vec![(0.0, q * w), (1.0, q * w)],
    };
    match mode {
        FloorDistribution::PlatePressure => Vec::new(),
        FloorDistribution::OneWayX => vec![
            uniform(PanelEdge::XMin, lx / 2.0),
            uniform(PanelEdge::XMax, lx / 2.0),
        ],
        FloorDistribution::OneWayY => vec![
            uniform(PanelEdge::YMin, ly / 2.0),
            uniform(PanelEdge::YMax, ly / 2.0),
        ],
        FloorDistribution::Tributary | FloorDistribution::TwoWayYield => {
            let s = lx.min(ly);
            let peak = q * s / 2.0;
            let tri = |edge| EdgeLoad {
                edge,
                profile: vec![(0.0, 0.0), (0.5, peak), (1.0, 0.0)],
            };
            let trap = |edge, len: f64| {
                let a = (s / 2.0 / len).clamp(0.0, 0.5);
                let profile = if a >= 0.5 - 1e-12 {
                    vec![(0.0, 0.0), (0.5, peak), (1.0, 0.0)]
                } else {
                    vec![(0.0, 0.0), (a, peak), (1.0 - a, peak), (1.0, 0.0)]
                };
                EdgeLoad { edge, profile }
            };
            // Short edges are the ones whose length is s.
            let mut edges = if lx <= ly {
                // X-running edges (length lx) are short → triangles;
                // Y-running edges (length ly) → trapezoids.
                vec![
                    trap(PanelEdge::XMin, ly),
                    trap(PanelEdge::XMax, ly),
                    tri(PanelEdge::YMin),
                    tri(PanelEdge::YMax),
                ]
            } else {
                vec![
                    tri(PanelEdge::XMin),
                    tri(PanelEdge::XMax),
                    trap(PanelEdge::YMin, lx),
                    trap(PanelEdge::YMax, lx),
                ]
            };
            if mode == FloorDistribution::TwoWayYield && yield_factor != 1.0 {
                // Scale peaks, then renormalise to conserve the total.
                for e in &mut edges {
                    for p in &mut e.profile {
                        p.1 *= yield_factor;
                    }
                }
                let total: f64 = edges
                    .iter()
                    .map(|e| {
                        e.total(match e.edge {
                            PanelEdge::XMin | PanelEdge::XMax => ly,
                            PanelEdge::YMin | PanelEdge::YMax => lx,
                        })
                    })
                    .sum();
                if total.abs() > 1e-12 {
                    let k = q * lx * ly / total;
                    for e in &mut edges {
                        for p in &mut e.profile {
                            p.1 *= k;
                        }
                    }
                }
            }
            edges
        }
    }
}

// ── Grid snap ────────────────────────────────────────────────────────────

/// Snap a plan point to the nearest defined grid lines within `tol`
/// (m): X grids snap x, Y grids snap y, radial grids snap the angle
/// about the origin.  Returns the snapped point and the labels hit.
pub fn snap_to_grids(p: [f64; 3], grids: &[GridLine], tol: f64) -> ([f64; 3], Vec<String>) {
    let mut out = p;
    let mut hit = Vec::new();
    let mut best_x: Option<(&GridLine, f64)> = None;
    let mut best_y: Option<(&GridLine, f64)> = None;
    let mut best_r: Option<(&GridLine, f64)> = None;
    for g in grids {
        match g.kind {
            GridKind::X => {
                let d = (p[0] - g.position).abs();
                if d <= tol && best_x.is_none_or(|(_, bd)| d < bd) {
                    best_x = Some((g, d));
                }
            }
            GridKind::Y => {
                let d = (p[1] - g.position).abs();
                if d <= tol && best_y.is_none_or(|(_, bd)| d < bd) {
                    best_y = Some((g, d));
                }
            }
            GridKind::Radial => {
                let r = p[0].hypot(p[1]);
                if r < 1e-9 {
                    continue;
                }
                let ang = p[1].atan2(p[0]).to_degrees();
                let mut d = (ang - g.position).rem_euclid(360.0);
                if d > 180.0 {
                    d = 360.0 - d;
                }
                // Arc distance at this radius.
                let arc = d.to_radians() * r;
                if arc <= tol && best_r.is_none_or(|(_, bd)| arc < bd) {
                    best_r = Some((g, arc));
                }
            }
        }
    }
    if let Some((g, _)) = best_x {
        out[0] = g.position;
        hit.push(g.label.clone());
    }
    if let Some((g, _)) = best_y {
        out[1] = g.position;
        hit.push(g.label.clone());
    }
    if best_x.is_none()
        && best_y.is_none()
        && let Some((g, _)) = best_r
    {
        let r = p[0].hypot(p[1]);
        let a = g.position.to_radians();
        out[0] = r * a.cos();
        out[1] = r * a.sin();
        hit.push(g.label.clone());
    }
    (out, hit)
}

/// Generate equally spaced grid lines: X grids at `x0 + i·dx` labelled
/// `1, 2, …`, Y grids at `y0 + j·dy` labelled `A, B, …`.
pub fn generate_grids(
    nx: usize,
    dx: f64,
    x0: f64,
    ny: usize,
    dy: f64,
    y0: f64,
    start_id: u32,
) -> Vec<GridLine> {
    let mut out = Vec::new();
    let mut id = start_id;
    for i in 0..nx {
        out.push(GridLine {
            id,
            label: format!("{}", i + 1),
            kind: GridKind::X,
            position: x0 + i as f64 * dx,
        });
        id += 1;
    }
    for j in 0..ny {
        let label = if j < 26 {
            format!("{}", (b'A' + j as u8) as char)
        } else {
            format!("A{}", j - 25)
        };
        out.push(GridLine {
            id,
            label,
            kind: GridKind::Y,
            position: y0 + j as f64 * dy,
        });
        id += 1;
    }
    out
}

// ── Parametric drive (MODELING M3, lightweight) ─────────────────────────
//
// Changing a grid position or a storey height / elevation can carry the
// model with it.  There is deliberately **no persistent node↔axis
// binding**: nodes within `tol` of the old axis position translate by
// the same Δ, so they land on the new axis and the next change captures
// them again — equivalent in practice, and the project format does not
// grow a binding table (yan decision 2026-12-19).  Radial grids are not
// driven (partial: snap only, as before).  Every operation returns a
// preview first (node ids that will move) so the GUI / AI layer can
// show the count before confirming; the caller wraps the apply in one
// undo step.

/// Default tolerance (m) for capturing nodes on a grid line / floor
/// level when driving.  A GUI default (editable, resettable,
/// persisted in the app settings), not a code value.
pub const DEFAULT_DRIVE_TOL: f64 = 0.001;

/// How a storey height / elevation change carries the model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StoreyDriveMode {
    /// This storey and everything above translate together (default):
    /// a height change moves the floor level and all storeys above by
    /// Δ, an elevation change moves the whole band and above by Δ.
    /// Storey assignment (elevation bands) is preserved exactly.
    #[default]
    ThisAndAbove,
    /// Only this storey: a height change moves just the floor-level
    /// nodes, an elevation change just the band nodes; storeys above
    /// keep their definitions (a gap / overlap can result, and band
    /// assignment may change — the preview says so).
    FloorOnly,
}

impl StoreyDriveMode {
    pub const ALL: [StoreyDriveMode; 2] =
        [StoreyDriveMode::ThisAndAbove, StoreyDriveMode::FloorOnly];
    pub const fn label(self) -> &'static str {
        match self {
            StoreyDriveMode::ThisAndAbove => "This storey and above translate together",
            StoreyDriveMode::FloorOnly => "This storey only (floor / band nodes)",
        }
    }
    /// AI / settings string form.
    pub const fn as_str(self) -> &'static str {
        match self {
            StoreyDriveMode::ThisAndAbove => "this_and_above",
            StoreyDriveMode::FloorOnly => "floor_only",
        }
    }
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "this_and_above" => Some(StoreyDriveMode::ThisAndAbove),
            "floor_only" => Some(StoreyDriveMode::FloorOnly),
            _ => None,
        }
    }
}

/// Persisted parametric-drive preferences (app settings, additive).
/// Every value is a GUI default: editable in the dialogs, resettable,
/// and absent from older settings files means the defaults below.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ParamPrefs {
    /// Node-capture tolerance for grid / storey drive (m).
    #[serde(default = "default_drive_tol")]
    pub drive_tol: f64,
    /// Move nodes with a grid-line position change (the Define Grid
    /// checkbox; unchecking edits the axis only).
    #[serde(default = "default_true")]
    pub move_nodes_with_grid: bool,
    /// Storey height / elevation drive mode.
    #[serde(default)]
    pub storey_mode: StoreyDriveMode,
}

fn default_drive_tol() -> f64 {
    DEFAULT_DRIVE_TOL
}
fn default_true() -> bool {
    true
}

impl Default for ParamPrefs {
    fn default() -> Self {
        ParamPrefs {
            drive_tol: DEFAULT_DRIVE_TOL,
            move_nodes_with_grid: true,
            storey_mode: StoreyDriveMode::default(),
        }
    }
}

impl ParamPrefs {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        if !(self.drive_tol.is_finite() && (0.0..=1.0).contains(&self.drive_tol)) {
            self.drive_tol = DEFAULT_DRIVE_TOL;
        }
        self
    }
}

fn check_drive_tol(tol: f64) -> Result<(), String> {
    if tol.is_finite() && (0.0..=10.0).contains(&tol) {
        Ok(())
    } else {
        Err(trf!(
            "drive tolerance must be within 0–10 m",
            "驱动容差必须在 0–10 m 内"
        ))
    }
}

/// Preview of a grid-line move: the nodes within tolerance of the old
/// position that would translate by `delta`.
#[derive(Debug, Clone, PartialEq)]
pub struct GridMovePreview {
    pub grid_id: u32,
    pub label: String,
    pub kind: GridKind,
    pub old_position: f64,
    pub new_position: f64,
    pub delta: f64,
    /// Nodes that would move (empty for radial grids — not driven).
    pub nodes: Vec<u32>,
}

/// Nodes within `tol` of a grid line (X: |x−pos|, Y: |y−pos|, radial:
/// arc distance at the node radius).  Shared by drive + rule select.
pub fn nodes_on_grid(model: &EditModel, grid: &GridLine, tol: f64) -> Vec<u32> {
    let tol = tol.max(0.0);
    model
        .nodes()
        .iter()
        .filter(|n| match grid.kind {
            GridKind::X => (n.x - grid.position).abs() <= tol,
            GridKind::Y => (n.y - grid.position).abs() <= tol,
            GridKind::Radial => {
                let r = n.x.hypot(n.y);
                if r < 1e-9 {
                    return false;
                }
                let ang = n.y.atan2(n.x).to_degrees();
                let mut d = (ang - grid.position).rem_euclid(360.0);
                if d > 180.0 {
                    d = 360.0 - d;
                }
                d.to_radians() * r <= tol
            }
        })
        .map(|n| n.id.0)
        .collect()
}

/// Preview moving grid line `grid_id` to `new_position` (m; degrees
/// for radial).  Does not mutate the model.
pub fn grid_move_preview(
    model: &EditModel,
    grid_id: u32,
    new_position: f64,
    tol: f64,
) -> Result<GridMovePreview, String> {
    check_drive_tol(tol)?;
    if !new_position.is_finite() {
        return Err(trf!("grid position must be finite", "轴线位置必须为有限值"));
    }
    let data = &model.loads().storey;
    let g = data.grids.iter().find(|g| g.id == grid_id).ok_or_else(|| {
        trf!(
            "grid line {grid_id} does not exist",
            "轴线 {grid_id} 不存在"
        )
    })?;
    // Radial axes are not driven (partial): the angle edits, nodes stay.
    let nodes = if g.kind == GridKind::Radial {
        Vec::new()
    } else {
        nodes_on_grid(model, g, tol)
    };
    Ok(GridMovePreview {
        grid_id,
        label: g.label.clone(),
        kind: g.kind,
        old_position: g.position,
        new_position,
        delta: new_position - g.position,
        nodes,
    })
}

/// Move a grid line, optionally translating the captured nodes by the
/// same Δ (one undo step via the caller).  Returns the preview that
/// was applied.  `move_nodes = false` edits the axis only.
pub fn apply_grid_move(
    model: &mut EditModel,
    grid_id: u32,
    new_position: f64,
    tol: f64,
    move_nodes: bool,
) -> Result<GridMovePreview, String> {
    let preview = grid_move_preview(model, grid_id, new_position, tol)?;
    if move_nodes && preview.delta != 0.0 {
        for &nid in &preview.nodes {
            let n = model
                .node(NodeId(nid))
                .cloned()
                .ok_or_else(|| trf!("node {nid} does not exist", "节点 {nid} 不存在"))?;
            let (x, y) = match preview.kind {
                GridKind::X => (n.x + preview.delta, n.y),
                GridKind::Y => (n.x, n.y + preview.delta),
                GridKind::Radial => (n.x, n.y),
            };
            model
                .update_node(NodeId(nid), x, y, n.z)
                .map_err(|e| e.message())?;
        }
    }
    model
        .edit_loads(|l| {
            if let Some(g) = l.storey.grids.iter_mut().find(|g| g.id == grid_id) {
                g.position = new_position;
            }
        })
        .map_err(|e| e.message())?;
    Ok(preview)
}

/// Preview of a storey elevation / height change.
#[derive(Debug, Clone, PartialEq)]
pub struct StoreyChangePreview {
    pub storey_id: u32,
    pub name: String,
    pub delta_elevation: f64,
    pub delta_height: f64,
    pub mode: StoreyDriveMode,
    /// Nodes that would translate (each by its own Δz; see
    /// [`apply_storey_change`]).
    pub nodes: Vec<u32>,
    /// Storey definitions that would change (this one, plus the ones
    /// above in `ThisAndAbove` mode).
    pub shifted_storeys: Vec<u32>,
}

/// Per-node Δz for a storey change, or `None` when the node stays.
/// Band-interior nodes follow an elevation change only; floor-level
/// and above nodes follow elevation + height.
fn storey_node_delta(
    z: f64,
    s: &StoreyDef,
    d_elev: f64,
    d_height: f64,
    mode: StoreyDriveMode,
    tol: f64,
) -> Option<f64> {
    let floor = s.floor_z();
    let dz = match mode {
        StoreyDriveMode::ThisAndAbove => {
            if z >= floor - tol {
                d_elev + d_height
            } else if z >= s.elevation - tol {
                d_elev
            } else {
                0.0
            }
        }
        StoreyDriveMode::FloorOnly => {
            if (z - floor).abs() <= tol {
                d_elev + d_height
            } else if z >= s.elevation - tol && z < floor - tol {
                d_elev
            } else {
                0.0
            }
        }
    };
    (dz != 0.0).then_some(dz)
}

/// Preview changing a storey's elevation by `delta_elevation` and its
/// height by `delta_height` (either may be zero).  Does not mutate.
pub fn storey_change_preview(
    model: &EditModel,
    storey_id: u32,
    delta_elevation: f64,
    delta_height: f64,
    mode: StoreyDriveMode,
    tol: f64,
) -> Result<StoreyChangePreview, String> {
    check_drive_tol(tol)?;
    if !delta_elevation.is_finite() || !delta_height.is_finite() {
        return Err(trf!(
            "storey elevation / height change must be finite",
            "楼层标高/层高改变量必须为有限值"
        ));
    }
    let data = &model.loads().storey;
    let s = data.storey(storey_id).cloned().ok_or_else(|| {
        trf!(
            "storey {storey_id} does not exist",
            "楼层 {storey_id} 不存在"
        )
    })?;
    if s.height + delta_height <= 0.0 {
        return Err(trf!(
            "storey {}: height must stay positive",
            "楼层 {}：层高必须保持为正",
            s.name
        ));
    }
    let nodes: Vec<u32> = model
        .nodes()
        .iter()
        .filter(|n| storey_node_delta(n.z, &s, delta_elevation, delta_height, mode, tol).is_some())
        .map(|n| n.id.0)
        .collect();
    let mut shifted_storeys = vec![storey_id];
    if mode == StoreyDriveMode::ThisAndAbove && delta_elevation + delta_height != 0.0 {
        for o in &data.storeys {
            if o.id != storey_id && o.elevation >= s.floor_z() - 1e-9 {
                shifted_storeys.push(o.id);
            }
        }
    }
    Ok(StoreyChangePreview {
        storey_id,
        name: s.name,
        delta_elevation,
        delta_height,
        mode,
        nodes,
        shifted_storeys,
    })
}

/// Apply a storey elevation / height change, carrying nodes, the
/// definitions above (in `ThisAndAbove` mode) and floor-load panel
/// elevations with it (one undo step via the caller).  Returns the
/// preview that was applied.  Geometric (tolerance) capture only:
/// manually overridden nodes away from the band do not move (partial).
pub fn apply_storey_change(
    model: &mut EditModel,
    storey_id: u32,
    delta_elevation: f64,
    delta_height: f64,
    mode: StoreyDriveMode,
    tol: f64,
) -> Result<StoreyChangePreview, String> {
    let preview =
        storey_change_preview(model, storey_id, delta_elevation, delta_height, mode, tol)?;
    let s = model
        .loads()
        .storey
        .storey(storey_id)
        .cloned()
        .expect("preview checked the storey");
    let floor = s.floor_z();
    for &nid in &preview.nodes {
        let n = model
            .node(NodeId(nid))
            .cloned()
            .ok_or_else(|| trf!("node {nid} does not exist", "节点 {nid} 不存在"))?;
        let dz =
            storey_node_delta(n.z, &s, delta_elevation, delta_height, mode, tol).unwrap_or(0.0);
        model
            .update_node(NodeId(nid), n.x, n.y, n.z + dz)
            .map_err(|e| e.message())?;
    }
    let total = delta_elevation + delta_height;
    let shifted: Vec<u32> = preview.shifted_storeys.clone();
    model
        .edit_loads(|l| {
            let d = &mut l.storey;
            for o in &mut d.storeys {
                if o.id == storey_id {
                    o.elevation += delta_elevation;
                    o.height += delta_height;
                } else if shifted.contains(&o.id) {
                    o.elevation += total;
                }
            }
            // Floor panels ride with their storey; free panels ride
            // with the floor level they sit on.
            for f in &mut d.floor_loads {
                let ride = match f.storey {
                    Some(sid) => shifted.contains(&sid),
                    None => match mode {
                        StoreyDriveMode::ThisAndAbove => f.z >= floor - tol,
                        StoreyDriveMode::FloorOnly => (f.z - floor).abs() <= tol,
                    },
                };
                if ride {
                    f.z += total;
                }
            }
        })
        .map_err(|e| e.message())?;
    Ok(preview)
}

/// Set a storey's height (absolute), driving the model per `mode`.
pub fn apply_storey_height(
    model: &mut EditModel,
    storey_id: u32,
    new_height: f64,
    mode: StoreyDriveMode,
    tol: f64,
) -> Result<StoreyChangePreview, String> {
    let s = model
        .loads()
        .storey
        .storey(storey_id)
        .cloned()
        .ok_or_else(|| {
            trf!(
                "storey {storey_id} does not exist",
                "楼层 {storey_id} 不存在"
            )
        })?;
    apply_storey_change(model, storey_id, 0.0, new_height - s.height, mode, tol)
}

/// Set a storey's base elevation (absolute), driving per `mode`.
pub fn apply_storey_elevation(
    model: &mut EditModel,
    storey_id: u32,
    new_elevation: f64,
    mode: StoreyDriveMode,
    tol: f64,
) -> Result<StoreyChangePreview, String> {
    let s = model
        .loads()
        .storey
        .storey(storey_id)
        .cloned()
        .ok_or_else(|| {
            trf!(
                "storey {storey_id} does not exist",
                "楼层 {storey_id} 不存在"
            )
        })?;
    apply_storey_change(
        model,
        storey_id,
        new_elevation - s.elevation,
        0.0,
        mode,
        tol,
    )
}

// ── Storey table ─────────────────────────────────────────────────────────

/// One row of the storey table.
#[derive(Debug, Clone, PartialEq)]
pub struct StoreyRow {
    pub storey: u32,
    pub name: String,
    pub elevation: f64,
    pub height: f64,
    pub rigid: bool,
    pub n_nodes: usize,
    pub n_members: usize,
    /// Storey mass (kg): nodal masses of assigned nodes + member mass
    /// (density·A·L) of assigned members + plate mass at the floor.
    pub mass: f64,
    /// Lateral stiffness estimate Σ 12EI/L³ over near-vertical members
    /// (N/m, partial: fixed-fixed columns, min(Iy, Iz)).
    pub stiffness_est: f64,
    /// Mean floor displacement (m) when results are supplied.
    pub disp: Option<[f64; 2]>,
    /// Inter-storey drift ratio |Δu|/h per direction.
    pub drift: Option<[f64; 2]>,
    /// Storey shear estimate (N) from column end forces when supplied
    /// (partial: local end-force sums of near-vertical members).
    pub shear: Option<[f64; 2]>,
}

/// Build the storey table.  `disp` is the full displacement vector in
/// model node order (6 DOF per node); `end_forces` the member end
/// forces in model member order.  Both optional.
pub fn storey_table(
    model: &EditModel,
    disp: Option<&[f64]>,
    end_forces: Option<&[[f64; 12]]>,
) -> Vec<StoreyRow> {
    let data = &model.loads().storey;
    let mut rows = Vec::new();
    let mut prev_disp: Option<[f64; 2]> = None;
    for s in data.sorted_storeys() {
        let nodes = data.nodes_of_storey(model, s.id);
        let members = data.members_of_storey(model, s.id);
        let mut mass = 0.0;
        for nm in &model.loads().masses {
            if nodes.contains(&nm.node) {
                mass += nm.m[0].max(nm.m[1]).max(nm.m[2]);
            }
        }
        let mut stiffness = 0.0;
        let mut shear = [0.0f64; 2];
        for &mid in &members {
            let Some(m) = model.member(MemberId(mid)) else {
                continue;
            };
            let len = model.member_length(m.id).unwrap_or(0.0);
            mass += m.density * m.section.area() * len;
            let (Some(a), Some(b)) = (model.node(m.node_i), model.node(m.node_j)) else {
                continue;
            };
            let dz = (b.z - a.z).abs();
            let dh = (b.x - a.x).hypot(b.y - a.y);
            if dz > 2.0 * dh && len > 1e-9 {
                let i_min = m.section.iy().min(m.section.iz());
                stiffness += 12.0 * m.section.E() * i_min / len.powi(3);
                if let Some(ef) = end_forces
                    && let Some(idx) = model.members().iter().position(|x| x.id.0 == mid)
                    && let Some(f) = ef.get(idx)
                {
                    // Local shear magnitudes as a storey-shear estimate.
                    shear[0] += f[1].abs().max(f[7].abs());
                    shear[1] += f[2].abs().max(f[8].abs());
                }
            }
        }
        // Plate mass whose centroid sits in the storey band.
        for p in &model.plates().plates {
            let pts: Vec<[f64; 3]> = p
                .nodes
                .iter()
                .filter_map(|n| model.node(NodeId(*n)).map(|n| [n.x, n.y, n.z]))
                .collect();
            if pts.len() != p.nodes.len() || pts.is_empty() {
                continue;
            }
            let cz = pts.iter().map(|p| p[2]).sum::<f64>() / pts.len() as f64;
            if data.storey_at_z(cz) == Some(s.id) {
                let rho = p
                    .material
                    .and_then(|id| model.materials().iter().find(|m| m.id.0 == id))
                    .map(|m| m.density)
                    .unwrap_or(2500.0);
                mass += rho * p.thickness * polygon_area(&pts);
            }
        }
        let floor = data.floor_nodes(model, s.id);
        let disp_xy = disp.map(|d| {
            let (mut sx, mut sy, mut n) = (0.0, 0.0, 0usize);
            for &nid in &floor {
                if let Some(idx) = model.nodes().iter().position(|x| x.id.0 == nid) {
                    sx += d.get(idx * 6).copied().unwrap_or(0.0);
                    sy += d.get(idx * 6 + 1).copied().unwrap_or(0.0);
                    n += 1;
                }
            }
            if n == 0 {
                [0.0, 0.0]
            } else {
                [sx / n as f64, sy / n as f64]
            }
        });
        let drift = match (disp_xy, prev_disp) {
            (Some(d), Some(p)) if s.height > 1e-9 => Some([
                (d[0] - p[0]).abs() / s.height,
                (d[1] - p[1]).abs() / s.height,
            ]),
            (Some(d), None) if s.height > 1e-9 => {
                Some([d[0].abs() / s.height, d[1].abs() / s.height])
            }
            _ => None,
        };
        if disp_xy.is_some() {
            prev_disp = disp_xy;
        }
        rows.push(StoreyRow {
            storey: s.id,
            name: s.name.clone(),
            elevation: s.elevation,
            height: s.height,
            rigid: s.rigid_diaphragm,
            n_nodes: nodes.len(),
            n_members: members.len(),
            mass,
            stiffness_est: stiffness,
            disp: disp_xy,
            drift,
            shear: end_forces.map(|_| shear),
        });
    }
    rows
}

/// Area of a planar polygon (fan triangulation, 3-D points).
pub fn polygon_area(pts: &[[f64; 3]]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut area = 0.0;
    for i in 1..pts.len() - 1 {
        let u = [
            pts[i][0] - pts[0][0],
            pts[i][1] - pts[0][1],
            pts[i][2] - pts[0][2],
        ];
        let v = [
            pts[i + 1][0] - pts[0][0],
            pts[i + 1][1] - pts[0][1],
            pts[i + 1][2] - pts[0][2],
        ];
        let c = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        area += 0.5 * c[0].hypot(c[1]).hypot(c[2]);
    }
    area
}

/// Resultant of a plane load over its plates (N, vector): the lumped
/// nodal sum the solver receives.
pub fn plane_load_resultant(model: &EditModel, load: &PlaneLoad) -> [f64; 3] {
    let dir = load.unit_dir();
    let mut f = [0.0; 3];
    for &pid in &load.plates {
        let Some(p) = model.plates().plate(pid) else {
            continue;
        };
        let pts: Vec<[f64; 3]> = p
            .nodes
            .iter()
            .filter_map(|n| model.node(NodeId(*n)).map(|n| [n.x, n.y, n.z]))
            .collect();
        if pts.len() != p.nodes.len() || pts.is_empty() {
            continue;
        }
        let a = polygon_area(&pts);
        let share = a / pts.len() as f64;
        for pt in &pts {
            let mag = load.pressure_at(*pt) * share;
            for k in 0..3 {
                f[k] += mag * dir[k];
            }
        }
    }
    f
}

// ── Bill of material ─────────────────────────────────────────────────────

/// One BOM line.
#[derive(Debug, Clone, PartialEq)]
pub struct BomRow {
    pub category: &'static str,
    pub item: String,
    pub unit: &'static str,
    /// Net quantity.
    pub qty: f64,
    /// Quantity including the waste / lap factor.
    pub qty_gross: f64,
    pub note: &'static str,
}

/// Material quantities of the model (Civil NX *Bill of Material*,
/// partial: prismatic members/plates, rebar from design As or an
/// assumed ratio, tendon length along the profile points, studs from
/// the composite layout).
pub fn bill_of_material(model: &EditModel) -> Vec<BomRow> {
    let p = &model.loads().storey.bom;
    let mut concrete_vol = 0.0;
    let mut steel_weight = 0.0;
    let mut other_vol = 0.0;
    let mut rebar_area_len = 0.0; // Σ As·L (m³ of bar)
    let concrete = &model.loads().concrete;
    for m in model.members() {
        let len = model.member_length(m.id).unwrap_or(0.0);
        let vol = m.section.area() * len;
        let kind = m
            .material
            .and_then(|id| model.materials().iter().find(|x| x.id == id))
            .map(|x| x.kind);
        match kind {
            Some(MaterialType::Concrete) => {
                concrete_vol += vol;
                let param = concrete.param_for(m.id.0);
                let as_mm2 = if param.as_bot + param.as_top > 0.0 {
                    param.as_bot + param.as_top
                } else {
                    p.default_rebar_ratio * m.section.area() * 1e6
                };
                rebar_area_len += as_mm2 * 1e-6 * len;
            }
            Some(MaterialType::Steel) => {
                steel_weight += vol * p.steel_density;
            }
            _ => {
                // Unassigned / user material: classify by density.
                if m.density > 4000.0 {
                    steel_weight += vol * p.steel_density;
                } else if m.density > 1500.0 {
                    concrete_vol += vol;
                    rebar_area_len += p.default_rebar_ratio * vol;
                } else {
                    other_vol += vol;
                }
            }
        }
    }
    for plate in &model.plates().plates {
        let pts: Vec<[f64; 3]> = plate
            .nodes
            .iter()
            .filter_map(|n| model.node(NodeId(*n)).map(|n| [n.x, n.y, n.z]))
            .collect();
        if pts.len() != plate.nodes.len() {
            continue;
        }
        let vol = polygon_area(&pts) * plate.thickness;
        let kind = plate
            .material
            .and_then(|id| model.materials().iter().find(|x| x.id.0 == id))
            .map(|x| x.kind);
        match kind {
            Some(MaterialType::Steel) => steel_weight += vol * p.steel_density,
            _ => {
                concrete_vol += vol;
                rebar_area_len += p.default_rebar_ratio * vol;
            }
        }
    }
    // Tendons: length along profile points, weight = Ap·L·ρ.
    let stage = &model.loads().stage;
    let (mut tendon_len, mut tendon_weight) = (0.0, 0.0);
    for prof in &stage.tendons.profiles {
        let mut len = 0.0;
        for w in prof.points.windows(2) {
            len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        }
        if len == 0.0 {
            // Fall back to the member chain length.
            len = prof
                .members
                .iter()
                .filter_map(|m| model.member_length(MemberId(*m)))
                .sum();
        }
        tendon_len += len;
        if let Some(prop) = stage
            .tendons
            .properties
            .iter()
            .find(|x| x.name == prof.property)
        {
            tendon_weight += prop.area * len * p.tendon_density;
        }
    }
    // Headed studs from the composite layout: rows along each assigned
    // member at the stud spacing.
    let comp = &model.loads().composite;
    let mut studs = 0.0;
    for a in &comp.members {
        let Some(sec) = comp.sections.get(a.section) else {
            continue;
        };
        let per_row = if a.studs_per_row > 0 {
            a.studs_per_row
        } else {
            sec.studs_per_row
        };
        let spacing_mm = if a.stud_spacing > 0.0 {
            a.stud_spacing
        } else {
            sec.stud_spacing
        };
        if per_row == 0 || spacing_mm <= 0.0 {
            continue;
        }
        if a.provided_studs > 0.0 {
            studs += a.provided_studs;
        } else if let Some(len) = model.member_length(MemberId(a.member)) {
            studs += per_row as f64 * (len / (spacing_mm / 1000.0)).floor().max(1.0);
        }
    }
    let rebar_weight = rebar_area_len * p.rebar_density;
    let stirrup_weight = rebar_weight * p.stirrup_ratio;
    let mut rows = vec![
        BomRow {
            category: "Concrete",
            item: "Concrete volume".into(),
            unit: "m3",
            qty: concrete_vol,
            qty_gross: concrete_vol * p.concrete_waste,
            note: "members + plates (partial)",
        },
        BomRow {
            category: "Steel",
            item: "Structural steel weight".into(),
            unit: "kg",
            qty: steel_weight,
            qty_gross: steel_weight * p.steel_waste,
            note: "section area x length x density",
        },
        BomRow {
            category: "Reinforcement",
            item: "Longitudinal rebar weight".into(),
            unit: "kg",
            qty: rebar_weight,
            qty_gross: rebar_weight * p.rebar_lap_factor,
            note: "design As or assumed ratio (partial)",
        },
        BomRow {
            category: "Reinforcement",
            item: "Stirrup / tie estimate".into(),
            unit: "kg",
            qty: stirrup_weight,
            qty_gross: stirrup_weight * p.rebar_lap_factor,
            note: "fraction of longitudinal (partial)",
        },
        BomRow {
            category: "Prestress",
            item: "Tendon length".into(),
            unit: "m",
            qty: tendon_len,
            qty_gross: tendon_len,
            note: "profile polyline length",
        },
        BomRow {
            category: "Prestress",
            item: "Tendon strand weight".into(),
            unit: "kg",
            qty: tendon_weight,
            qty_gross: tendon_weight * p.steel_waste,
            note: "Ap x length x density",
        },
        BomRow {
            category: "Composite",
            item: "Headed studs".into(),
            unit: "pcs",
            qty: studs,
            qty_gross: studs,
            note: "layout spacing along members (partial)",
        },
        BomRow {
            category: "Composite",
            item: "Headed stud weight".into(),
            unit: "kg",
            qty: studs * p.stud_weight,
            qty_gross: studs * p.stud_weight * p.steel_waste,
            note: "unit weight editable (partial)",
        },
    ];
    if other_vol > 0.0 {
        rows.push(BomRow {
            category: "Other",
            item: "Other material volume".into(),
            unit: "m3",
            qty: other_vol,
            qty_gross: other_vol,
            note: "timber / user material by density",
        });
    }
    rows
}

/// BOM as CSV text (header + rows).
pub fn bom_csv(rows: &[BomRow]) -> String {
    let mut out = String::from("category,item,unit,quantity,quantity_gross,note\n");
    for r in rows {
        out.push_str(&format!(
            "{},{},{},{:.4},{:.4},{}\n",
            r.category, r.item, r.unit, r.qty, r.qty_gross, r.note
        ));
    }
    out
}

// ── Copy storey / pattern cases ──────────────────────────────────────────

/// Copy a storey upward: duplicate its nodes (at the floor level and
/// inside the band), members, plates, supports of copied base nodes,
/// nodal/member loads and floor-load panels, shifted by the storey
/// height, and add the new storey definition above.  Returns
/// `(new storey id, nodes copied, members copied)`.  The caller wraps
/// this in one undo step.  Partial: boundary links, stage groups and
/// design assignments of copied members are not duplicated.
pub fn copy_storey(model: &mut EditModel, storey_id: u32) -> Result<(u32, usize, usize), String> {
    copy_storey_with_height(model, storey_id, None)
}

/// [`copy_storey`] with an explicit height for the new storey
/// (MODELING M3 batch copy): band-interior nodes scale proportionally
/// (`z' = floor + (z − elevation) · new_height / height`), so columns
/// take the new height and mid-band nodes keep their relative level.
/// `None` keeps the source height (the original behaviour).
pub fn copy_storey_with_height(
    model: &mut EditModel,
    storey_id: u32,
    new_height: Option<f64>,
) -> Result<(u32, usize, usize), String> {
    let data = model.loads().storey.clone();
    let s = data.storey(storey_id).cloned().ok_or_else(|| {
        trf!(
            "storey {storey_id} does not exist",
            "楼层 {storey_id} 不存在"
        )
    })?;
    let new_height = new_height.unwrap_or(s.height);
    if !new_height.is_finite() || new_height <= 0.0 {
        return Err(trf!(
            "copied storey height must be positive",
            "复制楼层的层高必须为正"
        ));
    }
    let scale = new_height / s.height;
    let map_z = |z: f64| s.floor_z() + (z - s.elevation) * scale;
    // Nodes of the storey band plus its floor nodes (the copy's base is
    // the source floor).
    let mut src_nodes: Vec<u32> = data.nodes_of_storey(model, storey_id);
    for n in data.floor_nodes(model, storey_id) {
        if !src_nodes.contains(&n) {
            src_nodes.push(n);
        }
    }
    // Only copy nodes at/above the base that belong to this storey or
    // its floor; base nodes themselves are reused as the copy's base
    // when they are the source floor... simpler: copy every node whose
    // z is in (elevation, floor] plus band nodes, mapping floor nodes
    // to new nodes one storey up and reusing them as member ends.
    let mut map: std::collections::HashMap<u32, NodeId> = std::collections::HashMap::new();
    let mut n_copied = 0usize;
    // First pass: create shifted copies of band/floor nodes above base.
    let mut to_copy: Vec<u32> = Vec::new();
    for &nid in &src_nodes {
        let Some(n) = model.node(NodeId(nid)) else {
            continue;
        };
        if n.z > s.elevation + 0.01 {
            to_copy.push(nid);
        }
    }
    for &nid in &to_copy {
        let n = model.node(NodeId(nid)).unwrap().clone();
        let new = model
            .add_node(n.x, n.y, map_z(n.z))
            .map_err(|e| e.message())?;
        map.insert(nid, new);
        n_copied += 1;
    }
    // Member ends at the source base map to the source floor nodes:
    // find/create the node at (x, y, floor_z).
    let floor_node = |model: &mut EditModel,
                      map: &mut std::collections::HashMap<u32, NodeId>,
                      nid: u32|
     -> Result<NodeId, String> {
        if let Some(id) = map.get(&nid) {
            return Ok(*id);
        }
        let n = model
            .node(NodeId(nid))
            .cloned()
            .ok_or_else(|| trf!("node {nid} does not exist", "节点 {nid} 不存在"))?;
        // Reuse an existing node at the floor position if present.
        let fz = map_z(n.z);
        if let Some(ex) = model.nodes().iter().find(|x| {
            (x.x - n.x).abs() < 1e-9 && (x.y - n.y).abs() < 1e-9 && (x.z - fz).abs() < 1e-9
        }) {
            map.insert(nid, ex.id);
            return Ok(ex.id);
        }
        let new = model.add_node(n.x, n.y, fz).map_err(|e| e.message())?;
        map.insert(nid, new);
        Ok(new)
    };
    let src_members = data.members_of_storey(model, storey_id);
    let mut member_map: std::collections::HashMap<u32, MemberId> = std::collections::HashMap::new();
    for &mid in &src_members {
        let m = model.member(MemberId(mid)).cloned().unwrap();
        let ni = floor_node(model, &mut map, m.node_i.0)?;
        let nj = floor_node(model, &mut map, m.node_j.0)?;
        if ni == nj {
            continue;
        }
        let new = model.add_member(ni, nj).map_err(|e| e.message())?;
        // Copy section/material/density/ref/releases.
        let sec = m.section;
        model
            .set_member_section(
                new,
                sec.E(),
                sec.G(),
                sec.area(),
                sec.iy(),
                sec.iz(),
                sec.j(),
            )
            .map_err(|e| e.message())?;
        model
            .set_member_density(new, m.density)
            .map_err(|e| e.message())?;
        let _ = model.set_member_ref_vec(new, m.ref_vec);
        let _ = model.set_member_releases(new, m.releases);
        if m.material.is_some() || m.section_id.is_some() {
            let _ = model.assign_properties(&[new], m.material, m.section_id);
        }
        member_map.insert(mid, new);
    }
    // Plates fully inside the copied node set.
    let plates: Vec<crate::plate::EditPlate> = model
        .plates()
        .plates
        .iter()
        .filter(|p| p.nodes.iter().all(|n| map.contains_key(n)))
        .cloned()
        .collect();
    if !plates.is_empty() {
        let mut pd = model.plates().clone();
        for p in plates {
            let id = pd.alloc_id();
            pd.plates.push(crate::plate::EditPlate {
                id,
                nodes: p.nodes.iter().map(|n| map[n].0).collect(),
                thickness: p.thickness,
                material: p.material,
                kind: p.kind,
            });
        }
        model.set_plates(pd).map_err(|e| e.message())?;
    }
    // Loads: nodal + member uniform/point + trapezoids/temps of copied
    // entities, same cases.
    let nodal: Vec<_> = model
        .nodal_loads_all()
        .iter()
        .filter(|(n, _, _)| map.contains_key(&n.0))
        .cloned()
        .collect();
    for (n, spec, case) in nodal {
        model
            .set_nodal_load_in(map[&n.0], spec, case)
            .map_err(|e| e.message())?;
    }
    let uniform: Vec<_> = model
        .member_uniform_loads_all()
        .iter()
        .filter(|(m, _, _)| member_map.contains_key(&m.0))
        .cloned()
        .collect();
    for (m, load, case) in uniform {
        model
            .set_member_uniform_load_in(member_map[&m.0], load, case)
            .map_err(|e| e.message())?;
    }
    let point: Vec<_> = model
        .member_point_loads_all()
        .iter()
        .filter(|(m, _, _)| member_map.contains_key(&m.0))
        .cloned()
        .collect();
    for (m, load, case) in point {
        model
            .add_member_point_load_in(member_map[&m.0], load, case)
            .map_err(|e| e.message())?;
    }
    // New storey definition + copied floor panels / temp groups.
    let new_storey_id = data.next_storey_id();
    model
        .edit_loads(|l| {
            let d = &mut l.storey;
            d.storeys.push(StoreyDef {
                id: new_storey_id,
                name: format!("{} (copy)", s.name),
                elevation: s.floor_z(),
                height: new_height,
                rigid_diaphragm: s.rigid_diaphragm,
            });
            let panels: Vec<FloorLoadAssign> = d
                .floor_loads
                .iter()
                .filter(|f| f.storey == Some(storey_id))
                .cloned()
                .collect();
            for mut f in panels {
                f.id = d.next_floor_load_id();
                f.storey = Some(new_storey_id);
                f.z = map_z(f.z);
                d.floor_loads.push(f);
            }
            for (old, new) in &member_map {
                if let Some((_, st)) = d.member_storey.iter().find(|(m, _)| m == old) {
                    let st = if *st == storey_id { new_storey_id } else { *st };
                    d.member_storey.push((new.0, st));
                }
            }
            let traps: Vec<crate::loads::TrapezoidLoad> = l
                .trapezoids
                .iter()
                .filter(|t| member_map.contains_key(&t.member))
                .cloned()
                .collect();
            for mut t in traps {
                t.member = member_map[&t.member].0;
                l.trapezoids.push(t);
            }
            let temps: Vec<crate::loads::ElementTemperature> = l
                .element_temps
                .iter()
                .filter(|t| member_map.contains_key(&t.member))
                .cloned()
                .collect();
            for mut t in temps {
                t.member = member_map[&t.member].0;
                l.element_temps.push(t);
            }
        })
        .map_err(|e| e.message())?;
    Ok((new_storey_id, n_copied, member_map.len()))
}

/// Largest batch-copy height list accepted (GUI / AI guard).
pub const MAX_BATCH_STOREYS: usize = 200;

/// One storey created by [`copy_storeys`].
#[derive(Debug, Clone, PartialEq)]
pub struct CopiedStorey {
    pub id: u32,
    pub name: String,
    pub elevation: f64,
    pub height: f64,
    pub nodes: usize,
    pub members: usize,
}

/// Summary of a batch storey copy.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CopyStoreysReport {
    pub storeys: Vec<CopiedStorey>,
    pub total_nodes: usize,
    pub total_members: usize,
}

/// Batch-copy a storey upward (MODELING M3): one new storey per entry
/// of `heights` (the list length is the count — parse the GUI text
/// with [`crate::wizards::parse_lengths`]), chained so each copy
/// becomes the next source and takes its listed height.  The whole
/// batch is one undo step via the caller; on error the model may be
/// partly copied, so callers that need atomicity work on a clone
/// (the GUI and the AI dry-run both do).  New storeys are named
/// `"<source> (copy k)"`.
pub fn copy_storeys(
    model: &mut EditModel,
    source_id: u32,
    heights: &[f64],
) -> Result<CopyStoreysReport, String> {
    if heights.is_empty() {
        return Err(trf!(
            "batch copy needs at least one height",
            "批量复制至少需要一个层高"
        ));
    }
    if heights.len() > MAX_BATCH_STOREYS {
        return Err(trf!(
            "batch copy is limited to {} storeys",
            "批量复制最多 {} 层",
            MAX_BATCH_STOREYS
        ));
    }
    for h in heights {
        if !h.is_finite() || *h <= 0.0 || *h > 1000.0 {
            return Err(trf!(
                "copied storey heights must be within (0, 1000] m",
                "复制楼层的层高必须在 (0, 1000] m 内"
            ));
        }
    }
    let base_name = model
        .loads()
        .storey
        .storey(source_id)
        .map(|s| s.name.clone())
        .ok_or_else(|| {
            trf!(
                "storey {source_id} does not exist",
                "楼层 {source_id} 不存在"
            )
        })?;
    let mut report = CopyStoreysReport::default();
    let mut source = source_id;
    for (k, &h) in heights.iter().enumerate() {
        let (id, nodes, members) = copy_storey_with_height(model, source, Some(h))?;
        let name = format!("{base_name} (copy {})", k + 1);
        let elevation = model
            .loads()
            .storey
            .storey(id)
            .map(|s| s.elevation)
            .unwrap_or(0.0);
        model
            .edit_loads(|l| {
                if let Some(s) = l.storey.storeys.iter_mut().find(|s| s.id == id) {
                    s.name = name.clone();
                }
            })
            .map_err(|e| e.message())?;
        report.total_nodes += nodes;
        report.total_members += members;
        report.storeys.push(CopiedStorey {
            id,
            name,
            elevation,
            height: h,
            nodes,
            members,
        });
        source = id;
    }
    Ok(report)
}

/// Generate alternate-span (checkerboard) live-load pattern cases:
/// creates `LL-PAT-A` / `LL-PAT-B`, turns existing floor assignments
/// dead-only and adds live-only copies alternating by panel order.
/// Returns the two case ids.  One undo step via the caller.
pub fn generate_pattern_cases(model: &mut EditModel) -> Result<(u32, u32), String> {
    if model.loads().storey.floor_loads.is_empty() {
        return Err(trf!(
            "no floor loads to pattern",
            "没有可生成棋盘布置的楼面荷载"
        ));
    }
    let a = model.add_load_case("LL-PAT-A").map_err(|e| e.message())?;
    let b = model.add_load_case("LL-PAT-B").map_err(|e| e.message())?;
    model
        .edit_loads(|l| {
            let d = &mut l.storey;
            let originals: Vec<FloorLoadAssign> = d
                .floor_loads
                .iter()
                .filter(|f| f.part != FloorPart::LiveOnly)
                .cloned()
                .collect();
            for f in d.floor_loads.iter_mut() {
                if f.part == FloorPart::Both {
                    f.part = FloorPart::DeadOnly;
                }
            }
            for (i, f) in originals.into_iter().enumerate() {
                let mut copy = f;
                copy.id = d.next_floor_load_id();
                copy.part = FloorPart::LiveOnly;
                copy.live_case = if i % 2 == 0 { a.0 } else { b.0 };
                d.floor_loads.push(copy);
            }
        })
        .map_err(|e| e.message())?;
    Ok((a.0, b.0))
}

// ── Demo model ───────────────────────────────────────────────────────────

/// Small multi-storey frame exercising storeys / grids / floor loads:
/// 3 storeys × 3.6 m, 2×2 bays of 6 m, rigid diaphragms, office floor
/// loads on every panel, DL (self weight + floor dead) / LL (floor
/// live) / WX (storey wind nodal loads) cases and ULS/SLS
/// combinations.  Concrete columns/beams (density-based BOM class).
pub fn storey_demo() -> EditModel {
    use crate::edit_model::{ComboTerm, LoadCaseId, NodalLoadSpec, SupportSpec};
    let mut m = EditModel::new();
    let (nx, ny, bay, h, n_storey) = (2usize, 2usize, 6.0, 3.6, 3usize);
    let mut nodes: Vec<Vec<Vec<NodeId>>> = Vec::new();
    for level in 0..=n_storey {
        let mut plane = Vec::new();
        for i in 0..=nx {
            let mut row = Vec::new();
            for j in 0..=ny {
                row.push(
                    m.add_node(i as f64 * bay, j as f64 * bay, level as f64 * h)
                        .unwrap(),
                );
            }
            plane.push(row);
        }
        nodes.push(plane);
    }
    // Concrete-ish sections: columns 500×500, beams 300×600.
    let col = |m: &mut EditModel, a: NodeId, b: NodeId| {
        let id = m.add_member(a, b).unwrap();
        m.set_member_section(id, 30e9, 12.5e9, 0.25, 0.0052, 0.0052, 0.0088)
            .unwrap();
        m.set_member_density(id, 2500.0).unwrap();
        id
    };
    let beam = |m: &mut EditModel, a: NodeId, b: NodeId, along_y: bool| {
        let id = m.add_member(a, b).unwrap();
        m.set_member_section(id, 30e9, 12.5e9, 0.18, 0.00135, 0.0054, 0.0027)
            .unwrap();
        m.set_member_density(id, 2500.0).unwrap();
        if along_y {
            let _ = m.set_member_ref_vec(id, [-1.0, 0.0, 0.0]);
        }
        id
    };
    for level in 0..n_storey {
        for i in 0..=nx {
            for j in 0..=ny {
                col(&mut m, nodes[level][i][j], nodes[level + 1][i][j]);
            }
        }
    }
    for level in 1..=n_storey {
        for i in 0..nx {
            for j in 0..=ny {
                beam(&mut m, nodes[level][i][j], nodes[level][i + 1][j], false);
            }
        }
        for i in 0..=nx {
            for j in 0..ny {
                beam(&mut m, nodes[level][i][j], nodes[level][i][j + 1], true);
            }
        }
    }
    for i in 0..=nx {
        for j in 0..=ny {
            m.set_support(nodes[0][i][j], SupportSpec::fixed()).unwrap();
        }
    }
    // Cases: DL (0, self weight), LL, WX.
    m.set_case_self_weight(LoadCaseId(0), true).unwrap();
    let ll = m.add_load_case("LL").unwrap();
    let wx = m.add_load_case("WX").unwrap();
    // Wind: 18 kN per floor node row at each level (+X).
    m.set_active_case(wx).unwrap();
    for level in 1..=n_storey {
        for j in 0..=ny {
            m.set_nodal_load(
                nodes[level][0][j],
                NodalLoadSpec::new(6000.0 * level as f64, 0.0, 0.0, 0.0, 0.0, 0.0),
            )
            .unwrap();
        }
    }
    m.set_active_case(LoadCaseId(0)).unwrap();
    let uls = m.add_load_combination("ULS").unwrap();
    m.set_combination_terms(
        uls,
        vec![
            ComboTerm {
                case: LoadCaseId(0),
                factor: 1.3,
            },
            ComboTerm {
                case: ll,
                factor: 1.5,
            },
            ComboTerm {
                case: wx,
                factor: 0.9,
            },
        ],
    )
    .unwrap();
    let sls = m.add_load_combination("SLS").unwrap();
    m.set_combination_terms(
        sls,
        vec![
            ComboTerm {
                case: LoadCaseId(0),
                factor: 1.0,
            },
            ComboTerm {
                case: ll,
                factor: 1.0,
            },
        ],
    )
    .unwrap();
    m.edit_loads(|l| {
        let d = &mut l.storey;
        for k in 0..n_storey {
            d.storeys.push(StoreyDef {
                id: k as u32 + 1,
                name: format!("F{}", k + 1),
                elevation: k as f64 * h,
                height: h,
                rigid_diaphragm: true,
            });
        }
        d.grids = generate_grids(nx + 1, bay, 0.0, ny + 1, bay, 0.0, 1);
        d.floor_types = FloorLoadType::presets();
        let mut id = 1;
        for k in 0..n_storey {
            for i in 0..nx {
                for j in 0..ny {
                    d.floor_loads.push(FloorLoadAssign {
                        id,
                        type_id: 1, // Office
                        storey: Some(k as u32 + 1),
                        rect: [
                            i as f64 * bay,
                            j as f64 * bay,
                            (i + 1) as f64 * bay,
                            (j + 1) as f64 * bay,
                        ],
                        z: (k + 1) as f64 * h,
                        distribution: FloorDistribution::Tributary,
                        dead_case: 0,
                        live_case: ll.0,
                        part: FloorPart::Both,
                    });
                    id += 1;
                }
            }
        }
    })
    .unwrap();
    m
}

#[cfg(test)]
#[path = "storey_tests.rs"]
mod tests;
