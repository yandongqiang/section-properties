//! Versioned project persistence
//!
//! # On-disk formats
//!
//! * **v5 (current, written)**: `structural_model::ModelFile`
//!   `{ "version": 5, "model": <schema-v5 model>, "app": <typed app payload> }`.
//!   The engineering model is the crate-owned schema-v5 [`Model`], not a
//!   GUI DTO.  `app` is a [`ProjectAppFileV1`] (see below) serialised to a
//!   JSON value.
//! * **v1–v4 (read-only)**: the legacy `format_version` DTO envelopes defined
//!   in this file.  They are converted through [`model_bridge`] exactly as
//!   before, then re-saved as v5.
//!
//! # `app` payload
//!
//! [`ProjectAppFileV1`] is a **typed struct** (not a free-form blob) that is
//! converted with `serde_json::to_value` and stored opaquely in
//! [`structural_model::ModelFile::app`].  It carries only view/application
//! data: the Section-module definition, camera, viewport display flags, work
//! module, bottom-dock state and the active load case.  The schema-v5 crate
//! never inspects it.
//!
//! # Transaction safety
//!
//! - **Save**: validate first, then write a sibling temporary file, flush it,
//!   and rename it over the target (see [`write_atomic`]).
//! - **Load**: parse and validate fully before replacing the current model.
//!
//! # Stable IDs
//!
//! Node, member, connector and load-case IDs are preserved exactly across
//! save/load cycles.  The `next_*` counters travel inside the v5 model's
//! `IdCounters`, so new entities created after loading do not collide with
//! existing IDs (and deleted IDs stay retired).

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::camera::{Camera3D, NamedView, Projection};
use crate::app_state::{AnalysisKind, SolverBackend};
use crate::display::{ContourQuantity, ResultDisplayState, ResultViewMode};
use crate::edit_model::{
    CombinationKind, ComboTerm, ConnectorId, DEFAULT_DENSITY, EditGroundSpring, EditLoadCase,
    EditLoadCombination, EditMember, EditModel, EditNode, EditSpring, LoadCaseId, MemberId,
    MemberPointLoad3D, MemberTemperatureLoad3D, MemberTrapezoidalLoad3D, MemberUniformLoad3D,
    NodalLoadSpec, NodeId, SupportSpec,
};
use crate::model_bridge;
use crate::section_def::SectionDef;
use structural_analysis::{FrameSection3D, SpringStiffness};
use structural_model::{Model as StructuralModel, SCHEMA_VERSION};

// ── File format version ───────────────────────────────────────────────

/// Currently supported (and written) project file version.
///
/// Version 5 is the schema-v5 `ModelFile` envelope.  Versions 1–4 remain
/// loadable: every legacy load is migrated into load case 0 (`DL`), members
/// default to steel density and files are re-saved as v5.
pub const CURRENT_FORMAT_VERSION: u32 = SCHEMA_VERSION;

// ── DTO types ────────────────────────────────────────────────────────

/// Top-level project file.
#[derive(Serialize, Deserialize)]
pub struct ProjectFileV1 {
    pub format_version: u32,
    pub model: ModelFileV1,
}

/// Model data within a project file.
#[derive(Serialize, Deserialize)]
pub struct ModelFileV1 {
    pub next_node_id: u32,
    pub next_member_id: u32,
    pub nodes: Vec<NodeFileV1>,
    pub members: Vec<MemberFileV1>,
    pub supports: Vec<SupportFileV1>,
    pub nodal_loads: Vec<NodalLoadFileV1>,
}

/// Node DTO.
#[derive(Serialize, Deserialize, Clone)]
pub struct NodeFileV1 {
    pub id: u32,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Member DTO.
#[derive(Serialize, Deserialize, Clone)]
pub struct MemberFileV1 {
    pub id: u32,
    pub node_i: u32,
    pub node_j: u32,
    pub ref_vec: [f64; 3],
    pub e: f64,
    pub g: f64,
    pub area: f64,
    pub iy: f64,
    pub iz: f64,
    pub j: f64,
}

// ── V4 DTO types ─────────────────────────────────────────────────────

/// Deserialize end releases from either the legacy 6-element array
/// `[rx_i, ry_i, rz_i, rx_j, ry_j, rz_j]` or the current 12-element
/// `[ux_i, uy_i, uz_i, rx_i, ry_i, rz_i, ux_j, uy_j, uz_j, rx_j, ry_j, rz_j]`.
fn deserialize_releases<'de, D>(deserializer: D) -> Result<[bool; 12], D::Error>
where
    D: serde::Deserializer<'de>,
{
    use serde::de::Error;
    let v = Vec::<bool>::deserialize(deserializer)?;
    let mut arr = [false; 12];
    match v.len() {
        6 => {
            arr[3] = v[0];
            arr[4] = v[1];
            arr[5] = v[2];
            arr[9] = v[3];
            arr[10] = v[4];
            arr[11] = v[5];
        }
        12 => arr.copy_from_slice(&v),
        n => {
            return Err(D::Error::custom(format!(
                "expected 6 or 12 releases, got {n}"
            )));
        }
    }
    Ok(arr)
}

/// Member DTO (version 4): the version-1 fields plus end releases
/// (12-DOF; legacy 6-element arrays are auto-migrated on load).
#[derive(Serialize, Deserialize, Clone)]
pub struct MemberFileV4 {
    pub id: u32,
    pub node_i: u32,
    pub node_j: u32,
    pub ref_vec: [f64; 3],
    pub e: f64,
    pub g: f64,
    pub area: f64,
    pub iy: f64,
    pub iz: f64,
    pub j: f64,
    /// End releases `(ux_i, uy_i, uz_i, rx_i, ry_i, rz_i,
    /// ux_j, uy_j, uz_j, rx_j, ry_j, rz_j)`.
    #[serde(default, deserialize_with = "deserialize_releases")]
    pub releases: [bool; 12],
    /// Rigid end offsets `(ix, iy, iz, jx, jy, jz)` in local member
    /// coordinates (metres).  Default: all zero.
    #[serde(default)]
    pub offsets: [f64; 6],
    /// End-j section for tapered members: `[E, G, area, iy, iz, j]`.
    /// `None` (or omitted) for uniform members.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_j: Option<[f64; 6]>,
}

/// Model data within a project file (version 4).
///
/// The load-case fields (`load_cases`, `combinations`, `next_case_id`,
/// `next_combination_id`) are the only *required* additions; the case tags
/// on the load lists and the member densities are additive with defaults,
/// so a version-4 file that predates those additions still loads.
#[derive(Serialize, Deserialize)]
pub struct ModelFileV4 {
    pub next_node_id: u32,
    pub next_member_id: u32,
    pub nodes: Vec<NodeFileV1>,
    pub members: Vec<MemberFileV4>,
    #[serde(default)]
    pub member_densities: Vec<MemberDensityFileV4>,
    pub supports: Vec<SupportFileV1>,
    #[serde(default)]
    pub load_cases: Vec<LoadCaseFileV4>,
    #[serde(default)]
    pub combinations: Vec<LoadCombinationFileV4>,
    #[serde(default)]
    pub next_case_id: u32,
    #[serde(default)]
    pub next_combination_id: u32,
    /// Case-tagged nodal loads; a missing `case` tag means load case 0.
    #[serde(default)]
    pub nodal_loads: Vec<NodalLoadFileV4>,
    /// Case-tagged member uniform loads.
    #[serde(default)]
    pub member_uniform_loads: Vec<MemberUniformLoadFileV4>,
    /// Case-tagged member point loads.
    #[serde(default)]
    pub member_point_loads: Vec<MemberPointLoadFileV4>,
    /// Case-tagged member temperature loads.
    #[serde(default)]
    pub member_temperature_loads: Vec<MemberTemperatureLoadFileV4>,
    /// Case-tagged member trapezoidal loads.
    #[serde(default)]
    pub member_trapezoidal_loads: Vec<MemberTrapezoidalLoadFileV4>,
    /// Two-node elastic links (connectors); additive with a default.
    #[serde(default)]
    pub springs: Vec<SpringFileV4>,
    /// Grounded springs (connectors); additive with a default.
    #[serde(default)]
    pub ground_springs: Vec<GroundSpringFileV4>,
    /// Next connector id; additive with a default.
    #[serde(default)]
    pub next_connector_id: u32,
}

/// Elastic-link DTO (version 4): a two-node spring with six local-axis
/// diagonal stiffnesses plus its orientation reference vector.
#[derive(Serialize, Deserialize)]
pub struct SpringFileV4 {
    pub id: u32,
    pub node_i: u32,
    pub node_j: u32,
    pub axial: f64,
    pub shear_y: f64,
    pub shear_z: f64,
    pub torsion: f64,
    pub bending_y: f64,
    pub bending_z: f64,
    #[serde(default = "default_ref_vec")]
    pub ref_vec: [f64; 3],
}

/// Grounded-spring DTO (version 4).
#[derive(Serialize, Deserialize)]
pub struct GroundSpringFileV4 {
    pub id: u32,
    pub node_id: u32,
    pub dof: usize,
    pub stiffness: f64,
}

/// Default orientation reference vector for a connector (global Z).
fn default_ref_vec() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

/// Nodal load DTO (version 4): the version-1 fields plus its case tag.
#[derive(Serialize, Deserialize)]
pub struct NodalLoadFileV4 {
    pub node_id: u32,
    #[serde(default)]
    pub case: u32,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
    pub mx: f64,
    pub my: f64,
    pub mz: f64,
}

/// Member uniform load DTO (version 4).
#[derive(Serialize, Deserialize)]
pub struct MemberUniformLoadFileV4 {
    pub member_id: u32,
    #[serde(default)]
    pub case: u32,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
}

/// Member point load DTO (version 4).
#[derive(Serialize, Deserialize)]
pub struct MemberPointLoadFileV4 {
    pub member_id: u32,
    #[serde(default)]
    pub case: u32,
    pub xi: f64,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
}

/// Member temperature load DTO (version 4).
#[derive(Serialize, Deserialize)]
pub struct MemberTemperatureLoadFileV4 {
    pub member_id: u32,
    #[serde(default)]
    pub case: u32,
    pub delta_t: f64,
    #[serde(default)]
    pub grad_y: f64,
    #[serde(default)]
    pub grad_z: f64,
}

/// Member trapezoidal load DTO (version 4).
#[derive(Serialize, Deserialize)]
pub struct MemberTrapezoidalLoadFileV4 {
    pub member_id: u32,
    #[serde(default)]
    pub case: u32,
    pub qy_i: f64,
    pub qy_j: f64,
    pub qz_i: f64,
    pub qz_j: f64,
}

/// Member mass density (kg/m³) entry, keyed by member ID.
#[derive(Serialize, Deserialize)]
pub struct MemberDensityFileV4 {
    pub member_id: u32,
    pub density: f64,
}

/// Load case DTO (version 4).
#[derive(Serialize, Deserialize)]
pub struct LoadCaseFileV4 {
    pub id: u32,
    pub name: String,
    #[serde(default)]
    pub self_weight: bool,
}

/// One term of a load combination DTO (version 4).
#[derive(Serialize, Deserialize)]
pub struct ComboTermFileV4 {
    pub case: u32,
    pub factor: f64,
}

/// Load combination DTO (version 4).
#[derive(Serialize, Deserialize)]
pub struct LoadCombinationFileV4 {
    pub id: u32,
    pub name: String,
    #[serde(default)]
    pub terms: Vec<ComboTermFileV4>,
}

/// Top-level project file (version 4).
///
/// Like [`ProjectFileV3`], the `section` field is **additive and optional**.
#[derive(Serialize, Deserialize)]
pub struct ProjectFileV4 {
    pub format_version: u32,
    pub model: ModelFileV4,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section: Option<SectionDef>,
}

/// Support DTO.
#[derive(Serialize, Deserialize, Clone)]
pub struct SupportFileV1 {
    pub node_id: u32,
    /// 6 DOF values: `None` = free, `Some(v)` = constrained to v.
    /// Order: Ux, Uy, Uz, Rx, Ry, Rz.
    pub dofs: [Option<f64>; 6],
    /// Skew angle of the support's local coordinate system about the global Z
    /// axis [degrees].  `None` = global coordinate system.  When present, the
    /// `dofs` are interpreted in the rotated local system.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub skew_angle: Option<f64>,
}

/// Nodal load DTO.
#[derive(Serialize, Deserialize, Clone)]
pub struct NodalLoadFileV1 {
    pub node_id: u32,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
    pub mx: f64,
    pub my: f64,
    pub mz: f64,
}

// ── V2 DTO types ─────────────────────────────────────────────────────

/// Top-level project file (version 2).
#[derive(Serialize, Deserialize)]
pub struct ProjectFileV2 {
    pub format_version: u32,
    pub model: ModelFileV2,
}

/// Model data within a project file (version 2).
#[derive(Serialize, Deserialize)]
pub struct ModelFileV2 {
    pub next_node_id: u32,
    pub next_member_id: u32,
    pub nodes: Vec<NodeFileV1>,
    pub members: Vec<MemberFileV1>,
    pub supports: Vec<SupportFileV1>,
    pub nodal_loads: Vec<NodalLoadFileV1>,
    pub member_uniform_loads: Vec<MemberUniformLoadFileV2>,
}

/// Member uniform load DTO (version 2).
#[derive(Serialize, Deserialize)]
pub struct MemberUniformLoadFileV2 {
    pub member_id: u32,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
}

// ── V3 DTO types ─────────────────────────────────────────────────────

/// Model data within a project file (version 3).
#[derive(Serialize, Deserialize)]
pub struct ModelFileV3 {
    pub next_node_id: u32,
    pub next_member_id: u32,
    pub nodes: Vec<NodeFileV1>,
    pub members: Vec<MemberFileV1>,
    pub supports: Vec<SupportFileV1>,
    pub nodal_loads: Vec<NodalLoadFileV1>,
    pub member_uniform_loads: Vec<MemberUniformLoadFileV2>,
    pub member_point_loads: Vec<MemberPointLoadFileV3>,
}

/// Member point load DTO (version 3).
#[derive(Serialize, Deserialize)]
pub struct MemberPointLoadFileV3 {
    pub member_id: u32,
    pub xi: f64,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
}

// ── Section-module state (additive, optional) ────────────────────────

/// Top-level project file (version 3).
///
/// The `section` field is an **additive, optional** extension: it is skipped
/// when `None` (so files written before this feature existed are byte-for-byte
/// unchanged) and defaults to `None` when absent (so old files still load).
/// Readers that do not know the field ignore it, since this format does not
/// use `deny_unknown_fields`.
#[derive(Serialize, Deserialize)]
pub struct ProjectFileV3 {
    pub format_version: u32,
    pub model: ModelFileV3,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section: Option<SectionDef>,
}

// ── Errors ───────────────────────────────────────────────────────────

/// Persistence error.
#[derive(Debug, Clone, PartialEq)]
pub enum PersistenceError {
    /// File format version is not supported.
    UnsupportedVersion { found: u32, supported: u32 },
    /// JSON parsing failed.
    JsonError(String),
    /// File I/O failed.
    IoError(String),
    /// Engineering data validation failed.
    Validation(String),
    /// ID counter would overflow.
    IdExhaustion(String),
}

impl std::fmt::Display for PersistenceError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::UnsupportedVersion { found, supported } => {
                write!(
                    f,
                    "unsupported project format version {found} (this build reads and writes \
                     v1–v{supported}); the file may have been written by a newer build — \
                     upgrade the application or open an older copy"
                )
            }
            Self::JsonError(msg) => write!(f, "JSON error: {msg}"),
            Self::IoError(msg) => write!(f, "I/O error: {msg}"),
            Self::Validation(msg) => write!(f, "validation error: {msg}"),
            Self::IdExhaustion(msg) => write!(f, "ID exhaustion: {msg}"),
        }
    }
}

impl std::error::Error for PersistenceError {}

// ── V5 application payload (typed, stored under `app`) ───────────────

/// Legacy v4 data that schema v5 does **not** carry verbatim.
///
/// Every other v4 field has a v5 home (model or [`ProjectAppFileV1`]).  These
/// two are deliberately normalised away; they contain no engineering data.
/// The list is public so the classification is testable and cannot drift
/// silently.
pub const V4_DROPPED_FIELDS: &[(&str, &str)] = &[
    (
        "model.supports[].dofs where all six DOFs are free",
        "v5 stores restraints/springs per node; an explicitly-free support entry has no v5 \
         record and is normalised away (nothing engineering is lost)",
    ),
    (
        "model.supports[] / model.ground_springs[] list order",
        "v5 keeps supports on their nodes; the app list is rebuilt in node order (per-node \
         spring order is preserved)",
    ),
];

/// Camera view state stored in the `app` payload.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CameraFileV1 {
    pub target: [f64; 3],
    pub azimuth: f64,
    pub elevation: f64,
    pub distance: f64,
    pub fov: f64,
    pub near: f64,
    pub far: f64,
    #[serde(default)]
    pub ortho_size: f64,
    #[serde(default = "default_projection_perspective")]
    pub orthographic: bool,
}

fn default_projection_perspective() -> bool {
    false
}

impl CameraFileV1 {
    /// Encode a live camera.
    pub fn from_camera(camera: &Camera3D) -> Self {
        Self {
            target: camera.target,
            azimuth: camera.azimuth,
            elevation: camera.elevation,
            distance: camera.distance,
            fov: camera.fov,
            near: camera.near,
            far: camera.far,
            ortho_size: camera.ortho_size,
            orthographic: camera.projection == Projection::Orthographic,
        }
    }

    /// Decode into a live camera.
    pub fn to_camera(&self) -> Camera3D {
        Camera3D {
            target: self.target,
            azimuth: self.azimuth,
            elevation: self.elevation,
            distance: self.distance,
            fov: self.fov,
            near: self.near,
            far: self.far,
            ortho_size: if self.ortho_size > 0.0 { self.ortho_size } else { 5.0 },
            projection: if self.orthographic {
                Projection::Orthographic
            } else {
                Projection::Perspective
            },
        }
    }

    /// `true` when every component is finite (JSON cannot carry NaN/inf).
    pub fn is_finite(&self) -> bool {
        self.target.iter().all(|v| v.is_finite())
            && self.azimuth.is_finite()
            && self.elevation.is_finite()
            && self.distance.is_finite()
            && self.fov.is_finite()
            && self.near.is_finite()
            && self.far.is_finite()
    }
}

/// Viewport display flags stored in the `app` payload.
///
/// The enum fields are stored as indices into their `ALL` lists so this file
/// does not depend on serde derives in `display.rs`.  **View-only ephemeral
/// state is deliberately excluded**: hidden node/member sets and the section
/// cut plane are documented as never serialised, so they stay empty and
/// defaulted after a load.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DisplayFileV1 {
    pub mode: u8,
    pub deformation_scale: f64,
    pub contour_bands: usize,
    pub contour_quantity: u8,
    pub show_undeformed: bool,
    pub show_local_axes: bool,
    pub show_grid: bool,
    pub show_global_axes: bool,
    pub show_node_labels: bool,
    #[serde(default)]
    pub show_member_labels: bool,
    pub show_diagrams: bool,
    pub diagram_axial: bool,
    pub diagram_shear: bool,
    pub diagram_moment: bool,
    pub diagram_scale: f64,
    pub diagram_all_members: bool,
}

impl DisplayFileV1 {
    /// Encode live display state.
    pub fn from_display(display: &ResultDisplayState) -> Self {
        let mode = ResultViewMode::ALL
            .iter()
            .position(|candidate| *candidate == display.mode)
            .unwrap_or(0) as u8;
        let contour_quantity = ContourQuantity::ALL
            .iter()
            .position(|candidate| *candidate == display.contour_quantity)
            .unwrap_or(0) as u8;
        Self {
            mode,
            deformation_scale: display.deformation_scale,
            contour_bands: display.contour_bands,
            contour_quantity,
            show_undeformed: display.show_undeformed,
            show_local_axes: display.show_local_axes,
            show_grid: display.show_grid,
            show_global_axes: display.show_global_axes,
            show_node_labels: display.show_node_labels,
            show_member_labels: display.show_member_labels,
            show_diagrams: display.show_diagrams,
            diagram_axial: display.diagram_axial,
            diagram_shear: display.diagram_shear,
            diagram_moment: display.diagram_moment,
            diagram_scale: display.diagram_scale,
            diagram_all_members: display.diagram_all_members,
        }
    }

    /// Decode into live display state, rejecting out-of-range indices and
    /// non-finite scales (a corrupt payload must not silently render wrong).
    pub fn to_display(&self) -> Result<ResultDisplayState, String> {
        let mode = ResultViewMode::ALL
            .get(usize::from(self.mode))
            .copied()
            .ok_or_else(|| format!("app.display.mode {} is out of range", self.mode))?;
        let contour_quantity = ContourQuantity::ALL
            .get(usize::from(self.contour_quantity))
            .copied()
            .ok_or_else(|| {
                format!(
                    "app.display.contour_quantity {} is out of range",
                    self.contour_quantity
                )
            })?;
        if !self.deformation_scale.is_finite() || !self.diagram_scale.is_finite() {
            return Err("app.display has a non-finite scale".to_string());
        }
        if self.contour_bands == 0 {
            return Err("app.display.contour_bands must be at least 1".to_string());
        }
        let mut display = ResultDisplayState::default();
        display.mode = mode;
        display.deformation_scale = self.deformation_scale;
        display.contour_bands = self.contour_bands;
        display.contour_quantity = contour_quantity;
        display.show_undeformed = self.show_undeformed;
        display.show_local_axes = self.show_local_axes;
        display.show_grid = self.show_grid;
        display.show_global_axes = self.show_global_axes;
        display.show_node_labels = self.show_node_labels;
        display.show_member_labels = self.show_member_labels;
        display.show_diagrams = self.show_diagrams;
        display.diagram_axial = self.diagram_axial;
        display.diagram_shear = self.diagram_shear;
        display.diagram_moment = self.diagram_moment;
        display.diagram_scale = self.diagram_scale;
        display.diagram_all_members = self.diagram_all_members;
        Ok(display)
    }
}

/// Bottom-dock view state stored in the `app` payload.
///
/// `active_tab` is the UI's tab index and `height` the dock height in points;
/// both are opaque to this module (the status-dock enum lives in the binary
/// crate, which persistence cannot import).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DockFileV1 {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_tab: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height: Option<f32>,
    /// Whether the dock was collapsed at save time.
    ///
    /// Additive and optional: payloads written before this field existed load
    /// with `None` (keep the current state) and this is nested inside `app`,
    /// so the top-level v5 shape is unchanged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub collapsed: Option<bool>,
}

/// The typed v5 `app` payload.
///
/// Kept deliberately free of engineering data: everything here is view or
/// application state that the schema-v5 model must not know about.  All
/// fields are optional so a v5 file written by a minimal caller (or by an
/// older build) still loads.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ProjectAppFileV1 {
    /// Section-module definition (was the legacy top-level `section` field).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section: Option<SectionDef>,
    /// Camera view state.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub camera: Option<CameraFileV1>,
    /// Viewport display flags.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub display: Option<DisplayFileV1>,
    /// Active work module (opaque UI name, e.g. `"Model"` / `"Load"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub module: Option<String>,
    /// Bottom-dock view state.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dock: Option<DockFileV1>,
    /// Active load case at save time (view state; restored when it still
    /// exists in the loaded model).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_case: Option<u32>,
    /// User-saved named views.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub saved_views: Vec<NamedViewFileV1>,
    /// Active analysis type at save time.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub analysis_kind: Option<AnalysisKind>,
    /// Active solver backend at save time.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub solver_backend: Option<SolverBackend>,
    /// Whether four-view layout was active at save time.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub four_view: Option<bool>,
    /// Auto lateral load generator state.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lateral_load: Option<LateralLoadFileV1>,
}

/// Serialised [`LateralLoadState`](crate::LateralLoadState) for the auto
/// lateral load generator.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LateralLoadFileV1 {
    #[serde(default)]
    pub seismic: bool,
    #[serde(default)]
    pub stories: Vec<(f64, f64)>,
    #[serde(default)]
    pub period: f64,
    #[serde(default)]
    pub importance_factor: f64,
    #[serde(default)]
    pub response_modification: f64,
    #[serde(default)]
    pub sds: f64,
    #[serde(default)]
    pub sd1: f64,
    #[serde(default)]
    pub alpha1: f64,
    #[serde(default)]
    pub use_gb_code: bool,
    #[serde(default)]
    pub basic_speed: f64,
    #[serde(default)]
    pub air_density: f64,
    #[serde(default)]
    pub shape_coefficient: f64,
    #[serde(default)]
    pub dir_x: bool,
    #[serde(default)]
    pub create_new_case: bool,
}

/// Serialised [`NamedView`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NamedViewFileV1 {
    pub name: String,
    pub camera: CameraFileV1,
}

impl NamedViewFileV1 {
    pub fn from_view(view: &NamedView) -> Self {
        Self {
            name: view.name.clone(),
            camera: CameraFileV1::from_camera(&view.camera),
        }
    }

    pub fn to_view(&self) -> NamedView {
        NamedView {
            name: self.name.clone(),
            camera: self.camera.to_camera(),
        }
    }
}

impl ProjectAppFileV1 {
    /// A payload carrying only the Section-module definition.
    pub fn from_section(section: Option<&SectionDef>) -> Self {
        Self {
            section: section.cloned(),
            ..Self::default()
        }
    }

    /// Attach camera state.
    pub fn with_camera(mut self, camera: &Camera3D) -> Self {
        self.camera = Some(CameraFileV1::from_camera(camera));
        self
    }

    /// Attach display state.
    pub fn with_display(mut self, display: &ResultDisplayState) -> Self {
        self.display = Some(DisplayFileV1::from_display(display));
        self
    }

    /// Attach the active work-module name.
    pub fn with_module(mut self, module: impl Into<String>) -> Self {
        self.module = Some(module.into());
        self
    }

    /// Attach bottom-dock state.
    pub fn with_dock(mut self, dock: DockFileV1) -> Self {
        self.dock = Some(dock);
        self
    }

    /// Attach the active load case.
    pub fn with_active_case(mut self, case: LoadCaseId) -> Self {
        self.active_case = Some(case.0);
        self
    }

    /// Attach saved named views.
    pub fn with_saved_views(mut self, views: &[NamedView]) -> Self {
        self.saved_views = views.iter().map(NamedViewFileV1::from_view).collect();
        self
    }

    /// Attach the active analysis type.
    pub fn with_analysis_kind(mut self, kind: AnalysisKind) -> Self {
        self.analysis_kind = Some(kind);
        self
    }

    /// Attach the active solver backend.
    pub fn with_solver_backend(mut self, backend: SolverBackend) -> Self {
        self.solver_backend = Some(backend);
        self
    }

    /// Attach the four-view layout flag.
    pub fn with_four_view(mut self, four_view: bool) -> Self {
        self.four_view = Some(four_view);
        self
    }

    /// Attach the auto lateral load generator state.
    pub fn with_lateral_load(mut self, lateral: LateralLoadFileV1) -> Self {
        self.lateral_load = Some(lateral);
        self
    }

    /// Decode the camera, if present.
    pub fn camera(&self) -> Option<Camera3D> {
        self.camera.as_ref().map(CameraFileV1::to_camera)
    }

    /// Decode the display state, if present.
    pub fn display(&self) -> Result<Option<ResultDisplayState>, String> {
        self.display
            .as_ref()
            .map(DisplayFileV1::to_display)
            .transpose()
    }

    /// Reject a payload JSON cannot carry or the UI cannot render.
    fn validate(&self) -> Result<(), PersistenceError> {
        if let Some(camera) = &self.camera
            && !camera.is_finite()
        {
            return Err(PersistenceError::Validation(
                "app.camera contains a non-finite value".to_string(),
            ));
        }
        if let Some(display) = &self.display {
            display
                .to_display()
                .map_err(|detail| PersistenceError::Validation(format!("app.display: {detail}")))?;
        }
        if let Some(dock) = &self.dock
            && let Some(height) = dock.height
            && !height.is_finite()
        {
            return Err(PersistenceError::Validation(
                "app.dock.height is not finite".to_string(),
            ));
        }
        Ok(())
    }
}

// ── DTO conversion: EditModel → v4 DTO (test fixture only) ───────────
//
// Production saving writes schema v5.  This writer survives only as the
// fixture builder for the v1–v4 upgrade tests, so there is exactly one live
// write path.

#[cfg(test)]
fn model_to_dto_v4(model: &EditModel) -> ModelFileV4 {
    let nodes: Vec<NodeFileV1> = model
        .nodes()
        .iter()
        .map(|n| NodeFileV1 {
            id: n.id.0,
            x: n.x,
            y: n.y,
            z: n.z,
        })
        .collect();

    let members: Vec<MemberFileV4> = model
        .members()
        .iter()
        .map(|m| MemberFileV4 {
            id: m.id.0,
            node_i: m.node_i.0,
            node_j: m.node_j.0,
            ref_vec: m.ref_vec,
            e: m.section.E(),
            g: m.section.G(),
            area: m.section.area(),
            iy: m.section.iy(),
            iz: m.section.iz(),
            j: m.section.j(),
            releases: m.releases,
            offsets: m.offsets,
            section_j: m.section_j.map(|s| {
                [s.E(), s.G(), s.area(), s.iy(), s.iz(), s.j()]
            }),
        })
        .collect();

    // Only non-default densities are written, so a model with uniform
    // (steel) members serializes compactly and a hand-written file stays valid.
    let member_densities: Vec<MemberDensityFileV4> = model
        .members()
        .iter()
        .filter(|m| m.density != DEFAULT_DENSITY)
        .map(|m| MemberDensityFileV4 {
            member_id: m.id.0,
            density: m.density,
        })
        .collect();

    let supports: Vec<SupportFileV1> = model
        .supports()
        .iter()
        .map(|(nid, spec)| SupportFileV1 {
            node_id: nid.0,
            dofs: spec.dofs(),
            skew_angle: spec.skew_angle(),
        })
        .collect();

    let load_cases: Vec<LoadCaseFileV4> = model
        .load_cases()
        .iter()
        .map(|c| LoadCaseFileV4 {
            id: c.id.0,
            name: c.name.clone(),
            self_weight: c.self_weight,
        })
        .collect();

    let combinations: Vec<LoadCombinationFileV4> = model
        .combinations()
        .iter()
        .map(|c| LoadCombinationFileV4 {
            id: c.id.0,
            name: c.name.clone(),
            terms: c
                .terms
                .iter()
                .map(|t| ComboTermFileV4 {
                    case: t.case.0,
                    factor: t.factor,
                })
                .collect(),
        })
        .collect();

    // Loads carry the case they belong to, so round-tripping preserves
    // every case exactly (the active-case selection is view state, not data).
    let nodal_loads: Vec<NodalLoadFileV4> = model
        .nodal_loads_all()
        .iter()
        .map(|(nid, load, case)| NodalLoadFileV4 {
            node_id: nid.0,
            case: case.0,
            fx: load.fx,
            fy: load.fy,
            fz: load.fz,
            mx: load.mx,
            my: load.my,
            mz: load.mz,
        })
        .collect();

    let member_uniform_loads: Vec<MemberUniformLoadFileV4> = model
        .member_uniform_loads_all()
        .iter()
        .map(|(mid, load, case)| MemberUniformLoadFileV4 {
            member_id: mid.0,
            case: case.0,
            qx: load.qx,
            qy: load.qy,
            qz: load.qz,
        })
        .collect();

    let member_point_loads: Vec<MemberPointLoadFileV4> = model
        .member_point_loads_all()
        .iter()
        .map(|(mid, load, case)| MemberPointLoadFileV4 {
            member_id: mid.0,
            case: case.0,
            xi: load.xi,
            fx: load.fx,
            fy: load.fy,
            fz: load.fz,
        })
        .collect();

    let springs: Vec<SpringFileV4> = model
        .springs()
        .iter()
        .map(|s| SpringFileV4 {
            id: s.id.0,
            node_i: s.node_i.0,
            node_j: s.node_j.0,
            axial: s.stiffness.axial,
            shear_y: s.stiffness.shear_y,
            shear_z: s.stiffness.shear_z,
            torsion: s.stiffness.torsion,
            bending_y: s.stiffness.bending_y,
            bending_z: s.stiffness.bending_z,
            ref_vec: s.ref_vec,
        })
        .collect();
    let ground_springs: Vec<GroundSpringFileV4> = model
        .ground_springs()
        .iter()
        .map(|g| GroundSpringFileV4 {
            id: g.id.0,
            node_id: g.node.0,
            dof: g.dof,
            stiffness: g.stiffness,
        })
        .collect();

    let member_temperature_loads: Vec<MemberTemperatureLoadFileV4> = model
        .member_temperature_loads_all()
        .iter()
        .map(|(mid, load, case)| MemberTemperatureLoadFileV4 {
            member_id: mid.0,
            case: case.0,
            delta_t: load.delta_t,
            grad_y: load.grad_y,
            grad_z: load.grad_z,
        })
        .collect();

    let member_trapezoidal_loads: Vec<MemberTrapezoidalLoadFileV4> = model
        .member_trapezoidal_loads_all()
        .iter()
        .map(|(mid, load, case)| MemberTrapezoidalLoadFileV4 {
            member_id: mid.0,
            case: case.0,
            qy_i: load.qy_i,
            qy_j: load.qy_j,
            qz_i: load.qz_i,
            qz_j: load.qz_j,
        })
        .collect();

    ModelFileV4 {
        next_node_id: model.next_node_id(),
        next_member_id: model.next_member_id(),
        next_case_id: model.next_load_case_id(),
        next_combination_id: model.next_combination_id(),
        nodes,
        members,
        member_densities,
        supports,
        load_cases,
        combinations,
        nodal_loads,
        member_uniform_loads,
        member_point_loads,
        springs,
        ground_springs,
        next_connector_id: model.next_connector_id(),
        member_temperature_loads,
        member_trapezoidal_loads,
    }
}
// ── DTO conversion: DTO → EditModel (with validation) ────────────────

fn dto_to_model(dto: &ModelFileV1) -> Result<EditModel, PersistenceError> {
    validate_dto(dto)?;

    let nodes: Vec<EditNode> = dto
        .nodes
        .iter()
        .map(|n| EditNode {
            id: NodeId(n.id),
            x: n.x,
            y: n.y,
            z: n.z,
        })
        .collect();

    let members: Vec<EditMember> = dto
        .members
        .iter()
        .map(|m| EditMember {
            id: MemberId(m.id),
            node_i: NodeId(m.node_i),
            node_j: NodeId(m.node_j),
            ref_vec: m.ref_vec,
            section: FrameSection3D::new(m.e, m.g, m.area, m.iy, m.iz, m.j)
                .expect("validated above"),
            density: DEFAULT_DENSITY,
            releases: [false; 12],
            offsets: [0.0; 6],
            section_j: None,
            section_id: None,
            material_id: None,
        })
        .collect();

    let supports: Vec<(NodeId, SupportSpec)> = dto
        .supports
        .iter()
        .map(|s| {
            let mut spec = SupportSpec::custom(s.dofs);
            spec.set_skew_angle(s.skew_angle);
            (NodeId(s.node_id), spec)
        })
        .collect();

    let nodal_loads: Vec<(NodeId, NodalLoadSpec)> = dto
        .nodal_loads
        .iter()
        .map(|l| {
            (
                NodeId(l.node_id),
                NodalLoadSpec {
                    fx: l.fx,
                    fy: l.fy,
                    fz: l.fz,
                    mx: l.mx,
                    my: l.my,
                    mz: l.mz,
                },
            )
        })
        .collect();

    Ok(EditModel::from_parts_single_case(
        nodes,
        members,
        supports,
        nodal_loads,
        Vec::new(),
        Vec::new(),
        dto.next_node_id,
        dto.next_member_id,
    ))
}

// ── DTO conversion: V2 DTO → EditModel (with validation) ─────────────

fn dto_v2_to_model(dto: &ModelFileV2) -> Result<EditModel, PersistenceError> {
    let v1 = ModelFileV1 {
        next_node_id: dto.next_node_id,
        next_member_id: dto.next_member_id,
        nodes: dto.nodes.clone(),
        members: dto.members.clone(),
        supports: dto.supports.clone(),
        nodal_loads: dto.nodal_loads.clone(),
    };
    validate_dto(&v1)?;

    use PersistenceError::Validation as V;

    let mut seen_member_loads = std::collections::HashSet::new();
    let member_exists = |id: u32| dto.members.iter().any(|m| m.id == id);
    for ml in &dto.member_uniform_loads {
        if !member_exists(ml.member_id) {
            return Err(V(format!(
                "member uniform load references nonexistent member {}",
                ml.member_id
            )));
        }
        if !seen_member_loads.insert(ml.member_id) {
            return Err(V(format!(
                "duplicate member uniform load for member {}",
                ml.member_id
            )));
        }
        if !ml.qx.is_finite() || !ml.qy.is_finite() || !ml.qz.is_finite() {
            return Err(V(format!(
                "member uniform load for member {} has non-finite values",
                ml.member_id
            )));
        }
    }

    let nodes: Vec<EditNode> = dto
        .nodes
        .iter()
        .map(|n| EditNode {
            id: NodeId(n.id),
            x: n.x,
            y: n.y,
            z: n.z,
        })
        .collect();

    let members: Vec<EditMember> = dto
        .members
        .iter()
        .map(|m| EditMember {
            id: MemberId(m.id),
            node_i: NodeId(m.node_i),
            node_j: NodeId(m.node_j),
            ref_vec: m.ref_vec,
            section: FrameSection3D::new(m.e, m.g, m.area, m.iy, m.iz, m.j)
                .expect("validated above"),
            density: DEFAULT_DENSITY,
            releases: [false; 12],
            offsets: [0.0; 6],
            section_j: None,
            section_id: None,
            material_id: None,
        })
        .collect();

    let supports: Vec<(NodeId, SupportSpec)> = dto
        .supports
        .iter()
        .map(|s| {
            let mut spec = SupportSpec::custom(s.dofs);
            spec.set_skew_angle(s.skew_angle);
            (NodeId(s.node_id), spec)
        })
        .collect();

    let nodal_loads: Vec<(NodeId, NodalLoadSpec)> = dto
        .nodal_loads
        .iter()
        .map(|l| {
            (
                NodeId(l.node_id),
                NodalLoadSpec {
                    fx: l.fx,
                    fy: l.fy,
                    fz: l.fz,
                    mx: l.mx,
                    my: l.my,
                    mz: l.mz,
                },
            )
        })
        .collect();

    let member_uniform_loads: Vec<(MemberId, MemberUniformLoad3D)> = dto
        .member_uniform_loads
        .iter()
        .map(|ml| {
            (
                MemberId(ml.member_id),
                MemberUniformLoad3D {
                    qx: ml.qx,
                    qy: ml.qy,
                    qz: ml.qz,
                },
            )
        })
        .collect();

    Ok(EditModel::from_parts_single_case(
        nodes,
        members,
        supports,
        nodal_loads,
        member_uniform_loads,
        Vec::new(),
        dto.next_node_id,
        dto.next_member_id,
    ))
}

// ── DTO conversion: V3 DTO → EditModel (with validation) ─────────────

fn dto_v3_to_model(dto: &ModelFileV3) -> Result<EditModel, PersistenceError> {
    let v1 = ModelFileV1 {
        next_node_id: dto.next_node_id,
        next_member_id: dto.next_member_id,
        nodes: dto.nodes.clone(),
        members: dto.members.clone(),
        supports: dto.supports.clone(),
        nodal_loads: dto.nodal_loads.clone(),
    };
    validate_dto(&v1)?;

    use PersistenceError::Validation as V;

    let member_exists = |id: u32| dto.members.iter().any(|m| m.id == id);

    let mut seen_member_loads = std::collections::HashSet::new();
    for ml in &dto.member_uniform_loads {
        if !member_exists(ml.member_id) {
            return Err(V(format!(
                "member uniform load references nonexistent member {}",
                ml.member_id
            )));
        }
        if !seen_member_loads.insert(ml.member_id) {
            return Err(V(format!(
                "duplicate member uniform load for member {}",
                ml.member_id
            )));
        }
        if !ml.qx.is_finite() || !ml.qy.is_finite() || !ml.qz.is_finite() {
            return Err(V(format!(
                "member uniform load for member {} has non-finite values",
                ml.member_id
            )));
        }
    }

    for pl in &dto.member_point_loads {
        if !member_exists(pl.member_id) {
            return Err(V(format!(
                "member point load references nonexistent member {}",
                pl.member_id
            )));
        }
        if !pl.xi.is_finite() || !pl.fx.is_finite() || !pl.fy.is_finite() || !pl.fz.is_finite() {
            return Err(V(format!(
                "member point load for member {} has non-finite values",
                pl.member_id
            )));
        }
        if !(0.0..=1.0).contains(&pl.xi) {
            return Err(V(format!(
                "member point load for member {} has xi = {} outside [0, 1]",
                pl.member_id, pl.xi
            )));
        }
    }

    let nodes: Vec<EditNode> = dto
        .nodes
        .iter()
        .map(|n| EditNode {
            id: NodeId(n.id),
            x: n.x,
            y: n.y,
            z: n.z,
        })
        .collect();

    let members: Vec<EditMember> = dto
        .members
        .iter()
        .map(|m| EditMember {
            id: MemberId(m.id),
            node_i: NodeId(m.node_i),
            node_j: NodeId(m.node_j),
            ref_vec: m.ref_vec,
            section: FrameSection3D::new(m.e, m.g, m.area, m.iy, m.iz, m.j)
                .expect("validated above"),
            density: DEFAULT_DENSITY,
            releases: [false; 12],
            offsets: [0.0; 6],
            section_j: None,
            section_id: None,
            material_id: None,
        })
        .collect();

    let supports: Vec<(NodeId, SupportSpec)> = dto
        .supports
        .iter()
        .map(|s| {
            let mut spec = SupportSpec::custom(s.dofs);
            spec.set_skew_angle(s.skew_angle);
            (NodeId(s.node_id), spec)
        })
        .collect();

    let nodal_loads: Vec<(NodeId, NodalLoadSpec)> = dto
        .nodal_loads
        .iter()
        .map(|l| {
            (
                NodeId(l.node_id),
                NodalLoadSpec {
                    fx: l.fx,
                    fy: l.fy,
                    fz: l.fz,
                    mx: l.mx,
                    my: l.my,
                    mz: l.mz,
                },
            )
        })
        .collect();

    let member_uniform_loads: Vec<(MemberId, MemberUniformLoad3D)> = dto
        .member_uniform_loads
        .iter()
        .map(|ml| {
            (
                MemberId(ml.member_id),
                MemberUniformLoad3D {
                    qx: ml.qx,
                    qy: ml.qy,
                    qz: ml.qz,
                },
            )
        })
        .collect();

    let member_point_loads: Vec<(MemberId, MemberPointLoad3D)> = dto
        .member_point_loads
        .iter()
        .map(|pl| {
            (
                MemberId(pl.member_id),
                MemberPointLoad3D {
                    xi: pl.xi,
                    fx: pl.fx,
                    fy: pl.fy,
                    fz: pl.fz,
                },
            )
        })
        .collect();

    Ok(EditModel::from_parts_single_case(
        nodes,
        members,
        supports,
        nodal_loads,
        member_uniform_loads,
        member_point_loads,
        dto.next_node_id,
        dto.next_member_id,
    ))
}

// ── DTO conversion: V4 DTO → EditModel (with validation) ─────────────

/// Convert a version-4 model DTO to an [`EditModel`], validating fully
/// before any construction (the legacy DTO-level checks in
/// [`validate_dto`] run first, so the total count of nodes / members /
/// supports and the load-to-entity references are already known sane).
fn dto_v4_to_model(dto: &ModelFileV4) -> Result<EditModel, PersistenceError> {
    use PersistenceError::Validation as V;

    // Reuse the legacy structural validation (IDs, finiteness, endpoints,
    // supports) by projecting down to a V1 view.
    validate_dto(&ModelFileV1 {
        next_node_id: dto.next_node_id,
        next_member_id: dto.next_member_id,
        nodes: dto.nodes.clone(),
        members: dto
            .members
            .iter()
            .map(|m| MemberFileV1 {
                id: m.id,
                node_i: m.node_i,
                node_j: m.node_j,
                ref_vec: m.ref_vec,
                e: m.e,
                g: m.g,
                area: m.area,
                iy: m.iy,
                iz: m.iz,
                j: m.j,
            })
            .collect(),
        supports: dto.supports.clone(),
        nodal_loads: Vec::new(),
    })?;

    // ── Validate tapered section_j fields (V4-only) ──
    for m in &dto.members {
        if let Some(sj) = &m.section_j {
            for (label, val) in [
                ("E_j", sj[0]),
                ("G_j", sj[1]),
                ("area_j", sj[2]),
                ("Iy_j", sj[3]),
                ("Iz_j", sj[4]),
                ("J_j", sj[5]),
            ] {
                if !val.is_finite() {
                    return Err(V(format!(
                        "member {} has non-finite tapered section {}",
                        m.id, label
                    )));
                }
                if val <= 0.0 {
                    return Err(V(format!(
                        "member {} has non-positive tapered section {} = {}",
                        m.id, label, val
                    )));
                }
            }
        }
    }

    let node_exists = |id: u32| dto.nodes.iter().any(|n| n.id == id);
    let member_exists = |id: u32| dto.members.iter().any(|m| m.id == id);

    // ── Connectors: node references and finite, non-negative stiffness ──
    for s in &dto.springs {
        if !node_exists(s.node_i) {
            return Err(V(format!(
                "spring {} references missing node {}",
                s.id, s.node_i
            )));
        }
        if !node_exists(s.node_j) {
            return Err(V(format!(
                "spring {} references missing node {}",
                s.id, s.node_j
            )));
        }
        if s.node_i == s.node_j {
            return Err(V(format!("spring {} connects a node to itself", s.id)));
        }
        let comps = [
            s.axial,
            s.shear_y,
            s.shear_z,
            s.torsion,
            s.bending_y,
            s.bending_z,
        ];
        if comps.iter().any(|v| !v.is_finite() || *v < 0.0) {
            return Err(V(format!("spring {} has an invalid stiffness", s.id)));
        }
        if !s.ref_vec.iter().all(|v| v.is_finite()) {
            return Err(V(format!("spring {} has a non-finite ref_vec", s.id)));
        }
    }
    for g in &dto.ground_springs {
        if !node_exists(g.node_id) {
            return Err(V(format!(
                "ground spring {} references missing node {}",
                g.id, g.node_id
            )));
        }
        if g.dof > 5 {
            return Err(V(format!(
                "ground spring {} has DOF {} (max 5)",
                g.id, g.dof
            )));
        }
        if !g.stiffness.is_finite() || g.stiffness <= 0.0 {
            return Err(V(format!(
                "ground spring {} has an invalid stiffness",
                g.id
            )));
        }
    }

    // ── Load cases: non-empty, unique IDs, unique non-empty names ──
    if dto.load_cases.is_empty() {
        return Err(V("model must define at least one load case".into()));
    }
    let mut seen_case_ids = std::collections::HashSet::new();
    let mut seen_case_names = std::collections::HashSet::new();
    for c in &dto.load_cases {
        if !seen_case_ids.insert(c.id) {
            return Err(V(format!("duplicate load case ID {}", c.id)));
        }
        if c.name.trim().is_empty() {
            return Err(V(format!("load case {} has an empty name", c.id)));
        }
        if !seen_case_names.insert(c.name.clone()) {
            return Err(V(format!("duplicate load case name '{}'", c.name)));
        }
    }
    let max_case_id = dto.load_cases.iter().map(|c| c.id).max().unwrap_or(0);
    if dto.next_case_id <= max_case_id {
        return Err(V(format!(
            "next_case_id {} must exceed the largest load case ID {}",
            dto.next_case_id, max_case_id
        )));
    }

    // ── Combinations: unique IDs/names, valid case references, finite factors ──
    let mut seen_combo_ids = std::collections::HashSet::new();
    let mut seen_combo_names = std::collections::HashSet::new();
    for combo in &dto.combinations {
        if !seen_combo_ids.insert(combo.id) {
            return Err(V(format!("duplicate load combination ID {}", combo.id)));
        }
        if combo.name.trim().is_empty() {
            return Err(V(format!(
                "load combination {} has an empty name",
                combo.id
            )));
        }
        if !seen_combo_names.insert(combo.name.clone()) {
            return Err(V(format!(
                "duplicate load combination name '{}'",
                combo.name
            )));
        }
        for t in &combo.terms {
            if !dto.load_cases.iter().any(|c| c.id == t.case) {
                return Err(V(format!(
                    "load combination '{}' references unknown load case {}",
                    combo.name, t.case
                )));
            }
            if !t.factor.is_finite() {
                return Err(V(format!(
                    "load combination '{}' has a non-finite factor for case {}",
                    combo.name, t.case
                )));
            }
        }
    }
    if let Some(max_combo_id) = dto.combinations.iter().map(|c| c.id).max()
        && dto.next_combination_id <= max_combo_id
    {
        return Err(V(format!(
            "next_combination_id {} must exceed the largest combination ID {}",
            dto.next_combination_id, max_combo_id
        )));
    }

    // ── Nodal / member loads: existing owners, existing cases, finite values ──
    let case_exists = |id: u32| dto.load_cases.iter().any(|c| c.id == id);
    let mut seen_loads = std::collections::HashSet::new();
    for l in &dto.nodal_loads {
        if !node_exists(l.node_id) {
            return Err(V(format!(
                "nodal load references nonexistent node {}",
                l.node_id
            )));
        }
        if !case_exists(l.case) {
            return Err(V(format!(
                "nodal load on node {} references unknown load case {}",
                l.node_id, l.case
            )));
        }
        if !seen_loads.insert((l.node_id, l.case)) {
            return Err(V(format!(
                "duplicate nodal load on node {} in case {}",
                l.node_id, l.case
            )));
        }
        if ![l.fx, l.fy, l.fz, l.mx, l.my, l.mz]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(V(format!(
                "nodal load on node {} has non-finite values",
                l.node_id
            )));
        }
    }

    let mut seen_uniform = std::collections::HashSet::new();
    for ml in &dto.member_uniform_loads {
        if !member_exists(ml.member_id) {
            return Err(V(format!(
                "member uniform load references nonexistent member {}",
                ml.member_id
            )));
        }
        if !case_exists(ml.case) {
            return Err(V(format!(
                "uniform load on member {} references unknown load case {}",
                ml.member_id, ml.case
            )));
        }
        if !seen_uniform.insert((ml.member_id, ml.case)) {
            return Err(V(format!(
                "duplicate uniform load on member {} in case {}",
                ml.member_id, ml.case
            )));
        }
        if ![ml.qx, ml.qy, ml.qz].iter().all(|v| v.is_finite()) {
            return Err(V(format!(
                "uniform load on member {} has non-finite values",
                ml.member_id
            )));
        }
    }

    for pl in &dto.member_point_loads {
        if !member_exists(pl.member_id) {
            return Err(V(format!(
                "member point load references nonexistent member {}",
                pl.member_id
            )));
        }
        if !case_exists(pl.case) {
            return Err(V(format!(
                "point load on member {} references unknown load case {}",
                pl.member_id, pl.case
            )));
        }
        if ![pl.xi, pl.fx, pl.fy, pl.fz].iter().all(|v| v.is_finite()) {
            return Err(V(format!(
                "point load on member {} has non-finite values",
                pl.member_id
            )));
        }
        if !(0.0..=1.0).contains(&pl.xi) {
            return Err(V(format!(
                "point load on member {} has xi = {} outside [0, 1]",
                pl.member_id, pl.xi
            )));
        }
    }

    for tl in &dto.member_temperature_loads {
        if !member_exists(tl.member_id) {
            return Err(V(format!(
                "temperature load references nonexistent member {}",
                tl.member_id
            )));
        }
        if !case_exists(tl.case) {
            return Err(V(format!(
                "temperature load on member {} references unknown load case {}",
                tl.member_id, tl.case
            )));
        }
        if ![tl.delta_t, tl.grad_y, tl.grad_z].iter().all(|v| v.is_finite()) {
            return Err(V(format!(
                "temperature load on member {} has non-finite values",
                tl.member_id
            )));
        }
    }

    for tl in &dto.member_trapezoidal_loads {
        if !member_exists(tl.member_id) {
            return Err(V(format!(
                "trapezoidal load references nonexistent member {}",
                tl.member_id
            )));
        }
        if !case_exists(tl.case) {
            return Err(V(format!(
                "trapezoidal load on member {} references unknown load case {}",
                tl.member_id, tl.case
            )));
        }
        if ![tl.qy_i, tl.qy_j, tl.qz_i, tl.qz_j].iter().all(|v| v.is_finite()) {
            return Err(V(format!(
                "trapezoidal load on member {} has non-finite values",
                tl.member_id
            )));
        }
    }

    // ── Member densities: existing members, positive and finite ──
    let mut seen_densities = std::collections::HashSet::new();
    for d in &dto.member_densities {
        if !member_exists(d.member_id) {
            return Err(V(format!(
                "density references nonexistent member {}",
                d.member_id
            )));
        }
        if !seen_densities.insert(d.member_id) {
            return Err(V(format!("duplicate density for member {}", d.member_id)));
        }
        if !d.density.is_finite() || d.density <= 0.0 {
            return Err(V(format!(
                "density for member {} must be positive and finite",
                d.member_id
            )));
        }
    }
    let density_of = |id: MemberId| -> f64 {
        dto.member_densities
            .iter()
            .find(|d| d.member_id == id.0)
            .map(|d| d.density)
            .unwrap_or(DEFAULT_DENSITY)
    };

    // ── Build the model ──
    let nodes: Vec<EditNode> = dto
        .nodes
        .iter()
        .map(|n| EditNode {
            id: NodeId(n.id),
            x: n.x,
            y: n.y,
            z: n.z,
        })
        .collect();

    let members: Vec<EditMember> = dto
        .members
        .iter()
        .map(|m| EditMember {
            id: MemberId(m.id),
            node_i: NodeId(m.node_i),
            node_j: NodeId(m.node_j),
            ref_vec: m.ref_vec,
            section: FrameSection3D::new(m.e, m.g, m.area, m.iy, m.iz, m.j)
                .expect("validated above"),
            density: density_of(MemberId(m.id)),
            releases: m.releases,
            offsets: m.offsets,
            section_j: m.section_j.as_ref().map(|s| {
                FrameSection3D::new(s[0], s[1], s[2], s[3], s[4], s[5])
                    .expect("validated above")
            }),
            section_id: None,
            material_id: None,
        })
        .collect();

    let supports: Vec<(NodeId, SupportSpec)> = dto
        .supports
        .iter()
        .map(|s| {
            let mut spec = SupportSpec::custom(s.dofs);
            spec.set_skew_angle(s.skew_angle);
            (NodeId(s.node_id), spec)
        })
        .collect();

    let load_cases: Vec<EditLoadCase> = dto
        .load_cases
        .iter()
        .map(|c| EditLoadCase {
            id: LoadCaseId(c.id),
            name: c.name.clone(),
            self_weight: c.self_weight,
        })
        .collect();

    let combinations: Vec<EditLoadCombination> = dto
        .combinations
        .iter()
        .map(|c| EditLoadCombination {
            id: LoadCaseId(c.id),
            name: c.name.clone(),
            // Formats 1–4 predate combination kinds: everything is linear.
            kind: CombinationKind::Linear,
            terms: c
                .terms
                .iter()
                .map(|t| ComboTerm {
                    case: LoadCaseId(t.case),
                    factor: t.factor,
                })
                .collect(),
            envelope_sources: Vec::new(),
        })
        .collect();

    let nodal_loads: Vec<(NodeId, NodalLoadSpec, LoadCaseId)> = dto
        .nodal_loads
        .iter()
        .map(|l| {
            (
                NodeId(l.node_id),
                NodalLoadSpec {
                    fx: l.fx,
                    fy: l.fy,
                    fz: l.fz,
                    mx: l.mx,
                    my: l.my,
                    mz: l.mz,
                },
                LoadCaseId(l.case),
            )
        })
        .collect();

    let member_uniform_loads: Vec<(MemberId, MemberUniformLoad3D, LoadCaseId)> = dto
        .member_uniform_loads
        .iter()
        .map(|ml| {
            (
                MemberId(ml.member_id),
                MemberUniformLoad3D {
                    qx: ml.qx,
                    qy: ml.qy,
                    qz: ml.qz,
                },
                LoadCaseId(ml.case),
            )
        })
        .collect();

    let member_point_loads: Vec<(MemberId, MemberPointLoad3D, LoadCaseId)> = dto
        .member_point_loads
        .iter()
        .map(|pl| {
            (
                MemberId(pl.member_id),
                MemberPointLoad3D {
                    xi: pl.xi,
                    fx: pl.fx,
                    fy: pl.fy,
                    fz: pl.fz,
                },
                LoadCaseId(pl.case),
            )
        })
        .collect();

    let member_temperature_loads: Vec<(MemberId, MemberTemperatureLoad3D, LoadCaseId)> = dto
        .member_temperature_loads
        .iter()
        .map(|tl| {
            (
                MemberId(tl.member_id),
                MemberTemperatureLoad3D {
                    delta_t: tl.delta_t,
                    grad_y: tl.grad_y,
                    grad_z: tl.grad_z,
                },
                LoadCaseId(tl.case),
            )
        })
        .collect();

    let member_trapezoidal_loads: Vec<(MemberId, MemberTrapezoidalLoad3D, LoadCaseId)> = dto
        .member_trapezoidal_loads
        .iter()
        .map(|tl| {
            (
                MemberId(tl.member_id),
                MemberTrapezoidalLoad3D {
                    qy_i: tl.qy_i,
                    qy_j: tl.qy_j,
                    qz_i: tl.qz_i,
                    qz_j: tl.qz_j,
                },
                LoadCaseId(tl.case),
            )
        })
        .collect();

    // The active case is view state: restore the first case rather than
    // trusting a file-field that could have gone stale.
    let mut model = EditModel::from_parts(
        nodes,
        members,
        supports,
        load_cases,
        combinations,
        LoadCaseId(dto.load_cases[0].id),
        nodal_loads,
        member_uniform_loads,
        member_point_loads,
        member_temperature_loads,
        member_trapezoidal_loads,
        dto.next_case_id,
        dto.next_combination_id,
        dto.next_node_id,
        dto.next_member_id,
    );
    let springs: Vec<EditSpring> = dto
        .springs
        .iter()
        .map(|s| EditSpring {
            id: ConnectorId(s.id),
            node_i: NodeId(s.node_i),
            node_j: NodeId(s.node_j),
            stiffness: SpringStiffness {
                axial: s.axial,
                shear_y: s.shear_y,
                shear_z: s.shear_z,
                torsion: s.torsion,
                bending_y: s.bending_y,
                bending_z: s.bending_z,
            },
            ref_vec: s.ref_vec,
        })
        .collect();
    let ground_springs: Vec<EditGroundSpring> = dto
        .ground_springs
        .iter()
        .map(|g| EditGroundSpring {
            id: ConnectorId(g.id),
            node: NodeId(g.node_id),
            dof: g.dof,
            stiffness: g.stiffness,
        })
        .collect();
    model.restore_connectors(springs, ground_springs);
    Ok(model)
}

// ── Schema-v5 bridge (the production read path) ───────────────────────

/// Run a legacy [`EditModel`] through the schema-v5 bridge and back.
///
/// The legacy construction is the **reference** model: this function never
/// invents engineering data, it only re-expresses the reference in v5,
/// validates the v5 model, and rebuilds an `EditModel` from it.  Schema v5 now
/// carries prescribed support displacements, exact member `ref_vec`s and
/// grounded-spring ids, so no compensation pass is needed.  Two-node links
/// travel through v5 as first-class connectors.
///
/// A v5 validation error fails the load with every error listed; a bridge
/// report becomes warning text for the Analysis panel's diagnostics list (and
/// the process log written by [`load_project_with_section`]).
fn through_bridge(reference: EditModel) -> Result<(EditModel, Vec<String>), PersistenceError> {
    let (v5, forward) = model_bridge::to_model(&reference);
    if let Err(errors) = v5.validate() {
        let detail = errors
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join("; ");
        return Err(PersistenceError::Validation(format!(
            "structural model validation failed: {detail}"
        )));
    }
    let mut model = EditModel::new();
    let backward = model_bridge::apply_to_edit(&mut model, &v5)
        .map_err(|error| PersistenceError::Validation(format!("model bridge failed: {error}")))?;

    let mut warnings = forward.lines();
    warnings.extend(backward.lines());
    model.set_load_warnings(warnings.clone());
    Ok((model, warnings))
}

/// v1–v4 documents carry no section/material ids.
///
/// They still travel through the bridge (so validation and warnings are
/// identical), but the rebuilt model is **detached** afterwards: legacy
/// members keep their stored scalars and `None` ids, and a later v5 save
/// deduplicates by fingerprint exactly as before.
fn detached_legacy(
    (mut model, warnings): (EditModel, Vec<String>),
) -> Result<(EditModel, Vec<String>), PersistenceError> {
    model.detach_section_material_identity();
    Ok((model, warnings))
}

fn dto_to_model_bridged(dto: &ModelFileV1) -> Result<(EditModel, Vec<String>), PersistenceError> {
    detached_legacy(through_bridge(dto_to_model(dto)?)?)
}

fn dto_v2_to_model_bridged(
    dto: &ModelFileV2,
) -> Result<(EditModel, Vec<String>), PersistenceError> {
    detached_legacy(through_bridge(dto_v2_to_model(dto)?)?)
}

fn dto_v3_to_model_bridged(
    dto: &ModelFileV3,
) -> Result<(EditModel, Vec<String>), PersistenceError> {
    detached_legacy(through_bridge(dto_v3_to_model(dto)?)?)
}

fn dto_v4_to_model_bridged(
    dto: &ModelFileV4,
) -> Result<(EditModel, Vec<String>), PersistenceError> {
    detached_legacy(through_bridge(dto_v4_to_model(dto)?)?)
}

// ── Validation ───────────────────────────────────────────────────────

/// Validate a DTO before converting to EditModel.
fn validate_dto(dto: &ModelFileV1) -> Result<(), PersistenceError> {
    use PersistenceError::Validation as V;

    // ── Unique node IDs ──
    let mut seen_nodes = std::collections::HashSet::new();
    for n in &dto.nodes {
        if !seen_nodes.insert(n.id) {
            return Err(V(format!("duplicate node ID {}", n.id)));
        }
    }

    // ── Unique member IDs ──
    let mut seen_members = std::collections::HashSet::new();
    for m in &dto.members {
        if !seen_members.insert(m.id) {
            return Err(V(format!("duplicate member ID {}", m.id)));
        }
    }

    // ── Finite node coordinates ──
    for n in &dto.nodes {
        if !n.x.is_finite() || !n.y.is_finite() || !n.z.is_finite() {
            return Err(V(format!("node {} has non-finite coordinates", n.id)));
        }
    }

    // ── Valid member endpoints, no self-connection, no zero-length ──
    let node_exists = |id: u32| seen_nodes.contains(&id);
    for m in &dto.members {
        if m.node_i == m.node_j {
            return Err(V(format!(
                "member {} is self-connected (node_i == node_j == {})",
                m.id, m.node_i
            )));
        }
        if !node_exists(m.node_i) {
            return Err(V(format!(
                "member {} references nonexistent node_i {}",
                m.id, m.node_i
            )));
        }
        if !node_exists(m.node_j) {
            return Err(V(format!(
                "member {} references nonexistent node_j {}",
                m.id, m.node_j
            )));
        }
        let ni = dto.nodes.iter().find(|n| n.id == m.node_i).unwrap();
        let nj = dto.nodes.iter().find(|n| n.id == m.node_j).unwrap();
        let dx = nj.x - ni.x;
        let dy = nj.y - ni.y;
        let dz = nj.z - ni.z;
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        if len < 1e-12 {
            return Err(V(format!("member {} has zero length", m.id)));
        }
    }

    // ── Valid section parameters ──
    for m in &dto.members {
        for (label, val) in [
            ("E", m.e),
            ("G", m.g),
            ("area", m.area),
            ("Iy", m.iy),
            ("Iz", m.iz),
            ("J", m.j),
        ] {
            if !val.is_finite() {
                return Err(V(format!(
                    "member {} has non-finite section {}",
                    m.id, label
                )));
            }
            if val <= 0.0 {
                return Err(V(format!(
                    "member {} has non-positive section {} = {}",
                    m.id, label, val
                )));
            }
        }
    }

    // ── Valid reference vectors ──
    for m in &dto.members {
        if !m.ref_vec.iter().all(|v| v.is_finite()) {
            return Err(V(format!(
                "member {} has non-finite reference vector",
                m.id
            )));
        }
        let norm = (m.ref_vec[0] * m.ref_vec[0]
            + m.ref_vec[1] * m.ref_vec[1]
            + m.ref_vec[2] * m.ref_vec[2])
            .sqrt();
        if norm < 1e-12 {
            return Err(V(format!("member {} has zero reference vector", m.id)));
        }
        // Check not parallel to member axis.
        let ni = dto.nodes.iter().find(|n| n.id == m.node_i).unwrap();
        let nj = dto.nodes.iter().find(|n| n.id == m.node_j).unwrap();
        let axis = [nj.x - ni.x, nj.y - ni.y, nj.z - ni.z];
        let axis_norm = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        let axis_unit = [
            axis[0] / axis_norm,
            axis[1] / axis_norm,
            axis[2] / axis_norm,
        ];
        let ref_unit = [
            m.ref_vec[0] / norm,
            m.ref_vec[1] / norm,
            m.ref_vec[2] / norm,
        ];
        let cross = [
            axis_unit[1] * ref_unit[2] - axis_unit[2] * ref_unit[1],
            axis_unit[2] * ref_unit[0] - axis_unit[0] * ref_unit[2],
            axis_unit[0] * ref_unit[1] - axis_unit[1] * ref_unit[0],
        ];
        let sin_angle = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        if sin_angle < 1e-8 {
            return Err(V(format!(
                "member {} has reference vector parallel to member axis",
                m.id
            )));
        }
    }

    // ── Valid support references, no duplicates ──
    let mut seen_supports = std::collections::HashSet::new();
    for s in &dto.supports {
        if !node_exists(s.node_id) {
            return Err(V(format!(
                "support references nonexistent node {}",
                s.node_id
            )));
        }
        if !seen_supports.insert(s.node_id) {
            return Err(V(format!("duplicate support for node {}", s.node_id)));
        }
        for (i, dof) in s.dofs.iter().enumerate() {
            if let Some(v) = dof
                && !v.is_finite()
            {
                return Err(V(format!(
                    "support for node {} has non-finite DOF {}",
                    s.node_id, i
                )));
            }
        }
    }

    // ── Valid nodal loads, no duplicates ──
    let mut seen_loads = std::collections::HashSet::new();
    for l in &dto.nodal_loads {
        if !node_exists(l.node_id) {
            return Err(V(format!(
                "nodal load references nonexistent node {}",
                l.node_id
            )));
        }
        if !seen_loads.insert(l.node_id) {
            return Err(V(format!("duplicate nodal load for node {}", l.node_id)));
        }
        let load = NodalLoadSpec {
            fx: l.fx,
            fy: l.fy,
            fz: l.fz,
            mx: l.mx,
            my: l.my,
            mz: l.mz,
        };
        if !load.is_finite() {
            return Err(V(format!(
                "nodal load for node {} has non-finite values",
                l.node_id
            )));
        }
    }

    // ── ID counters must exceed all existing IDs ──
    for n in &dto.nodes {
        if dto.next_node_id <= n.id {
            return Err(V(format!(
                "next_node_id {} is not greater than existing node ID {}",
                dto.next_node_id, n.id
            )));
        }
    }
    for m in &dto.members {
        if dto.next_member_id <= m.id {
            return Err(V(format!(
                "next_member_id {} is not greater than existing member ID {}",
                dto.next_member_id, m.id
            )));
        }
    }

    Ok(())
}

// ── Serialization API ───────────────────────────────────────────────

/// A project loaded from disk: the structural model, the optional
/// Section-module state, and the typed application payload.
///
/// `section` is kept as a convenience alias of [`ProjectAppFileV1::section`]
/// so existing callers keep working unchanged.
pub struct LoadedProject {
    pub model: EditModel,
    pub section: Option<SectionDef>,
    /// Typed view/application state from a v5 `app` payload.
    ///
    /// Empty for v1–v4 files (except `section`, which those files stored at
    /// the top level).
    pub app: ProjectAppFileV1,
    /// Bridge warnings: fields the schema-v5 model could not carry losslessly.
    ///
    /// The same lines are also available from
    /// [`EditModel::load_warnings`], which the Analysis panel renders in its
    /// "Warnings / errors" list.  An empty list means the load was lossless.
    pub warnings: Vec<String>,
    /// Problems found while reading the `app` payload.
    ///
    /// A malformed or partially-invalid payload is **degraded**, not fatal:
    /// the model still loads, the offending view fields are skipped, and one
    /// short line is recorded here for the caller to surface.  Empty for a
    /// missing payload (v1–v4 and older v5 files) — that is a silent no-op.
    pub app_warnings: Vec<String>,
}

/// Serialize an EditModel to a v5 JSON string (no section/app state).
pub fn serialize_project(model: &EditModel) -> Result<String, PersistenceError> {
    serialize_project_with_section(model, None)
}

/// Serialize an EditModel plus optional Section-module state to v5 JSON.
pub fn serialize_project_with_section(
    model: &EditModel,
    section: Option<&SectionDef>,
) -> Result<String, PersistenceError> {
    serialize_project_with_app(model, &ProjectAppFileV1::from_section(section))
}

/// Serialize an EditModel plus a full typed application payload to v5 JSON.
///
/// The model is converted with [`model_bridge::to_model`] and validated
/// **before** serialization.  A model that cannot be represented losslessly
/// (apart from the documented support-list normalisation) or that fails
/// [`StructuralModel::validate`] is refused with
/// [`PersistenceError::Validation`] and every problem listed; nothing is
/// written.
///
/// If `app.active_case` is `None`, the model's current active case is stored
/// automatically (the active case is view state, not engineering data).
pub fn serialize_project_with_app(
    model: &EditModel,
    app: &ProjectAppFileV1,
) -> Result<String, PersistenceError> {
    let v5 = validated_v5_model(model)?;
    let mut app = app.clone();
    if app.active_case.is_none() {
        app.active_case = Some(model.active_case().0);
    }
    app.validate()?;
    let app_value =
        serde_json::to_value(&app).map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    let file = structural_model::ModelFile {
        version: SCHEMA_VERSION,
        model: v5,
        app: Some(app_value),
    };
    serde_json::to_string_pretty(&file).map_err(|e| PersistenceError::JsonError(e.to_string()))
}

/// Convert and validate an [`EditModel`] for writing.
///
/// Two independent gates:
///
/// 1. schema-v5 [`StructuralModel::validate`] must pass (engineering data);
/// 2. the forward bridge must not report lossy fields.  The only permitted
///    report is `support.free`, the documented normalisation of an
///    explicitly-free support entry (see [`V4_DROPPED_FIELDS`]).
///
/// Everything else still refuses the save, with every problem listed.  In
/// practice that is data schema v5 has no home for: a model that fails v5
/// validation (e.g. a zero-length member), a duplicate grounded-spring id in a
/// legacy model, and bridge-only shapes the app cannot produce (axial
/// trapezoidal, global-direction or projected member loads, a point position
/// outside `[0, 1]`).  Co-located point loads are **not** in this set: each
/// record is written as its own `MemberLoad` with its own `LoadId`.
fn validated_v5_model(model: &EditModel) -> Result<StructuralModel, PersistenceError> {
    let (v5, report) = model_bridge::to_model(model);
    if let Err(errors) = v5.validate() {
        let detail = errors
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join("; ");
        return Err(PersistenceError::Validation(format!(
            "structural model validation failed: {detail}"
        )));
    }
    let lossy: Vec<String> = report
        .unrepresented
        .iter()
        .filter(|entry| entry.field != "support.free")
        .map(|entry| format!("{} ({}): {}", entry.field, entry.count, entry.detail))
        .collect();
    if !lossy.is_empty() {
        return Err(PersistenceError::Validation(format!(
            "model cannot be written to schema v5 without losing data: {}",
            lossy.join("; ")
        )));
    }
    Ok(v5)
}

/// Deserialize a JSON string to an EditModel (dropping app/section state).
///
/// Supports v5 (current) and the legacy v1–v4 envelopes.
pub fn deserialize_project(json: &str) -> Result<EditModel, PersistenceError> {
    Ok(deserialize_loaded_project(json)?.model)
}

/// Deserialize a JSON string into a [`LoadedProject`].
///
/// * `version` → schema-v5 `ModelFile` → `validate()` → bridge → `app`;
/// * `format_version` 1–4 → the legacy DTO path (unchanged);
/// * any other version, or neither key, → an explicit error (no partial load).
pub fn deserialize_loaded_project(json: &str) -> Result<LoadedProject, PersistenceError> {
    let probe: serde_json::Value =
        serde_json::from_str(json).map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    let object = probe.as_object().ok_or_else(|| {
        PersistenceError::JsonError("project file must be a JSON object".to_string())
    })?;

    // A v5 file is self-describing with a numeric `version` key.
    if let Some(version) = object.get("version") {
        let found = version.as_u64().ok_or_else(|| {
            PersistenceError::JsonError("`version` must be an unsigned integer".to_string())
        })?;
        if found != u64::from(SCHEMA_VERSION) {
            return Err(PersistenceError::UnsupportedVersion {
                found: clamp_version(found),
                supported: SCHEMA_VERSION,
            });
        }
        return deserialize_v5(json);
    }

    // Legacy v1–v4 files use `format_version`.
    let Some(format_version) = object.get("format_version") else {
        return Err(PersistenceError::JsonError(
            "project file has neither `version` nor `format_version`; expected a v1–v5 file"
                .to_string(),
        ));
    };
    let found = format_version.as_u64().ok_or_else(|| {
        PersistenceError::JsonError("`format_version` must be an unsigned integer".to_string())
    })?;

    match found {
        1 => {
            let file: ProjectFileV1 = serde_json::from_str(json)
                .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
            let (model, warnings) = dto_to_model_bridged(&file.model)?;
            Ok(legacy_loaded(model, None, warnings))
        }
        2 => {
            let file: ProjectFileV2 = serde_json::from_str(json)
                .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
            let (model, warnings) = dto_v2_to_model_bridged(&file.model)?;
            Ok(legacy_loaded(model, None, warnings))
        }
        3 => {
            let file: ProjectFileV3 = serde_json::from_str(json)
                .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
            let (model, warnings) = dto_v3_to_model_bridged(&file.model)?;
            Ok(legacy_loaded(model, file.section, warnings))
        }
        4 => {
            let file: ProjectFileV4 = serde_json::from_str(json)
                .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
            let (model, warnings) = dto_v4_to_model_bridged(&file.model)?;
            Ok(legacy_loaded(model, file.section, warnings))
        }
        _ => Err(PersistenceError::UnsupportedVersion {
            found: clamp_version(found),
            supported: CURRENT_FORMAT_VERSION,
        }),
    }
}

/// Read the current v5 `ModelFile` envelope.
fn deserialize_v5(json: &str) -> Result<LoadedProject, PersistenceError> {
    let file = structural_model::ModelFile::from_json(json).map_err(|error| match error {
        structural_model::ModelFileError::UnsupportedSchemaVersion { found, supported } => {
            PersistenceError::UnsupportedVersion {
                found: clamp_version(found),
                supported,
            }
        }
        other => PersistenceError::JsonError(other.to_string()),
    })?;

    if let Err(errors) = file.model.validate() {
        let detail = errors
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join("; ");
        return Err(PersistenceError::Validation(format!(
            "structural model validation failed: {detail}"
        )));
    }

    let mut model = EditModel::new();
    let report = model_bridge::apply_to_edit(&mut model, &file.model)
        .map_err(|error| PersistenceError::Validation(format!("model bridge failed: {error}")))?;
    let mut warnings = report.lines();

    // A bad app payload is view state only: degrade it field by field and
    // keep the engineering model.  A *missing* payload is a silent no-op
    // (every v1–v4 file and every older v5 file).
    let (app, app_warnings) = parse_app(file.app);
    if let Some(case) = app.active_case
        && model.set_active_case(LoadCaseId(case)).is_err()
    {
        warnings.push(format!(
            "app.active_case {case} does not exist in the model; the first load case is active"
        ));
    }
    model.set_load_warnings(warnings.clone());

    Ok(LoadedProject {
        model,
        section: app.section.clone(),
        app,
        warnings,
        app_warnings,
    })
}

fn legacy_loaded(
    model: EditModel,
    section: Option<SectionDef>,
    warnings: Vec<String>,
) -> LoadedProject {
    let app = ProjectAppFileV1::from_section(section.as_ref());
    LoadedProject {
        model,
        section,
        app,
        warnings,
        app_warnings: Vec::new(),
    }
}

/// Read the `app` payload **field by field**, degrading bad fields to absent.
///
/// The payload is view/application state only, so one malformed field must
/// never fail the whole project open.  Every field is therefore parsed
/// independently:
///
/// * a missing (or `null`) key is a silent no-op;
/// * a key of the wrong shape is skipped and reported in the returned
///   warnings;
/// * a parsed but non-finite camera / scale, an out-of-range enum index, or a
///   non-finite dock height is also skipped and reported.
///
/// The result is always safe for the caller to apply.  A completely missing
/// `app` produces no warnings at all.
fn parse_app(value: Option<serde_json::Value>) -> (ProjectAppFileV1, Vec<String>) {
    let mut app = ProjectAppFileV1::default();
    let mut warnings = Vec::new();
    let Some(value) = value else {
        return (app, warnings);
    };
    if value.is_null() {
        return (app, warnings);
    }
    let Some(object) = value.as_object() else {
        warnings.push("`app` is not a JSON object; view settings were not restored".to_string());
        return (app, warnings);
    };

    // A `null` optional field means "absent" (the same as the derive would
    // read), not a malformed value.
    let field = |key: &str| object.get(key).filter(|value| !value.is_null()).cloned();

    if let Some(raw) = field("section") {
        match serde_json::from_value::<SectionDef>(raw) {
            Ok(section) => app.section = Some(section),
            Err(error) => warnings.push(format!(
                "app.section is invalid ({error}); the Section definition was not restored"
            )),
        }
    }

    if let Some(raw) = field("camera") {
        match serde_json::from_value::<CameraFileV1>(raw) {
            Ok(camera) if camera.is_finite() => app.camera = Some(camera),
            Ok(_) => warnings.push(
                "app.camera contains a non-finite value; the camera was not restored".to_string(),
            ),
            Err(error) => warnings.push(format!(
                "app.camera is invalid ({error}); the camera was not restored"
            )),
        }
    }

    if let Some(raw) = field("display") {
        match serde_json::from_value::<DisplayFileV1>(raw) {
            Ok(display) => match display.to_display() {
                Ok(_) => app.display = Some(display),
                Err(detail) => warnings.push(format!(
                    "app.display is invalid ({detail}); display settings were not restored"
                )),
            },
            Err(error) => warnings.push(format!(
                "app.display is invalid ({error}); display settings were not restored"
            )),
        }
    }

    if let Some(raw) = field("module") {
        match serde_json::from_value::<String>(raw) {
            Ok(module) => app.module = Some(module),
            Err(error) => warnings.push(format!(
                "app.module is invalid ({error}); the work module was not restored"
            )),
        }
    }

    if let Some(raw) = field("dock") {
        match serde_json::from_value::<DockFileV1>(raw) {
            Ok(mut dock) => {
                if let Some(height) = dock.height
                    && !height.is_finite()
                {
                    warnings.push(
                        "app.dock.height is not finite; the dock height was not restored"
                            .to_string(),
                    );
                    dock.height = None;
                }
                app.dock = Some(dock);
            }
            Err(error) => warnings.push(format!(
                "app.dock is invalid ({error}); dock settings were not restored"
            )),
        }
    }

    if let Some(raw) = field("active_case") {
        match serde_json::from_value::<u32>(raw) {
            Ok(case) => app.active_case = Some(case),
            Err(error) => warnings.push(format!(
                "app.active_case is invalid ({error}); the first load case stays active"
            )),
        }
    }

    if let Some(raw) = field("saved_views") {
        match serde_json::from_value::<Vec<NamedViewFileV1>>(raw) {
            Ok(views) => app.saved_views = views,
            Err(error) => warnings.push(format!(
                "app.saved_views is invalid ({error}); named views were not restored"
            )),
        }
    }

    if let Some(raw) = field("analysis_kind") {
        match serde_json::from_value::<AnalysisKind>(raw) {
            Ok(kind) => app.analysis_kind = Some(kind),
            Err(error) => warnings.push(format!(
                "app.analysis_kind is invalid ({error}); the analysis type was not restored"
            )),
        }
    }

    if let Some(raw) = field("solver_backend") {
        match serde_json::from_value::<SolverBackend>(raw) {
            Ok(backend) => app.solver_backend = Some(backend),
            Err(error) => warnings.push(format!(
                "app.solver_backend is invalid ({error}); the solver backend was not restored"
            )),
        }
    }

    if let Some(raw) = field("four_view") {
        match serde_json::from_value::<bool>(raw) {
            Ok(four_view) => app.four_view = Some(four_view),
            Err(error) => warnings.push(format!(
                "app.four_view is invalid ({error}); the four-view flag was not restored"
            )),
        }
    }

    if let Some(raw) = field("lateral_load") {
        match serde_json::from_value::<LateralLoadFileV1>(raw) {
            Ok(lateral) => app.lateral_load = Some(lateral),
            Err(error) => warnings.push(format!(
                "app.lateral_load is invalid ({error}); lateral load settings were not restored"
            )),
        }
    }

    (app, warnings)
}

fn clamp_version(found: u64) -> u32 {
    u32::try_from(found).unwrap_or(u32::MAX)
}

/// Write `contents` to `path` via a sibling temporary file, then rename.
///
/// # Mechanism and crash safety
///
/// 1. create the parent directory if needed;
/// 2. write `.{file_name}.tmp` **in the same directory** (same filesystem),
///    then `sync_all()` it so the bytes are on disk;
/// 3. `std::fs::rename(tmp, path)`.
///
/// On Windows `std::fs::rename` maps to `MoveFileExW` with
/// `MOVEFILE_REPLACE_EXISTING`, so an existing target is replaced (it fails
/// if the target is a directory or is open by another process).  The
/// replacement is atomic on NTFS for a same-volume rename; a crash before the
/// rename leaves the old file intact and at worst a stray temp file.  The temp
/// file is removed on any failure.
fn write_atomic(path: &Path, contents: &str) -> Result<(), PersistenceError> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent).map_err(|e| PersistenceError::IoError(e.to_string()))?;
    }

    let mut tmp_path = path.to_path_buf();
    let file_name = path
        .file_name()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_else(|| "tmp".to_string());
    tmp_path.set_file_name(format!(".{file_name}.tmp"));

    let result = (|| -> std::io::Result<()> {
        use std::io::Write;
        let mut file = std::fs::File::create(&tmp_path)?;
        file.write_all(contents.as_bytes())?;
        file.sync_all()?;
        drop(file);
        std::fs::rename(&tmp_path, path)
    })();

    if let Err(error) = result {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(PersistenceError::IoError(error.to_string()));
    }

    Ok(())
}

/// Save an EditModel to a `.saproject` file (no section/app state).
pub fn save_project(path: &Path, model: &EditModel) -> Result<(), PersistenceError> {
    save_project_with_section(path, model, None)
}

/// Save an EditModel plus optional Section-module state to a `.saproject` file.
///
/// Validates before writing, then writes atomically (see [`write_atomic`]).
pub fn save_project_with_section(
    path: &Path,
    model: &EditModel,
    section: Option<&SectionDef>,
) -> Result<(), PersistenceError> {
    save_project_with_app(path, model, &ProjectAppFileV1::from_section(section))
}

/// Save an EditModel plus a full typed application payload to a `.saproject`
/// file.  This is the complete v5 write path.
pub fn save_project_with_app(
    path: &Path,
    model: &EditModel,
    app: &ProjectAppFileV1,
) -> Result<(), PersistenceError> {
    let json = serialize_project_with_app(model, app)?;
    write_atomic(path, &json)
}

/// Load an EditModel from a `.saproject` file (dropping app/section state).
pub fn load_project(path: &Path) -> Result<EditModel, PersistenceError> {
    Ok(load_project_with_section(path)?.model)
}

/// Load a [`LoadedProject`] (model + section + typed app state) from a file.
///
/// Reads and validates the file fully before returning.  Does not modify any
/// existing model — the caller is responsible for transactional replacement.
pub fn load_project_with_section(path: &Path) -> Result<LoadedProject, PersistenceError> {
    let contents =
        std::fs::read_to_string(path).map_err(|e| PersistenceError::IoError(e.to_string()))?;
    let loaded = deserialize_loaded_project(&contents)?;
    // The message dock gets these through `EditModel::load_warnings` (rendered
    // by the Analysis panel); mirror them to the process log as well so a
    // headless/CI run still sees that the load was not lossless.
    for warning in &loaded.warnings {
        eprintln!("project load warning: {warning}");
    }
    for warning in &loaded.app_warnings {
        eprintln!("project app warning: {warning}");
    }
    Ok(loaded)
}

// ── Project path resolution (Open / Save) ────────────────────────────

/// Choose the project path for an Open / Save operation.
///
/// A non-empty `typed` path (exactly what the user entered in the "Project
/// file" field) always wins; otherwise the caller-provided `known` path — the
/// current project path, or the one remembered from a previous session — is
/// used.  Returns `None` when neither is usable, so the caller can instead
/// guide the user to enter a path (rather than dead-ending with an error).
///
/// Whitespace-only input counts as empty.  This is the single, testable rule
/// behind "Open / Save never dead-end".
pub fn choose_project_path(typed: &str, known: Option<&Path>) -> Option<PathBuf> {
    let typed = typed.trim();
    if !typed.is_empty() {
        Some(PathBuf::from(typed))
    } else {
        known.map(Path::to_path_buf)
    }
}

// ── App settings ─────────────────────────────────────────────────────

/// Window geometry persisted between sessions (in egui points).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WindowPrefs {
    pub width: f32,
    pub height: f32,
}

/// Application settings persisted outside of any project.
///
/// Kept deliberately small: the chrome theme plus the cheaply captured window
/// size.  The **layout preset** (panel widths / dock height / collapsed
/// flags) is stored alongside these fields in the same file under the
/// `"layout"` key — see [`LayoutPrefs`], [`save_layout`] and
/// [`load_layout_or_default`].  It is kept as a separate top-level key (not a
/// field of this struct) so that both writers cooperate without either
/// clobbering the other's keys.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AppSettings {
    /// egui chrome theme (`true` = dark).
    #[serde(default = "default_dark_mode")]
    pub dark_mode: bool,
    /// Last window size, if known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub window: Option<WindowPrefs>,
    /// Path of the most recently opened / saved project, if any.
    ///
    /// Additive, optional field: skipped when `None` (so settings files
    /// written before this field existed stay byte-for-byte unchanged) and
    /// defaulting to `None` when absent (so old files still load).  It lets
    /// **Open** / **Save** work immediately on the next launch — and prefills
    /// the "Project file" path field — instead of dead-ending with "no file
    /// path".
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_project_path: Option<String>,
    /// UI language (`En` / `Zh`); absent → English.
    ///
    /// Additive, optional: skipped when `None`, so settings files written
    /// before this field existed load unchanged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lang: Option<String>,
    /// Unit system chosen with "set as default" in the Unit System dialog.
    ///
    /// Additive, optional: skipped when None, defaulting to the SI system
    /// when absent (old settings files load unchanged).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub units: Option<UnitSystemFileV1>,
}

/// Unit system as persisted in the settings file.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UnitSystemFileV1 {
    pub length: String,
    pub force: String,
    pub energy: String,
    pub temperature: String,
}

impl UnitSystemFileV1 {
    /// Encode a live unit system.
    pub fn encode(units: crate::units::UnitSystem) -> Self {
        Self {
            length: units.length.label().to_string(),
            force: units.force.label().to_string(),
            energy: units.energy.label().to_string(),
            temperature: format!("{:?}", units.temperature),
        }
    }

    /// Decode into a live unit system; unknown labels fall back to SI.
    pub fn decode(&self) -> crate::units::UnitSystem {
        use crate::units::{EnergyUnit, ForceUnit, LengthUnit, TempUnit, UnitSystem};
        let find =
            |want: &str, all: &[&str], si: &str| -> bool { want == si || all.contains(&want) };
        let _ = find;
        let length = ["m", "cm", "mm", "ft", "in"]
            .iter()
            .find(|l| **l == self.length)
            .map(|l| match *l {
                "cm" => LengthUnit::Cm,
                "mm" => LengthUnit::Mm,
                "ft" => LengthUnit::Ft,
                "in" => LengthUnit::In,
                _ => LengthUnit::M,
            })
            .unwrap_or(LengthUnit::M);
        let force = ["N", "kN", "kgf", "tonf", "lbf", "kips"]
            .iter()
            .find(|f| **f == self.force)
            .map(|f| match *f {
                "N" => ForceUnit::N,
                "kN" => ForceUnit::Kn,
                "kgf" => ForceUnit::Kgf,
                "tonf" => ForceUnit::Tonf,
                "lbf" => ForceUnit::Lbf,
                _ => ForceUnit::Kips,
            })
            .unwrap_or(ForceUnit::N);
        let energy = ["cal", "kcal", "J", "kJ", "Btu"]
            .iter()
            .find(|e| **e == self.energy)
            .map(|e| match *e {
                "cal" => EnergyUnit::Cal,
                "kcal" => EnergyUnit::Kcal,
                "J" => EnergyUnit::J,
                "kJ" => EnergyUnit::Kj,
                _ => EnergyUnit::Btu,
            })
            .unwrap_or(EnergyUnit::J);
        let temperature = match self.temperature.as_str() {
            "Fahrenheit" => TempUnit::Fahrenheit,
            _ => TempUnit::Celsius,
        };
        UnitSystem {
            length,
            force,
            energy,
            temperature,
        }
    }
}

/// Dark chrome is the historical default.
fn default_dark_mode() -> bool {
    true
}

impl Default for AppSettings {
    fn default() -> Self {
        Self {
            dark_mode: default_dark_mode(),
            window: None,
            last_project_path: None,
            lang: None,
            units: None,
        }
    }
}

/// Persisted panel layout preset (additive extension of the settings file).
///
/// Stored under the `"layout"` key of the settings file, next to
/// [`AppSettings`].  Every field is `#[serde(default)]`, so an older settings
/// file without the key (or without individual fields) loads cleanly with
/// defaults.  Widths / heights are `Option`: `None` means "never captured",
/// and the panels fall back to their window-fraction defaults.
///
/// The **theme** is deliberately *not* duplicated here — it already lives in
/// [`AppSettings::dark_mode`], which stays the single source of truth (the
/// theme is written by the settings save path on every toggle).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct LayoutPrefs {
    /// Width of the left Project panel (points).
    #[serde(default)]
    pub tree_width: Option<f32>,
    /// Width of the right inspector panel (points).
    #[serde(default)]
    pub inspector_width: Option<f32>,
    /// Height of the bottom Output dock (points).
    #[serde(default)]
    pub dock_height: Option<f32>,
    /// Whether the left Project panel is collapsed (Phase 159-B).
    ///
    /// Additive, `#[serde(default)]` field: a settings file written before
    /// this field existed still loads (defaulting to `false`, i.e. visible).
    #[serde(default)]
    pub tree_collapsed: bool,
    /// Whether the right inspector panel is collapsed.
    #[serde(default)]
    pub inspector_collapsed: bool,
    /// Whether the bottom dock is collapsed.
    #[serde(default)]
    pub dock_collapsed: bool,
    /// Active right-panel mode (Phase 159-D), stored as an index into the UI's
    /// `RightPanelMode::ALL` list.
    ///
    /// Additive, `#[serde(default)]`, `Option`: settings files written before
    /// this field load with `None`, and an out-of-range value is tolerated by
    /// the reader (which falls back to the default mode).
    ///
    /// A legacy settings file may still carry the retired `workspace_tab` key
    /// (the centre is now driven by the work module, so that view state is no
    /// longer persisted): this struct does **not** use `deny_unknown_fields`,
    /// so such a key is simply ignored on load.
    #[serde(default)]
    pub right_panel_mode: Option<u8>,
    /// Active left Tree-Menu tab (MIDAS Gen NX operation model), stored as an
    /// index into the UI's `TreeTab::ALL` list.
    ///
    /// Additive, `#[serde(default)]`, `Option`: settings files written before
    /// this field load with `None` (defaulting to the Menu tab), and an
    /// out-of-range value is tolerated by the reader.
    #[serde(default)]
    pub left_tree_tab: Option<u8>,
}

/// The per-user settings file path.
///
/// Resolved without any extra dependency:
///
/// * Windows: `%APPDATA%\section-properties\settings.json`
/// * otherwise: `$XDG_CONFIG_HOME/section-properties/settings.json`, or
///   `$HOME/.config/section-properties/settings.json`
/// * fallback (neither env var set): `section-properties-settings.json` in the
///   current working directory.
pub fn settings_path() -> PathBuf {
    let base = if cfg!(windows) {
        std::env::var_os("APPDATA").map(PathBuf::from)
    } else {
        std::env::var_os("XDG_CONFIG_HOME")
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))
    };
    match base {
        Some(dir) => dir.join("section-properties").join("settings.json"),
        None => PathBuf::from("section-properties-settings.json"),
    }
}

/// Load settings from `path`, falling back to [`AppSettings::default`].
///
/// A *missing* file is not an error (first run) and produces no warning.  A
/// file that exists but cannot be read or parsed also yields defaults, but the
/// problem is returned as the second tuple element so the caller can surface
/// it (e.g. in the message dock) rather than silently swallowing it.
pub fn load_settings_or_default(path: &Path) -> (AppSettings, Option<String>) {
    match std::fs::read_to_string(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => (AppSettings::default(), None),
        Err(e) => (
            AppSettings::default(),
            Some(format!("could not read {} ({e})", path.display())),
        ),
        Ok(text) => match serde_json::from_str::<AppSettings>(&text) {
            Ok(settings) => (settings, None),
            Err(e) => (
                AppSettings::default(),
                Some(format!("settings file {} is corrupt ({e})", path.display())),
            ),
        },
    }
}

/// Save settings to `path` (creating the parent directory if needed).
///
/// The additive `"layout"` and `"materials"` keys written by [`save_layout`]
/// and [`save_materials`] are preserved: this function serializes the
/// [`AppSettings`] fields and re-attaches any existing values, so the writers
/// never clobber each other.
pub fn save_settings(path: &Path, settings: &AppSettings) -> Result<(), PersistenceError> {
    let mut json =
        serde_json::to_value(settings).map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    if let Some(obj) = json.as_object_mut() {
        for key in ["layout", "materials"] {
            if let Some(value) = read_key_value(path, key) {
                obj.insert(key.to_string(), value);
            }
        }
    }
    let text = serde_json::to_string_pretty(&json)
        .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    write_atomic(path, &text)
}

/// Load the persisted layout preset from the settings file at `path`.
///
/// A **missing** `"layout"` key (every settings file written before layout
/// presets existed) is not an error and yields [`LayoutPrefs::default`].  A
/// key that is present but malformed also yields defaults, with the problem
/// returned as the second tuple element so the caller can surface it rather
/// than silently swallow it.
pub fn load_layout_or_default(path: &Path) -> (LayoutPrefs, Option<String>) {
    match read_layout_value(path) {
        None => (LayoutPrefs::default(), None),
        Some(value) => match serde_json::from_value::<LayoutPrefs>(value) {
            Ok(layout) => (layout, None),
            Err(e) => (
                LayoutPrefs::default(),
                Some(format!(
                    "settings file {} has an invalid layout ({e})",
                    path.display()
                )),
            ),
        },
    }
}

/// Merge `layout` into the settings file at `path` (read-modify-write,
/// atomic).
///
/// The existing `dark_mode` / `window` keys are preserved; a file that is
/// missing or does not parse as a JSON object starts fresh with just the
/// layout key.
pub fn save_layout(path: &Path, layout: &LayoutPrefs) -> Result<(), PersistenceError> {
    let mut root = read_or_new_object(path);
    let value =
        serde_json::to_value(layout).map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    if let Some(obj) = root.as_object_mut() {
        obj.insert("layout".to_string(), value);
    }
    let text = serde_json::to_string_pretty(&root)
        .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    write_atomic(path, &text)
}

/// Read the raw `"layout"` JSON value out of the settings file, if the file
/// exists, parses as an object and carries the key.
fn read_layout_value(path: &Path) -> Option<serde_json::Value> {
    read_key_value(path, "layout")
}

/// Read a raw top-level JSON value out of the settings file, if the file
/// exists, parses as an object and carries the key.
fn read_key_value(path: &Path, key: &str) -> Option<serde_json::Value> {
    let text = std::fs::read_to_string(path).ok()?;
    let value: serde_json::Value = serde_json::from_str(&text).ok()?;
    value.as_object()?.get(key).cloned()
}

/// Load the persisted user material library from the settings file at `path`.
///
/// A **missing** `"materials"` key (any file written before the library
/// existed) yields an empty library with no warning.  A key that is present
/// but malformed yields an empty library, with the problem returned as the
/// second tuple element so the caller can surface it.
pub fn load_materials_or_default(
    path: &Path,
) -> (crate::materials::MaterialLibrary, Option<String>) {
    match read_key_value(path, "materials") {
        None => (crate::materials::MaterialLibrary::default(), None),
        Some(value) => match serde_json::from_value::<crate::materials::MaterialLibrary>(value) {
            Ok(lib) => (lib, None),
            Err(e) => (
                crate::materials::MaterialLibrary::default(),
                Some(format!(
                    "settings file {} has an invalid material library ({e})",
                    path.display()
                )),
            ),
        },
    }
}

/// Merge the user material `library` into the settings file at `path`
/// (read-modify-write, atomic).
///
/// Every other key (`dark_mode`, `layout`, …) is preserved.
pub fn save_materials(
    path: &Path,
    library: &crate::materials::MaterialLibrary,
) -> Result<(), PersistenceError> {
    let mut root = read_or_new_object(path);
    let value =
        serde_json::to_value(library).map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    if let Some(obj) = root.as_object_mut() {
        obj.insert("materials".to_string(), value);
    }
    let text = serde_json::to_string_pretty(&root)
        .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    write_atomic(path, &text)
}

/// Read the settings file as a JSON object, or start a fresh empty object.
fn read_or_new_object(path: &Path) -> serde_json::Value {
    match std::fs::read_to_string(path) {
        Ok(text) => match serde_json::from_str::<serde_json::Value>(&text) {
            Ok(serde_json::Value::Object(map)) => serde_json::Value::Object(map),
            _ => serde_json::Value::Object(serde_json::Map::new()),
        },
        Err(_) => serde_json::Value::Object(serde_json::Map::new()),
    }
}

// ── Tests ────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::{EditModel, MemberId, NodalLoadSpec, SupportSpec};
    use crate::section_def::{MaterialPreset, SectionKind, SectionMaterial, SectionParams};

    fn sample_model() -> EditModel {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_member_section(MemberId(0), 200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(b, SupportSpec::pinned()).unwrap();
        m.set_nodal_load(
            b,
            NodalLoadSpec {
                fx: 0.0,
                fy: 0.0,
                fz: -1000.0,
                mx: 0.0,
                my: 0.0,
                mz: 0.0,
            },
        )
        .unwrap();
        m
    }

    #[test]
    fn round_trip_empty() {
        let m = EditModel::new();
        let json = serialize_project(&m).unwrap();
        let m2 = deserialize_project(&json).unwrap();
        assert_eq!(m2.nodes().len(), 0);
        assert_eq!(m2.members().len(), 0);
        assert_eq!(m2.next_node_id(), 0);
        assert_eq!(m2.next_member_id(), 0);
    }

    #[test]
    fn round_trip_sample() {
        let m = sample_model();
        let json = serialize_project(&m).unwrap();
        let m2 = deserialize_project(&json).unwrap();

        assert_eq!(m2.nodes().len(), 2);
        assert_eq!(m2.members().len(), 1);
        assert_eq!(m2.supports().len(), 2);
        assert_eq!(m2.nodal_loads().len(), 1);

        assert_eq!(m2.nodes()[0].id, m.nodes()[0].id);
        assert_eq!(m2.nodes()[1].id, m.nodes()[1].id);
        assert_eq!(m2.members()[0].id, m.members()[0].id);
        assert_eq!(m2.next_node_id(), m.next_node_id());
        assert_eq!(m2.next_member_id(), m.next_member_id());
    }

    #[test]
    fn round_trip_connectors() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.add_spring(a, b, SpringStiffness::axial(1.0e6), [0.0, 0.0, 1.0])
            .unwrap();
        m.add_ground_spring(c, 3, 5.0e5).unwrap();

        let json = serialize_project(&m).unwrap();
        let m2 = deserialize_project(&json).unwrap();
        assert_eq!(m2.springs().len(), 1);
        assert_eq!(m2.ground_springs().len(), 1);
        let s = m2.springs()[0];
        assert_eq!(s.node_i, a);
        assert_eq!(s.node_j, b);
        assert!((s.stiffness.axial - 1.0e6).abs() < 1e-9);
        let g = m2.ground_springs()[0];
        assert_eq!(g.node, c);
        assert_eq!(g.dof, 3);
        assert_eq!(m2.next_connector_id(), m.next_connector_id());
    }

    #[test]
    fn deserialize_rejects_connector_with_missing_node() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.add_spring(a, b, SpringStiffness::axial(1.0e6), [0.0, 0.0, 1.0])
            .unwrap();
        let json = serialize_project(&m).unwrap();
        // Point the v5 connector at a node that does not exist.
        let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
        value["model"]["connectors"][0]["end"] = serde_json::json!(42);
        let broken = serde_json::to_string(&value).unwrap();
        assert!(deserialize_project(&broken).is_err());
    }

    #[test]
    fn stable_id_preservation() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0, 0.0).unwrap();
        m.delete_node(b).unwrap();
        let d = m.add_node(3.0, 0.0, 0.0).unwrap();

        let json = serialize_project(&m).unwrap();
        let m2 = deserialize_project(&json).unwrap();

        let ids: Vec<u32> = m2.nodes().iter().map(|n| n.id.0).collect();
        assert!(ids.contains(&a.0));
        assert!(!ids.contains(&b.0));
        assert!(ids.contains(&c.0));
        assert!(ids.contains(&d.0));
        assert_eq!(m2.next_node_id(), m.next_node_id());
    }

    #[test]
    fn deterministic_serialization() {
        let m = sample_model();
        let j1 = serialize_project(&m).unwrap();
        let j2 = serialize_project(&m).unwrap();
        assert_eq!(j1, j2);
    }

    #[test]
    fn unsupported_version_rejected() {
        let json = r#"{"format_version":99,"model":{"next_node_id":0,"next_member_id":0,"nodes":[],"members":[],"supports":[],"nodal_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::UnsupportedVersion { .. }));
    }

    #[test]
    fn malformed_json_rejected() {
        let json = r#"{"format_version":1,"model":invalid}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::JsonError(_)));
    }

    #[test]
    fn duplicate_node_id_rejected() {
        let json = r#"{"format_version":1,"model":{"next_node_id":2,"next_member_id":0,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":0,"x":1.0,"y":0.0,"z":0.0}],"members":[],"supports":[],"nodal_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::Validation(_)));
    }

    #[test]
    fn missing_member_endpoint_rejected() {
        let json = r#"{"format_version":1,"model":{"next_node_id":1,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":5,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::Validation(_)));
    }

    #[test]
    fn invalid_section_rejected() {
        let json = r#"{"format_version":1,"model":{"next_node_id":2,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":1.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":-1.0,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::Validation(_)));
    }

    #[test]
    fn invalid_ref_vec_rejected() {
        let json = r#"{"format_version":1,"model":{"next_node_id":2,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":1.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,0.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::Validation(_)));
    }

    #[test]
    fn invalid_support_reference_rejected() {
        let json = r#"{"format_version":1,"model":{"next_node_id":1,"next_member_id":0,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0}],"members":[],"supports":[{"node_id":5,"dofs":[null,null,null,null,null,null]}],"nodal_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::Validation(_)));
    }

    #[test]
    fn duplicate_support_rejected() {
        let json = r#"{"format_version":1,"model":{"next_node_id":1,"next_member_id":0,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0}],"members":[],"supports":[{"node_id":0,"dofs":[0.0,0.0,0.0,0.0,0.0,0.0]},{"node_id":0,"dofs":[0.0,0.0,0.0,null,null,null]}],"nodal_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::Validation(_)));
    }

    #[test]
    fn next_id_below_existing_rejected() {
        let json = r#"{"format_version":1,"model":{"next_node_id":1,"next_member_id":0,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":2,"x":1.0,"y":0.0,"z":0.0}],"members":[],"supports":[],"nodal_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::Validation(_)));
    }

    #[test]
    fn filesystem_round_trip() {
        let dir = std::env::temp_dir();
        let path = dir.join("test_saproject_phase150.saproject");

        let m = sample_model();
        save_project(&path, &m).unwrap();
        let m2 = load_project(&path).unwrap();

        assert_eq!(m2.nodes().len(), 2);
        assert_eq!(m2.members().len(), 1);
        assert_eq!(m2.nodes()[0].id, m.nodes()[0].id);
        assert_eq!(m2.members()[0].id, m.members()[0].id);

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn failed_load_preserves_existing_file() {
        let dir = std::env::temp_dir();
        let path_good = dir.join("test_good_phase150.saproject");
        let path_bad = dir.join("test_bad_phase150.saproject");

        let m = sample_model();
        save_project(&path_good, &m).unwrap();
        std::fs::write(&path_bad, b"not valid json").unwrap();

        assert!(load_project(&path_bad).is_err());
        let m2 = load_project(&path_good).unwrap();
        assert_eq!(m2.nodes().len(), 2);

        let _ = std::fs::remove_file(&path_good);
        let _ = std::fs::remove_file(&path_bad);
    }

    // ── App settings ─────────────────────────────────────────────────

    #[test]
    fn settings_round_trip() {
        let path = std::env::temp_dir().join("test_settings_round_trip.json");
        let _ = std::fs::remove_file(&path);
        let settings = AppSettings {
            dark_mode: false,
            window: Some(WindowPrefs {
                width: 1280.0,
                height: 720.0,
            }),
            last_project_path: None,
            lang: None,
            units: None,
        };
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, settings);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn settings_default_when_missing() {
        let path = std::env::temp_dir().join("test_settings_missing_xyz.json");
        let _ = std::fs::remove_file(&path);
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none(), "missing file must not warn");
        assert_eq!(loaded, AppSettings::default());
        assert!(loaded.dark_mode, "default theme is dark");
        assert!(loaded.window.is_none());
    }

    #[test]
    fn settings_corrupt_file_falls_back_with_warning() {
        let path = std::env::temp_dir().join("test_settings_corrupt.json");
        std::fs::write(&path, b"{ this is not json").unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert_eq!(loaded, AppSettings::default());
        assert!(
            warning.is_some(),
            "corrupt file must be reported, not masked"
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn settings_partial_json_uses_field_defaults() {
        // Only `window` present → `dark_mode` falls back to the dark default.
        let path = std::env::temp_dir().join("test_settings_partial.json");
        std::fs::write(&path, br#"{"window":{"width":800.0,"height":600.0}}"#).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert!(loaded.dark_mode);
        assert_eq!(
            loaded.window,
            Some(WindowPrefs {
                width: 800.0,
                height: 600.0
            })
        );
        let _ = std::fs::remove_file(&path);
    }

    /// The UI language survives a settings round trip; an old settings file
    /// without the key defaults to English.
    #[test]
    fn settings_round_trip_the_language() {
        use crate::i18n::Lang;
        let path = std::env::temp_dir().join("test_settings_lang.json");
        let _ = std::fs::remove_file(&path);

        let settings = AppSettings {
            dark_mode: true,
            window: None,
            last_project_path: None,
            lang: Some(Lang::Zh.key().to_string()),
            units: None,
        };
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded.lang.as_deref(), Some("Zh"));
        assert_eq!(
            loaded.lang.as_deref().and_then(Lang::from_key),
            Some(Lang::Zh)
        );

        // A legacy file (no `lang` key) loads with the English default.
        let legacy = r#"{"dark_mode":true}"#;
        std::fs::write(&path, legacy).unwrap();
        let (loaded, _) = load_settings_or_default(&path);
        assert!(loaded.lang.is_none());
        let _ = std::fs::remove_file(&path);
    }

    /// The chosen unit system survives a settings round trip; an old settings
    /// file without the key simply yields the SI default.
    #[test]
    fn settings_round_trip_the_unit_system() {
        use crate::units::{ForceUnit, LengthUnit, TempUnit, UnitSystem};
        let path = std::env::temp_dir().join("test_settings_units.json");
        let _ = std::fs::remove_file(&path);

        let units = UnitSystem {
            length: LengthUnit::Mm,
            force: ForceUnit::Kn,
            ..UnitSystem::SI
        };
        assert_eq!(units.temperature, TempUnit::Celsius);
        let encoded = UnitSystemFileV1::encode(units);
        let settings = AppSettings {
            dark_mode: true,
            window: None,
            last_project_path: None,
            lang: None,
            units: Some(encoded.clone()),
        };
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded.units, Some(encoded));
        assert_eq!(loaded.units.as_ref().unwrap().decode(), units);

        // A legacy file (no `units` key) loads with the SI default.
        let legacy = r#"{"dark_mode":true}"#;
        std::fs::write(&path, legacy).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert!(loaded.units.is_none());
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn settings_remember_the_last_project_path() {
        let path = std::env::temp_dir().join("test_settings_last_path.json");
        let _ = std::fs::remove_file(&path);
        let settings = AppSettings {
            dark_mode: true,
            window: None,
            last_project_path: Some("D:/models/portal_frame.saproject".to_string()),
            lang: None,
            units: None,
        };
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(
            loaded.last_project_path.as_deref(),
            Some("D:/models/portal_frame.saproject")
        );

        // A settings file written before this field existed still loads, with
        // the path defaulting to `None`.
        std::fs::write(&path, br#"{"dark_mode":false}"#).unwrap();
        let (legacy, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(legacy.last_project_path, None);

        let _ = std::fs::remove_file(&path);
    }

    // ── Project path resolution (Open / Save) ────────────────────────────

    #[test]
    fn choose_project_path_prefers_the_typed_path() {
        let known = PathBuf::from("remembered.saproject");
        assert_eq!(
            choose_project_path("  typed.saproject  ", Some(&known)),
            Some(PathBuf::from("typed.saproject")),
            "a typed path wins, trimmed, over the known path"
        );
    }

    #[test]
    fn choose_project_path_falls_back_to_the_known_path() {
        let known = PathBuf::from("remembered.saproject");
        assert_eq!(choose_project_path("", Some(&known)), Some(known.clone()));
        assert_eq!(
            choose_project_path("   ", Some(&known)),
            Some(known),
            "whitespace-only input counts as empty"
        );
    }

    #[test]
    fn choose_project_path_is_none_when_nothing_is_known() {
        assert_eq!(choose_project_path("", None), None);
        assert_eq!(choose_project_path("  ", None), None);
    }

    // ── Layout preset (additive extension of the settings file) ─────────

    fn sample_layout() -> LayoutPrefs {
        LayoutPrefs {
            tree_width: Some(240.0),
            inspector_width: Some(320.0),
            dock_height: Some(140.0),
            tree_collapsed: true,
            inspector_collapsed: true,
            dock_collapsed: false,
            right_panel_mode: Some(1),
            left_tree_tab: Some(2),
        }
    }

    #[test]
    fn layout_round_trip_through_the_settings_file() {
        let path = std::env::temp_dir().join("test_layout_round_trip.json");
        let _ = std::fs::remove_file(&path);

        save_layout(&path, &sample_layout()).unwrap();
        let (loaded, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, sample_layout());

        // The layout shares the settings file: the settings loader still
        // works and ignores the extra key.
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("\"layout\""), "{text}");
        let (settings, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(settings, AppSettings::default());

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn save_settings_preserves_the_layout_key() {
        let path = std::env::temp_dir().join("test_layout_preserved_by_settings.json");
        let _ = std::fs::remove_file(&path);

        save_layout(&path, &sample_layout()).unwrap();
        // The theme/window writer must not clobber the layout preset.
        save_settings(
            &path,
            &AppSettings {
                dark_mode: false,
                window: Some(WindowPrefs {
                    width: 1000.0,
                    height: 700.0,
                }),
                last_project_path: None,
                lang: None,
                units: None,
            },
        )
        .unwrap();

        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout, sample_layout());
        let (settings, _) = load_settings_or_default(&path);
        assert!(!settings.dark_mode);
        assert_eq!(
            settings.window,
            Some(WindowPrefs {
                width: 1000.0,
                height: 700.0
            })
        );

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn legacy_settings_without_layout_yield_defaults() {
        // A settings file written before layout presets existed.
        let path = std::env::temp_dir().join("test_layout_legacy.json");
        std::fs::write(
            &path,
            br#"{"dark_mode":false,"window":{"width":900.0,"height":600.0}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout, LayoutPrefs::default());

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn missing_settings_file_yields_default_layout_without_warning() {
        let path = std::env::temp_dir().join("test_layout_missing_xyz.json");
        let _ = std::fs::remove_file(&path);
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none(), "missing file must not warn");
        assert_eq!(layout, LayoutPrefs::default());
    }

    #[test]
    fn missing_settings_file_yields_empty_material_library_without_warning() {
        let path = std::env::temp_dir().join("test_materials_missing_xyz.json");
        let _ = std::fs::remove_file(&path);
        let (lib, warning) = load_materials_or_default(&path);
        assert!(warning.is_none(), "missing file must not warn");
        assert!(lib.user.is_empty());
    }

    #[test]
    fn material_library_round_trips_and_survives_settings_save() {
        use crate::materials::{LibraryMaterial, MaterialCategory};
        let path = std::env::temp_dir().join("test_materials_roundtrip.json");
        let _ = std::fs::remove_file(&path);

        let mut lib = crate::materials::MaterialLibrary::default();
        lib.add(LibraryMaterial::new(
            "MyAlloy",
            MaterialCategory::UserDefined,
            70e9,
            0.33,
            2800.0,
            250e6,
        ));
        save_materials(&path, &lib).unwrap();

        // Saving AppSettings must preserve the additive "materials" key.
        save_settings(
            &path,
            &AppSettings {
                dark_mode: false,
                window: None,
                last_project_path: None,
                lang: None,
                units: None,
            },
        )
        .unwrap();

        let (loaded, warning) = load_materials_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, lib);
        let (settings, _) = load_settings_or_default(&path);
        assert!(!settings.dark_mode);

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn corrupt_material_library_yields_default_with_warning() {
        let path = std::env::temp_dir().join("test_materials_corrupt.json");
        std::fs::write(&path, br#"{"materials":{"user":"not-a-list"}}"#).unwrap();
        let (lib, warning) = load_materials_or_default(&path);
        assert!(lib.user.is_empty());
        assert!(warning.is_some(), "corrupt library must warn");
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn layout_partial_json_uses_field_defaults() {
        let path = std::env::temp_dir().join("test_layout_partial.json");
        let _ = std::fs::remove_file(&path);
        std::fs::write(&path, br#"{"layout":{"tree_width":250.0}}"#).unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout.tree_width, Some(250.0));
        assert_eq!(layout.inspector_width, None);
        assert_eq!(layout.dock_height, None);
        assert!(!layout.tree_collapsed);
        assert!(!layout.inspector_collapsed);
        assert!(!layout.dock_collapsed);

        let _ = std::fs::remove_file(&path);
    }

    /// A layout payload written before the Phase 159-B `tree_collapsed` field
    /// existed must still load, defaulting the panel to visible.
    #[test]
    fn legacy_layout_without_tree_collapsed_loads() {
        let path = std::env::temp_dir().join("test_layout_legacy159.json");
        std::fs::write(
            &path,
            br#"{"layout":{"tree_width":210.0,"inspector_collapsed":true,"dock_collapsed":true}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout.tree_width, Some(210.0));
        assert!(!layout.tree_collapsed, "missing field defaults to visible");
        assert!(layout.inspector_collapsed);
        assert!(layout.dock_collapsed);

        let _ = std::fs::remove_file(&path);
    }

    /// A layout payload written before the Phase 159-D mode field existed must
    /// still load, defaulting it to "unset".
    #[test]
    fn legacy_layout_without_mode_loads() {
        let path = std::env::temp_dir().join("test_layout_legacy159d.json");
        std::fs::write(
            &path,
            br#"{"layout":{"tree_width":210.0,"tree_collapsed":true,"dock_collapsed":true}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout.tree_width, Some(210.0));
        assert_eq!(layout.right_panel_mode, None);

        let _ = std::fs::remove_file(&path);
    }

    /// The right-panel-mode field round-trips, and an out-of-range index still
    /// parses (the enum reader is what clamps it, not the deserializer).
    #[test]
    fn layout_mode_round_trips_and_tolerates_out_of_range() {
        let path = std::env::temp_dir().join("test_layout_mode.json");
        let _ = std::fs::remove_file(&path);

        let prefs = LayoutPrefs {
            right_panel_mode: Some(1),
            ..LayoutPrefs::default()
        };
        save_layout(&path, &prefs).unwrap();
        let (loaded, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded.right_panel_mode, Some(1));

        std::fs::write(&path, br#"{"layout":{"right_panel_mode":9}}"#).unwrap();
        let (loaded, warning) = load_layout_or_default(&path);
        assert!(
            warning.is_none(),
            "out-of-range indices are still valid JSON"
        );
        assert_eq!(loaded.right_panel_mode, Some(9));

        let _ = std::fs::remove_file(&path);
    }

    /// The centre is now driven by the work module, so the `workspace_tab`
    /// field was retired.  A legacy settings file that still carries the key
    /// must load without error (the struct does not use
    /// `deny_unknown_fields`), with `right_panel_mode` still honoured.
    #[test]
    fn legacy_layout_with_retired_workspace_tab_key_still_loads() {
        let path = std::env::temp_dir().join("test_layout_retired_tab_key.json");
        std::fs::write(
            &path,
            br#"{"layout":{"tree_width":200.0,"workspace_tab":2,"right_panel_mode":1}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(
            warning.is_none(),
            "the retired key must be ignored, not rejected"
        );
        assert_eq!(layout.tree_width, Some(200.0));
        assert_eq!(layout.right_panel_mode, Some(1));

        // A whole settings file carrying the legacy layout key loads too.
        save_settings(
            &path,
            &AppSettings {
                dark_mode: false,
                window: None,
                last_project_path: None,
                lang: None,
                units: None,
            },
        )
        .unwrap();
        let (settings, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert!(!settings.dark_mode);

        let _ = std::fs::remove_file(&path);
    }

    /// The new visibility fields must survive a save → load round-trip.
    #[test]
    fn layout_visibility_fields_round_trip() {
        let path = std::env::temp_dir().join("test_layout_visibility_round_trip.json");
        let _ = std::fs::remove_file(&path);
        let prefs = LayoutPrefs {
            tree_width: Some(230.0),
            inspector_width: None,
            dock_height: Some(120.0),
            tree_collapsed: true,
            inspector_collapsed: false,
            dock_collapsed: true,
            ..LayoutPrefs::default()
        };
        save_layout(&path, &prefs).unwrap();
        let (loaded, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, prefs);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn corrupt_layout_falls_back_with_warning() {
        // A failed computation is always surfaced, never a silent zero.
        let path = std::env::temp_dir().join("test_layout_corrupt.json");
        std::fs::write(&path, br#"{"layout":42}"#).unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert_eq!(layout, LayoutPrefs::default());
        assert!(warning.is_some(), "corrupt layout must be reported");

        let _ = std::fs::remove_file(&path);
    }

    // ── Section state in the project file ─────────────────────────────

    fn sample_section() -> SectionDef {
        SectionDef {
            kind: SectionKind::IBeam,
            params: SectionParams {
                height: 300.0,
                width: 150.0,
                web_thickness: 7.0,
                thickness: 10.0,
                radius: 12.0,
                ..SectionKind::IBeam.default_params()
            },
            material: SectionMaterial {
                preset: MaterialPreset::Steel,
                custom_e: 210e9,
                custom_nu: 0.3,
                custom_density: 7850.0,
            },
        }
    }

    #[test]
    fn section_def_in_project_round_trip() {
        let model = sample_model();
        let section = sample_section();
        let json = serialize_project_with_section(&model, Some(&section)).unwrap();
        let loaded = deserialize_loaded_project(&json).unwrap();
        assert_eq!(loaded.model.nodes().len(), model.nodes().len());
        assert_eq!(loaded.section, Some(section));
    }

    #[test]
    fn section_def_filesystem_round_trip() {
        let path = std::env::temp_dir().join("test_section_state_round_trip.saproject");
        let model = sample_model();
        let section = sample_section();
        save_project_with_section(&path, &model, Some(&section)).unwrap();
        let loaded = load_project_with_section(&path).unwrap();
        assert_eq!(loaded.section, Some(section));
        assert_eq!(loaded.model.members().len(), 1);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn serialized_project_without_section_omits_field() {
        // Backward compatibility: a save with no Section-module state must not
        // invent one.  (v5 members legitimately carry a `section` id, so the
        // check is structural, not a substring test.)
        let json = serialize_project(&sample_model()).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert!(value.get("section").is_none(), "{json}");
        assert!(
            value["app"].get("section").is_none(),
            "the app payload must omit an absent section: {json}"
        );
    }

    #[test]
    fn old_style_v3_payload_loads_without_section() {
        // A version-3 file with no `section` key (as written before this feature).
        let json = r#"{"format_version":3,"model":{"next_node_id":2,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":3.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[],"member_uniform_loads":[],"member_point_loads":[]}}"#;
        let loaded = deserialize_loaded_project(json).unwrap();
        assert!(loaded.section.is_none());
        assert_eq!(loaded.model.n_members(), 1);
    }

    #[test]
    fn old_style_v1_payload_loads_without_section() {
        let json = r#"{"format_version":1,"model":{"next_node_id":2,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":3.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[]}}"#;
        let loaded = deserialize_loaded_project(json).unwrap();
        assert!(loaded.section.is_none());
        assert_eq!(loaded.model.n_members(), 1);
    }

    #[test]
    fn unknown_fields_in_project_file_are_ignored() {
        // Forward compatibility: a future writer that adds fields must not
        // break this reader.
        let json = r#"{"format_version":3,"future_extra":42,"model":{"next_node_id":0,"next_member_id":0,"nodes":[],"members":[],"supports":[],"nodal_loads":[],"member_uniform_loads":[],"member_point_loads":[]}}"#;
        let loaded = deserialize_loaded_project(json).unwrap();
        assert!(loaded.section.is_none());
        assert_eq!(loaded.model.n_nodes(), 0);
    }
    // ── Version-4 load cases / combinations / releases ─────────────────

    #[test]
    fn v4_round_trips_load_cases_combinations_and_releases() {
        use crate::edit_model::{ComboTerm, LoadCaseId};

        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_member_density(mem, 2700.0).unwrap();
        m.set_member_releases(
            mem,
            [
                false, false, false, false, false, false, false, false, false, true, true, true,
            ],
        )
        .unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -1e3, 0.0))
            .unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_nodal_load(
            b,
            crate::edit_model::NodalLoadSpec::new(0.0, -5e3, 0.0, 0.0, 0.0, 0.0),
        )
        .unwrap();
        m.set_case_self_weight(ll, true).unwrap();
        let combo = m.add_load_combination("1.35DL+1.4LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 1.35,
                },
                ComboTerm {
                    case: ll,
                    factor: 1.4,
                },
            ],
        )
        .unwrap();

        let json = serialize_project(&m).unwrap();
        assert!(json.contains("\"version\": 5"), "{json}");
        assert!(!json.contains("\"format_version\""), "{json}");
        let back = deserialize_project(&json).unwrap();

        // Cases, loads, self-weight and combinations survive.
        assert_eq!(back.n_load_cases(), 2);
        assert_eq!(back.load_cases()[1].name, "LL");
        assert!(back.load_case(ll).unwrap().self_weight);
        assert_eq!(back.nodal_loads_in(ll).len(), 1);
        assert_eq!(back.nodal_loads_in(LoadCaseId(0)).len(), 0);
        // The active case (LL) is persisted as view state now, so read the
        // DL-owned uniform load through the all-cases accessor.
        assert_eq!(back.member_uniform_loads_all().len(), 1);
        assert_eq!(back.member_density(mem), Some(2700.0));

        // Releases survive exactly.
        assert_eq!(
            back.member_releases(mem),
            Some([
                false, false, false, false, false, false, false, false, false, true, true, true
            ])
        );
        assert_eq!(
            back.combination(combo).unwrap().terms.len(),
            2,
            "duplicate cases merge on write"
        );
        assert!((back.combination(combo).unwrap().terms[1].factor - 1.4).abs() < 1e-15);

        // The restored model solves identically (same fingerprint).
        assert_eq!(back.fingerprint(), m.fingerprint());
    }

    /// Rigid end offsets survive a v5 save/load round-trip and contribute to
    /// the fingerprint so that two models differing only in offsets are
    /// distinguished.
    #[test]
    fn v4_round_trips_rigid_end_offsets() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(6.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        // Non-trivial offsets at both ends: end i = (0.5, 0.0, 0.0),
        // end j = (-0.5, 0.1, -0.1).
        m.set_member_offsets(mem, [0.5, 0.0, 0.0, -0.5, 0.1, -0.1])
            .unwrap();

        let json = serialize_project(&m).unwrap();
        assert!(json.contains("\"version\": 5"), "{json}");
        let back = deserialize_project(&json).unwrap();

        // Offsets survive exactly.
        assert_eq!(
            back.member_offsets(mem),
            Some([0.5, 0.0, 0.0, -0.5, 0.1, -0.1])
        );
        // The restored model solves identically (same fingerprint).
        assert_eq!(back.fingerprint(), m.fingerprint());

        // A model with zero offsets has a different fingerprint.
        let mut m0 = EditModel::new();
        let a0 = m0.add_node(0.0, 0.0, 0.0).unwrap();
        let b0 = m0.add_node(6.0, 0.0, 0.0).unwrap();
        m0.add_member(a0, b0).unwrap();
        assert_ne!(back.fingerprint(), m0.fingerprint());
    }

    /// Tapered section_j survives a v5 save/load round-trip.
    #[test]
    fn v4_round_trips_tapered_section() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(6.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        let sec_j = FrameSection3D::new(200e9, 80e9, 2e-2, 3e-4, 4e-4, 5e-4).unwrap();
        m.set_member_section_j(mem, Some(sec_j)).unwrap();

        let json = serialize_project(&m).unwrap();
        assert!(json.contains("\"version\": 5"), "{json}");
        let back = deserialize_project(&json).unwrap();

        let restored = back.member_section_j(mem).expect("section_j should survive");
        assert!((restored.E() - 200e9).abs() < 1e-3);
        assert!((restored.G() - 80e9).abs() < 1e-3);
        assert!((restored.area() - 2e-2).abs() < 1e-15);
        assert!((restored.iy() - 3e-4).abs() < 1e-15);
        assert!((restored.iz() - 4e-4).abs() < 1e-15);
        assert!((restored.j() - 5e-4).abs() < 1e-15);

        assert_eq!(back.fingerprint(), m.fingerprint());

        let mut m0 = EditModel::new();
        let a0 = m0.add_node(0.0, 0.0, 0.0).unwrap();
        let b0 = m0.add_node(6.0, 0.0, 0.0).unwrap();
        m0.add_member(a0, b0).unwrap();
        assert_ne!(back.fingerprint(), m0.fingerprint());
    }

    /// Construction stages survive a v5 save/load round-trip.
    #[test]
    fn v4_round_trips_construction_stages() {
        use crate::edit_model::{ConstructionStageId, MemberId};

        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let d = m.add_node(4.0, 3.0, 0.0).unwrap();
        let col_l = m.add_member(a, c).unwrap();
        let col_r = m.add_member(b, d).unwrap();
        let beam = m.add_member(c, d).unwrap();
        m.fix_node(a).unwrap();
        m.fix_node(b).unwrap();
        let dl = m.load_cases()[0].id;
        m.add_construction_stage("Columns", vec![col_l, col_r], vec![dl]);
        m.add_construction_stage("Add beam", vec![col_l, col_r, beam], vec![dl]);

        let json = serialize_project(&m).unwrap();
        assert!(json.contains("\"version\": 5"), "{json}");
        let back = deserialize_project(&json).unwrap();

        let stages = back.construction_stages();
        assert_eq!(stages.len(), 2);
        assert_eq!(stages[0].name, "Columns");
        assert_eq!(stages[0].active_members, vec![col_l, col_r]);
        assert_eq!(stages[0].load_cases, vec![dl]);
        assert_eq!(stages[1].name, "Add beam");
        assert_eq!(stages[1].active_members, vec![col_l, col_r, beam]);
        assert_eq!(back.fingerprint(), m.fingerprint());

        // A model without stages has a different fingerprint.
        let mut m0 = EditModel::new();
        let a0 = m0.add_node(0.0, 0.0, 0.0).unwrap();
        let b0 = m0.add_node(4.0, 0.0, 0.0).unwrap();
        let c0 = m0.add_node(0.0, 3.0, 0.0).unwrap();
        let d0 = m0.add_node(4.0, 3.0, 0.0).unwrap();
        m0.add_member(a0, c0).unwrap();
        m0.add_member(b0, d0).unwrap();
        m0.add_member(c0, d0).unwrap();
        m0.fix_node(a0).unwrap();
        m0.fix_node(b0).unwrap();
        assert_ne!(back.fingerprint(), m0.fingerprint());
    }

    /// A model with one linear and one envelope combination keeps both kinds,
    /// both term lists and both source lists across a v5 write/read, and the
    /// bridge reports nothing unrepresentable about them.
    #[test]
    fn envelope_kind_round_trips_through_v5() {
        use crate::edit_model::{CombinationKind, ComboTerm, EnvelopeSourceRef, LoadCaseId};

        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.fix_node(a).unwrap();
        m.set_nodal_load(
            b,
            crate::edit_model::NodalLoadSpec::new(0.0, -2e3, 0.0, 0.0, 0.0, 0.0),
        )
        .unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_active_case(ll).unwrap();
        m.set_nodal_load(
            b,
            crate::edit_model::NodalLoadSpec::new(0.0, 4e3, 0.0, 0.0, 0.0, 0.0),
        )
        .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();

        let linear = m.add_load_combination("1.35DL+1.4LL").unwrap();
        m.set_combination_terms(
            linear,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 1.35,
                },
                ComboTerm {
                    case: ll,
                    factor: 1.4,
                },
            ],
        )
        .unwrap();

        let envelope = m
            .add_load_combination_with_kind("ENV", CombinationKind::Envelope)
            .unwrap();
        m.set_combination_envelope_sources(
            envelope,
            vec![
                EnvelopeSourceRef::Case(LoadCaseId(0)),
                EnvelopeSourceRef::Case(ll),
            ],
        )
        .unwrap();

        // Writing through the bridge must be lossless: `serialize_project`
        // refuses any unrepresented field, so this call is itself the "no
        // bridge warning about envelopes" assertion.
        let json = serialize_project(&m).unwrap();
        assert!(
            json.contains("\"kind\": \"envelope\""),
            "v5 must carry the envelope kind: {json}"
        );
        let (v5, report) = model_bridge::to_model(&m);
        assert!(
            report
                .unrepresented
                .iter()
                .all(|entry| !entry.field.starts_with("combination")),
            "no combination field may be dropped: {report:?}"
        );
        assert_eq!(v5.load_combinations().len(), 2);

        let back = deserialize_project(&json).unwrap();

        // Kinds.
        assert_eq!(
            back.combination(linear).unwrap().kind,
            CombinationKind::Linear
        );
        assert_eq!(
            back.combination(envelope).unwrap().kind,
            CombinationKind::Envelope
        );

        // Terms of the linear combination, exactly as written.
        assert_eq!(
            back.combination(linear).unwrap().terms,
            m.combination(linear).unwrap().terms
        );
        assert_eq!(back.combination(linear).unwrap().terms[1].factor, 1.4);

        // Envelope sources, in order (the order is the tie-break priority).
        assert_eq!(
            back.combination(envelope).unwrap().envelope_sources,
            vec![
                EnvelopeSourceRef::Case(LoadCaseId(0)),
                EnvelopeSourceRef::Case(ll),
            ]
        );
        assert!(
            back.combination(envelope).unwrap().terms.is_empty(),
            "a loaded envelope carries sources, not linear terms"
        );

        // No warning text about envelopes either.
        let loaded = deserialize_loaded_project(&json).unwrap();
        assert!(
            loaded
                .warnings
                .iter()
                .all(|w| !w.to_lowercase().contains("envelope")),
            "warnings: {:?}",
            loaded.warnings
        );

        // Engineering identity (and therefore the solve) is unchanged.
        assert_eq!(back.fingerprint(), m.fingerprint());
    }

    /// An envelope whose sources are a **case** and **linear combinations**
    /// crosses v5 exactly: kinds, order and source identity survive, nothing
    /// is reported as unrepresentable.
    #[test]
    fn envelope_over_combinations_round_trips() {
        use crate::edit_model::{CombinationKind, ComboTerm, EnvelopeSourceRef, LoadCaseId};

        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.fix_node(a).unwrap();
        let dead = LoadCaseId(0);
        let live = m.add_load_case("LL").unwrap();
        let wind = m.add_load_case("WL").unwrap();

        let uls = m.add_load_combination("1.35DL+1.4LL").unwrap();
        m.set_combination_terms(
            uls,
            vec![
                ComboTerm {
                    case: dead,
                    factor: 1.35,
                },
                ComboTerm {
                    case: live,
                    factor: 1.4,
                },
            ],
        )
        .unwrap();
        let uplift = m.add_load_combination("1.0DL+1.4WL").unwrap();
        m.set_combination_terms(
            uplift,
            vec![
                ComboTerm {
                    case: dead,
                    factor: 1.0,
                },
                ComboTerm {
                    case: wind,
                    factor: 1.4,
                },
            ],
        )
        .unwrap();

        let envelope = m
            .add_load_combination_with_kind("ENV", CombinationKind::Envelope)
            .unwrap();
        let sources = vec![
            EnvelopeSourceRef::Combination(uls),
            EnvelopeSourceRef::Case(wind),
            EnvelopeSourceRef::Combination(uplift),
        ];
        m.set_combination_envelope_sources(envelope, sources.clone())
            .unwrap();

        // The formerly reported gap must be gone: no combination field is
        // lossy any more.
        let (v5, report) = model_bridge::to_model(&m);
        assert!(
            report
                .unrepresented
                .iter()
                .all(|entry| !entry.field.starts_with("combination")),
            "combinations must cross without a report: {report:?}"
        );
        let v5_envelope = v5
            .load_combination(structural_model::LoadCombinationId::new(envelope.0 as u64))
            .expect("the envelope reaches v5");
        assert!(v5_envelope.terms.is_empty(), "sources, not terms");
        assert_eq!(
            v5_envelope.envelope_sources,
            vec![
                structural_model::EnvelopeSource::Combination(
                    structural_model::LoadCombinationId::new(uls.0 as u64)
                ),
                structural_model::EnvelopeSource::Case(structural_model::LoadCaseId::new(
                    wind.0 as u64
                )),
                structural_model::EnvelopeSource::Combination(
                    structural_model::LoadCombinationId::new(uplift.0 as u64)
                ),
            ]
        );

        let json = serialize_project(&m).expect("save an envelope over combinations");
        assert!(
            json.contains("\"envelope_sources\""),
            "the sources must be on disk: {json}"
        );

        let loaded = deserialize_loaded_project(&json).expect("reload");
        assert!(
            loaded
                .warnings
                .iter()
                .all(|warning| !warning.contains("combination")),
            "no combination warning may be produced: {:?}",
            loaded.warnings
        );

        let restored = loaded
            .model
            .combination(envelope)
            .expect("envelope reloads");
        assert_eq!(restored.kind, CombinationKind::Envelope);
        assert_eq!(
            restored.envelope_sources, sources,
            "kind, order and source identity must be preserved"
        );
        assert!(restored.terms.is_empty(), "an envelope has no linear terms");
        assert_eq!(loaded.model.fingerprint(), m.fingerprint());
    }

    /// A nested envelope (constructed behind the setter's back) is refused by
    /// schema validation when saving and by `validate_combination` when
    /// solving, with a named error and no mutation of the model.
    #[test]
    fn envelope_nesting_is_rejected_on_save_and_on_solve() {
        use crate::edit_model::{
            CombinationKind, ComboTerm, EditError, EnvelopeSourceRef, LoadCaseId,
        };

        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.fix_node(a).unwrap();
        let dead = LoadCaseId(0);

        // INNER starts linear so OUTER may legally name it.
        let inner = m.add_load_combination("INNER").unwrap();
        m.set_combination_terms(
            inner,
            vec![ComboTerm {
                case: dead,
                factor: 1.0,
            }],
        )
        .unwrap();
        let outer = m
            .add_load_combination_with_kind("OUTER", CombinationKind::Envelope)
            .unwrap();
        m.set_combination_envelope_sources(outer, vec![EnvelopeSourceRef::Combination(inner)])
            .unwrap();

        // Turn INNER into an envelope afterwards: the model now holds a nested
        // envelope even though the setter would have refused it.
        m.set_combination_kind(inner, CombinationKind::Envelope)
            .unwrap();
        m.set_combination_envelope_sources(inner, vec![EnvelopeSourceRef::Case(dead)])
            .unwrap();

        // Save: schema validation names the nested pair (by id).
        let fingerprint = m.fingerprint();
        let revision = m.revision();
        let error = serialize_project(&m).expect_err("a nested envelope must not save");
        assert!(
            matches!(error, PersistenceError::Validation(_)),
            "{error:?}"
        );
        let text = error.to_string();
        assert!(text.contains("also an envelope"), "{text}");
        assert!(text.contains(&format!("combination {}", outer.0)), "{text}");
        assert!(text.contains(&format!("combination {}", inner.0)), "{text}");
        assert_eq!(m.fingerprint(), fingerprint, "a refused save cannot mutate");
        assert_eq!(m.revision(), revision, "a refused save cannot mutate");

        // Solve: the combination gate names both combinations.
        let error = m
            .validate_combination(m.combination(outer).unwrap())
            .expect_err("a nested envelope must not solve");
        assert!(
            matches!(error, EditError::NestedEnvelope(_, _)),
            "{error:?}"
        );
        let text = error.message();
        assert!(text.contains("OUTER"), "{text}");
        assert!(text.contains("INNER"), "{text}");
        assert_eq!(
            m.fingerprint(),
            fingerprint,
            "a refused solve cannot mutate"
        );
    }

    /// A pre-change v5 file (no `envelope_sources` key) loads, and re-saving a
    /// linear combination keeps its JSON exactly — no key is added.
    #[test]
    fn pre_change_v5_linear_combination_resaves_unchanged() {
        let json = r#"{
            "version": 5,
            "model": {
                "load_cases": [
                    {"id": 1, "name": "DL", "kind": "dead"},
                    {"id": 2, "name": "LL", "kind": "live"}
                ],
                "load_combinations": [
                    {"id": 1, "name": "ULS", "kind": "linear",
                     "terms": [[1, 1.35], [2, 1.4]]}
                ]
            }
        }"#;

        let model = deserialize_project(json).expect("pre-change v5 must load");
        let combination = model.combination(LoadCaseId(1)).expect("combination loads");
        assert_eq!(combination.terms.len(), 2);
        assert!(combination.envelope_sources.is_empty());

        let resaved = serialize_project(&model).expect("re-save");
        assert!(
            !resaved.contains("envelope_sources"),
            "linear combinations must not grow the key: {resaved}"
        );

        let before: serde_json::Value = serde_json::from_str(json).unwrap();
        let after: serde_json::Value = serde_json::from_str(&resaved).unwrap();
        assert_eq!(
            after["model"]["load_combinations"], before["model"]["load_combinations"],
            "the combination object must be byte-for-byte the same shape"
        );
    }

    #[test]
    fn v3_files_load_with_default_releases_and_density() {
        let json = r#"{"format_version":3,"model":{"next_node_id":2,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":3.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[{"node_id":0,"dofs":[0.0,0.0,0.0,null,null,null]}],"nodal_loads":[{"node_id":1,"fx":0.0,"fy":-1000.0,"fz":0.0,"mx":0.0,"my":0.0,"mz":0.0}],"member_uniform_loads":[],"member_point_loads":[]}}"#;
        let m = deserialize_project(json).unwrap();
        let mem = MemberId(0);
        assert_eq!(m.member_releases(mem), Some([false; 12]));
        assert_eq!(m.member_density(mem), Some(DEFAULT_DENSITY));
        assert_eq!(m.n_load_cases(), 1);
        assert_eq!(m.nodal_loads_in(LoadCaseId(0)).len(), 1);
        // (Solving this particular two-node cantilever would be a mechanism —
        // the pinned support leaves the beam's rotations unrestrained — so
        // only the migration of the data is asserted here.)
    }

    #[test]
    fn v4_member_without_release_field_defaults_to_rigid() {
        let json = r#"{"format_version":4,"model":{"next_node_id":2,"next_member_id":1,"next_case_id":1,"next_combination_id":0,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":3.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[{"node_id":0,"dofs":[0.0,0.0,0.0,null,null,null]}],"load_cases":[{"id":0,"name":"DL"}],"combinations":[],"nodal_loads":[{"node_id":1,"fx":0.0,"fy":-1000.0,"fz":0.0,"mx":0.0,"my":0.0,"mz":0.0,"case":0}],"member_uniform_loads":[],"member_point_loads":[]}}"#;
        let m = deserialize_project(json).unwrap();
        assert_eq!(m.member_releases(MemberId(0)), Some([false; 12]));
        assert_eq!(m.member_density(MemberId(0)), Some(DEFAULT_DENSITY));
    }

    #[test]
    fn v4_rejects_an_empty_load_case_list() {
        let json = r#"{"format_version":4,"model":{"next_node_id":1,"next_member_id":0,"next_case_id":0,"next_combination_id":0,"nodes":[],"members":[],"supports":[],"load_cases":[],"combinations":[],"nodal_loads":[],"member_uniform_loads":[],"member_point_loads":[]}}"#;
        let err = deserialize_project(json).unwrap_err();
        assert!(matches!(err, PersistenceError::Validation(_)));
        assert!(err.to_string().contains("load case"));
    }

    // ── Schema-v5 bridge: the production read path ───────────────────

    fn connector_ids(model: &EditModel) -> Vec<(u32, u32, u32, f64)> {
        model
            .springs()
            .iter()
            .map(|spring| {
                (
                    spring.id.0,
                    spring.node_i.0,
                    spring.node_j.0,
                    spring.stiffness.axial,
                )
            })
            .collect()
    }

    fn ground_connector_ids(model: &EditModel) -> Vec<(u32, u32, usize, f64)> {
        model
            .ground_springs()
            .iter()
            .map(|spring| (spring.id.0, spring.node.0, spring.dof, spring.stiffness))
            .collect()
    }

    /// The legacy build and the bridge build must be the same model.
    fn assert_bridge_matches_reference(reference: &EditModel, bridged: &EditModel) {
        assert_eq!(
            reference.fingerprint(),
            bridged.fingerprint(),
            "engineering fingerprint"
        );
        assert_eq!(reference.active_case(), bridged.active_case());
        assert_eq!(reference.next_connector_id(), bridged.next_connector_id());
        assert_eq!(connector_ids(reference), connector_ids(bridged));
        assert_eq!(
            ground_connector_ids(reference),
            ground_connector_ids(bridged)
        );
    }

    fn v4_bridge_fixture() -> EditModel {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(4.0, 0.0, 3.0).unwrap();
        let d = m.add_node(0.0, 0.0, 3.0).unwrap();

        let bottom = m.add_member(a, b).unwrap();
        let column = m.add_member(b, c).unwrap();
        let beam = m.add_member(d, c).unwrap();
        m.set_member_section(bottom, 200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap();
        m.set_member_section(column, 210e9, 81e9, 1e-3, 4e-6, 2e-6, 6e-6)
            .unwrap();
        m.set_member_section(beam, 200e9, 80e9, 2e-3, 4e-6, 2e-6, 6e-6)
            .unwrap();
        m.set_member_density(beam, 2700.0).unwrap();
        // Non-unit reference vector: v5 now stores the exact `ref_vec`, so no
        // compensation pass is needed.
        m.set_member_ref_vec(column, [1.0, 0.0, 0.0]).unwrap();
        m.set_member_ref_vec(beam, [0.0, 2.0, 0.0]).unwrap();
        m.set_member_releases(
            column,
            [
                false, false, false, false, false, true, false, false, false, true, false, false,
            ],
        )
        .unwrap();

        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(
            d,
            SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), None, None, None]),
        )
        .unwrap();
        m.add_ground_spring(c, 5, 2.5e5).unwrap();
        // Two-node links travel through v5 as first-class connectors.
        m.add_spring(a, b, SpringStiffness::axial(1.0e6), [0.0, 0.0, 1.0])
            .unwrap();

        m.set_case_self_weight(LoadCaseId(0), true).unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_nodal_load(d, NodalLoadSpec::new(0.0, 0.0, -9.0e3, 0.0, 0.0, 0.0))
            .unwrap();
        m.set_member_uniform_load(bottom, MemberUniformLoad3D::new(0.0, -1e3, 0.0))
            .unwrap();
        m.add_member_point_load(beam, MemberPointLoad3D::new(0.5, 0.0, -2e3, 0.0))
            .unwrap();
        m.set_active_case(ll).unwrap();
        m.set_nodal_load(c, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let combo = m.add_load_combination("1.35DL+1.4LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 1.35,
                },
                ComboTerm {
                    case: ll,
                    factor: 1.4,
                },
            ],
        )
        .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();
        m
    }

    #[test]
    fn v4_load_through_the_bridge_matches_the_legacy_path() {
        let reference = v4_bridge_fixture();
        let file = ProjectFileV4 {
            format_version: 4,
            model: model_to_dto_v4(&reference),
            section: None,
        };
        let json = serde_json::to_string_pretty(&file).unwrap();

        let legacy = dto_v4_to_model(&file.model).unwrap();
        let bridged = deserialize_project(&json).unwrap();

        assert_bridge_matches_reference(&legacy, &bridged);
        // The v5 model must be structurally valid.
        let (v5, _) = crate::model_bridge::to_model(&legacy);
        assert!(v5.validate().is_ok(), "{:?}", v5.validate());
        // The two-node link is carried through v5, keeping its app id.
        assert_eq!(bridged.springs().len(), 1);
        assert_eq!(bridged.springs()[0].id, legacy.springs()[0].id);
        assert!(
            !bridged
                .load_warnings()
                .iter()
                .any(|warning| warning.contains("springs")),
            "links are representable now: {:?}",
            bridged.load_warnings()
        );
    }

    #[test]
    fn v1_load_through_the_bridge_matches_the_legacy_path() {
        let json = r#"{"format_version":1,"model":{"next_node_id":3,"next_member_id":2,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":3.0,"y":0.0,"z":0.0},{"id":2,"x":3.0,"y":0.0,"z":2.5}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6},{"id":1,"node_i":1,"node_j":2,"ref_vec":[1.0,0.0,0.0],"e":210e9,"g":81e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[{"node_id":0,"dofs":[0.0,0.0,0.0,0.0,0.0,0.0]}],"nodal_loads":[{"node_id":2,"fx":0.0,"fy":-1500.0,"fz":0.0,"mx":0.0,"my":0.0,"mz":0.0}]}}"#;
        let file: ProjectFileV1 = serde_json::from_str(json).unwrap();

        let legacy = dto_to_model(&file.model).unwrap();
        let bridged = deserialize_project(json).unwrap();

        assert_bridge_matches_reference(&legacy, &bridged);
        assert!(
            bridged.load_warnings().is_empty(),
            "{:?}",
            bridged.load_warnings()
        );
    }

    /// A member that the legacy checks accept (length ≥ 1e-12) but schema v5
    /// rejects (≤ 1e-9) must fail the load with the v5 errors listed.
    #[test]
    fn v5_validation_failure_fails_the_load_with_a_clear_message() {
        let json = r#"{"format_version":1,"model":{"next_node_id":2,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":5e-10,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[]}}"#;
        let error = deserialize_project(json).unwrap_err();
        assert!(matches!(error, PersistenceError::Validation(_)));
        let message = error.to_string();
        assert!(
            message.contains("structural model validation failed"),
            "{message}"
        );
        assert!(message.contains("zero length"), "{message}");
    }

    #[test]
    fn dangling_reference_and_zero_length_fail_the_load() {
        let dangling = r#"{"format_version":1,"model":{"next_node_id":1,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":42,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[]}}"#;
        let error = deserialize_project(dangling).unwrap_err();
        assert!(matches!(error, PersistenceError::Validation(_)));
        assert!(error.to_string().contains("nonexistent node_j 42"));

        let zero = r#"{"format_version":1,"model":{"next_node_id":2,"next_member_id":1,"nodes":[{"id":0,"x":1.0,"y":2.0,"z":3.0},{"id":1,"x":1.0,"y":2.0,"z":3.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[]}}"#;
        let error = deserialize_project(zero).unwrap_err();
        assert!(matches!(error, PersistenceError::Validation(_)));
        assert!(error.to_string().contains("zero length"));
    }

    /// Anything the bridge cannot represent must reach the user: it is in
    /// `LoadedProject::warnings`, on the model (for the Analysis panel) and in
    /// `ModelSummary`'s diagnostics list — never silently dropped.
    #[test]
    fn bridge_warnings_reach_the_analysis_panel() {
        let mut reference = v4_bridge_fixture();
        // A support entry whose six DOFs are all free has no v5 record (v5
        // stores restraints/springs per node), so the bridge reports it.
        // Co-located point loads, by contrast, now cross without a warning,
        // which `co_located_point_loads_save_and_reload_as_distinct_records`
        // pins.
        reference
            .set_support(NodeId(1), SupportSpec::custom([None; 6]))
            .unwrap();
        let file = ProjectFileV4 {
            format_version: 4,
            model: model_to_dto_v4(&reference),
            section: None,
        };
        let json = serde_json::to_string_pretty(&file).unwrap();
        let loaded = deserialize_loaded_project(&json).unwrap();

        assert!(!loaded.warnings.is_empty());
        assert_eq!(loaded.model.load_warnings(), loaded.warnings.as_slice());

        let summary = crate::app_state::ModelSummary::from_model(&loaded.model);
        for warning in &loaded.warnings {
            assert!(
                summary.warnings.contains(warning),
                "Analysis panel must show {warning:?}: {:?}",
                summary.warnings
            );
        }
    }

    // ── Schema-v5 write path ─────────────────────────────────────────

    fn temp_project(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(name);
        let _ = std::fs::remove_file(&path);
        path
    }

    /// Deep field equality through the v5 bridge: two `EditModel`s that map to
    /// the same `Model` are equal in every field the app reads.
    fn assert_models_field_equal(left: &EditModel, right: &EditModel) {
        let (left_v5, left_report) = model_bridge::to_model(left);
        let (right_v5, right_report) = model_bridge::to_model(right);
        assert!(left_report.is_empty(), "{left_report:?}");
        assert!(right_report.is_empty(), "{right_report:?}");
        assert_eq!(left_v5, right_v5, "models differ in at least one v5 field");
    }

    fn sample_app(active_case: LoadCaseId) -> ProjectAppFileV1 {
        let mut camera = Camera3D::default();
        camera.target = [1.5, -2.0, 3.25];
        camera.azimuth = 0.7;
        camera.elevation = -0.2;
        camera.distance = 18.0;
        camera.fov = 0.9;
        camera.near = 0.05;
        camera.far = 500.0;

        let mut display = ResultDisplayState::default();
        display.mode = ResultViewMode::Contour;
        display.deformation_scale = 250.0;
        display.contour_bands = 12;
        display.contour_quantity = ContourQuantity::Uz;
        display.show_undeformed = false;
        display.show_local_axes = false;
        display.show_grid = false;
        display.show_global_axes = false;
        display.show_node_labels = false;
        display.show_diagrams = true;
        display.diagram_axial = false;
        display.diagram_shear = true;
        display.diagram_moment = false;
        display.diagram_scale = 2.5;
        display.diagram_all_members = true;
        // View-only state must NOT be persisted (documented in display.rs).
        display.hidden_nodes.insert(NodeId(0));

        ProjectAppFileV1 {
            section: Some(sample_section()),
            camera: Some(CameraFileV1::from_camera(&camera)),
            display: Some(DisplayFileV1::from_display(&display)),
            module: Some("Load".to_string()),
            dock: Some(DockFileV1 {
                active_tab: Some(2),
                height: Some(180.0),
                collapsed: Some(false),
            }),
            active_case: Some(active_case.0),
            saved_views: Vec::new(),
            analysis_kind: None,
            solver_backend: None,
            four_view: None,
            lateral_load: None,
        }
    }

    /// Sharing survives a v5 save/load **by id**: two members assigned one
    /// section/material entry reload with the same ids and one table object.
    #[test]
    fn v5_round_trip_preserves_shared_section_and_material_ids() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let c = model.add_node(2.0, 0.0, 0.0).unwrap();
        let m0 = model.add_member(a, b).unwrap();
        let m1 = model.add_member(b, c).unwrap();
        let section = model
            .add_section("Shared S", 1.25e-3, 5.5e-6, 2.5e-6, 7.5e-6)
            .unwrap();
        let material = model.add_material("Shared M", 69e9, 26e9, 2700.0).unwrap();
        for member in [m0, m1] {
            model.assign_section(member, section).unwrap();
            model.assign_material(member, material).unwrap();
        }
        // Drop the lazily-created defaults so exactly one of each remains.
        let default_section = model.sections()[0].id;
        let default_material = model.materials()[0].id;
        if default_section != section {
            model.delete_section(default_section).unwrap();
        }
        if default_material != material {
            model.delete_material(default_material).unwrap();
        }
        assert_eq!(model.sections().len(), 1);
        assert_eq!(model.materials().len(), 1);

        let path = temp_project("test_v5_shared_ids.saproject");
        save_project(&path, &model).unwrap();
        let loaded = load_project(&path).unwrap();
        let _ = std::fs::remove_file(&path);

        assert_eq!(loaded.sections().len(), 1, "one section object");
        assert_eq!(loaded.materials().len(), 1, "one material object");
        assert_eq!(loaded.sections()[0].id, section);
        assert_eq!(loaded.materials()[0].id, material);
        for id in [m0, m1] {
            let original = model.member(id).unwrap();
            let reloaded = loaded.member(id).unwrap();
            assert_eq!(reloaded.section_id, Some(section));
            assert_eq!(reloaded.material_id, Some(material));
            assert_eq!(
                reloaded.section.area().to_bits(),
                original.section.area().to_bits()
            );
            assert_eq!(
                reloaded.section.iy().to_bits(),
                original.section.iy().to_bits()
            );
            assert_eq!(
                reloaded.section.iz().to_bits(),
                original.section.iz().to_bits()
            );
            assert_eq!(
                reloaded.section.j().to_bits(),
                original.section.j().to_bits()
            );
            assert_eq!(
                reloaded.section.E().to_bits(),
                original.section.E().to_bits()
            );
            assert_eq!(
                reloaded.section.G().to_bits(),
                original.section.G().to_bits()
            );
            assert_eq!(reloaded.density.to_bits(), original.density.to_bits());
        }
        assert!(loaded.members_with_stale_properties().is_empty());
    }

    /// A version-4 file has no ids: it loads detached (`None`) with unchanged
    /// scalars, is re-saved as v5 with fingerprint dedup, and reloads with the
    /// same scalars and one shared section for the two identical members.
    #[test]
    fn legacy_v4_members_load_detached_and_resave_with_dedup() {
        let json = r#"{"format_version":4,"model":{
            "next_node_id":3,"next_member_id":2,"next_case_id":1,
            "nodes":[
                {"id":0,"x":0.0,"y":0.0,"z":0.0},
                {"id":1,"x":2.0,"y":0.0,"z":0.0},
                {"id":2,"x":4.0,"y":0.0,"z":0.0}
            ],
            "members":[
                {"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],
                 "e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6},
                {"id":1,"node_i":1,"node_j":2,"ref_vec":[0.0,0.0,1.0],
                 "e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}
            ],
            "supports":[],
            "load_cases":[{"id":0,"name":"DL","self_weight":false}]
        }}"#;

        let legacy = deserialize_project(json).unwrap();
        assert_eq!(legacy.n_members(), 2);
        for member in legacy.members() {
            assert_eq!(member.section_id, None, "v4 has no section ids");
            assert_eq!(member.material_id, None, "v4 has no material ids");
            assert_eq!(member.section.area().to_bits(), 1e-3f64.to_bits());
            assert_eq!(member.section.E().to_bits(), 200e9f64.to_bits());
        }

        let path = temp_project("test_v4_legacy_ids.saproject");
        save_project(&path, &legacy).unwrap();
        let reloaded = load_project(&path).unwrap();
        let _ = std::fs::remove_file(&path);

        assert_eq!(reloaded.n_members(), 2);
        assert_eq!(reloaded.sections().len(), 1, "dedup: one section");
        assert_eq!(reloaded.materials().len(), 1, "dedup: one material");
        let first = reloaded.members()[0].clone();
        let second = reloaded.members()[1].clone();
        assert!(first.section_id.is_some());
        assert_eq!(first.section_id, second.section_id);
        assert_eq!(first.material_id, second.material_id);
        assert_eq!(
            first.section.area().to_bits(),
            legacy.members()[0].section.area().to_bits(),
            "scalars unchanged by the upgrade"
        );
        assert_eq!(
            first.section.E().to_bits(),
            legacy.members()[0].section.E().to_bits()
        );
        assert_models_field_equal(&legacy, &reloaded);
    }

    /// 1. Full cycle: model + app state survive, and the on-disk file really
    ///    is the v5 envelope (not a legacy DTO dump).
    #[test]
    fn v5_full_cycle_preserves_model_and_app_payload() {
        let original = v4_bridge_fixture();
        let app = sample_app(LoadCaseId(1)); // LL
        let path = temp_project("test_v5_full_cycle.saproject");

        save_project_with_app(&path, &original, &app).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let value: serde_json::Value = serde_json::from_str(&text).unwrap();

        assert_eq!(value["version"], serde_json::json!(5));
        assert!(
            value.get("format_version").is_none(),
            "must not write a legacy envelope: {text}"
        );
        let model = value["model"].as_object().expect("v5 model object");
        for key in [
            "nodes",
            "materials",
            "sections",
            "members",
            "connectors",
            "load_cases",
            "load_combinations",
            "loads",
            "next_ids",
        ] {
            assert!(
                model.contains_key(key),
                "v5 model is missing `{key}`: {text}"
            );
        }
        assert!(!model.contains_key("member_densities"), "{text}");
        assert!(
            !model.contains_key("supports"),
            "supports live on nodes: {text}"
        );
        assert!(
            model["nodes"][0].get("support").is_some(),
            "node supports must be present: {text}"
        );
        assert_eq!(value["app"]["module"], serde_json::json!("Load"));
        assert!(value["app"]["section"].is_object(), "{text}");
        assert_eq!(value["app"]["active_case"], serde_json::json!(1));

        let loaded = load_project_with_section(&path).unwrap();
        assert_models_field_equal(&original, &loaded.model);
        assert_eq!(loaded.app, app, "typed app payload must round-trip");
        assert_eq!(loaded.section, Some(sample_section()));
        assert_eq!(loaded.model.active_case(), LoadCaseId(1));

        let camera = loaded.app.camera().expect("camera");
        assert_eq!(camera.target, [1.5, -2.0, 3.25]);
        assert_eq!(camera.distance.to_bits(), 18.0f64.to_bits());
        let display = loaded.app.display().unwrap().expect("display");
        assert_eq!(display.mode, ResultViewMode::Contour);
        assert_eq!(display.contour_quantity, ContourQuantity::Uz);
        assert_eq!(display.contour_bands, 12);
        assert!(display.show_diagrams);
        assert!(
            display.hidden_nodes.is_empty(),
            "view-only hidden sets are not persisted"
        );
        assert!(
            loaded.model.load_warnings().is_empty(),
            "{:?}",
            loaded.model.load_warnings()
        );

        let _ = std::fs::remove_file(&path);
    }

    /// 2. A v4 fixture upgrades to v5 on save, and the reloaded model is the
    ///    same model the v4 loader produced.
    #[test]
    fn v4_file_upgrades_to_v5_and_reloads_identically() {
        let reference = v4_bridge_fixture();
        let section = sample_section();
        let v4_file = ProjectFileV4 {
            format_version: 4,
            model: model_to_dto_v4(&reference),
            section: Some(section.clone()),
        };
        let v4_json = serde_json::to_string_pretty(&v4_file).unwrap();

        let from_v4 = deserialize_loaded_project(&v4_json).unwrap();
        assert_eq!(from_v4.section, Some(section.clone()));
        assert!(from_v4.model.load_warnings().is_empty());

        let path = temp_project("test_v4_upgrade.saproject");
        save_project_with_section(&path, &from_v4.model, from_v4.section.as_ref()).unwrap();

        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("\"version\": 5"), "{text}");
        assert!(!text.contains("\"format_version\""), "{text}");

        let reloaded = load_project_with_section(&path).unwrap();
        assert_models_field_equal(&from_v4.model, &reloaded.model);
        assert_eq!(reloaded.section, Some(section));

        let _ = std::fs::remove_file(&path);
    }

    /// 3. v1 still loads and re-saves as v5.
    #[test]
    fn v1_file_still_loads_and_resaves_as_v5() {
        let v1_json = r#"{"format_version":1,"model":{"next_node_id":3,"next_member_id":2,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":3.0,"y":0.0,"z":0.0},{"id":2,"x":3.0,"y":0.0,"z":2.5}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6},{"id":1,"node_i":1,"node_j":2,"ref_vec":[1.0,0.0,0.0],"e":210e9,"g":81e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[{"node_id":0,"dofs":[0.0,0.0,0.0,0.0,0.0,0.0]}],"nodal_loads":[{"node_id":2,"fx":0.0,"fy":-1500.0,"fz":0.0,"mx":0.0,"my":0.0,"mz":0.0}]}}"#;

        let from_v1 = deserialize_loaded_project(v1_json).unwrap();
        assert_eq!(from_v1.model.n_nodes(), 3);
        assert_eq!(from_v1.model.n_members(), 2);
        assert!(from_v1.model.load_warnings().is_empty());

        let path = temp_project("test_v1_resave.saproject");
        save_project(&path, &from_v1.model).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("\"version\": 5"), "{text}");
        assert!(!text.contains("\"format_version\""), "{text}");

        let reloaded = load_project(&path).unwrap();
        assert_models_field_equal(&from_v1.model, &reloaded);
        assert_eq!(reloaded.n_nodes(), 3);
        assert_eq!(reloaded.n_members(), 2);

        let _ = std::fs::remove_file(&path);
    }

    /// 4. A model that fails v5 validation is refused before any write; the
    ///    existing file is byte- and mtime-identical afterwards.
    #[test]
    fn save_refuses_an_invalid_v5_model_and_leaves_the_file_untouched() {
        let path = temp_project("test_v5_refusal.saproject");
        let valid = sample_model();
        save_project(&path, &valid).unwrap();
        let before = std::fs::read_to_string(&path).unwrap();
        let before_mtime = std::fs::metadata(&path).unwrap().modified().unwrap();

        // Legacy add_member accepts a 5e-10 m member; schema v5 (correctly)
        // rejects anything at or below its 1e-9 m zero-length tolerance.
        let mut invalid = EditModel::new();
        let a = invalid.add_node(0.0, 0.0, 0.0).unwrap();
        let b = invalid.add_node(5e-10, 0.0, 0.0).unwrap();
        invalid.add_member(a, b).unwrap();

        let error = save_project(&path, &invalid).unwrap_err();
        assert!(
            matches!(error, PersistenceError::Validation(_)),
            "{error:?}"
        );
        assert!(
            error.to_string().contains("zero length"),
            "the refusal must name the problem: {error}"
        );

        assert_eq!(
            std::fs::read_to_string(&path).unwrap(),
            before,
            "a refused save must not touch the file"
        );
        assert_eq!(
            std::fs::metadata(&path).unwrap().modified().unwrap(),
            before_mtime,
            "a refused save must not bump the file mtime"
        );
        let temp = path.with_file_name(".test_v5_refusal.saproject.tmp");
        assert!(!temp.exists(), "no temp file may be left behind");

        let _ = std::fs::remove_file(&path);
    }

    /// 5. The temp-then-rename helper keeps the previous file intact when the
    ///    temp write fails (a directory blocks the temp path).
    #[test]
    fn atomic_write_failure_preserves_the_previous_file() {
        let path = temp_project("test_atomic_target.saproject");
        write_atomic(&path, "original").unwrap();
        let temp = path.with_file_name(".test_atomic_target.saproject.tmp");
        // Block the temp path with a directory: `File::create` fails before
        // the rename, which is exactly the crash-before-rename window.
        std::fs::create_dir(&temp).unwrap();

        let error = write_atomic(&path, "replacement").unwrap_err();
        assert!(matches!(error, PersistenceError::IoError(_)), "{error:?}");
        assert_eq!(
            std::fs::read_to_string(&path).unwrap(),
            "original",
            "the previous file must survive a failed temp write"
        );

        std::fs::remove_dir(&temp).unwrap();
        write_atomic(&path, "replacement").unwrap();
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "replacement");
        assert!(!temp.exists(), "a successful rename leaves no temp file");

        let _ = std::fs::remove_file(&path);
    }

    /// 6. An unknown/newer version is refused with an actionable error.
    #[test]
    fn unknown_version_is_actionable_and_never_a_partial_load() {
        let json = r#"{"version":99,"model":{"nodes":[]},"app":{}}"#;
        let error = deserialize_project(json).unwrap_err();
        assert_eq!(
            error,
            PersistenceError::UnsupportedVersion {
                found: 99,
                supported: 5
            }
        );
        let message = error.to_string();
        assert!(message.contains("version 99"), "{message}");
        assert!(message.contains("newer build"), "{message}");
        assert!(message.contains("v1–v5"), "{message}");

        // The legacy envelope must reject the same way.
        let legacy = r#"{"format_version":99,"model":{}}"#;
        let error = deserialize_project(legacy).unwrap_err();
        assert!(matches!(
            error,
            PersistenceError::UnsupportedVersion { found: 99, .. }
        ));

        // Neither key is a malformed file, not a silent empty model.
        let error = deserialize_project(r#"{"model":{}}"#).unwrap_err();
        assert!(matches!(error, PersistenceError::JsonError(_)), "{error:?}");
        assert!(error.to_string().contains("neither"), "{error}");
    }

    /// 7. No silent loss: every v4 model field has a v5 home, the section
    ///    lives in the typed `app` payload, and the only normalised-away data
    ///    is the explicitly documented list.
    #[test]
    fn every_v4_field_has_a_v5_home_or_is_explicitly_dropped() {
        let reference = v4_bridge_fixture();
        let v4_file = ProjectFileV4 {
            format_version: 4,
            model: model_to_dto_v4(&reference),
            section: Some(sample_section()),
        };
        let loaded =
            deserialize_loaded_project(&serde_json::to_string_pretty(&v4_file).unwrap()).unwrap();
        let v5_json = serialize_project_with_app(&loaded.model, &loaded.app).unwrap();
        let value: serde_json::Value = serde_json::from_str(&v5_json).unwrap();
        let model = value["model"].as_object().expect("model");

        // v4 `nodes`, `members`, `member_densities`, `supports`, `load_cases`,
        // `combinations`, `nodal_loads`, `member_*_loads`, `springs`,
        // `ground_springs` and all `next_*` counters map here.
        for key in [
            "nodes",
            "materials",
            "sections",
            "members",
            "connectors",
            "load_cases",
            "load_combinations",
            "loads",
            "next_ids",
        ] {
            assert!(model.contains_key(key), "missing v5 home for {key}");
        }
        // Per-node support data (restraints, prescribed values, springs).
        assert!(model["nodes"][0]["support"]["restrained"].is_array());
        assert!(model["nodes"][0]["support"]["prescribed"].is_array());
        assert!(model["nodes"][2]["support"]["springs"].is_array());
        // Member density travels as material `rho`, not a parallel table.
        assert!(!model.contains_key("member_densities"));
        assert!(
            model["materials"]
                .as_array()
                .unwrap()
                .iter()
                .any(|m| { m["rho"].as_f64().map(|rho| rho == 2700.0).unwrap_or(false) })
        );
        // The Section-module state is app data now.
        assert!(value["app"]["section"].is_object());
        assert!(value["app"]["active_case"].is_number());

        // The only data v4 had that v5 does not carry verbatim is listed by
        // name in `V4_DROPPED_FIELDS`; that list is pinned in its own test.
    }

    /// The v4→v5 normalisations are exactly these two, and nothing else may
    /// join the list silently.  Both entries describe data that is rebuilt on
    /// load (support entries/order), never an engineering quantity.
    #[test]
    fn v4_dropped_fields_is_exactly_the_documented_normalisations() {
        let fields: Vec<&str> = V4_DROPPED_FIELDS.iter().map(|(field, _)| *field).collect();
        assert_eq!(
            fields,
            vec![
                "model.supports[].dofs where all six DOFs are free",
                "model.supports[] / model.ground_springs[] list order",
            ],
            "adding a dropped field is a data-loss change: update the list and this test together"
        );
        assert!(
            V4_DROPPED_FIELDS.iter().all(|(_, why)| !why.is_empty()),
            "{V4_DROPPED_FIELDS:?}"
        );
    }

    /// Every record at one member/case/position is a separate `LoadId` in v5,
    /// so a model with two co-located point loads saves (it used to refuse)
    /// and reloads as two records whose values are preserved, not summed.
    #[test]
    fn co_located_point_loads_save_and_reload_as_distinct_records() {
        let mut model = sample_model();
        let member = MemberId(0);
        let first = MemberPointLoad3D::new(0.5, 0.0, -2.0e3, 0.0);
        model.add_member_point_load(member, first).unwrap();
        model.add_member_point_load(member, first).unwrap();

        let path = temp_project("test_v5_colocated_points.saproject");
        save_project(&path, &model).expect("co-located point loads are representable in v5");

        let text = std::fs::read_to_string(&path).unwrap();
        let value: serde_json::Value = serde_json::from_str(&text).unwrap();
        let points: Vec<&serde_json::Value> = value["model"]["loads"]["member"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|load| load["type"] == serde_json::json!("point"))
            .collect();
        assert_eq!(points.len(), 2, "two loads, not one merged load: {text}");
        assert_ne!(
            points[0]["id"], points[1]["id"],
            "each record keeps its own LoadId: {text}"
        );

        let loaded = load_project(&path).unwrap();
        let records = loaded.member_point_loads_all();
        assert_eq!(records.len(), 2, "two records, not one summed record");
        for (mid, load, case) in records {
            assert_eq!(*mid, member);
            assert_eq!(*case, LoadCaseId(0));
            assert_eq!(load.xi.to_bits(), 0.5f64.to_bits());
            assert_eq!(load.fx.to_bits(), 0.0f64.to_bits());
            assert_eq!(load.fy.to_bits(), (-2.0e3f64).to_bits());
            assert_eq!(load.fz.to_bits(), 0.0f64.to_bits());
        }
        assert!(
            loaded.load_warnings().is_empty(),
            "{:?}",
            loaded.load_warnings()
        );

        let _ = std::fs::remove_file(&path);
    }

    // ── P1d-1: app payload degradation ─────────────────────────────────

    /// A v5 file with no `app` key (every older v5 file) must load silently:
    /// no warning, default view state.
    #[test]
    fn missing_app_payload_is_a_silent_no_op() {
        let json = serialize_project(&sample_model()).unwrap();
        let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
        value.as_object_mut().unwrap().remove("app");
        let json = serde_json::to_string(&value).unwrap();

        let loaded = deserialize_loaded_project(&json).unwrap();
        assert_eq!(loaded.app, ProjectAppFileV1::default());
        assert!(
            loaded.app_warnings.is_empty(),
            "a missing app payload must not warn: {:?}",
            loaded.app_warnings
        );
        assert_eq!(loaded.model.n_nodes(), 2);
    }

    /// An empty `app` object (an older writer that had no view state) is also
    /// a silent no-op.
    #[test]
    fn empty_app_object_is_a_silent_no_op() {
        let json = serialize_project(&sample_model()).unwrap();
        let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
        value["app"] = serde_json::json!({});
        let json = serde_json::to_string(&value).unwrap();

        let loaded = deserialize_loaded_project(&json).unwrap();
        assert_eq!(loaded.app, ProjectAppFileV1::default());
        assert!(loaded.app_warnings.is_empty(), "{:?}", loaded.app_warnings);
    }

    /// A bad field is dropped with a warning; the model and the other view
    /// fields still load.
    #[test]
    fn bad_app_field_degrades_with_a_warning_and_keeps_the_model() {
        let model = sample_model();
        let app = sample_app(LoadCaseId(0));
        let json = serialize_project_with_app(&model, &app).unwrap();
        let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
        value["app"]["camera"]["target"] = serde_json::json!("not-a-vector");
        let json = serde_json::to_string(&value).unwrap();

        let loaded = deserialize_loaded_project(&json).unwrap();
        assert_eq!(loaded.model.n_nodes(), 2, "the model must still load");
        assert!(loaded.app.camera.is_none(), "only the camera is dropped");
        assert_eq!(loaded.app.module.as_deref(), Some("Load"));
        assert!(loaded.app.display.is_some(), "display is salvaged");
        assert_eq!(loaded.app_warnings.len(), 1, "{:?}", loaded.app_warnings);
        assert!(
            loaded.app_warnings[0].contains("app.camera"),
            "{:?}",
            loaded.app_warnings
        );
    }

    /// An out-of-range enum index inside `display` is rejected by the existing
    /// display decoder; the payload degrades instead of failing the load.
    #[test]
    fn out_of_range_display_index_degrades_with_a_warning() {
        let model = sample_model();
        let app = sample_app(LoadCaseId(0));
        let json = serialize_project_with_app(&model, &app).unwrap();
        let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
        value["app"]["display"]["mode"] = serde_json::json!(99);
        let json = serde_json::to_string(&value).unwrap();

        let loaded = deserialize_loaded_project(&json).unwrap();
        assert_eq!(loaded.model.n_nodes(), 2);
        assert!(loaded.app.display.is_none());
        assert_eq!(loaded.app_warnings.len(), 1, "{:?}", loaded.app_warnings);
        assert!(
            loaded.app_warnings[0].contains("app.display"),
            "{:?}",
            loaded.app_warnings
        );
        assert_eq!(loaded.app.module.as_deref(), Some("Load"));
    }

    /// `app` that is not even an object (e.g. a number) must degrade, not
    /// abort the open.
    #[test]
    fn non_object_app_payload_degrades_with_a_warning() {
        let json = serialize_project(&sample_model()).unwrap();
        let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
        value["app"] = serde_json::json!(42);
        let json = serde_json::to_string(&value).unwrap();

        let loaded = deserialize_loaded_project(&json).unwrap();
        assert_eq!(loaded.model.n_nodes(), 2);
        assert_eq!(loaded.app, ProjectAppFileV1::default());
        assert_eq!(loaded.app_warnings.len(), 1, "{:?}", loaded.app_warnings);
        assert!(
            loaded.app_warnings[0].contains("not a JSON object"),
            "{:?}",
            loaded.app_warnings
        );
    }
}
