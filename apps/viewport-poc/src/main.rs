//! Desktop application — egui + eframe.
//!
//! Run with: `cargo run -p viewport-poc`
//!
//! This file defines the [`ViewportApp`] state, its `eframe::App`
//! implementation (which orchestrates the panel modules in [`ui`]), and the
//! `main()` entry point.  The application command logic lives in
//! [`ui::actions`]; all rendering lives in the other [`ui`] submodules.

// The UI module tree is part of the binary crate so it can reach the
// application state defined below.
mod ui;

use structural_analysis::SpringStiffness;
use viewport_poc::{
    app_state::{AppMessage, Project},
    camera::Camera3D,
    display::ResultDisplayState,
    edit_history::EditHistory,
    edit_model::{MemberId, MemberPointLoad3D, NodalLoadSpec, NodeId, SupportSpec},
    model, persistence,
    scene::ViewportScene,
    selection::{SelectionSet, SelectionState},
};

use ui::WorkModule;
use ui::inspector::RightPanelMode;
use ui::status::BottomTab;

/// Minimum inner window size (points).
///
/// The window is undecorated and its chrome (title bar, module strip, status
/// line) is drawn by the app, so it must not be squeezable into a size where
/// the custom title bar and resize grips become unusable.
const MIN_INNER_SIZE: [f32; 2] = [700.0, 450.0];

/// The window title.  Taskbar / OS text and the handle `ui::titlebar` uses to
/// ask Windows for rounded corners — a single constant so the two can never
/// drift apart.  The string itself is unchanged.
const WINDOW_TITLE: &str = "Section Properties & Frame Analysis";

/// Margin (points) kept free around the window when it is fitted to the
/// monitor it opened on, leaving room for the taskbar and the drawn title bar.
const WINDOW_FIT_MARGIN: f32 = 40.0;

// ── Measurement tools (P31) ─────────────────────────────────────────────

/// Active measurement tool mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum MeasureMode {
    /// No measurement tool active.
    #[default]
    None,
    /// Distance between two clicked nodes.
    Distance,
    /// Angle at the middle of three clicked nodes.
    Angle,
}

/// Measurement annotation kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MeasureKind {
    /// Distance between two points.
    Distance,
    /// Angle at the middle point (three points: A, vertex, B).
    Angle,
}

/// A persistent viewport measurement annotation.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct MeasureAnnotation {
    /// The kind of measurement.
    pub(crate) kind: MeasureKind,
    /// The 3-D points that define the measurement.
    pub(crate) points: Vec<[f64; 3]>,
    /// The computed value (distance in m, angle in degrees).
    pub(crate) value: f64,
}

impl MeasureAnnotation {
    /// Create a distance annotation between two points.
    pub(crate) fn distance(a: [f64; 3], b: [f64; 3]) -> Self {
        let d = (b[0] - a[0]).hypot(b[1] - a[1]).hypot(b[2] - a[2]);
        Self {
            kind: MeasureKind::Distance,
            points: vec![a, b],
            value: d,
        }
    }

    /// Create an angle annotation at the vertex of three points.
    ///
    /// Returns `None` when the two arms are degenerate (zero length).
    pub(crate) fn angle(a: [f64; 3], vertex: [f64; 3], b: [f64; 3]) -> Option<Self> {
        let v1 = [a[0] - vertex[0], a[1] - vertex[1], a[2] - vertex[2]];
        let v2 = [b[0] - vertex[0], b[1] - vertex[1], b[2] - vertex[2]];
        let n1 = v1[0].hypot(v1[1]).hypot(v1[2]);
        let n2 = v2[0].hypot(v2[1]).hypot(v2[2]);
        if n1 < 1e-12 || n2 < 1e-12 {
            return None;
        }
        let cos = (v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (n1 * n2);
        let cos = cos.clamp(-1.0, 1.0);
        let deg = cos.acos().to_degrees();
        Some(Self {
            kind: MeasureKind::Angle,
            points: vec![a, vertex, b],
            value: deg,
        })
    }
}

// ── Snap system (P33) ───────────────────────────────────────────────────

/// Kind of snap target detected under the cursor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SnapKind {
    /// Grid intersection on the Y = 0 plane.
    Grid,
    /// Existing model node.
    Node,
    /// Member midpoint.
    Midpoint,
}

/// A detected snap point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct SnapTarget {
    /// World-space position of the snap.
    pub(crate) position: [f64; 3],
    /// What was snapped to.
    pub(crate) kind: SnapKind,
    /// Node ID when `kind == Node`, otherwise `None`.
    pub(crate) node_id: Option<viewport_poc::edit_model::NodeId>,
}

/// Per-kind snap toggles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SnapSettings {
    /// Snap to grid intersections.
    pub(crate) grid: bool,
    /// Snap to existing nodes.
    pub(crate) node: bool,
    /// Snap to member midpoints.
    pub(crate) midpoint: bool,
}

impl Default for SnapSettings {
    fn default() -> Self {
        Self::all()
    }
}

impl SnapSettings {
    /// All snap kinds enabled.
    pub(crate) fn all() -> Self {
        Self {
            grid: true,
            node: true,
            midpoint: true,
        }
    }

    /// True when at least one kind is enabled.
    pub(crate) fn is_any(&self) -> bool {
        self.grid || self.node || self.midpoint
    }
}

// ── App state ───────────────────────────────────────────────────────────
struct ViewportApp {
    project: Project,
    scene: Option<ViewportScene>,
    camera: Camera3D,
    /// Authoritative multi-selection (Phase P6).
    selected: SelectionSet,
    /// Single-entity projection of [`selected`](Self::selected): the
    /// *primary* (last-clicked) entity.  Kept in lock-step with
    /// [`selected`](Self::selected) by [`ViewportApp::set_selection`]; it exists
    /// only so the legacy single-entity consumers (`ui/diagrams.rs`,
    /// `ui/section.rs`) keep reading a plain [`SelectionState`].
    selection: SelectionState,
    display: ResultDisplayState,
    /// Cached stress field for the currently selected contour quantity (when
    /// it is a non-VonMises stress).  Recomputed when the quantity or the
    /// analysis result changes.
    cached_stress_field: Option<(viewport_poc::display::ContourQuantity, Vec<f64>)>,
    messages: Vec<AppMessage>,
    new_node_x: String,
    new_node_y: String,
    new_node_z: String,
    new_member_i: String,
    new_member_j: String,
    member_edit: MemberEditBuffer,
    project_path: Option<std::path::PathBuf>,
    /// Path of the last successfully opened / saved project.  Restored from
    /// settings at startup and re-persisted on every successful open / save, so
    /// **Open** / **Save** work immediately without re-typing a path.
    last_project_path: Option<std::path::PathBuf>,
    saved_fingerprint: Option<u64>,
    file_path_input: String,
    /// One-shot request raised when Open / Save has no usable path: the left
    /// panel's "Project file" section expands and focuses its path field on the
    /// next frame, guiding the user instead of dead-ending.  In-memory only.
    focus_project_path: bool,
    show_unsaved_dialog: bool,
    pending_action: PendingAction,
    history: EditHistory,
    /// Active MIDAS-style work module.  The top module strip is the **single**
    /// switcher: it selects both the inspector sections and the centre
    /// workspace content (`ui::workspace::CentreContent::for_module`).  Pure
    /// view state — it never changes the model.
    module: WorkModule,
    /// Active bottom-dock tab.
    bottom_tab: BottomTab,
    /// Whether the Messages / Results dock is collapsed.  Kept in memory only
    /// (not persisted): a collapsed dock frees its space for the viewport.
    bottom_dock_collapsed: bool,
    /// Whether the right-hand inspector panel is collapsed.  Kept in memory
    /// only (not persisted): a collapsed panel is not created at all, so the
    /// viewport reclaims its space.
    inspector_collapsed: bool,
    /// Whether the left Project panel is collapsed (Phase 159-B).
    left_panel_collapsed: bool,
    /// Active right-panel mode (Inspector / Agent / Outline, Phase 159-B).
    right_panel_mode: RightPanelMode,
    /// Active left Tree-Menu tab (MIDAS Gen NX operation model).  View state
    /// only: it never bumps the revision (persisted with the layout preset,
    /// mirroring the right-panel mode).
    left_tree_tab: ui::tree_menu::TreeTab,
    /// Section-module builder state (definition + cached properties).
    section_editor: ui::section::SectionEditorState,
    /// egui chrome theme (true = dark).
    dark_mode: bool,
    /// Active unit system (display only — the model stays SI).
    units: viewport_poc::units::UnitSystem,
    /// `true` once "set as default" was used, so the choice is persisted.
    default_units_persisted: bool,
    /// Unit System dialog state (`None` = closed).
    units_dialog: Option<ui::units::UnitsDialogState>,
    /// UI language (display only).
    lang: viewport_poc::i18n::Lang,
    /// Path of the persisted app-settings file.
    settings_path: std::path::PathBuf,
    /// `dark_mode` value last written to the settings file.
    last_persisted_dark_mode: bool,
    /// Last observed window size (points), captured each frame for persistence.
    window_size: Option<[f32; 2]>,
    /// Entity that was under the cursor when the viewport context menu opened
    /// (captured on the right-click frame so the menu content is stable).
    ctx_menu_target: SelectionState,
    /// Double-click quick-edit popup state; `None` = closed.
    quick_edit: Option<QuickEdit>,
    /// Boundary quick-add popup state (Support / Node Load / Mem Load,
    /// opened from the Boundary menu or the command palette); `None` = closed.
    boundary_popup: Option<BoundaryPopup>,
    /// Screen position where a rubber-band box-select drag began
    /// (a plain primary drag), or `None` when no box select is active.
    box_select_start: Option<egui::Pos2>,
    /// Active node drag-to-move state, or `None` when no drag-move is active.
    drag_move: Option<DragMoveState>,
    /// Clipboard holding copied nodes and members for paste operations.
    clipboard: Option<ClipboardData>,
    /// User-defined named selections (groups).  In-memory only.
    named_selections: Vec<(String, SelectionSet)>,
    /// Transform dialog (translate / mirror / array), or `None` when closed.
    transform_dialog: Option<TransformDialog>,
    /// Command Palette state (Phase 159-A, Ctrl+Shift+P); in-memory only.
    palette: ui::palette::PaletteState,
    /// Load-module view state: staging buffer for a new load case's name.
    new_case_name: String,
    /// Load-module view state: staging buffer for a new combination's name.
    new_combo_name: String,
    /// Selected standard for auto-combination generation.
    auto_combo_standard: viewport_poc::auto_combo::CombinationStandard,
    /// Moving-load analysis state (lane members, vehicle axles, results).
    moving_load: MovingLoadState,
    /// Deformation animation state (play/pause, time, speed).
    animation: AnimationState,
    /// Normalised position [0, 1] along the selected member for section
    /// stress inspection (0 = end i, 1 = end j).
    stress_xi: f64,
    /// Last stability check result (structured diagnostic, P12).
    stability_check: Option<viewport_poc::model_check::StabilityReport>,
    /// Auto lateral load (seismic / wind) generator state.
    lateral_load: LateralLoadState,
    /// User-selected steel design code override (`None` = auto-detect).
    steel_design_code: Option<design_codes::DesignCode>,
    /// Combination currently open in the combination term editor.
    editing_combination: Option<viewport_poc::edit_model::LoadCaseId>,
    /// Staged combination terms `(case, factor)` for the term editor; the
    /// model is updated only when the user applies.
    combo_terms_buffer: Vec<(viewport_poc::edit_model::LoadCaseId, f64)>,
    /// User-extensible material library (built-ins + user entries).  The user
    /// entries are persisted in the settings file under the `"materials"` key.
    materials: viewport_poc::materials::MaterialLibrary,
    /// Library snapshot last written to disk (change detection for saving).
    last_saved_materials: Option<viewport_poc::materials::MaterialLibrary>,
    /// Four-view layout toggle (false = single viewport).
    four_view: bool,
    /// Active viewport index in four-view mode (0 = TL, 1 = TR, 2 = BL, 3 = BR).
    active_viewport: usize,
    /// Cameras for all 4 quadrants in four-view mode (index 0 = TL, etc.).
    /// `cameras[active_viewport]` is kept in sync with `camera` each frame.
    viewport_cameras: [Camera3D; 4],
    /// User-saved named views (camera snapshots).
    saved_views: Vec<viewport_poc::camera::NamedView>,
    /// Last model-check report (`None` = dialog not shown).
    model_check_report: Option<viewport_poc::model_check::ModelCheckReport>,
    /// Entity currently under the cursor (hover highlight), reset to `None`
    /// when the pointer leaves the viewport or no entity is hit.
    hovered_entity: SelectionState,
    /// Active measurement tool mode (P31).
    measure_mode: MeasureMode,
    /// Interactive node-insertion mode (P3-16).  When active, viewport clicks
    /// create a node at the snapped or grid-plane position.
    insert_node_mode: bool,
    /// Staging points for the in-progress measurement.
    measure_staging: Vec<[f64; 3]>,
    /// Persistent measurement annotations displayed in the viewport.
    measure_annotations: Vec<MeasureAnnotation>,
    /// Snap settings — which kinds are active (P33).
    snap_settings: SnapSettings,
    /// Snap point currently under the cursor, updated each frame during hover
    /// (P33).  `None` when snapping is disabled or no target is within range.
    active_snap: Option<SnapTarget>,
}

/// State for the moving-load (vehicle envelope) analysis panel.
#[derive(Clone)]
struct MovingLoadState {
    /// Lane member indices selected by the user (model order).
    lane_members: Vec<usize>,
    /// Vehicle axles as `(offset_m, magnitude_N)` pairs.
    axles: Vec<(f64, f64)>,
    /// Sampling step along the lane [m].
    step: f64,
    /// Gravity direction `[dx, dy, dz]`, default `[0, 0, -1]` (downward).
    direction: [f64; 3],
    /// Last envelope result: `(position_m, value)` samples.
    envelope: Vec<(f64, f64)>,
    /// Envelope min and max.
    min_max: Option<(f64, f64, f64, f64)>,
    /// Response function for the envelope / influence line.
    response_function: ResponseFunction,
    /// Last influence-line result: `(position_m, value)` samples.
    influence_line: Vec<(f64, f64)>,
    /// Influence-line min and max.
    influence_min_max: Option<(f64, f64, f64, f64)>,
    /// Companion uniform lane load [N/m] from the selected preset, or `None`.
    uniform_load: Option<f64>,
    /// Currently selected vehicle preset, or `None` for a custom vehicle.
    vehicle_preset: Option<structural_analysis::VehiclePreset>,
}

/// Response quantity for the moving-load envelope / influence line.
#[derive(Clone, Copy, PartialEq)]
enum ResponseFunction {
    /// Maximum nodal displacement magnitude across all nodes.
    MaxDisplacement,
    /// Maximum X-direction displacement.
    MaxDispX,
    /// Maximum Y-direction displacement.
    MaxDispY,
    /// Maximum Z-direction displacement.
    MaxDispZ,
    /// Maximum bending moment My at midspan of the first lane member.
    MaxMomentY,
    /// Maximum bending moment Mz at midspan of the first lane member.
    MaxMomentZ,
    /// Maximum axial force in the first lane member.
    MaxAxialForce,
}

impl ResponseFunction {
    fn label(self) -> &'static str {
        match self {
            Self::MaxDisplacement => "Max displacement magnitude",
            Self::MaxDispX => "Max displacement X",
            Self::MaxDispY => "Max displacement Y",
            Self::MaxDispZ => "Max displacement Z",
            Self::MaxMomentY => "Max moment My (lane member 1)",
            Self::MaxMomentZ => "Max moment Mz (lane member 1)",
            Self::MaxAxialForce => "Max axial force (lane member 1)",
        }
    }

    const ALL: [ResponseFunction; 7] = [
        ResponseFunction::MaxDisplacement,
        ResponseFunction::MaxDispX,
        ResponseFunction::MaxDispY,
        ResponseFunction::MaxDispZ,
        ResponseFunction::MaxMomentY,
        ResponseFunction::MaxMomentZ,
        ResponseFunction::MaxAxialForce,
    ];
}

impl Default for MovingLoadState {
    fn default() -> Self {
        Self {
            lane_members: Vec::new(),
            axles: vec![(0.0, 100e3), (4.5, 100e3)],
            step: 0.5,
            direction: [0.0, 0.0, -1.0],
            envelope: Vec::new(),
            min_max: None,
            response_function: ResponseFunction::MaxDisplacement,
            influence_line: Vec::new(),
            influence_min_max: None,
            uniform_load: None,
            vehicle_preset: None,
        }
    }
}

/// Animation playback mode — determines how the animation factor evolves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum AnimationMode {
    /// Triangular wave [0, 1] for static deformation animation.
    #[default]
    Deformation,
    /// Sinusoidal wave [-1, 1] for modal mode-shape oscillation.
    Modal,
    /// Step-through for time-history response playback.
    TimeHistory,
}

/// Deformation animation state for the viewport.
#[derive(Clone)]
struct AnimationState {
    /// Whether animation is currently playing.
    playing: bool,
    /// Accumulated animation time [s].
    time: f64,
    /// Animation cycle period [s] — one full cycle.
    period: f64,
    /// Animation playback mode.
    mode: AnimationMode,
    /// Last mode auto-detected from the analysis kind.  Used to avoid
    /// overriding a user's manual mode choice every frame.
    last_detected: AnimationMode,
    /// Manually selected time-history step (scrub/seek).  `None` = use
    /// automatic playback position.  Cleared on Play.
    manual_th_step: Option<usize>,
}

impl Default for AnimationState {
    fn default() -> Self {
        Self {
            playing: false,
            time: 0.0,
            period: 3.0,
            mode: AnimationMode::Deformation,
            last_detected: AnimationMode::Deformation,
            manual_th_step: None,
        }
    }
}

impl AnimationState {
    /// Advance the animation by `dt` seconds.
    fn advance(&mut self, dt: f64) {
        if self.playing {
            self.time += dt;
            if self.time > self.period {
                self.time -= self.period;
            }
            if self.mode == AnimationMode::TimeHistory {
                self.manual_th_step = None;
            }
        }
    }

    /// Current animation factor.
    ///
    /// * `Deformation` — triangular wave [0, 1] (0 → 1 → 0).
    /// * `Modal` — sinusoidal wave [-1, 1] (full oscillation).
    /// * `TimeHistory` — always 1.0 (the displacement field itself changes
    ///   per step; see [`th_step`](Self::th_step)).
    fn factor(&self) -> f64 {
        if !self.playing {
            return 1.0;
        }
        let phase = self.time / self.period;
        match self.mode {
            AnimationMode::Deformation => {
                if phase < 0.5 {
                    2.0 * phase
                } else {
                    2.0 * (1.0 - phase)
                }
            }
            AnimationMode::Modal => (2.0 * std::f64::consts::PI * phase).sin(),
            AnimationMode::TimeHistory => 1.0,
        }
    }

    /// Current time-history step index for `TimeHistory` mode.
    ///
    /// Returns `None` for non-TH modes or when `n_steps == 0`.
    fn th_step(&self, n_steps: usize) -> Option<usize> {
        if n_steps == 0 || self.mode != AnimationMode::TimeHistory {
            return None;
        }
        if let Some(manual) = self.manual_th_step {
            return Some(manual.min(n_steps - 1));
        }
        if !self.playing {
            return Some(0);
        }
        let phase = self.time / self.period;
        let idx = (phase * n_steps as f64).floor() as usize;
        Some(idx.min(n_steps - 1))
    }
}

/// Auto lateral load (seismic / wind) generator state.
#[derive(Clone)]
struct LateralLoadState {
    /// `true` = seismic, `false` = wind.
    seismic: bool,
    /// Story table: (height [m], weight [N]).
    stories: Vec<(f64, f64)>,
    // Seismic parameters.
    period: f64,
    importance_factor: f64,
    response_modification: f64,
    sds: f64,
    sd1: f64,
    alpha1: f64,
    /// `true` = GB 50011, `false` = ASCE 7.
    use_gb_code: bool,
    // Wind parameters.
    basic_speed: f64,
    air_density: f64,
    shape_coefficient: f64,
    /// Lateral direction: `true` = X, `false` = Y.
    dir_x: bool,
    /// `true` = create a new load case for the generated forces.
    create_new_case: bool,
}

impl Default for LateralLoadState {
    fn default() -> Self {
        Self {
            seismic: true,
            stories: vec![(3.0, 1.0e6), (6.0, 1.0e6)],
            period: 0.4,
            importance_factor: 1.0,
            response_modification: 8.0,
            sds: 1.0,
            sd1: 0.4,
            alpha1: 0.08,
            use_gb_code: false,
            basic_speed: 30.0,
            air_density: 1.225,
            shape_coefficient: 1.3,
            dir_x: true,
            create_new_case: true,
        }
    }
}

/// Action waiting for unsaved-changes confirmation.
#[derive(Clone, Copy, PartialEq)]
enum PendingAction {
    None,
    New,
    Open,
    Clear,
    LoadPreset(model::PresetModel),
}

/// State for an in-progress drag-to-move node operation.
#[derive(Clone, Copy)]
struct DragMoveState {
    /// The node being dragged.
    node_id: viewport_poc::edit_model::NodeId,
    /// The work-plane normal (camera forward at drag start), used to
    /// convert screen movement back to 3D.
    plane_normal: [f64; 3],
    /// The work-plane point (node position at drag start).
    plane_point: [f64; 3],
}

/// Clipboard data for copy/paste of nodes and members.
#[derive(Clone)]
struct ClipboardData {
    /// Copied nodes as (position, original-id).
    nodes: Vec<([f64; 3], viewport_poc::edit_model::NodeId)>,
    /// Copied members with full property data.
    members: Vec<CopiedMember>,
    /// Centroid of the copied selection (subtracted so paste is relative).
    centroid: [f64; 3],
}

/// A member's property snapshot for clipboard / transform operations.
#[derive(Clone)]
struct CopiedMember {
    node_i: viewport_poc::edit_model::NodeId,
    node_j: viewport_poc::edit_model::NodeId,
    ref_vec: [f64; 3],
    section: structural_analysis::FrameSection3D,
    density: f64,
    releases: [bool; 12],
    section_id: Option<structural_model::SectionId>,
    material_id: Option<structural_model::MaterialId>,
}

/// Mirror operation mode.
#[derive(Clone, Copy, PartialEq)]
enum MirrorMode {
    /// Move selected nodes to their mirrored positions.
    InPlace,
    /// Create mirrored copies, keeping the originals.
    Copy,
}

/// Transform dialog state (translate / mirror / linear array / rotate / scale / polar array).
enum TransformDialog {
    /// Translate selection by (dx, dy, dz).
    Translate { dx: f64, dy: f64, dz: f64 },
    /// Mirror about a plane.
    Mirror {
        axis: MirrorAxis,
        mode: MirrorMode,
        custom: bool,
        px: f64,
        py: f64,
        pz: f64,
        nx: f64,
        ny: f64,
        nz: f64,
    },
    /// Linear array: `count` copies at (dx, dy, dz) spacing.
    Array {
        count: usize,
        dx: f64,
        dy: f64,
        dz: f64,
    },
    /// Rotate selection by `angle_deg` about `axis`.
    Rotate {
        axis: RotateAxis,
        angle_deg: f64,
        mode: MirrorMode,
        custom: bool,
        px: f64,
        py: f64,
        pz: f64,
        ax: f64,
        ay: f64,
        az: f64,
    },
    /// Scale selection by (sx, sy, sz) about a center point.
    Scale {
        sx: f64,
        sy: f64,
        sz: f64,
        custom_center: bool,
        cx: f64,
        cy: f64,
        cz: f64,
    },
    /// Polar array: `count` copies rotated about `axis` through `total_deg`.
    PolarArray {
        count: usize,
        axis: RotateAxis,
        total_deg: f64,
    },
    /// Divide selected members into `n` segments.
    Divide { n: usize },
    /// Merge coincident nodes within `tolerance`.
    Merge { tolerance: f64 },
    /// Save the current selection as a named set.
    SaveSelection { name: String },
    /// Renumber nodes sorted by a coordinate axis.
    Renumber { axis: RenumberAxis },
    /// Align selected nodes to a plane perpendicular to `axis` at `value`.
    Align { axis: AlignAxis, value: f64 },
    /// Convert selected members to a structural type via end releases.
    ConvertElement { kind: ElementKind },
    /// Generate a line of nodes and members between two points.
    LineMesh {
        x0: f64,
        y0: f64,
        z0: f64,
        x1: f64,
        y1: f64,
        z1: f64,
        n: usize,
    },
    /// Generate a rectangular grid of nodes and members in the XY plane.
    GridMesh {
        x0: f64,
        y0: f64,
        z0: f64,
        dx: f64,
        dy: f64,
        nx: usize,
        ny: usize,
    },
    /// Generate nodes and members along a circular arc in the XY plane.
    ArcMesh {
        cx: f64,
        cy: f64,
        cz: f64,
        radius: f64,
        start_deg: f64,
        end_deg: f64,
        n: usize,
    },
}

/// Axis for node renumbering (sort by this coordinate).
#[derive(Clone, Copy, PartialEq)]
enum RenumberAxis {
    X,
    Y,
    Z,
}

impl RenumberAxis {
    fn label(self) -> &'static str {
        match self {
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
        }
    }

    const ALL: [RenumberAxis; 3] = [RenumberAxis::X, RenumberAxis::Y, RenumberAxis::Z];
}

/// Axis for node alignment (project onto the plane perpendicular to this axis).
#[derive(Clone, Copy, PartialEq)]
enum AlignAxis {
    X,
    Y,
    Z,
}

impl AlignAxis {
    fn label(self) -> &'static str {
        match self {
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
        }
    }

    const ALL: [AlignAxis; 3] = [AlignAxis::X, AlignAxis::Y, AlignAxis::Z];
}

/// Structural element type for end-release conversion.
#[derive(Clone, Copy, PartialEq)]
enum ElementKind {
    /// Fully rigid frame (no releases).
    Frame,
    /// Truss: release all rotations at both ends.
    Truss,
    /// Pin-pin: release bending rotations at both ends, keep torsion.
    PinPin,
    /// Pin at end i, fixed at end j.
    PinFixed,
    /// Fixed at end i, pin at end j.
    FixedPin,
}

impl ElementKind {
    fn label(self) -> &'static str {
        match self {
            Self::Frame => "Frame (rigid)",
            Self::Truss => "Truss",
            Self::PinPin => "Pin-Pin",
            Self::PinFixed => "Pin-Fixed",
            Self::FixedPin => "Fixed-Pin",
        }
    }

    const ALL: [ElementKind; 5] = [
        ElementKind::Frame,
        ElementKind::Truss,
        ElementKind::PinPin,
        ElementKind::PinFixed,
        ElementKind::FixedPin,
    ];

    /// The 12-component end-release pattern `(ux_i, uy_i, uz_i, rx_i, ry_i, rz_i,
    /// ux_j, uy_j, uz_j, rx_j, ry_j, rz_j)`.
    fn releases(self) -> [bool; 12] {
        match self {
            Self::Frame => [false; 12],
            Self::Truss => [
                false, false, false, true, true, true, false, false, false, true, true, true,
            ],
            Self::PinPin => [
                false, false, false, false, true, true, false, false, false, false, true, true,
            ],
            Self::PinFixed => [
                false, false, false, false, true, true, false, false, false, false, false, false,
            ],
            Self::FixedPin => [
                false, false, false, false, false, false, false, false, false, false, true, true,
            ],
        }
    }
}

/// Rotation axis selection.
#[derive(Clone, Copy, PartialEq)]
enum RotateAxis {
    /// About the X axis.
    X,
    /// About the Y axis.
    Y,
    /// About the Z axis.
    Z,
}

impl RotateAxis {
    fn label(self) -> &'static str {
        match self {
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
        }
    }

    const ALL: [RotateAxis; 3] = [RotateAxis::X, RotateAxis::Y, RotateAxis::Z];
}

/// Mirror plane axis selection.
#[derive(Clone, Copy, PartialEq)]
enum MirrorAxis {
    /// Mirror about the YZ plane (flip X).
    Yz,
    /// Mirror about the XZ plane (flip Y).
    Xz,
    /// Mirror about the XY plane (flip Z).
    Xy,
}

/// Temporary buffer for member property editing.
///
/// Holds section (E, G, A, Iy, Iz, J) and ref_vec (rx, ry, rz) values
/// being edited in the inspector.  Values are only applied to the
/// EditModel when the user clicks "Apply".
struct MemberEditBuffer {
    /// The MemberId this buffer corresponds to.
    member_id: Option<MemberId>,
    e: f64,
    g: f64,
    area: f64,
    iy: f64,
    iz: f64,
    j: f64,
    ref_x: f64,
    ref_y: f64,
    ref_z: f64,
    load_qx: f64,
    load_qy: f64,
    load_qz: f64,
    point_loads: Vec<MemberPointLoad3D>,
    temp_delta_t: f64,
    temp_grad_y: f64,
    temp_grad_z: f64,
    trap_qy_i: f64,
    trap_qy_j: f64,
    trap_qz_i: f64,
    trap_qz_j: f64,
}

impl Default for MemberEditBuffer {
    fn default() -> Self {
        Self {
            member_id: None,
            e: 200e9,
            g: 80e9,
            area: 1e-3,
            iy: 2e-6,
            iz: 1e-6,
            j: 3e-6,
            ref_x: 0.0,
            ref_y: 0.0,
            ref_z: 1.0,
            load_qx: 0.0,
            load_qy: 0.0,
            load_qz: 0.0,
            point_loads: Vec::new(),
            temp_delta_t: 0.0,
            temp_grad_y: 0.0,
            temp_grad_z: 0.0,
            trap_qy_i: 0.0,
            trap_qy_j: 0.0,
            trap_qz_i: 0.0,
            trap_qz_j: 0.0,
        }
    }
}

/// Transient state for the double-click quick-edit popup.
///
/// Node edits use the `x/y/z` fields; member edits reuse the shared
/// [`MemberEditBuffer`] for the section numbers and carry the connectivity
/// text fields here.  Kept in memory only — never serialized.
struct QuickEdit {
    /// Entity being edited (always `Node` or `Member`).
    target: SelectionState,
    /// Screen position to anchor the popup near the cursor.
    anchor: egui::Pos2,
    /// Node coordinates (used for `Node` targets).
    x: f64,
    y: f64,
    z: f64,
    /// Member `i` / `j` node IDs as text (used for `Member` targets).
    node_i: String,
    node_j: String,
}

/// Transient state for the Boundary quick-add popups.
///
/// Each variant targets the **primary** selected entity (a node for Support /
/// Node Load, a member for Mem Load) and carries the values being edited plus
/// a one-line validation error to surface inside the popup.  Applying reuses
/// the shared [`ViewportApp`] edit paths (`commit_edit` / undo) — the popup
/// never mutates the model itself.  Kept in memory only — never serialized.
enum BoundaryPopup {
    /// Support: Fixed / Pinned / Custom (per-DOF) specification.
    Support {
        node: NodeId,
        anchor: egui::Pos2,
        spec: SupportSpec,
        error: Option<String>,
    },
    /// Nodal load: six global components (N, N·m).
    NodeLoad {
        node: NodeId,
        anchor: egui::Pos2,
        load: NodalLoadSpec,
        error: Option<String>,
    },
    /// Member load: uniform local qx/qy/qz plus an optional point load
    /// (position xi + local fx/fy/fz).
    MemLoad {
        member: MemberId,
        anchor: egui::Pos2,
        qx: f64,
        qy: f64,
        qz: f64,
        add_point: bool,
        xi: f64,
        fx: f64,
        fy: f64,
        fz: f64,
        error: Option<String>,
    },
    /// Elastic link (spring) between two nodes: six local-axis stiffnesses
    /// plus the orientation reference vector.
    ElasticLink {
        node_i: NodeId,
        node_j: NodeId,
        anchor: egui::Pos2,
        stiffness: SpringStiffness,
        ref_vec: [f64; 3],
        error: Option<String>,
    },
    /// Rigid master–slave link: the slave node's 6 DOFs are fully tied to the
    /// master's through the rigid-body transformation.
    RigidLink {
        master: NodeId,
        slave: NodeId,
        anchor: egui::Pos2,
        error: Option<String>,
    },
}

impl BoundaryPopup {
    /// Screen anchor the popup was opened at.
    fn anchor(&self) -> egui::Pos2 {
        match self {
            BoundaryPopup::Support { anchor, .. }
            | BoundaryPopup::NodeLoad { anchor, .. }
            | BoundaryPopup::MemLoad { anchor, .. }
            | BoundaryPopup::ElasticLink { anchor, .. }
            | BoundaryPopup::RigidLink { anchor, .. } => *anchor,
        }
    }

    /// Validation error to surface inside the popup, if any.
    fn error(&self) -> Option<&str> {
        match self {
            BoundaryPopup::Support { error, .. }
            | BoundaryPopup::NodeLoad { error, .. }
            | BoundaryPopup::MemLoad { error, .. }
            | BoundaryPopup::ElasticLink { error, .. }
            | BoundaryPopup::RigidLink { error, .. } => error.as_deref(),
        }
    }

    /// Record a validation error; keeps the popup open.
    fn set_error(&mut self, msg: String) {
        match self {
            BoundaryPopup::Support { error, .. }
            | BoundaryPopup::NodeLoad { error, .. }
            | BoundaryPopup::MemLoad { error, .. }
            | BoundaryPopup::ElasticLink { error, .. }
            | BoundaryPopup::RigidLink { error, .. } => *error = Some(msg),
        }
    }
}

/// Model-check report dialog (P25b).
fn show_model_check_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(report) = &app.model_check_report else {
        return;
    };
    let mut open = true;
    egui::Window::new("Model Check")
        .open(&mut open)
        .resizable(false)
        .collapsible(false)
        .default_width(420.0)
        .show(ctx, |ui| {
            use viewport_poc::model_check::CheckStatus;
            let fails = report.fail_count();
            let warns = report.warning_count();
            if fails == 0 && warns == 0 {
                ui.label(
                    egui::RichText::new("\u{2713} All checks passed")
                        .color(egui::Color32::from_rgb(80, 200, 80)),
                );
            } else {
                if fails > 0 {
                    ui.label(
                        egui::RichText::new(format!("\u{2717} {fails} check(s) failed"))
                            .color(egui::Color32::from_rgb(220, 80, 80)),
                    );
                }
                if warns > 0 {
                    ui.label(
                        egui::RichText::new(format!("\u{26a0} {warns} warning(s)"))
                            .color(egui::Color32::from_rgb(220, 180, 40)),
                    );
                }
            }
            ui.separator();
            egui::Grid::new("model_check_grid")
                .num_columns(3)
                .striped(true)
                .show(ui, |ui| {
                    for r in &report.results {
                        let (icon, color) = match r.status {
                            CheckStatus::Pass => ("\u{2713}", egui::Color32::from_rgb(80, 200, 80)),
                            CheckStatus::Warning => ("\u{26a0}", egui::Color32::from_rgb(220, 180, 40)),
                            CheckStatus::Fail => ("\u{2717}", egui::Color32::from_rgb(220, 80, 80)),
                        };
                        ui.label(egui::RichText::new(icon).color(color));
                        ui.label(&r.name);
                        ui.label(&r.detail);
                        ui.end_row();
                    }
                });
        });
    if !open {
        app.model_check_report = None;
    }
}

impl eframe::App for ViewportApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        ui::theme::apply_theme(ctx, self.dark_mode);

        // Fit the window to the monitor it opened on, once.  eframe only clamps
        // the initial size to the *largest* connected monitor, so on a small
        // high-DPI (or multi-monitor) setup a size that fits a large screen can
        // still open here with the status line / inspector off-screen.
        ui::layout::fit_window_to_monitor(ctx, MIN_INNER_SIZE, WINDOW_FIT_MARGIN);

        // Keep the legacy single-entity projection in lock-step with the
        // authoritative multi-selection (see `ViewportApp::set_selection`).
        self.selection = self.selected.primary();

        // Capture the current window size (cheap) so it can be persisted.
        let size = ctx.input(|i| i.screen_rect().size());
        self.window_size = Some([size.x, size.y]);

        // Phase P7-3 C1: Ctrl+Shift+S captures the viewport.  Handled here
        // rather than in `handle_shortcuts` (which owns the undo / redo /
        // view keys) with the same no-text-focus guard, so the chord does
        // not fire while a DragValue / TextEdit has focus.
        if ctx.memory(|m| m.focused().is_none())
            && ctx.input(|i| i.modifiers.ctrl && i.modifiers.shift && i.key_pressed(egui::Key::S))
        {
            ui::screenshot::request(ctx);
        }

        // Phase 159-A: Ctrl+Shift+P toggles the command palette.  Same
        // no-text-focus guard as the screenshot chord (and no clash with
        // Ctrl+Shift+S); while the palette is open its search field holds
        // focus, so this cannot re-trigger — Esc closes the palette.
        if ctx.memory(|m| m.focused().is_none())
            && ctx.input(|i| i.modifiers.ctrl && i.modifiers.shift && i.key_pressed(egui::Key::P))
        {
            ui::palette::toggle(self);
        }

        self.handle_shortcuts(ctx);

        // Auto-detect animation mode from the current analysis kind, but
        // only override the user's manual choice when the detected mode
        // actually changes (e.g. switching from Modal to Static).
        let detected_mode = match self.project.analysis_kind() {
            viewport_poc::app_state::AnalysisKind::Modal => AnimationMode::Modal,
            viewport_poc::app_state::AnalysisKind::TimeHistory => AnimationMode::TimeHistory,
            _ => AnimationMode::Deformation,
        };
        if detected_mode != self.animation.last_detected {
            self.animation.last_detected = detected_mode;
            self.animation.mode = detected_mode;
            if detected_mode == AnimationMode::TimeHistory {
                if let Some(th) = self.project.time_history_result() {
                    self.animation.period = th.total_time.max(0.1);
                }
            }
        }

        // Advance the deformation animation and request repaint while playing.
        let dt = ctx.input(|i| i.unstable_dt);
        self.animation.advance(dt as f64);
        self.display.animation_factor = self.animation.factor();
        if self.animation.playing {
            ctx.request_repaint();
        }

        // ── Top: the single toolbar (title + menus + modules + chrome) ────
        ui::titlebar::show_title_bar(self, ctx);

        // ── Bottom: full-width status line (outside the main workspace) ──
        // Added *before* the side panels so it spans the whole window width;
        // the main workspace (left + centre + right) is laid out above it.
        ui::status::show_status_line(self, ctx);

        // ── Command Line (MIDAS Gen NX) ─────────────────────────────────
        // A persistent input line sits just above the status bar; type a
        // command and press Enter.  Reuses the palette's matcher + the single
        // execution path.
        ui::command_line::show_command_line(self, ctx);

        // ── Left: model browser tree ────────────────────────────────────
        ui::tree::show_model_tree(self, ctx);

        // ── Right: module-dependent inspector ───────────────────────────
        ui::inspector::show_inspector(self, ctx);

        // ── Modal dialogs ───────────────────────────────────────────────
        ui::dialogs::show_unsaved_dialog(self, ctx);
        ui::units::show_units_dialog(self, ctx);
        show_model_check_dialog(self, ctx);

        // ── Properties (特性) property dialogs ───────────────────────────
        // Opened from the Properties dropdown (or the command palette); their
        // editor state lives in egui's data map, so the app field list and the
        // centre-scoped dock stay untouched (the same pattern as the
        // calculator window below).
        ui::dialogs::show_material_property_dialog(self, ctx);
        ui::dialogs::show_section_property_dialog(self, ctx);

        // ── Centre: active module content + centre-scoped dock ───────────
        // Must be last: the root `CentralPanel` claims the remaining region
        // (the centre workspace), inside which the module's content and the
        // output dock are laid out with nested `show_inside` panels.
        ui::workspace::show_center_workspace(self, ctx);

        // ── Custom window chrome: resize grips (undecorated window) ─────
        // With the OS decorations off there are no native resize borders, so
        // the app lays its own thin grips along the window edges (suppressed
        // while maximized).  Drawn on a foreground layer so they sit above the
        // panels' outer pixels.
        ui::titlebar::show_resize_grips(ctx, self.dark_mode);

        // ── Double-click quick-edit popup (floats over the viewport) ────
        ui::viewport::show_quick_edit(self, ctx);

        // ── Boundary quick-add popup (floats over the viewport) ─────────
        ui::viewport::show_boundary_popup(self, ctx);

        // ── Transform dialog (translate / mirror / array) ───────────────
        ui::viewport::show_transform_dialog(self, ctx);

        // ── Custom section property calculator window (Tools) ───────────
        // An independent floating window (opened from the Tools module or the
        // command palette); its editor state lives in egui's data map, so the
        // centre-scoped dock and the `ViewportApp` field list stay untouched.
        ui::calculator::show_calculator(self, ctx);

        // ── Task Pane: floating Table Window (MIDAS Gen NX) ─────────────
        // Opened from the Tree Menu's Tables Tree; its state lives in egui's
        // data map, so the `ViewportApp` field list stays untouched.
        ui::table_window::show_table_window(self, ctx);

        // ── Command Palette (Phase 159-A; modal overlay, Ctrl+Shift+P) ───
        ui::palette::show(self, ctx);

        // ── Screenshot reply (Phase P7-3 C1) ────────────────────────────
        // `ViewportCommand::Screenshot` is answered by eframe *after* the
        // frame is painted: the composited window is read back (renderer-
        // agnostic — see `ui::screenshot`) and delivered as
        // `Event::Screenshot` on a later frame.  Drain every pending reply
        // and write each to disk, surfacing the full path in the dock.
        let shots: Vec<std::sync::Arc<egui::ColorImage>> = ctx.input(|i| {
            i.events
                .iter()
                .filter_map(|e| match e {
                    egui::Event::Screenshot { image, .. } => Some(image.clone()),
                    _ => None,
                })
                .collect()
        });
        for image in &shots {
            match ui::screenshot::save(image) {
                Ok(path) => {
                    self.messages.push(AppMessage::info(format!(
                        "Viewport screenshot saved to {}",
                        path.display()
                    )));
                    // Make sure the path is seen even when the dock sits on
                    // another tab (the screenshot note is informational).
                    self.bottom_tab = BottomTab::SolverLog;
                }
                Err(e) => self.messages.push(AppMessage::error(format!(
                    "Viewport screenshot failed: {e}"
                ))),
            }
        }

        // ── Persist settings ────────────────────────────────────────────
        // The theme is toggled directly by the menu module, so detect the
        // change here; also flush the latest window size on close.
        let closing = ctx.input(|i| i.viewport().close_requested());
        if closing || self.dark_mode != self.last_persisted_dark_mode {
            self.persist_settings();
        }

        // ── Persist the layout preset (Phase P7-3 C2) ───────────────────
        // The panels publish their live sizes while drawing (above), so the
        // capture is fresh here; persist whenever it changes, and on exit.
        let mut layout = ui::layout::capture(
            ctx,
            self.left_panel_collapsed,
            self.inspector_collapsed,
            self.bottom_dock_collapsed,
        );
        // Phase 159-D: also persist the right-panel mode (pure view state
        // carried on the same additive layout preset).
        layout.right_panel_mode = Some(self.right_panel_mode.index());
        // MIDAS Gen NX operation model: also persist the active Tree-Menu tab.
        layout.left_tree_tab = Some(self.left_tree_tab.index());
        if closing || Some(layout) != ui::layout::last_saved(ctx) {
            // Record the attempted value either way so a permanently failing
            // save does not retry (and re-warn) on every subsequent frame —
            // the same policy as `persist_settings`.
            ui::layout::set_last_saved(ctx, layout);
            if let Err(e) = persistence::save_layout(&self.settings_path, &layout) {
                self.messages
                    .push(AppMessage::warning(format!("Could not save layout: {e}")));
            }
        }

        // ── Persist the user material library ───────────────────────────
        // Stored under the additive `"materials"` key of the same settings
        // file; saved whenever it changes and on exit.
        if closing || self.last_saved_materials.as_ref() != Some(&self.materials) {
            self.persist_materials();
        }
    }
}

// ── Entry point ─────────────────────────────────────────────────────────
fn main() -> eframe::Result {
    let settings_path = persistence::settings_path();
    let (settings, settings_warning) = persistence::load_settings_or_default(&settings_path);
    // Phase P7-3 C2: the layout preset shares the settings file under the
    // additive "layout" key; a file without it simply yields defaults.
    let (layout, layout_warning) = persistence::load_layout_or_default(&settings_path);
    let inner_size = settings
        .window
        .map(|w| {
            [
                w.width.max(MIN_INNER_SIZE[0]),
                w.height.max(MIN_INNER_SIZE[1]),
            ]
        })
        .unwrap_or([1200.0, 800.0]);

    // Zed-style custom window chrome: an undecorated (borderless) window whose
    // title bar and resize grips the app draws itself (`ui::titlebar`).  The
    // title string is unchanged — it is still what the taskbar / OS show — and
    // the persisted window size still drives the initial inner size.
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size(inner_size)
            .with_min_inner_size(MIN_INNER_SIZE)
            .with_decorations(false)
            .with_title(WINDOW_TITLE),
        ..Default::default()
    };
    eframe::run_native(
        "structural-analysis-gui",
        options,
        Box::new(move |cc| {
            // CJK first: without a CJK font registered as a fallback every
            // Chinese string renders as a tofu square (□).
            let font = viewport_poc::i18n::install_fonts(&cc.egui_ctx);
            ui::theme::apply_theme(&cc.egui_ctx, settings.dark_mode);
            // Change 1: round the borderless window's corners natively via DWM
            // (Windows 11).  The window exists by the time the app creator runs,
            // so its handle is looked up here; a failure is only cosmetic and is
            // reported in the Messages dock rather than being swallowed.
            let corners = ui::titlebar::apply_rounded_corners(WINDOW_TITLE);
            // Phase P1: try to bring up the GPU (glow) viewport renderer.  Any
            // failure leaves the software renderer active and is reported in
            // the Messages dock.
            let gl_status = ui::gl_renderer::init(cc.gl.clone());
            let mut app = ViewportApp::new(settings, settings_path, settings_warning);
            if let Err(e) = corners {
                app.messages.push(AppMessage::warning(format!(
                    "Rounded window corners unavailable ({e}); using square corners."
                )));
            }
            match font {
                Some(name) => app
                    .messages
                    .push(AppMessage::info(format!("CJK font ready: {name}."))),
                None => app.messages.push(AppMessage::warning(viewport_poc::i18n::t(
                    app.lang,
                    "font.missing",
                ))),
            }
            // Phase P7-3 C2: restore the persisted layout preset.  The panel
            // widths are installed into egui's data map for the panels to
            // read back; the collapsed flags apply to the app directly.  The
            // theme stays owned by `AppSettings::dark_mode` (already applied
            // above) so there is a single source of truth.
            app.inspector_collapsed = layout.inspector_collapsed;
            app.bottom_dock_collapsed = layout.dock_collapsed;
            app.left_panel_collapsed = layout.tree_collapsed;
            // Phase 159-D: the right panel reopens on the mode the user left
            // it on (an additive layout field; absent → default).  The centre
            // is driven by the work module, which is not persisted.
            app.right_panel_mode = RightPanelMode::from_index(layout.right_panel_mode);
            // MIDAS Gen NX operation model: reopen the Tree Menu on the tab the
            // user left it on (additive layout field; absent → Menu tab).
            app.left_tree_tab = ui::tree_menu::TreeTab::from_index(layout.left_tree_tab);
            if let Some(warning) = layout_warning {
                app.messages
                    .push(AppMessage::warning(format!("Settings: {warning}")));
            }
            ui::layout::install_restored(&cc.egui_ctx, layout);
            match gl_status {
                Ok(()) => app.messages.push(AppMessage::info(
                    "GPU viewport renderer ready (depth-tested 3-D view).",
                )),
                Err(e) => app.messages.push(AppMessage::warning(format!(
                    "GPU renderer unavailable ({e}); using the Software renderer."
                ))),
            }
            Ok(Box::new(app))
        }),
    )
}
