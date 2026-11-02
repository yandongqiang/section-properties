//! Typed command layer + single execution path (Phase 159-A).
//!
//! [`Command`] enumerates every user-visible action of the application with a
//! stable [`id`](Command::id), a human [`label`](Command::label) (used by the
//! command palette), a [`category`](Command::category) and an optional
//! keyboard [`shortcut`](Command::shortcut).  [`Command::ALL`] is the single
//! registry.
//!
//! Every command is executed by exactly one dispatcher —
//! [`ViewportApp::execute_command`] — which performs the action by calling the
//! **existing** handler / method for it (the same `run_solve()`, `fit_view()`,
//! `do_save()`, `select_and_open()`, theme toggle, panel toggles…).  There is
//! deliberately **no second model-editing
//! implementation**: every command ends in the same EditModel / Project /
//! EditHistory lifecycle as the menu, ribbon and shortcut paths.
//!
//! [`ViewportApp::command_is_enabled`] / [`ViewportApp::command_disabled_reason`]
//! provide the enablement predicate so disabled commands can be *listed* by
//! the palette (dimmed, with the reason) while remaining non-executable.

use egui;

use viewport_poc::app_state::{AppMessage, SolverBackend};
use viewport_poc::camera::StandardView;
use viewport_poc::display::ResultViewMode;
use viewport_poc::model::PresetModel;

use super::gl_renderer::{self, RenderMode};
use super::module::WorkModule;
use crate::{MeasureMode, SnapSettings, ViewportApp};

/// Lower-case, underscore-separated slug used to build stable command ids.
fn slug(s: &str) -> String {
    s.to_lowercase().replace([' ', '-'], "_")
}

// ── Category ────────────────────────────────────────────────────────────

/// Coarse grouping shown by the palette next to each command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandCategory {
    /// File / project lifecycle.
    File,
    /// Undo / redo / selection edits.
    Edit,
    /// Camera, renderer and display toggles.
    View,
    /// Work-module (workspace) switching.
    Workspace,
    /// Panel / dock visibility.
    Panel,
    /// Solver and backend selection.
    Analysis,
    /// Selection commands.
    Selection,
    /// Boundary quick-adds (support / nodal load / member load).
    Boundary,
    /// Tools.
    Tools,
    /// Properties: define / assign a material or a section property.
    Properties,
}

impl CommandCategory {
    /// Human label used by the palette.
    pub const fn label(self) -> &'static str {
        match self {
            CommandCategory::File => "File",
            CommandCategory::Edit => "Edit",
            CommandCategory::View => "View",
            CommandCategory::Workspace => "Workspace",
            CommandCategory::Panel => "Panel",
            CommandCategory::Analysis => "Analysis",
            CommandCategory::Selection => "Selection",
            CommandCategory::Boundary => "Boundary",
            CommandCategory::Tools => "Tools",
            CommandCategory::Properties => "Properties",
        }
    }
}

// ── Command registry ────────────────────────────────────────────────────

/// A single user-visible command.
///
/// Constructing a `Command` never performs the action; it is only executed by
/// [`ViewportApp::execute_command`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    // ── File ──
    /// New empty model (dirty-guarded).
    New,
    /// New from a deterministic preset model (dirty-guarded).
    LoadPreset(PresetModel),
    /// Open a project file (dirty-guarded).
    Open,
    /// Save to the current path (or the path input).
    Save,
    /// Save to the path in the file path input.
    SaveAs,
    /// Export a plain-text results report for the active result.
    ExportReport,
    /// Export a self-contained HTML results report for the active result.
    ExportHtmlReport,
    /// Export results as CSV (node displacements, reactions, member forces).
    ExportCsv,
    /// Clear the project back to the empty state (dirty-guarded).
    ClearProject,
    /// Close the application.
    Exit,

    // ── Edit ──
    Undo,
    Redo,
    /// Delete the current selection (nodes cascade to attached members).
    DeleteSelection,
    /// Clear the selection.
    ClearSelection,
    /// Create a flat shell (plate) from exactly four selected nodes.
    CreateShell,
    /// Create a solid (Tet4 from 4 nodes, or Hex8 from 8 selected nodes).
    CreateSolid,
    /// Fill a parallelogram region with a regular grid of Quad4 shells.
    CreateShellMesh,
    /// Fill a parallelepiped block with a regular grid of Hex8 solids.
    CreateHexMesh,

    // ── View ──
    /// Fit / zoom extents.
    Fit,
    /// Reset the camera to its default orientation.
    ResetView,
    /// Apply a standard preset camera orientation.
    StandardView(StandardView),
    /// Toggle the ground grid overlay.
    ToggleGrid,
    /// Toggle the global axes overlay.
    ToggleGlobalAxes,
    /// Toggle node labels.
    ToggleNodeLabels,
    /// Toggle element (member/shell/solid) labels.
    ToggleMemberLabels,
    /// Toggle local axes for the selected member.
    ToggleLocalAxes,
    /// Toggle between the deformed shape and the plain model.
    ToggleDeformed,
    /// Toggle the internal-force (M/V/N) diagrams overlay.
    ToggleDiagrams,
    /// Enable / disable the section-cut plane.
    ToggleSectionCut,
    /// Toggle the solid cap over the section cut (GPU renderer only).
    ToggleCap,
    /// Unhide every node and member.
    ShowAll,
    /// Switch to the software renderer.
    RendererSoftware,
    /// Switch to the GPU renderer.
    RendererGpu,
    /// Toggle per-face shading / lighting (GPU solids).
    ToggleShading,
    /// Toggle 4× MSAA on the offscreen GPU target.
    ToggleMsaa,
    /// Toggle perspective / orthographic projection.
    ToggleProjection,
    /// Toggle single / four-view viewport layout.
    ToggleFourView,
    /// Save the current camera as a named view.
    SaveView,
    /// Run model check and show the report dialog.
    ModelCheck,
    /// Primary result visualization mode.
    ResultMode(ResultViewMode),
    /// Toggle the light / dark theme.
    ToggleTheme,

    // ── Workspace ──
    /// Switch the active work module.
    SwitchModule(WorkModule),

    // ── Panel ──
    /// Show / hide the left Project panel.
    ToggleLeftPanel,
    /// Show / hide the right-hand inspector panel.
    ToggleRightPanel,
    /// Show / hide the bottom Messages / Results dock.
    ToggleBottomDock,

    // ── Analysis ──
    /// Run the FEM analysis.
    RunAnalysis,
    /// Select the linear-solver backend.
    SolverBackend(SolverBackend),
    /// Show the GB 50017 member checks of the displayed result in the dock.
    ShowDesignChecks,
    /// Run the influence-line analysis for the current lane + response function.
    RunInfluenceLine,

    // ── Selection ──
    /// Select every visible node and member.
    SelectAll,
    /// Invert the selection (visible unselected → selected).
    InvertSelection,
    /// Keep only the selected nodes, drop members.
    SelectNodesOnly,
    /// Keep only the selected members, drop nodes.
    SelectMembersOnly,

    // ── Boundary ──
    /// Quick-add a support at the primary selected node.
    AddSupport,
    /// Quick-add a nodal load at the primary selected node.
    AddNodeLoad,
    /// Quick-add a member load on the primary selected member.
    AddMemberLoad,
    /// Open the elastic-link (spring) dialog for the selected nodes.
    AddElasticLink,
    /// Open the rigid-link (master–slave) dialog for the selected nodes.
    AddRigidLink,

    // ── Tools ──
    /// Capture the viewport as a BMP image.
    Screenshot,
    /// Open / close the command palette itself.
    TogglePalette,
    /// Open the custom section property calculator window.
    ShowCalculator,

    // ── Properties ──
    /// Open the "add material property" dialog (define a material and assign
    /// it to a member).
    AddMaterialProperty,
    /// Open the "add section property" dialog (database picker / custom
    /// calculator).
    AddSectionProperty,
    // ── Batch 1: geometry editing ──
    Copy,
    Paste,
    Translate,
    Mirror,
    LinearArray,
    // ── Batch P15: extended geometry editing ──
    /// Cut selection to clipboard and delete.
    Cut,
    /// Duplicate selection (copy + paste in place).
    Duplicate,
    /// Rotate selection about an axis.
    Rotate,
    /// Scale selection about a point.
    Scale,
    /// Polar / circular array.
    PolarArray,
    /// Divide selected members into N segments.
    DivideMember,
    /// Merge coincident nodes within a tolerance.
    MergeNodes,
    // ── Batch P16: advanced GUI operations ──
    /// Save the current selection as a named set.
    SaveSelection,
    /// Renumber nodes sorted by a coordinate axis.
    RenumberNodes,
    /// Align selected nodes to a plane.
    AlignNodes,
    /// Convert selected members to a structural type (Truss/Frame/Pin-Pin…).
    ConvertElementType,
    /// Import nodes from a CSV file.
    ImportNodesCsv,
    /// Break selected members at their mutual intersections.
    BreakAtIntersection,
    /// Merge collinear members sharing a common node.
    MergeMembers,
    // ── Batch P31: measurement tools ──
    /// Measure distance between two clicked nodes.
    MeasureDistance,
    /// Measure angle at the vertex of three clicked nodes.
    MeasureAngle,
    /// Clear all measurement annotations.
    ClearMeasurements,
    /// Toggle result value labels in the viewport (P32).
    ToggleResultValues,
    /// Toggle snapping to grid intersections (P33).
    ToggleSnapGrid,
    /// Toggle snapping to existing nodes (P33).
    ToggleSnapNode,
    /// Toggle snapping to member midpoints (P33).
    ToggleSnapMidpoint,
    /// Export the current analysis result as a PDF report (P34).
    ExportPdf,
    /// Import an IFC STEP file into the model (P35).
    ImportIfc,
    /// Export the current model to an IFC STEP file (P35).
    ExportIfc,
    // ── Batch P39: batch node/member generation ──
    /// Generate a line of nodes and members between two points.
    CreateLineMesh,
    /// Generate a rectangular grid of nodes and members.
    CreateGridMesh,
    /// Generate nodes and members along a circular arc.
    CreateArcMesh,
    /// Enter interactive node-insertion mode (P3-16).  Viewport clicks create
    /// a node at the snapped or grid-plane position; Escape exits the mode.
    EnterAddNodeMode,
}

impl Command {
    /// The single registry — every command the palette and menus can run.
    pub const ALL: [Command; 124] = [
        // File
        Command::New,
        Command::LoadPreset(PresetModel::Portal),
        Command::LoadPreset(PresetModel::Inclined),
        Command::LoadPreset(PresetModel::Grid1x1),
        Command::LoadPreset(PresetModel::Grid3x3),
        Command::LoadPreset(PresetModel::Grid10x10),
        Command::Open,
        Command::Save,
        Command::SaveAs,
        Command::ExportReport,
        Command::ExportHtmlReport,
        Command::ExportCsv,
        Command::ClearProject,
        Command::Exit,
        // Edit
        Command::Undo,
        Command::Redo,
        Command::DeleteSelection,
        Command::ClearSelection,
        Command::CreateShell,
        Command::CreateSolid,
        Command::CreateShellMesh,
        Command::CreateHexMesh,
        // View
        Command::Fit,
        Command::ResetView,
        Command::StandardView(StandardView::Iso),
        Command::StandardView(StandardView::Front),
        Command::StandardView(StandardView::Top),
        Command::StandardView(StandardView::Right),
        Command::StandardView(StandardView::Back),
        Command::StandardView(StandardView::Left),
        Command::StandardView(StandardView::Bottom),
        Command::ToggleGrid,
        Command::ToggleGlobalAxes,
        Command::ToggleNodeLabels,
        Command::ToggleMemberLabels,
        Command::ToggleLocalAxes,
        Command::ToggleDeformed,
        Command::ToggleDiagrams,
        Command::ToggleSectionCut,
        Command::ToggleCap,
        Command::ShowAll,
        Command::RendererSoftware,
        Command::RendererGpu,
        Command::ToggleShading,
        Command::ToggleMsaa,
        Command::ToggleProjection,
        Command::ToggleFourView,
        Command::SaveView,
        Command::ModelCheck,
        Command::ResultMode(ResultViewMode::Model),
        Command::ResultMode(ResultViewMode::Deformed),
        Command::ResultMode(ResultViewMode::Displacement),
        Command::ResultMode(ResultViewMode::Contour),
        Command::ResultMode(ResultViewMode::Reaction),
        Command::ResultMode(ResultViewMode::MemberEndForces),
        Command::ToggleTheme,
        // Workspace
        Command::SwitchModule(WorkModule::Model),
        Command::SwitchModule(WorkModule::Properties),
        Command::SwitchModule(WorkModule::Boundary),
        Command::SwitchModule(WorkModule::Load),
        Command::SwitchModule(WorkModule::Analysis),
        Command::SwitchModule(WorkModule::Results),
        Command::SwitchModule(WorkModule::Design),
        Command::SwitchModule(WorkModule::Table),
        Command::SwitchModule(WorkModule::Tools),
        // Panel
        Command::ToggleLeftPanel,
        Command::ToggleRightPanel,
        Command::ToggleBottomDock,
        // Analysis
        Command::RunAnalysis,
        Command::SolverBackend(SolverBackend::Auto),
        Command::SolverBackend(SolverBackend::Dense),
        Command::SolverBackend(SolverBackend::SkylineLdlt),
        Command::SolverBackend(SolverBackend::SparseLu),
        Command::SolverBackend(SolverBackend::Cg),
        Command::SolverBackend(SolverBackend::Iccg),
        Command::ShowDesignChecks,
        Command::RunInfluenceLine,
        // Selection
        Command::SelectAll,
        Command::InvertSelection,
        Command::SelectNodesOnly,
        Command::SelectMembersOnly,
        // Boundary
        Command::AddSupport,
        Command::AddNodeLoad,
        Command::AddMemberLoad,
        Command::AddElasticLink,
        Command::AddRigidLink,
        // Tools
        Command::Screenshot,
        Command::TogglePalette,
        Command::ShowCalculator,
        // Properties
        Command::AddMaterialProperty,
        Command::AddSectionProperty,
        // Batch 1: geometry editing
        Command::Copy,
        Command::Paste,
        Command::Translate,
        Command::Mirror,
        Command::LinearArray,
        // Batch P15: extended geometry editing
        Command::Cut,
        Command::Duplicate,
        Command::Rotate,
        Command::Scale,
        Command::PolarArray,
        Command::DivideMember,
        Command::MergeNodes,
        // Batch P16: advanced GUI operations
        Command::SaveSelection,
        Command::RenumberNodes,
        Command::AlignNodes,
        Command::ConvertElementType,
        Command::ImportNodesCsv,
        Command::BreakAtIntersection,
        Command::MergeMembers,
        // Batch P31: measurement tools
        Command::MeasureDistance,
        Command::MeasureAngle,
        Command::ClearMeasurements,
        Command::ToggleResultValues,
        Command::ToggleSnapGrid,
        Command::ToggleSnapNode,
        Command::ToggleSnapMidpoint,
        Command::ExportPdf,
        Command::ImportIfc,
        Command::ExportIfc,
        // Batch P39: batch node/member generation
        Command::CreateLineMesh,
        Command::CreateGridMesh,
        Command::CreateArcMesh,
        // P3-16: interactive node insertion
        Command::EnterAddNodeMode,
    ];

    /// Stable identifier (also searchable by the palette).
    pub fn id(&self) -> String {
        match self {
            Command::New => "file.new".into(),
            Command::LoadPreset(p) => format!("file.preset.{}", slug(p.name())),
            Command::Open => "file.open".into(),
            Command::Save => "file.save".into(),
            Command::SaveAs => "file.save_as".into(),
            Command::ExportReport => "file.export_report".into(),
            Command::ExportHtmlReport => "file.export_html_report".into(),
            Command::ExportCsv => "file.export_csv".into(),
            Command::ClearProject => "file.clear".into(),
            Command::Exit => "file.exit".into(),
            Command::Undo => "edit.undo".into(),
            Command::Redo => "edit.redo".into(),
            Command::DeleteSelection => "edit.delete".into(),
            Command::ClearSelection => "edit.clear_selection".into(),
            Command::CreateShell => "edit.create_shell".into(),
            Command::CreateSolid => "edit.create_solid".into(),
            Command::CreateShellMesh => "edit.mesh_shell".into(),
            Command::CreateHexMesh => "edit.mesh_hex".into(),
            Command::Fit => "view.fit".into(),
            Command::ResetView => "view.reset".into(),
            Command::StandardView(v) => format!("view.standard.{}", slug(v.label())),
            Command::ToggleGrid => "view.grid".into(),
            Command::ToggleGlobalAxes => "view.global_axes".into(),
            Command::ToggleNodeLabels => "view.node_labels".into(),
            Command::ToggleMemberLabels => "view.member_labels".into(),
            Command::ToggleLocalAxes => "view.local_axes".into(),
            Command::ToggleDeformed => "view.deformed".into(),
            Command::ToggleDiagrams => "view.diagrams".into(),
            Command::ToggleSectionCut => "view.section_cut".into(),
            Command::ToggleCap => "view.cap".into(),
            Command::ShowAll => "view.show_all".into(),
            Command::RendererSoftware => "view.renderer.software".into(),
            Command::RendererGpu => "view.renderer.gpu".into(),
            Command::ToggleShading => "view.shading".into(),
            Command::ToggleMsaa => "view.msaa".into(),
            Command::ToggleProjection => "view.projection".into(),
            Command::ToggleFourView => "view.fourview".into(),
            Command::SaveView => "view.save".into(),
            Command::ModelCheck => "model.check".into(),
            Command::ResultMode(m) => format!("results.mode.{}", slug(m.label())),
            Command::ToggleTheme => "view.theme".into(),
            Command::SwitchModule(m) => format!("workspace.module.{}", slug(m.label())),
            Command::ToggleLeftPanel => "panel.left".into(),
            Command::ToggleRightPanel => "panel.right".into(),
            Command::ToggleBottomDock => "panel.bottom".into(),
            Command::RunAnalysis => "analysis.run".into(),
            Command::SolverBackend(b) => {
                format!("analysis.backend.{}", b.name().unwrap_or("auto"))
            }
            Command::ShowDesignChecks => "design.gb50017".into(),
            Command::RunInfluenceLine => "analysis.run_influence_line".into(),
            Command::SelectAll => "selection.all".into(),
            Command::InvertSelection => "selection.invert".into(),
            Command::SelectNodesOnly => "selection.nodes_only".into(),
            Command::SelectMembersOnly => "selection.members_only".into(),
            Command::AddSupport => "boundary.support".into(),
            Command::AddNodeLoad => "boundary.node_load".into(),
            Command::AddMemberLoad => "boundary.member_load".into(),
            Command::AddElasticLink => "boundary.elastic_link".into(),
            Command::AddRigidLink => "boundary.rigid_link".into(),
            Command::Screenshot => "tools.screenshot".into(),
            Command::TogglePalette => "tools.palette".into(),
            Command::ShowCalculator => "tools.calculator".into(),
            Command::AddMaterialProperty => "properties.material.add".into(),
            Command::AddSectionProperty => "properties.section.add".into(),
            Command::Copy => "edit.copy".into(),
            Command::Paste => "edit.paste".into(),
            Command::Translate => "edit.translate".into(),
            Command::Mirror => "edit.mirror".into(),
            Command::LinearArray => "edit.array_linear".into(),
            Command::Cut => "edit.cut".into(),
            Command::Duplicate => "edit.duplicate".into(),
            Command::Rotate => "edit.rotate".into(),
            Command::Scale => "edit.scale".into(),
            Command::PolarArray => "edit.array_polar".into(),
            Command::DivideMember => "edit.divide_member".into(),
            Command::MergeNodes => "edit.merge_nodes".into(),
            Command::SaveSelection => "selection.save_named".into(),
            Command::RenumberNodes => "edit.renumber_nodes".into(),
            Command::AlignNodes => "edit.align_nodes".into(),
            Command::ConvertElementType => "edit.convert_element_type".into(),
            Command::ImportNodesCsv => "file.import_nodes_csv".into(),
            Command::BreakAtIntersection => "edit.break_at_intersection".into(),
            Command::MergeMembers => "edit.merge_members".into(),
            Command::MeasureDistance => "tools.measure_distance".into(),
            Command::MeasureAngle => "tools.measure_angle".into(),
            Command::ClearMeasurements => "tools.clear_measurements".into(),
            Command::ToggleResultValues => "view.result_values".into(),
            Command::ToggleSnapGrid => "view.snap_grid".into(),
            Command::ToggleSnapNode => "view.snap_node".into(),
            Command::ToggleSnapMidpoint => "view.snap_midpoint".into(),
            Command::ExportPdf => "file.export_pdf".into(),
            Command::ImportIfc => "file.import_ifc".into(),
            Command::ExportIfc => "file.export_ifc".into(),
            Command::CreateLineMesh => "edit.generate_line".into(),
            Command::CreateGridMesh => "edit.generate_grid".into(),
            Command::CreateArcMesh => "edit.generate_arc".into(),
            Command::EnterAddNodeMode => "edit.add_node_mode".into(),
        }
    }

    /// Human-readable label shown by the palette and menus.
    pub fn label(&self) -> String {
        match self {
            Command::New => "New Empty Model".into(),
            Command::LoadPreset(p) => format!("New: {}", p.name()),
            Command::Open => "Open Project\u{2026}".into(),
            Command::Save => "Save".into(),
            Command::SaveAs => "Save Project As\u{2026}".into(),
            Command::ExportReport => "Export Results Report\u{2026}".into(),
            Command::ExportHtmlReport => "Export HTML Report\u{2026}".into(),
            Command::ExportCsv => "Export Results CSV\u{2026}".into(),
            Command::ClearProject => "Clear Project".into(),
            Command::Exit => "Exit".into(),
            Command::Undo => "Undo".into(),
            Command::Redo => "Redo".into(),
            Command::DeleteSelection => "Delete Selection".into(),
            Command::ClearSelection => "Clear Selection".into(),
            Command::CreateShell => "Create Shell".into(),
            Command::CreateSolid => "Create Solid".into(),
            Command::CreateShellMesh => "Mesh Shell Panel\u{2026}".into(),
            Command::CreateHexMesh => "Mesh Hex Block\u{2026}".into(),
            Command::Fit => "Fit / Zoom Extents".into(),
            Command::ResetView => "Reset View".into(),
            Command::StandardView(v) => format!("Standard View: {}", v.label()),
            Command::ToggleGrid => "Toggle Ground Grid".into(),
            Command::ToggleGlobalAxes => "Toggle Global Axes".into(),
            Command::ToggleNodeLabels => "Toggle Node Labels".into(),
            Command::ToggleMemberLabels => "Toggle Element Labels".into(),
            Command::ToggleLocalAxes => "Toggle Local Axes".into(),
            Command::ToggleDeformed => "Toggle Deformed Shape".into(),
            Command::ToggleDiagrams => "Toggle Internal-Force Diagrams".into(),
            Command::ToggleSectionCut => "Toggle Section Cut".into(),
            Command::ToggleCap => "Toggle Cut-Face Cap".into(),
            Command::ShowAll => "Show All (Unhide)".into(),
            Command::RendererSoftware => "Renderer: Software".into(),
            Command::RendererGpu => "Renderer: GPU".into(),
            Command::ToggleShading => "Toggle Shading / Lighting".into(),
            Command::ToggleMsaa => "Toggle MSAA (4\u{d7})".into(),
            Command::ToggleProjection => "Toggle Projection (Persp/Ortho)".into(),
            Command::ToggleFourView => "Toggle Four-View Layout".into(),
            Command::SaveView => "Save Current View".into(),
            Command::ModelCheck => "Model Check\u{2026}".into(),
            Command::ResultMode(m) => format!("Result View: {}", m.label()),
            Command::ToggleTheme => "Toggle Light / Dark Theme".into(),
            Command::SwitchModule(m) => format!("Switch to {} Module", m.label()),
            Command::ToggleLeftPanel => "Toggle Project Panel".into(),
            Command::ToggleRightPanel => "Toggle Right Panel".into(),
            Command::ToggleBottomDock => "Toggle Output Dock".into(),
            Command::RunAnalysis => "Run Analysis".into(),
            Command::SolverBackend(b) => format!("Solver Backend: {}", b.label()),
            Command::ShowDesignChecks => "Design: GB 50017 checks".into(),
            Command::RunInfluenceLine => "Run Influence Line".into(),
            Command::SelectAll => "Select All Visible".into(),
            Command::InvertSelection => "Invert Selection".into(),
            Command::SelectNodesOnly => "Select Nodes Only".into(),
            Command::SelectMembersOnly => "Select Members Only".into(),
            Command::AddSupport => "Boundary: Add Support".into(),
            Command::AddNodeLoad => "Boundary: Add Nodal Load".into(),
            Command::AddMemberLoad => "Boundary: Add Member Load".into(),
            Command::AddElasticLink => "Boundary: Add Elastic Link".into(),
            Command::AddRigidLink => "Boundary: Add Rigid Link".into(),
            Command::Screenshot => "Viewport Screenshot".into(),
            Command::TogglePalette => "Command Palette".into(),
            Command::ShowCalculator => "Custom Section Calculator\u{2026}".into(),
            Command::AddMaterialProperty => "Add Material Property\u{2026}".into(),
            Command::AddSectionProperty => "Add Section Property\u{2026}".into(),
            Command::Copy => "Copy".into(),
            Command::Paste => "Paste".into(),
            Command::Translate => "Translate Selection\u{2026}".into(),
            Command::Mirror => "Mirror Selection\u{2026}".into(),
            Command::LinearArray => "Linear Array\u{2026}".into(),
            Command::Cut => "Cut".into(),
            Command::Duplicate => "Duplicate".into(),
            Command::Rotate => "Rotate Selection\u{2026}".into(),
            Command::Scale => "Scale Selection\u{2026}".into(),
            Command::PolarArray => "Polar Array\u{2026}".into(),
            Command::DivideMember => "Divide Member\u{2026}".into(),
            Command::MergeNodes => "Merge Coincident Nodes\u{2026}".into(),
            Command::SaveSelection => "Save Selection as Group\u{2026}".into(),
            Command::RenumberNodes => "Renumber Nodes\u{2026}".into(),
            Command::AlignNodes => "Align Nodes\u{2026}".into(),
            Command::ConvertElementType => "Convert Element Type\u{2026}".into(),
            Command::ImportNodesCsv => "Import Nodes from CSV\u{2026}".into(),
            Command::BreakAtIntersection => "Break at Intersection".into(),
            Command::MergeMembers => "Merge Collinear Members".into(),
            Command::MeasureDistance => "Measure Distance".into(),
            Command::MeasureAngle => "Measure Angle".into(),
            Command::ClearMeasurements => "Clear Measurements".into(),
            Command::ToggleResultValues => "Toggle Result Values".into(),
            Command::ToggleSnapGrid => "Toggle Snap to Grid".into(),
            Command::ToggleSnapNode => "Toggle Snap to Node".into(),
            Command::ToggleSnapMidpoint => "Toggle Snap to Midpoint".into(),
            Command::ExportPdf => "Export PDF Report\u{2026}".into(),
            Command::ImportIfc => "Import IFC\u{2026}".into(),
            Command::ExportIfc => "Export IFC\u{2026}".into(),
            Command::CreateLineMesh => "Generate Line Mesh\u{2026}".into(),
            Command::CreateGridMesh => "Generate Grid Mesh\u{2026}".into(),
            Command::CreateArcMesh => "Generate Arc Mesh\u{2026}".into(),
            Command::EnterAddNodeMode => "Add Node (Interactive)".into(),
        }
    }

    /// Category used by the palette for grouping / display.
    pub const fn category(&self) -> CommandCategory {
        match self {
            Command::New
            | Command::LoadPreset(_)
            | Command::Open
            | Command::Save
            | Command::SaveAs
            | Command::ExportReport
            | Command::ExportHtmlReport
            | Command::ExportCsv
            | Command::ExportPdf
            | Command::ImportIfc
            | Command::ExportIfc
            | Command::ClearProject
            | Command::Exit => CommandCategory::File,
            Command::Undo | Command::Redo | Command::DeleteSelection | Command::ClearSelection => {
                CommandCategory::Edit
            }
            Command::CreateShell => CommandCategory::Edit,
            Command::CreateSolid => CommandCategory::Edit,
            Command::CreateShellMesh | Command::CreateHexMesh => CommandCategory::Edit,
            Command::Fit
            | Command::ResetView
            | Command::StandardView(_)
            | Command::ToggleGrid
            | Command::ToggleGlobalAxes
            | Command::ToggleNodeLabels
            | Command::ToggleMemberLabels
            | Command::ToggleLocalAxes
            | Command::ToggleDeformed
            | Command::ToggleDiagrams
            | Command::ToggleSectionCut
            | Command::ToggleCap
            | Command::ShowAll
            | Command::RendererSoftware
            | Command::RendererGpu
            | Command::ToggleShading
            | Command::ToggleMsaa
            | Command::ToggleProjection
            | Command::ToggleFourView
            | Command::SaveView
            | Command::ResultMode(_)
            | Command::ToggleTheme
            | Command::ToggleResultValues
            | Command::ToggleSnapGrid
            | Command::ToggleSnapNode
            | Command::ToggleSnapMidpoint => CommandCategory::View,
            Command::SwitchModule(_) => CommandCategory::Workspace,
            Command::ToggleLeftPanel | Command::ToggleRightPanel | Command::ToggleBottomDock => {
                CommandCategory::Panel
            }
            Command::RunAnalysis | Command::SolverBackend(_) | Command::ShowDesignChecks
            | Command::RunInfluenceLine | Command::ModelCheck => {
                CommandCategory::Analysis
            }
            Command::SelectAll
            | Command::InvertSelection
            | Command::SelectNodesOnly
            | Command::SelectMembersOnly
            | Command::SaveSelection => CommandCategory::Selection,
            Command::AddSupport
            | Command::AddNodeLoad
            | Command::AddMemberLoad
            | Command::AddElasticLink
            | Command::AddRigidLink => CommandCategory::Boundary,
            Command::Screenshot | Command::TogglePalette | Command::ShowCalculator
            | Command::MeasureDistance | Command::MeasureAngle | Command::ClearMeasurements => {
                CommandCategory::Tools
            }
            Command::AddMaterialProperty | Command::AddSectionProperty => {
                CommandCategory::Properties
            }
            Command::Copy
            | Command::Paste
            | Command::Translate
            | Command::Mirror
            | Command::LinearArray
            | Command::Cut
            | Command::Duplicate
            | Command::Rotate
            | Command::Scale
            | Command::PolarArray
            |             Command::DivideMember
            | Command::MergeNodes
            | Command::RenumberNodes
            | Command::AlignNodes
            | Command::ConvertElementType
            | Command::BreakAtIntersection
            | Command::MergeMembers
            | Command::CreateLineMesh
            | Command::CreateGridMesh
            | Command::CreateArcMesh
            | Command::EnterAddNodeMode => CommandCategory::Edit,
            Command::ImportNodesCsv => CommandCategory::File,
        }
    }

    /// Keyboard shortcut for the command, when one is bound.
    ///
    /// Only *real* bindings are advertised (the ones listed in the Help menu
    /// and handled in `handle_shortcuts` / `main.rs`); commands without a
    /// binding return `None`.
    pub const fn shortcut(&self) -> Option<&'static str> {
        match self {
            Command::Undo => Some("Ctrl+Z"),
            Command::Redo => Some("Ctrl+Y"),
            Command::DeleteSelection => Some("Del"),
            Command::ClearSelection => Some("Esc"),
            Command::Fit => Some("F"),
            Command::ResetView => Some("R"),
            Command::StandardView(StandardView::Iso) => Some("1"),
            Command::StandardView(StandardView::Front) => Some("2"),
            Command::StandardView(StandardView::Top) => Some("3"),
            Command::StandardView(StandardView::Right) => Some("4"),
            Command::StandardView(StandardView::Back) => Some("5"),
            Command::StandardView(StandardView::Left) => Some("6"),
            Command::StandardView(StandardView::Bottom) => Some("7"),
            Command::SelectAll => Some("Ctrl+A"),
            Command::ToggleBottomDock => Some("Ctrl+M"),
            Command::ToggleRightPanel => Some("Ctrl+I"),
            Command::Screenshot => Some("Ctrl+Shift+S"),
            Command::TogglePalette => Some("Ctrl+Shift+P"),
            Command::Copy => Some("Ctrl+C"),
            Command::Paste => Some("Ctrl+V"),
            Command::Cut => Some("Ctrl+X"),
            Command::Duplicate => Some("Ctrl+D"),
            _ => None,
        }
    }
}

/// Rank the whole registry against `query` (best match first).
///
/// Matching runs over `label`, `category` and `id`; ties are broken by label
/// so the order is deterministic.  An empty query returns every command.
pub fn search(query: &str) -> Vec<Command> {
    let mut scored: Vec<(i32, Command)> = Command::ALL
        .iter()
        .filter_map(|&cmd| {
            let haystacks = [cmd.label(), cmd.category().label().to_string(), cmd.id()];
            let refs: [&str; 3] = [&haystacks[0], &haystacks[1], &haystacks[2]];
            viewport_poc::commands::best_score(query, &refs).map(|score| (score, cmd))
        })
        .collect();
    scored.sort_by(|a, b| {
        b.0.cmp(&a.0)
            .then_with(|| a.1.label().cmp(&b.1.label()))
            .then_with(|| a.1.id().cmp(&b.1.id()))
    });
    scored.into_iter().map(|(_, cmd)| cmd).collect()
}

// ── Enablement + dispatch ───────────────────────────────────────────────

impl ViewportApp {
    /// Whether `cmd` can run right now (the palette's "unavailable" test).
    pub(crate) fn command_is_enabled(&self, cmd: Command) -> bool {
        self.command_disabled_reason(cmd).is_none()
    }

    /// Why `cmd` cannot run, or `None` when it is enabled.
    ///
    /// The reason is shown by the palette (and used as the menu's
    /// `add_enabled` guard) so a disabled command is explained, never silent.
    pub(crate) fn command_disabled_reason(&self, cmd: Command) -> Option<&'static str> {
        match cmd {
            Command::Undo => (!self.history.can_undo()).then_some("Nothing to undo"),
            Command::Redo => (!self.history.can_redo()).then_some("Nothing to redo"),
            Command::DeleteSelection | Command::ClearSelection => {
                self.selected.is_empty().then_some("Nothing is selected")
            }
            Command::CreateShell => self
                .shell_create_nodes()
                .is_none()
                .then_some("Select exactly 4 nodes to create a shell"),
            Command::CreateSolid => (self
                .solid_create_nodes(viewport_poc::edit_model::EditSolidKind::Tet4)
                .is_none()
                && self
                    .solid_create_nodes(viewport_poc::edit_model::EditSolidKind::Hex8)
                    .is_none())
            .then_some("Select exactly 4 nodes (Tet4) or 8 nodes (Hex8)"),
            // The mesh dialogs generate their own nodes, so they need no
            // selection — only a loaded model to weld against.
            Command::CreateShellMesh | Command::CreateHexMesh => {
                self.project.model.is_none().then_some("No model loaded")
            }
            Command::SelectAll => self.project.model.is_none().then_some("No model loaded"),
            Command::InvertSelection => self.project.model.is_none().then_some("No model loaded"),
            Command::SelectNodesOnly => {
                if self.selected.is_empty() {
                    Some("Nothing selected")
                } else if self.selected.member_count() == 0 {
                    Some("No members in selection to filter")
                } else {
                    None
                }
            }
            Command::SelectMembersOnly => {
                if self.selected.is_empty() {
                    Some("Nothing selected")
                } else if self.selected.node_count() == 0 {
                    Some("No nodes in selection to filter")
                } else {
                    None
                }
            }
            Command::Fit | Command::ResetView => self.scene.is_none().then_some("No model loaded"),
            Command::RunAnalysis => {
                (!self.can_run_analysis()).then_some("Load a model with at least one node")
            }
            Command::ExportReport => self
                .project
                .analysis_result()
                .is_none()
                .then_some("No current analysis result to export"),
            Command::ExportHtmlReport => self
                .project
                .analysis_result()
                .is_none()
                .then_some("No current analysis result to export"),
            Command::ExportCsv => self
                .project
                .analysis_result()
                .is_none()
                .then_some("No current analysis result to export"),
            Command::ExportPdf => self
                .project
                .analysis_result()
                .is_none()
                .then_some("No current analysis result to export"),
            Command::ImportIfc => None,
            Command::ExportIfc => self
                .project
                .model
                .is_none()
                .then_some("No model loaded to export"),
            Command::CreateLineMesh | Command::CreateGridMesh | Command::CreateArcMesh => self
                .project
                .model
                .is_none()
                .then_some("No model loaded"),
            Command::EnterAddNodeMode => self
                .project
                .model
                .is_none()
                .then_some("No model loaded"),
            Command::ShowDesignChecks => self
                .project
                .analysis_result()
                .is_none()
                .then_some("No current analysis result to check"),
            Command::RunInfluenceLine => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else if self.moving_load.lane_members.is_empty() {
                    Some("Select lane members first")
                } else {
                    None
                }
            }
            Command::RendererGpu | Command::ToggleShading | Command::ToggleMsaa => {
                (!gl_renderer::available()).then_some("GPU renderer unavailable")
            }
            Command::ShowAll => (!self.display.has_hidden()).then_some("Nothing is hidden"),
            // The Boundary quick-adds target the selected entity, falling back
            // to the model's first node / member — so they only need a model
            // that *has* one.
            Command::AddSupport | Command::AddNodeLoad => self
                .project
                .model
                .as_ref()
                .and_then(|m| m.nodes().first())
                .is_none()
                .then_some("The model has no nodes"),
            Command::AddMemberLoad => self
                .project
                .model
                .as_ref()
                .and_then(|m| m.members().first())
                .is_none()
                .then_some("The model has no members"),
            Command::AddElasticLink => self
                .project
                .model
                .as_ref()
                .and_then(|m| (m.nodes().len() >= 2).then_some(()))
                .is_none()
                .then_some("The model needs at least two nodes"),
            Command::AddRigidLink => self
                .project
                .model
                .as_ref()
                .and_then(|m| (m.nodes().len() >= 2).then_some(()))
                .is_none()
                .then_some("The model needs at least two nodes"),
            Command::Copy | Command::Translate | Command::Mirror | Command::LinearArray
            | Command::Cut | Command::Duplicate | Command::Rotate | Command::Scale
            | Command::PolarArray => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else if self.selected.nodes().is_empty() {
                    Some("Select at least one node")
                } else {
                    None
                }
            }
            Command::DivideMember => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else if self.selected.members().is_empty() {
                    Some("Select at least one member")
                } else {
                    None
                }
            }
            Command::MergeNodes => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else if self.project.model.as_ref().map(|m| m.nodes().len()).unwrap_or(0) < 2 {
                    Some("Need at least two nodes")
                } else {
                    None
                }
            }
            Command::Paste => self.clipboard.is_none().then_some("Clipboard is empty"),
            Command::SaveSelection => {
                if self.selected.is_empty() {
                    Some("Nothing is selected")
                } else {
                    None
                }
            }
            Command::RenumberNodes => {
                if self
                    .project
                    .model
                    .as_ref()
                    .map(|m| m.nodes().len())
                    .unwrap_or(0)
                    < 2
                {
                    Some("Need at least two nodes")
                } else {
                    None
                }
            }
            Command::AlignNodes => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else if self.selected.node_count() < 2 {
                    Some("Select at least two nodes")
                } else {
                    None
                }
            }
            Command::ConvertElementType => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else if self.selected.members().is_empty() {
                    Some("Select at least one member")
                } else {
                    None
                }
            }
            Command::ImportNodesCsv => None,
            Command::BreakAtIntersection => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else if self.selected.members().len() < 2 {
                    Some("Select at least two members")
                } else {
                    None
                }
            }
            Command::MergeMembers => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else if self.selected.members().is_empty() {
                    Some("Select at least one member")
                } else {
                    None
                }
            }
            Command::MeasureDistance | Command::MeasureAngle => {
                self.project.model.is_none().then_some("No model loaded")
            }
            Command::ClearMeasurements => {
                if self.measure_annotations.is_empty() && self.measure_mode == MeasureMode::None {
                    Some("No measurements to clear")
                } else {
                    None
                }
            }
            Command::ToggleResultValues => self
                .project
                .analysis_result()
                .is_none()
                .then_some("No current analysis result"),
            _ => None,
        }
    }

    /// The single execution path: run `cmd` through the **existing** handler.
    ///
    /// A disabled command is refused (a warning naming the reason is pushed
    /// to the Messages dock) and nothing else happens.  Every model-editing
    /// command below reuses the shared `commit_edit` / undo lifecycle — there
    /// is no second implementation.
    pub(crate) fn execute_command(&mut self, cmd: Command, ctx: &egui::Context) {
        if let Some(reason) = self.command_disabled_reason(cmd) {
            self.messages.push(AppMessage::warning(format!(
                "{} \u{2014} unavailable: {reason}",
                cmd.label()
            )));
            return;
        }
        match cmd {
            // ── File ──
            Command::New => self.request_new(),
            Command::LoadPreset(preset) => self.request_load_preset(preset),
            Command::Open => self.request_open(),
            Command::Save => {
                self.do_save();
            }
            Command::SaveAs => {
                self.do_save_as();
            }
            Command::ExportReport => {
                self.export_results_report();
            }
            Command::ExportHtmlReport => {
                self.export_html_report();
            }
            Command::ExportCsv => {
                self.export_results_csv();
            }
            Command::ExportPdf => {
                self.export_pdf_report();
            }
            Command::ImportIfc => {
                self.import_ifc_file();
            }
            Command::ExportIfc => {
                self.export_ifc_file();
            }
            // ── Batch P39: batch node/member generation ──
            Command::CreateLineMesh => {
                self.transform_dialog = Some(crate::TransformDialog::LineMesh {
                    x0: 0.0,
                    y0: 0.0,
                    z0: 0.0,
                    x1: 5.0,
                    y1: 0.0,
                    z1: 0.0,
                    n: 5,
                });
            }
            Command::CreateGridMesh => {
                self.transform_dialog = Some(crate::TransformDialog::GridMesh {
                    x0: 0.0,
                    y0: 0.0,
                    z0: 0.0,
                    dx: 5.0,
                    dy: 5.0,
                    nx: 4,
                    ny: 4,
                });
            }
            Command::CreateArcMesh => {
                self.transform_dialog = Some(crate::TransformDialog::ArcMesh {
                    cx: 0.0,
                    cy: 0.0,
                    cz: 0.0,
                    radius: 5.0,
                    start_deg: 0.0,
                    end_deg: 180.0,
                    n: 10,
                });
            }
            Command::EnterAddNodeMode => {
                self.insert_node_mode = !self.insert_node_mode;
            }
            Command::ClearProject => self.request_clear(),
            Command::Exit => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
            // ── Edit ──
            Command::Undo => self.do_undo(),
            Command::Redo => self.do_redo(),
            Command::DeleteSelection => {
                self.delete_selection();
            }
            Command::ClearSelection => self.clear_selection(),
            Command::CreateShell => self.open_shell_create_dialog(ctx),
            Command::CreateSolid => self.open_solid_create_dialog(ctx),
            Command::CreateShellMesh => self.open_shell_mesh_dialog(ctx),
            Command::CreateHexMesh => self.open_hex_mesh_dialog(ctx),
            // ── View ──
            Command::Fit => self.fit_view(),
            Command::ResetView => self.camera.reset(),
            Command::StandardView(view) => self.set_standard_view(view),
            Command::ToggleGrid => self.display.show_grid = !self.display.show_grid,
            Command::ToggleGlobalAxes => {
                self.display.show_global_axes = !self.display.show_global_axes
            }
            Command::ToggleNodeLabels => {
                self.display.show_node_labels = !self.display.show_node_labels
            }
            Command::ToggleMemberLabels => {
                self.display.show_member_labels = !self.display.show_member_labels
            }
            Command::ToggleLocalAxes => {
                self.display.show_local_axes = !self.display.show_local_axes
            }
            Command::ToggleDeformed => {
                self.display.mode = if self.display.mode == ResultViewMode::Deformed {
                    ResultViewMode::Model
                } else {
                    ResultViewMode::Deformed
                };
            }
            Command::ToggleDiagrams => self.display.show_diagrams = !self.display.show_diagrams,
            Command::ToggleSectionCut => {
                let on = !self.display.section_cut.enabled;
                self.set_cut_enabled(on);
            }
            Command::ToggleCap => self.display.section_cut.cap = !self.display.section_cut.cap,
            Command::ShowAll => self.show_all_hidden(),
            Command::RendererSoftware => {
                gl_renderer::set_mode(RenderMode::Software);
            }
            Command::RendererGpu => {
                if !gl_renderer::set_mode(RenderMode::Gpu) {
                    self.messages.push(AppMessage::error(
                        "GPU renderer unavailable \u{2014} see Messages",
                    ));
                }
            }
            Command::ToggleShading => {
                let on = gl_renderer::shading_enabled();
                gl_renderer::set_shading(!on);
            }
            Command::ToggleMsaa => {
                let on = gl_renderer::msaa_enabled();
                gl_renderer::set_msaa(!on);
            }
            Command::ToggleProjection => self.camera.toggle_projection(),
            Command::ToggleFourView => self.four_view = !self.four_view,
            Command::SaveView => {
                let name = format!("View {}", self.saved_views.len() + 1);
                self.saved_views.push(viewport_poc::camera::NamedView {
                    name,
                    camera: self.camera.clone(),
                });
            }
            Command::ModelCheck => self.run_model_check(),
            Command::ResultMode(mode) => self.display.mode = mode,
            Command::ToggleTheme => self.dark_mode = !self.dark_mode,
            // ── Workspace ──
            Command::SwitchModule(module) => self.select_module(module),
            // ── Panel ──
            Command::ToggleLeftPanel => self.left_panel_collapsed = !self.left_panel_collapsed,
            Command::ToggleRightPanel => self.inspector_collapsed = !self.inspector_collapsed,
            Command::ToggleBottomDock => self.bottom_dock_collapsed = !self.bottom_dock_collapsed,
            // ── Analysis ──
            Command::RunAnalysis => self.run_solve(),
            Command::SolverBackend(backend) => self.project.set_solver_backend(backend),
            Command::ShowDesignChecks => {
                // Route to the Design module and open its dock tab: the panel
                // is a *view* of the displayed result, not a second model.
                self.select_module(WorkModule::Design);
                self.bottom_tab = super::status::BottomTab::Design;
                self.bottom_dock_collapsed = false;
            }
            Command::RunInfluenceLine => self.run_influence_line(),
            // ── Selection ──
            Command::SelectAll => self.select_all_visible(),
            Command::InvertSelection => self.invert_selection(),
            Command::SelectNodesOnly => self.select_nodes_only(),
            Command::SelectMembersOnly => self.select_members_only(),
            // ── Boundary ──
            Command::AddSupport => self.open_support_popup(ctx),
            Command::AddNodeLoad => self.open_nodal_load_popup(ctx),
            Command::AddMemberLoad => self.open_member_load_popup(ctx),
            Command::AddElasticLink => self.open_elastic_link_popup(ctx),
            Command::AddRigidLink => self.open_rigid_link_popup(ctx),
            // ── Tools ──
            Command::Screenshot => super::screenshot::request(ctx),
            Command::TogglePalette => super::palette::toggle(self),
            Command::ShowCalculator => super::calculator::open_calculator(ctx),
            // ── Properties ──
            Command::AddMaterialProperty => super::dialogs::open_material_property_dialog(ctx),
            Command::AddSectionProperty => super::dialogs::open_section_property_dialog(ctx),
            // ── Batch 1: geometry editing ──
            Command::Copy => self.copy_selection(),
            Command::Paste => self.paste_clipboard([1.0, 0.0, 0.0]),
            Command::Translate => {
                self.transform_dialog = Some(crate::TransformDialog::Translate {
                    dx: 0.0,
                    dy: 0.0,
                    dz: 0.0,
                });
            }
            Command::Mirror => {
                self.transform_dialog = Some(crate::TransformDialog::Mirror {
                    axis: crate::MirrorAxis::Yz,
                    mode: crate::MirrorMode::Copy,
                    custom: false,
                    px: 0.0,
                    py: 0.0,
                    pz: 0.0,
                    nx: 1.0,
                    ny: 0.0,
                    nz: 0.0,
                });
            }
            Command::LinearArray => {
                self.transform_dialog = Some(crate::TransformDialog::Array {
                    count: 2,
                    dx: 1.0,
                    dy: 0.0,
                    dz: 0.0,
                });
            }
            Command::Cut => self.cut_selection(),
            Command::Duplicate => self.duplicate_selection(),
            Command::Rotate => {
                self.transform_dialog = Some(crate::TransformDialog::Rotate {
                    axis: crate::RotateAxis::Z,
                    angle_deg: 90.0,
                    mode: crate::MirrorMode::Copy,
                    custom: false,
                    px: 0.0,
                    py: 0.0,
                    pz: 0.0,
                    ax: 0.0,
                    ay: 0.0,
                    az: 1.0,
                });
            }
            Command::Scale => {
                self.transform_dialog = Some(crate::TransformDialog::Scale {
                    sx: 1.0,
                    sy: 1.0,
                    sz: 1.0,
                    custom_center: false,
                    cx: 0.0,
                    cy: 0.0,
                    cz: 0.0,
                });
            }
            Command::PolarArray => {
                self.transform_dialog = Some(crate::TransformDialog::PolarArray {
                    count: 4,
                    axis: crate::RotateAxis::Z,
                    total_deg: 360.0,
                });
            }
            Command::DivideMember => {
                self.transform_dialog = Some(crate::TransformDialog::Divide { n: 2 });
            }
            Command::MergeNodes => {
                self.transform_dialog = Some(crate::TransformDialog::Merge { tolerance: 0.001 });
            }
            // ── Batch P16: advanced GUI operations ──
            Command::SaveSelection => {
                self.transform_dialog = Some(crate::TransformDialog::SaveSelection {
                    name: format!("Group {}", self.named_selections.len() + 1),
                });
            }
            Command::RenumberNodes => {
                self.transform_dialog = Some(crate::TransformDialog::Renumber {
                    axis: crate::RenumberAxis::X,
                });
            }
            Command::AlignNodes => {
                self.transform_dialog = Some(crate::TransformDialog::Align {
                    axis: crate::AlignAxis::Z,
                    value: 0.0,
                });
            }
            Command::ConvertElementType => {
                self.transform_dialog = Some(crate::TransformDialog::ConvertElement {
                    kind: crate::ElementKind::Truss,
                });
            }
            Command::ImportNodesCsv => self.import_nodes_csv(ctx),
            Command::BreakAtIntersection => self.break_at_intersection(),
            Command::MergeMembers => self.merge_collinear_members(),
            // ── Batch P31: measurement tools ──
            Command::MeasureDistance => {
                self.measure_mode = if self.measure_mode == MeasureMode::Distance {
                    MeasureMode::None
                } else {
                    MeasureMode::Distance
                };
                self.measure_staging.clear();
            }
            Command::MeasureAngle => {
                self.measure_mode = if self.measure_mode == MeasureMode::Angle {
                    MeasureMode::None
                } else {
                    MeasureMode::Angle
                };
                self.measure_staging.clear();
            }
            Command::ClearMeasurements => {
                self.measure_annotations.clear();
                self.measure_staging.clear();
                self.measure_mode = MeasureMode::None;
            }
            Command::ToggleResultValues => {
                self.display.show_result_values = !self.display.show_result_values;
            }
            Command::ToggleSnapGrid => {
                self.snap_settings.grid = !self.snap_settings.grid;
            }
            Command::ToggleSnapNode => {
                self.snap_settings.node = !self.snap_settings.node;
            }
            Command::ToggleSnapMidpoint => {
                self.snap_settings.midpoint = !self.snap_settings.midpoint;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;
    use viewport_poc::selection::SelectionState;

    /// An app with no model, for the guard paths.
    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    /// An app holding one 4 m beam (nodes N0/N1, member M0) with a live scene.
    fn beam_app() -> (
        ViewportApp,
        viewport_poc::edit_model::NodeId,
        viewport_poc::edit_model::MemberId,
    ) {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        (app, a, mid)
    }

    /// An app holding a solvable preset (portal frame, fixed bases).
    fn solved_app() -> ViewportApp {
        let mut app = empty_app();
        app.project
            .load_model("portal".to_string(), PresetModel::Portal.build_edit());
        app.rebuild_scene();
        app.run_solve();
        app
    }

    fn last_message(app: &ViewportApp) -> &str {
        &app.messages.last().expect("no message").text
    }

    // ── Registry invariants ─────────────────────────────────────────────

    #[test]
    fn registry_ids_are_unique_and_nonempty() {
        let mut ids: Vec<String> = Command::ALL.iter().map(|c| c.id()).collect();
        let before = ids.len();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), before, "command ids must be unique");
        for cmd in Command::ALL {
            assert!(!cmd.id().is_empty());
            assert!(!cmd.label().is_empty(), "{:?} has an empty label", cmd);
            assert!(!cmd.category().label().is_empty());
        }
    }

    #[test]
    fn every_category_is_populated() {
        const CATEGORIES: [CommandCategory; 10] = [
            CommandCategory::File,
            CommandCategory::Edit,
            CommandCategory::View,
            CommandCategory::Workspace,
            CommandCategory::Panel,
            CommandCategory::Analysis,
            CommandCategory::Selection,
            CommandCategory::Boundary,
            CommandCategory::Tools,
            CommandCategory::Properties,
        ];
        for cat in CATEGORIES {
            assert!(
                Command::ALL.iter().any(|c| c.category() == cat),
                "category {:?} has no commands",
                cat
            );
        }
    }

    #[test]
    fn disabled_commands_have_a_reason_and_enabled_ones_do_not() {
        let (app, _a, _mid) = beam_app();
        for cmd in Command::ALL {
            match app.command_disabled_reason(cmd) {
                Some(reason) => {
                    assert!(!reason.is_empty());
                    assert!(!app.command_is_enabled(cmd));
                }
                None => assert!(app.command_is_enabled(cmd)),
            }
        }
    }

    // ── Palette search (pure) ───────────────────────────────────────────

    #[test]
    fn search_empty_query_returns_every_command() {
        assert_eq!(search("").len(), Command::ALL.len());
    }

    #[test]
    fn search_ranks_the_exact_label_first() {
        let undo = search("undo");
        assert_eq!(undo[0], Command::Undo);
        let fit = search("fit");
        assert_eq!(fit[0], Command::Fit);
        let theme = search("theme");
        assert_eq!(theme[0], Command::ToggleTheme);
    }

    #[test]
    fn search_matches_ids_and_categories() {
        assert!(search("file.save").contains(&Command::Save));
        assert!(search("workspace").contains(&Command::SwitchModule(WorkModule::Model)));
        assert!(search("boundary").contains(&Command::AddSupport));
        assert!(search("zzzz-not-a-command").is_empty());
    }

    #[test]
    fn palette_flow_executes_the_highlighted_enabled_command() {
        // Mimic the palette: query → ranked list → highlight row 0 → dispatch.
        let (mut app, _a, _mid) = beam_app();
        let results = search("select all");
        let highlighted = results[0];
        assert_eq!(highlighted, Command::SelectAll);
        assert!(app.command_is_enabled(highlighted));
        let ctx = egui::Context::default();
        app.execute_command(highlighted, &ctx);
        assert_eq!(app.selected.node_count(), 2);
        assert_eq!(app.selected.member_count(), 1);
    }

    #[test]
    fn palette_flow_refuses_the_highlighted_disabled_command() {
        let mut app = empty_app();
        let results = search("run analysis");
        let highlighted = results[0];
        assert_eq!(highlighted, Command::RunAnalysis);
        assert!(!app.command_is_enabled(highlighted));
        assert_eq!(
            app.command_disabled_reason(highlighted),
            Some("Load a model with at least one node")
        );
        let ctx = egui::Context::default();
        app.execute_command(highlighted, &ctx);
        // Refused: no result, and the reason is surfaced.
        assert!(app.project.model.is_none());
        assert!(app.analysis_result().is_none());
        assert!(last_message(&app).contains("unavailable"));
    }

    // ── Dispatch: enabled commands perform the action ───────────────────

    #[test]
    fn dispatch_toggle_grid_flips_the_overlay() {
        let (mut app, _a, _mid) = beam_app();
        let before = app.display.show_grid;
        let ctx = egui::Context::default();
        app.execute_command(Command::ToggleGrid, &ctx);
        assert_eq!(app.display.show_grid, !before);
        app.execute_command(Command::ToggleGrid, &ctx);
        assert_eq!(app.display.show_grid, before);
    }

    #[test]
    fn dispatch_standard_view_moves_the_camera() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::StandardView(StandardView::Front), &ctx);
        assert_eq!(app.camera.azimuth, std::f64::consts::FRAC_PI_2);
        // Fit re-frames the scene bounding box after the camera moved away.
        app.camera.distance = 99.0;
        app.execute_command(Command::Fit, &ctx);
        assert_ne!(app.camera.distance, 99.0);
    }

    #[test]
    fn dispatch_view_module_theme_and_panels() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::StandardView(StandardView::Top), &ctx);
        assert_eq!(app.camera.azimuth, StandardView::Top.angles().0);
        app.execute_command(Command::SwitchModule(WorkModule::Load), &ctx);
        assert_eq!(app.module, WorkModule::Load);
        let dark = app.dark_mode;
        app.execute_command(Command::ToggleTheme, &ctx);
        assert_eq!(app.dark_mode, !dark);
        app.execute_command(Command::ToggleBottomDock, &ctx);
        assert!(app.bottom_dock_collapsed);
        app.execute_command(Command::ToggleRightPanel, &ctx);
        assert!(app.inspector_collapsed);
        app.execute_command(Command::ToggleRightPanel, &ctx);
        assert!(!app.inspector_collapsed);
    }

    /// Panel visibility toggles are pure view state (Phase 159-B): they flip
    /// the collapsed flags and never touch the model or the selection.
    #[test]
    fn dispatch_panel_toggles_are_pure_view_state() {
        let (mut app, a, _mid) = beam_app();
        app.select_only(SelectionState::Node(a));
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        let ctx = egui::Context::default();

        assert!(!app.left_panel_collapsed);
        app.execute_command(Command::ToggleLeftPanel, &ctx);
        assert!(app.left_panel_collapsed);
        app.execute_command(Command::ToggleLeftPanel, &ctx);
        assert!(!app.left_panel_collapsed);

        app.execute_command(Command::ToggleRightPanel, &ctx);
        assert!(app.inspector_collapsed);
        app.execute_command(Command::ToggleBottomDock, &ctx);
        assert!(app.bottom_dock_collapsed);

        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint,
            "panel toggles must not touch the model"
        );
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
    }

    #[test]
    fn dispatch_solver_backend_command_selects_backend() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::SolverBackend(SolverBackend::Dense), &ctx);
        assert_eq!(app.project.solver_backend(), SolverBackend::Dense);
    }

    #[test]
    fn dispatch_section_cut_and_cap_toggles() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        assert!(!app.display.section_cut.enabled);
        app.execute_command(Command::ToggleSectionCut, &ctx);
        assert!(app.display.section_cut.enabled);
        app.execute_command(Command::ToggleSectionCut, &ctx);
        assert!(!app.display.section_cut.enabled);
        let cap = app.display.section_cut.cap;
        app.execute_command(Command::ToggleCap, &ctx);
        assert_eq!(app.display.section_cut.cap, !cap);
    }

    #[test]
    fn dispatch_add_support_popup_always_runs() {
        let (mut app, a, _mid) = beam_app();
        let ctx = egui::Context::default();
        // Enabled whenever the model has a node — never greyed out.
        assert!(app.command_is_enabled(Command::AddSupport));
        // With nothing selected it falls back to the first node.
        app.execute_command(Command::AddSupport, &ctx);
        assert!(matches!(
            app.boundary_popup,
            Some(crate::BoundaryPopup::Support { node, .. }) if node == a
        ));
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
    }

    #[test]
    fn dispatch_add_support_popup_needs_a_model() {
        let mut app = empty_app();
        let ctx = egui::Context::default();
        assert!(!app.command_is_enabled(Command::AddSupport));
        app.execute_command(Command::AddSupport, &ctx);
        assert!(app.boundary_popup.is_none());
        assert!(last_message(&app).contains("no nodes"));
    }

    #[test]
    fn dispatch_undo_redo_through_commands() {
        let (mut app, a, _mid) = beam_app();
        let ctx = egui::Context::default();
        // Fresh app: undo/redo are disabled and refused.
        assert!(!app.command_is_enabled(Command::Undo));
        assert!(!app.command_is_enabled(Command::Redo));
        app.execute_command(Command::Undo, &ctx);
        assert!(last_message(&app).contains("Nothing to undo"));
        // A real edit (through the shared quick path) makes undo available.
        app.apply_support_quick(a, viewport_poc::edit_model::SupportSpec::fixed())
            .unwrap();
        assert!(app.command_is_enabled(Command::Undo));
        app.execute_command(Command::Undo, &ctx);
        assert!(app.project.model.as_ref().unwrap().support(a).is_none());
        app.execute_command(Command::Redo, &ctx);
        assert!(app.project.model.as_ref().unwrap().support(a).is_some());
    }

    #[test]
    fn dispatch_delete_selection_is_one_undo_step() {
        let (mut app, _a, mid) = beam_app();
        let ctx = egui::Context::default();
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        let revision = app.project.model.as_ref().unwrap().revision();
        app.select_only(SelectionState::Member(mid));
        app.execute_command(Command::DeleteSelection, &ctx);
        {
            let model = app.project.model.as_ref().unwrap();
            assert_eq!(model.n_members(), 0);
            assert_eq!(model.n_nodes(), 2, "member delete must not cascade here");
            assert!(model.revision() > revision, "edit must bump the revision");
        }
        assert!(app.selected.is_empty(), "selection is cleared after delete");
        // One undo restores the model content exactly.
        app.execute_command(Command::Undo, &ctx);
        let restored = app.project.model.as_ref().unwrap();
        assert_eq!(restored.n_members(), 1);
        assert_eq!(restored.fingerprint(), fingerprint);
    }

    #[test]
    fn dispatch_edit_marks_a_solved_result_stale() {
        let mut app = solved_app();
        assert_eq!(
            app.project.analysis_status(),
            viewport_poc::app_state::AnalysisStatus::Current,
            "the portal preset must solve: {}",
            last_message(&app)
        );
        let ctx = egui::Context::default();
        let node = app.project.model.as_ref().unwrap().nodes()[0].id;
        app.select_only(SelectionState::Node(node));
        app.execute_command(Command::DeleteSelection, &ctx);
        assert!(
            app.project.results_are_stale(),
            "edit must mark results stale"
        );
        assert_eq!(
            app.project.analysis_status(),
            viewport_poc::app_state::AnalysisStatus::Stale
        );
    }

    #[test]
    fn dispatch_run_analysis_solves_the_model() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        // An unsupported beam cannot solve — the failure is surfaced, not hidden.
        app.execute_command(Command::RunAnalysis, &ctx);
        assert!(last_message(&app).contains("Analysis failed"));
        // Add a fixed base through the shared quick path, then solve.
        let node = app.project.model.as_ref().unwrap().nodes()[0].id;
        app.select_only(SelectionState::Node(node));
        app.apply_support_quick(node, viewport_poc::edit_model::SupportSpec::fixed())
            .unwrap();
        app.execute_command(Command::RunAnalysis, &ctx);
        assert!(last_message(&app).contains("Analysis complete"));
        assert!(app.analysis_result().is_some());
    }

    // ── Export results report ───────────────────────────────────────────

    #[test]
    fn export_report_disabled_until_a_result_exists() {
        let app = empty_app();
        assert!(app.command_disabled_reason(Command::ExportReport).is_some());

        let app = solved_app();
        assert!(app.command_disabled_reason(Command::ExportReport).is_none());
    }

    #[test]
    fn export_report_builds_a_summary_for_a_solved_model() {
        let app = solved_app();
        let text = app.build_results_report().expect("report text");
        assert!(text.contains("Structural Analysis Report"));
        assert!(text.contains("Nodes"));
        assert!(text.contains("Max translation"));
    }

    #[test]
    fn export_report_without_a_result_explains_why() {
        let app = empty_app();
        let err = app.build_results_report().unwrap_err();
        assert!(err.contains("No current analysis result"));
    }

    #[test]
    fn export_html_report_disabled_until_a_result_exists() {
        let app = empty_app();
        assert!(
            app.command_disabled_reason(Command::ExportHtmlReport)
                .is_some()
        );

        let app = solved_app();
        assert!(
            app.command_disabled_reason(Command::ExportHtmlReport)
                .is_none()
        );
    }

    #[test]
    fn export_html_report_builds_valid_html_for_a_solved_model() {
        let app = solved_app();
        let html = app.build_html_report().expect("html report");
        assert!(html.starts_with("<!DOCTYPE html>"));
        assert!(html.contains("<title>"));
        assert!(html.contains("Nodal Displacements"));
        assert!(html.contains("Member End Forces"));
        assert!(html.contains("</html>"));
    }

    #[test]
    fn export_html_report_without_a_result_explains_why() {
        let app = empty_app();
        let err = app.build_html_report().unwrap_err();
        assert!(err.contains("No current analysis result"));
    }

    // ── Lateral load generator ──

    #[test]
    fn lateral_load_applies_seismic_forces_to_matching_nodes() {
        let mut app = solved_app();
        // The portal model has all nodes at z = 0; use a story at z = 0
        // to verify that forces are applied to matching nodes.
        app.lateral_load.seismic = true;
        app.lateral_load.use_gb_code = false;
        app.lateral_load.stories = vec![(0.0, 1.0e6)];
        app.lateral_load.sds = 0.4;
        app.lateral_load.sd1 = 0.0;
        app.lateral_load.period = 0.4;
        app.lateral_load.importance_factor = 1.0;
        app.lateral_load.response_modification = 8.0;
        app.lateral_load.dir_x = true;

        let n_before = app
            .project
            .model
            .as_ref()
            .unwrap()
            .nodal_loads_all()
            .len();
        app.apply_lateral_loads();
        let n_after = app
            .project
            .model
            .as_ref()
            .unwrap()
            .nodal_loads_all()
            .len();
        assert!(
            n_after > n_before,
            "lateral load should have added nodal loads ({n_before} → {n_after})"
        );
    }

    #[test]
    fn export_report_writes_to_the_chosen_path() {
        let mut app = solved_app();
        let path = std::env::temp_dir().join("sp_export_report_test.txt");
        let _ = std::fs::remove_file(&path);
        let text = app.build_results_report().unwrap();
        app.write_report_to_path(&path, &text);
        let read = std::fs::read_to_string(&path).expect("report file written");
        assert!(read.contains("Structural Analysis Report"));
        assert!(last_message(&app).contains("Saved report"));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn dispatch_save_surfaces_errors_without_a_model() {
        let mut app = empty_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::Save, &ctx);
        assert!(last_message(&app).contains("No file path"));
        app.execute_command(Command::SaveAs, &ctx);
        assert!(last_message(&app).contains("No file path"));
    }

    // ── File path: Open / Save never dead-end ───────────────────────────

    #[test]
    fn open_without_a_path_reveals_the_field_and_guides_the_user() {
        let mut app = empty_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::Open, &ctx);
        assert!(app.focus_project_path, "the path field must be revealed");
        let msg = last_message(&app);
        assert!(msg.contains("No file path"), "{msg}");
        assert!(msg.contains("choose Open"), "{msg}");
        // Nothing was loaded and no bogus path was recorded.
        assert!(app.project.model.is_none());
        assert!(app.project_path.is_none());
    }

    #[test]
    fn save_without_a_path_reveals_the_field_and_guides_the_user() {
        let mut app = empty_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::Save, &ctx);
        assert!(app.focus_project_path, "the path field must be revealed");
        let msg = last_message(&app);
        assert!(msg.contains("No file path"), "{msg}");
        assert!(msg.contains("choose Save"), "{msg}");
    }

    #[test]
    fn successful_open_remembers_and_persists_the_path() {
        let dir = std::env::temp_dir();
        let path = dir.join("viewport_poc_open_remembers.saproject");
        let settings_path = dir.join("viewport_poc_open_remembers_settings.json");
        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(&settings_path);

        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(2.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();
        persistence::save_project_with_section(&path, &model, None).unwrap();

        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            settings_path.clone(),
            None,
        );
        app.file_path_input = path.to_string_lossy().to_string();
        let ctx = egui::Context::default();
        app.execute_command(Command::Open, &ctx);

        assert!(app.project.model.is_some(), "{}", last_message(&app));
        assert_eq!(app.last_project_path.as_deref(), Some(path.as_path()));
        // The remembered path is persisted, so the next launch can use it too.
        let (settings, warning) = persistence::load_settings_or_default(&settings_path);
        assert!(warning.is_none());
        assert_eq!(settings.last_project_path.as_deref(), path.to_str());

        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(&settings_path);
    }

    #[test]
    fn dispatch_show_all_unhides_everything() {
        let (mut app, a, mid) = beam_app();
        let ctx = egui::Context::default();
        assert!(!app.command_is_enabled(Command::ShowAll));
        app.hide_node(a);
        app.hide_member(mid);
        assert!(app.command_is_enabled(Command::ShowAll));
        app.execute_command(Command::ShowAll, &ctx);
        assert!(!app.display.has_hidden());
    }

    /// The design check command is one path for the palette and the View menu:
    /// it routes to the Design module, opens its dock tab, and touches nothing
    /// but view state.
    #[test]
    fn dispatch_show_design_checks_opens_the_design_dock_tab() {
        use super::super::status::BottomTab;

        let mut app = solved_app();
        assert!(app.command_is_enabled(Command::ShowDesignChecks));
        app.bottom_tab = BottomTab::Problems;
        app.bottom_dock_collapsed = true;
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        let ctx = egui::Context::default();
        app.execute_command(Command::ShowDesignChecks, &ctx);

        assert_eq!(app.module, WorkModule::Design);
        assert_eq!(app.bottom_tab, BottomTab::Design);
        assert!(!app.bottom_dock_collapsed);
        assert!(app.project.analysis_result().is_some());
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint,
            "opening the report must not touch the model"
        );

        // Without a current result the command is refused with a reason.
        let mut empty = empty_app();
        empty.bottom_tab = BottomTab::Problems;
        assert!(!empty.command_is_enabled(Command::ShowDesignChecks));
        assert_eq!(
            empty.command_disabled_reason(Command::ShowDesignChecks),
            Some("No current analysis result to check")
        );
        empty.execute_command(Command::ShowDesignChecks, &ctx);
        assert_eq!(empty.bottom_tab, BottomTab::Problems);
        assert!(last_message(&empty).contains("unavailable"));
    }

    #[test]
    fn dispatch_palette_command_toggles_the_palette() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::TogglePalette, &ctx);
        assert!(app.palette.is_open());
        app.execute_command(Command::TogglePalette, &ctx);
        assert!(!app.palette.is_open());
    }

    #[test]
    fn dispatch_screenshot_is_a_no_op_without_a_window() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        // Must not panic on a headless context (the command is queued).
        app.execute_command(Command::Screenshot, &ctx);
    }

    /// The Properties commands are always available (they open dialogs) and
    /// opening them never touches the model.
    #[test]
    fn properties_commands_are_enabled_and_open_their_dialogs() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        for cmd in [Command::AddMaterialProperty, Command::AddSectionProperty] {
            assert!(app.command_is_enabled(cmd), "{cmd:?} must be enabled");
            assert_eq!(app.command_disabled_reason(cmd), None);
        }
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        app.execute_command(Command::AddMaterialProperty, &ctx);
        app.execute_command(Command::AddSectionProperty, &ctx);
        assert!(super::super::dialogs::material_property_dialog_open(&ctx));
        assert!(super::super::dialogs::section_property_dialog_open(&ctx));
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint,
            "opening the dialogs must not touch the model"
        );
    }

    /// The Properties commands are discoverable from the palette and grouped
    /// under the new Properties category.
    #[test]
    fn properties_commands_are_searchable_and_categorised() {
        assert_eq!(
            Command::AddMaterialProperty.category(),
            CommandCategory::Properties
        );
        assert_eq!(
            Command::AddSectionProperty.category(),
            CommandCategory::Properties
        );
        let hits = search("properties");
        assert!(hits.contains(&Command::AddMaterialProperty));
        assert!(hits.contains(&Command::AddSectionProperty));
    }

    #[test]
    fn selection_projection_stays_in_lock_step_through_commands() {
        let (mut app, a, mid) = beam_app();
        let ctx = egui::Context::default();
        app.select_only(SelectionState::Node(a));
        assert_eq!(app.selection, SelectionState::Node(a));
        app.execute_command(Command::SelectAll, &ctx);
        assert_eq!(app.selection, app.selected.primary());
        app.execute_command(Command::ClearSelection, &ctx);
        assert!(app.selected.is_empty());
        assert_eq!(app.selection, SelectionState::None);
        // Clear Selection with nothing selected is refused, not silent.
        let before = app.messages.len();
        app.execute_command(Command::ClearSelection, &ctx);
        assert_eq!(app.messages.len(), before + 1);
        assert!(last_message(&app).contains("Nothing is selected"));
        let _ = mid;
    }

    // ── P24: projection + four-view commands ────────────────────────────

    #[test]
    fn toggle_projection_switches_camera_mode() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        use viewport_poc::camera::Projection;
        assert_eq!(app.camera.projection, Projection::Perspective);
        app.execute_command(Command::ToggleProjection, &ctx);
        assert_eq!(app.camera.projection, Projection::Orthographic);
        app.execute_command(Command::ToggleProjection, &ctx);
        assert_eq!(app.camera.projection, Projection::Perspective);
    }

    #[test]
    fn toggle_four_view_switches_layout() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        assert!(!app.four_view);
        app.execute_command(Command::ToggleFourView, &ctx);
        assert!(app.four_view);
        app.execute_command(Command::ToggleFourView, &ctx);
        assert!(!app.four_view);
    }

    #[test]
    fn projection_and_four_view_are_view_category() {
        assert_eq!(Command::ToggleProjection.category(), CommandCategory::View);
        assert_eq!(Command::ToggleFourView.category(), CommandCategory::View);
    }

    #[test]
    fn save_view_command_stores_camera() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        assert!(app.saved_views.is_empty());
        app.camera.azimuth = 1.234;
        app.execute_command(Command::SaveView, &ctx);
        assert_eq!(app.saved_views.len(), 1);
        assert_eq!(app.saved_views[0].name, "View 1");
        assert!((app.saved_views[0].camera.azimuth - 1.234).abs() < 1e-15);
        app.execute_command(Command::SaveView, &ctx);
        assert_eq!(app.saved_views.len(), 2);
        assert_eq!(app.saved_views[1].name, "View 2");
    }

    #[test]
    fn model_check_command_runs_checks() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        assert!(app.model_check_report.is_none());
        app.execute_command(Command::ModelCheck, &ctx);
        let report = app.model_check_report.as_ref().expect("report generated");
        assert!(!report.results.is_empty(), "should have at least one check");
        assert!(
            report.results.iter().any(|r| r.name == "Model loaded"),
            "should include model-loaded check"
        );
    }

    #[test]
    fn model_check_is_analysis_category() {
        assert_eq!(Command::ModelCheck.category(), CommandCategory::Analysis);
    }

    // ── P31: measurement tools ─────────────────────────────────────────

    #[test]
    fn all_array_has_124_commands() {
        assert_eq!(Command::ALL.len(), 124);
    }

    #[test]
    fn measure_commands_are_in_all() {
        assert!(Command::ALL.contains(&Command::MeasureDistance));
        assert!(Command::ALL.contains(&Command::MeasureAngle));
        assert!(Command::ALL.contains(&Command::ClearMeasurements));
    }

    #[test]
    fn measure_commands_are_tools_category() {
        assert_eq!(Command::MeasureDistance.category(), CommandCategory::Tools);
        assert_eq!(Command::MeasureAngle.category(), CommandCategory::Tools);
        assert_eq!(Command::ClearMeasurements.category(), CommandCategory::Tools);
    }

    #[test]
    fn measure_distance_toggles_mode() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        assert_eq!(app.measure_mode, MeasureMode::None);
        app.execute_command(Command::MeasureDistance, &ctx);
        assert_eq!(app.measure_mode, MeasureMode::Distance);
        app.execute_command(Command::MeasureDistance, &ctx);
        assert_eq!(app.measure_mode, MeasureMode::None);
    }

    #[test]
    fn clear_measurements_clears_annotations() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        app.measure_annotations
            .push(crate::MeasureAnnotation::distance([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]));
        app.measure_mode = MeasureMode::Distance;
        app.execute_command(Command::ClearMeasurements, &ctx);
        assert!(app.measure_annotations.is_empty());
        assert_eq!(app.measure_mode, MeasureMode::None);
    }

    #[test]
    fn clear_measurements_disabled_when_empty() {
        let app = empty_app();
        assert!(!app.command_is_enabled(Command::ClearMeasurements));
    }

    // ── ToggleResultValues (P32) ───────────────────────────────────────

    #[test]
    fn toggle_result_values_in_all() {
        assert!(Command::ALL.contains(&Command::ToggleResultValues));
    }

    #[test]
    fn toggle_result_values_is_view_category() {
        assert_eq!(
            Command::ToggleResultValues.category(),
            CommandCategory::View
        );
    }

    #[test]
    fn toggle_result_values_disabled_without_result() {
        let (app, _a, _mid) = beam_app();
        assert!(!app.command_is_enabled(Command::ToggleResultValues));
        assert_eq!(
            app.command_disabled_reason(Command::ToggleResultValues),
            Some("No current analysis result")
        );
    }

    #[test]
    fn toggle_result_values_enabled_with_result() {
        let app = solved_app();
        assert!(app.analysis_result().is_some());
        assert!(app.command_is_enabled(Command::ToggleResultValues));
    }

    #[test]
    fn toggle_result_values_flips_flag() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        assert!(!app.display.show_result_values);
        // Without a result the command is refused — flag must not change.
        app.execute_command(Command::ToggleResultValues, &ctx);
        assert!(!app.display.show_result_values);

        // With a result the toggle works.
        let mut app = solved_app();
        assert!(!app.display.show_result_values);
        app.execute_command(Command::ToggleResultValues, &ctx);
        assert!(app.display.show_result_values);
        app.execute_command(Command::ToggleResultValues, &ctx);
        assert!(!app.display.show_result_values);
    }

    // ── Snap toggles (P33) ─────────────────────────────────────────────

    #[test]
    fn snap_commands_in_all() {
        assert!(Command::ALL.contains(&Command::ToggleSnapGrid));
        assert!(Command::ALL.contains(&Command::ToggleSnapNode));
        assert!(Command::ALL.contains(&Command::ToggleSnapMidpoint));
    }

    #[test]
    fn snap_commands_are_view_category() {
        assert_eq!(Command::ToggleSnapGrid.category(), CommandCategory::View);
        assert_eq!(Command::ToggleSnapNode.category(), CommandCategory::View);
        assert_eq!(
            Command::ToggleSnapMidpoint.category(),
            CommandCategory::View
        );
    }

    #[test]
    fn snap_commands_always_enabled() {
        let app = empty_app();
        assert!(app.command_is_enabled(Command::ToggleSnapGrid));
        assert!(app.command_is_enabled(Command::ToggleSnapNode));
        assert!(app.command_is_enabled(Command::ToggleSnapMidpoint));
    }

    #[test]
    fn snap_grid_toggles_flag() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        let before = app.snap_settings.grid;
        app.execute_command(Command::ToggleSnapGrid, &ctx);
        assert_eq!(app.snap_settings.grid, !before);
        app.execute_command(Command::ToggleSnapGrid, &ctx);
        assert_eq!(app.snap_settings.grid, before);
    }

    #[test]
    fn snap_node_toggles_flag() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        let before = app.snap_settings.node;
        app.execute_command(Command::ToggleSnapNode, &ctx);
        assert_eq!(app.snap_settings.node, !before);
        app.execute_command(Command::ToggleSnapNode, &ctx);
        assert_eq!(app.snap_settings.node, before);
    }

    #[test]
    fn snap_midpoint_toggles_flag() {
        let (mut app, _a, _mid) = beam_app();
        let ctx = egui::Context::default();
        let before = app.snap_settings.midpoint;
        app.execute_command(Command::ToggleSnapMidpoint, &ctx);
        assert_eq!(app.snap_settings.midpoint, !before);
        app.execute_command(Command::ToggleSnapMidpoint, &ctx);
        assert_eq!(app.snap_settings.midpoint, before);
    }

    #[test]
    fn snap_settings_default_all_on() {
        let (app, _a, _mid) = beam_app();
        assert!(app.snap_settings.grid);
        assert!(app.snap_settings.node);
        assert!(app.snap_settings.midpoint);
        assert!(app.snap_settings.is_any());
        // Default impl must also be all-on (issue 2 from review).
        let d = SnapSettings::default();
        assert!(d.grid && d.node && d.midpoint);
    }

    // ── ExportPdf (P34) ────────────────────────────────────────────────

    #[test]
    fn export_pdf_in_all() {
        assert!(Command::ALL.contains(&Command::ExportPdf));
    }

    #[test]
    fn export_pdf_is_file_category() {
        assert_eq!(Command::ExportPdf.category(), CommandCategory::File);
    }

    #[test]
    fn export_pdf_disabled_without_result() {
        let (app, _a, _mid) = beam_app();
        assert!(!app.command_is_enabled(Command::ExportPdf));
        assert_eq!(
            app.command_disabled_reason(Command::ExportPdf),
            Some("No current analysis result to export")
        );
    }

    #[test]
    fn export_pdf_enabled_with_result() {
        let app = solved_app();
        assert!(app.command_is_enabled(Command::ExportPdf));
    }

    #[test]
    fn build_pdf_report_produces_valid_pdf() {
        let app = solved_app();
        let pdf = app.build_pdf_report().expect("PDF bytes");
        assert!(pdf.starts_with(b"%PDF-1.4"), "must start with PDF header");
        assert!(pdf.ends_with(b"%%EOF\n"), "must end with EOF marker");
        let s = std::str::from_utf8(&pdf).unwrap();
        assert!(s.contains("/BaseFont /Helvetica"));
        assert!(s.contains("Structural Analysis Report"));
    }

    // ── ImportIfc / ExportIfc (P35) ───────────────────────────────────

    #[test]
    fn import_ifc_in_all() {
        assert!(Command::ALL.contains(&Command::ImportIfc));
    }

    #[test]
    fn import_ifc_is_file_category() {
        assert_eq!(Command::ImportIfc.category(), CommandCategory::File);
    }

    #[test]
    fn import_ifc_always_enabled() {
        let (app, _a, _mid) = beam_app();
        assert!(app.command_is_enabled(Command::ImportIfc));
        assert!(app.command_disabled_reason(Command::ImportIfc).is_none());
    }

    #[test]
    fn export_ifc_in_all() {
        assert!(Command::ALL.contains(&Command::ExportIfc));
    }

    #[test]
    fn export_ifc_is_file_category() {
        assert_eq!(Command::ExportIfc.category(), CommandCategory::File);
    }

    #[test]
    fn export_ifc_disabled_without_model() {
        let app = empty_app();
        assert!(!app.command_is_enabled(Command::ExportIfc));
        assert_eq!(
            app.command_disabled_reason(Command::ExportIfc),
            Some("No model loaded to export")
        );
    }

    #[test]
    fn export_ifc_enabled_with_model() {
        let (app, _a, _mid) = beam_app();
        assert!(app.command_is_enabled(Command::ExportIfc));
    }
}
