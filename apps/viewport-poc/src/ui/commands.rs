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
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::trf;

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

    // ── View ──
    /// Fit / zoom extents.
    Fit,
    /// Zoom to selection (GUI round G3; Shift+F, ribbon + palette +
    /// viewport context menu, classic menu frozen).
    ZoomSelection,
    /// Reset the camera to its default orientation.
    ResetView,
    /// Apply a standard preset camera orientation.
    StandardView(StandardView),
    /// Toggle the ground grid overlay.
    ToggleGrid,
    /// Toggle the global axes overlay.
    ToggleGlobalAxes,
    /// Toggle the corner triad (view-options round).
    ToggleCornerTriad,
    /// Toggle the clickable view cube (view-options round).
    ToggleViewCube,
    /// Toggle the standard-view tab strip (view-options round).
    ToggleViewTabs,
    /// Toggle perspective / orthographic projection (view-options round).
    TogglePerspective,
    /// Open the View Options dialog (view-options round).
    ViewOptions,
    /// Toggle node labels.
    ToggleNodeLabels,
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
    /// Primary result visualization mode.
    ResultMode(ResultViewMode),
    /// Toggle the light / dark theme.
    ToggleTheme,
    /// Switch the UI language 中文 ⇄ English (live, persisted).
    ToggleLanguage,
    /// Switch between the MIDAS Civil NX ribbon and the classic menu bar +
    /// module strip.
    ToggleClassicChrome,
    /// Open a model table in the Civil NX Table window.
    OpenTable(super::nx::panes::TableKind),
    /// Toggle element number labels (Civil NX *Element Numbering*).
    ToggleElementLabels,
    /// Toggle full-screen mode.
    ToggleFullScreen,
    /// Restore the default dock layout (all panes visible).
    ResetLayout,
    /// Open the render-quality settings.
    RenderQuality,
    /// Dock tool dialogs into the Dialogs pane instead of floating windows.
    ToggleDockDialogs,

    // ── Project / coordinate system (Civil NX P2) ──
    /// Open the *Unit System* dialog.
    UnitSystem,
    /// Open the *Define UCS* dialog.
    DefineUcs,
    /// Switch display / input between GCS and UCS.
    ToggleCoordSystem,

    // ── Node / Element modeling (Civil NX P2) ──
    /// Open the Node / Element operation window on this tool.
    ModelTool(super::nx::p2::ModelOp),
    /// Open the Query window for the selection.
    Query,
    /// Toggle modeling / selection mode (MODELING M1; M, Ribbon +
    /// palette only, classic menu frozen).
    ModelingMode,
    /// Direct draw tool: node / beam / plate in the viewport (M1).
    Draw(super::draw::DrawTool),

    // ── Properties (Civil NX P3) ──
    /// Open a Properties-tab dialog.
    Properties(super::nx::p3::PropTool),
    /// Open a Boundary-tab dialog (P4).
    Boundary(super::nx::p4::BoundaryTool),
    /// Open a Load-tab dialog (P5).
    Loads(super::nx::p5::LoadTool),
    /// Open a dynamic / stability analysis dialog (P6).
    Dynamics(super::nx::p6::DynTool),
    /// Open a moving-load dialog (P7).
    Moving(super::nx::p7::MovingTool),
    /// Open a construction-stage / tendon dialog (P8).
    Stage(super::nx::p8::StageTool),
    /// Open a PSC design dialog (P9).
    Psc(super::nx::p9::PscTool),
    Steel(super::nx::steel::SteelTool),
    Concrete(super::nx::concrete::ConcreteTool),
    SteelIntl(super::nx::steel_intl::SteelIntlTool),
    Timber(super::nx::timber::TimberTool),
    Seismic(super::nx::seismic::SeismicTool),
    Composite(super::nx::composite::CompositeTool),
    /// Building design: SRC / plate-wall RC / punching (round 4;
    /// ribbon + palette only, classic menu frozen).
    Building(super::nx::building::BuildingTool),
    /// Bridge design deepening: fatigue / stiffeners / crack /
    /// bearings (round 4 bridge; ribbon + palette only).
    BridgeDesign(super::nx::bridgedesign::BridgeDesignTool),
    Connections(super::nx::connections::ConnTool),
    /// Import/export, results output, MCT shell (import/export round).
    Io(super::nx::io::IoTool),
    /// Time history / pushover / harmonic / auto combinations / lateral
    /// generators / vehicle library (analysis round).
    AnalysisRound(super::nx::analysis::AnalysisTool),
    /// Open a cable / cable-bridge dialog (P10).
    Cable(super::nx::p10::CableTool),
    /// Open a Structure-tab general-structure wizard / tool.
    General(super::nx::general::GenTool),
    /// Open a plate dialog / toggle the plate free-edge display.
    Plate(super::nx::plate::PlateTool),
    /// Open a solid / mesh dialog / toggle the solid free-face display.
    Solid(super::nx::solid::SolidTool),
    /// Bridge wizards + precamber (roadmap round 2; ribbon + palette
    /// only, the classic menu is frozen).
    Bridge(super::nx::bridge::BridgeTool),
    /// Storey / grid + floor/plane/hydrostatic loads + BOM (roadmap
    /// round 3; ribbon + palette only, classic menu frozen).
    Storey(super::nx::storey::StoreyTool),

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

    // ── Selection ──
    /// Select every visible node, member and plate.
    SelectAll,
    /// Polygon / by number / by property / by plane / by rule / invert.
    Select(super::nx::select::SelectTool),
    /// Snap, Zoom Window, Previous / Named View, Select Previous, crossing
    /// option (snap & views round).
    SnapView(super::nx::snapview::SvCmd),
    /// Batch Modify dialog for the current selection (batch-edit round).
    BatchModify,
    /// Model Checker dialog (quick-wins round; ribbon + palette only,
    /// the classic menu is frozen).
    ModelChecker,
    /// Stage slider, View Options for C.S., hover values, legend (results &
    /// construction-stage display round).
    Results(super::nx::results_view::RvCmd),
    /// Capture PNG / deformation animation (tail round H).
    Capture(super::nx::capture::CaptureTool),
    /// Calculation report / drawing atlas / rebar DXF (PP3; ribbon + palette
    /// only, the classic menu is frozen).
    Report(super::nx::report::ReportTool),

    // ── Boundary ──
    /// Quick-add a support at the primary selected node.
    AddSupport,
    /// Quick-add a nodal load at the primary selected node.
    AddNodeLoad,
    /// Quick-add a member load on the primary selected member.
    AddMemberLoad,

    // ── Tools ──
    /// Capture the viewport as a BMP image.
    Screenshot,
    /// Open / close the command palette itself.
    TogglePalette,
    /// About dialog: version / git hash / build date / registry
    /// counts (quick-wins round; ribbon + palette only, the classic
    /// menu is frozen).
    About,
    /// Manual update check (release D3; palette + About dialog).
    CheckUpdates,
    /// Toggle the AI assistant pane (AI round 1; ribbon + palette only,
    /// the classic menu is frozen).
    AiAssistant,
    /// Open the AI assistant pane on its settings section.
    AiSettings,
    /// Open the AI pane on the template library (AI round 3;
    /// ribbon + palette only, the classic menu is frozen).
    AiTemplates,
    /// Capture the window and attach it to the AI chat (AI round 3).
    AiScreenshot,
}

impl Command {
    /// Whether running this command changes (or replaces) the model — such
    /// commands are refused while a background job runs.  Commands that only
    /// *open* a tool dialog are not listed: the dialog opens, drawn disabled
    /// (see `ui::dock::DockableWindow::show_scrolled`).
    pub const fn edits_model(self) -> bool {
        matches!(
            self,
            Command::New
                | Command::LoadPreset(_)
                | Command::Open
                | Command::ClearProject
                | Command::Undo
                | Command::Redo
                | Command::DeleteSelection
                | Command::AddSupport
                | Command::AddNodeLoad
                | Command::AddMemberLoad
                | Command::ModelingMode
                | Command::Draw(_)
                | Command::ToggleCoordSystem
        )
    }

    /// The single registry — every command the palette and menus can run.
    pub const ALL: [Command; 339] = [
        // File
        Command::New,
        Command::LoadPreset(PresetModel::Portal),
        Command::LoadPreset(PresetModel::Inclined),
        Command::LoadPreset(PresetModel::Grid1x1),
        Command::LoadPreset(PresetModel::Grid3x3),
        Command::LoadPreset(PresetModel::Grid10x10),
        Command::LoadPreset(PresetModel::CompositeBridge),
        Command::LoadPreset(PresetModel::SeismicFrame),
        Command::LoadPreset(PresetModel::StoreyFrame),
        Command::LoadPreset(PresetModel::BuildingDesign),
        Command::LoadPreset(PresetModel::BridgeDesign),
        Command::LoadPreset(PresetModel::NonlinearDemo),
        Command::Open,
        Command::Save,
        Command::SaveAs,
        Command::ClearProject,
        Command::Exit,
        // Edit
        Command::Undo,
        Command::Redo,
        Command::DeleteSelection,
        Command::ClearSelection,
        // View
        Command::Fit,
        Command::ZoomSelection,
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
        Command::ToggleCornerTriad,
        Command::ToggleViewCube,
        Command::ToggleViewTabs,
        Command::TogglePerspective,
        Command::ViewOptions,
        Command::ToggleNodeLabels,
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
        Command::ResultMode(ResultViewMode::Model),
        Command::ResultMode(ResultViewMode::Deformed),
        Command::ResultMode(ResultViewMode::Displacement),
        Command::ResultMode(ResultViewMode::Reaction),
        Command::ResultMode(ResultViewMode::MemberEndForces),
        Command::ToggleTheme,
        Command::ToggleLanguage,
        Command::ToggleClassicChrome,
        Command::OpenTable(super::nx::panes::TableKind::Node),
        Command::ToggleElementLabels,
        Command::ToggleFullScreen,
        Command::ResetLayout,
        Command::RenderQuality,
        Command::ToggleDockDialogs,
        // Project / coordinate system
        Command::UnitSystem,
        Command::DefineUcs,
        Command::ToggleCoordSystem,
        // Node / Element
        Command::ModelTool(super::nx::p2::ModelOp::CreateNodes),
        Command::ModelTool(super::nx::p2::ModelOp::CreateElements),
        Command::ModelTool(super::nx::p2::ModelOp::TranslateNodes),
        Command::ModelTool(super::nx::p2::ModelOp::TranslateElements),
        Command::ModelTool(super::nx::p2::ModelOp::RotateNodes),
        Command::ModelTool(super::nx::p2::ModelOp::RotateElements),
        Command::ModelTool(super::nx::p2::ModelOp::MirrorNodes),
        Command::ModelTool(super::nx::p2::ModelOp::MirrorElements),
        Command::ModelTool(super::nx::p2::ModelOp::ScaleNodes),
        Command::ModelTool(super::nx::p2::ModelOp::DivideNodes),
        Command::ModelTool(super::nx::p2::ModelOp::DivideElements),
        Command::ModelTool(super::nx::p2::ModelOp::MergeNodes),
        Command::ModelTool(super::nx::p2::ModelOp::MergeElements),
        Command::ModelTool(super::nx::p2::ModelOp::IntersectElements),
        Command::ModelTool(super::nx::p2::ModelOp::RenumberNodes),
        Command::ModelTool(super::nx::p2::ModelOp::RenumberElements),
        Command::ModelTool(super::nx::p2::ModelOp::CompactNodes),
        Command::ModelTool(super::nx::p2::ModelOp::CompactElements),
        Command::ModelTool(super::nx::p2::ModelOp::RemoveDuplicates),
        Command::ModelTool(super::nx::p2::ModelOp::ChangeElementParams),
        Command::ModelTool(super::nx::p2::ModelOp::LinearArray),
        Command::ModelTool(super::nx::p2::ModelOp::PolarArray),
        Command::ModelTool(super::nx::p2::ModelOp::MirrorSelection),
        Command::ModelTool(super::nx::p2::ModelOp::TransformSelection),
        Command::ModelTool(super::nx::p2::ModelOp::SplitElementAt),
        Command::ModelTool(super::nx::p2::ModelOp::ExtendTrimElement),
        Command::Query,
        Command::ModelingMode,
        Command::Draw(super::draw::DrawTool::Node),
        Command::Draw(super::draw::DrawTool::Beam),
        Command::Draw(super::draw::DrawTool::Plate),
        // Properties
        Command::Properties(super::nx::p3::PropTool::Material),
        Command::Properties(super::nx::p3::PropTool::Section),
        Command::Properties(super::nx::p3::PropTool::TaperedGroup),
        Command::Properties(super::nx::p3::PropTool::Assign),
        Command::Boundary(super::nx::p4::BoundaryTool::PointSpring),
        Command::Boundary(super::nx::p4::BoundaryTool::GeneralSpring),
        Command::Boundary(super::nx::p4::BoundaryTool::ElasticLink),
        Command::Boundary(super::nx::p4::BoundaryTool::RigidLink),
        Command::Boundary(super::nx::p4::BoundaryTool::EndOffset),
        Command::Boundary(super::nx::p4::BoundaryTool::NodeAxes),
        Command::Boundary(super::nx::p4::BoundaryTool::Settlement),
        Command::Boundary(super::nx::p4::BoundaryTool::SurfaceSpring),
        Command::Boundary(super::nx::p4::BoundaryTool::SoilSpring),
        Command::Loads(super::nx::p5::LoadTool::SystemTemp),
        Command::Loads(super::nx::p5::LoadTool::ElementTemp),
        Command::Loads(super::nx::p5::LoadTool::Gradient),
        Command::Loads(super::nx::p5::LoadTool::SectionTemp),
        Command::Loads(super::nx::p5::LoadTool::Trapezoid),
        Command::Loads(super::nx::p5::LoadTool::LineBeam),
        Command::Loads(super::nx::p5::LoadTool::TypicalBeam),
        Command::Loads(super::nx::p5::LoadTool::Settlement),
        Command::Loads(super::nx::p5::LoadTool::NodalMass),
        Command::Loads(super::nx::p5::LoadTool::ComboType),
        Command::Dynamics(super::nx::p6::DynTool::StructureType),
        Command::Dynamics(super::nx::p6::DynTool::LoadsToMasses),
        Command::Dynamics(super::nx::p6::DynTool::SpectrumFunctions),
        Command::Dynamics(super::nx::p6::DynTool::RsCases),
        Command::Dynamics(super::nx::p6::DynTool::EigenControl),
        Command::Dynamics(super::nx::p6::DynTool::BucklingControl),
        Command::Dynamics(super::nx::p6::DynTool::PDeltaControl),
        Command::Moving(super::nx::p7::MovingTool::Code),
        Command::Moving(super::nx::p7::MovingTool::Lanes),
        Command::Moving(super::nx::p7::MovingTool::Vehicles),
        Command::Moving(super::nx::p7::MovingTool::Cases),
        Command::Moving(super::nx::p7::MovingTool::Control),
        Command::Moving(super::nx::p7::MovingTool::InfluenceLines),
        Command::Moving(super::nx::p7::MovingTool::Tracer),
        Command::Stage(super::nx::p8::StageTool::StructureGroup),
        Command::Stage(super::nx::p8::StageTool::BoundaryGroup),
        Command::Stage(super::nx::p8::StageTool::LoadGroup),
        Command::Stage(super::nx::p8::StageTool::Stages),
        Command::Stage(super::nx::p8::StageTool::Control),
        Command::Stage(super::nx::p8::StageTool::TdMaterial),
        Command::Stage(super::nx::p8::StageTool::TdLink),
        Command::Stage(super::nx::p8::StageTool::TendonProperty),
        Command::Stage(super::nx::p8::StageTool::TendonProfile),
        Command::Stage(super::nx::p8::StageTool::History),
        Command::Psc(super::nx::p9::PscTool::Parameters),
        Command::Psc(super::nx::p9::PscTool::Material),
        Command::Psc(super::nx::p9::PscTool::Rebar),
        Command::Psc(super::nx::p9::PscTool::Position),
        Command::Psc(super::nx::p9::PscTool::Combinations),
        Command::Psc(super::nx::p9::PscTool::Perform),
        Command::Steel(super::nx::steel::SteelTool::Parameters),
        Command::Steel(super::nx::steel::SteelTool::Material),
        Command::Steel(super::nx::steel::SteelTool::MemberParams),
        Command::Steel(super::nx::steel::SteelTool::Combinations),
        Command::Steel(super::nx::steel::SteelTool::Perform),
        Command::Concrete(super::nx::concrete::ConcreteTool::Parameters),
        Command::Concrete(super::nx::concrete::ConcreteTool::Material),
        Command::Concrete(super::nx::concrete::ConcreteTool::MemberParams),
        Command::Concrete(super::nx::concrete::ConcreteTool::Combinations),
        Command::Concrete(super::nx::concrete::ConcreteTool::Perform),
        Command::SteelIntl(super::nx::steel_intl::SteelIntlTool::Parameters),
        Command::SteelIntl(super::nx::steel_intl::SteelIntlTool::Material),
        Command::SteelIntl(super::nx::steel_intl::SteelIntlTool::MemberParams),
        Command::SteelIntl(super::nx::steel_intl::SteelIntlTool::Combinations),
        Command::SteelIntl(super::nx::steel_intl::SteelIntlTool::Perform),
        Command::Timber(super::nx::timber::TimberTool::Parameters),
        Command::Timber(super::nx::timber::TimberTool::Material),
        Command::Timber(super::nx::timber::TimberTool::MemberParams),
        Command::Timber(super::nx::timber::TimberTool::Combinations),
        Command::Timber(super::nx::timber::TimberTool::Perform),
        Command::Seismic(super::nx::seismic::SeismicTool::Parameters),
        Command::Seismic(super::nx::seismic::SeismicTool::MemberParams),
        Command::Seismic(super::nx::seismic::SeismicTool::Combinations),
        Command::Seismic(super::nx::seismic::SeismicTool::Perform),
        Command::Seismic(super::nx::seismic::SeismicTool::Isolation),
        Command::Composite(super::nx::composite::CompositeTool::Parameters),
        Command::Composite(super::nx::composite::CompositeTool::Sections),
        Command::Composite(super::nx::composite::CompositeTool::Members),
        Command::Composite(super::nx::composite::CompositeTool::Combinations),
        Command::Composite(super::nx::composite::CompositeTool::Perform),
        Command::Building(super::nx::building::BuildingTool::Parameters),
        Command::Building(super::nx::building::BuildingTool::Coefficients),
        Command::Building(super::nx::building::BuildingTool::SrcMembers),
        Command::Building(super::nx::building::BuildingTool::PlateWall),
        Command::Building(super::nx::building::BuildingTool::Perform),
        Command::BridgeDesign(super::nx::bridgedesign::BridgeDesignTool::Parameters),
        Command::BridgeDesign(super::nx::bridgedesign::BridgeDesignTool::Coefficients),
        Command::BridgeDesign(super::nx::bridgedesign::BridgeDesignTool::Fatigue),
        Command::BridgeDesign(super::nx::bridgedesign::BridgeDesignTool::Stiffeners),
        Command::BridgeDesign(super::nx::bridgedesign::BridgeDesignTool::CrackBearing),
        Command::BridgeDesign(super::nx::bridgedesign::BridgeDesignTool::Perform),
        Command::Connections(super::nx::connections::ConnTool::Parameters),
        Command::Connections(super::nx::connections::ConnTool::Definitions),
        Command::Connections(super::nx::connections::ConnTool::Combinations),
        Command::Connections(super::nx::connections::ConnTool::Perform),
        Command::Io(super::nx::io::IoTool::ImportMgt),
        Command::Io(super::nx::io::IoTool::ExportMgt),
        Command::Io(super::nx::io::IoTool::ImportDxf),
        Command::Io(super::nx::io::IoTool::ExportDxf),
        Command::Io(super::nx::io::IoTool::DxfUnderlay),
        Command::Io(super::nx::io::IoTool::ImportTable),
        Command::Io(super::nx::io::IoTool::ImportIfc),
        Command::Io(super::nx::io::IoTool::ExportIfc),
        Command::Io(super::nx::io::IoTool::ResultsCsv),
        Command::Io(super::nx::io::IoTool::DesignTables),
        Command::Io(super::nx::io::IoTool::ExcelReport),
        Command::Io(super::nx::io::IoTool::MctShell),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::TimeHistory),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::Pushover),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::Harmonic),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::AutoCombo),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::Lateral),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::VehicleLibrary),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::Nonlinear),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::FibreSection),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::SectionOptimize),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::Spectrum),
        Command::AnalysisRound(super::nx::analysis::AnalysisTool::Hysteresis),
        Command::Cable(super::nx::p10::CableTool::Elements),
        Command::Cable(super::nx::p10::CableTool::Pretension),
        Command::Cable(super::nx::p10::CableTool::Nonlinear),
        Command::Cable(super::nx::p10::CableTool::Ulf),
        Command::Cable(super::nx::p10::CableTool::StayedWizard),
        Command::Cable(super::nx::p10::CableTool::SuspensionWizard),
        Command::Cable(super::nx::p10::CableTool::Backward),
        Command::Cable(super::nx::p10::CableTool::Tuning),
        Command::General(super::nx::general::GenTool::Beam),
        Command::General(super::nx::general::GenTool::Column),
        Command::General(super::nx::general::GenTool::Arch),
        Command::General(super::nx::general::GenTool::Frame),
        Command::General(super::nx::general::GenTool::Truss),
        Command::General(super::nx::general::GenTool::Extrude),
        Command::General(super::nx::general::GenTool::ProjectNodes),
        Command::General(super::nx::general::GenTool::DivideUnequal),
        Command::General(super::nx::general::GenTool::CurveLine),
        Command::General(super::nx::general::GenTool::Plate),
        Command::General(super::nx::general::GenTool::Shell),
        Command::Plate(super::nx::plate::PlateTool::Properties),
        Command::Plate(super::nx::plate::PlateTool::Pressure),
        Command::Plate(super::nx::plate::PlateTool::Results),
        Command::Plate(super::nx::plate::PlateTool::FreeEdge),
        Command::Solid(super::nx::solid::SolidTool::Create),
        Command::Solid(super::nx::solid::SolidTool::AreaMesh),
        Command::Solid(super::nx::solid::SolidTool::FreeMesh),
        Command::Solid(super::nx::solid::SolidTool::Adaptive),
        Command::Solid(super::nx::solid::SolidTool::BoxMesh),
        Command::Solid(super::nx::solid::SolidTool::Extrude),
        Command::Solid(super::nx::solid::SolidTool::Pressure),
        Command::Solid(super::nx::solid::SolidTool::Properties),
        Command::Solid(super::nx::solid::SolidTool::Results),
        Command::Solid(super::nx::solid::SolidTool::Quality),
        Command::Solid(super::nx::solid::SolidTool::FreeFace),
        Command::Dynamics(super::nx::p6::DynTool::VibrationModes),
        Command::Dynamics(super::nx::p6::DynTool::BucklingModes),
        Command::OpenTable(super::nx::panes::TableKind::MaterialLib),
        Command::OpenTable(super::nx::panes::TableKind::SectionLib),
        // Workspace
        Command::SwitchModule(WorkModule::Model),
        Command::SwitchModule(WorkModule::Section),
        Command::SwitchModule(WorkModule::Load),
        Command::SwitchModule(WorkModule::Analysis),
        Command::SwitchModule(WorkModule::Results),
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
        // Selection
        Command::SelectAll,
        Command::Select(super::nx::select::SelectTool::Polygon),
        Command::Select(super::nx::select::SelectTool::ById),
        Command::Select(super::nx::select::SelectTool::ByProperty),
        Command::Select(super::nx::select::SelectTool::ByPlane),
        Command::Select(super::nx::select::SelectTool::ByRule),
        Command::Select(super::nx::select::SelectTool::Invert),
        Command::SnapView(super::nx::snapview::SvCmd::ToggleSnap),
        Command::SnapView(super::nx::snapview::SvCmd::SnapSettings),
        Command::SnapView(super::nx::snapview::SvCmd::ZoomWindow),
        Command::SnapView(super::nx::snapview::SvCmd::PreviousView),
        Command::SnapView(super::nx::snapview::SvCmd::NamedViews),
        Command::SnapView(super::nx::snapview::SvCmd::SelectPrevious),
        Command::SnapView(super::nx::snapview::SvCmd::ToggleCrossing),
        Command::BatchModify,
        Command::ModelChecker,
        Command::Results(super::nx::results_view::RvCmd::CsViewOptions),
        Command::Results(super::nx::results_view::RvCmd::Legend),
        Command::Results(super::nx::results_view::RvCmd::ToggleHover),
        Command::Results(super::nx::results_view::RvCmd::ToggleStageSlider),
        Command::Results(super::nx::results_view::RvCmd::StagePrev),
        Command::Results(super::nx::results_view::RvCmd::StageNext),
        Command::Results(super::nx::results_view::RvCmd::ToggleContourLines),
        Command::Results(super::nx::results_view::RvCmd::ToggleExtrema),
        Command::Results(super::nx::results_view::RvCmd::Probe),
        Command::Results(super::nx::results_view::RvCmd::SectionResultant),
        Command::Results(super::nx::results_view::RvCmd::EnvelopeSource),
        Command::Results(super::nx::results_view::RvCmd::ModelCompare),
        Command::Results(super::nx::results_view::RvCmd::ExternalCompare),
        Command::Results(super::nx::results_view::RvCmd::SanityCheck),
        Command::Capture(super::nx::capture::CaptureTool::Capture),
        Command::Capture(super::nx::capture::CaptureTool::Animation),
        Command::Capture(super::nx::capture::CaptureTool::InfluenceLinkage),
        Command::Report(super::nx::report::ReportTool::Report),
        Command::Report(super::nx::report::ReportTool::Atlas),
        Command::Report(super::nx::report::ReportTool::Rebar),
        Command::Bridge(super::nx::bridge::BridgeTool::PscBox),
        Command::Bridge(super::nx::bridge::BridgeTool::PscOption),
        Command::Bridge(super::nx::bridge::BridgeTool::CompositeOption),
        Command::Bridge(super::nx::bridge::BridgeTool::SteelComposite),
        Command::Bridge(super::nx::bridge::BridgeTool::GeneralCamberControl),
        Command::Bridge(super::nx::bridge::BridgeTool::GeneralCamberGraph),
        Command::Bridge(super::nx::bridge::BridgeTool::GeneralCamberTable),
        Command::Bridge(super::nx::bridge::BridgeTool::FcmCamberControl),
        Command::Bridge(super::nx::bridge::BridgeTool::FcmCamberGraph),
        Command::Bridge(super::nx::bridge::BridgeTool::FcmCamberTable),
        Command::Storey(super::nx::storey::StoreyTool::DefineGrid),
        Command::Storey(super::nx::storey::StoreyTool::Storeys),
        Command::Storey(super::nx::storey::StoreyTool::FloorLoadType),
        Command::Storey(super::nx::storey::StoreyTool::AssignFloorLoads),
        Command::Storey(super::nx::storey::StoreyTool::PlaneLoadType),
        Command::Storey(super::nx::storey::StoreyTool::AssignPlaneLoads),
        Command::Storey(super::nx::storey::StoreyTool::Hydrostatic),
        Command::Storey(super::nx::storey::StoreyTool::PressureLoadType),
        Command::Storey(super::nx::storey::StoreyTool::Bom),
        Command::Storey(super::nx::storey::StoreyTool::TempGroup),
        Command::Storey(super::nx::storey::StoreyTool::SettlementGroup),
        // Boundary
        Command::AddSupport,
        Command::AddNodeLoad,
        Command::AddMemberLoad,
        // Tools
        Command::Screenshot,
        Command::TogglePalette,
        Command::About,
        Command::CheckUpdates,
        Command::AiAssistant,
        Command::AiSettings,
        Command::AiTemplates,
        Command::AiScreenshot,
    ];

    /// Stable identifier (also searchable by the palette).
    pub fn id(&self) -> String {
        match self {
            Command::New => "file.new".into(),
            Command::LoadPreset(p) => format!("file.preset.{}", slug(p.name())),
            Command::Open => "file.open".into(),
            Command::Save => "file.save".into(),
            Command::SaveAs => "file.save_as".into(),
            Command::ClearProject => "file.clear".into(),
            Command::Exit => "file.exit".into(),
            Command::Undo => "edit.undo".into(),
            Command::Redo => "edit.redo".into(),
            Command::DeleteSelection => "edit.delete".into(),
            Command::ClearSelection => "edit.clear_selection".into(),
            Command::Fit => "view.fit".into(),
            Command::ZoomSelection => "view.zoom_selection".into(),
            Command::ResetView => "view.reset".into(),
            Command::StandardView(v) => format!("view.standard.{}", slug(v.label())),
            Command::ToggleGrid => "view.grid".into(),
            Command::ToggleGlobalAxes => "view.global_axes".into(),
            Command::ToggleCornerTriad => "view.corner_triad".into(),
            Command::ToggleViewCube => "view.view_cube".into(),
            Command::ToggleViewTabs => "view.view_tabs".into(),
            Command::TogglePerspective => "view.perspective".into(),
            Command::ViewOptions => "view.options".into(),
            Command::ToggleNodeLabels => "view.node_labels".into(),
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
            Command::ResultMode(m) => format!("results.mode.{}", slug(m.label())),
            Command::ToggleTheme => "view.theme".into(),
            Command::ToggleLanguage => "view.language".into(),
            Command::ToggleClassicChrome => "view.classic_chrome".into(),
            Command::OpenTable(kind) => format!("view.table.{}", slug(kind.label())),
            Command::ToggleElementLabels => "view.element_labels".into(),
            Command::ToggleFullScreen => "view.full_screen".into(),
            Command::ResetLayout => "view.reset_layout".into(),
            Command::RenderQuality => "view.render_quality".into(),
            Command::ToggleDockDialogs => "view.dock_dialogs".into(),
            Command::UnitSystem => "project.unit_system".into(),
            Command::DefineUcs => "project.define_ucs".into(),
            Command::ToggleCoordSystem => "project.gcs_ucs".into(),
            Command::ModelTool(op) => format!("node_element.{}", slug(op.label())),
            Command::Query => "query.query".into(),
            Command::ModelingMode => "modeling.mode".into(),
            Command::Draw(t) => t.slug().into(),
            Command::Properties(t) => format!("properties.{}", slug(t.label())),
            Command::Boundary(t) => format!("boundary.{}", slug(t.label())),
            Command::Loads(t) => format!("load.{}", slug(t.label())),
            Command::Dynamics(t) => format!("dynamics.{}", slug(t.label())),
            Command::Moving(t) => format!("moving.{}", slug(t.label())),
            Command::Stage(t) => format!("stage.{}", slug(t.label())),
            Command::Psc(t) => format!("psc_design.{}", slug(t.label())),
            Command::Steel(t) => format!("steel_design.{}", slug(t.label())),
            Command::Concrete(t) => format!("concrete_design.{}", slug(t.label())),
            Command::SteelIntl(t) => format!("steel_intl_design.{}", slug(t.label())),
            Command::Timber(t) => format!("timber_design.{}", slug(t.label())),
            Command::Seismic(t) => format!("seismic_design.{}", slug(t.label())),
            Command::Composite(t) => format!("composite_design.{}", slug(t.label())),
            Command::Building(t) => format!("building_design.{}", slug(t.label())),
            Command::BridgeDesign(t) => format!("bridge_design.{}", slug(t.label())),
            Command::Connections(t) => format!("connection_design.{}", slug(t.label())),
            Command::Io(t) => format!("io.{}", slug(t.label())),
            Command::AnalysisRound(t) => format!("analysis.{}", slug(t.label())),
            Command::Cable(t) => format!("cable.{}", slug(t.label())),
            Command::General(t) => format!("structure.{}", slug(t.label())),
            Command::Plate(t) => format!("plate.{}", slug(t.label())),
            Command::Solid(t) => format!("solid.{}", slug(t.label())),
            Command::Bridge(t) => format!("bridge.{}", slug(t.label())),
            Command::Storey(t) => format!("storey.{}", slug(t.label())),
            Command::SwitchModule(m) => format!("workspace.module.{}", slug(m.label())),
            Command::ToggleLeftPanel => "panel.left".into(),
            Command::ToggleRightPanel => "panel.right".into(),
            Command::ToggleBottomDock => "panel.bottom".into(),
            Command::RunAnalysis => "analysis.run".into(),
            Command::SolverBackend(b) => {
                format!("analysis.backend.{}", b.name().unwrap_or("auto"))
            }
            Command::SelectAll => "selection.all".into(),
            Command::Select(t) => format!("selection.{}", slug(t.label())),
            Command::SnapView(c) => c.slug().into(),
            Command::BatchModify => "selection.batch_modify".into(),
            Command::ModelChecker => "tools.model_checker".into(),
            Command::Results(c) => c.slug().into(),
            Command::Capture(t) => t.slug().into(),
            Command::Report(t) => t.slug().into(),
            Command::AddSupport => "boundary.support".into(),
            Command::AddNodeLoad => "boundary.node_load".into(),
            Command::AddMemberLoad => "boundary.member_load".into(),
            Command::Screenshot => "tools.screenshot".into(),
            Command::TogglePalette => "tools.palette".into(),
            Command::About => "tools.about".into(),
            Command::CheckUpdates => "tools.check_updates".into(),
            Command::AiAssistant => "tools.ai_assistant".into(),
            Command::AiSettings => "tools.ai_settings".into(),
            Command::AiTemplates => "tools.ai_templates".into(),
            Command::AiScreenshot => "tools.ai_screenshot".into(),
        }
    }

    /// Human-readable label shown by the palette and menus.
    /// Palette / menu label in the current UI language.
    pub fn label(&self) -> String {
        viewport_poc::i18n::trs(self.label_en())
    }

    /// English label (the string-table key).
    pub fn label_en(&self) -> String {
        match self {
            Command::New => "New Empty Model".into(),
            Command::LoadPreset(p) => {
                trf!("New: {}", "新建：{}", viewport_poc::i18n::trs(p.name()))
            }
            Command::Open => "Open Project\u{2026}".into(),
            Command::Save => "Save".into(),
            Command::SaveAs => "Save Project As\u{2026}".into(),
            Command::ClearProject => "Clear Project".into(),
            Command::Exit => "Exit".into(),
            Command::Undo => "Undo".into(),
            Command::Redo => "Redo".into(),
            Command::DeleteSelection => "Delete Selection".into(),
            Command::ClearSelection => "Clear Selection".into(),
            Command::Fit => "Fit / Zoom Extents".into(),
            Command::ZoomSelection => "Zoom to Selection".into(),
            Command::ResetView => "Reset View".into(),
            Command::StandardView(v) => trf!(
                "Standard View: {}",
                "标准视图：{}",
                viewport_poc::i18n::trs(v.label())
            ),
            Command::ToggleGrid => "Toggle Ground Grid".into(),
            Command::ToggleGlobalAxes => "Toggle Global Axes".into(),
            Command::ToggleCornerTriad => "Toggle Global Axes (Corner)".into(),
            Command::ToggleViewCube => "Toggle View Cube".into(),
            Command::ToggleViewTabs => "Toggle View Tabs".into(),
            Command::TogglePerspective => "Toggle Perspective Projection".into(),
            Command::ViewOptions => "View Options\u{2026}".into(),
            Command::ToggleNodeLabels => "Toggle Node Labels".into(),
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
            Command::ResultMode(m) => trf!(
                "Result View: {}",
                "结果视图：{}",
                viewport_poc::i18n::trs(m.label())
            ),
            Command::ToggleTheme => "Toggle Light / Dark Theme".into(),
            Command::ToggleLanguage => "Language: 中文 / English".into(),
            Command::ToggleClassicChrome => "Civil NX Ribbon / Classic Menu".into(),
            Command::OpenTable(kind) => {
                trf!("Open {}", "打开{}", viewport_poc::i18n::trs(kind.label()))
            }
            Command::ToggleElementLabels => "Element Numbering".into(),
            Command::ToggleFullScreen => "Full Screen".into(),
            Command::ResetLayout => "Reset Layout".into(),
            Command::RenderQuality => "Render Quality".into(),
            Command::ToggleDockDialogs => "Dock Dialogs".into(),
            Command::UnitSystem => "Unit System".into(),
            Command::DefineUcs => "Define UCS".into(),
            Command::ToggleCoordSystem => "GCS / UCS".into(),
            Command::ModelTool(op) => op.label().into(),
            Command::Query => "Query Nodes / Elements".into(),
            Command::ModelingMode => "Modeling / Selection Mode".into(),
            Command::Draw(t) => t.label().into(),
            Command::Properties(t) => t.label().into(),
            Command::Boundary(t) => t.label().into(),
            Command::Loads(t) => t.label().into(),
            Command::Dynamics(t) => t.label().into(),
            Command::Moving(t) => t.label().into(),
            Command::Stage(t) => t.label().into(),
            Command::Psc(t) => t.label().into(),
            Command::Steel(t) => t.label().into(),
            Command::Concrete(t) => t.label().into(),
            Command::SteelIntl(t) => t.label().into(),
            Command::Timber(t) => t.label().into(),
            Command::Seismic(t) => t.label().into(),
            Command::Composite(t) => t.label().into(),
            Command::Building(t) => t.label().into(),
            Command::BridgeDesign(t) => t.label().into(),
            Command::Connections(t) => t.label().into(),
            Command::Io(t) => t.label().into(),
            Command::AnalysisRound(t) => t.label().into(),
            Command::Cable(t) => t.label().into(),
            Command::General(t) => t.label().into(),
            Command::Plate(t) => t.label().into(),
            Command::Solid(t) => t.label().into(),
            Command::Bridge(t) => t.label().into(),
            Command::Storey(t) => t.label().into(),
            Command::SwitchModule(m) => trf!(
                "Switch to {} Module",
                "切换到{}模块",
                viewport_poc::i18n::trs(m.label())
            ),
            Command::ToggleLeftPanel => "Toggle Project Panel".into(),
            Command::ToggleRightPanel => "Toggle Right Panel".into(),
            Command::ToggleBottomDock => "Toggle Output Dock".into(),
            Command::RunAnalysis => "Run Analysis".into(),
            Command::SolverBackend(b) => trf!(
                "Solver Backend: {}",
                "求解器后端：{}",
                viewport_poc::i18n::trs(b.label())
            ),
            Command::SelectAll => "Select All Visible".into(),
            Command::Select(t) => t.label().into(),
            Command::SnapView(c) => c.label().into(),
            Command::BatchModify => "Batch Modify".into(),
            Command::ModelChecker => "Model Checker".into(),
            Command::Results(c) => c.label().into(),
            Command::Capture(t) => t.label().into(),
            Command::Report(t) => t.label().into(),
            Command::AddSupport => "Boundary: Add Support".into(),
            Command::AddNodeLoad => "Boundary: Add Nodal Load".into(),
            Command::AddMemberLoad => "Boundary: Add Member Load".into(),
            Command::Screenshot => "Viewport Screenshot".into(),
            Command::TogglePalette => "Command Palette".into(),
            Command::About => "About".into(),
            Command::CheckUpdates => "Check for Updates".into(),
            Command::AiAssistant => "AI Assistant".into(),
            Command::AiSettings => "AI Settings".into(),
            Command::AiTemplates => "AI Template Library".into(),
            Command::AiScreenshot => "AI Screenshot Attachment".into(),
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
            | Command::ClearProject
            | Command::Exit => CommandCategory::File,
            Command::Undo | Command::Redo | Command::DeleteSelection | Command::ClearSelection => {
                CommandCategory::Edit
            }
            Command::Fit
            | Command::ZoomSelection
            | Command::ResetView
            | Command::StandardView(_)
            | Command::ToggleGrid
            | Command::ToggleGlobalAxes
            | Command::ToggleCornerTriad
            | Command::ToggleViewCube
            | Command::ToggleViewTabs
            | Command::TogglePerspective
            | Command::ViewOptions
            | Command::ToggleNodeLabels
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
            | Command::ResultMode(_)
            | Command::ToggleTheme
            | Command::ToggleLanguage
            | Command::ToggleClassicChrome
            | Command::OpenTable(_)
            | Command::ToggleElementLabels
            | Command::ToggleFullScreen
            | Command::ResetLayout
            | Command::RenderQuality
            | Command::ToggleDockDialogs => CommandCategory::View,
            Command::UnitSystem
            | Command::DefineUcs
            | Command::ToggleCoordSystem
            | Command::ModelTool(_)
            | Command::Query
            | Command::ModelingMode
            | Command::Draw(_)
            | Command::Properties(_)
            | Command::Boundary(_)
            | Command::Loads(_)
            | Command::Dynamics(_)
            | Command::Moving(_)
            | Command::Stage(_)
            | Command::Psc(_)
            | Command::Steel(_)
            | Command::Concrete(_)
            | Command::SteelIntl(_)
            | Command::Timber(_)
            | Command::Seismic(_)
            | Command::Composite(_)
            | Command::Building(_)
            | Command::BridgeDesign(_)
            | Command::Connections(_)
            | Command::Io(_)
            | Command::AnalysisRound(_)
            | Command::Cable(_)
            | Command::General(_)
            | Command::Plate(_)
            | Command::Solid(_)
            | Command::Bridge(_)
            | Command::Storey(_) => CommandCategory::Edit,
            Command::SwitchModule(_) => CommandCategory::Workspace,
            Command::ToggleLeftPanel | Command::ToggleRightPanel | Command::ToggleBottomDock => {
                CommandCategory::Panel
            }
            Command::RunAnalysis | Command::SolverBackend(_) => CommandCategory::Analysis,
            Command::SelectAll | Command::Select(_) | Command::BatchModify => {
                CommandCategory::Selection
            }
            Command::ModelChecker => CommandCategory::Tools,
            Command::SnapView(
                super::nx::snapview::SvCmd::SelectPrevious
                | super::nx::snapview::SvCmd::ToggleCrossing,
            ) => CommandCategory::Selection,
            Command::SnapView(_) => CommandCategory::View,
            Command::Results(_) => CommandCategory::View,
            Command::Capture(_) => CommandCategory::View,
            Command::Report(_) => CommandCategory::View,
            Command::AddSupport | Command::AddNodeLoad | Command::AddMemberLoad => {
                CommandCategory::Boundary
            }
            Command::Screenshot
            | Command::TogglePalette
            | Command::About
            | Command::CheckUpdates
            | Command::AiAssistant
            | Command::AiSettings
            | Command::AiTemplates
            | Command::AiScreenshot => CommandCategory::Tools,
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
            Command::ZoomSelection => Some("Shift+F"),
            Command::ResetView => Some("R"),
            Command::StandardView(StandardView::Iso) => Some("1"),
            Command::StandardView(StandardView::Front) => Some("2"),
            Command::StandardView(StandardView::Top) => Some("3"),
            Command::StandardView(StandardView::Right) => Some("4"),
            Command::StandardView(StandardView::Back) => Some("5"),
            Command::StandardView(StandardView::Left) => Some("6"),
            Command::StandardView(StandardView::Bottom) => Some("7"),
            Command::SelectAll => Some("Ctrl+A"),
            Command::ModelingMode => Some("M"),
            Command::Draw(super::draw::DrawTool::Node) => Some("N"),
            Command::Draw(super::draw::DrawTool::Beam) => Some("B"),
            Command::Draw(super::draw::DrawTool::Plate) => Some("P"),
            Command::ModelTool(super::nx::p2::ModelOp::LinearArray) => Some("Ctrl+D"),
            Command::ModelTool(super::nx::p2::ModelOp::MirrorSelection) => Some("Shift+M"),
            Command::SnapView(super::nx::snapview::SvCmd::ToggleSnap) => Some("F9"),
            Command::SnapView(super::nx::snapview::SvCmd::ZoomWindow) => Some("Z"),
            Command::SnapView(super::nx::snapview::SvCmd::PreviousView) => Some("Shift+Z"),
            Command::Results(super::nx::results_view::RvCmd::StagePrev) => Some("\u{2190}"),
            Command::Results(super::nx::results_view::RvCmd::StageNext) => Some("\u{2192}"),
            Command::ToggleBottomDock => Some("Ctrl+M"),
            Command::ToggleRightPanel => Some("Ctrl+I"),
            Command::Screenshot => Some("Ctrl+Shift+S"),
            Command::TogglePalette => Some("Ctrl+Shift+P"),
            _ => None,
        }
    }
}

impl Command {
    /// The command with stable id `id`, if it still exists (recent /
    /// favourite lists persist ids across versions; unknown ids are
    /// skipped by the palette instead of breaking it).
    pub fn by_id(id: &str) -> Option<Command> {
        Command::ALL.iter().copied().find(|c| c.id() == id)
    }

    /// Chinese label regardless of the live UI language (pinyin search
    /// and the start page's favourite list use it in both languages).
    /// Composed labels (`New: …`) already carry Chinese through `trf!`
    /// when the UI is Chinese; in English the plain-label table covers
    /// the rest.
    pub fn label_zh(&self) -> String {
        if viewport_poc::i18n::is_zh() {
            return self.label();
        }
        let en = self.label_en();
        viewport_poc::i18n::zh(&en)
            .map(str::to_string)
            .unwrap_or(en)
    }

    /// Pinyin-initial string of the Chinese label (`运行分析` → `yxfx`),
    /// empty when the label has no known CJK character.
    pub fn pinyin_initials(&self) -> String {
        viewport_poc::pinyin::initials(&self.label_zh())
    }

    /// Workflow stage （建模/荷载/分析/设计/结果/工具） for palette grouping.
    pub const fn workflow_stage(&self) -> super::nx::registry::WorkflowStage {
        use super::nx::registry::WorkflowStage as W;
        match self {
            Command::Loads(_)
            | Command::Moving(_)
            | Command::AddNodeLoad
            | Command::AddMemberLoad => W::Loads,
            Command::Dynamics(_)
            | Command::AnalysisRound(_)
            | Command::RunAnalysis
            | Command::SolverBackend(_) => W::Analysis,
            Command::Psc(_)
            | Command::Steel(_)
            | Command::Concrete(_)
            | Command::SteelIntl(_)
            | Command::Timber(_)
            | Command::Seismic(_)
            | Command::Composite(_)
            | Command::Building(_)
            | Command::BridgeDesign(_)
            | Command::Connections(_) => W::Design,
            Command::ResultMode(_)
            | Command::Results(_)
            | Command::ToggleDeformed
            | Command::ToggleDiagrams
            | Command::Capture(_)
            | Command::Report(_) => W::Results,
            Command::UnitSystem
            | Command::DefineUcs
            | Command::ToggleCoordSystem
            | Command::ModelTool(_)
            | Command::Query
            | Command::ModelingMode
            | Command::Draw(_)
            | Command::Properties(_)
            | Command::Boundary(_)
            | Command::Stage(_)
            | Command::Cable(_)
            | Command::General(_)
            | Command::Plate(_)
            | Command::Solid(_)
            | Command::Bridge(_)
            | Command::Storey(_)
            | Command::SelectAll
            | Command::Select(_)
            | Command::BatchModify
            | Command::AddSupport
            | Command::DeleteSelection
            | Command::ClearSelection => W::Modeling,
            _ => W::Tools,
        }
    }
}

/// Rank the whole registry against `query` (best match first).
///
/// Matching runs over `label`, `category` and `id`; ties are broken by label
/// so the order is deterministic.  An empty query returns every command.
#[cfg_attr(not(test), allow(dead_code))]
pub fn search(query: &str) -> Vec<Command> {
    search_ranked(query, &[], &[])
}

/// [`search`] with the palette's personalisation (GUI round G1):
///
/// * **Pinyin-initial matching** — an all-letter query also matches the
///   pinyin initials of each command's Chinese label (`yxfx` → 运行分析，
///   `hzzh` → 荷载组合）, in either UI language.  Pinyin scores are
///   penalised so a direct label/id match always outranks a pinyin-only
///   match for the same query.
/// * **Favourites / recent** — with an empty query the list opens with
///   the favourite commands (star order), then the recently used ones
///   (newest first), then the rest of the registry; with a query,
///   favourites and recent commands get a small score bonus.  Unknown
///   persisted ids are skipped; every command still appears exactly once
///   for an empty query (320 reachable).
pub fn search_ranked(query: &str, favorites: &[String], recent: &[String]) -> Vec<Command> {
    let query = query.trim();
    if query.is_empty() {
        let mut out: Vec<Command> = Vec::with_capacity(Command::ALL.len());
        for id in favorites.iter().chain(recent.iter()) {
            if let Some(cmd) = Command::by_id(id)
                && !out.contains(&cmd)
            {
                out.push(cmd);
            }
        }
        for cmd in Command::ALL {
            if !out.contains(&cmd) {
                out.push(cmd);
            }
        }
        return out;
    }
    // Pinyin matching only for plain letter queries (ids contain dots /
    // underscores, Chinese queries match the label directly).
    let pinyin_query = query.chars().all(|c| c.is_ascii_alphabetic());
    let mut scored: Vec<(i32, Command)> = Command::ALL
        .iter()
        .filter_map(|&cmd| {
            let haystacks = [
                cmd.label(),
                cmd.label_zh(),
                // English label too: an English query finds the command
                // in the Chinese UI (and vice versa via label_zh).
                cmd.label_en(),
                cmd.category().label().to_string(),
                cmd.id(),
            ];
            let refs: [&str; 5] = [
                &haystacks[0],
                &haystacks[1],
                &haystacks[2],
                &haystacks[3],
                &haystacks[4],
            ];
            let direct = viewport_poc::commands::best_score(query, &refs);
            let pinyin = pinyin_query.then(|| {
                let initials = cmd.pinyin_initials();
                viewport_poc::commands::fuzzy_score(query, &initials).map(|s| s / 2 - 10)
            });
            let mut score = match (direct, pinyin.flatten()) {
                (Some(d), Some(p)) => d.max(p),
                (Some(d), None) => d,
                (None, Some(p)) => p,
                (None, None) => return None,
            };
            let id = cmd.id();
            if favorites.iter().any(|f| f == &id) {
                score += 3;
            } else if recent.iter().any(|r| r == &id) {
                score += 1;
            }
            Some((score, cmd))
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
        if cmd.edits_model() && self.edit_locked() {
            return Some(super::jobs::LOCK_REASON);
        }
        match cmd {
            Command::Undo => (!self.history.can_undo()).then_some("Nothing to undo"),
            Command::Redo => (!self.history.can_redo()).then_some("Nothing to redo"),
            Command::DeleteSelection | Command::ClearSelection => {
                self.selected.is_empty().then_some("Nothing is selected")
            }
            Command::BatchModify => {
                if self.project.model.is_none() {
                    Some("No model loaded")
                } else {
                    self.selected.is_empty().then_some("Nothing is selected")
                }
            }
            Command::ModelChecker => self.project.model.is_none().then_some("No model loaded"),
            Command::Bridge(t) if t.is_camber() => {
                self.project.model.is_none().then_some("No model loaded")
            }
            Command::SelectAll
            | Command::Select(_)
            | Command::UnitSystem
            | Command::DefineUcs
            | Command::ToggleCoordSystem
            | Command::ModelTool(_)
            | Command::Query
            | Command::ModelingMode
            | Command::Draw(_)
            | Command::Properties(_)
            | Command::Boundary(_)
            | Command::Loads(_)
            | Command::Dynamics(_)
            | Command::Moving(_) => self.project.model.is_none().then_some("No model loaded"),
            Command::General(t) if !t.is_wizard() => {
                self.project.model.is_none().then_some("No model loaded")
            }
            Command::Plate(_) | Command::Solid(_) => {
                self.project.model.is_none().then_some("No model loaded")
            }
            Command::Fit | Command::ResetView => self.scene.is_none().then_some("No model loaded"),
            Command::ZoomSelection => {
                if self.scene.is_none() {
                    Some("No model loaded")
                } else if self.selected.is_empty() {
                    Some("Nothing selected")
                } else {
                    None
                }
            }
            Command::SnapView(c) => self.sv_command_enabled(c).err(),
            Command::Results(c) => self.rv_command_enabled(c).err(),
            Command::RunAnalysis => {
                (!self.can_run_analysis()).then_some("Load a model with at least one node")
            }
            Command::RendererGpu | Command::ToggleShading | Command::ToggleMsaa => {
                (!gl_renderer::available()).then_some("GPU renderer unavailable")
            }
            Command::ShowAll => (!self.display.has_hidden()).then_some("Nothing is hidden"),
            Command::AddSupport | Command::AddNodeLoad => self
                .selected
                .primary()
                .node_id()
                .is_none()
                .then_some("Select a node first"),
            Command::AddMemberLoad => self
                .selected
                .primary()
                .member_id()
                .is_none()
                .then_some("Select a member first"),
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
            self.messages.push(AppMessage::warning(trf!(
                "{} \u{2014} unavailable: {}",
                "{} — 不可用：{}",
                viewport_poc::i18n::trs(cmd.label()),
                viewport_poc::i18n::tr(reason)
            )));
            return;
        }
        // GUI round G1: remember the command for the palette's 最近使用
        // section (the palette toggle itself and Exit are not recorded).
        if !matches!(cmd, Command::TogglePalette | Command::Exit)
            && self.nav.push_recent_command(&cmd.id())
        {
            #[cfg(not(test))]
            self.persist_settings();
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
            Command::ClearProject => self.request_clear(),
            Command::Exit => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
            // ── Edit ──
            Command::Undo => self.do_undo(),
            Command::Redo => self.do_redo(),
            Command::DeleteSelection => {
                self.delete_selection();
            }
            Command::ClearSelection => self.clear_selection(),
            // ── View ──
            Command::Fit => self.fit_view(),
            Command::ZoomSelection => self.zoom_to_selection(),
            Command::ResetView => self.camera.reset(),
            Command::StandardView(view) => self.set_standard_view(view),
            Command::ToggleGrid => self.display.show_grid = !self.display.show_grid,
            Command::ToggleGlobalAxes => {
                self.view_prefs.origin_axes = !self.view_prefs.origin_axes;
                self.apply_view_prefs();
                self.persist_settings();
            }
            Command::ToggleCornerTriad => {
                self.view_prefs.corner_triad = !self.view_prefs.corner_triad;
                self.persist_settings();
            }
            Command::ToggleViewCube => {
                self.view_prefs.view_cube = !self.view_prefs.view_cube;
                self.persist_settings();
            }
            Command::ToggleViewTabs => {
                self.view_prefs.view_tabs = !self.view_prefs.view_tabs;
                self.persist_settings();
            }
            Command::TogglePerspective => {
                self.view_prefs.perspective = !self.view_prefs.perspective;
                self.apply_view_prefs();
                self.persist_settings();
            }
            Command::ViewOptions => self.view_options_open = true,
            Command::ToggleNodeLabels => {
                self.display.show_node_labels = !self.display.show_node_labels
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
                    self.messages.push(AppMessage::error(tr(
                        "GPU renderer unavailable \u{2014} see Messages",
                    )));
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
            Command::ResultMode(mode) => self.display.mode = mode,
            Command::ToggleTheme => self.dark_mode = !self.dark_mode,
            Command::ToggleLanguage => {
                let next = viewport_poc::i18n::lang().other();
                viewport_poc::i18n::set_lang(next);
                self.language_setting = Some(next.code().to_string());
                self.persist_settings();
                ctx.request_repaint();
            }
            Command::ToggleClassicChrome => self.classic_chrome = !self.classic_chrome,
            Command::OpenTable(kind) => self.open_table(kind),
            Command::ToggleElementLabels => {
                self.display.show_element_labels = !self.display.show_element_labels
            }
            Command::ResetLayout => {
                self.dock.reset();
                self.left_panel_collapsed = false;
                self.inspector_collapsed = false;
                self.bottom_dock_collapsed = false;
            }
            Command::ToggleDockDialogs => self.dock.dock_dialogs = !self.dock.dock_dialogs,
            Command::RenderQuality => self.render_quality_open = true,
            Command::ToggleFullScreen => {
                let full = ctx.input(|i| i.viewport().fullscreen.unwrap_or(false));
                ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(!full));
            }
            Command::UnitSystem => self.open_unit_dialog(),
            Command::DefineUcs => self.open_ucs_dialog(),
            Command::ToggleCoordSystem => self.toggle_coord_system(),
            Command::ModelTool(op) => self.open_model_op(op),
            Command::Query => self.p2.query_open = true,
            Command::ModelingMode => self.toggle_modeling(),
            Command::Draw(tool) => self.start_draw(tool),
            Command::Properties(t) => self.open_prop_tool(t),
            Command::Boundary(t) => self.open_boundary_tool(t),
            Command::Loads(t) => self.open_load_tool(t),
            Command::Dynamics(t) => self.open_dyn_tool(t),
            Command::Moving(t) => self.open_moving_tool(t),
            Command::Stage(t) => self.open_stage_tool(t),
            Command::Psc(t) => self.open_psc_tool(t),
            Command::Steel(t) => self.open_steel_tool(t),
            Command::Concrete(t) => self.open_concrete_tool(t),
            Command::SteelIntl(t) => self.open_steel_intl_tool(t),
            Command::Timber(t) => self.open_timber_tool(t),
            Command::Seismic(t) => self.open_seismic_tool(t),
            Command::Composite(t) => self.open_composite_tool(t),
            Command::Building(t) => self.open_building_tool(t),
            Command::BridgeDesign(t) => self.open_bridge_design_tool(t),
            Command::Connections(t) => self.open_connection_tool(t),
            Command::Io(t) => self.open_io_tool(t),
            Command::AnalysisRound(t) => self.open_analysis_tool(t),
            Command::Cable(t) => self.open_cable_tool(t),
            Command::General(t) => self.open_general_tool(t),
            Command::Plate(t) => self.open_plate_tool(t),
            Command::Solid(t) => self.open_solid_tool(t),
            Command::Bridge(t) => self.open_bridge_tool(t),
            Command::Storey(t) => self.open_storey_tool(t),
            // ── Workspace ──
            Command::SwitchModule(module) => self.module = module,
            // ── Panel ──
            Command::ToggleLeftPanel => self.left_panel_collapsed = !self.left_panel_collapsed,
            Command::ToggleRightPanel => self.inspector_collapsed = !self.inspector_collapsed,
            Command::ToggleBottomDock => self.bottom_dock_collapsed = !self.bottom_dock_collapsed,
            // ── Analysis ──
            // GUI optimisation round: the solve runs on a worker thread.
            Command::RunAnalysis => {
                self.start_job(super::jobs::JobKind::Analysis);
            }
            Command::SolverBackend(backend) => self.project.set_solver_backend(backend),
            // ── Selection ──
            Command::SelectAll => self.select_all_visible(),
            Command::Select(t) => self.open_select_tool(t),
            Command::SnapView(c) => self.execute_sv(c),
            Command::BatchModify => self.open_batch_dialog(),
            Command::ModelChecker => self.open_model_checker(),
            Command::Results(c) => self.execute_rv(c),
            Command::Capture(t) => self.open_capture_tool(t),
            Command::Report(t) => self.open_report_tool(t),
            // ── Boundary ──
            Command::AddSupport => self.open_support_popup(ctx),
            Command::AddNodeLoad => self.open_nodal_load_popup(ctx),
            Command::AddMemberLoad => self.open_member_load_popup(ctx),
            // ── Tools ──
            Command::Screenshot => super::screenshot::request(ctx),
            Command::TogglePalette => super::palette::toggle(self),
            Command::About => self.open_about(),
            Command::CheckUpdates => self.check_updates_now(ctx),
            Command::AiAssistant => self.toggle_ai_panel(),
            Command::AiSettings => self.open_ai_settings(),
            Command::AiTemplates => self.open_ai_templates(),
            Command::AiScreenshot => self.ai_request_screenshot(ctx),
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
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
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
        const CATEGORIES: [CommandCategory; 9] = [
            CommandCategory::File,
            CommandCategory::Edit,
            CommandCategory::View,
            CommandCategory::Workspace,
            CommandCategory::Panel,
            CommandCategory::Analysis,
            CommandCategory::Selection,
            CommandCategory::Boundary,
            CommandCategory::Tools,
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

    /// GUI round G1: pinyin-initial search finds Chinese commands in
    /// either UI language, and a direct label match outranks pinyin-only.
    #[test]
    fn search_matches_pinyin_initials() {
        assert_eq!(Command::RunAnalysis.pinyin_initials(), "yxfx");
        assert_eq!(search("yxfx")[0], Command::RunAnalysis);
        assert!(
            search("xjk").contains(&Command::New),
            "新建空模型 by initials"
        );
        assert!(
            search("mlmb").contains(&Command::TogglePalette),
            "命令面板 by initials"
        );
        // Direct English label match still wins over pinyin-only matches.
        assert_eq!(search("undo")[0], Command::Undo);
        assert_eq!(search("tog")[0].label(), "Toggle Cut-Face Cap");
    }

    /// GUI round G1: empty query opens with favourites then recent, every
    /// command exactly once (320 reachable); unknown ids are skipped.
    #[test]
    fn search_ranked_puts_favorites_then_recent_first() {
        let favorites = vec!["tools.palette".to_string(), "no.such.command".into()];
        let recent = vec!["analysis.run".to_string(), "tools.palette".into()];
        let out = search_ranked("", &favorites, &recent);
        assert_eq!(out.len(), 339);
        assert_eq!(out[0], Command::TogglePalette);
        assert_eq!(out[1], Command::RunAnalysis);
        let mut ids: Vec<String> = out.iter().map(|c| c.id()).collect();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), 339, "no duplicates, none dropped");
        // With a query, a favourite gets a bonus but matching still rules.
        let out = search_ranked("yxfx", &["analysis.run".to_string()], &[]);
        assert_eq!(out[0], Command::RunAnalysis);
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

    /// G3: Zoom to Selection (Shift+F) frames the selection, and is
    /// disabled with no selection.
    #[test]
    fn dispatch_zoom_selection_frames_and_disables() {
        let (mut app, a, _mid) = beam_app();
        let ctx = egui::Context::default();
        // No selection: disabled with a reason.
        assert!(!app.command_is_enabled(Command::ZoomSelection));
        assert_eq!(
            app.command_disabled_reason(Command::ZoomSelection),
            Some("Nothing selected")
        );
        // Select one node, move the camera away, zoom to it.
        app.select_only(SelectionState::Node(a));
        assert!(app.command_is_enabled(Command::ZoomSelection));
        app.camera.distance = 99.0;
        app.camera.target = [50.0, 50.0, 50.0];
        app.execute_command(Command::ZoomSelection, &ctx);
        assert_ne!(app.camera.distance, 99.0);
        let scene = app.scene.as_ref().unwrap();
        let i = scene.node_ids.iter().position(|n| *n == a).unwrap();
        let p = scene.node_positions[i];
        for k in 0..3 {
            assert!(
                (app.camera.target[k] - p[k]).abs() < 1.0,
                "target {:?} vs node {p:?}",
                app.camera.target
            );
        }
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
    fn dispatch_add_support_popup_requires_a_node_selection() {
        let (mut app, a, _mid) = beam_app();
        let ctx = egui::Context::default();
        // Disabled without a node selection — refused.
        assert!(!app.command_is_enabled(Command::AddSupport));
        app.execute_command(Command::AddSupport, &ctx);
        assert!(app.boundary_popup.is_none());
        assert!(last_message(&app).contains("Select a node first"));
        // With a node selected the popup opens (same path as the ribbon).
        app.select_only(SelectionState::Node(a));
        assert!(app.command_is_enabled(Command::AddSupport));
        app.execute_command(Command::AddSupport, &ctx);
        assert!(matches!(
            app.boundary_popup,
            Some(crate::BoundaryPopup::Support { .. })
        ));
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
        crate::ui::jobs::finish(&mut app);
        assert!(last_message(&app).contains("Analysis failed"));
        // Add a fixed base through the shared quick path, then solve.
        let node = app.project.model.as_ref().unwrap().nodes()[0].id;
        app.select_only(SelectionState::Node(node));
        app.apply_support_quick(node, viewport_poc::edit_model::SupportSpec::fixed())
            .unwrap();
        app.execute_command(Command::RunAnalysis, &ctx);
        crate::ui::jobs::finish(&mut app);
        assert!(last_message(&app).contains("Analysis complete"));
        assert!(app.analysis_result().is_some());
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
}
