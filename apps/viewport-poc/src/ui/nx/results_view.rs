//! Results & construction-stage display round (2026-12):
//!
//! * **stage slider** at the bottom of the viewport: steps through the
//!   analysed construction-stage steps (or the defined stages before the
//!   analysis), drives the same `stage_display` as the Construction Stage
//!   dialog's step click (bit-identical, never re-solves), and shows the
//!   members of the shown stage — inactive ones greyed / as wireframe /
//!   hidden per **View Options for C.S.**;
//! * **View Options for C.S.** dialog (Civil NX View tab): inactive-element
//!   display, unactivated groups, newly-activated highlight, displayed result
//!   (stage total / increment / final stage); saved in the project file;
//! * **hover values**: the value under the cursor for the current result
//!   display (node displacements / reactions, member section forces at the
//!   hovered station, plate contour value), same 12 px node > member > plate
//!   pick priority as selection, computed only when the pointer / view /
//!   result changes;
//! * **legend** editing per result mode (lock / manual range, divisions,
//!   symmetric, out-of-range colour; PP1: vertical on the right by
//!   default, horizontal optional, length / offsets editable, vertical
//!   legends stacked), saved in the project file;
//! * **PP1 post-processing visualisation**: contour lines + extrema
//!   markers on plate / solid contours, a probe (beam-axis / polyline
//!   sampling with curve + CSV), and the section-cut resultant
//!   (N / V / M integration + along-cut distribution curve).  Core logic
//!   in `viewport_poc::post_viz`; approximations labelled partial.
//!
//! The logic is GUI-free in `structural_model::result_view` and
//! `viewport_poc::hover` (unit-tested); this module is the egui side.
//!
//! Status: Civil NX's *View Options for C.S.* dialog content is not
//! documented in the sources we have, so the option set and the defaults
//! (grey inactive, show unactivated, highlight new, stage total) are GUI
//! choices — **partial**.

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use structural_analysis::{ShellComponent, SolidComponent};
use viewport_poc::app_state::{ActiveResult, AnalysisStatus, AppMessage};
use viewport_poc::display::{
    ResultViewMode, shell_component_label, shell_component_quantity, solid_component_label,
    solid_component_quantity,
};
use viewport_poc::hover::{self, HoverValue};
use viewport_poc::i18n::{tr, trs};
use viewport_poc::post_viz::{self, BeamComponent};
use viewport_poc::result_view::{
    self as rv, CsViewOptions, InactiveStyle, LegendOrientation, LegendSettings, OutOfRange,
    PostVizSettings, StageResultSource, TimelineEntry,
};
use viewport_poc::selection::SelectionState;
use viewport_poc::trf;
use viewport_poc::units::Quantity;

use super::super::theme;
use super::p2::{fmt_num, unit_drag};

/// Commands of this round (ribbon, menus, palette).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RvCmd {
    /// View Options for C.S. dialog.
    CsViewOptions,
    /// Legend settings dialog.
    Legend,
    /// Hover values on / off.
    ToggleHover,
    /// Stage slider on / off.
    ToggleStageSlider,
    /// Previous / next construction-stage step (← / → over the viewport).
    StagePrev,
    StageNext,
    /// Contour lines on plate / solid contours on / off (PP1).
    ToggleContourLines,
    /// Extrema markers on the displayed contour on / off (PP1).
    ToggleExtrema,
    /// Probe dialog: along-beam / along-polyline sampling (PP1).
    Probe,
    /// Section-cut resultant dialog (PP1).
    SectionResultant,
    /// Envelope governing-source dialog (PP2a).
    EnvelopeSource,
    /// Dual-model comparison dialog (PP4a).
    ModelCompare,
    /// External result comparison dialog (PP4b).
    ExternalCompare,
    /// Result sanity checks dialog (PP4b).
    SanityCheck,
}

impl RvCmd {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [RvCmd; 14] = [
        RvCmd::CsViewOptions,
        RvCmd::Legend,
        RvCmd::ToggleHover,
        RvCmd::ToggleStageSlider,
        RvCmd::StagePrev,
        RvCmd::StageNext,
        RvCmd::ToggleContourLines,
        RvCmd::ToggleExtrema,
        RvCmd::Probe,
        RvCmd::SectionResultant,
        RvCmd::EnvelopeSource,
        RvCmd::ModelCompare,
        RvCmd::ExternalCompare,
        RvCmd::SanityCheck,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            RvCmd::CsViewOptions => "View Options for C.S.",
            RvCmd::Legend => "Legend",
            RvCmd::ToggleHover => "Hover Values",
            RvCmd::ToggleStageSlider => "Stage Slider",
            RvCmd::StagePrev => "Previous Stage Step",
            RvCmd::StageNext => "Next Stage Step",
            RvCmd::ToggleContourLines => "Contour Lines",
            RvCmd::ToggleExtrema => "Extrema Markers",
            RvCmd::Probe => "Probe (Along-Line Sampling)",
            RvCmd::SectionResultant => "Section Cut Resultant",
            RvCmd::EnvelopeSource => "Envelope Governing Source",
            RvCmd::ModelCompare => "Dual-Model Comparison",
            RvCmd::ExternalCompare => "External Result Comparison",
            RvCmd::SanityCheck => "Result Sanity Checks",
        }
    }

    pub const fn slug(self) -> &'static str {
        match self {
            RvCmd::CsViewOptions => "results.cs_view_options",
            RvCmd::Legend => "results.legend",
            RvCmd::ToggleHover => "results.hover_values",
            RvCmd::ToggleStageSlider => "results.stage_slider",
            RvCmd::StagePrev => "results.stage_prev",
            RvCmd::StageNext => "results.stage_next",
            RvCmd::ToggleContourLines => "results.contour_lines",
            RvCmd::ToggleExtrema => "results.extrema_markers",
            RvCmd::Probe => "results.probe",
            RvCmd::SectionResultant => "results.section_resultant",
            RvCmd::EnvelopeSource => "results.envelope_source",
            RvCmd::ModelCompare => "results.model_compare",
            RvCmd::ExternalCompare => "results.external_compare",
            RvCmd::SanityCheck => "results.sanity_check",
        }
    }
}

/// Cached hover evaluation (recomputed only when its key changes).
#[derive(Debug, Clone, PartialEq)]
struct HoverCache {
    key: HoverKey,
    value: Option<HoverValue>,
    /// Picked entity (G3 hover highlight + model-info tooltip).
    target: SelectionState,
}

#[derive(Debug, Clone, PartialEq)]
struct HoverKey {
    pos: [f32; 2],
    size: [f32; 2],
    camera: [f64; 8],
    result_gen: u64,
    scene_gen: u64,
    mode: u64,
}

/// Probe sampling source (PP1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ProbeSource {
    /// Section forces along the selected member axis.
    #[default]
    Beam,
    /// Contour-field values along an arbitrary polyline.
    Polyline,
}

impl ProbeSource {
    pub const ALL: [ProbeSource; 2] = [ProbeSource::Beam, ProbeSource::Polyline];
    pub fn label(self) -> &'static str {
        match self {
            ProbeSource::Beam => "Along selected member",
            ProbeSource::Polyline => "Along polyline (contour field)",
        }
    }
}

/// PP4a: a loaded + solved reference model (memory only; never part
/// of the project / history / undo stack).
pub struct CompareSession {
    pub path: std::path::PathBuf,
    pub model: viewport_poc::edit_model::EditModel,
    pub analysis: viewport_poc::app_state::AnalysisResult,
}

impl std::fmt::Debug for CompareSession {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "CompareSession({})", self.path.display())
    }
}

/// PP4a diff-cloud field source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompareFieldKind {
    Node(viewport_poc::model_compare::DiffField),
    /// Plate nodal-averaged component (index into `PLATE_COMPONENTS`).
    Plate(usize),
    /// Solid nodal-averaged component (index into `SolidComponent::ALL`).
    Solid(usize),
    /// Governing member end-force difference (coloured segments).
    MemberForce,
}

/// PP4a cached comparison (recomputed only when its key changes).
#[derive(Debug)]
pub struct CompareCache {
    pub key: u64,
    pub cur_label: String,
    pub ref_label: String,
    pub report: viewport_poc::model_compare::DiffReport,
    /// Nodal diff field in current node order (empty for MemberForce).
    pub field_values: Vec<f64>,
    /// Per-member governing diff (MemberForce overlay).
    pub member_values: Vec<Option<f64>>,
    pub field_title: String,
}

/// State of this round.
#[derive(Debug)]
pub struct ResultsViewUi {
    pub cs_dialog: bool,
    /// Legend dialog: open + key being edited (`None` = current mode).
    pub legend_dialog: bool,
    pub legend_key: Option<String>,
    /// Key of the stage display sets last applied to the scene.
    stage_key: Option<u64>,
    hover: Option<HoverCache>,
    /// Number of hover evaluations (diagnostics / tests).
    pub hover_evals: u64,
    /// Debug screenshot hook: hover this model point instead of the pointer.
    pub demo_hover: Option<[f64; 3]>,
    /// PP1 probe dialog open.
    pub probe_dialog: bool,
    /// PP1 section-cut resultant dialog open.
    pub section_dialog: bool,
    /// PP2a envelope governing-source dialog open.
    pub envelope_dialog: bool,
    /// Envelope combination shown in the governing dialog
    /// (`None` = follow the active result / first envelope).
    pub env_combo: Option<u32>,
    /// Show the min side of an interval envelope combination.
    pub env_side_min: bool,
    pub probe_source: ProbeSource,
    pub probe_component: BeamComponent,
    /// Polyline points as editable text (`x,y,z; x,y,z; …`, model units).
    pub probe_points_text: String,
    /// Current probe path drawn in the viewport while the dialog is open.
    pub probe_path: Vec<[f64; 3]>,
    /// PP4a dual-model comparison dialog open.
    pub compare_dialog: bool,
    /// Reference path text field (`None` = refill from settings).
    pub compare_path_text: Option<String>,
    /// Loaded + solved reference model (memory only).
    pub compare: Option<CompareSession>,
    /// Reference model waiting for the compare job slot.
    pub compare_pending: Option<(std::path::PathBuf, viewport_poc::edit_model::EditModel)>,
    /// Bumped when a session is installed (cache key ingredient).
    pub compare_session_gen: u64,
    /// Chosen current / reference results (`None` = auto-match).
    pub compare_cur: Option<(viewport_poc::model_compare::DiffKind, u32)>,
    pub compare_ref: Option<(viewport_poc::model_compare::DiffKind, u32)>,
    pub compare_field: CompareFieldKind,
    /// Relative % (true) or absolute SI difference (false).
    pub compare_percent: bool,
    /// Show the diff cloud / member segments in the viewport.
    pub compare_cloud: bool,
    pub compare_cache: Option<CompareCache>,
    /// B1a soil-pressure cloud switch + cached nodal values
    /// (scene order, NaN = no face spring at the node).
    pub soil_cloud: bool,
    pub soil_cache: Option<(u64, Vec<f64>)>,
    pub soil_gen: u64,
    /// PP4b external-comparison dialog open.
    pub external_dialog: bool,
    pub external_path_text: String,
    pub external_table: Option<viewport_poc::external_compare::GenericTable>,
    pub external_mapping: Option<viewport_poc::external_compare::ColumnMapping>,
    pub external_report: Option<viewport_poc::external_compare::ExternalReport>,
    pub external_name: String,
    pub external_error: Option<String>,
    /// PP4b sanity dialog open + cache (key, report).
    pub sanity_dialog: bool,
    pub sanity_cache: Option<(u64, viewport_poc::sanity::SanityReport)>,
}

impl Default for ResultsViewUi {
    fn default() -> Self {
        Self {
            cs_dialog: false,
            legend_dialog: false,
            legend_key: None,
            stage_key: None,
            hover: None,
            hover_evals: 0,
            demo_hover: None,
            probe_dialog: false,
            section_dialog: false,
            envelope_dialog: false,
            env_combo: None,
            env_side_min: false,
            probe_source: ProbeSource::Beam,
            probe_component: BeamComponent::Mz,
            probe_points_text: String::new(),
            probe_path: Vec::new(),
            compare_dialog: false,
            compare_path_text: None,
            compare: None,
            compare_pending: None,
            compare_session_gen: 0,
            compare_cur: None,
            compare_ref: None,
            compare_field: CompareFieldKind::Node(
                viewport_poc::model_compare::DiffField::DisplacementMag,
            ),
            compare_percent: true,
            compare_cloud: false,
            compare_cache: None,
            soil_cloud: false,
            soil_cache: None,
            soil_gen: 0,
            external_dialog: false,
            external_path_text: String::new(),
            external_table: None,
            external_mapping: None,
            external_report: None,
            external_name: String::new(),
            external_error: None,
            sanity_dialog: false,
            sanity_cache: None,
        }
    }
}

impl ResultsViewUi {
    pub fn any_dialog_open(&self) -> bool {
        self.cs_dialog
            || self.legend_dialog
            || self.probe_dialog
            || self.section_dialog
            || self.envelope_dialog
            || self.compare_dialog
            || self.external_dialog
            || self.sanity_dialog
    }

    pub fn close_dialogs(&mut self) {
        self.cs_dialog = false;
        self.legend_dialog = false;
        self.probe_dialog = false;
        self.section_dialog = false;
        self.envelope_dialog = false;
        self.compare_dialog = false;
        self.external_dialog = false;
        self.sanity_dialog = false;
    }
}

/// Legend key of a plate contour component.
pub fn plate_key(c: ShellComponent) -> String {
    rv::plate_legend_key(shell_component_label(c))
}

/// Legend key of a solid contour component (`solid:{label}`).
pub fn solid_key(c: SolidComponent) -> String {
    format!("solid:{}", solid_component_label(c))
}

/// Plate components offered in the legend dialog.
const PLATE_COMPONENTS: [ShellComponent; 10] = [
    ShellComponent::Nx,
    ShellComponent::Ny,
    ShellComponent::Nxy,
    ShellComponent::Mx,
    ShellComponent::My,
    ShellComponent::Mxy,
    ShellComponent::Qx,
    ShellComponent::Qy,
    ShellComponent::VonMisesTop,
    ShellComponent::VonMisesBottom,
];

/// Height of the stage strip at the viewport bottom.
pub const STRIP_H: f32 = 30.0;

impl ViewportApp {
    /// Legend settings of a result-mode key (project file, default = auto).
    /// PP4a: the diff-cloud key has a per-key default — vertical on the
    /// right (the PP1 default), symmetric ± range, magenta out-of-range.
    pub(crate) fn legend_for(&self, key: &str) -> LegendSettings {
        if key == viewport_poc::model_compare::COMPARE_LEGEND_KEY
            && !self.snapview.named.legends.contains_key(key)
        {
            return LegendSettings {
                symmetric: true,
                out_of_range: OutOfRange::Magenta,
                ..Default::default()
            };
        }
        self.snapview.named.legend(key)
    }

    pub(crate) fn cs_view_options(&self) -> CsViewOptions {
        self.snapview.named.cs
    }

    fn stage_results_current(&self) -> Option<&viewport_poc::stage::StageResults> {
        (self.project.analysis_status() == AnalysisStatus::Current)
            .then(|| {
                self.project
                    .analysis
                    .as_ref()
                    .and_then(|a| a.stages.as_ref())
            })
            .flatten()
    }

    /// Slider positions (empty when the model has no construction stages).
    pub(crate) fn stage_timeline(&self) -> Vec<TimelineEntry> {
        let Some(m) = self.project.model.as_ref() else {
            return Vec::new();
        };
        let cs = m.construction();
        if cs.stages.is_empty() {
            return Vec::new();
        }
        rv::timeline(cs, self.stage_results_current())
    }

    /// Construction stage shown in the viewport: the stage of the displayed
    /// stage-step result, otherwise the stage picked in the dialog / slider.
    pub(crate) fn shown_stage(&self) -> Option<usize> {
        let n = self.project.model.as_ref()?.construction().stages.len();
        let s = if self.project.active_result_kind() == ActiveResult::Stage {
            self.stage_results_current()
                .and_then(|r| {
                    r.result
                        .steps
                        .get(self.project.active_result_id().0 as usize)
                })
                .map(|s| s.stage)
                .or(self.p8.show_stage)
        } else {
            self.p8.show_stage
        };
        s.filter(|s| *s < n)
    }

    /// Current slider index in `tl`, if a stage is shown.
    pub(crate) fn stage_slider_pos(&self, tl: &[TimelineEntry]) -> Option<usize> {
        if self.project.active_result_kind() == ActiveResult::Stage {
            let id = self.project.active_result_id().0 as usize;
            if let Some(i) = tl.iter().position(|e| e.result_step == Some(id)) {
                return Some(i);
            }
        }
        let si = self.p8.show_stage?;
        tl.iter().position(|e| e.stage == si)
    }

    /// Move the slider to `idx`: show its stage and, with current results,
    /// its step result (same path as the dialog's step click for the stage
    /// total).  Display only — no solve, no model edit.
    pub(crate) fn stage_go(&mut self, idx: usize) {
        let tl = self.stage_timeline();
        let Some(e) = tl.get(idx.min(tl.len().saturating_sub(1))).cloned() else {
            return;
        };
        self.p8.show_stage = Some(e.stage);
        if let Some(rs) = e.result_step {
            let src = self.cs_view_options().result_source;
            self.project.set_stage_step(rs as u32, src);
        }
        self.sync_stage_display();
    }

    /// Step the slider by `delta` (arrow keys / ◀ ▶).
    pub(crate) fn stage_step(&mut self, delta: i64) {
        let tl = self.stage_timeline();
        if tl.is_empty() {
            return;
        }
        let i = match self.stage_slider_pos(&tl) {
            Some(i) => rv::step_index(tl.len(), i, delta),
            None if delta < 0 => tl.len() - 1,
            None => 0,
        };
        self.stage_go(i);
    }

    /// Leave the stage view (full model again).
    pub(crate) fn stage_exit(&mut self) {
        self.p8.show_stage = None;
        if self.project.active_result_kind() == ActiveResult::Stage
            && let Some(c) = self
                .project
                .model
                .as_ref()
                .and_then(|m| m.load_cases().first().map(|c| c.id))
        {
            self.project.set_active_case(c);
        }
        self.sync_stage_display();
    }

    /// Push the inactive-member sets of the shown stage into the display
    /// state (cheap key check every frame; recomputed only on change).
    pub(crate) fn sync_stage_display(&mut self) {
        use std::hash::{Hash, Hasher};
        let shown = self.shown_stage();
        let opts = self.cs_view_options();
        let mut h = std::collections::hash_map::DefaultHasher::new();
        shown.hash(&mut h);
        (opts.inactive_style as u8, opts.show_unborn).hash(&mut h);
        self.scene_gen.hash(&mut h);
        self.project
            .model
            .as_ref()
            .map(|m| m.revision())
            .hash(&mut h);
        let key = h.finish();
        if self.results_view.stage_key == Some(key) {
            return;
        }
        self.results_view.stage_key = Some(key);
        match (shown, self.project.model.as_ref()) {
            (Some(si), Some(m)) => {
                let states = rv::member_stage_states(m.construction(), m, si);
                let (styled, hidden) = rv::inactive_display_sets(m, &states, &opts);
                self.display
                    .set_stage_sets(styled, hidden, opts.inactive_style);
            }
            _ => self.display.set_stage_sets([], [], opts.inactive_style),
        }
    }

    pub(crate) fn rv_command_enabled(&self, c: RvCmd) -> Result<(), &'static str> {
        match c {
            RvCmd::StagePrev | RvCmd::StageNext if self.stage_timeline().is_empty() => {
                Err("No construction stages defined")
            }
            _ => Ok(()),
        }
    }

    pub(crate) fn execute_rv(&mut self, c: RvCmd) {
        match c {
            RvCmd::CsViewOptions => self.results_view.cs_dialog = true,
            RvCmd::Legend => {
                self.results_view.legend_dialog = true;
                self.results_view.legend_key = None;
            }
            RvCmd::ToggleHover => {
                self.view_prefs.hover_values = !self.view_prefs.hover_values;
                self.persist_settings();
            }
            RvCmd::ToggleStageSlider => {
                self.view_prefs.stage_slider = !self.view_prefs.stage_slider;
                self.persist_settings();
            }
            RvCmd::StagePrev => self.stage_step(-1),
            RvCmd::StageNext => self.stage_step(1),
            RvCmd::ToggleContourLines => {
                let mut pv = self.post_viz();
                pv.contour_lines = !pv.contour_lines;
                self.snapview.named.post_viz = pv;
            }
            RvCmd::ToggleExtrema => {
                let mut pv = self.post_viz();
                pv.extrema_markers = !pv.extrema_markers;
                self.snapview.named.post_viz = pv;
            }
            RvCmd::Probe => self.results_view.probe_dialog = true,
            RvCmd::SectionResultant => self.results_view.section_dialog = true,
            RvCmd::EnvelopeSource => self.results_view.envelope_dialog = true,
            RvCmd::ModelCompare => self.results_view.compare_dialog = true,
            RvCmd::ExternalCompare => self.results_view.external_dialog = true,
            RvCmd::SanityCheck => self.results_view.sanity_dialog = true,
        }
    }

    /// PP1 post-processing visualisation settings (project file).
    pub(crate) fn post_viz(&self) -> PostVizSettings {
        self.snapview.named.post_viz.sanitised()
    }

    /// Legend key of the result currently drawn with a colour map.
    pub(crate) fn current_legend_key(&self) -> String {
        if self.results_view.compare_cloud && self.results_view.compare_cache.is_some() {
            return viewport_poc::model_compare::COMPARE_LEGEND_KEY.to_string();
        }
        if self.soil_custom_field().is_some() {
            return viewport_poc::surface_spring::SOIL_PRESSURE_LEGEND_KEY.to_string();
        }
        if self.display.mode == ResultViewMode::Displacement {
            return rv::LEGEND_DISPLACEMENT.to_string();
        }
        match (self.plate_display.contour, self.solid_display.contour) {
            (Some(c), _) => plate_key(c),
            (None, Some(c)) => solid_key(c),
            (None, None) => rv::LEGEND_DISPLACEMENT.to_string(),
        }
    }

    /// Automatic range of a legend key for the displayed result.
    fn auto_range(&self, key: &str) -> Option<(f64, f64)> {
        if key == viewport_poc::surface_spring::SOIL_PRESSURE_LEGEND_KEY {
            let field = self.soil_custom_field()?;
            return field.range();
        }
        if key == viewport_poc::model_compare::COMPARE_LEGEND_KEY {
            let cache = self.results_view.compare_cache.as_ref()?;
            let vals: Vec<f64> = if cache.field_values.is_empty() {
                cache.member_values.iter().flatten().copied().collect()
            } else {
                cache.field_values.clone()
            };
            let (lo, hi) = vals
                .iter()
                .filter(|x| x.is_finite())
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &x| {
                    (a.min(x), b.max(x))
                });
            return (lo.is_finite() && hi > lo).then_some((lo, hi));
        }
        let r = self.analysis_result()?;
        if key == rv::LEGEND_DISPLACEMENT {
            let n = self.scene.as_ref()?.n_nodes();
            let m = viewport_poc::display::max_abs(
                &viewport_poc::display::displacement_magnitudes(&r.displacements, n),
            );
            return (m > 0.0).then_some((0.0, m));
        }
        if let Some(c) = SolidComponent::ALL
            .into_iter()
            .find(|c| solid_key(*c) == key)
        {
            if r.solid_results.is_empty() {
                return None;
            }
            let n = self.scene.as_ref()?.n_nodes();
            let v = viewport_poc::hover::nodal_averaged_solid_values(r, c, n);
            let (lo, hi) = v
                .iter()
                .filter(|x| x.is_finite())
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &x| {
                    (a.min(x), b.max(x))
                });
            return (lo.is_finite() && hi > lo).then_some((lo, hi));
        }
        let c = PLATE_COMPONENTS
            .into_iter()
            .find(|c| plate_key(*c) == key)?;
        if r.shell_results.is_empty() {
            return None;
        }
        let v = structural_analysis::nodal_averaged_shell_results(r, c);
        let (lo, hi) = v
            .iter()
            .filter(|x| x.is_finite())
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &x| {
                (a.min(x), b.max(x))
            });
        (lo.is_finite() && hi > lo).then_some((lo, hi))
    }

    // ── PP4a dual-model comparison ────────────────────────────────────

    /// Compare settings (project file, sanitised).
    pub(crate) fn compare_settings(&self) -> viewport_poc::model_compare::CompareSettings {
        self.snapview.named.compare.clone().sanitised()
    }

    /// Chosen (current, reference) results for the comparison:
    /// explicit picks win, else the active result auto-matched
    /// (name → id → saved mapping), else the first pair that matches.
    pub(crate) fn compare_choices(
        &self,
    ) -> Option<(
        viewport_poc::model_compare::ResultChoice,
        viewport_poc::model_compare::ResultChoice,
    )> {
        use viewport_poc::model_compare as mc;
        let an = self.project.analysis.as_ref()?;
        let session = self.results_view.compare.as_ref()?;
        if self.project.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        let cur_choices = mc::result_choices(an);
        let ref_choices = mc::result_choices(&session.analysis);
        let settings = self.compare_settings();
        let matched = mc::auto_match(&cur_choices, &ref_choices, &settings.case_map);
        let pick = |want: Option<(mc::DiffKind, u32)>, list: &[mc::ResultChoice]| {
            want.and_then(|(k, id)| list.iter().find(|c| c.kind == k && c.id == id).cloned())
        };
        if let (Some(c), Some(r)) = (
            pick(self.results_view.compare_cur, &cur_choices),
            pick(self.results_view.compare_ref, &ref_choices),
        ) {
            return Some((c, r));
        }
        // Active result first.
        let active = match self.project.active_result_kind() {
            ActiveResult::Case => Some((mc::DiffKind::Case, self.project.active_result_id().0)),
            ActiveResult::Combination => {
                Some((mc::DiffKind::Combination, self.project.active_result_id().0))
            }
            ActiveResult::CombinationMin => Some((
                mc::DiffKind::CombinationMin,
                self.project.active_result_id().0,
            )),
            _ => None,
        };
        let order = |c: &mc::ResultChoice| {
            if Some((c.kind, c.id)) == active { 0 } else { 1 }
        };
        let mut idx: Vec<usize> = (0..cur_choices.len()).collect();
        idx.sort_by_key(|&i| order(&cur_choices[i]));
        for i in idx {
            if let Some(r) = &matched[i] {
                return Some((cur_choices[i].clone(), r.clone()));
            }
        }
        None
    }

    /// Recompute the cached diff report / field when anything it
    /// depends on changed (cheap key check every frame).
    pub(crate) fn refresh_compare(&mut self) {
        use std::hash::{Hash, Hasher};
        use viewport_poc::model_compare as mc;
        let Some((cur_choice, ref_choice)) = self.compare_choices() else {
            self.results_view.compare_cache = None;
            return;
        };
        let settings = self.compare_settings();
        let mut h = std::collections::hash_map::DefaultHasher::new();
        self.results_view.compare_session_gen.hash(&mut h);
        self.project
            .model
            .as_ref()
            .map(|m| m.revision())
            .hash(&mut h);
        (cur_choice.kind as u8, cur_choice.id).hash(&mut h);
        (ref_choice.kind as u8, ref_choice.id).hash(&mut h);
        settings.coord_tol.to_bits().hash(&mut h);
        settings.rel_floor_disp.to_bits().hash(&mut h);
        settings.rel_floor_force.to_bits().hash(&mut h);
        self.results_view.compare_percent.hash(&mut h);
        match self.results_view.compare_field {
            CompareFieldKind::Node(f) => {
                0u8.hash(&mut h);
                format!("{f:?}").hash(&mut h);
            }
            CompareFieldKind::Plate(i) => (1u8, i).hash(&mut h),
            CompareFieldKind::Solid(i) => (2u8, i).hash(&mut h),
            CompareFieldKind::MemberForce => 3u8.hash(&mut h),
        }
        let key = h.finish();
        if self
            .results_view
            .compare_cache
            .as_ref()
            .is_some_and(|c| c.key == key)
        {
            return;
        }
        let (Some(model), Some(an), Some(session)) = (
            self.project.model.as_ref(),
            self.project.analysis.as_ref(),
            self.results_view.compare.as_ref(),
        ) else {
            self.results_view.compare_cache = None;
            return;
        };
        let (Some(cur_r), Some(ref_r)) = (
            mc::result_of(an, &cur_choice),
            mc::result_of(&session.analysis, &ref_choice),
        ) else {
            self.results_view.compare_cache = None;
            return;
        };
        let percent = self.results_view.compare_percent;
        let report = mc::compute_diff(model, cur_r, &session.model, ref_r, &settings);
        let (field_values, member_values, field_title) = match self.results_view.compare_field {
            CompareFieldKind::Node(f) => (
                mc::node_diff_field(model, cur_r, &session.model, ref_r, f, percent, &settings),
                Vec::new(),
                f.label(),
            ),
            CompareFieldKind::Plate(i) => {
                let c = PLATE_COMPONENTS[i.min(PLATE_COMPONENTS.len() - 1)];
                let cur_v = structural_analysis::nodal_averaged_shell_results(cur_r, c);
                let ref_v = structural_analysis::nodal_averaged_shell_results(ref_r, c);
                (
                    mc::nodal_field_diff(
                        model,
                        &cur_v,
                        &session.model,
                        &ref_v,
                        percent,
                        settings.rel_floor_force,
                    ),
                    Vec::new(),
                    format!("Plate {} diff", shell_component_label(c)),
                )
            }
            CompareFieldKind::Solid(i) => {
                let c = SolidComponent::ALL[i.min(SolidComponent::ALL.len() - 1)];
                let cur_v = hover::nodal_averaged_solid_values(cur_r, c, model.nodes().len());
                let ref_v =
                    hover::nodal_averaged_solid_values(ref_r, c, session.model.nodes().len());
                (
                    mc::nodal_field_diff(
                        model,
                        &cur_v,
                        &session.model,
                        &ref_v,
                        percent,
                        settings.rel_floor_force,
                    ),
                    Vec::new(),
                    format!("Solid {} diff", solid_component_label(c)),
                )
            }
            CompareFieldKind::MemberForce => (
                Vec::new(),
                mc::member_diff_values(model, cur_r, &session.model, ref_r, percent, &settings),
                "Element end-force diff".to_string(),
            ),
        };
        self.results_view.compare_cache = Some(CompareCache {
            key,
            cur_label: cur_choice.label(),
            ref_label: ref_choice.label(),
            report,
            field_values,
            member_values,
            field_title,
        });
    }

    /// The diff field to inject into the renderer, when the cloud is
    /// on and a comparison is cached (nodal fields only; member-force
    /// segments are a painter overlay).
    pub(crate) fn compare_custom_field(
        &self,
    ) -> Option<super::super::gl_renderer::CustomField<'_>> {
        if !self.results_view.compare_cloud {
            return None;
        }
        let cache = self.results_view.compare_cache.as_ref()?;
        if cache.field_values.is_empty() {
            return None;
        }
        Some(super::super::gl_renderer::CustomField {
            values: &cache.field_values,
            legend: self.legend_for(viewport_poc::model_compare::COMPARE_LEGEND_KEY),
            generation: cache.key,
            range_override: None,
        })
    }

    /// B1a: refresh the cached soil-pressure nodal values for the
    /// active case / combination (key-checked; envelope combos are
    /// cleared and yield no values).
    pub(crate) fn refresh_soil(&mut self) {
        if !self.results_view.soil_cloud {
            return;
        }
        let key = {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            self.project.result_gen().hash(&mut h);
            self.project
                .model
                .as_ref()
                .map(|m| m.revision())
                .hash(&mut h);
            format!(
                "{:?}:{}",
                self.project.active_result_kind(),
                self.project.active_result_id().0
            )
            .hash(&mut h);
            h.finish()
        };
        if self
            .results_view
            .soil_cache
            .as_ref()
            .is_some_and(|(k, _)| *k == key)
        {
            return;
        }
        let values = match (self.project.model.as_ref(), self.project.analysis.as_ref()) {
            (Some(model), Some(an)) => {
                let face = an
                    .surface_springs
                    .pressures_of(
                        self.project.active_result_kind(),
                        self.project.active_result_id().0,
                    )
                    .map(|rows| {
                        viewport_poc::surface_spring::soil_pressure_field(rows, model.nodes().len())
                    })
                    .unwrap_or_default();
                if face.iter().any(|v| v.is_finite()) {
                    face
                } else {
                    // B1b: no face springs — pile resultant soil
                    // pressure magnitude on the same vertical legend.
                    an.soil_springs
                        .rows_of(
                            self.project.active_result_kind(),
                            self.project.active_result_id().0,
                        )
                        .map(|rows| {
                            viewport_poc::soil_spring::soil_spring_field(rows, model.nodes().len())
                        })
                        .unwrap_or_default()
                }
            }
            _ => Vec::new(),
        };
        self.results_view.soil_cache = Some((key, values));
        self.results_view.soil_gen += 1;
    }

    /// B1a: the soil-pressure field for the viewport (the compare
    /// cloud takes precedence when both are on).
    pub(crate) fn soil_custom_field(&self) -> Option<super::super::gl_renderer::CustomField<'_>> {
        if !self.results_view.soil_cloud {
            return None;
        }
        let (_, values) = self.results_view.soil_cache.as_ref()?;
        if !values.iter().any(|v| v.is_finite()) {
            return None;
        }
        Some(super::super::gl_renderer::CustomField {
            values,
            legend: self.legend_for(viewport_poc::surface_spring::SOIL_PRESSURE_LEGEND_KEY),
            generation: self.results_view.soil_gen,
            range_override: viewport_poc::surface_spring::soil_pressure_range(values),
        })
    }
}

// ── Viewport: stage strip ────────────────────────────────────────────────

/// Draw the stage strip just above `bottom` (the help-text top) between
/// `left` and `right`; returns its rect (excluded from hover / picking).
/// Hidden without construction stages or when switched off.
pub fn stage_strip(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    rect: egui::Rect,
    bottom: f32,
    right: f32,
) -> Option<egui::Rect> {
    if !app.view_prefs.stage_slider {
        return None;
    }
    let tl = app.stage_timeline();
    if tl.is_empty() {
        return None;
    }
    let width = (right - rect.min.x - 20.0).clamp(160.0, 900.0);
    let strip = egui::Rect::from_min_size(
        egui::pos2(rect.min.x + 10.0, bottom - STRIP_H - 4.0),
        egui::vec2(width, STRIP_H),
    );
    if strip.min.y < rect.min.y + 40.0 {
        return None;
    }
    let pos = app.stage_slider_pos(&tl);
    let cs_label = {
        let m = app.project.model.as_ref()?;
        match pos {
            Some(i) => rv::timeline_label(m.construction(), &tl[i]),
            None => tr("Construction stage: full model (drag or ← / → to step)").to_string(),
        }
    };
    let mut go: Option<usize> = None;
    let mut exit = false;
    let mut opts = false;
    let fill = ui.visuals().extreme_bg_color.gamma_multiply(0.92);
    let stroke = ui.visuals().widgets.noninteractive.bg_stroke;
    ui.painter()
        .rect(strip, 4.0, fill, stroke, egui::StrokeKind::Inside);
    ui.scope_builder(
        egui::UiBuilder::new().max_rect(strip.shrink2(egui::vec2(6.0, 3.0))),
        |ui| {
            ui.horizontal_centered(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                let n = tl.len();
                if ui
                    .small_button("\u{25c0}")
                    .on_hover_text(tr("Previous step (←)"))
                    .clicked()
                {
                    go = Some(pos.map_or(n - 1, |i| rv::step_index(n, i, -1)));
                }
                if ui
                    .small_button("\u{25b6}")
                    .on_hover_text(tr("Next step (→)"))
                    .clicked()
                {
                    go = Some(pos.map_or(0, |i| rv::step_index(n, i, 1)));
                }
                let mut v = pos.unwrap_or(0);
                // Right-hand buttons ("Full model", "C.S. options") measured
                // in the current language, so nothing spills past the strip.
                let btn_w = |t: &str| {
                    ui.fonts_mut(|f| {
                        f.layout_no_wrap(
                            t.to_string(),
                            egui::TextStyle::Button.resolve(ui.style()),
                            egui::Color32::WHITE,
                        )
                        .size()
                        .x
                    }) + 2.0 * ui.spacing().button_padding.x
                        + ui.spacing().item_spacing.x
                };
                let reserve = btn_w(tr("C.S. options"))
                    + if pos.is_some() {
                        btn_w(tr("Full model"))
                    } else {
                        0.0
                    }
                    + 12.0;
                let label_w = 280.0_f32
                    .min((ui.available_width() - reserve) * 0.5)
                    .max(80.0);
                let slider_w =
                    (ui.available_width() - label_w - reserve - 2.0 * ui.spacing().item_spacing.x)
                        .max(40.0);
                ui.spacing_mut().slider_width = slider_w;
                let resp = ui.add_enabled(
                    n > 1,
                    egui::Slider::new(&mut v, 0..=n - 1).show_value(false),
                );
                if resp.changed() || (resp.drag_started() && pos.is_none()) {
                    go = Some(v);
                }
                ui.add_sized(
                    [label_w, 18.0],
                    egui::Label::new(egui::RichText::new(cs_label).size(12.0)).truncate(),
                );
                if pos.is_some()
                    && ui
                        .small_button(tr("Full model"))
                        .on_hover_text(tr("Leave the stage view"))
                        .clicked()
                {
                    exit = true;
                }
                if ui
                    .small_button(tr("C.S. options"))
                    .on_hover_text(trs(RvCmd::CsViewOptions.label()))
                    .clicked()
                {
                    opts = true;
                }
            });
        },
    );
    if let Some(i) = go {
        app.stage_go(i);
    }
    if exit {
        app.stage_exit();
    }
    if opts {
        app.results_view.cs_dialog = true;
    }
    Some(strip)
}

/// Arrow keys over the viewport step the slider (no text field focused).
pub fn stage_keys(app: &mut ViewportApp, ctx: &egui::Context, viewport_hovered: bool) {
    if !viewport_hovered || !app.view_prefs.stage_slider || ctx.memory(|m| m.focused().is_some()) {
        return;
    }
    let (l, r) = ctx.input(|i| {
        let plain = !i.modifiers.any();
        (
            plain && i.key_pressed(egui::Key::ArrowLeft),
            plain && i.key_pressed(egui::Key::ArrowRight),
        )
    });
    if l || r {
        if app.stage_timeline().is_empty() {
            return;
        }
        app.stage_step(if l { -1 } else { 1 });
    }
}

// ── Viewport: hover values ───────────────────────────────────────────────

/// Result kinds a hover would show in the current display mode; all
/// `false` when hover values are off or there is no result (the G3
/// model-info tooltip still shows then).
fn hover_kinds(app: &ViewportApp) -> (bool, bool, bool, bool) {
    if !app.view_prefs.hover_values || app.analysis_result().is_none() {
        return (false, false, false, false);
    }
    let d = &app.display;
    let node = matches!(
        d.mode,
        ResultViewMode::Displacement | ResultViewMode::Deformed | ResultViewMode::Reaction
    );
    let member = d.show_diagrams || d.mode == ResultViewMode::MemberEndForces;
    let plate = app.plate_display.contour.is_some();
    let solid = app.solid_display.contour.is_some();
    (node, member, plate, solid)
}

/// Evaluate the hover at `mouse` (viewport-local px).  Uses the selection
/// picker (12 px, node > member > plate).
fn evaluate(
    app: &ViewportApp,
    mouse: [f64; 2],
    screen: [f64; 2],
    kinds: (bool, bool, bool, bool),
    mut hit: SelectionState,
) -> (SelectionState, Option<HoverValue>) {
    let (k_node, k_member, k_plate, k_solid) = kinds;
    let (Some(r), Some(scene)) = (app.analysis_result(), app.scene.as_ref()) else {
        return (hit, None);
    };
    // A node / member within the pick radius that the current display has
    // no value for (e.g. a mesh node over a plate contour) yields to the
    // plate face under the cursor.
    let applicable = match hit {
        SelectionState::Node(_) => k_node,
        SelectionState::Member(_) => k_member,
        _ => true,
    };
    if !applicable && k_plate {
        hit = app
            .pick_plate(mouse, screen)
            .map_or(SelectionState::None, |id| {
                SelectionState::Plate(viewport_poc::selection::PlateId(id))
            });
    }
    if !applicable && !k_plate && k_solid {
        hit = app
            .pick_solid(mouse, screen)
            .map_or(SelectionState::None, |id| {
                SelectionState::Solid(viewport_poc::selection::SolidId(id))
            });
    }
    let value = (|| -> Option<HoverValue> {
        match hit {
            SelectionState::Node(id) if k_node => {
                let ni = scene.node_ids.iter().position(|n| *n == id)?;
                if app.display.mode == ResultViewMode::Reaction {
                    scene.node_supports.get(ni).copied().flatten()?;
                    Some(HoverValue::NodeReaction {
                        id: id.0,
                        r: hover::node_reaction(r, ni)?,
                    })
                } else {
                    Some(HoverValue::NodeDisplacement {
                        id: id.0,
                        u: hover::node_displacement(r, ni)?,
                    })
                }
            }
            SelectionState::Member(id) if k_member => {
                let mi = scene.member_index(id)?;
                let (ni, nj) = *scene.member_nodes.get(mi)?;
                let (o, d) = app
                    .camera
                    .screen_ray(mouse[0], mouse[1], screen[0], screen[1]);
                let xi = hover::member_xi_from_ray(
                    scene.node_positions[ni],
                    scene.node_positions[nj],
                    o,
                    d,
                )?;
                hover::member_value(scene, r, mi, xi)
            }
            SelectionState::Plate(pid) if k_plate => {
                let c = app.plate_display.contour?;
                let m = app.project.model.as_ref()?;
                let k = m.plates().plates.iter().position(|p| p.id == pid.0)?;
                let sr = r.shell_results.get(k)?;
                let corners: Vec<[f64; 3]> = sr
                    .nodes
                    .iter()
                    .map(|&n| scene.node_positions.get(n).copied())
                    .collect::<Option<_>>()?;
                let (o, d) = app
                    .camera
                    .screen_ray(mouse[0], mouse[1], screen[0], screen[1]);
                let t = structural_model::select::ray_plate(o, d, &corners)?;
                let p = [o[0] + t * d[0], o[1] + t * d[1], o[2] + t * d[2]];
                let nodal = structural_analysis::nodal_averaged_shell_results(r, c);
                hover::plate_value(r, k, pid.0, &corners, &nodal, c, p)
            }
            SelectionState::Solid(sid) if k_solid => {
                let c = app.solid_display.contour?;
                let m = app.project.model.as_ref()?;
                let k = m.solids().solids.iter().position(|x| x.id == sid.0)?;
                // Nearest exterior face of this solid under the cursor.
                let (o, d) = app
                    .camera
                    .screen_ray(mouse[0], mouse[1], screen[0], screen[1]);
                let ss = &app.solid_scene;
                let mut best: Option<(f64, Vec<usize>, Vec<[f64; 3]>)> = None;
                for (fi, face) in ss.faces.iter().enumerate() {
                    if ss.face_solid.get(fi) != Some(&sid.0) {
                        continue;
                    }
                    let corners: Option<Vec<[f64; 3]>> = face
                        .iter()
                        .map(|&n| scene.node_positions.get(n).copied())
                        .collect();
                    let Some(corners) = corners else { continue };
                    if let Some(t) = structural_model::select::ray_plate(o, d, &corners)
                        && best.as_ref().is_none_or(|(bt, _, _)| t < *bt)
                    {
                        best = Some((t, face.clone(), corners));
                    }
                }
                let (t, face_nodes, corners) = best?;
                let p = [o[0] + t * d[0], o[1] + t * d[1], o[2] + t * d[2]];
                let nodal = hover::nodal_averaged_solid_values(r, c, scene.node_positions.len());
                hover::solid_value(r, k, sid.0, &corners, &face_nodes, &nodal, c, p)
            }
            _ => None,
        }
    })();
    (hit, value)
}

/// Hover tooltip near the cursor.  `blocked` = a drag, pick mode, or the
/// pointer is over an overlay (cube, tabs, stage strip).
pub fn hover_tooltip(
    app: &mut ViewportApp,
    ctx: &egui::Context,
    response: &egui::Response,
    rect: egui::Rect,
    blocked: bool,
) {
    if !app.view_prefs.hover_info && !app.view_prefs.hover_values {
        app.results_view.hover = None;
        app.hover_target = SelectionState::None;
        return;
    }
    let kinds = hover_kinds(app);
    let demo = app.results_view.demo_hover.and_then(|p| {
        app.camera
            .project(p, rect.width() as f64, rect.height() as f64)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    });
    let Some(pos) = demo.or_else(|| {
        response
            .hover_pos()
            .filter(|_| !blocked && !ctx.input(|i| i.pointer.any_down()))
    }) else {
        app.hover_target = SelectionState::None;
        return;
    };
    if demo.is_some() {
        // Cursor stand-in for screenshots.
        let p = ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::unique("nx_hover_demo"),
        ));
        p.circle_stroke(
            pos,
            5.0,
            egui::Stroke::new(1.5_f32, egui::Color32::from_rgb(255, 80, 40)),
        );
        p.line_segment(
            [pos - egui::vec2(9.0, 0.0), pos + egui::vec2(9.0, 0.0)],
            egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(255, 80, 40)),
        );
        p.line_segment(
            [pos - egui::vec2(0.0, 9.0), pos + egui::vec2(0.0, 9.0)],
            egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(255, 80, 40)),
        );
    }
    let mouse = [(pos.x - rect.min.x) as f64, (pos.y - rect.min.y) as f64];
    let screen = [rect.width() as f64, rect.height() as f64];
    let c = &app.camera;
    // G3 throttle: quantise the pointer to a 3 px grid in the cache
    // key, so slow pointer drift does not re-run the full pick scan
    // every frame (pointer still = no recompute at all).
    let key = HoverKey {
        pos: [
            ((pos.x - rect.min.x) / 3.0).floor() * 3.0,
            ((pos.y - rect.min.y) / 3.0).floor() * 3.0,
        ],
        size: [rect.width(), rect.height()],
        camera: [
            c.target[0],
            c.target[1],
            c.target[2],
            c.azimuth,
            c.elevation,
            c.distance,
            c.fov,
            c.ortho as u8 as f64,
        ],
        result_gen: app.project.result_gen(),
        scene_gen: app.scene_gen,
        mode: app.display.mode as u64 * 16
            + kinds.0 as u64
            + 2 * kinds.1 as u64
            + 4 * kinds.2 as u64
            + 8 * kinds.3 as u64
            + 256 * app.plate_display.contour.map_or(0, |c| c as u64 + 1)
            + 8192 * app.solid_display.contour.map_or(0, |c| c as u64 + 1)
            + 1_000_000 * app.view_prefs.hover_info as u64
            + 2_000_000 * (app.view_prefs.pick_radius_px * 10.0) as u64,
    };
    if app.results_view.hover.as_ref().is_none_or(|h| h.key != key) {
        let hit = app.pick(mouse, screen);
        let (target, value) = evaluate(app, mouse, screen, kinds, hit);
        app.results_view.hover_evals += 1;
        app.results_view.hover = Some(HoverCache { key, value, target });
    }
    let (target, value) = app
        .results_view
        .hover
        .as_ref()
        .map(|h| (h.target, h.value.clone()))
        .unwrap_or((SelectionState::None, None));
    app.hover_target = target;
    if target == SelectionState::None {
        return;
    }
    // G3: result hover values take priority; the one-line model-info
    // tooltip shows only when the display has no value for the target
    // (modeling mode) — never both.
    let units = app.display_units();
    let mut rows: (String, Vec<(String, String)>) = (String::new(), Vec::new());
    if let Some(v) = &value {
        rows = tooltip_rows(v, units);
        // PP2a: when an envelope combination is displayed, each
        // component row gains its governing source (hover display;
        // click-to-jump lives in the Envelope Governing Source
        // dialog and the result tables).
        append_governing_rows(app, v, &mut rows.1);
    } else if app.view_prefs.hover_info
        && let Some(line) = info_line(app, target, units)
    {
        rows.0 = line;
    }
    if rows.0.is_empty() && rows.1.is_empty() {
        return;
    }
    egui::Area::new(egui::Id::unique("nx_result_hover"))
        .order(egui::Order::Tooltip)
        .fixed_pos(pos + egui::vec2(16.0, 18.0))
        .interactable(false)
        .constrain(true)
        .show(ctx, |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.set_max_width(320.0);
                ui.label(egui::RichText::new(&rows.0).strong().size(12.0));
                egui::Grid::new("nx_hover_grid")
                    .num_columns(2)
                    .spacing([10.0, 1.0])
                    .show(ui, |ui| {
                        for (k, val) in &rows.1 {
                            ui.label(egui::RichText::new(k).size(11.0));
                            ui.label(egui::RichText::new(val).size(11.0).monospace());
                            ui.end_row();
                        }
                    });
            });
        });
}

/// One-line model-info tooltip for the hovered entity (GUI round G3):
/// type + ID + 1–2 key attributes (node coordinates, member section /
/// material, plate thickness, solid type / material).  Detail lives in
/// the inspector.  `None` when the entity is not in the model.
fn info_line(
    app: &ViewportApp,
    target: SelectionState,
    units: viewport_poc::units::UnitSystem,
) -> Option<String> {
    let m = app.project.model.as_ref()?;
    let len = |x: f64| {
        format!(
            "{} {}",
            fmt_num(units.to_display(Quantity::Length, x)),
            units.label(Quantity::Length)
        )
        .trim_end()
        .to_string()
    };
    let mat_name = |id: Option<u32>| -> Option<String> {
        id.and_then(|i| m.materials().iter().find(|x| x.id.0 == i))
            .map(|x| x.name.clone())
    };
    Some(match target {
        SelectionState::None => return None,
        SelectionState::Node(id) => {
            let n = m.node(id)?;
            trf!(
                "Node {} \u{b7} ({}, {}, {})",
                "节点 {} \u{b7} ({}, {}, {})",
                id.0,
                len(n.x),
                len(n.y),
                len(n.z)
            )
        }
        SelectionState::Member(id) => {
            let mb = m.member(id)?;
            let sec = mb
                .section_id
                .and_then(|sid| m.sections().iter().find(|x| x.id == sid))
                .map(|x| x.name.clone());
            let attrs: Vec<String> = [sec, mat_name(mb.material.map(|x| x.0))]
                .into_iter()
                .flatten()
                .collect();
            if attrs.is_empty() {
                trf!("Element {}", "单元 {}", id.0)
            } else {
                trf!(
                    "Element {} \u{b7} {}",
                    "单元 {} \u{b7} {}",
                    id.0,
                    attrs.join(" / ")
                )
            }
        }
        SelectionState::Plate(id) => {
            let pl = m.plates().plates.iter().find(|x| x.id == id.0)?;
            trf!(
                "Plate {} \u{b7} {} {}",
                "板单元 {} \u{b7} {} {}",
                id.0,
                tr("thickness"),
                len(pl.thickness)
            )
        }
        SelectionState::Solid(id) => {
            let so = m.solids().solids.iter().find(|x| x.id == id.0)?;
            match mat_name(so.material) {
                Some(mat) => trf!(
                    "Solid {} \u{b7} {} / {}",
                    "实体单元 {} \u{b7} {} / {}",
                    id.0,
                    trs(so.kind.label()),
                    mat
                ),
                None => trf!(
                    "Solid {} \u{b7} {}",
                    "实体单元 {} \u{b7} {}",
                    id.0,
                    trs(so.kind.label())
                ),
            }
        }
    })
}

/// Title + (name, value) rows in display units.
fn tooltip_rows(
    v: &HoverValue,
    units: viewport_poc::units::UnitSystem,
) -> (String, Vec<(String, String)>) {
    let q = |qq: Quantity, x: f64| {
        format!("{} {}", fmt_num(units.to_display(qq, x)), units.label(qq))
            .trim_end()
            .to_string()
    };
    match v {
        HoverValue::NodeDisplacement { id, u } => (
            trf!("Node {} — displacement", "节点 {} — 位移", id),
            vec![
                ("DX".into(), q(Quantity::Length, u[0])),
                ("DY".into(), q(Quantity::Length, u[1])),
                ("DZ".into(), q(Quantity::Length, u[2])),
                ("RX".into(), format!("{} rad", fmt_num(u[3]))),
                ("RY".into(), format!("{} rad", fmt_num(u[4]))),
                ("RZ".into(), format!("{} rad", fmt_num(u[5]))),
            ],
        ),
        HoverValue::NodeReaction { id, r } => (
            trf!("Node {} — reaction", "节点 {} — 反力", id),
            vec![
                ("FX".into(), q(Quantity::Force, r[0])),
                ("FY".into(), q(Quantity::Force, r[1])),
                ("FZ".into(), q(Quantity::Force, r[2])),
                ("MX".into(), q(Quantity::Moment, r[3])),
                ("MY".into(), q(Quantity::Moment, r[4])),
                ("MZ".into(), q(Quantity::Moment, r[5])),
            ],
        ),
        HoverValue::Member { id, x, l, f } => (
            trf!(
                "Element {} — x = {} / {}",
                "单元 {} — x = {} / {}",
                id,
                q(Quantity::Length, *x),
                q(Quantity::Length, *l)
            ),
            vec![
                (tr("N (axial)").into(), q(Quantity::Force, f.n)),
                ("Vy".into(), q(Quantity::Force, f.vy)),
                ("Vz".into(), q(Quantity::Force, f.vz)),
                (tr("T (torsion)").into(), q(Quantity::Moment, f.t)),
                ("My".into(), q(Quantity::Moment, f.my)),
                ("Mz".into(), q(Quantity::Moment, f.mz)),
            ],
        ),
        HoverValue::Plate {
            id,
            component,
            at_point,
            at_centre,
        } => {
            let qq = shell_component_quantity(*component);
            (
                trf!(
                    "Plate {} — {}",
                    "板 {} — {}",
                    id,
                    trs(shell_component_label(*component))
                ),
                vec![
                    (tr("At cursor (nodal avg.)").into(), q(qq, *at_point)),
                    (tr("Element centre").into(), q(qq, *at_centre)),
                ],
            )
        }
        HoverValue::Solid {
            id,
            component,
            value,
            at_centroid,
        } => {
            let qq = solid_component_quantity(*component);
            (
                trf!(
                    "Solid {} — {}",
                    "实体单元 {} — {}",
                    id,
                    trs(solid_component_label(*component))
                ),
                vec![
                    (tr("At cursor (nodal avg.)").into(), q(qq, *value)),
                    (tr("Element centroid").into(), q(qq, *at_centroid)),
                ],
            )
        }
    }
}

// ── PP2a: envelope governing source ──────────────────────────────────

/// `name (kind) ×factor` label of a governing term.
pub(crate) fn governing_label(g: &viewport_poc::envelope::Governing) -> String {
    format!(
        "{} ({}) \u{d7}{}",
        g.source.name(),
        g.source.kind_tag(),
        fmt_num(g.factor)
    )
}

/// The displayed result when it is an envelope combination:
/// `(combination id, side)`.
fn active_envelope(
    app: &ViewportApp,
) -> Option<(
    viewport_poc::edit_model::LoadCaseId,
    viewport_poc::envelope::EnvelopeSide,
)> {
    use viewport_poc::envelope::EnvelopeSide;
    let side = match app.project.active_result_kind() {
        ActiveResult::Combination => EnvelopeSide::Max,
        ActiveResult::CombinationMin => EnvelopeSide::Min,
        _ => return None,
    };
    let id = app.project.active_result_id();
    let model = app.project.model.as_ref()?;
    model
        .loads()
        .combo_kind(id.0)
        .is_envelope()
        .then_some((id, side))
}

/// Append governing-source rows to a hover tooltip (PP2a).  Node
/// rows gain `\u{2190} source` per component; a member hover gains
/// the governing sources of the nearer end's end-force components
/// (in-member \u{3be} governing is deferred — partial).
fn append_governing_rows(app: &ViewportApp, v: &HoverValue, rows: &mut Vec<(String, String)>) {
    use viewport_poc::envelope::{ResultComponent, governing_source};
    let Some((combo, side)) = active_envelope(app) else {
        return;
    };
    let (Some(model), Some(an)) = (app.project.model.as_ref(), app.project.analysis.as_ref())
    else {
        return;
    };
    if app.project.analysis_status() != AnalysisStatus::Current {
        return;
    }
    let gov = |c: ResultComponent| {
        governing_source(model, an, combo, c, side).map(|g| governing_label(&g))
    };
    match v {
        HoverValue::NodeDisplacement { id, .. } | HoverValue::NodeReaction { id, .. } => {
            let Some(ni) = model.node_index(viewport_poc::edit_model::NodeId(*id)) else {
                return;
            };
            let disp = matches!(v, HoverValue::NodeDisplacement { .. });
            for (a, row) in rows.iter_mut().enumerate() {
                let c = if disp {
                    ResultComponent::Displacement { node: ni, dof: a }
                } else {
                    ResultComponent::Reaction { node: ni, dof: a }
                };
                if let Some(label) = gov(c) {
                    row.1 = format!("{}  \u{2190} {}", row.1, label);
                }
            }
        }
        HoverValue::Member { id, x, l, .. } => {
            let Some(mi) = model.member_index(viewport_poc::edit_model::MemberId(*id)) else {
                return;
            };
            let (part, off) = if *l > 0.0 && x / l > 0.5 {
                ("J", 6)
            } else {
                ("I", 0)
            };
            const NAMES: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
            for (a, name) in NAMES.iter().enumerate() {
                if let Some(label) = gov(ResultComponent::MemberEndForce {
                    member: mi,
                    index: off + a,
                }) {
                    rows.push((
                        trf!("Governing ({} end) {}", "控制来源（{} 端）{}", part, name),
                        label,
                    ));
                }
            }
        }
        _ => {}
    }
}

/// PP2a envelope governing-source dialog: pick an envelope
/// combination (and side), see per-component governing terms for the
/// selected node / member, click to jump to the source result.
fn envelope_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    use viewport_poc::envelope::{EnvelopeSide, Governing, ResultComponent, governing_source};
    if !app.results_view.envelope_dialog {
        return;
    }
    let units = app.display_units();
    let current = app.project.analysis_status() == AnalysisStatus::Current;
    // Envelope combinations (id, name, kind label, has min side).
    let combos: Vec<(u32, String, &'static str, bool)> =
        match (app.project.model.as_ref(), app.project.analysis.as_ref()) {
            (Some(model), Some(an)) if current => an
                .combinations
                .iter()
                .filter(|c| model.loads().combo_kind(c.combination.0).is_envelope())
                .map(|c| {
                    (
                        c.combination.0,
                        c.name.clone(),
                        model.loads().combo_kind(c.combination.0).label(),
                        c.min.is_some(),
                    )
                })
                .collect(),
            _ => Vec::new(),
        };
    let mut combo_id = app
        .results_view
        .env_combo
        .filter(|id| combos.iter().any(|c| c.0 == *id))
        .or_else(|| active_envelope(app).map(|(id, _)| id.0))
        .or_else(|| combos.first().map(|c| c.0));
    let mut side_min = app.results_view.env_side_min;
    let has_min = combo_id
        .and_then(|id| combos.iter().find(|c| c.0 == id))
        .is_some_and(|c| c.3);
    if !has_min {
        side_min = false;
    }
    let side = if side_min {
        EnvelopeSide::Min
    } else {
        EnvelopeSide::Max
    };
    // Selected node / member (fall back to the first of each so the
    // dialog always shows something; the heading says which).
    let (node_id, member_id) = (
        app.selected.nodes().first().map(|n| n.0).or_else(|| {
            app.project
                .model
                .as_ref()
                .and_then(|m| m.nodes().first().map(|n| n.id.0))
        }),
        app.selected.members().first().map(|m| m.0).or_else(|| {
            app.project
                .model
                .as_ref()
                .and_then(|m| m.members().first().map(|m| m.id.0))
        }),
    );
    // Rows: (section, component, value text, governing).
    #[allow(clippy::type_complexity)]
    let mut sections: Vec<(String, Vec<(String, String, String, Option<Governing>)>)> = Vec::new();
    if let (Some(id), Some(model), Some(an)) = (
        combo_id,
        app.project.model.as_ref(),
        app.project.analysis.as_ref(),
    ) {
        let combo = viewport_poc::edit_model::LoadCaseId(id);
        let q = |qq: Quantity, x: f64| {
            format!("{} {}", fmt_num(units.to_display(qq, x)), units.label(qq))
                .trim_end()
                .to_string()
        };
        let row = |name: &str, qq: Quantity, c: ResultComponent| {
            let g = governing_source(model, an, combo, c, side);
            let value = g
                .as_ref()
                .map(|g| q(qq, g.factored_value))
                .unwrap_or_else(|| "-".into());
            let raw = g
                .as_ref()
                .map(|g| q(qq, g.raw_value))
                .unwrap_or_else(|| "-".into());
            (name.to_string(), value, raw, g)
        };
        if let Some(nid) = node_id
            && let Some(ni) = model.node_index(viewport_poc::edit_model::NodeId(nid))
        {
            const D: [&str; 6] = ["DX", "DY", "DZ", "RX", "RY", "RZ"];
            const R: [&str; 6] = ["FX", "FY", "FZ", "MX", "MY", "MZ"];
            let mut rows = Vec::new();
            for (a, name) in D.iter().enumerate() {
                rows.push(row(
                    name,
                    if a < 3 {
                        Quantity::Length
                    } else {
                        Quantity::Rotation
                    },
                    ResultComponent::Displacement { node: ni, dof: a },
                ));
            }
            for (a, name) in R.iter().enumerate() {
                rows.push(row(
                    name,
                    if a < 3 {
                        Quantity::Force
                    } else {
                        Quantity::Moment
                    },
                    ResultComponent::Reaction { node: ni, dof: a },
                ));
            }
            sections.push((trf!("Node {}", "节点 {}", nid), rows));
        }
        if let Some(mid) = member_id
            && let Some(mi) = model.member_index(viewport_poc::edit_model::MemberId(mid))
        {
            const F: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
            let mut rows = Vec::new();
            for (part, off) in [("I", 0usize), ("J", 6usize)] {
                for (a, name) in F.iter().enumerate() {
                    rows.push(row(
                        &format!("{part} {name}"),
                        if a < 3 {
                            Quantity::Force
                        } else {
                            Quantity::Moment
                        },
                        ResultComponent::MemberEndForce {
                            member: mi,
                            index: off + a,
                        },
                    ));
                }
            }
            sections.push((
                trf!("Element {} (end forces)", "单元 {}（杆端力）", mid),
                rows,
            ));
        }
    }
    let mut open = true;
    let mut jump: Option<(ActiveResult, u32)> = None;
    let mut open_table = false;
    let id = egui::Id::unique("nx_envelope_source_dialog");
    egui::Window::new(trs(RvCmd::EnvelopeSource.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(800.0, 150.0))
        .dockable(ctx, id, trs(RvCmd::EnvelopeSource.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(620.0);
            if combos.is_empty() {
                ui.label(theme::small(tr(
                    "No envelope combination result: define an Envelope (max / min / absmax) load combination and run the analysis.",
                )));
                return;
            }
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Envelope combination"));
                let cur = combo_id
                    .and_then(|id| combos.iter().find(|c| c.0 == id))
                    .map(|c| format!("{} ({})", c.1, trs(c.2)))
                    .unwrap_or_default();
                egui::ComboBox::from_id_salt("env_combo")
                    .selected_text(cur)
                    .show_ui(ui, |ui| {
                        for c in &combos {
                            ui.selectable_value(
                                &mut combo_id,
                                Some(c.0),
                                format!("{} ({})", c.1, trs(c.2)),
                            );
                        }
                    });
                if has_min {
                    ui.radio_value(&mut side_min, false, tr("Max side"));
                    ui.radio_value(&mut side_min, true, tr("Min side"));
                }
            });
            ui.label(theme::small(tr(
                "Each component's value is the factored term that governed it; jumping shows the raw source result (factor labelled). A sub-combination governs as itself. Select a node / element in the viewport to inspect it.",
            )));
            for (title, rows) in &sections {
                ui.strong(title);
                egui::Grid::new(("env_grid", title))
                    .num_columns(5)
                    .spacing([10.0, 2.0])
                    .striped(true)
                    .show(ui, |ui| {
                        ui.label(theme::small(tr("Component")));
                        ui.label(theme::small(tr("Envelope value")));
                        ui.label(theme::small(tr("Governing source")));
                        ui.label(theme::small(tr("Raw value")));
                        ui.label("");
                        ui.end_row();
                        for (name, value, raw, g) in rows {
                            ui.label(theme::mono(name));
                            ui.label(theme::mono(value));
                            match g {
                                Some(g) => {
                                    ui.label(governing_label(g));
                                    ui.label(theme::mono(raw));
                                    if ui.small_button(tr("Jump")).clicked() {
                                        jump = Some(g.source.jump_target());
                                    }
                                }
                                None => {
                                    ui.label("-");
                                    ui.label("-");
                                    ui.label("");
                                }
                            }
                            ui.end_row();
                        }
                    });
            }
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Cross-combination envelope table")).clicked() {
                    open_table = true;
                }
            });
            ui.label(theme::small(tr(
                "Partial: moving-load station source, plate / solid envelope sources and in-member \u{3be} governing are not shown (end-force components only). Add / ABS / SRSS combinations have no governing source.",
            )));
        });
    app.results_view.envelope_dialog = open;
    app.results_view.env_combo = combo_id;
    app.results_view.env_side_min = side_min;
    if open_table {
        app.open_table(super::panes::TableKind::ResultEnvelope);
    }
    if let Some((kind, target)) = jump {
        match kind {
            ActiveResult::Case => {
                app.project
                    .set_active_case(viewport_poc::edit_model::LoadCaseId(target));
            }
            ActiveResult::Combination => {
                app.project
                    .set_active_combination(viewport_poc::edit_model::LoadCaseId(target));
            }
            other => app.project.set_active_dynamic(other, target),
        }
    }
}

// ── Dialogs ──────────────────────────────────────────────────────────────

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    cs_dialog(app, ctx);
    legend_dialog(app, ctx);
    probe_dialog(app, ctx);
    section_dialog(app, ctx);
    envelope_dialog(app, ctx);
    compare_dialog(app, ctx);
    external_dialog(app, ctx);
    sanity_dialog(app, ctx);
}

/// PP4a dual-model comparison dialog: reference model load + solve
/// (background job slot, editing locked), case/combination mapping,
/// diff summary + top rows, unmatched / coordinate warnings, diff
/// cloud controls and CSV export.
fn compare_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    use viewport_poc::model_compare as mc;
    if !app.results_view.compare_dialog {
        return;
    }
    app.refresh_compare();
    let mut settings = app.compare_settings();
    let settings_before = settings.clone();
    if app.results_view.compare_path_text.is_none() {
        app.results_view.compare_path_text = Some(settings.reference_path.clone());
    }
    let mut path_text = app
        .results_view
        .compare_path_text
        .clone()
        .unwrap_or_default();
    let current = app.project.analysis_status() == AnalysisStatus::Current;
    let cur_choices: Vec<mc::ResultChoice> = match app.project.analysis.as_ref() {
        Some(an) if current => mc::result_choices(an),
        _ => Vec::new(),
    };
    let ref_choices: Vec<mc::ResultChoice> = match app.results_view.compare.as_ref() {
        Some(s) => mc::result_choices(&s.analysis),
        None => Vec::new(),
    };
    let matched = mc::auto_match(&cur_choices, &ref_choices, &settings.case_map);
    let chosen = app.compare_choices();
    let mut open = true;
    let mut load_solve = false;
    let mut browse = false;
    let mut export = false;
    let mut open_legend = false;
    let mut clear_cloud = false;
    // (current choice, new reference choice) manual mapping edit.
    let mut remap: Option<(mc::ResultChoice, Option<mc::ResultChoice>)> = None;
    let mut pick_pair: Option<(mc::ResultChoice, mc::ResultChoice)> = None;
    let id = egui::Id::unique("nx_model_compare_dialog");
    egui::Window::new(trs(RvCmd::ModelCompare.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(760.0, 120.0))
        .dockable(ctx, id, trs(RvCmd::ModelCompare.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_width(640.0);
            ui.add(egui::Label::new(theme::small(tr(
                "Reference .saproject is solved in memory (no results stored) and diffed by entity id; only path, mapping and tolerances are saved.",
            ))).wrap());
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Reference model"));
                ui.add(
                    egui::TextEdit::singleline(&mut path_text)
                        .desired_width(260.0)
                        .hint_text("reference.saproject"),
                );
                if ui.button(tr("Browse…")).clicked() {
                    browse = true;
                }
                if ui
                    .add_enabled(!path_text.trim().is_empty(), egui::Button::new(tr("Load & solve reference")))
                    .clicked()
                {
                    load_solve = true;
                }
            });
            match &app.results_view.compare {
                Some(s) => ui.label(theme::small(trf!(
                    "Reference solved: {} ({} nodes, {} elements)",
                    "参考模型已求解：{}（{} 节点，{} 单元）",
                    s.path.display(),
                    s.model.nodes().len(),
                    s.model.members().len()
                ))),
                None => ui.label(theme::small(tr("No reference model loaded yet."))),
            };
            if !current {
                ui.colored_label(
                    ui.visuals().warn_fg_color,
                    tr("Current model has no current analysis — run the analysis first (loading the reference also solves the current model when stale)."),
                );
            }
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Coordinate tolerance (mm)"));
                let mut mm = settings.coord_tol * 1000.0;
                if ui
                    .add(egui::DragValue::new(&mut mm).range(0.0..=1000.0).speed(0.1))
                    .changed()
                {
                    settings.coord_tol = mm / 1000.0;
                }
                ui.label(tr("Relative floor, displacement (mm)"));
                let mut fmm = settings.rel_floor_disp * 1000.0;
                if ui
                    .add(egui::DragValue::new(&mut fmm).range(0.0..=1000.0).speed(0.001))
                    .changed()
                {
                    settings.rel_floor_disp = fmm / 1000.0;
                }
                ui.label(tr("Relative floor, force (N)"));
                ui.add(
                    egui::DragValue::new(&mut settings.rel_floor_force)
                        .range(0.0..=1e9)
                        .speed(1.0),
                );
                if ui
                    .add_enabled(!settings.is_default(), egui::Button::new(tr("Defaults")))
                    .clicked()
                {
                    let path = settings.reference_path.clone();
                    settings = mc::CompareSettings {
                        reference_path: path,
                        ..Default::default()
                    };
                }
            });
            if cur_choices.is_empty() || ref_choices.is_empty() {
                ui.label(theme::small(tr(
                    "Case / combination mapping appears once both models are solved.",
                )));
                return;
            }
            ui.separator();
            ui.strong(tr("Result mapping (current → reference)"));
            ui.add(egui::Label::new(theme::small(tr(
                "Auto-matched by name, then id; edit a row to override (saved by name). Click a row to diff that pair.",
            ))).wrap());
            egui::Grid::new("compare_map_grid")
                .num_columns(3)
                .spacing([10.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for (i, c) in cur_choices.iter().enumerate() {
                        let is_chosen = chosen
                            .as_ref()
                            .is_some_and(|(cc, _)| cc.kind == c.kind && cc.id == c.id);
                        if ui
                            .selectable_label(is_chosen, c.label())
                            .on_hover_text(tr("Diff this pair"))
                            .clicked()
                            && let Some(r) = &matched[i]
                        {
                            pick_pair = Some((c.clone(), r.clone()));
                        }
                        ui.label("→");
                        let mut sel: Option<mc::ResultChoice> = matched[i].clone();
                        let before = sel.clone();
                        egui::ComboBox::from_id_salt(("compare_map", c.kind.tag(), c.id))
                            .selected_text(
                                sel.as_ref()
                                    .map(|r| r.label())
                                    .unwrap_or_else(|| tr("(unmatched)").to_string()),
                            )
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut sel, None, tr("(unmatched)"));
                                for r in ref_choices.iter().filter(|r| r.kind == c.kind) {
                                    ui.selectable_value(
                                        &mut sel,
                                        Some(r.clone()),
                                        r.label(),
                                    );
                                }
                            });
                        if sel != before {
                            remap = Some((c.clone(), sel));
                        }
                        ui.end_row();
                    }
                });
            let Some(cache) = &app.results_view.compare_cache else {
                ui.label(theme::small(tr("No matched result pair to diff.")));
                return;
            };
            ui.separator();
            ui.strong(trf!(
                "Difference: {} vs reference {}",
                "差异：{} 对参考 {}",
                cache.cur_label,
                cache.ref_label
            ));
            for g in mc::DiffGroup::ALL {
                let s = cache.report.summary(g);
                let fmt_row = |r: &Option<mc::DiffRow>| match r {
                    Some(r) => format!(
                        "#{} {} {:+.4e} ({:+.2}%)",
                        r.id, r.component, r.abs_diff, r.rel_pct
                    ),
                    None => "-".to_string(),
                };
                ui.add(egui::Label::new(theme::small(format!(
                    "{}: {} — {} {} · {} {}",
                    trs(g.label()),
                    trf!("{} rows", "{} 行", s.n_rows),
                    tr("max |abs|"),
                    fmt_row(&s.max_abs),
                    tr("max |rel|"),
                    fmt_row(&s.max_rel)
                ))).wrap());
            }
            for k in mc::EntityKind::ALL {
                let m = cache.report.mapping.kind(k);
                if !m.only_current.is_empty() || !m.only_reference.is_empty() {
                    ui.add(egui::Label::new(egui::RichText::new(trf!(
                            "{}: {} matched, only current {:?}, only reference {:?}",
                            "{}：{} 匹配，仅当前 {:?}，仅参考 {:?}",
                            trs(k.label()),
                            m.matched.len(),
                            m.only_current,
                            m.only_reference
                        )).color(ui.visuals().warn_fg_color)).wrap());
                }
            }
            for (nid, d) in cache.report.mapping.coord_mismatch.iter().take(10) {
                ui.colored_label(
                    ui.visuals().warn_fg_color,
                    trf!(
                        "Node {} coordinates differ by {:.3} mm (same id, still diffed)",
                        "节点 {} 坐标相差 {:.3} mm（同号，仍参与对比）",
                        nid,
                        d * 1000.0
                    ),
                );
            }
            ui.strong(tr("Largest relative differences"));
            egui::Grid::new("compare_top_grid")
                .num_columns(6)
                .spacing([10.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Group", "ID", "Component", "Current", "Reference", "Diff (rel)"] {
                        ui.label(theme::small(tr(h)));
                    }
                    ui.end_row();
                    for r in cache.report.top_by_rel(15) {
                        ui.label(theme::small(trs(r.group.label())));
                        ui.label(theme::mono(r.id.to_string()));
                        ui.label(theme::mono(&r.component));
                        ui.label(theme::mono(format!("{:.6e}", r.current)));
                        ui.label(theme::mono(format!("{:.6e}", r.reference)));
                        ui.label(theme::mono(format!("{:+.4e} ({:+.2}%)", r.abs_diff, r.rel_pct)));
                        ui.end_row();
                    }
                });
            ui.separator();
            ui.strong(tr("Diff cloud"));
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut app.results_view.compare_cloud, tr("Show diff cloud"));
                ui.radio_value(&mut app.results_view.compare_percent, true, tr("Relative %"));
                ui.radio_value(&mut app.results_view.compare_percent, false, tr("Absolute (SI)"));
                if ui.button(tr("Legend…")).clicked() {
                    open_legend = true;
                }
                if app.results_view.compare_cloud && ui.button(tr("Hide cloud")).clicked() {
                    clear_cloud = true;
                }
            });
            ui.horizontal_wrapped(|ui| {
                let field_label = match app.results_view.compare_field {
                    CompareFieldKind::Node(f) => trs(&f.label()).to_string(),
                    CompareFieldKind::Plate(i) => format!(
                        "{} {}",
                        tr("Plate"),
                        trs(shell_component_label(
                            PLATE_COMPONENTS[i.min(PLATE_COMPONENTS.len() - 1)]
                        ))
                    ),
                    CompareFieldKind::Solid(i) => format!(
                        "{} {}",
                        tr("Solid"),
                        trs(solid_component_label(
                            SolidComponent::ALL[i.min(SolidComponent::ALL.len() - 1)]
                        ))
                    ),
                    CompareFieldKind::MemberForce => tr("Element end forces (governing)").to_string(),
                };
                egui::ComboBox::from_id_salt("compare_field")
                    .selected_text(field_label)
                    .show_ui(ui, |ui| {
                        use mc::DiffField as DF;
                        for f in [
                            DF::DisplacementMag,
                            DF::Displacement(0),
                            DF::Displacement(1),
                            DF::Displacement(2),
                            DF::Displacement(3),
                            DF::Displacement(4),
                            DF::Displacement(5),
                            DF::Reaction(0),
                            DF::Reaction(1),
                            DF::Reaction(2),
                            DF::Reaction(3),
                            DF::Reaction(4),
                            DF::Reaction(5),
                        ] {
                            ui.selectable_value(
                                &mut app.results_view.compare_field,
                                CompareFieldKind::Node(f),
                                trs(&f.label()),
                            );
                        }
                        for (i, c) in PLATE_COMPONENTS.iter().enumerate() {
                            ui.selectable_value(
                                &mut app.results_view.compare_field,
                                CompareFieldKind::Plate(i),
                                format!("{} {}", tr("Plate"), trs(shell_component_label(*c))),
                            );
                        }
                        for (i, c) in SolidComponent::ALL.iter().enumerate() {
                            ui.selectable_value(
                                &mut app.results_view.compare_field,
                                CompareFieldKind::Solid(i),
                                format!("{} {}", tr("Solid"), trs(solid_component_label(*c))),
                            );
                        }
                        ui.selectable_value(
                            &mut app.results_view.compare_field,
                            CompareFieldKind::MemberForce,
                            tr("Element end forces (governing)"),
                        );
                    });
            });
            ui.add(egui::Label::new(theme::small(tr(
                "Legend defaults to vertical on the right, symmetric ±, magenta out-of-range. Plate / solid fields exist only for cases and Add combinations (envelope fold clears them — shown as no value).",
            ))).wrap());
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Export diff CSV…")).clicked() {
                    export = true;
                }
            });
            ui.add(egui::Label::new(theme::small(tr(
                "Partial: cases + combinations only (response spectrum / moving / construction stage deferred); design-utilisation diff deferred; no coordinate/topology fallback matching — unmatched ids are listed above.",
            ))).wrap());
        });
    app.results_view.compare_dialog = open;
    app.results_view.compare_path_text = Some(path_text.clone());
    if settings != settings_before {
        app.snapview.named.compare = settings.sanitised();
    }
    if browse
        && let Some(p) = rfd::FileDialog::new()
            .set_title(tr("Reference model"))
            .add_filter("Apus project", &["saproject"])
            .pick_file()
    {
        app.results_view.compare_path_text = Some(p.display().to_string());
    }
    if load_solve {
        let path = std::path::PathBuf::from(path_text.trim());
        match viewport_poc::persistence::load_project_with_section(&path) {
            Ok(loaded) => {
                let mut s = app.compare_settings();
                s.reference_path = path.display().to_string();
                app.snapview.named.compare = s;
                app.results_view.compare_pending = Some((path, loaded.model));
                app.start_job(super::super::jobs::JobKind::ModelCompare);
            }
            Err(e) => app.messages.push(AppMessage::error(trf!(
                "Reference model load failed: {e}",
                "参考模型加载失败：{e}"
            ))),
        }
    }
    if let Some((c, r)) = pick_pair {
        app.results_view.compare_cur = Some((c.kind, c.id));
        app.results_view.compare_ref = Some((r.kind, r.id));
    }
    if let Some((c, sel)) = remap {
        let mut s = app.compare_settings();
        s.case_map
            .retain(|e| !(e.kind == c.kind.tag() && e.current == c.name));
        if let Some(r) = &sel {
            s.case_map.push(mc::CaseMapEntry {
                kind: c.kind.tag().to_string(),
                current: c.name.clone(),
                reference: r.name.clone(),
            });
            app.results_view.compare_cur = Some((c.kind, c.id));
            app.results_view.compare_ref = Some((r.kind, r.id));
        }
        app.snapview.named.compare = s;
    }
    if clear_cloud {
        app.results_view.compare_cloud = false;
    }
    if open_legend {
        app.results_view.legend_key = Some(mc::COMPARE_LEGEND_KEY.to_string());
        app.results_view.legend_dialog = true;
    }
    if export && let Some(cache) = &app.results_view.compare_cache {
        let csv = mc::diff_csv(&cache.report, &cache.cur_label, &cache.ref_label);
        export_csv(app, "model-compare.csv", &csv);
    }
    app.refresh_compare();
}

/// PP4b: recompute the external diff report from the loaded table.
fn refresh_external(app: &mut ViewportApp) {
    use viewport_poc::external_compare as xc;
    let (Some(model), Some(table), Some(mapping)) = (
        app.project.model.as_ref(),
        app.results_view.external_table.as_ref(),
        app.results_view.external_mapping.as_ref(),
    ) else {
        app.results_view.external_report = None;
        return;
    };
    if app.project.analysis_status() != AnalysisStatus::Current {
        app.results_view.external_report = None;
        return;
    }
    let Some(result) = app.project.analysis_result() else {
        app.results_view.external_report = None;
        return;
    };
    let s = app.snapview.named.external.clone().sanitised();
    app.results_view.external_report = Some(xc::compare_external(
        model, result, table, mapping, &s.units, &s.compare,
    ));
}

/// PP4b external result comparison dialog: load a CSV/TSV/text table
/// (UTF-8 / GBK), map columns by header name, convert units to SI and
/// diff against the active result by entity id.
fn external_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    use viewport_poc::external_compare as xc;
    use viewport_poc::units::{ForceUnit, LengthUnit};
    if !app.results_view.external_dialog {
        return;
    }
    let mut settings = app.snapview.named.external.clone().sanitised();
    let settings_before = settings.clone();
    let mut path_text = app.results_view.external_path_text.clone();
    let current = app.project.analysis_status() == AnalysisStatus::Current;
    let mut open = true;
    let mut browse = false;
    let mut load = false;
    let mut export = false;
    let mut mapping_changed = false;
    let id = egui::Id::unique("nx_external_compare_dialog");
    egui::Window::new(trs(RvCmd::ExternalCompare.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(720.0, 110.0))
        .dockable(ctx, id, trs(RvCmd::ExternalCompare.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_width(640.0);
            ui.add(egui::Label::new(theme::small(tr(
                "Compare the active result against an external table (MIDAS / SAP / Excel export, UTF-8 or GBK). Columns map by header name; values convert to SI; entities match by id.",
            ))).wrap());
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("External table"));
                ui.add(
                    egui::TextEdit::singleline(&mut path_text)
                        .desired_width(260.0)
                        .hint_text("results.csv"),
                );
                if ui.button(tr("Browse…")).clicked() {
                    browse = true;
                }
                if ui
                    .add_enabled(!path_text.trim().is_empty(), egui::Button::new(tr("Load table")))
                    .clicked()
                {
                    load = true;
                }
            });
            if let Some(e) = &app.results_view.external_error {
                ui.colored_label(ui.visuals().error_fg_color, e.clone());
            }
            if !current {
                ui.colored_label(
                    ui.visuals().warn_fg_color,
                    tr("Current model has no current analysis — run the analysis first."),
                );
            }
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Skip rows"));
                ui.add(egui::DragValue::new(&mut settings.table.skip_rows).range(0..=50));
                ui.label(tr("Delimiter"));
                egui::ComboBox::from_id_salt("ext_delim")
                    .selected_text(trs(settings.table.delimiter.label()))
                    .show_ui(ui, |ui| {
                        for d in xc::Delimiter::ALL {
                            ui.selectable_value(&mut settings.table.delimiter, d, trs(d.label()));
                        }
                    });
                ui.checkbox(&mut settings.table.skip_unit_row, tr("Unit row under header"));
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("External units"));
                egui::ComboBox::from_id_salt("ext_force")
                    .selected_text(settings.units.force.symbol())
                    .show_ui(ui, |ui| {
                        for u in ForceUnit::ALL {
                            ui.selectable_value(&mut settings.units.force, u, u.symbol());
                        }
                    });
                egui::ComboBox::from_id_salt("ext_length")
                    .selected_text(settings.units.length.symbol())
                    .show_ui(ui, |ui| {
                        for u in LengthUnit::ALL {
                            ui.selectable_value(&mut settings.units.length, u, u.symbol());
                        }
                    });
                egui::ComboBox::from_id_salt("ext_angle")
                    .selected_text(settings.units.angle.symbol())
                    .show_ui(ui, |ui| {
                        for u in xc::AngleUnit::ALL {
                            ui.selectable_value(&mut settings.units.angle, u, u.symbol());
                        }
                    });
                ui.checkbox(&mut settings.compare.use_unit_hints, tr("Header unit hints win"));
                ui.label(tr("ID offset"));
                ui.add(egui::DragValue::new(&mut settings.compare.id_offset).range(-100000..=100000));
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Relative floor, displacement (mm)"));
                let mut fmm = settings.compare.rel_floor_disp * 1000.0;
                if ui
                    .add(egui::DragValue::new(&mut fmm).range(0.0..=1000.0).speed(0.001))
                    .changed()
                {
                    settings.compare.rel_floor_disp = fmm / 1000.0;
                }
                ui.label(tr("Relative floor, force (N)"));
                ui.add(
                    egui::DragValue::new(&mut settings.compare.rel_floor_force)
                        .range(0.0..=1e9)
                        .speed(1.0),
                );
                if ui
                    .add_enabled(!settings.is_default(), egui::Button::new(tr("Defaults")))
                    .clicked()
                {
                    settings = xc::ExternalCompareViewSettings::default();
                }
            });
            let (Some(table), Some(mapping)) = (
                app.results_view.external_table.clone(),
                app.results_view.external_mapping.clone(),
            ) else {
                ui.label(theme::small(tr("No external table loaded yet.")));
                return;
            };
            ui.separator();
            ui.label(theme::small(trf!(
                "Table: {} ({} rows, header line {})",
                "表格：{}（{} 行，表头第 {} 行）",
                app.results_view.external_name,
                table.rows.len(),
                table.header_line
            )));
            for w in &table.warnings {
                ui.colored_label(ui.visuals().warn_fg_color, theme::small(w.clone()));
            }
            ui.strong(tr("Column mapping (saved by header name)"));
            let mut mapping = mapping;
            egui::Grid::new("ext_map_grid")
                .num_columns(3)
                .spacing([10.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for h in &table.headers {
                        ui.label(theme::mono(&h.raw));
                        ui.label("→");
                        let mut sel = mapping.columns.get(h.index).copied().flatten();
                        let before = sel;
                        egui::ComboBox::from_id_salt(("ext_map", h.index))
                            .selected_text(
                                sel.map(|f| f.label())
                                    .unwrap_or_else(|| tr("(ignore)").to_string()),
                            )
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut sel, None, tr("(ignore)"));
                                for f in xc::ExternalField::all() {
                                    ui.selectable_value(&mut sel, Some(f), f.label());
                                }
                            });
                        if sel != before {
                            mapping.set(h.index, sel);
                            mapping_changed = true;
                        }
                        ui.end_row();
                    }
                });
            if mapping_changed {
                settings.preset = Some(xc::ColumnMappingPreset::from_mapping(
                    "external",
                    &table,
                    &mapping,
                ));
                app.results_view.external_mapping = Some(mapping);
            }
            let Some(report) = &app.results_view.external_report else {
                ui.label(theme::small(tr(
                    "Load a table and run the analysis to see differences.",
                )));
                return;
            };
            ui.separator();
            for g in viewport_poc::model_compare::DiffGroup::ALL {
                let s = report.summary(g);
                let fmt_row = |r: &Option<viewport_poc::model_compare::DiffRow>| match r {
                    Some(r) => format!("#{} {} {:+.4e} ({:+.2}%)", r.id, r.component, r.abs_diff, r.rel_pct),
                    None => "-".to_string(),
                };
                ui.add(egui::Label::new(theme::small(format!(
                    "{}: {} — {} {} · {} {}",
                    trs(g.label()),
                    trf!("{} rows", "{} 行", s.n_rows),
                    tr("max |abs|"),
                    fmt_row(&s.max_abs),
                    tr("max |rel|"),
                    fmt_row(&s.max_rel)
                ))).wrap());
            }
            for (label, ids) in [
                (tr("Unmatched external nodes"), &report.unmatched_external_nodes),
                (tr("Unmatched external elements"), &report.unmatched_external_members),
                (tr("Nodes missing externally"), &report.missing_internal_nodes),
                (tr("Elements missing externally"), &report.missing_internal_members),
            ] {
                if !ids.is_empty() {
                    ui.colored_label(
                        ui.visuals().warn_fg_color,
                        trf!("{}: {:?}", "{}：{:?}", label, ids),
                    );
                }
            }
            for w in report.warnings.iter().take(8) {
                ui.colored_label(ui.visuals().warn_fg_color, theme::small(w.clone()));
            }
            ui.strong(tr("Largest relative differences"));
            egui::Grid::new("ext_top_grid")
                .num_columns(6)
                .spacing([10.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Group", "ID", "Component", "Current", "External", "Diff (rel)"] {
                        ui.label(theme::small(tr(h)));
                    }
                    ui.end_row();
                    for r in report.top_by_rel(15) {
                        ui.label(theme::small(trs(r.group.label())));
                        ui.label(theme::mono(r.id.to_string()));
                        ui.label(theme::mono(&r.component));
                        ui.label(theme::mono(format!("{:.6e}", r.current)));
                        ui.label(theme::mono(format!("{:.6e}", r.reference)));
                        ui.label(theme::mono(format!("{:+.4e} ({:+.2}%)", r.abs_diff, r.rel_pct)));
                        ui.end_row();
                    }
                });
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Export diff CSV…")).clicked() {
                    export = true;
                }
            });
            ui.add(egui::Label::new(theme::small(tr(
                "Partial: node displacements/reactions + element end forces only (plate/solid deferred); external sign and local-axis conventions are taken as exported; no xlsx.",
            ))).wrap());
        });
    app.results_view.external_dialog = open;
    app.results_view.external_path_text = path_text.clone();
    if settings != settings_before {
        app.snapview.named.external = settings.clone().sanitised();
        refresh_external(app);
    }
    if browse
        && let Some(p) = rfd::FileDialog::new()
            .set_title(tr("External table"))
            .add_filter("Table", &["csv", "tsv", "txt"])
            .pick_file()
    {
        app.results_view.external_path_text = p.display().to_string();
    }
    if load {
        let path = std::path::PathBuf::from(path_text.trim());
        match std::fs::read(&path) {
            Ok(bytes) => {
                let decoded = xc::decode_text_bytes(&bytes);
                let s = app.snapview.named.external.clone().sanitised();
                match xc::read_generic_table(&decoded.text, &s.table) {
                    Ok(table) => {
                        let mapping = match &s.preset {
                            Some(p) => p.apply(&table),
                            None => xc::ColumnMapping::auto(&table),
                        };
                        let mut s2 = s.clone();
                        s2.units = xc::suggest_units(&table, &mapping);
                        app.snapview.named.external = s2;
                        app.results_view.external_name = path
                            .file_name()
                            .map(|n| n.to_string_lossy().into_owned())
                            .unwrap_or_else(|| path.display().to_string());
                        app.results_view.external_table = Some(table);
                        app.results_view.external_mapping = Some(mapping);
                        app.results_view.external_error = None;
                        app.messages.push(AppMessage::info(trf!(
                            "External table loaded ({} encoding)",
                            "外部表格已加载（{} 编码）",
                            decoded.encoding.label()
                        )));
                        refresh_external(app);
                    }
                    Err(e) => app.results_view.external_error = Some(e),
                }
            }
            Err(e) => {
                app.results_view.external_error = Some(trf!("read failed: {e}", "读取失败：{e}"))
            }
        }
    }
    if export && let Some(report) = &app.results_view.external_report {
        let csv = xc::external_diff_csv(report, "current", &app.results_view.external_name);
        export_csv(app, "external-compare.csv", &csv);
    }
}

/// PP4b result sanity checks dialog: equilibrium balance, magnitude
/// outliers and adjacency jumps of the active result (hints only).
fn sanity_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    use std::hash::{Hash, Hasher};
    if !app.results_view.sanity_dialog {
        return;
    }
    let mut settings = app.snapview.named.external.clone().sanitised();
    let settings_before = settings.clone();
    let current = app.project.analysis_status() == AnalysisStatus::Current;
    // Refresh the cached report when model/result/thresholds change.
    let mut h = std::collections::hash_map::DefaultHasher::new();
    app.project
        .model
        .as_ref()
        .map(|m| m.revision())
        .hash(&mut h);
    app.project.active_result_id().0.hash(&mut h);
    format!("{:?}", app.project.active_result_kind()).hash(&mut h);
    format!("{:?}", settings.sanity).hash(&mut h);
    let key = h.finish();
    if current
        && !app
            .results_view
            .sanity_cache
            .as_ref()
            .is_some_and(|(k, _)| *k == key)
        && let (Some(model), Some(result)) =
            (app.project.model.as_ref(), app.project.analysis_result())
    {
        let report = viewport_poc::sanity::sanity_check(model, result, &settings.sanity);
        app.results_view.sanity_cache = Some((key, report));
    }
    let mut open = true;
    let mut select_node: Option<u32> = None;
    let id = egui::Id::unique("nx_sanity_dialog");
    egui::Window::new(trs(RvCmd::SanityCheck.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(740.0, 130.0))
        .dockable(ctx, id, trs(RvCmd::SanityCheck.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_width(620.0);
            ui.add(egui::Label::new(theme::small(tr(
                "Hints only — nothing is changed. Balance uses the solver applied-load resultant against constrained reactions (cases and Add combinations; envelope/SRSS results are not checked).",
            ))).wrap());
            if !current {
                ui.colored_label(
                    ui.visuals().warn_fg_color,
                    tr("Current model has no current analysis — run the analysis first."),
                );
                return;
            }
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Balance tolerance"));
                ui.add(
                    egui::DragValue::new(&mut settings.sanity.balance_tol)
                        .range(0.0..=0.1)
                        .speed(1e-7),
                );
                ui.label(tr("Outlier ratio"));
                ui.add(
                    egui::DragValue::new(&mut settings.sanity.outlier_ratio)
                        .range(1.0..=1000.0)
                        .speed(0.5),
                );
                ui.label(tr("Jump ratio"));
                ui.add(
                    egui::DragValue::new(&mut settings.sanity.jump_ratio)
                        .range(1.0..=1000.0)
                        .speed(0.5),
                );
            });
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut settings.sanity.suppress_supports, tr("Suppress at supports"));
                ui.checkbox(&mut settings.sanity.suppress_releases, tr("Suppress at releases"));
                ui.checkbox(
                    &mut settings.sanity.suppress_section_change,
                    tr("Suppress at section changes"),
                );
            });
            let Some((_, report)) = &app.results_view.sanity_cache else {
                ui.label(theme::small(tr("No sanity report yet.")));
                return;
            };
            ui.separator();
            ui.strong(tr("Equilibrium balance"));
            let b = &report.balance;
            match b.passed {
                Some(true) => {
                    ui.colored_label(
                        egui::Color32::from_rgb(60, 160, 60),
                        trf!(
                            "Balanced: relative force residual {:.3e}, moment {:.3e}",
                            "平衡：力相对残差 {:.3e}，力矩 {:.3e}",
                            b.rel_force.unwrap_or(0.0),
                            b.rel_moment.unwrap_or(0.0)
                        ),
                    );
                }
                Some(false) => {
                    ui.colored_label(
                        ui.visuals().error_fg_color,
                        trf!(
                            "NOT balanced: relative force residual {:.3e}, moment {:.3e} (tolerance {:.1e})",
                            "不平衡：力相对残差 {:.3e}，力矩 {:.3e}（容差 {:.1e}）",
                            b.rel_force.unwrap_or(0.0),
                            b.rel_moment.unwrap_or(0.0),
                            b.tol
                        ),
                    );
                }
                None => {
                    ui.colored_label(
                        ui.visuals().warn_fg_color,
                        tr("Not checked: this result carries no applied-load resultant."),
                    );
                }
            }
            if !b.note.is_empty() {
                ui.label(theme::small(b.note.clone()));
            }
            if let (Some(a), Some(r)) = (b.applied, b.residual) {
                ui.label(theme::mono(format!(
                    "ΣF applied [{:.6e}, {:.6e}, {:.6e}]  residual [{:.6e}, {:.6e}, {:.6e}]",
                    a[0], a[1], a[2], r[0], r[1], r[2]
                )));
            }
            ui.separator();
            ui.strong(trf!(
                "Magnitude outliers ({})",
                "量级异常（{}）",
                report.outliers.len()
            ));
            egui::Grid::new("sanity_out_grid")
                .num_columns(5)
                .spacing([10.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for o in report.outliers.iter().take(15) {
                        ui.label(theme::small(trs(o.group.label())));
                        if ui
                            .selectable_label(false, format!("#{}", o.id))
                            .on_hover_text(tr("Select"))
                            .clicked()
                        {
                            select_node = Some(o.id);
                        }
                        ui.label(theme::mono(&o.component));
                        ui.label(theme::mono(format!("{:.6e}", o.value)));
                        ui.label(theme::mono(format!("{:.1}× median", o.ratio)));
                        ui.end_row();
                    }
                });
            ui.separator();
            ui.strong(trf!(
                "Adjacency jumps ({})",
                "邻接突变（{}）",
                report.jumps.len()
            ));
            egui::Grid::new("sanity_jump_grid")
                .num_columns(5)
                .spacing([10.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for j in report.jumps.iter().take(15) {
                        if ui
                            .selectable_label(false, format!("node #{}", j.node_id))
                            .on_hover_text(tr("Select"))
                            .clicked()
                        {
                            select_node = Some(j.node_id);
                        }
                        ui.label(theme::mono(format!("#{} / #{}", j.member_a, j.member_b)));
                        ui.label(theme::mono(&j.component));
                        ui.label(theme::mono(format!("{:.6e} / {:.6e}", j.value_a, j.value_b)));
                        ui.label(theme::mono(format!("{:.1}×", j.ratio)));
                        ui.end_row();
                    }
                });
            ui.add(egui::Label::new(theme::small(tr(
                "Legitimate discontinuities (point loads, releases, section changes, supports) can appear here; suppression toggles above hide the common ones.",
            ))).wrap());
        });
    app.results_view.sanity_dialog = open;
    if settings != settings_before {
        app.snapview.named.external = settings.sanitised();
    }
    if let Some(nid) = select_node {
        app.selected.clear();
        app.selected.add_node(viewport_poc::edit_model::NodeId(nid));
    }
}

fn cs_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.results_view.cs_dialog {
        return;
    }
    let mut open = true;
    let mut o = app.cs_view_options();
    let before = o;
    let id = egui::Id::unique("nx_cs_view_options");
    egui::Window::new(trs(RvCmd::CsViewOptions.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 160.0))
        .dockable(ctx, id, trs(RvCmd::CsViewOptions.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(420.0);
            ui.label(egui::RichText::new(tr("Inactive elements")).strong());
            ui.horizontal_wrapped(|ui| {
                for s in InactiveStyle::ALL {
                    ui.radio_value(&mut o.inactive_style, s, trs(s.label()));
                }
            });
            ui.checkbox(&mut o.show_unborn, tr("Show not-yet-activated groups"))
                .on_hover_text(tr("Off: elements activated in a later stage are hidden; removed elements still follow the style above"));
            ui.checkbox(&mut o.highlight_new, tr("Highlight active / newly activated elements"))
                .on_hover_text(tr("Green outline: active; yellow: activated in the shown stage"));
            ui.separator();
            ui.label(egui::RichText::new(tr("Displayed result")).strong());
            ui.horizontal_wrapped(|ui| {
                for s in StageResultSource::ALL {
                    ui.radio_value(&mut o.result_source, s, trs(s.label()));
                }
            });
            ui.label(theme::small(tr(
                "Stage total = cumulative result at the step (same as clicking the step in the Construction Stage dialog); increment = change since the previous step; final = last stage, whatever step is shown.",
            )));
            ui.separator();
            ui.label(theme::small(tr(
                "Display only: nothing is re-analysed. Saved in the project file. Option set and defaults are GUI choices (partial: Civil NX dialog content not verified).",
            )));
            if ui.add_enabled(!o.is_default(), egui::Button::new(tr("Defaults"))).clicked() {
                o = CsViewOptions::default();
            }
        });
    if o != before {
        let src_changed = o.result_source != before.result_source;
        app.snapview.named.cs = o;
        app.sync_stage_display();
        if src_changed {
            let tl = app.stage_timeline();
            if let Some(i) = app.stage_slider_pos(&tl)
                && app.project.active_result_kind() == ActiveResult::Stage
            {
                app.stage_go(i);
            }
        }
    }
    app.results_view.cs_dialog = open;
}

fn legend_label(key: &str) -> String {
    if key == viewport_poc::model_compare::COMPARE_LEGEND_KEY {
        return tr("Dual-model diff cloud").to_string();
    }
    if key == viewport_poc::surface_spring::SOIL_PRESSURE_LEGEND_KEY {
        return tr("Soil pressure (compression +; negative = tension / lift-off)").to_string();
    }
    if key == rv::LEGEND_DISPLACEMENT {
        return tr("Displacement contour").to_string();
    }
    if let Some(c) = SolidComponent::ALL
        .into_iter()
        .find(|c| solid_key(*c) == key)
    {
        return trs(solid_component_label(c)).to_string();
    }
    match PLATE_COMPONENTS.into_iter().find(|c| plate_key(*c) == key) {
        Some(c) => trf!("Plate {}", "板 {}", trs(shell_component_label(c))),
        None => key.to_string(),
    }
}

fn legend_quantity(key: &str) -> Quantity {
    if key == viewport_poc::surface_spring::SOIL_PRESSURE_LEGEND_KEY {
        return Quantity::Stress;
    }
    if key == viewport_poc::model_compare::COMPARE_LEGEND_KEY {
        // Relative % by default (dimensionless); absolute mode is SI.
        return Quantity::None;
    }
    if let Some(c) = SolidComponent::ALL
        .into_iter()
        .find(|c| solid_key(*c) == key)
    {
        return solid_component_quantity(c);
    }
    PLATE_COMPONENTS
        .into_iter()
        .find(|c| plate_key(*c) == key)
        .map_or(Quantity::Length, shell_component_quantity)
}

fn legend_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.results_view.legend_dialog {
        return;
    }
    let key = app
        .results_view
        .legend_key
        .clone()
        .unwrap_or_else(|| app.current_legend_key());
    let mut sel = key.clone();
    let mut l = app.legend_for(&key);
    let before = l;
    let auto = app.auto_range(&key);
    let units = app.display_units();
    let qty = legend_quantity(&key);
    let mut reset_all = false;
    let mut open = true;
    let id = egui::Id::unique("nx_legend_dialog");
    egui::Window::new(trs(RvCmd::Legend.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 200.0))
        .dockable(ctx, id, trs(RvCmd::Legend.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(440.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Result"));
                egui::ComboBox::from_id_salt("nx_legend_key")
                    .selected_text(legend_label(&sel))
                    .show_ui(ui, |ui| {
                        let keys = std::iter::once(rv::LEGEND_DISPLACEMENT.to_string())
                            .chain(std::iter::once(
                                viewport_poc::model_compare::COMPARE_LEGEND_KEY.to_string(),
                            ))
                            .chain(std::iter::once(
                                viewport_poc::surface_spring::SOIL_PRESSURE_LEGEND_KEY
                                    .to_string(),
                            ))
                            .chain(PLATE_COMPONENTS.iter().map(|c| plate_key(*c)))
                            .chain(SolidComponent::ALL.iter().map(|c| solid_key(*c)));
                        for k in keys {
                            let lab = legend_label(&k);
                            ui.selectable_value(&mut sel, k, lab);
                        }
                    });
            });
            match auto {
                Some((a, b)) => ui.label(theme::small(trf!(
                    "Automatic range of the displayed result: {} … {} {}",
                    "当前结果的自动范围：{} … {} {}",
                    fmt_num(units.to_display(qty, a)),
                    fmt_num(units.to_display(qty, b)),
                    units.label(qty)
                ))),
                None => ui.label(theme::small(tr("No displayed result for this legend (settings still apply when it is shown)."))),
            };
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut l.manual, tr("Manual range (locked)"))
                    .on_hover_text(tr("The range stays fixed when the load case / stage changes"));
                if ui
                    .add_enabled(auto.is_some(), egui::Button::new(tr("Lock at current range")))
                    .clicked()
                    && let Some((a, b)) = auto
                {
                    l.lock_at(a, b);
                }
            });
            ui.add_enabled_ui(l.manual, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Min"));
                    ui.add(unit_drag(&mut l.min, units, qty).speed(0.01));
                    ui.label(tr("Max"));
                    ui.add(unit_drag(&mut l.max, units, qty).speed(0.01));
                });
                if l.manual && (l.max <= l.min || l.max.is_nan() || l.min.is_nan()) {
                    ui.colored_label(ui.visuals().warn_fg_color, tr("Max must exceed min — the automatic range is used"));
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut l.auto_divisions, tr("Automatic divisions"));
                ui.add_enabled_ui(!l.auto_divisions, |ui| {
                    ui.label(tr("Divisions"));
                    ui.add(egui::DragValue::new(&mut l.divisions).range(rv::LEGEND_DIVISIONS));
                });
            });
            ui.checkbox(&mut l.symmetric, tr("Symmetric range (± max |value|)"));
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Out-of-range values"));
                egui::ComboBox::from_id_salt("nx_legend_oor")
                    .selected_text(trs(l.out_of_range.label()))
                    .show_ui(ui, |ui| {
                        for o in OutOfRange::ALL {
                            ui.selectable_value(&mut l.out_of_range, o, trs(o.label()));
                        }
                    });
            });
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Orientation"));
                for o in LegendOrientation::ALL {
                    ui.radio_value(&mut l.orientation, o, trs(o.label()));
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Bar length (px)"));
                ui.add(
                    egui::DragValue::new(&mut l.length_px)
                        .range(rv::LEGEND_LENGTH_PX)
                        .speed(2.0),
                );
                ui.label(tr("Side offset (px)"));
                ui.add(
                    egui::DragValue::new(&mut l.offset_x)
                        .range(rv::LEGEND_OFFSET_PX)
                        .speed(1.0),
                );
                ui.label(tr("Top offset (px)"));
                ui.add(
                    egui::DragValue::new(&mut l.offset_y)
                        .range(rv::LEGEND_OFFSET_PX)
                        .speed(1.0),
                );
            });
            ui.label(theme::small(tr(
                "Vertical legends stack on the right (plate / solid above displacement) so they never overlap.",
            )));
            ui.label(theme::small(tr(
                "Per result type; saved in the project file. Defaults: vertical on the right, automatic range and ticks, clamp (GUI choices).",
            )));
            ui.horizontal_wrapped(|ui| {
                if ui.add_enabled(!l.is_default(), egui::Button::new(tr("Reset"))).clicked() {
                    l = LegendSettings::default();
                }
                if ui
                    .add_enabled(!app.snapview.named.legends.is_empty(), egui::Button::new(tr("Reset all legends")))
                    .clicked()
                {
                    reset_all = true;
                }
            });
        });
    if sel != key {
        app.results_view.legend_key = Some(sel);
    } else if l != before {
        app.snapview.named.set_legend(&key, l);
    }
    if reset_all {
        app.snapview.named.legends.clear();
    }
    app.results_view.legend_dialog = open;
}

// ── PP1 dialogs: probe + section-cut resultant ──────────────────────────

/// Parse `x,y,z; x,y,z; …` polyline points (model units).
fn parse_points(text: &str) -> Option<Vec<[f64; 3]>> {
    let mut out = Vec::new();
    for part in text.split(';') {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        let v: Vec<f64> = part
            .split(',')
            .map(|x| x.trim().parse::<f64>().ok())
            .collect::<Option<_>>()?;
        if v.len() != 3 || !v.iter().all(|x| x.is_finite()) {
            return None;
        }
        out.push([v[0], v[1], v[2]]);
    }
    (out.len() >= 2).then_some(out)
}

fn points_text(points: &[[f64; 3]]) -> String {
    points
        .iter()
        .map(|p| format!("{:.3},{:.3},{:.3}", p[0], p[1], p[2]))
        .collect::<Vec<_>>()
        .join("; ")
}

/// Default probe polyline: the scene bounding-box diagonal at mid-height
/// (on the plate surface of a flat plate model).
fn default_probe_points(app: &ViewportApp) -> Vec<[f64; 3]> {
    let Some(scene) = app.scene.as_ref() else {
        return vec![[0.0; 3], [1.0, 0.0, 0.0]];
    };
    let (min, max) = scene.bounding_box();
    let z = 0.5 * (min[2] + max[2]);
    // Inset 5 % so the ends stay on the surface.
    let ix = 0.05 * (max[0] - min[0]);
    let iy = 0.05 * (max[1] - min[1]);
    vec![[min[0] + ix, min[1] + iy, z], [max[0] - ix, max[1] - iy, z]]
}

/// Beam probe samples for the selected member (longest member when none
/// is selected): `(samples, member id, path)`.
fn probe_beam(
    app: &ViewportApp,
    n: usize,
) -> Option<(
    Vec<(f64, viewport_poc::scene::SectionForces3D)>,
    u32,
    Vec<[f64; 3]>,
)> {
    let (scene, r) = (app.scene.as_ref()?, app.analysis_result()?);
    let mi = app
        .selected
        .primary()
        .member_id()
        .and_then(|id| scene.member_index(id))
        .or_else(|| {
            (0..scene.n_members()).max_by(|&a, &b| {
                scene
                    .member_length(a)
                    .unwrap_or(0.0)
                    .total_cmp(&scene.member_length(b).unwrap_or(0.0))
            })
        })?;
    let samples = post_viz::sample_beam(scene, r, mi, n)?;
    let (ni, nj) = scene.member_nodes[mi];
    Some((
        samples,
        scene.member_ids[mi].0,
        vec![scene.node_positions[ni], scene.node_positions[nj]],
    ))
}

/// Polyline probe over the displayed plate / solid contour field:
/// `(samples, component label, quantity)`.
fn probe_polyline(
    app: &ViewportApp,
    points: &[[f64; 3]],
    n: usize,
) -> Option<(Vec<post_viz::ProbeSample>, String, Quantity)> {
    let (scene, r) = (app.scene.as_ref()?, app.analysis_result()?);
    if let Some(c) = app.plate_display.contour {
        let values = structural_analysis::nodal_averaged_shell_results(r, c);
        let faces = &app.plate_scene.plates;
        let samples = post_viz::sample_polyline(points, n, |p| {
            post_viz::surface_value(faces, &scene.node_positions, &values, p)
        });
        return Some((
            samples,
            trs(shell_component_label(c)).to_string(),
            shell_component_quantity(c),
        ));
    }
    let c = app.solid_display.contour?;
    let values = hover::nodal_averaged_solid_values(r, c, scene.node_positions.len());
    let faces = &app.solid_scene.faces;
    let samples = post_viz::sample_polyline(points, n, |p| {
        post_viz::surface_value(faces, &scene.node_positions, &values, p)
    });
    Some((
        samples,
        trs(solid_component_label(c)).to_string(),
        solid_component_quantity(c),
    ))
}

/// Save CSV text through a file dialog; report in Messages.
fn export_csv(app: &mut ViewportApp, file_name: &str, content: &str) {
    let picked = rfd::FileDialog::new()
        .set_title(tr("Save CSV"))
        .set_file_name(file_name)
        .add_filter("CSV", &["csv"])
        .save_file();
    let Some(path) = picked else { return };
    match std::fs::write(&path, content) {
        Ok(()) => app.messages.push(AppMessage::info(trf!(
            "CSV saved to {}",
            "CSV 已保存到 {}",
            path.display()
        ))),
        Err(e) => app.messages.push(AppMessage::error(trf!(
            "CSV export failed: {e}",
            "CSV 导出失败：{e}"
        ))),
    }
}

/// Small X-Y curve (axes, zero line, polyline, extrema dots).  Series
/// points are `(x, y)` in display units; `None` y breaks the line.
fn probe_plot(ui: &mut egui::Ui, series: &[(f64, Option<f64>)], x_label: &str, y_label: &str) {
    let pts: Vec<(f64, f64)> = series
        .iter()
        .filter_map(|(x, y)| y.map(|y| (*x, y)))
        .collect();
    if pts.len() < 2 {
        ui.label(theme::small(tr(
            "No samples on the surface / no result yet — run the analysis and check the probe path.",
        )));
        return;
    }
    let width = ui.available_width().clamp(320.0, 560.0);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(width, 200.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let (mut xmin, mut xmax, mut ymin, mut ymax) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for (x, y) in &pts {
        xmin = xmin.min(*x);
        xmax = xmax.max(*x);
        ymin = ymin.min(*y);
        ymax = ymax.max(*y);
    }
    if xmax <= xmin {
        xmax = xmin + 1.0;
    }
    if ymax <= ymin {
        ymax = ymin + 1.0;
    }
    let pad_x = 0.04 * (xmax - xmin);
    let pad_y = 0.12 * (ymax - ymin);
    let (xmin, xmax, ymin, ymax) = (xmin - pad_x, xmax + pad_x, ymin - pad_y, ymax + pad_y);
    let map = |x: f64, y: f64| {
        egui::pos2(
            rect.left() + ((x - xmin) / (xmax - xmin)) as f32 * rect.width(),
            rect.bottom() - ((y - ymin) / (ymax - ymin)) as f32 * rect.height(),
        )
    };
    let axis = ui.visuals().weak_text_color();
    painter.rect_stroke(
        rect,
        2.0,
        egui::Stroke::new(1.0, axis),
        egui::StrokeKind::Inside,
    );
    if ymin < 0.0 && ymax > 0.0 {
        painter.line_segment(
            [map(xmin, 0.0), map(xmax, 0.0)],
            egui::Stroke::new(0.5, axis),
        );
    }
    let col = egui::Color32::from_rgb(60, 140, 220);
    let mut prev: Option<egui::Pos2> = None;
    for (x, y) in series {
        match y {
            Some(y) => {
                let p = map(*x, *y);
                if let Some(q) = prev {
                    painter.line_segment([q, p], egui::Stroke::new(1.8, col));
                }
                prev = Some(p);
            }
            None => prev = None,
        }
    }
    let font = egui::FontId::proportional(11.0);
    painter.text(
        rect.right_bottom() + egui::vec2(-4.0, -14.0),
        egui::Align2::RIGHT_BOTTOM,
        format!("{x_label}  [{} … {}]", fmt_num(xmin), fmt_num(xmax)),
        font.clone(),
        axis,
    );
    painter.text(
        rect.left_top() + egui::vec2(4.0, 2.0),
        egui::Align2::LEFT_TOP,
        format!("{y_label}  [{} … {}]", fmt_num(ymin), fmt_num(ymax)),
        font,
        axis,
    );
}

/// Contour / extrema settings block shared by the probe dialog.
fn post_viz_settings_ui(ui: &mut egui::Ui, pv: &mut PostVizSettings) {
    ui.label(egui::RichText::new(tr("Contour lines & extrema")).strong());
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut pv.contour_lines, tr("Contour lines"));
        ui.add_enabled_ui(pv.contour_lines, |ui| {
            ui.label(tr("Levels"));
            ui.add(egui::DragValue::new(&mut pv.contour_levels).range(rv::CONTOUR_LEVELS));
            ui.checkbox(&mut pv.contour_labels, tr("Labels"));
            ui.label(tr("Line width (px)"));
            ui.add(
                egui::DragValue::new(&mut pv.contour_width)
                    .range(rv::CONTOUR_WIDTH)
                    .speed(0.1),
            );
        });
    });
    ui.checkbox(&mut pv.extrema_markers, tr("Extrema markers (max / min)"));
    ui.label(theme::small(tr(
        "Lines are level sets of the nodal-averaged contour field (marching triangles); isosurfaces are not implemented (partial).",
    )));
}

fn probe_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.results_view.probe_dialog {
        return;
    }
    if app.results_view.probe_points_text.is_empty() {
        app.results_view.probe_points_text = points_text(&default_probe_points(app));
    }
    let mut source = app.results_view.probe_source;
    let mut component = app.results_view.probe_component;
    let mut text = app.results_view.probe_points_text.clone();
    let mut pv = app.post_viz();
    let pv_before = pv;
    let units = app.display_units();
    let n = pv.probe_samples as usize;
    // Compute the curve before the window (immutable borrow of `app`).
    let points = parse_points(&text);
    let beam = (source == ProbeSource::Beam)
        .then(|| probe_beam(app, n))
        .flatten();
    let poly = match (source, &points) {
        (ProbeSource::Polyline, Some(pts)) => probe_polyline(app, pts, n),
        _ => None,
    };
    let path: Vec<[f64; 3]> = match source {
        ProbeSource::Beam => beam.as_ref().map(|b| b.2.clone()).unwrap_or_default(),
        ProbeSource::Polyline => points.clone().unwrap_or_default(),
    };
    let mut open = true;
    let mut export = false;
    let mut reset_points = false;
    let id = egui::Id::unique("nx_probe_dialog");
    egui::Window::new(trs(RvCmd::Probe.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 180.0))
        .dockable(ctx, id, trs(RvCmd::Probe.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(580.0);
            ui.horizontal_wrapped(|ui| {
                for s in ProbeSource::ALL {
                    ui.radio_value(&mut source, s, trs(s.label()));
                }
            });
            match source {
                ProbeSource::Beam => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Component"));
                        for c in BeamComponent::ALL {
                            ui.radio_value(&mut component, c, c.label());
                        }
                    });
                    match &beam {
                        Some((samples, mid, _)) => {
                            ui.label(theme::small(trf!(
                                "Member {} · {} samples · same sampler as hover values",
                                "单元 {} · {} 个采样点 · 与悬停读数同一采样器",
                                mid,
                                samples.len()
                            )));
                            let q = if component.is_moment() {
                                Quantity::Moment
                            } else {
                                Quantity::Force
                            };
                            let series: Vec<(f64, Option<f64>)> = samples
                                .iter()
                                .map(|(x, f)| {
                                    (
                                        units.to_display(Quantity::Length, *x),
                                        Some(units.to_display(q, component.value(f))),
                                    )
                                })
                                .collect();
                            probe_plot(
                                ui,
                                &series,
                                &format!("x ({})", units.label(Quantity::Length)),
                                &format!("{} ({})", component.label(), units.label(q)),
                            );
                            let vals: Vec<f64> =
                                samples.iter().map(|(_, f)| component.value(f)).collect();
                            let (lo, hi) = (
                                vals.iter().copied().fold(f64::INFINITY, f64::min),
                                vals.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                            );
                            ui.label(trf!(
                                "min {} · max {} {}",
                                "最小 {} · 最大 {} {}",
                                fmt_num(units.to_display(q, lo)),
                                fmt_num(units.to_display(q, hi)),
                                units.label(q)
                            ));
                        }
                        None => {
                            ui.label(theme::small(tr(
                                "No member result yet — run the analysis first.",
                            )));
                        }
                    }
                }
                ProbeSource::Polyline => {
                    ui.label(tr("Polyline points (x,y,z; …)"));
                    ui.add(
                        egui::TextEdit::singleline(&mut text)
                            .desired_width(540.0)
                            .hint_text("0,0,0; 10,5,0"),
                    );
                    ui.horizontal_wrapped(|ui| {
                        if ui.button(tr("Reset to model diagonal")).clicked() {
                            reset_points = true;
                        }
                        if points.is_none() {
                            ui.colored_label(
                                ui.visuals().warn_fg_color,
                                tr("Cannot parse points — use x,y,z; x,y,z"),
                            );
                        }
                    });
                    match &poly {
                        Some((samples, label, q)) => {
                            ui.label(theme::small(trf!(
                                "{} · {} samples · barycentric on the contour field (as hover)",
                                "{} · {} 个采样点 · 云图场重心插值（同悬停读数）",
                                label,
                                samples.len()
                            )));
                            let series: Vec<(f64, Option<f64>)> = samples
                                .iter()
                                .map(|p| {
                                    (
                                        units.to_display(Quantity::Length, p.s),
                                        p.value.map(|v| units.to_display(*q, v)),
                                    )
                                })
                                .collect();
                            probe_plot(
                                ui,
                                &series,
                                &format!(
                                    "{} ({})",
                                    tr("distance"),
                                    units.label(Quantity::Length)
                                ),
                                &format!("{label} ({})", units.label(*q)),
                            );
                            let vals: Vec<f64> =
                                samples.iter().filter_map(|p| p.value).collect();
                            if !vals.is_empty() {
                                let (lo, hi) = (
                                    vals.iter().copied().fold(f64::INFINITY, f64::min),
                                    vals.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                                );
                                ui.label(trf!(
                                    "min {} · max {} {}",
                                    "最小 {} · 最大 {} {}",
                                    fmt_num(units.to_display(*q, lo)),
                                    fmt_num(units.to_display(*q, hi)),
                                    units.label(*q)
                                ));
                            }
                        }
                        None => {
                            ui.label(theme::small(tr(
                                "Turn on a plate / solid contour first (Results), then probe its field.",
                            )));
                        }
                    }
                }
            }
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Samples"));
                ui.add(egui::DragValue::new(&mut pv.probe_samples).range(rv::PROBE_SAMPLES));
                if ui
                    .add_enabled(beam.is_some() || poly.is_some(), egui::Button::new(tr("Export CSV")))
                    .clicked()
                {
                    export = true;
                }
            });
            ui.separator();
            post_viz_settings_ui(ui, &mut pv);
            ui.horizontal_wrapped(|ui| {
                if ui
                    .add_enabled(!pv.is_default(), egui::Button::new(tr("Reset")))
                    .clicked()
                {
                    pv = PostVizSettings::default();
                }
            });
            ui.label(theme::small(tr(
                "Settings are saved in the project file. CSV values are SI.",
            )));
        });
    app.results_view.probe_source = source;
    app.results_view.probe_component = component;
    app.results_view.probe_points_text = if reset_points {
        points_text(&default_probe_points(app))
    } else {
        text
    };
    app.results_view.probe_path = path;
    if pv != pv_before {
        app.snapview.named.post_viz = pv.sanitised();
    }
    if export {
        match source {
            ProbeSource::Beam => {
                if let Some((samples, mid, _)) = &beam {
                    let csv = post_viz::beam_probe_csv(samples);
                    export_csv(app, &format!("probe-member-{mid}.csv"), &csv);
                }
            }
            ProbeSource::Polyline => {
                if let Some((samples, _, _)) = &poly {
                    let csv = post_viz::probe_csv(samples);
                    export_csv(app, "probe-polyline.csv", &csv);
                }
            }
        }
    }
    app.results_view.probe_dialog = open;
}

/// Section-cut resultant + along-cut distribution for the current cut:
/// `(resultant, distribution (u, value SI), component label, quantity)`.
fn section_resultant(
    app: &ViewportApp,
    samples: usize,
) -> Option<(
    post_viz::SectionResultant,
    Vec<(f64, f64)>,
    String,
    Quantity,
)> {
    let (scene, r) = (app.scene.as_ref()?, app.analysis_result()?);
    let cut = &app.display.section_cut;
    let n = cut.unit_normal()?;
    let offset = cut.offset;
    let mut contribs = Vec::new();
    let mut members = 0usize;
    for mi in 0..scene.n_members() {
        let (ni, nj) = scene.member_nodes[mi];
        let (pa, pb) = (scene.node_positions[ni], scene.node_positions[nj]);
        let (da, db) = (
            n[0] * pa[0] + n[1] * pa[1] + n[2] * pa[2] - offset,
            n[0] * pb[0] + n[1] * pb[1] + n[2] * pb[2] - offset,
        );
        if !((da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) || (da == 0.0 && db > 0.0)) {
            continue;
        }
        let xi = if da == 0.0 { 0.0 } else { da / (da - db) };
        let (Some(f), Some(axes)) = (
            scene.member_section_forces_closed(mi, xi, r),
            scene.member_local_axes(mi),
        ) else {
            continue;
        };
        if let Some(c) = post_viz::member_cut(pa, pb, axes, &f, n, offset) {
            contribs.push(c);
            members += 1;
        }
    }
    let mut plates = 0usize;
    let mut segs: Vec<([f64; 3], [f64; 3])> = Vec::new();
    for sr in &r.shell_results {
        let Some(corners) = sr
            .nodes
            .iter()
            .map(|&nd| scene.node_positions.get(nd).copied())
            .collect::<Option<Vec<_>>>()
        else {
            continue;
        };
        if sr.at_nodes.len() != corners.len() {
            continue;
        }
        let nodal: Vec<[f64; 8]> = sr
            .at_nodes
            .iter()
            .map(|p| {
                let x = p.resultants;
                [x.nx, x.ny, x.nxy, x.mx, x.my, x.mxy, x.qx, x.qy]
            })
            .collect();
        if let Some(c) = post_viz::plate_cut(&corners, sr.local_axes, &nodal, n, offset) {
            // A plane through a shared plate edge yields the same segment
            // from both neighbours: count it once.
            let dup = c.seg.is_some_and(|(a, b)| {
                segs.iter().any(|(x, y)| {
                    let close = |p: [f64; 3], q: [f64; 3]| {
                        (p[0] - q[0]).abs() < 1e-9
                            && (p[1] - q[1]).abs() < 1e-9
                            && (p[2] - q[2]).abs() < 1e-9
                    };
                    (close(a, *x) && close(b, *y)) || (close(a, *y) && close(b, *x))
                })
            });
            if !dup {
                if let Some(seg) = c.seg {
                    segs.push(seg);
                }
                contribs.push(c);
                plates += 1;
            }
        }
    }
    let resultant = post_viz::combine_cut(&contribs, n, offset, members, plates);
    // Along-cut distribution of the displayed plate component (Mx default).
    let comp = app.plate_display.contour.unwrap_or(ShellComponent::Mx);
    let values = structural_analysis::nodal_averaged_shell_results(r, comp);
    let faces = &app.plate_scene.plates;
    let per_seg = (samples / segs.len().max(1)).max(2);
    let mut dist: Vec<(f64, f64)> = Vec::new();
    for (a, b) in &segs {
        for p in post_viz::sample_polyline(&[*a, *b], per_seg, |p| {
            post_viz::surface_value(faces, &scene.node_positions, &values, p)
        }) {
            if let Some(v) = p.value {
                let rel = [
                    p.pos[0] - resultant.plane_point[0],
                    p.pos[1] - resultant.plane_point[1],
                    p.pos[2] - resultant.plane_point[2],
                ];
                let u = rel[0] * resultant.basis_u[0]
                    + rel[1] * resultant.basis_u[1]
                    + rel[2] * resultant.basis_u[2];
                dist.push((u, v));
            }
        }
    }
    dist.sort_by(|a, b| a.0.total_cmp(&b.0));
    Some((
        resultant,
        dist,
        trs(shell_component_label(comp)).to_string(),
        shell_component_quantity(comp),
    ))
}

fn section_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.results_view.section_dialog {
        return;
    }
    let mut pv = app.post_viz();
    let pv_before = pv;
    let units = app.display_units();
    let cut = app.display.section_cut.clone();
    let computed = section_resultant(app, pv.section_samples as usize);
    let range = app.cut_range();
    let mut open = true;
    let mut export = false;
    let mut set_enabled: Option<bool> = None;
    let mut set_axis: Option<viewport_poc::display::CutAxis> = None;
    let mut offset = cut.offset;
    let mut flip = cut.flip;
    let id = egui::Id::unique("nx_section_resultant_dialog");
    egui::Window::new(trs(RvCmd::SectionResultant.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 200.0))
        .dockable(ctx, id, trs(RvCmd::SectionResultant.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(580.0);
            ui.horizontal_wrapped(|ui| {
                let mut enabled = cut.enabled;
                if ui.checkbox(&mut enabled, tr("Section cut on")).changed() {
                    set_enabled = Some(enabled);
                }
                ui.label(tr("Axis"));
                for a in viewport_poc::display::CutAxis::ALL {
                    if ui.radio(cut.axis == a && cut.normal.is_none(), a.label()).clicked() {
                        set_axis = Some(a);
                    }
                }
                ui.checkbox(&mut flip, tr("Flip kept side"));
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(trf!(
                    "Offset ({})",
                    "偏移（{}）",
                    units.label(Quantity::Length)
                ));
                let (lo, hi) = range.unwrap_or((-1.0, 1.0));
                let mut disp = units.to_display(Quantity::Length, offset);
                let dlo = units.to_display(Quantity::Length, lo);
                let dhi = units.to_display(Quantity::Length, hi);
                if ui
                    .add(
                        egui::DragValue::new(&mut disp)
                            .range(dlo.min(dhi)..=dlo.max(dhi))
                            .speed(0.05),
                    )
                    .changed()
                {
                    offset = units.from_display(Quantity::Length, disp);
                }
                ui.label(tr("Samples"));
                ui.add(
                    egui::DragValue::new(&mut pv.section_samples).range(rv::PROBE_SAMPLES),
                );
            });
            match &computed {
                Some((r, dist, label, q)) => {
                    ui.label(theme::small(trf!(
                        "{} members + {} plates crossed · resultant about the plane point",
                        "穿过 {} 个杆件 + {} 个板单元 · 合力对剖切面参考点取矩",
                        r.members,
                        r.plates
                    )));
                    let fq = Quantity::Force;
                    let mq = Quantity::Moment;
                    egui::Grid::new("nx_section_resultant_grid")
                        .num_columns(4)
                        .spacing([14.0, 3.0])
                        .show(ui, |ui| {
                            for (name, v, qty) in [
                                ("N", r.n_force, fq),
                                ("V_u", r.v_u, fq),
                                ("V_v", r.v_v, fq),
                                ("T", r.t_moment, mq),
                                ("M_u", r.m_u, mq),
                                ("M_v", r.m_v, mq),
                            ] {
                                ui.label(name);
                                let shown = units.to_display(qty, v);
                                ui.label(
                                    egui::RichText::new(if shown.abs() < 1e-9 {
                                        "0".to_string()
                                    } else {
                                        fmt_num(shown)
                                    })
                                    .monospace(),
                                );
                                ui.label(units.label(qty));
                                ui.end_row();
                            }
                        });
                    let snap = |v: f64| if v.abs() < 1e-9 { 0.0 } else { v };
                    ui.label(theme::small(trf!(
                        "Global F = ({}, {}, {}) {} · M = ({}, {}, {}) {}",
                        "整体坐标 F =（{}, {}, {}）{} · M =（{}, {}, {}）{}",
                        fmt_num(snap(units.to_display(fq, r.force[0]))),
                        fmt_num(snap(units.to_display(fq, r.force[1]))),
                        fmt_num(snap(units.to_display(fq, r.force[2]))),
                        units.label(fq),
                        fmt_num(snap(units.to_display(mq, r.moment[0]))),
                        fmt_num(snap(units.to_display(mq, r.moment[1]))),
                        fmt_num(snap(units.to_display(mq, r.moment[2]))),
                        units.label(mq)
                    )));
                    if dist.len() >= 2 {
                        ui.label(egui::RichText::new(tr("Distribution along the cut")).strong());
                        let series: Vec<(f64, Option<f64>)> = dist
                            .iter()
                            .map(|(u, v)| {
                                (
                                    units.to_display(Quantity::Length, *u),
                                    Some(units.to_display(*q, *v)),
                                )
                            })
                            .collect();
                        probe_plot(
                            ui,
                            &series,
                            &format!("u ({})", units.label(Quantity::Length)),
                            &format!("{label} ({})", units.label(*q)),
                        );
                    }
                    if ui.button(tr("Export CSV")).clicked() {
                        export = true;
                    }
                }
                None => {
                    ui.label(theme::small(tr(
                        "No result yet — run the analysis first.",
                    )));
                }
            }
            ui.label(theme::small(tr(
                "Partial: members contribute section forces at the crossing, plates the membrane / bending / shear traction integrated along the intersection (nodal resultants interpolated); solids are not included; a plane through a node / shared edge counts once. Sign: traction on the +normal face. CSV values are SI.",
            )));
        });
    if let Some(on) = set_enabled {
        app.set_cut_enabled(on);
    }
    if let Some(axis) = set_axis {
        app.set_cut_axis(axis);
    }
    if offset != cut.offset {
        app.display.section_cut.offset = offset;
        app.display.section_cut.positioned = true;
        app.sync_section_cut();
    }
    app.display.section_cut.flip = flip;
    if pv != pv_before {
        app.snapview.named.post_viz = pv.sanitised();
    }
    if export && let Some((r, dist, label, _)) = &computed {
        let csv = post_viz::section_csv(r, dist, label);
        export_csv(app, "section-resultant.csv", &csv);
    }
    app.results_view.section_dialog = open;
}

/// Debug screenshot hook (PP1): with `NX_PLATE_DEMO=1`,
/// `NX_RESULTS_DEMO=pp1` shows the plate contour with the vertical
/// legend, contour lines and extrema markers; `pp1_probe` adds the
/// polyline probe dialog; `pp1_section` turns the section cut on and
/// opens the section-resultant dialog.
#[cfg(debug_assertions)]
fn apply_pp1_demo(app: &mut ViewportApp, v: &str) {
    app.plates_ui.draft = None;
    app.bottom_dock_collapsed = true;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.module = crate::ui::module::WorkModule::Results;
    if let Some(t) = crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Results)
    {
        app.nx_tab = t;
    }
    app.snapview.named.post_viz = PostVizSettings::default();
    app.display.show_node_labels = false;
    app.fit_view_tight(2.0);
    match v {
        "pp1_probe" => {
            app.results_view.probe_source = ProbeSource::Polyline;
            app.results_view.probe_dialog = true;
        }
        "pp1_section" => {
            app.set_cut_axis(viewport_poc::display::CutAxis::X);
            app.set_cut_enabled(true);
            app.results_view.section_dialog = true;
        }
        _ => {}
    }
}

/// Debug screenshot hook (results round): `NX_RESULTS_DEMO=slider` (P8
/// bridge solved, slider mid-way, inactive members grey), `wire` (same,
/// wireframe), `csopts` (+ View Options for C.S.), `hover_moment` (final
/// stage, moment diagrams, hover tooltip on a girder element); with
/// `NX_PLATE_DEMO=plate`: `hover_plate` (tooltip on the Mx contour),
/// `legend` (locked legend, 6 divisions, magenta out-of-range + dialog).
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    let Ok(v) = std::env::var("NX_RESULTS_DEMO") else {
        return;
    };
    let tab_results = |app: &mut ViewportApp| {
        app.module = crate::ui::module::WorkModule::Results;
        if let Some(t) =
            crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Results)
        {
            app.nx_tab = t;
        }
    };
    match v.as_str() {
        "pp2a_env" => {
            // PP2a screenshot: portal with DL/LL/WL cases and an
            // envelope-max combination; node + beam selected, the
            // governing-source dialog open on the envelope result.
            use viewport_poc::edit_model::{ComboTerm, NodalLoadSpec};
            use viewport_poc::loads::ComboKind;
            let mut m = viewport_poc::model::PresetModel::Portal.build_edit();
            let dl = m.load_cases()[0].id;
            let ll = m.add_load_case("LL").unwrap();
            let wl = m.add_load_case("WL").unwrap();
            let nodes: Vec<_> = m.nodes().iter().map(|n| n.id).collect();
            m.set_active_case(ll).unwrap();
            m.set_nodal_load(nodes[2], NodalLoadSpec::new(0.0, 0.0, -30e3, 0.0, 0.0, 0.0))
                .unwrap();
            m.set_nodal_load(nodes[3], NodalLoadSpec::new(0.0, 0.0, -45e3, 0.0, 0.0, 0.0))
                .unwrap();
            m.set_active_case(wl).unwrap();
            m.set_nodal_load(nodes[2], NodalLoadSpec::new(18e3, 0.0, 0.0, 0.0, 0.0, 0.0))
                .unwrap();
            m.set_active_case(dl).unwrap();
            let env = m.add_load_combination("ENV-ULS").unwrap();
            m.set_combination_terms(
                env,
                vec![
                    ComboTerm {
                        case: dl,
                        factor: 1.35,
                    },
                    ComboTerm {
                        case: ll,
                        factor: 1.4,
                    },
                    ComboTerm {
                        case: wl,
                        factor: 0.9,
                    },
                ],
            )
            .unwrap();
            m.edit_loads(|d| {
                d.combos.push(viewport_poc::loads::ComboExt {
                    combo: env.0,
                    kind: ComboKind::EnvelopeMax,
                    sub: Vec::new(),
                    dyn_terms: Vec::new(),
                })
            })
            .unwrap();
            let members: Vec<_> = m.members().iter().map(|x| x.id).collect();
            app.project.load_model("PP2a envelope demo".into(), m);
            app.history.clear();
            app.rebuild_scene();
            app.run_solve();
            tab_results(app);
            app.left_panel_collapsed = true;
            app.inspector_collapsed = true;
            app.bottom_dock_collapsed = true;
            app.display.show_node_labels = false;
            app.project.set_active_combination(env);
            app.results_view.env_combo = Some(env.0);
            app.results_view.envelope_dialog = true;
            app.selected.clear();
            app.selected.add_node(nodes[3]);
            app.selected.add_member(members[1]);
            app.camera.set_view(viewport_poc::camera::StandardView::Iso);
            app.fit_view_tight(1.6);
        }
        "pp4a" | "pp4a_cloud" => {
            // PP4a screenshot: portal current vs a reference with
            // heavier lateral load + one extra node (unmatched list),
            // diff cloud on (|u| relative %, vertical legend right).
            use viewport_poc::edit_model::NodalLoadSpec;
            let build = |fx: f64, extra: bool| {
                let mut m = viewport_poc::model::PresetModel::Portal.build_edit();
                let nodes: Vec<_> = m.nodes().iter().map(|n| n.id).collect();
                let wl = m.add_load_case("WL").unwrap();
                m.set_active_case(wl).unwrap();
                m.set_nodal_load(nodes[2], NodalLoadSpec::new(fx, 0.0, -20e3, 0.0, 0.0, 0.0))
                    .unwrap();
                m.set_nodal_load(
                    nodes[3],
                    NodalLoadSpec::new(fx * 0.6, 0.0, -35e3, 0.0, 0.0, 0.0),
                )
                .unwrap();
                if extra {
                    // Extra node + member (unmatched lists); connected
                    // so the reference still solves.
                    if let Ok(n) = m.add_node(9.0, 0.0, 0.0) {
                        let _ = m.add_member(nodes[3], n);
                    }
                }
                m
            };
            let cur = build(10e3, false);
            let refr = build(16e3, true);
            app.project.load_model("PP4a compare demo".into(), cur);
            app.history.clear();
            app.rebuild_scene();
            app.run_solve();
            let ref_analysis =
                viewport_poc::app_state::compute_analysis(&refr, app.project.solver_backend())
                    .expect("reference demo solves");
            app.results_view.compare = Some(CompareSession {
                path: std::path::PathBuf::from("reference-portal.saproject"),
                model: refr,
                analysis: ref_analysis,
            });
            app.results_view.compare_session_gen += 1;
            app.results_view.compare_cloud = true;
            app.results_view.compare_dialog = v == "pp4a";
            tab_results(app);
            app.left_panel_collapsed = true;
            app.inspector_collapsed = true;
            app.bottom_dock_collapsed = true;
            app.display.show_node_labels = false;
            app.camera.set_view(viewport_poc::camera::StandardView::Iso);
            app.fit_view_tight(1.6);
            app.refresh_compare();
        }
        "pp4b_external" | "pp4b_sanity" => {
            // PP4b screenshot: portal solved; external table synthesised
            // from its displacements (mm, +8% on one node, one extra id).
            use viewport_poc::edit_model::NodalLoadSpec;
            use viewport_poc::external_compare as xc;
            let mut m = viewport_poc::model::PresetModel::Portal.build_edit();
            let nodes: Vec<_> = m.nodes().iter().map(|n| n.id).collect();
            let wl = m.add_load_case("WL").unwrap();
            m.set_active_case(wl).unwrap();
            m.set_nodal_load(
                nodes[2],
                NodalLoadSpec::new(12e3, 0.0, -20e3, 0.0, 0.0, 0.0),
            )
            .unwrap();
            m.set_nodal_load(nodes[3], NodalLoadSpec::new(7e3, 0.0, -35e3, 0.0, 0.0, 0.0))
                .unwrap();
            app.project.load_model("PP4b demo".into(), m);
            app.history.clear();
            app.rebuild_scene();
            app.run_solve();
            tab_results(app);
            app.left_panel_collapsed = true;
            app.inspector_collapsed = true;
            app.bottom_dock_collapsed = true;
            app.display.show_node_labels = false;
            app.camera.set_view(viewport_poc::camera::StandardView::Iso);
            app.fit_view_tight(1.6);
            if v == "pp4b_sanity" {
                app.results_view.sanity_dialog = true;
            } else {
                let mut csv = String::from(
                    "MIDAS Civil NX export\nNode,DX (mm),DY (mm),DZ (mm)\n,mm,mm,mm\n",
                );
                if let (Some(model), Some(result)) =
                    (app.project.model.as_ref(), app.project.analysis_result())
                {
                    for (i, n) in model.nodes().iter().enumerate() {
                        let f = if i == 2 { 1.08 } else { 1.0 };
                        csv.push_str(&format!(
                            "{},{:.4},{:.4},{:.4}\n",
                            n.id.0,
                            result.displacements[6 * i] * 1000.0 * f,
                            result.displacements[6 * i + 1] * 1000.0,
                            result.displacements[6 * i + 2] * 1000.0
                        ));
                    }
                    csv.push_str(&format!("{},{},{},{}\n", 999, 1.0, 0, 0));
                }
                let s = app.snapview.named.external.clone().sanitised();
                if let Ok(table) = xc::read_generic_table(&csv, &s.table) {
                    let mapping = xc::ColumnMapping::auto(&table);
                    let mut s2 = s.clone();
                    s2.units = xc::suggest_units(&table, &mapping);
                    app.snapview.named.external = s2;
                    app.results_view.external_name = "midas-disp.csv".into();
                    app.results_view.external_table = Some(table);
                    app.results_view.external_mapping = Some(mapping);
                    refresh_external(app);
                }
                app.results_view.external_dialog = true;
            }
        }
        "pp1" | "pp1_probe" | "pp1_section" => apply_pp1_demo(app, &v),
        "slider" | "wire" | "csopts" | "hover_moment" => {
            app.project.load_model(
                "P8 demo bridge".into(),
                viewport_poc::stage::p8_demo_bridge(),
            );
            app.history.clear();
            app.rebuild_scene();
            app.run_solve();
            app.display.show_node_labels = false;
            app.left_panel_collapsed = true;
            app.inspector_collapsed = true;
            app.bottom_dock_collapsed = true;
            app.p7.show_lanes = false;
            app.p8.show_tendons = false;
            app.camera
                .set_view(viewport_poc::camera::StandardView::Front);
            app.fit_view_tight(2.7);
            tab_results(app);
            let tl = app.stage_timeline();
            if tl.is_empty() {
                return;
            }
            if v == "hover_moment" {
                app.stage_go(tl.len() - 1);
                app.display.show_diagrams = true;
                app.display.diagram_axial = false;
                app.display.diagram_shear = false;
                app.display.diagram_moment = true;
                app.display.diagram_all_members = true;
                // Longest element near mid-length, hovered at 40 %.
                if let Some(scene) = app.scene.as_ref() {
                    let (lo, hi) = scene.bounding_box();
                    let xm = 0.5 * (lo[0] + hi[0]);
                    let best = (0..scene.n_members())
                        .filter_map(|mi| {
                            let (a, b) = scene.member_nodes[mi];
                            let (pa, pb) = (scene.node_positions[a], scene.node_positions[b]);
                            let mid = 0.5 * (pa[0] + pb[0]);
                            let horiz = (pb[2] - pa[2]).abs() < 0.2 * (pb[0] - pa[0]).abs();
                            horiz.then(|| {
                                (
                                    mi,
                                    (mid - xm).abs() - 0.5 * scene.member_length(mi).unwrap_or(0.0),
                                    pa,
                                    pb,
                                )
                            })
                        })
                        .min_by(|x, y| x.1.total_cmp(&y.1));
                    if let Some((_, _, pa, pb)) = best {
                        app.results_view.demo_hover =
                            Some(std::array::from_fn(|k| pa[k] + 0.4 * (pb[k] - pa[k])));
                    }
                }
            } else {
                let i = tl.iter().position(|e| e.stage == 1).unwrap_or(tl.len() / 3);
                let i = tl[i..]
                    .iter()
                    .position(|e| e.stage != tl[i].stage)
                    .map_or(i, |d| i + d / 2);
                app.stage_go(i);
            }
            if v == "wire" {
                app.snapview.named.cs.inactive_style = InactiveStyle::Wireframe;
            }
            if v == "csopts" {
                app.results_view.cs_dialog = true;
            }
        }
        "hover_plate" | "legend" => {
            app.plates_ui.draft = None;
            app.bottom_dock_collapsed = true;
            app.left_panel_collapsed = true;
            tab_results(app);
            let (Some(m), Some(scene)) = (app.project.model.as_ref(), app.scene.as_ref()) else {
                return;
            };
            let plates = &m.plates().plates;
            if plates.is_empty() {
                return;
            }
            // A plate a quarter in from a corner, hovered off-centre (away
            // from its nodes so the plate wins the pick).
            let k = plates.len() / 4 + (plates.len() as f64).sqrt() as usize / 4;
            let idx: Vec<usize> = plates[k]
                .nodes
                .iter()
                .filter_map(|n| m.node_index(viewport_poc::edit_model::NodeId(*n)))
                .collect();
            if idx.len() == 4 {
                let w = [0.35, 0.3, 0.15, 0.2];
                let p: [f64; 3] = std::array::from_fn(|a| {
                    (0..4).map(|j| w[j] * scene.node_positions[idx[j]][a]).sum()
                });
                app.results_view.demo_hover = Some(p);
            }
            if v == "legend" {
                app.results_view.demo_hover = None;
                if let Some(c) = app.plate_display.contour {
                    let key = plate_key(c);
                    if let Some((lo, hi)) = app.auto_range(&key) {
                        let mut l = LegendSettings {
                            auto_divisions: false,
                            divisions: 6,
                            out_of_range: OutOfRange::Magenta,
                            ..Default::default()
                        };
                        l.lock_at(0.8 * lo, 0.8 * hi);
                        app.snapview.named.set_legend(&key, l);
                    }
                    app.results_view.legend_dialog = true;
                }
            }
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::persistence::AppSettings;

    fn app() -> ViewportApp {
        ViewportApp::new(
            AppSettings::default(),
            std::env::temp_dir().join("sp-results-test.json"),
            None,
        )
    }

    fn staged_app(solve: bool) -> ViewportApp {
        let mut a = app();
        a.project
            .load_model("P8".into(), viewport_poc::stage::p8_demo_bridge());
        a.rebuild_scene();
        if solve {
            a.project.solve().unwrap();
        }
        a
    }

    /// G3: one-line model-info tooltip (type / ID / key attributes),
    /// shown in modeling mode; result values take priority.
    #[test]
    fn info_line_one_line_per_type() {
        let _guard = crate::ui::LANG_TEST_LOCK.lock().unwrap();
        viewport_poc::i18n::set_lang(viewport_poc::i18n::Lang::En);
        let mut a = app();
        a.project.load_model(
            "portal".into(),
            viewport_poc::model::PresetModel::Portal.build_edit(),
        );
        a.rebuild_scene();
        let units = a.display_units();
        let scene = a.scene.as_ref().unwrap();
        let node = scene.node_ids[0];
        let line = info_line(&a, SelectionState::Node(node), units).unwrap();
        assert!(line.starts_with(&format!("Node {}", node.0)), "{line}");
        assert!(line.contains('('), "{line}");
        let member = scene.member_ids[0];
        let line = info_line(&a, SelectionState::Member(member), units).unwrap();
        assert!(line.starts_with(&format!("Element {}", member.0)), "{line}");
        assert_eq!(info_line(&a, SelectionState::None, units), None);
        // No result → no result kinds (info line path), hover on.
        assert_eq!(hover_kinds(&a), (false, false, false, false));
        assert!(a.view_prefs.hover_info);
    }

    /// Slider stepping shows the dialog-click result bit for bit, follows
    /// the activation, and never re-solves.
    #[test]
    fn slider_matches_dialog_and_never_resolves() {
        let mut a = staged_app(true);
        let tl = a.stage_timeline();
        assert!(tl.len() > 2 && tl.iter().all(|e| e.result_step.is_some()));
        let solved = a.project.analysis.as_ref().unwrap().solved_revision();
        let rev = a.project.model.as_ref().unwrap().revision();
        for i in [0, tl.len() / 2, tl.len() - 1] {
            a.stage_go(i);
            let slider = a.analysis_result().unwrap().clone();
            let id = tl[i].result_step.unwrap() as u32;
            a.project.set_active_dynamic(ActiveResult::Stage, id); // dialog click
            let dialog = a.analysis_result().unwrap();
            assert_eq!(
                slider
                    .displacements
                    .iter()
                    .map(|x| x.to_bits())
                    .collect::<Vec<_>>(),
                dialog
                    .displacements
                    .iter()
                    .map(|x| x.to_bits())
                    .collect::<Vec<_>>()
            );
            assert_eq!(slider.member_end_forces, dialog.member_end_forces);
            assert_eq!(a.stage_slider_pos(&tl), Some(i));
            assert_eq!(a.shown_stage(), Some(tl[i].stage));
        }
        // Keys / buttons step by one.
        a.stage_go(1);
        a.stage_step(1);
        assert_eq!(a.stage_slider_pos(&tl), Some(2));
        a.stage_step(-5);
        assert_eq!(a.stage_slider_pos(&tl), Some(0));
        assert_eq!(a.project.analysis_status(), AnalysisStatus::Current);
        assert_eq!(
            a.project.analysis.as_ref().unwrap().solved_revision(),
            solved
        );
        assert_eq!(a.project.model.as_ref().unwrap().revision(), rev);
    }

    /// The inactive members of the shown stage reach the display state and
    /// follow the C.S. view options; leaving the stage view clears them.
    #[test]
    fn stage_sets_follow_slider_and_options() {
        let mut a = staged_app(false);
        let tl = a.stage_timeline();
        assert_eq!(
            tl.len(),
            a.project
                .model
                .as_ref()
                .unwrap()
                .construction()
                .stages
                .len()
        );
        a.stage_go(0);
        a.sync_stage_display();
        let m = a.project.model.as_ref().unwrap();
        let states = rv::member_stage_states(m.construction(), m, 0);
        let inactive = states.iter().filter(|s| !s.is_active()).count();
        assert!(inactive > 0, "first stage of the demo has unborn members");
        assert_eq!(a.display.stage_styled.len(), inactive);
        assert!(a.display.stage_hidden.is_empty());
        a.snapview.named.cs.inactive_style = InactiveStyle::Hide;
        a.sync_stage_display();
        assert_eq!(a.display.stage_hidden.len(), inactive);
        assert!(a.display.stage_styled.is_empty());
        let hidden = *a.display.stage_hidden.iter().next().unwrap();
        assert!(a.display.is_member_hidden(hidden));
        // Show all (user unhide) does not undo the stage view.
        a.display.show_all();
        assert!(a.display.is_member_hidden(hidden));
        a.stage_exit();
        assert!(a.display.stage_hidden.is_empty() && a.display.stage_styled.is_empty());
        assert!(a.snapview.views_dirty());
    }

    /// No construction stages → no slider positions, step commands disabled.
    #[test]
    fn no_stages_no_slider() {
        let mut a = app();
        a.project
            .load_model("Portal".into(), viewport_poc::model::build_portal_edit());
        a.rebuild_scene();
        assert!(a.stage_timeline().is_empty());
        assert!(a.rv_command_enabled(RvCmd::StageNext).is_err());
        a.stage_step(1);
        assert_eq!(a.shown_stage(), None);
    }

    /// Hover values are evaluated only when the key changes (not per frame)
    /// and equal the table rows.
    #[test]
    fn hover_node_value_equals_table() {
        let mut a = app();
        a.project
            .load_model("Portal".into(), viewport_poc::model::build_portal_edit());
        a.rebuild_scene();
        a.project.solve().unwrap();
        a.display.mode = ResultViewMode::Displacement;
        let screen = [800.0, 600.0];
        a.fit_view();
        let scene = a.scene.clone().unwrap();
        let ni = 1;
        let p = a
            .camera
            .project(scene.node_positions[ni], screen[0], screen[1])
            .unwrap();
        let kinds = hover_kinds(&a);
        let v = evaluate(&a, [p.x, p.y], screen, kinds, a.pick([p.x, p.y], screen))
            .1
            .unwrap();
        let r = a.analysis_result().unwrap().clone();
        match v {
            HoverValue::NodeDisplacement { u, .. } => {
                assert_eq!(u.to_vec(), r.displacements[6 * ni..6 * ni + 6].to_vec())
            }
            other => panic!("{other:?}"),
        }
        a.display.mode = ResultViewMode::Reaction;
        let kinds = hover_kinds(&a);
        let sup = scene
            .node_supports
            .iter()
            .position(|s| s.is_some())
            .unwrap();
        let p = a
            .camera
            .project(scene.node_positions[sup], screen[0], screen[1])
            .unwrap();
        match evaluate(&a, [p.x, p.y], screen, kinds, a.pick([p.x, p.y], screen))
            .1
            .unwrap()
        {
            HoverValue::NodeReaction { r: rr, .. } => {
                assert_eq!(rr.to_vec(), r.reactions[6 * sup..6 * sup + 6].to_vec())
            }
            other => panic!("{other:?}"),
        }
        a.view_prefs.hover_values = false;
        assert_eq!(hover_kinds(&a), (false, false, false, false));
    }

    #[test]
    fn legend_settings_live_in_the_project_views() {
        let mut a = app();
        let mut l = a.legend_for(rv::LEGEND_DISPLACEMENT);
        assert!(l.is_default());
        l.lock_at(0.0, 0.05);
        a.snapview.named.set_legend(rv::LEGEND_DISPLACEMENT, l);
        assert!(a.snapview.views_dirty());
        assert_eq!(a.legend_for(rv::LEGEND_DISPLACEMENT), l);
        a.snapview
            .named
            .set_legend(rv::LEGEND_DISPLACEMENT, LegendSettings::default());
        assert!(a.snapview.named.legends.is_empty());
    }

    /// 5000-node staged grid (≈ 9900 members, 4 stages, geometry timeline):
    /// slider step = display-set update + scene-mesh rebuild; camera-only
    /// frames reuse the mesh.  Timings printed (`RESULTS-TIMING`).
    #[test]
    fn stage_slider_timing_5000_nodes() {
        use viewport_poc::stage::{GroupActivation, NamedGroup, StageDef};
        let mut a = app();
        let n = 70u32;
        let mut m = viewport_poc::edit_model::EditModel::new();
        let mut ids = Vec::new();
        for j in 0..=n {
            for i in 0..=n {
                ids.push(m.add_node(i as f64 * 2.0, 0.0, j as f64 * 2.0).unwrap());
            }
        }
        let mut groups: Vec<Vec<u32>> = vec![Vec::new(); 4];
        for j in 0..=n {
            for i in 0..=n {
                let k = (j * (n + 1) + i) as usize;
                let g = (i * 4 / (n + 1)) as usize;
                if i < n {
                    groups[g].push(m.add_member(ids[k], ids[k + 1]).unwrap().0);
                }
                if j < n {
                    groups[g].push(m.add_member(ids[k], ids[k + n as usize + 1]).unwrap().0);
                }
            }
        }
        m.edit_loads(|l| {
            for (g, mem) in groups.iter().enumerate() {
                l.stage.structure_groups.push(NamedGroup {
                    name: format!("G{g}"),
                    ids: mem.clone(),
                });
                l.stage.stages.push(StageDef {
                    name: format!("CS{}", g + 1),
                    duration: 10.0,
                    elements_on: vec![GroupActivation {
                        group: format!("G{g}"),
                        age: 7.0,
                    }],
                    ..Default::default()
                });
            }
        })
        .unwrap();
        let n_members = m.members().len();
        a.project.load_model("grid".into(), m);
        a.rebuild_scene();
        assert_eq!(a.stage_timeline().len(), 4);
        let pal = crate::ui::theme::ViewportPalette::for_theme(true);
        let mut cache = crate::ui::gl_renderer::GeomCache::default();
        let scene = a.scene.clone().unwrap();
        let _ = crate::ui::viewport::frame_geometry(&mut cache, &a, &scene, 1.6, 1.0, pal);
        let (mut t_set, mut t_mesh) = (0.0, 0.0);
        let steps = 8;
        for k in 0..steps {
            let t = std::time::Instant::now();
            a.stage_go(k % 4);
            t_set += t.elapsed().as_secs_f64() * 1e3;
            let t = std::time::Instant::now();
            let _ = crate::ui::viewport::frame_geometry(&mut cache, &a, &scene, 1.6, 1.0, pal);
            t_mesh += t.elapsed().as_secs_f64() * 1e3;
        }
        let builds = cache.mesh_builds;
        a.camera.orbit(0.1, 0.05);
        let t = std::time::Instant::now();
        let _ = crate::ui::viewport::frame_geometry(&mut cache, &a, &scene, 1.6, 1.0, pal);
        let t_cam = t.elapsed().as_secs_f64() * 1e3;
        assert_eq!(
            cache.mesh_builds, builds,
            "camera-only frame must not rebuild the mesh"
        );
        eprintln!(
            "RESULTS-TIMING nodes {} members {n_members}: stage step sets {:.2} ms + mesh {:.1} ms; camera-only frame {:.2} ms",
            ids.len(),
            t_set / steps as f64,
            t_mesh / steps as f64,
            t_cam
        );
        assert_eq!(a.project.analysis_status(), AnalysisStatus::NeverSolved);
    }

    /// Every literal passed to `tr` / `trs` here, and every enum label, has
    /// a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("results_view.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            let mut from = 0;
            while let Some(p) = src[from..].find(pat) {
                let s = from + p + pat.len();
                let e = s + src[s..].find('"').unwrap();
                let lit = &src[s..e];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
                from = e;
            }
        }
        let mut extra: Vec<&str> = vec!["No construction stages defined", "(locked)"];
        extra.extend(RvCmd::ALL.iter().map(|c| c.label()));
        extra.extend(InactiveStyle::ALL.iter().map(|s| s.label()));
        extra.extend(StageResultSource::ALL.iter().map(|s| s.label()));
        extra.extend(OutOfRange::ALL.iter().map(|s| s.label()));
        extra.extend(LegendOrientation::ALL.iter().map(|s| s.label()));
        extra.extend(ProbeSource::ALL.iter().map(|s| s.label()));
        for s in extra {
            if viewport_poc::i18n::zh(s).is_none() {
                missing.push(s.to_string());
            }
        }
        missing.sort();
        missing.dedup();
        assert!(missing.is_empty(), "missing zh: {missing:#?}");
    }
}
