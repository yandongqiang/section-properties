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
//!   symmetric, out-of-range colour), saved in the project file.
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
use viewport_poc::app_state::{ActiveResult, AnalysisStatus};
use viewport_poc::display::{
    ResultViewMode, shell_component_label, shell_component_quantity, solid_component_label,
    solid_component_quantity,
};
use viewport_poc::hover::{self, HoverValue};
use viewport_poc::i18n::{tr, trs};
use viewport_poc::result_view::{
    self as rv, CsViewOptions, InactiveStyle, LegendSettings, OutOfRange, StageResultSource,
    TimelineEntry,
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
}

impl RvCmd {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [RvCmd; 6] = [
        RvCmd::CsViewOptions,
        RvCmd::Legend,
        RvCmd::ToggleHover,
        RvCmd::ToggleStageSlider,
        RvCmd::StagePrev,
        RvCmd::StageNext,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            RvCmd::CsViewOptions => "View Options for C.S.",
            RvCmd::Legend => "Legend",
            RvCmd::ToggleHover => "Hover Values",
            RvCmd::ToggleStageSlider => "Stage Slider",
            RvCmd::StagePrev => "Previous Stage Step",
            RvCmd::StageNext => "Next Stage Step",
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

/// State of this round.
#[derive(Debug, Default)]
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
}

impl ResultsViewUi {
    pub fn any_dialog_open(&self) -> bool {
        self.cs_dialog || self.legend_dialog
    }

    pub fn close_dialogs(&mut self) {
        self.cs_dialog = false;
        self.legend_dialog = false;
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
    pub(crate) fn legend_for(&self, key: &str) -> LegendSettings {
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
        }
    }

    /// Legend key of the result currently drawn with a colour map.
    pub(crate) fn current_legend_key(&self) -> String {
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

// ── Dialogs ──────────────────────────────────────────────────────────────

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    cs_dialog(app, ctx);
    legend_dialog(app, ctx);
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
            ui.label(theme::small(tr(
                "Per result type; saved in the project file. Defaults: automatic range and ticks, clamp (GUI choices).",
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
