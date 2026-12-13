//! Civil NX roadmap phase P10: cable-stayed and suspension bridges —
//! *Cable* element definition, *Pretension Loads*, *Nonlinear Analysis
//! Control* (large displacement, Newton–Raphson), *Unknown Load Factor*,
//! the *Cable Stayed Bridge* / *Suspension Bridge* wizards (with form
//! finding), the backward-analysis placeholder, the cable tables and the
//! cable force overlay.
//!
//! Input lives in `LoadsData::cable`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project);
//! the wizards replace the model through `commit_edit` (undoable).
//! Every default has a Reset button; its status says where it comes from.

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::cable::{
    CableData, CableDef, CableStayedInput, NonlinearControl, PRETENSION_KINDS, PretensionLoad,
    SuspensionInput, ULF_BOUNDS, ULF_KINDS, ULF_OBJECTIVES, UlfConstraintDef, UlfDef, UlfOutcome,
};
use viewport_poc::edit_model::{EditModel, LoadCaseId, MemberId};

use super::super::theme;
use super::p2::fmt_num;
use super::p7::{ids_to_text, parse_ids};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// P10 tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CableTool {
    Elements,
    Pretension,
    Nonlinear,
    Ulf,
    StayedWizard,
    SuspensionWizard,
    Backward,
    Tuning,
}

impl CableTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [CableTool; 8] = [
        CableTool::Elements,
        CableTool::Pretension,
        CableTool::Nonlinear,
        CableTool::Ulf,
        CableTool::StayedWizard,
        CableTool::SuspensionWizard,
        CableTool::Backward,
        CableTool::Tuning,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            CableTool::Elements => "Cable Elements",
            CableTool::Pretension => "Pretension Loads",
            CableTool::Nonlinear => "Nonlinear Analysis Control",
            CableTool::Ulf => "Unknown Load Factor",
            CableTool::StayedWizard => "Cable Stayed Bridge Wizard",
            CableTool::SuspensionWizard => "Suspension Bridge Wizard",
            CableTool::Backward => "Backward Construction Stage Analysis",
            CableTool::Tuning => "Cable Force Tuning",
        }
    }
}

/// Dialog draft.
#[derive(Debug, Clone)]
pub struct CableDraft {
    pub tool: CableTool,
    pub data: CableData,
    pub stayed: CableStayedInput,
    pub susp: SuspensionInput,
    pub ids_text: String,
    pub new_def: CableDef,
    pub pt_case: u32,
    pub pt_force: f64,
    pub ulf_sel: usize,
    pub error: Option<String>,
    /// ULF request waiting for a background analysis: `(combination, apply)`.
    pub pending_ulf: Option<(bool, bool)>,
}

#[derive(Default)]
pub struct P10State {
    pub draft: Option<CableDraft>,
    pub pin_right: bool,
    /// Last ULF outcome: `(model revision, group index, outcome)`.
    pub ulf: Option<(u64, usize, UlfOutcome)>,
    /// Draw cable forces of the active result in the viewport.
    pub show_forces: bool,
}

fn reset(ui: &mut egui::Ui, differs: bool) -> bool {
    ui.add_enabled(differs, egui::Button::new(tr("Reset")).small())
        .on_hover_text(tr("Reset to the default"))
        .clicked()
}

/// Value row: label, value, status, reset.
fn row(ui: &mut egui::Ui, label: &str, v: &mut f64, def: f64, status: &str) {
    ui.label(viewport_poc::i18n::trs(label));
    ui.add(
        egui::DragValue::new(v)
            .speed((def.abs() * 0.01).max(1e-6))
            .max_decimals(6),
    );
    ui.label(theme::small(status));
    if reset(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn row_usize(
    ui: &mut egui::Ui,
    label: &str,
    v: &mut usize,
    def: usize,
    range: std::ops::RangeInclusive<usize>,
    status: &str,
) {
    ui.label(viewport_poc::i18n::trs(label));
    ui.add(egui::DragValue::new(v).range(range));
    ui.label(theme::small(status));
    if reset(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn row_bool(ui: &mut egui::Ui, label: &str, v: &mut bool, def: bool, status: &str) {
    ui.label(viewport_poc::i18n::trs(label));
    ui.checkbox(v, "");
    ui.label(theme::small(status));
    if reset(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn combo_u8(
    ui: &mut egui::Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    v: &mut u8,
    labels: &[&str],
) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(viewport_poc::i18n::trs(
            labels.get(*v as usize).copied().unwrap_or("?"),
        ))
        .show_ui(ui, |ui| {
            for (k, l) in labels.iter().enumerate() {
                ui.selectable_value(v, k as u8, viewport_poc::i18n::trs(*l));
            }
        });
}

const DEMO: &str = "wizard default";
const CODE: &str = "Civil NX default";

impl ViewportApp {
    pub(crate) fn open_cable_tool(&mut self, tool: CableTool) {
        match tool {
            CableTool::Backward => return self.open_backward(),
            CableTool::Tuning => {
                let i = self.p10.draft.as_ref().map_or(0, |d| d.ulf_sel);
                return self.open_tuning(i);
            }
            _ => {}
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.cable().clone();
        let sel: Vec<u32> = self.selected.members().iter().map(|m| m.0).collect();
        self.p10.draft = Some(CableDraft {
            tool,
            stayed: data.stayed.clone().unwrap_or_default(),
            susp: data.suspension.clone().unwrap_or_default(),
            data,
            ids_text: ids_to_text(&sel),
            new_def: CableDef::default(),
            pt_case: model.active_case().0,
            pt_force: 1.0e6,
            ulf_sel: 0,
            pending_ulf: None,
            error: None,
        });
    }

    /// Solve the selected ULF group (re-solving first when stale).
    pub(crate) fn run_ulf(&mut self, idx: usize) -> Result<UlfOutcome, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let def = model
            .cable()
            .ulf
            .get(idx)
            .ok_or("no unknown load factor group")?;
        let out = model.run_ulf(def, &an.cases)?;
        self.p10.ulf = Some((model.revision(), idx, out.clone()));
        Ok(out)
    }

    /// Replace the model by a wizard result (undoable).
    fn commit_wizard(&mut self, mut m: EditModel, label: &str) {
        if let Some(old) = self.project.model.as_ref() {
            m.ensure_revision_at_least(old.revision() + 1);
        }
        self.commit_edit(m, label.to_string());
        self.selected.clear();
        self.messages.push(AppMessage::info(label.to_string()));
    }
}

/// Current (non-stale) ULF outcome.
pub(crate) fn current_ulf(app: &ViewportApp) -> Option<(usize, &UlfOutcome)> {
    let rev = app.project.model.as_ref()?.revision();
    app.p10
        .ulf
        .as_ref()
        .filter(|(r, _, _)| *r == rev)
        .map(|(_, i, o)| (*i, o))
}

#[derive(Default)]
struct Actions {
    apply: bool,
    close: bool,
    run_ulf: bool,
    ulf_combo: bool,
    ulf_apply: bool,
    wizard: bool,
    tuning: bool,
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p10.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let mut act = Actions::default();
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let ulf = current_ulf(app).map(|(i, o)| (i, o.clone()));
    let mut show_forces = app.p10.show_forces;
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_p10", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(860.0, 110.0));
    if app.p10.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    win.dockable(
        ctx,
        egui::Id::unique(("nx_p10", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled(ctx, |ui| {
        ui.set_max_width(640.0);
        match d.tool {
            CableTool::Elements => elements_ui(ui, &mut d, model, &sel_members, &mut show_forces),
            CableTool::Pretension => pretension_ui(ui, &mut d, model, &sel_members),
            CableTool::Nonlinear => nonlinear_ui(ui, &mut d, model),
            CableTool::Ulf => ulf_ui(ui, &mut d, model, ulf.as_ref(), &mut act),
            CableTool::StayedWizard => stayed_ui(ui, &mut d),
            CableTool::SuspensionWizard => suspension_ui(ui, &mut d),
            CableTool::Backward | CableTool::Tuning => {}
        }
        if let Some(e) = &d.error {
            ui.colored_label(ui.visuals().error_fg_color, e);
        }
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            match d.tool {
                CableTool::StayedWizard | CableTool::SuspensionWizard => {
                    if ui
                        .button(tr("Create model"))
                        .on_hover_text(tr("Replaces the current model (undoable)"))
                        .clicked()
                    {
                        act.wizard = true;
                    }
                }
                CableTool::Backward | CableTool::Tuning => {}
                _ => {
                    if ui.button(tr("Apply")).clicked() {
                        act.apply = true;
                    }
                }
            }
            if ui.button(tr("Close")).clicked() {
                act.close = true;
            }
        });
    });
    app.p10.show_forces = show_forces;
    if act.apply || act.run_ulf || act.ulf_combo || act.ulf_apply {
        let data = d.data.clone();
        if data != *model.cable() {
            let label = trf!(
                "{}: applied",
                "{}：已应用",
                viewport_poc::i18n::trs(d.tool.label())
            );
            if app.commit_prop(label, |m| m.edit_loads(|l| l.cable = data)) {
                d.error = None;
            } else {
                d.error = Some("invalid input — see messages".into());
            }
        }
    }
    // GUI optimisation round: a stale analysis is re-solved in the
    // background; the request is replayed when it finishes.
    if let Some((combo, apply)) = d.pending_ulf.take()
        && app.project.analysis_status() == AnalysisStatus::Current
    {
        act.run_ulf = true;
        act.ulf_combo |= combo;
        act.ulf_apply |= apply;
    }
    if (act.run_ulf || act.ulf_combo || act.ulf_apply)
        && app.project.analysis_status() != AnalysisStatus::Current
    {
        app.after_analysis(crate::ui::jobs::Followup::Ulf {
            combo: act.ulf_combo,
            apply: act.ulf_apply,
        });
        act.run_ulf = false;
        act.ulf_combo = false;
        act.ulf_apply = false;
    }
    if act.run_ulf || act.ulf_combo || act.ulf_apply {
        match app.run_ulf(d.ulf_sel) {
            Ok(out) => {
                d.error = None;
                app.open_table(super::panes::TableKind::UlfResult);
                let def = app
                    .project
                    .model
                    .as_ref()
                    .and_then(|m| m.cable().ulf.get(d.ulf_sel).cloned());
                if let Some(def) = def {
                    if act.ulf_combo {
                        let mut id = None;
                        app.commit_prop(
                            trf!("ULF '{}': combination", "ULF '{}'：组合", def.name),
                            |m| {
                                id = Some(m.ulf_combination(&def, &out)?);
                                Ok(())
                            },
                        );
                        if let Some(id) = id {
                            app.project.set_active_combination(id);
                        }
                    }
                    if act.ulf_apply {
                        app.commit_prop(
                            trf!(
                                "ULF '{}': factors applied to pretension loads",
                                "ULF '{}'：系数已应用到初拉力荷载",
                                def.name
                            ),
                            |m| m.apply_ulf_to_pretensions(&out),
                        );
                        if let Some(m) = app.project.model.as_ref() {
                            d.data = m.cable().clone();
                        }
                    }
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if act.tuning {
        let i = d.ulf_sel;
        app.p10.draft = Some(d);
        app.open_tuning(i);
        return;
    }
    if act.wizard {
        let r = match d.tool {
            CableTool::StayedWizard => viewport_poc::cable::cable_stayed_wizard(&d.stayed)
                .map(|m| (m, "Cable-stayed bridge wizard")),
            _ => viewport_poc::cable::suspension_wizard(&d.susp)
                .map(|m| (m, "Suspension bridge wizard")),
        };
        match r {
            Ok((m, label)) => {
                app.commit_wizard(m, label);
                if let Some(m) = app.project.model.as_ref() {
                    d.data = m.cable().clone();
                }
                d.error = None;
                app.run_solve();
                app.p10.show_forces = true;
            }
            Err(e) => d.error = Some(e.message()),
        }
    }
    if open && !act.close {
        app.p10.draft = Some(d);
    }
}

fn case_name(model: &EditModel, c: u32) -> String {
    model
        .load_case(LoadCaseId(c))
        .map_or(format!("#{c}"), |x| x.name.clone())
}

fn case_combo(
    ui: &mut egui::Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    model: &EditModel,
    v: &mut u32,
) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(trs(case_name(model, *v)))
        .show_ui(ui, |ui| {
            for c in model.load_cases() {
                ui.selectable_value(v, c.id.0, trs(&c.name));
            }
        });
}

fn elements_ui(
    ui: &mut egui::Ui,
    d: &mut CableDraft,
    model: &EditModel,
    sel: &[u32],
    show: &mut bool,
) {
    ui.label(theme::small(
        tr("Linear analysis: equivalent truss with the Ernst modulus E/(1+(γLh)²E/(12σ³)) at the element pretension, moments released. \
         Geometric nonlinear analysis: elastic catenary (Irvine) or tension-only truss, unstressed length from the pretension (Civil NX cable element)."),
    ));
    let mut remove = None;
    egui::ScrollArea::vertical()
        .max_height(220.0)
        .show(ui, |ui| {
            egui::Grid::new("p10_el")
                .num_columns(6)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Elem", "Pretension input", "Value", "Ernst", "E_eq / E", ""] {
                        ui.label(theme::small(h));
                    }
                    ui.end_row();
                    for (k, c) in d.data.elements.iter_mut().enumerate() {
                        ui.label(trs(c.member.to_string()));
                        combo_u8(ui, ("p10_kind", k), &mut c.kind, &PRETENSION_KINDS);
                        let sp = c.value.abs() * 0.01 + 1.0;
                        ui.add(egui::DragValue::new(&mut c.value).speed(sp));
                        ui.checkbox(&mut c.ernst, "");
                        let ratio = model
                            .member(MemberId(c.member))
                            .map(|m| model.cable_linear_modulus(m, c) / m.section.E())
                            .unwrap_or(f64::NAN);
                        ui.label(format!("{ratio:.4}"));
                        if ui.small_button(tr("Remove")).clicked() {
                            remove = Some(k);
                        }
                        ui.end_row();
                    }
                });
        });
    if let Some(k) = remove {
        d.data.elements.remove(k);
    }
    ui.separator();
    egui::Grid::new("p10_el_new").num_columns(2).show(ui, |ui| {
        ui.label(tr("Elements"));
        ui.horizontal_wrapped(|ui| {
            ui.text_edit_singleline(&mut d.ids_text);
            if ui.small_button(tr("Use selection")).clicked() {
                d.ids_text = ids_to_text(sel);
            }
        });
        ui.end_row();
        ui.label(tr("Pretension input"));
        combo_u8(ui, "p10_new_kind", &mut d.new_def.kind, &PRETENSION_KINDS);
        ui.end_row();
        ui.label(trs(if d.new_def.kind == 2 {
            "Lu (m)"
        } else {
            "Force (N)"
        }));
        ui.add(egui::DragValue::new(&mut d.new_def.value).speed(1000.0));
        ui.end_row();
        ui.label(tr("Ernst modulus (linear)"));
        ui.checkbox(&mut d.new_def.ernst, "");
        ui.end_row();
    });
    if ui.button(tr("Define as cable")).clicked() {
        match parse_ids(&d.ids_text) {
            Ok(ids) if !ids.is_empty() => {
                for id in ids {
                    let def = CableDef {
                        member: id,
                        ..d.new_def.clone()
                    };
                    if let Some(c) = d.data.elements.iter_mut().find(|c| c.member == id) {
                        *c = def;
                    } else {
                        d.data.elements.push(def);
                    }
                }
                d.error = None;
            }
            Ok(_) => d.error = Some("no elements".into()),
            Err(e) => d.error = Some(e),
        }
    }
    ui.checkbox(
        show,
        tr("Show cable forces of the active result in the viewport"),
    );
}

fn pretension_ui(ui: &mut egui::Ui, d: &mut CableDraft, model: &EditModel, sel: &[u32]) {
    ui.label(theme::small(
        tr("Pretension load of a load case: linear analysis — initial strain −T/(E_eq·A) (the force T appears between fixed ends); \
         nonlinear analysis — the unstressed length is shortened by T·L/(EA)."),
    ));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Load case"));
        case_combo(ui, "p10_pt_case", model, &mut d.pt_case);
    });
    let mut remove = None;
    egui::ScrollArea::vertical()
        .max_height(200.0)
        .show(ui, |ui| {
            egui::Grid::new("p10_pt")
                .num_columns(3)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Elem", "Pretension (N)", ""] {
                        ui.label(theme::small(h));
                    }
                    ui.end_row();
                    for (k, p) in d
                        .data
                        .pretensions
                        .iter_mut()
                        .enumerate()
                        .filter(|(_, p)| p.case == d.pt_case)
                    {
                        ui.label(trs(p.member.to_string()));
                        ui.add(egui::DragValue::new(&mut p.force).speed(1000.0));
                        if ui.small_button(tr("Remove")).clicked() {
                            remove = Some(k);
                        }
                        ui.end_row();
                    }
                });
        });
    if let Some(k) = remove {
        d.data.pretensions.remove(k);
    }
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Elements"));
        ui.text_edit_singleline(&mut d.ids_text);
        if ui.small_button(tr("Use selection")).clicked() {
            d.ids_text = ids_to_text(sel);
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Pretension (N)"));
        ui.add(egui::DragValue::new(&mut d.pt_force).speed(1000.0));
        if ui.button(tr("Add / replace")).clicked() {
            match parse_ids(&d.ids_text) {
                Ok(ids) if !ids.is_empty() => {
                    for id in ids {
                        d.data
                            .pretensions
                            .retain(|p| !(p.case == d.pt_case && p.member == id));
                        d.data.pretensions.push(PretensionLoad {
                            case: d.pt_case,
                            member: id,
                            force: d.pt_force,
                        });
                    }
                    d.error = None;
                }
                Ok(_) => d.error = Some("no elements".into()),
                Err(e) => d.error = Some(e),
            }
        }
    });
}

fn nonlinear_ui(ui: &mut egui::Ui, d: &mut CableDraft, model: &EditModel) {
    ui.label(theme::small(
        tr("Large-displacement static analysis of the cables (catenary / tension-only truss, updated geometry) with the beams \
         linear + P-Δ of their axial forces; Newton–Raphson with equal load steps. Results: 'NL: <case>' in the result selector."),
    ));
    let c = &mut d.data.control;
    let def = NonlinearControl::default();
    ui.label(tr("Load cases analysed nonlinear"));
    ui.horizontal_wrapped(|ui| {
        for lc in model.load_cases() {
            let mut on = c.cases.contains(&lc.id.0);
            if ui.checkbox(&mut on, trs(&lc.name)).changed() {
                if on {
                    c.cases.push(lc.id.0);
                } else {
                    c.cases.retain(|x| *x != lc.id.0);
                }
            }
        }
    });
    egui::Grid::new("p10_nl")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            row_usize(
                ui,
                "Load steps",
                &mut c.load_steps,
                def.load_steps,
                1..=1000,
                CODE,
            );
            row_usize(
                ui,
                "Max iterations / step",
                &mut c.max_iterations,
                def.max_iterations,
                1..=1000,
                CODE,
            );
            row(
                ui,
                "Convergence (force norm)",
                &mut c.tolerance,
                def.tolerance,
                "default (tighter than Civil NX 1e-3)",
            );
            row_bool(
                ui,
                "Beam P-Δ (geometric stiffness)",
                &mut c.beam_geometric,
                def.beam_geometric,
                "partial: beams small-rotation",
            );
            row_bool(
                ui,
                "Elastic catenary (else truss)",
                &mut c.catenary,
                def.catenary,
                CODE,
            );
        });
    ui.separator();
    ui.label(egui::RichText::new(tr("Linear analysis of cables")).strong());
    ui.label(theme::small(
        tr("Civil NX: in linear analysis a cable element is an equivalent (Ernst) truss and may carry compression \
         (a warning lists such cables). Optional tension-only iteration (Main Control Data style): compressed cables \
         are removed and the case re-solved; such results are no longer linearly superposable."),
    ));
    let l = &mut d.data.linear;
    let ld = viewport_poc::cable::LinearCableControl::default();
    egui::Grid::new("p10_lin")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            row_bool(
                ui,
                "Tension-only iteration",
                &mut l.tension_only,
                ld.tension_only,
                "default off = Civil NX equivalent truss",
            );
            row_usize(
                ui,
                "Iterations / load case",
                &mut l.max_iterations,
                ld.max_iterations,
                1..=1000,
                "default (Civil NX: user input)",
            );
            row(
                ui,
                "Convergence (displacement norm)",
                &mut l.tolerance,
                ld.tolerance,
                "default (Civil NX: user input)",
            );
            row(
                ui,
                "Slack stiffness factor",
                &mut l.slack_factor,
                ld.slack_factor,
                "implementation choice",
            );
        });
}

fn bound_text(v: Option<f64>) -> String {
    v.map_or(String::new(), |x| format!("{x}"))
}

fn parse_bound(t: &str) -> Option<f64> {
    t.trim().parse().ok()
}

fn ulf_ui(
    ui: &mut egui::Ui,
    d: &mut CableDraft,
    model: &EditModel,
    res: Option<&(usize, UlfOutcome)>,
    act: &mut Actions,
) {
    ui.label(theme::small(
        tr("Find the factors x of the unknown load cases minimising the objective (Σ w·x², Σ w·|x| or max w·|x|) subject to constraints on \
         displacements, beam forces, reactions or cable forces of base + Σ x·case (linear superposition of the linear case results)."),
    ));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Group"));
        let names: Vec<String> = d.data.ulf.iter().map(|u| u.name.clone()).collect();
        egui::ComboBox::from_id_salt("p10_ulf_sel")
            .selected_text(trs(names
                .get(d.ulf_sel)
                .cloned()
                .unwrap_or_else(|| "(none)".into())))
            .show_ui(ui, |ui| {
                for (k, n) in names.iter().enumerate() {
                    ui.selectable_value(&mut d.ulf_sel, k, trs(n));
                }
            });
        if ui.small_button(tr("New")).clicked() {
            d.data.ulf.push(UlfDef {
                name: trf!("ULF {}", "ULF {}", d.data.ulf.len() + 1),
                ..Default::default()
            });
            d.ulf_sel = d.data.ulf.len() - 1;
        }
        if ui.small_button(tr("Delete")).clicked() && d.ulf_sel < d.data.ulf.len() {
            d.data.ulf.remove(d.ulf_sel);
            d.ulf_sel = d.ulf_sel.saturating_sub(1);
        }
    });
    let Some(u) = d.data.ulf.get_mut(d.ulf_sel) else {
        return;
    };
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Name"));
        ui.text_edit_singleline(&mut u.name);
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Objective"));
        combo_u8(ui, "p10_ulf_obj", &mut u.objective, &ULF_OBJECTIVES);
        ui.label(theme::small(match u.objective {
            0 => "Civil NX default; Lawson–Hanson least-distance (NNLS) solver",
            1 => {
                "LP: two-phase dense simplex, Bland's rule (name from Civil NX recalled — partial)"
            }
            _ => "LP: min t, −t ≤ w·x ≤ t; two-phase dense simplex, Bland's rule (partial)",
        }));
        if reset(ui, u.objective != 0) {
            u.objective = 0;
        }
    });
    egui::CollapsingHeader::new(trf!(
        "Base load cases ({})",
        "基本荷载工况（{}）",
        u.base.len()
    ))
    .id_salt("p10_ulf_base")
    .show(ui, |ui| {
        let mut rm = None;
        for (k, (c, f)) in u.base.iter_mut().enumerate() {
            ui.horizontal_wrapped(|ui| {
                case_combo(ui, ("p10_ulf_b", k), model, c);
                ui.add(egui::DragValue::new(f).speed(0.01));
                if ui.small_button(tr("Remove")).clicked() {
                    rm = Some(k);
                }
            });
        }
        if let Some(k) = rm {
            u.base.remove(k);
        }
        if ui.small_button(tr("Add base case")).clicked() {
            u.base.push((model.active_case().0, 1.0));
        }
    });
    egui::CollapsingHeader::new(trf!(
        "Unknown load cases ({})",
        "未知荷载工况（{}）",
        u.unknowns.len()
    ))
    .id_salt("p10_ulf_unk")
    .show(ui, |ui| {
        let mut rm = None;
        egui::ScrollArea::vertical()
            .id_salt("p10_ulf_unk_s")
            .max_height(160.0)
            .show(ui, |ui| {
                egui::Grid::new("p10_ulf_u")
                    .num_columns(5)
                    .striped(true)
                    .show(ui, |ui| {
                        for h in ["Case", "Weight", "Lower", "Upper", ""] {
                            ui.label(theme::small(h));
                        }
                        ui.end_row();
                        for k in 0..u.unknowns.len() {
                            case_combo(ui, ("p10_ulf_uc", k), model, &mut u.unknowns[k]);
                            ui.add(
                                egui::DragValue::new(&mut u.weights[k])
                                    .speed(0.01)
                                    .range(1e-9..=1e9),
                            );
                            let mut lo = bound_text(u.lower[k]);
                            if ui
                                .add(egui::TextEdit::singleline(&mut lo).desired_width(60.0))
                                .changed()
                            {
                                u.lower[k] = parse_bound(&lo);
                            }
                            let mut hi = bound_text(u.upper[k]);
                            if ui
                                .add(egui::TextEdit::singleline(&mut hi).desired_width(60.0))
                                .changed()
                            {
                                u.upper[k] = parse_bound(&hi);
                            }
                            if ui.small_button(tr("Remove")).clicked() {
                                rm = Some(k);
                            }
                            ui.end_row();
                        }
                    });
            });
        if let Some(k) = rm {
            u.unknowns.remove(k);
            u.weights.remove(k);
            u.lower.remove(k);
            u.upper.remove(k);
        }
        if ui.small_button(tr("Add unknown case")).clicked() {
            u.unknowns.push(model.active_case().0);
            u.weights.push(1.0);
            u.lower.push(None);
            u.upper.push(None);
        }
    });
    egui::CollapsingHeader::new(trf!(
        "Constraints ({})",
        "约束条件（{}）",
        u.constraints.len()
    ))
    .id_salt("p10_ulf_con")
    .show(ui, |ui| {
        let mut rm = None;
        egui::ScrollArea::vertical()
            .id_salt("p10_ulf_con_s")
            .max_height(180.0)
            .show(ui, |ui| {
                egui::Grid::new("p10_ulf_c")
                    .num_columns(8)
                    .striped(true)
                    .show(ui, |ui| {
                        for h in [
                            "Name",
                            "Type",
                            "Node / elem",
                            "Comp",
                            "Bound",
                            "v1",
                            "v2",
                            "",
                        ] {
                            ui.label(theme::small(h));
                        }
                        ui.end_row();
                        for (k, c) in u.constraints.iter_mut().enumerate() {
                            ui.add(egui::TextEdit::singleline(&mut c.name).desired_width(90.0));
                            combo_u8(ui, ("p10_ulf_ck", k), &mut c.kind, &ULF_KINDS);
                            ui.horizontal_wrapped(|ui| {
                                ui.add(egui::DragValue::new(&mut c.id));
                                if c.kind == 1 {
                                    ui.checkbox(&mut c.j_end, "j");
                                }
                            });
                            if c.kind == 3 {
                                ui.label("T");
                            } else {
                                let comps: [&str; 6] = if c.kind == 1 {
                                    ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]
                                } else {
                                    ["Dx", "Dy", "Dz", "Rx", "Ry", "Rz"]
                                };
                                combo_u8(ui, ("p10_ulf_cc", k), &mut c.comp, &comps);
                            }
                            combo_u8(ui, ("p10_ulf_cb", k), &mut c.bound, &ULF_BOUNDS);
                            ui.add(egui::DragValue::new(&mut c.v1).speed(0.001));
                            if c.bound == 3 {
                                ui.add(egui::DragValue::new(&mut c.v2).speed(0.001));
                            } else {
                                ui.label("");
                            }
                            if ui.small_button(tr("Remove")).clicked() {
                                rm = Some(k);
                            }
                            ui.end_row();
                        }
                    });
            });
        if let Some(k) = rm {
            u.constraints.remove(k);
        }
        if ui.small_button(tr("Add constraint")).clicked() {
            u.constraints.push(UlfConstraintDef {
                name: format!("C{}", u.constraints.len() + 1),
                comp: 1,
                ..Default::default()
            });
        }
    });
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Apply + solve ULF")).clicked() {
            act.run_ulf = true;
        }
        if ui
            .button(tr("Create load combination"))
            .on_hover_text(tr("base + Σ x·unknown as a new combination (undoable)"))
            .clicked()
        {
            act.ulf_combo = true;
        }
        if ui
            .button(tr("Apply factors to pretension loads"))
            .on_hover_text(tr(
                "scale the pretension loads of every unknown case by its factor (undoable)",
            ))
            .clicked()
        {
            act.ulf_apply = true;
        }
        if ui.button(tr("Cable Force Tuning…")).clicked() {
            act.tuning = true;
        }
    });
    if let Some((i, o)) = res
        && *i == d.ulf_sel
    {
        ui.label(trf!(
            "Objective {} = {:.6e}",
            "目标函数 {} = {:.6e}",
            ULF_OBJECTIVES[u.objective.min(2) as usize],
            o.objective
        ));
        egui::ScrollArea::vertical()
            .id_salt("p10_ulf_res")
            .max_height(160.0)
            .show(ui, |ui| {
                egui::Grid::new("p10_ulf_r")
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        for (c, f) in &o.factors {
                            ui.label(trs(case_name(model, *c)));
                            ui.label(format!("{f:.6}"));
                            ui.end_row();
                        }
                    });
            });
    }
}

fn arr_rows(ui: &mut egui::Ui, names: [&str; 6], v: &mut [f64; 6], def: &[f64; 6]) {
    for k in 0..6 {
        row(ui, names[k], &mut v[k], def[k], DEMO);
    }
}

const SEC: [&str; 6] = [
    "E (Pa)",
    "G (Pa)",
    "A (m²)",
    "Iy vertical (m⁴)",
    "Iz lateral (m⁴)",
    "J (m⁴)",
];

fn stayed_ui(ui: &mut egui::Ui, d: &mut CableDraft) {
    ui.label(theme::small(
        tr("Two-pylon single-plane cable-stayed bridge (Z up, deck along X). Unit pretension case per symmetric cable group (PT-S k / PT-M k, \
         both pylons); ULF group 'Deck profile': main-span anchors dz = 0, pylon-top dx = 0, side-span anchors |dz| ≤ tol, cable forces ≥ Tmin, factors ≥ 0."),
    ));
    let p = &mut d.stayed;
    let def = CableStayedInput::default();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Layout"));
        ui.radio_value(&mut p.layout, 0, tr("Fan"));
        ui.radio_value(&mut p.layout, 1, tr("Harp"));
    });
    egui::ScrollArea::vertical().max_height(420.0).show(ui, |ui| {
        egui::Grid::new("p10_cs").num_columns(4).striped(true).show(ui, |ui| {
            row(ui, "Side span (m)", &mut p.side_span, def.side_span, DEMO);
            row(ui, "Main span (m)", &mut p.main_span, def.main_span, DEMO);
            row(ui, "Pylon height above deck (m)", &mut p.pylon_height, def.pylon_height, DEMO);
            row(ui, "Pylon below deck (m)", &mut p.pylon_below, def.pylon_below, DEMO);
            row_usize(ui, "Cables per pylon side", &mut p.cables, def.cables, 1..=40, DEMO);
            if p.layout == 0 {
                row(ui, "Fan anchor zone (m)", &mut p.fan_zone, def.fan_zone, DEMO);
            } else {
                row(ui, "Harp lowest anchor (m)", &mut p.harp_bottom, def.harp_bottom, DEMO);
            }
            arr_rows(ui, SEC, &mut p.girder, &def.girder);
            row(ui, "Girder density (kg/m³)", &mut p.girder_density, def.girder_density, DEMO);
            arr_rows(ui, SEC, &mut p.pylon, &def.pylon);
            row(ui, "Pylon density (kg/m³)", &mut p.pylon_density, def.pylon_density, DEMO);
            row(ui, "Cable E (Pa)", &mut p.cable_e, def.cable_e, DEMO);
            row(ui, "Cable area (m²)", &mut p.cable_area, def.cable_area, DEMO);
            row(ui, "Cable density (kg/m³)", &mut p.cable_density, def.cable_density, DEMO);
            row(ui, "SIDL (N/m)", &mut p.sidl, def.sidl, DEMO);
            row(ui, "Unit pretension (N)", &mut p.unit_pretension, def.unit_pretension, DEMO);
            row(ui, "ULF side-span |dy| tolerance (m)", &mut p.ulf_side_tolerance, def.ulf_side_tolerance, DEMO);
            row(ui, "ULF minimum cable force (N)", &mut p.ulf_min_cable_force, def.ulf_min_cable_force, DEMO);
            row_bool(ui, "Forward construction stages", &mut p.stages, def.stages, DEMO);
            ui.label(tr("Tower–deck connection"));
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut p.deck_pylon_fixed, true, tr("Fixed"));
                ui.radio_value(&mut p.deck_pylon_fixed, false, tr("Bearing"));
            });
            // Wrapped: the one-line note set the status column width and
            // pushed the wizard past the dialog cap (UI-leftovers sweep).
            ui.scope(|ui| {
                ui.set_max_width(260.0);
                ui.add(
                    egui::Label::new(theme::small(if p.deck_pylon_fixed {
                        "default: rigid tower–deck connection — backward CS closes exactly"
                    } else {
                        "bearing: first stay pair statically determinate — backward CS uses min-norm least squares (warning)"
                    }))
                    .wrap(),
                );
            });
            if reset(ui, p.deck_pylon_fixed != def.deck_pylon_fixed) {
                p.deck_pylon_fixed = def.deck_pylon_fixed;
            }
            ui.end_row();
        });
    });
}

fn suspension_ui(ui: &mut egui::Ui, d: &mut CableDraft) {
    ui.label(theme::small(
        tr("Three-span suspension bridge (single cable plane, unsuspended hinged side spans). Form finding: funicular main cable through the \
         sag at midspan under the hanger loads (deck + girder weight) and the cable weight per arc length (iterated); catenary unstressed \
         lengths at the form-finding H; dead load analysed geometrically nonlinear."),
    ));
    let p = &mut d.susp;
    let def = SuspensionInput::default();
    if let Ok((h, _, _, ss)) = viewport_poc::cable::suspension_form(p) {
        let w = viewport_poc::cable::deck_line_load(p)
            + p.cable_density * viewport_poc::cable::G * p.cable_area;
        ui.label(trf!(
            "Form finding: H = {:.4e} N (parabola wL²/(8f) = {:.4e} N), side-cable sag {:.3} m",
            "找形分析：H = {:.4e} N（抛物线 wL²/(8f) = {:.4e} N），边缆垂度 {:.3} m",
            h,
            w * p.main_span * p.main_span / (8.0 * p.sag),
            ss
        ));
    }
    egui::ScrollArea::vertical()
        .max_height(420.0)
        .show(ui, |ui| {
            egui::Grid::new("p10_sb")
                .num_columns(4)
                .striped(true)
                .show(ui, |ui| {
                    row(ui, "Main span (m)", &mut p.main_span, def.main_span, DEMO);
                    row(ui, "Side span (m)", &mut p.side_span, def.side_span, DEMO);
                    row(ui, "Sag f (m)", &mut p.sag, def.sag, DEMO);
                    row(
                        ui,
                        "Cable clearance above deck (m)",
                        &mut p.clearance,
                        def.clearance,
                        DEMO,
                    );
                    row(
                        ui,
                        "Hanger spacing (m)",
                        &mut p.hanger_spacing,
                        def.hanger_spacing,
                        DEMO,
                    );
                    row(
                        ui,
                        "Deck superimposed load (N/m)",
                        &mut p.deck_load,
                        def.deck_load,
                        DEMO,
                    );
                    row(ui, "Cable E (Pa)", &mut p.cable_e, def.cable_e, DEMO);
                    row(
                        ui,
                        "Main cable area (m²)",
                        &mut p.cable_area,
                        def.cable_area,
                        DEMO,
                    );
                    row(
                        ui,
                        "Cable density (kg/m³)",
                        &mut p.cable_density,
                        def.cable_density,
                        DEMO,
                    );
                    row(
                        ui,
                        "Hanger area (m²)",
                        &mut p.hanger_area,
                        def.hanger_area,
                        DEMO,
                    );
                    arr_rows(ui, SEC, &mut p.girder, &def.girder);
                    row(
                        ui,
                        "Girder density (kg/m³)",
                        &mut p.girder_density,
                        def.girder_density,
                        DEMO,
                    );
                    arr_rows(ui, SEC, &mut p.tower, &def.tower);
                    row(
                        ui,
                        "Tower below deck (m)",
                        &mut p.tower_below,
                        def.tower_below,
                        DEMO,
                    );
                    row_usize(
                        ui,
                        "Arc-weight iterations",
                        &mut p.arc_weight_iterations,
                        def.arc_weight_iterations,
                        0..=20,
                        "partial",
                    );
                });
        });
}

// ── Viewport overlay ────────────────────────────────────────────────────

/// Cable axial forces of the active result (colour: tension blue →
/// red by magnitude, compression magenta; label in kN).
pub fn draw_overlays(app: &ViewportApp, rect: egui::Rect, painter: &egui::Painter, w: f64, h: f64) {
    if !app.p10.show_forces {
        return;
    }
    let (Some(model), Some(r)) = (app.project.model.as_ref(), app.analysis_result()) else {
        return;
    };
    let c = model.cable();
    if c.elements.is_empty() {
        return;
    }
    let proj = |p: [f64; 3]| {
        app.camera
            .project(p, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    };
    let forces: Vec<(MemberId, f64)> = c
        .elements
        .iter()
        .filter_map(|d| {
            let mi = model.member_index(MemberId(d.member))?;
            let f = r.member_end_forces.get(mi)?;
            Some((MemberId(d.member), 0.5 * (f[6] - f[0])))
        })
        .collect();
    let tmax = forces.iter().map(|x| x.1.abs()).fold(1.0, f64::max);
    let font = egui::FontId::proportional(10.0);
    let mut labels: Vec<egui::Pos2> = Vec::new();
    for (id, t) in &forces {
        let Some(m) = model.member(*id) else { continue };
        let (Some(a), Some(b)) = (model.node(m.node_i), model.node(m.node_j)) else {
            continue;
        };
        let (Some(pa), Some(pb)) = (proj([a.x, a.y, a.z]), proj([b.x, b.y, b.z])) else {
            continue;
        };
        let q = (t.abs() / tmax) as f32;
        let col = if *t < 0.0 {
            egui::Color32::from_rgb(200, 0, 200)
        } else {
            egui::Color32::from_rgb(
                (40.0 + 215.0 * q) as u8,
                (110.0 * (1.0 - q)) as u8,
                (230.0 * (1.0 - q)) as u8,
            )
        };
        painter.line_segment([pa, pb], egui::Stroke::new(3.0_f32, col));
        let at = pa.lerp(pb, 0.5);
        if labels.iter().any(|l| (*l - at).length() < 30.0) {
            continue;
        }
        labels.push(at);
        crate::ui::labels::text(
            painter,
            at,
            egui::Align2::CENTER_BOTTOM,
            format!("{:.0}", t / 1e3),
            font.clone(),
            col,
            crate::ui::labels::PRIO_VALUE,
        );
    }
    painter.text(
        egui::pos2(rect.left() + 12.0, rect.top() + 12.0),
        egui::Align2::LEFT_TOP,
        trf!(
            "Cable force (kN), max |T| = {:.0} kN",
            "索力（kN），max |T| = {:.0} kN",
            tmax / 1e3
        ),
        egui::FontId::proportional(12.0),
        egui::Color32::LIGHT_GRAY,
    );
}

// ── Tables ──────────────────────────────────────────────────────────────

/// Model tables: cable elements, pretension loads.
pub(crate) fn model_rows(
    model: &EditModel,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let s = |t: &str| t.to_string();
    let c = model.cable();
    match kind {
        T::CableElement => (
            [
                "Elem",
                "Node i",
                "Node j",
                "Input",
                "Value",
                "Ernst",
                "T ref (N)",
                "E_eq (Pa)",
                "A (m²)",
                "w (N/m)",
                "L0 catenary (m)",
            ]
            .map(s)
            .to_vec(),
            c.elements
                .iter()
                .map(|d| {
                    let Some(m) = model.member(MemberId(d.member)) else {
                        return vec![d.member.to_string(), s("(missing)")];
                    };
                    vec![
                        d.member.to_string(),
                        m.node_i.0.to_string(),
                        m.node_j.0.to_string(),
                        PRETENSION_KINDS[d.kind.min(2) as usize].into(),
                        fmt_num(d.value),
                        if d.ernst { s("yes") } else { s("no") },
                        fmt_num(model.cable_reference_tension(m, d)),
                        fmt_num(model.cable_linear_modulus(m, d)),
                        fmt_num(m.section.area()),
                        fmt_num(m.density * model.gravity() * m.section.area()),
                        model
                            .cable_unstressed_length(m, d, true)
                            .map_or_else(|e| e, |v| format!("{v:.6}")),
                    ]
                })
                .collect(),
        ),
        T::PretensionLoad => (
            ["Load case", "Elem", "Pretension (N)"].map(s).to_vec(),
            c.pretensions
                .iter()
                .map(|p| {
                    vec![
                        case_name(model, p.case),
                        p.member.to_string(),
                        fmt_num(p.force),
                    ]
                })
                .collect(),
        ),
        _ => (Vec::new(), Vec::new()),
    }
}

/// Result tables: cable forces, ULF result.
pub(crate) fn result_rows(
    app: &ViewportApp,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let s = |t: &str| t.to_string();
    let (Some(model), Some(an)) = (app.project.model.as_ref(), app.project.analysis.as_ref())
    else {
        return (
            vec![s("(no analysis result — run the analysis)")],
            Vec::new(),
        );
    };
    match kind {
        T::CableForce => {
            // Linear rows: T i / T j are the end tensions of the equivalent
            // truss (they differ by the axial self-weight component of an
            // inclined cable); the state uses the mean axial force.
            let header = ["Result", "Elem", "T i (N)", "T j (N)", "H (N)", "State"]
                .map(s)
                .to_vec();
            let mut rows = Vec::new();
            for nl in an.cable.iter().flat_map(|c| c.nonlinear.iter()) {
                for (id, ti, tj, h, slack) in &nl.cables {
                    rows.push(vec![
                        trf!("NL {}", "NL {}", nl.name),
                        id.to_string(),
                        fmt_num(*ti),
                        fmt_num(*tj),
                        fmt_num(*h),
                        if *slack {
                            s("slack")
                        } else if nl.converged {
                            s("taut")
                        } else {
                            s("not converged")
                        },
                    ]);
                }
            }
            let sets = an.cases.iter().map(|c| (c.name.clone(), &c.result)).chain(
                an.combinations
                    .iter()
                    .map(|c| (trf!("Combo {}", "组合 {}", c.name), &c.result)),
            );
            for (name, r) in sets {
                for d in &model.cable().elements {
                    let Some(mi) = model.member_index(MemberId(d.member)) else {
                        continue;
                    };
                    let Some(f) = r.member_end_forces.get(mi) else {
                        continue;
                    };
                    let n = 0.5 * (f[6] - f[0]);
                    rows.push(vec![
                        name.clone(),
                        d.member.to_string(),
                        fmt_num(-f[0]),
                        fmt_num(f[6]),
                        s("—"),
                        if n < 0.0 {
                            s("compression (linear truss)")
                        } else if -f[0] < 0.0 || f[6] < 0.0 {
                            s("linear (end compression from self weight)")
                        } else {
                            s("linear")
                        },
                    ]);
                }
            }
            (header, rows)
        }
        T::UlfResult => {
            let Some((i, o)) = current_ulf(app) else {
                return (
                    vec![s(
                        "(no current ULF result — Unknown Load Factor › Apply + solve ULF)",
                    )],
                    Vec::new(),
                );
            };
            let name = model
                .cable()
                .ulf
                .get(i)
                .map_or_else(String::new, |u| u.name.clone());
            let mut rows: Vec<Vec<String>> = o
                .factors
                .iter()
                .map(|(c, f)| {
                    vec![
                        name.clone(),
                        s("factor"),
                        case_name(model, *c),
                        format!("{f:.6}"),
                        String::new(),
                    ]
                })
                .collect();
            rows.extend(o.responses.iter().map(|(n, v, b)| {
                vec![
                    name.clone(),
                    s("constraint"),
                    n.clone(),
                    format!("{v:.6e}"),
                    b.clone(),
                ]
            }));
            let obj = model.cable().ulf.get(i).map_or(0, |u| u.objective.min(2)) as usize;
            rows.push(vec![
                name,
                s("objective"),
                s(viewport_poc::cable::ULF_OBJECTIVES[obj]),
                format!("{:.6e}", o.objective),
                String::new(),
            ]);
            (
                ["Group", "Kind", "Item", "Value", "Bound"].map(s).to_vec(),
                rows,
            )
        }
        _ => (Vec::new(), Vec::new()),
    }
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_P10_DEMO=<scenario>` (debug builds only): `axis` (P8 demo, vertical
/// deflection of SIDL), `stayed` (fan wizard + ULF combination cable
/// forces), `ulf` (ULF dialog + result table), `harp` (harp wizard dialog),
/// `suspension` (suspension wizard + nonlinear DL), `elements` (cable
/// element table).
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    use viewport_poc::app_state::ActiveResult;
    let Ok(scenario) = std::env::var("NX_P10_DEMO") else {
        return;
    };
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.p10.pin_right = true;
    if let Some(t) = crate::ui::nx::registry::tab_named("Bridge") {
        app.nx_tab = t;
    }
    // NX_ASYNC=1: the `backward` scenario runs through the background job
    // (UI responsive from the first frame; used for frame-time checks).
    let asynchronous = std::env::var("NX_ASYNC").as_deref() == Ok("1");
    let load = |app: &mut ViewportApp, name: &str, m: EditModel| {
        app.project.load_model(name.into(), m);
        app.history.clear();
        app.rebuild_scene();
        if !(asynchronous && scenario == "backward") {
            app.run_solve();
        }
    };
    match scenario.as_str() {
        "axis" => {
            let m = viewport_poc::stage::p8_demo_bridge();
            load(app, "P8 demo bridge (axis fix)", m);
            if let Some(model) = app.project.model.as_ref()
                && let Some(c) = model.load_cases().iter().find(|c| c.name == "SIDL")
            {
                let id = c.id;
                app.project.set_active_case(id);
            }
            app.display.mode = viewport_poc::display::ResultViewMode::Deformed;
            app.table_kind = TableKind::ResultDisplacement;
            app.display.deformation_scale = 3000.0;
            app.camera
                .set_view(viewport_poc::camera::StandardView::Front);
            app.camera.zoom(0.14);
        }
        "stayed" | "ulf" => {
            let m = viewport_poc::cable::cable_stayed_wizard(&CableStayedInput::default())
                .expect("wizard");
            load(app, "Cable-stayed demo", m);
            let out = app.run_ulf(0).expect("ULF");
            let def = app.project.model.as_ref().unwrap().cable().ulf[0].clone();
            let mut id = None;
            app.commit_prop("ULF combination".into(), |m| {
                id = Some(m.ulf_combination(&def, &out)?);
                Ok(())
            });
            app.history.clear();
            app.run_solve();
            let _ = app.run_ulf(0);
            if let Some(id) = id {
                app.project.set_active_combination(id);
            }
            app.p10.show_forces = true;
            app.camera
                .set_view(viewport_poc::camera::StandardView::Front);
            app.camera.zoom(if scenario == "ulf" { 0.2 } else { 0.16 });
            if scenario == "ulf" {
                app.camera.pan(-250.0, 0.0);
                app.table_kind = TableKind::UlfResult;
                app.open_cable_tool(CableTool::Ulf);
                if let Some(d) = app.p10.draft.as_mut() {
                    d.error = None;
                }
            } else {
                app.table_kind = TableKind::CableForce;
            }
        }
        "harp" => {
            let input = CableStayedInput {
                layout: 1,
                stages: true,
                ..Default::default()
            };
            let m = viewport_poc::cable::cable_stayed_wizard(&input).expect("wizard");
            load(app, "Cable-stayed harp demo", m);
            app.table_kind = TableKind::CableElement;
            app.camera
                .set_view(viewport_poc::camera::StandardView::Front);
            app.camera.zoom(0.2);
            app.camera.pan(-250.0, 0.0);
            app.open_cable_tool(CableTool::StayedWizard);
        }
        "suspension" => {
            let m = viewport_poc::cable::suspension_wizard(&SuspensionInput::default())
                .expect("wizard");
            load(app, "Suspension demo", m);
            app.project.set_active_dynamic(ActiveResult::Nonlinear, 0);
            app.display.mode = viewport_poc::display::ResultViewMode::Deformed;
            app.p10.show_forces = true;
            app.table_kind = TableKind::CableForce;
            app.camera
                .set_view(viewport_poc::camera::StandardView::Front);
            app.camera.zoom(0.22);
            app.camera.pan(-270.0, 0.0);
            app.open_cable_tool(CableTool::SuspensionWizard);
        }
        "backward" | "tuning" => {
            let input = CableStayedInput {
                stages: true,
                deck_pylon_fixed: true,
                ..Default::default()
            };
            let m = viewport_poc::cable::cable_stayed_wizard(&input).expect("wizard");
            load(app, "Cable-stayed staged demo (P10b)", m);
            app.camera
                .set_view(viewport_poc::camera::StandardView::Front);
            app.camera.zoom(0.2);
            app.camera.pan(-250.0, 0.0);
            app.p10.show_forces = true;
            if scenario == "backward" {
                app.open_backward();
                if asynchronous {
                    app.start_job(crate::ui::jobs::JobKind::Backward);
                } else {
                    app.run_backward().expect("backward");
                }
                // Show the forward check: final CS stage step with tensions.
                app.table_kind = if std::env::var("NX_P10B_TABLE").as_deref() == Ok("camber") {
                    TableKind::BackwardCamber
                } else {
                    TableKind::BackwardCable
                };
            } else {
                app.open_tuning(0);
                if let Some(t) = app.p10b.tuning.as_mut() {
                    for (k, x) in t.x.iter_mut().enumerate() {
                        if k % 4 == 1 {
                            *x *= 1.1;
                        }
                    }
                }
                app.table_kind = TableKind::CableTuning;
            }
        }
        "elements" => {
            let m = viewport_poc::cable::cable_stayed_wizard(&CableStayedInput::default())
                .expect("wizard");
            load(app, "Cable-stayed demo", m);
            app.table_kind = TableKind::CableElement;
            app.camera
                .set_view(viewport_poc::camera::StandardView::Front);
            app.camera.zoom(0.2);
            app.camera.pan(-250.0, 0.0);
            app.open_cable_tool(CableTool::Elements);
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::CableTool;

    #[test]
    fn every_cable_tool_has_a_unique_command_id() {
        let ids: std::collections::HashSet<String> = CableTool::ALL
            .iter()
            .map(|&t| crate::ui::commands::Command::Cable(t).id())
            .collect();
        assert_eq!(ids.len(), CableTool::ALL.len());
        for t in CableTool::ALL {
            assert!(
                crate::ui::commands::Command::ALL.contains(&crate::ui::commands::Command::Cable(t))
            );
        }
    }
}
