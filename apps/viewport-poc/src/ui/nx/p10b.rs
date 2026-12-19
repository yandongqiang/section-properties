//! Civil NX roadmap phase P10b: *Backward Construction Stage Analysis*
//! (cable installation tensions / unstressed lengths / pre-camber from the
//! completed-bridge ULF state, forward check) and *Cable Force Tuning*
//! (manual factor adjustment with instant responses through the influence
//! matrix of the unit pretension cases, constraint status, write back).
//!
//! Settings live in `ConstructionData::cable_install` and `UlfDef`; every
//! change goes through [`ViewportApp::commit_prop`] (one undo step, saved).

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::backward::{BackwardOutput, CableInstall, FPK_STATUS, INSTALL_METHODS, K_STATUS};
use viewport_poc::cable::{ULF_OBJECTIVES, UlfDef, UlfInfluence};
use viewport_poc::edit_model::LoadCaseId;

use super::super::theme;
use super::p2::fmt_num;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Cable Force Tuning state.
#[derive(Debug, Clone)]
pub struct TuningState {
    pub def: UlfDef,
    pub inf: UlfInfluence,
    /// ULF optimum (reference).
    pub solved: Vec<f64>,
    /// Current (tuned) factors.
    pub x: Vec<f64>,
    /// Unknowns shown (cable picking); empty = all.
    pub picked: Vec<bool>,
    pub step: f64,
    pub revision: u64,
}

/// P10b dialog state.
#[derive(Default)]
pub struct P10bState {
    pub backward_open: bool,
    pub draft: CableInstall,
    pub backward: Option<(u64, BackwardOutput)>,
    pub tuning: Option<TuningState>,
    pub error: Option<String>,
}

/// Value-column width of the backward dialog grid (UI-leftovers sweep: the
/// one-line checkbox texts pushed the dialog to ~780 px).
const VALUE_W: f32 = 340.0;

const STEP: f64 = 0.01;

impl ViewportApp {
    fn ensure_solved(&mut self) -> Result<(), String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        Ok(())
    }

    pub(crate) fn open_backward(&mut self) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        self.p10b.draft = model.cable_install().clone();
        self.p10b.backward_open = true;
        self.p10b.error = None;
    }

    pub(crate) fn run_backward(&mut self) -> Result<(), String> {
        self.ensure_solved()?;
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let out = model.run_backward(&an.cases)?;
        self.apply_backward_output(out);
        Ok(())
    }

    /// Install a backward-analysis output (sync run or background job) with
    /// its warnings.
    pub(crate) fn apply_backward_output(&mut self, out: viewport_poc::backward::BackwardOutput) {
        let Some(rev) = self.project.model.as_ref().map(|m| m.revision()) else {
            return;
        };
        if let Some(w) = out.lsq_warning() {
            self.messages.push(AppMessage::warning(w));
        }
        if let Some((n, ng)) = out.check_counts().filter(|c| c.1 > 0) {
            self.messages.push(AppMessage::warning(trf!(
                "Backward CS: cable force limit check — {ng} of {n} cables NG (T > fpk·A/K)",
                "倒拆：索力限值检查——{ng} 项 NG，共 {n} 根索（T > fpk·A/K）"
            )));
        }
        if out.bounded && !out.at_bound.is_empty() {
            self.messages.push(AppMessage::warning(trf!(
                "Backward CS: {} installation forces at the limit fpk·A/K construction — target cable forces not reachable (cable closure error {:.2e})", "倒拆：{} 根安装索力达到 fpk·A/K 施工限值——目标索力不可达（索合龙误差 {:.2e}）",
                out.at_bound.len(),
                out.closure.0
            )));
        }
        self.p10b.backward = Some((rev, out));
    }

    pub(crate) fn open_tuning(&mut self, ulf: usize) {
        // GUI optimisation round: a stale analysis is re-solved in the
        // background first; the dialog opens when it finishes.
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.after_analysis(crate::ui::jobs::Followup::OpenTuning(ulf));
            return;
        }
        let (Some(model), Some(an)) = (self.project.model.as_ref(), self.project.analysis.as_ref())
        else {
            return;
        };
        let Some(def) = model.cable().ulf.get(ulf).cloned() else {
            self.messages.push(AppMessage::error(tr("Cable Force Tuning needs an Unknown Load Factor group (Results › Unknown Load Factor)")));
            return;
        };
        let r = model
            .ulf_influence(&def, &an.cases)
            .and_then(|inf| model.run_ulf(&def, &an.cases).map(|o| (inf, o)));
        match r {
            Ok((inf, out)) => {
                let solved: Vec<f64> = out.factors.iter().map(|f| f.1).collect();
                self.p10b.tuning = Some(TuningState {
                    picked: vec![true; solved.len()],
                    x: solved.clone(),
                    solved,
                    def,
                    inf,
                    step: STEP,
                    revision: model.revision(),
                });
                self.p10b.error = None;
            }
            Err(e) => self.messages.push(AppMessage::error(trf!(
                "Cable Force Tuning: {e}",
                "索力调整：{e}"
            ))),
        }
    }
}

fn case_name(model: &viewport_poc::edit_model::EditModel, c: u32) -> String {
    model
        .load_case(LoadCaseId(c))
        .map_or(format!("#{c}"), |x| x.name.clone())
}

#[derive(Default)]
struct Act {
    save: bool,
    run: bool,
    apply: Option<u8>,
    tune_combo: bool,
    tune_apply: bool,
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let rev = model.revision();
    let mut act = Act::default();
    let pin = app.p10.pin_right;
    if app.p10b.backward_open {
        let mut open = true;
        let mut d = app.p10b.draft.clone();
        let cur = app
            .p10b
            .backward
            .as_ref()
            .filter(|(r, _)| *r == rev)
            .map(|(_, o)| o);
        let mut win = egui::Window::new(tr("Backward Construction Stage Analysis"))
            .id(egui::Id::unique("nx_p10b_backward"))
            .resizable(false)
            .default_pos(egui::pos2(860.0, 110.0));
        if pin {
            win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
        }
        win.dockable(ctx, egui::Id::unique("nx_p10b_backward"), tr("Backward Construction Stage Analysis")).open(&mut open).show_scrolled(ctx, |ui| {
            ui.set_max_width(600.0);
            ui.label(theme::small(
                tr("Linear dismantling from the completed-bridge state of an Unknown Load Factor group (base + Σx·PT): each cable \
                 is released in the stage it was installed — its force there is the installation tension; deck displacement \
                 after a node's installation = pre-camber; forces left in stress-free members / boundaries = closure residual. \
                 Creep / shrinkage must be off (partial: no time-dependent or nonlinear backward analysis)."),
            ));
            let def = CableInstall::default();
            egui::Grid::new("p10b_bw").num_columns(3).striped(true).show(ui, |ui| {
                ui.label(tr("Target (ULF group)"));
                let names: Vec<String> = model.cable().ulf.iter().map(|u| u.name.clone()).collect();
                egui::ComboBox::from_id_salt("p10b_target")
                    .selected_text(trs(if d.target_ulf.is_empty() { names.first().cloned().unwrap_or_else(|| "(none)".into()) } else { d.target_ulf.clone() }))
                    .show_ui(ui, |ui| {
                        for n in &names {
                            ui.selectable_value(&mut d.target_ulf, n.clone(), trs(n));
                        }
                    });
                if theme::reset_button(ui, !d.target_ulf.is_empty()) {
                    d.target_ulf.clear();
                }
                ui.end_row();
                ui.label(tr("Cable force closure iteration"));
                ui.vertical(|ui| {
                    ui.set_max_width(VALUE_W);
                    ui.checkbox(&mut d.closure_iteration, theme::small(tr("forward cable forces = target (linear influence)")));
                });
                if theme::reset_button(ui, d.closure_iteration != def.closure_iteration) {
                    d.closure_iteration = def.closure_iteration;
                }
                ui.end_row();
                ui.label(tr("Closure tolerance (relative)"));
                ui.add(egui::DragValue::new(&mut d.closure_tol).speed(1e-7).range(1e-12..=0.1).max_decimals(10));
                if theme::reset_button(ui, d.closure_tol != def.closure_tol) {
                    d.closure_tol = def.closure_tol;
                }
                ui.end_row();
                // P10c: installation cable-force limit check.
                let dc = def.check;
                ui.label(tr("Cable force limit check"));
                ui.vertical(|ui| {
                    ui.set_max_width(VALUE_W);
                    ui.checkbox(&mut d.check.enabled, theme::small(tr("T ≤ fpk·A/K (installation & erection: K construction; final: K service) — shown, not enforced")));
                });
                if theme::reset_button(ui, d.check.enabled != dc.enabled) {
                    d.check.enabled = dc.enabled;
                }
                ui.end_row();
                if d.check.enabled {
                    ui.label(tr("fpk (MPa)"));
                    ui.vertical(|ui| {
                        ui.set_max_width(VALUE_W);
                        let mut v = d.check.fpk / 1e6;
                        if ui.add(egui::DragValue::new(&mut v).speed(10.0).range(1.0..=5000.0).max_decimals(1)).changed() {
                            d.check.fpk = v * 1e6;
                        }
                        ui.label(theme::small(FPK_STATUS));
                    });
                    if theme::reset_button(ui, d.check.fpk != dc.fpk) {
                        d.check.fpk = dc.fpk;
                    }
                    ui.end_row();
                    ui.label(tr("K service (completed bridge)"));
                    ui.vertical(|ui| {
                        ui.set_max_width(VALUE_W);
                        ui.add(egui::DragValue::new(&mut d.check.k_service).speed(0.01).range(0.1..=10.0).max_decimals(3));
                        ui.label(theme::small(K_STATUS));
                    });
                    if theme::reset_button(ui, d.check.k_service != dc.k_service) {
                        d.check.k_service = dc.k_service;
                    }
                    ui.end_row();
                    ui.label(tr("K construction"));
                    ui.vertical(|ui| {
                        ui.set_max_width(VALUE_W);
                        ui.add(egui::DragValue::new(&mut d.check.k_construction).speed(0.01).range(0.1..=10.0).max_decimals(3));
                        ui.label(theme::small(K_STATUS));
                    });
                    if theme::reset_button(ui, d.check.k_construction != dc.k_construction) {
                        d.check.k_construction = dc.k_construction;
                    }
                    ui.end_row();
                    ui.label(tr("Limit installation forces in the closure solve"));
                    ui.vertical(|ui| {
                        ui.set_max_width(VALUE_W);
                        ui.checkbox(&mut d.check.bound_in_solve, theme::small(tr("t ≤ fpk·A/K construction as inequality constraints (LDP / NNLS); needs the closure iteration")));
                    });
                    if theme::reset_button(ui, d.check.bound_in_solve != dc.bound_in_solve) {
                        d.check.bound_in_solve = dc.bound_in_solve;
                    }
                    ui.end_row();
                }
                // P10c: closure-segment lock-in adjustment.
                let da = def.adjust;
                ui.label(tr("Closure adjustment"));
                ui.vertical(|ui| {
                    ui.set_max_width(VALUE_W);
                    ui.checkbox(&mut d.adjust.counterweight, tr("Counterweight (vertical force at the closure tips, before closure, removed after)"));
                    ui.checkbox(&mut d.adjust.jacking, tr("Jacking (horizontal force pair across the closure, released after closure)"));
                    ui.label(theme::small(tr("Extra unknowns of the closure solve (weighted least squares with the installation tensions); needs the closure iteration. Default off.")));
                });
                if theme::reset_button(ui, d.adjust.counterweight != da.counterweight || d.adjust.jacking != da.jacking) {
                    d.adjust.counterweight = da.counterweight;
                    d.adjust.jacking = da.jacking;
                }
                ui.end_row();
                if d.adjust.enabled() {
                    ui.label(tr("Counterweight downward only"));
                    ui.vertical(|ui| {
                        ui.set_max_width(VALUE_W);
                        ui.checkbox(&mut d.adjust.downward_only, theme::small(tr("factor ≥ 0 (a ballast cannot pull up); off: either sign (e.g. lifting / pull-down jack)")));
                    });
                    if theme::reset_button(ui, d.adjust.downward_only != da.downward_only) {
                        d.adjust.downward_only = da.downward_only;
                    }
                    ui.end_row();
                    for (label, v, dv) in [
                        ("Weight: cable forces", &mut d.adjust.w_cable, da.w_cable),
                        ("Weight: girder end forces", &mut d.adjust.w_girder, da.w_girder),
                        ("Weight: reactions", &mut d.adjust.w_reaction, da.w_reaction),
                    ] {
                        ui.label(trs(label));
                        ui.vertical(|ui| {
                            ui.set_max_width(VALUE_W);
                            ui.add(egui::DragValue::new(v).speed(0.05).range(0.0..=1000.0).max_decimals(3));
                            ui.label(theme::small(tr("rows scaled by max |target| (cables: max |N|; girder / reactions: max end force) — engineering choice, not a code value")));
                        });
                        if theme::reset_button(ui, *v != dv) {
                            *v = dv;
                        }
                        ui.end_row();
                    }
                }
                ui.label(tr("Forward CS cable installation"));
                ui.vertical(|ui| {
                    ui.set_max_width(VALUE_W);
                    for (k, l) in INSTALL_METHODS.iter().enumerate() {
                        ui.radio_value(&mut d.method, k as u8, trs(*l));
                    }
                    ui.label(theme::small(match d.method {
                        0 => "P10 behaviour: pretension load groups as lack of fit (default)",
                        1 => "cables of the stage's structure groups jacked to their installation tension; PT-only load groups skipped",
                        _ => "cables activated with their unstressed length L0; PT-only load groups skipped",
                    }));
                });
                if theme::reset_button(ui, d.method != 0) {
                    d.method = 0;
                }
                ui.end_row();
                ui.label(tr("Stored installation values"));
                ui.label(trf!("{} cables", "{} 根索", d.cables.len()));
                if ui.add_enabled(!d.cables.is_empty(), egui::Button::new(tr("Clear")).small()).clicked() {
                    d.cables.clear();
                }
                ui.end_row();
            });
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Save settings")).clicked() {
                    act.save = true;
                }
                if ui.button(tr("Run backward analysis")).clicked() {
                    act.run = true;
                }
                if ui.add_enabled(cur.is_some(), egui::Button::new(tr("Use tensions in forward CS"))).on_hover_text(tr("store the installation tensions, method 1 (undoable)")).clicked() {
                    act.apply = Some(1);
                }
                if ui.add_enabled(cur.is_some(), egui::Button::new(tr("Use unstressed lengths"))).on_hover_text(tr("store L0, method 2 (undoable)")).clicked() {
                    act.apply = Some(2);
                }
            });
            if let Some(o) = cur {
                ui.separator();
                let ok = |b: bool| if b { "OK" } else { "NG" };
                ui.label(trf!(
                    "Target '{}': {} cables. Forward check closure — cable forces {:.2e} [{}], member forces {:.2e}, reactions {:.2e} [{}] (tol {:.0e}){}", "目标 '{}'：{} 根索。正装校核闭合 — 索力 {:.2e} [{}]，构件内力 {:.2e}，反力 {:.2e} [{}]（容许 {:.0e}）{}",
                    o.ulf,
                    o.cables.len(),
                    o.closure.0,
                    ok(o.cables_ok()),
                    o.closure.1,
                    o.closure.2,
                    ok(o.state_ok()),
                    o.tol,
                    if o.closure_iterated { ", closure-iterated tensions" } else { ", plain backward tensions" }
                ));
                if let Some(w) = o.lsq_warning() {
                    ui.colored_label(ui.visuals().warn_fg_color, w);
                }
                if !o.adjust.is_empty() {
                    if let Some(b) = o.closure_before {
                        ui.label(trf!(
                            "Closure adjustment: cable / girder / reaction closure {:.2e} / {:.2e} / {:.2e} without → {:.2e} / {:.2e} / {:.2e} with the adjustment", "合龙调整：索 / 梁 / 支座合龙残差 {:.2e} / {:.2e} / {:.2e}（无调整）→ {:.2e} / {:.2e} / {:.2e}（有调整）",
                            b.0, b.1, b.2, o.closure.0, o.closure.1, o.closure.2
                        ));
                    }
                    for a in &o.adjust {
                        ui.label(trf!(
                            "  {} nodes {:?}: {} kN (applied {}, removed {}){}", "{} 节点 {:?}：{} kN（施加于 {}，拆除于 {}）{}",
                            viewport_poc::i18n::trs(a.kind),
                            a.nodes,
                            fmt_num(a.factor / 1e3),
                            a.apply_stage,
                            a.remove_stage,
                            if a.at_lower { " — at its lower bound" } else { "" }
                        ));
                    }
                }
                if let (Some(c), Some((n, ng))) = (o.check, o.check_counts()) {
                    let worst = o.cables.iter().map(|r| r.check(&c)).fold(0.0f64, |a, k| a.max(k.r_install).max(k.r_erection).max(k.r_final));
                    let txt = trf!(
                        "Cable force limit (fpk {:.0} MPa, K service {}, K construction {}): {n} cables, {ng} NG, max ratio {worst:.3}{}", "索力限值（fpk {:.0} MPa，K 成桥 {}，K 施工 {}）：{n} 根索，{ng} 项 NG，最大比值 {worst:.3}{}",
                        c.fpk / 1e6,
                        c.k_service,
                        c.k_construction,
                        if o.bounded {
                            trf!(" — limits in the closure solve: {} installation forces at the limit", "——合龙求解已设限：{} 根安装索力达到限值", o.at_bound.len())
                        } else {
                            String::new()
                        }
                    );
                    if ng > 0 {
                        ui.colored_label(ui.visuals().error_fg_color, txt);
                    } else {
                        ui.label(trs(txt));
                    }
                    if o.bounded && !o.at_bound.is_empty() {
                        ui.colored_label(
                            ui.visuals().warn_fg_color,
                            trf!(
                                "The target cable forces cannot be reached within the installation-force limits (elements {:?}): cable closure error {:.2e}.", "在安装索力限值内无法达到目标索力（单元 {:?}）：索合龙误差 {:.2e}。",
                                o.at_bound, o.closure.0
                            ),
                        );
                    }
                }
                let rmax = o.residuals.iter().fold(0.0f64, |a, r| a.max(r.1).max(r.2));
                ui.label(theme::small(trf!(
                    "Max closure residual {} (N / N·m): lock-in of statically indeterminate erection steps (closure segment, abutment landing) — the girder cannot reach the completed state with stress-free activation.", "最大合龙残差 {}（N / N·m）：超静定架设步骤（合龙段、桥台落梁）锁定的内力 — 以无应力激活方式主梁无法达到成桥状态。",
                    fmt_num(rmax)
                )));
            }
            if let Some(e) = &app.p10b.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        });
        app.p10b.draft = d;
        if !open {
            app.p10b.backward_open = false;
        }
    }

    // ── Cable Force Tuning ──────────────────────────────────────────────
    if let Some(mut t) = app.p10b.tuning.take() {
        let model = app.project.model.as_ref().unwrap();
        let mut open = true;
        let mut win = egui::Window::new(tr("Cable Force Tuning"))
            .id(egui::Id::unique("nx_p10b_tuning"))
            .resizable(false)
            .default_pos(egui::pos2(860.0, 110.0));
        if pin {
            win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
        }
        let stale = t.revision != rev;
        win.dockable(ctx, egui::Id::unique("nx_p10b_tuning"), tr("Cable Force Tuning")).open(&mut open).show_scrolled(ctx, |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            ui.label(theme::small(trf!(
                "ULF '{}' ({}): adjust the factors of the unit pretension cases; responses = base + Σ x·influence (exact linear \
                 superposition of the case results, no re-analysis).", "ULF '{}'（{}）：调整单位初拉力工况的系数；响应 = 基本 + Σ x·影响值（工况结果的精确线性叠加，无需重新分析）。",
                t.def.name,
                ULF_OBJECTIVES[t.def.objective.min(2) as usize]
            )));
            if stale {
                ui.colored_label(ui.visuals().warn_fg_color, tr("The model changed — reopen the tool to refresh the influence matrix."));
            }
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Step"));
                ui.add(egui::DragValue::new(&mut t.step).speed(0.001).range(1e-6..=10.0).max_decimals(6));
                if theme::reset_button(ui, t.step != STEP) {
                    t.step = STEP;
                }
                if ui.button(tr("Reset to ULF optimum")).clicked() {
                    t.x = t.solved.clone();
                }
                if ui.button(tr("All")).clicked() {
                    t.picked.iter_mut().for_each(|p| *p = true);
                }
                if ui.button(tr("None")).clicked() {
                    t.picked.iter_mut().for_each(|p| *p = false);
                }
            });
            egui::ScrollArea::vertical().id_salt("p10b_tune_x").max_height(170.0).show(ui, |ui| {
                egui::Grid::new("p10b_tune_g").num_columns(6).striped(true).show(ui, |ui| {
                    for h in ["Pick", "Case", "ULF x", "Tuned x", "Δx", ""] {
                        ui.label(theme::small(h));
                    }
                    ui.end_row();
                    for k in 0..t.x.len() {
                        ui.checkbox(&mut t.picked[k], "");
                        ui.label(trs(case_name(model, t.def.unknowns[k])));
                        ui.label(format!("{:.4}", t.solved[k]));
                        if t.picked[k] {
                            ui.add(egui::DragValue::new(&mut t.x[k]).speed(t.step).max_decimals(6));
                            ui.label(format!("{:+.4}", t.x[k] - t.solved[k]));
                            ui.horizontal_wrapped(|ui| {
                                if ui.small_button("−").clicked() {
                                    t.x[k] -= t.step;
                                }
                                if ui.small_button("+").clicked() {
                                    t.x[k] += t.step;
                                }
                            });
                        } else {
                            ui.label(format!("{:.4}", t.x[k]));
                            ui.label("");
                            ui.label("");
                        }
                        ui.end_row();
                    }
                });
            });
            let v = t.inf.eval(&t.x);
            let v0 = t.inf.eval(&t.solved);
            let ng = (0..v.len()).filter(|&i| !t.inf.ok(i, &t.x)).count();
            ui.label(trf!("Responses ({} constraints, {} NG)", "响应（{} 个约束条件，{} 个 NG）", v.len(), ng));
            egui::ScrollArea::vertical().id_salt("p10b_tune_r").max_height(170.0).show(ui, |ui| {
                egui::Grid::new("p10b_tune_rg").num_columns(5).striped(true).show(ui, |ui| {
                    for h in ["Constraint", "ULF", "Tuned", "Bound", "Status"] {
                        ui.label(theme::small(h));
                    }
                    ui.end_row();
                    for i in 0..v.len() {
                        ui.label(trs(&t.inf.names[i]));
                        ui.label(format!("{:.4e}", v0[i]));
                        ui.label(format!("{:.4e}", v[i]));
                        ui.label(trs(t.inf.bound_text(i)));
                        if t.inf.ok(i, &t.x) {
                            ui.label(tr("OK"));
                        } else {
                            ui.colored_label(ui.visuals().error_fg_color, "NG");
                        }
                        ui.end_row();
                    }
                });
            });
            ui.horizontal_wrapped(|ui| {
                if ui.add_enabled(!stale, egui::Button::new(tr("Create load combination"))).on_hover_text(tr("base + Σ x·unknown with the tuned factors (undoable)")).clicked() {
                    act.tune_combo = true;
                }
                if ui.add_enabled(!stale, egui::Button::new(tr("Apply to pretension loads"))).on_hover_text(tr("scale the PT cases by the tuned factors (undoable)")).clicked() {
                    act.tune_apply = true;
                }
            });
        });
        if open {
            app.p10b.tuning = Some(t);
        }
    }

    // ── Actions ─────────────────────────────────────────────────────────
    if act.save || act.run || act.apply.is_some() {
        let d = app.p10b.draft.clone();
        if let Err(e) = d.validate() {
            app.p10b.error = Some(e);
            return;
        }
        let changed = app
            .project
            .model
            .as_ref()
            .is_some_and(|m| *m.cable_install() != d);
        if changed
            && !app.commit_prop("Backward CS settings".into(), |m| {
                m.edit_loads(|l| l.stage.cable_install = d)
            })
        {
            app.p10b.error = Some("invalid input — see messages".into());
            return;
        }
    }
    if act.run {
        // GUI optimisation round: runs on a worker thread (progress + Cancel
        // in the status line); the result table opens when it finishes.
        app.p10b.error = None;
        app.start_job(crate::ui::jobs::JobKind::Backward);
    }
    if let Some(method) = act.apply {
        if app.p10b.backward.as_ref().map(|b| b.0)
            != app.project.model.as_ref().map(|m| m.revision())
        {
            // Applying needs a current backward result: compute it in the
            // background first (the user applies once it is done).
            app.p10b.error = Some(
                tr("Run the backward analysis first (it runs in the background); then apply.")
                    .into(),
            );
            app.start_job(crate::ui::jobs::JobKind::Backward);
            return;
        }
        if let Some((_, out)) = app.p10b.backward.clone() {
            let label = trf!(
                "Backward CS: {} in forward CS",
                "倒拆施工阶段：正装施工阶段中使用{}",
                if method == 1 {
                    "installation tensions"
                } else {
                    "unstressed lengths"
                }
            );
            if app.commit_prop(label, |m| m.apply_backward(&out, method)) {
                if let Some(m) = app.project.model.as_ref() {
                    app.p10b.draft = m.cable_install().clone();
                }
                app.run_solve();
            }
        }
    }
    if act.tune_combo || act.tune_apply {
        let Some(t) = app.p10b.tuning.clone() else {
            return;
        };
        let Some(model) = app.project.model.as_ref() else {
            return;
        };
        let out = model.tuned_outcome(&t.def, &t.inf, &t.x);
        if act.tune_combo {
            let mut id = None;
            app.commit_prop(
                trf!(
                    "Cable Force Tuning '{}': combination",
                    "索力调整 '{}'：组合",
                    t.def.name
                ),
                |m| {
                    id = Some(m.ulf_combination(&t.def, &out)?);
                    Ok(())
                },
            );
            app.run_solve();
            if let Some(id) = id {
                app.project.set_active_combination(id);
            }
        } else {
            app.commit_prop(
                trf!(
                    "Cable Force Tuning '{}': pretension loads",
                    "索力调整 '{}'：初拉力荷载",
                    t.def.name
                ),
                |m| m.apply_ulf_to_pretensions(&out),
            );
            app.p10b.tuning = None;
        }
    }
}

/// Tables: backward cable installation, pre-camber, residuals, tuning.
pub(crate) fn result_rows(
    app: &ViewportApp,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let s = |t: &str| viewport_poc::i18n::trs(t).to_string();
    let Some(model) = app.project.model.as_ref() else {
        return (vec![s("(no model)")], Vec::new());
    };
    if kind == T::CableTuning {
        let Some(t) = app.p10b.tuning.as_ref() else {
            return (vec![s("(open Results › Cable Force Tuning)")], Vec::new());
        };
        let v = t.inf.eval(&t.x);
        let mut rows: Vec<Vec<String>> = (0..t.x.len())
            .map(|k| {
                vec![
                    s("factor"),
                    case_name(model, t.def.unknowns[k]),
                    format!("{:.6}", t.solved[k]),
                    format!("{:.6}", t.x[k]),
                    String::new(),
                    String::new(),
                ]
            })
            .collect();
        for i in 0..v.len() {
            let row: Vec<String> = t.inf.coeffs[i].iter().map(|c| format!("{c:.3e}")).collect();
            rows.push(vec![
                s("response"),
                t.inf.names[i].clone(),
                format!("{:.6e}", t.inf.base[i]),
                format!("{:.6e}", v[i]),
                t.inf.bound_text(i),
                trf!(
                    "{} | influence [{}]",
                    "{} | 影响值 [{}]",
                    if t.inf.ok(i, &t.x) { "OK" } else { "NG" },
                    row.join(", ")
                ),
            ]);
        }
        return (
            [
                "Kind",
                "Item",
                "ULF x / base",
                "Tuned",
                "Bound",
                "Status / influence row",
            ]
            .map(s)
            .to_vec(),
            rows,
        );
    }
    let rev = model.revision();
    let Some((_, o)) = app.p10b.backward.as_ref().filter(|(r, _)| *r == rev) else {
        return (
            vec![s(
                "(no current backward result — Backward Construction Stage Analysis › Run)",
            )],
            Vec::new(),
        );
    };
    match kind {
        T::BackwardCable => {
            let mut head = [
                "Stage",
                "Elem",
                "Backward T (N)",
                "Installation T (N)",
                "Target final (N)",
                "Forward final (N)",
                "Rel. error",
                "L0 (m)",
            ]
            .map(s)
            .to_vec();
            if o.check.is_some() {
                head.extend(
                    [
                        "Max erection T (N)",
                        "T allow constr. (N)",
                        "Install / allow",
                        "Erection / allow",
                        "T allow service (N)",
                        "Final / allow",
                        "Limit",
                    ]
                    .map(s),
                );
            }
            let rows = o
                .cables
                .iter()
                .map(|r| {
                    let mut v = vec![
                        r.stage.clone(),
                        r.member.to_string(),
                        fmt_num(r.backward),
                        fmt_num(r.install),
                        fmt_num(r.target),
                        fmt_num(r.forward),
                        format!(
                            "{:.2e}",
                            (r.forward - r.target).abs() / r.target.abs().max(1e-300)
                        ),
                        format!("{:.6}", r.l0),
                    ];
                    if let Some(c) = o.check {
                        let k = r.check(&c);
                        v.extend([
                            fmt_num(r.max_erection),
                            fmt_num(k.allow_c),
                            format!("{:.3}", k.r_install),
                            format!("{:.3}", k.r_erection),
                            fmt_num(k.allow_s),
                            format!("{:.3}", k.r_final),
                            s(if k.ok() { "OK" } else { "NG" })
                                + if o.at_bound.contains(&r.member) {
                                    " (at limit)"
                                } else {
                                    ""
                                },
                        ]);
                    }
                    v
                })
                .collect();
            (head, rows)
        }
        T::BackwardCamber => (
            ["Node", "Installed in", "dx (m)", "dy (m)", "dz (m)"]
                .map(s)
                .to_vec(),
            o.camber
                .iter()
                .map(|(n, st, d)| {
                    vec![
                        n.to_string(),
                        st.clone(),
                        format!("{:.6}", d[0]),
                        format!("{:.6}", d[1]),
                        format!("{:.6}", d[2]),
                    ]
                })
                .collect(),
        ),
        T::BackwardResidual => (
            [
                "Stage",
                "Max |member end force| (N, N·m)",
                "Max |reaction| (N, N·m)",
            ]
            .map(s)
            .to_vec(),
            o.residuals
                .iter()
                .map(|(n, a, b)| vec![n.clone(), fmt_num(*a), fmt_num(*b)])
                .collect(),
        ),
        _ => (Vec::new(), Vec::new()),
    }
}
