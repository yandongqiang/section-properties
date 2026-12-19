//! Model Checker dialog (quick-wins round): read-only structural sanity
//! checks over the whole model — isolated / duplicate nodes,
//! degenerate / duplicate elements, dangling material/section links,
//! plus connectivity hints (no path to support, unshared member ends).
//! The logic is GUI-free in `structural_model::model_check`; clicking a
//! row selects the object in the viewport.  The one fix action,
//! deleting the isolated nodes, asks first and is a single undo step.
//!
//! Wired through the ribbon (Node/Element › Query) and the command
//! palette only — the classic menu is frozen (yan, 2026-12-14).

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{MemberId, NodeId};
use viewport_poc::i18n::{tr, trs};
use viewport_poc::model_check::{
    CheckCategory, CheckDetail, CheckObject, ModelCheckOptions, ModelCheckReport, check_model,
};
use viewport_poc::selection::{PlateId, SelectionState, SolidId};
use viewport_poc::trf;

use super::super::theme;

#[derive(Debug, Clone)]
pub struct CheckerDraft {
    /// Duplicate-node tolerance (m).
    pub tolerance: f64,
    pub report: Option<ModelCheckReport>,
    /// Model revision the report was computed at.
    pub report_revision: u64,
    /// Delete-isolated confirmation armed.
    pub confirm_delete: bool,
    pub message: Option<String>,
}

impl Default for CheckerDraft {
    fn default() -> Self {
        CheckerDraft {
            tolerance: ModelCheckOptions::default().duplicate_tolerance,
            report: None,
            report_revision: u64::MAX,
            confirm_delete: false,
            message: None,
        }
    }
}

#[derive(Default)]
pub struct CheckerUi {
    pub draft: Option<CheckerDraft>,
}

impl CheckerUi {
    pub fn close_dialogs(&mut self) {
        self.draft = None;
    }
}

impl ViewportApp {
    /// Open the Model Checker (ribbon / command palette).
    pub(crate) fn open_model_checker(&mut self) {
        if self.checker_ui.draft.is_none() {
            self.checker_ui.draft = Some(CheckerDraft::default());
        }
        self.refresh_model_check();
    }

    fn refresh_model_check(&mut self) {
        let Some(d) = self.checker_ui.draft.as_mut() else {
            return;
        };
        let revision = self.project.model.as_ref().map_or(0, |m| m.revision());
        d.report = self.project.model.as_ref().map(|m| {
            check_model(
                m,
                ModelCheckOptions {
                    duplicate_tolerance: d.tolerance,
                },
            )
        });
        d.report_revision = revision;
        d.confirm_delete = false;
    }

    /// Delete every isolated node of the current report as ONE undo
    /// step.  Returns how many were deleted.
    fn delete_isolated_nodes(&mut self) -> usize {
        let Some(ids) = self.checker_ui.draft.as_ref().and_then(|d| {
            d.report.as_ref().map(|r| {
                r.isolated_nodes
                    .iter()
                    .filter_map(|i| match i.object {
                        CheckObject::Node(id) => Some(id),
                        _ => None,
                    })
                    .collect::<Vec<u32>>()
            })
        }) else {
            return 0;
        };
        if ids.is_empty() {
            return 0;
        }
        let Some(mut model) = self.project.model.clone() else {
            return 0;
        };
        let mut deleted = 0;
        for id in &ids {
            if model.delete_node(NodeId(*id)).is_ok() {
                deleted += 1;
            }
        }
        if deleted == 0 {
            return 0;
        }
        if self.commit_edit(
            model,
            trf!("Delete {} isolated node(s)", "删除 {} 个孤立节点", deleted),
        ) {
            self.refresh_model_check();
            deleted
        } else {
            0
        }
    }
}

fn object_label(object: CheckObject) -> String {
    match object {
        CheckObject::Node(id) => format!("N{id}"),
        CheckObject::Member(id) => trf!("Element {}", "单元 {}", id),
        CheckObject::Plate(id) => trf!("Plate {}", "板单元 {}", id),
        CheckObject::Solid(id) => trf!("Solid {}", "实体单元 {}", id),
    }
}

fn detail_label(detail: CheckDetail) -> String {
    match detail {
        CheckDetail::Coords([x, y, z]) => format!("({x:.4}, {y:.4}, {z:.4})"),
        CheckDetail::Length(len) => trf!("length {:.3e} m", "长度 {:.3e} m", len),
        CheckDetail::Area(area) => trf!("area {:.3e} m²", "面积 {:.3e} m²", area),
        CheckDetail::Volume(v) => trf!("volume {:.3e} m³", "体积 {:.3e} m³", v),
        CheckDetail::MissingEndNode => tr("missing end node").to_string(),
        CheckDetail::DuplicatePair { other, dist } => {
            trf!(
                "also N{}: {:.3e} m apart",
                "与 N{} 相距 {:.3e} m",
                other,
                dist
            )
        }
        CheckDetail::SameNodesAs(first) => {
            trf!("same nodes as #{}", "与 #{} 节点相同", first)
        }
        CheckDetail::MaterialNotFound(id) => {
            trf!("material {} not found", "材料 {} 不存在", id)
        }
        CheckDetail::SectionNotFound(id) => {
            trf!("section {} not found", "截面 {} 不存在", id)
        }
        CheckDetail::InvalidSection { e, area } => trf!(
            "invalid section values (E {:.3e}, A {:.3e})",
            "截面数值无效（E {:.3e}，A {:.3e}）",
            e,
            area
        ),
        CheckDetail::ComponentNoSupport(size) => trf!(
            "component of {} node(s), no support",
            "{} 个节点的连通域，无支座",
            size
        ),
        CheckDetail::UnsharedEnd(id) => {
            trf!("end node N{} not shared", "端节点 N{} 未共享", id)
        }
    }
}

fn object_selection(object: CheckObject) -> SelectionState {
    match object {
        CheckObject::Node(id) => SelectionState::Node(NodeId(id)),
        CheckObject::Member(id) => SelectionState::Member(MemberId(id)),
        CheckObject::Plate(id) => SelectionState::Plate(PlateId(id)),
        CheckObject::Solid(id) => SelectionState::Solid(SolidId(id)),
    }
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.checker_ui.draft.take() else {
        return;
    };
    // Keep the report current with the model (edits, undo, load).
    let revision = app.project.model.as_ref().map_or(0, |m| m.revision());
    if d.report.is_none() || d.report_revision != revision {
        d.report = app.project.model.as_ref().map(|m| {
            check_model(
                m,
                ModelCheckOptions {
                    duplicate_tolerance: d.tolerance,
                },
            )
        });
        d.report_revision = revision;
    }
    let mut open = true;
    let mut close = false;
    let mut refresh = false;
    let mut select: Option<SelectionState> = None;
    let mut delete_isolated = false;
    let id = egui::Id::unique("nx_model_checker");
    egui::Window::new(tr("Model Checker"))
        .id(id)
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(760.0, 220.0))
        .default_width(540.0)
        .dockable(ctx, id, tr("Model Checker"))
        .open(&mut open)
        .show_scrolled_ro(ctx, |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            ui.label(theme::small(tr(
                "Read-only checks over the whole model. Click a row to select the object in the viewport. Hint categories do not prove a mechanism — a free cantilever tip is a legitimate unshared end.",
            )));
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Duplicate-node tolerance (m)"));
                let resp = ui.add(
                    egui::DragValue::new(&mut d.tolerance)
                        .range(1.0e-9..=1.0)
                        .speed(1.0e-7)
                        .custom_formatter(|v, _| format!("{v:.3e}")),
                );
                if resp.changed() {
                    refresh = true;
                }
                if ui.button(tr("Refresh")).clicked() {
                    refresh = true;
                }
                ui.label(theme::small(tr("Default 1e-6 m")));
            });
            let Some(report) = &d.report else {
                ui.colored_label(ui.visuals().warn_fg_color, tr("No model loaded"));
                return;
            };
            if report.total() == 0 {
                ui.label(
                    theme::body(tr("No problems found."))
                        .color(theme::SUPPORT_C),
                );
            } else {
                ui.label(theme::body(trf!(
                    "{} problem(s), {} hint(s)",
                    "{} 个问题，{} 条提示",
                    report.defect_count(),
                    report.hint_count()
                )));
            }
            egui::ScrollArea::vertical()
                .max_height(420.0)
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    for category in CheckCategory::ALL {
                        let issues = report.issues(category);
                        let title = trf!(
                            "{} ({})",
                            "{}（{}）",
                            trs(category.label()),
                            issues.len()
                        );
                        egui::CollapsingHeader::new(title)
                            .id_salt(("nx_checker", category.label()))
                            .default_open(!issues.is_empty())
                            .show(ui, |ui| {
                                if issues.is_empty() {
                                    ui.label(theme::small(tr("None")));
                                }
                                for issue in issues {
                                    ui.horizontal(|ui| {
                                        let selected =
                                            app.selected.contains_state(object_selection(
                                                issue.object,
                                            ));
                                        if ui
                                            .selectable_label(
                                                selected,
                                                object_label(issue.object),
                                            )
                                            .clicked()
                                        {
                                            select = Some(object_selection(issue.object));
                                        }
                                        ui.label(theme::small(detail_label(issue.detail)));
                                    });
                                }
                                if category == CheckCategory::IsolatedNodes
                                    && !issues.is_empty()
                                {
                                    if d.confirm_delete {
                                        ui.label(
                                            theme::small(tr(
                                                "Delete all isolated nodes? One undo step (Ctrl+Z restores).",
                                            ))
                                            .color(ui.visuals().warn_fg_color),
                                        );
                                        ui.horizontal(|ui| {
                                            if ui.button(tr("Confirm delete")).clicked() {
                                                delete_isolated = true;
                                            }
                                            if ui.button(tr("Cancel")).clicked() {
                                                d.confirm_delete = false;
                                            }
                                        });
                                    } else if ui
                                        .button(trf!(
                                            "Delete {} isolated node(s)…",
                                            "删除 {} 个孤立节点…",
                                            issues.len()
                                        ))
                                        .clicked()
                                    {
                                        d.confirm_delete = true;
                                    }
                                }
                            });
                    }
                });
            if let Some(msg) = &d.message {
                ui.label(theme::small(msg.clone()).color(theme::SUPPORT_C));
            }
            ui.separator();
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    if let Some(state) = select {
        app.selected.set_single(state);
    }
    if open && !close {
        app.checker_ui.draft = Some(d);
        if refresh {
            app.refresh_model_check();
        }
        if delete_isolated {
            let n = app.delete_isolated_nodes();
            if n > 0 {
                let msg = trf!(
                    "Deleted {} isolated node(s) (one undo step)",
                    "已删除 {} 个孤立节点（一步撤销）",
                    n
                );
                app.messages.push(AppMessage::info(msg.clone()));
                if let Some(d) = app.checker_ui.draft.as_mut() {
                    d.message = Some(msg);
                }
            }
        }
    }
}

/// Debug screenshot hook: `NX_CHECK_DEMO=1` builds a model with one
/// defect of most categories and opens the Model Checker.
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    if std::env::var("NX_CHECK_DEMO").is_err() {
        return;
    }
    use viewport_poc::edit_model::{EditModel, SupportSpec};
    let mut m = EditModel::new();
    let n = |m: &mut EditModel, x: f64, y: f64, z: f64| m.add_node(x, y, z).unwrap();
    let a = n(&mut m, 0.0, 0.0, 0.0);
    let b = n(&mut m, 4.0, 0.0, 0.0);
    let c = n(&mut m, 0.0, 0.0, 3.0);
    let dd = n(&mut m, 4.0, 0.0, 3.0);
    let _ = m.add_member(a, c);
    let _ = m.add_member(b, dd);
    let _ = m.add_member(c, dd);
    let _ = m.set_support(a, SupportSpec::fixed());
    let _ = m.set_support(b, SupportSpec::fixed());
    let _iso = n(&mut m, 6.0, 2.0, 0.0);
    let _dup = n(&mut m, 4.0, 0.0, 3.0);
    let e = n(&mut m, 0.0, 5.0, 0.0);
    let f = n(&mut m, 3.0, 5.0, 0.0);
    let _ = m.add_member(e, f);
    app.project.load_model("Model checker demo".into(), m);
    app.history.clear();
    app.rebuild_scene();
    app.open_model_checker();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every literal passed to `tr` / `trs` here, and every category
    /// label, has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("checker.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            for (i, _) in src.match_indices(pat) {
                let rest = &src[i + pat.len()..];
                let Some(end) = rest.find('"') else { continue };
                let lit = &rest[..end];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
            }
        }
        for c in CheckCategory::ALL {
            if viewport_poc::i18n::zh(c.label()).is_none() {
                missing.push(c.label().to_string());
            }
        }
        if viewport_poc::i18n::zh("Model Checker").is_none() {
            missing.push("Model Checker".into());
        }
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }

    fn test_app() -> ViewportApp {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-checker-test-settings.json"),
            None,
        );
        let mut m = viewport_poc::edit_model::EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, viewport_poc::edit_model::SupportSpec::fixed())
            .unwrap();
        m.add_node(9.0, 9.0, 0.0).unwrap();
        m.add_node(8.0, 8.0, 0.0).unwrap();
        app.project.load_model("t".into(), m);
        app.rebuild_scene();
        app
    }

    #[test]
    fn open_reports_and_delete_isolated_is_one_undo() {
        let mut app = test_app();
        app.open_model_checker();
        let report = app
            .checker_ui
            .draft
            .as_ref()
            .unwrap()
            .report
            .clone()
            .unwrap();
        assert_eq!(report.isolated_nodes.len(), 2);
        // b is an unshared member end (hint), nothing else.
        assert_eq!(report.defect_count(), 2);
        assert_eq!(report.unshared_member_ends.len(), 1);
        let n = app.delete_isolated_nodes();
        assert_eq!(n, 2);
        assert_eq!(app.project.model.as_ref().unwrap().nodes().len(), 2);
        // One undo restores both.
        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().nodes().len(), 4);
    }
}
