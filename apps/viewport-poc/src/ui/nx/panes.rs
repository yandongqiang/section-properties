//! Civil NX docking panes that the existing shell did not have:
//!
//! * the **Tree Menu** tab strip of the left panel (Menu / Tables / Group /
//!   Works — *Works* is the existing model explorer);
//! * the **Table** window (a bottom-dock tab with spreadsheet-style model
//!   tables, read-only for now);
//! * the status-bar **unit / coordinate** read-outs.

use egui;

use viewport_poc::edit_model::{EditModel, SupportSpec};

use super::registry::{FILE_MENU, NxTab, Status, TABS};
use super::ribbon;
use crate::ViewportApp;
use crate::ui::module::WorkModule;
use crate::ui::status::BottomTab;
use crate::ui::theme;

// ── Tree Menu ───────────────────────────────────────────────────────────

/// Tabs of the left Tree Menu (Civil NX: Menu / Tables / Group / Works).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TreeTab {
    /// Every ribbon command as a tree (status-marked).
    Menu,
    /// Model / result tables; a click opens the Table window.
    Tables,
    /// Structure / boundary / load groups (placeholder).
    Group,
    /// The model works tree (existing Model Explorer).
    #[default]
    Works,
}

impl TreeTab {
    pub const ALL: [TreeTab; 4] = [
        TreeTab::Menu,
        TreeTab::Tables,
        TreeTab::Group,
        TreeTab::Works,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            TreeTab::Menu => "Menu",
            TreeTab::Tables => "Tables",
            TreeTab::Group => "Group",
            TreeTab::Works => "Works",
        }
    }
}

/// Draw the Tree Menu tab strip.
pub fn tree_tabs(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        for t in TreeTab::ALL {
            if ui
                .selectable_label(app.tree_tab == t, theme::body(t.label()))
                .clicked()
            {
                app.tree_tab = t;
            }
        }
    });
}

/// Body of the non-Works Tree Menu tabs.
pub fn tree_tab_body(app: &mut ViewportApp, ui: &mut egui::Ui) {
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| match app.tree_tab {
            TreeTab::Menu => menu_tree(app, ui),
            TreeTab::Tables => tables_tree(app, ui),
            TreeTab::Group => group_tree(ui),
            TreeTab::Works => {}
        });
}

fn menu_tree(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let ctx = ui.ctx().clone();
    let (d, p, t) = super::registry::status_counts();
    ui.label(
        theme::small(format!(
            "Civil NX commands: {d} implemented, {p} partial, {t} placeholders"
        ))
        .color(ui.visuals().weak_text_color()),
    );
    for tab in std::iter::once(&FILE_MENU).chain(TABS.iter()) {
        menu_tab_branch(app, ui, &ctx, tab);
    }
}

fn menu_tab_branch(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context, tab: &NxTab) {
    egui::CollapsingHeader::new(tab.name)
        .id_salt(("nx_menu_tab", tab.name))
        .show(ui, |ui| {
            for (m, p) in tab
                .modes
                .iter()
                .flat_map(|m| m.panels.iter().map(move |p| (m, p)))
            {
                let title = if m.name.is_empty() {
                    p.name.to_string()
                } else {
                    format!("{} \u{203a} {}", m.name, p.name)
                };
                egui::CollapsingHeader::new(title)
                    .id_salt(("nx_menu_panel", tab.name, m.name, p.name))
                    .show(ui, |ui| {
                        for item in p.items {
                            let weak = ui.visuals().weak_text_color();
                            let (marker, color) = ribbon::status_marker(item.status, weak)
                                .unwrap_or(("\u{2022}", theme::accent(app.dark_mode)));
                            let font = egui::FontId::proportional(theme::TEXT_BODY);
                            let mut text = egui::text::LayoutJob::default();
                            text.append(marker, 0.0, egui::TextFormat::simple(font.clone(), color));
                            let label_color = if item.status == Status::Todo {
                                weak
                            } else {
                                ui.visuals().text_color()
                            };
                            text.append(
                                item.label,
                                5.0,
                                egui::TextFormat::simple(font, label_color),
                            );
                            let resp = ui
                                .add(egui::Label::new(text).sense(egui::Sense::click()))
                                .on_hover_text(item.status.ui_label());
                            if resp.double_clicked() || resp.clicked() {
                                let path = format!(
                                    "{} \u{203a} {} \u{203a} {}",
                                    tab.name, p.name, item.label
                                );
                                ribbon::activate(app, ctx, path, *item);
                            }
                        }
                    });
            }
        });
}

fn tables_tree(app: &mut ViewportApp, ui: &mut egui::Ui) {
    egui::CollapsingHeader::new("Structure Tables")
        .default_open(true)
        .show(ui, |ui| {
            for kind in TableKind::ALL {
                if ui
                    .selectable_label(
                        app.bottom_tab == BottomTab::Table && app.table_kind == kind,
                        kind.label(),
                    )
                    .clicked()
                {
                    app.open_table(kind);
                }
            }
        });
    egui::CollapsingHeader::new("Result Tables")
        .default_open(true)
        .show(ui, |ui| {
            if ui
                .selectable_label(false, "Displacements / Member Forces")
                .on_hover_text(
                    "Shown in the Results work area (partial: no Reaction / Beam Force tables yet)",
                )
                .clicked()
            {
                app.module = WorkModule::Results;
            }
            for name in ["Reaction", "Beam Force", "Beam Stress", "Truss Force"] {
                ui.label(
                    egui::RichText::new(format!("\u{25cb} {name}"))
                        .color(ui.visuals().weak_text_color()),
                )
                .on_hover_text("Not implemented (planned P5)");
            }
        });
}

fn group_tree(ui: &mut egui::Ui) {
    for name in [
        "Structure Group",
        "Boundary Group",
        "Load Group",
        "Tendon Group",
    ] {
        egui::CollapsingHeader::new(
            egui::RichText::new(format!("\u{25cb} {name}")).color(ui.visuals().weak_text_color()),
        )
        .id_salt(("nx_group", name))
        .show(ui, |ui| {
            ui.label(theme::small(
                "Not implemented (planned P7: construction stages)",
            ));
        });
    }
}

// ── Table window ────────────────────────────────────────────────────────

/// Model tables available in the Table window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TableKind {
    #[default]
    Node,
    Element,
    Section,
    Support,
    NodalLoad,
    BeamLoad,
    PointLoad,
    LoadCase,
    Combination,
}

impl TableKind {
    pub const ALL: [TableKind; 9] = [
        TableKind::Node,
        TableKind::Element,
        TableKind::Section,
        TableKind::Support,
        TableKind::NodalLoad,
        TableKind::BeamLoad,
        TableKind::PointLoad,
        TableKind::LoadCase,
        TableKind::Combination,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            TableKind::Node => "Node Table",
            TableKind::Element => "Element Table",
            TableKind::Section => "Section Table",
            TableKind::Support => "Support Table",
            TableKind::NodalLoad => "Nodal Load Table",
            TableKind::BeamLoad => "Beam Load (Uniform) Table",
            TableKind::PointLoad => "Beam Load (Concentrated) Table",
            TableKind::LoadCase => "Static Load Case Table",
            TableKind::Combination => "Load Combination Table",
        }
    }
}

impl ViewportApp {
    /// Show `kind` in the Table window (expanding the bottom dock).
    pub(crate) fn open_table(&mut self, kind: TableKind) {
        self.table_kind = kind;
        self.bottom_tab = BottomTab::Table;
        self.bottom_dock_collapsed = false;
    }
}

/// Table-window body for the bottom dock.
pub fn table_view(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        egui::ComboBox::from_id_salt("nx_table_kind")
            .selected_text(app.table_kind.label())
            .show_ui(ui, |ui| {
                for k in TableKind::ALL {
                    ui.selectable_value(&mut app.table_kind, k, k.label());
                }
            });
        ui.label(
            theme::small("Read-only (cell editing planned P2)")
                .color(ui.visuals().weak_text_color()),
        );
    });
    ui.separator();
    let Some(model) = app.project.model.as_ref() else {
        ui.label("No model loaded");
        return;
    };
    let (header, rows) = table_rows(model, app.table_kind);
    egui::Grid::new(("nx_table", app.table_kind.label()))
        .striped(true)
        .num_columns(header.len())
        .spacing([14.0, 2.0])
        .show(ui, |ui| {
            for h in &header {
                ui.strong(*h);
            }
            ui.end_row();
            for row in &rows {
                for cell in row {
                    ui.label(theme::mono(cell));
                }
                ui.end_row();
            }
        });
    if rows.is_empty() {
        ui.label(theme::small("(empty)"));
    }
}

fn dof_cell(v: Option<f64>) -> String {
    match v {
        None => "-".into(),
        Some(0.0) => "1".into(),
        Some(x) => num(x),
    }
}

fn case_name(model: &EditModel, id: viewport_poc::edit_model::LoadCaseId) -> String {
    model
        .load_case(id)
        .map(|c| c.name.clone())
        .unwrap_or_else(|| format!("#{}", id.0))
}

/// Header + rows of a model table (pure, unit-tested).
pub(crate) fn table_rows(
    model: &EditModel,
    kind: TableKind,
) -> (Vec<&'static str>, Vec<Vec<String>>) {
    match kind {
        TableKind::Node => (
            vec!["Node", "X (m)", "Y (m)", "Z (m)"],
            model
                .nodes()
                .iter()
                .map(|n| vec![n.id.0.to_string(), num(n.x), num(n.y), num(n.z)])
                .collect(),
        ),
        TableKind::Element => (
            vec![
                "Element",
                "Type",
                "Node i",
                "Node j",
                "Length (m)",
                "Releases",
            ],
            model
                .members()
                .iter()
                .map(|m| {
                    vec![
                        m.id.0.to_string(),
                        "BEAM".into(),
                        m.node_i.0.to_string(),
                        m.node_j.0.to_string(),
                        model.member_length(m.id).map(num).unwrap_or_default(),
                        EditModel::release_label(m.releases)
                            .unwrap_or("-")
                            .to_string(),
                    ]
                })
                .collect(),
        ),
        TableKind::Section => (
            vec![
                "Element",
                "E (Pa)",
                "G (Pa)",
                "A (m²)",
                "Iy (m⁴)",
                "Iz (m⁴)",
                "J (m⁴)",
                "ρ (kg/m³)",
            ],
            model
                .members()
                .iter()
                .map(|m| {
                    let s = &m.section;
                    vec![
                        m.id.0.to_string(),
                        num(s.E()),
                        num(s.G()),
                        num(s.area()),
                        num(s.iy()),
                        num(s.iz()),
                        num(s.j()),
                        num(m.density),
                    ]
                })
                .collect(),
        ),
        TableKind::Support => (
            vec!["Node", "Type", "Dx", "Dy", "Dz", "Rx", "Ry", "Rz"],
            model
                .supports()
                .iter()
                .map(|(n, s): &(_, SupportSpec)| {
                    let d = s.dofs();
                    let mut row = vec![n.0.to_string(), s.label().to_string()];
                    row.extend(d.iter().map(|v| dof_cell(*v)));
                    row
                })
                .collect(),
        ),
        TableKind::NodalLoad => (
            vec![
                "Node",
                "Load Case",
                "FX (N)",
                "FY (N)",
                "FZ (N)",
                "MX (N·m)",
                "MY (N·m)",
                "MZ (N·m)",
            ],
            model
                .nodal_loads_all()
                .iter()
                .map(|(n, l, c)| {
                    vec![
                        n.0.to_string(),
                        case_name(model, *c),
                        num(l.fx),
                        num(l.fy),
                        num(l.fz),
                        num(l.mx),
                        num(l.my),
                        num(l.mz),
                    ]
                })
                .collect(),
        ),
        TableKind::BeamLoad => (
            vec!["Element", "Load Case", "qx (N/m)", "qy (N/m)", "qz (N/m)"],
            model
                .member_uniform_loads_all()
                .iter()
                .map(|(m, l, c)| {
                    vec![
                        m.0.to_string(),
                        case_name(model, *c),
                        num(l.qx),
                        num(l.qy),
                        num(l.qz),
                    ]
                })
                .collect(),
        ),
        TableKind::PointLoad => (
            vec!["Element", "Load Case", "x/L", "Px (N)", "Py (N)", "Pz (N)"],
            model
                .member_point_loads_all()
                .iter()
                .map(|(m, l, c)| {
                    vec![
                        m.0.to_string(),
                        case_name(model, *c),
                        num(l.xi),
                        num(l.fx),
                        num(l.fy),
                        num(l.fz),
                    ]
                })
                .collect(),
        ),
        TableKind::LoadCase => (
            vec!["No", "Name", "Type", "Self Weight"],
            model
                .load_cases()
                .iter()
                .map(|c| {
                    vec![
                        c.id.0.to_string(),
                        c.name.clone(),
                        "User Defined".into(),
                        if c.self_weight { "Yes" } else { "No" }.into(),
                    ]
                })
                .collect(),
        ),
        TableKind::Combination => (
            vec!["No", "Name", "Type", "Terms"],
            model
                .combinations()
                .iter()
                .map(|c| {
                    let terms = c
                        .terms
                        .iter()
                        .map(|t| format!("{}×{}", t.factor, case_name(model, t.case)))
                        .collect::<Vec<_>>()
                        .join(" + ");
                    vec![c.id.0.to_string(), c.name.clone(), "Add".into(), terms]
                })
                .collect(),
        ),
    }
}

// ── Status bar ──────────────────────────────────────────────────────────

/// Civil NX status-bar controls: unit system and coordinate read-out.
/// The model is SI (N, m) throughout; unit switching is a placeholder.
pub fn status_units(ui: &mut egui::Ui) {
    let weak = ui.visuals().weak_text_color();
    ui.label(theme::body("N").color(weak))
        .on_hover_text("Force unit — fixed to N (unit switching not implemented, planned P2)");
    ui.label(theme::body("m").color(weak))
        .on_hover_text("Length unit — fixed to m (unit switching not implemented, planned P2)");
    ui.label(theme::body("GCS").color(weak))
        .on_hover_text("Coordinate system — Global only (UCS not implemented, planned P2)");
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::model::PresetModel;

    #[test]
    fn every_table_renders_rows_matching_its_header() {
        let model = PresetModel::Portal.build_edit();
        for kind in TableKind::ALL {
            let (header, rows) = table_rows(&model, kind);
            for r in &rows {
                assert_eq!(r.len(), header.len(), "{kind:?}");
            }
        }
        let (_, nodes) = table_rows(&model, TableKind::Node);
        assert_eq!(nodes.len(), model.n_nodes());
        let (_, elems) = table_rows(&model, TableKind::Element);
        assert_eq!(elems.len(), model.n_members());
    }
}

/// Table number format: plain decimals for ordinary magnitudes, scientific
/// for very large / small values (E ≈ 2e11, Iy ≈ 1e-5).
fn num(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let a = v.abs();
    if (1e-3..1e6).contains(&a) {
        let s = format!("{v:.4}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        format!("{v:.4e}")
    }
}

#[cfg(test)]
mod num_tests {
    use super::num;

    #[test]
    fn table_numbers_are_readable() {
        assert_eq!(num(0.0), "0");
        assert_eq!(num(4.0), "4");
        assert_eq!(num(-2.5), "-2.5");
        assert_eq!(num(2.1e11), "2.1000e11");
        assert_eq!(num(1.25e-5), "1.2500e-5");
    }
}
