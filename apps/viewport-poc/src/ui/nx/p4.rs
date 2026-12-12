//! Civil NX roadmap phase P4: the **Boundary** tab — Point / General Spring
//! Supports, Elastic Link, Rigid Link, Beam End Offsets and Node Local Axis
//! dialogs plus their tables.  Supports (with prescribed values =
//! settlement) and Beam End Release already exist (P1/P2).
//!
//! Every change goes through [`ViewportApp::commit_prop`] (one undo step,
//! saved with the project); validation lives in `EditModel::set_boundary`.

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::boundary::{
    ElasticLink, EndOffset, GeneralSpring, NodeAxes, OffsetCoord, PointSpring, RigidLink,
    SpringKind,
};
use viewport_poc::edit_model::EditModel;
use viewport_poc::units::Quantity;

use super::super::theme;
use super::p2::fmt_num;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Boundary-tab tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoundaryTool {
    PointSpring,
    GeneralSpring,
    ElasticLink,
    RigidLink,
    EndOffset,
    NodeAxes,
    /// Specified displacement (support settlement) of the selected nodes.
    Settlement,
}

impl BoundaryTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [BoundaryTool; 7] = [
        BoundaryTool::PointSpring,
        BoundaryTool::GeneralSpring,
        BoundaryTool::ElasticLink,
        BoundaryTool::RigidLink,
        BoundaryTool::EndOffset,
        BoundaryTool::NodeAxes,
        BoundaryTool::Settlement,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            BoundaryTool::PointSpring => "Point Spring Supports",
            BoundaryTool::GeneralSpring => "General Spring Supports",
            BoundaryTool::ElasticLink => "Elastic Link",
            BoundaryTool::RigidLink => "Rigid Link",
            BoundaryTool::EndOffset => "Beam End Offsets",
            BoundaryTool::NodeAxes => "Node Local Axis",
            BoundaryTool::Settlement => "Specified Displacements of Supports",
        }
    }
}

/// Dialog draft (one window, the active tool decides which fields show).
#[derive(Debug, Clone)]
pub struct BoundaryDraft {
    pub tool: BoundaryTool,
    /// Spring / link stiffnesses `[SDx, SDy, SDz, SRx, SRy, SRz]` (SI).
    pub k: [f64; 6],
    pub kind: SpringKind,
    /// General spring matrix (SI); the upper triangle is edited.
    pub kk: [[f64; 6]; 6],
    pub ref_vec: [f64; 3],
    pub dofs: [bool; 6],
    pub coord: OffsetCoord,
    pub off_i: [f64; 3],
    pub off_j: [f64; 3],
    pub angles: [f64; 3],
    /// Settlement: prescribed displacement per DOF (SI), `None` = keep.
    pub disp: [Option<f64>; 6],
}

impl BoundaryDraft {
    pub fn new(tool: BoundaryTool) -> Self {
        let mut kk = [[0.0; 6]; 6];
        for (a, row) in kk.iter_mut().enumerate() {
            row[a] = if a < 3 { 1.0e7 } else { 1.0e6 };
        }
        BoundaryDraft {
            tool,
            k: [0.0, 0.0, 1.0e7, 0.0, 0.0, 0.0],
            kind: SpringKind::Linear,
            kk,
            ref_vec: [0.0, 0.0, 1.0],
            dofs: [true; 6],
            coord: OffsetCoord::Element,
            off_i: [0.3, 0.0, 0.0],
            off_j: [0.3, 0.0, 0.0],
            angles: [0.0, 0.0, 0.0],
            disp: [None, Some(-0.01), None, None, None, None],
        }
    }
}

#[derive(Default)]
pub struct P4State {
    pub draft: Option<BoundaryDraft>,
}

impl ViewportApp {
    pub(crate) fn open_boundary_tool(&mut self, tool: BoundaryTool) {
        if self.project.model.is_none() {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        }
        self.p4.draft = Some(BoundaryDraft::new(tool));
    }
}

const DOF: [&str; 6] = ["Dx", "Dy", "Dz", "Rx", "Ry", "Rz"];
const SK: [&str; 6] = ["SDx", "SDy", "SDz", "SRx", "SRy", "SRz"];

fn k_unit(a: usize) -> &'static str {
    if a < 3 { "N/m" } else { "N·m/rad" }
}

fn drag(ui: &mut egui::Ui, v: &mut f64) {
    let sp = (v.abs() * 0.01).max(1.0);
    ui.add(egui::DragValue::new(v).speed(sp).range(0.0..=f64::MAX));
}

/// Boundary dialog window.
pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p4.draft.take() else {
        return;
    };
    let u = app.display_units();
    let (nodes, members) = (
        app.selected.nodes().to_vec(),
        app.selected.members().to_vec(),
    );
    let mut open = true;
    let (mut apply, mut remove, mut close) = (false, false, false);
    egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique("nx_p4_boundary"))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(320.0, 140.0))
        .dockable(ctx, egui::Id::unique("nx_p4_boundary"), trs(d.tool.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            let target = match d.tool {
                BoundaryTool::EndOffset => trf!("{} selected element(s)", "已选 {} 个单元", members.len()),
                BoundaryTool::ElasticLink => trf!("{} selected node(s) — first = i, second = j", "已选 {} 个节点 — 第一个 = i，第二个 = j", nodes.len()),
                BoundaryTool::RigidLink => trf!("{} selected node(s) — first = master, rest = slaves", "已选 {} 个节点 — 第一个 = 主节点，其余 = 从属节点", nodes.len()),
                _ => trf!("{} selected node(s)", "已选 {} 个节点", nodes.len()),
            };
            ui.label(theme::small(target).color(ui.visuals().weak_text_color()));
            ui.separator();
            match d.tool {
                BoundaryTool::PointSpring | BoundaryTool::ElasticLink => {
                    egui::Grid::new("p4_k").num_columns(3).spacing([8.0, 3.0]).show(ui, |ui| {
                        for a in 0..6 {
                            ui.label(trs(SK[a]));
                            drag(ui, &mut d.k[a]);
                            ui.label(theme::small(k_unit(a)));
                            ui.end_row();
                        }
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Type"));
                        for k in SpringKind::ALL {
                            ui.radio_value(&mut d.kind, k, trs(k.label()));
                        }
                    });
                    if d.kind != SpringKind::Linear {
                        ui.label(
                            theme::small(tr("Partial: the solver is linear — compression / tension-only is stored but analysed as linear."))
                                .color(ui.visuals().warn_fg_color),
                        );
                    }
                    if d.tool == BoundaryTool::ElasticLink {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("Ref. vector (local z)"));
                            for v in &mut d.ref_vec {
                                ui.add(egui::DragValue::new(v).speed(0.1));
                            }
                        });
                        ui.label(theme::small(tr("Shear springs act at mid-length (rigid arms to both nodes).")));
                    } else {
                        ui.label(theme::small(tr("Axes: node local axes when the node has them, else global.")));
                    }
                }
                BoundaryTool::GeneralSpring => {
                    egui::Grid::new("p4_kk").num_columns(7).spacing([4.0, 2.0]).show(ui, |ui| {
                        ui.label("");
                        for h in DOF {
                            ui.strong(trs(h));
                        }
                        ui.end_row();
                        for a in 0..6 {
                            ui.strong(trs(DOF[a]));
                            for c in 0..6 {
                                if c >= a {
                                    let mut v = d.kk[a][c];
                                    let sp = (v.abs() * 0.01).max(1.0);
                                    ui.add(egui::DragValue::new(&mut v).speed(sp));
                                    d.kk[a][c] = v;
                                    d.kk[c][a] = v;
                                } else {
                                    ui.label(theme::small(tr("sym.")));
                                }
                            }
                            ui.end_row();
                        }
                    });
                    ui.label(theme::small(tr("Symmetric 6×6 stiffness (N/m, N, N·m/rad).")));
                }
                BoundaryTool::RigidLink => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("DOF"));
                        for (a, n) in DOF.iter().enumerate() {
                            ui.checkbox(&mut d.dofs[a], trs(*n));
                        }
                    });
                    ui.label(theme::small(tr("Exact master–slave rigid-body constraint: slave DOFs are eliminated (no penalty stiffness).")));
                }
                BoundaryTool::EndOffset => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Coordinate"));
                        ui.radio_value(&mut d.coord, OffsetCoord::Element, tr("Element (along axis)"));
                        ui.radio_value(&mut d.coord, OffsetCoord::Global, tr("Global vector"));
                    });
                    let n = if d.coord == OffsetCoord::Element { 1 } else { 3 };
                    egui::Grid::new("p4_off").num_columns(4).show(ui, |ui| {
                        for (label, v) in [("RGDXi", &mut d.off_i), ("RGDXj", &mut d.off_j)] {
                            ui.label(trs(u.header(label, Quantity::Length)));
                            for x in v.iter_mut().take(n) {
                                let mut disp = u.to_display(Quantity::Length, *x);
                                if ui.add(egui::DragValue::new(&mut disp).speed(1.0)).changed() {
                                    *x = u.from_display(Quantity::Length, disp);
                                }
                            }
                            ui.end_row();
                        }
                    });
                    ui.label(theme::small(tr("Rigid end zones: the flexible part runs between the offset points.")));
                }
                BoundaryTool::Settlement => {
                    egui::Grid::new("p4_disp").num_columns(3).show(ui, |ui| {
                        for a in 0..6 {
                            let mut on = d.disp[a].is_some();
                            ui.checkbox(&mut on, trs(DOF[a]));
                            let q = if a < 3 { Quantity::Length } else { Quantity::Rotation };
                            let mut v = d.disp[a].unwrap_or(0.0);
                            let mut shown = u.to_display(q, v);
                            ui.add_enabled_ui(on, |ui| {
                                if ui.add(egui::DragValue::new(&mut shown).speed(0.1)).changed() {
                                    v = u.from_display(q, shown);
                                }
                            });
                            ui.label(theme::small(u.label(q)));
                            d.disp[a] = on.then_some(v);
                            ui.end_row();
                        }
                    });
                    ui.label(theme::small(tr("Support value in every load case (legacy). Per-case settlement: Load › Specified Displacements.")));
                }
                BoundaryTool::NodeAxes => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Angle (deg) about X / Y / Z"));
                        for v in &mut d.angles {
                            ui.add(egui::DragValue::new(v).speed(1.0).range(-360.0..=360.0));
                        }
                    });
                    ui.label(theme::small(tr("Supports, springs and nodal loads of these nodes act in the node axes.")));
                }
            }
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                let ok = match d.tool {
                    BoundaryTool::EndOffset => !members.is_empty(),
                    BoundaryTool::ElasticLink | BoundaryTool::RigidLink => nodes.len() >= 2,
                    _ => !nodes.is_empty(),
                };
                apply = ui.add_enabled(ok, egui::Button::new(tr("Apply"))).clicked();
                remove = ui
                    .add_enabled(!nodes.is_empty() || !members.is_empty(), egui::Button::new(tr("Delete")))
                    .on_hover_text(tr("Remove this boundary type from the selection"))
                    .clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
    if (apply || remove) && d.tool == BoundaryTool::Settlement {
        let dd = d.disp;
        let label = trf!(
            "{} support settlement",
            "{} 支座强制位移",
            if apply { "Assign" } else { "Delete" }
        );
        app.commit_prop(label, move |m| {
            for n in &nodes {
                let mut spec = m
                    .supports()
                    .iter()
                    .find(|(id, _)| id == n)
                    .map(|(_, s)| *s)
                    .unwrap_or_default();
                for (a, dof) in structural_analysis::Dof3D::ALL.into_iter().enumerate() {
                    if let Some(v) = dd[a] {
                        spec.set_dof(dof, if apply { Some(v) } else { None });
                    }
                }
                m.set_support(*n, spec)?;
            }
            Ok(())
        });
        app.p4.draft = (open && !close).then_some(d);
        return;
    }
    if apply || remove {
        let label = if apply {
            trf!(
                "Assign {}",
                "分配{}",
                viewport_poc::i18n::trs(d.tool.label())
            )
        } else {
            trf!(
                "Delete {}",
                "删除{}",
                viewport_poc::i18n::trs(d.tool.label())
            )
        };
        let dd = d.clone();
        let ns: Vec<u32> = nodes.iter().map(|n| n.0).collect();
        let ms: Vec<u32> = members.iter().map(|m| m.0).collect();
        app.commit_prop(label, move |m| {
            m.edit_boundary(|b| apply_draft(b, &dd, &ns, &ms, apply))
        });
    }
    app.p4.draft = (open && !close).then_some(d);
}

/// Apply (or delete) the draft on the selection.  Pure, unit-tested.
pub(crate) fn apply_draft(
    b: &mut viewport_poc::boundary::BoundaryData,
    d: &BoundaryDraft,
    nodes: &[u32],
    members: &[u32],
    add: bool,
) {
    match d.tool {
        BoundaryTool::PointSpring => {
            b.point_springs.retain(|s| !nodes.contains(&s.node));
            if add {
                b.point_springs.extend(nodes.iter().map(|&n| PointSpring {
                    node: n,
                    k: d.k,
                    kind: d.kind,
                }));
            }
        }
        BoundaryTool::GeneralSpring => {
            b.general_springs.retain(|s| !nodes.contains(&s.node));
            if add {
                b.general_springs
                    .extend(nodes.iter().map(|&n| GeneralSpring { node: n, k: d.kk }));
            }
        }
        BoundaryTool::ElasticLink => {
            if add {
                if let [i, j, ..] = nodes {
                    let id = b.next_link_id();
                    b.elastic_links.push(ElasticLink {
                        id,
                        node_i: *i,
                        node_j: *j,
                        k: d.k,
                        ref_vec: d.ref_vec,
                        kind: d.kind,
                    });
                }
            } else {
                b.elastic_links
                    .retain(|l| !(nodes.contains(&l.node_i) && nodes.contains(&l.node_j)));
            }
        }
        BoundaryTool::RigidLink => {
            if add {
                if let [master, slaves @ ..] = nodes {
                    b.rigid_links.retain(|r| r.master != *master);
                    b.rigid_links.push(RigidLink {
                        master: *master,
                        slaves: slaves.to_vec(),
                        dofs: d.dofs,
                    });
                }
            } else {
                b.rigid_links.retain(|r| !nodes.contains(&r.master));
            }
        }
        BoundaryTool::EndOffset => {
            b.end_offsets.retain(|o| !members.contains(&o.member));
            if add {
                b.end_offsets.extend(members.iter().map(|&m| EndOffset {
                    member: m,
                    coord: d.coord,
                    i: d.off_i,
                    j: d.off_j,
                }));
            }
        }
        BoundaryTool::Settlement => {}
        BoundaryTool::NodeAxes => {
            b.node_axes.retain(|a| !nodes.contains(&a.node));
            if add {
                b.node_axes.extend(nodes.iter().map(|&n| NodeAxes {
                    node: n,
                    angles_deg: d.angles,
                }));
            }
        }
    }
}

fn kind_cell(k: SpringKind) -> String {
    k.label().to_string()
}

/// Table rows for the P4 tables.
pub(crate) fn boundary_rows(
    model: &EditModel,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let b = model.boundary();
    let u = model.settings().units;
    let s = |t: &str| t.to_string();
    let len = |v: f64| fmt_num(u.to_display(Quantity::Length, v));
    match kind {
        T::PointSpring => (
            [
                "Node",
                "SDx (N/m)",
                "SDy",
                "SDz",
                "SRx (N·m/rad)",
                "SRy",
                "SRz",
                "Type",
            ]
            .map(s)
            .to_vec(),
            b.point_springs
                .iter()
                .map(|p| {
                    let mut r = vec![p.node.to_string()];
                    r.extend(p.k.iter().map(|v| fmt_num(*v)));
                    r.push(kind_cell(p.kind));
                    r
                })
                .collect(),
        ),
        T::GeneralSpring => (
            [
                "Node",
                "K11",
                "K22",
                "K33",
                "K44",
                "K55",
                "K66",
                "Off-diagonal",
            ]
            .map(s)
            .to_vec(),
            b.general_springs
                .iter()
                .map(|g| {
                    let mut r = vec![g.node.to_string()];
                    r.extend((0..6).map(|a| fmt_num(g.k[a][a])));
                    let off = (0..6)
                        .flat_map(|a| ((a + 1)..6).map(move |c| (a, c)))
                        .filter(|&(a, c)| g.k[a][c] != 0.0)
                        .count();
                    r.push(trf!("{off} term(s)", "{off} 项"));
                    r
                })
                .collect(),
        ),
        T::ElasticLink => (
            [
                "Link", "Node i", "Node j", "SDx", "SDy", "SDz", "SRx", "SRy", "SRz", "Type",
            ]
            .map(s)
            .to_vec(),
            b.elastic_links
                .iter()
                .map(|l| {
                    let mut r = vec![l.id.to_string(), l.node_i.to_string(), l.node_j.to_string()];
                    r.extend(l.k.iter().map(|v| fmt_num(*v)));
                    r.push(kind_cell(l.kind));
                    r
                })
                .collect(),
        ),
        T::RigidLink => (
            ["Master", "Slaves", "DOF"].map(s).to_vec(),
            b.rigid_links
                .iter()
                .map(|r| {
                    let dof: String = DOF
                        .iter()
                        .zip(r.dofs)
                        .filter(|(_, on)| *on)
                        .map(|(n, _)| *n)
                        .collect::<Vec<_>>()
                        .join(" ");
                    vec![
                        r.master.to_string(),
                        r.slaves
                            .iter()
                            .map(|s| s.to_string())
                            .collect::<Vec<_>>()
                            .join(", "),
                        dof,
                    ]
                })
                .collect(),
        ),
        T::EndOffset => (
            vec![
                s("Element"),
                s("Coord"),
                u.header("i", Quantity::Length),
                u.header("j", Quantity::Length),
            ],
            b.end_offsets
                .iter()
                .map(|o| match o.coord {
                    OffsetCoord::Element => {
                        vec![o.member.to_string(), s("Element"), len(o.i[0]), len(o.j[0])]
                    }
                    OffsetCoord::Global => vec![
                        o.member.to_string(),
                        s("Global"),
                        o.i.iter().map(|v| len(*v)).collect::<Vec<_>>().join(", "),
                        o.j.iter().map(|v| len(*v)).collect::<Vec<_>>().join(", "),
                    ],
                })
                .collect(),
        ),
        T::NodeAxes => (
            ["Node", "αX (deg)", "αY (deg)", "αZ (deg)"].map(s).to_vec(),
            b.node_axes
                .iter()
                .map(|a| {
                    let mut r = vec![a.node.to_string()];
                    r.extend(a.angles_deg.iter().map(|v| fmt_num(*v)));
                    r
                })
                .collect(),
        ),
        T::BeamRelease => (
            ["Element", "Rx-i", "Ry-i", "Rz-i", "Rx-j", "Ry-j", "Rz-j"]
                .map(s)
                .to_vec(),
            model
                .members()
                .iter()
                .filter(|m| m.releases.iter().any(|r| *r))
                .map(|m| {
                    let mut r = vec![m.id.0.to_string()];
                    r.extend(
                        m.releases
                            .iter()
                            .map(|x| if *x { s("Pin") } else { s("-") }),
                    );
                    r
                })
                .collect(),
        ),
        _ => (Vec::new(), Vec::new()),
    }
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_P4_DEMO=<scenario>` (debug builds only) stages a screenshot.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_P4_DEMO") else {
        return;
    };
    app.load_preset(crate::model::PresetModel::Portal);
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    let model = app.project.model.as_ref().unwrap();
    let nodes: Vec<u32> = model.nodes().iter().map(|n| n.id.0).collect();
    let members: Vec<u32> = model.members().iter().map(|m| m.id.0).collect();
    if let Some(t) = crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Model) {
        app.nx_tab = t;
    }
    match scenario.as_str() {
        "springs" | "links" | "offsets" => {
            let (n2, n3) = (nodes[2], nodes[3]);
            app.commit_prop("Demo boundary".into(), |m| {
                m.edit_boundary(|b| {
                    b.point_springs.push(PointSpring {
                        node: n3,
                        k: [0.0, 5.0e6, 0.0, 0.0, 0.0, 0.0],
                        kind: SpringKind::CompressionOnly,
                    });
                    b.node_axes.push(NodeAxes {
                        node: n3,
                        angles_deg: [0.0, 0.0, 30.0],
                    });
                    b.elastic_links.push(ElasticLink {
                        id: 1,
                        node_i: n2,
                        node_j: n3,
                        k: [1.0e8, 1.0e7, 1.0e7, 1.0e6, 1.0e6, 1.0e6],
                        ref_vec: [0.0, 0.0, 1.0],
                        kind: SpringKind::Linear,
                    });
                    b.end_offsets.push(EndOffset {
                        member: members[1],
                        coord: OffsetCoord::Element,
                        i: [0.3, 0.0, 0.0],
                        j: [0.3, 0.0, 0.0],
                    });
                })
            });
            app.table_kind = match scenario.as_str() {
                "springs" => TableKind::PointSpring,
                "links" => TableKind::ElasticLink,
                _ => TableKind::EndOffset,
            };
            app.selected.clear();
            let tool = match scenario.as_str() {
                "springs" => BoundaryTool::PointSpring,
                "links" => BoundaryTool::ElasticLink,
                _ => BoundaryTool::EndOffset,
            };
            if tool == BoundaryTool::EndOffset {
                app.selected
                    .add_member(viewport_poc::edit_model::MemberId(members[1]));
            } else {
                app.selected.add_node(viewport_poc::edit_model::NodeId(n2));
                app.selected.add_node(viewport_poc::edit_model::NodeId(n3));
            }
            app.open_boundary_tool(tool);
        }
        "gbsection" | "gbmaterial" | "tapered" => {
            use super::p3::PropDrag;
            use viewport_poc::properties::{
                self as props, DbFamily, MaterialId, MaterialProp, SectionShape, UserShape,
                Variation,
            };
            app.commit_prop("Add material".into(), |m| {
                m.add_material(MaterialProp::from_db(
                    MaterialId(0),
                    props::material_db_lookup("GB 50010-2010", "C30").unwrap(),
                ))
                .map(|_| ())
            });
            app.commit_prop("Add material".into(), |m| {
                m.add_material(MaterialProp::from_db(
                    MaterialId(0),
                    props::material_db_lookup("JTG D64-2015", "Q345").unwrap(),
                ))
                .map(|_| ())
            });
            app.commit_prop("Add section I20a".into(), |m| {
                m.add_section(
                    "I20a",
                    SectionShape::Db {
                        family: DbFamily::GbI,
                        designation: "I20a".into(),
                    },
                )
                .map(|_| ())
            });
            match scenario.as_str() {
                "gbsection" => {
                    app.table_kind = TableKind::SectionLib;
                    let id = app.project.model.as_ref().unwrap().sections()[0].id;
                    app.edit_prop(PropDrag::Section(id));
                }
                "gbmaterial" => {
                    app.table_kind = TableKind::MaterialLib;
                    let id = app.project.model.as_ref().unwrap().materials()[1].id;
                    app.edit_prop(PropDrag::Material(id));
                }
                _ => {
                    let beam = viewport_poc::edit_model::MemberId(members[1]);
                    let i = SectionShape::User(UserShape::I {
                        h: 0.6,
                        b: 0.25,
                        tw: 0.012,
                        tf: 0.02,
                    });
                    let j = SectionShape::User(UserShape::I {
                        h: 0.3,
                        b: 0.25,
                        tw: 0.012,
                        tf: 0.02,
                    });
                    app.commit_prop("Tapered beam".into(), |m| {
                        let sid = m.add_section(
                            "Haunch 600→300",
                            SectionShape::Tapered {
                                i: Box::new(i),
                                j: Box::new(j),
                                y_var: Variation::Cubic,
                                z_var: Variation::Linear,
                            },
                        )?;
                        let mid = m.materials()[1].id;
                        m.assign_properties(&[beam], Some(mid), Some(sid))
                    });
                    app.commit_prop("Beam load".into(), |m| {
                        m.set_member_uniform_load(
                            beam,
                            viewport_poc::edit_model::MemberUniformLoad3D {
                                qx: 0.0,
                                qy: 0.0,
                                qz: -20.0e3,
                            },
                        )
                    });
                    app.run_solve();
                    app.display.show_diagrams = true;
                    app.display.diagram_moment = true;
                    app.display.diagram_axial = false;
                    app.display.diagram_shear = false;
                    app.display.diagram_all_members = true;
                    app.module = crate::ui::module::WorkModule::Results;
                    if let Some(t) = crate::ui::nx::registry::tab_for_module(
                        crate::ui::module::WorkModule::Results,
                    ) {
                        app.nx_tab = t;
                    }
                    app.table_kind = TableKind::SectionLib;
                }
            }
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::boundary::BoundaryData;

    #[test]
    fn apply_and_delete_drafts() {
        let mut b = BoundaryData::default();
        let mut d = BoundaryDraft::new(BoundaryTool::PointSpring);
        apply_draft(&mut b, &d, &[1, 2], &[], true);
        apply_draft(&mut b, &d, &[2], &[], true);
        assert_eq!(b.point_springs.len(), 2, "re-assign replaces");
        apply_draft(&mut b, &d, &[1], &[], false);
        assert_eq!(b.point_springs.len(), 1);
        d.tool = BoundaryTool::RigidLink;
        apply_draft(&mut b, &d, &[5, 6, 7], &[], true);
        assert_eq!(b.rigid_links[0].slaves, vec![6, 7]);
        d.tool = BoundaryTool::ElasticLink;
        apply_draft(&mut b, &d, &[1, 2], &[], true);
        apply_draft(&mut b, &d, &[3, 4], &[], true);
        assert_eq!(
            b.elastic_links.iter().map(|l| l.id).collect::<Vec<_>>(),
            vec![1, 2]
        );
        d.tool = BoundaryTool::EndOffset;
        apply_draft(&mut b, &d, &[], &[9], true);
        assert_eq!(b.end_offsets.len(), 1);
        for t in BoundaryTool::ALL {
            assert!(!t.label().is_empty());
        }
    }
}
