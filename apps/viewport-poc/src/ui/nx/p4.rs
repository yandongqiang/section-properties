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
    SoilSpringDef, SpringKind, SurfaceSpringControl, SurfaceSpringDef, SurfaceSpringDirection,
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
    /// B1a surface (face) spring on the selected plates.
    SurfaceSpring,
    /// B1b soil spring (m-method) on the selected pile elements.
    SoilSpring,
}

impl BoundaryTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [BoundaryTool; 9] = [
        BoundaryTool::PointSpring,
        BoundaryTool::GeneralSpring,
        BoundaryTool::ElasticLink,
        BoundaryTool::RigidLink,
        BoundaryTool::EndOffset,
        BoundaryTool::NodeAxes,
        BoundaryTool::Settlement,
        BoundaryTool::SurfaceSpring,
        BoundaryTool::SoilSpring,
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
            BoundaryTool::SurfaceSpring => "Surface Spring Supports",
            BoundaryTool::SoilSpring => "Soil Spring",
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
    /// B1a surface spring: definition name / ks (N/m³) / direction /
    /// flip; the one-sided type reuses `kind` (default comp.-only).
    pub ss_name: String,
    pub ss_ks: f64,
    pub ss_direction: SurfaceSpringDirection,
    pub ss_flip: bool,
    /// B1a compression-only iteration control (project-wide).
    pub ss_control: SurfaceSpringControl,
    /// B1b soil spring: name / m (N/m⁴) / b0x / b0y (m) / b0
    /// factor / ground elevation; the type reuses `kind`
    /// (default Linear, bidirectional).
    pub so_name: String,
    pub so_m: f64,
    pub so_b0_x: f64,
    pub so_b0_y: f64,
    pub so_b0_factor: f64,
    pub so_ground_z: f64,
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
            ss_name: String::new(),
            ss_ks: viewport_poc::boundary::DEFAULT_KS,
            ss_direction: SurfaceSpringDirection::GlobalZ,
            ss_flip: false,
            ss_control: SurfaceSpringControl::default(),
            so_name: String::new(),
            so_m: viewport_poc::boundary::DEFAULT_M,
            so_b0_x: viewport_poc::boundary::DEFAULT_B0,
            so_b0_y: viewport_poc::boundary::DEFAULT_B0,
            so_b0_factor: 1.0,
            so_ground_z: 0.0,
        }
    }
}

#[derive(Default)]
pub struct P4State {
    pub draft: Option<BoundaryDraft>,
}

impl ViewportApp {
    pub(crate) fn open_boundary_tool(&mut self, tool: BoundaryTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let mut d = BoundaryDraft::new(tool);
        if tool == BoundaryTool::SurfaceSpring {
            // Foundation contact cannot pull: comp.-only default,
            // control from the project, definition values from the
            // first selected plate that already carries a spring.
            d.kind = SpringKind::CompressionOnly;
            d.ss_control = model.boundary().surface_spring_control;
            let sel: Vec<u32> = self.selected.plates().iter().map(|p| p.0).collect();
            if let Some(def) = model
                .surface_springs()
                .iter()
                .find(|def| def.plates.iter().any(|p| sel.contains(p)))
            {
                d.ss_name = def.name.clone();
                d.ss_ks = def.ks;
                d.ss_direction = def.direction;
                d.ss_flip = def.flip;
                d.kind = def.kind;
            }
        }
        if tool == BoundaryTool::SoilSpring {
            // Bidirectional default; ground from the chain top,
            // values from the first selected element that already
            // carries a soil spring.
            d.kind = SpringKind::Linear;
            let sel: Vec<u32> = self.selected.members().iter().map(|m| m.0).collect();
            if let Some(z) = model.soil_ground_default(&sel) {
                d.so_ground_z = z;
            }
            if let Some(def) = model
                .soil_springs()
                .iter()
                .find(|def| def.members.iter().any(|m| sel.contains(m)))
            {
                d.so_name = def.name.clone();
                d.so_m = def.m;
                d.so_b0_x = def.b0_x;
                d.so_b0_y = def.b0_y;
                d.so_b0_factor = def.b0_factor;
                d.so_ground_z = def.ground_z;
                d.kind = def.kind;
            }
        }
        self.p4.draft = Some(d);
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
    let mut soil_cloud = app.results_view.soil_cloud;
    let (nodes, members, plates) = (
        app.selected.nodes().to_vec(),
        app.selected.members().to_vec(),
        app.selected.plates().to_vec(),
    );
    // B1b generation preview (pure expansion of the draft on the
    // selected pile elements; recomputed every frame).
    let (soil_preview, soil_section_b0) = if d.tool == BoundaryTool::SoilSpring {
        match app.project.model.as_ref() {
            Some(model) => {
                let def = SoilSpringDef {
                    id: 0,
                    name: d.so_name.clone(),
                    members: members.iter().map(|m| m.0).collect(),
                    m: d.so_m,
                    b0_x: d.so_b0_x,
                    b0_y: d.so_b0_y,
                    b0_factor: d.so_b0_factor,
                    ground_z: d.so_ground_z,
                    kind: d.kind,
                };
                let b0 = members.iter().find_map(|m| model.member_section_b0(m.0));
                (Some(model.soil_spring_preview(&def)), b0)
            }
            None => (None, None),
        }
    } else {
        (None, None)
    };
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
                BoundaryTool::SurfaceSpring => trf!("{} selected plate(s) — Apply assigns them to one definition (no plate selected: iteration control only)", "已选 {} 个板单元——应用将它们归入一个定义（未选板时仅改迭代控制）", plates.len()),
                BoundaryTool::SoilSpring => trf!("{} selected pile element(s) — Apply assigns them to one m-method definition (chains may be several piles)", "已选 {} 个桩单元——应用将它们归入一个 m 法定义（可含多根桩链）", members.len()),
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
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Type"));
                        for k in SpringKind::ALL {
                            ui.radio_value(&mut d.kind, k, trs(k.label()));
                        }
                    });
                    if d.kind != SpringKind::Linear {
                        ui.label(
                            theme::small(tr("Partial: manual general springs are analysed as linear — compression / tension-only is stored but not iterated (B2). Generated surface springs do iterate."))
                                .color(ui.visuals().warn_fg_color),
                        );
                    }
                }
                BoundaryTool::SurfaceSpring => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Name"));
                        ui.add(
                            egui::TextEdit::singleline(&mut d.ss_name)
                                .desired_width(180.0)
                                .hint_text(tr("Surface spring")),
                        );
                    });
                    egui::Grid::new("p4_ss").num_columns(3).spacing([8.0, 3.0]).show(ui, |ui| {
                        ui.label(tr("Subgrade modulus ks"));
                        drag(ui, &mut d.ss_ks);
                        ui.label(theme::small("N/m³"));
                        ui.end_row();
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("ks preset (partial)"));
                        egui::ComboBox::from_id_salt("p4_ss_preset")
                            .selected_text(tr("Select tier to fill ks"))
                            .show_ui(ui, |ui| {
                                for preset in viewport_poc::surface_spring::KS_PRESETS {
                                    if ui
                                        .selectable_label(
                                            false,
                                            trf!(
                                                "{} — {} N/m³",
                                                "{} — {} N/m³",
                                                trs(preset.label),
                                                fmt_num(preset.ks)
                                            ),
                                        )
                                        .clicked()
                                    {
                                        d.ss_ks = preset.ks;
                                    }
                                }
                            });
                    });
                    ui.label(theme::small(tr("Preset tiers are partial/secondary order-of-magnitude values — re-check against the printed standard / site investigation. Selecting fills ks; the definition stores only the number.")));
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Direction"));
                        for dir in SurfaceSpringDirection::ALL {
                            ui.radio_value(&mut d.ss_direction, dir, trs(dir.label()));
                        }
                        ui.checkbox(&mut d.ss_flip, tr("Flip (soil on the other side)"));
                    });
                    ui.label(theme::small(tr("n points from the soil into the structure (Global Z: n = +Z; plate normal: local +z from the winding). Penetration δ = −n·u, soil pressure p = −ks·(n·u), compression positive.")));
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Type"));
                        for k in SpringKind::ALL {
                            ui.radio_value(&mut d.kind, k, trs(k.label()));
                        }
                    });
                    if d.kind == SpringKind::Linear {
                        ui.label(
                            theme::small(tr("Linear face springs pull in tension: negative soil pressure is then only a lift-off indicator, with no redistribution."))
                                .color(ui.visuals().warn_fg_color),
                        );
                    }
                    ui.separator();
                    ui.strong(tr("Compression-only iteration (per load case)"));
                    ui.checkbox(
                        &mut d.ss_control.enabled,
                        tr("Iterate one-sided surface springs (default on)"),
                    );
                    egui::Grid::new("p4_ss_ctl").num_columns(3).spacing([8.0, 3.0]).show(ui, |ui| {
                        ui.label(tr("Max. iterations"));
                        ui.add(egui::DragValue::new(&mut d.ss_control.max_iterations).range(1..=1000));
                        ui.label(theme::small(tr("per load case")));
                        ui.end_row();
                        ui.label(tr("Tolerance"));
                        ui.add(egui::DragValue::new(&mut d.ss_control.tolerance).speed(1e-7));
                        ui.label(theme::small(tr("relative displacement change")));
                        ui.end_row();
                        ui.label(tr("Slack stiffness factor"));
                        ui.add(egui::DragValue::new(&mut d.ss_control.slack_factor).speed(1e-7));
                        ui.label(theme::small(tr("kept by a lifted spring")));
                        ui.end_row();
                        ui.label(tr("Displacement band"));
                        ui.add(egui::DragValue::new(&mut d.ss_control.disp_band).speed(1e-10));
                        ui.label(theme::small("m"));
                        ui.end_row();
                    });
                    ui.label(theme::small(tr("Lifted nodes / iterations / convergence are reported per load case after the analysis; non-convergence is flagged. Partial: no tangential friction springs; dynamics / response spectrum / moving load / stages / nonlinear use bidirectional springs; a plate carries one face-spring definition.")));
                    ui.checkbox(
                        &mut soil_cloud,
                        tr("Show soil-pressure cloud (vertical legend; lifted zone = 0)"),
                    );
                }
                BoundaryTool::SoilSpring => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Name"));
                        ui.add(
                            egui::TextEdit::singleline(&mut d.so_name)
                                .desired_width(180.0)
                                .hint_text(tr("Soil spring")),
                        );
                    });
                    egui::Grid::new("p4_so").num_columns(3).spacing([8.0, 3.0]).show(ui, |ui| {
                        ui.label(tr("m coefficient"));
                        drag(ui, &mut d.so_m);
                        ui.label(theme::small("N/m⁴"));
                        ui.end_row();
                        ui.label(tr("Calculated width b0x"));
                        drag(ui, &mut d.so_b0_x);
                        ui.label(theme::small(tr("m (global X springs)")));
                        ui.end_row();
                        ui.label(tr("Calculated width b0y"));
                        drag(ui, &mut d.so_b0_y);
                        ui.label(theme::small(tr("m (global Y springs)")));
                        ui.end_row();
                        ui.label(tr("b0 factor (partial)"));
                        drag(ui, &mut d.so_b0_factor);
                        ui.label(theme::small(tr("width conversion, default 1")));
                        ui.end_row();
                        ui.label(tr("Ground elevation"));
                        ui.add(egui::DragValue::new(&mut d.so_ground_z).speed(0.1));
                        ui.label(theme::small(tr("m (global Z; default chain top)")));
                        ui.end_row();
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("m preset (partial)"));
                        egui::ComboBox::from_id_salt("p4_so_preset")
                            .selected_text(tr("Select tier to fill m"))
                            .show_ui(ui, |ui| {
                                for preset in viewport_poc::soil_spring::M_PRESETS {
                                    if ui
                                        .selectable_label(
                                            false,
                                            trf!(
                                                "{} — {} N/m⁴",
                                                "{} — {} N/m⁴",
                                                trs(preset.label),
                                                fmt_num(preset.m)
                                            ),
                                        )
                                        .clicked()
                                    {
                                        d.so_m = preset.m;
                                    }
                                }
                            });
                        let fill = ui.add_enabled(
                            soil_section_b0.is_some(),
                            egui::Button::new(tr("Fill b0 from section")),
                        );
                        if fill.clicked()
                            && let Some((w, dep)) = soil_section_b0
                        {
                            d.so_b0_x = w;
                            d.so_b0_y = dep;
                        }
                    });
                    ui.label(theme::small(tr("Preset tiers are partial/secondary order-of-magnitude values — re-check against the printed standard / site investigation. Selecting fills m; the definition stores only the number. Section fill uses the bounding-box width/depth as b0x/b0y — check the pile orientation against global X/Y.")));
                    ui.label(theme::small(tr("kh = m·z (z = depth below ground), Kx = kh·b0x·L, Ky = kh·b0y·L with L the tributary length along the pile chain. Nodes at/above ground get no spring; put a node at ground level (tributary length is not clipped there). Springs act in global X/Y, bidirectional; vertical pile-tip/shaft springs stay manual point springs (partial).")));
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Type"));
                        for k in SpringKind::ALL {
                            ui.radio_value(&mut d.kind, k, trs(k.label()));
                        }
                    });
                    if d.kind != SpringKind::Linear {
                        ui.label(
                            theme::small(tr("Partial: one-sided soil springs are analysed as linear (generic one-sided iteration is B2); pile-side soil is bidirectional by default."))
                                .color(ui.visuals().warn_fg_color),
                        );
                    }
                    ui.separator();
                    ui.strong(tr("Generation preview (not yet applied)"));
                    match &soil_preview {
                        Some(Ok(rows)) if rows.is_empty() => {
                            ui.label(
                                theme::small(tr("No spring generated: no selected pile node is below the ground elevation."))
                                    .color(ui.visuals().warn_fg_color),
                            );
                        }
                        Some(Ok(rows)) => {
                            egui::Grid::new("p4_so_preview")
                                .num_columns(6)
                                .spacing([8.0, 2.0])
                                .striped(true)
                                .show(ui, |ui| {
                                    for h in ["Node", "z (m)", "kh (N/m³)", "L (m)", "Kx (N/m)", "Ky (N/m)"] {
                                        ui.strong(trs(h));
                                    }
                                    ui.end_row();
                                    for g in rows.iter().take(12) {
                                        ui.label(g.node.to_string());
                                        ui.label(fmt_num(g.depth));
                                        ui.label(fmt_num(g.kh));
                                        ui.label(fmt_num(g.trib));
                                        ui.label(fmt_num(g.k.0));
                                        ui.label(fmt_num(g.k.1));
                                        ui.end_row();
                                    }
                                });
                            if rows.len() > 12 {
                                ui.label(theme::small(trf!(
                                    "… {} spring(s) in total",
                                    "……共 {} 个弹簧",
                                    rows.len()
                                )));
                            }
                            if rows.iter().any(|g| g.inclined) {
                                ui.label(
                                    theme::small(tr("Inclined pile segment(s): springs act in global X/Y, not perpendicular to the pile axis (partial)."))
                                        .color(ui.visuals().warn_fg_color),
                                );
                            }
                        }
                        Some(Err(e)) => {
                            ui.label(
                                theme::small(e.message())
                                    .color(ui.visuals().warn_fg_color),
                            );
                        }
                        None => {}
                    }
                    ui.label(theme::small(tr("Apply is one undo step; editing parameters and re-applying regenerates the springs (definition-based, geometry edits follow automatically). Delete removes the selected elements from their definitions.")));
                    ui.checkbox(
                        &mut soil_cloud,
                        tr("Show soil-pressure cloud (vertical legend; pile resultant when no face springs)"),
                    );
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
                    BoundaryTool::EndOffset | BoundaryTool::SoilSpring => !members.is_empty(),
                    BoundaryTool::ElasticLink | BoundaryTool::RigidLink => nodes.len() >= 2,
                    // No plate selected still allows control-only Apply.
                    BoundaryTool::SurfaceSpring => true,
                    _ => !nodes.is_empty(),
                };
                apply = ui.add_enabled(ok, egui::Button::new(tr("Apply"))).clicked();
                remove = ui
                    .add_enabled(
                        !nodes.is_empty() || !members.is_empty() || !plates.is_empty(),
                        egui::Button::new(tr("Delete")),
                    )
                    .on_hover_text(tr("Remove this boundary type from the selection"))
                    .clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
    app.results_view.soil_cloud = soil_cloud;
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
        let ps: Vec<u32> = plates.iter().map(|p| p.0).collect();
        app.commit_prop(label, move |m| {
            m.edit_boundary(|b| apply_draft(b, &dd, &ns, &ms, &ps, apply))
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
    plates: &[u32],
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
                    .extend(nodes.iter().map(|&n| GeneralSpring {
                        node: n,
                        k: d.kk,
                        kind: d.kind,
                    }));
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
        BoundaryTool::SurfaceSpring => {
            if add {
                b.surface_spring_control = d.ss_control;
                if !plates.is_empty() {
                    // Reassign: selected plates leave any old
                    // definition, then form one new definition.
                    b.remove_plates(plates);
                    let id = b.alloc_surface_spring_id();
                    b.surface_springs.push(SurfaceSpringDef {
                        id,
                        name: if d.ss_name.trim().is_empty() {
                            format!("Surface spring {id}")
                        } else {
                            d.ss_name.trim().to_string()
                        },
                        plates: plates.to_vec(),
                        ks: d.ss_ks,
                        direction: d.ss_direction,
                        flip: d.ss_flip,
                        kind: d.kind,
                    });
                }
            } else {
                // Delete: selected plates leave their definitions
                // (empty definitions are dropped).
                b.remove_plates(plates);
            }
        }
        BoundaryTool::SoilSpring => {
            if add {
                if !members.is_empty() {
                    // Reassign: selected elements leave any old
                    // definition, then form one new definition
                    // (one undo step via commit_prop).
                    b.remove_soil_members(members);
                    let id = b.alloc_soil_spring_id();
                    b.soil_springs.push(SoilSpringDef {
                        id,
                        name: if d.so_name.trim().is_empty() {
                            format!("Soil spring {id}")
                        } else {
                            d.so_name.trim().to_string()
                        },
                        members: members.to_vec(),
                        m: d.so_m,
                        b0_x: d.so_b0_x,
                        b0_y: d.so_b0_y,
                        b0_factor: d.so_b0_factor,
                        ground_z: d.so_ground_z,
                        kind: d.kind,
                    });
                }
            } else {
                // Delete: selected elements leave their definitions
                // (empty definitions are dropped).
                b.remove_soil_members(members);
            }
        }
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
                "Type",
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
                    r.push(kind_cell(g.kind));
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
        T::SurfaceSpring => (
            [
                "Def",
                "Name",
                "Plates",
                "ks (N/m³)",
                "Direction",
                "Flip",
                "Type",
            ]
            .map(s)
            .to_vec(),
            b.surface_springs
                .iter()
                .map(|d| {
                    vec![
                        d.id.to_string(),
                        d.name.clone(),
                        d.plates
                            .iter()
                            .map(|p| p.to_string())
                            .collect::<Vec<_>>()
                            .join(", "),
                        fmt_num(d.ks),
                        d.direction.label().to_string(),
                        if d.flip { s("yes") } else { s("no") },
                        kind_cell(d.kind),
                    ]
                })
                .collect(),
        ),
        T::SoilSpring => (
            [
                "Def",
                "Name",
                "Elements",
                "m (N/m⁴)",
                "b0x (m)",
                "b0y (m)",
                "b0 factor",
                "Ground z (m)",
                "Type",
            ]
            .map(s)
            .to_vec(),
            b.soil_springs
                .iter()
                .map(|d| {
                    vec![
                        d.id.to_string(),
                        d.name.clone(),
                        d.members
                            .iter()
                            .map(|m| m.to_string())
                            .collect::<Vec<_>>()
                            .join(", "),
                        fmt_num(d.m),
                        fmt_num(d.b0_x),
                        fmt_num(d.b0_y),
                        fmt_num(d.b0_factor),
                        fmt_num(d.ground_z),
                        kind_cell(d.kind),
                    ]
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
    if scenario == "soil" || scenario == "soil_cloud" {
        // B1b screenshot: two piles (free length above ground)
        // with a cap beam, m-method soil springs, lateral load —
        // dialog with generation preview / soil-pressure cloud
        // (vertical legend) + spring result table.
        use viewport_poc::edit_model::{EditModel, NodalLoadSpec, SupportSpec};
        let mut m = EditModel::new();
        let mut pile_members = Vec::new();
        let mut heads = Vec::new();
        let mut all_nodes = Vec::new();
        for x in [0.0, 3.0] {
            let nodes: Vec<_> = [2.0, 0.0, -2.0, -4.0, -6.0, -8.0]
                .iter()
                .map(|&z| m.add_node(x, 0.0, z).unwrap())
                .collect();
            heads.push(nodes[0]);
            all_nodes.extend(&nodes);
            for w in nodes.windows(2) {
                pile_members.push(m.add_member(w[0], w[1]).unwrap());
            }
        }
        let cap = m.add_member(heads[0], heads[1]).unwrap();
        let sid = m
            .add_section(
                "Pile D1.2",
                viewport_poc::properties::SectionShape::User(
                    viewport_poc::properties::UserShape::SolidCircle { d: 1.2 },
                ),
            )
            .unwrap();
        m.assign_properties(&pile_members, None, Some(sid)).unwrap();
        let hold = SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, Some(0.0)]);
        for &n in &all_nodes {
            m.set_support(n, hold).unwrap();
        }
        m.edit_boundary(|b| {
            let id = b.alloc_soil_spring_id();
            b.soil_springs.push(SoilSpringDef {
                id,
                name: "Piles".into(),
                members: pile_members.iter().map(|x| x.0).collect(),
                m: 1.0e7,
                b0_x: 1.2,
                b0_y: 1.2,
                ground_z: 0.0,
                ..Default::default()
            });
        })
        .unwrap();
        m.set_nodal_load(
            heads[0],
            NodalLoadSpec {
                fx: 300e3,
                fz: -800e3,
                ..Default::default()
            },
        )
        .unwrap();
        let _ = cap;
        app.project.load_model("B1b soil spring demo".into(), m);
        app.history.clear();
        app.rebuild_scene();
        app.run_solve();
        app.results_view.soil_cloud = true;
        app.refresh_soil();
        app.bottom_dock_collapsed = false;
        app.bottom_tab = BottomTab::Table;
        app.table_kind = TableKind::ResultSoilSpring;
        if let Some(t) =
            crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Model)
        {
            app.nx_tab = t;
        }
        if scenario == "soil_cloud" {
            app.left_panel_collapsed = true;
            app.inspector_collapsed = true;
            app.selected.clear();
        } else {
            app.selected.clear();
            for &mid in &pile_members {
                app.selected.add_member(mid);
            }
            app.open_boundary_tool(BoundaryTool::SoilSpring);
        }
        app.camera.set_view(viewport_poc::camera::StandardView::Iso);
        app.fit_view_tight(1.6);
        return;
    }
    if scenario == "surface" || scenario == "surface_cloud" {
        // B1a screenshot: eccentric raft (4×2 plates) on
        // compression-only face springs — the x=0 edge lifts, soil
        // pressure cloud (vertical legend) + dialog + result table.
        use viewport_poc::edit_model::{EditModel, NodalLoadSpec, SupportSpec};
        let mut m = EditModel::new();
        let mut n = Vec::new();
        for i in 0..=4 {
            for j in 0..=2 {
                n.push(m.add_node(i as f64, j as f64, 0.0).unwrap());
            }
        }
        let at = |i: usize, j: usize| n[i * 3 + j];
        let mut plates = Vec::new();
        for i in 0..4 {
            for j in 0..2 {
                plates.push(
                    m.add_plate(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)])
                        .unwrap(),
                );
            }
        }
        m.edit_plates(|d| {
            for p in &mut d.plates {
                p.thickness = 0.5;
            }
        })
        .unwrap();
        let in_plane = SupportSpec::custom([Some(0.0), Some(0.0), None, None, None, Some(0.0)]);
        for &id in &n {
            m.set_support(id, in_plane).unwrap();
        }
        m.edit_boundary(|b| {
            let id = b.alloc_surface_spring_id();
            b.surface_springs.push(SurfaceSpringDef {
                id,
                name: "Raft".into(),
                plates: plates.clone(),
                ks: 2.0e7,
                ..Default::default()
            });
        })
        .unwrap();
        // Eccentric vertical load: heavy at x=4, light at x=3.
        for j in 0..=2 {
            m.set_nodal_load(
                at(4, j),
                NodalLoadSpec {
                    fz: -400e3,
                    ..Default::default()
                },
            )
            .unwrap();
            m.set_nodal_load(
                at(3, j),
                NodalLoadSpec {
                    fz: -100e3,
                    ..Default::default()
                },
            )
            .unwrap();
        }
        app.project.load_model("B1a surface spring demo".into(), m);
        app.history.clear();
        app.rebuild_scene();
        app.run_solve();
        app.results_view.soil_cloud = true;
        app.refresh_soil();
        app.bottom_dock_collapsed = false;
        app.bottom_tab = BottomTab::Table;
        app.table_kind = TableKind::ResultSoilPressure;
        if let Some(t) =
            crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Model)
        {
            app.nx_tab = t;
        }
        if scenario == "surface_cloud" {
            app.left_panel_collapsed = true;
            app.inspector_collapsed = true;
            app.selected.clear();
        } else {
            app.selected.clear();
            for &pid in &plates {
                app.selected
                    .add_plate(viewport_poc::selection::PlateId(pid));
            }
            app.open_boundary_tool(BoundaryTool::SurfaceSpring);
        }
        app.camera.set_view(viewport_poc::camera::StandardView::Iso);
        app.fit_view_tight(1.6);
        return;
    }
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
        apply_draft(&mut b, &d, &[1, 2], &[], &[], true);
        apply_draft(&mut b, &d, &[2], &[], &[], true);
        assert_eq!(b.point_springs.len(), 2, "re-assign replaces");
        apply_draft(&mut b, &d, &[1], &[], &[], false);
        assert_eq!(b.point_springs.len(), 1);
        d.tool = BoundaryTool::RigidLink;
        apply_draft(&mut b, &d, &[5, 6, 7], &[], &[], true);
        assert_eq!(b.rigid_links[0].slaves, vec![6, 7]);
        d.tool = BoundaryTool::ElasticLink;
        apply_draft(&mut b, &d, &[1, 2], &[], &[], true);
        apply_draft(&mut b, &d, &[3, 4], &[], &[], true);
        assert_eq!(
            b.elastic_links.iter().map(|l| l.id).collect::<Vec<_>>(),
            vec![1, 2]
        );
        d.tool = BoundaryTool::EndOffset;
        apply_draft(&mut b, &d, &[], &[9], &[], true);
        assert_eq!(b.end_offsets.len(), 1);
        for t in BoundaryTool::ALL {
            assert!(!t.label().is_empty());
        }
    }

    #[test]
    fn surface_spring_draft() {
        // B1a: apply assigns plates to one definition (+ control),
        // re-apply reassigns, delete removes, no-plate apply is
        // control-only.
        let mut b = BoundaryData::default();
        let mut d = BoundaryDraft::new(BoundaryTool::SurfaceSpring);
        d.kind = SpringKind::CompressionOnly;
        d.ss_ks = 3.0e7;
        d.ss_control.max_iterations = 7;
        apply_draft(&mut b, &d, &[], &[], &[10, 11], true);
        assert_eq!(b.surface_springs.len(), 1);
        assert_eq!(b.surface_springs[0].plates, vec![10, 11]);
        assert_eq!(b.surface_springs[0].ks, 3.0e7);
        assert_eq!(b.surface_spring_control.max_iterations, 7);
        // Reassign plate 11 to a new definition.
        apply_draft(&mut b, &d, &[], &[], &[11], true);
        assert_eq!(b.surface_springs.len(), 2);
        assert_eq!(b.surface_springs[0].plates, vec![10]);
        // Control-only apply keeps definitions.
        d.ss_control.enabled = false;
        apply_draft(&mut b, &d, &[], &[], &[], true);
        assert_eq!(b.surface_springs.len(), 2);
        assert!(!b.surface_spring_control.enabled);
        // Delete removes plates and empty definitions.
        apply_draft(&mut b, &d, &[], &[], &[10, 11], false);
        assert!(b.surface_springs.is_empty());
    }

    #[test]
    fn soil_spring_draft() {
        // B1b: apply assigns pile elements to one definition,
        // re-apply reassigns, delete removes.
        let mut b = BoundaryData::default();
        let mut d = BoundaryDraft::new(BoundaryTool::SoilSpring);
        d.so_m = 2.0e7;
        d.so_b0_x = 1.2;
        d.so_b0_y = 0.8;
        d.so_ground_z = -0.5;
        apply_draft(&mut b, &d, &[], &[10, 11], &[], true);
        assert_eq!(b.soil_springs.len(), 1);
        assert_eq!(b.soil_springs[0].members, vec![10, 11]);
        assert_eq!(b.soil_springs[0].m, 2.0e7);
        assert_eq!(b.soil_springs[0].ground_z, -0.5);
        assert_eq!(b.soil_springs[0].kind, SpringKind::Linear);
        apply_draft(&mut b, &d, &[], &[11], &[], true);
        assert_eq!(b.soil_springs.len(), 2);
        assert_eq!(b.soil_springs[0].members, vec![10]);
        apply_draft(&mut b, &d, &[], &[10, 11], &[], false);
        assert!(b.soil_springs.is_empty());
    }
}
