//! Civil NX roadmap phase P5: the **Load** tab — Temperature loads
//! (System / Element / Gradient / Beam Section), trapezoidal & partial
//! Element Beam Loads, per-load-case Specified Displacements of Supports,
//! Nodal Masses (stored for P6) and the Load Combination type
//! (Add / Envelope / ABS / SRSS, combinations of combinations), plus their
//! tables and the combination result tables.
//!
//! Every change goes through [`ViewportApp::commit_prop`] (one undo step,
//! saved with the project); validation lives in `EditModel::set_loads`.

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{EditModel, LoadCaseId};
use viewport_poc::loads::{
    BeamSectionTemperature, ComboExt, ComboKind, ElementTemperature, LoadDir, LoadsData, NodalMass,
    SpecifiedDisplacement, SystemTemperature, TemperatureGradient, TrapezoidLoad,
};
use viewport_poc::units::Quantity;

use super::super::theme;
use super::p2::fmt_num;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Load-tab tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadTool {
    SystemTemp,
    ElementTemp,
    Gradient,
    SectionTemp,
    Trapezoid,
    Settlement,
    NodalMass,
    ComboType,
}

impl LoadTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [LoadTool; 8] = [
        LoadTool::SystemTemp,
        LoadTool::ElementTemp,
        LoadTool::Gradient,
        LoadTool::SectionTemp,
        LoadTool::Trapezoid,
        LoadTool::Settlement,
        LoadTool::NodalMass,
        LoadTool::ComboType,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            LoadTool::SystemTemp => "System Temperature",
            LoadTool::ElementTemp => "Element Temperatures",
            LoadTool::Gradient => "Temperature Gradient",
            LoadTool::SectionTemp => "Beam Section Temperatures",
            LoadTool::Trapezoid => "Element Beam Loads (Trapezoidal)",
            LoadTool::Settlement => "Specified Displacements (Load Case)",
            LoadTool::NodalMass => "Nodal Masses",
            LoadTool::ComboType => "Load Combination Type",
        }
    }
}

/// Dialog draft (one window; the tool decides which fields show).
#[derive(Debug, Clone)]
pub struct LoadDraft {
    pub tool: LoadTool,
    pub t0: f64,
    pub t1: f64,
    pub dt: f64,
    pub dt_y: f64,
    pub h_y: f64,
    pub dt_z: f64,
    pub h_z: f64,
    pub sec_dir: u8,
    pub sec_h: f64,
    pub t_top: f64,
    pub t_bottom: f64,
    pub dir: LoadDir,
    pub xi: [f64; 2],
    pub q: [f64; 2],
    pub disp: [Option<f64>; 6],
    pub mass: [f64; 6],
    pub combo: Option<LoadCaseId>,
    pub kind: ComboKind,
    pub sub: Vec<(u32, f64)>,
    /// P7: RS / moving-load combination terms.
    pub dyn_terms: Vec<viewport_poc::moving::DynTerm>,
}

impl LoadDraft {
    pub fn new(tool: LoadTool) -> Self {
        LoadDraft {
            tool,
            t0: 15.0,
            t1: 40.0,
            dt: 20.0,
            dt_y: 10.0,
            h_y: 0.5,
            dt_z: 0.0,
            h_z: 0.3,
            sec_dir: 1,
            sec_h: 0.5,
            t_top: 25.0,
            t_bottom: 5.0,
            dir: LoadDir::GlobalY,
            xi: [0.2, 0.8],
            q: [-10.0e3, -20.0e3],
            disp: [None, Some(-0.01), None, None, None, None],
            mass: [1000.0, 1000.0, 1000.0, 0.0, 0.0, 0.0],
            combo: None,
            kind: ComboKind::EnvelopeMax,
            sub: Vec::new(),
            dyn_terms: Vec::new(),
        }
    }
}

#[derive(Default)]
pub struct P5State {
    pub draft: Option<LoadDraft>,
}

impl ViewportApp {
    pub(crate) fn open_load_tool(&mut self, tool: LoadTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let mut d = LoadDraft::new(tool);
        if tool == LoadTool::ComboType {
            d.combo = self
                .editing_combination
                .or_else(|| model.combinations().first().map(|c| c.id));
            if let Some(c) = d.combo {
                load_combo_into(model, c, &mut d);
            }
        }
        self.p5.draft = Some(d);
    }
}

fn load_combo_into(model: &EditModel, c: LoadCaseId, d: &mut LoadDraft) {
    let ext = model.loads().combo(c.0);
    d.kind = ext.map(|e| e.kind).unwrap_or_default();
    d.sub = ext.map(|e| e.sub.clone()).unwrap_or_default();
    d.dyn_terms = ext.map(|e| e.dyn_terms.clone()).unwrap_or_default();
}

const DOF: [&str; 6] = ["Dx", "Dy", "Dz", "Rx", "Ry", "Rz"];

fn num_field(
    ui: &mut egui::Ui,
    u: &viewport_poc::units::UnitSystem,
    q: Quantity,
    v: &mut f64,
    speed: f64,
) {
    let mut shown = u.to_display(q, *v);
    if ui
        .add(egui::DragValue::new(&mut shown).speed(speed))
        .changed()
    {
        *v = u.from_display(q, shown);
    }
}

/// Load dialog window.
pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p5.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let u = app.display_units();
    let case = model.active_case();
    let case_name = model
        .load_case(case)
        .map(|c| c.name.clone())
        .unwrap_or_default();
    let combos: Vec<(LoadCaseId, String)> = model
        .combinations()
        .iter()
        .map(|c| (c.id, c.name.clone()))
        .collect();
    let (nodes, members) = (
        app.selected.nodes().to_vec(),
        app.selected.members().to_vec(),
    );
    let mut open = true;
    let (mut apply, mut remove, mut close) = (false, false, false);
    let mut reload_combo = None;
    // P7: RS and moving-load cases usable as combination terms.
    let dyn_cases: Vec<(viewport_poc::moving::DynSource, u32, String)> = model
        .analysis_control()
        .rs_cases
        .iter()
        .map(|r| {
            (
                viewport_poc::moving::DynSource::Rs,
                r.id,
                trf!("RS: {}", "反应谱：{}", r.name),
            )
        })
        .chain(model.moving().cases.iter().map(|c| {
            (
                viewport_poc::moving::DynSource::Moving,
                c.id,
                trf!("MV: {}", "MV：{}", c.name),
            )
        }))
        .collect();
    egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique("nx_p5_load"))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(320.0, 140.0))
        .dockable(ctx, egui::Id::unique("nx_p5_load"), trs(d.tool.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            let target = match d.tool {
                LoadTool::SystemTemp => trf!("Load case: {case_name} (all elements)", "荷载工况：{case_name}（全部单元）"),
                LoadTool::ComboType => "Load combination".to_string(),
                LoadTool::NodalMass => trf!("{} selected node(s) (all cases)", "已选 {} 个节点（全部工况）", nodes.len()),
                LoadTool::Settlement => trf!("{} selected node(s) \u{00b7} load case {case_name}", "已选 {} 个节点 · 荷载工况 {case_name}", nodes.len()),
                _ => trf!("{} selected element(s) \u{00b7} load case {case_name}", "已选 {} 个单元 · 荷载工况 {case_name}", members.len()),
            };
            ui.label(theme::small(target).color(ui.visuals().weak_text_color()));
            ui.separator();
            match d.tool {
                LoadTool::SystemTemp => {
                    egui::Grid::new("p5_sys").num_columns(2).show(ui, |ui| {
                        ui.label(tr("Initial temperature (°C)"));
                        ui.add(egui::DragValue::new(&mut d.t0).speed(0.5));
                        ui.end_row();
                        ui.label(tr("Final temperature (°C)"));
                        ui.add(egui::DragValue::new(&mut d.t1).speed(0.5));
                        ui.end_row();
                    });
                    ui.label(theme::small(tr("ΔT = final − initial acts on every element (α from its material).")));
                }
                LoadTool::ElementTemp => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Temperature change ΔT (K)"));
                        ui.add(egui::DragValue::new(&mut d.dt).speed(0.5));
                    });
                    ui.label(theme::small(tr("Uniform over the section: free strain α·ΔT.")));
                }
                LoadTool::Gradient => {
                    egui::Grid::new("p5_grad").num_columns(3).show(ui, |ui| {
                        ui.label("ΔT y = T(+y) − T(−y) (K)");
                        ui.add(egui::DragValue::new(&mut d.dt_y).speed(0.5));
                        ui.end_row();
                        ui.label(trs(u.header(tr("Depth hy"), Quantity::Length)));
                        num_field(ui, &u, Quantity::Length, &mut d.h_y, 0.01);
                        ui.end_row();
                        ui.label("ΔT z = T(+z) − T(−z) (K)");
                        ui.add(egui::DragValue::new(&mut d.dt_z).speed(0.5));
                        ui.end_row();
                        ui.label(trs(u.header(tr("Depth hz"), Quantity::Length)));
                        num_field(ui, &u, Quantity::Length, &mut d.h_z, 0.01);
                        ui.end_row();
                    });
                    ui.label(theme::small(tr("Linear gradient: free curvature α·ΔT/h (local axes).")));
                }
                LoadTool::SectionTemp => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Direction"));
                        ui.radio_value(&mut d.sec_dir, 1, tr("Local y"));
                        ui.radio_value(&mut d.sec_dir, 2, tr("Local z"));
                    });
                    egui::Grid::new("p5_sec").num_columns(2).show(ui, |ui| {
                        ui.label(trs(u.header(tr("Section depth h"), Quantity::Length)));
                        num_field(ui, &u, Quantity::Length, &mut d.sec_h, 0.01);
                        ui.end_row();
                        ui.label(tr("T at + face (K)"));
                        ui.add(egui::DragValue::new(&mut d.t_top).speed(0.5));
                        ui.end_row();
                        ui.label(tr("T at − face (K)"));
                        ui.add(egui::DragValue::new(&mut d.t_bottom).speed(0.5));
                        ui.end_row();
                    });
                    ui.label(
                        theme::small(tr("Partial: linear profile only (uniform + gradient); no multi-point / self-equilibrating part."))
                            .color(ui.visuals().warn_fg_color),
                    );
                }
                LoadTool::Trapezoid => {
                    egui::ComboBox::from_label(tr("Direction"))
                        .selected_text(trs(d.dir.label()))
                        .show_ui(ui, |ui| {
                            for k in LoadDir::ALL {
                                ui.selectable_value(&mut d.dir, k, trs(k.label()));
                            }
                        });
                    egui::Grid::new("p5_trap").num_columns(3).show(ui, |ui| {
                        for (i, n) in ["x1 / L, w1", "x2 / L, w2"].iter().enumerate() {
                            ui.label(trs(*n));
                            ui.add(egui::DragValue::new(&mut d.xi[i]).speed(0.01).range(0.0..=1.0));
                            num_field(ui, &u, Quantity::ForcePerLength, &mut d.q[i], 10.0);
                            ui.end_row();
                        }
                    });
                    ui.label(theme::small(trf!(
                        "Relative distances; w in {} per member length (no projection).", "相对距离；w 单位为 {}，按构件长度（不投影）。",
                        u.label(Quantity::ForcePerLength)
                    )));
                }
                LoadTool::Settlement => {
                    egui::Grid::new("p5_disp").num_columns(3).show(ui, |ui| {
                        for a in 0..6 {
                            let mut on = d.disp[a].is_some();
                            ui.checkbox(&mut on, trs(DOF[a]));
                            let q = if a < 3 { Quantity::Length } else { Quantity::Rotation };
                            let mut v = d.disp[a].unwrap_or(0.0);
                            ui.add_enabled_ui(on, |ui| num_field(ui, &u, q, &mut v, 0.1));
                            ui.label(theme::small(u.label(q)));
                            d.disp[a] = on.then_some(v);
                            ui.end_row();
                        }
                    });
                    ui.label(theme::small(tr("Only in the active load case; each DOF must be restrained by a support.")));
                }
                LoadTool::NodalMass => {
                    egui::Grid::new("p5_mass").num_columns(2).show(ui, |ui| {
                        for (a, n) in ["mX (kg)", "mY (kg)", "mZ (kg)", "rmX (kg·m²)", "rmY (kg·m²)", "rmZ (kg·m²)"].iter().enumerate() {
                            ui.label(trs(*n));
                            ui.add(egui::DragValue::new(&mut d.mass[a]).speed(10.0).range(0.0..=f64::MAX));
                            ui.end_row();
                        }
                    });
                    ui.label(
                        theme::small(tr("Used by the eigenvalue / response-spectrum analysis (P6); not by the static solver."))
                            .color(ui.visuals().warn_fg_color),
                    );
                }
                LoadTool::ComboType => {
                    let sel = d.combo.and_then(|c| combos.iter().find(|x| x.0 == c)).map(|x| x.1.clone());
                    egui::ComboBox::from_label(tr("Combination"))
                        .selected_text(trs(sel.unwrap_or_else(|| "(none)".into())))
                        .show_ui(ui, |ui| {
                            for (id, n) in &combos {
                                if ui.selectable_label(d.combo == Some(*id), trs(n)).clicked() {
                                    d.combo = Some(*id);
                                    reload_combo = Some(*id);
                                }
                            }
                        });
                    egui::ComboBox::from_label(tr("Type"))
                        .selected_text(trs(d.kind.label()))
                        .show_ui(ui, |ui| {
                            for k in ComboKind::ALL {
                                ui.selectable_value(&mut d.kind, k, trs(k.label()));
                            }
                        });
                    ui.strong(tr("Combination terms (listed earlier only)"));
                    let pos = d.combo.and_then(|c| combos.iter().position(|x| x.0 == c)).unwrap_or(0);
                    let earlier: Vec<(LoadCaseId, String)> = combos.iter().take(pos).cloned().collect();
                    let mut rm = None;
                    for (i, (cid, f)) in d.sub.iter_mut().enumerate() {
                        ui.horizontal_wrapped(|ui| {
                            let name = earlier.iter().find(|x| x.0 .0 == *cid).map(|x| x.1.clone()).unwrap_or(format!("#{cid}"));
                            egui::ComboBox::from_id_salt(("p5_sub", i)).selected_text(trs(name)).show_ui(ui, |ui| {
                                for (id, n) in &earlier {
                                    ui.selectable_value(cid, id.0, trs(n));
                                }
                            });
                            ui.add(egui::DragValue::new(f).speed(0.05));
                            if ui.button("\u{2716}").clicked() {
                                rm = Some(i);
                            }
                        });
                    }
                    if let Some(i) = rm {
                        d.sub.remove(i);
                    }
                    if ui.add_enabled(!earlier.is_empty(), egui::Button::new(tr("Add combination term"))).clicked() {
                        d.sub.push((earlier[0].0 .0, 1.0));
                    }
                    ui.strong(tr("RS / moving-load terms"));
                    let mut rm = None;
                    for (i, t) in d.dyn_terms.iter_mut().enumerate() {
                        ui.horizontal_wrapped(|ui| {
                            let name = dyn_cases
                                .iter()
                                .find(|x| x.0 == t.source && x.1 == t.id)
                                .map(|x| x.2.clone())
                                .unwrap_or(format!("{} #{}", t.source.label(), t.id));
                            egui::ComboBox::from_id_salt(("p5_dyn", i)).selected_text(trs(name)).show_ui(ui, |ui| {
                                for (src, id, n) in &dyn_cases {
                                    if ui.selectable_label(t.source == *src && t.id == *id, trs(n)).clicked() {
                                        t.source = *src;
                                        t.id = *id;
                                    }
                                }
                            });
                            ui.add(egui::DragValue::new(&mut t.factor).speed(0.05));
                            if ui.button("\u{2716}").clicked() {
                                rm = Some(i);
                            }
                        });
                    }
                    if let Some(i) = rm {
                        d.dyn_terms.remove(i);
                    }
                    if ui.add_enabled(!dyn_cases.is_empty(), egui::Button::new(tr("Add RS / moving term"))).clicked() {
                        let (source, id, _) = dyn_cases[0].clone();
                        d.dyn_terms.push(viewport_poc::moving::DynTerm { source, id, factor: 1.0 });
                    }
                    ui.label(theme::small(
                        tr("RS terms enter as \u{b1}|R| and moving-load terms as [min, max]: the combination then has a max and a min result."),
                    ));
                    ui.label(theme::small(
                        tr("Load-case terms are edited in the Load panel. Envelopes are component-wise (not concurrent)."),
                    ));
                }
            }
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                let ok = match d.tool {
                    LoadTool::SystemTemp => true,
                    LoadTool::ComboType => d.combo.is_some(),
                    LoadTool::Settlement | LoadTool::NodalMass => !nodes.is_empty(),
                    _ => !members.is_empty(),
                };
                apply = ui.add_enabled(ok, egui::Button::new(tr("Apply"))).clicked();
                remove = ui.add_enabled(ok, egui::Button::new(tr("Delete"))).clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
    if let (Some(c), Some(model)) = (reload_combo, app.project.model.as_ref()) {
        load_combo_into(model, c, &mut d);
    }
    if apply || remove {
        let label = format!(
            "{} {}",
            if apply { "Assign" } else { "Delete" },
            d.tool.label()
        );
        let dd = d.clone();
        let ns: Vec<u32> = nodes.iter().map(|n| n.0).collect();
        let ms: Vec<u32> = members.iter().map(|m| m.0).collect();
        app.commit_prop(label, move |m| {
            m.edit_loads(|l| apply_draft(l, &dd, case.0, &ns, &ms, apply))
        });
    }
    app.p5.draft = (open && !close).then_some(d);
}

/// Apply (or delete) the draft.  Pure, unit-tested.
pub(crate) fn apply_draft(
    l: &mut LoadsData,
    d: &LoadDraft,
    case: u32,
    nodes: &[u32],
    members: &[u32],
    add: bool,
) {
    let on_sel = |m: u32| members.contains(&m);
    match d.tool {
        LoadTool::SystemTemp => {
            l.system_temps.retain(|t| t.case != case);
            if add {
                l.system_temps.push(SystemTemperature {
                    case,
                    initial: d.t0,
                    final_t: d.t1,
                });
            }
        }
        LoadTool::ElementTemp => {
            l.element_temps
                .retain(|t| !(t.case == case && on_sel(t.member)));
            if add {
                l.element_temps
                    .extend(members.iter().map(|&m| ElementTemperature {
                        case,
                        member: m,
                        dt: d.dt,
                    }));
            }
        }
        LoadTool::Gradient => {
            l.gradients
                .retain(|t| !(t.case == case && on_sel(t.member)));
            if add {
                l.gradients
                    .extend(members.iter().map(|&m| TemperatureGradient {
                        case,
                        member: m,
                        dt_y: d.dt_y,
                        h_y: d.h_y,
                        dt_z: d.dt_z,
                        h_z: d.h_z,
                    }));
            }
        }
        LoadTool::SectionTemp => {
            l.section_temps
                .retain(|t| !(t.case == case && on_sel(t.member)));
            if add {
                l.section_temps
                    .extend(members.iter().map(|&m| BeamSectionTemperature {
                        case,
                        member: m,
                        dir: d.sec_dir,
                        h: d.sec_h,
                        t_top: d.t_top,
                        t_bottom: d.t_bottom,
                    }));
            }
        }
        LoadTool::Trapezoid => {
            // Trapezoidal loads accumulate (Civil NX "Add"); Delete removes
            // every trapezoidal load of the selection in this case.
            if add {
                l.trapezoids.extend(members.iter().map(|&m| TrapezoidLoad {
                    case,
                    member: m,
                    dir: d.dir,
                    xi1: d.xi[0],
                    xi2: d.xi[1],
                    q1: d.q[0],
                    q2: d.q[1],
                }));
            } else {
                l.trapezoids
                    .retain(|t| !(t.case == case && on_sel(t.member)));
            }
        }
        LoadTool::Settlement => {
            l.settlements
                .retain(|s| !(s.case == case && nodes.contains(&s.node)));
            if add {
                l.settlements
                    .extend(nodes.iter().map(|&n| SpecifiedDisplacement {
                        case,
                        node: n,
                        disp: d.disp,
                    }));
            }
        }
        LoadTool::NodalMass => {
            l.masses.retain(|s| !nodes.contains(&s.node));
            if add {
                l.masses
                    .extend(nodes.iter().map(|&n| NodalMass { node: n, m: d.mass }));
            }
        }
        LoadTool::ComboType => {
            let Some(c) = d.combo else {
                return;
            };
            l.combos.retain(|e| e.combo != c.0);
            if add && (d.kind != ComboKind::Add || !d.sub.is_empty() || !d.dyn_terms.is_empty()) {
                l.combos.push(ComboExt {
                    combo: c.0,
                    kind: d.kind,
                    sub: d.sub.clone(),
                    dyn_terms: d.dyn_terms.clone(),
                });
            }
        }
    }
}

/// Header + rows of the P5 model tables.
pub(crate) fn load_rows(
    model: &EditModel,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let l = model.loads();
    let u = model.settings().units;
    let s = |t: &str| t.to_string();
    let cn = |c: u32| {
        model
            .load_case(LoadCaseId(c))
            .map(|x| x.name.clone())
            .unwrap_or(format!("#{c}"))
    };
    let len = |v: f64| fmt_num(u.to_display(Quantity::Length, v));
    match kind {
        T::SystemTemp => (
            [
                s("Load Case"),
                s("Initial (°C)"),
                s("Final (°C)"),
                s("ΔT (K)"),
            ]
            .to_vec(),
            l.system_temps
                .iter()
                .map(|t| {
                    vec![
                        cn(t.case),
                        fmt_num(t.initial),
                        fmt_num(t.final_t),
                        fmt_num(t.final_t - t.initial),
                    ]
                })
                .collect(),
        ),
        T::ElementTemp => (
            [s("Element"), s("Load Case"), s("ΔT (K)"), s("α (1/K)")].to_vec(),
            l.element_temps
                .iter()
                .map(|t| {
                    let a = model
                        .member(viewport_poc::edit_model::MemberId(t.member))
                        .map(|m| model.member_alpha(m))
                        .unwrap_or(0.0);
                    vec![t.member.to_string(), cn(t.case), fmt_num(t.dt), fmt_num(a)]
                })
                .collect(),
        ),
        T::Gradient => (
            vec![
                s("Element"),
                s("Load Case"),
                s("ΔTy (K)"),
                u.header(tr("hy"), Quantity::Length),
                s("ΔTz (K)"),
                u.header(tr("hz"), Quantity::Length),
            ],
            l.gradients
                .iter()
                .map(|g| {
                    vec![
                        g.member.to_string(),
                        cn(g.case),
                        fmt_num(g.dt_y),
                        len(g.h_y),
                        fmt_num(g.dt_z),
                        len(g.h_z),
                    ]
                })
                .collect(),
        ),
        T::SectionTemp => (
            vec![
                s("Element"),
                s("Load Case"),
                s("Dir"),
                u.header("h", Quantity::Length),
                s("T+ (K)"),
                s("T− (K)"),
            ],
            l.section_temps
                .iter()
                .map(|t| {
                    vec![
                        t.member.to_string(),
                        cn(t.case),
                        s(if t.dir == 1 { "y" } else { "z" }),
                        len(t.h),
                        fmt_num(t.t_top),
                        fmt_num(t.t_bottom),
                    ]
                })
                .collect(),
        ),
        T::Trapezoid => (
            vec![
                s("Element"),
                s("Load Case"),
                s("Direction"),
                s("x1/L"),
                s("x2/L"),
                u.header("w1", Quantity::ForcePerLength),
                u.header("w2", Quantity::ForcePerLength),
            ],
            l.trapezoids
                .iter()
                .map(|t| {
                    vec![
                        t.member.to_string(),
                        cn(t.case),
                        s(t.dir.label()),
                        fmt_num(t.xi1),
                        fmt_num(t.xi2),
                        fmt_num(u.to_display(Quantity::ForcePerLength, t.q1)),
                        fmt_num(u.to_display(Quantity::ForcePerLength, t.q2)),
                    ]
                })
                .collect(),
        ),
        T::Settlement => {
            let mut rows: Vec<Vec<String>> = l
                .settlements
                .iter()
                .map(|d| {
                    let mut r = vec![d.node.to_string(), cn(d.case)];
                    r.extend(d.disp.iter().enumerate().map(|(a, v)| match v {
                        None => s("-"),
                        Some(x) => fmt_num(if a < 3 {
                            u.to_display(Quantity::Length, *x)
                        } else {
                            *x
                        }),
                    }));
                    r
                })
                .collect();
            // Legacy (P4) support values act in every case.
            for (n, spec) in model.supports() {
                let d = spec.dofs();
                if d.iter().flatten().any(|v| *v != 0.0) {
                    let mut r = vec![n.0.to_string(), s("(all cases)")];
                    r.extend(d.iter().enumerate().map(|(a, v)| match v {
                        Some(x) if *x != 0.0 => fmt_num(if a < 3 {
                            u.to_display(Quantity::Length, *x)
                        } else {
                            *x
                        }),
                        _ => s("-"),
                    }));
                    rows.push(r);
                }
            }
            let mut h = vec![s("Node"), s("Load Case")];
            h.extend((0..6).map(|a| {
                if a < 3 {
                    u.header(DOF[a], Quantity::Length)
                } else {
                    trf!("{} (rad)", "{}（rad）", DOF[a])
                }
            }));
            (h, rows)
        }
        T::NodalMass => (
            ["Node", "mX (kg)", "mY", "mZ", "rmX (kg·m²)", "rmY", "rmZ"]
                .map(s)
                .to_vec(),
            l.masses
                .iter()
                .map(|m| {
                    let mut r = vec![m.node.to_string()];
                    r.extend(m.m.iter().map(|v| fmt_num(*v)));
                    r
                })
                .collect(),
        ),
        _ => (Vec::new(), Vec::new()),
    }
}

/// Result tables: reactions / beam end forces of every solved case and
/// combination (Civil NX *Reaction / Beam Force Result Table*).  The
/// third value is the unrounded raw values behind the cells (quick-
/// wins round, display units) for the reaction / beam-force tables;
/// the delegated result tables supply none yet (labelled fallback).
pub(crate) fn result_rows(
    app: &ViewportApp,
    kind: super::panes::TableKind,
) -> (
    Vec<String>,
    Vec<Vec<String>>,
    Option<viewport_poc::table_view::RawRows>,
) {
    use super::panes::TableKind as T;
    let s = |t: &str| t.to_string();
    if matches!(
        kind,
        T::PscFlexure
            | T::PscShear
            | T::PscCrack
            | T::PscStress
            | T::PscConstruction
            | T::PscCrackWidth
            | T::PscDeflection
            | T::PscAxial
    ) {
        let (h, r) = super::p9::result_rows(app, kind);
        return (h, r, None);
    }
    if kind == T::SteelResult {
        let (h, r) = super::steel::result_rows(app);
        return (h, r, None);
    }
    if kind == T::ConcreteResult {
        let (h, r) = super::concrete::result_rows(app);
        return (h, r, None);
    }
    if kind == T::SteelIntlResult {
        let (h, r) = super::steel_intl::result_rows(app);
        return (h, r, None);
    }
    if kind == T::TimberResult {
        let (h, r) = super::timber::result_rows(app);
        return (h, r, None);
    }
    if kind == T::SeismicResult {
        let (h, r) = super::seismic::result_rows(app);
        return (h, r, None);
    }
    if kind == T::CompositeResult {
        let (h, r) = super::composite::result_rows(app);
        return (h, r, None);
    }
    if kind == T::ConnectionResult {
        let (h, r) = super::connections::result_rows(app);
        return (h, r, None);
    }
    if kind == T::SrcResult {
        let (h, r) = super::building::src_result_rows(app);
        return (h, r, None);
    }
    if kind == T::PlateRcResult {
        let (h, r) = super::building::plate_result_rows(app);
        return (h, r, None);
    }
    if kind == T::PunchingResult {
        let (h, r) = super::building::punching_rows(app);
        return (h, r, None);
    }
    if kind == T::BridgeResult {
        let (h, r) = super::bridgedesign::result_rows(app);
        return (h, r, None);
    }
    let (Some(model), Some(an)) = (app.project.model.as_ref(), app.project.analysis.as_ref())
    else {
        return (
            vec![s("(no analysis result — run the analysis)")],
            Vec::new(),
            None,
        );
    };
    let u = model.settings().units;
    let f = |v: f64| fmt_num(u.to_display(Quantity::Force, v));
    let mo = |v: f64| fmt_num(u.to_display(Quantity::Moment, v));
    // PP2a: each set also carries its typed combination identity
    // (envelope combinations only) for the governing columns.
    type Set<'a> = (
        String,
        String,
        &'a structural_analysis::FrameAnalysisResult3D,
        Option<(u32, viewport_poc::envelope::EnvelopeSide)>,
    );
    let mut sets: Vec<Set> = an
        .cases
        .iter()
        .map(|c| (c.name.clone(), s("ST"), &c.result, None))
        .collect();
    for c in &an.combinations {
        let kind = model.loads().combo_kind(c.combination.0);
        let gov = |side| kind.is_envelope().then_some((c.combination.0, side));
        match &c.min {
            Some(mn) => {
                sets.push((
                    c.name.clone(),
                    trf!("{} max", "{} 最大", viewport_poc::i18n::trs(kind.label())),
                    &c.result,
                    gov(viewport_poc::envelope::EnvelopeSide::Max),
                ));
                sets.push((
                    c.name.clone(),
                    trf!("{} min", "{} 最小", viewport_poc::i18n::trs(kind.label())),
                    mn,
                    gov(viewport_poc::envelope::EnvelopeSide::Min),
                ));
            }
            None => sets.push((
                c.name.clone(),
                s(kind.label()),
                &c.result,
                gov(viewport_poc::envelope::EnvelopeSide::Max),
            )),
        }
    }
    // P6: response-spectrum load cases (absolute values).
    for r in &an.dynamics.spectrum {
        sets.push((r.name.clone(), s("RS"), &r.result, None));
    }
    // P7: moving-load envelopes (component-wise max / min).
    if let Some(mv) = &an.moving {
        for c in &mv.cases {
            sets.push((c.name.clone(), s("MV max"), &c.max, None));
            sets.push((c.name.clone(), s("MV min"), &c.min, None));
        }
    }
    // P8: final-stage CS cases and the displayed stage step.
    if let Some(st) = &an.stages {
        for (n, r) in &st.cs_cases {
            sets.push((n.clone(), s("CS"), r, None));
        }
    }
    if let Some((id, r)) = &an.stage_display {
        let label = an
            .stages
            .as_ref()
            .and_then(|st| st.step_label(*id as usize))
            .unwrap_or_default();
        sets.push((label, s("CS step"), r, None));
    }
    // PP2a governing cell for one component of an envelope set.
    let gov_cell = |set_gov: &Option<(u32, viewport_poc::envelope::EnvelopeSide)>,
                    c: viewport_poc::envelope::ResultComponent|
     -> String {
        match set_gov {
            Some((id, side)) => {
                viewport_poc::envelope::governing_source(model, an, LoadCaseId(*id), c, *side)
                    .map(|g| super::results_view::governing_label(&g))
                    .unwrap_or_else(|| "-".into())
            }
            None => "-".into(),
        }
    };
    match kind {
        T::ResultEnvelope => {
            // PP2a cross-combination envelope: one component per row,
            // min / max with typed governing sources.
            use viewport_poc::envelope::{ResultComponent, cross_combination_envelope};
            let h = vec![
                s("Entity"),
                s("Component"),
                s("Min"),
                s("Governing (min)"),
                s("Max"),
                s("Governing (max)"),
            ];
            let mut rows = Vec::new();
            let push = |entity: String,
                        comp: &str,
                        qq: Quantity,
                        c: ResultComponent,
                        rows: &mut Vec<Vec<String>>| {
                if let Some((lo, hi)) = cross_combination_envelope(an, c) {
                    let v = |x: f64| fmt_num(u.to_display(qq, x));
                    rows.push(vec![
                        entity,
                        s(comp),
                        v(lo.factored_value),
                        super::results_view::governing_label(&lo),
                        v(hi.factored_value),
                        super::results_view::governing_label(&hi),
                    ]);
                }
            };
            const D: [&str; 6] = ["DX", "DY", "DZ", "RX", "RY", "RZ"];
            const R: [&str; 6] = ["FX", "FY", "FZ", "MX", "MY", "MZ"];
            for (ni, node) in model.nodes().iter().enumerate() {
                for (a, name) in D.iter().enumerate() {
                    push(
                        trf!("Node {}", "节点 {}", node.id.0),
                        name,
                        if a < 3 {
                            Quantity::Length
                        } else {
                            Quantity::Rotation
                        },
                        ResultComponent::Displacement { node: ni, dof: a },
                        &mut rows,
                    );
                    push(
                        trf!("Node {}", "节点 {}", node.id.0),
                        R[a],
                        if a < 3 {
                            Quantity::Force
                        } else {
                            Quantity::Moment
                        },
                        ResultComponent::Reaction { node: ni, dof: a },
                        &mut rows,
                    );
                }
            }
            const F: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
            for (mi, m) in model.members().iter().enumerate() {
                for (part, off) in [("I", 0usize), ("J", 6usize)] {
                    for (a, name) in F.iter().enumerate() {
                        push(
                            trf!("Elem {}", "单元 {}", m.id.0),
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
                            &mut rows,
                        );
                    }
                }
            }
            (h, rows, None)
        }
        T::ResultReaction => {
            let mut h = vec![s("Node"), s("Load"), s("Type")];
            for (n, q) in [
                ("FX", 0),
                ("FY", 0),
                ("FZ", 0),
                ("MX", 1),
                ("MY", 1),
                ("MZ", 1),
            ] {
                h.push(u.header(
                    n,
                    if q == 0 {
                        Quantity::Force
                    } else {
                        Quantity::Moment
                    },
                ));
            }
            for n in ["FX", "FY", "FZ", "MX", "MY", "MZ"] {
                h.push(format!("Gov {n}"));
            }
            let mut rows = Vec::new();
            let mut raw = Vec::new();
            for (ni, node) in model.nodes().iter().enumerate() {
                if model.support(node.id).is_none() {
                    continue;
                }
                for (name, ty, r, set_gov) in &sets {
                    let mut row = vec![node.id.0.to_string(), name.clone(), ty.clone()];
                    let mut raw_row = vec![Some(node.id.0 as f64), None, None];
                    for a in 0..6 {
                        let v = r.reactions.get(6 * ni + a).copied().unwrap_or(0.0);
                        row.push(if a < 3 { f(v) } else { mo(v) });
                        raw_row.push(Some(u.to_display(
                            if a < 3 {
                                Quantity::Force
                            } else {
                                Quantity::Moment
                            },
                            v,
                        )));
                    }
                    for a in 0..6 {
                        row.push(gov_cell(
                            set_gov,
                            viewport_poc::envelope::ResultComponent::Reaction { node: ni, dof: a },
                        ));
                        raw_row.push(None);
                    }
                    rows.push(row);
                    raw.push(raw_row);
                }
            }
            (h, rows, Some(raw))
        }
        T::ResultBeamForce => {
            let mut h = vec![s("Elem"), s("Load"), s("Type"), s("Part")];
            for (n, q) in [
                ("Axial", 0),
                ("Shear-y", 0),
                ("Shear-z", 0),
                ("Torsion", 1),
                ("Moment-y", 1),
                ("Moment-z", 1),
            ] {
                h.push(u.header(
                    n,
                    if q == 0 {
                        Quantity::Force
                    } else {
                        Quantity::Moment
                    },
                ));
            }
            for n in [
                "Axial", "Shear-y", "Shear-z", "Torsion", "Moment-y", "Moment-z",
            ] {
                h.push(format!("Gov {n}"));
            }
            let mut rows = Vec::new();
            let mut raw = Vec::new();
            for (mi, m) in model.members().iter().enumerate() {
                for (name, ty, r, set_gov) in &sets {
                    let Some(e) = r.member_end_forces.get(mi) else {
                        continue;
                    };
                    for (part, off) in [("I", 0usize), ("J", 6usize)] {
                        let mut row = vec![m.id.0.to_string(), name.clone(), ty.clone(), s(part)];
                        let mut raw_row = vec![Some(m.id.0 as f64), None, None, None];
                        for a in 0..6 {
                            let v = e[off + a];
                            row.push(if a < 3 { f(v) } else { mo(v) });
                            raw_row.push(Some(u.to_display(
                                if a < 3 {
                                    Quantity::Force
                                } else {
                                    Quantity::Moment
                                },
                                v,
                            )));
                        }
                        for a in 0..6 {
                            row.push(gov_cell(
                                set_gov,
                                viewport_poc::envelope::ResultComponent::MemberEndForce {
                                    member: mi,
                                    index: off + a,
                                },
                            ));
                            raw_row.push(None);
                        }
                        rows.push(row);
                        raw.push(raw_row);
                    }
                }
            }
            (h, rows, Some(raw))
        }
        _ => {
            let (h, r) = super::p6::result_rows(app, kind);
            (h, r, None)
        }
    }
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_P5_DEMO=<scenario>` (debug builds only) stages a screenshot:
/// `temperature`, `envelope`, `rigid`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    use viewport_poc::edit_model::{ComboTerm, MemberId, NodalLoadSpec, NodeId};
    let Ok(scenario) = std::env::var("NX_P5_DEMO") else {
        return;
    };
    app.load_preset(crate::model::PresetModel::Portal);
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    let model = app.project.model.as_ref().unwrap();
    let nodes: Vec<u32> = model.nodes().iter().map(|n| n.id.0).collect();
    let members: Vec<u32> = model.members().iter().map(|m| m.id.0).collect();
    let show_results = |app: &mut ViewportApp| {
        app.run_solve();
        app.display.show_diagrams = true;
        app.display.diagram_moment = true;
        app.display.diagram_axial = false;
        app.display.diagram_shear = false;
        app.display.diagram_all_members = true;
        app.module = crate::ui::module::WorkModule::Results;
        if let Some(t) =
            crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Results)
        {
            app.nx_tab = t;
        }
    };
    match scenario.as_str() {
        "temperature" => {
            if let Some(t) =
                crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Load)
            {
                app.nx_tab = t;
            }
            let beam = members[1];
            app.commit_prop("Demo temperatures".into(), |m| {
                m.edit_loads(|l| {
                    l.system_temps.push(SystemTemperature {
                        case: 0,
                        initial: 15.0,
                        final_t: 40.0,
                    });
                    l.gradients.push(TemperatureGradient {
                        case: 0,
                        member: beam,
                        dt_y: 10.0,
                        h_y: 0.5,
                        dt_z: 0.0,
                        h_z: 0.3,
                    });
                    l.element_temps.push(ElementTemperature {
                        case: 0,
                        member: members[0],
                        dt: -10.0,
                    });
                })
            });
            show_results(app);
            app.table_kind = TableKind::Gradient;
            app.selected.clear();
            app.selected.add_member(MemberId(beam));
            app.open_load_tool(LoadTool::Gradient);
        }
        "envelope" => {
            let (top_l, top_r) = (nodes[1], nodes[2]);
            let beam = members[1];
            app.commit_prop("Demo cases".into(), |m| {
                let ll = m.add_load_case("LL")?;
                let wl = m.add_load_case("WL")?;
                m.set_active_case(ll)?;
                m.edit_loads(|l| {
                    l.trapezoids.push(TrapezoidLoad {
                        case: ll.0,
                        member: beam,
                        dir: LoadDir::GlobalY,
                        xi1: 0.25,
                        xi2: 0.75,
                        q1: -20.0e3,
                        q2: -40.0e3,
                    })
                })?;
                m.set_active_case(wl)?;
                m.set_nodal_load(
                    NodeId(top_l),
                    NodalLoadSpec::new(15.0e3, 0.0, 0.0, 0.0, 0.0, 0.0),
                )?;
                m.set_active_case(LoadCaseId(0))?;
                m.set_case_self_weight(LoadCaseId(0), true)?;
                let c1 = m.add_load_combination("ULS1")?;
                m.set_combination_terms(
                    c1,
                    vec![
                        ComboTerm {
                            case: LoadCaseId(0),
                            factor: 1.2,
                        },
                        ComboTerm {
                            case: ll,
                            factor: 1.4,
                        },
                    ],
                )?;
                let c2 = m.add_load_combination("ULS2")?;
                m.set_combination_terms(
                    c2,
                    vec![
                        ComboTerm {
                            case: LoadCaseId(0),
                            factor: 1.2,
                        },
                        ComboTerm {
                            case: ll,
                            factor: 0.98,
                        },
                        ComboTerm {
                            case: wl,
                            factor: 1.1,
                        },
                    ],
                )?;
                let env = m.add_load_combination("ENV")?;
                m.edit_loads(|l| {
                    l.combos.push(ComboExt {
                        dyn_terms: Vec::new(),
                        combo: env.0,
                        kind: ComboKind::EnvelopeAbsMax,
                        sub: vec![(c1.0, 1.0), (c2.0, 1.0)],
                    })
                })?;
                let _ = top_r;
                Ok(())
            });
            show_results(app);
            if let Some(env) = app
                .project
                .model
                .as_ref()
                .and_then(|m| m.combinations().last().map(|c| c.id))
            {
                app.project.set_active_combination(env);
            }
            app.table_kind = TableKind::ResultBeamForce;
        }
        "rigid" => {
            // A rigid arm (exact master–slave) from the right column top to an
            // extra node carrying a load.
            let master = nodes[2];
            app.commit_prop("Demo rigid link".into(), |m| {
                let n = m.node(NodeId(master)).unwrap().clone();
                let s = m.add_node(n.x + 1.5, n.y, n.z)?;
                m.edit_boundary(|b| {
                    b.rigid_links.push(viewport_poc::boundary::RigidLink {
                        master,
                        slaves: vec![s.0],
                        dofs: [true; 6],
                    })
                })?;
                m.set_nodal_load(s, NodalLoadSpec::new(0.0, -30.0e3, 0.0, 0.0, 0.0, 0.0))
            });
            show_results(app);
            app.display.mode = viewport_poc::display::ResultViewMode::Deformed;
            app.display.show_undeformed = true;
            app.table_kind = TableKind::ResultReaction;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn apply_and_delete_drafts() {
        let mut l = LoadsData::default();
        let mut d = LoadDraft::new(LoadTool::ElementTemp);
        apply_draft(&mut l, &d, 0, &[], &[1, 2], true);
        apply_draft(&mut l, &d, 0, &[], &[2], true);
        assert_eq!(l.element_temps.len(), 2, "re-assign replaces");
        apply_draft(&mut l, &d, 1, &[], &[2], true);
        assert_eq!(l.element_temps.len(), 3, "other case kept");
        apply_draft(&mut l, &d, 0, &[], &[1], false);
        assert_eq!(l.element_temps.len(), 2);
        d.tool = LoadTool::Trapezoid;
        apply_draft(&mut l, &d, 0, &[], &[1], true);
        apply_draft(&mut l, &d, 0, &[], &[1], true);
        assert_eq!(l.trapezoids.len(), 2, "trapezoids accumulate");
        d.tool = LoadTool::SystemTemp;
        apply_draft(&mut l, &d, 0, &[], &[], true);
        apply_draft(&mut l, &d, 0, &[], &[], true);
        assert_eq!(l.system_temps.len(), 1);
        d.tool = LoadTool::ComboType;
        d.combo = Some(LoadCaseId(3));
        apply_draft(&mut l, &d, 0, &[], &[], true);
        assert_eq!(l.combo_kind(3), ComboKind::EnvelopeMax);
        d.kind = ComboKind::Add;
        apply_draft(&mut l, &d, 0, &[], &[], true);
        assert!(l.combos.is_empty(), "plain Add needs no record");
        for t in LoadTool::ALL {
            assert!(!t.label().is_empty());
        }
    }
}
