//! Plate elements: properties (thickness / material / type), pressure
//! loads, result contours + table, free-edge display.  Dialogs only; the
//! data and the element live in `viewport_poc::plate` / `structural_analysis`.

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use structural_analysis::ShellComponent;
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::display::{shell_component_label, shell_component_quantity};
use viewport_poc::i18n::{tr, trs};
use viewport_poc::plate::{DEFAULT_THICKNESS, PlateKind, PlatePressure, PressureDir};
use viewport_poc::properties::MaterialId;
use viewport_poc::trf;
use viewport_poc::units::{Quantity, UnitSystem};

use super::super::theme;
use super::p2::{fmt_num, unit_drag};
use super::p7::parse_ids;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PlateTool {
    /// Thickness / material / plate type of plates.
    Properties,
    /// Pressure loads.
    Pressure,
    /// Plate forces / stresses: contour + table.
    Results,
    /// Toggle the free-edge display.
    FreeEdge,
}

impl PlateTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [PlateTool; 4] = [
        PlateTool::Properties,
        PlateTool::Pressure,
        PlateTool::Results,
        PlateTool::FreeEdge,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            PlateTool::Properties => "Plate Thickness / Type",
            PlateTool::Pressure => "Assign Pressure Loads",
            PlateTool::Results => "Plate Forces/Moments",
            PlateTool::FreeEdge => "Display Free Edge",
        }
    }
}

#[derive(Debug, Clone)]
pub struct PlateDraft {
    pub tool: PlateTool,
    pub ids_text: String,
    pub thickness: f64,
    pub material: Option<MaterialId>,
    pub kind: PlateKind,
    pub case: u32,
    pub p: f64,
    pub dir: PressureDir,
    pub component: ShellComponent,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct PlateState {
    pub draft: Option<PlateDraft>,
}

impl ViewportApp {
    pub(crate) fn open_plate_tool(&mut self, tool: PlateTool) {
        if tool == PlateTool::FreeEdge {
            self.plate_display.free_edges = !self.plate_display.free_edges;
            return;
        }
        let case = self.project.model.as_ref().map_or(0, |m| m.active_case().0);
        let component = self.plate_display.contour.unwrap_or(ShellComponent::Mx);
        match self.plates_ui.draft.as_mut() {
            Some(d) => {
                d.tool = tool;
                d.case = case;
            }
            None => {
                self.plates_ui.draft = Some(PlateDraft {
                    tool,
                    ids_text: String::new(),
                    thickness: DEFAULT_THICKNESS,
                    material: None,
                    kind: PlateKind::Thin,
                    case,
                    p: -10_000.0,
                    dir: PressureDir::GlobalZ,
                    component,
                    error: None,
                })
            }
        }
    }

    /// Plate numbers addressed by an ID list (empty = all plates).
    fn plate_targets(&self, text: &str) -> Result<Vec<u32>, String> {
        let m = self
            .project
            .model
            .as_ref()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let all: Vec<u32> = m.plates().plates.iter().map(|p| p.id).collect();
        if text.trim().is_empty() {
            return Ok(all);
        }
        let ids = parse_ids(text)?;
        if let Some(bad) = ids.iter().find(|i| !all.contains(i)) {
            return Err(trf!("plate {} does not exist", "板单元 {} 不存在", bad));
        }
        Ok(ids)
    }

    fn apply_plate_draft(&mut self, d: &PlateDraft, delete: bool) -> Result<(), String> {
        let ids = self.plate_targets(&d.ids_text)?;
        if ids.is_empty() {
            return Err(tr("no plate elements").to_string());
        }
        let d2 = d.clone();
        let label = match d.tool {
            PlateTool::Properties => trf!(
                "Plate thickness / type: {} plates",
                "板厚度 / 类型：{} 个板单元",
                ids.len()
            ),
            PlateTool::Pressure if delete => trf!(
                "Pressure loads deleted: {} plates",
                "已删除压力荷载：{} 个板单元",
                ids.len()
            ),
            _ => trf!(
                "Pressure loads: {} plates",
                "压力荷载：{} 个板单元",
                ids.len()
            ),
        };
        let ok = self.commit_prop(label.clone(), |m| {
            m.edit_plates(|pd| match d2.tool {
                PlateTool::Properties => {
                    for p in pd.plates.iter_mut().filter(|p| ids.contains(&p.id)) {
                        p.thickness = d2.thickness;
                        p.material = d2.material.map(|x| x.0);
                        p.kind = d2.kind;
                    }
                }
                _ => {
                    pd.pressures
                        .retain(|l| !(l.case == d2.case && ids.contains(&l.plate)));
                    if !delete {
                        for id in &ids {
                            pd.pressures.push(PlatePressure {
                                plate: *id,
                                case: d2.case,
                                p: d2.p,
                                dir: d2.dir,
                            });
                        }
                    }
                }
            })
        });
        if ok {
            self.messages.push(AppMessage::info(label));
            Ok(())
        } else {
            Err(tr("invalid input — see messages").to_string())
        }
    }
}

fn reset_btn(ui: &mut egui::Ui, differs: bool) -> bool {
    ui.add_enabled(differs, egui::Button::new(tr("Reset")).small())
        .on_hover_text(tr("Reset to the default"))
        .clicked()
}

fn ids_row(ui: &mut egui::Ui, d: &mut PlateDraft, n: usize) {
    ui.label(tr("Plates"));
    ui.add(
        egui::TextEdit::singleline(&mut d.ids_text)
            .desired_width(180.0)
            .hint_text(tr("empty = all plates")),
    );
    ui.label(theme::small(trf!(
        "{} plates in the model",
        "模型中共 {} 个板单元",
        n
    )));
    ui.end_row();
}

fn props_ui(ui: &mut egui::Ui, d: &mut PlateDraft, app: &ViewportApp, units: UnitSystem) {
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    egui::Grid::new("plate_props")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ids_row(ui, d, m.plates().plates.len());
            ui.label(tr("Thickness"));
            ui.add(
                unit_drag(&mut d.thickness, units, Quantity::Length)
                    .speed(0.001 * units.factor(Quantity::Length))
                    .range(1e-6..=100.0),
            );
            if reset_btn(ui, d.thickness != DEFAULT_THICKNESS) {
                d.thickness = DEFAULT_THICKNESS;
            }
            ui.end_row();
            ui.label(tr("Material"));
            let cur = d
                .material
                .and_then(|id| m.materials().iter().find(|x| x.id == id))
                .map(|x| x.name.clone());
            egui::ComboBox::from_id_salt("plate_mat")
                .selected_text(cur.unwrap_or_else(|| tr("(default)").to_string()))
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut d.material, None, tr("(default)"));
                    for x in m.materials() {
                        ui.selectable_value(&mut d.material, Some(x.id), &x.name);
                    }
                });
            if reset_btn(ui, d.material.is_some()) {
                d.material = None;
            }
            ui.end_row();
            ui.label(tr("Plate type"));
            egui::ComboBox::from_id_salt("plate_kind")
                .selected_text(trs(d.kind.label()))
                .show_ui(ui, |ui| {
                    for k in PlateKind::ALL {
                        ui.selectable_value(&mut d.kind, k, trs(k.label()));
                    }
                });
            if reset_btn(ui, d.kind != PlateKind::Thin) {
                d.kind = PlateKind::Thin;
            }
            ui.end_row();
        });
    ui.label(theme::small(tr(
        "Default material (none assigned): E = 200 GPa, ν = 0.25, ρ = 7850 kg/m³. Thin = Kirchhoff (DKQ / DKT), Thick = Mindlin (MITC4 / MITC3, shear factor 5/6).",
    )));
    plate_list(ui, m, units);
}

fn plate_list(ui: &mut egui::Ui, m: &viewport_poc::edit_model::EditModel, units: UnitSystem) {
    let plates = &m.plates().plates;
    if plates.is_empty() {
        return;
    }
    egui::CollapsingHeader::new(tr("Plate table"))
        .default_open(false)
        .show(ui, |ui| {
            egui::ScrollArea::vertical()
                .max_height(180.0)
                .id_salt("plate_list")
                .show(ui, |ui| {
                    egui::Grid::new("plate_list_g")
                        .striped(true)
                        .show(ui, |ui| {
                            for h in ["No.", "Nodes", "Thickness", "Material", "Plate type"] {
                                ui.strong(trs(h));
                            }
                            ui.end_row();
                            for p in plates.iter().take(500) {
                                ui.label(p.id.to_string());
                                ui.label(
                                    p.nodes
                                        .iter()
                                        .map(|n| n.to_string())
                                        .collect::<Vec<_>>()
                                        .join(" "),
                                );
                                ui.label(format!(
                                    "{} {}",
                                    fmt_num(units.to_display(Quantity::Length, p.thickness)),
                                    units.label(Quantity::Length)
                                ));
                                ui.label(p.material.map_or_else(
                                    || tr("(default)").to_string(),
                                    |x| x.to_string(),
                                ));
                                ui.label(trs(p.kind.label()));
                                ui.end_row();
                            }
                        });
                });
        });
}

fn pressure_ui(ui: &mut egui::Ui, d: &mut PlateDraft, app: &ViewportApp, units: UnitSystem) {
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    egui::Grid::new("plate_press")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ids_row(ui, d, m.plates().plates.len());
            ui.label(tr("Load case"));
            let name = m
                .load_cases()
                .iter()
                .find(|c| c.id.0 == d.case)
                .map(|c| c.name.clone())
                .unwrap_or_default();
            egui::ComboBox::from_id_salt("plate_case")
                .selected_text(name)
                .show_ui(ui, |ui| {
                    for c in m.load_cases() {
                        ui.selectable_value(&mut d.case, c.id.0, &c.name);
                    }
                });
            ui.label("");
            ui.end_row();
            ui.label(tr("Pressure"));
            ui.add(
                unit_drag(&mut d.p, units, Quantity::Stress)
                    .speed(10.0 * units.factor(Quantity::Stress)),
            );
            if reset_btn(ui, d.p != -10_000.0) {
                d.p = -10_000.0;
            }
            ui.end_row();
            ui.label(tr("Direction"));
            egui::ComboBox::from_id_salt("plate_dir")
                .selected_text(trs(d.dir.label()))
                .show_ui(ui, |ui| {
                    for k in PressureDir::ALL {
                        ui.selectable_value(&mut d.dir, k, trs(k.label()));
                    }
                });
            if reset_btn(ui, d.dir != PressureDir::GlobalZ) {
                d.dir = PressureDir::GlobalZ;
            }
            ui.end_row();
        });
    ui.label(theme::small(tr(
        "Uniform pressure per true area; positive along the chosen axis (gravity loads: negative Global Z). Plate self weight follows the load case's self-weight option.",
    )));
    let n = m
        .plates()
        .pressures
        .iter()
        .filter(|l| l.case == d.case)
        .count();
    ui.label(theme::small(trf!(
        "{} pressure loads in this case",
        "该工况中共 {} 个压力荷载",
        n
    )));
}

fn results_ui(
    ui: &mut egui::Ui,
    d: &mut PlateDraft,
    app: &ViewportApp,
    contour: &mut bool,
    units: UnitSystem,
) {
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(contour, tr("Show contour"));
        egui::ComboBox::from_id_salt("plate_comp")
            .selected_text(trs(shell_component_label(d.component)))
            .show_ui(ui, |ui| {
                for c in ShellComponent::ALL {
                    ui.selectable_value(&mut d.component, c, trs(shell_component_label(c)));
                }
            });
    });
    ui.label(theme::small(tr(
        "Element local axes: x = global X projected on the plate (global Z for plates normal to X), z = plate normal. Moments per unit width; positive Mx puts the top face in tension. Contours are nodal averages.",
    )));
    if app.project.analysis_status() != AnalysisStatus::Current {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("Run the analysis to see plate results."),
        );
        return;
    }
    let Some(r) = app.analysis_result() else {
        return;
    };
    let Some(m) = app.project.model.as_ref() else {
        return;
    };
    if r.shell_results.len() != m.plates().plates.len() || r.shell_results.is_empty() {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("No plate results for this result (envelopes, spectra, moving load and construction stages are not available for plates)."),
        );
        return;
    }
    let comps = [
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
    ui.label(
        egui::RichText::new(tr("Plate Force & Stress Result Table (element centre)")).strong(),
    );
    egui::ScrollArea::both()
        .max_height(220.0)
        .id_salt("plate_res")
        .show(ui, |ui| {
            egui::Grid::new("plate_res_g").striped(true).show(ui, |ui| {
                ui.strong(tr("No."));
                for c in comps {
                    ui.strong(format!(
                        "{} ({})",
                        trs(shell_component_label(c)),
                        units.label(shell_component_quantity(c))
                    ));
                }
                ui.end_row();
                for (p, sr) in m.plates().plates.iter().zip(&r.shell_results).take(1000) {
                    ui.label(p.id.to_string());
                    for c in comps {
                        let q = shell_component_quantity(c);
                        ui.label(fmt_num(units.to_display(q, sr.at_centroid.value(c))));
                    }
                    ui.end_row();
                }
            });
        });
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.plates_ui.draft.take() else {
        return;
    };
    let units = app.display_units();
    let mut open = true;
    let (mut apply, mut delete, mut close) = (false, false, false);
    let mut contour = app.plate_display.contour.is_some();
    let id = egui::Id::unique(("nx_plate", d.tool.label()));
    let read_only = d.tool == PlateTool::Results;
    egui::Window::new(trs(d.tool.label()))
        .id(id)
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(760.0, 300.0))
        .default_width(500.0)
        .dockable(ctx, id, trs(d.tool.label()))
        .open(&mut open)
        .show_scrolled_with(ctx, read_only, |ui| {
            ui.set_max_width(620.0);
            match d.tool {
                PlateTool::Properties => props_ui(ui, &mut d, app, units),
                PlateTool::Pressure => pressure_ui(ui, &mut d, app, units),
                PlateTool::Results => results_ui(ui, &mut d, app, &mut contour, units),
                PlateTool::FreeEdge => {}
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e.as_str());
            }
            ui.separator();
            ui.horizontal(|ui| {
                if d.tool != PlateTool::Results && ui.button(tr("Apply")).clicked() {
                    apply = true;
                }
                if d.tool == PlateTool::Pressure && ui.button(tr("Delete")).clicked() {
                    delete = true;
                }
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    if d.tool == PlateTool::Results {
        app.plate_display.contour = contour.then_some(d.component);
    }
    if apply || delete {
        d.error = app.apply_plate_draft(&d, delete).err();
    }
    if open && !close {
        app.plates_ui.draft = Some(d);
    }
}

/// Debug screenshot hook: `NX_PLATE_DEMO=1` builds a pressure-loaded
/// simply supported plate with the wizard, solves it and shows the `Mx`
/// contour; `NX_PLATE_DEMO=shell` does the Scordelis–Lo roof under self
/// weight (`NX_PLATE_COMP=<label or variant, e.g. VonMisesMax>` picks the component).
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    let Ok(v) = std::env::var("NX_PLATE_DEMO") else {
        return;
    };
    let shell = v == "shell";
    app.open_general_tool(if shell {
        super::general::GenTool::Shell
    } else {
        super::general::GenTool::Plate
    });
    if let Some(mut gd) = app.general.draft.take() {
        gd.place.replace = true;
        app.apply_general_wizard(&mut gd);
    }
    app.general.draft = None;
    let Some(mut m) = app.project.model.clone() else {
        return;
    };
    let case = m.active_case();
    if shell {
        let rho = 90.0 / (0.25 * m.gravity());
        let mat = viewport_poc::properties::MaterialProp::user(
            viewport_poc::properties::MaterialId(1),
            "SL",
            4.32e8,
            0.0,
            rho,
        );
        if let Ok(id) = m.add_material(mat) {
            let _ = m.edit_plates(|d| d.plates.iter_mut().for_each(|p| p.material = Some(id.0)));
        }
        let _ = m.set_case_self_weight(case, true);
        if let Some(c) = m
            .nodes()
            .iter()
            .find(|n| (n.x - 25.0).abs() < 1e-9 && n.y.abs() < 1e-9)
            .map(|n| n.id)
        {
            let mut s = viewport_poc::edit_model::SupportSpec::free();
            s.set_dof(structural_analysis::frame3d::Dof3D::Ux, Some(0.0));
            let _ = m.set_support(c, s);
        }
    } else {
        let _ = m.edit_plates(|d| {
            for p in d.plates.clone() {
                d.pressures.push(PlatePressure {
                    plate: p.id,
                    case: case.0,
                    p: -10_000.0,
                    dir: PressureDir::GlobalZ,
                });
            }
        });
    }
    app.commit_edit(m, "plate demo");
    app.run_solve();
    let comp = std::env::var("NX_PLATE_COMP")
        .ok()
        .and_then(|s| {
            ShellComponent::ALL
                .into_iter()
                .find(|c| shell_component_label(*c) == s || format!("{c:?}") == s)
        })
        .unwrap_or(if shell {
            ShellComponent::My
        } else {
            ShellComponent::Mx
        });
    app.plate_display.contour = Some(comp);
    app.plate_display.free_edges = std::env::var("NX_PLATE_EDGES").is_ok();
    app.camera.set_view(viewport_poc::camera::StandardView::Iso);
    app.demo_frame_left();
    app.open_plate_tool(PlateTool::Results);
    if let Some(d) = app.plates_ui.draft.as_mut() {
        d.component = comp;
    }
    app.module = crate::ui::module::WorkModule::Results;
    if let Some(t) = crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Results)
    {
        app.nx_tab = t;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every literal passed to `tr` / `trs` in this file has a Chinese entry.
    #[test]
    fn plate_dialog_strings_have_zh_entries() {
        let src = include_str!("plate.rs");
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
        let mut extra: Vec<&str> = vec!["No.", "Nodes", "Thickness", "Material", "Plate type"];
        extra.extend(PlateTool::ALL.iter().map(|t| t.label()));
        extra.extend(PressureDir::ALL.iter().map(|t| t.label()));
        extra.extend(PlateKind::ALL.iter().map(|t| t.label()));
        extra.extend(
            ShellComponent::ALL
                .iter()
                .map(|c| shell_component_label(*c)),
        );
        for s in extra {
            if viewport_poc::i18n::zh(s).is_none() {
                missing.push(s.to_string());
            }
        }
        missing.sort();
        missing.dedup();
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }

    #[test]
    fn properties_and_pressure_apply_undoably() {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-plate-test-settings.json"),
            None,
        );
        let g = viewport_poc::wizards::plate(&viewport_poc::wizards::PlateInput {
            nx: 2,
            nz: 2,
            ..Default::default()
        })
        .unwrap();
        let (m, _) = viewport_poc::wizards::place(
            &viewport_poc::edit_model::EditModel::new(),
            &g,
            &Default::default(),
            viewport_poc::ucs::Ucs::GLOBAL,
        )
        .unwrap();
        app.project.load_model("t".into(), m);
        app.open_plate_tool(PlateTool::Properties);
        let mut d = app.plates_ui.draft.clone().unwrap();
        d.thickness = 0.3;
        d.kind = PlateKind::Thick;
        d.ids_text = "1 2".into();
        app.apply_plate_draft(&d, false).unwrap();
        let pl = &app.project.model.as_ref().unwrap().plates().plates;
        assert_eq!(
            pl.iter()
                .filter(|p| p.thickness == 0.3 && p.kind == PlateKind::Thick)
                .count(),
            2
        );
        d.tool = PlateTool::Pressure;
        d.ids_text.clear();
        app.apply_plate_draft(&d, false).unwrap();
        assert_eq!(
            app.project.model.as_ref().unwrap().plates().pressures.len(),
            4
        );
        app.do_undo();
        assert!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .plates()
                .pressures
                .is_empty()
        );
        d.ids_text = "99".into();
        assert!(app.apply_plate_draft(&d, false).is_err());
    }
}
