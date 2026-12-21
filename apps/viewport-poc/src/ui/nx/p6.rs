//! Civil NX roadmap phase P6: dynamic and stability analysis — Structure
//! Type (mass options), Loads to Masses, Response Spectrum Functions (user /
//! GB 50011 / JTG/T 2231-01 generators) and Load Cases, Eigenvalue /
//! Buckling / P-Delta Analysis Control, Vibration / Buckling Mode Shapes,
//! and the Eigenvalue / Participation / Buckling / Displacement tables.
//!
//! Control data lives in `LoadsData::analysis`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::app_state::{ActiveResult, AnalysisStatus, AppMessage};
use viewport_poc::dynamics::{
    AnalysisControl, BucklingControl, BucklingTerm, DirCombination, EigenControl,
    GB_INTENSITY_LABELS, Gb50011Params, GbLevel, Jtg2231Params, LoadsToMass, MassDirs, ModalRule,
    PDeltaControl, RsCase, SITE_LABELS, SpectrumFunction, SpectrumSource, gb50011_alpha_max,
    gb50011_curve, gb50011_tg, jtg2231_curve, jtg2231_tg,
};
use viewport_poc::edit_model::EditModel;
use viewport_poc::units::Quantity;

use super::super::theme;
use super::p2::fmt_num;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// P6 tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DynTool {
    StructureType,
    LoadsToMasses,
    SpectrumFunctions,
    RsCases,
    EigenControl,
    BucklingControl,
    PDeltaControl,
    VibrationModes,
    BucklingModes,
}

impl DynTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [DynTool; 9] = [
        DynTool::StructureType,
        DynTool::LoadsToMasses,
        DynTool::SpectrumFunctions,
        DynTool::RsCases,
        DynTool::EigenControl,
        DynTool::BucklingControl,
        DynTool::PDeltaControl,
        DynTool::VibrationModes,
        DynTool::BucklingModes,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            DynTool::StructureType => "Structure Type (Masses)",
            DynTool::LoadsToMasses => "Loads to Masses",
            DynTool::SpectrumFunctions => "Response Spectrum Functions",
            DynTool::RsCases => "Response Spectrum Load Cases",
            DynTool::EigenControl => "Eigenvalue Analysis Control",
            DynTool::BucklingControl => "Buckling Analysis Control",
            DynTool::PDeltaControl => "P-Delta Analysis Control",
            DynTool::VibrationModes => "Vibration Mode Shapes",
            DynTool::BucklingModes => "Buckling Mode Shapes",
        }
    }
}

/// Dialog draft: a working copy of the whole control block.
#[derive(Debug, Clone)]
pub struct DynDraft {
    pub tool: DynTool,
    pub ctl: AnalysisControl,
    /// Selected spectrum function (index into `ctl.spectra`).
    pub func: usize,
    /// Points editor text of the selected function (`T, Sa` per line).
    pub points_text: String,
    pub points_error: Option<String>,
}

#[derive(Default)]
pub struct P6State {
    pub draft: Option<DynDraft>,
}

fn points_to_text(p: &[[f64; 2]]) -> String {
    p.iter()
        .map(|q| format!("{}, {}", fmt_num(q[0]), fmt_num(q[1])))
        .collect::<Vec<_>>()
        .join("\n")
}

/// Parse `T, Sa` lines (comma / whitespace / tab separated).
pub(crate) fn parse_points(t: &str) -> Result<Vec<[f64; 2]>, String> {
    let mut out = Vec::new();
    for (i, line) in t.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let v: Vec<f64> = line
            .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
            .filter(|s| !s.is_empty())
            .map(|s| {
                s.parse::<f64>().map_err(|_| {
                    trf!(
                        "line {}: '{s}' is not a number",
                        "第 {} 行：'{s}' 不是数字",
                        i + 1
                    )
                })
            })
            .collect::<Result<_, _>>()?;
        if v.len() != 2 {
            return Err(trf!(
                "line {}: expected 'T, Sa'",
                "第 {} 行：应为 'T, Sa'",
                i + 1
            ));
        }
        out.push([v[0], v[1]]);
    }
    Ok(out)
}

impl ViewportApp {
    pub(crate) fn open_dyn_tool(&mut self, tool: DynTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let mut ctl = model.analysis_control().clone();
        let first_case = model.load_cases().first().map_or(0, |c| c.id.0);
        match tool {
            DynTool::EigenControl if ctl.eigen.is_none() => {
                ctl.eigen = Some(EigenControl::default())
            }
            DynTool::BucklingControl if ctl.buckling.is_none() => {
                ctl.buckling = Some(BucklingControl {
                    n_modes: 4,
                    positive_only: true,
                    terms: vec![BucklingTerm {
                        case: first_case,
                        factor: 1.0,
                        constant: false,
                    }],
                })
            }
            DynTool::PDeltaControl if ctl.p_delta.is_none() => {
                ctl.p_delta = Some(PDeltaControl {
                    terms: vec![(first_case, 1.0)],
                    ..Default::default()
                })
            }
            DynTool::VibrationModes | DynTool::BucklingModes => {
                let kind = if tool == DynTool::VibrationModes {
                    ActiveResult::Mode
                } else {
                    ActiveResult::Buckling
                };
                if self.project.analysis_status() == AnalysisStatus::Current {
                    if self.project.active_result_kind() != kind {
                        self.project.set_active_dynamic(kind, 0);
                    }
                    self.display.mode = viewport_poc::display::ResultViewMode::Deformed;
                }
            }
            _ => {}
        }
        let points_text = ctl
            .spectra
            .first()
            .map(|s| points_to_text(&s.points))
            .unwrap_or_default();
        self.p6.draft = Some(DynDraft {
            tool,
            ctl,
            func: 0,
            points_text,
            points_error: None,
        });
    }
}

fn case_combo(
    ui: &mut egui::Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    cases: &[(u32, String)],
    v: &mut u32,
) {
    let name = cases
        .iter()
        .find(|c| c.0 == *v)
        .map(|c| c.1.clone())
        .unwrap_or_else(|| format!("#{v}"));
    egui::ComboBox::from_id_salt(id)
        .selected_text(trs(name))
        .width(110.0)
        .show_ui(ui, |ui| {
            for (cid, n) in cases {
                ui.selectable_value(v, *cid, trs(n));
            }
        });
}

fn dirs_combo(ui: &mut egui::Ui, id: impl std::hash::Hash + std::fmt::Debug, v: &mut MassDirs) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(trs(v.label()))
        .show_ui(ui, |ui| {
            for k in MassDirs::ALL {
                ui.selectable_value(v, k, trs(k.label()));
            }
        });
}

/// Small Sa–T plot of a spectrum function.
fn spectrum_plot(ui: &mut egui::Ui, pts: &[[f64; 2]]) {
    let (rect, _) = ui.allocate_exact_size(
        egui::vec2(ui.available_width().min(380.0), 150.0),
        egui::Sense::hover(),
    );
    let p = ui.painter_at(rect);
    let vis = ui.visuals();
    p.rect_stroke(
        rect,
        2.0,
        egui::Stroke::new(1.0_f32, vis.weak_text_color()),
        egui::StrokeKind::Inside,
    );
    if pts.len() < 2 {
        return;
    }
    let tmax = pts.last().map_or(1.0, |q| q[0]).max(1e-6);
    let smax = pts.iter().map(|q| q[1]).fold(0.0f64, f64::max).max(1e-9);
    let m = 24.0;
    let to = |q: &[f64; 2]| {
        egui::pos2(
            rect.left() + m + (rect.width() - m - 6.0) * (q[0] / tmax) as f32,
            rect.bottom() - 16.0 - (rect.height() - 26.0) * (q[1] / smax) as f32,
        )
    };
    let line: Vec<egui::Pos2> = pts.iter().map(to).collect();
    p.add(egui::Shape::line(
        line,
        egui::Stroke::new(2.0_f32, vis.hyperlink_color),
    ));
    let font = egui::FontId::proportional(10.0);
    p.text(
        egui::pos2(rect.left() + 3.0, rect.top() + 3.0),
        egui::Align2::LEFT_TOP,
        trf!("Sa max {} g", "Sa 最大 {} g", fmt_num(smax)),
        font.clone(),
        vis.text_color(),
    );
    p.text(
        egui::pos2(rect.right() - 3.0, rect.bottom() - 3.0),
        egui::Align2::RIGHT_BOTTOM,
        format!("T (s) 0 – {}", fmt_num(tmax)),
        font,
        vis.text_color(),
    );
}

/// P6 dialog window.
pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p6.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let cases: Vec<(u32, String)> = model
        .load_cases()
        .iter()
        .map(|c| (c.id.0, c.name.clone()))
        .collect();
    let first_case = cases.first().map_or(0, |c| c.0);
    let mut open = true;
    let (mut apply, mut close) = (false, false);
    let mut select: Option<(ActiveResult, u32)> = None;
    let (mode_list, buck_list) = {
        let a = app
            .project
            .analysis
            .as_ref()
            .filter(|_| app.project.has_results());
        let modes: Vec<String> = a
            .and_then(|a| a.dynamics.modal.as_ref())
            .map(|m| {
                (0..m.omega.len())
                    .map(|i| {
                        trf!(
                            "Mode {:>2}   T = {:.4} s   f = {:.4} Hz",
                            "振型 {:>2}   T = {:.4} s   f = {:.4} Hz",
                            i + 1,
                            m.period[i],
                            m.frequency[i]
                        )
                    })
                    .collect()
            })
            .unwrap_or_default();
        let bucks: Vec<String> = a
            .and_then(|a| a.dynamics.buckling.as_ref())
            .map(|b| {
                b.factors
                    .iter()
                    .enumerate()
                    .map(|(i, f)| {
                        trf!(
                            "Mode {:>2}   \u{3bb} = {f:.5}",
                            "模态 {:>2}   λ = {f:.5}",
                            i + 1
                        )
                    })
                    .collect()
            })
            .unwrap_or_default();
        (modes, bucks)
    };
    let (kind, active) = (
        app.project.active_result_kind(),
        app.project.active_result_id().0,
    );
    let mut animate = app.display.animate_modes;
    egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique("nx_p6_dyn"))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(330.0, 130.0))
        .dockable(ctx, egui::Id::unique("nx_p6_dyn"), trs(d.tool.label()))
        .open(&mut open)
        // Mode / buckling-shape browsing stays live while editing is locked.
        .show_scrolled_with(ctx, matches!(d.tool, DynTool::VibrationModes | DynTool::BucklingModes), |ui| {
            let c = &mut d.ctl;
            match d.tool {
                DynTool::StructureType => {
                    use viewport_poc::dynamics::{AnalysisDim, DEFAULT_GRAVITY};
                    egui::Grid::new("p6_st_grid").num_columns(4).show(ui, |ui| {
                        ui.label(tr("Structure type"));
                        egui::ComboBox::from_id_salt("p6_st_dim")
                            .selected_text(trs(c.structure.dim.label()))
                            .show_ui(ui, |ui| {
                                for k in AnalysisDim::ALL {
                                    ui.selectable_value(&mut c.structure.dim, k, trs(k.label()));
                                }
                            });
                        ui.label(theme::small(tr("Civil NX option (Z up)")));
                        if ui
                            .add_enabled(c.structure.dim != AnalysisDim::Space3D, egui::Button::new(tr("Reset")).small())
                            .clicked()
                        {
                            c.structure.dim = AnalysisDim::Space3D;
                        }
                        ui.end_row();
                        ui.label(tr("Gravity acceleration"));
                        ui.add(
                            egui::DragValue::new(&mut c.structure.gravity)
                                .speed(0.001)
                                .range(0.1..=100.0)
                                .max_decimals(5)
                                .suffix(" m/s²"),
                        );
                        ui.label(theme::small(tr("verified: standard gravity 9.80665 (CGPM 1901)")));
                        if ui
                            .add_enabled(c.structure.gravity != DEFAULT_GRAVITY, egui::Button::new(tr("Reset")).small())
                            .clicked()
                        {
                            c.structure.gravity = DEFAULT_GRAVITY;
                        }
                        ui.end_row();
                    });
                    // Checkbox + Reset on one row, the status note on its own
                    // compact row (UI-leftovers round: the note wrapped
                    // mid-phrase beside the checkbox).
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut c.structure.shear_deformation, tr("Consider shear deformation (Timoshenko beam)"));
                        if ui.add_enabled(!c.structure.shear_deformation, egui::Button::new(tr("Reset")).small()).clicked() {
                            c.structure.shear_deformation = true;
                        }
                    });
                    ui.label(theme::small(tr("verified-secondary: Civil NX section option, on by default")));
                    ui.label(theme::small(tr("Uses each section's effective shear areas (Auto: warping FEM after Refine, otherwise estimate; per-section override in the Section dialog). Files from before format 5 open with it off.")));
                    ui.checkbox(&mut c.structure.self_weight_mass, tr("Convert self weight into masses (\u{3c1}\u{b7}A)"));
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Mass directions"));
                        dirs_combo(ui, "p6_st_dirs", &mut c.structure.mass_dirs);
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Mass matrix"));
                        ui.radio_value(&mut c.structure.consistent, true, tr("Consistent"));
                        ui.radio_value(&mut c.structure.consistent, false, tr("Lumped"));
                    });
                    ui.label(theme::small(tr("Gravity always acts along global \u{2212}Z (Z up, as Civil NX). Plane options restrain the out-of-plane DOFs of every node. Nodal masses (Load tab) are always included.")));
                }
                DynTool::LoadsToMasses => {
                    let mut rm = None;
                    egui::Grid::new("p6_l2m").num_columns(4).show(ui, |ui| {
                        ui.strong(tr("Load case"));
                        ui.strong(tr("Factor"));
                        ui.strong(tr("Mass directions"));
                        ui.end_row();
                        for (i, l) in c.loads_to_masses.iter_mut().enumerate() {
                            case_combo(ui, ("p6_l2m_c", i), &cases, &mut l.case);
                            ui.add(egui::DragValue::new(&mut l.factor).speed(0.05).range(0.0..=100.0));
                            dirs_combo(ui, ("p6_l2m_d", i), &mut l.dirs);
                            if ui.small_button(tr("Delete")).clicked() {
                                rm = Some(i);
                            }
                            ui.end_row();
                        }
                    });
                    if let Some(i) = rm {
                        c.loads_to_masses.remove(i);
                    }
                    if ui.button(tr("Add")).clicked() {
                        c.loads_to_masses.push(LoadsToMass {
                            case: first_case,
                            factor: 1.0,
                            dirs: MassDirs::Xyz,
                        });
                    }
                    ui.label(theme::small(tr("The \u{2212}Z (gravity) component of nodal loads and member equivalent nodal loads becomes nodal mass F/g \u{b7} factor.")));
                }
                DynTool::SpectrumFunctions => {
                    let mut new_sel = None;
                    ui.horizontal_wrapped(|ui| {
                        for (i, s) in c.spectra.iter().enumerate() {
                            if ui.selectable_label(d.func == i, format!("{} ({})", s.name, s.source.label())).clicked() {
                                new_sel = Some(i);
                            }
                        }
                    });
                    if let Some(i) = new_sel {
                        d.func = i;
                        d.points_text = points_to_text(&c.spectra[i].points);
                        d.points_error = None;
                    }
                    ui.horizontal_wrapped(|ui| {
                        if ui.button(tr("Add GB 50011")).clicked() {
                            let p = Gb50011Params::default();
                            let id = c.next_spectrum_id();
                            c.spectra.push(SpectrumFunction {
                                id,
                                name: format!("GB50011-{id}"),
                                points: gb50011_curve(&p),
                                damping: p.damping,
                                source: SpectrumSource::Gb50011(p),
                            });
                            d.func = c.spectra.len() - 1;
                            d.points_text = points_to_text(&c.spectra[d.func].points);
                        }
                        if ui.button(tr("Add JTG/T 2231-01")).clicked() {
                            let p = Jtg2231Params::default();
                            let id = c.next_spectrum_id();
                            c.spectra.push(SpectrumFunction {
                                id,
                                name: format!("JTG2231-{id}"),
                                points: jtg2231_curve(&p),
                                damping: 0.05,
                                source: SpectrumSource::Jtg2231(p),
                            });
                            d.func = c.spectra.len() - 1;
                            d.points_text = points_to_text(&c.spectra[d.func].points);
                        }
                        if ui.button(tr("Add user")).clicked() {
                            let id = c.next_spectrum_id();
                            c.spectra.push(SpectrumFunction {
                                id,
                                name: format!("USER-{id}"),
                                points: vec![[0.0, 0.1], [0.5, 0.25], [3.0, 0.05]],
                                damping: 0.05,
                                source: SpectrumSource::User,
                            });
                            d.func = c.spectra.len() - 1;
                            d.points_text = points_to_text(&c.spectra[d.func].points);
                        }
                        if !c.spectra.is_empty() && ui.button(tr("Delete")).clicked() {
                            let id = c.spectra[d.func].id;
                            c.spectra.remove(d.func);
                            c.rs_cases.retain(|r| r.function != id);
                            d.func = 0;
                            d.points_text = c.spectra.first().map(|s| points_to_text(&s.points)).unwrap_or_default();
                        }
                    });
                    if let Some(s) = c.spectra.get_mut(d.func) {
                        ui.separator();
                        egui::Grid::new("p6_sf").num_columns(2).show(ui, |ui| {
                            ui.label(tr("Name"));
                            ui.text_edit_singleline(&mut s.name);
                            ui.end_row();
                            ui.label(tr("Damping ratio"));
                            ui.add(egui::DragValue::new(&mut s.damping).speed(0.005).range(0.005..=0.5));
                            ui.end_row();
                        });
                        let mut regen = false;
                        match &mut s.source {
                            SpectrumSource::Gb50011(p) => {
                                egui::Grid::new("p6_gb").num_columns(2).show(ui, |ui| {
                                    ui.label(tr("Intensity"));
                                    egui::ComboBox::from_id_salt("p6_gb_i")
                                        .selected_text(trs(GB_INTENSITY_LABELS[usize::from(p.intensity.min(5))]))
                                        .show_ui(ui, |ui| {
                                            for (i, l) in GB_INTENSITY_LABELS.iter().enumerate() {
                                                regen |= ui.selectable_value(&mut p.intensity, i as u8, trs(*l)).changed();
                                            }
                                        });
                                    ui.end_row();
                                    ui.label(tr("Earthquake level"));
                                    ui.horizontal_wrapped(|ui| {
                                        for (k, l) in [(GbLevel::Frequent, "Frequent"), (GbLevel::Fortification, "Fortification"), (GbLevel::Rare, "Rare")] {
                                            regen |= ui.radio_value(&mut p.level, k, trs(l)).changed();
                                        }
                                    });
                                    ui.end_row();
                                    ui.label(tr("Site class"));
                                    ui.horizontal_wrapped(|ui| {
                                        for (i, l) in SITE_LABELS.iter().enumerate() {
                                            regen |= ui.radio_value(&mut p.site, i as u8, trs(*l)).changed();
                                        }
                                    });
                                    ui.end_row();
                                    ui.label(tr("Design group"));
                                    ui.horizontal_wrapped(|ui| {
                                        for g in 1..=3u8 {
                                            regen |= ui.radio_value(&mut p.group, g, trs(g.to_string())).changed();
                                        }
                                    });
                                    ui.end_row();
                                });
                                if (p.damping - s.damping).abs() > 1e-12 {
                                    p.damping = s.damping;
                                    regen = true;
                                }
                                ui.label(theme::small(trf!(
                                    "GB 50011-2010 (2016) \u{a7}5.1.4/5.1.5: \u{3b1}max = {}, Tg = {} s; \u{3b3}, \u{3b7}1, \u{3b7}2 from \u{3b6}. Sa in g.", "GB 50011-2010（2016）§5.1.4/5.1.5：αmax = {}，Tg = {} s；γ、η1、η2 由 ζ 确定。Sa 单位为 g。",
                                    fmt_num(gb50011_alpha_max(p.intensity, p.level)),
                                    fmt_num(gb50011_tg(p.site, p.group, p.level))
                                )));
                                if regen {
                                    s.points = gb50011_curve(p);
                                    d.points_text = points_to_text(&s.points);
                                }
                            }
                            SpectrumSource::Jtg2231(p) => {
                                egui::Grid::new("p6_jtg").num_columns(2).show(ui, |ui| {
                                    for (l, v) in [("A (g)", &mut p.a), ("Ci", &mut p.ci), ("Cs", &mut p.cs), ("Cd", &mut p.cd)] {
                                        ui.label(trs(l));
                                        regen |= ui.add(egui::DragValue::new(v).speed(0.01).range(0.0..=5.0)).changed();
                                        ui.end_row();
                                    }
                                    ui.label(tr("Zoning Tg"));
                                    ui.horizontal_wrapped(|ui| {
                                        for (i, l) in ["0.35", "0.40", "0.45"].iter().enumerate() {
                                            regen |= ui.radio_value(&mut p.tg_zone, i as u8, trs(*l)).changed();
                                        }
                                    });
                                    ui.end_row();
                                    ui.label(tr("Site class"));
                                    ui.horizontal_wrapped(|ui| {
                                        for (i, l) in SITE_LABELS.iter().enumerate() {
                                            regen |= ui.radio_value(&mut p.site, i as u8, trs(*l)).changed();
                                        }
                                    });
                                    ui.end_row();
                                });
                                ui.label(
                                    theme::small(trf!(
                                        "Partial: JTG/T 2231-01-2020 \u{a7}5.2 shape, Smax = 2.5\u{b7}Ci\u{b7}Cs\u{b7}Cd\u{b7}A, Tg = {} s; Ci / Cs / Cd tables not verified \u{2014} enter them.", "部分实现：JTG/T 2231-01-2020 §5.2 谱形，Smax = 2.5·Ci·Cs·Cd·A，Tg = {} s；Ci / Cs / Cd 表格未核实 — 请自行输入。",
                                        fmt_num(jtg2231_tg(p.tg_zone, p.site))
                                    ))
                                    .color(ui.visuals().warn_fg_color),
                                );
                                if regen {
                                    s.points = jtg2231_curve(p);
                                    d.points_text = points_to_text(&s.points);
                                }
                            }
                            SpectrumSource::User => {}
                        }
                        spectrum_plot(ui, &s.points);
                        ui.label(theme::small(tr("Points: T (s), Sa (g) per line")));
                        egui::ScrollArea::vertical().max_height(110.0).show(ui, |ui| {
                            if ui
                                .add(egui::TextEdit::multiline(&mut d.points_text).desired_rows(5).code_editor())
                                .changed()
                            {
                                match parse_points(&d.points_text) {
                                    Ok(p) => {
                                        s.points = p;
                                        s.source = SpectrumSource::User;
                                        d.points_error = None;
                                    }
                                    Err(e) => d.points_error = Some(e),
                                }
                            }
                        });
                        if let Some(e) = &d.points_error {
                            ui.colored_label(ui.visuals().error_fg_color, e);
                        }
                    }
                }
                DynTool::RsCases => {
                    let funcs: Vec<(u32, String)> = c.spectra.iter().map(|s| (s.id, s.name.clone())).collect();
                    if funcs.is_empty() {
                        ui.label(tr("Define a Response Spectrum Function first."));
                    }
                    let mut rm = None;
                    egui::Grid::new("p6_rs").num_columns(8).show(ui, |ui| {
                        for h in ["Name", "Function", "X", "Y", "Z", "Scale", "Modal", "Directions"] {
                            ui.strong(trs(h));
                        }
                        ui.end_row();
                        for (i, r) in c.rs_cases.iter_mut().enumerate() {
                            ui.add(egui::TextEdit::singleline(&mut r.name).desired_width(60.0));
                            let fname = funcs.iter().find(|f| f.0 == r.function).map(|f| f.1.clone()).unwrap_or_default();
                            egui::ComboBox::from_id_salt(("p6_rs_f", i)).selected_text(trs(fname)).show_ui(ui, |ui| {
                                for (id, n) in &funcs {
                                    ui.selectable_value(&mut r.function, *id, trs(n));
                                }
                            });
                            for dir in r.dirs.iter_mut() {
                                ui.add(egui::DragValue::new(dir).speed(0.05).range(0.0..=1.0));
                            }
                            ui.add(egui::DragValue::new(&mut r.scale).speed(0.05).range(0.01..=10.0));
                            egui::ComboBox::from_id_salt(("p6_rs_m", i)).selected_text(trs(r.method.label())).show_ui(ui, |ui| {
                                for m in [ModalRule::Srss, ModalRule::Cqc] {
                                    ui.selectable_value(&mut r.method, m, trs(m.label()));
                                }
                            });
                            egui::ComboBox::from_id_salt(("p6_rs_d", i)).selected_text(trs(r.dir_combination.label())).show_ui(ui, |ui| {
                                for m in [DirCombination::Srss, DirCombination::Percent30] {
                                    ui.selectable_value(&mut r.dir_combination, m, trs(m.label()));
                                }
                            });
                            if ui.small_button(tr("Delete")).clicked() {
                                rm = Some(i);
                            }
                            ui.end_row();
                        }
                    });
                    if let Some(i) = rm {
                        c.rs_cases.remove(i);
                    }
                    if let Some((fid, _)) = funcs.first()
                        && ui.button(tr("Add")).clicked()
                    {
                        let id = c.next_rs_id();
                        c.rs_cases.push(RsCase {
                            id,
                            name: format!("RS{id}"),
                            function: *fid,
                            dirs: [1.0, 0.0, 0.0],
                            scale: 1.0,
                            method: ModalRule::Cqc,
                            dir_combination: DirCombination::Srss,
                        });
                    }
                    ui.label(theme::small(tr("Results are absolute (SRSS / CQC of modal responses; several directions combined per row). RS cases cannot yet enter load combinations.")));
                }
                DynTool::EigenControl => {
                    let mut on = c.eigen.is_some();
                    ui.checkbox(&mut on, tr("Perform eigenvalue analysis"));
                    if on && c.eigen.is_none() {
                        c.eigen = Some(EigenControl::default());
                    } else if !on {
                        c.eigen = None;
                    }
                    if let Some(e) = &mut c.eigen {
                        egui::Grid::new("p6_eig").num_columns(2).show(ui, |ui| {
                            ui.label(tr("Number of frequencies"));
                            ui.add(egui::DragValue::new(&mut e.n_modes).range(1..=500));
                            ui.end_row();
                            ui.label(tr("Eigen solver"));
                            egui::ComboBox::from_id_salt("p6_eig_m")
                                .selected_text(trs(e.method.label()))
                                .show_ui(ui, |ui| {
                                    for m in [viewport_poc::dynamics::EigenSolverKind::Lanczos, viewport_poc::dynamics::EigenSolverKind::Subspace] {
                                        ui.selectable_value(&mut e.method, m, trs(m.label()));
                                    }
                                });
                            ui.end_row();
                            ui.label(tr("Shift \u{3c3} (rad\u{b2}/s\u{b2})"));
                            ui.horizontal_wrapped(|ui| {
                                let mut auto = e.shift.is_none();
                                if ui.checkbox(&mut auto, tr("Auto")).changed() {
                                    e.shift = if auto { None } else { Some(0.0) };
                                }
                                if let Some(sh) = &mut e.shift {
                                    ui.add(egui::DragValue::new(sh).speed(0.1));
                                }
                            });
                            ui.end_row();
                            ui.label(trs(if e.method == viewport_poc::dynamics::EigenSolverKind::Lanczos { "Restarts (max)" } else { "Iterations (max)" }));
                            ui.add(egui::DragValue::new(&mut e.max_iterations).range(1..=5000));
                            ui.end_row();
                            ui.label(tr("Convergence tolerance"));
                            ui.add(egui::DragValue::new(&mut e.tolerance).speed(1e-9).range(1e-14..=1e-2));
                            ui.end_row();
                        });
                    }
                    ui.label(theme::small(tr("Mass: Structure Type (self weight), Nodal Masses, Loads to Masses. RS cases run it automatically. Sturm-sequence check after every run (missed modes are re-solved); Lanczos falls back to subspace if it does not converge.")));
                }
                DynTool::BucklingControl => {
                    let mut on = c.buckling.is_some();
                    ui.checkbox(&mut on, tr("Perform linear buckling analysis"));
                    if !on {
                        c.buckling = None;
                    } else if c.buckling.is_none() {
                        c.buckling = Some(BucklingControl {
                            n_modes: 4,
                            positive_only: true,
                            terms: vec![BucklingTerm { case: first_case, factor: 1.0, constant: false }],
                        });
                    }
                    if let Some(b) = &mut c.buckling {
                        egui::Grid::new("p6_bk").num_columns(2).show(ui, |ui| {
                            ui.label(tr("Number of modes"));
                            ui.add(egui::DragValue::new(&mut b.n_modes).range(1..=100));
                            ui.end_row();
                            ui.label(tr("Load factor range"));
                            ui.horizontal_wrapped(|ui| {
                                ui.radio_value(&mut b.positive_only, true, tr("Positive only"));
                                ui.radio_value(&mut b.positive_only, false, tr("Both"));
                            });
                            ui.end_row();
                        });
                        ui.strong(tr("Load cases"));
                        let mut rm = None;
                        egui::Grid::new("p6_bk_t").num_columns(4).show(ui, |ui| {
                            for (i, t) in b.terms.iter_mut().enumerate() {
                                case_combo(ui, ("p6_bk_c", i), &cases, &mut t.case);
                                ui.add(egui::DragValue::new(&mut t.factor).speed(0.05));
                                // Not wrapped: in the 4-column grid the
                                // cell was so narrow the labels broke per
                                // letter (polish-round dialog sweep).
                                ui.horizontal(|ui| {
                                    ui.radio_value(&mut t.constant, false, tr("Variable"));
                                    ui.radio_value(&mut t.constant, true, tr("Constant"));
                                });
                                if ui.small_button(tr("Delete")).clicked() {
                                    rm = Some(i);
                                }
                                ui.end_row();
                            }
                        });
                        if let Some(i) = rm {
                            b.terms.remove(i);
                        }
                        if ui.button(tr("Add case")).clicked() {
                            b.terms.push(BucklingTerm { case: first_case, factor: 1.0, constant: false });
                        }
                    }
                    ui.label(theme::small(tr("(K + K_G(constant) + \u{3bb}\u{b7}K_G(variable))\u{b7}\u{3c6} = 0; axial forces from a linear solve of each case.")));
                }
                DynTool::PDeltaControl => {
                    let mut on = c.p_delta.is_some();
                    ui.checkbox(&mut on, tr("Perform P-Delta analysis"));
                    if !on {
                        c.p_delta = None;
                    } else if c.p_delta.is_none() {
                        c.p_delta = Some(PDeltaControl { terms: vec![(first_case, 1.0)], ..Default::default() });
                    }
                    if let Some(p) = &mut c.p_delta {
                        egui::Grid::new("p6_pd").num_columns(2).show(ui, |ui| {
                            ui.label(tr("Number of iterations"));
                            ui.add(egui::DragValue::new(&mut p.max_iterations).range(1..=100));
                            ui.end_row();
                            ui.label(tr("Convergence tolerance (displacement norm)"));
                            ui.add(egui::DragValue::new(&mut p.tolerance).speed(1e-6).range(1e-12..=0.1));
                            ui.end_row();
                        });
                        ui.strong(tr("P-Delta combination"));
                        let mut rm = None;
                        egui::Grid::new("p6_pd_t").num_columns(3).show(ui, |ui| {
                            for (i, t) in p.terms.iter_mut().enumerate() {
                                case_combo(ui, ("p6_pd_c", i), &cases, &mut t.0);
                                ui.add(egui::DragValue::new(&mut t.1).speed(0.05));
                                if ui.small_button(tr("Delete")).clicked() {
                                    rm = Some(i);
                                }
                                ui.end_row();
                            }
                        });
                        if let Some(i) = rm {
                            p.terms.remove(i);
                        }
                        if ui.button(tr("Add case")).clicked() {
                            p.terms.push((first_case, 1.0));
                        }
                    }
                    ui.label(theme::small(tr("Iterates the member axial forces of the combination; every static case is then solved with K + K_G(N) (superposition stays exact).")));
                }
                DynTool::VibrationModes | DynTool::BucklingModes => {
                    let (list, k) = if d.tool == DynTool::VibrationModes {
                        (&mode_list, ActiveResult::Mode)
                    } else {
                        (&buck_list, ActiveResult::Buckling)
                    };
                    if list.is_empty() {
                        ui.label(tr("No current mode results \u{2014} define the analysis control and run the analysis."));
                    }
                    egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                        for (i, l) in list.iter().enumerate() {
                            let sel = kind == k && active == i as u32;
                            if ui.selectable_label(sel, theme::mono(l)).clicked() && !sel {
                                select = Some((k, i as u32));
                            }
                        }
                    });
                    ui.checkbox(&mut animate, tr("Animate"));
                    ui.label(theme::small(tr("Shapes are normalised for display (10 % of the model size at deformation scale \u{d7}100).")));
                }
            }
            ui.separator();
            let out = theme::ok_apply_cancel_footer(
                ui,
                !matches!(d.tool, DynTool::VibrationModes | DynTool::BucklingModes),
            );
            apply = out.ok || out.apply;
            close = out.ok || out.cancel;
        });
    app.display.animate_modes = animate;
    if let Some((k, i)) = select {
        app.project.set_active_dynamic(k, i);
        app.display.mode = viewport_poc::display::ResultViewMode::Deformed;
    }
    if apply {
        if let Some(e) = &d.points_error {
            app.messages.push(AppMessage::error(trf!(
                "Spectrum points: {e}",
                "反应谱数据点：{e}"
            )));
        } else {
            let ctl = d.ctl.clone();
            app.commit_prop(d.tool.label().to_string(), move |m| {
                m.edit_loads(|l| l.analysis = ctl)
            });
        }
    }
    if open && !close {
        app.p6.draft = Some(d);
    }
}

// ── Tables ───────────────────────────────────────────────────────────────

/// Spectrum function table (model data).
pub(crate) fn model_rows(model: &EditModel) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let c = model.analysis_control();
    let h = vec![
        s("ID"),
        s("Name"),
        s("Source"),
        s("Damping"),
        s("Points"),
        s("Sa max (g)"),
        s("T at Sa max (s)"),
        s("T last (s)"),
    ];
    let rows = c
        .spectra
        .iter()
        .map(|f| {
            let (mut sm, mut tm) = (0.0, 0.0);
            for p in &f.points {
                if p[1] > sm {
                    sm = p[1];
                    tm = p[0];
                }
            }
            vec![
                f.id.to_string(),
                f.name.clone(),
                s(f.source.label()),
                fmt_num(f.damping),
                f.points.len().to_string(),
                fmt_num(sm),
                fmt_num(tm),
                fmt_num(f.points.last().map_or(0.0, |p| p[0])),
            ]
        })
        .collect();
    (h, rows)
}

/// P6 result tables.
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
    let dy = &an.dynamics;
    let e = |v: f64| format!("{v:.4e}");
    let p = |v: f64| format!("{:.2}", 100.0 * v);
    match kind {
        T::Eigenvalue => {
            let Some(m) = &dy.modal else {
                return (
                    vec![s(
                        "(no eigenvalue analysis — Analysis \u{2192} Eigenvalue Analysis Control)",
                    )],
                    Vec::new(),
                );
            };
            let h = vec![
                s("Mode"),
                s("Frequency (rad/s)"),
                s("Frequency (cycle/s)"),
                s("Period (s)"),
                s("Eigenvalue \u{3c9}\u{b2}"),
                s("Tolerance"),
            ];
            let rows = (0..m.omega.len())
                .map(|i| {
                    vec![
                        (i + 1).to_string(),
                        format!("{:.4}", m.omega[i]),
                        format!("{:.4}", m.frequency[i]),
                        format!("{:.4}", m.period[i]),
                        e(m.omega[i] * m.omega[i]),
                        if m.converged {
                            s("converged")
                        } else {
                            s("NOT converged")
                        },
                    ]
                })
                .collect::<Vec<_>>();
            let mut rows = rows;
            rows.push(vec![
                s("Solver"),
                format!("{:?}", m.method),
                trf!("{} step(s)", "{} 步", m.iterations),
                trf!("{} restart(s)", "重启 {} 次", m.restarts),
                String::new(),
                String::new(),
            ]);
            if let Some(st) = m.sturm {
                rows.push(vec![
                    s("Sturm check"),
                    trf!("{} below \u{3c3}", "{} 个低于 σ", st.count),
                    trf!("{} found", "找到 {} 个", st.found),
                    String::new(),
                    e(st.shift),
                    if st.passed() {
                        if st.retries > 0 {
                            trf!(
                                "passed ({:?}, {} re-run(s))",
                                "通过（{:?}，重新运行 {} 次）",
                                st.method,
                                st.retries
                            )
                        } else {
                            s("passed")
                        }
                    } else {
                        trf!("{} MISSED", "遗漏 {} 个", st.missing())
                    },
                ]);
            }
            (h, rows)
        }
        T::Participation => {
            let Some(m) = &dy.modal else {
                return (vec![s("(no eigenvalue analysis)")], Vec::new());
            };
            let mut h = vec![s("Mode")];
            for d in ["TRAN-X", "TRAN-Y", "TRAN-Z", "ROTN-X", "ROTN-Y", "ROTN-Z"] {
                h.push(trf!("{d} mass (%)", "{d} 质量（%）"));
                h.push(trf!("{d} sum (%)", "{d} 累计（%）"));
            }
            let mut rows: Vec<Vec<String>> = (0..m.omega.len())
                .map(|i| {
                    let mut r = vec![(i + 1).to_string()];
                    for d in 0..6 {
                        r.push(p(m.mass_ratio(i, d)));
                        r.push(p(m.cumulative_ratio(i, d)));
                    }
                    r
                })
                .collect();
            let mut tot = vec![s("Total mass")];
            for &tm in &m.total_mass {
                tot.push(e(tm));
                tot.push(String::new());
            }
            rows.push(tot);
            let mut g = vec![s("\u{393} mode 1")];
            if let Some(pf) = m.participation.first() {
                for v in pf {
                    g.push(e(*v));
                    g.push(String::new());
                }
            }
            rows.push(g);
            (h, rows)
        }
        T::BucklingFactor => {
            let Some(b) = &dy.buckling else {
                return (
                    vec![s(
                        "(no buckling analysis — Analysis \u{2192} Buckling Analysis Control)",
                    )],
                    Vec::new(),
                );
            };
            let h = vec![s("Mode"), s("Critical load factor \u{3bb}"), s("Converged")];
            let rows = b
                .factors
                .iter()
                .enumerate()
                .map(|(i, f)| {
                    vec![
                        (i + 1).to_string(),
                        format!("{f:.5}"),
                        s(if b.converged { "yes" } else { "no" }),
                    ]
                })
                .collect();
            (h, rows)
        }
        T::ResultDisplacement => {
            let u = model.settings().units;
            let mut h = vec![s("Node"), s("Load"), s("Type")];
            for (n, q) in [
                ("DX", Quantity::Length),
                ("DY", Quantity::Length),
                ("DZ", Quantity::Length),
                ("RX", Quantity::Rotation),
                ("RY", Quantity::Rotation),
                ("RZ", Quantity::Rotation),
            ] {
                h.push(u.header(n, q));
            }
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
                let k = kind.label();
                let gov = |side| kind.is_envelope().then_some((c.combination.0, side));
                match &c.min {
                    Some(mn) => {
                        sets.push((
                            c.name.clone(),
                            trf!("{k} max", "{k} 最大"),
                            &c.result,
                            gov(viewport_poc::envelope::EnvelopeSide::Max),
                        ));
                        sets.push((
                            c.name.clone(),
                            trf!("{k} min", "{k} 最小"),
                            mn,
                            gov(viewport_poc::envelope::EnvelopeSide::Min),
                        ));
                    }
                    None => sets.push((
                        c.name.clone(),
                        s(k),
                        &c.result,
                        gov(viewport_poc::envelope::EnvelopeSide::Max),
                    )),
                }
            }
            for r in &dy.spectrum {
                sets.push((r.name.clone(), s("RS"), &r.result, None));
            }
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
            for n in ["DX", "DY", "DZ", "RX", "RY", "RZ"] {
                h.push(format!("Gov {n}"));
            }
            let mut rows = Vec::new();
            for (ni, node) in model.nodes().iter().enumerate() {
                for (name, ty, r, set_gov) in &sets {
                    let mut row = vec![node.id.0.to_string(), name.clone(), ty.clone()];
                    for a in 0..6 {
                        let v = r.displacements.get(6 * ni + a).copied().unwrap_or(0.0);
                        let q = if a < 3 {
                            Quantity::Length
                        } else {
                            Quantity::Rotation
                        };
                        row.push(fmt_num(u.to_display(q, v)));
                    }
                    // PP2a governing columns (envelope sets only).
                    for a in 0..6 {
                        row.push(match set_gov {
                            Some((id, side)) => viewport_poc::envelope::governing_source(
                                model,
                                an,
                                viewport_poc::edit_model::LoadCaseId(*id),
                                viewport_poc::envelope::ResultComponent::Displacement {
                                    node: ni,
                                    dof: a,
                                },
                                *side,
                            )
                            .map(|g| super::results_view::governing_label(&g))
                            .unwrap_or_else(|| "-".into()),
                            None => "-".into(),
                        });
                    }
                    rows.push(row);
                }
            }
            (h, rows)
        }
        T::InfluenceLine | T::MovingTracer => super::p7::result_rows(app, kind),
        T::TendonLoss | T::CsHistory => super::p8::result_rows(app, kind),
        T::CableForce | T::UlfResult => super::p10::result_rows(app, kind),
        T::BackwardCable | T::BackwardCamber | T::BackwardResidual | T::CableTuning => {
            super::p10b::result_rows(app, kind)
        }
        _ => (Vec::new(), Vec::new()),
    }
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

#[cfg(debug_assertions)]
fn demo_frame(app: &mut ViewportApp) -> Vec<u32> {
    let (m, tops) = viewport_poc::dynamics::p6_demo_frame();
    app.project.load_model("P6 demo frame".into(), m);
    app.history.clear();
    app.rebuild_scene();
    tops
}

/// `NX_P6_DEMO=<scenario>` (debug builds only): `modes`, `participation`,
/// `buckling`, `spectrum`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    use viewport_poc::dynamics::{
        BucklingControl, BucklingTerm, EigenControl, Gb50011Params, RsCase,
    };
    use viewport_poc::edit_model::{LoadCaseId, NodalLoadSpec, NodeId};
    use viewport_poc::loads::NodalMass;
    let Ok(scenario) = std::env::var("NX_P6_DEMO") else {
        return;
    };
    let tops = demo_frame(app);
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    let gb = Gb50011Params::default();
    app.commit_prop("Demo P6 control".into(), |m| {
        m.set_active_case(LoadCaseId(0))?;
        m.set_case_self_weight(LoadCaseId(0), true)?;
        for &n in &tops {
            m.set_nodal_load(
                NodeId(n),
                NodalLoadSpec::new(0.0, 0.0, -400.0e3, 0.0, 0.0, 0.0),
            )?;
        }
        m.edit_loads(|l| {
            for &n in &tops {
                l.masses.push(NodalMass {
                    node: n,
                    m: [8000.0, 8000.0, 0.0, 0.0, 0.0, 0.0],
                });
            }
            let a = &mut l.analysis;
            a.eigen = Some(EigenControl {
                n_modes: 12,
                ..Default::default()
            });
            a.buckling = Some(BucklingControl {
                n_modes: 4,
                positive_only: true,
                terms: vec![BucklingTerm {
                    case: 0,
                    factor: 1.0,
                    constant: false,
                }],
            });
            a.spectra.push(SpectrumFunction {
                id: 1,
                name: "GB50011 8deg II-1".into(),
                points: gb50011_curve(&gb),
                damping: 0.05,
                source: SpectrumSource::Gb50011(gb),
            });
            a.rs_cases.push(RsCase {
                id: 1,
                name: "RX".into(),
                function: 1,
                dirs: [1.0, 0.0, 0.0],
                scale: 1.0,
                method: ModalRule::Cqc,
                dir_combination: DirCombination::Srss,
            });
            a.rs_cases.push(RsCase {
                id: 2,
                name: "RZ".into(),
                function: 1,
                dirs: [0.0, 0.0, 1.0],
                scale: 1.0,
                method: ModalRule::Cqc,
                dir_combination: DirCombination::Srss,
            });
        })
    });
    app.run_solve();
    app.module = crate::ui::module::WorkModule::Results;
    if let Some(t) = crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Results)
    {
        app.nx_tab = t;
    }
    app.display.show_undeformed = true;
    app.display.show_node_labels = false;
    app.display.deformation_scale = 200.0;
    app.camera.zoom(0.55);
    app.display.mode = viewport_poc::display::ResultViewMode::Deformed;
    match scenario.as_str() {
        "modes" => {
            app.project.set_active_dynamic(ActiveResult::Mode, 0);
            app.table_kind = TableKind::Eigenvalue;
            app.open_dyn_tool(DynTool::VibrationModes);
        }
        "participation" => {
            app.project.set_active_dynamic(ActiveResult::Mode, 2);
            app.table_kind = TableKind::Participation;
        }
        "buckling" => {
            app.project.set_active_dynamic(ActiveResult::Buckling, 0);
            app.table_kind = TableKind::BucklingFactor;
            app.open_dyn_tool(DynTool::BucklingModes);
        }
        "spectrum" => {
            app.project.set_active_dynamic(ActiveResult::Spectrum, 1);
            app.table_kind = TableKind::ResultReaction;
            app.open_dyn_tool(DynTool::SpectrumFunctions);
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_points_accepts_separators_and_rejects_garbage() {
        let p = parse_points("0, 0.1\n0.5\t0.25\n# c\n\n3 0.05").unwrap();
        assert_eq!(p, vec![[0.0, 0.1], [0.5, 0.25], [3.0, 0.05]]);
        assert!(parse_points("0, x").is_err());
        assert!(parse_points("1 2 3").is_err());
        for t in DynTool::ALL {
            assert!(!t.label().is_empty());
        }
    }
}
