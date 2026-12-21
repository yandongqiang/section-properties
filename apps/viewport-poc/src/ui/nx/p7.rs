//! Civil NX roadmap phase P7: moving load — Moving Load Code (China JTG
//! D60-2015), Traffic Line Lanes, Vehicles (JTG lane load / 550 kN vehicle
//! plus user lane loads / axle trains), Moving Load Cases, Moving Load
//! Analysis Control (impact factor μ, 1.2·Pk, longitudinal reduction),
//! Influence Lines (viewport + table), Moving Tracer (critical position
//! drawn in the viewport, concurrent result selectable), the lanes overlay
//! and the moving-load tables.
//!
//! Input lives in `LoadsData::moving`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).

use crate::ui::dock::DockableWindow;
use egui;

use structural_analysis::moving::ResponseComponent;
use viewport_poc::app_state::{ActiveResult, AnalysisStatus, AppMessage};
use viewport_poc::edit_model::{EditModel, MemberId};
use viewport_poc::moving::{
    ImpactMode, JtgClass, JtgD60Settings, LaneDirection, MovingLoadCase, MovingLoadData,
    TracerLoad, TrafficLane, Vehicle, VehicleKind, lane_point,
};

use super::super::theme;
use super::p2::fmt_num;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// P7 tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MovingTool {
    Code,
    Lanes,
    Vehicles,
    Cases,
    Control,
    InfluenceLines,
    Tracer,
}

impl MovingTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [MovingTool; 7] = [
        MovingTool::Code,
        MovingTool::Lanes,
        MovingTool::Vehicles,
        MovingTool::Cases,
        MovingTool::Control,
        MovingTool::InfluenceLines,
        MovingTool::Tracer,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            MovingTool::Code => "Moving Load Code",
            MovingTool::Lanes => "Traffic Line Lanes",
            MovingTool::Vehicles => "Vehicles",
            MovingTool::Cases => "Moving Load Cases",
            MovingTool::Control => "Moving Load Analysis Control",
            MovingTool::InfluenceLines => "Influence Lines",
            MovingTool::Tracer => "Moving Tracer",
        }
    }

    const fn is_result(self) -> bool {
        matches!(self, MovingTool::InfluenceLines | MovingTool::Tracer)
    }
}

/// A response component picked in the IL / tracer dialogs (model ids).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CompSel {
    /// 0 = reaction, 1 = displacement, 2 = beam force.
    pub kind: u8,
    /// Node id (reaction / displacement) or element id (beam force).
    pub id: u32,
    /// 0..6 (Fx Fy Fz Mx My Mz / Dx … Rz).
    pub dof: usize,
    /// Beam force at the j end.
    pub end_j: bool,
}

impl Default for CompSel {
    fn default() -> Self {
        Self {
            kind: 2,
            id: 1,
            dof: 5,
            end_j: false,
        }
    }
}

const KIND_LABELS: [&str; 3] = ["Reaction", "Displacement", "Beam force"];
const FORCE_LABELS: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
const DISP_LABELS: [&str; 6] = ["Dx", "Dy", "Dz", "Rx", "Ry", "Rz"];
const BEAM_LABELS: [&str; 6] = [
    "Axial", "Shear-y", "Shear-z", "Torsion", "Moment-y", "Moment-z",
];

impl CompSel {
    pub fn resolve(&self, model: &EditModel) -> Option<ResponseComponent> {
        Some(match self.kind {
            0 => ResponseComponent::Reaction {
                node: model.nodes().iter().position(|n| n.id.0 == self.id)?,
                dof: self.dof,
            },
            1 => ResponseComponent::Displacement {
                node: model.nodes().iter().position(|n| n.id.0 == self.id)?,
                dof: self.dof,
            },
            _ => ResponseComponent::MemberForce {
                member: model.member_index(MemberId(self.id))?,
                index: self.dof + if self.end_j { 6 } else { 0 },
            },
        })
    }

    pub fn label(&self) -> String {
        match self.kind {
            0 => trf!(
                "Reaction N{} {}",
                "反力 N{} {}",
                self.id,
                FORCE_LABELS[self.dof]
            ),
            1 => trf!(
                "Displacement N{} {}",
                "位移 N{} {}",
                self.id,
                DISP_LABELS[self.dof]
            ),
            _ => trf!(
                "Beam E{} {} ({})",
                "梁单元 E{} {}（{}）",
                self.id,
                BEAM_LABELS[self.dof],
                if self.end_j { "J" } else { "I" }
            ),
        }
    }
}

/// Influence line shown in the viewport.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IlView {
    pub lane: u32,
    pub comp: CompSel,
}

/// Dialog draft.
#[derive(Debug, Clone)]
pub struct MvDraft {
    pub tool: MovingTool,
    pub data: MovingLoadData,
    pub sel: usize,
    pub members_text: String,
    pub axles_text: String,
    pub error: Option<String>,
    pub il_lane: u32,
    pub comp: CompSel,
    pub tr_case: u32,
    pub tr_max: bool,
}

pub struct P7State {
    pub draft: Option<MvDraft>,
    /// Pin the dialog to the top-right corner (screenshot scenarios).
    pub pin_right: bool,
    pub il: Option<IlView>,
    pub show_lanes: bool,
}

impl Default for P7State {
    fn default() -> Self {
        Self {
            draft: None,
            pin_right: false,
            il: None,
            show_lanes: true,
        }
    }
}

/// Parse an element list: `1to10, 12 15-18`.
pub(crate) fn parse_ids(t: &str) -> Result<Vec<u32>, String> {
    let mut out = Vec::new();
    for tok in t
        .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
        .filter(|s| !s.is_empty())
    {
        let tl = tok.to_ascii_lowercase();
        let range = tl.split_once("to").or_else(|| tl.split_once('-'));
        match range {
            Some((a, b)) => {
                let a: u32 = a
                    .trim()
                    .parse()
                    .map_err(|_| trf!("'{tok}' is not a range", "'{tok}' 不是范围"))?;
                let b: u32 = b
                    .trim()
                    .parse()
                    .map_err(|_| trf!("'{tok}' is not a range", "'{tok}' 不是范围"))?;
                if a <= b {
                    out.extend(a..=b);
                } else {
                    out.extend((b..=a).rev());
                }
            }
            None => out.push(
                tok.parse()
                    .map_err(|_| trf!("'{tok}' is not an element id", "'{tok}' 不是单元号"))?,
            ),
        }
    }
    Ok(out)
}

pub(crate) fn ids_to_text(v: &[u32]) -> String {
    let mut parts = Vec::new();
    let mut i = 0;
    while i < v.len() {
        let mut j = i;
        while j + 1 < v.len() && v[j + 1] == v[j] + 1 {
            j += 1;
        }
        parts.push(if j > i + 1 {
            format!("{}to{}", v[i], v[j])
        } else if j == i + 1 {
            format!("{} {}", v[i], v[j])
        } else {
            v[i].to_string()
        });
        i = j + 1;
    }
    parts.join(" ")
}

fn axles_to_text(a: &[[f64; 2]]) -> String {
    a.iter()
        .map(|x| format!("{}, {}", fmt_num(x[0]), fmt_num(x[1] / 1e3)))
        .collect::<Vec<_>>()
        .join("\n")
}

/// `spacing (m), load (kN)` per line.
pub(crate) fn parse_axles(t: &str) -> Result<Vec<[f64; 2]>, String> {
    let p = super::p6::parse_points(t)?;
    Ok(p.into_iter().map(|q| [q[0], q[1] * 1e3]).collect())
}

impl ViewportApp {
    pub(crate) fn open_moving_tool(&mut self, tool: MovingTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let data = model.moving().clone();
        let members_text = data
            .lanes
            .first()
            .map(|l| ids_to_text(&l.members))
            .unwrap_or_default();
        let axles_text = data
            .vehicles
            .first()
            .and_then(|v| match &v.kind {
                VehicleKind::UserTruck { axles } => Some(axles_to_text(axles)),
                _ => None,
            })
            .unwrap_or_default();
        let il_lane = self
            .p7
            .il
            .map(|v| v.lane)
            .or(data.lanes.first().map(|l| l.id))
            .unwrap_or(0);
        let comp = self.p7.il.map(|v| v.comp).unwrap_or_else(|| CompSel {
            id: model
                .members()
                .get(model.members().len() / 2)
                .map_or(1, |m| m.id.0),
            ..Default::default()
        });
        let tr_case = data.cases.first().map_or(0, |c| c.id);
        if tool.is_result() && self.project.analysis_status() != AnalysisStatus::Current {
            self.messages.push(AppMessage::info(tr(
                "Run the analysis to see moving-load results.",
            )));
        }
        self.p7.draft = Some(MvDraft {
            tool,
            data,
            sel: 0,
            members_text,
            axles_text,
            error: None,
            il_lane,
            comp,
            tr_case,
            tr_max: false,
        });
    }

    /// Run the moving tracer and show its concurrent result.
    pub(crate) fn run_tracer(&mut self, case: u32, comp: CompSel, maximize: bool) {
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        let Some(rc) = comp.resolve(model) else {
            self.messages.push(AppMessage::error(tr(
                "Moving tracer: the node / element does not exist",
            )));
            return;
        };
        let Some(a) = self.project.analysis_mut() else {
            self.messages.push(AppMessage::error(tr(
                "Moving tracer: run the analysis first",
            )));
            return;
        };
        let Some(tpl) = a.cases.first().map(|c| c.result.clone()) else {
            return;
        };
        let Some(mv) = a.moving.as_mut() else {
            self.messages.push(AppMessage::error(tr(
                "Moving tracer: no moving load case was analysed",
            )));
            return;
        };
        match mv.trace(case, rc, maximize, &tpl) {
            Ok(t) => {
                self.messages.push(AppMessage::info(trf!(
                    "Moving tracer: {} {} = {:.4e}",
                    "移动荷载追踪器：{} {} = {:.4e}",
                    viewport_poc::i18n::trs(comp.label()),
                    if maximize { "max" } else { "min" },
                    t.value
                )));
                mv.tracer = Some(t);
                self.project.set_active_dynamic(ActiveResult::Tracer, case);
            }
            Err(e) => self.messages.push(AppMessage::error(trf!(
                "Moving tracer: {e}",
                "移动荷载追踪器：{e}"
            ))),
        }
    }
}

pub(crate) fn comp_editor(ui: &mut egui::Ui, salt: &str, c: &mut CompSel) {
    ui.horizontal_wrapped(|ui| {
        egui::ComboBox::from_id_salt((salt, "kind"))
            .selected_text(trs(KIND_LABELS[c.kind as usize]))
            .show_ui(ui, |ui| {
                for (k, l) in KIND_LABELS.iter().enumerate() {
                    ui.selectable_value(&mut c.kind, k as u8, trs(*l));
                }
            });
        ui.label(trs(if c.kind == 2 { "Element" } else { "Node" }));
        ui.add(egui::DragValue::new(&mut c.id).range(0..=u32::MAX));
        let labels = match c.kind {
            0 => FORCE_LABELS,
            1 => DISP_LABELS,
            _ => BEAM_LABELS,
        };
        egui::ComboBox::from_id_salt((salt, "dof"))
            .selected_text(trs(labels[c.dof]))
            .show_ui(ui, |ui| {
                for (k, l) in labels.iter().enumerate() {
                    ui.selectable_value(&mut c.dof, k, trs(*l));
                }
            });
        if c.kind == 2 {
            ui.radio_value(&mut c.end_j, false, "I");
            ui.radio_value(&mut c.end_j, true, "J");
        }
    });
}

/// Small 2-D plot of an influence line.
fn status_label(ui: &mut egui::Ui, key: &str) {
    if let Some((_, _, st, src)) = JtgD60Settings::STATUS.iter().find(|r| r.0 == key) {
        let status = match st {
            viewport_poc::moving::CodeStatus::Verified => {
                design_codes::time_dependent::VerificationStatus::Verified
            }
            viewport_poc::moving::CodeStatus::VerifiedSecondary => {
                design_codes::time_dependent::VerificationStatus::VerifiedSecondary
            }
            viewport_poc::moving::CodeStatus::Partial => {
                design_codes::time_dependent::VerificationStatus::Partial
            }
        };
        theme::status_badge(ui, status, Some(src));
    } else {
        ui.label("");
    }
}

/// Item-column label wrapped to a fixed width (UI-leftovers sweep: the
/// one-line items pushed the Moving Load Code dialog past 1280 px).
fn item(ui: &mut egui::Ui, text: impl Into<egui::WidgetText>) {
    ui.scope(|ui| {
        ui.set_max_width(230.0);
        ui.add(egui::Label::new(text).wrap());
    });
}

/// Value-column note wrapped to the width of the editors.
fn note(ui: &mut egui::Ui, text: impl Into<egui::WidgetText>) {
    ui.scope(|ui| {
        ui.set_max_width(260.0);
        ui.add(egui::Label::new(text).wrap());
    });
}

fn num(ui: &mut egui::Ui, v: &mut f64, speed: f64) -> bool {
    ui.add(egui::DragValue::new(v).speed(speed).max_decimals(4))
        .changed()
}

/// Editable JTG D60 values with per-row code-default reset and status.
pub(crate) fn code_settings_editor(ui: &mut egui::Ui, s: &mut JtgD60Settings) {
    let def = JtgD60Settings::default();
    egui::Grid::new("p7_code_edit").num_columns(4).striped(true).show(ui, |ui| {
        ui.strong(tr("Item"));
        ui.strong(tr("Value (code default editable)"));
        ui.strong(tr("Status"));
        ui.strong("");
        ui.end_row();

        item(ui, tr("Lane load qk, Class I (kN/m)"));
        num(ui, &mut s.qk, 0.1);
        status_label(ui, "qk");
        if theme::reset_button_hover(ui, s.qk != def.qk, "Reset to the JTG D60-2015 value") {
            s.qk = def.qk;
        }
        ui.end_row();

        item(ui, tr("Pk (kN): L0 \u{2264} a \u{2192} P1, L0 \u{2265} b \u{2192} P2, linear between"));
        ui.vertical(|ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label("a");
                num(ui, &mut s.pk_span_lo, 0.5);
                ui.label("m  P1");
                num(ui, &mut s.pk_lo, 1.0);
            });
            ui.horizontal_wrapped(|ui| {
                ui.label("b");
                num(ui, &mut s.pk_span_hi, 0.5);
                ui.label("m  P2");
                num(ui, &mut s.pk_hi, 1.0);
            });
        });
        status_label(ui, "pk");
        let pk_ch = (s.pk_lo, s.pk_hi, s.pk_span_lo, s.pk_span_hi) != (def.pk_lo, def.pk_hi, def.pk_span_lo, def.pk_span_hi);
        if theme::reset_button_hover(ui, pk_ch, "Reset to the JTG D60-2015 value") {
            (s.pk_lo, s.pk_hi, s.pk_span_lo, s.pk_span_hi) = (def.pk_lo, def.pk_hi, def.pk_span_lo, def.pk_span_hi);
        }
        ui.end_row();

        item(ui, tr("Class II / Class I ratio (qk and Pk)"));
        num(ui, &mut s.class_ii_ratio, 0.01);
        status_label(ui, "ii");
        if theme::reset_button_hover(ui, s.class_ii_ratio != def.class_ii_ratio, "Reset to the JTG D60-2015 value") {
            s.class_ii_ratio = def.class_ii_ratio;
        }
        ui.end_row();

        item(ui, tr("Pk factor for shear effects"));
        num(ui, &mut s.pk_shear_factor, 0.01);
        status_label(ui, "shear");
        if theme::reset_button_hover(ui, s.pk_shear_factor != def.pk_shear_factor, "Reset to the JTG D60-2015 value") {
            s.pk_shear_factor = def.pk_shear_factor;
        }
        ui.end_row();

        item(ui, tr("Multi-lane factors \u{3be}1 \u{2026} \u{3be}8"));
        // Two fixed rows of four: a wrapped row inside the grid cell
        // overlapped the next row once the (Chinese) label column grew.
        ui.vertical(|ui| {
            for (row, chunk) in s.lane_factors.chunks_mut(4).enumerate() {
                ui.horizontal_wrapped(|ui| {
                    for (k, v) in chunk.iter_mut().enumerate() {
                        ui.label(format!("{}:", row * 4 + k + 1));
                        num(ui, v, 0.01);
                    }
                });
            }
        });
        status_label(ui, "lanes");
        if theme::reset_button_hover(ui, s.lane_factors != def.lane_factors, "Reset to the JTG D60-2015 value") {
            s.lane_factors = def.lane_factors;
        }
        ui.end_row();

        item(ui, tr("Longitudinal reduction (L0 \u{2265} m \u{2192} factor)"));
        ui.vertical(|ui| {
            let mut del = None;
            for (i, r) in s.longitudinal.iter_mut().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    num(ui, &mut r[0], 1.0);
                    ui.label("\u{2192}");
                    num(ui, &mut r[1], 0.005);
                    if ui.small_button(tr("Del")).clicked() {
                        del = Some(i);
                    }
                });
            }
            if let Some(i) = del {
                s.longitudinal.remove(i);
            }
            if ui.small_button(tr("Add row")).clicked() {
                let last = s.longitudinal.last().copied().unwrap_or([150.0, 1.0]);
                s.longitudinal.push([last[0] + 200.0, last[1]]);
            }
        });
        status_label(ui, "long");
        if theme::reset_button_hover(ui, s.longitudinal != def.longitudinal, "Reset to the JTG D60-2015 value") {
            s.longitudinal = def.longitudinal.clone();
        }
        ui.end_row();

        item(ui, tr("Impact \u{3bc} = a\u{b7}ln f \u{2212} b (f1 \u{2264} f \u{2264} f2)"));
        ui.vertical(|ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label("a");
                num(ui, &mut s.mu_a, 0.001);
                ui.label("b");
                num(ui, &mut s.mu_b, 0.001);
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("f1 (Hz)"));
                num(ui, &mut s.mu_f_lo, 0.1);
                ui.label(tr("\u{3bc} below"));
                num(ui, &mut s.mu_lo, 0.01);
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("f2 (Hz)"));
                num(ui, &mut s.mu_f_hi, 0.1);
                ui.label(tr("\u{3bc} above"));
                num(ui, &mut s.mu_hi, 0.01);
            });
        });
        status_label(ui, "mu");
        let mu_ch = [s.mu_a, s.mu_b, s.mu_f_lo, s.mu_f_hi, s.mu_lo, s.mu_hi] != [def.mu_a, def.mu_b, def.mu_f_lo, def.mu_f_hi, def.mu_lo, def.mu_hi];
        if theme::reset_button_hover(ui, mu_ch, "Reset to the JTG D60-2015 value") {
            (s.mu_a, s.mu_b, s.mu_f_lo, s.mu_f_hi, s.mu_lo, s.mu_hi) = (def.mu_a, def.mu_b, def.mu_f_lo, def.mu_f_hi, def.mu_lo, def.mu_hi);
        }
        ui.end_row();

        for key in ["place", "l0"] {
            if let Some((_, label, _, _)) = JtgD60Settings::STATUS.iter().find(|r| r.0 == key) {
                item(ui, trs(*label));
                note(ui, theme::small(if key == "l0" { "per moving load case (auto / manual)" } else { "rule (not a value)" }));
                status_label(ui, key);
                ui.label("");
                ui.end_row();
            }
        }
        item(ui, tr("Vehicle load 550 kN"));
        note(ui, theme::small(tr("30/120/120/140/140 kN, 3.0+1.4+7.0+1.4 m \u{2014} define a User vehicle to change")));
        theme::status_badge(ui, design_codes::time_dependent::VerificationStatus::VerifiedSecondary, None);
        ui.label("");
        ui.end_row();
        item(ui, tr("Manual \u{3bc}"));
        note(ui, theme::small(tr("Analysis \u{2192} Moving Load Analysis Control \u{2192} Fixed \u{3bc}")));
        ui.label("");
        ui.label("");
        ui.end_row();
    });
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                !s.is_default(),
                egui::Button::new(tr("Reset all to JTG D60-2015")),
            )
            .clicked()
        {
            *s = JtgD60Settings::default();
        }
        if !s.is_default() {
            ui.label(theme::small(tr(
                "Modified from the code defaults (saved with the project).",
            )));
        }
    });
    for e in s.validate() {
        ui.colored_label(egui::Color32::from_rgb(220, 90, 70), e);
    }
}

/// Influence-line plot.  PP2a: `markers` are `(s, load N)` axle
/// positions drawn on the line (animation linkage), and hovering
/// shows the ordinate readout at the cursor station.
pub(crate) fn il_plot(ui: &mut egui::Ui, s: &[f64], eta: &[f64], markers: &[(f64, f64)]) {
    let (rect, response) = ui.allocate_exact_size(
        egui::vec2(ui.available_width().min(420.0), 140.0),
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
    if s.len() < 2 {
        return;
    }
    let smax = s[s.len() - 1].max(1e-9);
    let emax = eta.iter().fold(0.0f64, |a, v| a.max(v.abs())).max(1e-30);
    let mid = rect.center().y;
    let to = |x: f64, e: f64| {
        egui::pos2(
            rect.left() + 8.0 + (rect.width() - 16.0) * (x / smax) as f32,
            mid - (rect.height() * 0.42) * (e / emax) as f32,
        )
    };
    p.line_segment(
        [to(0.0, 0.0), to(smax, 0.0)],
        egui::Stroke::new(1.0_f32, vis.weak_text_color()),
    );
    let pts: Vec<egui::Pos2> = s.iter().zip(eta).map(|(x, e)| to(*x, *e)).collect();
    p.add(egui::Shape::line(
        pts,
        egui::Stroke::new(2.0_f32, vis.hyperlink_color),
    ));
    // PP2a axle markers at their current stations.
    let axle_col = egui::Color32::from_rgb(220, 40, 200);
    for &(ms, load) in markers {
        if ms < 0.0 || ms > smax {
            continue;
        }
        let e = structural_analysis::moving::ordinate(s, eta, ms);
        let top = to(ms, e);
        let base = to(ms, 0.0);
        p.line_segment([base, top], egui::Stroke::new(1.5_f32, axle_col));
        p.circle_filled(top, 3.5, axle_col);
        if load != 0.0 {
            p.text(
                top + egui::vec2(0.0, -4.0),
                egui::Align2::CENTER_BOTTOM,
                format!("{:.0} kN", load / 1e3),
                egui::FontId::proportional(9.0),
                axle_col,
            );
        }
    }
    let font = egui::FontId::proportional(10.0);
    let (lo, hi) = eta
        .iter()
        .fold((0.0f64, 0.0f64), |(a, b), v| (a.min(*v), b.max(*v)));
    p.text(
        rect.left_top() + egui::vec2(3.0, 3.0),
        egui::Align2::LEFT_TOP,
        trf!("max {:.4e}  min {:.4e}", "最大 {:.4e}  最小 {:.4e}", hi, lo),
        font.clone(),
        vis.text_color(),
    );
    p.text(
        rect.right_bottom() - egui::vec2(3.0, 3.0),
        egui::Align2::RIGHT_BOTTOM,
        format!("s (m) 0 – {}", fmt_num(smax)),
        font.clone(),
        vis.text_color(),
    );
    // PP2a hover readout: station + ordinate under the cursor.
    if let Some(pos) = response.hover_pos() {
        let frac = ((pos.x - rect.left() - 8.0) / (rect.width() - 16.0)).clamp(0.0, 1.0);
        let ms = frac as f64 * smax;
        let e = structural_analysis::moving::ordinate(s, eta, ms);
        let top = to(ms, e);
        p.line_segment(
            [to(ms, 0.0), top],
            egui::Stroke::new(1.0_f32, vis.warn_fg_color),
        );
        p.circle_stroke(top, 4.0, egui::Stroke::new(1.5_f32, vis.warn_fg_color));
        p.text(
            rect.left_bottom() + egui::vec2(3.0, -3.0),
            egui::Align2::LEFT_BOTTOM,
            trf!(
                "s = {:.2} m, \u{3b7} = {:.4e}",
                "s = {:.2} m，η = {:.4e}",
                ms,
                e
            ),
            font,
            vis.warn_fg_color,
        );
    }
}

/// P7 dialog window.
pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p7.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close) = (false, false);
    let mut show_il: Option<IlView> = None;
    let mut trace: Option<(u32, CompSel, bool)> = None;
    let mut select: Option<(ActiveResult, u32)> = None;
    let selected_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let current = app.project.analysis_status() == AnalysisStatus::Current;
    let moving_res = app
        .project
        .analysis
        .as_ref()
        .filter(|_| current)
        .and_then(|a| a.moving.as_ref());
    let mut show_lanes = app.p7.show_lanes;
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_p7_moving_r", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(960.0, 140.0));
    if app.p7.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 140.0));
    }
    let read_only = matches!(d.tool, MovingTool::InfluenceLines | MovingTool::Tracer);
    let is_result = d.tool.is_result();
    win.dockable(ctx, egui::Id::unique(("nx_p7_moving_r", d.tool.label())), trs(d.tool.label())).open(&mut open)
        .show_scrolled_footer(ctx, read_only, |ui| {
            let data = &mut d.data;
            match d.tool {
                MovingTool::Code => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Moving load code"));
                        egui::ComboBox::from_id_salt("p7_code")
                            .selected_text(trs(data.code.label()))
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut data.code, viewport_poc::moving::MovingCode::JtgD60_2015, tr("China JTG D60-2015"));
                            });
                    });
                    code_settings_editor(ui, &mut data.settings);
                    let errs = data.settings.validate();
                    d.error = errs.first().cloned();
                    ui.label(theme::small(tr("Units are SI internally (N, m). Other codes (AASHTO, Eurocode, …) are not implemented.")));
                }
                MovingTool::Lanes => {
                    let mut new_sel = None;
                    ui.horizontal_wrapped(|ui| {
                        for (i, l) in data.lanes.iter().enumerate() {
                            if ui.selectable_label(d.sel == i, trs(&l.name)).clicked() {
                                new_sel = Some(i);
                            }
                        }
                    });
                    if let Some(i) = new_sel {
                        d.sel = i;
                        d.members_text = ids_to_text(&data.lanes[i].members);
                    }
                    ui.horizontal_wrapped(|ui| {
                        if ui.button(tr("Add lane")).clicked() {
                            let id = MovingLoadData::next_id(data.lanes.iter().map(|l| l.id));
                            let members = if selected_members.is_empty() {
                                model.members().iter().map(|m| m.id.0).collect()
                            } else {
                                selected_members.clone()
                            };
                            d.members_text = ids_to_text(&members);
                            data.lanes.push(TrafficLane {
                                id,
                                name: trf!("Lane {id}", "车道 {id}"),
                                members,
                                eccentricity: 0.0,
                                width: 3.5,
                                direction: LaneDirection::Both,
                                subdivisions: 4,
                            });
                            d.sel = data.lanes.len() - 1;
                        }
                        if ui.add_enabled(d.sel < data.lanes.len(), egui::Button::new(tr("Delete lane"))).clicked() {
                            let id = data.lanes[d.sel].id;
                            data.lanes.remove(d.sel);
                            for c in &mut data.cases {
                                c.lanes.retain(|l| *l != id);
                            }
                            d.sel = 0;
                            d.members_text = data.lanes.first().map(|l| ids_to_text(&l.members)).unwrap_or_default();
                        }
                    });
                    if let Some(l) = data.lanes.get_mut(d.sel) {
                        // Polish round (item 2): form rows — in a Grid the
                        // wrapped "From selection" button overlapped the
                        // eccentricity row; the element field now leaves room
                        // for the button on the same line.
                        let lw = theme::form_label_width(ui);
                        theme::form_row(ui, lw, tr("Name"), |ui| {
                            ui.add(egui::TextEdit::singleline(&mut l.name).desired_width(f32::INFINITY));
                        });
                        theme::form_row(ui, lw, tr("Elements (travel order)"), |ui| {
                            let btn = egui::Button::new(tr("From selection"));
                            let btn_w = ui
                                .painter()
                                .layout_no_wrap(tr("From selection").to_string(), egui::TextStyle::Button.resolve(ui.style()), egui::Color32::WHITE)
                                .size()
                                .x
                                + 2.0 * ui.spacing().button_padding.x;
                            let field_w = (ui.available_width() - btn_w - ui.spacing().item_spacing.x - 4.0).max(80.0);
                            if ui.add(egui::TextEdit::singleline(&mut d.members_text).desired_width(field_w)).changed() {
                                match parse_ids(&d.members_text) {
                                    Ok(v) => {
                                        l.members = v;
                                        d.error = None;
                                    }
                                    Err(e) => d.error = Some(e),
                                }
                            }
                            if ui.add_enabled(!selected_members.is_empty(), btn).clicked() {
                                l.members = selected_members.clone();
                                d.members_text = ids_to_text(&l.members);
                            }
                        });
                        theme::form_row(ui, lw, tr("Eccentricity (m)"), |ui| {
                            ui.add(egui::DragValue::new(&mut l.eccentricity).speed(0.05));
                        });
                        theme::form_row(ui, lw, tr("Lane width (m)"), |ui| {
                            ui.add(egui::DragValue::new(&mut l.width).speed(0.05).range(0.1..=20.0));
                        });
                        theme::form_row(ui, lw, tr("Direction"), |ui| {
                            egui::ComboBox::from_id_salt("p7_dir").selected_text(trs(l.direction.label())).show_ui(ui, |ui| {
                                for k in LaneDirection::ALL {
                                    ui.selectable_value(&mut l.direction, k, trs(k.label()));
                                }
                            });
                        });
                        theme::form_row(ui, lw, tr("Stations per element"), |ui| {
                            ui.add(egui::DragValue::new(&mut l.subdivisions).range(1..=50));
                        });
                    }
                    ui.checkbox(&mut show_lanes, tr("Show lanes in the viewport"));
                    ui.label(theme::small(
                        tr("Eccentricity is horizontal, positive to the left of the first element's direction (+Z for a lane along +X). The lane adds the torque e·P about the element axis. Lateral distribution (influence surfaces) is a placeholder."),
                    ));
                }
                MovingTool::Vehicles => {
                    let mut new_sel = None;
                    ui.horizontal_wrapped(|ui| {
                        for (i, v) in data.vehicles.iter().enumerate() {
                            if ui.selectable_label(d.sel == i, trs(&v.name)).clicked() {
                                new_sel = Some(i);
                            }
                        }
                    });
                    if let Some(i) = new_sel {
                        d.sel = i;
                        if let VehicleKind::UserTruck { axles } = &data.vehicles[i].kind {
                            d.axles_text = axles_to_text(axles);
                        }
                    }
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Add:"));
                        let add = |name: &str, kind: VehicleKind, data: &mut MovingLoadData| {
                            let id = MovingLoadData::next_id(data.vehicles.iter().map(|v| v.id));
                            data.vehicles.push(Vehicle { id, name: name.into(), kind });
                            data.vehicles.len() - 1
                        };
                        if ui.button(tr("JTG lane I")).clicked() {
                            d.sel = add("CH-CD (Class I)", VehicleKind::JtgLane { class: JtgClass::I }, data);
                        }
                        if ui.button(tr("JTG lane II")).clicked() {
                            d.sel = add("CH-CD (Class II)", VehicleKind::JtgLane { class: JtgClass::II }, data);
                        }
                        if ui.button(tr("JTG 550 kN vehicle")).clicked() {
                            d.sel = add("CH-CL (550 kN)", VehicleKind::JtgTruck, data);
                        }
                        if ui.button(tr("User lane")).clicked() {
                            d.sel = add("User lane", VehicleKind::UserLane { q: 10.0e3, p: 300.0e3, p_shear: 360.0e3 }, data);
                        }
                        if ui.button(tr("User vehicle")).clicked() {
                            let axles = vec![[0.0, 100.0e3], [4.0, 200.0e3]];
                            d.axles_text = axles_to_text(&axles);
                            d.sel = add("User vehicle", VehicleKind::UserTruck { axles }, data);
                        }
                    });
                    if ui.add_enabled(d.sel < data.vehicles.len(), egui::Button::new(tr("Delete vehicle"))).clicked() {
                        data.vehicles.remove(d.sel);
                        d.sel = 0;
                    }
                    if let Some(v) = data.vehicles.get_mut(d.sel) {
                        ui.separator();
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("Name"));
                            ui.text_edit_singleline(&mut v.name);
                        });
                        ui.label(theme::small(v.kind.label()));
                        match &mut v.kind {
                            VehicleKind::JtgLane { class } => {
                                ui.horizontal_wrapped(|ui| {
                                    ui.radio_value(class, JtgClass::I, trs(JtgClass::I.label()));
                                    ui.radio_value(class, JtgClass::II, trs(JtgClass::II.label()));
                                });
                                let mut l0: f64 = ctx.data(|m| m.get_temp(egui::Id::unique("p7_l0"))).unwrap_or(30.0);
                                ui.horizontal_wrapped(|ui| {
                                    ui.label(tr("Preview for L0 (m)"));
                                    ui.add(egui::DragValue::new(&mut l0).speed(0.5).range(0.0..=2000.0));
                                });
                                ctx.data_mut(|m| m.insert_temp(egui::Id::unique("p7_l0"), l0));
                                let c = match class {
                                    JtgClass::I => design_codes::jtg_d60::HighwayClass::I,
                                    JtgClass::II => design_codes::jtg_d60::HighwayClass::II,
                                };
                                let prm = data.settings.to_params();
                                let (q, p) = prm.lane_load(c, l0);
                                ui.label(theme::mono(trf!(
                                    "qk = {} kN/m   Pk = {} kN   (shear: {}·Pk = {} kN)", "qk = {} kN/m   Pk = {} kN   （剪力：{}·Pk = {} kN）",
                                    fmt_num(q),
                                    fmt_num(p),
                                    fmt_num(prm.pk_shear_factor),
                                    fmt_num(prm.pk_shear_factor * p)
                                )));
                                ui.label(theme::small(tr("Values from Load \u{2192} Moving Load Code (editable).")));
                            }
                            VehicleKind::JtgTruck => {
                                egui::Grid::new("p7_truck").num_columns(3).striped(true).show(ui, |ui| {
                                    ui.strong(tr("Axle"));
                                    ui.strong(tr("Offset from front (m)"));
                                    ui.strong(tr("Load (kN)"));
                                    ui.end_row();
                                    for (i, (o, p)) in design_codes::jtg_d60::STANDARD_TRUCK.iter().enumerate() {
                                        ui.label((i + 1).to_string());
                                        ui.label(trs(fmt_num(*o)));
                                        ui.label(trs(fmt_num(*p)));
                                        ui.end_row();
                                    }
                                });
                                ui.label(theme::small(tr("Total 550 kN, length 15 m, wheel track 1.8 m (lateral position: placeholder).")));
                            }
                            VehicleKind::UserLane { q, p, p_shear } => {
                                egui::Grid::new("p7_ul").num_columns(2).show(ui, |ui| {
                                    for (lbl, v, k) in [("Uniform q (kN/m)", q, 1e3), ("Concentrated P (kN)", p, 1e3), ("P for shear (kN)", p_shear, 1e3)] {
                                        ui.label(trs(lbl));
                                        let mut kv = *v / k;
                                        if ui.add(egui::DragValue::new(&mut kv).speed(1.0).range(0.0..=1e6)).changed() {
                                            *v = kv * k;
                                        }
                                        ui.end_row();
                                    }
                                });
                            }
                            VehicleKind::UserTruck { axles } => {
                                ui.label(tr("Axles: spacing from previous axle (m), load (kN) — one per line"));
                                if ui.add(egui::TextEdit::multiline(&mut d.axles_text).desired_rows(5).code_editor()).changed() {
                                    match parse_axles(&d.axles_text) {
                                        Ok(a) if !a.is_empty() => {
                                            *axles = a;
                                            d.error = None;
                                        }
                                        Ok(_) => d.error = Some("at least one axle".into()),
                                        Err(e) => d.error = Some(e),
                                    }
                                }
                                let total: f64 = axles.iter().map(|a| a[1]).sum::<f64>() / 1e3;
                                ui.label(theme::small(trf!("{} axles, total {} kN", "{} 个车轴，总重 {} kN", axles.len(), fmt_num(total))));
                            }
                        }
                    }
                }
                MovingTool::Cases => {
                    let mut new_sel = None;
                    ui.horizontal_wrapped(|ui| {
                        for (i, c) in data.cases.iter().enumerate() {
                            if ui.selectable_label(d.sel == i, trs(&c.name)).clicked() {
                                new_sel = Some(i);
                            }
                        }
                    });
                    if let Some(i) = new_sel {
                        d.sel = i;
                    }
                    ui.horizontal_wrapped(|ui| {
                        if ui
                            .add_enabled(!data.vehicles.is_empty() && !data.lanes.is_empty(), egui::Button::new(tr("Add case")))
                            .clicked()
                        {
                            let id = MovingLoadData::next_id(data.cases.iter().map(|c| c.id));
                            let n = data.lanes.len() as u32;
                            data.cases.push(MovingLoadCase {
                                id,
                                name: format!("MV{id}"),
                                vehicle: data.vehicles[0].id,
                                lanes: data.lanes.iter().map(|l| l.id).collect(),
                                min_lanes: 1,
                                max_lanes: n.max(1),
                                scale: 1.0,
                                span: 0.0,
                                lane_factors: true,
                            });
                            d.sel = data.cases.len() - 1;
                        }
                        if ui.add_enabled(d.sel < data.cases.len(), egui::Button::new(tr("Delete case"))).clicked() {
                            data.cases.remove(d.sel);
                            d.sel = 0;
                        }
                    });
                    let vehicles: Vec<(u32, String)> = data.vehicles.iter().map(|v| (v.id, v.name.clone())).collect();
                    let lanes: Vec<(u32, String)> = data.lanes.iter().map(|l| (l.id, l.name.clone())).collect();
                    if let Some(c) = data.cases.get_mut(d.sel) {
                        egui::Grid::new("p7_case").num_columns(2).show(ui, |ui| {
                            ui.label(tr("Name"));
                            ui.text_edit_singleline(&mut c.name);
                            ui.end_row();
                            ui.label(tr("Vehicle"));
                            let vn = vehicles.iter().find(|v| v.0 == c.vehicle).map(|v| v.1.clone()).unwrap_or_default();
                            egui::ComboBox::from_id_salt("p7_cv").selected_text(trs(vn)).show_ui(ui, |ui| {
                                for (id, n) in &vehicles {
                                    ui.selectable_value(&mut c.vehicle, *id, trs(n));
                                }
                            });
                            ui.end_row();
                            ui.label(tr("Lanes"));
                            ui.horizontal_wrapped(|ui| {
                                for (id, n) in &lanes {
                                    let mut on = c.lanes.contains(id);
                                    if ui.checkbox(&mut on, trs(n)).changed() {
                                        if on {
                                            c.lanes.push(*id);
                                        } else {
                                            c.lanes.retain(|x| x != id);
                                        }
                                    }
                                }
                            });
                            ui.end_row();
                            ui.label(tr("Loaded lanes min / max"));
                            ui.horizontal_wrapped(|ui| {
                                ui.add(egui::DragValue::new(&mut c.min_lanes).range(1..=8));
                                ui.add(egui::DragValue::new(&mut c.max_lanes).range(1..=8));
                            });
                            ui.end_row();
                            ui.label(tr("Scale factor"));
                            ui.add(egui::DragValue::new(&mut c.scale).speed(0.05));
                            ui.end_row();
                            ui.label(tr("Computed span L0"));
                            ui.vertical(|ui| {
                                let mut auto = c.span <= 0.0;
                                ui.horizontal_wrapped(|ui| {
                                    if ui.radio_value(&mut auto, true, tr("Auto (longest span on the lanes)")).changed() {
                                        c.span = 0.0;
                                    }
                                    if ui.radio_value(&mut auto, false, tr("Manual")).changed() && c.span <= 0.0 {
                                        c.span = 30.0;
                                    }
                                });
                                if !auto {
                                    ui.horizontal_wrapped(|ui| {
                                        ui.label("L0 (m)");
                                        ui.add(egui::DragValue::new(&mut c.span).speed(0.5).range(0.01..=5000.0));
                                    });
                                }
                                if let Some(r) = moving_res.and_then(|m| m.case(c.id)) {
                                    ui.label(theme::small(trf!("Last analysis used L0 = {} m", "上次分析采用 L0 = {} m", fmt_num(r.l0))));
                                }
                                ui.label(theme::small(tr("Auto rule: JTG B01-2014 \u{a7}7.0.7 (max computed span) \u{2014} verified (secondary)")));
                            });
                            ui.end_row();
                            ui.label(tr("Multi-lane factors"));
                            ui.checkbox(&mut c.lane_factors, tr("Apply \u{3be}k (values in Moving Load Code)"));
                            ui.end_row();
                        });
                    }
                    ui.label(theme::small(
                        tr("Lane loads use only adverse influence areas + Pk at the peak; vehicles are moved exactly over every station (both directions per lane setting). Envelopes are component-wise; the tracer gives concurrent forces."),
                    ));
                }
                MovingTool::Control => {
                    let ctl = &mut data.control;
                    ui.strong(tr("Impact factor (JTG D60-2015 §4.3.2)"));
                    let mut mode = match ctl.impact {
                        ImpactMode::None => 0,
                        ImpactMode::JtgMode => 1,
                        ImpactMode::JtgFrequency { .. } => 2,
                        ImpactMode::Fixed { .. } => 3,
                    };
                    let prev = mode;
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(&mut mode, 0, tr("None"));
                        ui.radio_value(&mut mode, 1, tr("From eigen mode"));
                        ui.radio_value(&mut mode, 2, tr("From frequency"));
                        ui.radio_value(&mut mode, 3, tr("Fixed \u{3bc}"));
                    });
                    if mode != prev {
                        ctl.impact = match mode {
                            0 => ImpactMode::None,
                            1 => ImpactMode::JtgMode,
                            2 => ImpactMode::JtgFrequency { f: 3.0 },
                            _ => ImpactMode::Fixed { mu: 0.3 },
                        };
                    }
                    match &mut ctl.impact {
                        ImpactMode::JtgMode => {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(tr("Mode number"));
                                ui.add(egui::DragValue::new(&mut ctl.impact_mode).range(1..=100));
                            });
                            ui.label(theme::small(tr("Needs Analysis \u{2192} Eigenvalue Analysis Control. Pick the vertical bending mode.")));
                        }
                        ImpactMode::JtgFrequency { f } => {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(tr("f (Hz)"));
                                ui.add(egui::DragValue::new(f).speed(0.05).range(0.01..=100.0));
                                ui.label(theme::mono(format!(
                                    "\u{3bc} = {:.4}",
                                    data.settings.to_params().impact_factor(*f)
                                )));
                            });
                        }
                        ImpactMode::Fixed { mu } => {
                            ui.add(egui::DragValue::new(mu).speed(0.01).range(0.0..=2.0));
                        }
                        ImpactMode::None => {}
                    }
                    ui.separator();
                    ui.checkbox(&mut ctl.pk_shear_reactions, trf!("Apply {}\u{b7}Pk to support reactions (always applied to member shear)", "支座反力采用 {}·Pk（构件剪力始终采用）", fmt_num(data.settings.pk_shear_factor)));
                    ui.checkbox(&mut ctl.longitudinal, tr("Longitudinal reduction (table in Moving Load Code)"));
                    ui.label(theme::small(tr("Results: max / min of reactions, displacements and beam end forces, selectable in the result list; RS and moving cases can be added to load combinations (Load \u{2192} Combination type).")));
                }
                MovingTool::InfluenceLines | MovingTool::Tracer => {
                    let lanes: Vec<(u32, String)> = model.moving().lanes.iter().map(|l| (l.id, l.name.clone())).collect();
                    if d.tool == MovingTool::InfluenceLines {
                        let ln = lanes.iter().find(|l| l.0 == d.il_lane).map(|l| l.1.clone()).unwrap_or_else(|| "(none)".into());
                        egui::ComboBox::from_label(tr("Lane")).selected_text(trs(ln)).show_ui(ui, |ui| {
                            for (id, n) in &lanes {
                                ui.selectable_value(&mut d.il_lane, *id, trs(n));
                            }
                        });
                    } else {
                        let cases: Vec<(u32, String)> = model.moving().cases.iter().map(|c| (c.id, c.name.clone())).collect();
                        let cn = cases.iter().find(|c| c.0 == d.tr_case).map(|c| c.1.clone()).unwrap_or_else(|| "(none)".into());
                        egui::ComboBox::from_label(tr("Moving load case")).selected_text(trs(cn)).show_ui(ui, |ui| {
                            for (id, n) in &cases {
                                ui.selectable_value(&mut d.tr_case, *id, trs(n));
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            ui.radio_value(&mut d.tr_max, true, tr("Max"));
                            ui.radio_value(&mut d.tr_max, false, tr("Min"));
                        });
                    }
                    comp_editor(ui, "p7_comp", &mut d.comp);
                    let rc = d.comp.resolve(model);
                    if rc.is_none() {
                        ui.label(theme::small(tr("The node / element does not exist.")).color(ui.visuals().warn_fg_color));
                    }
                    match (moving_res, rc) {
                        (Some(mv), Some(rc)) => {
                            if d.tool == MovingTool::InfluenceLines {
                                if let Some(l) = mv.lanes.iter().find(|l| l.id == d.il_lane) {
                                    let ci = rc.index(l.table.n_nodes);
                                    // PP2a: axle markers from the
                                    // moving-load animation frame.
                                    let markers: Vec<(f64, f64)> = app
                                        .capture
                                        .moving_frame()
                                        .map(|f| {
                                            f.axles
                                                .iter()
                                                .map(|a| (a.s, a.load))
                                                .collect()
                                        })
                                        .unwrap_or_default();
                                    il_plot(ui, &l.table.s(), &l.table.line(ci), &markers);
                                    if let Some(f) = app.capture.moving_frame()
                                        && let Some(li) =
                                            mv.lanes.iter().position(|x| x.id == d.il_lane)
                                        && let Some(v) = mv.frame_response(&f, li, rc)
                                    {
                                        ui.label(theme::small(trf!(
                                            "Animation frame: front s = {:.2} m, current value = {:.4e} (this lane)",
                                            "动画帧：车头 s = {:.2} m，当前量值 = {:.4e}（本车道）",
                                            f.front_s,
                                            v
                                        )));
                                    }
                                    if ui.button(tr("Show in viewport")).clicked() {
                                        show_il = Some(IlView { lane: d.il_lane, comp: d.comp });
                                    }
                                } else {
                                    ui.label(theme::small(tr("This lane is not used by any moving load case (no influence line computed).")));
                                }
                            } else {
                                if let Some(c) = mv.case(d.tr_case) {
                                    let v = if d.tr_max { &c.max } else { &c.min };
                                    let ci = rc.index(l_nodes(v));
                                    let val = flat(v, ci);
                                    ui.label(theme::mono(trf!("Envelope {}: {:.4e}", "包络 {}：{:.4e}", if d.tr_max { "max" } else { "min" }, val)));
                                }
                                if ui.button(tr("Trace")).clicked() {
                                    trace = Some((d.tr_case, d.comp, d.tr_max));
                                }
                                if let Some(t) = &mv.tracer {
                                    ui.label(theme::small(trf!(
                                        "Last trace: value {:.4e}, lanes loaded {}, lane factor {:.2}", "上次追踪：数值 {:.4e}，加载车道 {}，车道系数 {:.2}",
                                        t.value,
                                        t.arrangement.lanes.len(),
                                        t.arrangement.lane_factor
                                    )));
                                    if ui.button(tr("Show concurrent result")).clicked() {
                                        select = Some((ActiveResult::Tracer, t.case));
                                    }
                                }
                            }
                            ui.separator();
                            ui.horizontal_wrapped(|ui| {
                                for c in &mv.cases {
                                    if ui.small_button(trf!("{} max", "{} 最大", c.name)).clicked() {
                                        select = Some((ActiveResult::MovingMax, c.id));
                                    }
                                    if ui.small_button(trf!("{} min", "{} 最小", c.name)).clicked() {
                                        select = Some((ActiveResult::MovingMin, c.id));
                                    }
                                }
                            });
                        }
                        (None, _) => {
                            ui.label(theme::small(tr("No current moving-load result: define moving load cases and run the analysis.")));
                        }
                        _ => {}
                    }
                    ui.label(theme::small(tr("Influence surfaces (plate decks) are not implemented.")));
                }
            }
            if let Some(e) = &d.error {
                ui.label(theme::small(e.as_str()).color(ui.visuals().warn_fg_color));
            }
        }, Some(|ui: &mut egui::Ui| {
            let out = theme::ok_apply_cancel_footer(ui, !is_result);
            apply = out.ok || out.apply;
            close = out.ok || out.cancel;
        }));
    app.p7.show_lanes = show_lanes;
    if let Some(v) = show_il {
        app.p7.il = Some(v);
    }
    if let Some((c, comp, mx)) = trace {
        app.run_tracer(c, comp, mx);
    }
    if let Some((k, id)) = select {
        app.project.set_active_dynamic(k, id);
    }
    if apply && d.error.is_none() {
        let data = d.data.clone();
        let ok = app.commit_prop(
            trf!(
                "{} edited",
                "{} 已编辑",
                viewport_poc::i18n::trs(d.tool.label())
            ),
            |m| m.edit_loads(|l| l.moving = data),
        );
        if !ok {
            close = false;
        }
    }
    if open && !close {
        app.p7.draft = Some(d);
    }
}

fn l_nodes(r: &structural_analysis::FrameAnalysisResult3D) -> usize {
    r.n_nodes
}

fn flat(r: &structural_analysis::FrameAnalysisResult3D, i: usize) -> f64 {
    let n6 = 6 * r.n_nodes;
    if i < n6 {
        r.displacements[i]
    } else if i < 2 * n6 {
        r.reactions[i - n6]
    } else {
        let k = i - 2 * n6;
        r.member_end_forces.get(k / 12).map_or(0.0, |f| f[k % 12])
    }
}

// ── Viewport overlays ──────────────────────────────────────────────────

/// Node sequence of a lane's element chain (model coordinates).
fn lane_nodes(model: &EditModel, lane: &TrafficLane) -> Vec<[f64; 3]> {
    let ends: Vec<(u32, u32)> = lane
        .members
        .iter()
        .filter_map(|&m| {
            model
                .members()
                .iter()
                .find(|x| x.id.0 == m)
                .map(|x| (x.node_i.0, x.node_j.0))
        })
        .collect();
    if ends.is_empty() {
        return Vec::new();
    }
    let mut cur = ends[0].0;
    if ends.len() > 1 && (ends[0].0 == ends[1].0 || ends[0].0 == ends[1].1) {
        cur = ends[0].1;
    }
    let mut seq = vec![cur];
    for &(a, b) in &ends {
        let next = if a == cur { b } else { a };
        seq.push(next);
        cur = next;
    }
    seq.iter()
        .filter_map(|id| {
            model
                .nodes()
                .iter()
                .find(|n| n.id.0 == *id)
                .map(|n| [n.x, n.y, n.z])
        })
        .collect()
}

fn offset(p: [f64; 3], dir: [f64; 3], e: f64) -> [f64; 3] {
    // Horizontal perpendicular `dir x up` side, matching
    // `moving::lane_point` (PP2a: was a vertical offset, a Z-up
    // migration leftover).
    let n = [dir[1], -dir[0], 0.0];
    let nn = (n[0] * n[0] + n[1] * n[1]).sqrt();
    if nn < 1e-12 {
        return p;
    }
    [p[0] + e * n[0] / nn, p[1] + e * n[1] / nn, p[2]]
}

fn model_extent(model: &EditModel) -> f64 {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for n in model.nodes() {
        for (d, v) in [n.x, n.y, n.z].into_iter().enumerate() {
            lo[d] = lo[d].min(v);
            hi[d] = hi[d].max(v);
        }
    }
    let d: f64 = (0..3).map(|i| (hi[i] - lo[i]).powi(2)).sum::<f64>().sqrt();
    if d.is_finite() && d > 0.0 { d } else { 1.0 }
}

/// Lanes, the shown influence line and the tracer loads (painter).
/// Envelope diagram segment: element end points and (max, min) at i / j.
type EnvSeg = ([f64; 3], [f64; 3], [f64; 2], [f64; 2]);

pub fn draw_overlays(app: &ViewportApp, rect: egui::Rect, painter: &egui::Painter, w: f64, h: f64) {
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let proj = |p: [f64; 3]| {
        app.camera
            .project(p, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    };
    let lane_col = egui::Color32::from_rgba_unmultiplied(240, 170, 40, 200);
    let lane_fill = egui::Color32::from_rgba_unmultiplied(240, 170, 40, 40);
    let font = egui::FontId::proportional(11.0);
    if app.p7.show_lanes {
        // Lanes usually start at the same station: stagger the name labels
        // (one text row per lane) so parallel lanes don't print on top of
        // each other.
        let mut placed_labels: Vec<egui::Rect> = Vec::new();
        for lane in &model.moving().lanes {
            let pts = lane_nodes(model, lane);
            if pts.len() < 2 {
                continue;
            }
            let mut centre = Vec::new();
            for k in 0..pts.len() {
                let a = pts[k.saturating_sub(1)];
                let b = pts[(k + 1).min(pts.len() - 1)];
                let dir = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                let c = offset(pts[k], dir, lane.eccentricity);
                let l = offset(pts[k], dir, lane.eccentricity + lane.width / 2.0);
                let r = offset(pts[k], dir, lane.eccentricity - lane.width / 2.0);
                centre.push((proj(c), proj(l), proj(r)));
            }
            for w2 in centre.windows(2) {
                if let ((Some(c0), Some(l0), Some(r0)), (Some(c1), Some(l1), Some(r1))) =
                    (w2[0], w2[1])
                {
                    painter.add(egui::Shape::convex_polygon(
                        vec![l0, l1, r1, r0],
                        lane_fill,
                        egui::Stroke::NONE,
                    ));
                    painter.line_segment([l0, l1], egui::Stroke::new(1.0_f32, lane_col));
                    painter.line_segment([r0, r1], egui::Stroke::new(1.0_f32, lane_col));
                    painter.add(egui::Shape::dashed_line(
                        &[c0, c1],
                        egui::Stroke::new(1.5_f32, lane_col),
                        6.0,
                        4.0,
                    ));
                }
            }
            if let (Some(c), _, _) = centre[0] {
                if viewport_poc::display::quality().label_plates {
                    crate::ui::labels::text(
                        painter,
                        c + egui::vec2(-6.0, -6.0),
                        egui::Align2::RIGHT_BOTTOM,
                        lane.name.clone(),
                        font.clone(),
                        lane_col,
                        crate::ui::labels::PRIO_LANE,
                    );
                } else {
                    let galley = painter.layout_no_wrap(lane.name.clone(), font.clone(), lane_col);
                    let size = galley.size();
                    let mut r = egui::Rect::from_min_size(
                        c + egui::vec2(-6.0 - size.x, -6.0 - size.y),
                        size,
                    );
                    while placed_labels.iter().any(|q| q.expand(1.0).intersects(r)) {
                        r = r.translate(egui::vec2(0.0, -(size.y + 2.0)));
                    }
                    placed_labels.push(r);
                    painter.galley(r.min, galley, lane_col);
                }
            }
            // Travel direction arrow at the start.
            if let ((Some(a), _, _), (Some(b), _, _)) = (centre[0], centre[1]) {
                let d = (b - a).normalized() * 14.0;
                let tip = a + d * 1.6;
                let col = egui::Stroke::new(2.0_f32, lane_col);
                painter.arrow(a, tip - a, col);
                if lane.direction == LaneDirection::Both {
                    painter.arrow(tip, a - tip, col);
                }
            }
        }
    }
    let current = app.project.analysis_status() == AnalysisStatus::Current;
    let Some(mv) = app
        .project
        .analysis
        .as_ref()
        .filter(|_| current)
        .and_then(|a| a.moving.as_ref())
    else {
        return;
    };
    let ext = model_extent(model);
    // Influence line: ordinates drawn along +Z (up) over the lane centre.
    if let Some(v) = app.p7.il
        && let (Some(l), Some(rc)) = (
            mv.lanes.iter().find(|l| l.id == v.lane),
            v.comp.resolve(model),
        )
    {
        let ci = rc.index(l.table.n_nodes);
        let eta = l.table.line(ci);
        let emax = eta.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        if emax > 0.0 {
            let scale = 0.12 * ext / emax;
            let pos_c = egui::Color32::from_rgb(60, 140, 255);
            let neg_c = egui::Color32::from_rgb(235, 70, 70);
            let mut prev: Option<egui::Pos2> = None;
            for (st, e) in l.table.stations.iter().zip(&eta) {
                let Some(base) = lane_point(l, st.s) else {
                    continue;
                };
                let top = [base[0], base[1], base[2] + scale * e];
                let (Some(b), Some(t)) = (proj(base), proj(top)) else {
                    continue;
                };
                let col = if *e >= 0.0 { pos_c } else { neg_c };
                painter.line_segment([b, t], egui::Stroke::new(1.0_f32, col.gamma_multiply(0.6)));
                if let Some(p) = prev {
                    painter.line_segment([p, t], egui::Stroke::new(2.0_f32, col));
                }
                prev = Some(t);
            }
            let (kmax, kmin) = (0..eta.len()).fold((0usize, 0usize), |(a, b), k| {
                (
                    if eta[k] > eta[a] { k } else { a },
                    if eta[k] < eta[b] { k } else { b },
                )
            });
            for (k, col) in [(kmax, pos_c), (kmin, neg_c)] {
                if let Some(base) = lane_point(l, l.table.stations[k].s)
                    && let Some(t) = proj([base[0], base[1], base[2] + scale * eta[k]])
                {
                    crate::ui::labels::text(
                        painter,
                        t + egui::vec2(4.0, -4.0),
                        egui::Align2::LEFT_BOTTOM,
                        format!("{:.4e}", eta[k]),
                        font.clone(),
                        col,
                        crate::ui::labels::PRIO_VALUE,
                    );
                }
            }
            painter.text(
                rect.min + egui::vec2(10.0, 30.0),
                egui::Align2::LEFT_TOP,
                trf!(
                    "Influence line: {} on {}",
                    "影响线：{}，位于 {}",
                    viewport_poc::i18n::trs(v.comp.label()),
                    l.name
                ),
                egui::FontId::proportional(13.0),
                pos_c,
            );
        }
    }
    // Moving-load envelope diagram (max / min of the vertical bending
    // moment along every lane element) for a selected MV result.
    let kind = app.project.active_result_kind();
    if matches!(kind, ActiveResult::MovingMax | ActiveResult::MovingMin)
        && let (Some(c), Some(r0)) = (
            mv.case(app.project.active_result_id().0),
            app.project.analysis_result(),
        )
    {
        let mut emax = 0.0f64;
        let mut segs: Vec<EnvSeg> = Vec::new();
        for (mi, m) in model.members().iter().enumerate() {
            let (Some(a), Some(b)) = (model.node(m.node_i), model.node(m.node_j)) else {
                continue;
            };
            // Vertical bending: Mz when local y is vertical, else My.
            let k = match r0.member_local_axes(mi) {
                Ok((_, y, _)) if y[1].abs() < 0.5 => 4,
                _ => 5,
            };
            let (fmx, fmn) = (&c.max.member_end_forces[mi], &c.min.member_end_forces[mi]);
            // Internal moment: −M at i, +M at j.
            let hi = [-fmn[k], fmx[k + 6]];
            let lo = [-fmx[k], fmn[k + 6]];
            emax = emax
                .max(hi[0].abs())
                .max(hi[1].abs())
                .max(lo[0].abs())
                .max(lo[1].abs());
            segs.push(([a.x, a.y, a.z], [b.x, b.y, b.z], hi, lo));
        }
        if emax > 0.0 {
            let scale = 0.12 * ext / emax;
            for (pa, pb, hi, lo) in &segs {
                for (v, col) in [
                    (hi, egui::Color32::from_rgb(235, 70, 70)),
                    (lo, egui::Color32::from_rgb(60, 140, 255)),
                ] {
                    // Sagging (positive) drawn downwards, as Civil NX.
                    let ta = [pa[0], pa[1], pa[2] - scale * v[0]];
                    let tb = [pb[0], pb[1], pb[2] - scale * v[1]];
                    if let (Some(a0), Some(a1), Some(b0), Some(b1)) =
                        (proj(*pa), proj(ta), proj(*pb), proj(tb))
                    {
                        painter.line_segment([a1, b1], egui::Stroke::new(2.0_f32, col));
                        painter.line_segment(
                            [a0, a1],
                            egui::Stroke::new(1.0_f32, col.gamma_multiply(0.5)),
                        );
                        painter.line_segment(
                            [b0, b1],
                            egui::Stroke::new(1.0_f32, col.gamma_multiply(0.5)),
                        );
                    }
                }
            }
            let (mut gmax, mut gmin) = (f64::NEG_INFINITY, f64::INFINITY);
            for (_, _, hi, lo) in &segs {
                gmax = gmax.max(hi[0]).max(hi[1]);
                gmin = gmin.min(lo[0]).min(lo[1]);
            }
            painter.text(
                    rect.min + egui::vec2(10.0, 30.0),
                    egui::Align2::LEFT_TOP,
                    trf!(
                        "Moving-load envelope {} (\u{3bc} = {:.4}): M max {:.1} kN\u{b7}m (red), M min {:.1} kN\u{b7}m (blue)", "移动荷载包络 {}（μ = {:.4}）：M 最大 {:.1} kN·m（红），M 最小 {:.1} kN·m（蓝）",
                        c.name,
                        c.mu,
                        gmax / 1e3,
                        gmin / 1e3
                    ),
                    egui::FontId::proportional(13.0),
                    egui::Color32::from_rgb(235, 70, 70),
                );
        }
    }
    // Moving tracer: critical vehicle / lane-load position.
    if app.project.active_result_kind() == ActiveResult::Tracer
        && let Some(t) = &mv.tracer
    {
        let col = egui::Color32::from_rgb(220, 40, 200);
        let pmax = t
            .loads
            .iter()
            .flat_map(|(_, v)| v.iter())
            .map(|x| match x {
                TracerLoad::Point { p, .. } => p.abs(),
                TracerLoad::Uniform { q, .. } => q.abs() * 5.0,
            })
            .fold(0.0f64, f64::max)
            .max(1e-9);
        let len = 0.08 * ext;
        for (li, loads) in &t.loads {
            let l = &mv.lanes[*li];
            for x in loads {
                match *x {
                    TracerLoad::Point { s, p } => {
                        if let Some(b) = lane_point(l, s) {
                            let top = [b[0], b[1], b[2] + len * (p.abs() / pmax).max(0.25)];
                            if let (Some(pb), Some(pt)) = (proj(b), proj(top)) {
                                painter.arrow(pt, pb - pt, egui::Stroke::new(2.5_f32, col));
                                crate::ui::labels::text(
                                    painter,
                                    pt,
                                    egui::Align2::CENTER_BOTTOM,
                                    format!("{:.0} kN", p / 1e3),
                                    font.clone(),
                                    col,
                                    crate::ui::labels::PRIO_VALUE,
                                );
                            }
                        }
                    }
                    TracerLoad::Uniform { a, b, q } => {
                        let n = (((b - a) / (ext / 60.0)).ceil() as usize).max(2);
                        let hq = len * 0.45;
                        let mut tops = Vec::new();
                        for k in 0..=n {
                            let s = a + (b - a) * k as f64 / n as f64;
                            if let Some(pb) = lane_point(l, s) {
                                let top = [pb[0], pb[1], pb[2] + hq];
                                if let (Some(p0), Some(p1)) = (proj(pb), proj(top)) {
                                    painter.arrow(
                                        p1,
                                        p0 - p1,
                                        egui::Stroke::new(1.0_f32, col.gamma_multiply(0.7)),
                                    );
                                    tops.push(p1);
                                }
                            }
                        }
                        if tops.len() > 1 {
                            painter.add(egui::Shape::line(
                                tops.clone(),
                                egui::Stroke::new(1.5_f32, col),
                            ));
                            crate::ui::labels::text(
                                painter,
                                tops[tops.len() / 2],
                                egui::Align2::CENTER_BOTTOM,
                                format!("{:.2} kN/m", q / 1e3),
                                font.clone(),
                                col,
                                crate::ui::labels::PRIO_VALUE,
                            );
                        }
                    }
                }
            }
        }
        let cname = mv.case(t.case).map(|c| c.name.clone()).unwrap_or_default();
        painter.text(
            rect.min + egui::vec2(10.0, 48.0),
            egui::Align2::LEFT_TOP,
            trf!(
                "Moving tracer: {} {} = {:.4e}  ({} lane(s), factor {:.2})",
                "移动荷载追踪器：{} {} = {:.4e}（{} 个车道，系数 {:.2}）",
                cname,
                if t.maximize { "max" } else { "min" },
                t.value,
                t.arrangement.lanes.len(),
                t.arrangement.lane_factor
            ),
            egui::FontId::proportional(13.0),
            col,
        );
    }
    // PP2a influence-line linkage: axle markers of the moving-load
    // animation frame on every loaded lane + the current value of
    // the linked component (capture dialog selection, falling back
    // to the viewport influence line).
    if let Some(frame) = app.capture.moving_frame() {
        let col = egui::Color32::from_rgb(220, 40, 200);
        let len = 0.08 * ext;
        let pmax = frame
            .axles
            .iter()
            .map(|a| a.load.abs())
            .fold(0.0f64, f64::max)
            .max(1e-9);
        for &li in &frame.lanes {
            let Some(l) = mv.lanes.get(li) else { continue };
            for a in &frame.axles {
                if let Some(b) = lane_point(l, a.s) {
                    let top = [b[0], b[1], b[2] + len * (a.load.abs() / pmax).max(0.25)];
                    if let (Some(pb), Some(pt)) = (proj(b), proj(top)) {
                        painter.arrow(pt, pb - pt, egui::Stroke::new(2.5_f32, col));
                        crate::ui::labels::text(
                            painter,
                            pt,
                            egui::Align2::CENTER_BOTTOM,
                            format!("{:.0} kN", a.load / 1e3),
                            font.clone(),
                            col,
                            crate::ui::labels::PRIO_VALUE,
                        );
                    }
                }
            }
        }
        // Current linked value on the selected lane.
        let (lane_id, comp) = match (app.capture.link_lane, app.p7.il) {
            (Some(id), _) => (Some(id), app.capture.link_comp),
            (None, Some(v)) => (Some(v.lane), v.comp),
            (None, None) => (None, app.capture.link_comp),
        };
        if let (Some(lane_id), Some(rc)) = (lane_id, comp.resolve(model))
            && let Some(li) = mv.lanes.iter().position(|l| l.id == lane_id)
            && let Some(v) = mv.frame_response(&frame, li, rc)
        {
            painter.text(
                rect.min + egui::vec2(10.0, 48.0),
                egui::Align2::LEFT_TOP,
                trf!(
                    "Influence linkage: front s = {:.2} m, {} = {:.4e} on {}",
                    "影响线联动：车头 s = {:.2} m，{} = {:.4e}（{}）",
                    frame.front_s,
                    viewport_poc::i18n::trs(comp.label()),
                    v,
                    mv.lanes[li].name
                ),
                egui::FontId::proportional(13.0),
                col,
            );
        }
    }
}

// ── Tables ─────────────────────────────────────────────────────────────

pub(crate) fn model_rows(
    model: &EditModel,
    kind: super::panes::TableKind,
) -> (Vec<String>, Vec<Vec<String>>) {
    use super::panes::TableKind as T;
    let d = model.moving();
    let s = |t: &str| t.to_string();
    match kind {
        T::TrafficLane => (
            vec![
                s("ID"),
                s("Lane"),
                s("Elements"),
                s("Eccentricity (m)"),
                s("Width (m)"),
                s("Direction"),
                s("Stations/elem"),
            ],
            d.lanes
                .iter()
                .map(|l| {
                    vec![
                        l.id.to_string(),
                        l.name.clone(),
                        ids_to_text(&l.members),
                        fmt_num(l.eccentricity),
                        fmt_num(l.width),
                        s(l.direction.label()),
                        l.subdivisions.to_string(),
                    ]
                })
                .collect(),
        ),
        T::Vehicle => (
            vec![s("ID"), s("Vehicle"), s("Type"), s("Definition")],
            d.vehicles
                .iter()
                .map(|v| {
                    let def = match &v.kind {
                        VehicleKind::JtgLane { class } => trf!(
                            "qk = {} kN/m, Pk(L0) {}",
                            "qk = {} kN/m，Pk(L0) {}",
                            if *class == JtgClass::I {
                                "10.5"
                            } else {
                                "7.875"
                            },
                            if *class == JtgClass::I {
                                "270–360 kN"
                            } else {
                                "202.5–270 kN"
                            }
                        ),
                        VehicleKind::JtgTruck => s("30/120/120/140/140 kN @ 3.0/1.4/7.0/1.4 m"),
                        VehicleKind::UserLane { q, p, p_shear } => trf!(
                            "q = {} kN/m, P = {} kN, P(shear) = {} kN",
                            "q = {} kN/m，P = {} kN，P(剪力) = {} kN",
                            fmt_num(q / 1e3),
                            fmt_num(p / 1e3),
                            fmt_num(p_shear / 1e3)
                        ),
                        VehicleKind::UserTruck { axles } => axles
                            .iter()
                            .map(|a| format!("{}@{}", fmt_num(a[1] / 1e3), fmt_num(a[0])))
                            .collect::<Vec<_>>()
                            .join(" "),
                    };
                    vec![v.id.to_string(), v.name.clone(), v.kind.label(), def]
                })
                .collect(),
        ),
        T::MovingCase => (
            vec![
                s("ID"),
                s("Case"),
                s("Vehicle"),
                s("Lanes"),
                s("Loaded min/max"),
                s("Scale"),
                s("L0 (m)"),
                s("Lane factors"),
            ],
            d.cases
                .iter()
                .map(|c| {
                    vec![
                        c.id.to_string(),
                        c.name.clone(),
                        d.vehicle(c.vehicle)
                            .map(|v| v.name.clone())
                            .unwrap_or_default(),
                        c.lanes
                            .iter()
                            .map(|l| {
                                d.lane(*l)
                                    .map(|x| x.name.clone())
                                    .unwrap_or(format!("#{l}"))
                            })
                            .collect::<Vec<_>>()
                            .join(", "),
                        format!("{} / {}", c.min_lanes, c.max_lanes),
                        fmt_num(c.scale),
                        if c.span > 0.0 {
                            fmt_num(c.span)
                        } else {
                            s("auto")
                        },
                        s(if c.lane_factors { "JTG" } else { "1.0" }),
                    ]
                })
                .collect(),
        ),
        _ => (Vec::new(), Vec::new()),
    }
}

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
    let Some(mv) = &an.moving else {
        return (
            vec![s(
                "(no moving-load result — Load \u{2192} Moving Load Cases)",
            )],
            Vec::new(),
        );
    };
    match kind {
        T::InfluenceLine => {
            let Some(v) = app.p7.il else {
                return (
                    vec![s(
                        "(no influence line selected — Results \u{2192} Influ. Lines)",
                    )],
                    Vec::new(),
                );
            };
            let (Some(l), Some(rc)) = (
                mv.lanes.iter().find(|l| l.id == v.lane),
                v.comp.resolve(model),
            ) else {
                return (vec![s("(lane / component not available)")], Vec::new());
            };
            let ci = rc.index(l.table.n_nodes);
            let h = vec![
                s("Station"),
                s("Lane"),
                s("Element"),
                s("x/L"),
                s("s (m)"),
                trf!(
                    "{} (per unit load)",
                    "{}（单位荷载）",
                    viewport_poc::i18n::trs(v.comp.label())
                ),
            ];
            let rows = l
                .table
                .stations
                .iter()
                .enumerate()
                .map(|(k, st)| {
                    vec![
                        (k + 1).to_string(),
                        l.name.clone(),
                        model
                            .members()
                            .get(st.member)
                            .map_or(String::new(), |m| m.id.0.to_string()),
                        format!("{:.3}", st.xi),
                        format!("{:.3}", st.s),
                        format!("{:.5e}", l.table.values[k][ci]),
                    ]
                })
                .collect();
            (h, rows)
        }
        T::MovingTracer => {
            let Some(t) = &mv.tracer else {
                return (
                    vec![s("(no tracer — Results \u{2192} Moving Tracer)")],
                    Vec::new(),
                );
            };
            let h = vec![
                s("Lane"),
                s("Load"),
                s("Position s (m)"),
                s("Value"),
                s("Note"),
            ];
            let mut rows = Vec::new();
            for (li, loads) in &t.loads {
                let ln = mv.lanes[*li].name.clone();
                for x in loads {
                    rows.push(match *x {
                        TracerLoad::Point { s: p, p: f } => vec![
                            ln.clone(),
                            s("Concentrated"),
                            format!("{p:.3}"),
                            format!("{:.3} kN", f / 1e3),
                            String::new(),
                        ],
                        TracerLoad::Uniform { a, b, q } => vec![
                            ln.clone(),
                            s("Uniform"),
                            format!("{a:.3} – {b:.3}"),
                            format!("{:.3} kN/m", q / 1e3),
                            String::new(),
                        ],
                    });
                }
            }
            rows.push(vec![
                s("Result"),
                s(if t.maximize { "max" } else { "min" }),
                String::new(),
                format!("{:.5e}", t.value),
                trf!(
                    "lane factor {:.2} (incl. scale × (1+\u{3bc}) × long.)",
                    "车道系数 {:.2}（含 比例 × (1+μ) × 纵向折减）",
                    t.arrangement.lane_factor
                ),
            ]);
            (h, rows)
        }
        _ => (Vec::new(), Vec::new()),
    }
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_P7_DEMO=<scenario>` (debug builds only): `lanes`, `vehicles`,
/// `influence`, `envelope`, `tracer`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_P7_DEMO") else {
        return;
    };
    app.project.load_model(
        "P7 demo bridge".into(),
        viewport_poc::moving::p7_demo_bridge(),
    );
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.p7.pin_right = true;
    let mid = app
        .project
        .model
        .as_ref()
        .and_then(|m| m.members().get(9).map(|x| x.id.0))
        .unwrap_or(1);
    let comp = CompSel {
        kind: 2,
        id: mid,
        dof: 5,
        end_j: false,
    };
    // Pick the vertical-bending component (local My or Mz).
    let comp = {
        let m = app.project.model.as_ref().unwrap();
        let mi = m.member_index(MemberId(mid)).unwrap_or(0);
        let axes = m
            .to_frame_model_for_case(viewport_poc::edit_model::LoadCaseId(0))
            .ok()
            .and_then(|fm| {
                let mm = fm.member(mi)?;
                let n = fm.node(mm.node_i())?.coords();
                let nj = fm.node(mm.node_j())?.coords();
                mm.local_axes(n, nj).ok()
            });
        match axes {
            Some((_, y, _)) if y[1].abs() < 0.5 => CompSel { dof: 4, ..comp },
            _ => comp,
        }
    };
    if scenario == "lanes" || scenario == "vehicles" {
        app.module = crate::ui::module::WorkModule::Load;
        if let Some(t) =
            crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Load)
        {
            app.nx_tab = t;
        }
        app.table_kind = if scenario == "lanes" {
            TableKind::TrafficLane
        } else {
            TableKind::Vehicle
        };
        app.camera.zoom(0.55);
        app.open_moving_tool(if scenario == "lanes" {
            MovingTool::Lanes
        } else {
            MovingTool::Vehicles
        });
        if scenario == "vehicles"
            && let Some(d) = app.p7.draft.as_mut()
        {
            d.sel = 1;
        }
        return;
    }
    app.run_solve();
    app.module = crate::ui::module::WorkModule::Results;
    if let Some(t) = crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Results)
    {
        app.nx_tab = t;
    }
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.45);
    match scenario.as_str() {
        "influence" => {
            app.p7.il = Some(IlView { lane: 1, comp });
            app.table_kind = TableKind::InfluenceLine;
            app.open_moving_tool(MovingTool::InfluenceLines);
            if let Some(d) = app.p7.draft.as_mut() {
                d.comp = comp;
            }
            app.display.mode = viewport_poc::display::ResultViewMode::Deformed;
            app.display.deformation_scale = 0.0;
        }
        "envelope" => {
            app.project.set_active_dynamic(ActiveResult::MovingMax, 1);
            app.table_kind = TableKind::ResultBeamForce;
            app.display.mode = viewport_poc::display::ResultViewMode::Model;
        }
        "tracer" => {
            app.camera.set_view(viewport_poc::camera::StandardView::Iso);
            app.run_tracer(2, comp, false);
            app.table_kind = TableKind::MovingTracer;
            app.open_moving_tool(MovingTool::Tracer);
            if let Some(d) = app.p7.draft.as_mut() {
                d.comp = comp;
                d.tr_case = 2;
                d.tr_max = false;
            }
            app.display.mode = viewport_poc::display::ResultViewMode::Model;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_and_axle_parsing() {
        assert_eq!(
            parse_ids("1to4, 7 9-10").unwrap(),
            vec![1, 2, 3, 4, 7, 9, 10]
        );
        assert_eq!(parse_ids("5to3").unwrap(), vec![5, 4, 3]);
        assert!(parse_ids("1 x").is_err());
        assert_eq!(ids_to_text(&[1, 2, 3, 4, 7, 9, 10]), "1to4 7 9 10");
        assert_eq!(
            parse_axles("0, 30\n3, 120").unwrap(),
            vec![[0.0, 30.0e3], [3.0, 120.0e3]]
        );
        for t in MovingTool::ALL {
            assert!(!t.label().is_empty());
        }
    }
}
