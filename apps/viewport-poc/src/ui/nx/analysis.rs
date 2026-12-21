//! Analysis round dialogs (2026-12): time history, pushover, harmonic
//! response, auto load combinations (GB 50068 / ASCE 7), lateral-load
//! generators (GB 50009 wind / GB 50011 ELF) and the vehicle library
//! (HL-93 / EN LM1 / AS 5100).
//!
//! Settings live in the model (`LoadsData::analysis_round`, persisted,
//! undoable via Apply).  Analyses run as background jobs with the edit
//! lock; results keep an X-Y plot in the dialog and export CSV.  Code
//! values are partial / verified-secondary defaults — every field is
//! editable and Reset restores the defaults.

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::analysis_round::{
    AnalysisRoundData, AnalysisRoundOutput, CaseType, GeneratedCombo, GroundSource,
    add_vehicle_preset, apply_combinations, generate_combinations, generate_lateral_case,
    harmonic_csv, nonlinear_th_csv, parse_record, pushover_csv, seismic_storey_forces, th_csv,
    vehicle_presets, wind_storey_forces,
};
use viewport_poc::app_state::AppMessage;
use viewport_poc::nonlinear::{
    FibrePreview, GapDef, HingeAssignDef, NonlinearSettings, fibre_preview, hysteresis_csv,
    nonlinear_csv, nonlinear_report,
};
use viewport_poc::section_optimize::{OptimizeSettings, apply_proposal};

use super::super::theme;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AnalysisTool {
    TimeHistory,
    Pushover,
    Harmonic,
    AutoCombo,
    Lateral,
    VehicleLibrary,
    /// Material/contact nonlinear: hinges, gap links, arc-length
    /// (nonlinear-deepening round; ribbon + palette only).
    Nonlinear,
    /// Fibre section definition + M-phi / P-M / hysteresis preview
    /// (F2; ribbon + palette only).
    FibreSection,
    /// Section optimisation to a target ratio (F4; ribbon + palette).
    SectionOptimize,
    /// FFT amplitude spectrum + peak statistics + SDOF floor
    /// response spectrum of the last time-history run (PP2a;
    /// ribbon + palette only).
    Spectrum,
    /// Hysteresis loop viewer of the last nonlinear time-history
    /// run (PP2b; ribbon + palette only).
    Hysteresis,
}

impl AnalysisTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [AnalysisTool; 11] = [
        AnalysisTool::TimeHistory,
        AnalysisTool::Pushover,
        AnalysisTool::Harmonic,
        AnalysisTool::AutoCombo,
        AnalysisTool::Lateral,
        AnalysisTool::VehicleLibrary,
        AnalysisTool::Nonlinear,
        AnalysisTool::FibreSection,
        AnalysisTool::SectionOptimize,
        AnalysisTool::Spectrum,
        AnalysisTool::Hysteresis,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            AnalysisTool::TimeHistory => "Time History Analysis",
            AnalysisTool::Pushover => "Pushover Analysis",
            AnalysisTool::Harmonic => "Harmonic Response",
            AnalysisTool::AutoCombo => "Auto Load Combinations",
            AnalysisTool::Lateral => "Lateral Load Generator",
            AnalysisTool::VehicleLibrary => "Vehicle Library (HL-93/LM1/AS 5100)",
            AnalysisTool::Nonlinear => "Nonlinear (Hinge/Gap/Arc-Length)",
            AnalysisTool::FibreSection => "Fibre Section (M-φ / P-M)",
            AnalysisTool::SectionOptimize => "Section Optimization",
            AnalysisTool::Spectrum => "Time History Spectrum (FFT)",
            AnalysisTool::Hysteresis => "Hysteresis Viewer",
        }
    }
}

/// Background-job request payload.
#[derive(Debug, Clone)]
pub enum AnalysisRequest {
    TimeHistory(Option<(f64, Vec<f64>)>),
    Harmonic,
    Pushover,
    Nonlinear,
    Optimize,
}

pub struct AnalysisDraft {
    pub tool: AnalysisTool,
    pub data: AnalysisRoundData,
    /// Nonlinear settings draft (persisted in `LoadsData::nonlinear`).
    pub nl: NonlinearSettings,
    /// Section optimisation draft (F4, `LoadsData::optimize`).
    pub opt: OptimizeSettings,
    pub csv_path: String,
    pub report_path: String,
    pub preview: Vec<GeneratedCombo>,
    /// Cached fibre preview + the settings it was computed from.
    pub fibre_preview: Option<Result<FibrePreview, String>>,
    pub fibre_preview_key: Option<NonlinearSettings>,
    pub vehicle_idx: usize,
    /// PP2b hysteresis viewer selection + energy-curve toggle.
    pub hysteresis_idx: usize,
    pub hysteresis_energy: bool,
    pub error: Option<String>,
    pub message: Option<String>,
}

#[derive(Default)]
pub struct AnalysisState {
    pub draft: Option<AnalysisDraft>,
    pub output: Option<(u64, AnalysisRoundOutput)>,
    pub request: Option<AnalysisRequest>,
    pub pin_right: bool,
    /// PP2a FFT / floor-spectrum cache (the dialog clones the output
    /// every frame, so the spectrum is computed once per key).
    pub spectrum_cache: Option<SpectrumCache>,
}

/// Cached PP2a spectrum view of one time-history output.
#[derive(Clone)]
pub struct SpectrumCache {
    key: u64,
    /// Decimated amplitude-spectrum plot series `[f Hz, amplitude]`.
    series: Vec<[f64; 2]>,
    peak: Option<(f64, f64)>,
    n_samples: usize,
    n_fft: usize,
    dt: f64,
    channel: viewport_poc::signal::ThChannel,
    node: usize,
    dir: usize,
    has_excitation: bool,
    /// Per-channel peak statistics at the output node / direction.
    stats: Vec<(
        viewport_poc::signal::ThChannel,
        viewport_poc::signal::PeakStats,
    )>,
    /// Floor response spectrum `[log10(T), Sa]` + peak `(T, Sa)`.
    floor_series: Vec<[f64; 2]>,
    floor_peak: Option<(f64, f64)>,
    csv: String,
}

/// Decimate a plot series to at most `max` points keeping the
/// largest |y| of every bucket (spectrum peaks survive).
fn decimate_max(series: &[[f64; 2]], max: usize) -> Vec<[f64; 2]> {
    if series.len() <= max {
        return series.to_vec();
    }
    let bucket = series.len().div_ceil(max);
    series
        .chunks(bucket)
        .map(|c| {
            *c.iter()
                .max_by(|a, b| a[1].abs().total_cmp(&b[1].abs()))
                .unwrap()
        })
        .collect()
}

impl ViewportApp {
    pub(crate) fn open_analysis_tool(&mut self, tool: AnalysisTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        self.analysis_round.draft = Some(AnalysisDraft {
            tool,
            data: model.loads().analysis_round.clone(),
            nl: model.loads().nonlinear.clone(),
            opt: model.loads().optimize.clone(),
            csv_path: std::env::temp_dir()
                .join("analysis_result.csv")
                .display()
                .to_string(),
            report_path: std::env::temp_dir()
                .join("nonlinear_report.md")
                .display()
                .to_string(),
            preview: Vec::new(),
            fibre_preview: None,
            fibre_preview_key: None,
            vehicle_idx: 0,
            hysteresis_idx: 0,
            hysteresis_energy: true,
            error: None,
            message: None,
        });
    }
}

/// Commit the draft settings into the model (one undo step).
fn apply_settings(app: &mut ViewportApp, d: &AnalysisDraft) -> bool {
    let Some(mut model) = app.project.model.clone() else {
        return false;
    };
    if model.loads().analysis_round == d.data
        && model.loads().nonlinear == d.nl
        && model.loads().optimize == d.opt
    {
        return true;
    }
    let data = d.data.clone();
    let nl = d.nl.clone();
    let opt = d.opt.clone();
    if let Err(e) = model.edit_loads(|loads| {
        loads.analysis_round = data;
        loads.nonlinear = nl;
        loads.optimize = opt;
    }) {
        app.messages.push(AppMessage::error(e.message()));
        return false;
    }
    app.commit_edit(model, trs(d.tool.label()))
}

/// Simple X-Y plot (axes, polyline, optional second series + marker).
fn plot(
    ui: &mut egui::Ui,
    series: &[[f64; 2]],
    second: Option<&[[f64; 2]]>,
    marker: Option<[f64; 2]>,
    x_label: &str,
    y_label: &str,
) {
    if series.len() < 2 {
        return;
    }
    let (rect, _) = ui.allocate_exact_size(egui::vec2(560.0, 220.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let (mut xmin, mut xmax, mut ymin, mut ymax) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for p in series.iter().chain(second.into_iter().flatten()) {
        xmin = xmin.min(p[0]);
        xmax = xmax.max(p[0]);
        ymin = ymin.min(p[1]);
        ymax = ymax.max(p[1]);
    }
    if xmax <= xmin {
        xmax = xmin + 1.0;
    }
    if ymax <= ymin {
        ymax = ymin + 1.0;
    }
    let pad_x = 0.05 * (xmax - xmin);
    let pad_y = 0.1 * (ymax - ymin);
    let (xmin, xmax, ymin, ymax) = (xmin - pad_x, xmax + pad_x, ymin - pad_y, ymax + pad_y);
    let map = |p: [f64; 2]| {
        egui::pos2(
            rect.left() + ((p[0] - xmin) / (xmax - xmin)) as f32 * rect.width(),
            rect.bottom() - ((p[1] - ymin) / (ymax - ymin)) as f32 * rect.height(),
        )
    };
    let axis = ui.visuals().weak_text_color();
    painter.rect_stroke(
        rect,
        2.0,
        egui::Stroke::new(1.0, axis),
        egui::StrokeKind::Inside,
    );
    if ymin < 0.0 && ymax > 0.0 {
        painter.line_segment(
            [map([xmin, 0.0]), map([xmax, 0.0])],
            egui::Stroke::new(0.5, axis),
        );
    }
    if xmin < 0.0 && xmax > 0.0 {
        painter.line_segment(
            [map([0.0, ymin]), map([0.0, ymax])],
            egui::Stroke::new(0.5, axis),
        );
    }
    let draw = |pts: &[[f64; 2]], color: egui::Color32| {
        for w in pts.windows(2) {
            painter.line_segment([map(w[0]), map(w[1])], egui::Stroke::new(1.5, color));
        }
    };
    draw(series, egui::Color32::from_rgb(60, 140, 220));
    if let Some(s2) = second {
        draw(s2, egui::Color32::from_rgb(220, 90, 60));
    }
    if let Some(m) = marker {
        painter.circle_filled(map(m), 4.0, egui::Color32::from_rgb(40, 180, 90));
    }
    let font = egui::FontId::proportional(11.0);
    painter.text(
        rect.right_bottom() + egui::vec2(-4.0, -14.0),
        egui::Align2::RIGHT_BOTTOM,
        format!("{x_label}  [{xmin:.3} … {xmax:.3}]"),
        font.clone(),
        axis,
    );
    painter.text(
        rect.left_top() + egui::vec2(4.0, 2.0),
        egui::Align2::LEFT_TOP,
        format!("{y_label}  [{ymin:.3} … {ymax:.3}]"),
        font,
        axis,
    );
}

/// Fibre section dialog body (F2): section/material parameters,
/// assignment, and live M-phi / P-M / hysteresis-loop preview.
/// All defaults partial, every value editable; Apply persists into
/// `LoadsData::nonlinear` (one undo step), Reset restores defaults.
fn fibre_section_ui(ui: &mut egui::Ui, lw: f32, d: &mut AnalysisDraft) {
    ui.label(theme::small(tr(
        "Fibre (fiber) section: concrete Kent-Park parabola + descending branch with confinement factor (partial), steel bilinear kinematic or Menegotto-Pinto. Displacement-based fibre elements with Gauss-Lobatto integration and internal subdivision run in the Nonlinear dialog (and fibre pushover); shear/torsion stay elastic, no bond slip (partial). Defaults are generic partial values.",
    )));
    // Preview first (M-phi + hysteresis loop), parameters below:
    // the curves stay visible while the form scrolls.
    if d.fibre_preview_key.as_ref() != Some(&d.nl) {
        d.fibre_preview = Some(fibre_preview(&d.nl));
        d.fibre_preview_key = Some(d.nl.clone());
    }
    if let Some(Ok(p)) = &d.fibre_preview {
        ui.label(theme::small(trf!(
            "{} fibres, initial EI = {:.0} kN·m²",
            "{} 根纤维，初始 EI = {:.0} kN·m²",
            p.fibre_count,
            p.mphi_ei_knm2
        )));
        plot(ui, &p.mphi, None, p.mphi_yield, "φ (1/m)", "M (kN·m)");
        if let Some([phi, m]) = p.mphi_yield {
            ui.label(theme::small(trf!(
                "Yield: φy = {:.5} 1/m, My = {:.1} kN·m",
                "屈服：φy = {:.5} 1/m，My = {:.1} kN·m",
                phi,
                m
            )));
        }
        if let Some([phi, m]) = p.mphi_peak {
            ui.label(theme::small(trf!(
                "Peak: φ = {:.5} 1/m, M = {:.1} kN·m",
                "峰值：φ = {:.5} 1/m，M = {:.1} kN·m",
                phi,
                m
            )));
        }
        if let Some([phi, m]) = p.mphi_ultimate {
            ui.label(theme::small(trf!(
                "Ultimate (εcu): φu = {:.5} 1/m, Mu = {:.1} kN·m",
                "极限（εcu）：φu = {:.5} 1/m，Mu = {:.1} kN·m",
                phi,
                m
            )));
        }
        plot(ui, &p.loop_points, None, None, "θ (rad)", "M (kN·m)");
        ui.label(theme::small(trf!(
            "Hysteresis loop dissipated energy (last cycle): {:.1} J",
            "滞回环耗能（最后一圈）：{:.1} J",
            p.loop_energy_j
        )));
    }
    let f = &mut d.nl.fibre;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Shape"));
        ui.radio_value(&mut f.shape, 0, tr("RC rectangle"));
        ui.radio_value(&mut f.shape, 1, tr("RC circle"));
        ui.radio_value(&mut f.shape, 2, tr("Steel I"));
        ui.radio_value(&mut f.shape, 3, tr("Steel box"));
        ui.radio_value(&mut f.shape, 4, tr("Steel tube"));
    });
    theme::num_range_row(
        ui,
        lw,
        "Depth / diameter (mm)",
        &mut f.depth_mm,
        10.0..=10000.0,
    );
    theme::num_range_row(ui, lw, "Width (mm)", &mut f.width_mm, 10.0..=10000.0);
    if f.shape <= 1 {
        theme::num_range_row(
            ui,
            lw,
            "Cover to bar centre (mm)",
            &mut f.cover_mm,
            0.0..=500.0,
        );
        theme::num_range_row(ui, lw, "Bar diameter (mm)", &mut f.bar_dia_mm, 0.0..=100.0);
        if f.shape == 0 {
            theme::int_range_row(
                ui,
                lw,
                "Bars per layer (top/bottom)",
                &mut f.bars_layer,
                0..=50,
            );
            theme::int_range_row(ui, lw, "Side bars per side", &mut f.bars_side, 0..=50);
        } else {
            theme::int_range_row(ui, lw, "Ring bars", &mut f.bars_ring, 0..=100);
        }
    } else {
        theme::num_range_row(
            ui,
            lw,
            "Flange / wall thickness (mm)",
            &mut f.flange_t_mm,
            1.0..=500.0,
        );
        theme::num_range_row(
            ui,
            lw,
            "Web / side thickness (mm)",
            &mut f.web_t_mm,
            1.0..=500.0,
        );
    }
    theme::int_range_row(ui, lw, "Grid divisions (depth)", &mut f.grid_y, 1..=100);
    theme::int_range_row(ui, lw, "Grid divisions (width)", &mut f.grid_z, 1..=100);
    theme::int_range_row(ui, lw, "Gauss-Lobatto points", &mut f.ip_count, 2..=12);
    theme::int_range_row(
        ui,
        lw,
        "Sub-elements per member",
        &mut f.sub_elements,
        1..=16,
    );
    ui.separator();
    ui.label(theme::small(tr("Concrete (partial defaults)")));
    theme::num_range_row(ui, lw, "fck (MPa)", &mut f.fck_mpa, 1.0..=200.0);
    theme::num_range_row(ui, lw, "Ec (GPa)", &mut f.ec_gpa, 1.0..=100.0);
    theme::num_range_row(ui, lw, "εc0 (peak strain)", &mut f.eps_c0, 0.0001..=0.02);
    theme::num_range_row(
        ui,
        lw,
        "εcu (ultimate strain)",
        &mut f.eps_cu,
        0.0001..=0.05,
    );
    theme::num_range_row(ui, lw, "ft (MPa)", &mut f.ft_mpa, 0.0..=20.0);
    theme::num_range_row(
        ui,
        lw,
        "Confinement factor K (partial)",
        &mut f.confinement,
        1.0..=3.0,
    );
    theme::num_range_row(
        ui,
        lw,
        "Residual stress ratio",
        &mut f.concrete_residual,
        0.0..=1.0,
    );
    theme::num_range_row(
        ui,
        lw,
        "Tension softening factor",
        &mut f.tension_factor,
        1.0..=100.0,
    );
    ui.separator();
    ui.label(theme::small(tr("Steel (partial defaults)")));
    theme::num_range_row(ui, lw, "fy (MPa)", &mut f.fy_mpa, 50.0..=2000.0);
    theme::num_range_row(ui, lw, "Es (GPa)", &mut f.es_gpa, 50.0..=300.0);
    theme::num_range_row(
        ui,
        lw,
        "Hardening ratio b",
        &mut f.hardening_ratio,
        0.0..=0.5,
    );
    ui.horizontal_wrapped(|ui| {
        ui.radio_value(&mut f.steel_model, 0, tr("Bilinear kinematic"));
        ui.radio_value(&mut f.steel_model, 1, "Menegotto-Pinto");
    });
    if f.steel_model == 1 {
        theme::num_range_row(ui, lw, "Menegotto-Pinto R0", &mut f.mp_r0, 1.0..=50.0);
        theme::num_range_row(ui, lw, "Isotropic hardening a1", &mut f.mp_a1, 0.0..=1.0);
    }
    ui.separator();
    ui.label(theme::small(tr("Assignment")));
    ui.horizontal_wrapped(|ui| {
        ui.radio_value(&mut f.assign_mode, 0, tr("Off"));
        ui.radio_value(&mut f.assign_mode, 1, tr("All members"));
        ui.radio_value(&mut f.assign_mode, 2, tr("Selected members"));
    });
    if f.assign_mode == 2 {
        let mut remove_fibre: Option<usize> = None;
        for (i, id) in f.member_ids.iter_mut().enumerate() {
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Member"));
                ui.add(egui::DragValue::new(id).range(0..=1_000_000));
                if ui.button(tr("Remove")).clicked() {
                    remove_fibre = Some(i);
                }
            });
        }
        if let Some(i) = remove_fibre {
            f.member_ids.remove(i);
        }
        if ui.button(tr("Add fibre member")).clicked() {
            f.member_ids.push(0);
        }
    }
    ui.separator();
    ui.label(theme::small(tr("Hinge hysteresis preview (partial)")));
    let h = &mut d.nl.hysteresis;
    ui.horizontal_wrapped(|ui| {
        ui.radio_value(&mut h.model, 0, tr("Backbone (no hysteresis)"));
        ui.radio_value(&mut h.model, 1, tr("Bilinear kinematic"));
        ui.radio_value(&mut h.model, 2, "Clough");
        ui.radio_value(&mut h.model, 3, "Takeda");
    });
    if h.model >= 2 {
        theme::num_range_row(ui, lw, "Unloading degradation α", &mut h.alpha, 0.0..=2.0);
    }
    if h.model == 3 {
        theme::num_range_row(ui, lw, "Pinching θ ratio", &mut h.pinch_theta, 0.0..=1.0);
        theme::num_range_row(ui, lw, "Pinching M ratio", &mut h.pinch_moment, 0.0..=1.0);
    }
    theme::num_range_row(
        ui,
        lw,
        "Loop amplitude (×θy)",
        &mut h.loop_amplitude_ratio,
        0.5..=20.0,
    );
    ui.separator();
    ui.label(theme::small(tr("Moment-curvature preview")));
    theme::num_range_row(
        ui,
        lw,
        "Axial force N (kN, tension +)",
        &mut d.nl.fibre.mphi_axial_kn,
        -1.0e6..=1.0e6,
    );
    theme::num_range_row(
        ui,
        lw,
        "φ max (1/m)",
        &mut d.nl.fibre.mphi_phi_max,
        0.001..=1.0,
    );
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Bending axis"));
        ui.radio_value(&mut d.nl.fibre.mphi_axis, 2, "z");
        ui.radio_value(&mut d.nl.fibre.mphi_axis, 1, "y");
    });
    // P-M preview at the end (M-phi + loop are at the top).
    match &d.fibre_preview {
        Some(Ok(p)) => {
            plot(ui, &p.pm, None, p.pm_balanced, "N (kN)", "M (kN·m)");
            ui.label(theme::small(trf!(
                "P-M: N compression = {:.0} kN, N tension = {:.0} kN{}",
                "P-M：轴压 N = {:.0} kN，轴拉 N = {:.0} kN{}",
                p.pm_n_compression_kn,
                p.pm_n_tension_kn,
                match p.pm_balanced {
                    Some([n, m]) => trf!(
                        ", balanced N = {:.0} kN, M = {:.1} kN·m",
                        "，界限 N = {:.0} kN，M = {:.1} kN·m",
                        n,
                        m
                    ),
                    None => String::new(),
                }
            )));
            for w in &p.warnings {
                ui.colored_label(ui.visuals().warn_fg_color, w);
            }
        }
        Some(Err(e)) => {
            ui.colored_label(ui.visuals().error_fg_color, e.clone());
        }
        None => {}
    }
}

/// PP2a: build the spectrum cache from the last time-history output
/// (linear or nonlinear) and the draft FFT / floor settings.
fn compute_spectrum_cache(
    app: &ViewportApp,
    th: &viewport_poc::analysis_round::ThSettings,
    key: u64,
) -> Option<SpectrumCache> {
    use viewport_poc::signal::{
        FftOptions, ThChannel, ThHistories, amplitude_spectrum, peak_stats, period_grid,
        sdof_response_spectrum,
    };
    let (_, output) = app.analysis_round.output.as_ref()?;
    let (hist, node, dir) = match output {
        AnalysisRoundOutput::TimeHistory {
            result, node, dir, ..
        } => (
            ThHistories {
                times: &result.times,
                disp: &result.disp,
                vel: &result.vel,
                accel: &result.accel,
                ground_accel: &result.ground_accel,
                base_shear: &result.base_shear,
            },
            *node,
            *dir,
        ),
        AnalysisRoundOutput::NonlinearTimeHistory { output, node, dir } => {
            let r = &output.result;
            (
                ThHistories {
                    times: &r.times,
                    disp: &r.disp,
                    vel: &r.vel,
                    accel: &r.accel,
                    ground_accel: &r.ground_accel,
                    base_shear: &r.base_shear,
                },
                *node,
                *dir,
            )
        }
        _ => return None,
    };
    let dt = hist.dt();
    let channel = ThChannel::ALL
        .get(th.fft_channel as usize)
        .copied()
        .unwrap_or(ThChannel::AccelAbs);
    let samples = hist.channel(channel, node, dir);
    let spec = amplitude_spectrum(
        &samples,
        dt,
        FftOptions {
            hann: th.fft_hann,
            demean: th.fft_demean,
        },
    )?;
    let full: Vec<[f64; 2]> = spec
        .freqs
        .iter()
        .zip(&spec.amps)
        .map(|(&f, &a)| [f, a])
        .collect();
    let stats: Vec<_> = ThChannel::ALL
        .iter()
        .filter_map(|&ch| peak_stats(&hist.channel(ch, node, dir)).map(|st| (ch, st)))
        .collect();
    let abs_accel = hist.channel(ThChannel::AccelAbs, node, dir);
    let periods = period_grid(th.floor_t_min, th.floor_t_max, th.floor_count as usize);
    let floor = sdof_response_spectrum(&abs_accel, dt, &periods, th.floor_zeta);
    let floor_peak = floor
        .iter()
        .max_by(|a, b| a.sa_abs.total_cmp(&b.sa_abs))
        .map(|p| (p.period, p.sa_abs));
    let mut csv = String::from("freq_hz,amplitude\n");
    for p in &full {
        csv.push_str(&format!("{:.6},{:.8e}\n", p[0], p[1]));
    }
    csv += "\nperiod_s,sa_abs_m_s2,sd_m,sv_m_s\n";
    for p in &floor {
        csv.push_str(&format!(
            "{:.6},{:.8e},{:.8e},{:.8e}\n",
            p.period, p.sa_abs, p.sd, p.sv
        ));
    }
    Some(SpectrumCache {
        key,
        series: decimate_max(&full, 1600),
        peak: spec.peak(),
        n_samples: spec.n_samples,
        n_fft: spec.n_fft,
        dt,
        channel,
        node,
        dir,
        has_excitation: hist.has_excitation(),
        stats,
        floor_series: floor.iter().map(|p| [p.period.log10(), p.sa_abs]).collect(),
        floor_peak,
        csv,
    })
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.analysis_round.draft.take() else {
        return;
    };
    let mut open = true;
    let (mut run, mut apply, mut reset, mut close, mut export_csv, mut export_report) =
        (false, false, false, false, false, false);
    let (mut preview, mut apply_combos, mut gen_lateral, mut add_vehicle) =
        (false, false, false, false);
    let mut apply_opt = false;
    let tool = d.tool;
    let cases: Vec<(u32, String)> = app
        .project
        .model
        .as_ref()
        .map(|m| {
            m.load_cases()
                .iter()
                .map(|c| (c.id.0, c.name.clone()))
                .collect()
        })
        .unwrap_or_default();
    let output = app.analysis_round.output.as_ref().map(|(_, o)| o.clone());
    // PP2a spectrum cache: keyed by output revision + channel +
    // FFT / floor-spectrum settings, so the FFT runs once per change
    // instead of every frame.
    let spectrum_view: Option<SpectrumCache> = if d.tool == AnalysisTool::Spectrum {
        use std::collections::hash_map::DefaultHasher;
        use std::hash::{Hash, Hasher};
        let th = &d.data.th;
        let mut h = DefaultHasher::new();
        app.analysis_round
            .output
            .as_ref()
            .map(|(rev, _)| *rev)
            .hash(&mut h);
        th.fft_channel.hash(&mut h);
        th.fft_hann.hash(&mut h);
        th.fft_demean.hash(&mut h);
        th.floor_zeta.to_bits().hash(&mut h);
        th.floor_t_min.to_bits().hash(&mut h);
        th.floor_t_max.to_bits().hash(&mut h);
        th.floor_count.hash(&mut h);
        let key = h.finish();
        if app
            .analysis_round
            .spectrum_cache
            .as_ref()
            .is_none_or(|c| c.key != key)
        {
            app.analysis_round.spectrum_cache = compute_spectrum_cache(app, th, key);
        }
        app.analysis_round.spectrum_cache.clone()
    } else {
        None
    };
    let footer = |ui: &mut egui::Ui| {
        let (_, escape) = theme::footer_row(ui, |ui| {
            match tool {
                AnalysisTool::TimeHistory
                | AnalysisTool::Spectrum
                | AnalysisTool::Hysteresis
                | AnalysisTool::Pushover
                | AnalysisTool::Harmonic
                | AnalysisTool::SectionOptimize
                | AnalysisTool::Nonlinear => {
                    if theme::footer_button(ui, tr("Run (background)"), true, true) {
                        run = true;
                    }
                    if ui.button(tr("Export CSV")).clicked() {
                        export_csv = true;
                    }
                    if tool == AnalysisTool::Nonlinear
                        && ui.button(tr("Export report (Markdown)")).clicked()
                    {
                        export_report = true;
                    }
                    if tool == AnalysisTool::SectionOptimize
                        && ui.button(tr("Apply proposal")).clicked()
                    {
                        apply_opt = true;
                    }
                }
                AnalysisTool::AutoCombo => {
                    if ui.button(tr("Preview")).clicked() {
                        preview = true;
                    }
                    if theme::footer_button(ui, tr("Generate combinations"), true, true) {
                        apply_combos = true;
                    }
                }
                AnalysisTool::Lateral => {
                    if theme::footer_button(ui, tr("Generate load case"), true, true) {
                        gen_lateral = true;
                    }
                }

                AnalysisTool::VehicleLibrary => {
                    if theme::footer_button(ui, tr("Add to vehicle library"), true, true) {
                        add_vehicle = true;
                    }
                }
                AnalysisTool::FibreSection => {}
            }
            if ui.button(tr("Apply settings")).clicked() {
                apply = true;
            }
            if ui.button(tr("Reset defaults")).clicked() {
                reset = true;
            }
            if theme::footer_button(ui, tr("Close"), false, true) {
                close = true;
            }
        });
        close |= escape;
    };
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_analysis", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 110.0));
    if app.analysis_round.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    win.dockable(
        ctx,
        egui::Id::unique(("nx_analysis", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            let lw = theme::form_label_width(ui);
            match d.tool {
                AnalysisTool::TimeHistory => {
                    ui.label(theme::small(tr(
                        "Newmark-β direct integration (Rayleigh damping anchored at modes 1–2), modal superposition, or nonlinear direct integration (F4: hinge hysteresis / fibre elements / gap links / isolation-damping devices from the Nonlinear settings, gravity preload, adaptive sub-stepping). Ground acceleration from the built-in synthetic record or an imported CSV/txt file (1 column accel, or time+accel). Frame members only, small-displacement stiffness (partial).",
                    )));
                    let s = &mut d.data.th;
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(&mut s.method, 0, tr("Direct Newmark"));
                        ui.radio_value(&mut s.method, 1, tr("Modal superposition"));
                        ui.radio_value(&mut s.method, 2, tr("Nonlinear direct (F4)"));
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Direction"));
                        for (v, l) in [(0u8, "X"), (1, "Y"), (2, "Z")] {
                            ui.radio_value(&mut s.dir, v, l);
                        }
                        ui.radio_value(&mut s.source, GroundSource::Synthetic, tr("Synthetic record"));
                        ui.radio_value(&mut s.source, GroundSource::File, tr("Record file"));
                    });
                    if s.source == GroundSource::File {
                        theme::form_row(ui, lw, tr("Record path"), |ui| {
                            ui.add(egui::TextEdit::singleline(&mut s.record_path).desired_width(380.0));
                        });
                    }
                    theme::num_range_row(ui, lw, "dt (s)", &mut s.dt, 0.0001..=1.0);
                    theme::num_range_row(ui, lw, "Duration (s)", &mut s.duration, 0.1..=600.0);
                    theme::num_range_row(ui, lw, "PGA (m/s²)", &mut s.pga, 0.0..=20.0);
                    ui.checkbox(&mut s.scale_to_pga, tr("Scale record to PGA"));
                    theme::num_range_row(ui, lw, "Newmark γ", &mut s.gamma, 0.0..=1.0);
                    theme::num_range_row(ui, lw, "Newmark β", &mut s.beta, 0.01..=1.0);
                    theme::num_range_row(ui, lw, "Damping ratio ζ", &mut s.zeta, 0.0..=0.5);
                    theme::int_range_row(ui, lw, "Modes (modal)", &mut s.n_modes, 1..=200);
                    theme::int_range_row(ui, lw, "Output node (0 = top)", &mut s.out_node, 0..=1_000_000);
                    if let Some(AnalysisRoundOutput::NonlinearTimeHistory {
                        output: out,
                        node,
                        dir,
                    }) = &output
                    {
                        let result = &out.result;
                        let series: Vec<[f64; 2]> = result
                            .times
                            .iter()
                            .zip(&result.disp)
                            .map(|(t, u)| [*t, u.get(6 * node + dir).copied().unwrap_or(0.0)])
                            .collect();
                        plot(ui, &series, None, None, "t (s)", "u (m)");
                        ui.label(theme::small(out.summary()));
                        for dev in &out.devices {
                            ui.label(theme::small(trf!(
                                "device {} {}: peak deform = {:.1} mm, peak force = {:.1} kN, dissipated = {:.1} J",
                                "装置 {} {}：峰值变形 = {:.1} mm，峰值力 = {:.1} kN，耗能 = {:.1} J",
                                dev.device_id,
                                if dev.dir == 0 { "X" } else { "Y" },
                                dev.peak_deform_mm,
                                dev.peak_force_kn,
                                dev.dissipated_j
                            )));
                        }
                        for w in &out.warnings {
                            ui.colored_label(ui.visuals().warn_fg_color, w);
                        }
                    }
                    if let Some(AnalysisRoundOutput::TimeHistory { result, node, dir, .. }) = &output {
                        let series: Vec<[f64; 2]> = result
                            .times
                            .iter()
                            .zip(&result.disp)
                            .map(|(t, u)| [*t, u.get(6 * node + dir).copied().unwrap_or(0.0)])
                            .collect();
                        plot(ui, &series, None, None, "t (s)", "u (m)");
                        ui.label(theme::small(trf!(
                            "Peak |u| = {:.4} m at t = {:.2} s",
                            "峰值 |u| = {:.4} m，t = {:.2} s",
                            result.peak_disp,
                            result.peak_time
                        )));
                    }
                }
                AnalysisTool::Spectrum => {
                    use viewport_poc::signal::ThChannel;
                    ui.label(theme::small(tr(
                        "FFT amplitude spectrum, per-channel peak statistics and the SDOF floor response spectrum of the last time-history run (direct / modal / nonlinear). Run (background) re-runs the time history with the Time History settings. Absolute acceleration = relative + stored ground excitation (PP2a).",
                    )));
                    let s = &mut d.data.th;
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Channel"));
                        for (i, ch) in ThChannel::ALL.iter().enumerate() {
                            ui.radio_value(&mut s.fft_channel, i as u8, trs(ch.label()));
                        }
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.checkbox(&mut s.fft_hann, tr("Hann window"));
                        ui.checkbox(&mut s.fft_demean, tr("Remove mean"));
                        ui.label(tr("Plot f max (Hz, 0 = Nyquist)"));
                        ui.add(
                            egui::DragValue::new(&mut s.fft_f_max)
                                .range(0.0..=500.0)
                                .speed(0.5),
                        );
                    });
                    match &spectrum_view {
                        None => {
                            ui.label(theme::small(tr(
                                "No time-history result yet — Run (background) first.",
                            )));
                        }
                        Some(v) => {
                            ui.label(theme::small(trf!(
                                "Output node index {} · direction {} · {} samples · dt = {} s",
                                "输出节点序号 {} · 方向 {} · {} 个采样点 · dt = {} s",
                                v.node,
                                ["X", "Y", "Z"][v.dir.min(2)],
                                v.n_samples,
                                format!("{:.4}", v.dt)
                            )));
                            if !v.has_excitation {
                                ui.colored_label(
                                    ui.visuals().warn_fg_color,
                                    tr("No stored ground excitation (force excitation or old result): absolute acceleration equals relative."),
                                );
                            }
                            let f_max = if s.fft_f_max > 0.0 {
                                s.fft_f_max
                            } else {
                                f64::INFINITY
                            };
                            let series: Vec<[f64; 2]> = v
                                .series
                                .iter()
                                .copied()
                                .filter(|p| p[0] <= f_max)
                                .collect();
                            plot(
                                ui,
                                &series,
                                None,
                                v.peak.map(|(f, a)| [f, a]),
                                "f (Hz)",
                                &format!("{} ({})", tr("Amplitude"), v.channel.unit()),
                            );
                            if let Some((f, a)) = v.peak {
                                ui.label(theme::small(trf!(
                                    "Peak: {:.3} Hz, amplitude {:.4e} {} (record resolution {:.3} Hz{})",
                                    "峰值：{:.3} Hz，幅值 {:.4e} {}（记录分辨率 {:.3} Hz{}）",
                                    f,
                                    a,
                                    v.channel.unit(),
                                    if v.n_samples > 0 && v.dt > 0.0 {
                                        1.0 / (v.n_samples as f64 * v.dt)
                                    } else {
                                        0.0
                                    },
                                    if v.n_fft > v.n_samples {
                                        trf!(
                                            "; zero-padded {} \u{2192} {} (grid interpolation only, partial)",
                                            "；补零 {} \u{2192} {}（仅网格插值，partial）",
                                            v.n_samples,
                                            v.n_fft
                                        )
                                    } else {
                                        String::new()
                                    }
                                )));
                            }
                            ui.strong(tr("Peak statistics (output node / direction)"));
                            egui::Grid::new("th_peak_stats")
                                .num_columns(6)
                                .spacing([10.0, 2.0])
                                .striped(true)
                                .show(ui, |ui| {
                                    for h in [
                                        tr("Channel"),
                                        tr("Max"),
                                        tr("Min"),
                                        tr("RMS"),
                                        tr("Crest factor"),
                                        tr("Peak time (s)"),
                                    ] {
                                        ui.label(theme::small(h));
                                    }
                                    ui.end_row();
                                    for (ch, st) in &v.stats {
                                        ui.label(trs(ch.label()));
                                        ui.label(theme::mono(format!("{:.4e}", st.max)));
                                        ui.label(theme::mono(format!("{:.4e}", st.min)));
                                        ui.label(theme::mono(format!("{:.4e}", st.rms)));
                                        ui.label(theme::mono(format!("{:.2}", st.crest_factor)));
                                        let arg = if st.max.abs() >= st.min.abs() {
                                            st.argmax
                                        } else {
                                            st.argmin
                                        };
                                        ui.label(theme::mono(format!(
                                            "{:.2}",
                                            arg as f64 * v.dt
                                        )));
                                        ui.end_row();
                                    }
                                });
                            ui.separator();
                            ui.strong(tr("Floor response spectrum (SDOF on absolute acceleration)"));
                            ui.horizontal_wrapped(|ui| {
                                ui.label(tr("Damping ratio ζ"));
                                ui.add(
                                    egui::DragValue::new(&mut s.floor_zeta)
                                        .range(0.001..=0.5)
                                        .speed(0.005),
                                );
                                ui.label(tr("T min (s)"));
                                ui.add(
                                    egui::DragValue::new(&mut s.floor_t_min)
                                        .range(0.001..=10.0)
                                        .speed(0.01),
                                );
                                ui.label(tr("T max (s)"));
                                ui.add(
                                    egui::DragValue::new(&mut s.floor_t_max)
                                        .range(0.01..=100.0)
                                        .speed(0.1),
                                );
                                ui.label(tr("Points"));
                                ui.add(egui::DragValue::new(&mut s.floor_count).range(2..=1000));
                            });
                            if s.floor_t_min < 10.0 * v.dt {
                                ui.colored_label(
                                    ui.visuals().warn_fg_color,
                                    trf!(
                                        "T min < 10\u{b7}dt ({} s): short periods are integrated coarsely (partial).",
                                        "T min < 10·dt（{} s）：短周期积分较粗（partial）。",
                                        format!("{:.3}", 10.0 * v.dt)
                                    ),
                                );
                            }
                            plot(
                                ui,
                                &v.floor_series,
                                None,
                                v.floor_peak.map(|(t, sa)| [t.log10(), sa]),
                                "log10 T (s)",
                                "Sa (m/s\u{b2})",
                            );
                            if let Some((t, sa)) = v.floor_peak {
                                ui.label(theme::small(trf!(
                                    "Peak Sa = {:.3} m/s\u{b2} at T = {:.3} s (elastic SDOF, single component — partial)",
                                    "峰值 Sa = {:.3} m/s²，T = {:.3} s（弹性 SDOF，单分量——partial）",
                                    sa,
                                    t
                                )));
                            }
                        }
                    }
                }
                AnalysisTool::Harmonic => {
                    ui.label(theme::small(tr(
                        "Modal steady-state frequency sweep under ground-acceleration amplitude; amplitude/phase at the output node, resonance peaks detected. Damping ratio editable.",
                    )));
                    let s = &mut d.data.harmonic;
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Direction"));
                        for (v, l) in [(0u8, "X"), (1, "Y"), (2, "Z")] {
                            ui.radio_value(&mut s.dir, v, l);
                        }
                    });
                    theme::num_range_row(ui, lw, "f min (Hz)", &mut s.f_min, 0.0..=100.0);
                    theme::num_range_row(ui, lw, "f max (Hz)", &mut s.f_max, 0.01..=200.0);
                    theme::int_range_row(ui, lw, "Frequency points", &mut s.n_freq, 2..=5000);
                    theme::num_range_row(ui, lw, "Damping ratio ζ", &mut s.zeta, 0.001..=0.5);
                    theme::num_range_row(ui, lw, "Accel amplitude (m/s²)", &mut s.amplitude, 0.0..=20.0);
                    theme::int_range_row(ui, lw, "Modes", &mut s.n_modes, 1..=200);
                    theme::int_range_row(ui, lw, "Output node (0 = top)", &mut s.out_node, 0..=1_000_000);
                    if let Some(AnalysisRoundOutput::Harmonic { result, node, dir }) = &output {
                        let series: Vec<[f64; 2]> = result
                            .freqs_hz
                            .iter()
                            .zip(&result.amplitude)
                            .map(|(f, a)| [*f, a.get(6 * node + dir).copied().unwrap_or(0.0)])
                            .collect();
                        plot(ui, &series, None, None, "f (Hz)", "|u| (m)");
                        ui.label(theme::small(trf!(
                            "Resonances (Hz): {:?}",
                            "共振频率 (Hz)：{:?}",
                            result
                                .resonances_hz
                                .iter()
                                .map(|f| format!("{f:.2}"))
                                .collect::<Vec<_>>()
                        )));
                    }
                }
                AnalysisTool::Pushover => {
                    ui.label(theme::small(tr(
                        "Displacement-controlled lumped-hinge pushover: bilinear hinge backbone (θy, My) → (θu, Mu) at every member end, gravity preload, mass×height or uniform pattern, capacity curve + ATC-40 style performance point. Backbone defaults are partial (no verified FEMA 356 table); frame members only.",
                    )));
                    let s = &mut d.data.pushover;
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Direction"));
                        ui.radio_value(&mut s.dir, 0, "X");
                        ui.radio_value(&mut s.dir, 1, "Y");
                        ui.radio_value(&mut s.pattern, 0, tr("Mass × height"));
                        ui.radio_value(&mut s.pattern, 1, tr("Uniform"));
                    });
                    theme::form_row(ui, lw, tr("Gravity case"), |ui| {
                        egui::ComboBox::from_id_salt("push_gravity")
                            .selected_text(
                                cases
                                    .iter()
                                    .find(|(id, _)| *id == s.gravity_case)
                                    .map(|(_, n)| n.clone())
                                    .unwrap_or_else(|| tr("None").to_string()),
                            )
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut s.gravity_case, u32::MAX, tr("None"));
                                for (id, name) in &cases {
                                    ui.selectable_value(&mut s.gravity_case, *id, name);
                                }
                            });
                    });
                    theme::num_range_row(ui, lw, "Target displacement (m)", &mut s.target_disp, 0.001..=10.0);
                    theme::int_range_row(ui, lw, "Steps", &mut s.steps, 1..=1000);
                    theme::num_range_row(ui, lw, "Yield moment My (kN·m)", &mut s.yield_moment_knm, 0.1..=1.0e7);
                    theme::num_range_row(ui, lw, "Ultimate moment Mu (kN·m, 0 = 1.1My)", &mut s.ultimate_moment_knm, 0.0..=1.0e7);
                    theme::num_range_row(ui, lw, "θy (rad)", &mut s.theta_y, 0.0001..=0.2);
                    theme::num_range_row(ui, lw, "θu (rad)", &mut s.theta_u, 0.0001..=0.5);
                    theme::int_range_row(ui, lw, "Control node (0 = top)", &mut s.control_node, 0..=1_000_000);
                    ui.checkbox(
                        &mut s.use_fibre,
                        tr("Fibre elements (section from Fibre Section dialog)"),
                    );
                    theme::num_range_row(ui, lw, "Demand Ca (partial)", &mut s.demand_ca, 0.0..=2.0);
                    theme::num_range_row(ui, lw, "Demand Cv (partial)", &mut s.demand_cv, 0.0..=2.0);
                    if let Some(AnalysisRoundOutput::Pushover {
                        result,
                        capacity,
                        demand,
                        performance,
                    }) = &output
                    {
                        plot(ui, &result.curve, None, None, "Δ (m)", "V (N)");
                        plot(ui, capacity, Some(demand), *performance, "Sd (m)", "Sa (g)");
                        ui.label(theme::small(trf!(
                            "{} hinges, peak base shear {:.1} kN{}",
                            "{} 个铰，峰值基底剪力 {:.1} kN{}",
                            result.hinges.len(),
                            result.peak_shear / 1000.0,
                            if result.mechanism { tr(" (mechanism)") } else { "" }
                        )));
                        for h in &result.hinges {
                            ui.label(theme::small(trf!(
                                "hinge: member {} end {} axis {} at Δ = {:.4} m",
                                "铰：单元 {} 端 {} 轴 {}，Δ = {:.4} m",
                                h.member,
                                h.end,
                                h.axis,
                                h.control_disp
                            )));
                        }
                        for w in &result.warnings {
                            ui.colored_label(ui.visuals().warn_fg_color, w);
                        }
                    }
                }
                AnalysisTool::Nonlinear => {
                    ui.label(theme::small(tr(
                        "Material/contact nonlinear frame analysis: concentrated plastic hinges with a softening backbone, compression-/tension-only gap links with simplified friction, load / displacement / cylindrical arc-length control, optional construction-stage carry-over. The pattern is a whole load case scaled by λ (member loads lumped to equivalent nodal loads); the gravity case acts in full. Frame members only, small-displacement stiffness; hinge hysteresis (bilinear/Clough/Takeda) and fibre elements below — defaults are partial, every value editable.",
                    )));
                    let s = &mut d.nl;
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Control"));
                        ui.radio_value(&mut s.control, 0, tr("Load control"));
                        ui.radio_value(&mut s.control, 1, tr("Displacement control"));
                        ui.radio_value(&mut s.control, 2, tr("Arc-length"));
                    });
                    theme::form_row(ui, lw, tr("Pattern case (×λ)"), |ui| {
                        egui::ComboBox::from_id_salt("nl_pattern")
                            .selected_text(
                                cases
                                    .iter()
                                    .find(|(id, _)| *id == s.pattern_case)
                                    .map(|(_, n)| n.clone())
                                    .unwrap_or_else(|| tr("First case").to_string()),
                            )
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut s.pattern_case, u32::MAX, tr("First case"));
                                for (id, name) in &cases {
                                    ui.selectable_value(&mut s.pattern_case, *id, name);
                                }
                            });
                    });
                    theme::form_row(ui, lw, tr("Gravity case"), |ui| {
                        egui::ComboBox::from_id_salt("nl_gravity")
                            .selected_text(
                                cases
                                    .iter()
                                    .find(|(id, _)| *id == s.gravity_case)
                                    .map(|(_, n)| n.clone())
                                    .unwrap_or_else(|| tr("None").to_string()),
                            )
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut s.gravity_case, u32::MAX, tr("None"));
                                for (id, name) in &cases {
                                    ui.selectable_value(&mut s.gravity_case, *id, name);
                                }
                            });
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Control direction"));
                        for (v, l) in [(0u8, "X"), (1, "Y"), (2, "Z")] {
                            ui.radio_value(&mut s.control_dir, v, l);
                        }
                    });
                    theme::int_range_row(ui, lw, "Control node (0 = top)", &mut s.control_node, 0..=1_000_000);
                    theme::num_range_row(ui, lw, "Target displacement (m)", &mut s.target_disp, -10.0..=10.0);
                    theme::num_range_row(ui, lw, "Target λ (load control)", &mut s.target_lambda, -100.0..=100.0);
                    theme::int_range_row(ui, lw, "Steps", &mut s.steps, 1..=2000);
                    theme::int_range_row(ui, lw, "Max iterations / step", &mut s.max_iterations, 1..=1000);
                    theme::form_row(ui, lw, tr("Tolerance"), |ui| {
                        ui.add(
                            egui::DragValue::new(&mut s.tolerance)
                                .range(1.0e-12..=1.0e-2)
                                .speed(1.0e-9)
                                .custom_formatter(|v, _| format!("{v:.1e}")),
                        );
                    });
                    theme::num_range_row(ui, lw, "Arc-length ψ (0 = auto)", &mut s.arc_length_scale, 0.0..=1.0e6);
                    ui.checkbox(
                        &mut s.use_devices,
                        tr("Include isolation/damping devices as nonlinear links (F4)"),
                    );
                    theme::int_range_row(ui, lw, "Nonlinear TH sub-step depth", &mut s.th_substep_depth, 0..=10);
                        theme::int_range_row(ui, lw, "Hysteresis record cap (points, 0 = off)", &mut s.th_history_max_points, 0..=200_000);
                    if s.control == 2 {
                        ui.label(theme::small(tr(
                            "Arc-length takes the set number of increments of ds in the displacement norm; the final displacement may differ from the target.",
                        )));
                    }
                    ui.separator();
                    ui.label(theme::small(tr("Hinge backbone (partial defaults)")));
                    theme::num_range_row(ui, lw, "Yield moment My (kN·m)", &mut s.my_knm, 0.1..=1.0e7);
                    theme::num_range_row(ui, lw, "Ultimate moment Mu (kN·m, 0 = 1.1My)", &mut s.mu_knm, 0.0..=1.0e7);
                    theme::num_range_row(ui, lw, "θy (rad)", &mut s.theta_y, 0.0001..=0.2);
                    theme::num_range_row(ui, lw, "θu (rad)", &mut s.theta_u, 0.0001..=0.5);
                    theme::num_range_row(ui, lw, "Residual ratio (1 = plateau)", &mut s.residual_ratio, 0.0..=1.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Hinge assignment"));
                        ui.radio_value(&mut s.hinge_mode, 0, tr("All member ends"));
                        ui.radio_value(&mut s.hinge_mode, 1, tr("Selected members"));
                    });
                    if s.hinge_mode == 1 {
                        let mut remove_hinge: Option<usize> = None;
                        for (i, a) in s.assignments.iter_mut().enumerate() {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(tr("Member"));
                                ui.add(egui::DragValue::new(&mut a.member_id).range(0..=1_000_000));
                                ui.label(tr("End"));
                                ui.radio_value(&mut a.end, 0, "i");
                                ui.radio_value(&mut a.end, 1, "j");
                                ui.label(tr("Axis"));
                                ui.radio_value(&mut a.axis, 1, "y");
                                ui.radio_value(&mut a.axis, 2, "z");
                                ui.label(tr("My override (kN·m, 0 = default)"));
                                ui.add(
                                    egui::DragValue::new(&mut a.my_knm)
                                        .range(0.0..=1.0e7)
                                        .speed(1.0),
                                );
                                if ui.button(tr("Remove")).clicked() {
                                    remove_hinge = Some(i);
                                }
                            });
                        }
                        if let Some(i) = remove_hinge {
                            s.assignments.remove(i);
                        }
                        if ui.button(tr("Add hinge assignment")).clicked() {
                            s.assignments.push(HingeAssignDef::default());
                        }
                    }
                    ui.separator();
                    ui.label(theme::small(tr("Gap links (contact / slack ties)")));
                    let mut remove_gap: Option<usize> = None;
                    for (i, g) in s.gaps.iter_mut().enumerate() {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("Node i"));
                            ui.add(egui::DragValue::new(&mut g.node_i).range(0..=1_000_000));
                            ui.label(tr("Node j"));
                            ui.add(egui::DragValue::new(&mut g.node_j).range(0..=1_000_000));
                            ui.radio_value(&mut g.kind, 0, tr("Compression-only"));
                            ui.radio_value(&mut g.kind, 1, tr("Tension-only"));
                            if ui.button(tr("Remove")).clicked() {
                                remove_gap = Some(i);
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("Closure dir"));
                            for (k, l) in [(0usize, "x"), (1, "y"), (2, "z")] {
                                ui.label(l);
                                ui.add(
                                    egui::DragValue::new(&mut g.dir[k])
                                        .range(-1.0..=1.0)
                                        .speed(0.05),
                                );
                            }
                            ui.label(tr("k (kN/m)"));
                            ui.add(
                                egui::DragValue::new(&mut g.stiffness_kn_m)
                                    .range(1.0..=1.0e9)
                                    .speed(100.0),
                            );
                            ui.label(tr("Gap (mm)"));
                            ui.add(
                                egui::DragValue::new(&mut g.gap_mm)
                                    .range(0.0..=1.0e5)
                                    .speed(0.1),
                            );
                            ui.label(tr("Friction μ"));
                            ui.add(
                                egui::DragValue::new(&mut g.friction_mu)
                                    .range(0.0..=2.0)
                                    .speed(0.01),
                            );
                        });
                    }
                    if let Some(i) = remove_gap {
                        s.gaps.remove(i);
                    }
                    if ui.button(tr("Add gap link")).clicked() {
                        s.gaps.push(GapDef::default());
                    }
                    ui.separator();
                    ui.label(theme::small(tr("Hinge hysteresis (partial)")));
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(&mut s.hysteresis.model, 0, tr("Backbone (no hysteresis)"));
                        ui.radio_value(&mut s.hysteresis.model, 1, tr("Bilinear kinematic"));
                        ui.radio_value(&mut s.hysteresis.model, 2, "Clough");
                        ui.radio_value(&mut s.hysteresis.model, 3, "Takeda");
                    });
                    if s.hysteresis.model >= 2 {
                        theme::num_range_row(ui, lw, "Unloading degradation α", &mut s.hysteresis.alpha, 0.0..=2.0);
                    }
                    if s.hysteresis.model == 3 {
                        theme::num_range_row(ui, lw, "Pinching θ ratio", &mut s.hysteresis.pinch_theta, 0.0..=1.0);
                        theme::num_range_row(ui, lw, "Pinching M ratio", &mut s.hysteresis.pinch_moment, 0.0..=1.0);
                    }
                    ui.separator();
                    ui.label(theme::small(tr("Fibre elements (partial)")));
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(&mut s.fibre.assign_mode, 0, tr("Off"));
                        ui.radio_value(&mut s.fibre.assign_mode, 1, tr("All members"));
                        ui.radio_value(&mut s.fibre.assign_mode, 2, tr("Selected members"));
                    });
                    if s.fibre.assign_mode == 2 {
                        let mut remove_fibre: Option<usize> = None;
                        for (i, id) in s.fibre.member_ids.iter_mut().enumerate() {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(tr("Member"));
                                ui.add(egui::DragValue::new(id).range(0..=1_000_000));
                                if ui.button(tr("Remove")).clicked() {
                                    remove_fibre = Some(i);
                                }
                            });
                        }
                        if let Some(i) = remove_fibre {
                            s.fibre.member_ids.remove(i);
                        }
                        if ui.button(tr("Add fibre member")).clicked() {
                            s.fibre.member_ids.push(0);
                        }
                    }
                    ui.label(theme::small(tr(
                        "Section definition, M-φ / P-M preview and material parameters: Fibre Section (M-φ / P-M) dialog. Hinges on fibre members are dropped.",
                    )));
                    ui.separator();
                    ui.checkbox(
                        &mut s.stage_mode,
                        tr("Construction-stage carry-over (stage cases in order)"),
                    );
                    if s.stage_mode {
                        let mut remove_stage: Option<usize> = None;
                        for (i, cid) in s.stage_cases.iter_mut().enumerate() {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(trf!("Stage {}", "阶段 {}", i + 1));
                                egui::ComboBox::from_id_salt(("nl_stage", i))
                                    .selected_text(
                                        cases
                                            .iter()
                                            .find(|(id, _)| id == cid)
                                            .map(|(_, n)| n.clone())
                                            .unwrap_or_else(|| tr("None").to_string()),
                                    )
                                    .show_ui(ui, |ui| {
                                        for (id, name) in &cases {
                                            ui.selectable_value(cid, *id, name);
                                        }
                                    });
                                if ui.button(tr("Remove")).clicked() {
                                    remove_stage = Some(i);
                                }
                            });
                        }
                        if let Some(i) = remove_stage {
                            s.stage_cases.remove(i);
                        }
                        if ui.button(tr("Add stage case")).clicked() {
                            s.stage_cases.push(cases.first().map(|(id, _)| *id).unwrap_or(0));
                        }
                        ui.label(theme::small(tr(
                            "Stage pattern/gravity are stage totals; λ is the factor on each new stage pattern (partial).",
                        )));
                    }
                    if let Some(AnalysisRoundOutput::Nonlinear { output: out }) = &output {
                        plot(ui, &out.curve, None, None, "Δ (m)", "λ");
                        ui.label(theme::small(out.summary()));
                        ui.label(theme::small(trf!(
                            "Converged steps {}, iterations {}, gap switches {}",
                            "收敛步 {}，迭代 {}，间隙开合切换 {}",
                            out.converged_steps,
                            out.iterations_total,
                            out.gap_switches
                        )));
                        for st in &out.stages {
                            ui.label(theme::small(trf!(
                                "stage {}: final λ = {:.3}, Δ = {:.3} m{}",
                                "阶段 {}：最终 λ = {:.3}，Δ = {:.3} m{}",
                                st.case_name,
                                st.final_lambda,
                                st.final_disp,
                                if st.mechanism { tr(" (mechanism)") } else { "" }
                            )));
                        }
                        ui.label(theme::small(tr("Hinge status")));
                        for h in &out.hinges {
                            ui.label(theme::small(trf!(
                                "member {} end {} axis {}: θ = {:.5} rad, M = {:.1} kN·m, {}",
                                "单元 {} 端 {} 轴 {}：θ = {:.5} rad，M = {:.1} kN·m，{}",
                                h.member_id,
                                h.end,
                                h.axis,
                                h.theta,
                                h.moment_knm,
                                tr(h.state)
                            )));
                        }
                        if !out.gaps.is_empty() {
                            ui.label(theme::small(tr("Gap status")));
                            for g in &out.gaps {
                                ui.label(theme::small(trf!(
                                    "nodes {}–{} {}: {}, F = {:.1} kN, closure = {:.2} mm, friction = {:.1} kN",
                                    "节点 {}–{} {}：{}，F = {:.1} kN，闭合 = {:.2} mm，摩擦 = {:.1} kN",
                                    g.node_i,
                                    g.node_j,
                                    if g.kind == 1 {
                                        tr("tension-only")
                                    } else {
                                        tr("compression-only")
                                    },
                                    if g.active { tr("active") } else { tr("inactive") },
                                    g.force_kn,
                                    g.closure_mm,
                                    g.friction_kn
                                )));
                            }
                        }
                        for f in &out.fibres {
                            ui.label(theme::small(trf!(
                                "fibre member {}: max φ = {:.5} 1/m, max M = {:.1} kN·m, N = {:.1} kN, yielded {}/{}",
                                "纤维单元 {}：最大 φ = {:.5} 1/m，最大 M = {:.1} kN·m，N = {:.1} kN，屈服 {}/{}",
                                f.member_id,
                                f.max_curvature,
                                f.max_moment_knm,
                                f.axial_kn,
                                f.yielded_fibres,
                                f.total_fibres
                            )));
                        }
                        for dev in &out.devices {
                            ui.label(theme::small(trf!(
                                "device {} {}: deform = {:.2} mm, force = {:.1} kN, peak = {:.1} mm / {:.1} kN",
                                "装置 {} {}：变形 = {:.2} mm，力 = {:.1} kN，峰值 = {:.1} mm / {:.1} kN",
                                dev.device_id,
                                if dev.dir == 0 { "X" } else { "Y" },
                                dev.deform_mm,
                                dev.force_kn,
                                dev.peak_deform_mm,
                                dev.peak_force_kn
                            )));
                        }
                        let diss: f64 = out.hinges.iter().map(|h| h.dissipated_j).sum();
                        if diss > 0.0 {
                            ui.label(theme::small(trf!(
                                "Hinge hysteresis dissipated energy: {:.1} J",
                                "铰滞回耗能：{:.1} J",
                                diss
                            )));
                        }
                        for w in &out.warnings {
                            ui.colored_label(ui.visuals().warn_fg_color, w);
                        }
                    }
                }
                AnalysisTool::FibreSection => {
                    fibre_section_ui(ui, lw, &mut d);
                }
                AnalysisTool::SectionOptimize => {
                    ui.label(theme::small(tr(
                        "Discrete section optimisation (F4): members grouped by current section are resized from the model's section library by repeated analysis + GB 50017 steel check toward the target governing ratio (area power-law prediction, exponent editable). The result is a proposal — Apply proposal changes the assignments in one undo step. Steel only, no deflection/period constraints (partial).",
                    )));
                    let s = &mut d.opt;
                    theme::num_range_row(ui, lw, "Target ratio", &mut s.target_ratio, 0.1..=1.0);
                    theme::int_range_row(ui, lw, "Max iterations", &mut s.max_iterations, 1..=50);
                    theme::num_range_row(ui, lw, "Prediction exponent", &mut s.exponent, 0.2..=3.0);
                    ui.label(theme::small(tr(
                        "Candidates: whole section library (add sections first for a richer ladder).",
                    )));
                    if let Some(AnalysisRoundOutput::Optimize { proposal: p }) = &output {
                        ui.label(theme::small(p.summary()));
                        for g in &p.groups {
                            ui.label(theme::small(trf!(
                                "{} member(s): {} → {}, ratio {:.3} → {:.3}, {:.0} → {:.0} kg",
                                "{} 个单元：{} → {}，应力比 {:.3} → {:.3}，{:.0} → {:.0} kg",
                                g.member_ids.len(),
                                g.from_name,
                                g.to_name,
                                g.ratio_before,
                                g.ratio_after,
                                g.weight_before_kg,
                                g.weight_after_kg
                            )));
                        }
                        for w in &p.warnings {
                            ui.colored_label(ui.visuals().warn_fg_color, w);
                        }
                    }
                }
                AnalysisTool::AutoCombo => {
                    ui.label(theme::small(tr(
                        "Code load combinations from typed load cases (type guessed from the name, editable below). Factors are partial / verified-secondary defaults, all editable. Preview first; generation skips existing names and is one undo step.",
                    )));
                    let s = &mut d.data.auto_combo;
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(&mut s.code, 0, "GB 50068-2018");
                        ui.radio_value(&mut s.code, 1, "ASCE 7 LRFD");
                        ui.radio_value(&mut s.code, 2, "ASCE 7 ASD");
                    });
                    for (id, name) in &cases {
                        let cur = s
                            .case_types
                            .iter()
                            .find(|(c, _)| c == id)
                            .map(|(_, t)| *t)
                            .unwrap_or_else(|| CaseType::guess(name));
                        let mut sel = cur;
                        theme::form_row(ui, lw, name, |ui| {
                            egui::ComboBox::from_id_salt(("case_type", id))
                                .selected_text(tr(sel.label()))
                                .show_ui(ui, |ui| {
                                    for t in CaseType::ALL {
                                        ui.selectable_value(&mut sel, t, tr(t.label()));
                                    }
                                });
                        });
                        if sel != cur {
                            s.case_types.retain(|(c, _)| c != id);
                            s.case_types.push((*id, sel));
                        }
                    }
                    theme::num_range_row(ui, lw, "GB γG", &mut s.gb_gamma_g, 0.0..=3.0);
                    theme::num_range_row(ui, lw, "GB γG favourable", &mut s.gb_gamma_g_fav, 0.0..=3.0);
                    theme::num_range_row(ui, lw, "GB γQ", &mut s.gb_gamma_q, 0.0..=3.0);
                    theme::num_range_row(ui, lw, "GB ψc live", &mut s.gb_psi_live, 0.0..=1.0);
                    theme::num_range_row(ui, lw, "GB ψc wind", &mut s.gb_psi_wind, 0.0..=1.0);
                    theme::num_range_row(ui, lw, "GB ψc snow", &mut s.gb_psi_snow, 0.0..=1.0);
                    theme::num_range_row(ui, lw, "GB seismic γG", &mut s.gb_seis_gamma_g, 0.0..=3.0);
                    theme::num_range_row(ui, lw, "GB seismic γEh", &mut s.gb_seis_gamma_e, 0.0..=3.0);
                    theme::num_range_row(ui, lw, "GB seismic ψ", &mut s.gb_seis_psi, 0.0..=1.0);
                    theme::num_range_row(ui, lw, "ASCE live factor with W/E", &mut s.asce_live_factor, 0.0..=1.0);
                    for c in &d.preview {
                        let terms: Vec<String> = c
                            .terms
                            .iter()
                            .map(|(id, f)| {
                                let name = cases
                                    .iter()
                                    .find(|(cid, _)| cid == id)
                                    .map(|(_, n)| n.as_str())
                                    .unwrap_or("?");
                                format!("{f:.2}·{name}")
                            })
                            .collect();
                        ui.label(theme::small(format!("{}: {}", c.name, terms.join(" + "))));
                    }
                }
                AnalysisTool::Lateral => {
                    ui.label(theme::small(tr(
                        "Storey lateral forces as a new static load case. Wind: GB 50009 basic wk = βz·μs·μz·w0 (μz height law partial). Seismic: GB 50011 equivalent lateral force α(T1)·0.85·Geq distributed by Gi·Hi^k. All coefficients editable (partial defaults).",
                    )));
                    let s = &mut d.data.lateral;
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(&mut s.kind, 0, tr("Wind (GB 50009)"));
                        ui.radio_value(&mut s.kind, 1, tr("Seismic ELF (GB 50011)"));
                        ui.label(tr("Direction"));
                        ui.radio_value(&mut s.dir, 0, "X");
                        ui.radio_value(&mut s.dir, 1, "Y");
                    });
                    if s.kind == 0 {
                        theme::num_range_row(ui, lw, "w0 (kN/m²)", &mut s.w0_knm2, 0.0..=5.0);
                        theme::num_range_row(ui, lw, "μs shape", &mut s.mu_s, 0.0..=3.0);
                        theme::num_range_row(ui, lw, "βz gust", &mut s.beta_z, 0.0..=3.0);
                        theme::num_range_row(ui, lw, "Loaded width (m)", &mut s.width, 0.1..=500.0);
                        theme::num_range_row(ui, lw, "μz exponent", &mut s.mu_z_exp, 0.0..=1.0);
                        if let Some(model) = app.project.model.as_ref() {
                            let mut m = model.clone();
                            if let Ok(()) = m.edit_loads(|l| l.analysis_round = d.data.clone()) {
                                for (z, f) in wind_storey_forces(&m) {
                                    ui.label(theme::small(trf!(
                                        "z = {:.2} m: F = {:.1} kN",
                                        "z = {:.2} m：F = {:.1} kN",
                                        z,
                                        f / 1000.0
                                    )));
                                }
                            }
                        }
                    } else {
                        theme::num_range_row(ui, lw, "αmax", &mut s.alpha_max, 0.0..=2.0);
                        theme::num_range_row(ui, lw, "Tg (s)", &mut s.tg, 0.05..=2.0);
                        theme::num_range_row(ui, lw, "Damping ratio ζ", &mut s.zeta, 0.0..=0.5);
                        theme::num_range_row(ui, lw, "T1 (s, 0 = modal)", &mut s.period, 0.0..=20.0);
                        theme::num_range_row(ui, lw, "Equivalent weight factor", &mut s.eq_factor, 0.0..=1.0);
                        theme::num_range_row(ui, lw, "Height exponent k", &mut s.height_exp, 0.0..=3.0);
                        if let Some(model) = app.project.model.as_ref() {
                            let mut m = model.clone();
                            if m.edit_loads(|l| l.analysis_round = d.data.clone()).is_ok() {
                                match seismic_storey_forces(&m) {
                                    Ok((forces, alpha, period)) => {
                                        ui.label(theme::small(trf!(
                                            "T1 = {:.3} s, α = {:.4}",
                                            "T1 = {:.3} s，α = {:.4}",
                                            period,
                                            alpha
                                        )));
                                        for (z, f) in forces {
                                            ui.label(theme::small(trf!(
                                                "z = {:.2} m: F = {:.1} kN",
                                                "z = {:.2} m：F = {:.1} kN",
                                                z,
                                                f / 1000.0
                                            )));
                                        }
                                    }
                                    Err(e) => {
                                        ui.colored_label(ui.visuals().error_fg_color, e);
                                    }
                                }
                            }
                        }
                    }
                }
                AnalysisTool::Hysteresis => {
                    ui.label(theme::small(tr(
                        "Force-deformation loops recorded during the last nonlinear time-history run: hinges (theta-M), isolation/damping devices (d-F, viscous force captured at commit) and fibre member-end sections (kappa-M, trapezoidal loop-work energy, partial). Run (background) re-runs the nonlinear time history with the Time History settings. Recording cap and stride are in the Nonlinear settings / result warnings.",
                    )));
                    // Record cap editable here too (same settings).
                    theme::int_range_row(
                        ui,
                        lw,
                        "Hysteresis record cap (points, 0 = off)",
                        &mut d.nl.th_history_max_points,
                        0..=200_000,
                    );
                    match &output {
                        Some(AnalysisRoundOutput::NonlinearTimeHistory { output: out, .. })
                            if !out.hysteresis.is_empty() =>
                        {
                            if d.hysteresis_idx >= out.hysteresis.len() {
                                d.hysteresis_idx = 0;
                            }
                            ui.horizontal_wrapped(|ui| {
                                ui.label(tr("Loop"));
                                egui::ComboBox::from_id_salt("hysteresis_loop")
                                    .selected_text(out.hysteresis[d.hysteresis_idx].label.clone())
                                    .width(320.0)
                                    .show_ui(ui, |ui| {
                                        for (i, e) in out.hysteresis.iter().enumerate() {
                                            ui.selectable_value(
                                                &mut d.hysteresis_idx,
                                                i,
                                                e.label.clone(),
                                            );
                                        }
                                    });
                                ui.checkbox(&mut d.hysteresis_energy, tr("Dissipated energy curve"));
                            });
                            let e = &out.hysteresis[d.hysteresis_idx];
                            if let Some(series) = out.series(e) {
                                // Display decimation: stride to <= 4000
                                // segments, endpoints kept.
                                let stride = series.points.len().div_ceil(4000).max(1);
                                let mut loop_pts: Vec<[f64; 2]> = series
                                    .points
                                    .iter()
                                    .step_by(stride)
                                    .map(|p| [p[0] * e.deform_scale, p[1] * e.force_scale])
                                    .collect();
                                if let Some(last) = series.points.last() {
                                    let lp = [last[0] * e.deform_scale, last[1] * e.force_scale];
                                    if loop_pts.last() != Some(&lp) {
                                        loop_pts.push(lp);
                                    }
                                }
                                let backbone: Vec<[f64; 2]> = series
                                    .backbone
                                    .iter()
                                    .map(|p| [p[0] * e.deform_scale, p[1] * e.force_scale])
                                    .collect();
                                plot(
                                    ui,
                                    &loop_pts,
                                    if backbone.len() >= 2 {
                                        Some(&backbone)
                                    } else {
                                        None
                                    },
                                    None,
                                    &format!("{} ({})", tr("Deformation"), e.deform_unit),
                                    &format!("{} ({})", tr("Force"), e.force_unit),
                                );
                                ui.label(theme::small(trf!(
                                    "{} stored point(s), record stride {}, peak |deformation| = {:.4e} {}, peak |force| = {:.4e} {}, dissipated = {:.1} J{}",
                                    "已存 {} 点，记录步距 {}，峰值 |变形| = {:.4e} {}，峰值 |力| = {:.4e} {}，耗能 = {:.1} J{}",
                                    series.points.len(),
                                    out.result.history_stride,
                                    series.peak_deform() * e.deform_scale,
                                    e.deform_unit,
                                    series.peak_force() * e.force_scale,
                                    e.force_unit,
                                    series.dissipated(),
                                    if backbone.len() >= 2 {
                                        tr(" (second curve: backbone)")
                                    } else {
                                        ""
                                    }
                                )));
                                if d.hysteresis_energy {
                                    let dt = if out.result.times.len() >= 2 {
                                        out.result.times[1] - out.result.times[0]
                                    } else {
                                        0.0
                                    };
                                    let energy: Vec<[f64; 2]> = series
                                        .points
                                        .iter()
                                        .enumerate()
                                        .step_by(stride)
                                        .map(|(i, p)| {
                                            [i as f64 * out.result.history_stride.max(1) as f64 * dt, p[2]]
                                        })
                                        .collect();
                                    plot(ui, &energy, None, None, "t (s)", "E (J)");
                                }
                            }
                            for w in &out.warnings {
                                ui.colored_label(ui.visuals().warn_fg_color, w);
                            }
                        }
                        _ => {
                            ui.label(theme::small(tr(
                                "No recorded hysteresis yet — Run (background) the nonlinear time history first (hinges / devices / fibre from the Nonlinear settings; record cap above 0).",
                            )));
                        }
                    }
                }
                AnalysisTool::VehicleLibrary => {
                    ui.label(theme::small(tr(
                        "Axle-train and lane-load presets from secondary sources (partial). Truck + lane act together in the codes; here they are separate vehicles — combine cases by superposition. Values stay editable in the Vehicles dialog after insertion.",
                    )));
                    let presets = vehicle_presets();
                    for (i, p) in presets.iter().enumerate() {
                        ui.radio_value(&mut d.vehicle_idx, i, p.name);
                        if d.vehicle_idx == i {
                            ui.label(theme::small(p.note));
                        }
                    }
                }
            }
            if matches!(
                d.tool,
                AnalysisTool::TimeHistory
                    | AnalysisTool::Spectrum
                    | AnalysisTool::Hysteresis
                    | AnalysisTool::Pushover
                    | AnalysisTool::Harmonic
                    | AnalysisTool::Nonlinear
            ) {
                theme::form_row(ui, lw, tr("CSV path"), |ui| {
                    ui.add(egui::TextEdit::singleline(&mut d.csv_path).desired_width(380.0));
                });
            }
            if d.tool == AnalysisTool::Nonlinear {
                theme::form_row(ui, lw, tr("Report path"), |ui| {
                    ui.add(egui::TextEdit::singleline(&mut d.report_path).desired_width(380.0));
                });
            }
            if let Some(m) = &d.message {
                ui.label(theme::small(m.clone()));
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );

    if reset {
        if matches!(d.tool, AnalysisTool::Nonlinear | AnalysisTool::FibreSection) {
            d.nl = NonlinearSettings::default();
        } else if d.tool == AnalysisTool::SectionOptimize {
            d.opt = OptimizeSettings::default();
        } else {
            d.data = AnalysisRoundData::default();
        }
        d.preview.clear();
    }
    if apply && apply_settings(app, &d) {
        d.message = Some(tr("Settings applied").to_string());
        d.error = None;
    }
    if preview && let Some(model) = app.project.model.clone() {
        let mut m = model;
        let _ = m.edit_loads(|l| l.analysis_round = d.data.clone());
        d.preview = generate_combinations(&m);
        d.message = Some(trf!(
            "{} combinations previewed",
            "已预览 {} 个组合",
            d.preview.len()
        ));
    }
    if apply_combos
        && apply_settings(app, &d)
        && let Some(mut model) = app.project.model.clone()
    {
        let combos = generate_combinations(&model);
        match apply_combinations(&mut model, &combos) {
            Ok(n) => {
                if app.commit_edit(model, tr("Auto Load Combinations")) {
                    d.message = Some(trf!("{} combinations generated", "已生成 {} 个组合", n));
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if gen_lateral
        && apply_settings(app, &d)
        && let Some(mut model) = app.project.model.clone()
    {
        match generate_lateral_case(&mut model) {
            Ok(name) => {
                if app.commit_edit(model, tr("Lateral Load Generator")) {
                    d.message = Some(trf!("Load case {} generated", "已生成荷载工况 {}", name));
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if add_vehicle {
        let presets = vehicle_presets();
        if let (Some(mut model), Some(preset)) =
            (app.project.model.clone(), presets.get(d.vehicle_idx))
        {
            match add_vehicle_preset(&mut model, preset) {
                Ok(name) => {
                    if app.commit_edit(model, tr("Vehicle Library (HL-93/LM1/AS 5100)")) {
                        d.message = Some(trf!("Vehicle {} added", "已添加车辆 {}", name));
                        d.error = None;
                    }
                }
                Err(e) => d.error = Some(e),
            }
        }
    }
    if apply_opt {
        match &app.analysis_round.output {
            Some((_, AnalysisRoundOutput::Optimize { proposal })) => {
                let proposal = (**proposal).clone();
                if let Some(mut model) = app.project.model.clone() {
                    match apply_proposal(&mut model, &proposal) {
                        Ok(n) => {
                            if app.commit_edit(model, tr("Section Optimization")) {
                                d.message = Some(trf!(
                                    "Proposal applied: {} member(s) resized",
                                    "已应用建议：{} 个单元已调整截面",
                                    n
                                ));
                                d.error = None;
                            }
                        }
                        Err(e) => d.error = Some(e),
                    }
                }
            }
            _ => {
                d.error = Some(tr("No optimisation proposal — run first").to_string());
            }
        }
    }
    if export_csv {
        let text = if d.tool == AnalysisTool::Hysteresis {
            match &app.analysis_round.output {
                Some((_, AnalysisRoundOutput::NonlinearTimeHistory { output, .. }))
                    if !output.hysteresis.is_empty() =>
                {
                    Some(hysteresis_csv(output))
                }
                _ => None,
            }
        } else if d.tool == AnalysisTool::Spectrum {
            app.analysis_round
                .spectrum_cache
                .as_ref()
                .map(|c| c.csv.clone())
        } else {
            match &app.analysis_round.output {
                Some((
                    _,
                    AnalysisRoundOutput::TimeHistory {
                        result, node, dir, ..
                    },
                )) => Some(th_csv(result, *node, *dir)),
                Some((_, AnalysisRoundOutput::Harmonic { result, node, dir })) => {
                    Some(harmonic_csv(result, *node, *dir))
                }
                Some((_, AnalysisRoundOutput::Pushover { result, .. })) => {
                    Some(pushover_csv(result))
                }
                Some((_, AnalysisRoundOutput::Nonlinear { output })) => Some(nonlinear_csv(output)),
                Some((_, AnalysisRoundOutput::NonlinearTimeHistory { output, node, dir })) => {
                    Some(nonlinear_th_csv(output, *node, *dir))
                }
                Some((_, AnalysisRoundOutput::Optimize { .. })) => None,
                None => None,
            }
        };
        match text {
            Some(text) => match std::fs::write(&d.csv_path, &text) {
                Ok(()) => {
                    d.message = Some(trf!(
                        "Written {} ({} bytes)",
                        "已写入 {}（{} 字节）",
                        d.csv_path,
                        text.len()
                    ));
                    d.error = None;
                }
                Err(e) => d.error = Some(trf!("write failed: {e}", "写入失败：{e}")),
            },
            None => {
                d.error = Some(tr("No analysis result — run the analysis").to_string());
            }
        }
    }
    if export_report {
        let text = match &app.analysis_round.output {
            Some((_, AnalysisRoundOutput::Nonlinear { output })) => {
                Some(nonlinear_report(&output.settings, output))
            }
            _ => None,
        };
        match text {
            Some(text) => match std::fs::write(&d.report_path, &text) {
                Ok(()) => {
                    d.message = Some(trf!(
                        "Written {} ({} bytes)",
                        "已写入 {}（{} 字节）",
                        d.report_path,
                        text.len()
                    ));
                    d.error = None;
                }
                Err(e) => d.error = Some(trf!("write failed: {e}", "写入失败：{e}")),
            },
            None => {
                d.error = Some(tr("No analysis result — run the analysis").to_string());
            }
        }
    }
    if run && d.tool == AnalysisTool::Hysteresis {
        d.data.th.method = 2;
    }
    if run && apply_settings(app, &d) {
        let request = match d.tool {
            AnalysisTool::TimeHistory | AnalysisTool::Spectrum | AnalysisTool::Hysteresis => {
                if d.data.th.source == GroundSource::File {
                    match std::fs::read_to_string(&d.data.th.record_path) {
                        Ok(text) => match parse_record(&text, d.data.th.dt) {
                            Ok(rec) => Some(AnalysisRequest::TimeHistory(Some(rec))),
                            Err(e) => {
                                d.error = Some(e);
                                None
                            }
                        },
                        Err(e) => {
                            d.error = Some(trf!("read failed: {e}", "读取失败：{e}"));
                            None
                        }
                    }
                } else {
                    Some(AnalysisRequest::TimeHistory(None))
                }
            }
            AnalysisTool::Harmonic => Some(AnalysisRequest::Harmonic),
            AnalysisTool::Pushover => Some(AnalysisRequest::Pushover),
            AnalysisTool::Nonlinear => Some(AnalysisRequest::Nonlinear),
            AnalysisTool::SectionOptimize => Some(AnalysisRequest::Optimize),
            _ => None,
        };
        if let Some(req) = request {
            app.analysis_round.request = Some(req);
            if app.start_job(crate::ui::jobs::JobKind::AnalysisRound) {
                d.error = None;
                d.message = Some(tr("Running in the background…").to_string());
            } else {
                app.analysis_round.request = None;
            }
        }
    }
    if open && !close {
        app.analysis_round.draft = Some(d);
    }
}

/// `NX_ANALYSIS_DEMO=th|push|harm|combo|lat|veh|nl` (debug builds only)
/// stages a screenshot on the portal frame (`nl` uses the nonlinear demo
/// preset and pre-runs it so the curve/status tables show).
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    let Ok(scenario) = std::env::var("NX_ANALYSIS_DEMO") else {
        return;
    };
    if scenario == "fibre" {
        app.load_preset(crate::model::PresetModel::NonlinearDemo);
        app.open_analysis_tool(AnalysisTool::FibreSection);
        app.analysis_round.pin_right = true;
        if let Some(d) = app.analysis_round.draft.as_mut() {
            // Show a dissipating Clough loop + fibre assignment.
            d.nl.hysteresis.model = 2;
            d.nl.fibre.assign_mode = 1;
        }
        return;
    }
    if scenario == "opt" {
        app.load_preset(crate::model::PresetModel::Portal);
        app.open_analysis_tool(AnalysisTool::SectionOptimize);
        app.analysis_round.pin_right = true;
        return;
    }
    if scenario == "nlth" {
        app.load_preset(crate::model::PresetModel::NonlinearDemo);
        app.open_analysis_tool(AnalysisTool::TimeHistory);
        app.analysis_round.pin_right = true;
        if let Some(d) = app.analysis_round.draft.as_mut() {
            d.data.th.method = 2;
            d.data.th.duration = 3.0;
        }
        if let Some(model) = app.project.model.clone() {
            let mut m = model;
            if let Some(d) = app.analysis_round.draft.as_ref() {
                let _ = m.edit_loads(|l| l.analysis_round = d.data.clone());
            }
            if let Ok(out) = viewport_poc::analysis_round::run_time_history(&m, None) {
                app.analysis_round.output = Some((m.revision(), out));
            }
        }
        return;
    }
    if scenario == "nl" {
        app.load_preset(crate::model::PresetModel::NonlinearDemo);
        app.open_analysis_tool(AnalysisTool::Nonlinear);
        app.analysis_round.pin_right = true;
        if let Some(model) = app.project.model.as_ref()
            && let Ok(out) = viewport_poc::nonlinear::run_nonlinear(model)
        {
            app.analysis_round.output = Some((
                model.revision(),
                AnalysisRoundOutput::Nonlinear {
                    output: Box::new(out),
                },
            ));
        }
        return;
    }
    if scenario == "pp2b_hyst" {
        // PP2b screenshot: nonlinear demo, pre-run nonlinear TH,
        // open the hysteresis viewer on the first loop.
        app.load_preset(crate::model::PresetModel::NonlinearDemo);
        app.open_analysis_tool(AnalysisTool::Hysteresis);
        app.analysis_round.pin_right = true;
        if let Some(model) = app.project.model.clone() {
            let mut m = model;
            if let Some(d) = app.analysis_round.draft.as_mut() {
                d.data.th.method = 2;
                d.data.th.duration = 6.0;
                d.data.th.pga = 9.0;
                d.nl.my_knm = 2.0;
                d.nl.hysteresis.model = 2;
                d.nl.theta_y = 0.0005;
                let data = d.data.clone();
                let nl = d.nl.clone();
                let _ = m.edit_loads(|l| {
                    l.analysis_round = data;
                    l.nonlinear = nl;
                });
            }
            if let Ok(out) = viewport_poc::analysis_round::run_time_history(&m, None) {
                // Screenshot: show the loop with the largest
                // dissipated energy (most representative).
                if let viewport_poc::analysis_round::AnalysisRoundOutput::NonlinearTimeHistory {
                    output,
                    ..
                } = &out
                    && let Some(d) = app.analysis_round.draft.as_mut()
                {
                    d.hysteresis_idx = output
                        .hysteresis
                        .iter()
                        .enumerate()
                        .max_by(|(_, a), (_, b)| {
                            let da = output.series(a).map_or(0.0, |s| s.dissipated());
                            let db = output.series(b).map_or(0.0, |s| s.dissipated());
                            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                        })
                        .map_or(0, |(i, _)| i);
                }
                app.analysis_round.output = Some((m.revision(), out));
            }
        }
        return;
    }
    if scenario == "pp2a_fft" {
        // PP2a screenshot: pre-run the time history, open the FFT /
        // floor-spectrum dialog on the absolute-acceleration channel.
        app.load_preset(crate::model::PresetModel::Portal);
        app.open_analysis_tool(AnalysisTool::Spectrum);
        app.analysis_round.pin_right = true;
        if let Some(model) = app.project.model.clone() {
            let mut m = model;
            if let Some(d) = app.analysis_round.draft.as_ref() {
                let _ = m.edit_loads(|l| l.analysis_round = d.data.clone());
            }
            if let Ok(out) = viewport_poc::analysis_round::run_time_history(&m, None) {
                app.analysis_round.output = Some((m.revision(), out));
            }
        }
        return;
    }
    app.load_preset(crate::model::PresetModel::Portal);
    let tool = match scenario.as_str() {
        "push" => AnalysisTool::Pushover,
        "harm" => AnalysisTool::Harmonic,
        "combo" => AnalysisTool::AutoCombo,
        "lat" => AnalysisTool::Lateral,
        "veh" => AnalysisTool::VehicleLibrary,
        _ => AnalysisTool::TimeHistory,
    };
    app.open_analysis_tool(tool);
    app.analysis_round.pin_right = true;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tool_labels() {
        for t in AnalysisTool::ALL {
            assert!(!t.label().is_empty());
        }
    }

    /// Every literal passed to `tr` here, and every tool label, has a
    /// Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("analysis.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            for (i, _) in src.match_indices(pat) {
                let rest = &src[i + pat.len()..];
                let end = rest.find('"').unwrap();
                let lit = &rest[..end];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
            }
        }
        for t in AnalysisTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }
}
