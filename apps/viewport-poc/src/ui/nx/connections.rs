//! Civil NX *Design › Connection Design*: steel member-end connection
//! checks to GB 50017-2017 Chapter 11 (fillet / butt welds, ordinary
//! bolts, high-strength friction bolts) and ANSI/AISC 360 Chapter J
//! basics (legacy-rewrite round 4): Design Code parameters, connection
//! definitions (member + end + kind + weld/bolt layout summary),
//! design combinations and Connection Code Check with the ratio colour
//! map and result table.  Seismic connection detailing is deferred.
//!
//! Input lives in `LoadsData::connections`; every change goes through
//! [`ViewportApp::commit_prop`] (one undo step, saved with the project).
//! Every code-derived value has its code default, a Reset button and its
//! verification status (hover = source).

use crate::ui::dock::DockableWindow;
use egui;

use design_codes::connections::{self, AiscConnCoefficients, ConnKind, GbConnCoefficients};
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::connection_design::{
    ConnCode, ConnParam, ConnResults, ConnectionData, add_default_connections,
};
use viewport_poc::edit_model::EditModel;

use super::super::theme;
use super::p2::fmt_num;
use super::steel_intl::{coeff_grid, reset, role_list};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnTool {
    Parameters,
    Definitions,
    Combinations,
    Perform,
}

impl ConnTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [ConnTool; 4] = [
        ConnTool::Parameters,
        ConnTool::Definitions,
        ConnTool::Combinations,
        ConnTool::Perform,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            ConnTool::Parameters => "Connection Design Parameters",
            ConnTool::Definitions => "Connection Definitions",
            ConnTool::Combinations => "Connection Design Combinations",
            ConnTool::Perform => "Connection Code Check",
        }
    }
}

#[derive(Debug, Clone)]
pub struct ConnDraft {
    pub tool: ConnTool,
    pub data: ConnectionData,
    /// Selected connection index in `data.connections`.
    pub selected: usize,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct ConnState {
    pub draft: Option<ConnDraft>,
    pub pin_right: bool,
    pub results: Option<(u64, ConnResults)>,
    pub show_map: bool,
    pub report: Option<String>,
}

/// English grid labels (provenance labels are Chinese; shown on hover).
fn en_label(key: &str) -> &str {
    match key {
        // GB 50017 Ch. 11
        "beta_f" => "βf frontal fillet-weld strength increase (§11.2)",
        "throat_factor" => "Throat factor, he = 0.7·hf (GB) / 0.707·w (AISC)",
        "crater_hf" => "End-crater deduction per weld end (×hf)",
        "max_len_hf" => "Side-weld αf reduction start length (×hf, §11.2.6)",
        "min_len_hf" => "Min. effective weld length (×hf)",
        "min_len_mm" => "Min. effective weld length (mm)",
        "bolt_ae_ratio" => "Bolt effective-area ratio Ae/A (tension)",
        "mu" => "μ friction-surface slip coefficient (Table 11.4.2)",
        "slip_factor" => "Slip-resistance factor 0.9 in Nvb = 0.9·nf·μ·P",
        "friction_tension_factor" => "Friction-bolt tension factor 0.8·P",
        "pretension_override_kn" => "Pretension P override (kN, 0 = table)",
        "hole_factor" => "Hole-type factor k (standard hole = 1.0)",
        // AISC 360 Ch. J
        "fexx" => "FEXX weld-metal strength (MPa, E70 = 482)",
        "phi" => "φ welds / bolts (LRFD, J2/J3)",
        "omega" => "Ω welds / bolts (ASD, J2/J3)",
        "weld_factor" => "Fillet-weld nominal stress factor 0.6·FEXX (J2.4)",
        "bearing_lc_factor" => "Bearing coefficient 1.2·lc·t·Fu (J3.10)",
        "bearing_cap_factor" => "Bearing cap 2.4·d·t·Fu (J3.10)",
        "fu_override" => "Bearing material Fu override (MPa, 0 = steel fu)",
        k => k,
    }
}

/// Steel grades offered for the connected steel (GB rows carry the
/// weld/bolt strengths; the rest supply Fu for AISC bearing).
const STEEL_GRADES: [&str; 11] = [
    "Q235",
    "Q345",
    "Q390",
    "Q420",
    "Q460",
    "A36",
    "A572 Gr.50",
    "A992",
    "S235",
    "S355",
    "S460",
];

impl ViewportApp {
    pub(crate) fn open_connection_tool(&mut self, tool: ConnTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        self.connections.draft = Some(ConnDraft {
            tool,
            data: model.loads().connections.clone(),
            selected: 0,
            error: None,
        });
    }

    pub(crate) fn perform_connection_design(&mut self) -> Result<usize, String> {
        if self.project.analysis_status() != AnalysisStatus::Current {
            self.run_solve();
        }
        if self.project.analysis_status() != AnalysisStatus::Current {
            return Err("analysis failed — see messages".into());
        }
        let model = self.project.model.as_ref().ok_or("no model")?;
        let an = self.project.analysis.as_ref().ok_or("no analysis")?;
        let r = viewport_poc::connection_design::run(model, an)?;
        let n = r.n_ng();
        self.connections.results = Some((model.revision(), r));
        Ok(n)
    }
}

pub(crate) fn current_results(app: &ViewportApp) -> Option<&ConnResults> {
    let rev = app.project.model.as_ref()?.revision();
    app.connections
        .results
        .as_ref()
        .filter(|(r, _)| *r == rev)
        .map(|(_, r)| r)
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.connections.draft.take() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let mut open = true;
    let (mut apply, mut close, mut perform, mut export) = (false, false, false, false);
    let sel_members: Vec<u32> = app.selected.members().iter().map(|m| m.0).collect();
    let mut show_map = app.connections.show_map;
    let res = current_results(app).cloned();
    let mut win = egui::Window::new(trs(d.tool.label()))
        .id(egui::Id::unique(("nx_conn", d.tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(880.0, 110.0));
    if app.connections.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    let tool = d.tool;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool != ConnTool::Perform && ui.button(tr("Apply")).clicked() {
                apply = true;
            }
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
    };
    win.dockable(
        ctx,
        egui::Id::unique(("nx_conn", d.tool.label())),
        trs(d.tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(620.0);
            match d.tool {
                ConnTool::Parameters => parameters_ui(ui, &mut d),
                ConnTool::Definitions => definitions_ui(ui, &mut d, model, &sel_members),
                ConnTool::Combinations => combinations_ui(ui, &mut d, model),
                ConnTool::Perform => perform_ui(
                    ui,
                    &d,
                    res.as_ref(),
                    &mut perform,
                    &mut export,
                    &mut show_map,
                ),
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );
    app.connections.show_map = show_map;
    if apply {
        match d.data.validate() {
            Ok(()) => {
                let data = d.data.clone();
                let label = trf!(
                    "{}: applied",
                    "{}：已应用",
                    viewport_poc::i18n::trs(d.tool.label())
                );
                if app.commit_prop(label, |m| m.edit_loads(|l| l.connections = data)) {
                    d.error = None;
                }
            }
            Err(e) => d.error = Some(e),
        }
    }
    if perform {
        d.error = None;
        app.start_job(crate::ui::jobs::JobKind::ConnectionDesign);
    }
    if export && let (Some(r), Some(m)) = (current_results(app), app.project.model.as_ref()) {
        let md = r.report_markdown(&m.loads().connections);
        let path = std::env::temp_dir().join("connection_design_report.md");
        match std::fs::write(&path, md) {
            Ok(()) => {
                app.connections.report = Some(path.display().to_string());
                app.messages.push(AppMessage::info(trf!(
                    "Report written to {}",
                    "报告已写入 {}",
                    path.display()
                )));
            }
            Err(e) => d.error = Some(trf!("report: {e}", "报告：{e}")),
        }
    }
    if open && !close {
        app.connections.draft = Some(d);
    }
}

fn code_selector(ui: &mut egui::Ui, d: &mut ConnDraft) {
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Design code"), |ui| {
        ui.radio_value(&mut d.data.code, 0, tr("GB 50017-2017 Ch. 11"));
        ui.radio_value(&mut d.data.code, 1, tr("ANSI/AISC 360 Ch. J"));
    });
    if d.data.conn_code() == ConnCode::Aisc {
        theme::form_row(ui, lw, tr("Design method"), |ui| {
            ui.radio_value(&mut d.data.method, 0, tr("LRFD (φ)"));
            ui.radio_value(&mut d.data.method, 1, tr("ASD (Ω)"));
        });
    }
}

fn parameters_ui(ui: &mut egui::Ui, d: &mut ConnDraft) {
    code_selector(ui, d);
    match d.data.conn_code() {
        ConnCode::Gb50017 => {
            ui.label(theme::small(tr(
                "GB 50017-2017 Chapter 11: fillet welds (§11.2, βf, \
                 effective length, αf long-weld reduction), butt welds, \
                 ordinary bolts (shear / bearing / tension, §11.4) and \
                 high-strength friction bolts (slip resistance, 0.8P \
                 tension). Butt-weld and bearing strength values are \
                 partial (2003-edition table / single source) and μ \
                 depends on surface treatment (Table 11.4.2). \
                 End-plate / base-plate design, fatigue and seismic \
                 connection detailing are not modelled.",
            )));
            let rows = GbConnCoefficients::provenance();
            coeff_grid(
                ui,
                &rows,
                d.data.gb_coeff.fields_mut(),
                "gb_conn_coeff",
                en_label,
            );
        }
        ConnCode::Aisc => {
            ui.label(theme::small(tr(
                "ANSI/AISC 360 Chapter J basics: fillet-weld metal \
                 (J2.4, 0.6·FEXX), CJP groove weld base metal, bolt \
                 shear / tension (Table J3.2) and bearing / tearout \
                 (J3.10), LRFD φ = 0.75 or ASD Ω = 2.00. Slip-critical \
                 resistance (J3.8), prying, block shear (in the AISC \
                 member round), fatigue and seismic detailing are not \
                 modelled (partial).",
            )));
            let rows = AiscConnCoefficients::provenance();
            coeff_grid(
                ui,
                &rows,
                d.data.aisc_coeff.fields_mut(),
                "aisc_conn_coeff",
                en_label,
            );
        }
    }
}

fn conn_summary(c: &ConnParam) -> String {
    format!(
        "{} · {} · {}",
        c.member,
        c.end_label(),
        tr(ConnKind::from_u8(c.kind).label())
    )
}

fn definitions_ui(ui: &mut egui::Ui, d: &mut ConnDraft, model: &EditModel, sel: &[u32]) {
    code_selector(ui, d);
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                !sel.is_empty(),
                egui::Button::new(trf!(
                    "Add for selection ({})",
                    "为选择集添加（{}）",
                    sel.len()
                )),
            )
            .clicked()
        {
            add_default_connections(&mut d.data, sel);
        }
        if ui
            .add_enabled(
                !model.members().is_empty(),
                egui::Button::new(tr("Add connection")),
            )
            .clicked()
        {
            let member = sel
                .first()
                .copied()
                .or_else(|| model.members().first().map(|m| m.id.0))
                .unwrap_or(0);
            d.data.connections.push(ConnParam {
                member,
                ..Default::default()
            });
            d.selected = d.data.connections.len() - 1;
        }
        if ui
            .add_enabled(
                !d.data.connections.is_empty(),
                egui::Button::new(tr("Delete connection")),
            )
            .clicked()
        {
            let i = d.selected.min(d.data.connections.len() - 1);
            d.data.connections.remove(i);
            d.selected = d.selected.min(d.data.connections.len().saturating_sub(1));
        }
    });
    ui.label(theme::small(tr(
        "Add for selection creates both-end fillet-weld defaults for \
         selected members without a connection yet.",
    )));
    if d.data.connections.is_empty() {
        ui.label(theme::small(tr(
            "No connections defined yet — add member-end connections above.",
        )));
        return;
    }
    d.selected = d.selected.min(d.data.connections.len() - 1);
    let lw = theme::form_label_width(ui);
    theme::form_row(ui, lw, tr("Connection"), |ui| {
        egui::ComboBox::from_id_salt("conn_list")
            .selected_text(trs(conn_summary(&d.data.connections[d.selected])))
            .show_ui(ui, |ui| {
                for (k, c) in d.data.connections.iter().enumerate() {
                    ui.selectable_value(&mut d.selected, k, trs(conn_summary(c)));
                }
            });
        ui.label(theme::small(trf!(
            "{} connection(s)",
            "共 {} 个连接",
            d.data.connections.len()
        )));
    });
    let code = d.data.conn_code();
    let c = &mut d.data.connections[d.selected];
    theme::form_row(ui, lw, tr("Member"), |ui| {
        egui::ComboBox::from_id_salt("conn_member")
            .selected_text(trs(c.member.to_string()))
            .show_ui(ui, |ui| {
                for m in model.members() {
                    ui.selectable_value(&mut c.member, m.id.0, trs(m.id.0.to_string()));
                }
            });
    });
    theme::form_row(ui, lw, tr("End"), |ui| {
        ui.radio_value(&mut c.end, 0, tr("i end"));
        ui.radio_value(&mut c.end, 1, tr("j end"));
    });
    theme::form_row(ui, lw, tr("Connection type"), |ui| {
        egui::ComboBox::from_id_salt("conn_kind")
            .selected_text(trs(ConnKind::from_u8(c.kind).label()))
            .show_ui(ui, |ui| {
                for (k, kind) in ConnKind::ALL.iter().enumerate() {
                    ui.selectable_value(&mut c.kind, k as u8, trs(kind.label()));
                }
            });
    });
    theme::form_row(ui, lw, tr("Steel grade"), |ui| {
        egui::ComboBox::from_id_salt("conn_steel")
            .selected_text(trs(&c.steel_grade))
            .show_ui(ui, |ui| {
                for g in STEEL_GRADES {
                    ui.selectable_value(&mut c.steel_grade, g.to_string(), trs(g));
                }
            });
    });
    // Bolt grades: the relevant set by code + kind.
    let bolt_grades: Vec<&str> = match (code, ConnKind::from_u8(c.kind)) {
        (ConnCode::Gb50017, ConnKind::OrdinaryBolts) => {
            connections::GB_BOLT_GRADES.iter().map(|g| g.name).collect()
        }
        (ConnCode::Gb50017, ConnKind::FrictionBolts) => vec!["8.8", "10.9"],
        (ConnCode::Aisc, ConnKind::OrdinaryBolts | ConnKind::FrictionBolts) => {
            connections::AISC_BOLT_GROUPS
                .iter()
                .map(|g| g.name)
                .collect()
        }
        _ => Vec::new(),
    };
    if !bolt_grades.is_empty() {
        theme::form_row(ui, lw, tr("Bolt grade"), |ui| {
            egui::ComboBox::from_id_salt("conn_bolt_grade")
                .selected_text(trs(&c.bolt_grade))
                .show_ui(ui, |ui| {
                    for g in &bolt_grades {
                        ui.selectable_value(&mut c.bolt_grade, g.to_string(), trs(*g));
                    }
                });
        });
    }
    if code == ConnCode::Aisc {
        theme::form_row(ui, lw, tr("Options"), |ui| {
            ui.checkbox(
                &mut c.threads_excluded,
                tr("Threads excluded from shear plane (Table J3.2)"),
            );
        });
    }
    let def = ConnParam::default();
    let num_row = |ui: &mut egui::Ui, label: &str, v: &mut f64, dv: f64, note: &str| {
        theme::form_row(ui, lw, tr(label), |ui| {
            ui.add(egui::DragValue::new(v).speed(0.1).max_decimals(4));
            if reset(ui, *v != dv) {
                *v = dv;
            }
            if !note.is_empty() {
                ui.label(theme::small(tr(note)));
            }
        });
    };
    match ConnKind::from_u8(c.kind) {
        ConnKind::FilletWeld => {
            num_row(
                ui,
                "Weld leg size hf (mm)",
                &mut c.weld_size,
                def.weld_size,
                "",
            );
            num_row(
                ui,
                "Side weld length (mm, total)",
                &mut c.weld_len_side,
                def.weld_len_side,
                "along the force",
            );
            num_row(
                ui,
                "Frontal weld length (mm, total)",
                &mut c.weld_len_front,
                def.weld_len_front,
                "transverse to the force",
            );
        }
        ConnKind::ButtWeld => {
            num_row(
                ui,
                "Butt weld thickness t (mm)",
                &mut c.butt_t,
                def.butt_t,
                "",
            );
            num_row(
                ui,
                "Butt weld length lw (mm)",
                &mut c.butt_len,
                def.butt_len,
                "",
            );
        }
        ConnKind::OrdinaryBolts | ConnKind::FrictionBolts => {
            num_row(ui, "Bolt diameter d (mm)", &mut c.bolt_d, def.bolt_d, "");
            theme::form_row(ui, lw, tr("Bolt count"), |ui| {
                ui.add(
                    egui::DragValue::new(&mut c.bolt_count)
                        .speed(1)
                        .range(1..=200),
                );
                if reset(ui, c.bolt_count != def.bolt_count) {
                    c.bolt_count = def.bolt_count;
                }
            });
            num_row(
                ui,
                "Shear planes nv",
                &mut c.shear_planes,
                def.shear_planes,
                "",
            );
            num_row(
                ui,
                "Bearing thickness Σt (mm)",
                &mut c.bearing_t,
                def.bearing_t,
                "thinner connected part",
            );
            num_row(
                ui,
                "Clear distance lc (mm, 0 = cap only)",
                &mut c.clear_dist,
                def.clear_dist,
                "AISC bearing / tearout",
            );
            if ConnKind::from_u8(c.kind) == ConnKind::FrictionBolts {
                num_row(
                    ui,
                    "Friction surfaces nf",
                    &mut c.friction_surfaces,
                    def.friction_surfaces,
                    "",
                );
            }
        }
    }
    theme::form_row(ui, lw, tr("Options"), |ui| {
        ui.checkbox(&mut c.exclude, tr("Exclude from connection design"));
    });
}

fn combinations_ui(ui: &mut egui::Ui, d: &mut ConnDraft, model: &EditModel) {
    code_selector(ui, d);
    if model.combinations().is_empty() {
        ui.label(theme::small(tr(
            "No combinations yet — define load combinations first (Load tab).",
        )));
        return;
    }
    ui.strong(tr("Strength combinations"));
    role_list(ui, model, &mut d.data.combos_uls, "conn_uls");
    ui.label(theme::small(tr(
        "Empty list = all combinations. Both max and min sides of a \
         combination are checked at each connection end. Combinations \
         are user-defined and are not generated or verified here — \
         select the combinations of the chosen code and method.",
    )));
}

fn perform_ui(
    ui: &mut egui::Ui,
    d: &ConnDraft,
    res: Option<&ConnResults>,
    perform: &mut bool,
    export: &mut bool,
    show_map: &mut bool,
) {
    ui.label(theme::small(tr(
        "GB 50017-2017 Chapter 11 or ANSI/AISC 360 Chapter J checks at \
         every defined member-end connection; governing check and \
         combination per connection. Set the code in Connection Design \
         Parameters and the layouts in Connection Definitions.",
    )));
    let _ = d;
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Connection Code Check")).clicked() {
            *perform = true;
        }
        if ui
            .add_enabled(res.is_some(), egui::Button::new(tr("Export report (.md)")))
            .clicked()
        {
            *export = true;
        }
        ui.checkbox(show_map, tr("Connection Result Diagram (ratio map)"));
    });
    match res {
        None => {
            ui.label(theme::small(tr(
                "No current design result (run Connection Code Check).",
            )));
        }
        Some(r) => {
            ui.label(trf!(
                "{} · {} connection(s) checked · {} NG · {} skipped",
                "{} · 已验算 {} 个连接 · {} 个 NG · 跳过 {} 个",
                r.code_label,
                r.connections.len(),
                r.n_ng(),
                r.n_skipped
            ));
            let mut kinds: Vec<(&str, &str, &str)> = Vec::new();
            for row in &r.rows {
                if !kinds.iter().any(|k| k.0 == row.kind) {
                    kinds.push((row.kind, row.label, row.clause));
                }
            }
            egui::Grid::new("conn_sum")
                .num_columns(5)
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Check", "Clause", "Rows", "NG", "Max ratio"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for (kind, label, clause) in kinds {
                        let rows: Vec<_> = r.rows.iter().filter(|x| x.kind == kind).collect();
                        let ng = rows.iter().filter(|x| !x.ok()).count();
                        let mx = rows.iter().map(|x| x.ratio).fold(0.0f64, f64::max);
                        ui.label(trs(label));
                        ui.label(trs(clause));
                        ui.label(trs(rows.len().to_string()));
                        let t = egui::RichText::new(trs(ng.to_string()));
                        ui.label(trs(if ng > 0 {
                            t.color(egui::Color32::from_rgb(230, 80, 60))
                        } else {
                            t
                        }));
                        ui.label(trs(format!("{mx:.3}")));
                        ui.end_row();
                    }
                });
            ui.separator();
            egui::ScrollArea::vertical()
                .id_salt("conn_list_sum")
                .max_height(220.0)
                .show(ui, |ui| {
                    egui::Grid::new("conn_mem")
                        .num_columns(7)
                        .striped(true)
                        .show(ui, |ui| {
                            for h in [
                                "Member",
                                "End",
                                "Type",
                                "Governing check",
                                "Ratio",
                                "Combination",
                                "Result",
                            ] {
                                ui.strong(tr(h));
                            }
                            ui.end_row();
                            for m in &r.connections {
                                ui.label(trs(m.member.to_string()));
                                ui.label(trs(if m.end == 1 { "j" } else { "i" }));
                                ui.label(trs(&m.kind_label));
                                ui.label(trs(&m.governing_label));
                                let t = egui::RichText::new(trs(format!("{:.3}", m.ratio)));
                                ui.label(trs(if m.ratio > 1.0 {
                                    t.color(egui::Color32::from_rgb(230, 80, 60))
                                } else {
                                    t
                                }));
                                ui.label(trs(&m.combo));
                                ui.label(trs(if m.ratio <= 1.0 { "OK" } else { "NG" }));
                                ui.end_row();
                            }
                        });
                });
            for w in &r.warnings {
                ui.label(theme::small(format!("⚠ {}", tr(w))));
            }
        }
    }
}

// ── Viewport overlay: ratio colour map ─────────────────────────────────

pub fn draw_overlays(app: &ViewportApp, rect: egui::Rect, painter: &egui::Painter, w: f64, h: f64) {
    if !app.connections.show_map {
        return;
    }
    let (Some(model), Some(r)) = (app.project.model.as_ref(), current_results(app)) else {
        return;
    };
    let proj = |p: [f64; 3]| {
        app.camera
            .project(p, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    };
    let ratios = r.member_ratios();
    let font = egui::FontId::proportional(11.0);
    let mut last_label: Option<egui::Pos2> = None;
    for m in model.members() {
        let Some(&q) = ratios.get(&m.id.0) else {
            continue;
        };
        let (Some(a), Some(b)) = (model.node(m.node_i), model.node(m.node_j)) else {
            continue;
        };
        if let (Some(pa), Some(pb)) = (proj([a.x, a.y, a.z]), proj([b.x, b.y, b.z])) {
            painter.line_segment(
                [pa, pb],
                egui::Stroke::new(7.0_f32, super::p9::ratio_color(q)),
            );
            let at = pa.lerp(pb, 0.5);
            if last_label.is_some_and(|l| (l - at).length() < 34.0) {
                continue;
            }
            last_label = Some(at);
            crate::ui::labels::text(
                painter,
                at + egui::vec2(0.0, -10.0),
                egui::Align2::CENTER_BOTTOM,
                format!("{q:.2}"),
                font.clone(),
                super::p9::ratio_color(q),
                crate::ui::labels::PRIO_VALUE,
            );
        }
    }
    let x0 = rect.left() + 12.0;
    let y0 = rect.top() + 118.0;
    painter.text(
        egui::pos2(x0, y0),
        egui::Align2::LEFT_TOP,
        trf!(
            "Connection design ({}): governing demand / capacity per member",
            "连接设计（{}）：各构件控制需求 / 抗力",
            r.code_label
        ),
        font.clone(),
        egui::Color32::LIGHT_GRAY,
    );
    for (k, q) in [0.0, 0.4, 0.8, 0.9, 1.0, 1.2].iter().enumerate() {
        let r0 = egui::Rect::from_min_size(
            egui::pos2(x0 + 52.0 * k as f32, y0 + 18.0),
            egui::vec2(50.0, 12.0),
        );
        painter.rect_filled(r0, 0.0, super::p9::ratio_color(*q));
        painter.text(
            r0.center_bottom() + egui::vec2(0.0, 2.0),
            egui::Align2::CENTER_TOP,
            if *q >= 1.2 {
                "NG".to_string()
            } else {
                format!("{q:.1}")
            },
            font.clone(),
            egui::Color32::LIGHT_GRAY,
        );
    }
}

// ── Tables ──────────────────────────────────────────────────────────────

pub(crate) fn model_rows(model: &EditModel) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let data = &model.loads().connections;
    let header = [
        "Member",
        "End",
        "Type",
        "Code",
        "Steel grade",
        "Bolt grade",
        "hf / t (mm)",
        "Weld length (mm)",
        "Bolt d (mm)",
        "Bolts",
        "Shear planes",
        "Σt (mm)",
        "Exclude",
    ]
    .map(s)
    .to_vec();
    let rows = data
        .connections
        .iter()
        .map(|c| {
            let kind = ConnKind::from_u8(c.kind);
            vec![
                c.member.to_string(),
                c.end_label().into(),
                kind.label().into(),
                data.conn_code().label().into(),
                c.steel_grade.clone(),
                c.bolt_grade.clone(),
                fmt_num(match kind {
                    ConnKind::FilletWeld => c.weld_size,
                    ConnKind::ButtWeld => c.butt_t,
                    _ => 0.0,
                }),
                fmt_num(match kind {
                    ConnKind::FilletWeld => c.weld_len_side + c.weld_len_front,
                    ConnKind::ButtWeld => c.butt_len,
                    _ => 0.0,
                }),
                fmt_num(c.bolt_d),
                c.bolt_count.to_string(),
                fmt_num(c.shear_planes),
                fmt_num(c.bearing_t),
                if c.exclude { "yes".into() } else { "no".into() },
            ]
        })
        .collect();
    (header, rows)
}

pub(crate) fn result_rows(app: &ViewportApp) -> (Vec<String>, Vec<Vec<String>>) {
    let s = |t: &str| t.to_string();
    let Some(r) = current_results(app) else {
        return (
            vec![s(
                "(no current connection design result — Design › Connection Design › Connection Code Check)",
            )],
            Vec::new(),
        );
    };
    let header = [
        "Member",
        "End",
        "Check",
        "Clause",
        "Demand",
        "Capacity",
        "Ratio",
        "Combination",
        "Result",
    ]
    .map(s)
    .to_vec();
    let rows = r
        .rows
        .iter()
        .map(|x| {
            vec![
                x.member.to_string(),
                if x.end == 1 { "j".into() } else { "i".into() },
                viewport_poc::i18n::tr(x.label).to_string(),
                x.clause.into(),
                fmt_num(x.demand),
                fmt_num(x.capacity),
                format!("{:.3}", x.ratio),
                x.combo.clone(),
                if x.ok() { "OK".into() } else { "NG".into() },
            ]
        })
        .collect();
    (header, rows)
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_CONN_DEMO=<scenario>` (debug builds only): `params`,
/// `definitions`, `combos`, `results`, `map`.  Built on the AISC/EC3
/// demo frame with both-end connections on every member (fillet welds
/// on columns, M20 8.8 friction bolts ×4 on beam ends).
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_CONN_DEMO") else {
        return;
    };
    let mut model = viewport_poc::steel_intl_design::steel_intl_demo_frame();
    let all: Vec<u32> = model.members().iter().map(|m| m.id.0).collect();
    // Beams are the horizontal members of the demo frame.
    let beams: Vec<u32> = model
        .members()
        .iter()
        .filter(|m| {
            let (a, b) = (model.node(m.node_i), model.node(m.node_j));
            matches!((a, b), (Some(a), Some(b)) if (a.z - b.z).abs() < 1e-9)
        })
        .map(|m| m.id.0)
        .collect();
    let uls: Vec<u32> = model
        .combinations()
        .iter()
        .filter(|c| c.name == "LRFD1" || c.name == "LRFD2")
        .map(|c| c.id.0)
        .collect();
    model
        .edit_loads(|l| {
            add_default_connections(&mut l.connections, &all);
            for c in &mut l.connections.connections {
                if beams.contains(&c.member) {
                    c.kind = 3; // high-strength friction bolts
                    c.bolt_grade = "8.8".into();
                    c.bolt_d = 20.0;
                    c.bolt_count = 4;
                } else {
                    // Column ends: full-perimeter fillet weld summary
                    // sized for the demo frame moments.
                    c.weld_size = 12.0;
                    c.weld_len_side = 1000.0;
                    c.weld_len_front = 400.0;
                }
            }
            l.connections.combos_uls = uls;
        })
        .expect("demo edit");
    app.project
        .load_model("Connection demo frame".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.display.show_node_labels = false;
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.connections.pin_right = true;
    app.camera
        .set_view(viewport_poc::camera::StandardView::Front);
    app.camera.zoom(0.55);
    if let Some(t) = crate::ui::nx::registry::tab_named("Design") {
        app.nx_tab = t;
    }
    let run = |app: &mut ViewportApp| {
        if let Err(e) = app.perform_connection_design() {
            app.messages.push(AppMessage::error(e));
        }
    };
    match scenario.as_str() {
        "params" => {
            app.table_kind = TableKind::ConnectionDesign;
            app.open_connection_tool(ConnTool::Parameters);
        }
        "definitions" => {
            app.table_kind = TableKind::ConnectionDesign;
            app.open_connection_tool(ConnTool::Definitions);
        }
        "combos" => {
            app.table_kind = TableKind::Combination;
            app.open_connection_tool(ConnTool::Combinations);
        }
        "results" => {
            run(app);
            app.table_kind = TableKind::ConnectionResult;
            app.open_connection_tool(ConnTool::Perform);
        }
        "map" => {
            run(app);
            app.connections.show_map = true;
            app.table_kind = TableKind::ConnectionResult;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_rows_and_en_labels() {
        for t in ConnTool::ALL {
            assert!(!t.label().is_empty());
        }
        let mut m = viewport_poc::steel_intl_design::steel_intl_demo_frame();
        let all: Vec<u32> = m.members().iter().map(|x| x.id.0).collect();
        m.edit_loads(|l| {
            add_default_connections(&mut l.connections, &all);
        })
        .unwrap();
        let (h, rows) = model_rows(&m);
        assert_eq!(rows.len(), 42);
        assert!(rows.iter().all(|r| r.len() == h.len()));
        assert!(rows.iter().all(|r| r[2] == "Fillet weld"));
        for r in GbConnCoefficients::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
        }
        for r in AiscConnCoefficients::provenance() {
            assert_ne!(en_label(r.key), r.key, "no English label for {}", r.key);
        }
    }
}
