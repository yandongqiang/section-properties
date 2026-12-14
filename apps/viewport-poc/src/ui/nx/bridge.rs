//! Bridge tab wizards + precamber (roadmap round 2): PSC box girder
//! wizard, steel–concrete composite girder wizard (multi-step dialogs
//! with preview counts) and General / FCM Camber control, graph and
//! table.  Generation lives in [`viewport_poc::bridge_wizards`]; camber
//! arithmetic in [`viewport_poc::precamber`].  Generating replaces the
//! current model as one undo step (the inputs persist in the project).

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use viewport_poc::app_state::{AnalysisStatus, AppMessage};
use viewport_poc::bridge_wizards::{
    CompositeWizardInput, DeckCastSequence, PscBoxWizardInput, PscConstruction, WizardSummary,
    composite_wizard, psc_box_wizard,
};
use viewport_poc::edit_model::EditModel;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::precamber::{
    LiveSource, PrecamberData, apply_precamber, compute_precamber, precamber_csv, remove_precamber,
};
use viewport_poc::trf;
use viewport_poc::units::{Quantity, UnitSystem};
use viewport_poc::wizards as wz;

use super::super::theme;
use super::p2::{fmt_num, unit_drag};
use super::p8::xy_plot;

/// Bridge wizard / camber tools (one per registry entry).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BridgeTool {
    PscBox,
    PscOption,
    CompositeOption,
    SteelComposite,
    GeneralCamberControl,
    GeneralCamberGraph,
    GeneralCamberTable,
    FcmCamberControl,
    FcmCamberGraph,
    FcmCamberTable,
}

impl BridgeTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [BridgeTool; 10] = [
        BridgeTool::PscBox,
        BridgeTool::PscOption,
        BridgeTool::CompositeOption,
        BridgeTool::SteelComposite,
        BridgeTool::GeneralCamberControl,
        BridgeTool::GeneralCamberGraph,
        BridgeTool::GeneralCamberTable,
        BridgeTool::FcmCamberControl,
        BridgeTool::FcmCamberGraph,
        BridgeTool::FcmCamberTable,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            BridgeTool::PscBox => "PSC Box Bridge",
            BridgeTool::PscOption => "PSC Bridge Option",
            BridgeTool::CompositeOption => "Composite Option",
            BridgeTool::SteelComposite => "Steel Composite Girder Bridge Wizard",
            BridgeTool::GeneralCamberControl => "General Camber Control",
            BridgeTool::GeneralCamberGraph => "General Camber Graph View",
            BridgeTool::GeneralCamberTable => "General Camber Table",
            BridgeTool::FcmCamberControl => "FCM Camber Control",
            BridgeTool::FcmCamberGraph => "FCM Camber Graph View",
            BridgeTool::FcmCamberTable => "FCM Camber Table",
        }
    }

    pub const fn is_camber(self) -> bool {
        matches!(
            self,
            BridgeTool::GeneralCamberControl
                | BridgeTool::GeneralCamberGraph
                | BridgeTool::GeneralCamberTable
                | BridgeTool::FcmCamberControl
                | BridgeTool::FcmCamberGraph
                | BridgeTool::FcmCamberTable
        )
    }
    pub const fn is_fcm(self) -> bool {
        matches!(
            self,
            BridgeTool::FcmCamberControl | BridgeTool::FcmCamberGraph | BridgeTool::FcmCamberTable
        )
    }
    pub const fn is_composite(self) -> bool {
        matches!(
            self,
            BridgeTool::CompositeOption | BridgeTool::SteelComposite
        )
    }
}

#[derive(Debug, Clone)]
pub struct BridgeDraft {
    pub tool: BridgeTool,
    /// Wizard step (0..=4) or camber tab (0 control, 1 graph, 2 table).
    pub step: usize,
    pub psc: PscBoxWizardInput,
    pub psc_spans_text: String,
    pub composite: CompositeWizardInput,
    pub composite_spans_text: String,
    pub camber: PrecamberData,
    pub confirm_replace: bool,
    pub solve_after: bool,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct BridgeState {
    pub draft: Option<BridgeDraft>,
    pub pin_right: bool,
}

impl ViewportApp {
    pub(crate) fn open_bridge_tool(&mut self, tool: BridgeTool) {
        let units = self.display_units();
        let l = units.factor(Quantity::Length);
        let (psc, composite, camber) = match self.project.model.as_ref() {
            Some(m) => (
                m.loads().bridge.psc.clone(),
                m.loads().bridge.composite.clone(),
                m.loads().precamber.clone(),
            ),
            None => (
                PscBoxWizardInput::default(),
                CompositeWizardInput::default(),
                PrecamberData::default(),
            ),
        };
        let step = match tool {
            BridgeTool::PscOption => 2,
            BridgeTool::CompositeOption => 2,
            BridgeTool::GeneralCamberGraph | BridgeTool::FcmCamberGraph => 1,
            BridgeTool::GeneralCamberTable | BridgeTool::FcmCamberTable => 2,
            _ => 0,
        };
        self.bridge.draft = Some(BridgeDraft {
            tool,
            step,
            psc_spans_text: wz::format_lengths(&psc.spans, l),
            composite_spans_text: wz::format_lengths(&composite.spans, l),
            psc,
            composite,
            camber,
            confirm_replace: false,
            solve_after: true,
            error: None,
        });
    }

    /// Generate the bridge model (one undo step) and optionally solve.
    pub(crate) fn apply_bridge_wizard(&mut self, d: &mut BridgeDraft) -> bool {
        let units = self.display_units();
        let built = match build_preview(d, units) {
            Ok(b) => b,
            Err(e) => {
                d.error = Some(e);
                return false;
            }
        };
        let mut model = built.model;
        if let Some(old) = self.project.model.as_ref() {
            model.ensure_revision_at_least(old.revision() + 1);
        }
        let label = trf!(
            "{}: {} nodes, {} elements, {} stages",
            "{}：{} 个节点，{} 个单元，{} 个施工阶段",
            trs(d.tool.label()),
            built.summary.nodes,
            built.summary.members,
            built.summary.stages
        );
        if !self.commit_edit(model, label.clone()) {
            return false;
        }
        self.selected.clear();
        self.messages.push(AppMessage::info(label));
        d.error = None;
        if self.scene.is_some() {
            self.fit_view();
        }
        if d.solve_after {
            self.run_solve();
        }
        true
    }
}

fn parse_spans(text: &str, units: UnitSystem) -> Result<Vec<f64>, String> {
    let l = units.factor(Quantity::Length);
    wz::parse_lengths(text)
        .map(|v| v.into_iter().map(|x| x * l).collect())
        .map_err(|e| trf!("Invalid length list ({})", "长度列表无效（{}）", e))
}

fn build_preview(
    d: &mut BridgeDraft,
    units: UnitSystem,
) -> Result<viewport_poc::bridge_wizards::GeneratedBridge, String> {
    if d.tool.is_composite() {
        d.composite.spans = parse_spans(&d.composite_spans_text, units)?;
        composite_wizard(&d.composite)
    } else {
        d.psc.spans = parse_spans(&d.psc_spans_text, units)?;
        psc_box_wizard(&d.psc)
    }
}

// ── Row helpers (label | value | reset | source) ─────────────────────────

fn reset_btn(ui: &mut egui::Ui, differs: bool) -> bool {
    ui.add_enabled(differs, egui::Button::new(tr("Reset")).small())
        .on_hover_text(tr("Reset to the default"))
        .clicked()
}

fn len_row(ui: &mut egui::Ui, label: &str, v: &mut f64, def: f64, units: UnitSystem) {
    ui.label(trs(label));
    ui.add(
        unit_drag(v, units, Quantity::Length)
            .speed(0.05 * units.factor(Quantity::Length))
            .range(-1e5..=1e5),
    );
    if reset_btn(ui, *v != def) {
        *v = def;
    }
    ui.label(theme::small(tr("wizard default")));
    ui.end_row();
}

fn num_row(ui: &mut egui::Ui, label: &str, v: &mut f64, def: f64, speed: f64, suffix: &str) {
    ui.label(trs(label));
    ui.add(
        egui::DragValue::new(v)
            .speed(speed)
            .range(-1e9..=1e9)
            .suffix(suffix),
    );
    if reset_btn(ui, *v != def) {
        *v = def;
    }
    ui.label(theme::small(tr("wizard default")));
    ui.end_row();
}

fn int_row(
    ui: &mut egui::Ui,
    label: &str,
    v: &mut u32,
    def: u32,
    range: std::ops::RangeInclusive<u32>,
) {
    ui.label(trs(label));
    ui.add(egui::DragValue::new(v).range(range));
    if reset_btn(ui, *v != def) {
        *v = def;
    }
    ui.label(theme::small(tr("wizard default")));
    ui.end_row();
}

fn check_row(ui: &mut egui::Ui, label: &str, v: &mut bool, def: bool) {
    ui.label(trs(label));
    ui.checkbox(v, "");
    if reset_btn(ui, *v != def) {
        *v = def;
    }
    ui.label(theme::small(tr("wizard default")));
    ui.end_row();
}

fn spans_row(ui: &mut egui::Ui, text: &mut String, def_spans: &[f64], units: UnitSystem) {
    let def = wz::format_lengths(def_spans, units.factor(Quantity::Length));
    ui.label(format!(
        "{} ({})",
        tr("Span lengths"),
        units.label(Quantity::Length)
    ));
    ui.add(
        egui::TextEdit::singleline(text)
            .desired_width(190.0)
            .hint_text(tr("e.g. 30, 40, 30")),
    );
    if reset_btn(ui, *text != def) {
        *text = def;
    }
    ui.label(theme::small(tr("wizard default")));
    ui.end_row();
}

fn grid(ui: &mut egui::Ui, id: &str, add: impl FnOnce(&mut egui::Ui)) {
    egui::Grid::new(id)
        .num_columns(4)
        .striped(true)
        .show(ui, add);
}

const PSC_STEPS: [&str; 5] = [
    "Spans and supports",
    "Box section",
    "Tendons",
    "Construction and loads",
    "Preview and generate",
];
const COMPOSITE_STEPS: [&str; 5] = [
    "Spans and girders",
    "Steel and deck",
    "Bracing and studs",
    "Construction and lanes",
    "Preview and generate",
];

fn psc_step_ui(ui: &mut egui::Ui, d: &mut BridgeDraft, units: UnitSystem) {
    let def = PscBoxWizardInput::default();
    let p = &mut d.psc;
    match d.step {
        0 => grid(ui, "psc_step0", |ui| {
            spans_row(ui, &mut d.psc_spans_text, &def.spans, units);
            len_row(
                ui,
                "Segment length",
                &mut p.segment_length,
                def.segment_length,
                units,
            );
            int_row(
                ui,
                "Minimum divisions per span",
                &mut p.min_divisions,
                def.min_divisions,
                1..=200,
            );
            check_row(
                ui,
                "Integral piers",
                &mut p.integral_piers,
                def.integral_piers,
            );
            len_row(
                ui,
                "Pier height",
                &mut p.pier_height,
                def.pier_height,
                units,
            );
            len_row(ui, "Pier width", &mut p.pier_width, def.pier_width, units);
            len_row(
                ui,
                "Pier thickness",
                &mut p.pier_thickness,
                def.pier_thickness,
                units,
            );
            ui.label(tr("Fixed bearing support (-1 = middle)"));
            ui.add(egui::DragValue::new(&mut p.fixed_support).range(-1..=12));
            if reset_btn(ui, p.fixed_support != def.fixed_support) {
                p.fixed_support = def.fixed_support;
            }
            ui.label(theme::small(tr("wizard default")));
            ui.end_row();
        }),
        1 => grid(ui, "psc_step1", |ui| {
            int_row(ui, "Box cells", &mut p.cells, def.cells, 1..=6);
            len_row(ui, "Midspan depth", &mut p.depth_mid, def.depth_mid, units);
            len_row(ui, "Pier depth", &mut p.depth_pier, def.depth_pier, units);
            num_row(
                ui,
                "Haunch length fraction",
                &mut p.haunch_fraction,
                def.haunch_fraction,
                0.01,
                "",
            );
            num_row(
                ui,
                "Haunch exponent",
                &mut p.haunch_exponent,
                def.haunch_exponent,
                0.1,
                "",
            );
            len_row(ui, "Top width", &mut p.top_width, def.top_width, units);
            len_row(
                ui,
                "Bottom width",
                &mut p.bottom_width,
                def.bottom_width,
                units,
            );
            len_row(
                ui,
                "Top slab thickness",
                &mut p.top_thickness,
                def.top_thickness,
                units,
            );
            len_row(
                ui,
                "Bottom slab thickness",
                &mut p.bottom_thickness,
                def.bottom_thickness,
                units,
            );
            len_row(
                ui,
                "Pier bottom slab thickness",
                &mut p.bottom_thickness_pier,
                def.bottom_thickness_pier,
                units,
            );
            len_row(
                ui,
                "Web thickness",
                &mut p.web_thickness,
                def.web_thickness,
                units,
            );
            len_row(
                ui,
                "Pier web thickness",
                &mut p.web_thickness_pier,
                def.web_thickness_pier,
                units,
            );
            len_row(
                ui,
                "Cantilever tip thickness",
                &mut p.cantilever_tip,
                def.cantilever_tip,
                units,
            );
            len_row(
                ui,
                "Section haunch",
                &mut p.section_haunch,
                def.section_haunch,
                units,
            );
            check_row(
                ui,
                "Diaphragms at supports",
                &mut p.diaphragm_at_supports,
                def.diaphragm_at_supports,
            );
            len_row(
                ui,
                "Intermediate diaphragm spacing (0 = none)",
                &mut p.diaphragm_spacing,
                def.diaphragm_spacing,
                units,
            );
            num_row(
                ui,
                "Diaphragm thickening factor",
                &mut p.diaphragm_factor,
                def.diaphragm_factor,
                0.1,
                "",
            );
            num_row(
                ui,
                "Concrete grade fcu,k",
                &mut p.concrete_grade,
                def.concrete_grade,
                1.0,
                " MPa",
            );
        }),
        2 => grid(ui, "psc_step2", |ui| {
            int_row(
                ui,
                "Span tendon bundles per span",
                &mut p.span_bundles,
                def.span_bundles,
                0..=40,
            );
            int_row(
                ui,
                "Strands per span bundle",
                &mut p.span_strands,
                def.span_strands,
                0..=40,
            );
            int_row(
                ui,
                "Straight tendon bundles per span",
                &mut p.straight_bundles,
                def.straight_bundles,
                0..=40,
            );
            int_row(
                ui,
                "Continuity tendon bundles per pier",
                &mut p.continuity_bundles,
                def.continuity_bundles,
                0..=40,
            );
            int_row(
                ui,
                "Strands per continuity bundle",
                &mut p.continuity_strands,
                def.continuity_strands,
                0..=40,
            );
            num_row(
                ui,
                "Continuity length fraction",
                &mut p.continuity_fraction,
                def.continuity_fraction,
                0.01,
                "",
            );
            len_row(
                ui,
                "Tendon cover from face",
                &mut p.tendon_cover,
                def.tendon_cover,
                units,
            );
            len_row(
                ui,
                "Anchorage eccentricity",
                &mut p.anchor_eccentricity,
                def.anchor_eccentricity,
                units,
            );
            num_row(
                ui,
                "Jacking ratio sigma-con/fpk",
                &mut p.con_ratio,
                def.con_ratio,
                0.01,
                "",
            );
            num_row(
                ui,
                "Top reinforcement As",
                &mut p.top_as,
                def.top_as,
                100.0,
                " mm2",
            );
            num_row(
                ui,
                "Bottom reinforcement As",
                &mut p.bottom_as,
                def.bottom_as,
                100.0,
                " mm2",
            );
            num_row(ui, "Stirrup area Asv", &mut p.asv, def.asv, 10.0, " mm2");
            num_row(ui, "Stirrup spacing sv", &mut p.sv, def.sv, 5.0, " mm");
        }),
        3 => {
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Construction method"));
                for m in PscConstruction::ALL {
                    ui.selectable_value(&mut p.construction, m, trs(m.label()));
                }
            });
            grid(ui, "psc_step3", |ui| {
                num_row(
                    ui,
                    "Stage duration",
                    &mut p.stage_duration,
                    def.stage_duration,
                    1.0,
                    " d",
                );
                num_row(
                    ui,
                    "Concrete age at activation",
                    &mut p.concrete_age,
                    def.concrete_age,
                    1.0,
                    " d",
                );
                num_row(
                    ui,
                    "Long-term duration",
                    &mut p.long_term_days,
                    def.long_term_days,
                    30.0,
                    " d",
                );
                num_row(ui, "Relative humidity", &mut p.rh, def.rh, 1.0, " %");
                num_row(
                    ui,
                    "Superimposed dead load",
                    &mut p.sidl_kn_m,
                    def.sidl_kn_m,
                    1.0,
                    " kN/m",
                );
                int_row(
                    ui,
                    "Traffic lanes",
                    &mut p.lane_count,
                    def.lane_count,
                    1..=8,
                );
                len_row(ui, "Lane width", &mut p.lane_width, def.lane_width, units);
                check_row(ui, "Highway Class II", &mut p.class_ii, def.class_ii);
            });
            ui.label(theme::small(tr(
                "Balanced cantilever needs integral piers; cantilever top tendons are the continuity bundles stressed at closure (partial).",
            )));
        }
        _ => {}
    }
}

fn composite_step_ui(ui: &mut egui::Ui, d: &mut BridgeDraft, units: UnitSystem) {
    let def = CompositeWizardInput::default();
    let p = &mut d.composite;
    match d.step {
        0 => grid(ui, "comp_step0", |ui| {
            spans_row(ui, &mut d.composite_spans_text, &def.spans, units);
            len_row(
                ui,
                "Segment length",
                &mut p.segment_length,
                def.segment_length,
                units,
            );
            int_row(
                ui,
                "Minimum divisions per span",
                &mut p.min_divisions,
                def.min_divisions,
                1..=200,
            );
            int_row(
                ui,
                "Girder count",
                &mut p.girder_count,
                def.girder_count,
                1..=12,
            );
            len_row(
                ui,
                "Girder spacing",
                &mut p.girder_spacing,
                def.girder_spacing,
                units,
            );
            len_row(ui, "Deck overhang", &mut p.overhang, def.overhang, units);
            ui.label(tr("Fixed bearing support (-1 = middle)"));
            ui.add(egui::DragValue::new(&mut p.fixed_support).range(-1..=12));
            if reset_btn(ui, p.fixed_support != def.fixed_support) {
                p.fixed_support = def.fixed_support;
            }
            ui.label(theme::small(tr("wizard default")));
            ui.end_row();
        }),
        1 => grid(ui, "comp_step1", |ui| {
            int_row(
                ui,
                "Webs per girder (1 = I, 2 = box)",
                &mut p.web_count,
                def.web_count,
                1..=2,
            );
            num_row(
                ui,
                "Top flange width",
                &mut p.top_flange_width_mm,
                def.top_flange_width_mm,
                5.0,
                " mm",
            );
            num_row(
                ui,
                "Top flange thickness",
                &mut p.top_flange_thickness_mm,
                def.top_flange_thickness_mm,
                1.0,
                " mm",
            );
            num_row(
                ui,
                "Web height",
                &mut p.web_height_mm,
                def.web_height_mm,
                10.0,
                " mm",
            );
            num_row(
                ui,
                "Web thickness",
                &mut p.web_thickness_mm,
                def.web_thickness_mm,
                1.0,
                " mm",
            );
            num_row(
                ui,
                "Bottom flange width",
                &mut p.bottom_flange_width_mm,
                def.bottom_flange_width_mm,
                5.0,
                " mm",
            );
            num_row(
                ui,
                "Bottom flange thickness",
                &mut p.bottom_flange_thickness_mm,
                def.bottom_flange_thickness_mm,
                1.0,
                " mm",
            );
            num_row(ui, "Steel fy", &mut p.steel_fy, def.steel_fy, 5.0, " MPa");
            len_row(
                ui,
                "Deck thickness",
                &mut p.deck_thickness,
                def.deck_thickness,
                units,
            );
            num_row(
                ui,
                "Concrete grade fcu,k",
                &mut p.concrete_grade,
                def.concrete_grade,
                1.0,
                " MPa",
            );
            int_row(
                ui,
                "Deck grillage subdivisions",
                &mut p.deck_subdivisions,
                def.deck_subdivisions,
                1..=2,
            );
        }),
        2 => grid(ui, "comp_step2", |ui| {
            len_row(
                ui,
                "Cross bracing spacing (0 = supports only)",
                &mut p.cross_spacing,
                def.cross_spacing,
                units,
            );
            num_row(
                ui,
                "Cross beam height",
                &mut p.cross_height_mm,
                def.cross_height_mm,
                10.0,
                " mm",
            );
            num_row(
                ui,
                "Cross beam thickness",
                &mut p.cross_thickness_mm,
                def.cross_thickness_mm,
                1.0,
                " mm",
            );
            num_row(
                ui,
                "Stud diameter",
                &mut p.stud_diameter_mm,
                def.stud_diameter_mm,
                1.0,
                " mm",
            );
            num_row(ui, "Stud fu", &mut p.stud_fu, def.stud_fu, 5.0, " MPa");
            int_row(
                ui,
                "Studs per row",
                &mut p.studs_per_row,
                def.studs_per_row,
                1..=12,
            );
            num_row(
                ui,
                "Stud spacing",
                &mut p.stud_spacing_mm,
                def.stud_spacing_mm,
                5.0,
                " mm",
            );
            num_row(
                ui,
                "Deck longitudinal reinforcement",
                &mut p.deck_rebar_area,
                def.deck_rebar_area,
                50.0,
                " mm2",
            );
        }),
        3 => {
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Deck cast sequence"));
                for m in DeckCastSequence::ALL {
                    ui.selectable_value(&mut p.cast_sequence, m, trs(m.label()));
                }
            });
            grid(ui, "comp_step3", |ui| {
                len_row(
                    ui,
                    "Cast zone length",
                    &mut p.cast_zone_length,
                    def.cast_zone_length,
                    units,
                );
                num_row(
                    ui,
                    "Stage duration",
                    &mut p.stage_duration,
                    def.stage_duration,
                    1.0,
                    " d",
                );
                num_row(
                    ui,
                    "Long-term duration",
                    &mut p.long_term_days,
                    def.long_term_days,
                    30.0,
                    " d",
                );
                num_row(ui, "Relative humidity", &mut p.rh, def.rh, 1.0, " %");
                num_row(
                    ui,
                    "Superimposed dead load",
                    &mut p.sidl_kn_m,
                    def.sidl_kn_m,
                    1.0,
                    " kN/m",
                );
                int_row(
                    ui,
                    "Traffic lanes",
                    &mut p.lane_count,
                    def.lane_count,
                    1..=8,
                );
                len_row(ui, "Lane width", &mut p.lane_width, def.lane_width, units);
                check_row(ui, "Highway Class II", &mut p.class_ii, def.class_ii);
            });
        }
        _ => {}
    }
}

fn summary_ui(ui: &mut egui::Ui, s: &WizardSummary) {
    egui::Grid::new("bridge_summary")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            let row = |ui: &mut egui::Ui, a: &str, va: String, b: &str, vb: String| {
                ui.label(trs(a));
                ui.label(va);
                ui.label(trs(b));
                ui.label(vb);
                ui.end_row();
            };
            row(
                ui,
                "Total length",
                format!("{} m", fmt_num(s.total_length)),
                "Nodes",
                s.nodes.to_string(),
            );
            row(
                ui,
                "Elements",
                s.members.to_string(),
                "Sections",
                s.sections.to_string(),
            );
            row(
                ui,
                "Materials",
                s.materials.to_string(),
                "Supports",
                s.supports.to_string(),
            );
            row(
                ui,
                "Tendons",
                s.tendons.to_string(),
                "Construction stages",
                s.stages.to_string(),
            );
            row(
                ui,
                "Traffic lanes",
                s.lanes.to_string(),
                "Load cases",
                s.load_cases.to_string(),
            );
            row(
                ui,
                "Combinations",
                s.combinations.to_string(),
                "",
                String::new(),
            );
        });
    for w in &s.warnings {
        ui.label(theme::small(w.clone()));
    }
}

const CAMBER_TABS: [&str; 3] = ["Control", "Graph", "Table"];

fn camber_control_ui(ui: &mut egui::Ui, d: &mut BridgeDraft, model: Option<&EditModel>) {
    if d.tool.is_fcm() {
        ui.label(theme::small(tr(
            "FCM camber: ordinates from the cantilever construction stages (Summation (CS) minus Creep Secondary (CS)) plus creep and live-load parts. Generate the bridge with the PSC wizard balanced-cantilever method first.",
        )));
    } else {
        ui.label(theme::small(tr(
            "Camber = -(k1*u-construction + k2*u-creep + k3*u-live) + offset, upward positive. With stage results, construction = Summation (CS) - Creep Secondary (CS) so creep is not double counted. Coefficients are wizard defaults (partial).",
        )));
    }
    let def = PrecamberData::default();
    let c = &mut d.camber;
    grid(ui, "camber_control", |ui| {
        num_row(
            ui,
            "Construction coefficient k1",
            &mut c.k_construction,
            def.k_construction,
            0.05,
            "",
        );
        num_row(
            ui,
            "Creep coefficient k2",
            &mut c.k_creep,
            def.k_creep,
            0.05,
            "",
        );
        num_row(
            ui,
            "Live-load coefficient k3",
            &mut c.k_live,
            def.k_live,
            0.05,
            "",
        );
        num_row(
            ui,
            "Constant offset",
            &mut c.offset,
            def.offset,
            0.001,
            " m",
        );
        num_row(
            ui,
            "Rounding increment (0 = none)",
            &mut c.rounding,
            def.rounding,
            0.001,
            " m",
        );
        check_row(
            ui,
            "Use construction-stage results",
            &mut c.use_stages,
            def.use_stages,
        );
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Live-load source"));
        for m in LiveSource::ALL {
            ui.selectable_value(&mut c.live_source, m, trs(m.label()));
        }
    });
    if let Some(model) = model {
        // Source pickers.
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Live source id"));
            egui::ComboBox::from_id_salt("camber_live_id")
                .selected_text(c.live_id.to_string())
                .show_ui(ui, |ui| match c.live_source {
                    LiveSource::MovingMin => {
                        for case in &model.loads().moving.cases {
                            ui.selectable_value(
                                &mut c.live_id,
                                case.id,
                                format!("{} {}", case.id, case.name),
                            );
                        }
                    }
                    LiveSource::Case => {
                        for case in model.load_cases() {
                            ui.selectable_value(
                                &mut c.live_id,
                                case.id.0,
                                format!("{} {}", case.id.0, case.name),
                            );
                        }
                    }
                    LiveSource::Combination => {
                        for case in model.combinations() {
                            ui.selectable_value(
                                &mut c.live_id,
                                case.id.0,
                                format!("{} {}", case.id.0, case.name),
                            );
                        }
                    }
                    LiveSource::None => {}
                });
        });
        if !model.loads().precamber.source_note.is_empty() {
            ui.label(theme::small(model.loads().precamber.source_note.clone()));
        }
        ui.label(theme::small(trf!(
            "{} camber rows, {} applied to geometry",
            "{} 行预拱度，{} 行已应用到几何",
            model.loads().precamber.rows.len(),
            model.loads().precamber.applied.len()
        )));
    }
}

fn camber_graph_ui(ui: &mut egui::Ui, model: Option<&EditModel>) {
    let Some(model) = model else {
        ui.label(tr("No model loaded"));
        return;
    };
    let data = &model.loads().precamber;
    if data.rows.is_empty() {
        ui.label(tr("No precamber rows — compute first"));
        return;
    }
    let mut lines: Vec<usize> = data.rows.iter().map(|r| r.line).collect();
    lines.sort_unstable();
    lines.dedup();
    let colors = [
        egui::Color32::from_rgb(0x2e, 0x7d, 0x32),
        egui::Color32::from_rgb(0x15, 0x65, 0xc0),
        egui::Color32::from_rgb(0xc6, 0x28, 0x28),
        egui::Color32::from_rgb(0x6a, 0x1b, 0x9a),
        egui::Color32::from_rgb(0xef, 0x6c, 0x00),
        egui::Color32::from_rgb(0x00, 0x83, 0x8f),
    ];
    let mut series: Vec<(String, egui::Color32, Vec<[f64; 2]>)> = Vec::new();
    for (k, line) in lines.iter().enumerate() {
        let pts: Vec<[f64; 2]> = data
            .rows
            .iter()
            .filter(|r| r.line == *line)
            .map(|r| [r.station, r.camber * 1000.0])
            .collect();
        series.push((
            trf!("Line {} camber (mm)", "第 {} 线预拱度 (mm)", line + 1),
            colors[k % colors.len()],
            pts,
        ));
    }
    // Displacement parts of the first line for reference.
    type Part = (
        &'static str,
        egui::Color32,
        fn(&viewport_poc::precamber::CamberRow) -> f64,
    );
    let parts: Vec<Part> = vec![
        ("u construction (mm)", egui::Color32::GRAY, |r| {
            r.u_construction * 1000.0
        }),
        (
            "u creep (mm)",
            egui::Color32::from_rgb(0x8d, 0x6e, 0x63),
            |r| r.u_creep * 1000.0,
        ),
        (
            "u live (mm)",
            egui::Color32::from_rgb(0xad, 0x14, 0x57),
            |r| r.u_live * 1000.0,
        ),
    ];
    for (name, col, f) in parts {
        let pts: Vec<[f64; 2]> = data
            .rows
            .iter()
            .filter(|r| r.line == lines[0])
            .map(|r| [r.station, f(r)])
            .collect();
        series.push((trs(name).to_string(), col, pts));
    }
    xy_plot(
        ui,
        &series,
        tr("Station (m)"),
        &model.loads().bridge.support_stations,
        egui::vec2(560.0, 240.0),
    );
    if !data.source_note.is_empty() {
        ui.label(theme::small(data.source_note.clone()));
    }
}

/// Header + rows of the precamber table (Table window + dialog).
pub(crate) fn camber_table_rows(model: &EditModel) -> (Vec<String>, Vec<Vec<String>>) {
    let header = [
        "Line",
        "Node",
        "Station (m)",
        "Y (m)",
        "u construction (mm)",
        "u creep (mm)",
        "u live (mm)",
        "Camber (mm)",
        "Applied (mm)",
    ]
    .iter()
    .map(|s| trs(s).to_string())
    .collect();
    let data = &model.loads().precamber;
    let applied: std::collections::HashMap<u32, f64> = data.applied.iter().copied().collect();
    let rows = data
        .rows
        .iter()
        .map(|r| {
            vec![
                (r.line + 1).to_string(),
                r.node.to_string(),
                format!("{:.3}", r.station),
                format!("{:.3}", r.y),
                format!("{:.2}", r.u_construction * 1000.0),
                format!("{:.2}", r.u_creep * 1000.0),
                format!("{:.2}", r.u_live * 1000.0),
                format!("{:.2}", r.camber * 1000.0),
                applied
                    .get(&r.node)
                    .map(|v| format!("{:.2}", v * 1000.0))
                    .unwrap_or_default(),
            ]
        })
        .collect();
    (header, rows)
}

fn camber_table_ui(ui: &mut egui::Ui, model: Option<&EditModel>) {
    let Some(model) = model else {
        ui.label(tr("No model loaded"));
        return;
    };
    let (header, rows) = camber_table_rows(model);
    if rows.is_empty() {
        ui.label(tr("No precamber rows — compute first"));
        return;
    }
    egui::ScrollArea::vertical()
        .max_height(320.0)
        .show(ui, |ui| {
            egui::Grid::new("camber_table")
                .num_columns(header.len())
                .striped(true)
                .show(ui, |ui| {
                    for h in &header {
                        ui.strong(h);
                    }
                    ui.end_row();
                    for row in &rows {
                        for cell in row {
                            ui.label(cell);
                        }
                        ui.end_row();
                    }
                });
        });
}

#[derive(Default)]
struct BridgeActions {
    generate: bool,
    close: bool,
    compute: bool,
    apply_camber: bool,
    remove_camber: bool,
    export_csv: bool,
    open_table: bool,
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.bridge.draft.take() else {
        return;
    };
    let units = app.display_units();
    let model_snapshot = app.project.model.clone();
    let has_model = model_snapshot
        .as_ref()
        .map(|m| !m.nodes().is_empty())
        .unwrap_or(false);
    let mut open = true;
    let mut act = BridgeActions::default();
    let tool = d.tool;
    // Live preview for the wizard steps (cheap: tens of elements).
    let preview = if tool.is_camber() {
        None
    } else {
        Some(build_preview(&mut d, units).map(|b| b.summary))
    };
    let preview_ok = preview.as_ref().map(|p| p.is_ok()).unwrap_or(false);
    let can_generate = preview_ok && (!has_model || d.confirm_replace);
    // The footer records a step delta instead of borrowing `d` (the body
    // closure owns the mutable draft borrow).
    let step_now = d.step;
    let mut step_delta: i32 = 0;
    let footer = |ui: &mut egui::Ui| {
        ui.horizontal_wrapped(|ui| {
            if tool.is_camber() {
                if ui.button(tr("Compute")).clicked() {
                    act.compute = true;
                }
                if ui.button(tr("Apply to geometry")).clicked() {
                    act.apply_camber = true;
                }
                if ui.button(tr("Remove applied offset")).clicked() {
                    act.remove_camber = true;
                }
                if ui.button(tr("Export CSV")).clicked() {
                    act.export_csv = true;
                }
                if ui.button(tr("Open table")).clicked() {
                    act.open_table = true;
                }
            } else {
                if ui
                    .add_enabled(step_now > 0, egui::Button::new(tr("Previous")))
                    .clicked()
                {
                    step_delta -= 1;
                }
                if ui
                    .add_enabled(step_now < 4, egui::Button::new(tr("Next step")))
                    .clicked()
                {
                    step_delta += 1;
                }
                if ui
                    .add_enabled(can_generate, egui::Button::new(tr("Generate")))
                    .clicked()
                {
                    act.generate = true;
                }
            }
            if ui.button(tr("Close")).clicked() {
                act.close = true;
            }
        });
    };
    let mut win = egui::Window::new(trs(tool.label()))
        .id(egui::Id::unique(("nx_bridge", tool.label())))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 90.0));
    if app.bridge.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 90.0));
    }
    win.dockable(
        ctx,
        egui::Id::unique(("nx_bridge", tool.label())),
        trs(tool.label()),
    )
    .open(&mut open)
    .show_scrolled_footer(
        ctx,
        false,
        |ui| {
            ui.set_max_width(640.0);
            if tool.is_camber() {
                ui.horizontal_wrapped(|ui| {
                    for (i, name) in CAMBER_TABS.iter().enumerate() {
                        ui.selectable_value(&mut d.step, i, trs(name));
                    }
                });
                ui.separator();
                match d.step {
                    0 => camber_control_ui(ui, &mut d, model_snapshot.as_ref()),
                    1 => camber_graph_ui(ui, model_snapshot.as_ref()),
                    _ => camber_table_ui(ui, model_snapshot.as_ref()),
                }
            } else {
                let steps = if tool.is_composite() {
                    &COMPOSITE_STEPS
                } else {
                    &PSC_STEPS
                };
                ui.horizontal_wrapped(|ui| {
                    for (i, name) in steps.iter().enumerate() {
                        ui.selectable_value(&mut d.step, i, format!("{}. {}", i + 1, trs(name)));
                    }
                });
                ui.separator();
                if tool.is_composite() {
                    composite_step_ui(ui, &mut d, units);
                } else {
                    psc_step_ui(ui, &mut d, units);
                }
                if d.step == 4 {
                    ui.label(theme::header(tr("Preview")));
                    match &preview {
                        Some(Ok(s)) => summary_ui(ui, s),
                        Some(Err(e)) => {
                            ui.colored_label(ui.visuals().error_fg_color, e);
                        }
                        None => {}
                    }
                    if has_model {
                        ui.checkbox(
                            &mut d.confirm_replace,
                            tr("Replace the current model (one undo step)"),
                        );
                    }
                    ui.checkbox(&mut d.solve_after, tr("Solve after generating"));
                } else if let Some(Err(e)) = &preview {
                    ui.colored_label(ui.visuals().error_fg_color, e);
                }
            }
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        },
        Some(footer),
    );
    if step_delta != 0 {
        d.step = (d.step as i32 + step_delta).clamp(0, 4) as usize;
    }

    if act.generate && app.apply_bridge_wizard(&mut d) {
        // Refresh camber draft from the new model.
        if let Some(m) = app.project.model.as_ref() {
            d.camber = m.loads().precamber.clone();
        }
        d.confirm_replace = false;
    }
    if act.compute {
        d.error = None;
        if app.project.analysis_status() != AnalysisStatus::Current {
            app.run_solve();
        }
        match (app.project.model.as_ref(), app.project.analysis.as_ref()) {
            (Some(model), Some(an)) => {
                let selected: Vec<u32> = app.selected.nodes().iter().map(|n| n.0).collect();
                match compute_precamber(model, an, &d.camber, &selected) {
                    Ok((rows, note)) => {
                        let mut data = d.camber.clone();
                        data.rows = rows;
                        data.source_note = note;
                        data.computed_revision = model.revision();
                        // Keep the applied offsets of the previous rows.
                        data.applied = model.loads().precamber.applied.clone();
                        let label = trf!(
                            "{}: {} rows",
                            "{}：{} 行",
                            trs(tool.label()),
                            data.rows.len()
                        );
                        if app.commit_prop(label, |m| m.edit_loads(|l| l.precamber = data)) {
                            if let Some(m) = app.project.model.as_ref() {
                                d.camber = m.loads().precamber.clone();
                            }
                            d.step = 1;
                        }
                    }
                    Err(e) => d.error = Some(e),
                }
            }
            _ => d.error = Some(tr("No analysis results — solve first").to_string()),
        }
    }
    if act.apply_camber || act.remove_camber {
        d.error = None;
        if let Some(mut model) = app.project.model.clone() {
            let r = if act.apply_camber {
                apply_precamber(&mut model)
            } else {
                remove_precamber(&mut model)
            };
            match r {
                Ok(moved) => {
                    let label = if act.apply_camber {
                        trf!(
                            "Precamber applied to {} nodes",
                            "预拱度已应用到 {} 个节点",
                            moved
                        )
                    } else {
                        trf!(
                            "Precamber offset removed from {} nodes",
                            "已移除 {} 个节点的预拱偏移",
                            moved
                        )
                    };
                    if moved == 0 {
                        app.messages.push(AppMessage::info(label));
                    } else if app.commit_edit(model, label.clone()) {
                        app.messages.push(AppMessage::info(label));
                        if let Some(m) = app.project.model.as_ref() {
                            d.camber = m.loads().precamber.clone();
                        }
                    }
                }
                Err(e) => d.error = Some(e),
            }
        } else {
            d.error = Some(tr("No model loaded").to_string());
        }
    }
    if act.export_csv
        && let Some(model) = app.project.model.as_ref()
    {
        let csv = precamber_csv(&model.loads().precamber);
        let path = std::env::temp_dir().join("precamber.csv");
        match std::fs::write(&path, csv) {
            Ok(()) => app.messages.push(AppMessage::info(trf!(
                "Report written to {}",
                "报告已写入 {}",
                path.display()
            ))),
            Err(e) => d.error = Some(trf!("report: {e}", "报告：{e}")),
        }
    }
    if act.open_table {
        app.open_table(if tool.is_fcm() {
            super::panes::TableKind::FcmCamber
        } else {
            super::panes::TableKind::GeneralCamber
        });
    }
    if open && !act.close {
        app.bridge.draft = Some(d);
    }
}

/// Debug demo scenes: `NX_BRIDGE_DEMO=psc|psc2|psc3|psc4|psc5|composite|
/// composite5|camber|camber_graph|camber_table|fcm`.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    let Ok(scene) = std::env::var("NX_BRIDGE_DEMO") else {
        return;
    };
    let load_psc = |app: &mut ViewportApp, cantilever: bool| {
        let mut input = PscBoxWizardInput::default();
        if cantilever {
            input.construction = PscConstruction::Cantilever;
            input.integral_piers = true;
            input.spans = vec![40.0, 70.0, 40.0];
            input.depth_mid = 2.8;
            input.depth_pier = 4.2;
            input.segment_length = 3.5;
        }
        if let Ok(built) = psc_box_wizard(&input) {
            app.project
                .load_model("PSC wizard demo".into(), built.model);
            app.rebuild_scene();
            app.run_solve();
            app.fit_view();
        }
    };
    match scene.as_str() {
        "psc" | "psc2" | "psc3" | "psc4" | "psc5" => {
            app.open_bridge_tool(BridgeTool::PscBox);
            if let Some(d) = app.bridge.draft.as_mut() {
                d.step = match scene.as_str() {
                    "psc2" => 1,
                    "psc3" => 2,
                    "psc4" => 3,
                    "psc5" => 4,
                    _ => 0,
                };
            }
            app.bridge.pin_right = true;
        }
        "psc_model" => load_psc(app, false),
        "composite" | "composite5" => {
            app.open_bridge_tool(BridgeTool::SteelComposite);
            if let Some(d) = app.bridge.draft.as_mut() {
                d.step = if scene == "composite5" { 4 } else { 0 };
            }
            app.bridge.pin_right = true;
        }
        "composite_model" => {
            if let Ok(built) = composite_wizard(&CompositeWizardInput::default()) {
                app.project
                    .load_model("Composite wizard demo".into(), built.model);
                app.rebuild_scene();
                app.run_solve();
                app.fit_view();
            }
        }
        "camber" | "camber_graph" | "camber_table" | "fcm" => {
            load_psc(app, scene == "fcm");
            // Compute rows so graph/table scenes have data.
            if let (Some(model), Some(an)) =
                (app.project.model.clone(), app.project.analysis.as_ref())
            {
                let data = PrecamberData::default();
                if let Ok((rows, note)) = compute_precamber(&model, an, &data, &[]) {
                    let mut m = model;
                    let _ = m.edit_loads(|l| {
                        l.precamber.rows = rows;
                        l.precamber.source_note = note;
                    });
                    app.project.load_model("Precamber demo".into(), m);
                    app.rebuild_scene();
                }
            }
            let tool = match scene.as_str() {
                "camber_graph" => BridgeTool::GeneralCamberGraph,
                "camber_table" => BridgeTool::GeneralCamberTable,
                "fcm" => BridgeTool::FcmCamberGraph,
                _ => BridgeTool::GeneralCamberControl,
            };
            app.open_bridge_tool(tool);
            app.bridge.pin_right = true;
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tool_labels_unique() {
        let mut labels: Vec<&str> = BridgeTool::ALL.iter().map(|t| t.label()).collect();
        labels.sort_unstable();
        labels.dedup();
        assert_eq!(labels.len(), BridgeTool::ALL.len());
    }

    #[test]
    fn zh_coverage() {
        let src = include_str!("bridge.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\"", "_row(ui, \""] {
            for cap in src.split(pat).skip(1) {
                if let Some(end) = cap.find('"') {
                    let s = &cap[..end];
                    if !s.is_empty() && viewport_poc::i18n::zh(s).is_none() {
                        missing.push(s.to_string());
                    }
                }
            }
        }
        for t in BridgeTool::ALL {
            if viewport_poc::i18n::zh(t.label()).is_none() {
                missing.push(t.label().to_string());
            }
        }
        missing.sort();
        missing.dedup();
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }
}
