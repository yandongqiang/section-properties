//! Civil NX docking panes that the existing shell did not have:
//!
//! * the **Tree Menu** tab strip of the left panel (Menu / Tables / Group /
//!   Works — *Works* is the existing model explorer);
//! * the **Table** window (a bottom-dock tab with spreadsheet-style model
//!   tables, read-only for now);
//! * the status-bar **unit / coordinate** read-outs.

use egui;

use viewport_poc::edit_model::{EditModel, SupportSpec};
use viewport_poc::units::Quantity;

use super::registry::{FILE_MENU, NxTab, Status, TABS};
use super::ribbon;
use crate::ViewportApp;
use crate::ui::module::WorkModule;
use crate::ui::status::BottomTab;
use crate::ui::theme;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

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
            TreeTab::Group => group_tree(app, ui),
            TreeTab::Works => {}
        });
}

fn menu_tree(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let ctx = ui.ctx().clone();
    let (d, p, t) = super::registry::status_counts();
    ui.label(
        theme::small(trf!(
            "Civil NX commands: {d} implemented, {p} partial, {t} placeholders",
            "Civil NX 命令：已实现 {d}，部分实现 {p}，占位 {t}"
        ))
        .color(ui.visuals().weak_text_color()),
    );
    for tab in std::iter::once(&FILE_MENU).chain(TABS.iter()) {
        menu_tab_branch(app, ui, &ctx, tab);
    }
}

fn menu_tab_branch(app: &mut ViewportApp, ui: &mut egui::Ui, ctx: &egui::Context, tab: &NxTab) {
    egui::CollapsingHeader::new(trs(tab.name))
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
                            let (marker, color) =
                                ribbon::status_marker(item.status, weak, app.dark_mode)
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
                                .on_hover_text(trs(item.status.ui_label()));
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
    egui::CollapsingHeader::new(tr("Structure Tables"))
        .default_open(true)
        .show(ui, |ui| {
            for kind in TableKind::ALL.into_iter().filter(|k| !k.is_result()) {
                if ui
                    .selectable_label(
                        app.bottom_tab == BottomTab::Table && app.table_kind == kind,
                        trs(kind.label()),
                    )
                    .clicked()
                {
                    app.open_table(kind);
                }
            }
        });
    egui::CollapsingHeader::new(tr("Result Tables"))
        .default_open(true)
        .show(ui, |ui| {
            if ui
                .selectable_label(false, tr("Displacements / Member Forces"))
                .on_hover_text(tr("Shown in the Results work area"))
                .clicked()
            {
                app.module = WorkModule::Results;
            }
            for kind in [TableKind::ResultReaction, TableKind::ResultBeamForce] {
                if ui
                    .selectable_label(
                        app.bottom_tab == BottomTab::Table && app.table_kind == kind,
                        trs(kind.label()),
                    )
                    .on_hover_text(tr(
                        "Every load case and combination (envelopes component-wise)",
                    ))
                    .clicked()
                {
                    app.open_table(kind);
                }
            }
            for name in ["Beam Stress", "Truss Force"] {
                ui.label(
                    egui::RichText::new(format!("\u{25cb} {name}"))
                        .color(ui.visuals().weak_text_color()),
                )
                .on_hover_text(tr("Not implemented (planned P6+)"));
            }
        });
}

fn group_tree(app: &mut ViewportApp, ui: &mut egui::Ui) {
    use super::p8::StageTool as St;
    let Some(model) = app.project.model.as_ref() else {
        ui.label(theme::small(tr("No model loaded")));
        return;
    };
    let cs = model.construction().clone();
    let mut open = None;
    let sections: [(&str, St, Vec<String>); 4] = [
        (
            "Structure Group",
            St::StructureGroup,
            cs.structure_groups
                .iter()
                .map(|g| trf!("{} ({} elements)", "{}（{} 个单元）", g.name, g.ids.len()))
                .collect(),
        ),
        (
            "Boundary Group",
            St::BoundaryGroup,
            cs.boundary_groups
                .iter()
                .map(|g| trf!("{} ({} nodes)", "{}（{} 个节点）", g.name, g.ids.len()))
                .collect(),
        ),
        (
            "Load Group",
            St::LoadGroup,
            cs.load_groups
                .iter()
                .map(|g| trf!("{} ({} cases)", "{}（{} 个工况）", g.name, g.cases.len()))
                .collect(),
        ),
        (
            "Tendon Group",
            St::TendonProfile,
            cs.tendons
                .profiles
                .iter()
                .map(|t| format!("{} ({})", t.name, t.property))
                .collect(),
        ),
    ];
    for (name, tool, items) in sections {
        egui::CollapsingHeader::new(format!("{name} ({})", items.len()))
            .id_salt(("nx_group", name))
            .default_open(!items.is_empty())
            .show(ui, |ui| {
                for it in &items {
                    if ui.selectable_label(false, trs(it)).clicked() {
                        open = Some(tool);
                    }
                }
                if ui.small_button(tr("Edit…")).clicked() {
                    open = Some(tool);
                }
            });
    }
    if !cs.stages.is_empty() {
        egui::CollapsingHeader::new(trf!(
            "Construction Stages ({})",
            "施工阶段 ({})",
            cs.stages.len()
        ))
        .id_salt("nx_group_cs")
        .default_open(true)
        .show(ui, |ui| {
            for s in &cs.stages {
                if ui
                    .selectable_label(
                        false,
                        format!("{} ({} d)", s.name, super::p2::fmt_num(s.duration)),
                    )
                    .clicked()
                {
                    open = Some(St::Stages);
                }
            }
        });
    }
    if let Some(t) = open {
        app.open_stage_tool(t);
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
    /// Material library (P3, editable).
    MaterialLib,
    /// Section library (P3, editable).
    SectionLib,
    Support,
    NodalLoad,
    BeamLoad,
    PointLoad,
    LoadCase,
    Combination,
    /// P4 boundary tables.
    PointSpring,
    GeneralSpring,
    ElasticLink,
    RigidLink,
    EndOffset,
    NodeAxes,
    BeamRelease,
    /// B1a surface-spring definitions.
    SurfaceSpring,
    /// B1a soil-pressure results (generated face springs only).
    ResultSoilPressure,
    /// B1b soil-spring (m-method) definitions.
    SoilSpring,
    /// B1b soil-spring results (force / displacement / pressure).
    ResultSoilSpring,
    /// P5 load tables.
    Trapezoid,
    SystemTemp,
    ElementTemp,
    Gradient,
    SectionTemp,
    Settlement,
    NodalMass,
    /// P5 result tables (all cases and combinations).
    ResultReaction,
    ResultBeamForce,
    /// P6 tables.
    ResultDisplacement,
    Eigenvalue,
    Participation,
    BucklingFactor,
    SpectrumFunction,
    /// P7 moving-load tables.
    TrafficLane,
    Vehicle,
    MovingCase,
    InfluenceLine,
    MovingTracer,
    /// P8 construction-stage tables.
    CsGroup,
    CsStage,
    TimeDependent,
    TendonProperty,
    TendonProfile,
    TendonLoss,
    CsHistory,
    /// P9 PSC design tables.
    PscMaterial,
    PscRebar,
    PscFlexure,
    PscShear,
    PscCrack,
    PscStress,
    PscConstruction,
    PscCrackWidth,
    PscDeflection,
    PscAxial,
    /// P10 cable tables.
    CableElement,
    PretensionLoad,
    CableForce,
    UlfResult,
    /// P10b: backward CS / Cable Force Tuning tables.
    BackwardCable,
    BackwardCamber,
    BackwardResidual,
    CableTuning,
    /// Steel design (GB 50017) tables.
    SteelDesign,
    SteelResult,
    /// RC design (GB 50010) tables.
    ConcreteDesign,
    ConcreteResult,
    /// Steel design (AISC 360 / EC3) tables.
    SteelIntlDesign,
    SteelIntlResult,
    /// Timber design (GB 50005 / EC5) tables.
    TimberDesign,
    TimberResult,
    /// Seismic design (GB 50011) tables.
    SeismicDesign,
    SeismicResult,
    /// Composite bridge design tables.
    CompositeDesign,
    CompositeResult,
    /// Connection design (GB 50017 Ch. 11 / AISC J) tables.
    ConnectionDesign,
    ConnectionResult,
    /// Precamber ordinate tables (bridge wizards round).
    GeneralCamber,
    FcmCamber,
    /// Storey / floor-load / BOM tables (roadmap round 3).
    Storey,
    FloorLoad,
    Bom,
    /// Building design tables (round 4): SRC / plate RC / punching.
    SrcDesign,
    SrcResult,
    PlateRcDesign,
    PlateRcResult,
    PunchingResult,
    /// Bridge design deepening tables (round 4 bridge).
    BridgeDesign,
    BridgeResult,
    /// PP2a cross-combination envelope with governing sources.
    ResultEnvelope,
}

impl TableKind {
    pub const ALL: [TableKind; 93] = [
        TableKind::Node,
        TableKind::Element,
        TableKind::Section,
        TableKind::MaterialLib,
        TableKind::SectionLib,
        TableKind::Support,
        TableKind::NodalLoad,
        TableKind::BeamLoad,
        TableKind::PointLoad,
        TableKind::LoadCase,
        TableKind::Combination,
        TableKind::PointSpring,
        TableKind::GeneralSpring,
        TableKind::ElasticLink,
        TableKind::RigidLink,
        TableKind::BeamRelease,
        TableKind::EndOffset,
        TableKind::NodeAxes,
        TableKind::SurfaceSpring,
        TableKind::ResultSoilPressure,
        TableKind::SoilSpring,
        TableKind::ResultSoilSpring,
        TableKind::Trapezoid,
        TableKind::SystemTemp,
        TableKind::ElementTemp,
        TableKind::Gradient,
        TableKind::SectionTemp,
        TableKind::Settlement,
        TableKind::NodalMass,
        TableKind::ResultReaction,
        TableKind::ResultBeamForce,
        TableKind::ResultDisplacement,
        TableKind::Eigenvalue,
        TableKind::Participation,
        TableKind::BucklingFactor,
        TableKind::SpectrumFunction,
        TableKind::TrafficLane,
        TableKind::Vehicle,
        TableKind::MovingCase,
        TableKind::InfluenceLine,
        TableKind::MovingTracer,
        TableKind::CsGroup,
        TableKind::CsStage,
        TableKind::TimeDependent,
        TableKind::TendonProperty,
        TableKind::TendonProfile,
        TableKind::TendonLoss,
        TableKind::CsHistory,
        TableKind::PscMaterial,
        TableKind::PscRebar,
        TableKind::PscFlexure,
        TableKind::PscShear,
        TableKind::PscCrack,
        TableKind::PscStress,
        TableKind::PscConstruction,
        TableKind::PscCrackWidth,
        TableKind::PscDeflection,
        TableKind::PscAxial,
        TableKind::CableElement,
        TableKind::PretensionLoad,
        TableKind::CableForce,
        TableKind::UlfResult,
        TableKind::BackwardCable,
        TableKind::BackwardCamber,
        TableKind::BackwardResidual,
        TableKind::CableTuning,
        TableKind::SteelDesign,
        TableKind::SteelResult,
        TableKind::ConcreteDesign,
        TableKind::ConcreteResult,
        TableKind::SteelIntlDesign,
        TableKind::SteelIntlResult,
        TableKind::TimberDesign,
        TableKind::TimberResult,
        TableKind::SeismicDesign,
        TableKind::SeismicResult,
        TableKind::CompositeDesign,
        TableKind::CompositeResult,
        TableKind::ConnectionDesign,
        TableKind::ConnectionResult,
        TableKind::GeneralCamber,
        TableKind::FcmCamber,
        TableKind::Storey,
        TableKind::FloorLoad,
        TableKind::Bom,
        TableKind::SrcDesign,
        TableKind::SrcResult,
        TableKind::PlateRcDesign,
        TableKind::PlateRcResult,
        TableKind::PunchingResult,
        TableKind::BridgeDesign,
        TableKind::BridgeResult,
        TableKind::ResultEnvelope,
    ];

    /// Result tables need an analysis result, not just the model.
    pub const fn is_result(self) -> bool {
        matches!(
            self,
            TableKind::ResultReaction
                | TableKind::ResultBeamForce
                | TableKind::ResultDisplacement
                | TableKind::Eigenvalue
                | TableKind::Participation
                | TableKind::BucklingFactor
                | TableKind::InfluenceLine
                | TableKind::MovingTracer
                | TableKind::TendonLoss
                | TableKind::CsHistory
                | TableKind::PscFlexure
                | TableKind::PscShear
                | TableKind::PscCrack
                | TableKind::PscStress
                | TableKind::PscConstruction
                | TableKind::PscCrackWidth
                | TableKind::PscDeflection
                | TableKind::PscAxial
                | TableKind::CableForce
                | TableKind::UlfResult
                | TableKind::BackwardCable
                | TableKind::BackwardCamber
                | TableKind::BackwardResidual
                | TableKind::CableTuning
                | TableKind::SteelResult
                | TableKind::ConcreteResult
                | TableKind::SteelIntlResult
                | TableKind::TimberResult
                | TableKind::SeismicResult
                | TableKind::CompositeResult
                | TableKind::ConnectionResult
                | TableKind::SrcResult
                | TableKind::PlateRcResult
                | TableKind::PunchingResult
                | TableKind::BridgeResult
                | TableKind::ResultEnvelope
                | TableKind::ResultSoilPressure
                | TableKind::ResultSoilSpring
        )
    }

    pub const fn label(self) -> &'static str {
        match self {
            TableKind::Node => "Node Table",
            TableKind::Element => "Element Table",
            TableKind::Section => "Element Property Table",
            TableKind::MaterialLib => "Material Table",
            TableKind::SectionLib => "Section Table",
            TableKind::Support => "Support Table",
            TableKind::NodalLoad => "Nodal Load Table",
            TableKind::BeamLoad => "Beam Load (Uniform) Table",
            TableKind::PointLoad => "Beam Load (Concentrated) Table",
            TableKind::LoadCase => "Static Load Case Table",
            TableKind::Combination => "Load Combination Table",
            TableKind::PointSpring => "Point Spring Supports Table",
            TableKind::GeneralSpring => "General Spring Supports Table",
            TableKind::ElasticLink => "Elastic Link Table",
            TableKind::RigidLink => "Rigid Link Table",
            TableKind::BeamRelease => "Beam End Release Table",
            TableKind::EndOffset => "Beam End Offsets Table",
            TableKind::NodeAxes => "Node Local Axis Table",
            TableKind::SurfaceSpring => "Surface Spring Supports Table",
            TableKind::ResultSoilPressure => "Soil Pressure Result Table",
            TableKind::SoilSpring => "Soil Spring Table",
            TableKind::ResultSoilSpring => "Soil Spring Result Table",
            TableKind::Trapezoid => "Beam Load (Trapezoidal) Table",
            TableKind::SystemTemp => "System Temperature Table",
            TableKind::ElementTemp => "Element Temperatures Table",
            TableKind::Gradient => "Temperature Gradient Table",
            TableKind::SectionTemp => "Beam Section Temperatures Table",
            TableKind::Settlement => "Specified Displacements Table",
            TableKind::NodalMass => "Nodal Masses Table",
            TableKind::ResultReaction => "Reaction Result Table",
            TableKind::ResultBeamForce => "Beam Force Result Table",
            TableKind::ResultDisplacement => "Displacements Result Table",
            TableKind::Eigenvalue => "Eigenvalue Analysis Result Table",
            TableKind::Participation => "Modal Participation Masses Table",
            TableKind::BucklingFactor => "Buckling Analysis Result Table",
            TableKind::SpectrumFunction => "Response Spectrum Function Table",
            TableKind::TrafficLane => "Traffic Line Lanes Table",
            TableKind::Vehicle => "Vehicles Table",
            TableKind::MovingCase => "Moving Load Cases Table",
            TableKind::InfluenceLine => "Influence Line Result Table",
            TableKind::MovingTracer => "Moving Tracer Result Table",
            TableKind::CsGroup => "Group Table",
            TableKind::CsStage => "Construction Stage Table",
            TableKind::TimeDependent => "Time Dependent Material Table",
            TableKind::TendonProperty => "Tendon Property Table",
            TableKind::TendonProfile => "Tendon Profile Table",
            TableKind::TendonLoss => "Tendon Loss Result Table",
            TableKind::CsHistory => "Construction Stage Step Table",
            TableKind::PscMaterial => "PSC Design Material Table",
            TableKind::PscRebar => "PSC Rebar Table",
            TableKind::PscFlexure => "PSC Flexural Strength Table",
            TableKind::PscShear => "PSC Shear Strength Table",
            TableKind::PscCrack => "PSC Crack Resistance Table",
            TableKind::PscStress => "PSC Service Stress Table",
            TableKind::PscConstruction => "PSC Construction Stress Table",
            TableKind::PscCrackWidth => "PSC Crack Width Table",
            TableKind::PscDeflection => "PSC Deflection Table",
            TableKind::PscAxial => "PSC Axial / Eccentric Table",
            TableKind::CableElement => "Cable Element Table",
            TableKind::PretensionLoad => "Pretension Loads Table",
            TableKind::CableForce => "Cable Force Result Table",
            TableKind::UlfResult => "Unknown Load Factor Result Table",
            TableKind::BackwardCable => "Backward CS Cable Installation Table",
            TableKind::BackwardCamber => "Backward CS Pre-camber Table",
            TableKind::BackwardResidual => "Backward CS Closure Residual Table",
            TableKind::CableTuning => "Cable Force Tuning Table",
            TableKind::SteelDesign => "Steel Design Table",
            TableKind::SteelResult => "Steel Design Result Table",
            TableKind::ConcreteDesign => "Concrete Design Table",
            TableKind::ConcreteResult => "Concrete Design Result Table",
            TableKind::SteelIntlDesign => "Steel Design (AISC/EC3) Table",
            TableKind::SteelIntlResult => "Steel Design Result (AISC/EC3) Table",
            TableKind::TimberDesign => "Timber Design Table",
            TableKind::TimberResult => "Timber Design Result Table",
            TableKind::SeismicDesign => "Seismic Design Table",
            TableKind::SeismicResult => "Seismic Design Result Table",
            TableKind::CompositeDesign => "Composite Design Table",
            TableKind::CompositeResult => "Composite Design Result Table",
            TableKind::ConnectionDesign => "Connection Design Table",
            TableKind::ConnectionResult => "Connection Design Result Table",
            TableKind::GeneralCamber => "General Camber Table",
            TableKind::FcmCamber => "FCM Camber Table",
            TableKind::Storey => "Storey Table",
            TableKind::FloorLoad => "Floor Loads Table",
            TableKind::Bom => "Bill of Material Table",
            TableKind::SrcDesign => "SRC Design Table",
            TableKind::SrcResult => "SRC Design Result Table",
            TableKind::PlateRcDesign => "Plate/Wall RC Design Table",
            TableKind::PlateRcResult => "Plate/Wall RC Result Table",
            TableKind::PunchingResult => "Punching Shear Result Table",
            TableKind::BridgeDesign => "Bridge Design Table",
            TableKind::BridgeResult => "Bridge Design Result Table",
            TableKind::ResultEnvelope => "Combination Envelope Result Table",
        }
    }
    /// Stable key for persisted per-kind table preferences (tail round
    /// G).  Never rename a key: project files store preferences under it.
    pub const fn key(self) -> &'static str {
        match self {
            TableKind::Node => "node",
            TableKind::Element => "element",
            TableKind::Section => "element_property",
            TableKind::MaterialLib => "material_lib",
            TableKind::SectionLib => "section_lib",
            TableKind::Support => "support",
            TableKind::NodalLoad => "nodal_load",
            TableKind::BeamLoad => "beam_load",
            TableKind::PointLoad => "point_load",
            TableKind::LoadCase => "load_case",
            TableKind::Combination => "combination",
            TableKind::PointSpring => "point_spring",
            TableKind::GeneralSpring => "general_spring",
            TableKind::ElasticLink => "elastic_link",
            TableKind::RigidLink => "rigid_link",
            TableKind::BeamRelease => "beam_release",
            TableKind::EndOffset => "end_offset",
            TableKind::NodeAxes => "node_axes",
            TableKind::SurfaceSpring => "surface_spring",
            TableKind::ResultSoilPressure => "result_soil_pressure",
            TableKind::SoilSpring => "soil_spring",
            TableKind::ResultSoilSpring => "result_soil_spring",
            TableKind::Trapezoid => "trapezoid",
            TableKind::SystemTemp => "system_temp",
            TableKind::ElementTemp => "element_temp",
            TableKind::Gradient => "gradient",
            TableKind::SectionTemp => "section_temp",
            TableKind::Settlement => "settlement",
            TableKind::NodalMass => "nodal_mass",
            TableKind::ResultReaction => "result_reaction",
            TableKind::ResultBeamForce => "result_beam_force",
            TableKind::ResultDisplacement => "result_displacement",
            TableKind::Eigenvalue => "eigenvalue",
            TableKind::Participation => "participation",
            TableKind::BucklingFactor => "buckling_factor",
            TableKind::SpectrumFunction => "spectrum_function",
            TableKind::TrafficLane => "traffic_lane",
            TableKind::Vehicle => "vehicle",
            TableKind::MovingCase => "moving_case",
            TableKind::InfluenceLine => "influence_line",
            TableKind::MovingTracer => "moving_tracer",
            TableKind::CsGroup => "cs_group",
            TableKind::CsStage => "cs_stage",
            TableKind::TimeDependent => "time_dependent",
            TableKind::TendonProperty => "tendon_property",
            TableKind::TendonProfile => "tendon_profile",
            TableKind::TendonLoss => "tendon_loss",
            TableKind::CsHistory => "cs_history",
            TableKind::PscMaterial => "psc_material",
            TableKind::PscRebar => "psc_rebar",
            TableKind::PscFlexure => "psc_flexure",
            TableKind::PscShear => "psc_shear",
            TableKind::PscCrack => "psc_crack",
            TableKind::PscStress => "psc_stress",
            TableKind::PscConstruction => "psc_construction",
            TableKind::PscCrackWidth => "psc_crack_width",
            TableKind::PscDeflection => "psc_deflection",
            TableKind::PscAxial => "psc_axial",
            TableKind::CableElement => "cable_element",
            TableKind::PretensionLoad => "pretension_load",
            TableKind::CableForce => "cable_force",
            TableKind::UlfResult => "ulf_result",
            TableKind::BackwardCable => "backward_cable",
            TableKind::BackwardCamber => "backward_camber",
            TableKind::BackwardResidual => "backward_residual",
            TableKind::CableTuning => "cable_tuning",
            TableKind::SteelDesign => "steel_design",
            TableKind::SteelResult => "steel_result",
            TableKind::ConcreteDesign => "concrete_design",
            TableKind::ConcreteResult => "concrete_result",
            TableKind::SteelIntlDesign => "steel_intl_design",
            TableKind::SteelIntlResult => "steel_intl_result",
            TableKind::TimberDesign => "timber_design",
            TableKind::TimberResult => "timber_result",
            TableKind::SeismicDesign => "seismic_design",
            TableKind::SeismicResult => "seismic_result",
            TableKind::CompositeDesign => "composite_design",
            TableKind::CompositeResult => "composite_result",
            TableKind::ConnectionDesign => "connection_design",
            TableKind::ConnectionResult => "connection_result",
            TableKind::GeneralCamber => "general_camber",
            TableKind::FcmCamber => "fcm_camber",
            TableKind::Storey => "storey",
            TableKind::FloorLoad => "floor_load",
            TableKind::Bom => "bom",
            TableKind::SrcDesign => "src_design",
            TableKind::SrcResult => "src_result",
            TableKind::PlateRcDesign => "plate_rc_design",
            TableKind::PlateRcResult => "plate_rc_result",
            TableKind::PunchingResult => "punching_result",
            TableKind::BridgeDesign => "bridge_design",
            TableKind::BridgeResult => "bridge_result",
            TableKind::ResultEnvelope => "result_envelope",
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
///
/// Tail round G: every kind (editable Node/Element and Material/Section
/// libraries included) goes through the same filter / sort / columns /
/// export toolbar (`super::tables`); preferences persist per kind in
/// the project file.  The body still renders editable tables with
/// their cell editors — only the row order / subset and the visible
/// columns come from the view.
pub fn table_view(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let kind = app.table_kind;
    ui.horizontal(|ui| {
        egui::ComboBox::from_id_salt("nx_table_kind")
            .selected_text(trs(kind.label()))
            .show_ui(ui, |ui| {
                for k in TableKind::ALL {
                    ui.selectable_value(&mut app.table_kind, k, trs(k.label()));
                }
            });
        let editable = matches!(
            kind,
            TableKind::Node | TableKind::Element | TableKind::MaterialLib | TableKind::SectionLib
        );
        ui.label(
            theme::small(if editable { "Editable" } else { "Read-only" })
                .color(ui.visuals().weak_text_color()),
        );
        if editable && app.edit_locked() {
            crate::ui::jobs::lock_banner(ui);
        }
    });
    let kind = app.table_kind; // the combo may have just changed it
    if app.project.model.is_none() {
        ui.separator();
        ui.label(tr("No model loaded"));
        return;
    }
    let (header, rows, raw) = if kind.is_result() {
        super::p5::result_rows(app, kind)
    } else {
        let model = app.project.model.as_ref().unwrap();
        let (header, rows) = table_rows(model, kind);
        let raw = table_raw(model, kind);
        (header, rows, raw)
    };
    let mut prefs = app.snapview.named.table_prefs(kind.key());
    let revision = app.project.model.as_ref().map_or(0, |m| m.revision());
    let result_gen = app.project.result_gen();
    let mut view = app.table_ui.view(
        revision,
        result_gen,
        kind,
        &prefs,
        &header,
        &rows,
        raw.as_deref(),
    );
    // Toolbar + dialogs; edits land in `prefs` and are stored back.
    let before = prefs.clone();
    let keys = group_keys(app, &rows, &prefs);
    super::tables::toolbar(
        app,
        ui,
        kind,
        &header,
        &rows,
        viewport_poc::table_view::raw_has_values(raw.as_deref()),
        &mut prefs,
        &view,
        &keys,
        raw.as_deref(),
    );
    if prefs != before {
        app.snapview
            .named
            .set_table_prefs(kind.key(), prefs.clone());
        view = viewport_poc::table_view::apply_view_with_raw(&rows, raw.as_deref(), &prefs);
    }
    ui.separator();
    let visible = prefs.visible_columns(header.len());
    let marks = super::tables::sort_marks(&prefs, &visible);
    let mut header_click: Option<(usize, bool)> = None;
    match kind {
        TableKind::Node | TableKind::Element => {
            super::p2::editable_table(
                app,
                ui,
                kind == TableKind::Node,
                &view,
                &visible,
                &marks,
                &mut header_click,
            );
        }
        // Short libraries: plain (non-virtualised) grid in its own scroll
        // area (the Table pane does not scroll by itself).
        TableKind::MaterialLib | TableKind::SectionLib => {
            let materials = kind == TableKind::MaterialLib;
            let locked = app.edit_locked();
            egui::ScrollArea::both()
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    crate::ui::jobs::locked_scope(ui, locked, |ui| {
                        super::p3::property_table(
                            app,
                            ui,
                            materials,
                            &view,
                            &visible,
                            &marks,
                            &mut header_click,
                        )
                    })
                });
        }
        _ => {
            if rows.is_empty() {
                ui.label(theme::small(tr("(empty)")));
            } else if view.is_empty() {
                ui.label(theme::small(tr(
                    "(no rows match the filter — Clear filters to show all)",
                )));
            }
            let display_header: Vec<String> = visible.iter().map(|&c| header[c].clone()).collect();
            let mut row_click: Option<(usize, bool)> = None;
            super::super::vtable::show_ex(
                ui,
                ("nx_table", kind.label()),
                &display_header,
                view.len(),
                &marks,
                &|r| app.table_ui.is_selected(kind, view[r]),
                &mut header_click,
                |ui, r, c| {
                    let orig = view[r];
                    if let Some(cell) = rows[orig].get(visible[c]) {
                        // PP2b conditional formatting (NG always red).
                        let value = if prefs.raw_values {
                            raw.as_ref()
                                .and_then(|raw| {
                                    raw.get(orig)
                                        .and_then(|r| r.get(visible[c]))
                                        .copied()
                                        .flatten()
                                })
                                .or_else(|| viewport_poc::table_view::parse_num(cell))
                        } else {
                            viewport_poc::table_view::parse_num(cell)
                        };
                        let style = viewport_poc::table_view::cond_style(
                            cell,
                            value,
                            visible[c],
                            &prefs.cond_rules,
                        );
                        let mut text = theme::mono(viewport_poc::i18n::tr_cell(cell));
                        if let Some(style) = style {
                            text = text.color(match style {
                                0 => theme::ERROR_C,
                                1 => egui::Color32::from_rgb(0xD9, 0x8A, 0x00),
                                2 => theme::SUPPORT_C,
                                _ => theme::accent(app.dark_mode),
                            });
                        }
                        let resp = ui.add(egui::Label::new(text).sense(egui::Sense::click()));
                        if resp.clicked() {
                            row_click =
                                Some((orig, ui.input(|i| i.modifiers.ctrl || i.modifiers.command)));
                        }
                    }
                },
            );
            if let Some((row, toggle)) = row_click {
                app.table_ui.click_row(kind, row, toggle);
            }
        }
    }
    if let Some((display_col, shift)) = header_click
        && let Some(&col) = visible.get(display_col)
    {
        prefs.click_sort(col, shift);
        app.snapview.named.set_table_prefs(kind.key(), prefs);
    }
}

/// PP2b grouping keys per row: the chosen column's cell, or model
/// metadata (section / storey / structure group) resolved from
/// the first-column entity id.  Member ids win over node ids when
/// both exist (member tables dominate the result tables);
/// unassigned / unknown entities fall into `(none)`.
fn group_keys(
    app: &ViewportApp,
    rows: &[Vec<String>],
    prefs: &viewport_poc::table_view::TablePrefs,
) -> Vec<Vec<String>> {
    let Some(group_by) = &prefs.group_by else {
        return Vec::new();
    };
    if let Some(col) = group_by.column {
        return rows
            .iter()
            .map(|r| {
                let cell = r.get(col).map(|c| c.trim().to_string()).unwrap_or_default();
                vec![if cell.is_empty() {
                    "(none)".to_string()
                } else {
                    cell
                }]
            })
            .collect();
    }
    let Some(model) = app.project.model.as_ref() else {
        return rows.iter().map(|_| vec!["(none)".to_string()]).collect();
    };
    let storey_name = |id: Option<u32>| -> String {
        id.and_then(|sid| {
            model
                .loads()
                .storey
                .storeys
                .iter()
                .find(|s| s.id == sid)
                .map(|s| s.name.clone())
        })
        .unwrap_or_else(|| "(none)".to_string())
    };
    rows.iter()
        .map(|r| {
            let id: Option<u32> = r.first().and_then(|c| c.trim().parse().ok());
            let Some(id) = id else {
                return vec!["(none)".to_string()];
            };
            let member = model.member(viewport_poc::edit_model::MemberId(id));
            let node = model.node(viewport_poc::edit_model::NodeId(id));
            match group_by.meta.as_str() {
                "section" => vec![
                    member
                        .and_then(|m| m.section_id)
                        .and_then(|sid| model.section_prop(sid))
                        .map(|s| s.name.clone())
                        .unwrap_or_else(|| "(none)".to_string()),
                ],
                "storey" => vec![if member.is_some() {
                    storey_name(model.loads().storey.member_storey_of(model, id))
                } else if node.is_some() {
                    storey_name(model.loads().storey.node_storey_of(model, id))
                } else {
                    "(none)".to_string()
                }],
                "group" => {
                    let cs = model.construction();
                    let mut names: Vec<String> = Vec::new();
                    if member.is_some() {
                        names.extend(
                            cs.structure_groups
                                .iter()
                                .filter(|g| g.ids.contains(&id))
                                .map(|g| g.name.clone()),
                        );
                    }
                    if names.is_empty() && node.is_some() {
                        names.extend(
                            cs.boundary_groups
                                .iter()
                                .filter(|g| g.ids.contains(&id))
                                .map(|g| g.name.clone()),
                        );
                    }
                    if names.is_empty() {
                        vec!["(none)".to_string()]
                    } else {
                        names
                    }
                }
                _ => vec!["(none)".to_string()],
            }
        })
        .collect()
}

/// Number of data rows `kind` shows for `model`.
#[cfg_attr(not(test), allow(dead_code))]
pub(crate) fn table_row_count(model: &EditModel, kind: TableKind) -> usize {
    match kind {
        TableKind::Node => model.n_nodes(),
        TableKind::Element => model.n_members(),
        _ => table_rows(model, kind).1.len(),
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

/// Unrounded raw values behind a model table's cells (quick-wins
/// round), in display units, row-major like [`table_rows`].  Only the
/// core tables built in this module supply them; the other kinds
/// return `None` and the filter dialog labels the display-string
/// fallback (partial).
pub(crate) fn table_raw(
    model: &EditModel,
    kind: TableKind,
) -> Option<viewport_poc::table_view::RawRows> {
    let st = *model.settings();
    let u = st.units;
    let d = |v: f64, q: Quantity| Some(u.to_display(q, v));
    let id = |v: u32| Some(v as f64);
    match kind {
        TableKind::Node => Some(
            model
                .nodes()
                .iter()
                .map(|n| {
                    let c = st.coord_to_display([n.x, n.y, n.z]);
                    vec![id(n.id.0), Some(c[0]), Some(c[1]), Some(c[2])]
                })
                .collect(),
        ),
        TableKind::Element => Some(
            model
                .members()
                .iter()
                .map(|m| {
                    vec![
                        id(m.id.0),
                        None,
                        id(m.node_i.0),
                        id(m.node_j.0),
                        model
                            .member_length(m.id)
                            .map(|l| u.to_display(Quantity::Length, l)),
                        None,
                    ]
                })
                .collect(),
        ),
        TableKind::Section => Some(
            model
                .members()
                .iter()
                .map(|m| {
                    let sec = &m.section;
                    vec![
                        id(m.id.0),
                        d(sec.E(), Quantity::Stress),
                        d(sec.G(), Quantity::Stress),
                        d(sec.area(), Quantity::Area),
                        d(sec.iy(), Quantity::Inertia),
                        d(sec.iz(), Quantity::Inertia),
                        d(sec.j(), Quantity::Inertia),
                        d(m.density, Quantity::Density),
                    ]
                })
                .collect(),
        ),
        TableKind::Support => Some(
            model
                .supports()
                .iter()
                .map(|(n, sp)| {
                    let mut row = vec![id(n.0), None];
                    row.extend(sp.dofs().iter().map(|v| match v {
                        None => None,
                        Some(0.0) => Some(1.0),
                        Some(x) => Some(*x),
                    }));
                    row
                })
                .collect(),
        ),
        TableKind::NodalLoad => Some(
            model
                .nodal_loads_all()
                .iter()
                .map(|(n, l, _c)| {
                    vec![
                        id(n.0),
                        None,
                        d(l.fx, Quantity::Force),
                        d(l.fy, Quantity::Force),
                        d(l.fz, Quantity::Force),
                        d(l.mx, Quantity::Moment),
                        d(l.my, Quantity::Moment),
                        d(l.mz, Quantity::Moment),
                    ]
                })
                .collect(),
        ),
        TableKind::BeamLoad => Some(
            model
                .member_uniform_loads_all()
                .iter()
                .map(|(m, l, _c)| {
                    vec![
                        id(m.0),
                        None,
                        d(l.qx, Quantity::ForcePerLength),
                        d(l.qy, Quantity::ForcePerLength),
                        d(l.qz, Quantity::ForcePerLength),
                    ]
                })
                .collect(),
        ),
        TableKind::PointLoad => Some(
            model
                .member_point_loads_all()
                .iter()
                .map(|(m, l, _c)| {
                    vec![
                        id(m.0),
                        None,
                        Some(l.xi),
                        d(l.fx, Quantity::Force),
                        d(l.fy, Quantity::Force),
                        d(l.fz, Quantity::Force),
                    ]
                })
                .collect(),
        ),
        TableKind::LoadCase => Some(
            model
                .load_cases()
                .iter()
                .map(|c| vec![id(c.id.0), None, None, None])
                .collect(),
        ),
        TableKind::Combination => Some(
            model
                .combinations()
                .iter()
                .map(|c| vec![id(c.id.0), None, None, None])
                .collect(),
        ),
        _ => None,
    }
}

/// Header + rows of a model table (pure, unit-tested).
pub(crate) fn table_rows(model: &EditModel, kind: TableKind) -> (Vec<String>, Vec<Vec<String>>) {
    let st = *model.settings();
    let u = st.units;
    let num = |v: f64, q: Quantity| num(u.to_display(q, v));
    let h = |name: &str, q: Quantity| u.header(name, q);
    let s = |t: &str| t.to_string();
    match kind {
        TableKind::PointSpring
        | TableKind::GeneralSpring
        | TableKind::ElasticLink
        | TableKind::RigidLink
        | TableKind::BeamRelease
        | TableKind::EndOffset
        | TableKind::NodeAxes
        | TableKind::SurfaceSpring
        | TableKind::SoilSpring => super::p4::boundary_rows(model, kind),
        TableKind::Trapezoid
        | TableKind::SystemTemp
        | TableKind::ElementTemp
        | TableKind::Gradient
        | TableKind::SectionTemp
        | TableKind::Settlement
        | TableKind::NodalMass => super::p5::load_rows(model, kind),
        // Result tables are drawn from the analysis in `table_view`.
        TableKind::ResultReaction
        | TableKind::ResultBeamForce
        | TableKind::ResultDisplacement
        | TableKind::Eigenvalue
        | TableKind::Participation
        | TableKind::BucklingFactor
        | TableKind::InfluenceLine
        | TableKind::MovingTracer
        | TableKind::TendonLoss
        | TableKind::CsHistory
        | TableKind::PscFlexure
        | TableKind::PscShear
        | TableKind::PscCrack
        | TableKind::PscStress
        | TableKind::PscConstruction
        | TableKind::PscCrackWidth
        | TableKind::PscDeflection
        | TableKind::PscAxial
        | TableKind::CableForce
        | TableKind::UlfResult
        | TableKind::BackwardCable
        | TableKind::BackwardCamber
        | TableKind::BackwardResidual
        | TableKind::CableTuning
        | TableKind::SteelResult
        | TableKind::ConcreteResult
        | TableKind::SteelIntlResult
        | TableKind::TimberResult
        | TableKind::SeismicResult
        | TableKind::CompositeResult
        | TableKind::ConnectionResult
        | TableKind::SrcResult
        | TableKind::PlateRcResult
        | TableKind::PunchingResult
        | TableKind::BridgeResult
        | TableKind::ResultEnvelope
        | TableKind::ResultSoilPressure
        | TableKind::ResultSoilSpring => (Vec::new(), Vec::new()),
        TableKind::PscMaterial | TableKind::PscRebar => super::p9::model_rows(model, kind),
        TableKind::SteelDesign => super::steel::model_rows(model),
        TableKind::ConcreteDesign => super::concrete::model_rows(model),
        TableKind::SteelIntlDesign => super::steel_intl::model_rows(model),
        TableKind::TimberDesign => super::timber::model_rows(model),
        TableKind::SeismicDesign => super::seismic::model_rows(model),
        TableKind::CompositeDesign => super::composite::model_rows(model),
        TableKind::ConnectionDesign => super::connections::model_rows(model),
        TableKind::GeneralCamber | TableKind::FcmCamber => super::bridge::camber_table_rows(model),
        TableKind::Storey | TableKind::FloorLoad | TableKind::Bom => {
            super::storey::table_rows(model, kind)
        }
        TableKind::SrcDesign => super::building::src_model_rows(model),
        TableKind::PlateRcDesign => super::building::plate_model_rows(model),
        TableKind::BridgeDesign => super::bridgedesign::model_rows(model),
        TableKind::CableElement | TableKind::PretensionLoad => super::p10::model_rows(model, kind),
        TableKind::CsGroup
        | TableKind::CsStage
        | TableKind::TimeDependent
        | TableKind::TendonProperty
        | TableKind::TendonProfile => super::p8::model_rows(model, kind),
        TableKind::SpectrumFunction => super::p6::model_rows(model),
        TableKind::TrafficLane | TableKind::Vehicle | TableKind::MovingCase => {
            super::p7::model_rows(model, kind)
        }
        TableKind::MaterialLib | TableKind::SectionLib => {
            let (header, rows) = super::p3::property_rows(model, kind == TableKind::MaterialLib);
            (
                header,
                rows.into_iter()
                    .map(|(id, cells)| std::iter::once(id.to_string()).chain(cells).collect())
                    .collect(),
            )
        }
        TableKind::Node => (
            vec![
                s("Node"),
                st.coord_header(0),
                st.coord_header(1),
                st.coord_header(2),
            ],
            model
                .nodes()
                .iter()
                .map(|n| {
                    let d = st.coord_to_display([n.x, n.y, n.z]);
                    let mut r = vec![n.id.0.to_string()];
                    r.extend(d.iter().map(|v| num(*v, Quantity::None)));
                    r
                })
                .collect(),
        ),
        TableKind::Element => (
            vec![
                s("Element"),
                s("Type"),
                s("Node i"),
                s("Node j"),
                h("Length", Quantity::Length),
                s("Releases"),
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
                        model
                            .member_length(m.id)
                            .map(|l| num(l, Quantity::Length))
                            .unwrap_or_default(),
                        EditModel::release_label(m.releases)
                            .unwrap_or("-")
                            .to_string(),
                    ]
                })
                .collect(),
        ),
        TableKind::Section => (
            vec![
                s("Element"),
                h("E", Quantity::Stress),
                h("G", Quantity::Stress),
                h("A", Quantity::Area),
                h("Iy", Quantity::Inertia),
                h("Iz", Quantity::Inertia),
                h("J", Quantity::Inertia),
                h("ρ", Quantity::Density),
            ],
            model
                .members()
                .iter()
                .map(|m| {
                    let sec = &m.section;
                    vec![
                        m.id.0.to_string(),
                        num(sec.E(), Quantity::Stress),
                        num(sec.G(), Quantity::Stress),
                        num(sec.area(), Quantity::Area),
                        num(sec.iy(), Quantity::Inertia),
                        num(sec.iz(), Quantity::Inertia),
                        num(sec.j(), Quantity::Inertia),
                        num(m.density, Quantity::Density),
                    ]
                })
                .collect(),
        ),
        TableKind::Support => (
            ["Node", "Type", "Dx", "Dy", "Dz", "Rx", "Ry", "Rz"]
                .map(s)
                .to_vec(),
            model
                .supports()
                .iter()
                .map(|(n, sp): &(_, SupportSpec)| {
                    let d = sp.dofs();
                    let mut row = vec![n.0.to_string(), sp.label().to_string()];
                    row.extend(d.iter().map(|v| dof_cell(*v)));
                    row
                })
                .collect(),
        ),
        TableKind::NodalLoad => (
            vec![
                s("Node"),
                s("Load Case"),
                h("FX", Quantity::Force),
                h("FY", Quantity::Force),
                h("FZ", Quantity::Force),
                h("MX", Quantity::Moment),
                h("MY", Quantity::Moment),
                h("MZ", Quantity::Moment),
            ],
            model
                .nodal_loads_all()
                .iter()
                .map(|(n, l, c)| {
                    vec![
                        n.0.to_string(),
                        case_name(model, *c),
                        num(l.fx, Quantity::Force),
                        num(l.fy, Quantity::Force),
                        num(l.fz, Quantity::Force),
                        num(l.mx, Quantity::Moment),
                        num(l.my, Quantity::Moment),
                        num(l.mz, Quantity::Moment),
                    ]
                })
                .collect(),
        ),
        TableKind::BeamLoad => (
            vec![
                s("Element"),
                s("Load Case"),
                h("qx", Quantity::ForcePerLength),
                h("qy", Quantity::ForcePerLength),
                h("qz", Quantity::ForcePerLength),
            ],
            model
                .member_uniform_loads_all()
                .iter()
                .map(|(m, l, c)| {
                    vec![
                        m.0.to_string(),
                        case_name(model, *c),
                        num(l.qx, Quantity::ForcePerLength),
                        num(l.qy, Quantity::ForcePerLength),
                        num(l.qz, Quantity::ForcePerLength),
                    ]
                })
                .collect(),
        ),
        TableKind::PointLoad => (
            vec![
                s("Element"),
                s("Load Case"),
                s("x/L"),
                h("Px", Quantity::Force),
                h("Py", Quantity::Force),
                h("Pz", Quantity::Force),
            ],
            model
                .member_point_loads_all()
                .iter()
                .map(|(m, l, c)| {
                    vec![
                        m.0.to_string(),
                        case_name(model, *c),
                        num(l.xi, Quantity::None),
                        num(l.fx, Quantity::Force),
                        num(l.fy, Quantity::Force),
                        num(l.fz, Quantity::Force),
                    ]
                })
                .collect(),
        ),
        TableKind::LoadCase => (
            ["No", "Name", "Type", "Self Weight"].map(s).to_vec(),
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
            ["No", "Name", "Type", "Terms"].map(s).to_vec(),
            model
                .combinations()
                .iter()
                .map(|c| {
                    let ext = model.loads().combo(c.id.0);
                    let mut parts: Vec<String> = c
                        .terms
                        .iter()
                        .map(|t| format!("{}×{}", t.factor, case_name(model, t.case)))
                        .collect();
                    for (id, f) in ext.map(|e| e.sub.as_slice()).unwrap_or(&[]) {
                        let n = model
                            .combination(viewport_poc::edit_model::LoadCaseId(*id))
                            .map(|x| x.name.clone())
                            .unwrap_or_else(|| format!("CB#{id}"));
                        parts.push(format!("{f}×[{n}]"));
                    }
                    let kind = ext.map(|e| e.kind).unwrap_or_default();
                    let sep = if kind == viewport_poc::loads::ComboKind::Add {
                        " + "
                    } else {
                        " , "
                    };
                    vec![
                        c.id.0.to_string(),
                        c.name.clone(),
                        kind.label().into(),
                        parts.join(sep),
                    ]
                })
                .collect(),
        ),
    }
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
        // Persisted-preference keys are unique and non-empty.
        let mut keys = std::collections::HashSet::new();
        for kind in TableKind::ALL {
            assert!(
                !kind.key().is_empty() && keys.insert(kind.key()),
                "{kind:?}"
            );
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
