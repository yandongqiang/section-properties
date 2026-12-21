//! # structural-model
//!
//! The Civil NX model layer, GUI-free (crate-restructure round, 2026-12):
//! the editable model ([`edit_model`]: nodes, elements, plates, properties,
//! boundaries, loads, groups, construction / moving-load / cable data), its
//! undo history, units and UCS, the structure wizards, the project file
//! format ([`persistence`]) and the *analysis assembly* that turns a model
//! into solver input and solver output back into result records
//! ([`app_state::Project`]: linear static, combinations, dynamics, moving
//! load, construction stages incl. creep and tendons, cables, backward CS,
//! PSC design).
//!
//! Layering (no cycles):
//!
//! ```text
//! nx-i18n ─┬─> section-properties ─┬─> structural-analysis ─┐
//!          │                       └─> design-codes ────────┼─> structural-model ─> viewport-poc (GUI)
//!          └────────────────────────────────────────────────┘
//! ```
//!
//! This crate must not depend on egui / eframe; `scripts/check-no-egui.sh`
//! and the `no_gui_dependency` test enforce it.  User-facing messages are
//! bilingual through `nx-i18n`; numbers never depend on the language.

pub mod analysis_round;
pub mod app_state;
#[cfg(test)]
mod axis_convention_tests;
pub mod backward;
pub mod boundary;
pub mod bridge_design;
pub mod bridge_wizards;
pub mod building_design;
pub mod cable;
pub mod capture;
pub mod composite_design;
pub mod concrete_design;
pub mod connection_design;
pub mod dxf_model;
pub mod dynamics;
pub mod edit_history;
pub mod edit_model;
pub mod envelope;
pub mod external_compare;
pub mod free_mesh;
pub mod ifc;
pub mod ifc_import;
pub mod isolation;
pub mod loads;
pub mod mesh_gen;
pub mod mgt;
pub mod model;
pub mod model_check;
pub mod model_compare;
pub mod modeling;
pub mod moving;
pub mod nonlinear;
pub mod persistence;
pub mod plate;
pub mod precamber;
pub mod prestress_data;
pub mod progress;
pub mod project;
pub mod properties;
pub mod psc_design;
pub mod rebar_drawing;
pub mod report;
pub mod result_stats;
pub mod result_view;
pub mod results_export;
pub mod sanity;
pub mod section_optimize;
pub mod seismic_design;
pub mod select;
pub mod signal;
pub mod snap;
pub mod soil_spring;
pub mod solid;
pub mod stage;
pub mod steel_design;
pub mod steel_intl_design;
pub mod storey;
pub mod surface_spring;
pub mod table_import;
pub mod table_view;
pub mod timber_design;
pub mod ucs;
pub mod units;
pub mod views;
pub mod wizards;
pub mod zup;

/// UI language and string table (crate `nx-i18n`).
pub use nx_i18n as i18n;
pub use nx_i18n::trf;
/// Section layer (crate `section-properties`, module `civil`).
pub use section_properties::civil::section_def;
pub use section_properties::civil::solid as section_solid;

pub use app_state::{AppMessage, MessageLevel, Project};

/// Prominent bilingual deflection-caliber note printed at the top of
/// the GB 50017 / GB 50010 / timber / AISC-EC3 design reports (yan
/// decision 2026-12-14).  Deflection is the element-chord relative
/// value, so a span modelled as several collinear elements
/// underestimates the full-span deflection — a known bias; the
/// full-span curvature redo is deferred.
pub const DEFLECTION_CHORD_NOTE: &str = "> **Deflection caliber / 挠度口径**: deflection is the element-chord relative value （单元弦线相对值）. A span modelled as several collinear elements therefore **underestimates** the full-span deflection （分段建模会低估整跨挠度） — a known bias. The full-span curvature redo is deferred （整跨曲率重做后置）.\n\n";
pub use edit_history::EditHistory;
pub use edit_model::{
    EditError, EditMember, EditModel, EditNode, MemberId, MemberPointLoad3D, MemberUniformLoad3D,
    NodalLoadSpec, NodeId, SupportSpec,
};
pub use section_def::{
    GeometryProperties, MaterialPreset, SectionDef, SectionKind, SectionMaterial, SectionParams,
    SectionResult, TorsionProperties,
};
