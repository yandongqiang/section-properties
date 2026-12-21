//! The Civil NX GUI (`viewport-poc`): the GUI-free viewport helpers kept
//! with the app ([`camera`], [`scene`], [`selection`], [`display`],
//! [`commands`]) plus the GUI settings file ([`persistence`] = the project
//! file format of `structural-model` + settings / layout).  The binary
//! (`main.rs`, `ui/`) wires these into an `eframe` app.
//!
//! Crate-restructure round (2026-12): the model, analysis assembly and
//! project format moved to `structural-model`, code data / checks to
//! `design-codes`, the section layer to `section-properties::civil` and the
//! string table to `nx-i18n`.  They are re-exported here under their old
//! module names, so `viewport_poc::edit_model::…` etc. keep working.

pub mod ai;
pub mod camera;
pub mod commands;
pub mod display;
pub mod hover;
pub mod persistence;
pub mod pinyin;
pub mod post_viz;
pub mod scene;
pub mod selection;
pub mod update;

pub use structural_model::{
    analysis_round, app_state, backward, boundary, bridge_design, bridge_wizards, building_design,
    cable, capture, composite_design, concrete_design, connection_design, dxf_model, dynamics,
    edit_history, edit_model, envelope, external_compare, ifc, ifc_import, isolation, loads, mgt,
    model, model_check, model_compare, moving, nonlinear, plate, precamber, prestress_data,
    progress, project, properties, psc_design, rebar_drawing, report, result_stats, result_view,
    results_export, sanity, section_optimize, seismic_design, signal, soil_spring, solid, stage,
    steel_design, steel_intl_design, storey, surface_spring, table_import, table_view,
    timber_design, ucs, units, views, wizards, zup,
};

/// UI language and string table (crate `nx-i18n`; path kept for the GUI).
pub use nx_i18n as i18n;
pub use nx_i18n::trf;
/// Section layer (crate `section-properties`, module `civil`).
pub use section_properties::civil::section_def;
pub use section_properties::civil::solid as section_solid;

pub use app_state::{AppMessage, MessageLevel, Project};
pub use camera::Camera3D;
pub use display::ResultDisplayState;
pub use edit_history::EditHistory;
pub use edit_model::{
    EditError, EditMember, EditModel, EditNode, MemberId, MemberPointLoad3D, MemberUniformLoad3D,
    NodalLoadSpec, NodeId, SupportSpec,
};
pub use scene::ViewportScene;
pub use section_def::{
    GeometryProperties, MaterialPreset, SectionDef, SectionKind, SectionMaterial, SectionParams,
    SectionResult, TorsionProperties,
};
pub use selection::SelectionState;
