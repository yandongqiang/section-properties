//! Testable viewport modules — no GUI dependencies.
//!
//! The [`camera`], [`scene`], [`selection`], [`display`], [`model`], and
//! [`project`] modules contain all logic that can be unit-tested without a
//! display.  The binary (`main.rs`) wires these into an `eframe` app.

#[cfg(test)]
mod axis_convention_tests;
pub mod app_state;
pub mod backward;
pub mod boundary;
pub mod cable;
pub mod camera;
pub mod commands;
pub mod display;
pub mod dynamics;
pub mod edit_history;
pub mod edit_model;
pub mod loads;
pub mod model;
pub mod moving;
pub mod prestress_data;
pub mod progress;
pub mod persistence;
pub mod plate;
pub mod project;
pub mod properties;
pub mod psc_design;
pub mod scene;
pub mod selection;
pub mod stage;
pub mod ucs;
pub mod units;
pub mod wizards;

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
