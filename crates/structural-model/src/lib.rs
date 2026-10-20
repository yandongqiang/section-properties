//! # structural-model
//!
//! UI-agnostic structural engineering model, schema **v5**.
//!
//! This crate is the single source of truth for nodes, members, sections,
//! materials, supports, stories, load-case identity, load combinations and
//! load magnitudes. It has no GUI or solver dependency. The application is not
//! wired to it yet; this stage is additive.
//!
//! ## Units (SI everywhere)
//!
//! | Quantity | Unit | Symbol |
//! |---|---|---|
//! | Length, coordinate, elevation, offset | metre | m |
//! | Area, shear area | square metre | m² |
//! | Second moment of area, torsion constant | metre⁴ | m⁴ |
//! | Warping constant | metre⁶ | m⁶ |
//! | Force | newton | N |
//! | Moment | newton-metre | N·m |
//! | Distributed member load | newton per metre | N/m |
//! | Stress, Young's/shear modulus | pascal | Pa |
//! | Mass density | kilogram per cubic metre | kg/m³ |
//! | Angle, beta angle | radian | rad |
//! | Prescribed support displacement | metre | m |
//! | Prescribed support rotation | radian | rad |
//! | Translational spring stiffness | newton per metre | N/m |
//! | Rotational spring stiffness | newton-metre per radian | N·m/rad |
//! | Thermal expansion coefficient | reciprocal kelvin | 1/K |
//!
//! Do not carry millimetres into this crate: a 200 × 100 mm section is
//! `width: 0.2, height: 0.1` metres.
//!
//! ## Identity and references
//!
//! [`NodeId`], [`MemberId`], [`ConnectorId`], [`SectionId`], [`MaterialId`],
//! [`StoryId`], [`LoadCaseId`], [`LoadCombinationId`], [`LoadId`] and
//! [`SpringId`] are transparent newtypes over `u64`. They are allocated from
//! counters stored in the model and are never reused after removal. Members
//! reference sections and materials by id, so editing a section/material
//! affects every member that uses it. A [`LoadId`] is unique across nodal and
//! member loads. Connectors reference their two end nodes; grounded springs
//! live on [`NodeSupport::springs`] and have their own model-wide [`SpringId`]
//! space (`next_spring`).
//!
//! ## Member orientation
//!
//! [`Member::ref_vec`] is the exact orientation reference vector when present
//! and takes precedence over [`Member::beta`]; `beta` applies only when
//! `ref_vec` is `None`. Validation rejects a non-finite, zero-length or
//! member-axis-parallel reference vector.
//!
//! ## Revision policy
//!
//! [`Model::revision`] starts at 0 and is bumped exactly once by each
//! successful `add_*`, `insert_*`, `edit_*` or `remove_*` call. Reads,
//! validation and (de)serialisation never bump it. The revision is persisted
//! and restored verbatim.
//!
//! ## Removal semantics
//!
//! Removal cascades:
//!
//! * node → its nodal loads, incident members and connectors, and those
//!   members' loads; its support (including every grounded spring) goes with
//!   the node;
//! * a grounded spring → only that spring (via [`Model::remove_node_spring`]);
//! * section/material → referencing members and their member loads;
//! * member → its member loads;
//! * connector → only the connector;
//! * story → `Node::story = None` (nodes and loads stay);
//! * load case → its nodal and member loads, plus its references in
//!   combinations (`terms` and envelope case sources; combinations stay);
//! * load combination → nothing but the combination itself.
//!
//! ## Loads
//!
//! [`NodalLoad`] stores global `[Fx, Fy, Fz, Mx, My, Mz]`. [`MemberLoad`] is
//! a member id, a case, and a [`MemberLoadKind`] (`Uniform`, `Trapezoid` or
//! `Point`). See the [`loads`] module for the local-axis, sign, projection and
//! point-position conventions. Area loads are not modelled yet.
//!
//! ## Load combinations
//!
//! [`LoadCombination`] is linear (`terms`: `(case, factor)` pairs) or an
//! envelope (`envelope_sources`: unweighted cases **or linear combinations**,
//! in tie-break priority order). The two lists are mutually exclusive and
//! envelopes do not nest; [`Model::validate`] enforces both.
//!
//! ## Schema and migration
//!
//! [`SCHEMA_VERSION`] is `5`. [`ModelFile`] is the JSON envelope
//! `{ version, model, app }`. [`Model::to_json`] / [`Model::from_json`] read and
//! write it, and `from_json` rejects other versions. Migration of v1–v4 is
//! intentionally a stub in [`migrate`] for the next stage.
//!
//! Schema v5 is **additive** within the version: [`LoadCombination::envelope_sources`]
//! arrived without a bump, defaults to empty when absent, and is omitted when
//! empty, so pre-change documents load unchanged and linear-combination JSON
//! is byte-identical. A pre-change envelope stored its factor-1 case list in
//! `terms`; [`ModelFile::from_json`] upgrades that to `envelope_sources` on
//! read (the only non-verbatim read-time adaptation).
//!
//! ## Validation
//!
//! [`Model::validate`] returns structural errors: duplicate ids (including
//! duplicate grounded-spring ids), dangling references (including a load's
//! `case`/`node`/`member`, a connector's `start`/`end`, and an envelope's
//! sources), identical end nodes, zero-length members, invalid material
//! constants, invalid section geometry/properties, non-finite load magnitudes,
//! a point load positioned outside `[0, 1]`, a connector with non-finite or
//! negative stiffness or with no stiffness at all, a grounded spring with
//! non-positive or non-finite stiffness, a non-zero prescribed support
//! displacement on an unrestrained DOF, a member `ref_vec` that is
//! non-finite, zero-length or parallel to the member axis, and malformed
//! envelope/linear reference lists (mixed kinds, empty envelopes, duplicate
//! sources, nested or self-referential envelopes).
//! [`Model::validate_report`] additionally returns warnings for unreferenced
//! but harmless sections/materials/load cases.

#![forbid(unsafe_code)]

pub mod connector;
pub mod element;
pub mod ids;
pub mod load;
pub mod loads;
pub mod material;
pub mod migrate;
pub mod model;
pub mod node;
pub mod persistence;
pub mod section;
pub mod validation;

pub use connector::{Connector, STIFFNESS_COMPONENTS};
pub use element::{ElementKind, EndReleases, Member, RigidEndOffsets};
pub use ids::{
    ConnectorId, LoadCaseId, LoadCombinationId, LoadId, MaterialId, MemberId, NodeId, SectionId,
    SpringId, StoryId,
};
pub use load::{CombinationKind, EnvelopeSource, LoadCase, LoadCaseKind, LoadCombination};
pub use loads::{LoadDirection, LoadProjection, Loads, MemberLoad, MemberLoadKind, NodalLoad};
pub use material::Material;
pub use model::{IdCounters, Model};
pub use node::{Dof, Node, NodeSpring, NodeSupport, Story};
pub use persistence::{ModelFile, ModelFileError};
pub use section::{
    DatabaseSection, ParametricShape, Point2, PolygonSection, Section, SectionProperties,
    SectionShape,
};
pub use validation::{EntityKind, ModelError, Severity, ValidationReport};

/// Current model schema version.
pub const SCHEMA_VERSION: u32 = 5;

/// Member lengths at or below this value (metres) are treated as zero-length
/// by validation.
pub const ZERO_LENGTH_TOLERANCE_M: f64 = 1.0e-9;

#[cfg(test)]
mod tests;
