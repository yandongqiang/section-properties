//! # structural-model
//!
//! UI-agnostic structural engineering model, schema **v5**.
//!
//! This crate is the single source of truth for nodes, members, flat shells,
//! solid elements, sections, materials, supports, stories, load-case
//! identity, load combinations and load magnitudes. It has no GUI or solver
//! dependency. The application is not wired to it yet; this stage is
//! additive.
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
//! [`NodeId`], [`MemberId`], [`ShellId`], [`SolidId`], [`ConnectorId`], [`SectionId`],
//! [`MaterialId`], [`StoryId`], [`LoadCaseId`], [`LoadCombinationId`],
//! [`LoadId`] and [`SpringId`] are transparent newtypes over `u64`. They are
//! allocated from counters stored in the model and are never reused after
//! removal. Members reference sections and materials by id, so editing a
//! section/material affects every member that uses it. A [`LoadId`] is unique
//! across nodal, member, shell and solid loads. Connectors reference their two
//! end nodes; grounded springs live on [`NodeSupport::springs`] and have their
//! own model-wide [`SpringId`] space (`next_spring`).  The two solid element
//! kinds share one [`SolidId`] space (`next_solid`).
//!
//! ## Flat shells
//!
//! [`Shell`] is a four-node Mindlin plate referencing four nodes, a material
//! and a thickness (no section). `nodes` is counter-clockwise seen from the
//! element's positive normal, which is also the direction of a positive
//! [`ShellLoad`] pressure. Shells are validated for non-coincident, distinct
//! corners, non-zero area, coplanarity (`1e-6 ×` the diagonal) and a
//! non-self-intersecting winding.
//!
//! ## Solid elements
//!
//! [`SolidTet4`] (four-node tetrahedron) and [`SolidHex8`] (eight-node
//! hexahedron) reference their nodes and a material (no section).  The node
//! orders are the analysis crate's: a `Tet4` is counter-clockwise seen from
//! node 3 (positive volume, tolerance [`SOLID_VOLUME_TOLERANCE_M3`]), a
//! `Hex8` is the bottom face counter-clockwise followed by the top face in
//! the same order (every face wound outward).  Solids carry **no mass matrix
//! and no geometric stiffness**, so modal and buckling analyses refuse them (as
//! does the analysis crate); they participate in linear static analysis only.
//! A [`SolidLoad`] is a total force in newtons along a unit direction, which
//! the analysis bridge distributes as an equivalent body force per unit
//! volume.  Solid **self-weight** is applied from the material density
//! (`ρ·g` in N/m³ along gravity) when the load case enables it; a material
//! with zero density contributes nothing and is reported.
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
//! * node → its nodal loads, incident members, connectors, shells **and
//!   solids**, the removed members' loads, the removed shells' pressure loads
//!   and the removed solids' body loads; its support (including every
//!   grounded spring) goes with the node;
//! * a grounded spring → only that spring (via [`Model::remove_node_spring`]);
//! * section → referencing members and their member loads;
//! * material → referencing members, **shells and solids**, and their loads;
//! * member → its member loads;
//! * shell → its pressure loads;
//! * solid (either kind) → its body loads;
//! * connector → only the connector;
//! * story → `Node::story = None` (nodes and loads stay);
//! * load case → its nodal, member, shell **and solid** loads, plus its
//!   references in combinations (`terms` and envelope case sources;
//!   combinations stay);
//! * load combination → nothing but the combination itself.
//!
//! ## Loads
//!
//! [`NodalLoad`] stores global `[Fx, Fy, Fz, Mx, My, Mz]`. [`MemberLoad`] is
//! a member id, a case, and a [`MemberLoadKind`] (`Uniform`, `Trapezoid` or
//! `Point`). [`ShellLoad`] is a uniform pressure (N/m²) on a shell, positive
//! along its positive normal. [`SolidLoad`] is a total force (N) along a unit
//! direction on a solid element. See the [`loads`] module for the local-axis,
//! sign, projection and point-position conventions.
//!
//! A load case's `self_weight` flag covers **frame members, shells and
//! solids**: members contribute `ρ·A·g` per unit length, shells
//! `ρ·t·g` per unit area (a body load along gravity, *not* a pressure along
//! the element normal) and solids `ρ·g` per unit volume.  Density comes from
//! the material (`Material::rho`, kg/m³); an element whose material has no
//! density (`rho == 0`, the "massless placeholder" convention) is excluded
//! from self weight and reported, never silently treated as zero mass.
//! Solids still carry no **mass matrix**, so modal and buckling analyses
//! refuse them.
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
//! Shells and shell pressure loads are additive in the same way: `Model.shells`
//! and `Loads.shell` are `#[serde(default)]` (absent ⇒ empty, and a model with
//! no shells writes an empty array), `Shell.shear_correction` defaults to
//! `5/6`, and `IdCounters.next_shell` defaults to `0` (allocation clamps to at
//! least 1 and skips taken ids), so every existing v5 document loads
//! unchanged.
//!
//! Solid elements are additive in exactly the same way: `Model.solid_tet4` /
//! `Model.solid_hex8` and `Loads.solid` are `#[serde(default)]` (absent ⇒
//! empty), `SolidTet4` / `SolidHex8` have no extra optional fields, and
//! `IdCounters.next_solid` defaults to `0`, so every existing v5 document
//! loads unchanged and a model without solids writes the same JSON as before.
//!
//! ## Validation
//!
//! [`Model::validate`] returns structural errors: duplicate ids (including
//! duplicate grounded-spring ids), dangling references (including a load's
//! `case`/`node`/`member`/`shell`/`solid`, a connector's `start`/`end`, a
//! shell's corners/material, a solid's corners/material, and an envelope's
//! sources), identical end nodes,
//! zero-length members, invalid material constants, invalid section
//! geometry/properties, degenerate or warped shell quads, duplicate solid
//! nodes, degenerate or inverted solid elements (a `Tet4` with non-positive
//! volume, an inverted `Hex8`), a solid load with a zero direction,
//! non-finite load
//! magnitudes, a point load positioned outside `[0, 1]`, a connector with
//! non-finite or negative stiffness or with no stiffness at all, a grounded
//! spring with non-positive or non-finite stiffness, a non-zero prescribed
//! support displacement on an unrestrained DOF, a member `ref_vec` that is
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
pub mod rigid_link;
pub mod section;
pub mod shell;
pub mod solid;
pub mod validation;

pub use connector::{Connector, STIFFNESS_COMPONENTS};
pub use element::{ElementKind, EndReleases, Member, RigidEndOffsets};
pub use ids::{
    ConnectorId, ConstructionStageId, LoadCaseId, LoadCombinationId, LoadId, MaterialId, MemberId,
    NodeId, SectionId, ShellId, SolidId, SpringId, StoryId,
};
pub use load::{CombinationKind, EnvelopeSource, LoadCase, LoadCaseKind, LoadCombination};
pub use loads::{
    LoadDirection, LoadProjection, Loads, MemberLoad, MemberLoadKind, NodalLoad, ShellLoad,
    SolidLoad,
};
pub use material::Material;
pub use model::{ConstructionStage, IdCounters, Model};
pub use node::{Dof, Node, NodeSpring, NodeSupport, Story};
pub use persistence::{ModelFile, ModelFileError};
pub use rigid_link::RigidLink;
pub use section::{
    DatabaseSection, ParametricShape, Point2, PolygonSection, Section, SectionProperties,
    SectionShape,
};
pub use shell::{COPLANARITY_TOLERANCE, DEFAULT_SHEAR_CORRECTION, Shell, validate_quad_geometry};
pub use solid::{
    SOLID_VOLUME_TOLERANCE_M3, SolidHex8, SolidTet4, hex8_volume, tet4_signed_volume,
    validate_hex8_geometry, validate_tet4_geometry,
};
pub use validation::{EntityKind, ModelError, Severity, ValidationReport};

/// Current model schema version.
pub const SCHEMA_VERSION: u32 = 5;

/// Member lengths at or below this value (metres) are treated as zero-length
/// by validation.
pub const ZERO_LENGTH_TOLERANCE_M: f64 = 1.0e-9;

#[cfg(test)]
mod tests;
