//! Lossless bridge between the GUI's [`EditModel`] and the UI-agnostic
//! `structural_model::Model` (schema **v5**).
//!
//! The app keeps its engineering truth in [`EditModel`], whose members carry
//! **baked** section scalars `{E, G, A, Iy, Iz, J}` and a mass density.  Schema
//! v5 instead references first-class [`structural_model::Material`] and
//! [`structural_model::Section`] objects and stores the member's local
//! orientation as an exact `ref_vec` (with `beta` as a compatibility
//! fallback).  This module owns both mappings.
//!
//! # Identity rules (1:1 when linked, dedup otherwise)
//!
//! `EditModel` now owns section/material tables and a member may carry
//! `section_id` / `material_id`.  When an id is present the table entry is
//! emitted **1:1** (same id, name and properties), so two members sharing one
//! entry stay shared across save/load.  Members without ids — legacy documents
//! and manual scalar edits — keep the previous fingerprint dedup:
//!
//! | Entity | Fingerprint | Why |
//! |---|---|---|
//! | material | `(E, G, ρ)` — exact `f64` bit patterns | `E`/`G` name the material; `ρ` lives on the **member** in `EditModel` but on the **material** in v5, so it must be part of the identity or deduplication would merge members of different density. |
//! | section | `(A, Iy, Iz, J)` — exact `f64` bit patterns | These are the only section properties `EditModel` stores.  Two members differing only in `J` therefore get two sections. |
//!
//! Dedup tables are pre-seeded with any already-emitted table entries, so a
//! legacy member with the same fingerprint reuses that entry instead of
//! allocating a colliding id.  `E`/`G` are *not* part of the section identity
//! and `A/Iy/Iz/J` are *not* part of the material identity.  Poisson's ratio is
//! not `EditModel` data: it is derived as `E / (2G) − 1` when that lands in
//! `(-1, 0.5)`, otherwise `0.3`.  The material always carries an **explicit**
//! `g`, so the stored `ν` never affects the material's shear modulus.
//!
//! # Record ordering
//!
//! Nodes, members, shells, load cases, combinations, nodal loads, member
//! uniform loads, member point loads and shell pressures keep `EditModel`'s
//! order.  Materials and sections are
//! emitted on first reference.  Load ids are fresh (`1..=n`) because
//! `EditModel` has no load-id field.
//!
//! # Identity preservation
//!
//! Node, member, connector, load-case and load-combination ids are preserved
//! exactly (v5 ids are `u64`, the app's are `u32`; an id above `u32::MAX` is a
//! hard error on the return trip).  The app's id-allocation counters travel in
//! [`structural_model::IdCounters`] through [`Model::next_ids`] /
//! [`Model::set_next_ids`], so deleted ids are not reused after a load — a
//! counter can legitimately exceed `max(id) + 1`.
//!
//! # What cannot be represented (and is reported, never silently dropped)
//!
//! `BridgeReport` lists every field that did not survive the crossing.  After
//! schema v5 gained prescribed support displacements, exact member `ref_vec`s
//! and first-class grounded springs, the only remaining app-only detail is the
//! **shape of the support list**:
//!
//! * a support entry with every DOF free has no v5 record (v5 stores only
//!   restraints/springs per node) and is normalised away;
//! * the list is rebuilt in node order, not the order the entries were first
//!   set.  Neither is engineering data.
//!
//! All engineering support data crosses exactly: restraint flags, non-zero
//! prescribed displacements, and every grounded spring with its own id, DOF,
//! stiffness and (optional) name.  Multiple springs on one DOF are allowed.
//!
//! Two-node elastic links are first-class v5 [`structural_model::Connector`]
//! entities: id, end nodes, six stiffness components and the orientation
//! reference vector all cross exactly.
//!
//! Flat shells are first-class v5 [`structural_model::Shell`] entities: id,
//! corner node order, material reference, thickness and shear correction
//! factor cross exactly, as do their uniform pressure loads (N/m² along the
//! shell's positive normal).  A shell carries no baked scalars in the app, so
//! its material **must** be a model material-table entry: a shell without one
//! is reported as `shell.material` and the save is refused, rather than
//! guessing `E`/`ν`.
//!
//! Fields v5 has but `EditModel` does not are reported on the return trip:
//! stories, truss elements, rigid end offsets, translational releases,
//! trapezoidal / global-direction / projected member loads, thermal
//! expansion, and extra section properties
//! (`Cw`, `Asy`, `Asz`).  A non-database (parametric/polygon) section or a
//! database section without `J` used by a member is an error: the app cannot
//! bake its scalars.
//!
//! # Checklist (every `EditModel` field the app reads)
//!
//! | `EditModel` | schema v5 | status |
//! |---|---|---|
//! | `EditNode { id, x, y, z }` | `Node { id, x, y, z }` | exact |
//! | `EditMember.id` | `Member.id` | exact |
//! | `EditMember.node_i/node_j` | `Member.start/end` | exact |
//! | `EditMember.section` (E, G, A, Iy, Iz, J) | `Material.{e,g}` + `Section` database properties | exact (explicit `g`) |
//! | `EditMember.density` | `Material.rho` (part of material identity) | exact |
//! | `EditMember.releases` | `Member.releases.i` / `.j` | exact (12-DOF: translational + rotational) |
//! | `EditMember.ref_vec` | `Member.ref_vec` (wins) + `Member.beta` | bit-exact |
//! | `supports` (`SupportSpec`) | `Node.support.restrained` + `.prescribed` | bit-exact; free entries/order normalised |
//! | `ground_springs` | `Node.support.springs` (`NodeSpring`) | bit-exact (id, DOF, stiffness); names v5-only |
//! | `springs` (two-node) | `Connector` | exact (ids, nodes, stiffness, `ref_vec`) |
//! | `shells` (id, corner order, material, thickness, shear correction) | `Shell` | exact; the material **must** be a table entry |
//! | `shell_pressures` | `ShellLoad.pressure` | exact (N/m² along the +normal) |
//! | `solid_tet4s` / `solid_hex8s` (id, corner order, material) | `SolidTet4` / `SolidHex8` | exact; shared id space, material **must** be a table entry |
//! | `solid_loads` | `SolidLoad` (normalised direction + total N) | exact |
//! | `load_cases` (id, name, `self_weight` bool) | `LoadCase` + `self_weight: Option<f64>` | exact (`bool` ↔ `Some(1.0)`) |
//! | `combinations` (id, name, kind, terms / envelope sources) | `LoadCombination` (`kind` + `terms` / `envelope_sources`) | exact (case **and** combination sources, in order) |
//! | `nodal_loads` | `NodalLoad.values` | exact |
//! | `member_uniform_loads` | 1–3 `MemberLoadKind::Uniform` (local axes) | exact |
//! | `member_point_loads` | 1–3 `MemberLoadKind::Point` (local axes) | exact; every record keeps its own load ids |
//! | `next_*` counters | `IdCounters` (`next_ids`/`set_next_ids`) | exact; `next_connector` included |
//! | `active_case` | — | view state; first case selected on apply |
//! | `revision` | — | not engineering data; fresh model starts at 0 |
//!
//! # Transduction notes
//!
//! * `beta` is measured from the v5 default axes: local **y** closest to global
//!   `+Z` (global `+X` for a member nearly parallel to `Z`), rotating about
//!   local **x** by the right-hand rule.  Inverting `beta` yields a unit
//!   `ref_vec` perpendicular to the member, which reproduces the same local
//!   triad as the original vector.
//! * A uniform member load with several local components becomes one v5 load
//!   per non-zero component (an all-zero record becomes one zero load so the
//!   record itself survives).
//! * A point load is located by its fraction `xi` and split into one v5 load
//!   per non-zero component at that position.  Every source record gets its
//!   own `LoadId`s, so several records at the same member/case/position stay
//!   distinct loads (they are additive in v5, exactly as they are in the app).
//!   The return trip rebuilds one record per group of loads that share a
//!   member/case/position **and** act along different local axes: a record
//!   never holds two loads for the same axis, so co-located duplicates become
//!   co-located records instead of being summed.  (A single `Point` load
//!   carries one direction, so the axis is what separates records; two
//!   co-located records with disjoint axes are re-grouped into one record,
//!   which is physically identical and never changes a component value.)

use crate::edit_model::{
    CombinationKind as AppCombinationKind, ComboTerm, ConnectorId, EditError, EditGroundSpring,
    EditLoadCase, EditLoadCombination, EditMaterial, EditMember, EditModel, EditNode, EditRigidLink,
    EditSection, EditShell, EditSolidHex8, EditSolidTet4, EditSpring, EnvelopeSourceRef, GRAVITY,
    LoadCaseId, MemberId, MemberPointLoad3D, MemberTemperatureLoad3D, MemberTrapezoidalLoad3D,
    MemberUniformLoad3D, NodalLoadSpec, NodeId, ShellId, SolidId, SupportSpec,
};
use structural_analysis::{
    EnvelopeSource, FrameEnvelope3D, FrameLoadCase3D, FrameLoadCombination3D, FrameMemberLoad,
    FrameModel3D, FrameShellBodyLoad, FrameShellLoad, FrameSolidLoad, SpringStiffness,
};
use structural_model::{EndReleases, RigidEndOffsets};
use structural_model::{
    CombinationKind, Connector, DatabaseSection, Dof as V5Dof, ElementKind, IdCounters, LoadCase,
    LoadCaseKind, LoadCombination, LoadDirection, LoadId, Material, MaterialId, Member, MemberLoad,
    MemberLoadKind, Model, NodalLoad, Node, NodeId as V5NodeId, NodeSpring, NodeSupport, Section,
    SectionId, SectionProperties, SectionShape, Shell, ShellLoad, SolidHex8, SolidLoad, SolidTet4,
    SpringId,
};

/// Tolerance used to decide that a reference vector is parallel to the member
/// axis — the same `sin(angle)` tolerance the analysis crate uses.
const PARALLEL_TOL: f64 = 1e-8;

/// Components smaller than this are snapped to zero when a `ref_vec` is
/// reconstructed from `beta`, so axis-aligned unit vectors round-trip exactly
/// instead of accumulating `6e-17` noise.
const SNAP_TOL: f64 = 1e-12;

// ── Report / errors ────────────────────────────────────────────────────

/// One kind of data that the target representation cannot carry.
#[derive(Debug, Clone, PartialEq)]
pub struct Unrepresented {
    /// Dotted field path, e.g. `"springs"` or `"member.offsets"`.
    pub field: &'static str,
    /// How many occurrences were affected.
    pub count: usize,
    /// Human-readable explanation, including what happened to the data.
    pub detail: String,
}

/// Everything that could not be represented during one crossing.
///
/// The report is a list of [`Unrepresented`] entries (counts + field names);
/// an empty report means the crossing was lossless.  Persistence turns the
/// lines into `Warning` messages in the app's message dock and into
/// [`EditModel::load_warnings`], which the Analysis panel displays.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BridgeReport {
    /// Fields that could not be represented, in discovery order.
    pub unrepresented: Vec<Unrepresented>,
}

impl BridgeReport {
    /// `true` when nothing was lost.
    pub fn is_empty(&self) -> bool {
        self.unrepresented.is_empty()
    }

    /// Record `count` occurrences of `field` that could not be represented.
    /// A zero count records nothing.
    pub fn add(&mut self, field: &'static str, count: usize, detail: impl Into<String>) {
        if count == 0 {
            return;
        }
        self.unrepresented.push(Unrepresented {
            field,
            count,
            detail: detail.into(),
        });
    }

    /// One warning line per entry, ready for the message dock.
    pub fn lines(&self) -> Vec<String> {
        self.unrepresented
            .iter()
            .map(|entry| format!("{} ({}): {}", entry.field, entry.count, entry.detail))
            .collect()
    }
}

/// A hard failure of the return trip: the v5 model cannot be turned into a
/// valid [`EditModel`] at all (as opposed to merely losing optional detail).
#[derive(Debug, Clone, PartialEq)]
pub enum BridgeError {
    /// The v5 model has no load case; `EditModel` requires at least one.
    NoLoadCases,
    /// A v5 id does not fit the app's `u32` id space.
    IdOverflow { entity: &'static str, id: u64 },
    /// A member references a node that does not exist.
    MissingNode {
        member: u64,
        field: &'static str,
        node: u64,
    },
    /// A connector references a node that does not exist.
    MissingConnectorNode {
        connector: u64,
        field: &'static str,
        node: u64,
    },
    /// A member references a material that does not exist.
    MissingMaterial { member: u64, material: u64 },
    /// A member references a section that does not exist.
    MissingSection { member: u64, section: u64 },
    /// A member references a parametric/polygon section whose scalars cannot
    /// be baked into an `EditModel` member.
    UnsupportedSection {
        member: u64,
        section: u64,
        shape: &'static str,
    },
    /// A database section used by a member has no torsion constant `J`.
    MissingTorsionConstant { member: u64, section: u64 },
    /// A member has two coincident end nodes (no local axis).
    ZeroLengthMember { member: u64 },
    /// A section's baked properties cannot form a `FrameSection3D`.
    InvalidSection { member: u64, detail: String },
    /// A combination references a load case that does not exist.
    MissingLoadCase { combination: u64, case: u64 },
}

impl std::fmt::Display for BridgeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoLoadCases => {
                f.write_str("model defines no load case (at least one is required)")
            }
            Self::IdOverflow { entity, id } => {
                write!(f, "{entity} id {id} does not fit the app's 32-bit id space")
            }
            Self::MissingNode {
                member,
                field,
                node,
            } => write!(f, "member {member} references missing {field} node {node}"),
            Self::MissingConnectorNode {
                connector,
                field,
                node,
            } => write!(
                f,
                "connector {connector} references missing {field} node {node}"
            ),
            Self::MissingMaterial { member, material } => {
                write!(f, "member {member} references missing material {material}")
            }
            Self::MissingSection { member, section } => {
                write!(f, "member {member} references missing section {section}")
            }
            Self::UnsupportedSection {
                member,
                section,
                shape,
            } => write!(
                f,
                "member {member} uses section {section}, whose {shape} shape cannot be \
                 converted to baked section properties"
            ),
            Self::MissingTorsionConstant { member, section } => write!(
                f,
                "member {member} uses section {section}, which defines no torsion constant J"
            ),
            Self::ZeroLengthMember { member } => {
                write!(f, "member {member} has coincident end nodes")
            }
            Self::InvalidSection { member, detail } => {
                write!(
                    f,
                    "member {member} has invalid section properties: {detail}"
                )
            }
            Self::MissingLoadCase { combination, case } => write!(
                f,
                "load combination {combination} references missing load case {case}"
            ),
        }
    }
}

impl std::error::Error for BridgeError {}

type MaterialKey = (u64, u64, u64);
type SectionKey = (u64, u64, u64, u64);
type Vec3 = [f64; 3];

// ── Forward: EditModel → v5 ────────────────────────────────────────────

/// Convert the app's editable model into a schema-v5 model.
///
/// Materials and sections are deduplicated by fingerprint (see the module
/// docs), members reference them by id, and every field listed in the module
/// checklist is mapped.  Data the v5 model cannot carry is listed in the
/// returned [`BridgeReport`]; nothing is dropped silently.
pub fn to_model(edit: &EditModel) -> (Model, BridgeReport) {
    let mut model = Model::new();
    let mut report = BridgeReport::default();

    // ── Nodes ──────────────────────────────────────────────────────────
    for node in edit.nodes() {
        let v5 = Node::new(V5NodeId::new(node.id.0 as u64), node.x, node.y, node.z);
        if model.insert_node(v5).is_err() {
            report.add("node.id", 1, format!("duplicate node id {}", node.id.0));
        }
    }

    // ── Supports and grounded springs ─────────────────────────────────
    let mut node_supports: Vec<(u32, NodeSupport)> = Vec::new();
    let mut free_supports = 0usize;
    for (node, spec) in edit.supports() {
        let mut support = NodeSupport::free();
        let mut any = false;
        for (index, value) in spec.dofs().iter().enumerate() {
            if let Some(value) = value {
                support.restrained[index] = true;
                support.prescribed[index] = *value;
                any = true;
            }
        }
        if !any {
            free_supports += 1;
        }
        match node_supports.iter_mut().find(|(id, _)| *id == node.0) {
            Some((_, existing)) => *existing = support,
            None => node_supports.push((node.0, support)),
        }
    }
    let mut seen_spring_ids: Vec<u32> = Vec::new();
    let mut duplicate_spring_ids = 0usize;
    let mut invalid_dofs = 0usize;
    for spring in edit.ground_springs() {
        // The app allocates ground-spring ids from its shared connector
        // counter, so ids are unique.  A corrupt document could repeat one;
        // report it rather than emit a duplicate v5 spring.
        if seen_spring_ids.contains(&spring.id.0) {
            duplicate_spring_ids += 1;
            continue;
        }
        let Some(dof) = spring_dof(spring.dof) else {
            invalid_dofs += 1;
            continue;
        };
        seen_spring_ids.push(spring.id.0);
        let support = match node_supports
            .iter_mut()
            .find(|(id, _)| *id == spring.node.0)
        {
            Some((_, support)) => support,
            None => {
                node_supports.push((spring.node.0, NodeSupport::free()));
                let last = node_supports.len() - 1;
                &mut node_supports[last].1
            }
        };
        support.springs.push(NodeSpring {
            id: SpringId::new(spring.id.0 as u64),
            dof,
            stiffness: spring.stiffness,
            name: None,
        });
    }
    for (node, support) in node_supports {
        if !model.edit_node(V5NodeId::new(node as u64), |n| n.support = support) {
            report.add(
                "support.node",
                1,
                format!("support for missing node {node}"),
            );
        }
    }
    report.add(
        "support.free",
        free_supports,
        "an explicitly-free support entry has no v5 record; v5 stores only restrained/spring \
         data per node, so a free entry is normalised away (nothing engineering is lost)",
    );
    report.add(
        "ground_spring.id",
        duplicate_spring_ids,
        "a grounded spring repeats an id already used on another spring; the duplicate was \
         not carried into v5",
    );
    report.add(
        "ground_spring.dof",
        invalid_dofs,
        "a grounded spring has a DOF outside 0..=5 and was not carried into v5",
    );

    // ── Two-node connectors ───────────────────────────────────────────
    for spring in edit.springs() {
        let v5 = Connector::new(
            structural_model::ConnectorId::new(spring.id.0 as u64),
            V5NodeId::new(spring.node_i.0 as u64),
            V5NodeId::new(spring.node_j.0 as u64),
            spring.stiffness.diagonal(),
        )
        .with_ref_vec(spring.ref_vec);
        if let Err(error) = model.insert_connector(v5) {
            report.add(
                "springs.id",
                1,
                format!("connector {}: {error}", spring.id.0),
            );
        }
    }

    // ── Rigid links ───────────────────────────────────────────────────
    for rl in edit.rigid_links() {
        let v5 = structural_model::RigidLink::new(
            structural_model::ConnectorId::new(rl.id.0 as u64),
            V5NodeId::new(rl.master.0 as u64),
            V5NodeId::new(rl.slave.0 as u64),
        );
        if let Err(error) = model.insert_rigid_link(v5) {
            report.add(
                "rigid_links.id",
                1,
                format!("rigid link {}: {error}", rl.id.0),
            );
        }
    }

    // ── Materials / sections / members ────────────────────────────────
    //
    // Model-owned tables are emitted **1:1 first**, preserving their ids,
    // names and sharing.  The fingerprint maps below are then pre-seeded with
    // those entries so a legacy member (no ids) still deduplicates against
    // them (and never allocates a colliding id).
    let mut materials: Vec<(MaterialKey, MaterialId)> = Vec::new();
    let mut sections: Vec<(SectionKey, SectionId)> = Vec::new();

    for table_material in edit.materials() {
        if model.material(table_material.id).is_some() {
            report.add(
                "material.id",
                1,
                format!("duplicate material id {}", table_material.id.0),
            );
            continue;
        }
        let material = Material::new(
            table_material.id,
            table_material.name.clone(),
            table_material.e,
            poisson_from(table_material.e, table_material.g),
            table_material.rho,
        )
        .with_shear_modulus(table_material.g)
        .with_thermal_expansion(table_material.alpha);
        if let Err(error) = model.insert_material(material) {
            report.add(
                "material.id",
                1,
                format!("material {}: {error}", table_material.id.0),
            );
            continue;
        }
        materials.push((
            (
                table_material.e.to_bits(),
                table_material.g.to_bits(),
                table_material.rho.to_bits(),
            ),
            table_material.id,
        ));
    }

    for table_section in edit.sections() {
        if model.section(table_section.id).is_some() {
            report.add(
                "section.id",
                1,
                format!("duplicate section id {}", table_section.id.0),
            );
            continue;
        }
        let properties =
            SectionProperties::new(table_section.area, table_section.iy, table_section.iz)
                .with_torsion_constant(table_section.j);
        let section = Section::new(
            table_section.id,
            table_section.name.clone(),
            SectionShape::Database(DatabaseSection::new(
                "bridge",
                table_section.name.clone(),
                properties,
            )),
        );
        if let Err(error) = model.insert_section(section) {
            report.add(
                "section.id",
                1,
                format!("section {}: {error}", table_section.id.0),
            );
            continue;
        }
        sections.push((
            (
                table_section.area.to_bits(),
                table_section.iy.to_bits(),
                table_section.iz.to_bits(),
                table_section.j.to_bits(),
            ),
            table_section.id,
        ));
    }

    let coords: Vec<(u32, f64, f64, f64)> = edit
        .nodes()
        .iter()
        .map(|node| (node.id.0, node.x, node.y, node.z))
        .collect();

    for member in edit.members() {
        let Some(&(_, xi, yi, zi)) = coords.iter().find(|(id, _, _, _)| *id == member.node_i.0)
        else {
            report.add(
                "member.node",
                1,
                format!(
                    "member {} references missing node {}",
                    member.id.0, member.node_i.0
                ),
            );
            continue;
        };
        let Some(&(_, xj, yj, zj)) = coords.iter().find(|(id, _, _, _)| *id == member.node_j.0)
        else {
            report.add(
                "member.node",
                1,
                format!(
                    "member {} references missing node {}",
                    member.id.0, member.node_j.0
                ),
            );
            continue;
        };

        let material = match member.material_id {
            Some(id) if model.material(id).is_some() => id,
            Some(id) => {
                report.add(
                    "member.material_id",
                    1,
                    format!(
                        "member {} references missing material {}; its baked scalars were used",
                        member.id.0, id.0
                    ),
                );
                intern_material(
                    &mut model,
                    &mut materials,
                    member.section.E(),
                    member.section.G(),
                    member.density,
                )
            }
            None => intern_material(
                &mut model,
                &mut materials,
                member.section.E(),
                member.section.G(),
                member.density,
            ),
        };
        let section = match member.section_id {
            Some(id) if model.section(id).is_some() => id,
            Some(id) => {
                report.add(
                    "member.section_id",
                    1,
                    format!(
                        "member {} references missing section {}; its baked scalars were used",
                        member.id.0, id.0
                    ),
                );
                intern_section(
                    &mut model,
                    &mut sections,
                    member.section.area(),
                    member.section.iy(),
                    member.section.iz(),
                    member.section.j(),
                )
            }
            None => intern_section(
                &mut model,
                &mut sections,
                member.section.area(),
                member.section.iy(),
                member.section.iz(),
                member.section.j(),
            ),
        };

        let axis = unit_axis([xj - xi, yj - yi, zj - zi]);
        // `ref_vec` is the exact orientation reference and wins over `beta`;
        // beta is still filled in for consumers that only understand the
        // angle.  Invalid vectors (non-finite, zero, parallel) are rejected by
        // `Model::validate`, not silently canonicalised.
        let beta = axis
            .and_then(|axis| beta_from_ref(axis, member.ref_vec))
            .unwrap_or(0.0);

        let mut v5 = Member::new(
            structural_model::MemberId::new(member.id.0 as u64),
            V5NodeId::new(member.node_i.0 as u64),
            V5NodeId::new(member.node_j.0 as u64),
            section,
            material,
        );
        v5.beta = beta;
        v5.ref_vec = Some(member.ref_vec);
        if member.releases.iter().any(|flag| *flag) {
            let i = [
                member.releases[0],
                member.releases[1],
                member.releases[2],
                member.releases[3],
                member.releases[4],
                member.releases[5],
            ];
            let j = [
                member.releases[6],
                member.releases[7],
                member.releases[8],
                member.releases[9],
                member.releases[10],
                member.releases[11],
            ];
            v5.releases = Some(EndReleases { i, j });
        }
        if member.offsets.iter().any(|&v| v != 0.0) {
            v5.offsets = Some(RigidEndOffsets {
                i: [member.offsets[0], member.offsets[1], member.offsets[2]],
                j: [member.offsets[3], member.offsets[4], member.offsets[5]],
            });
        }
        if let Some(sec_j) = member.section_j {
            v5.section_j = Some(intern_section(
                &mut model,
                &mut sections,
                sec_j.area(),
                sec_j.iy(),
                sec_j.iz(),
                sec_j.j(),
            ));
        }
        if let Err(error) = model.insert_member(v5) {
            report.add("member.id", 1, format!("member {}: {error}", member.id.0));
        }
    }

    // ── Shells ────────────────────────────────────────────────────────
    //
    // A shell's material must be a **table entry**: the app keeps no baked
    // shell scalars (unlike a member's `FrameSection3D`), so there is nothing
    // to fall back on. Refusing (and reporting) is better than guessing `E`/`ν`.
    let mut written_shells: Vec<u32> = Vec::new();
    for shell in edit.shells() {
        let Some(material) = shell.material_id else {
            report.add(
                "shell.material",
                1,
                format!(
                    "shell SH{} has no material table entry and was not written; \
                     assign a material before saving",
                    shell.id.0
                ),
            );
            continue;
        };
        if model.material(material).is_none() {
            report.add(
                "shell.material",
                1,
                format!(
                    "shell SH{} references missing material Mat{} and was not written",
                    shell.id.0, material.0
                ),
            );
            continue;
        }
        let v5 = Shell::new(
            structural_model::ShellId::new(shell.id.0 as u64),
            shell.nodes.map(|node| V5NodeId::new(node.0 as u64)),
            material,
            shell.thickness,
        )
        .with_shear_correction(shell.shear_correction);
        if let Err(error) = model.insert_shell(v5) {
            report.add("shell.id", 1, format!("shell {}: {error}", shell.id.0));
            continue;
        }
        written_shells.push(shell.id.0);
    }

    // ── Solids ────────────────────────────────────────────────────────
    //
    // Like a shell, a solid's material must be a table entry: the analysis
    // resolves `E` / `ν` from it, so refusing to write is better than guessing.
    let mut written_solids: Vec<u32> = Vec::new();
    for solid in edit.solid_tet4s() {
        let Some(material) = solid.material_id else {
            report.add(
                "solid.material",
                1,
                format!(
                    "solid So{} has no material table entry and was not written; \
                     assign a material before saving",
                    solid.id.0
                ),
            );
            continue;
        };
        if model.material(material).is_none() {
            report.add(
                "solid.material",
                1,
                format!(
                    "solid So{} references missing material Mat{} and was not written",
                    solid.id.0, material.0
                ),
            );
            continue;
        }
        let v5 = SolidTet4::new(
            structural_model::SolidId::new(solid.id.0 as u64),
            solid.nodes.map(|node| V5NodeId::new(node.0 as u64)),
            material,
        );
        if let Err(error) = model.insert_solid_tet4(v5) {
            report.add("solid.id", 1, format!("solid {}: {error}", solid.id.0));
            continue;
        }
        written_solids.push(solid.id.0);
    }
    for solid in edit.solid_hex8s() {
        let Some(material) = solid.material_id else {
            report.add(
                "solid.material",
                1,
                format!(
                    "solid So{} has no material table entry and was not written; \
                     assign a material before saving",
                    solid.id.0
                ),
            );
            continue;
        };
        if model.material(material).is_none() {
            report.add(
                "solid.material",
                1,
                format!(
                    "solid So{} references missing material Mat{} and was not written",
                    solid.id.0, material.0
                ),
            );
            continue;
        }
        let v5 = SolidHex8::new(
            structural_model::SolidId::new(solid.id.0 as u64),
            solid.nodes.map(|node| V5NodeId::new(node.0 as u64)),
            material,
        );
        if let Err(error) = model.insert_solid_hex8(v5) {
            report.add("solid.id", 1, format!("solid {}: {error}", solid.id.0));
            continue;
        }
        written_solids.push(solid.id.0);
    }

    // ── Load cases and combinations ───────────────────────────────────
    for case in edit.load_cases() {
        let v5 = LoadCase::new(
            structural_model::LoadCaseId::new(case.id.0 as u64),
            case.name.clone(),
            load_case_kind(&case.name),
        );
        let v5 = if case.self_weight {
            v5.with_self_weight(1.0)
        } else {
            v5
        };
        if let Err(error) = model.insert_load_case(v5) {
            report.add(
                "load_case.id",
                1,
                format!("load case {}: {error}", case.id.0),
            );
        }
    }

    for combination in edit.combinations() {
        let (kind, terms, envelope_sources) = match combination.kind {
            AppCombinationKind::Linear => (
                CombinationKind::Linear,
                combination
                    .terms
                    .iter()
                    .map(|term| {
                        (
                            structural_model::LoadCaseId::new(term.case.0 as u64),
                            term.factor,
                        )
                    })
                    .collect(),
                Vec::new(),
            ),
            // An envelope is unweighted and carries its ordered sources
            // (cases **and** linear combinations) 1:1 in v5's own
            // `envelope_sources` list; `terms` stays empty.
            AppCombinationKind::Envelope => (
                CombinationKind::Envelope,
                Vec::new(),
                combination
                    .envelope_sources
                    .iter()
                    .map(|source| match *source {
                        EnvelopeSourceRef::Case(case) => structural_model::EnvelopeSource::Case(
                            structural_model::LoadCaseId::new(case.0 as u64),
                        ),
                        EnvelopeSourceRef::Combination(other) => {
                            structural_model::EnvelopeSource::Combination(
                                structural_model::LoadCombinationId::new(other.0 as u64),
                            )
                        }
                    })
                    .collect(),
            ),
        };
        let v5 = LoadCombination::new(
            structural_model::LoadCombinationId::new(combination.id.0 as u64),
            combination.name.clone(),
            kind,
            terms,
        )
        .with_envelope_sources(envelope_sources);
        if let Err(error) = model.insert_combination(v5) {
            report.add(
                "combination.id",
                1,
                format!("combination {}: {error}", combination.id.0),
            );
        }
    }

    // ── Loads ─────────────────────────────────────────────────────────
    let mut next_load = 1u64;
    for (node, load, case) in edit.nodal_loads_all() {
        let v5 = NodalLoad::new(
            LoadId::new(next_load),
            V5NodeId::new(node.0 as u64),
            structural_model::LoadCaseId::new(case.0 as u64),
            load.as_array(),
        );
        if model.insert_nodal_load(v5).is_err() {
            report.add("nodal_load", 1, format!("nodal load on node {}", node.0));
        }
        next_load += 1;
    }

    for (member, load, case) in edit.member_uniform_loads_all() {
        let components = [
            (load.qx, LoadDirection::LocalX),
            (load.qy, LoadDirection::LocalY),
            (load.qz, LoadDirection::LocalZ),
        ];
        let mut emitted = 0usize;
        for (intensity, direction) in components {
            if intensity == 0.0 && !(emitted == 0 && load.is_zero()) {
                continue;
            }
            push_member_load(
                &mut model,
                &mut report,
                &mut next_load,
                member,
                case,
                MemberLoadKind::uniform(intensity, direction),
            );
            emitted += 1;
        }
    }

    for (member, load, case) in edit.member_point_loads_all() {
        let components = [
            (load.fx, LoadDirection::LocalX),
            (load.fy, LoadDirection::LocalY),
            (load.fz, LoadDirection::LocalZ),
        ];
        let mut emitted = 0usize;
        for (intensity, direction) in components {
            if intensity == 0.0 && !(emitted == 0 && load.is_zero()) {
                continue;
            }
            push_member_load(
                &mut model,
                &mut report,
                &mut next_load,
                member,
                case,
                MemberLoadKind::point(intensity, load.xi, direction),
            );
            emitted += 1;
        }
    }

    for (member, load, case) in edit.member_temperature_loads_all() {
        push_member_load(
            &mut model,
            &mut report,
            &mut next_load,
            member,
            case,
            MemberLoadKind::Temperature {
                delta_t: load.delta_t,
                grad_y: load.grad_y,
                grad_z: load.grad_z,
            },
        );
    }

    for (member, load, case) in edit.member_trapezoidal_loads_all() {
        if load.qy_i != 0.0 || load.qy_j != 0.0 {
            push_member_load(
                &mut model,
                &mut report,
                &mut next_load,
                member,
                case,
                MemberLoadKind::Trapezoid {
                    start: load.qy_i,
                    end: load.qy_j,
                    direction: LoadDirection::LocalY,
                    projection: None,
                },
            );
        }
        if load.qz_i != 0.0 || load.qz_j != 0.0 {
            push_member_load(
                &mut model,
                &mut report,
                &mut next_load,
                member,
                case,
                MemberLoadKind::Trapezoid {
                    start: load.qz_i,
                    end: load.qz_j,
                    direction: LoadDirection::LocalZ,
                    projection: None,
                },
            );
        }
    }

    // ── Shell pressures ───────────────────────────────────────────────
    // Uniform pressure (N/m²) along the shell's positive normal. Only shells
    // that were actually written get their loads, so a skipped shell cannot
    // leave a dangling load behind.
    for (shell, pressure, case) in edit.shell_pressures_all() {
        if !written_shells.contains(&shell.0) {
            continue;
        }
        let v5 = ShellLoad::new(
            LoadId::new(next_load),
            structural_model::ShellId::new(shell.0 as u64),
            structural_model::LoadCaseId::new(case.0 as u64),
            *pressure,
        );
        if model.insert_shell_load(v5).is_err() {
            report.add("shell_load", 1, format!("pressure on shell {}", shell.0));
        }
        next_load += 1;
    }

    // ── Solid body loads ──────────────────────────────────────────────
    // A body load on a solid that was not written cannot be represented, so it
    // is skipped with its element (mirrors shell pressures).
    for (solid, direction, magnitude, case) in edit.solid_loads_all() {
        if !written_solids.contains(&solid.0) {
            continue;
        }
        let v5 = SolidLoad::new(
            LoadId::new(next_load),
            structural_model::SolidId::new(solid.0 as u64),
            structural_model::LoadCaseId::new(case.0 as u64),
            *direction,
            *magnitude,
        );
        if model.insert_solid_load(v5).is_err() {
            report.add("solid_load", 1, format!("body load on solid {}", solid.0));
        }
        next_load += 1;
    }

    // ── App-only counters ─────────────────────────────────────────────
    // Counters are bookkeeping: they round-trip through the v5 model without
    // being engineering entities (and without bumping the v5 revision).
    let mut counters = IdCounters::default();
    counters.next_node = u64::from(edit.next_node_id());
    counters.next_member = u64::from(edit.next_member_id());
    counters.next_connector = u64::from(edit.next_connector_id());
    counters.next_rigid_link = u64::from(edit.next_rigid_link_id());
    counters.next_shell = u64::from(edit.next_shell_id());
    counters.next_solid = u64::from(edit.next_solid_id());
    // Section/material ids are `u64` in both representations.  The app's
    // counters may already be ahead of `max(id) + 1` (retired ids), and the
    // dedup path may have allocated above them, so take the largest floor.
    counters.next_section = edit.next_section_id().max(
        model
            .sections()
            .iter()
            .map(|section| section.id.0.saturating_add(1))
            .max()
            .unwrap_or(1),
    );
    counters.next_material = edit.next_material_id().max(
        model
            .materials()
            .iter()
            .map(|material| material.id.0.saturating_add(1))
            .max()
            .unwrap_or(1),
    );
    // The app shares one counter between its two-node links and grounded
    // springs; mirror it into the v5 spring counter so a spring added on the
    // v5 side also never reuses a retired id.
    counters.next_spring = u64::from(edit.next_connector_id());
    counters.next_load_case = u64::from(edit.next_load_case_id());
    counters.next_load_combination = u64::from(edit.next_combination_id());
    counters.next_construction_stage = edit.construction_stages().len() as u64;

    // Construction stages.
    let stages: Vec<structural_model::ConstructionStage> = edit
        .construction_stages()
        .iter()
        .map(|s| structural_model::ConstructionStage {
            id: structural_model::ConstructionStageId::new(s.id.0 as u64),
            name: s.name.clone(),
            active_members: s
                .active_members
                .iter()
                .map(|m| structural_model::MemberId::new(m.0 as u64))
                .collect(),
            load_cases: s
                .load_cases
                .iter()
                .map(|c| structural_model::LoadCaseId::new(c.0 as u64))
                .collect(),
        })
        .collect();
    model.set_construction_stages(stages);

    model.set_next_ids(counters);

    (model, report)
}

/// Poisson's ratio the bridge stores for an explicit `(E, G)` pair.
///
/// The app keeps `E`/`G` (not `ν`); `E = 2G(1+ν)` is inverted when the result
/// is physically admissible, otherwise the usual steel default `0.3` is kept.
/// The material always carries an explicit `g`, so `ν` never changes `G`.
///
/// This is [`crate::edit_model::poisson_from`] — the same rule the analysis
/// path uses to build a shell's `ShellMaterial`, so a shell has identical
/// properties before and after a save/load.
fn poisson_from(e: f64, g: f64) -> f64 {
    crate::edit_model::poisson_from(e, g)
}

fn intern_material(
    model: &mut Model,
    table: &mut Vec<(MaterialKey, MaterialId)>,
    e: f64,
    g: f64,
    rho: f64,
) -> MaterialId {
    let key = (e.to_bits(), g.to_bits(), rho.to_bits());
    if let Some((_, id)) = table.iter().find(|(existing, _)| *existing == key) {
        return *id;
    }
    // Never collide with a table entry or an earlier dedup id.
    let id = MaterialId::new(
        table
            .iter()
            .map(|(_, id)| id.0.saturating_add(1))
            .max()
            .unwrap_or(1),
    );
    let name = format!(
        "Mat{} (E={e:.3e}, G={g:.3e}, rho={rho:.1})",
        table.len() + 1
    );
    let material = Material::new(id, name, e, poisson_from(e, g), rho).with_shear_modulus(g);
    let _ = model.insert_material(material);
    table.push((key, id));
    id
}

fn intern_section(
    model: &mut Model,
    table: &mut Vec<(SectionKey, SectionId)>,
    area: f64,
    iy: f64,
    iz: f64,
    j: f64,
) -> SectionId {
    let key = (area.to_bits(), iy.to_bits(), iz.to_bits(), j.to_bits());
    if let Some((_, id)) = table.iter().find(|(existing, _)| *existing == key) {
        return *id;
    }
    let id = SectionId::new(
        table
            .iter()
            .map(|(_, id)| id.0.saturating_add(1))
            .max()
            .unwrap_or(1),
    );
    let name = format!(
        "Sec{} (A={area:.3e}, Iy={iy:.3e}, Iz={iz:.3e}, J={j:.3e})",
        table.len() + 1
    );
    let properties = SectionProperties::new(area, iy, iz).with_torsion_constant(j);
    let section = Section::new(
        id,
        name.clone(),
        SectionShape::Database(DatabaseSection::new("bridge", name, properties)),
    );
    let _ = model.insert_section(section);
    table.push((key, id));
    id
}

fn push_member_load(
    model: &mut Model,
    report: &mut BridgeReport,
    next_load: &mut u64,
    member: &MemberId,
    case: &LoadCaseId,
    kind: MemberLoadKind,
) {
    let v5 = MemberLoad::new(
        LoadId::new(*next_load),
        structural_model::MemberId::new(member.0 as u64),
        structural_model::LoadCaseId::new(case.0 as u64),
        kind,
    );
    if model.insert_member_load(v5).is_err() {
        report.add(
            "member_load",
            1,
            format!("member load on member {}", member.0),
        );
    }
    *next_load += 1;
}

/// A load-case kind inferred from the case name.
///
/// `EditModel` has no case-kind field, so this is descriptive metadata only;
/// the return trip does not read it.
pub fn load_case_kind(name: &str) -> LoadCaseKind {
    match name.trim().to_ascii_uppercase().as_str() {
        "DL" | "D" | "DEAD" => LoadCaseKind::Dead,
        "LL" | "L" | "LIVE" => LoadCaseKind::Live,
        "WL" | "WX" | "WY" | "WIND" => LoadCaseKind::Wind,
        "EL" | "EQ" | "EX" | "EY" | "SEISMIC" => LoadCaseKind::Seismic,
        "SL" | "SNOW" => LoadCaseKind::Snow,
        "TL" | "T" | "TEMP" | "TEMPERATURE" => LoadCaseKind::Temperature,
        _ => LoadCaseKind::Other,
    }
}

// ── Return: v5 → EditModel ─────────────────────────────────────────────

/// Rebuild an [`EditModel`] from a schema-v5 model, resolving section and
/// material references back into the baked scalars.
///
/// Node, member, load-case, combination and grounded-spring ids are restored
/// exactly; id-allocation counters come from the v5 [`IdCounters`].  The active
/// load case is the first case (the app's active case is view state and is not
/// part of v5).
///
/// Data that only v5 has is reported, not silently dropped.  A member whose
/// section cannot be baked (parametric/polygon, or a database section without
/// `J`) is a hard [`BridgeError`].
pub fn apply_to_edit(edit: &mut EditModel, model: &Model) -> Result<BridgeReport, BridgeError> {
    let mut report = BridgeReport::default();

    // ── Stories ───────────────────────────────────────────────────────
    let counters = *model.next_ids();
    report.add(
        "stories",
        model.stories().len(),
        "the app has no story entity; stories are not represented",
    );

    // ── Materials and sections ────────────────────────────────────────
    let material_table: Vec<EditMaterial> = model
        .materials()
        .iter()
        .map(|material| EditMaterial {
            id: material.id,
            name: material.name.clone(),
            e: material.e,
            g: material.shear_modulus(),
            rho: material.rho,
            alpha: material.thermal_expansion,
        })
        .collect();

    let used_sections: Vec<SectionId> = model.members().iter().map(|m| m.section).collect();
    let mut baked: Vec<(SectionId, (f64, f64, f64, f64))> = Vec::new();
    let mut section_table: Vec<EditSection> = Vec::new();
    let mut extra_section_properties = 0usize;
    let mut unused_shapes = 0usize;
    for section in model.sections() {
        match &section.shape {
            SectionShape::Database(database) => {
                let props = database.properties;
                match props.j {
                    Some(j) => {
                        baked.push((section.id, (props.area, props.iy, props.iz, j)));
                        section_table.push(EditSection {
                            id: section.id,
                            name: section.name.clone(),
                            area: props.area,
                            iy: props.iy,
                            iz: props.iz,
                            j,
                        });
                    }
                    None => {
                        if used_sections.contains(&section.id) {
                            let member = model
                                .members()
                                .iter()
                                .find(|m| m.section == section.id)
                                .map(|m| m.id.0)
                                .unwrap_or(0);
                            return Err(BridgeError::MissingTorsionConstant {
                                member,
                                section: section.id.0,
                            });
                        }
                    }
                }
                if props.cw.is_some() || props.asy.is_some() || props.asz.is_some() {
                    extra_section_properties += 1;
                }
            }
            other => {
                if used_sections.contains(&section.id) {
                    let member = model
                        .members()
                        .iter()
                        .find(|m| m.section == section.id)
                        .map(|m| m.id.0)
                        .unwrap_or(0);
                    return Err(BridgeError::UnsupportedSection {
                        member,
                        section: section.id.0,
                        shape: match other {
                            SectionShape::Parametric(_) => "parametric",
                            SectionShape::Polygon(_) => "polygon",
                            SectionShape::Database(_) => unreachable!(),
                        },
                    });
                }
                unused_shapes += 1;
            }
        }
    }
    report.add(
        "section.properties",
        extra_section_properties,
        "Cw/Asy/Asz are not part of an EditModel section",
    );
    report.add(
        "section.shape",
        unused_shapes,
        "unused non-database sections have no EditModel equivalent",
    );

    let lookup_baked = |id: SectionId| -> Option<(f64, f64, f64, f64)> {
        baked
            .iter()
            .find(|(section, _)| *section == id)
            .map(|(_, key)| *key)
    };
    let lookup_material = |id: MaterialId| -> Option<(f64, f64, f64)> {
        material_table
            .iter()
            .find(|material| material.id == id)
            .map(|material| (material.e, material.g, material.rho))
    };

    // ── Nodes ─────────────────────────────────────────────────────────
    let mut nodes = Vec::with_capacity(model.nodes().len());
    for node in model.nodes() {
        nodes.push(EditNode {
            id: NodeId(to_u32(node.id.0, "node")?),
            x: node.x,
            y: node.y,
            z: node.z,
        });
    }

    // ── Supports, grounded springs and two-node connectors ────────────
    let mut supports: Vec<(NodeId, SupportSpec)> = Vec::new();
    let mut ground_springs: Vec<EditGroundSpring> = Vec::new();

    let mut springs = Vec::with_capacity(model.connectors().len());
    for connector in model.connectors() {
        let id = to_u32(connector.id.0, "connector")?;
        if model.node(connector.start).is_none() {
            return Err(BridgeError::MissingConnectorNode {
                connector: connector.id.0,
                field: "start",
                node: connector.start.0,
            });
        }
        if model.node(connector.end).is_none() {
            return Err(BridgeError::MissingConnectorNode {
                connector: connector.id.0,
                field: "end",
                node: connector.end.0,
            });
        }
        springs.push(EditSpring {
            id: ConnectorId(id),
            node_i: NodeId(to_u32(connector.start.0, "node")?),
            node_j: NodeId(to_u32(connector.end.0, "node")?),
            stiffness: SpringStiffness {
                axial: connector.stiffness[0],
                shear_y: connector.stiffness[1],
                shear_z: connector.stiffness[2],
                torsion: connector.stiffness[3],
                bending_y: connector.stiffness[4],
                bending_z: connector.stiffness[5],
            },
            ref_vec: connector.ref_vec,
        });
    }

    let mut rigid_links = Vec::with_capacity(model.rigid_links().len());
    for rl in model.rigid_links() {
        let id = to_u32(rl.id.0, "rigid_link")?;
        if model.node(rl.master).is_none() {
            return Err(BridgeError::MissingConnectorNode {
                connector: rl.id.0,
                field: "master",
                node: rl.master.0,
            });
        }
        if model.node(rl.slave).is_none() {
            return Err(BridgeError::MissingConnectorNode {
                connector: rl.id.0,
                field: "slave",
                node: rl.slave.0,
            });
        }
        rigid_links.push(EditRigidLink {
            id: ConnectorId(id),
            master: NodeId(to_u32(rl.master.0, "node")?),
            slave: NodeId(to_u32(rl.slave.0, "node")?),
        });
    }

    // Supports keep their prescribed values and ground springs keep their
    // exact ids and DOFs.  v5 has no global ordering for either, so the app
    // list is rebuilt in node order (per-node spring order is preserved).
    let mut spring_names = 0usize;
    for node in model.nodes() {
        let id = NodeId(to_u32(node.id.0, "node")?);
        let support = &node.support;
        if support.restrained.iter().any(|flag| *flag) {
            let dofs = std::array::from_fn(|index| {
                if support.restrained[index] {
                    Some(support.prescribed[index])
                } else {
                    None
                }
            });
            supports.push((id, SupportSpec::custom(dofs)));
        }
        for spring in &support.springs {
            if spring.name.is_some() {
                spring_names += 1;
            }
            ground_springs.push(EditGroundSpring {
                id: ConnectorId(to_u32(spring.id.0, "spring")?),
                node: id,
                dof: spring.dof.index(),
                stiffness: spring.stiffness,
            });
        }
    }
    report.add(
        "ground_spring.name",
        spring_names,
        "the app's grounded springs carry no name; v5 spring names are dropped",
    );

    // ── Members ───────────────────────────────────────────────────────
    let mut members = Vec::with_capacity(model.members().len());
    let mut trusses = 0usize;
    for member in model.members() {
        let start = model.node(member.start).ok_or(BridgeError::MissingNode {
            member: member.id.0,
            field: "start",
            node: member.start.0,
        })?;
        let end = model.node(member.end).ok_or(BridgeError::MissingNode {
            member: member.id.0,
            field: "end",
            node: member.end.0,
        })?;
        let (e, g, rho) = lookup_material(member.material).ok_or(BridgeError::MissingMaterial {
            member: member.id.0,
            material: member.material.0,
        })?;
        let (area, iy, iz, j) =
            lookup_baked(member.section).ok_or(BridgeError::MissingSection {
                member: member.id.0,
                section: member.section.0,
            })?;
        let section =
            structural_analysis::FrameSection3D::new(e, g, area, iy, iz, j).map_err(|error| {
                BridgeError::InvalidSection {
                    member: member.id.0,
                    detail: format!("{error:?}"),
                }
            })?;

        let axis = unit_axis([end.x - start.x, end.y - start.y, end.z - start.z]).ok_or(
            BridgeError::ZeroLengthMember {
                member: member.id.0,
            },
        )?;
        // Exact ref_vec wins; beta is the fallback for documents that only
        // store an angle.
        let ref_vec = match member.ref_vec {
            Some(ref_vec) => ref_vec,
            None => ref_from_beta(axis, member.beta).ok_or(BridgeError::ZeroLengthMember {
                member: member.id.0,
            })?,
        };

        let mut releases = [false; 12];
        if let Some(released) = member.releases {
            releases[0] = released.i[0];
            releases[1] = released.i[1];
            releases[2] = released.i[2];
            releases[3] = released.i[3];
            releases[4] = released.i[4];
            releases[5] = released.i[5];
            releases[6] = released.j[0];
            releases[7] = released.j[1];
            releases[8] = released.j[2];
            releases[9] = released.j[3];
            releases[10] = released.j[4];
            releases[11] = released.j[5];
        }
        let mut offsets = [0.0; 6];
        if let Some(off) = member.offsets {
            offsets[0] = off.i[0];
            offsets[1] = off.i[1];
            offsets[2] = off.i[2];
            offsets[3] = off.j[0];
            offsets[4] = off.j[1];
            offsets[5] = off.j[2];
        }
        if member.kind == ElementKind::Truss {
            trusses += 1;
        }

        let section_j = if let Some(sj_id) = member.section_j {
            let (area, iy, iz, j) =
                lookup_baked(sj_id).ok_or(BridgeError::MissingSection {
                    member: member.id.0,
                    section: sj_id.0,
                })?;
            Some(
                structural_analysis::FrameSection3D::new(e, g, area, iy, iz, j).map_err(|error| {
                    BridgeError::InvalidSection {
                        member: member.id.0,
                        detail: format!("{error:?}"),
                    }
                })?,
            )
        } else {
            None
        };

        members.push(EditMember {
            id: MemberId(to_u32(member.id.0, "member")?),
            node_i: NodeId(to_u32(member.start.0, "node")?),
            node_j: NodeId(to_u32(member.end.0, "node")?),
            ref_vec,
            section,
            density: rho,
            releases,
            offsets,
            section_j,
            section_id: Some(member.section),
            material_id: Some(member.material),
        });
    }
    report.add(
        "member.kind",
        trusses,
        "the app has frame members only; truss members become frames",
    );

    // ── Load cases and combinations ───────────────────────────────────
    if model.load_cases().is_empty() {
        return Err(BridgeError::NoLoadCases);
    }
    let mut load_cases = Vec::with_capacity(model.load_cases().len());
    let mut self_weight_factors = 0usize;
    for case in model.load_cases() {
        if let Some(factor) = case.self_weight
            && factor != 1.0
        {
            self_weight_factors += 1;
        }
        load_cases.push(EditLoadCase {
            id: LoadCaseId(to_u32(case.id.0, "load case")?),
            name: case.name.clone(),
            self_weight: case.self_weight.is_some(),
        });
    }
    report.add(
        "load_case.self_weight",
        self_weight_factors,
        "the app stores self weight as an on/off flag; the multiplier is dropped",
    );

    let mut combinations = Vec::with_capacity(model.load_combinations().len());
    for combination in model.load_combinations() {
        let mut terms = Vec::with_capacity(combination.terms.len());
        for (case, factor) in &combination.terms {
            if model.load_case(*case).is_none() {
                return Err(BridgeError::MissingLoadCase {
                    combination: combination.id.0,
                    case: case.0,
                });
            }
            terms.push(ComboTerm {
                case: LoadCaseId(to_u32(case.0, "load case")?),
                factor: *factor,
            });
        }
        let kind = match combination.kind {
            CombinationKind::Linear => AppCombinationKind::Linear,
            CombinationKind::Envelope => AppCombinationKind::Envelope,
        };
        // An envelope's sources cross 1:1, in order — the order is the
        // envelope's tie-break priority.  A source combination id is carried
        // as-is; `validate_combination` reports dangling/nested ids with the
        // combination's name when the model is solved.
        let envelope_sources = if kind == AppCombinationKind::Envelope {
            if combination.envelope_sources.is_empty() {
                // Pre-`envelope_sources` v5 documents stored the unweighted
                // case list as factor-1 terms. `ModelFile::from_json` upgrades
                // them on read; this fallback covers a model built directly in
                // memory with the legacy shape.
                terms
                    .iter()
                    .map(|term| EnvelopeSourceRef::Case(term.case))
                    .collect()
            } else {
                combination
                    .envelope_sources
                    .iter()
                    .map(|source| match *source {
                        structural_model::EnvelopeSource::Case(case) => Ok(
                            EnvelopeSourceRef::Case(LoadCaseId(to_u32(case.0, "load case")?)),
                        ),
                        structural_model::EnvelopeSource::Combination(other) => {
                            Ok(EnvelopeSourceRef::Combination(LoadCaseId(to_u32(
                                other.0,
                                "load combination",
                            )?)))
                        }
                    })
                    .collect::<Result<Vec<_>, BridgeError>>()?
            }
        } else {
            Vec::new()
        };
        combinations.push(EditLoadCombination {
            id: LoadCaseId(to_u32(combination.id.0, "load combination")?),
            name: combination.name.clone(),
            kind,
            terms: if kind == AppCombinationKind::Envelope {
                Vec::new()
            } else {
                terms
            },
            envelope_sources,
        });
    }

    // ── Loads ─────────────────────────────────────────────────────────
    let mut nodal_loads = Vec::with_capacity(model.nodal_loads().len());
    for load in model.nodal_loads() {
        nodal_loads.push((
            NodeId(to_u32(load.node.0, "node")?),
            NodalLoadSpec::new(
                load.values[0],
                load.values[1],
                load.values[2],
                load.values[3],
                load.values[4],
                load.values[5],
            ),
            LoadCaseId(to_u32(load.case.0, "load case")?),
        ));
    }

    let mut uniform_groups: Vec<UniformGroup> = Vec::new();
    let mut point_groups: Vec<PointGroup> = Vec::new();
    let mut temperature_loads: Vec<(MemberId, MemberTemperatureLoad3D, LoadCaseId)> = Vec::new();
    let mut trapezoidal_loads: Vec<(MemberId, MemberTrapezoidalLoad3D, LoadCaseId)> = Vec::new();
    let mut trapezoids = 0usize;
    let mut global_loads = 0usize;
    let mut projections = 0usize;
    let mut duplicate_directions = 0usize;
    let mut missing_positions = 0usize;
    for load in model.member_loads() {
        let member = MemberId(to_u32(load.member.0, "member")?);
        let case = LoadCaseId(to_u32(load.case.0, "load case")?);
        match &load.kind {
            MemberLoadKind::Uniform {
                intensity,
                direction,
                projection,
            } => {
                if projection.is_some() {
                    projections += 1;
                }
                let Some(index) = local_index(*direction) else {
                    global_loads += 1;
                    continue;
                };
                let group = match uniform_groups
                    .iter_mut()
                    .find(|group| group.member == member && group.case == case)
                {
                    Some(group) => group,
                    None => {
                        uniform_groups.push(UniformGroup {
                            member,
                            case,
                            components: [0.0; 3],
                            seen: [false; 3],
                        });
                        uniform_groups.last_mut().expect("just pushed")
                    }
                };
                if group.seen[index] {
                    duplicate_directions += 1;
                }
                group.seen[index] = true;
                group.components[index] += *intensity;
            }
            MemberLoadKind::Trapezoid {
                start,
                end,
                direction,
                projection,
            } => {
                if projection.is_some() {
                    projections += 1;
                    continue;
                }
                let Some(index) = local_index(*direction) else {
                    global_loads += 1;
                    continue;
                };
                // index 0 = LocalX (unsupported as trapezoid), 1 = LocalY, 2 = LocalZ
                if index == 0 {
                    trapezoids += 1;
                    continue;
                }
                // Group by (member, case) — a member may have both y and z trapezoids.
                let entry = trapezoidal_loads
                    .iter_mut()
                    .find(|(m, _, c)| *m == member && *c == case);
                match entry {
                    Some((_, load, _)) => {
                        if index == 1 {
                            load.qy_i = *start;
                            load.qy_j = *end;
                        } else {
                            load.qz_i = *start;
                            load.qz_j = *end;
                        }
                    }
                    None => {
                        let mut load = MemberTrapezoidalLoad3D::zero();
                        if index == 1 {
                            load.qy_i = *start;
                            load.qy_j = *end;
                        } else {
                            load.qz_i = *start;
                            load.qz_j = *end;
                        }
                        trapezoidal_loads.push((member, load, case));
                    }
                }
            }
            MemberLoadKind::Point {
                intensity,
                position,
                direction,
            } => {
                let Some(index) = local_index(*direction) else {
                    global_loads += 1;
                    continue;
                };
                if !(0.0..=1.0).contains(position) {
                    missing_positions += 1;
                }
                let key = (member, case, position.to_bits());
                let group = match point_groups.iter_mut().find(|group| group.key == key) {
                    Some(group) => group,
                    None => {
                        point_groups.push(PointGroup {
                            key,
                            records: Vec::new(),
                        });
                        point_groups.last_mut().expect("just pushed")
                    }
                };
                // One v5 load uses one local axis, so a record can hold at
                // most one load per axis.  A second load along an axis that a
                // record already uses starts a new record: co-located source
                // records are never summed back together.
                let record = match group.records.iter_mut().find(|record| !record.seen[index]) {
                    Some(record) => record,
                    None => {
                        group.records.push(PointRecord::default());
                        group.records.last_mut().expect("just pushed")
                    }
                };
                record.seen[index] = true;
                record.components[index] = *intensity;
            }
            MemberLoadKind::Temperature {
                delta_t,
                grad_y,
                grad_z,
            } => {
                temperature_loads.push((
                    member,
                    MemberTemperatureLoad3D::new(*delta_t, *grad_y, *grad_z),
                    case,
                ));
            }
        }
    }
    report.add(
        "member_load.trapezoid",
        trapezoids,
        "the app has no axial (LocalX) trapezoidal member load; these loads are not represented",
    );
    report.add(
        "member_load.uniform_direction",
        duplicate_directions,
        "several v5 uniform loads share one member/case/local axis; their intensities are \
         summed into one EditModel record",
    );
    report.add(
        "member_load.direction",
        global_loads,
        "the app stores local-axis member loads; global-direction loads are not represented",
    );
    report.add(
        "member_load.projection",
        projections,
        "the app has no projected-load flag; intensities are treated per metre of member length",
    );
    report.add(
        "member_load.position",
        missing_positions,
        "a point load lies outside [0, 1] and cannot be edited by the app",
    );

    let member_uniform_loads: Vec<(MemberId, MemberUniformLoad3D, LoadCaseId)> = uniform_groups
        .into_iter()
        .map(|group| {
            (
                group.member,
                MemberUniformLoad3D::new(
                    group.components[0],
                    group.components[1],
                    group.components[2],
                ),
                group.case,
            )
        })
        .collect();
    let member_point_loads: Vec<(MemberId, MemberPointLoad3D, LoadCaseId)> = point_groups
        .into_iter()
        .flat_map(|group| {
            let (member, case, position) = (group.key.0, group.key.1, group.key.2);
            group.records.into_iter().map(move |record| {
                (
                    member,
                    MemberPointLoad3D::new(
                        f64::from_bits(position),
                        record.components[0],
                        record.components[1],
                        record.components[2],
                    ),
                    case,
                )
            })
        })
        .collect();

    // ── Id counters ───────────────────────────────────────────────────
    let next_node = saturating_counter(counters.next_node);
    let next_member = saturating_counter(counters.next_member);
    let next_case = saturating_counter(counters.next_load_case);
    let next_combination = saturating_counter(counters.next_load_combination);
    let next_connector = saturating_counter(counters.next_connector);
    let next_rigid_link = saturating_counter(counters.next_rigid_link);
    let next_shell = saturating_counter(counters.next_shell);
    let next_solid = saturating_counter(counters.next_solid);

    // ── Shells and their pressures ────────────────────────────────────
    // Node order, material reference, thickness and shear correction cross
    // exactly; the node ids are already known to exist (validation ran before
    // the bridge).
    let mut shells = Vec::with_capacity(model.shells().len());
    for shell in model.shells() {
        shells.push(EditShell {
            id: ShellId(to_u32(shell.id.0, "shell")?),
            nodes: [
                NodeId(to_u32(shell.nodes[0].0, "node")?),
                NodeId(to_u32(shell.nodes[1].0, "node")?),
                NodeId(to_u32(shell.nodes[2].0, "node")?),
                NodeId(to_u32(shell.nodes[3].0, "node")?),
            ],
            material_id: Some(shell.material),
            thickness: shell.thickness,
            shear_correction: shell.shear_correction,
        });
    }
    let mut shell_pressures = Vec::with_capacity(model.shell_loads().len());
    for load in model.shell_loads() {
        shell_pressures.push((
            ShellId(to_u32(load.shell.0, "shell")?),
            load.pressure,
            LoadCaseId(to_u32(load.case.0, "load case")?),
        ));
    }

    // ── Solids and their body loads ───────────────────────────────────
    let mut solid_tet4s = Vec::with_capacity(model.solid_tet4s().len());
    for solid in model.solid_tet4s() {
        solid_tet4s.push(EditSolidTet4 {
            id: SolidId(to_u32(solid.id.0, "solid")?),
            nodes: [
                NodeId(to_u32(solid.nodes[0].0, "node")?),
                NodeId(to_u32(solid.nodes[1].0, "node")?),
                NodeId(to_u32(solid.nodes[2].0, "node")?),
                NodeId(to_u32(solid.nodes[3].0, "node")?),
            ],
            material_id: Some(solid.material),
        });
    }
    let mut solid_hex8s = Vec::with_capacity(model.solid_hex8s().len());
    for solid in model.solid_hex8s() {
        solid_hex8s.push(EditSolidHex8 {
            id: SolidId(to_u32(solid.id.0, "solid")?),
            nodes: [
                NodeId(to_u32(solid.nodes[0].0, "node")?),
                NodeId(to_u32(solid.nodes[1].0, "node")?),
                NodeId(to_u32(solid.nodes[2].0, "node")?),
                NodeId(to_u32(solid.nodes[3].0, "node")?),
                NodeId(to_u32(solid.nodes[4].0, "node")?),
                NodeId(to_u32(solid.nodes[5].0, "node")?),
                NodeId(to_u32(solid.nodes[6].0, "node")?),
                NodeId(to_u32(solid.nodes[7].0, "node")?),
            ],
            material_id: Some(solid.material),
        });
    }
    let mut solid_loads = Vec::with_capacity(model.solid_loads().len());
    for load in model.solid_loads() {
        solid_loads.push((
            SolidId(to_u32(load.solid.0, "solid")?),
            load.direction,
            load.magnitude,
            LoadCaseId(to_u32(load.case.0, "load case")?),
        ));
    }

    let active_case = LoadCaseId(load_cases[0].id.0);
    *edit = EditModel::from_parts(
        nodes,
        members,
        supports,
        load_cases,
        combinations,
        active_case,
        nodal_loads,
        member_uniform_loads,
        member_point_loads,
        temperature_loads,
        trapezoidal_loads,
        next_case,
        next_combination,
        next_node,
        next_member,
    );
    edit.restore_connectors(springs, ground_springs);
    edit.restore_connector_counter(next_connector);
    edit.restore_rigid_links(rigid_links);
    edit.restore_rigid_link_counter(next_rigid_link);
    edit.restore_shells(shells, shell_pressures, next_shell);
    edit.restore_solids(solid_tet4s, solid_hex8s, solid_loads, next_solid);

    // Construction stages.
    let stages: Vec<crate::edit_model::ConstructionStageDef> = model
        .construction_stages()
        .iter()
        .map(|s| crate::edit_model::ConstructionStageDef {
            id: crate::edit_model::ConstructionStageId(s.id.get() as u32),
            name: s.name.clone(),
            active_members: s
                .active_members
                .iter()
                .map(|m| crate::edit_model::MemberId(m.get() as u32))
                .collect(),
            load_cases: s
                .load_cases
                .iter()
                .map(|c| crate::edit_model::LoadCaseId(c.get() as u32))
                .collect(),
        })
        .collect();
    edit.restore_construction_stages(stages);
    edit.restore_section_material_tables(
        section_table,
        material_table,
        counters.next_section,
        counters.next_material,
    );
    // Load/import is one of the derivation call sites: refresh every linked
    // member from its (now present) table entries.  This is a no-op for the
    // values just baked above, but keeps the one-code-path invariant.
    let linked: Vec<MemberId> = edit
        .members()
        .iter()
        .filter(|member| member.section_id.is_some() || member.material_id.is_some())
        .map(|member| member.id)
        .collect();
    for member in linked {
        edit.recompute_member_properties(member)
            .map_err(|error| BridgeError::InvalidSection {
                member: member.0 as u64,
                detail: error.message(),
            })?;
    }
    debug_assert!(
        edit.members_with_stale_properties().is_empty(),
        "v5 load left stale member caches"
    );
    Ok(report)
}

struct UniformGroup {
    member: MemberId,
    case: LoadCaseId,
    components: [f64; 3],
    seen: [bool; 3],
}

struct PointGroup {
    key: (MemberId, LoadCaseId, u64),
    /// Co-located records; each holds at most one load per local axis.
    records: Vec<PointRecord>,
}

/// One `EditModel` point-load record: up to one value per local axis.
#[derive(Default)]
struct PointRecord {
    components: [f64; 3],
    seen: [bool; 3],
}

/// Clamp a v5 `u64` counter into the app's `u32` id space.
fn saturating_counter(value: u64) -> u32 {
    u32::try_from(value).unwrap_or(u32::MAX)
}

fn local_index(direction: LoadDirection) -> Option<usize> {
    match direction {
        LoadDirection::LocalX => Some(0),
        LoadDirection::LocalY => Some(1),
        LoadDirection::LocalZ => Some(2),
        _ => None,
    }
}

fn to_u32(value: u64, entity: &'static str) -> Result<u32, BridgeError> {
    u32::try_from(value).map_err(|_| BridgeError::IdOverflow { entity, id: value })
}

/// Map the app's `0..=5` DOF index onto the schema enum.
fn spring_dof(index: usize) -> Option<V5Dof> {
    V5Dof::ALL.get(index).copied()
}

// ── Geometry ───────────────────────────────────────────────────────────

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(v: Vec3) -> f64 {
    v[0].hypot(v[1]).hypot(v[2])
}

fn scale(v: Vec3, factor: f64) -> Vec3 {
    [v[0] * factor, v[1] * factor, v[2] * factor]
}

fn unit_axis(axis: Vec3) -> Option<Vec3> {
    let length = norm(axis);
    if length < 1e-12 {
        return None;
    }
    Some(scale(axis, 1.0 / length))
}

/// The v5 reference direction at `beta = 0`: global `+Z`, or global `+X` for a
/// member nearly parallel to `Z`.
fn default_ref(x_hat: Vec3) -> Vec3 {
    if norm(cross(x_hat, [0.0, 0.0, 1.0])) < PARALLEL_TOL {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    }
}

/// Local `(y, z)` unit axes for a member axis and reference vector.
fn local_axes(x_hat: Vec3, reference: Vec3) -> Option<(Vec3, Vec3)> {
    let reference_norm = norm(reference);
    if reference_norm == 0.0 {
        return None;
    }
    let z = cross(x_hat, reference);
    let z_norm = norm(z);
    if z_norm / reference_norm < PARALLEL_TOL {
        return None;
    }
    let z_hat = scale(z, 1.0 / z_norm);
    let y_hat = cross(z_hat, x_hat);
    Some((y_hat, z_hat))
}

/// The `beta` angle that reproduces `reference`'s local axes.
fn beta_from_ref(x_hat: Vec3, reference: Vec3) -> Option<f64> {
    let (y, _) = local_axes(x_hat, reference)?;
    let (y0, _) = local_axes(x_hat, default_ref(x_hat))?;
    let cosine = dot(y0, y);
    let sine = dot(cross(y0, y), x_hat);
    Some(sine.atan2(cosine))
}

/// Reconstruct a unit reference vector from `beta`; snapping keeps
/// axis-aligned unit vectors bit-exact.
fn ref_from_beta(x_hat: Vec3, beta: f64) -> Option<Vec3> {
    let (y0, z0) = local_axes(x_hat, default_ref(x_hat))?;
    let (sine, cosine) = beta.sin_cos();
    let y = [
        y0[0] * cosine + z0[0] * sine,
        y0[1] * cosine + z0[1] * sine,
        y0[2] * cosine + z0[2] * sine,
    ];
    let snapped: Vec3 = std::array::from_fn(|index| {
        if y[index].abs() < SNAP_TOL {
            0.0
        } else {
            y[index]
        }
    });
    unit_axis(snapped)
}

// ── Compatibility helper for the load path ─────────────────────────────

// (No compensation is needed any more: schema v5 now carries prescribed
// displacements, exact member `ref_vec`s and grounded-spring ids.  The only
// app-side detail that is still not represented is the support *list* itself:
// an explicitly-free entry and list order are normalised to node order, which
// is reported as `support.free` and is not engineering data.)

// ── Prepared-analysis loads ────────────────────────────────────────────

/// Convert a [`FemError`](structural_analysis::FemError) into the app's error.
fn load_build(e: structural_analysis::FemError) -> EditError {
    EditError::FrameModelBuild(format!("{e}"))
}

/// Build the per-case load sets for a **prepared** 3-D frame analysis.
///
/// One [`FrameLoadCase3D`] per [`EditModel`] load case, returned in
/// [`load_cases`](EditModel::load_cases) order together with the case id.  The
/// loads are exactly the ones [`EditModel::to_frame_model_for_case`] bakes into
/// a per-case [`FrameModel3D`]:
///
/// * nodal forces/moments in global axes,
/// * uniform and point member loads in member-local axes,
/// * shell pressures (N/m² along each shell's positive normal) as
///   [`FrameShellLoad`]s indexed by the shell's position in
///   [`EditModel::shells`](EditModel::shells),
/// * solid body loads as [`FrameSolidLoad`]s,
/// * the elements' self weight when the case has
///   [`self_weight`](EditLoadCase::self_weight) enabled: members as a global
///   `−Y` line load (ρ·g·A), shells as [`FrameShellBodyLoad`]s (ρ·g·t along
///   gravity, *not* a pressure along the normal) and solids as
///   [`FrameSolidLoad`]s (ρ·g).  Elements whose material has no density are
///   skipped; [`EditModel::self_weight_warnings`] reports them.
///
/// `frame` must be the stiffness model built from the same `edit` (any case
/// works: `prepare` uses geometry, sections, supports and springs only).
/// Self weight is resolved through [`FrameElement3D::local_axes`], i.e. by the
/// same code that builds the solver's member triad, so a prepared solve sees
/// exactly the direction a direct solve would.
///
/// [`FrameElement3D::local_axes`]: structural_analysis::FrameElement3D::local_axes
pub fn frame_load_cases(
    edit: &EditModel,
    frame: &FrameModel3D,
) -> Result<Vec<(LoadCaseId, FrameLoadCase3D)>, EditError> {
    let mut out = Vec::with_capacity(edit.n_load_cases());
    for case_def in edit.load_cases() {
        let mut case = FrameLoadCase3D::new(case_def.name.clone());

        for (node, load, c) in edit.nodal_loads_all() {
            if *c != case_def.id {
                continue;
            }
            let idx = edit
                .node_index(*node)
                .ok_or(EditError::NodeNotFound(*node))?;
            for (dof, value) in [load.fx, load.fy, load.fz, load.mx, load.my, load.mz]
                .into_iter()
                .enumerate()
            {
                case.add_nodal_load(idx, dof, value).map_err(load_build)?;
            }
        }

        for (member, load, c) in edit.member_uniform_loads_all() {
            if *c != case_def.id {
                continue;
            }
            let idx = edit
                .member_index(*member)
                .ok_or(EditError::MemberNotFound(*member))?;
            if load.qx != 0.0 {
                case.add_member_load(FrameMemberLoad::UniformAxial {
                    member_idx: idx,
                    q_x: load.qx,
                })
                .map_err(load_build)?;
            }
            if load.qy != 0.0 {
                case.add_member_load(FrameMemberLoad::UniformY {
                    member_idx: idx,
                    q_y: load.qy,
                })
                .map_err(load_build)?;
            }
            if load.qz != 0.0 {
                case.add_member_load(FrameMemberLoad::UniformZ {
                    member_idx: idx,
                    q_z: load.qz,
                })
                .map_err(load_build)?;
            }
        }

        for (member, load, c) in edit.member_point_loads_all() {
            if *c != case_def.id {
                continue;
            }
            let idx = edit
                .member_index(*member)
                .ok_or(EditError::MemberNotFound(*member))?;
            case.add_member_load(FrameMemberLoad::PointLoad {
                member_idx: idx,
                xi: load.xi,
                f_x: load.fx,
                f_y: load.fy,
                f_z: load.fz,
            })
            .map_err(load_build)?;
        }

        for (member, load, c) in edit.member_temperature_loads_all() {
            if *c != case_def.id {
                continue;
            }
            let idx = edit
                .member_index(*member)
                .ok_or(EditError::MemberNotFound(*member))?;
            case.add_member_load(FrameMemberLoad::Temperature {
                member_idx: idx,
                delta_t: load.delta_t,
                grad_y: load.grad_y,
                grad_z: load.grad_z,
            })
            .map_err(load_build)?;
        }

        // Shell pressures. `shell_index` is the position in
        // `EditModel::shells`, which is exactly how `to_frame_model_for_case`
        // (and therefore the prepared stiffness model) numbers its shells.
        for (shell, pressure, c) in edit.shell_pressures_all() {
            if *c != case_def.id {
                continue;
            }
            let idx = edit
                .shell_index(*shell)
                .ok_or(EditError::ShellNotFound(*shell))?;
            case.add_shell_load(FrameShellLoad {
                shell: idx,
                pressure: *pressure,
            })
            .map_err(load_build)?;
        }

        // Solid body loads. `solid_index` numbers Tet4s first then Hex8s,
        // exactly how `to_frame_model_for_case` adds them (and therefore how
        // the prepared stiffness model numbers its solids).  The app stores the
        // **total** force, the core wants force per unit volume.
        for (solid, direction, magnitude, c) in edit.solid_loads_all() {
            if *c != case_def.id {
                continue;
            }
            let idx = edit
                .solid_index(*solid)
                .ok_or(EditError::SolidNotFound(*solid))?;
            let volume = edit
                .solid_volume(*solid)
                .ok_or(EditError::SolidNotFound(*solid))?;
            if volume <= 0.0 {
                return Err(EditError::InvalidSolidGeometry(format!(
                    "solid So{} has non-positive volume",
                    solid.0
                )));
            }
            case.add_solid_load(FrameSolidLoad {
                element: idx,
                direction: *direction,
                magnitude: *magnitude / volume,
            })
            .map_err(load_build)?;
        }

        if case_def.self_weight {
            for (idx, member) in edit.members().iter().enumerate() {
                // A zero (or missing) density contributes no member load;
                // skip it explicitly instead of relying on the zero line load
                // being filtered out below.  `EditModel::self_weight_warnings`
                // reports it, exactly as it does for shells and solids.
                if crate::edit_model::usable_density(Some(member.density)).is_none() {
                    continue;
                }
                let element = frame.member(idx).ok_or_else(|| {
                    EditError::FrameModelBuild(format!("member {idx} is missing from the frame"))
                })?;
                let ni = edit
                    .node(member.node_i)
                    .ok_or(EditError::NodeNotFound(member.node_i))?;
                let nj = edit
                    .node(member.node_j)
                    .ok_or(EditError::NodeNotFound(member.node_j))?;
                let (x_hat, y_hat, z_hat) = element
                    .local_axes((ni.x, ni.y, ni.z), (nj.x, nj.y, nj.z))
                    .map_err(load_build)?;
                // Global −Y line load of w = ρ·g·A, resolved into local axes.
                let q = [0.0, -member.density * GRAVITY * member.section.area(), 0.0];
                let qx = q[0] * x_hat[0] + q[1] * x_hat[1] + q[2] * x_hat[2];
                let qy = q[0] * y_hat[0] + q[1] * y_hat[1] + q[2] * y_hat[2];
                let qz = q[0] * z_hat[0] + q[1] * z_hat[1] + q[2] * z_hat[2];
                if qx != 0.0 {
                    case.add_member_load(FrameMemberLoad::UniformAxial {
                        member_idx: idx,
                        q_x: qx,
                    })
                    .map_err(load_build)?;
                }
                if qy != 0.0 {
                    case.add_member_load(FrameMemberLoad::UniformY {
                        member_idx: idx,
                        q_y: qy,
                    })
                    .map_err(load_build)?;
                }
                if qz != 0.0 {
                    case.add_member_load(FrameMemberLoad::UniformZ {
                        member_idx: idx,
                        q_z: qz,
                    })
                    .map_err(load_build)?;
                }
            }

            // Shells and solids: body loads along gravity, never pressures.
            // Shells use ρ·g·t (N/m²), solids ρ·g (N/m³); an element whose
            // material has no density is skipped here and reported by
            // `EditModel::self_weight_warnings`.
            let gravity = [0.0, -1.0, 0.0];
            for shell in edit.shells() {
                let Some(density) =
                    crate::edit_model::usable_density(edit.material_density(shell.material_id))
                else {
                    continue;
                };
                let idx = edit
                    .shell_index(shell.id)
                    .ok_or(EditError::ShellNotFound(shell.id))?;
                let load =
                    FrameShellBodyLoad::new(idx, gravity, density * GRAVITY * shell.thickness)
                        .map_err(load_build)?;
                case.add_shell_body_load(load).map_err(load_build)?;
            }
            for (id, material_id) in edit.solid_material_refs() {
                let Some(density) =
                    crate::edit_model::usable_density(edit.material_density(material_id))
                else {
                    continue;
                };
                let idx = edit.solid_index(id).ok_or(EditError::SolidNotFound(id))?;
                case.add_solid_load(FrameSolidLoad {
                    element: idx,
                    direction: gravity,
                    magnitude: density * GRAVITY,
                })
                .map_err(load_build)?;
            }
        }

        out.push((case_def.id, case));
    }
    Ok(out)
}

/// Build the **linear** load combinations for a prepared 3-D frame analysis.
///
/// Envelope combinations are skipped: they are not a merged right-hand side
/// but an extremum over several solves, and are built by [`frame_envelopes`].
///
/// Terms reference cases by their **position** in `cases` (the slice passed to
/// the prepared solve), not by `LoadCaseId`; a term naming a case that is not
/// in `cases` is an error rather than a silently dropped term.
pub fn frame_load_combinations(
    edit: &EditModel,
    cases: &[(LoadCaseId, FrameLoadCase3D)],
) -> Result<Vec<(LoadCaseId, FrameLoadCombination3D)>, EditError> {
    let mut out = Vec::with_capacity(edit.n_combinations());
    for combo in edit.combinations() {
        if combo.kind != AppCombinationKind::Linear {
            continue;
        }
        let mut built = FrameLoadCombination3D::new(combo.name.clone());
        for term in &combo.terms {
            let index = cases
                .iter()
                .position(|(id, _)| *id == term.case)
                .ok_or(EditError::CombinationCaseMissing(term.case))?;
            built.add_term(index, term.factor).map_err(load_build)?;
        }
        out.push((combo.id, built));
    }
    Ok(out)
}

/// Build the **envelope** combinations for a prepared 3-D frame analysis.
///
/// A case source becomes [`EnvelopeSource::Case`] with the case's position in
/// `cases`; a combination source becomes [`EnvelopeSource::Combination`] with
/// the combination's position in `combos` (the **linear** combination list
/// returned by [`frame_load_combinations`]).  Source order is preserved — it
/// is the envelope's tie-break priority.
pub fn frame_envelopes(
    edit: &EditModel,
    cases: &[(LoadCaseId, FrameLoadCase3D)],
    combos: &[(LoadCaseId, FrameLoadCombination3D)],
) -> Result<Vec<(LoadCaseId, FrameEnvelope3D)>, EditError> {
    let mut out = Vec::new();
    for combo in edit.combinations() {
        if combo.kind != AppCombinationKind::Envelope {
            continue;
        }
        let mut built = FrameEnvelope3D::new(combo.name.clone());
        for source in &combo.envelope_sources {
            let resolved = match *source {
                EnvelopeSourceRef::Case(case) => cases
                    .iter()
                    .position(|(id, _)| *id == case)
                    .map(EnvelopeSource::Case)
                    .ok_or(EditError::CombinationCaseMissing(case))?,
                EnvelopeSourceRef::Combination(other) => combos
                    .iter()
                    .position(|(id, _)| *id == other)
                    .map(EnvelopeSource::Combination)
                    .ok_or_else(|| EditError::EnvelopeSourceMissing(combo.name.clone(), other))?,
            };
            built.add_source(resolved).map_err(load_build)?;
        }
        out.push((combo.id, built));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use structural_model::{EndReleases, Point2, SectionProperties};

    fn representative_model() -> EditModel {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(4.0, 0.0, 0.0).unwrap();
        let c = model.add_node(4.0, 0.0, 3.0).unwrap();
        let d = model.add_node(0.0, 0.0, 3.0).unwrap();

        let bottom = model.add_member(a, b).unwrap();
        let column = model.add_member(b, c).unwrap();
        let beam = model.add_member(d, c).unwrap();

        // Two materials: E/G differ on the third member.
        model
            .set_member_section(bottom, 200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap();
        model
            .set_member_section(column, 200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap();
        model
            .set_member_section(beam, 210e9, 81e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap();
        model.set_member_density(beam, 2700.0).unwrap();

        // Non-canonical reference vectors: schema v5 stores the exact vector.
        model.set_member_ref_vec(column, [1.0, 0.0, 0.0]).unwrap();
        model.set_member_ref_vec(beam, [0.0, 2.0, 0.0]).unwrap();

        model
            .set_member_releases(
                column,
                [
                    false, false, false, false, false, true, false, false, false, true, false,
                    false,
                ],
            )
            .unwrap();

        // Prescribed non-zero support displacement on a restrained DOF.
        model
            .set_support(
                a,
                SupportSpec::custom([
                    Some(0.005),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                ]),
            )
            .unwrap();
        model
            .set_support(
                d,
                SupportSpec::custom([Some(0.0), Some(-0.002), Some(0.0), None, None, None]),
            )
            .unwrap();
        // Grounded springs, added in node order; two share one DOF.
        model.add_ground_spring(b, 1, 1.0e6).unwrap();
        model.add_ground_spring(b, 1, 2.5e5).unwrap();
        model.add_ground_spring(c, 5, 2.0e5).unwrap();
        // A two-node elastic link with every stiffness component set.
        model
            .add_spring(
                a,
                c,
                SpringStiffness {
                    axial: 1.0e6,
                    shear_y: 2.0e5,
                    shear_z: 3.0e5,
                    torsion: 4.0e4,
                    bending_y: 5.0e4,
                    bending_z: 6.0e4,
                },
                [0.0, 0.0, 1.0],
            )
            .unwrap();

        // A rigid master–slave link tying node d to node a.
        model.add_rigid_link(a, d).unwrap();

        // Load cases: self weight on DL, a second case with loads.
        model.set_case_self_weight(LoadCaseId(0), true).unwrap();
        let ll = model.add_load_case("LL").unwrap();

        // Loads in both cases.
        model
            .set_nodal_load(c, NodalLoadSpec::new(1.0e3, -2.0e3, 0.0, 0.0, 0.0, 5.0e2))
            .unwrap();
        model
            .set_member_uniform_load(bottom, MemberUniformLoad3D::new(10.0, -20.0, 30.0))
            .unwrap();
        model
            .add_member_point_load(beam, MemberPointLoad3D::new(0.25, 1.0e3, 0.0, -3.0e3))
            .unwrap();

        // Temperature load on the beam in case LL.
        model.set_active_case(ll).unwrap();
        model
            .set_member_temperature(beam, MemberTemperatureLoad3D::new(20.0, 0.5, -0.3))
            .unwrap();
        // Trapezoidal load on the column in case LL.
        model
            .set_member_trapezoidal(
                column,
                MemberTrapezoidalLoad3D::new(5.0e3, 0.0, -2.0e3, 3.0e3),
            )
            .unwrap();
        model.set_active_case(LoadCaseId(0)).unwrap();

        model.set_active_case(LoadCaseId(0)).unwrap();
        model
            .set_member_uniform_load(bottom, MemberUniformLoad3D::new(0.0, -40.0, 0.0))
            .unwrap();
        model
            .add_member_point_load(beam, MemberPointLoad3D::new(0.75, 0.0, 2.0e3, 0.0))
            .unwrap();
        model
            .set_nodal_load(d, NodalLoadSpec::new(0.0, 0.0, -9.0e3, 0.0, 0.0, 0.0))
            .unwrap();

        // Two linear combinations (EditModel has no envelope kind).
        let first = model.add_load_combination("1.35DL+1.4LL").unwrap();
        model
            .set_combination_terms(
                first,
                vec![
                    ComboTerm {
                        case: LoadCaseId(0),
                        factor: 1.35,
                    },
                    ComboTerm {
                        case: ll,
                        factor: 1.4,
                    },
                ],
            )
            .unwrap();
        let second = model.add_load_combination("DL+LL").unwrap();
        model
            .set_combination_terms(
                second,
                vec![
                    ComboTerm {
                        case: LoadCaseId(0),
                        factor: 1.0,
                    },
                    ComboTerm {
                        case: ll,
                        factor: 1.0,
                    },
                ],
            )
            .unwrap();

        // Active case is view state and is normalised to the first case.
        model.set_active_case(LoadCaseId(0)).unwrap();
        model
    }

    fn assert_same_edit(left: &EditModel, right: &EditModel) {
        assert_eq!(left.nodes().len(), right.nodes().len(), "node count");
        for (a, b) in left.nodes().iter().zip(right.nodes()) {
            assert_eq!(a.id, b.id);
            assert_eq!(a.x.to_bits(), b.x.to_bits());
            assert_eq!(a.y.to_bits(), b.y.to_bits());
            assert_eq!(a.z.to_bits(), b.z.to_bits());
        }

        assert_eq!(left.members().len(), right.members().len(), "member count");
        for (a, b) in left.members().iter().zip(right.members()) {
            assert_eq!(a.id, b.id);
            assert_eq!(a.node_i, b.node_i);
            assert_eq!(a.node_j, b.node_j);
            assert_eq!(a.ref_vec.map(f64::to_bits), b.ref_vec.map(f64::to_bits));
            assert_eq!(a.section.E().to_bits(), b.section.E().to_bits());
            assert_eq!(a.section.G().to_bits(), b.section.G().to_bits());
            assert_eq!(a.section.area().to_bits(), b.section.area().to_bits());
            assert_eq!(a.section.iy().to_bits(), b.section.iy().to_bits());
            assert_eq!(a.section.iz().to_bits(), b.section.iz().to_bits());
            assert_eq!(a.section.j().to_bits(), b.section.j().to_bits());
            assert_eq!(a.density.to_bits(), b.density.to_bits());
            assert_eq!(a.releases, b.releases);
        }

        assert_eq!(left.supports().len(), right.supports().len(), "supports");
        for ((a_id, a), (b_id, b)) in left.supports().iter().zip(right.supports()) {
            assert_eq!(a_id, b_id);
            for index in 0..6 {
                assert_eq!(
                    a.dofs()[index].map(f64::to_bits),
                    b.dofs()[index].map(f64::to_bits),
                    "support DOF {index}"
                );
            }
        }

        assert_eq!(left.springs().len(), right.springs().len(), "springs");
        for (a, b) in left.springs().iter().zip(right.springs()) {
            assert_eq!(a.id, b.id);
            assert_eq!(a.node_i, b.node_i);
            assert_eq!(a.node_j, b.node_j);
            assert_eq!(
                a.stiffness.diagonal().map(f64::to_bits),
                b.stiffness.diagonal().map(f64::to_bits)
            );
            assert_eq!(a.ref_vec.map(f64::to_bits), b.ref_vec.map(f64::to_bits));
        }
        assert_eq!(
            left.ground_springs().len(),
            right.ground_springs().len(),
            "ground springs"
        );
        for (a, b) in left.ground_springs().iter().zip(right.ground_springs()) {
            assert_eq!(a.id, b.id);
            assert_eq!(a.node, b.node);
            assert_eq!(a.dof, b.dof);
            assert_eq!(a.stiffness.to_bits(), b.stiffness.to_bits());
        }
        assert_eq!(left.next_connector_id(), right.next_connector_id());
        assert_eq!(left.next_rigid_link_id(), right.next_rigid_link_id());
        assert_eq!(left.rigid_links(), right.rigid_links(), "rigid links");

        assert_eq!(left.load_cases(), right.load_cases(), "load cases");
        assert_eq!(left.combinations(), right.combinations(), "combinations");
        assert_eq!(left.active_case(), right.active_case());
        assert_eq!(left.next_load_case_id(), right.next_load_case_id());
        assert_eq!(left.next_combination_id(), right.next_combination_id());
        assert_eq!(left.next_node_id(), right.next_node_id());
        assert_eq!(left.next_member_id(), right.next_member_id());

        assert_eq!(left.nodal_loads_all().len(), right.nodal_loads_all().len());
        for ((a_node, a, a_case), (b_node, b, b_case)) in
            left.nodal_loads_all().iter().zip(right.nodal_loads_all())
        {
            assert_eq!(a_node, b_node);
            assert_eq!(a_case, b_case);
            assert_eq!(
                a.as_array().map(f64::to_bits),
                b.as_array().map(f64::to_bits)
            );
        }

        assert_eq!(
            left.member_uniform_loads_all().len(),
            right.member_uniform_loads_all().len()
        );
        for ((a_member, a, a_case), (b_member, b, b_case)) in left
            .member_uniform_loads_all()
            .iter()
            .zip(right.member_uniform_loads_all())
        {
            assert_eq!(a_member, b_member);
            assert_eq!(a_case, b_case);
            assert_eq!(a.qx.to_bits(), b.qx.to_bits());
            assert_eq!(a.qy.to_bits(), b.qy.to_bits());
            assert_eq!(a.qz.to_bits(), b.qz.to_bits());
        }

        assert_eq!(
            left.member_point_loads_all().len(),
            right.member_point_loads_all().len()
        );
        for ((a_member, a, a_case), (b_member, b, b_case)) in left
            .member_point_loads_all()
            .iter()
            .zip(right.member_point_loads_all())
        {
            assert_eq!(a_member, b_member);
            assert_eq!(a_case, b_case);
            assert_eq!(a.xi.to_bits(), b.xi.to_bits());
            assert_eq!(a.fx.to_bits(), b.fx.to_bits());
            assert_eq!(a.fy.to_bits(), b.fy.to_bits());
            assert_eq!(a.fz.to_bits(), b.fz.to_bits());
        }

        assert_eq!(
            left.member_temperature_loads_all().len(),
            right.member_temperature_loads_all().len(),
            "temperature load count"
        );
        for ((a_member, a, a_case), (b_member, b, b_case)) in left
            .member_temperature_loads_all()
            .iter()
            .zip(right.member_temperature_loads_all())
        {
            assert_eq!(a_member, b_member, "temperature load member");
            assert_eq!(a_case, b_case, "temperature load case");
            assert_eq!(a.delta_t.to_bits(), b.delta_t.to_bits(), "delta_t");
            assert_eq!(a.grad_y.to_bits(), b.grad_y.to_bits(), "grad_y");
            assert_eq!(a.grad_z.to_bits(), b.grad_z.to_bits(), "grad_z");
        }

        assert_eq!(
            left.member_trapezoidal_loads_all().len(),
            right.member_trapezoidal_loads_all().len(),
            "trapezoidal load count"
        );
        for ((a_member, a, a_case), (b_member, b, b_case)) in left
            .member_trapezoidal_loads_all()
            .iter()
            .zip(right.member_trapezoidal_loads_all())
        {
            assert_eq!(a_member, b_member, "trapezoidal load member");
            assert_eq!(a_case, b_case, "trapezoidal load case");
            assert_eq!(a.qy_i.to_bits(), b.qy_i.to_bits(), "qy_i");
            assert_eq!(a.qy_j.to_bits(), b.qy_j.to_bits(), "qy_j");
            assert_eq!(a.qz_i.to_bits(), b.qz_i.to_bits(), "qz_i");
            assert_eq!(a.qz_j.to_bits(), b.qz_j.to_bits(), "qz_j");
        }
    }

    /// Solids and their body loads survive the v5 round trip: geometry, shared
    /// id space, material reference, normalised direction, total force and the
    /// `next_solid` counter.
    #[test]
    fn solids_and_body_loads_round_trip() {
        use crate::edit_model::EditSolidKind;

        let mut original = EditModel::new();
        let material = original
            .add_material("Steel", 200e9, 80e9, 7850.0)
            .expect("material");
        let t0 = original.add_node(0.0, 0.0, 0.0).unwrap();
        let t1 = original.add_node(1.0, 0.0, 0.0).unwrap();
        let t2 = original.add_node(0.0, 1.0, 0.0).unwrap();
        let t3 = original.add_node(0.0, 0.0, 1.0).unwrap();
        let tet = original
            .add_solid_tet4([t0, t1, t2, t3], Some(material))
            .unwrap();

        let base = [
            (2.0, 0.0, 0.0),
            (3.0, 0.0, 0.0),
            (3.0, 1.0, 0.0),
            (2.0, 1.0, 0.0),
            (2.0, 0.0, 1.0),
            (3.0, 0.0, 1.0),
            (3.0, 1.0, 1.0),
            (2.0, 1.0, 1.0),
        ];
        let mut hex_nodes = [t0; 8];
        for (slot, (x, y, z)) in base.into_iter().enumerate() {
            hex_nodes[slot] = original.add_node(x, y, z).unwrap();
        }
        let hex = original.add_solid_hex8(hex_nodes, Some(material)).unwrap();
        original
            .set_solid_load(tet, [0.0, -2.0, 0.0], 1.0e3)
            .unwrap();
        original
            .set_solid_load(hex, [0.0, 0.0, 1.0], -2.0e3)
            .unwrap();

        let (model, forward) = to_model(&original);
        model.validate().expect("bridged model must validate");
        assert!(forward.is_empty(), "solids must be lossless: {forward:?}");

        let mut rebuilt = EditModel::new();
        let backward = apply_to_edit(&mut rebuilt, &model).expect("apply");
        assert!(
            backward.is_empty(),
            "solid return trip must be lossless: {backward:?}"
        );
        assert_eq!(rebuilt.n_solids(), 2);
        assert_eq!(rebuilt.solid_kind(tet), Some(EditSolidKind::Tet4));
        assert_eq!(rebuilt.solid_kind(hex), Some(EditSolidKind::Hex8));
        assert_eq!(
            rebuilt.solid_nodes(tet).unwrap(),
            original.solid_nodes(tet).unwrap()
        );
        assert_eq!(
            rebuilt.solid_material(tet),
            Some(Some(material)),
            "material reference survives"
        );
        assert_eq!(
            rebuilt.solid_load(tet),
            Some(([0.0, -1.0, 0.0], 1.0e3)),
            "direction is normalised, magnitude is the total force"
        );
        assert_eq!(rebuilt.solid_load(hex), Some(([0.0, 0.0, 1.0], -2.0e3)));
        assert_eq!(
            rebuilt.next_solid_id(),
            original.next_solid_id(),
            "the shared solid counter survives"
        );
    }

    #[test]
    fn round_trip_is_field_exact() {
        let original = representative_model();
        let (model, forward) = to_model(&original);
        model.validate().expect("bridged model must validate");
        assert!(
            forward.is_empty(),
            "representative model must be lossless: {:?}",
            forward
        );

        let mut rebuilt = EditModel::new();
        let backward = apply_to_edit(&mut rebuilt, &model).expect("apply");
        assert!(
            backward.is_empty(),
            "return trip must be lossless: {:?}",
            backward
        );
        assert_same_edit(&original, &rebuilt);
    }

    /// Material thermal expansion coefficient (alpha) survives the v5 round
    /// trip: `to_model` writes it, `apply_to_edit` reads it back.
    #[test]
    fn material_alpha_round_trips() {
        let mut original = EditModel::new();
        let a = original.add_node(0.0, 0.0, 0.0).unwrap();
        let b = original.add_node(5.0, 0.0, 0.0).unwrap();
        let member = original.add_member(a, b).unwrap();
        original
            .set_support(
                a,
                SupportSpec::custom([
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                ]),
            )
            .unwrap();
        original
            .set_support(
                b,
                SupportSpec::custom([
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                ]),
            )
            .unwrap();

        let material = original
            .add_material("Steel", 200e9, 80e9, 7850.0)
            .expect("material");
        original
            .set_material_alpha(material, 1.2e-5)
            .expect("alpha");
        original.assign_material(member, material).expect("assign");

        let (model, forward) = to_model(&original);
        model.validate().expect("bridged model must validate");
        assert!(forward.is_empty(), "lossless: {forward:?}");

        let mut rebuilt = EditModel::new();
        let backward = apply_to_edit(&mut rebuilt, &model).expect("apply");
        assert!(backward.is_empty(), "lossless: {backward:?}");

        let rebuilt_material = rebuilt.material(material).expect("material exists");
        assert_eq!(
            rebuilt_material.alpha.to_bits(),
            (1.2e-5f64).to_bits(),
            "alpha must round-trip exactly"
        );
    }

    /// Two point loads at the same member/case/position are two source
    /// records.  They must stay two distinct v5 loads (not summed) and come
    /// back as two records with their values intact.
    #[test]
    fn co_located_point_loads_stay_distinct() {
        let mut original = EditModel::new();
        let a = original.add_node(0.0, 0.0, 0.0).unwrap();
        let b = original.add_node(4.0, 0.0, 0.0).unwrap();
        let member = original.add_member(a, b).unwrap();
        original
            .set_member_section(member, 200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap();
        for _ in 0..2 {
            original
                .add_member_point_load(member, MemberPointLoad3D::new(0.5, 0.0, -2.0e3, 0.0))
                .unwrap();
        }
        assert_eq!(original.member_point_loads_all().len(), 2);

        let (v5, forward) = to_model(&original);
        assert!(
            forward.is_empty(),
            "co-located loads are representable: {forward:?}"
        );
        v5.validate().expect("bridged model must validate");

        let points: Vec<&MemberLoad> = v5
            .member_loads()
            .iter()
            .filter(|load| matches!(load.kind, MemberLoadKind::Point { .. }))
            .collect();
        assert_eq!(points.len(), 2, "one v5 load per source record");
        assert_ne!(points[0].id, points[1].id, "each load has its own id");
        for load in &points {
            assert_eq!(load.member.0, u64::from(member.0));
            assert_eq!(load.case.0, u64::from(original.active_case().0));
            match load.kind {
                MemberLoadKind::Point {
                    intensity,
                    position,
                    direction,
                } => {
                    assert_eq!(direction, LoadDirection::LocalY);
                    assert_eq!(intensity.to_bits(), (-2.0e3f64).to_bits());
                    assert_eq!(position.to_bits(), 0.5f64.to_bits());
                }
                ref other => panic!("expected a point load, got {other:?}"),
            }
        }

        let mut rebuilt = EditModel::new();
        let backward = apply_to_edit(&mut rebuilt, &v5).expect("apply");
        assert!(backward.is_empty(), "return trip is lossless: {backward:?}");
        let records = rebuilt.member_point_loads_all();
        assert_eq!(records.len(), 2, "must not merge co-located records");
        for (mid, load, case) in records {
            assert_eq!(*mid, member);
            assert_eq!(*case, original.active_case());
            assert_eq!(load.xi.to_bits(), 0.5f64.to_bits());
            assert_eq!(load.fx.to_bits(), 0.0f64.to_bits());
            assert_eq!(
                load.fy.to_bits(),
                (-2.0e3f64).to_bits(),
                "each record keeps its own value (never the sum)"
            );
            assert_eq!(load.fz.to_bits(), 0.0f64.to_bits());
        }
    }

    #[test]
    fn support_prescribed_values_and_spring_ids_cross_exactly() {
        let original = representative_model();
        let (model, forward) = to_model(&original);
        model.validate().expect("bridged model must validate");
        assert!(
            forward.is_empty(),
            "news fields are representable: {forward:?}"
        );

        // Node a: prescribed Ux = 0.005 on a restrained DOF.
        let node_a = model.node(V5NodeId::new(0)).unwrap();
        assert!(node_a.support.restrained[0]);
        assert_eq!(
            node_a.support.prescribed[0].to_bits(),
            0.005f64.to_bits(),
            "prescribed displacement is bit-exact"
        );
        // Node d: prescribed Uy = -0.002; free rotations stay free.
        let node_d = model.node(V5NodeId::new(3)).unwrap();
        assert_eq!(
            node_d.support.prescribed[1].to_bits(),
            (-0.002f64).to_bits()
        );
        assert!(!node_d.support.restrained[3]);

        // Springs keep their ids and can share a DOF.
        let node_b = model.node(V5NodeId::new(1)).unwrap();
        let springs: Vec<(u64, V5Dof, f64)> = node_b
            .support
            .springs
            .iter()
            .map(|spring| (spring.id.get(), spring.dof, spring.stiffness))
            .collect();
        assert_eq!(springs, vec![(0, V5Dof::Uy, 1.0e6), (1, V5Dof::Uy, 2.5e5)]);
        assert_eq!(node_b.support.springs_on(V5Dof::Uy).count(), 2);
        let node_c = model.node(V5NodeId::new(2)).unwrap();
        assert_eq!(
            node_c
                .support
                .springs
                .iter()
                .map(|spring| (spring.id.get(), spring.dof, spring.stiffness))
                .collect::<Vec<_>>(),
            vec![(2, V5Dof::Rz, 2.0e5)]
        );

        // Member orientation is the exact app vector, not a canonical unit
        // vector reconstructed from beta.
        for (v5, app) in model.members().iter().zip(original.members()) {
            assert_eq!(
                v5.ref_vec.map(|v| v.map(f64::to_bits)),
                Some(app.ref_vec.map(f64::to_bits)),
                "member {} ref_vec",
                app.id.0
            );
        }

        let mut rebuilt = EditModel::new();
        let backward = apply_to_edit(&mut rebuilt, &model).expect("apply");
        assert!(backward.is_empty(), "{backward:?}");
        assert_same_edit(&original, &rebuilt);
    }

    #[test]
    fn deduplicates_materials_and_sections() {
        // Build the members through the normal API, then **detach** them from
        // the default identity tables: this test targets the legacy
        // (no ids) fingerprint path, which must keep deduplicating.
        let mut seeded = EditModel::new();
        let a = seeded.add_node(0.0, 0.0, 0.0).unwrap();
        let b = seeded.add_node(1.0, 0.0, 0.0).unwrap();
        let c = seeded.add_node(2.0, 0.0, 0.0).unwrap();
        let d = seeded.add_node(3.0, 0.0, 0.0).unwrap();
        let m1 = seeded.add_member(a, b).unwrap();
        let m2 = seeded.add_member(b, c).unwrap();
        let m3 = seeded.add_member(c, d).unwrap();
        let mut members = seeded.members().to_vec();
        for member in &mut members {
            member.section_id = None;
            member.material_id = None;
        }
        let mut edit = EditModel::from_parts_single_case(
            seeded.nodes().to_vec(),
            members,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            seeded.next_node_id(),
            seeded.next_member_id(),
        );
        for member in [m1, m2, m3] {
            edit.set_member_section(member, 200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
                .unwrap();
        }

        let (model, _) = to_model(&edit);
        assert_eq!(model.materials().len(), 1, "one distinct (E, G, rho)");
        assert_eq!(model.sections().len(), 1, "one distinct (A, Iy, Iz, J)");
        let material_ids: Vec<MaterialId> = model
            .members()
            .iter()
            .map(|member| member.material)
            .collect();
        assert_eq!(material_ids[0], material_ids[1]);
        assert_eq!(material_ids[0], material_ids[2]);
        let section_ids: Vec<SectionId> = model
            .members()
            .iter()
            .map(|member| member.section)
            .collect();
        assert_eq!(section_ids[0], section_ids[1]);
        assert_eq!(section_ids[0], section_ids[2]);

        let material = model.material(material_ids[0]).unwrap();
        assert!(
            material.name.contains("E=") && material.name.contains("G="),
            "readable generated name: {}",
            material.name
        );
        assert_eq!(material.g, Some(80e9), "G must be explicit");

        // Differ only in J -> a second section, same material.
        edit.set_member_section(m3, 200e9, 80e9, 1e-3, 2e-6, 1e-6, 9e-6)
            .unwrap();
        let (model, _) = to_model(&edit);
        assert_eq!(model.sections().len(), 2, "J is part of section identity");
        assert_eq!(model.materials().len(), 1);
        assert_ne!(model.members()[2].section, model.members()[0].section);
        assert_eq!(model.members()[2].material, model.members()[0].material);

        // Differ only in E -> a second material.
        edit.set_member_section(m3, 210e9, 80e9, 1e-3, 2e-6, 1e-6, 9e-6)
            .unwrap();
        let (model, _) = to_model(&edit);
        assert_eq!(model.materials().len(), 2);
    }

    #[test]
    fn reports_unrepresentable_fields() {
        let mut edit = representative_model();
        // A two-node elastic link is now a first-class v5 entity.
        let id = edit
            .add_spring(
                NodeId(0),
                NodeId(1),
                structural_analysis::SpringStiffness::axial(1.0e6),
                [0.0, 0.0, 1.0],
            )
            .unwrap();
        // A scaled reference vector is now carried exactly, not canonicalised.
        edit.set_member_ref_vec(MemberId(0), [0.0, 0.0, 2.0])
            .unwrap();

        let (model, report) = to_model(&edit);
        assert!(
            !report
                .unrepresented
                .iter()
                .any(|entry| entry.field == "springs"),
            "links must not be reported as unrepresentable: {report:?}"
        );
        let connector = model.connector(structural_model::ConnectorId::new(id.0 as u64));
        assert_eq!(
            connector.map(|connector| connector.stiffness[0]),
            Some(1.0e6),
            "the link crossed into v5"
        );
        assert!(
            !report
                .unrepresented
                .iter()
                .any(|entry| entry.field == "member.ref_vec"),
            "ref_vec is exact now: {report:?}"
        );
        assert_eq!(
            model.members()[0].ref_vec,
            Some([0.0, 0.0, 2.0]),
            "the exact vector crossed into v5"
        );
        assert!(
            report.is_empty(),
            "the representative model has no app-only data left: {report:?}"
        );
    }

    #[test]
    fn return_trip_reports_v5_only_data() {
        let mut model = Model::new();
        let a = model.add_node(0.0, 0.0, 0.0);
        let b = model.add_node(1.0, 0.0, 0.0);
        let material = model.add_material("Steel", 200e9, 0.3, 7850.0);
        let section = model.add_section(
            "Custom",
            SectionShape::Database(DatabaseSection::new(
                "bridge",
                "Custom",
                SectionProperties::new(1e-3, 2e-6, 1e-6).with_torsion_constant(3e-6),
            )),
        );
        let member = model.add_member(a, b, section, material);
        model.edit_member(member, |member| {
            member.offsets = Some(structural_model::RigidEndOffsets {
                i: [0.1, 0.0, 0.0],
                j: [0.0, 0.1, 0.0],
            });
            member.releases = Some(EndReleases {
                i: [true, false, false, false, false, false],
                j: [false; 6],
            });
        });
        let case = model.add_load_case("DL", LoadCaseKind::Dead);
        model.add_combination("ENV", CombinationKind::Envelope, vec![(case, 1.0)]);
        model.add_member_load(
            member,
            case,
            MemberLoadKind::trapezoid(10.0, 20.0, LoadDirection::LocalX),
        );
        model.add_member_load(
            member,
            case,
            MemberLoadKind::uniform(5.0, LoadDirection::GlobalY),
        );
        model.add_story("Level 1", 3.0);
        model.add_node_spring(
            a,
            structural_model::Dof::Ux,
            1.0e6,
            Some("v5-only name".to_string()),
        );

        let mut edit = EditModel::new();
        let report = apply_to_edit(&mut edit, &model).expect("apply");
        for field in [
            "stories",
            "member_load.trapezoid",
            "member_load.direction",
            "ground_spring.name",
        ] {
            assert!(
                report
                    .unrepresented
                    .iter()
                    .any(|entry| entry.field == field),
                "missing report for {field}: {report:?}"
            );
        }
        // An envelope combination is **representable** now: its kind and its
        // case sources cross, so nothing about combinations is reported.
        assert!(
            report
                .unrepresented
                .iter()
                .all(|entry| !entry.field.starts_with("combination")),
            "envelope combinations must not be reported as unrepresented: {report:?}"
        );
        let combination = edit
            .combinations()
            .first()
            .expect("the envelope combination arrives");
        assert_eq!(combination.kind, AppCombinationKind::Envelope);
        assert_eq!(
            combination.envelope_sources,
            vec![EnvelopeSourceRef::Case(LoadCaseId(
                edit.load_cases()[0].id.0
            ))]
        );
        // The one remaining uniform load (local components) still arrives.
        assert_eq!(edit.member_uniform_loads_all().len(), 0);
        assert_eq!(edit.members().len(), 1);
        // Offsets are now represented — verify round-trip.
        let m = edit.members().first().expect("member");
        assert!((m.offsets[0] - 0.1).abs() < 1e-15);
        assert!((m.offsets[4] - 0.1).abs() < 1e-15);
    }

    #[test]
    fn non_database_section_is_a_hard_error() {
        let mut model = Model::new();
        let a = model.add_node(0.0, 0.0, 0.0);
        let b = model.add_node(1.0, 0.0, 0.0);
        let material = model.add_material("Steel", 200e9, 0.3, 7850.0);
        let section = model.add_section(
            "Poly",
            SectionShape::Polygon(structural_model::PolygonSection::new(
                vec![
                    Point2::new(0.0, 0.0),
                    Point2::new(1.0, 0.0),
                    Point2::new(0.0, 1.0),
                ],
                Vec::new(),
            )),
        );
        model.add_member(a, b, section, material);

        let mut edit = EditModel::new();
        let error = apply_to_edit(&mut edit, &model).unwrap_err();
        assert!(matches!(error, BridgeError::UnsupportedSection { .. }));
        assert!(error.to_string().contains("cannot be converted"));
    }

    #[test]
    fn database_section_without_j_is_a_hard_error() {
        let mut model = Model::new();
        let a = model.add_node(0.0, 0.0, 0.0);
        let b = model.add_node(1.0, 0.0, 0.0);
        let material = model.add_material("Steel", 200e9, 0.3, 7850.0);
        let section = model.add_section(
            "NoJ",
            SectionShape::Database(DatabaseSection::new(
                "bridge",
                "NoJ",
                SectionProperties::new(1e-3, 2e-6, 1e-6),
            )),
        );
        model.add_member(a, b, section, material);

        let mut edit = EditModel::new();
        let error = apply_to_edit(&mut edit, &model).unwrap_err();
        assert!(matches!(error, BridgeError::MissingTorsionConstant { .. }));
    }
}
