//! Model validation: structural errors and harmless warnings.
//!
//! [`Model::validate`] returns only errors. [`Model::validate_report`] also
//! returns warnings (unreferenced sections/materials/load cases) without
//! failing the model.

use crate::ZERO_LENGTH_TOLERANCE_M;
use crate::connector::Connector;
use crate::element::Member;
use crate::ids::{
    ConnectorId, LoadCaseId, LoadCombinationId, LoadId, MaterialId, MemberId, NodeId, SectionId,
    ShellId, SolidId, StoryId,
};
use crate::load::{CombinationKind, EnvelopeSource, LoadCombination};
use crate::loads::{MemberLoad, MemberLoadKind, NodalLoad, ShellLoad, SolidLoad};
use crate::model::Model;
use crate::node::{Dof, Node};
use crate::section::{Point2, Section, SectionProperties, SectionShape};
use crate::shell::{self, Shell};
use crate::solid::{self, SolidHex8, SolidTet4};
use std::collections::BTreeSet;
use std::fmt;

/// `sin(angle)` below this value means a member's reference vector is
/// effectively parallel to the member axis.  Matches the analysis crate.
const PARALLEL_REF_TOL: f64 = 1.0e-8;

/// Entity kinds used in validation errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityKind {
    Story,
    Node,
    Material,
    Section,
    Member,
    /// A flat four-node shell element.
    Shell,
    /// A solid continuum element (`Tet4` or `Hex8`); both kinds share one
    /// [`SolidId`] space.
    Solid,
    /// A two-node elastic connector.
    Connector,
    LoadCase,
    LoadCombination,
    /// A nodal, member, shell or solid load (all kinds share one id
    /// namespace).
    Load,
    /// A grounded spring on a node support.
    Spring,
}

impl fmt::Display for EntityKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = match self {
            EntityKind::Story => "story",
            EntityKind::Node => "node",
            EntityKind::Material => "material",
            EntityKind::Section => "section",
            EntityKind::Member => "member",
            EntityKind::Shell => "shell",
            EntityKind::Solid => "solid",
            EntityKind::Connector => "connector",
            EntityKind::LoadCase => "load case",
            EntityKind::LoadCombination => "load combination",
            EntityKind::Load => "load",
            EntityKind::Spring => "spring",
        };
        f.write_str(name)
    }
}

/// Severity of a validation finding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Severity {
    /// The model is invalid and must not be solved/persisted as valid.
    Error,
    /// Harmless but worth surfacing (e.g. an unused section).
    Warning,
}

/// A structured validation finding.
#[derive(Debug, Clone, PartialEq)]
pub enum ModelError {
    /// Two entities of the same kind share an id.
    DuplicateId { entity: EntityKind, id: u64 },
    /// A reference points at an entity that does not exist.
    DanglingReference {
        source: EntityKind,
        source_id: u64,
        target: EntityKind,
        target_id: u64,
        /// Field that carries the reference, e.g. `"section"` or `"terms"`.
        field: &'static str,
    },
    /// A member's start and end ids are the same.
    IdenticalEndNodes { member: MemberId, node: NodeId },
    /// Two distinct nodes coincident in space produce a zero-length member.
    ZeroLengthMember { member: MemberId, length: f64 },
    /// A shell lists the same node id more than once.
    DuplicateShellNode { shell: ShellId, node: NodeId },
    /// A shell's quad is geometrically unusable (coincident corners, zero
    /// area, collinear nodes, or a self-intersecting node order).
    InvalidShellGeometry {
        shell: ShellId,
        message: &'static str,
    },
    /// A shell's four nodes are not coplanar, so it cannot be projected onto
    /// its flat reference surface.
    WarpedShell {
        shell: ShellId,
        /// Largest out-of-plane node deviation, in metres.
        deviation: f64,
        /// Largest accepted deviation, in metres (`1e-6 ×` the diagonal).
        tolerance: f64,
    },
    /// A shell's thickness or shear correction factor is invalid.
    InvalidShellProperty {
        shell: ShellId,
        property: &'static str,
        value: f64,
    },
    /// A solid element lists the same node id more than once.
    DuplicateSolidNode { solid: SolidId, node: NodeId },
    /// A solid element's geometry is unusable: a degenerate or inverted
    /// `Tet4`, or an inverted `Hex8` (inward-wound face or non-positive
    /// centre Jacobian).
    InvalidSolidGeometry {
        solid: SolidId,
        message: &'static str,
    },
    /// A solid load's direction is the zero vector, so it cannot be
    /// normalised into a load axis.
    ZeroSolidLoadDirection { load: LoadId },
    /// A connector's start and end ids are the same.
    IdenticalConnectorEndNodes {
        connector: ConnectorId,
        node: NodeId,
    },
    /// A connector stiffness or reference-vector component is invalid.
    InvalidConnector {
        connector: ConnectorId,
        field: &'static str,
        value: f64,
    },
    /// Every stiffness component of a connector is zero.
    ZeroConnectorStiffness { connector: ConnectorId },
    /// A material property is non-positive or non-finite.
    InvalidMaterialProperty {
        material: MaterialId,
        property: &'static str,
        value: f64,
    },
    /// Poisson's ratio is outside the open interval `(-1, 0.5)`.
    InvalidMaterialPoisson { material: MaterialId, value: f64 },
    /// A required/optional section property is invalid.
    InvalidSectionProperty {
        section: SectionId,
        property: &'static str,
        value: f64,
    },
    /// A section's geometry is unusable (too few vertices, zero area, …).
    InvalidSectionGeometry {
        section: SectionId,
        message: &'static str,
    },
    /// A node coordinate is non-finite.
    InvalidNode {
        node: NodeId,
        field: &'static str,
        value: f64,
    },
    /// A nodal spring stiffness is non-positive or non-finite.
    InvalidSupport {
        node: NodeId,
        dof: &'static str,
        stiffness: f64,
    },
    /// A prescribed support displacement is non-finite.
    InvalidSupportDisplacement {
        node: NodeId,
        dof: &'static str,
        value: f64,
    },
    /// A non-zero prescribed displacement is set on an unrestrained DOF.
    PrescribedWithoutRestraint {
        node: NodeId,
        dof: &'static str,
        value: f64,
    },
    /// A story elevation is non-finite.
    InvalidStory { story: StoryId, elevation: f64 },
    /// A member scalar (beta, offset component) is non-finite.
    InvalidMemberProperty {
        member: MemberId,
        property: &'static str,
        value: f64,
    },
    /// A member reference vector is zero-length or parallel to the member
    /// axis.
    InvalidMemberRefVec {
        member: MemberId,
        message: &'static str,
    },
    /// A load-case scalar (currently self-weight factor) is invalid.
    InvalidLoadCase {
        load_case: LoadCaseId,
        field: &'static str,
        value: f64,
    },
    /// A combination factor is non-finite.
    InvalidLoadCombination {
        combination: LoadCombinationId,
        field: &'static str,
        value: f64,
    },
    /// A **linear** combination carries envelope sources; the two reference
    /// lists are mutually exclusive.
    EnvelopeSourcesOnLinear { combination: LoadCombinationId },
    /// An **envelope** combination carries linear terms; the two reference
    /// lists are mutually exclusive.
    TermsOnEnvelope { combination: LoadCombinationId },
    /// An envelope combination has no sources.
    EnvelopeWithoutSources { combination: LoadCombinationId },
    /// An envelope lists the same source more than once (a repeat can never
    /// change an extremum).
    DuplicateEnvelopeSource {
        combination: LoadCombinationId,
        source: EnvelopeSource,
    },
    /// An envelope lists itself as a source.
    SelfReferentialEnvelopeSource { combination: LoadCombinationId },
    /// An envelope source is another envelope; envelopes do not nest.
    NestedEnvelopeSource {
        combination: LoadCombinationId,
        nested: LoadCombinationId,
    },
    /// A load magnitude (nodal component or member intensity) is non-finite.
    InvalidLoad {
        load: LoadId,
        field: &'static str,
        value: f64,
    },
    /// A member point load's fractional position is non-finite or outside
    /// `[0, 1]`.
    InvalidPointLoadPosition { load: LoadId, position: f64 },
    /// A section is not referenced by any member (warning).
    UnusedSection { section: SectionId },
    /// A material is not referenced by any member (warning).
    UnusedMaterial { material: MaterialId },
    /// A load case is not referenced by any combination (warning).
    UnusedLoadCase { load_case: LoadCaseId },
}

impl ModelError {
    /// Whether this finding invalidates the model.
    pub fn severity(&self) -> Severity {
        match self {
            ModelError::UnusedSection { .. }
            | ModelError::UnusedMaterial { .. }
            | ModelError::UnusedLoadCase { .. } => Severity::Warning,
            _ => Severity::Error,
        }
    }
}

impl fmt::Display for ModelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ModelError::DuplicateId { entity, id } => {
                write!(f, "duplicate {entity} id {id}")
            }
            ModelError::DanglingReference {
                source,
                source_id,
                target,
                target_id,
                field,
            } => write!(
                f,
                "{source} {source_id} references missing {target} {target_id} in `{field}`"
            ),
            ModelError::IdenticalEndNodes { member, node } => {
                write!(f, "member {member} starts and ends at node {node}")
            }
            ModelError::ZeroLengthMember { member, length } => {
                write!(f, "member {member} has zero length ({length} m)")
            }
            ModelError::DuplicateShellNode { shell, node } => {
                write!(f, "shell {shell} lists node {node} more than once")
            }
            ModelError::InvalidShellGeometry { shell, message } => {
                write!(f, "shell {shell} has invalid geometry: {message}")
            }
            ModelError::WarpedShell {
                shell,
                deviation,
                tolerance,
            } => write!(
                f,
                "shell {shell} is warped: a node deviates {deviation:.3e} m from the element \
                 plane (tolerance {tolerance:.3e} m)"
            ),
            ModelError::InvalidShellProperty {
                shell,
                property,
                value,
            } => write!(f, "shell {shell} has invalid {property}: {value}"),
            ModelError::DuplicateSolidNode { solid, node } => {
                write!(f, "solid {solid} lists node {node} more than once")
            }
            ModelError::InvalidSolidGeometry { solid, message } => {
                write!(f, "solid {solid} has invalid geometry: {message}")
            }
            ModelError::ZeroSolidLoadDirection { load } => {
                write!(f, "solid load {load} has a zero direction vector")
            }
            ModelError::IdenticalConnectorEndNodes { connector, node } => {
                write!(f, "connector {connector} starts and ends at node {node}")
            }
            ModelError::InvalidConnector {
                connector,
                field,
                value,
            } => write!(f, "connector {connector} has invalid {field}: {value}"),
            ModelError::ZeroConnectorStiffness { connector } => write!(
                f,
                "connector {connector} has no stiffness (at least one component must be non-zero)"
            ),
            ModelError::InvalidMaterialProperty {
                material,
                property,
                value,
            } => write!(f, "material {material} has invalid {property}: {value}"),
            ModelError::InvalidMaterialPoisson { material, value } => write!(
                f,
                "material {material} has invalid Poisson's ratio {value} (must be in (-1, 0.5))"
            ),
            ModelError::InvalidSectionProperty {
                section,
                property,
                value,
            } => write!(f, "section {section} has invalid {property}: {value}"),
            ModelError::InvalidSectionGeometry { section, message } => {
                write!(f, "section {section} has invalid geometry: {message}")
            }
            ModelError::InvalidNode { node, field, value } => {
                write!(f, "node {node} has invalid {field}: {value}")
            }
            ModelError::InvalidSupport {
                node,
                dof,
                stiffness,
            } => write!(
                f,
                "node {node} has invalid spring stiffness at {dof}: {stiffness}"
            ),
            ModelError::InvalidSupportDisplacement { node, dof, value } => write!(
                f,
                "node {node} has non-finite prescribed displacement at {dof}: {value}"
            ),
            ModelError::PrescribedWithoutRestraint { node, dof, value } => write!(
                f,
                "node {node} prescribes {value} at {dof} without restraining that degree of freedom"
            ),
            ModelError::InvalidStory { story, elevation } => {
                write!(f, "story {story} has invalid elevation: {elevation}")
            }
            ModelError::InvalidMemberProperty {
                member,
                property,
                value,
            } => write!(f, "member {member} has invalid {property}: {value}"),
            ModelError::InvalidMemberRefVec { member, message } => {
                write!(f, "member {member} has invalid ref_vec: {message}")
            }
            ModelError::InvalidLoadCase {
                load_case,
                field,
                value,
            } => write!(f, "load case {load_case} has invalid {field}: {value}"),
            ModelError::InvalidLoadCombination {
                combination,
                field,
                value,
            } => write!(
                f,
                "load combination {combination} has invalid {field}: {value}"
            ),
            ModelError::EnvelopeSourcesOnLinear { combination } => write!(
                f,
                "load combination {combination} is linear but lists envelope sources"
            ),
            ModelError::TermsOnEnvelope { combination } => write!(
                f,
                "load combination {combination} is an envelope but lists linear terms"
            ),
            ModelError::EnvelopeWithoutSources { combination } => write!(
                f,
                "load combination {combination} is an envelope with no sources"
            ),
            ModelError::DuplicateEnvelopeSource {
                combination,
                source,
            } => write!(
                f,
                "load combination {combination} lists envelope source {source} more than once"
            ),
            ModelError::SelfReferentialEnvelopeSource { combination } => write!(
                f,
                "load combination {combination} is an envelope that lists itself as a source"
            ),
            ModelError::NestedEnvelopeSource {
                combination,
                nested,
            } => write!(
                f,
                "load combination {combination} is an envelope whose source combination {nested} is also an envelope"
            ),
            ModelError::InvalidLoad { load, field, value } => {
                write!(f, "load {load} has invalid {field}: {value}")
            }
            ModelError::InvalidPointLoadPosition { load, position } => write!(
                f,
                "member load {load} has point position {position} outside [0, 1]"
            ),
            ModelError::UnusedSection { section } => {
                write!(f, "section {section} is not referenced by any member")
            }
            ModelError::UnusedMaterial { material } => {
                write!(
                    f,
                    "material {material} is not referenced by any member, shell or solid"
                )
            }
            ModelError::UnusedLoadCase { load_case } => {
                write!(
                    f,
                    "load case {load_case} is not referenced by any combination"
                )
            }
        }
    }
}

impl std::error::Error for ModelError {}

/// Errors and warnings produced by [`Model::validate_report`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ValidationReport {
    /// Findings that make the model invalid.
    pub errors: Vec<ModelError>,
    /// Harmless findings.
    pub warnings: Vec<ModelError>,
}

impl ValidationReport {
    /// True when there are no errors (warnings are allowed).
    pub fn is_valid(&self) -> bool {
        self.errors.is_empty()
    }
}

impl Model {
    /// Validates the model, returning all structural errors.
    ///
    /// Warnings do not cause an error result; use [`Model::validate_report`] to
    /// inspect them.
    pub fn validate(&self) -> Result<(), Vec<ModelError>> {
        let report = self.validate_report();
        if report.errors.is_empty() {
            Ok(())
        } else {
            Err(report.errors)
        }
    }

    /// Validates the model and returns errors and warnings separately.
    pub fn validate_report(&self) -> ValidationReport {
        let mut report = ValidationReport::default();

        report_duplicates(
            self.stories().iter().map(|story| story.id.0),
            EntityKind::Story,
            &mut report.errors,
        );
        report_duplicates(
            self.nodes().iter().map(|node| node.id.0),
            EntityKind::Node,
            &mut report.errors,
        );
        report_duplicates(
            self.materials().iter().map(|material| material.id.0),
            EntityKind::Material,
            &mut report.errors,
        );
        report_duplicates(
            self.sections().iter().map(|section| section.id.0),
            EntityKind::Section,
            &mut report.errors,
        );
        report_duplicates(
            self.members().iter().map(|member| member.id.0),
            EntityKind::Member,
            &mut report.errors,
        );
        report_duplicates(
            self.shells().iter().map(|shell| shell.id.0),
            EntityKind::Shell,
            &mut report.errors,
        );
        // Both solid kinds share one id space, so a duplicate across kinds is
        // an error just like a duplicate within one collection.
        report_duplicates(
            self.solid_tet4s()
                .iter()
                .map(|solid| solid.id.0)
                .chain(self.solid_hex8s().iter().map(|solid| solid.id.0)),
            EntityKind::Solid,
            &mut report.errors,
        );
        report_duplicates(
            self.connectors().iter().map(|connector| connector.id.0),
            EntityKind::Connector,
            &mut report.errors,
        );
        report_duplicates(
            self.load_cases().iter().map(|case| case.id.0),
            EntityKind::LoadCase,
            &mut report.errors,
        );
        report_duplicates(
            self.load_combinations()
                .iter()
                .map(|combination| combination.id.0),
            EntityKind::LoadCombination,
            &mut report.errors,
        );
        report_duplicates(
            self.loads().ids().map(|id| id.get()),
            EntityKind::Load,
            &mut report.errors,
        );
        // Spring ids are model-wide, so a duplicate anywhere is an error (this
        // also covers duplicates within one node's support).
        report_duplicates(
            self.nodes()
                .iter()
                .flat_map(|node| node.support.springs.iter().map(|spring| spring.id.0)),
            EntityKind::Spring,
            &mut report.errors,
        );

        for story in self.stories() {
            if !story.elevation.is_finite() {
                report.errors.push(ModelError::InvalidStory {
                    story: story.id,
                    elevation: story.elevation,
                });
            }
        }

        for node in self.nodes() {
            validate_node(self, node, &mut report.errors);
        }

        for material in self.materials() {
            if !material.e.is_finite() || material.e <= 0.0 {
                report.errors.push(ModelError::InvalidMaterialProperty {
                    material: material.id,
                    property: "E",
                    value: material.e,
                });
            }
            if !material.nu.is_finite() || material.nu <= -1.0 || material.nu >= 0.5 {
                report.errors.push(ModelError::InvalidMaterialPoisson {
                    material: material.id,
                    value: material.nu,
                });
            }
            if !material.rho.is_finite() || material.rho < 0.0 {
                report.errors.push(ModelError::InvalidMaterialProperty {
                    material: material.id,
                    property: "rho",
                    value: material.rho,
                });
            }
            if let Some(g) = material.g {
                if !g.is_finite() || g <= 0.0 {
                    report.errors.push(ModelError::InvalidMaterialProperty {
                        material: material.id,
                        property: "G",
                        value: g,
                    });
                }
            }
            if !material.thermal_expansion.is_finite() {
                report.errors.push(ModelError::InvalidMaterialProperty {
                    material: material.id,
                    property: "thermal_expansion",
                    value: material.thermal_expansion,
                });
            }
        }

        for section in self.sections() {
            validate_section(section, &mut report.errors);
        }

        for member in self.members() {
            validate_member(self, member, &mut report.errors);
        }

        for shell in self.shells() {
            validate_shell(self, shell, &mut report.errors);
        }

        for solid in self.solid_tet4s() {
            validate_solid_tet4(self, solid, &mut report.errors);
        }
        for solid in self.solid_hex8s() {
            validate_solid_hex8(self, solid, &mut report.errors);
        }

        for connector in self.connectors() {
            validate_connector(self, connector, &mut report.errors);
        }

        for case in self.load_cases() {
            if let Some(self_weight) = case.self_weight {
                if !self_weight.is_finite() || self_weight < 0.0 {
                    report.errors.push(ModelError::InvalidLoadCase {
                        load_case: case.id,
                        field: "self_weight",
                        value: self_weight,
                    });
                }
            }
        }

        for combination in self.load_combinations() {
            for (case, factor) in &combination.terms {
                if self.load_case(*case).is_none() {
                    report.errors.push(ModelError::DanglingReference {
                        source: EntityKind::LoadCombination,
                        source_id: combination.id.0,
                        target: EntityKind::LoadCase,
                        target_id: case.0,
                        field: "terms",
                    });
                }
                if !factor.is_finite() {
                    report.errors.push(ModelError::InvalidLoadCombination {
                        combination: combination.id,
                        field: "factor",
                        value: *factor,
                    });
                }
            }
            validate_combination_sources(self, combination, &mut report.errors);
        }

        for load in self.nodal_loads() {
            validate_nodal_load(self, load, &mut report.errors);
        }
        for load in self.member_loads() {
            validate_member_load(self, load, &mut report.errors);
        }
        for load in self.shell_loads() {
            validate_shell_load(self, load, &mut report.errors);
        }
        for load in self.solid_loads() {
            validate_solid_load(self, load, &mut report.errors);
        }

        let used_sections: BTreeSet<SectionId> =
            self.members().iter().map(|member| member.section).collect();
        let used_materials: BTreeSet<MaterialId> = self
            .members()
            .iter()
            .map(|member| member.material)
            .chain(self.shells().iter().map(|shell| shell.material))
            .chain(
                self.solid_tet4s()
                    .iter()
                    .map(|solid| solid.material)
                    .chain(self.solid_hex8s().iter().map(|solid| solid.material)),
            )
            .collect();
        let used_cases: BTreeSet<LoadCaseId> = self
            .load_combinations()
            .iter()
            .flat_map(|combination| {
                combination.terms.iter().map(|(case, _)| *case).chain(
                    combination
                        .envelope_sources
                        .iter()
                        .filter_map(|source| match source {
                            EnvelopeSource::Case(case) => Some(*case),
                            EnvelopeSource::Combination(_) => None,
                        }),
                )
            })
            .collect();

        for section in self.sections() {
            if !used_sections.contains(&section.id) {
                report.warnings.push(ModelError::UnusedSection {
                    section: section.id,
                });
            }
        }
        for material in self.materials() {
            if !used_materials.contains(&material.id) {
                report.warnings.push(ModelError::UnusedMaterial {
                    material: material.id,
                });
            }
        }
        for case in self.load_cases() {
            if !used_cases.contains(&case.id) {
                report
                    .warnings
                    .push(ModelError::UnusedLoadCase { load_case: case.id });
            }
        }

        report
    }
}

fn report_duplicates(
    ids: impl IntoIterator<Item = u64>,
    entity: EntityKind,
    errors: &mut Vec<ModelError>,
) {
    let mut seen = BTreeSet::new();
    for id in ids {
        if !seen.insert(id) {
            errors.push(ModelError::DuplicateId { entity, id });
        }
    }
}

fn validate_combination_sources(
    model: &Model,
    combination: &LoadCombination,
    errors: &mut Vec<ModelError>,
) {
    match combination.kind {
        CombinationKind::Linear => {
            if !combination.envelope_sources.is_empty() {
                errors.push(ModelError::EnvelopeSourcesOnLinear {
                    combination: combination.id,
                });
            }
        }
        CombinationKind::Envelope => {
            if !combination.terms.is_empty() {
                errors.push(ModelError::TermsOnEnvelope {
                    combination: combination.id,
                });
            }
            if combination.envelope_sources.is_empty() {
                errors.push(ModelError::EnvelopeWithoutSources {
                    combination: combination.id,
                });
            }
            let mut seen = BTreeSet::new();
            for source in &combination.envelope_sources {
                if !seen.insert(*source) {
                    errors.push(ModelError::DuplicateEnvelopeSource {
                        combination: combination.id,
                        source: *source,
                    });
                    continue;
                }
                match *source {
                    EnvelopeSource::Case(case) => {
                        if model.load_case(case).is_none() {
                            errors.push(ModelError::DanglingReference {
                                source: EntityKind::LoadCombination,
                                source_id: combination.id.0,
                                target: EntityKind::LoadCase,
                                target_id: case.0,
                                field: "envelope_sources",
                            });
                        }
                    }
                    EnvelopeSource::Combination(other) => {
                        if other == combination.id {
                            errors.push(ModelError::SelfReferentialEnvelopeSource {
                                combination: combination.id,
                            });
                        } else if let Some(target) = model.load_combination(other) {
                            if target.kind == CombinationKind::Envelope {
                                errors.push(ModelError::NestedEnvelopeSource {
                                    combination: combination.id,
                                    nested: other,
                                });
                            }
                        } else {
                            errors.push(ModelError::DanglingReference {
                                source: EntityKind::LoadCombination,
                                source_id: combination.id.0,
                                target: EntityKind::LoadCombination,
                                target_id: other.0,
                                field: "envelope_sources",
                            });
                        }
                    }
                }
            }
        }
    }
}

fn validate_node(model: &Model, node: &Node, errors: &mut Vec<ModelError>) {
    for (field, value) in [("x", node.x), ("y", node.y), ("z", node.z)] {
        if !value.is_finite() {
            errors.push(ModelError::InvalidNode {
                node: node.id,
                field,
                value,
            });
        }
    }
    if let Some(story) = node.story {
        if model.story(story).is_none() {
            errors.push(ModelError::DanglingReference {
                source: EntityKind::Node,
                source_id: node.id.0,
                target: EntityKind::Story,
                target_id: story.0,
                field: "story",
            });
        }
    }
    for dof in Dof::ALL {
        let prescribed = node.support.prescribed(dof);
        if !prescribed.is_finite() {
            errors.push(ModelError::InvalidSupportDisplacement {
                node: node.id,
                dof: dof.name(),
                value: prescribed,
            });
        } else if prescribed != 0.0 && !node.support.is_restrained(dof) {
            errors.push(ModelError::PrescribedWithoutRestraint {
                node: node.id,
                dof: dof.name(),
                value: prescribed,
            });
        }
    }
    for spring in &node.support.springs {
        if !spring.stiffness.is_finite() || spring.stiffness <= 0.0 {
            errors.push(ModelError::InvalidSupport {
                node: node.id,
                dof: spring.dof.name(),
                stiffness: spring.stiffness,
            });
        }
    }
}

fn validate_member(model: &Model, member: &Member, errors: &mut Vec<ModelError>) {
    if model.section(member.section).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Member,
            source_id: member.id.0,
            target: EntityKind::Section,
            target_id: member.section.0,
            field: "section",
        });
    }
    if let Some(sj_id) = member.section_j {
        if model.section(sj_id).is_none() {
            errors.push(ModelError::DanglingReference {
                source: EntityKind::Member,
                source_id: member.id.0,
                target: EntityKind::Section,
                target_id: sj_id.0,
                field: "section_j",
            });
        }
    }
    if model.material(member.material).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Member,
            source_id: member.id.0,
            target: EntityKind::Material,
            target_id: member.material.0,
            field: "material",
        });
    }

    let start = model.node(member.start);
    let end = model.node(member.end);
    if start.is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Member,
            source_id: member.id.0,
            target: EntityKind::Node,
            target_id: member.start.0,
            field: "start",
        });
    }
    if end.is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Member,
            source_id: member.id.0,
            target: EntityKind::Node,
            target_id: member.end.0,
            field: "end",
        });
    }

    if member.start == member.end {
        errors.push(ModelError::IdenticalEndNodes {
            member: member.id,
            node: member.start,
        });
    } else if let (Some(start), Some(end)) = (start, end) {
        let length = member.length(start, end);
        if !length.is_finite() || length <= ZERO_LENGTH_TOLERANCE_M {
            errors.push(ModelError::ZeroLengthMember {
                member: member.id,
                length,
            });
        }
    }

    if !member.beta.is_finite() {
        errors.push(ModelError::InvalidMemberProperty {
            member: member.id,
            property: "beta",
            value: member.beta,
        });
    }

    if let Some(ref_vec) = member.ref_vec {
        let mut finite = true;
        for (index, value) in ref_vec.iter().enumerate() {
            if !value.is_finite() {
                errors.push(ModelError::InvalidMemberProperty {
                    member: member.id,
                    property: ["ref_vec.x", "ref_vec.y", "ref_vec.z"][index],
                    value: *value,
                });
                finite = false;
            }
        }
        if finite {
            let norm = ref_vec[0].hypot(ref_vec[1]).hypot(ref_vec[2]);
            if norm == 0.0 {
                errors.push(ModelError::InvalidMemberRefVec {
                    member: member.id,
                    message: "reference vector must be non-zero",
                });
            } else if let (Some(start), Some(end)) = (start, end) {
                let axis = [end.x - start.x, end.y - start.y, end.z - start.z];
                let length = axis[0].hypot(axis[1]).hypot(axis[2]);
                if length.is_finite() && length > ZERO_LENGTH_TOLERANCE_M {
                    let cross = [
                        axis[1] * ref_vec[2] - axis[2] * ref_vec[1],
                        axis[2] * ref_vec[0] - axis[0] * ref_vec[2],
                        axis[0] * ref_vec[1] - axis[1] * ref_vec[0],
                    ];
                    let sin_angle = cross[0].hypot(cross[1]).hypot(cross[2]) / (length * norm);
                    if sin_angle < PARALLEL_REF_TOL {
                        errors.push(ModelError::InvalidMemberRefVec {
                            member: member.id,
                            message: "reference vector is parallel to the member axis",
                        });
                    }
                }
            }
        }
    }

    if let Some(offsets) = member.offsets {
        for value in offsets.i {
            if !value.is_finite() {
                errors.push(ModelError::InvalidMemberProperty {
                    member: member.id,
                    property: "offsets.i",
                    value,
                });
            }
        }
        for value in offsets.j {
            if !value.is_finite() {
                errors.push(ModelError::InvalidMemberProperty {
                    member: member.id,
                    property: "offsets.j",
                    value,
                });
            }
        }
    }
}

fn validate_shell(model: &Model, shell: &Shell, errors: &mut Vec<ModelError>) {
    // ── References ────────────────────────────────────────────────────
    let fields = ["nodes[0]", "nodes[1]", "nodes[2]", "nodes[3]"];
    let mut corners: [Option<[f64; 3]>; 4] = [None; 4];
    for (index, node) in shell.nodes.iter().enumerate() {
        match model.node(*node) {
            Some(found) => corners[index] = Some([found.x, found.y, found.z]),
            None => errors.push(ModelError::DanglingReference {
                source: EntityKind::Shell,
                source_id: shell.id.0,
                target: EntityKind::Node,
                target_id: node.0,
                field: fields[index],
            }),
        }
    }
    if model.material(shell.material).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Shell,
            source_id: shell.id.0,
            target: EntityKind::Material,
            target_id: shell.material.0,
            field: "material",
        });
    }

    // ── Distinct nodes ────────────────────────────────────────────────
    if !shell.nodes_are_distinct() {
        let mut seen = BTreeSet::new();
        for node in shell.nodes {
            if !seen.insert(node) {
                errors.push(ModelError::DuplicateShellNode {
                    shell: shell.id,
                    node,
                });
            }
        }
    }

    // ── Scalars ───────────────────────────────────────────────────────
    if !shell.thickness.is_finite() || shell.thickness <= 0.0 {
        errors.push(ModelError::InvalidShellProperty {
            shell: shell.id,
            property: "thickness",
            value: shell.thickness,
        });
    }
    if !shell.shear_correction.is_finite()
        || shell.shear_correction <= 0.0
        || shell.shear_correction > 1.0
    {
        errors.push(ModelError::InvalidShellProperty {
            shell: shell.id,
            property: "shear_correction",
            value: shell.shear_correction,
        });
    }

    // ── Geometry (only with all four corners present) ─────────────────
    let [Some(p0), Some(p1), Some(p2), Some(p3)] = corners else {
        return;
    };
    let coords = [p0, p1, p2, p3];

    // The flat-shell formulation projects the undeformed quad onto one plane,
    // so a warped quad is rejected instead of being silently flattened.
    let (deviation, tolerance) = shell::quad_coplanarity(&coords);
    if deviation > tolerance {
        errors.push(ModelError::WarpedShell {
            shell: shell.id,
            deviation,
            tolerance,
        });
        // The remaining checks assume a plane; a warped quad already fails.
        return;
    }

    if let Err(message) = shell::validate_quad_geometry(&coords) {
        errors.push(ModelError::InvalidShellGeometry {
            shell: shell.id,
            message,
        });
    }
}

/// Shared reference/distinctness validation for a solid element of either
/// kind: every node must exist, the material must exist, and no node may be
/// listed twice.
fn validate_solid_references(
    model: &Model,
    id: SolidId,
    nodes: &[NodeId],
    material: MaterialId,
    distinct: bool,
    errors: &mut Vec<ModelError>,
) {
    for (index, node) in nodes.iter().enumerate() {
        if model.node(*node).is_none() {
            errors.push(ModelError::DanglingReference {
                source: EntityKind::Solid,
                source_id: id.0,
                target: EntityKind::Node,
                target_id: node.0,
                field: [
                    "nodes[0]", "nodes[1]", "nodes[2]", "nodes[3]", "nodes[4]", "nodes[5]",
                    "nodes[6]", "nodes[7]",
                ][index],
            });
        }
    }
    if model.material(material).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Solid,
            source_id: id.0,
            target: EntityKind::Material,
            target_id: material.0,
            field: "material",
        });
    }
    if !distinct {
        let mut seen = BTreeSet::new();
        for node in nodes {
            if !seen.insert(*node) {
                errors.push(ModelError::DuplicateSolidNode {
                    solid: id,
                    node: *node,
                });
            }
        }
    }
}

/// Coordinates of a solid's nodes in element order, or `None` when any node
/// is missing (the geometry check is skipped then).
fn solid_coords(model: &Model, nodes: &[NodeId]) -> Option<Vec<[f64; 3]>> {
    let mut coords = Vec::with_capacity(nodes.len());
    for node in nodes {
        let found = model.node(*node)?;
        coords.push([found.x, found.y, found.z]);
    }
    Some(coords)
}

fn validate_solid_tet4(model: &Model, solid: &SolidTet4, errors: &mut Vec<ModelError>) {
    validate_solid_references(
        model,
        solid.id,
        &solid.nodes,
        solid.material,
        solid.nodes_are_distinct(),
        errors,
    );
    // Geometry only with all four corners present.
    let Some(coords) = solid_coords(model, &solid.nodes) else {
        return;
    };
    let coords: [[f64; 3]; 4] = [coords[0], coords[1], coords[2], coords[3]];
    if let Err(message) = solid::validate_tet4_geometry(&coords) {
        errors.push(ModelError::InvalidSolidGeometry {
            solid: solid.id,
            message,
        });
    }
}

fn validate_solid_hex8(model: &Model, solid: &SolidHex8, errors: &mut Vec<ModelError>) {
    validate_solid_references(
        model,
        solid.id,
        &solid.nodes,
        solid.material,
        solid.nodes_are_distinct(),
        errors,
    );
    // Geometry only with all eight corners present.
    let Some(coords) = solid_coords(model, &solid.nodes) else {
        return;
    };
    let coords: [[f64; 3]; 8] = std::array::from_fn(|index| coords[index]);
    if let Err(message) = solid::validate_hex8_geometry(&coords) {
        errors.push(ModelError::InvalidSolidGeometry {
            solid: solid.id,
            message,
        });
    }
}

fn validate_solid_load(model: &Model, load: &SolidLoad, errors: &mut Vec<ModelError>) {
    if !model.has_solid(load.solid) {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Load,
            source_id: load.id.0,
            target: EntityKind::Solid,
            target_id: load.solid.0,
            field: "solid",
        });
    }
    if model.load_case(load.case).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Load,
            source_id: load.id.0,
            target: EntityKind::LoadCase,
            target_id: load.case.0,
            field: "case",
        });
    }
    for (field, value) in [
        ("direction[0]", load.direction[0]),
        ("direction[1]", load.direction[1]),
        ("direction[2]", load.direction[2]),
    ] {
        if !value.is_finite() {
            errors.push(ModelError::InvalidLoad {
                load: load.id,
                field,
                value,
            });
        }
    }
    // A zero direction cannot be normalised into a load axis (a non-finite
    // component is already reported above).
    if load.direction.iter().all(|value| value.is_finite())
        && load.direction[0] == 0.0
        && load.direction[1] == 0.0
        && load.direction[2] == 0.0
    {
        errors.push(ModelError::ZeroSolidLoadDirection { load: load.id });
    }
    check_finite_load(load.id, "magnitude", load.magnitude, errors);
}

fn validate_connector(model: &Model, connector: &Connector, errors: &mut Vec<ModelError>) {
    if model.node(connector.start).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Connector,
            source_id: connector.id.0,
            target: EntityKind::Node,
            target_id: connector.start.0,
            field: "start",
        });
    }
    if model.node(connector.end).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Connector,
            source_id: connector.id.0,
            target: EntityKind::Node,
            target_id: connector.end.0,
            field: "end",
        });
    }
    if connector.start == connector.end {
        errors.push(ModelError::IdenticalConnectorEndNodes {
            connector: connector.id,
            node: connector.start,
        });
    }

    for (field, value) in connector.stiffness_components() {
        if !value.is_finite() || value < 0.0 {
            errors.push(ModelError::InvalidConnector {
                connector: connector.id,
                field,
                value,
            });
        }
    }
    if connector.stiffness.iter().all(|value| *value == 0.0) {
        errors.push(ModelError::ZeroConnectorStiffness {
            connector: connector.id,
        });
    }

    for (index, value) in connector.ref_vec.iter().enumerate() {
        if !value.is_finite() {
            errors.push(ModelError::InvalidConnector {
                connector: connector.id,
                field: ["ref_vec.x", "ref_vec.y", "ref_vec.z"][index],
                value: *value,
            });
        }
    }
}

fn validate_nodal_load(model: &Model, load: &NodalLoad, errors: &mut Vec<ModelError>) {
    if model.node(load.node).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Load,
            source_id: load.id.0,
            target: EntityKind::Node,
            target_id: load.node.0,
            field: "node",
        });
    }
    if model.load_case(load.case).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Load,
            source_id: load.id.0,
            target: EntityKind::LoadCase,
            target_id: load.case.0,
            field: "case",
        });
    }
    for (field, value) in [
        ("Fx", load.values[0]),
        ("Fy", load.values[1]),
        ("Fz", load.values[2]),
        ("Mx", load.values[3]),
        ("My", load.values[4]),
        ("Mz", load.values[5]),
    ] {
        if !value.is_finite() {
            errors.push(ModelError::InvalidLoad {
                load: load.id,
                field,
                value,
            });
        }
    }
}

fn validate_member_load(model: &Model, load: &MemberLoad, errors: &mut Vec<ModelError>) {
    if model.member(load.member).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Load,
            source_id: load.id.0,
            target: EntityKind::Member,
            target_id: load.member.0,
            field: "member",
        });
    }
    if model.load_case(load.case).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Load,
            source_id: load.id.0,
            target: EntityKind::LoadCase,
            target_id: load.case.0,
            field: "case",
        });
    }

    match &load.kind {
        MemberLoadKind::Uniform { intensity, .. } => {
            check_finite_load(load.id, "intensity", *intensity, errors);
        }
        MemberLoadKind::Trapezoid { start, end, .. } => {
            check_finite_load(load.id, "start", *start, errors);
            check_finite_load(load.id, "end", *end, errors);
        }
        MemberLoadKind::Point {
            intensity,
            position,
            ..
        } => {
            check_finite_load(load.id, "intensity", *intensity, errors);
            if !(0.0..=1.0).contains(position) {
                errors.push(ModelError::InvalidPointLoadPosition {
                    load: load.id,
                    position: *position,
                });
            }
        }
        MemberLoadKind::Temperature {
            delta_t,
            grad_y,
            grad_z,
        } => {
            check_finite_load(load.id, "delta_t", *delta_t, errors);
            check_finite_load(load.id, "grad_y", *grad_y, errors);
            check_finite_load(load.id, "grad_z", *grad_z, errors);
        }
    }
}

fn validate_shell_load(model: &Model, load: &ShellLoad, errors: &mut Vec<ModelError>) {
    if model.shell(load.shell).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Load,
            source_id: load.id.0,
            target: EntityKind::Shell,
            target_id: load.shell.0,
            field: "shell",
        });
    }
    if model.load_case(load.case).is_none() {
        errors.push(ModelError::DanglingReference {
            source: EntityKind::Load,
            source_id: load.id.0,
            target: EntityKind::LoadCase,
            target_id: load.case.0,
            field: "case",
        });
    }
    check_finite_load(load.id, "pressure", load.pressure, errors);
}

fn check_finite_load(load: LoadId, field: &'static str, value: f64, errors: &mut Vec<ModelError>) {
    if !value.is_finite() {
        errors.push(ModelError::InvalidLoad { load, field, value });
    }
}

fn validate_section(section: &Section, errors: &mut Vec<ModelError>) {
    match &section.shape {
        SectionShape::Database(database) => {
            validate_required_properties(section.id, &database.properties, errors);
        }
        SectionShape::Parametric(shape) => {
            for (property, value) in shape.dimensions() {
                check_positive(section.id, property, value, errors);
            }
        }
        SectionShape::Polygon(polygon) => {
            validate_polygon(section.id, polygon, errors);
        }
    }
}

fn validate_required_properties(
    section_id: SectionId,
    properties: &SectionProperties,
    errors: &mut Vec<ModelError>,
) {
    check_positive(section_id, "area", properties.area, errors);
    check_positive(section_id, "iy", properties.iy, errors);
    check_positive(section_id, "iz", properties.iz, errors);

    if let Some(j) = properties.j {
        check_positive(section_id, "j", j, errors);
    }
    if let Some(cw) = properties.cw {
        if !cw.is_finite() || cw < 0.0 {
            errors.push(ModelError::InvalidSectionProperty {
                section: section_id,
                property: "cw",
                value: cw,
            });
        }
    }
    if let Some(asy) = properties.asy {
        check_positive(section_id, "asy", asy, errors);
    }
    if let Some(asz) = properties.asz {
        check_positive(section_id, "asz", asz, errors);
    }
}

fn check_positive(
    section: SectionId,
    property: &'static str,
    value: f64,
    errors: &mut Vec<ModelError>,
) {
    if !value.is_finite() || value <= 0.0 {
        errors.push(ModelError::InvalidSectionProperty {
            section,
            property,
            value,
        });
    }
}

fn validate_polygon(
    section: SectionId,
    polygon: &crate::section::PolygonSection,
    errors: &mut Vec<ModelError>,
) {
    if polygon.outer.len() < 3 {
        errors.push(ModelError::InvalidSectionGeometry {
            section,
            message: "outer ring must have at least 3 vertices",
        });
    } else if !points_are_finite(&polygon.outer) {
        errors.push(ModelError::InvalidSectionGeometry {
            section,
            message: "outer ring coordinates must be finite",
        });
    } else if polygon_area(&polygon.outer) <= f64::EPSILON {
        errors.push(ModelError::InvalidSectionGeometry {
            section,
            message: "outer ring has zero area",
        });
    }

    for hole in &polygon.holes {
        if hole.len() < 3 {
            errors.push(ModelError::InvalidSectionGeometry {
                section,
                message: "hole must have at least 3 vertices",
            });
        } else if !points_are_finite(hole) {
            errors.push(ModelError::InvalidSectionGeometry {
                section,
                message: "hole coordinates must be finite",
            });
        } else if polygon_area(hole) <= f64::EPSILON {
            errors.push(ModelError::InvalidSectionGeometry {
                section,
                message: "hole has zero area",
            });
        }
    }
}

fn points_are_finite(points: &[Point2]) -> bool {
    points
        .iter()
        .all(|point| point.x.is_finite() && point.y.is_finite())
}

fn polygon_area(points: &[Point2]) -> f64 {
    if points.len() < 3 {
        return 0.0;
    }
    let mut twice_area = 0.0;
    for index in 0..points.len() {
        let current = points[index];
        let next = points[(index + 1) % points.len()];
        twice_area += current.x * next.y - next.x * current.y;
    }
    (twice_area * 0.5).abs()
}
