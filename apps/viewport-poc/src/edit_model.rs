//! Editable structural model with stable IDs.
//!
//! This module provides an editable representation of a structural model
//! that uses stable identifiers (`NodeId`, `MemberId`) independent of Vec
//! indices.  It converts to [`FrameModel3D`] for analysis via
//! [`EditModel::to_frame_model`].
//!
//! All mutation operations validate the complete operation before applying
//! any change — a failed operation leaves the model untouched.

use std::collections::HashMap;

use structural_analysis::{
    Dof3D, EndReleases3D, FrameModel3D, FrameSection3D, NodeDofSet, RigidEndOffsets3D,
    SelfWeightStatus, SolidMaterial, SpringStiffness,
};
use structural_model::{MaterialId, SectionId};

/// Tolerance for detecting near-parallel reference vectors.
///
/// Matches `frame3d::PARALLEL_TOL` — `sin(angle) < 1e-8` means the
/// reference vector is effectively parallel to the member axis.
const PARALLEL_TOL: f64 = 1e-8;

/// Default Mindlin shear correction factor for a new shell (`5/6`).
///
/// Taken from the schema so the app and the model cannot drift apart.
const SHELL_DEFAULT_SHEAR: f64 = structural_model::DEFAULT_SHEAR_CORRECTION;

// ── Identifiers ────────────────────────────────────────────────────────

/// Stable node identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct NodeId(pub u32);

/// Stable member identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MemberId(pub u32);

/// Stable connector identifier (elastic link or grounded spring).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ConnectorId(pub u32);

/// Stable shell identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ShellId(pub u32);

/// Stable solid identifier.
///
/// `Tet4` and `Hex8` solids share one id space (as in schema v5 and the
/// analysis core), so a `SolidId` always names exactly one element.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SolidId(pub u32);

/// Which continuum element a [`SolidId`] names.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EditSolidKind {
    /// Four-node tetrahedron.
    Tet4,
    /// Eight-node hexahedron.
    Hex8,
}

/// Stable load-case / load-combination identifier.
///
/// Load combinations live in their own ID space (`u32` values starting at 0)
/// but share this type: exactly one of them can be the *active result
/// selection*, never both.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LoadCaseId(pub u32);

/// Stable construction-stage identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ConstructionStageId(pub u32);

/// One construction stage in a staged-construction analysis.
///
/// `active_members` is **cumulative**: it lists every member that exists at
/// this stage (including members built in earlier stages).  Members not in
/// this set are excluded from the stiffness matrix for this stage.  The
/// load cases in `load_cases` are solved with this stage's stiffness and
/// their incremental displacements are accumulated into the total.
#[derive(Debug, Clone, PartialEq)]
pub struct ConstructionStageDef {
    pub id: ConstructionStageId,
    pub name: String,
    pub active_members: Vec<MemberId>,
    pub load_cases: Vec<LoadCaseId>,
}

/// Standard gravity (m/s²) used by the self-weight option.
pub const GRAVITY: f64 = 9.806_65;

/// Default mass density (kg/m³, structural steel) for new members.
pub const DEFAULT_DENSITY: f64 = 7850.0;

// ── Entities ───────────────────────────────────────────────────────────

/// Editable node.
#[derive(Debug, Clone)]
pub struct EditNode {
    pub id: NodeId,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Editable member.
///
/// `section` and `density` remain the **baked scalars** every existing reader
/// uses.  When `section_id` / `material_id` are `Some`, those scalars are a
/// derived cache of the model-owned [`EditModel::sections`] /
/// [`EditModel::materials`] tables; `None` means "legacy or manually edited
/// scalars" and the stored values are authoritative.  Use
/// [`EditModel::recompute_member_properties`] to refresh the cache.
#[derive(Debug, Clone)]
pub struct EditMember {
    pub id: MemberId,
    pub node_i: NodeId,
    pub node_j: NodeId,
    pub ref_vec: [f64; 3],
    pub section: FrameSection3D,
    /// Mass density (kg/m³) used by the self-weight load case option.
    pub density: f64,
    /// End releases: `(ux_i, uy_i, uz_i, rx_i, ry_i, rz_i,
    /// ux_j, uy_j, uz_j, rx_j, ry_j, rz_j)`.
    ///
    /// A released rotation transmits no moment at that end (a pin) — see
    /// [`EndReleases3D`].  Default: fully rigid.
    pub releases: [bool; 12],
    /// Rigid end offsets in local member coordinates (metres).
    ///
    /// Flat array: `[ix, iy, iz, jx, jy, jz]` where the first three are the
    /// offset at the start (i) end and the last three at the end (j) end.
    /// The offset vector is from the node to the flexible end.  Default:
    /// all zero (flexible ends at the nodes).
    pub offsets: [f64; 6],
    /// Optional end-j section for tapered (non-prismatic) members.
    ///
    /// `None` for uniform members (constant `section` along the length).
    /// `Some` → section properties linearly interpolated between `section`
    /// (node i) and `section_j` (node j); stiffness computed by Gauss
    /// quadrature.
    pub section_j: Option<FrameSection3D>,
    /// Model-owned section table entry, when linked.
    ///
    /// `None` for legacy documents (v1–v4 carry only scalars) and after a
    /// manual scalar edit through [`EditModel::set_member_section`].
    pub section_id: Option<SectionId>,
    /// Model-owned material table entry, when linked (see `section_id`).
    pub material_id: Option<MaterialId>,
}

/// One entry of the model-owned section table.
///
/// The app already has [`crate::section_def::SectionDef`] (a parametric shape
/// that *computes* its properties, including an expensive torsion FEM) and
/// [`crate::sectiondb::SectionDb`] (a read-only catalogue).  Neither is a
/// per-model identity table: the derived cache needs the already-baked
/// `{A, Iy, Iz, J}` so that a link never triggers a re-solve.  This type is
/// therefore the minimal, model-owned source of truth, and it maps 1:1 onto a
/// schema-v5 `Section` (database shape).
#[derive(Debug, Clone, PartialEq)]
pub struct EditSection {
    /// Stable table id, shared with schema v5.
    pub id: SectionId,
    /// Display name (also the v5 profile name).
    pub name: String,
    /// Cross-sectional area `A` (m²).
    pub area: f64,
    /// Second moment about the local y axis (m⁴).
    pub iy: f64,
    /// Second moment about the local z axis (m⁴).
    pub iz: f64,
    /// Saint-Venant torsion constant `J` (m⁴).
    pub j: f64,
}

/// One entry of the model-owned material table.
///
/// [`crate::materials::MaterialLibrary`] is a **global, app-settings**
/// catalogue; this type is the per-model identity a member can reference and
/// maps 1:1 onto a schema-v5 `Material` (`E`, `G`, `ρ`; `ν` is derived from
/// `E`/`G` exactly as the bridge did before).
#[derive(Debug, Clone, PartialEq)]
pub struct EditMaterial {
    /// Stable table id, shared with schema v5.
    pub id: MaterialId,
    /// Display name.
    pub name: String,
    /// Young's modulus `E` (Pa).
    pub e: f64,
    /// Shear modulus `G` (Pa).
    pub g: f64,
    /// Mass density `ρ` (kg/m³).
    pub rho: f64,
    /// Coefficient of thermal expansion `α` (1/K), used by temperature loads.
    pub alpha: f64,
}

/// A two-node **elastic link** between two nodes.
///
/// Carries a diagonal stiffness in its own local axes (axial, transverse,
/// torsional, bending) — see [`SpringStiffness`].  In the analysis it is
/// assembled into the global system beside the frame members.
#[derive(Debug, Clone, Copy)]
pub struct EditSpring {
    pub id: ConnectorId,
    pub node_i: NodeId,
    pub node_j: NodeId,
    /// Local-axis diagonal stiffness.
    pub stiffness: SpringStiffness,
    /// Orientation reference vector for the local axes.
    pub ref_vec: [f64; 3],
}

/// A **grounded spring** on a single DOF (`0..6`) of one node.
#[derive(Debug, Clone, Copy)]
pub struct EditGroundSpring {
    pub id: ConnectorId,
    /// Node the spring connects to ground.
    pub node: NodeId,
    /// Global DOF index `0..=5` (`ux, uy, uz, rx, ry, rz`).
    pub dof: usize,
    /// Spring stiffness (force/length or moment/rotation).
    pub stiffness: f64,
}

/// A rigid master–slave link: the slave node's 6 DOFs are fully determined
/// by the master's through `t_s = t_m + θ_m × r`, `θ_s = θ_m`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EditRigidLink {
    pub id: ConnectorId,
    /// Master node (independent).
    pub master: NodeId,
    /// Slave node (dependent).
    pub slave: NodeId,
}

/// A flat four-node shell (plate) element.
///
/// `nodes` is counter-clockwise **seen from the element's positive normal**,
/// which is also the direction of a positive pressure load.  The material is a
/// reference into [`EditModel::materials`] — it must be a table entry, because
/// a shell needs `E` and `ν` and the app has no baked scalar for them.  A
/// `None` material is allowed while building, but the analysis refuses it
/// rather than guessing a material.
#[derive(Debug, Clone, Copy)]
pub struct EditShell {
    pub id: ShellId,
    pub nodes: [NodeId; 4],
    /// Model-owned material table entry (see [`EditModel::materials`]).
    pub material_id: Option<MaterialId>,
    /// Thickness in metres.
    pub thickness: f64,
    /// Mindlin shear correction factor, in `(0, 1]` (default `5/6`).
    pub shear_correction: f64,
}

/// A four-node tetrahedron (`Tet4`) continuum element.
///
/// `nodes[0..3]` are counter-clockwise **seen from node 3** (right-hand rule),
/// so the signed volume `det[p1−p0, p2−p0, p3−p0] / 6` is positive.  The
/// material is a table reference; a `None` material is allowed while building,
/// but the analysis refuses it rather than guessing `E` / `ν`.
#[derive(Debug, Clone, Copy)]
pub struct EditSolidTet4 {
    pub id: SolidId,
    pub nodes: [NodeId; 4],
    pub material_id: Option<MaterialId>,
}

/// An eight-node hexahedron (`Hex8`) continuum element.
///
/// Node order is the **bottom face counter-clockwise, then the top face in the
/// same order**.  Every face is wound outward.  The material rule is the same
/// as [`EditSolidTet4`].
#[derive(Debug, Clone, Copy)]
pub struct EditSolidHex8 {
    pub id: SolidId,
    pub nodes: [NodeId; 8],
    pub material_id: Option<MaterialId>,
}

/// A parallelogram region to fill with a flat `Quad4` mesh.
///
/// `u` and `v` are the **edge vectors of the whole region** (origin → the
/// opposite corner is `u + v`), not the edges of one element.  The generated
/// quads are wound counter-clockwise seen from `normalize(u × v)`, which is
/// therefore the direction of a positive pressure load (see
/// [`EditModel::add_shell_mesh`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshAxes {
    /// Corner node of the region (node `(0, 0)`).
    pub origin: [f64; 3],
    /// Edge vector along the first grid direction.
    pub u: [f64; 3],
    /// Edge vector along the second grid direction, not parallel to `u`.
    pub v: [f64; 3],
}

/// A parallelepiped block to fill with a `Hex8` mesh.
///
/// `u`, `v` and `w` are the **edge vectors of the whole block**.  `w` is the
/// extrusion vector and must point to the positive-normal side of `u × v`
/// (`det[u, v, w] > 0`), so every generated hexahedron has positive volume
/// (see [`EditModel::add_hex_mesh`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshBox {
    /// Corner node of the block (node `(0, 0, 0)`).
    pub origin: [f64; 3],
    /// Edge vector along the first grid direction.
    pub u: [f64; 3],
    /// Edge vector along the second grid direction, not parallel to `u`.
    pub v: [f64; 3],
    /// Extrusion vector, on the positive side of `u × v`.
    pub w: [f64; 3],
}

/// What one mesh command did, including how many nodes were **welded** onto
/// nodes that already existed.
///
/// `nodes_reused` is the diagnostic that matters: a mesh built next to
/// another must report the shared seam here.  A zero reuse count on a
/// geometrically adjacent mesh means the two panels are separate structures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MeshReport {
    /// Nodes allocated by this command.
    pub nodes_created: usize,
    /// Grid positions that welded onto an existing node (shared seam).
    pub nodes_reused: usize,
    /// Elements created (`nu·nv` quads, or `nu·nv·nw` hexahedra).
    pub elements_created: usize,
}

/// A named static load case (one independent pattern of loads).
///
/// Loads are stored *in* the case they were created in, so the model can
/// hold any number of mutually-exclusive patterns (dead, live, wind, …)
/// exactly like MIDAS Gen's static load cases.  A case optionally carries
/// the members' **self weight** (converted to global `-Y` line loads), the
/// usual home for which is the dead-load case.
#[derive(Debug, Clone, PartialEq)]
pub struct EditLoadCase {
    pub id: LoadCaseId,
    pub name: String,
    /// Include self weight as global `-Y` loads.
    ///
    /// Members contribute `density × g × A` per unit length, shells
    /// `density × g × thickness` per unit area (a body load along gravity, not
    /// a pressure along the element normal) and solids `density × g` per unit
    /// volume.  A member, shell or solid whose density is zero (or missing) is
    /// excluded — it contributes exactly no weight — and reported (see
    /// [`EditModel::self_weight_warnings`]).
    pub self_weight: bool,
}

/// One term of a linear load combination: a case scaled by its factor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ComboTerm {
    /// Source load case.
    pub case: LoadCaseId,
    /// Linear superposition factor (1.4, 0.5, …).
    pub factor: f64,
}

/// How a load combination is evaluated.
///
/// * `Linear` — the factor-weighted sum of its [`ComboTerm`]s.
/// * `Envelope` — the per-component maximum **and** minimum over its
///   [`EnvelopeSourceRef`]s (cases and *linear* combinations).  An envelope
///   has no factors and cannot contain another envelope.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum CombinationKind {
    /// Algebraic linear combination (`Σ factor · case`).
    #[default]
    Linear,
    /// Per-component envelope of its sources.
    Envelope,
}

/// One source of an **envelope** combination.
///
/// Unlike a [`ComboTerm`] an envelope source is unweighted, and it may name a
/// combination as well as a case.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EnvelopeSourceRef {
    /// A load case.
    Case(LoadCaseId),
    /// Another combination — must be `Linear`; nesting is rejected.
    Combination(LoadCaseId),
}

/// A named load combination.
///
/// For a **linear** combination the results are the factor-weighted sum of the
/// participating cases' results (superposition) — no second solve is needed.
/// For an **envelope** combination the results are the per-component maximum
/// and minimum over its sources (again one solve per source, no re-analysis).
///
/// `kind` selects which list is authoritative: `terms` for `Linear`,
/// `envelope_sources` for `Envelope`.  The other list is inert (normally
/// empty); switching `kind` back therefore restores the previous list.
#[derive(Debug, Clone, PartialEq)]
pub struct EditLoadCombination {
    pub id: LoadCaseId,
    pub name: String,
    /// Evaluation kind — defaults to `Linear` for pre-kind documents.
    pub kind: CombinationKind,
    /// Linear terms (`(case, factor)` pairs; at least one is required to
    /// solve).  Authoritative only when `kind == Linear`.
    pub terms: Vec<ComboTerm>,
    /// Envelope sources (at least one is required to solve).  Authoritative
    /// only when `kind == Envelope`.
    pub envelope_sources: Vec<EnvelopeSourceRef>,
}

/// The default first load case's name (dead load).
pub const DEFAULT_CASE_NAME: &str = "DL";

impl Default for EditLoadCase {
    fn default() -> Self {
        Self {
            id: LoadCaseId(0),
            name: DEFAULT_CASE_NAME.to_string(),
            self_weight: false,
        }
    }
}

// ── Support specification ─────────────────────────────────────────────

/// Boundary-condition specification for a node.
///
/// Each of the 6 DOFs (Ux, Uy, Uz, Rx, Ry, Rz) can be:
/// - `None`     — free (unconstrained)
/// - `Some(v)`  — constrained to prescribed value `v`
///
/// Common presets: [`SupportSpec::fixed`], [`SupportSpec::pinned`],
/// [`SupportSpec::free`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SupportSpec {
    dofs: [Option<f64>; 6],
    /// Skew (inclination) angle of the support's local coordinate system
    /// about the global Z axis [degrees].  `None` = global coordinate system.
    /// Only meaningful for partial constraints (custom supports); a fully
    /// fixed or pinned support is rotation-invariant.
    skew_angle: Option<f64>,
}

impl Default for SupportSpec {
    fn default() -> Self {
        Self::free()
    }
}

impl SupportSpec {
    /// Fully fixed: all 6 DOFs constrained to 0.
    pub fn fixed() -> Self {
        Self {
            dofs: [Some(0.0); 6],
            skew_angle: None,
        }
    }

    /// Pinned: translations (Ux, Uy, Uz) constrained to 0, rotations free.
    pub fn pinned() -> Self {
        Self {
            dofs: [Some(0.0), Some(0.0), Some(0.0), None, None, None],
            skew_angle: None,
        }
    }

    /// Free: no constraints.
    pub fn free() -> Self {
        Self {
            dofs: [None; 6],
            skew_angle: None,
        }
    }

    /// Custom from an explicit DOF array (global coordinate system).
    pub fn custom(dofs: [Option<f64>; 6]) -> Self {
        Self {
            dofs,
            skew_angle: None,
        }
    }

    /// Custom with a skew angle: DOFs are interpreted in a local coordinate
    /// system rotated `skew_angle` degrees about the global Z axis.
    pub fn custom_skewed(dofs: [Option<f64>; 6], skew_angle: f64) -> Self {
        Self {
            dofs,
            skew_angle: Some(skew_angle),
        }
    }

    /// Query a specific DOF.
    pub fn dof(&self, dof: Dof3D) -> Option<f64> {
        self.dofs[dof.index()]
    }

    /// Set a specific DOF: `None` = free, `Some(v)` = constrained to v.
    pub fn set_dof(&mut self, dof: Dof3D, value: Option<f64>) {
        self.dofs[dof.index()] = value;
    }

    /// Is this a fully fixed support (all 6 DOFs constrained)?
    pub fn is_fixed(&self) -> bool {
        self.dofs.iter().all(|d| d.is_some())
    }

    /// Is this a pinned support (Ux, Uy, Uz constrained, Rx, Ry, Rz free)?
    pub fn is_pinned(&self) -> bool {
        self.dofs[0].is_some()
            && self.dofs[1].is_some()
            && self.dofs[2].is_some()
            && self.dofs[3].is_none()
            && self.dofs[4].is_none()
            && self.dofs[5].is_none()
    }

    /// Is this a free support (no constraints)?
    pub fn is_free(&self) -> bool {
        self.dofs.iter().all(|d| d.is_none()) && self.skew_angle.is_none()
    }

    /// Number of constrained DOFs.
    pub fn n_constrained(&self) -> usize {
        self.dofs.iter().filter(|d| d.is_some()).count()
    }

    /// Short human-readable label.
    pub fn label(&self) -> &'static str {
        if self.is_fixed() {
            "Fixed"
        } else if self.is_pinned() {
            "Pinned"
        } else if self.is_free() {
            "Free"
        } else {
            "Custom"
        }
    }

    /// Raw DOF array (read-only copy).
    pub fn dofs(&self) -> [Option<f64>; 6] {
        self.dofs
    }

    /// Skew angle of the support's local coordinate system [degrees], or
    /// `None` if the support uses the global coordinate system.
    pub fn skew_angle(&self) -> Option<f64> {
        self.skew_angle
    }

    /// Set the skew angle: `None` = global system, `Some(deg)` = local system
    /// rotated `deg` about the global Z axis.
    pub fn set_skew_angle(&mut self, angle: Option<f64>) {
        self.skew_angle = angle;
    }
}

// ── Errors ──────────────────────────────────────────────────────────────

/// Error from a model editing operation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EditError {
    /// Node ID not found in the model.
    NodeNotFound(NodeId),
    /// Member ID not found in the model.
    MemberNotFound(MemberId),
    /// Coordinate value is NaN or infinity.
    NonFiniteCoordinate,
    /// Node is referenced by these members; cannot delete.
    NodeInUse(Vec<MemberId>),
    /// Start and end nodes are the same.
    SelfConnection,
    /// Member has zero or near-zero length.
    ZeroLengthMember,
    /// A member between these two nodes already exists (either direction).
    DuplicateMember,
    /// Conversion to FrameModel3D failed.
    FrameModelBuild(String),
    /// Invalid section/material parameter (non-finite, zero, or negative).
    InvalidSection(String),
    /// Invalid reference vector (non-finite, zero, or parallel to member axis).
    InvalidRefVec(String),
    /// Load component is NaN or infinity.
    NonFiniteLoad,
    /// Load position `xi` is outside the valid range [0, 1].
    InvalidLoadPosition,
    /// Load case ID not found in the model.
    LoadCaseNotFound(LoadCaseId),
    /// Requested to delete the last remaining load case.
    LastLoadCase,
    /// Load combination references a load case that no longer exists.
    CombinationCaseMissing(LoadCaseId),
    /// An envelope combination has no sources.
    EmptyEnvelope(String),
    /// An envelope combination references another envelope (nesting is not
    /// allowed).  Carries `(envelope name, nested combination name)`.
    NestedEnvelope(String, String),
    /// An envelope source names a case or combination that does not exist.
    /// Carries `(envelope name, source id)`.
    EnvelopeSourceMissing(String, LoadCaseId),
    /// An envelope source is listed twice (it can never change an extremum).
    DuplicateEnvelopeSource(String, LoadCaseId),
    /// Envelope sources were set on a linear combination (or vice versa).
    CombinationKindMismatch(String),
    /// Mass density is not a positive finite number.
    InvalidDensity,
    /// Spring stiffness is not finite / column contains only zeros.
    InvalidStiffness(String),
    /// Grounded-spring DOF is outside `0..=5`.
    InvalidDof(usize),
    /// Section table id not found.
    SectionNotFound(SectionId),
    /// Material table id not found.
    MaterialNotFound(MaterialId),
    /// The section is still referenced by these members; deletion is refused.
    SectionInUse {
        section: SectionId,
        members: Vec<MemberId>,
    },
    /// The material is still referenced by these members; deletion is refused.
    MaterialInUse {
        material: MaterialId,
        members: Vec<MemberId>,
    },
    /// Invalid material table entry (non-finite or non-positive).
    InvalidMaterial(String),
    /// Shell ID not found in the model.
    ShellNotFound(ShellId),
    /// A shell's four corners are not a usable planar quad.
    InvalidShellGeometry(String),
    /// A shell's thickness is not a positive finite number.
    InvalidShellThickness(String),
    /// A shell's shear correction factor is outside `(0, 1]`.
    InvalidShearCorrection(String),
    /// A shell has no material table entry, so it cannot be analysed (the app
    /// refuses to guess `E`/`ν`).
    ShellMaterialMissing(ShellId),
    /// The material is still referenced by these shells; deletion is refused.
    MaterialInUseByShells {
        material: MaterialId,
        shells: Vec<ShellId>,
    },
    /// The node is referenced by these shells; `delete_node` refuses.
    NodeInUseByShells(Vec<ShellId>),
    /// Solid ID not found in the model.
    SolidNotFound(SolidId),
    /// A solid's node set or geometry is unusable.
    InvalidSolidGeometry(String),
    /// A solid has no material table entry, so it cannot be analysed (the app
    /// refuses to guess `E`/`ν`).
    SolidMaterialMissing(SolidId),
    /// A solid body load has a non-finite value or a zero direction.
    InvalidSolidLoad(String),
    /// The material is still referenced by these solids; deletion is refused.
    MaterialInUseBySolids {
        material: MaterialId,
        solids: Vec<SolidId>,
    },
    /// The node is referenced by these solids; `delete_node` refuses.
    NodeInUseBySolids(Vec<SolidId>),
    /// A mesh request has an unusable region, block, division count, or the
    /// grid would generate degenerate elements.
    InvalidMeshSpec(String),
    /// A mesh request would create more nodes or elements than the app allows
    /// (see [`MESH_MAX_NODES`] / [`MESH_MAX_ELEMENTS`]).
    MeshTooLarge {
        /// Nodes the request would create (grid nodes, before welding).
        nodes: usize,
        /// Elements the request would create.
        elements: usize,
        /// Allowed node count.
        max_nodes: usize,
        /// Allowed element count.
        max_elements: usize,
    },
    /// Construction-stage ID not found.
    ConstructionStageNotFound(ConstructionStageId),
}

impl EditError {
    /// Human-readable diagnostic message.
    pub fn message(&self) -> String {
        match self {
            EditError::NodeNotFound(id) => format!("Node N{} not found", id.0),
            EditError::MemberNotFound(id) => format!("Member M{} not found", id.0),
            EditError::NonFiniteCoordinate => "Coordinates must be finite numbers".into(),
            EditError::NodeInUse(members) => {
                let ids: Vec<String> = members.iter().map(|m| format!("M{}", m.0)).collect();
                format!("Node is referenced by member(s): {}", ids.join(", "))
            }
            EditError::SelfConnection => "Start and end nodes must be different".into(),
            EditError::ZeroLengthMember => "Member has zero length".into(),
            EditError::DuplicateMember => "A member between these nodes already exists".into(),
            EditError::FrameModelBuild(s) => format!("Model build error: {s}"),
            EditError::InvalidSection(s) => format!("Invalid section: {s}"),
            EditError::InvalidRefVec(s) => format!("Invalid reference vector: {s}"),
            EditError::NonFiniteLoad => "Load components must be finite numbers".into(),
            EditError::InvalidLoadPosition => "Load position xi must be in [0, 1]".into(),
            EditError::LoadCaseNotFound(id) => format!("Load case #{} not found", id.0),
            EditError::LastLoadCase => "A model must keep at least one load case".into(),
            EditError::CombinationCaseMissing(id) => {
                format!("Load combination references missing load case #{}", id.0)
            }
            EditError::EmptyEnvelope(name) => {
                format!("Envelope combination '{name}' has no sources")
            }
            EditError::NestedEnvelope(envelope, nested) => format!(
                "Envelope combination '{envelope}' references combination '{nested}', \
                 which is itself an envelope; an envelope of envelopes is not allowed"
            ),
            EditError::EnvelopeSourceMissing(envelope, id) => format!(
                "Envelope combination '{envelope}' references missing source #{}",
                id.0
            ),
            EditError::DuplicateEnvelopeSource(envelope, id) => format!(
                "Envelope combination '{envelope}' lists source #{} more than once",
                id.0
            ),
            EditError::CombinationKindMismatch(name) => {
                format!("Load combination '{name}' is not of the kind this edit applies to")
            }
            EditError::InvalidDensity => "Mass density must be a positive finite number".into(),
            EditError::InvalidStiffness(detail) => {
                format!("Invalid spring stiffness: {detail}")
            }
            EditError::InvalidDof(dof) => {
                format!("Ground-spring DOF must be 0..=5, got {dof}")
            }
            EditError::SectionNotFound(id) => format!("Section S{} not found", id.0),
            EditError::MaterialNotFound(id) => format!("Material Mat{} not found", id.0),
            EditError::SectionInUse { section, members } => {
                let ids: Vec<String> = members.iter().map(|m| format!("M{}", m.0)).collect();
                format!(
                    "Section S{} is still assigned to member(s) {}; reassign or delete them first",
                    section.0,
                    ids.join(", ")
                )
            }
            EditError::MaterialInUse { material, members } => {
                let ids: Vec<String> = members.iter().map(|m| format!("M{}", m.0)).collect();
                format!(
                    "Material Mat{} is still assigned to member(s) {}; reassign or delete them first",
                    material.0,
                    ids.join(", ")
                )
            }
            EditError::InvalidMaterial(detail) => format!("Invalid material: {detail}"),
            EditError::ShellNotFound(id) => format!("Shell SH{} not found", id.0),
            EditError::InvalidShellGeometry(detail) => {
                format!("Invalid shell geometry: {detail}")
            }
            EditError::InvalidShellThickness(detail) => {
                format!("Invalid shell thickness: {detail}")
            }
            EditError::InvalidShearCorrection(detail) => {
                format!("Invalid shear correction factor: {detail}")
            }
            EditError::ShellMaterialMissing(id) => format!(
                "Shell SH{} has no material; assign a model material before solving",
                id.0
            ),
            EditError::MaterialInUseByShells { material, shells } => {
                let ids: Vec<String> = shells.iter().map(|s| format!("SH{}", s.0)).collect();
                format!(
                    "Material Mat{} is still assigned to shell(s) {}; reassign or delete them first",
                    material.0,
                    ids.join(", ")
                )
            }
            EditError::NodeInUseByShells(shells) => {
                let ids: Vec<String> = shells.iter().map(|s| format!("SH{}", s.0)).collect();
                format!("Node is referenced by shell(s): {}", ids.join(", "))
            }
            EditError::SolidNotFound(id) => format!("Solid So{} not found", id.0),
            EditError::InvalidSolidGeometry(detail) => {
                format!("Invalid solid geometry: {detail}")
            }
            EditError::SolidMaterialMissing(id) => format!(
                "Solid So{} has no material; assign a model material before solving",
                id.0
            ),
            EditError::InvalidSolidLoad(detail) => format!("Invalid solid body load: {detail}"),
            EditError::MaterialInUseBySolids { material, solids } => {
                let ids: Vec<String> = solids.iter().map(|s| format!("So{}", s.0)).collect();
                format!(
                    "Material Mat{} is still assigned to solid(s) {}; reassign or delete them first",
                    material.0,
                    ids.join(", ")
                )
            }
            EditError::NodeInUseBySolids(solids) => {
                let ids: Vec<String> = solids.iter().map(|s| format!("So{}", s.0)).collect();
                format!("Node is referenced by solid(s): {}", ids.join(", "))
            }
            EditError::InvalidMeshSpec(detail) => format!("Invalid mesh: {detail}"),
            EditError::MeshTooLarge {
                nodes,
                elements,
                max_nodes,
                max_elements,
            } => format!(
                "Mesh would create {nodes} nodes and {elements} elements, over the \
                 {max_nodes}-node / {max_elements}-element limit; use fewer divisions \
                 or split the region"
            ),
            EditError::ConstructionStageNotFound(id) => {
                format!("Construction stage #{} not found", id.0)
            }
        }
    }
}

// ── Nodal load specification ──────────────────────────────────────────

/// Six-component nodal load in global coordinates.
///
/// `fx`, `fy`, `fz` are forces along global X, Y, Z.
/// `mx`, `my`, `mz` are moments about global X, Y, Z.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NodalLoadSpec {
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
    pub mx: f64,
    pub my: f64,
    pub mz: f64,
}

impl Default for NodalLoadSpec {
    fn default() -> Self {
        Self::zero()
    }
}

impl NodalLoadSpec {
    /// Create a nodal load from six components.
    pub fn new(fx: f64, fy: f64, fz: f64, mx: f64, my: f64, mz: f64) -> Self {
        Self {
            fx,
            fy,
            fz,
            mx,
            my,
            mz,
        }
    }

    /// Zero load (all components zero).
    pub fn zero() -> Self {
        Self {
            fx: 0.0,
            fy: 0.0,
            fz: 0.0,
            mx: 0.0,
            my: 0.0,
            mz: 0.0,
        }
    }

    /// Are all components zero?
    pub fn is_zero(&self) -> bool {
        self.fx == 0.0
            && self.fy == 0.0
            && self.fz == 0.0
            && self.mx == 0.0
            && self.my == 0.0
            && self.mz == 0.0
    }

    /// Are all components finite (not NaN, not infinity)?
    pub fn is_finite(&self) -> bool {
        self.fx.is_finite()
            && self.fy.is_finite()
            && self.fz.is_finite()
            && self.mx.is_finite()
            && self.my.is_finite()
            && self.mz.is_finite()
    }

    /// Force magnitude (Euclidean norm of fx, fy, fz).
    pub fn force_magnitude(&self) -> f64 {
        (self.fx * self.fx + self.fy * self.fy + self.fz * self.fz).sqrt()
    }

    /// Moment magnitude (Euclidean norm of mx, my, mz).
    pub fn moment_magnitude(&self) -> f64 {
        (self.mx * self.mx + self.my * self.my + self.mz * self.mz).sqrt()
    }

    /// As a `[fx, fy, fz, mx, my, mz]` array.
    pub fn as_array(&self) -> [f64; 6] {
        [self.fx, self.fy, self.fz, self.mx, self.my, self.mz]
    }
}

// ── Member uniform load specification ─────────────────────────────────

/// Uniform distributed load on a member in local coordinates.
///
/// `qx` is the axial load (along local x, force per unit length).
/// `qy` is the transverse load (along local y, force per unit length).
/// `qz` is the transverse load (along local z, force per unit length).
///
/// Positive values act in the positive local axis direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberUniformLoad3D {
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
}

impl Default for MemberUniformLoad3D {
    fn default() -> Self {
        Self::zero()
    }
}

impl MemberUniformLoad3D {
    pub fn new(qx: f64, qy: f64, qz: f64) -> Self {
        Self { qx, qy, qz }
    }

    pub fn zero() -> Self {
        Self {
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
        }
    }

    pub fn is_zero(&self) -> bool {
        self.qx == 0.0 && self.qy == 0.0 && self.qz == 0.0
    }

    pub fn is_finite(&self) -> bool {
        self.qx.is_finite() && self.qy.is_finite() && self.qz.is_finite()
    }

    pub fn magnitude(&self) -> f64 {
        (self.qx * self.qx + self.qy * self.qy + self.qz * self.qz).sqrt()
    }
}

// ── Member trapezoidal load specification ────────────────────────────

/// Linearly varying (trapezoidal or triangular) transverse distributed
/// load on a member in local coordinates.
///
/// `qy_i` / `qy_j` are the local-y intensities at node i and node j (N/m).
/// `qz_i` / `qz_j` are the local-z intensities at node i and node j (N/m).
/// When `qy_i == qy_j` the load is uniform; when one is zero it is triangular.
///
/// Positive values act in the positive local axis direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberTrapezoidalLoad3D {
    pub qy_i: f64,
    pub qy_j: f64,
    pub qz_i: f64,
    pub qz_j: f64,
}

impl Default for MemberTrapezoidalLoad3D {
    fn default() -> Self {
        Self::zero()
    }
}

impl MemberTrapezoidalLoad3D {
    pub fn new(qy_i: f64, qy_j: f64, qz_i: f64, qz_j: f64) -> Self {
        Self {
            qy_i,
            qy_j,
            qz_i,
            qz_j,
        }
    }

    pub fn zero() -> Self {
        Self {
            qy_i: 0.0,
            qy_j: 0.0,
            qz_i: 0.0,
            qz_j: 0.0,
        }
    }

    pub fn is_zero(&self) -> bool {
        self.qy_i == 0.0 && self.qy_j == 0.0 && self.qz_i == 0.0 && self.qz_j == 0.0
    }

    pub fn is_finite(&self) -> bool {
        self.qy_i.is_finite()
            && self.qy_j.is_finite()
            && self.qz_i.is_finite()
            && self.qz_j.is_finite()
    }
}

// ── Member point load specification ──────────────────────────────────

/// Concentrated force at a position along a member in local coordinates.
///
/// `xi` is the nondimensional position ∈ [0, 1]: 0 at node i, 1 at node j.
/// `fx` is the axial force (along local x, in N).
/// `fy` is the transverse force (along local y, in N).
/// `fz` is the transverse force (along local z, in N).
///
/// Positive values act in the positive local axis direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberPointLoad3D {
    pub xi: f64,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
}

impl MemberPointLoad3D {
    pub fn new(xi: f64, fx: f64, fy: f64, fz: f64) -> Self {
        Self { xi, fx, fy, fz }
    }

    pub fn zero() -> Self {
        Self {
            xi: 0.5,
            fx: 0.0,
            fy: 0.0,
            fz: 0.0,
        }
    }

    pub fn is_zero(&self) -> bool {
        self.fx == 0.0 && self.fy == 0.0 && self.fz == 0.0
    }

    pub fn is_finite(&self) -> bool {
        self.xi.is_finite() && self.fx.is_finite() && self.fy.is_finite() && self.fz.is_finite()
    }

    pub fn magnitude(&self) -> f64 {
        (self.fx * self.fx + self.fy * self.fy + self.fz * self.fz).sqrt()
    }
}

// ── Member temperature load specification ───────────────────────────

/// Uniform temperature change and through-depth gradients on a member.
///
/// `delta_t` is the uniform temperature change ΔT [K] (positive = heating).
/// `grad_y = dT/dy` [K/m] bends the member about its local z axis.
/// `grad_z = dT/dz` [K/m] bends the member about its local y axis.
///
/// The section's coefficient of thermal expansion `α` (from the material)
/// supplies the thermal strain: axial `ε₀ = α·ΔT`, bending `κ_y = α·grad_y`,
/// `κ_z = α·grad_z`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberTemperatureLoad3D {
    pub delta_t: f64,
    pub grad_y: f64,
    pub grad_z: f64,
}

impl Default for MemberTemperatureLoad3D {
    fn default() -> Self {
        Self::zero()
    }
}

impl MemberTemperatureLoad3D {
    pub fn new(delta_t: f64, grad_y: f64, grad_z: f64) -> Self {
        Self {
            delta_t,
            grad_y,
            grad_z,
        }
    }

    pub fn zero() -> Self {
        Self {
            delta_t: 0.0,
            grad_y: 0.0,
            grad_z: 0.0,
        }
    }

    pub fn is_zero(&self) -> bool {
        self.delta_t == 0.0 && self.grad_y == 0.0 && self.grad_z == 0.0
    }

    pub fn is_finite(&self) -> bool {
        self.delta_t.is_finite() && self.grad_y.is_finite() && self.grad_z.is_finite()
    }
}

// ── Edit model ─────────────────────────────────────────────────────────

/// Editable structural model with stable IDs.
///
/// Stores nodes and members with stable identifiers that survive deletion,
/// supports (boundary conditions), **named load cases** (each carrying its
/// own nodal / member loads), load combinations, and per-member densities
/// for the self-weight option.
///
/// Every load accessor reads and writes the **active** load case
/// ([`active_case`](Self::active_case)); cases are selected from the Load
/// module's inspector or the command palette, so the same "select node →
/// type a load" workflow operates on whichever case is current.  Views
/// that must see everything (persistence, the case list itself) use the
/// case-tagged accessors.
#[derive(Debug, Clone)]
pub struct EditModel {
    nodes: Vec<EditNode>,
    members: Vec<EditMember>,
    /// Model-owned section identity table (see [`EditSection`]).
    sections: Vec<EditSection>,
    /// Model-owned material identity table (see [`EditMaterial`]).
    materials: Vec<EditMaterial>,
    supports: Vec<(NodeId, SupportSpec)>,
    /// Named static load cases.  Always non-empty (a fresh model starts
    /// with the default dead-load case `DL`).
    load_cases: Vec<EditLoadCase>,
    /// Named load combinations (linear sums of load cases).
    combinations: Vec<EditLoadCombination>,
    /// Loads currently being edited by the per-entity accessors.
    active_case: LoadCaseId,
    /// Case-tagged nodal loads: `(node, load, case)`.
    nodal_loads: Vec<(NodeId, NodalLoadSpec, LoadCaseId)>,
    /// Case-tagged member uniform loads: `(member, load, case)`.
    member_uniform_loads: Vec<(MemberId, MemberUniformLoad3D, LoadCaseId)>,
    /// Case-tagged member point loads: `(member, load, case)`.
    member_point_loads: Vec<(MemberId, MemberPointLoad3D, LoadCaseId)>,
    /// Case-tagged member temperature loads: `(member, load, case)`.
    member_temperature_loads: Vec<(MemberId, MemberTemperatureLoad3D, LoadCaseId)>,
    /// Case-tagged member trapezoidal loads: `(member, load, case)`.
    member_trapezoidal_loads: Vec<(MemberId, MemberTrapezoidalLoad3D, LoadCaseId)>,
    /// Two-node elastic links.
    springs: Vec<EditSpring>,
    /// Grounded springs.
    ground_springs: Vec<EditGroundSpring>,
    /// Rigid master–slave links.
    rigid_links: Vec<EditRigidLink>,
    /// Flat four-node shell elements.
    shells: Vec<EditShell>,
    /// Case-tagged shell pressures: `(shell, pressure [N/m²], case)`.
    shell_pressures: Vec<(ShellId, f64, LoadCaseId)>,
    /// Four-node tetrahedron solids, in insertion order.
    solid_tet4s: Vec<EditSolidTet4>,
    /// Eight-node hexahedron solids, in insertion order.
    solid_hex8s: Vec<EditSolidHex8>,
    /// Case-tagged solid body loads: `(solid, unit direction, total force N, case)`.
    solid_loads: Vec<(SolidId, [f64; 3], f64, LoadCaseId)>,
    /// Ordered construction-stage definitions (empty = no staged analysis).
    construction_stages: Vec<ConstructionStageDef>,
    next_case_id: u32,
    next_combo_id: u32,
    next_node_id: u32,
    next_member_id: u32,
    next_connector_id: u32,
    next_rigid_link_id: u32,
    next_shell_id: u32,
    next_solid_id: u32,
    next_section_id: u64,
    next_material_id: u64,
    revision: u64,
    /// Load-time diagnostics from the schema-v5 model bridge.
    ///
    /// **Not engineering data**: excluded from [`fingerprint`](Self::fingerprint),
    /// never persisted, and never edited by the UI.  The project-load path
    /// stores anything the v5 schema could not represent here so the Analysis
    /// panel can show it as a warning instead of losing it silently.
    load_warnings: Vec<String>,
}

impl Default for EditModel {
    fn default() -> Self {
        Self::new()
    }
}

impl EditModel {
    /// Create an empty model with a single default load case (`DL`).
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            members: Vec::new(),
            sections: Vec::new(),
            materials: Vec::new(),
            supports: Vec::new(),
            load_cases: vec![EditLoadCase::default()],
            combinations: Vec::new(),
            active_case: LoadCaseId(0),
            nodal_loads: Vec::new(),
            member_uniform_loads: Vec::new(),
            member_point_loads: Vec::new(),
            member_temperature_loads: Vec::new(),
            member_trapezoidal_loads: Vec::new(),
            springs: Vec::new(),
            ground_springs: Vec::new(),
            rigid_links: Vec::new(),
            shells: Vec::new(),
            shell_pressures: Vec::new(),
            solid_tet4s: Vec::new(),
            solid_hex8s: Vec::new(),
            solid_loads: Vec::new(),
            construction_stages: Vec::new(),
            next_case_id: 1,
            next_combo_id: 0,
            next_node_id: 0,
            next_member_id: 0,
            next_connector_id: 0,
            next_rigid_link_id: 0,
            next_shell_id: 0,
            next_solid_id: 0,
            next_section_id: 1,
            next_material_id: 1,
            revision: 0,
            load_warnings: Vec::new(),
        }
    }

    /// Diagnostic warnings produced by the project-load bridge.
    ///
    /// These describe fields that the schema-v5 model could not carry (see
    /// `model_bridge::BridgeReport`).  They are shown in the Analysis panel's
    /// "Warnings / errors" list and are deliberately excluded from the
    /// engineering fingerprint.
    pub fn load_warnings(&self) -> &[String] {
        &self.load_warnings
    }

    /// Replace the load-time bridge warnings (does not bump the revision).
    pub fn set_load_warnings(&mut self, warnings: Vec<String>) {
        self.load_warnings = warnings;
    }

    /// Construct an EditModel from pre-validated parts (case-tagged loads).
    ///
    /// Intended for deserialization: the caller is responsible for ensuring
    /// the data is consistent (unique IDs, valid references, at least one
    /// load case, and an `active_case` that exists).
    #[allow(clippy::too_many_arguments)]
    pub fn from_parts(
        nodes: Vec<EditNode>,
        members: Vec<EditMember>,
        supports: Vec<(NodeId, SupportSpec)>,
        load_cases: Vec<EditLoadCase>,
        combinations: Vec<EditLoadCombination>,
        active_case: LoadCaseId,
        nodal_loads: Vec<(NodeId, NodalLoadSpec, LoadCaseId)>,
        member_uniform_loads: Vec<(MemberId, MemberUniformLoad3D, LoadCaseId)>,
        member_point_loads: Vec<(MemberId, MemberPointLoad3D, LoadCaseId)>,
        member_temperature_loads: Vec<(MemberId, MemberTemperatureLoad3D, LoadCaseId)>,
        member_trapezoidal_loads: Vec<(MemberId, MemberTrapezoidalLoad3D, LoadCaseId)>,
        next_case_id: u32,
        next_combo_id: u32,
        next_node_id: u32,
        next_member_id: u32,
    ) -> Self {
        Self {
            nodes,
            members,
            sections: Vec::new(),
            materials: Vec::new(),
            supports,
            load_cases,
            combinations,
            active_case,
            nodal_loads,
            member_uniform_loads,
            member_point_loads,
            member_temperature_loads,
            member_trapezoidal_loads,
            springs: Vec::new(),
            ground_springs: Vec::new(),
            rigid_links: Vec::new(),
            shells: Vec::new(),
            shell_pressures: Vec::new(),
            solid_tet4s: Vec::new(),
            solid_hex8s: Vec::new(),
            solid_loads: Vec::new(),
            construction_stages: Vec::new(),
            next_case_id,
            next_combo_id,
            next_node_id,
            next_member_id,
            next_connector_id: 0,
            next_rigid_link_id: 0,
            next_shell_id: 0,
            next_solid_id: 0,
            next_section_id: 1,
            next_material_id: 1,
            revision: 0,
            load_warnings: Vec::new(),
        }
    }

    /// Restore the connector (elastic link / grounded spring) lists.
    ///
    /// Intended for deserialization after [`from_parts`](Self::from_parts):
    /// the caller ensures IDs are unique and node references valid.
    pub fn restore_connectors(
        &mut self,
        springs: Vec<EditSpring>,
        ground_springs: Vec<EditGroundSpring>,
    ) {
        let max_id = springs
            .iter()
            .map(|s| s.id.0)
            .chain(ground_springs.iter().map(|g| g.id.0))
            .max();
        if let Some(max) = max_id {
            self.next_connector_id = self.next_connector_id.max(max + 1);
        }
        self.springs = springs;
        self.ground_springs = ground_springs;
    }

    /// Restore the connector-id allocator without ever lowering it below the
    /// ids already present.
    ///
    /// The schema-v5 bridge carries the app's `next_connector_id` through
    /// [`structural_model::IdCounters`](structural_model::IdCounters), so a
    /// deleted connector's id stays retired across a save/load even though v5
    /// stores no entity for it.
    pub(crate) fn restore_connector_counter(&mut self, next: u32) {
        self.next_connector_id = self.next_connector_id.max(next);
    }

    /// Restore the rigid-link list.
    ///
    /// Intended for deserialization after [`from_parts`](Self::from_parts).
    pub fn restore_rigid_links(&mut self, rigid_links: Vec<EditRigidLink>) {
        let max_id = rigid_links.iter().map(|r| r.id.0).max();
        if let Some(max) = max_id {
            self.next_rigid_link_id = self.next_rigid_link_id.max(max + 1);
        }
        self.rigid_links = rigid_links;
    }

    /// Restore the rigid-link-id allocator without ever lowering it.
    pub(crate) fn restore_rigid_link_counter(&mut self, next: u32) {
        self.next_rigid_link_id = self.next_rigid_link_id.max(next);
    }

    /// Restore the shell list and shell pressures.
    ///
    /// Intended for deserialization (the v5 bridge) after
    /// [`from_parts`](Self::from_parts): the caller has already validated the
    /// node/material references. The shell-id allocator is never lowered below
    /// `max(id) + 1`, and `next_shell` (carried through
    /// [`structural_model::IdCounters`](structural_model::IdCounters)) keeps
    /// retired ids retired across a save/load.
    pub fn restore_shells(
        &mut self,
        shells: Vec<EditShell>,
        shell_pressures: Vec<(ShellId, f64, LoadCaseId)>,
        next_shell: u32,
    ) {
        let floor = shells
            .iter()
            .map(|shell| shell.id.0.saturating_add(1))
            .max()
            .unwrap_or(0);
        self.next_shell_id = self.next_shell_id.max(next_shell).max(floor);
        self.shells = shells;
        self.shell_pressures = shell_pressures;
    }

    /// Restore the solid lists and their body loads.
    ///
    /// Intended for deserialization (the v5 bridge) after
    /// [`from_parts`](Self::from_parts): the caller has already validated the
    /// node/material references.  `Tet4` and `Hex8` share one id space, so the
    /// allocator floor is the maximum id across both lists.
    pub fn restore_solids(
        &mut self,
        solid_tet4s: Vec<EditSolidTet4>,
        solid_hex8s: Vec<EditSolidHex8>,
        solid_loads: Vec<(SolidId, [f64; 3], f64, LoadCaseId)>,
        next_solid: u32,
    ) {
        let floor = solid_tet4s
            .iter()
            .map(|solid| solid.id.0)
            .chain(solid_hex8s.iter().map(|solid| solid.id.0))
            .max()
            .map(|id| id.saturating_add(1))
            .unwrap_or(0);
        self.next_solid_id = self.next_solid_id.max(next_solid).max(floor);
        self.solid_tet4s = solid_tet4s;
        self.solid_hex8s = solid_hex8s;
        self.solid_loads = solid_loads;
    }

    // ── Shells ────────────────────────────────────────────────────────

    /// All flat shell elements, in insertion order.
    pub fn shells(&self) -> &[EditShell] {
        &self.shells
    }

    /// One shell by id.
    pub fn shell(&self, id: ShellId) -> Option<&EditShell> {
        self.shells.iter().find(|shell| shell.id == id)
    }

    /// Position of a shell in [`shells`](Self::shells) — the index the
    /// analysis crate assigns it, in insertion order.
    pub fn shell_index(&self, id: ShellId) -> Option<usize> {
        self.shells.iter().position(|shell| shell.id == id)
    }

    /// Number of shell elements.
    pub fn n_shells(&self) -> usize {
        self.shells.len()
    }

    /// Next shell id the model will allocate (never reused).
    pub fn next_shell_id(&self) -> u32 {
        self.next_shell_id
    }

    /// Add a flat four-node shell and return its stable id.
    ///
    /// The corners must exist, be distinct, and define a non-degenerate
    /// coplanar quad (the same checks schema v5 applies).  The shell starts
    /// with the default Mindlin shear correction factor `5/6`; use
    /// [`set_shell_thickness`](Self::set_shell_thickness) /
    /// [`set_shell_material`](Self::set_shell_material) afterwards.
    pub fn add_shell(
        &mut self,
        nodes: [NodeId; 4],
        material_id: Option<MaterialId>,
        thickness: f64,
    ) -> Result<ShellId, EditError> {
        self.validate_shell_inputs(nodes, material_id, thickness, SHELL_DEFAULT_SHEAR)?;
        let id = ShellId(self.next_shell_id);
        self.next_shell_id = self.next_shell_id.saturating_add(1);
        self.shells.push(EditShell {
            id,
            nodes,
            material_id,
            thickness,
            shear_correction: SHELL_DEFAULT_SHEAR,
        });
        self.bump_revision();
        Ok(id)
    }

    /// Delete a shell and its pressure loads.
    pub fn remove_shell(&mut self, id: ShellId) -> Result<(), EditError> {
        if self.shell(id).is_none() {
            return Err(EditError::ShellNotFound(id));
        }
        self.shells.retain(|shell| shell.id != id);
        self.shell_pressures.retain(|(shell, _, _)| *shell != id);
        self.bump_revision();
        Ok(())
    }

    /// Assign (or clear) a shell's material table entry.
    pub fn set_shell_material(
        &mut self,
        id: ShellId,
        material_id: Option<MaterialId>,
    ) -> Result<(), EditError> {
        if let Some(material) = material_id
            && self.material(material).is_none()
        {
            return Err(EditError::MaterialNotFound(material));
        }
        let shell = self
            .shells
            .iter_mut()
            .find(|shell| shell.id == id)
            .ok_or(EditError::ShellNotFound(id))?;
        if shell.material_id == material_id {
            return Ok(());
        }
        shell.material_id = material_id;
        self.bump_revision();
        Ok(())
    }

    /// Set a shell's thickness (metres), keeping the shear correction factor.
    pub fn set_shell_thickness(&mut self, id: ShellId, thickness: f64) -> Result<(), EditError> {
        validate_shell_thickness(thickness)?;
        let shell = self
            .shells
            .iter_mut()
            .find(|shell| shell.id == id)
            .ok_or(EditError::ShellNotFound(id))?;
        if shell.thickness == thickness {
            return Ok(());
        }
        shell.thickness = thickness;
        self.bump_revision();
        Ok(())
    }

    /// Set a shell's Mindlin shear correction factor, which must lie in
    /// `(0, 1]`.
    pub fn set_shell_shear_correction(
        &mut self,
        id: ShellId,
        shear_correction: f64,
    ) -> Result<(), EditError> {
        validate_shear_correction(shear_correction)?;
        let shell = self
            .shells
            .iter_mut()
            .find(|shell| shell.id == id)
            .ok_or(EditError::ShellNotFound(id))?;
        if shell.shear_correction == shear_correction {
            return Ok(());
        }
        shell.shear_correction = shear_correction;
        self.bump_revision();
        Ok(())
    }

    /// Shared validation for [`add_shell`](Self::add_shell): node references,
    /// distinctness, the planar-quad geometry rules and a valid material id.
    ///
    /// The geometry check reuses the schema-v5 rules
    /// ([`structural_model::validate_quad_geometry`]), so the app cannot create
    /// a shell that v5 would reject.
    fn validate_shell_inputs(
        &self,
        nodes: [NodeId; 4],
        material_id: Option<MaterialId>,
        thickness: f64,
        shear_correction: f64,
    ) -> Result<(), EditError> {
        for node in nodes {
            if self.node(node).is_none() {
                return Err(EditError::NodeNotFound(node));
            }
        }
        for (index, node) in nodes.iter().enumerate() {
            if nodes[index + 1..].contains(node) {
                return Err(EditError::InvalidShellGeometry(format!(
                    "node N{} is used more than once",
                    node.0
                )));
            }
        }
        validate_shell_thickness(thickness)?;
        validate_shear_correction(shear_correction)?;
        if let Some(material) = material_id
            && self.material(material).is_none()
        {
            return Err(EditError::MaterialNotFound(material));
        }
        let coords = self.shell_coords(nodes);
        structural_model::validate_quad_geometry(&coords)
            .map_err(|message| EditError::InvalidShellGeometry(message.to_string()))?;
        Ok(())
    }

    /// Global coordinates of four shell corners, in element order.
    fn shell_coords(&self, nodes: [NodeId; 4]) -> [[f64; 3]; 4] {
        std::array::from_fn(|index| {
            let node = self
                .node(nodes[index])
                .expect("validate_shell_inputs checked the corners");
            [node.x, node.y, node.z]
        })
    }

    // ── Case-tagged shell pressure operations ─────────────────────────

    /// Set the uniform pressure (N/m²) on a shell in the **active** case,
    /// replacing any existing pressure for that (shell, case).
    ///
    /// A positive pressure acts along the shell's positive normal (its
    /// counter-clockwise node order).  The value must be finite; `0.0` is a
    /// valid (zero) pressure.
    pub fn set_shell_pressure(&mut self, id: ShellId, pressure: f64) -> Result<(), EditError> {
        if !pressure.is_finite() {
            return Err(EditError::NonFiniteLoad);
        }
        if self.shell(id).is_none() {
            return Err(EditError::ShellNotFound(id));
        }
        let case = self.active_case;
        if let Some((_, existing, _)) = self
            .shell_pressures
            .iter_mut()
            .find(|(shell, _, c)| *shell == id && *c == case)
        {
            if *existing == pressure {
                return Ok(());
            }
            *existing = pressure;
        } else {
            self.shell_pressures.push((id, pressure, case));
        }
        self.bump_revision();
        Ok(())
    }

    /// Clear the pressure on a shell in the **active** case.
    pub fn clear_shell_pressure(&mut self, id: ShellId) -> Result<(), EditError> {
        if self.shell(id).is_none() {
            return Err(EditError::ShellNotFound(id));
        }
        let case = self.active_case;
        let had_load = self
            .shell_pressures
            .iter()
            .any(|(shell, _, c)| *shell == id && *c == case);
        if !had_load {
            return Ok(());
        }
        self.shell_pressures
            .retain(|(shell, _, c)| !(*shell == id && *c == case));
        self.bump_revision();
        Ok(())
    }

    /// Pressure on a shell in the **active** case, if any.
    pub fn shell_pressure(&self, id: ShellId) -> Option<f64> {
        let case = self.active_case;
        self.shell_pressures
            .iter()
            .find(|(shell, _, c)| *shell == id && *c == case)
            .map(|(_, pressure, _)| *pressure)
    }

    /// Shell pressures of the **active** case (shell id + pressure).
    pub fn shell_pressures(&self) -> Vec<(ShellId, f64)> {
        self.shell_pressures
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .map(|(shell, pressure, _)| (*shell, *pressure))
            .collect()
    }

    /// Shell pressures of **every** case, with their case tag.
    pub fn shell_pressures_all(&self) -> &[(ShellId, f64, LoadCaseId)] {
        &self.shell_pressures
    }

    /// Shell pressures of a **specific** case (shell id + pressure).
    pub fn shell_pressures_in(&self, case: LoadCaseId) -> Vec<(ShellId, f64)> {
        self.shell_pressures
            .iter()
            .filter(|(_, _, c)| *c == case)
            .map(|(shell, pressure, _)| (*shell, *pressure))
            .collect()
    }

    /// Number of shell pressure records in the active case.
    pub fn n_shell_pressures(&self) -> usize {
        self.shell_pressures
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .count()
    }

    // ── Solids ────────────────────────────────────────────────────────

    /// All four-node tetrahedron solids, in insertion order.
    pub fn solid_tet4s(&self) -> &[EditSolidTet4] {
        &self.solid_tet4s
    }

    /// All eight-node hexahedron solids, in insertion order.
    pub fn solid_hex8s(&self) -> &[EditSolidHex8] {
        &self.solid_hex8s
    }

    /// Number of solid elements of both kinds.
    pub fn n_solids(&self) -> usize {
        self.solid_tet4s.len() + self.solid_hex8s.len()
    }

    /// Next solid id the model will allocate (never reused).
    pub fn next_solid_id(&self) -> u32 {
        self.next_solid_id
    }

    /// Which kind a solid id names, if it exists.
    pub fn solid_kind(&self, id: SolidId) -> Option<EditSolidKind> {
        if self.solid_tet4s.iter().any(|solid| solid.id == id) {
            Some(EditSolidKind::Tet4)
        } else if self.solid_hex8s.iter().any(|solid| solid.id == id) {
            Some(EditSolidKind::Hex8)
        } else {
            None
        }
    }

    /// A solid's node list, in element order.
    pub fn solid_nodes(&self, id: SolidId) -> Option<Vec<NodeId>> {
        if let Some(solid) = self.solid_tet4s.iter().find(|solid| solid.id == id) {
            return Some(solid.nodes.to_vec());
        }
        self.solid_hex8s
            .iter()
            .find(|solid| solid.id == id)
            .map(|solid| solid.nodes.to_vec())
    }

    /// A solid's material table entry (`None` when unassigned or missing).
    pub fn solid_material(&self, id: SolidId) -> Option<Option<MaterialId>> {
        if let Some(solid) = self.solid_tet4s.iter().find(|solid| solid.id == id) {
            return Some(solid.material_id);
        }
        self.solid_hex8s
            .iter()
            .find(|solid| solid.id == id)
            .map(|solid| solid.material_id)
    }

    /// Add a four-node tetrahedron and return its stable id.
    pub fn add_solid_tet4(
        &mut self,
        nodes: [NodeId; 4],
        material_id: Option<MaterialId>,
    ) -> Result<SolidId, EditError> {
        self.validate_solid_nodes(&nodes)?;
        self.validate_solid_material(material_id)?;
        let coords = self.solid_coords(&nodes);
        structural_model::validate_tet4_geometry(&coords)
            .map_err(|message| EditError::InvalidSolidGeometry(message.to_string()))?;
        let id = SolidId(self.next_solid_id);
        self.next_solid_id = self.next_solid_id.saturating_add(1);
        self.solid_tet4s.push(EditSolidTet4 {
            id,
            nodes,
            material_id,
        });
        self.bump_revision();
        Ok(id)
    }

    /// Add an eight-node hexahedron and return its stable id.
    pub fn add_solid_hex8(
        &mut self,
        nodes: [NodeId; 8],
        material_id: Option<MaterialId>,
    ) -> Result<SolidId, EditError> {
        self.validate_solid_nodes(&nodes)?;
        self.validate_solid_material(material_id)?;
        let coords = self.solid_coords(&nodes);
        structural_model::validate_hex8_geometry(&coords)
            .map_err(|message| EditError::InvalidSolidGeometry(message.to_string()))?;
        let id = SolidId(self.next_solid_id);
        self.next_solid_id = self.next_solid_id.saturating_add(1);
        self.solid_hex8s.push(EditSolidHex8 {
            id,
            nodes,
            material_id,
        });
        self.bump_revision();
        Ok(id)
    }

    /// Delete a solid (either kind) and its body loads.
    pub fn remove_solid(&mut self, id: SolidId) -> Result<(), EditError> {
        if self.solid_kind(id).is_none() {
            return Err(EditError::SolidNotFound(id));
        }
        self.solid_tet4s.retain(|solid| solid.id != id);
        self.solid_hex8s.retain(|solid| solid.id != id);
        self.solid_loads.retain(|(solid, _, _, _)| *solid != id);
        self.bump_revision();
        Ok(())
    }

    /// Assign (or clear) a solid's material table entry.
    pub fn set_solid_material(
        &mut self,
        id: SolidId,
        material_id: Option<MaterialId>,
    ) -> Result<(), EditError> {
        self.validate_solid_material(material_id)?;
        let current = self
            .solid_material(id)
            .ok_or(EditError::SolidNotFound(id))?;
        if current == material_id {
            return Ok(());
        }
        if let Some(solid) = self.solid_tet4s.iter_mut().find(|solid| solid.id == id) {
            solid.material_id = material_id;
        } else if let Some(solid) = self.solid_hex8s.iter_mut().find(|solid| solid.id == id) {
            solid.material_id = material_id;
        }
        self.bump_revision();
        Ok(())
    }

    /// Signed volume of a solid (positive for the accepted node orders).
    pub fn solid_volume(&self, id: SolidId) -> Option<f64> {
        if let Some(solid) = self.solid_tet4s.iter().find(|solid| solid.id == id) {
            let coords = self.solid_coords(&solid.nodes);
            return Some(structural_model::tet4_signed_volume(&coords));
        }
        self.solid_hex8s
            .iter()
            .find(|solid| solid.id == id)
            .map(|solid| structural_model::hex8_volume(&self.solid_coords(&solid.nodes)))
    }

    /// Analysis element index of a solid: Tet4s first (storage order), then
    /// Hex8s, matching the order [`to_frame_model_for_case`] adds them.
    pub fn solid_index(&self, id: SolidId) -> Option<usize> {
        if let Some(index) = self.solid_tet4s.iter().position(|solid| solid.id == id) {
            return Some(index);
        }
        self.solid_hex8s
            .iter()
            .position(|solid| solid.id == id)
            .map(|index| self.solid_tet4s.len() + index)
    }

    /// Node references, distinctness and existence for either solid kind.
    fn validate_solid_nodes<const N: usize>(&self, nodes: &[NodeId; N]) -> Result<(), EditError> {
        for node in nodes {
            if self.node(*node).is_none() {
                return Err(EditError::NodeNotFound(*node));
            }
        }
        for (index, node) in nodes.iter().enumerate() {
            if nodes[index + 1..].contains(node) {
                return Err(EditError::InvalidSolidGeometry(format!(
                    "node N{} is used more than once",
                    node.0
                )));
            }
        }
        Ok(())
    }

    /// A solid's material must exist when one is assigned.
    fn validate_solid_material(&self, material_id: Option<MaterialId>) -> Result<(), EditError> {
        if let Some(material) = material_id
            && self.material(material).is_none()
        {
            return Err(EditError::MaterialNotFound(material));
        }
        Ok(())
    }

    /// Global coordinates of a solid's nodes, in element order.
    fn solid_coords<const N: usize>(&self, nodes: &[NodeId; N]) -> [[f64; 3]; N] {
        std::array::from_fn(|index| {
            let node = self
                .node(nodes[index])
                .expect("validate_solid_nodes checked the nodes");
            [node.x, node.y, node.z]
        })
    }

    // ── Case-tagged solid body-load operations ────────────────────────

    /// Set a solid's uniform body load in the **active** case: `direction`
    /// (normalised here, must be non-zero) and the **total** force in newtons.
    pub fn set_solid_load(
        &mut self,
        id: SolidId,
        direction: [f64; 3],
        magnitude: f64,
    ) -> Result<(), EditError> {
        if !magnitude.is_finite() {
            return Err(EditError::InvalidSolidLoad(
                "magnitude must be finite".into(),
            ));
        }
        if direction.iter().any(|value| !value.is_finite()) {
            return Err(EditError::InvalidSolidLoad(
                "direction components must be finite".into(),
            ));
        }
        let norm = direction[0].hypot(direction[1]).hypot(direction[2]);
        if norm == 0.0 {
            return Err(EditError::InvalidSolidLoad(
                "direction must be a non-zero vector".into(),
            ));
        }
        if self.solid_kind(id).is_none() {
            return Err(EditError::SolidNotFound(id));
        }
        let unit = [
            direction[0] / norm,
            direction[1] / norm,
            direction[2] / norm,
        ];
        let case = self.active_case;
        if let Some((_, existing_direction, existing_magnitude, _)) = self
            .solid_loads
            .iter_mut()
            .find(|(solid, _, _, c)| *solid == id && *c == case)
        {
            if *existing_direction == unit && *existing_magnitude == magnitude {
                return Ok(());
            }
            *existing_direction = unit;
            *existing_magnitude = magnitude;
        } else {
            self.solid_loads.push((id, unit, magnitude, case));
        }
        self.bump_revision();
        Ok(())
    }

    /// Clear a solid's body load in the **active** case.
    pub fn clear_solid_load(&mut self, id: SolidId) -> Result<(), EditError> {
        if self.solid_kind(id).is_none() {
            return Err(EditError::SolidNotFound(id));
        }
        let case = self.active_case;
        let had_load = self
            .solid_loads
            .iter()
            .any(|(solid, _, _, c)| *solid == id && *c == case);
        if !had_load {
            return Ok(());
        }
        self.solid_loads
            .retain(|(solid, _, _, c)| !(*solid == id && *c == case));
        self.bump_revision();
        Ok(())
    }

    /// A solid's body load in the **active** case: unit direction + total N.
    pub fn solid_load(&self, id: SolidId) -> Option<([f64; 3], f64)> {
        let case = self.active_case;
        self.solid_loads
            .iter()
            .find(|(solid, _, _, c)| *solid == id && *c == case)
            .map(|(_, direction, magnitude, _)| (*direction, *magnitude))
    }

    /// Body loads of the **active** case: solid id + unit direction + total N.
    pub fn solid_loads(&self) -> Vec<(SolidId, [f64; 3], f64)> {
        self.solid_loads
            .iter()
            .filter(|(_, _, _, c)| *c == self.active_case)
            .map(|(solid, direction, magnitude, _)| (*solid, *direction, *magnitude))
            .collect()
    }

    /// Body loads of **every** case, with their case tag.
    pub fn solid_loads_all(&self) -> &[(SolidId, [f64; 3], f64, LoadCaseId)] {
        &self.solid_loads
    }

    /// Body loads of a **specific** case.
    pub fn solid_loads_in(&self, case: LoadCaseId) -> Vec<(SolidId, [f64; 3], f64)> {
        self.solid_loads
            .iter()
            .filter(|(_, _, _, c)| *c == case)
            .map(|(solid, direction, magnitude, _)| (*solid, *direction, *magnitude))
            .collect()
    }

    /// Number of solid body-load records in the active case.
    pub fn n_solid_loads(&self) -> usize {
        self.solid_loads
            .iter()
            .filter(|(_, _, _, c)| *c == self.active_case)
            .count()
    }

    /// Solids (either kind) whose node list includes `id`, in storage order.
    pub fn solids_referencing_node(&self, id: NodeId) -> Vec<SolidId> {
        self.solid_tet4s
            .iter()
            .filter(|solid| solid.nodes.contains(&id))
            .map(|solid| solid.id)
            .chain(
                self.solid_hex8s
                    .iter()
                    .filter(|solid| solid.nodes.contains(&id))
                    .map(|solid| solid.id),
            )
            .collect()
    }

    // ── Regular-grid mesh generation ──────────────────────────────────

    /// Fill a parallelogram-shaped region with a regular `nu × nv` grid of
    /// flat `Quad4` shells.
    ///
    /// `region.u` and `region.v` are the **edge vectors of the whole region**
    /// (not of one element): the grid runs from `origin` to `origin + u` in
    /// `nu` divisions and to `origin + v` in `nv` divisions.  All nodes are
    /// welded against the existing model first (see [`MESH_WELD_TOL_RELATIVE`]),
    /// so a mesh generated next to an earlier one shares the seam
    /// **nodes, not just coordinates** — otherwise the two panels would look
    /// continuous and be structurally disconnected.
    ///
    /// # Conventions
    ///
    /// * Node `(i, j)` sits at `origin + u·(i/nu) + v·(j/nv)`; the flat
    ///   node index is `i·(nv+1) + j`.
    /// * Cell `(i, j)` is `[(i,j), (i+1,j), (i+1,j+1), (i,j+1)]`, i.e.
    ///   **counter-clockwise seen from the positive normal**
    ///   `normalize(u × v)` — the same order [`EditShell`] and
    ///   [`scene::quad_normal`](crate::scene::quad_normal) use, so a positive
    ///   pressure pushes along `+u × v`.
    /// * The material may be `None` while building; the analysis refuses such
    ///   a shell rather than guessing `E`/`ν` ([`EditError::ShellMaterialMissing`]).
    ///
    /// The whole mesh is **one atomic edit**: every argument and every
    /// generated element is validated before the model is touched, and a
    /// success bumps [`revision`](Self::revision) exactly once, so one undo
    /// removes the whole mesh.
    pub fn add_shell_mesh(
        &mut self,
        region: MeshAxes,
        nu: usize,
        nv: usize,
        material: Option<MaterialId>,
        thickness: f64,
        shear_correction: f64,
    ) -> Result<MeshReport, EditError> {
        if nu < 1 || nv < 1 {
            return Err(EditError::InvalidMeshSpec(format!(
                "the divisions must be at least 1, got {nu} (u) × {nv} (v)"
            )));
        }
        let length_u = mesh_edge_length("u", region.u)?;
        let length_v = mesh_edge_length("v", region.v)?;
        mesh_origin(region.origin)?;
        mesh_normal(region.u, region.v, length_u, length_v)?;
        validate_shell_thickness(thickness)?;
        validate_shear_correction(shear_correction)?;
        if let Some(material) = material
            && self.material(material).is_none()
        {
            return Err(EditError::MaterialNotFound(material));
        }

        let (node_count, element_count) = mesh_counts(nu, nv)?;
        let tol = mesh_weld_tolerance(length_u.max(length_v));

        // 1. Plan every grid node (welding against the existing model) without
        //    mutating `self`.
        let nodes_wide = nv + 1;
        let mut positions = Vec::with_capacity(node_count);
        for i in 0..=nu {
            let a = i as f64 / nu as f64;
            for j in 0..=nv {
                let b = j as f64 / nv as f64;
                positions.push([
                    region.origin[0] + region.u[0] * a + region.v[0] * b,
                    region.origin[1] + region.u[1] * a + region.v[1] * b,
                    region.origin[2] + region.u[2] * a + region.v[2] * b,
                ]);
            }
        }
        let plan = self.plan_mesh_nodes(&positions, tol);
        let node_at = |i: usize, j: usize| plan.ids[i * nodes_wide + j];
        let position_of = |id: NodeId| plan.position(id);

        // 2. Build and validate every quad before touching the model, so a
        //    degenerate cell cannot leave a half-generated mesh behind.
        let mut quads = Vec::with_capacity(element_count);
        for i in 0..nu {
            for j in 0..nv {
                let quad = [
                    node_at(i, j),
                    node_at(i + 1, j),
                    node_at(i + 1, j + 1),
                    node_at(i, j + 1),
                ];
                let coords = [
                    position_of(quad[0]),
                    position_of(quad[1]),
                    position_of(quad[2]),
                    position_of(quad[3]),
                ];
                structural_model::validate_quad_geometry(&coords).map_err(|message| {
                    EditError::InvalidShellGeometry(format!(
                        "cell ({i}, {j}): {message}; check the divisions and u/v"
                    ))
                })?;
                quads.push(quad);
            }
        }

        // 3. Commit: nodes, then elements, one revision bump for the lot.
        let (created, reused) = plan.commit_nodes(&mut self.nodes, &mut self.next_node_id);
        for quad in &quads {
            let id = ShellId(self.next_shell_id);
            self.next_shell_id = self.next_shell_id.saturating_add(1);
            self.shells.push(EditShell {
                id,
                nodes: *quad,
                material_id: material,
                thickness,
                shear_correction,
            });
        }
        self.bump_revision();
        Ok(MeshReport {
            nodes_created: created,
            nodes_reused: reused,
            elements_created: quads.len(),
        })
    }

    /// Fill a parallelepiped-shaped block with a regular `nu × nv × nw` grid
    /// of `Hex8` solids.
    ///
    /// `block.u`, `block.v` and `block.w` are the **edge vectors of the whole
    /// block**; the grid runs from `origin` to `origin + u + v + w`.  Nodes
    /// are welded exactly as in [`add_shell_mesh`](Self::add_shell_mesh).
    ///
    /// # Conventions
    ///
    /// * Node `(i, j, k)` sits at `origin + u·(i/nu) + v·(j/nv) + w·(k/nw)`.
    /// * Cell `(i, j, k)` uses the core element's order — the **bottom face
    ///   counter-clockwise seen from `+u × v`, then the top face offset by one
    ///   `w` step in the same order**:
    ///   `[(i,j,k), (i+1,j,k), (i+1,j+1,k), (i,j+1,k)]` followed by the same
    ///   four one `k+1` level up.  This is exactly
    ///   [`EditSolidHex8`]'s / `structural-analysis`'s convention, so every
    ///   face is wound outward and the volume is positive.
    /// * `w` must therefore point to the **positive-normal side**:
    ///   `det[u, v, w] > 0`.  A block extruded along `−normal` is rejected as
    ///   inverted rather than silently generating negative-volume elements.
    ///
    /// Like the shell mesh, the whole block is one atomic edit: arguments and
    /// every element are validated first, then one revision bump covers all
    /// of it.
    pub fn add_hex_mesh(
        &mut self,
        block: MeshBox,
        nu: usize,
        nv: usize,
        nw: usize,
        material: Option<MaterialId>,
    ) -> Result<MeshReport, EditError> {
        if nu < 1 || nv < 1 || nw < 1 {
            return Err(EditError::InvalidMeshSpec(format!(
                "the divisions must be at least 1, got {nu} (u) × {nv} (v) × {nw} (w)"
            )));
        }
        let length_u = mesh_edge_length("u", block.u)?;
        let length_v = mesh_edge_length("v", block.v)?;
        let length_w = mesh_edge_length("w", block.w)?;
        mesh_origin(block.origin)?;
        mesh_normal(block.u, block.v, length_u, length_v)?;
        let det = dot3(block.u, cross3(block.v, block.w));
        if !det.is_finite() {
            return Err(EditError::InvalidMeshSpec(
                "the block's w vector is not finite".into(),
            ));
        }
        let volume_scale = length_u * length_v * length_w;
        if det <= 1e-12 * volume_scale {
            return Err(EditError::InvalidMeshSpec(format!(
                "the block is inverted or degenerate: det[u, v, w] = {det:e} must be \
                 positive (w has to point to the +u × v side)"
            )));
        }
        if let Some(material) = material
            && self.material(material).is_none()
        {
            return Err(EditError::MaterialNotFound(material));
        }

        let (node_count, element_count) = mesh_counts_3(nu, nv, nw)?;
        let tol = mesh_weld_tolerance(length_u.max(length_v).max(length_w));

        let stride_j = nw + 1;
        let stride_i = (nv + 1) * stride_j;
        let mut positions = Vec::with_capacity(node_count);
        for i in 0..=nu {
            let a = i as f64 / nu as f64;
            for j in 0..=nv {
                let b = j as f64 / nv as f64;
                for k in 0..=nw {
                    let c = k as f64 / nw as f64;
                    positions.push([
                        block.origin[0] + block.u[0] * a + block.v[0] * b + block.w[0] * c,
                        block.origin[1] + block.u[1] * a + block.v[1] * b + block.w[1] * c,
                        block.origin[2] + block.u[2] * a + block.v[2] * b + block.w[2] * c,
                    ]);
                }
            }
        }
        let plan = self.plan_mesh_nodes(&positions, tol);
        let node_at = |i: usize, j: usize, k: usize| plan.ids[i * stride_i + j * stride_j + k];
        let position_of = |id: NodeId| plan.position(id);

        let mut hexes = Vec::with_capacity(element_count);
        for i in 0..nu {
            for j in 0..nv {
                for k in 0..nw {
                    let hex = [
                        node_at(i, j, k),
                        node_at(i + 1, j, k),
                        node_at(i + 1, j + 1, k),
                        node_at(i, j + 1, k),
                        node_at(i, j, k + 1),
                        node_at(i + 1, j, k + 1),
                        node_at(i + 1, j + 1, k + 1),
                        node_at(i, j + 1, k + 1),
                    ];
                    let coords = [
                        position_of(hex[0]),
                        position_of(hex[1]),
                        position_of(hex[2]),
                        position_of(hex[3]),
                        position_of(hex[4]),
                        position_of(hex[5]),
                        position_of(hex[6]),
                        position_of(hex[7]),
                    ];
                    structural_model::validate_hex8_geometry(&coords).map_err(|message| {
                        EditError::InvalidSolidGeometry(format!(
                            "cell ({i}, {j}, {k}): {message}; check the divisions and u/v/w"
                        ))
                    })?;
                    hexes.push(hex);
                }
            }
        }

        let (created, reused) = plan.commit_nodes(&mut self.nodes, &mut self.next_node_id);
        for hex in &hexes {
            let id = SolidId(self.next_solid_id);
            self.next_solid_id = self.next_solid_id.saturating_add(1);
            self.solid_hex8s.push(EditSolidHex8 {
                id,
                nodes: *hex,
                material_id: material,
            });
        }
        self.bump_revision();
        Ok(MeshReport {
            nodes_created: created,
            nodes_reused: reused,
            elements_created: hexes.len(),
        })
    }

    /// Weld-aware placement plan for one mesh: maps every requested position
    /// to an existing node (within `tol`) or to a freshly reserved id.
    ///
    /// Ids are reserved from [`next_node_id`](Self::next_node_id) in request
    /// order but nothing is written to the model until
    /// [`MeshNodePlan::commit_nodes`], so a validation failure upstream leaves
    /// the model untouched.
    fn plan_mesh_nodes(&self, positions: &[[f64; 3]], tol: f64) -> MeshNodePlan {
        let mut welder = NodeWelder::new(&self.nodes, tol);
        let mut ids = Vec::with_capacity(positions.len());
        let mut created: Vec<(NodeId, [f64; 3])> = Vec::new();
        let mut resolved: HashMap<NodeId, [f64; 3]> = HashMap::new();
        let mut next = self.next_node_id;
        for &position in positions {
            match welder.find(position) {
                Some(existing) => ids.push(existing),
                None => {
                    let id = NodeId(next);
                    next = next.saturating_add(1);
                    welder.insert(id, position);
                    created.push((id, position));
                    resolved.insert(id, position);
                    ids.push(id);
                }
            }
        }
        // One pass over the model resolves the welded (pre-existing) ids.
        let wanted: std::collections::HashSet<NodeId> = ids
            .iter()
            .copied()
            .filter(|id| !resolved.contains_key(id))
            .collect();
        if !wanted.is_empty() {
            for node in &self.nodes {
                if wanted.contains(&node.id) {
                    resolved.insert(node.id, [node.x, node.y, node.z]);
                }
            }
        }
        MeshNodePlan {
            ids,
            created,
            positions: resolved,
        }
    }

    // ── Section / material identity tables ────────────────────────────

    /// Restore the model-owned section and material tables.
    ///
    /// Intended for deserialization (the v5 bridge): the caller passes the
    /// counters read from [`structural_model::IdCounters`], and they are never
    /// lowered below `max(id) + 1`, so a deleted entry's id stays retired.
    pub fn restore_section_material_tables(
        &mut self,
        sections: Vec<EditSection>,
        materials: Vec<EditMaterial>,
        next_section: u64,
        next_material: u64,
    ) {
        let section_floor = sections
            .iter()
            .map(|section| section.id.0.saturating_add(1))
            .max()
            .unwrap_or(1);
        let material_floor = materials
            .iter()
            .map(|material| material.id.0.saturating_add(1))
            .max()
            .unwrap_or(1);
        self.next_section_id = next_section.max(section_floor).max(1);
        self.next_material_id = next_material.max(material_floor).max(1);
        self.sections = sections;
        self.materials = materials;
    }

    /// Drop all section/material identity and table data.
    ///
    /// Used by the v1–v4 load path: those documents have no ids, so their
    /// members must stay on the legacy scalar path (there is nothing to map
    /// 1:1).  A later v5 save then deduplicates by fingerprint exactly as it
    /// did before identity existed.  Not an engineering edit — the revision is
    /// deliberately left untouched (the caller is constructing a model).
    pub fn detach_section_material_identity(&mut self) {
        self.sections.clear();
        self.materials.clear();
        self.next_section_id = 1;
        self.next_material_id = 1;
        for member in &mut self.members {
            member.section_id = None;
            member.material_id = None;
        }
    }

    /// All model-owned section table entries.
    pub fn sections(&self) -> &[EditSection] {
        &self.sections
    }

    /// All model-owned material table entries.
    pub fn materials(&self) -> &[EditMaterial] {
        &self.materials
    }

    /// One section table entry by id.
    pub fn section(&self, id: SectionId) -> Option<&EditSection> {
        self.sections.iter().find(|section| section.id == id)
    }

    /// One material table entry by id.
    pub fn material(&self, id: MaterialId) -> Option<&EditMaterial> {
        self.materials.iter().find(|material| material.id == id)
    }

    /// Next section id the table will allocate (never lowered on restore).
    pub fn next_section_id(&self) -> u64 {
        self.next_section_id
    }

    /// Next material id the table will allocate (never lowered on restore).
    pub fn next_material_id(&self) -> u64 {
        self.next_material_id
    }

    /// Add a section table entry and return its stable id.
    pub fn add_section(
        &mut self,
        name: impl Into<String>,
        area: f64,
        iy: f64,
        iz: f64,
        j: f64,
    ) -> Result<SectionId, EditError> {
        validate_section_properties(area, iy, iz, j)?;
        let id = SectionId(self.next_section_id.max(1));
        self.next_section_id = id.0.saturating_add(1);
        self.sections.push(EditSection {
            id,
            name: name.into(),
            area,
            iy,
            iz,
            j,
        });
        self.bump_revision();
        Ok(id)
    }

    /// Add a material table entry and return its stable id.
    pub fn add_material(
        &mut self,
        name: impl Into<String>,
        e: f64,
        g: f64,
        rho: f64,
    ) -> Result<MaterialId, EditError> {
        validate_material(e, g, rho)?;
        let id = MaterialId(self.next_material_id.max(1));
        self.next_material_id = id.0.saturating_add(1);
        self.materials.push(EditMaterial {
            id,
            name: name.into(),
            e,
            g,
            rho,
            alpha: 0.0,
        });
        self.bump_revision();
        Ok(id)
    }

    /// Rename a section table entry.
    ///
    /// Names are trimmed; an empty name is refused.  Renaming does not change
    /// any member's cached scalars, so no recomputation is needed.
    pub fn rename_section(&mut self, id: SectionId, name: &str) -> Result<(), EditError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(EditError::InvalidSection(
                "name must not be empty".to_string(),
            ));
        }
        let entry = self
            .sections
            .iter_mut()
            .find(|section| section.id == id)
            .ok_or(EditError::SectionNotFound(id))?;
        if entry.name == name {
            return Ok(());
        }
        entry.name = name.to_string();
        self.bump_revision();
        Ok(())
    }

    /// Rename a material table entry (see [`rename_section`](Self::rename_section)).
    pub fn rename_material(&mut self, id: MaterialId, name: &str) -> Result<(), EditError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(EditError::InvalidMaterial(
                "name must not be empty".to_string(),
            ));
        }
        let entry = self
            .materials
            .iter_mut()
            .find(|material| material.id == id)
            .ok_or(EditError::MaterialNotFound(id))?;
        if entry.name == name {
            return Ok(());
        }
        entry.name = name.to_string();
        self.bump_revision();
        Ok(())
    }

    /// Edit a section's properties and refresh **every** member linked to it
    /// in the same mutation.
    pub fn set_section_properties(
        &mut self,
        id: SectionId,
        area: f64,
        iy: f64,
        iz: f64,
        j: f64,
    ) -> Result<(), EditError> {
        validate_section_properties(area, iy, iz, j)?;
        let entry = self
            .sections
            .iter_mut()
            .find(|section| section.id == id)
            .ok_or(EditError::SectionNotFound(id))?;
        if entry.area == area && entry.iy == iy && entry.iz == iz && entry.j == j {
            return Ok(());
        }
        entry.area = area;
        entry.iy = iy;
        entry.iz = iz;
        entry.j = j;
        let referencing: Vec<MemberId> = self
            .members
            .iter()
            .filter(|member| member.section_id == Some(id))
            .map(|member| member.id)
            .collect();
        for member in referencing {
            self.recompute_member_properties(member)?;
        }
        self.bump_revision();
        debug_assert!(
            self.members_with_stale_properties().is_empty(),
            "section edit left stale member caches"
        );
        Ok(())
    }

    /// Edit a material's `E`, `G` and `ρ` and refresh **every** member linked
    /// to it in the same mutation.
    pub fn set_material_properties(
        &mut self,
        id: MaterialId,
        e: f64,
        g: f64,
        rho: f64,
    ) -> Result<(), EditError> {
        validate_material(e, g, rho)?;
        let entry = self
            .materials
            .iter_mut()
            .find(|material| material.id == id)
            .ok_or(EditError::MaterialNotFound(id))?;
        if entry.e == e && entry.g == g && entry.rho == rho {
            return Ok(());
        }
        entry.e = e;
        entry.g = g;
        entry.rho = rho;
        let referencing: Vec<MemberId> = self
            .members
            .iter()
            .filter(|member| member.material_id == Some(id))
            .map(|member| member.id)
            .collect();
        for member in referencing {
            self.recompute_member_properties(member)?;
        }
        self.bump_revision();
        debug_assert!(
            self.members_with_stale_properties().is_empty(),
            "material edit left stale member caches"
        );
        Ok(())
    }

    /// Assign a section table entry to a member and refresh its cache.
    ///
    /// This is the only identity-changing section path (besides member
    /// creation); several members assigned the same id share the entry and are
    /// all refreshed by [`set_section_properties`](Self::set_section_properties).
    pub fn assign_section(
        &mut self,
        member: MemberId,
        section: SectionId,
    ) -> Result<(), EditError> {
        if self.section(section).is_none() {
            return Err(EditError::SectionNotFound(section));
        }
        let entry = self
            .members
            .iter_mut()
            .find(|entry| entry.id == member)
            .ok_or(EditError::MemberNotFound(member))?;
        if entry.section_id == Some(section) {
            return Ok(());
        }
        entry.section_id = Some(section);
        self.recompute_member_properties(member)?;
        self.bump_revision();
        debug_assert!(
            self.members_with_stale_properties().is_empty(),
            "section assignment left a stale member cache"
        );
        Ok(())
    }

    /// Assign a material table entry to a member and refresh its cache.
    pub fn assign_material(
        &mut self,
        member: MemberId,
        material: MaterialId,
    ) -> Result<(), EditError> {
        if self.material(material).is_none() {
            return Err(EditError::MaterialNotFound(material));
        }
        let entry = self
            .members
            .iter_mut()
            .find(|entry| entry.id == member)
            .ok_or(EditError::MemberNotFound(member))?;
        if entry.material_id == Some(material) {
            return Ok(());
        }
        entry.material_id = Some(material);
        self.recompute_member_properties(member)?;
        self.bump_revision();
        debug_assert!(
            self.members_with_stale_properties().is_empty(),
            "material assignment left a stale member cache"
        );
        Ok(())
    }

    /// Set the coefficient of thermal expansion `α` (1/K) on a material.
    ///
    /// All members using this material will pick up the new `α` on their next
    /// property recompute (which this method triggers).
    pub fn set_material_alpha(
        &mut self,
        material: MaterialId,
        alpha: f64,
    ) -> Result<(), EditError> {
        if !alpha.is_finite() || alpha < 0.0 {
            return Err(EditError::InvalidMaterial(format!(
                "thermal expansion coefficient must be finite and non-negative, got {alpha}"
            )));
        }
        let entry = self
            .materials
            .iter_mut()
            .find(|m| m.id == material)
            .ok_or(EditError::MaterialNotFound(material))?;
        if entry.alpha == alpha {
            return Ok(());
        }
        entry.alpha = alpha;
        // Recompute all members that use this material.
        let affected: Vec<MemberId> = self
            .members
            .iter()
            .filter(|m| m.material_id == Some(material))
            .map(|m| m.id)
            .collect();
        for mid in affected {
            self.recompute_member_properties(mid)?;
        }
        self.bump_revision();
        Ok(())
    }

    /// Delete a section table entry.
    ///
    /// **Refused** while any member still references it: no cascade, no
    /// dangling ids, and the model is left untouched.
    pub fn delete_section(&mut self, id: SectionId) -> Result<(), EditError> {
        if self.section(id).is_none() {
            return Err(EditError::SectionNotFound(id));
        }
        let members: Vec<MemberId> = self
            .members
            .iter()
            .filter(|member| member.section_id == Some(id))
            .map(|member| member.id)
            .collect();
        if !members.is_empty() {
            return Err(EditError::SectionInUse {
                section: id,
                members,
            });
        }
        self.sections.retain(|section| section.id != id);
        self.bump_revision();
        Ok(())
    }

    /// Delete a material table entry.
    ///
    /// **Refused** while any member or shell still references it (see
    /// [`delete_section`](Self::delete_section)).
    pub fn delete_material(&mut self, id: MaterialId) -> Result<(), EditError> {
        if self.material(id).is_none() {
            return Err(EditError::MaterialNotFound(id));
        }
        let members: Vec<MemberId> = self
            .members
            .iter()
            .filter(|member| member.material_id == Some(id))
            .map(|member| member.id)
            .collect();
        if !members.is_empty() {
            return Err(EditError::MaterialInUse {
                material: id,
                members,
            });
        }
        let shells: Vec<ShellId> = self
            .shells
            .iter()
            .filter(|shell| shell.material_id == Some(id))
            .map(|shell| shell.id)
            .collect();
        if !shells.is_empty() {
            return Err(EditError::MaterialInUseByShells {
                material: id,
                shells,
            });
        }
        let solids: Vec<SolidId> = self
            .solid_tet4s
            .iter()
            .filter(|solid| solid.material_id == Some(id))
            .map(|solid| solid.id)
            .chain(
                self.solid_hex8s
                    .iter()
                    .filter(|solid| solid.material_id == Some(id))
                    .map(|solid| solid.id),
            )
            .collect();
        if !solids.is_empty() {
            return Err(EditError::MaterialInUseBySolids {
                material: id,
                solids,
            });
        }
        self.materials.retain(|material| material.id != id);
        self.bump_revision();
        Ok(())
    }

    /// Recompute one member's baked scalars from its table ids.
    ///
    /// **The single derivation function.**  The section entry supplies
    /// `A/Iy/Iz/J`, the material entry supplies `E/G/ρ`; a missing id leaves
    /// that half of the scalars untouched (partial links are allowed).  The
    /// member is modified only when a value actually changes, so callers can
    /// treat a `false` result as "cache already current" and decide their own
    /// revision/commit semantics.
    ///
    /// Errors only when the member or a referenced table entry is missing —
    /// an invariant violation, never a normal edit outcome.
    pub fn recompute_member_properties(&mut self, id: MemberId) -> Result<bool, EditError> {
        let mut e;
        let mut g;
        let mut area;
        let mut iy;
        let mut iz;
        let mut j;
        let mut density;
        let mut alpha;
        {
            let member = self
                .members
                .iter()
                .find(|member| member.id == id)
                .ok_or(EditError::MemberNotFound(id))?;
            e = member.section.E();
            g = member.section.G();
            area = member.section.area();
            iy = member.section.iy();
            iz = member.section.iz();
            j = member.section.j();
            density = member.density;
            alpha = member.section.alpha();
            if let Some(section_id) = member.section_id {
                let section = self
                    .section(section_id)
                    .ok_or(EditError::SectionNotFound(section_id))?;
                area = section.area;
                iy = section.iy;
                iz = section.iz;
                j = section.j;
            }
            if let Some(material_id) = member.material_id {
                let material = self
                    .material(material_id)
                    .ok_or(EditError::MaterialNotFound(material_id))?;
                e = material.e;
                g = material.g;
                density = material.rho;
                alpha = material.alpha;
            }
        }
        let mut section = FrameSection3D::new(e, g, area, iy, iz, j)
            .map_err(|error| EditError::InvalidSection(error.to_string()))?;
        section
            .set_alpha(alpha)
            .map_err(|error| EditError::InvalidSection(error.to_string()))?;
        let member = self
            .members
            .iter_mut()
            .find(|member| member.id == id)
            .expect("member existence checked above");
        let unchanged = member.section.E() == e
            && member.section.G() == g
            && member.section.area() == area
            && member.section.iy() == iy
            && member.section.iz() == iz
            && member.section.j() == j
            && member.section.alpha() == alpha
            && member.density == density;
        if unchanged {
            return Ok(false);
        }
        member.section = section;
        member.density = density;
        Ok(true)
    }

    /// Members whose stored scalars disagree with their table ids.
    ///
    /// A test/debug helper for the "derived == stored" invariant.  Members
    /// with no ids are skipped (their scalars are authoritative).  A missing
    /// table entry counts as stale.
    pub fn members_with_stale_properties(&self) -> Vec<MemberId> {
        self.members
            .iter()
            .filter(|member| member.section_id.is_some() || member.material_id.is_some())
            .filter(|member| {
                let mut e = member.section.E();
                let mut g = member.section.G();
                let mut area = member.section.area();
                let mut iy = member.section.iy();
                let mut iz = member.section.iz();
                let mut j = member.section.j();
                let mut density = member.density;
                if let Some(section_id) = member.section_id {
                    let Some(section) = self.section(section_id) else {
                        return true;
                    };
                    area = section.area;
                    iy = section.iy;
                    iz = section.iz;
                    j = section.j;
                }
                if let Some(material_id) = member.material_id {
                    let Some(material) = self.material(material_id) else {
                        return true;
                    };
                    e = material.e;
                    g = material.g;
                    density = material.rho;
                }
                member.section.E().to_bits() != e.to_bits()
                    || member.section.G().to_bits() != g.to_bits()
                    || member.section.area().to_bits() != area.to_bits()
                    || member.section.iy().to_bits() != iy.to_bits()
                    || member.section.iz().to_bits() != iz.to_bits()
                    || member.section.j().to_bits() != j.to_bits()
                    || member.density.to_bits() != density.to_bits()
            })
            .map(|member| member.id)
            .collect()
    }

    /// Create the default table entries a brand-new member references.
    ///
    /// Values mirror [`default_section`] and [`DEFAULT_DENSITY`], so adding a
    /// member keeps exactly the scalars it had before identity existed.
    fn ensure_default_tables(&mut self) {
        if self.sections.is_empty() {
            let id = SectionId(self.next_section_id.max(1));
            self.next_section_id = id.0.saturating_add(1);
            self.sections.push(EditSection {
                id,
                name: "Default".to_string(),
                area: 1e-3,
                iy: 2e-6,
                iz: 1e-6,
                j: 3e-6,
            });
        }
        if self.materials.is_empty() {
            let id = MaterialId(self.next_material_id.max(1));
            self.next_material_id = id.0.saturating_add(1);
            self.materials.push(EditMaterial {
                id,
                name: "Steel".to_string(),
                e: 200e9,
                g: 80e9,
                rho: DEFAULT_DENSITY,
                alpha: 0.0,
            });
        }
    }

    /// Construct an EditModel from **legacy single-case** parts.
    ///
    /// Every load is placed in load case 0 (which is created if `load_cases`
    /// is empty), keeping the pre-load-cases file formats (versions 1–3)
    /// loading without silent data loss.  New members default to structural
    /// steel density.
    pub fn from_parts_single_case(
        nodes: Vec<EditNode>,
        members: Vec<EditMember>,
        supports: Vec<(NodeId, SupportSpec)>,
        nodal_loads: Vec<(NodeId, NodalLoadSpec)>,
        member_uniform_loads: Vec<(MemberId, MemberUniformLoad3D)>,
        member_point_loads: Vec<(MemberId, MemberPointLoad3D)>,
        next_node_id: u32,
        next_member_id: u32,
    ) -> Self {
        let load_cases = vec![EditLoadCase::default()];
        let members: Vec<EditMember> = members
            .into_iter()
            .map(|m| EditMember {
                id: m.id,
                node_i: m.node_i,
                node_j: m.node_j,
                ref_vec: m.ref_vec,
                section: m.section,
                density: DEFAULT_DENSITY,
                releases: m.releases,
                offsets: [0.0; 6],
                section_j: None,
                section_id: None,
                material_id: None,
            })
            .collect();
        Self {
            nodes,
            members,
            sections: Vec::new(),
            materials: Vec::new(),
            supports,
            load_cases,
            combinations: Vec::new(),
            active_case: LoadCaseId(0),
            nodal_loads: nodal_loads
                .into_iter()
                .map(|(n, l)| (n, l, LoadCaseId(0)))
                .collect(),
            member_uniform_loads: member_uniform_loads
                .into_iter()
                .map(|(m, l)| (m, l, LoadCaseId(0)))
                .collect(),
            member_point_loads: member_point_loads
                .into_iter()
                .map(|(m, l)| (m, l, LoadCaseId(0)))
                .collect(),
            member_temperature_loads: Vec::new(),
            member_trapezoidal_loads: Vec::new(),
            springs: Vec::new(),
            ground_springs: Vec::new(),
            rigid_links: Vec::new(),
            shells: Vec::new(),
            shell_pressures: Vec::new(),
            solid_tet4s: Vec::new(),
            solid_hex8s: Vec::new(),
            solid_loads: Vec::new(),
            construction_stages: Vec::new(),
            next_case_id: 1,
            next_combo_id: 0,
            next_node_id,
            next_member_id,
            next_connector_id: 0,
            next_rigid_link_id: 0,
            next_shell_id: 0,
            next_solid_id: 0,
            next_section_id: 1,
            next_material_id: 1,
            revision: 0,
            load_warnings: Vec::new(),
        }
    }

    /// Current model revision count.
    ///
    /// Incremented on every effective mutation.  Used by [`Project`]
    /// to detect stale analysis results without manual stale-flag bookkeeping.
    pub fn revision(&self) -> u64 {
        self.revision
    }

    fn bump_revision(&mut self) {
        self.revision = self.revision.saturating_add(1);
    }

    /// Ensure the revision is at least `min_rev`.
    ///
    /// Used by undo/redo to maintain the monotonic revision invariant:
    /// a restored snapshot must not have a revision that matches any
    /// prior solved revision, otherwise stale results could appear current.
    pub fn ensure_revision_at_least(&mut self, min_rev: u64) {
        if self.revision < min_rev {
            self.revision = min_rev;
        }
    }

    /// Compute a canonical fingerprint of the engineering data.
    ///
    /// Two models with the same fingerprint have identical engineering
    /// content: nodes (IDs + coordinates), members (IDs + connectivity +
    /// section + ref vec), supports, nodal loads, and ID allocation state.
    /// The revision counter is intentionally excluded — dirty-state
    /// comparison must reflect engineering content, not edit history.
    pub fn fingerprint(&self) -> u64 {
        use std::hash::Hash;
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        // Nodes
        self.nodes.len().hash(&mut hasher);
        for n in &self.nodes {
            n.id.0.hash(&mut hasher);
            n.x.to_bits().hash(&mut hasher);
            n.y.to_bits().hash(&mut hasher);
            n.z.to_bits().hash(&mut hasher);
        }
        // Members
        self.members.len().hash(&mut hasher);
        for m in &self.members {
            m.id.0.hash(&mut hasher);
            m.node_i.0.hash(&mut hasher);
            m.node_j.0.hash(&mut hasher);
            m.ref_vec[0].to_bits().hash(&mut hasher);
            m.ref_vec[1].to_bits().hash(&mut hasher);
            m.ref_vec[2].to_bits().hash(&mut hasher);
            m.section.E().to_bits().hash(&mut hasher);
            m.section.G().to_bits().hash(&mut hasher);
            m.section.area().to_bits().hash(&mut hasher);
            m.section.iy().to_bits().hash(&mut hasher);
            m.section.iz().to_bits().hash(&mut hasher);
            m.section.j().to_bits().hash(&mut hasher);
            m.density.to_bits().hash(&mut hasher);
            for &r in &m.releases {
                r.hash(&mut hasher);
            }
            for &o in &m.offsets {
                o.to_bits().hash(&mut hasher);
            }
            match &m.section_j {
                None => 0u8.hash(&mut hasher),
                Some(s) => {
                    1u8.hash(&mut hasher);
                    s.E().to_bits().hash(&mut hasher);
                    s.G().to_bits().hash(&mut hasher);
                    s.area().to_bits().hash(&mut hasher);
                    s.iy().to_bits().hash(&mut hasher);
                    s.iz().to_bits().hash(&mut hasher);
                    s.j().to_bits().hash(&mut hasher);
                }
            }
        }
        // Load cases (IDs, names, self-weight flags).
        self.load_cases.len().hash(&mut hasher);
        for c in &self.load_cases {
            c.id.0.hash(&mut hasher);
            c.name.hash(&mut hasher);
            c.self_weight.hash(&mut hasher);
        }
        // Load combinations (kind + the active term list of each kind).
        self.combinations.len().hash(&mut hasher);
        for combo in &self.combinations {
            combo.id.0.hash(&mut hasher);
            combo.name.hash(&mut hasher);
            (combo.kind == CombinationKind::Envelope).hash(&mut hasher);
            combo.terms.len().hash(&mut hasher);
            for t in &combo.terms {
                t.case.0.hash(&mut hasher);
                t.factor.to_bits().hash(&mut hasher);
            }
            combo.envelope_sources.len().hash(&mut hasher);
            for s in &combo.envelope_sources {
                match s {
                    EnvelopeSourceRef::Case(case) => {
                        0u8.hash(&mut hasher);
                        case.0.hash(&mut hasher);
                    }
                    EnvelopeSourceRef::Combination(other) => {
                        1u8.hash(&mut hasher);
                        other.0.hash(&mut hasher);
                    }
                }
            }
        }
        self.next_case_id.hash(&mut hasher);
        self.next_combo_id.hash(&mut hasher);
        // Supports
        self.supports.len().hash(&mut hasher);
        for (nid, spec) in &self.supports {
            nid.0.hash(&mut hasher);
            for dof in Dof3D::ALL {
                match spec.dof(dof) {
                    Some(v) => {
                        1u8.hash(&mut hasher);
                        v.to_bits().hash(&mut hasher);
                    }
                    None => {
                        0u8.hash(&mut hasher);
                    }
                }
            }
        }
        // Nodal loads (with the case they belong to).
        self.nodal_loads.len().hash(&mut hasher);
        for (nid, spec, case) in &self.nodal_loads {
            nid.0.hash(&mut hasher);
            case.0.hash(&mut hasher);
            spec.fx.to_bits().hash(&mut hasher);
            spec.fy.to_bits().hash(&mut hasher);
            spec.fz.to_bits().hash(&mut hasher);
            spec.mx.to_bits().hash(&mut hasher);
            spec.my.to_bits().hash(&mut hasher);
            spec.mz.to_bits().hash(&mut hasher);
        }
        // Member uniform loads.
        self.member_uniform_loads.len().hash(&mut hasher);
        for (mid, load, case) in &self.member_uniform_loads {
            mid.0.hash(&mut hasher);
            case.0.hash(&mut hasher);
            load.qx.to_bits().hash(&mut hasher);
            load.qy.to_bits().hash(&mut hasher);
            load.qz.to_bits().hash(&mut hasher);
        }
        // Member point loads.
        self.member_point_loads.len().hash(&mut hasher);
        for (mid, load, case) in &self.member_point_loads {
            mid.0.hash(&mut hasher);
            case.0.hash(&mut hasher);
            load.xi.to_bits().hash(&mut hasher);
            load.fx.to_bits().hash(&mut hasher);
            load.fy.to_bits().hash(&mut hasher);
            load.fz.to_bits().hash(&mut hasher);
        }
        // Shells (id, corner order, material, thickness, shear correction).
        self.shells.len().hash(&mut hasher);
        for shell in &self.shells {
            shell.id.0.hash(&mut hasher);
            for node in shell.nodes {
                node.0.hash(&mut hasher);
            }
            shell.material_id.map(|id| id.0).hash(&mut hasher);
            shell.thickness.to_bits().hash(&mut hasher);
            shell.shear_correction.to_bits().hash(&mut hasher);
        }
        // Shell pressures (with the case they belong to).
        self.shell_pressures.len().hash(&mut hasher);
        for (shell, pressure, case) in &self.shell_pressures {
            shell.0.hash(&mut hasher);
            case.0.hash(&mut hasher);
            pressure.to_bits().hash(&mut hasher);
        }
        // ID allocation state
        self.next_node_id.hash(&mut hasher);
        self.next_member_id.hash(&mut hasher);
        self.next_shell_id.hash(&mut hasher);
        // Member end releases (pins) are engineering data.
        for m in &self.members {
            for r in &m.releases {
                r.hash(&mut hasher);
            }
        }
        // Construction stages.
        self.construction_stages.len().hash(&mut hasher);
        for stage in &self.construction_stages {
            stage.id.0.hash(&mut hasher);
            stage.name.hash(&mut hasher);
            stage.active_members.len().hash(&mut hasher);
            for m in &stage.active_members {
                m.0.hash(&mut hasher);
            }
            stage.load_cases.len().hash(&mut hasher);
            for c in &stage.load_cases {
                c.0.hash(&mut hasher);
            }
        }
        std::hash::Hasher::finish(&hasher)
    }

    // ── Node operations ───────────────────────────────────────────────

    /// Add a node with the given coordinates.
    ///
    /// Returns the new node's stable ID.  Coordinates must be finite.
    pub fn add_node(&mut self, x: f64, y: f64, z: f64) -> Result<NodeId, EditError> {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(EditError::NonFiniteCoordinate);
        }
        let id = NodeId(self.next_node_id);
        self.next_node_id += 1;
        self.nodes.push(EditNode { id, x, y, z });
        self.bump_revision();
        Ok(id)
    }

    /// Update a node's coordinates.
    ///
    /// The node must exist and the new coordinates must be finite.
    pub fn update_node(&mut self, id: NodeId, x: f64, y: f64, z: f64) -> Result<(), EditError> {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(EditError::NonFiniteCoordinate);
        }
        let node = self
            .nodes
            .iter_mut()
            .find(|n| n.id == id)
            .ok_or(EditError::NodeNotFound(id))?;
        if node.x == x && node.y == y && node.z == z {
            return Ok(());
        }
        node.x = x;
        node.y = y;
        node.z = z;
        self.bump_revision();
        Ok(())
    }

    /// Delete a node.
    ///
    /// Fails if the node is referenced by any member or shell.  The caller
    /// receives the list of referencing member IDs in the error so the user
    /// can be told which members block deletion (shells are reported by
    /// [`EditError::NodeInUseByShells`]).
    pub fn delete_node(&mut self, id: NodeId) -> Result<(), EditError> {
        if self.nodes.iter().all(|n| n.id != id) {
            return Err(EditError::NodeNotFound(id));
        }
        let referencing: Vec<MemberId> = self
            .members
            .iter()
            .filter(|m| m.node_i == id || m.node_j == id)
            .map(|m| m.id)
            .collect();
        if !referencing.is_empty() {
            return Err(EditError::NodeInUse(referencing));
        }
        let shells = self.shells_referencing_node(id);
        if !shells.is_empty() {
            return Err(EditError::NodeInUseByShells(shells));
        }
        let solids = self.solids_referencing_node(id);
        if !solids.is_empty() {
            return Err(EditError::NodeInUseBySolids(solids));
        }
        self.nodes.retain(|n| n.id != id);
        self.supports.retain(|(nid, _)| *nid != id);
        self.nodal_loads.retain(|(nid, _, _)| *nid != id);
        self.springs.retain(|s| s.node_i != id && s.node_j != id);
        self.ground_springs.retain(|g| g.node != id);
        self.rigid_links
            .retain(|r| r.master != id && r.slave != id);
        self.bump_revision();
        Ok(())
    }

    /// Delete a node **and every member attached to it** (cascade delete).
    ///
    /// Returns the stable IDs of the members that were removed.  The node's
    /// support and nodal load are removed with it, and each removed member's
    /// uniform and point loads are removed too.
    ///
    /// Unlike [`delete_node`](Self::delete_node) — which refuses to remove a
    /// node still referenced by a member and reports the blockers — this is
    /// the "delete the selection" variant used by the viewport context menu
    /// and the ribbon Delete command.  Remaining nodes and members keep their
    /// stable IDs; only their storage order can change.
    ///
    /// Shells incident to the node are removed as well, together with their
    /// pressure loads (see [`delete_node_cascade_with_shells`]
    /// (Self::delete_node_cascade_with_shells) for the full report).
    pub fn delete_node_cascade(&mut self, id: NodeId) -> Result<Vec<MemberId>, EditError> {
        self.delete_node_cascade_with_shells(id)
            .map(|(members, _)| members)
    }

    /// [`delete_node_cascade`](Self::delete_node_cascade) that also reports the
    /// shells removed by the cascade.
    ///
    /// One revision bump covers the node, its members, its shells and every
    /// load removed with them.
    pub fn delete_node_cascade_with_shells(
        &mut self,
        id: NodeId,
    ) -> Result<(Vec<MemberId>, Vec<ShellId>), EditError> {
        self.delete_node_cascade_with_solids(id)
            .map(|(members, shells, _)| (members, shells))
    }

    /// Full cascade report: members, shells and solids removed with a node.
    ///
    /// Solids incident to the node are removed together with their body
    /// loads.  One revision bump covers everything.
    pub fn delete_node_cascade_with_solids(
        &mut self,
        id: NodeId,
    ) -> Result<(Vec<MemberId>, Vec<ShellId>, Vec<SolidId>), EditError> {
        if self.nodes.iter().all(|n| n.id != id) {
            return Err(EditError::NodeNotFound(id));
        }
        let removed: Vec<MemberId> = self
            .members
            .iter()
            .filter(|m| m.node_i == id || m.node_j == id)
            .map(|m| m.id)
            .collect();
        let removed_shells = self.shells_referencing_node(id);
        let removed_solids = self.solids_referencing_node(id);
        self.members.retain(|m| m.node_i != id && m.node_j != id);
        self.shells.retain(|shell| !shell.nodes.contains(&id));
        self.solid_tet4s.retain(|solid| !solid.nodes.contains(&id));
        self.solid_hex8s.retain(|solid| !solid.nodes.contains(&id));
        self.member_uniform_loads
            .retain(|(mid, _, _)| !removed.contains(mid));
        self.member_point_loads
            .retain(|(mid, _, _)| !removed.contains(mid));
        self.shell_pressures
            .retain(|(shell, _, _)| !removed_shells.contains(shell));
        self.solid_loads
            .retain(|(solid, _, _, _)| !removed_solids.contains(solid));
        self.nodes.retain(|n| n.id != id);
        self.supports.retain(|(nid, _)| *nid != id);
        self.nodal_loads.retain(|(nid, _, _)| *nid != id);
        self.springs.retain(|s| s.node_i != id && s.node_j != id);
        self.ground_springs.retain(|g| g.node != id);
        self.rigid_links
            .retain(|r| r.master != id && r.slave != id);
        self.bump_revision();
        Ok((removed, removed_shells, removed_solids))
    }

    /// Shells whose four corners include `id`, in storage order.
    pub fn shells_referencing_node(&self, id: NodeId) -> Vec<ShellId> {
        self.shells
            .iter()
            .filter(|shell| shell.nodes.contains(&id))
            .map(|shell| shell.id)
            .collect()
    }

    // ── Connector operations ──────────────────────────────────────────

    /// The two-node elastic links.
    pub fn springs(&self) -> &[EditSpring] {
        &self.springs
    }

    /// The grounded springs.
    pub fn ground_springs(&self) -> &[EditGroundSpring] {
        &self.ground_springs
    }

    /// Add a two-node elastic link between two existing nodes.
    ///
    /// Validates: nodes exist and differ, the stiffness is finite and not all
    /// zero, and the reference vector is finite.
    pub fn add_spring(
        &mut self,
        node_i: NodeId,
        node_j: NodeId,
        stiffness: SpringStiffness,
        ref_vec: [f64; 3],
    ) -> Result<ConnectorId, EditError> {
        if node_i == node_j {
            return Err(EditError::SelfConnection);
        }
        if self.nodes.iter().all(|n| n.id != node_i) {
            return Err(EditError::NodeNotFound(node_i));
        }
        if self.nodes.iter().all(|n| n.id != node_j) {
            return Err(EditError::NodeNotFound(node_j));
        }
        let diag = stiffness.diagonal();
        for &v in &diag {
            if !v.is_finite() || v < 0.0 {
                return Err(EditError::InvalidStiffness(format!(
                    "components must be finite and non-negative, got {v}"
                )));
            }
        }
        if diag.iter().all(|&v| v == 0.0) {
            return Err(EditError::InvalidStiffness(
                "at least one component must be non-zero".into(),
            ));
        }
        if !ref_vec.iter().all(|v| v.is_finite()) {
            return Err(EditError::InvalidRefVec(
                "reference vector must be finite".into(),
            ));
        }
        let id = ConnectorId(self.next_connector_id);
        self.next_connector_id += 1;
        self.springs.push(EditSpring {
            id,
            node_i,
            node_j,
            stiffness,
            ref_vec,
        });
        self.bump_revision();
        Ok(id)
    }

    /// Add a grounded spring on DOF `dof` (`0..=5`) of an existing node.
    pub fn add_ground_spring(
        &mut self,
        node: NodeId,
        dof: usize,
        stiffness: f64,
    ) -> Result<ConnectorId, EditError> {
        if self.nodes.iter().all(|n| n.id != node) {
            return Err(EditError::NodeNotFound(node));
        }
        if dof > 5 {
            return Err(EditError::InvalidDof(dof));
        }
        if !stiffness.is_finite() || stiffness <= 0.0 {
            return Err(EditError::InvalidStiffness(format!(
                "grounded-spring stiffness must be finite and positive, got {stiffness}"
            )));
        }
        let id = ConnectorId(self.next_connector_id);
        self.next_connector_id += 1;
        self.ground_springs.push(EditGroundSpring {
            id,
            node,
            dof,
            stiffness,
        });
        self.bump_revision();
        Ok(id)
    }

    /// Remove an elastic link by ID (`false` if not found).
    pub fn remove_spring(&mut self, id: ConnectorId) -> bool {
        let before = self.springs.len();
        self.springs.retain(|s| s.id != id);
        let removed = self.springs.len() != before;
        if removed {
            self.bump_revision();
        }
        removed
    }

    /// Remove a grounded spring by ID (`false` if not found).
    pub fn remove_ground_spring(&mut self, id: ConnectorId) -> bool {
        let before = self.ground_springs.len();
        self.ground_springs.retain(|g| g.id != id);
        let removed = self.ground_springs.len() != before;
        if removed {
            self.bump_revision();
        }
        removed
    }

    /// All rigid master–slave links, in insertion order.
    pub fn rigid_links(&self) -> &[EditRigidLink] {
        &self.rigid_links
    }

    /// Add a rigid link tying `slave` to `master`.
    ///
    /// # Errors
    ///
    /// [`EditError::NodeNotFound`] if either node does not exist;
    /// [`EditError::SelfConnection`] if `master == slave`.
    pub fn add_rigid_link(
        &mut self,
        master: NodeId,
        slave: NodeId,
    ) -> Result<ConnectorId, EditError> {
        if master == slave {
            return Err(EditError::SelfConnection);
        }
        if self.nodes.iter().all(|n| n.id != master) {
            return Err(EditError::NodeNotFound(master));
        }
        if self.nodes.iter().all(|n| n.id != slave) {
            return Err(EditError::NodeNotFound(slave));
        }
        let id = ConnectorId(self.next_rigid_link_id);
        self.next_rigid_link_id += 1;
        self.rigid_links.push(EditRigidLink {
            id,
            master,
            slave,
        });
        self.bump_revision();
        Ok(id)
    }

    /// Remove a rigid link by ID (`false` if not found).
    pub fn remove_rigid_link(&mut self, id: ConnectorId) -> bool {
        let before = self.rigid_links.len();
        self.rigid_links.retain(|r| r.id != id);
        let removed = self.rigid_links.len() != before;
        if removed {
            self.bump_revision();
        }
        removed
    }

    // ── Member operations ─────────────────────────────────────────────

    /// Add a member between two existing nodes.
    ///
    /// Validates: both nodes exist, nodes are different, member has non-zero
    /// length, and no duplicate member exists between these nodes.
    pub fn add_member(&mut self, node_i: NodeId, node_j: NodeId) -> Result<MemberId, EditError> {
        if node_i == node_j {
            return Err(EditError::SelfConnection);
        }
        if self.nodes.iter().all(|n| n.id != node_i) {
            return Err(EditError::NodeNotFound(node_i));
        }
        if self.nodes.iter().all(|n| n.id != node_j) {
            return Err(EditError::NodeNotFound(node_j));
        }
        let pi = self.node(node_i).unwrap();
        let pj = self.node(node_j).unwrap();
        let dx = pj.x - pi.x;
        let dy = pj.y - pi.y;
        let dz = pj.z - pi.z;
        let len = dx.hypot(dy).hypot(dz);
        if len < 1e-12 {
            return Err(EditError::ZeroLengthMember);
        }
        let dup = self.members.iter().any(|m| {
            (m.node_i == node_i && m.node_j == node_j) || (m.node_i == node_j && m.node_j == node_i)
        });
        if dup {
            return Err(EditError::DuplicateMember);
        }
        let id = MemberId(self.next_member_id);
        self.next_member_id += 1;
        self.ensure_default_tables();
        let section_id = self.sections[0].id;
        let material_id = self.materials[0].id;
        self.members.push(EditMember {
            id,
            node_i,
            node_j,
            ref_vec: [0.0, 0.0, 1.0],
            section: default_section(),
            density: DEFAULT_DENSITY,
            releases: [false; 12],
            offsets: [0.0; 6],
            section_j: None,
            section_id: Some(section_id),
            material_id: Some(material_id),
        });
        // The scalars above are only a starting point: creation goes through
        // the one derivation function like every other assignment.
        self.recompute_member_properties(id)?;
        self.bump_revision();
        Ok(id)
    }

    /// Delete a member.
    pub fn delete_member(&mut self, id: MemberId) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        self.members.retain(|m| m.id != id);
        self.member_uniform_loads.retain(|(mid, _, _)| *mid != id);
        self.member_point_loads.retain(|(mid, _, _)| *mid != id);
        self.bump_revision();
        Ok(())
    }

    /// Change a member's connectivity (its `i` / `j` nodes).
    ///
    /// Validates like [`add_member`](Self::add_member): both nodes must exist,
    /// differ, and not create a zero-length or duplicate member (a duplicate
    /// between the *same* pair in either direction is rejected; this member's
    /// own current connectivity is excluded from the check).  A no-op call
    /// (same endpoints) leaves the model unchanged.
    pub fn set_member_nodes(
        &mut self,
        id: MemberId,
        node_i: NodeId,
        node_j: NodeId,
    ) -> Result<(), EditError> {
        if node_i == node_j {
            return Err(EditError::SelfConnection);
        }
        if self.nodes.iter().all(|n| n.id != node_i) {
            return Err(EditError::NodeNotFound(node_i));
        }
        if self.nodes.iter().all(|n| n.id != node_j) {
            return Err(EditError::NodeNotFound(node_j));
        }
        let (old_i, old_j) = {
            let m = self
                .members
                .iter()
                .find(|m| m.id == id)
                .ok_or(EditError::MemberNotFound(id))?;
            (m.node_i, m.node_j)
        };
        if (old_i, old_j) == (node_i, node_j) {
            return Ok(());
        }
        let pi = self.node(node_i).unwrap();
        let pj = self.node(node_j).unwrap();
        let len = (pj.x - pi.x).hypot(pj.y - pi.y).hypot(pj.z - pi.z);
        if len < 1e-12 {
            return Err(EditError::ZeroLengthMember);
        }
        let dup = self.members.iter().any(|m| {
            m.id != id
                && ((m.node_i == node_i && m.node_j == node_j)
                    || (m.node_i == node_j && m.node_j == node_i))
        });
        if dup {
            return Err(EditError::DuplicateMember);
        }
        let m = self.members.iter_mut().find(|m| m.id == id).unwrap();
        m.node_i = node_i;
        m.node_j = node_j;
        self.bump_revision();
        Ok(())
    }

    /// Set the reference vector for a member.
    ///
    /// Validates that the vector is finite, nonzero, and not parallel
    /// (or nearly parallel) to the member axis, using the same tolerance
    /// as the analysis engine (`sin(angle) < 1e-8`).
    pub fn set_member_ref_vec(&mut self, id: MemberId, ref_vec: [f64; 3]) -> Result<(), EditError> {
        if !ref_vec[0].is_finite() || !ref_vec[1].is_finite() || !ref_vec[2].is_finite() {
            return Err(EditError::InvalidRefVec(
                "reference vector must be finite".to_string(),
            ));
        }
        let ref_norm = ref_vec[0].hypot(ref_vec[1]).hypot(ref_vec[2]);
        if ref_norm == 0.0 {
            return Err(EditError::InvalidRefVec(
                "reference vector must be nonzero".to_string(),
            ));
        }
        let member = self
            .members
            .iter()
            .find(|m| m.id == id)
            .ok_or(EditError::MemberNotFound(id))?;
        let pi = self.node(member.node_i).unwrap();
        let pj = self.node(member.node_j).unwrap();
        let dx = pj.x - pi.x;
        let dy = pj.y - pi.y;
        let dz = pj.z - pi.z;
        let len = dx.hypot(dy).hypot(dz);
        let x_hat = [dx / len, dy / len, dz / len];
        let cross = [
            x_hat[1] * ref_vec[2] - x_hat[2] * ref_vec[1],
            x_hat[2] * ref_vec[0] - x_hat[0] * ref_vec[2],
            x_hat[0] * ref_vec[1] - x_hat[1] * ref_vec[0],
        ];
        let cross_norm = cross[0].hypot(cross[1]).hypot(cross[2]);
        let sin_angle = cross_norm / ref_norm;
        if sin_angle < PARALLEL_TOL {
            return Err(EditError::InvalidRefVec(format!(
                "parallel to member axis; sin(angle) = {sin_angle:.3e} < tol {PARALLEL_TOL:.3e}"
            )));
        }
        let member = self
            .members
            .iter_mut()
            .find(|m| m.id == id)
            .ok_or(EditError::MemberNotFound(id))?;
        if member.ref_vec == ref_vec {
            return Ok(());
        }
        member.ref_vec = ref_vec;
        self.bump_revision();
        Ok(())
    }

    /// Query the reference vector of a member.
    pub fn member_ref_vec(&self, id: MemberId) -> Option<[f64; 3]> {
        self.members.iter().find(|m| m.id == id).map(|m| m.ref_vec)
    }

    /// Set the section/material properties for a member.
    ///
    /// All six parameters must be finite and strictly positive.
    /// On validation failure the member is left unchanged.
    #[allow(clippy::too_many_arguments)]
    pub fn set_member_section(
        &mut self,
        id: MemberId,
        e: f64,
        g: f64,
        area: f64,
        iy: f64,
        iz: f64,
        j: f64,
    ) -> Result<(), EditError> {
        for (label, val) in [
            ("E", e),
            ("G", g),
            ("A", area),
            ("Iy", iy),
            ("Iz", iz),
            ("J", j),
        ] {
            if !val.is_finite() {
                return Err(EditError::InvalidSection(format!(
                    "{label} must be finite, got {val}"
                )));
            }
            if val <= 0.0 {
                return Err(EditError::InvalidSection(format!(
                    "{label} must be positive, got {val}"
                )));
            }
        }
        let section = FrameSection3D::new(e, g, area, iy, iz, j)
            .map_err(|e| EditError::InvalidSection(format!("{e:?}")))?;
        let member = self
            .members
            .iter_mut()
            .find(|m| m.id == id)
            .ok_or(EditError::MemberNotFound(id))?;
        let old = &member.section;
        let section_changed =
            old.area() != area || old.iy() != iy || old.iz() != iz || old.j() != j;
        let material_changed = old.E() != e || old.G() != g;
        if !section_changed && !material_changed {
            return Ok(());
        }
        member.section = section;
        // A direct scalar write is a manual override: detach only the half
        // that was overridden, so the other identity link (and its sharing)
        // survives an unrelated edit.
        if section_changed {
            member.section_id = None;
        }
        if material_changed {
            member.material_id = None;
        }
        self.bump_revision();
        Ok(())
    }

    /// Query the section of a member.
    pub fn member_section(&self, id: MemberId) -> Option<&FrameSection3D> {
        self.members.iter().find(|m| m.id == id).map(|m| &m.section)
    }

    // ── Support / constraint operations ───────────────────────────────

    /// Mark a node as fully fixed.  Delegates to
    /// [`set_support`](Self::set_support).
    pub fn fix_node(&mut self, id: NodeId) -> Result<(), EditError> {
        self.set_support(id, SupportSpec::fixed())
    }

    /// Constrain a single DOF at a node to 0.  Merges into any existing
    /// support at that node.
    pub fn fix_dof(&mut self, id: NodeId, dof: Dof3D) -> Result<(), EditError> {
        if self.nodes.iter().all(|n| n.id != id) {
            return Err(EditError::NodeNotFound(id));
        }
        if let Some((_, spec)) = self.supports.iter_mut().find(|(nid, _)| *nid == id) {
            if spec.dof(dof) == Some(0.0) {
                return Ok(());
            }
            spec.set_dof(dof, Some(0.0));
        } else {
            let mut spec = SupportSpec::free();
            spec.set_dof(dof, Some(0.0));
            self.supports.push((id, spec));
        }
        self.bump_revision();
        Ok(())
    }

    /// Set the support specification for a node, replacing any existing
    /// support.
    pub fn set_support(&mut self, id: NodeId, spec: SupportSpec) -> Result<(), EditError> {
        if self.nodes.iter().all(|n| n.id != id) {
            return Err(EditError::NodeNotFound(id));
        }
        if let Some((_, existing)) = self.supports.iter_mut().find(|(nid, _)| *nid == id) {
            if *existing == spec {
                return Ok(());
            }
            *existing = spec;
        } else {
            self.supports.push((id, spec));
        }
        self.bump_revision();
        Ok(())
    }

    /// Clear the support at a node, making all DOFs free.
    pub fn clear_support(&mut self, id: NodeId) -> Result<(), EditError> {
        if self.nodes.iter().all(|n| n.id != id) {
            return Err(EditError::NodeNotFound(id));
        }
        let had_support = self.supports.iter().any(|(nid, _)| *nid == id);
        if !had_support {
            return Ok(());
        }
        self.supports.retain(|(nid, _)| *nid != id);
        self.bump_revision();
        Ok(())
    }

    /// Get the support specification for a node, if any.
    pub fn support(&self, id: NodeId) -> Option<&SupportSpec> {
        self.supports
            .iter()
            .find(|(nid, _)| *nid == id)
            .map(|(_, spec)| spec)
    }

    /// Does the node have any support?
    pub fn has_support(&self, id: NodeId) -> bool {
        self.supports.iter().any(|(nid, _)| *nid == id)
    }

    /// All supports (node ID + spec), in insertion order.
    pub fn supports(&self) -> &[(NodeId, SupportSpec)] {
        &self.supports
    }

    // ── Load cases ─────────────────────────────────────────────────────

    /// Load case that per-entity load accessors read and write.
    pub fn active_case(&self) -> LoadCaseId {
        self.active_case
    }

    /// Select the active load case (must exist).
    ///
    /// This is **view state**: it changes which case the load editors read
    /// and write, not the engineering data, so it deliberately leaves the
    /// revision (and therefore any analysis result) untouched.
    pub fn set_active_case(&mut self, id: LoadCaseId) -> Result<(), EditError> {
        if self.load_case(id).is_none() {
            return Err(EditError::LoadCaseNotFound(id));
        }
        if self.active_case == id {
            return Ok(());
        }
        self.active_case = id;
        Ok(())
    }

    /// All load cases in display order.
    pub fn load_cases(&self) -> &[EditLoadCase] {
        &self.load_cases
    }

    /// Look up a load case by ID.
    pub fn load_case(&self, id: LoadCaseId) -> Option<&EditLoadCase> {
        self.load_cases.iter().find(|c| c.id == id)
    }

    /// Number of load cases.
    pub fn n_load_cases(&self) -> usize {
        self.load_cases.len()
    }

    /// Add a new load case and make it active.
    ///
    /// The name must be non-empty and finite-length; MIDAS-style short codes
    /// ("DL", "LL", "WX") are conventional.  The new case starts empty.
    pub fn add_load_case(&mut self, name: &str) -> Result<LoadCaseId, EditError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(EditError::InvalidSection(
                "load case name must not be empty".to_string(),
            ));
        }
        let id = LoadCaseId(self.next_case_id);
        self.next_case_id += 1;
        self.load_cases.push(EditLoadCase {
            id,
            name: name.to_string(),
            self_weight: false,
        });
        self.active_case = id;
        self.bump_revision();
        Ok(id)
    }

    /// Rename an existing load case.
    pub fn rename_load_case(&mut self, id: LoadCaseId, name: &str) -> Result<(), EditError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(EditError::InvalidSection(
                "load case name must not be empty".to_string(),
            ));
        }
        let case = self
            .load_cases
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or(EditError::LoadCaseNotFound(id))?;
        if case.name == name {
            return Ok(());
        }
        case.name = name.to_string();
        self.bump_revision();
        Ok(())
    }

    /// Delete a load case **and its loads**.
    ///
    /// Refuses to remove the last remaining case; deleting the active case
    /// selects the first remaining one.  Combinations referencing the case
    /// keep the (now dangling) term so the user can see it in the editor —
    /// solving such a combination fails with a clear diagnostic.
    pub fn delete_load_case(&mut self, id: LoadCaseId) -> Result<(), EditError> {
        if self.load_case(id).is_none() {
            return Err(EditError::LoadCaseNotFound(id));
        }
        if self.load_cases.len() <= 1 {
            return Err(EditError::LastLoadCase);
        }
        self.load_cases.retain(|c| c.id != id);
        self.nodal_loads.retain(|(_, _, c)| *c != id);
        self.member_uniform_loads.retain(|(_, _, c)| *c != id);
        self.member_point_loads.retain(|(_, _, c)| *c != id);
        if self.active_case == id {
            self.active_case = self.load_cases[0].id;
        }
        self.bump_revision();
        Ok(())
    }

    /// Duplicate a load case **and all its loads** into a new case.
    ///
    /// The new case gets the supplied name and a copy of every load tagged
    /// with the source case: nodal loads, member uniform/point/temperature/
    /// trapezoidal loads, shell pressures and solid body loads.  The self-weight
    /// flag is copied too.  The new case becomes active.
    pub fn duplicate_load_case(
        &mut self,
        source: LoadCaseId,
        name: &str,
    ) -> Result<LoadCaseId, EditError> {
        if self.load_case(source).is_none() {
            return Err(EditError::LoadCaseNotFound(source));
        }
        let name = name.trim();
        if name.is_empty() {
            return Err(EditError::InvalidSection(
                "load case name must not be empty".to_string(),
            ));
        }
        let self_weight = self
            .load_cases
            .iter()
            .find(|c| c.id == source)
            .map(|c| c.self_weight)
            .unwrap_or(false);
        let new_id = LoadCaseId(self.next_case_id);
        self.next_case_id += 1;
        self.load_cases.push(EditLoadCase {
            id: new_id,
            name: name.to_string(),
            self_weight,
        });
        let new_nodal: Vec<_> = self
            .nodal_loads
            .iter()
            .filter(|(_, _, c)| *c == source)
            .map(|(n, l, _)| (*n, *l, new_id))
            .collect();
        self.nodal_loads.extend(new_nodal);
        let new_uniform: Vec<_> = self
            .member_uniform_loads
            .iter()
            .filter(|(_, _, c)| *c == source)
            .map(|(m, l, _)| (*m, *l, new_id))
            .collect();
        self.member_uniform_loads.extend(new_uniform);
        let new_point: Vec<_> = self
            .member_point_loads
            .iter()
            .filter(|(_, _, c)| *c == source)
            .map(|(m, l, _)| (*m, *l, new_id))
            .collect();
        self.member_point_loads.extend(new_point);
        let new_temp: Vec<_> = self
            .member_temperature_loads
            .iter()
            .filter(|(_, _, c)| *c == source)
            .map(|(m, l, _)| (*m, *l, new_id))
            .collect();
        self.member_temperature_loads.extend(new_temp);
        let new_trap: Vec<_> = self
            .member_trapezoidal_loads
            .iter()
            .filter(|(_, _, c)| *c == source)
            .map(|(m, l, _)| (*m, *l, new_id))
            .collect();
        self.member_trapezoidal_loads.extend(new_trap);
        let new_shell: Vec<_> = self
            .shell_pressures
            .iter()
            .filter(|(_, _, c)| *c == source)
            .map(|(s, p, _)| (*s, *p, new_id))
            .collect();
        self.shell_pressures.extend(new_shell);
        let new_solid: Vec<_> = self
            .solid_loads
            .iter()
            .filter(|(_, _, _, c)| *c == source)
            .map(|(s, d, f, _)| (*s, *d, *f, new_id))
            .collect();
        self.solid_loads.extend(new_solid);
        self.active_case = new_id;
        self.bump_revision();
        Ok(new_id)
    }

    /// Toggle the self-weight option on a load case.
    ///
    /// When enabled, solving that case adds `density × g × A` global `-Y`
    /// line loads on every member (converted exactly into the member's local
    /// qx/qy/qz components).
    pub fn set_case_self_weight(&mut self, id: LoadCaseId, on: bool) -> Result<(), EditError> {
        let case = self
            .load_cases
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or(EditError::LoadCaseNotFound(id))?;
        if case.self_weight == on {
            return Ok(());
        }
        case.self_weight = on;
        self.bump_revision();
        Ok(())
    }

    /// Set a member's mass density (kg/m³), used by the self-weight option.
    pub fn set_member_density(&mut self, id: MemberId, density: f64) -> Result<(), EditError> {
        if !density.is_finite() || density <= 0.0 {
            return Err(EditError::InvalidDensity);
        }
        let m = self
            .members
            .iter_mut()
            .find(|m| m.id == id)
            .ok_or(EditError::MemberNotFound(id))?;
        if m.density == density {
            return Ok(());
        }
        m.density = density;
        // Manual density override: detach from the material table.
        m.material_id = None;
        self.bump_revision();
        Ok(())
    }

    /// Member mass density (kg/m³), if the member exists.
    pub fn member_density(&self, id: MemberId) -> Option<f64> {
        self.member(id).map(|m| m.density)
    }

    /// Member self weight (N, `density × g × A × L`), or `None` if missing.
    ///
    /// A member whose density is zero (or missing) returns `Some(0.0)`: it is
    /// excluded from the self-weight load and reported by
    /// [`Self::self_weight_warnings`], exactly like a zero-density shell.
    pub fn member_self_weight(&self, id: MemberId) -> Option<f64> {
        let len = self.member_length(id)?;
        let m = self.member(id)?;
        Some(m.density * GRAVITY * m.section.area() * len)
    }

    // ── Member end releases (pins) ────────────────────────────────────

    /// Set a member's end releases.
    ///
    /// `releases` is `(ux_i, uy_i, uz_i, rx_i, ry_i, rz_i,
    /// ux_j, uy_j, uz_j, rx_j, ry_j, rz_j)`: a released
    /// entry transmits no force/moment at that end along that DOF.
    ///
    /// # Errors
    ///
    /// [`EditError::MemberNotFound`] if `id` is not in the model.
    pub fn set_member_releases(
        &mut self,
        id: MemberId,
        releases: [bool; 12],
    ) -> Result<(), EditError> {
        let m = self
            .members
            .iter_mut()
            .find(|m| m.id == id)
            .ok_or(EditError::MemberNotFound(id))?;
        if m.releases == releases {
            return Ok(());
        }
        m.releases = releases;
        self.bump_revision();
        Ok(())
    }

    /// A member's end releases, or `None` if it does not exist.
    pub fn member_releases(&self, id: MemberId) -> Option<[bool; 12]> {
        self.member(id).map(|m| m.releases)
    }

    /// Set rigid end offsets for a member.
    ///
    /// # Errors
    ///
    /// [`EditError::MemberNotFound`].
    pub fn set_member_offsets(
        &mut self,
        id: MemberId,
        offsets: [f64; 6],
    ) -> Result<(), EditError> {
        let m = self
            .members
            .iter_mut()
            .find(|m| m.id == id)
            .ok_or(EditError::MemberNotFound(id))?;
        if m.offsets == offsets {
            return Ok(());
        }
        m.offsets = offsets;
        self.bump_revision();
        Ok(())
    }

    /// A member's rigid end offsets, or `None` if it does not exist.
    pub fn member_offsets(&self, id: MemberId) -> Option<[f64; 6]> {
        self.member(id).map(|m| m.offsets)
    }

    /// Set the end-j section for a tapered (non-prismatic) member.
    ///
    /// Pass `None` to revert to a uniform member.
    ///
    /// # Errors
    ///
    /// [`EditError::MemberNotFound`].
    pub fn set_member_section_j(
        &mut self,
        id: MemberId,
        section_j: Option<FrameSection3D>,
    ) -> Result<(), EditError> {
        let m = self
            .members
            .iter_mut()
            .find(|m| m.id == id)
            .ok_or(EditError::MemberNotFound(id))?;
        if m.section_j == section_j {
            return Ok(());
        }
        m.section_j = section_j;
        self.bump_revision();
        Ok(())
    }

    /// A member's end-j section, or `None` if uniform / not found.
    pub fn member_section_j(&self, id: MemberId) -> Option<FrameSection3D> {
        self.member(id).and_then(|m| m.section_j)
    }

    // ── Construction stages ─────────────────────────────────────────────

    /// All construction-stage definitions, in stage order.
    pub fn construction_stages(&self) -> &[ConstructionStageDef] {
        &self.construction_stages
    }

    /// Add a new construction stage and return its id.
    pub fn add_construction_stage(
        &mut self,
        name: impl Into<String>,
        active_members: Vec<MemberId>,
        load_cases: Vec<LoadCaseId>,
    ) -> ConstructionStageId {
        let id = ConstructionStageId(self.construction_stages.len() as u32);
        self.construction_stages.push(ConstructionStageDef {
            id,
            name: name.into(),
            active_members,
            load_cases,
        });
        self.bump_revision();
        id
    }

    /// Remove all construction stages.
    pub fn clear_construction_stages(&mut self) {
        if !self.construction_stages.is_empty() {
            self.construction_stages.clear();
            self.bump_revision();
        }
    }

    /// Replace all construction stages without bumping the revision (used by
    /// the model bridge during deserialisation).
    pub fn restore_construction_stages(&mut self, stages: Vec<ConstructionStageDef>) {
        self.construction_stages = stages;
    }

    /// Replace the active-members set of a stage.
    ///
    /// # Errors
    ///
    /// [`EditError::ConstructionStageNotFound`].
    pub fn set_stage_active_members(
        &mut self,
        id: ConstructionStageId,
        members: Vec<MemberId>,
    ) -> Result<(), EditError> {
        let stage = self
            .construction_stages
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or(EditError::ConstructionStageNotFound(id))?;
        if stage.active_members == members {
            return Ok(());
        }
        stage.active_members = members;
        self.bump_revision();
        Ok(())
    }

    /// Replace the load-cases set of a stage.
    ///
    /// # Errors
    ///
    /// [`EditError::ConstructionStageNotFound`].
    pub fn set_stage_load_cases(
        &mut self,
        id: ConstructionStageId,
        cases: Vec<LoadCaseId>,
    ) -> Result<(), EditError> {
        let stage = self
            .construction_stages
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or(EditError::ConstructionStageNotFound(id))?;
        if stage.load_cases == cases {
            return Ok(());
        }
        stage.load_cases = cases;
        self.bump_revision();
        Ok(())
    }

    /// Toggle one release at one end (`end`: `false` = i,
    /// `true` = j; `axis`: `0` = ux, `1` = uy, `2` = uz,
    /// `3` = rx, `4` = ry, `5` = rz).
    ///
    /// # Errors
    ///
    /// [`EditError::MemberNotFound`], [`EditError::InvalidSection`] for an
    /// out-of-range `axis`.
    pub fn set_member_release(
        &mut self,
        id: MemberId,
        end: bool,
        axis: usize,
        on: bool,
    ) -> Result<(), EditError> {
        if axis > 5 {
            return Err(EditError::InvalidSection(
                "release axis must be 0\u{2013}5 (ux, uy, uz, rx, ry, rz)".to_string(),
            ));
        }
        let mut r = self
            .member_releases(id)
            .ok_or(EditError::MemberNotFound(id))?;
        let idx = if end { 6 + axis } else { axis };
        if r[idx] == on {
            return Ok(());
        }
        r[idx] = on;
        self.set_member_releases(id, r)
    }

    /// Short description of a member's releases, e.g. `"Rigid"` /
    /// `"Pin i"` / `"Pin i+j"` — for the tree and inspector labels.
    pub fn release_label(releases: [bool; 12]) -> Option<&'static str> {
        let pi =
            releases[0] || releases[1] || releases[2] || releases[3] || releases[4] || releases[5];
        let pj = releases[6]
            || releases[7]
            || releases[8]
            || releases[9]
            || releases[10]
            || releases[11];
        match (pi, pj) {
            (false, false) => None,
            (true, false) => Some("Released i"),
            (false, true) => Some("Released j"),
            (true, true) => Some("Released i+j"),
        }
    }

    /// Solver-facing release flag set for a member.
    pub fn member_releases_solver(&self, id: MemberId) -> Option<EndReleases3D> {
        self.member_releases(id).map(EndReleases3D::from_array)
    }

    // ── Load combinations ──────────────────────────────────────────────

    /// All load combinations in display order.
    pub fn combinations(&self) -> &[EditLoadCombination] {
        &self.combinations
    }

    /// Look up a load combination by ID.
    pub fn combination(&self, id: LoadCaseId) -> Option<&EditLoadCombination> {
        self.combinations.iter().find(|c| c.id == id)
    }

    /// Number of load combinations.
    pub fn n_combinations(&self) -> usize {
        self.combinations.len()
    }

    /// Add a new (empty) **linear** load combination.
    pub fn add_load_combination(&mut self, name: &str) -> Result<LoadCaseId, EditError> {
        self.add_load_combination_with_kind(name, CombinationKind::Linear)
    }

    /// Add a new (empty) load combination of the given kind.
    pub fn add_load_combination_with_kind(
        &mut self,
        name: &str,
        kind: CombinationKind,
    ) -> Result<LoadCaseId, EditError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(EditError::InvalidSection(
                "load combination name must not be empty".to_string(),
            ));
        }
        let id = LoadCaseId(self.next_combo_id);
        self.next_combo_id += 1;
        self.combinations.push(EditLoadCombination {
            id,
            name: name.to_string(),
            kind,
            terms: Vec::new(),
            envelope_sources: Vec::new(),
        });
        self.bump_revision();
        Ok(id)
    }

    /// Switch a combination between the linear and the envelope kind.
    ///
    /// The two term lists are independent, so switching is lossless: the
    /// previously active list stays in the model (inert) and becomes active
    /// again if the kind is switched back.  Validity of the *now active* list
    /// — non-empty, existing references, no nested envelope — is checked by
    /// [`validate_combination`](Self::validate_combination) and by the
    /// analysis path, not here: a half-edited combination must be storable.
    pub fn set_combination_kind(
        &mut self,
        id: LoadCaseId,
        kind: CombinationKind,
    ) -> Result<(), EditError> {
        let combo = self
            .combinations
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or(EditError::LoadCaseNotFound(id))?;
        if combo.kind == kind {
            return Ok(());
        }
        combo.kind = kind;
        self.bump_revision();
        Ok(())
    }

    /// Replace an **envelope** combination's sources.
    ///
    /// Every `Case(id)` must be an existing load case and every
    /// `Combination(id)` an existing **linear** combination; duplicates are
    /// rejected (they cannot change an extremum) and so is an empty list.
    ///
    /// # Errors
    ///
    /// [`EditError::CombinationKindMismatch`] if the combination is linear,
    /// [`EditError::EmptyEnvelope`] for an empty list,
    /// [`EditError::EnvelopeSourceMissing`] for a dangling reference,
    /// [`EditError::NestedEnvelope`] for a combination source that is itself
    /// an envelope, [`EditError::DuplicateEnvelopeSource`] for a repeat.
    pub fn set_combination_envelope_sources(
        &mut self,
        id: LoadCaseId,
        sources: Vec<EnvelopeSourceRef>,
    ) -> Result<(), EditError> {
        let combo = self
            .combinations
            .iter()
            .find(|c| c.id == id)
            .ok_or(EditError::LoadCaseNotFound(id))?;
        if combo.kind != CombinationKind::Envelope {
            return Err(EditError::CombinationKindMismatch(combo.name.clone()));
        }
        let name = combo.name.clone();

        if sources.is_empty() {
            return Err(EditError::EmptyEnvelope(name));
        }
        let mut validated: Vec<EnvelopeSourceRef> = Vec::with_capacity(sources.len());
        for source in sources {
            let source_id = match source {
                EnvelopeSourceRef::Case(case) => {
                    if self.load_case(case).is_none() {
                        return Err(EditError::EnvelopeSourceMissing(name, case));
                    }
                    case
                }
                EnvelopeSourceRef::Combination(other) => {
                    let other_combo = self
                        .combination(other)
                        .ok_or_else(|| EditError::EnvelopeSourceMissing(name.clone(), other))?;
                    if other_combo.kind == CombinationKind::Envelope {
                        return Err(EditError::NestedEnvelope(name, other_combo.name.clone()));
                    }
                    other
                }
            };
            if validated.iter().any(|existing| match (existing, source) {
                (EnvelopeSourceRef::Case(a), EnvelopeSourceRef::Case(b)) => a == &b,
                (EnvelopeSourceRef::Combination(a), EnvelopeSourceRef::Combination(b)) => a == &b,
                _ => false,
            }) {
                return Err(EditError::DuplicateEnvelopeSource(name, source_id));
            }
            validated.push(source);
        }

        let combo = self
            .combinations
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or(EditError::LoadCaseNotFound(id))?;
        if combo.envelope_sources == validated {
            return Ok(());
        }
        combo.envelope_sources = validated;
        self.bump_revision();
        Ok(())
    }

    /// A combination's envelope sources (empty for a linear combination).
    pub fn combination_envelope_sources(&self, id: LoadCaseId) -> Vec<EnvelopeSourceRef> {
        self.combination(id)
            .map(|c| c.envelope_sources.clone())
            .unwrap_or_default()
    }

    /// Full validity check of one combination, **against the current model**.
    ///
    /// This is the gate the analysis path uses, because references can become
    /// invalid after an edit that was legal when it was made (deleting a case,
    /// or turning a referenced combination into an envelope):
    ///
    /// * `Linear` — at least one term, and every term names an existing case;
    /// * `Envelope` — at least one source, every source exists, and no source
    ///   is itself an envelope.
    pub fn validate_combination(&self, combo: &EditLoadCombination) -> Result<(), EditError> {
        match combo.kind {
            CombinationKind::Linear => {
                if combo.terms.is_empty() {
                    return Err(EditError::InvalidSection(format!(
                        "load combination '{}' has no terms",
                        combo.name
                    )));
                }
                for term in &combo.terms {
                    if self.load_case(term.case).is_none() {
                        return Err(EditError::CombinationCaseMissing(term.case));
                    }
                    if !term.factor.is_finite() {
                        return Err(EditError::NonFiniteLoad);
                    }
                }
                Ok(())
            }
            CombinationKind::Envelope => {
                if combo.envelope_sources.is_empty() {
                    return Err(EditError::EmptyEnvelope(combo.name.clone()));
                }
                let mut seen: Vec<&EnvelopeSourceRef> = Vec::new();
                for source in &combo.envelope_sources {
                    match *source {
                        EnvelopeSourceRef::Case(case) => {
                            if self.load_case(case).is_none() {
                                return Err(EditError::EnvelopeSourceMissing(
                                    combo.name.clone(),
                                    case,
                                ));
                            }
                        }
                        EnvelopeSourceRef::Combination(other) => {
                            let referenced = self.combination(other).ok_or_else(|| {
                                EditError::EnvelopeSourceMissing(combo.name.clone(), other)
                            })?;
                            if referenced.kind == CombinationKind::Envelope {
                                return Err(EditError::NestedEnvelope(
                                    combo.name.clone(),
                                    referenced.name.clone(),
                                ));
                            }
                        }
                    }
                    if seen.contains(&source) {
                        let id = match *source {
                            EnvelopeSourceRef::Case(id) | EnvelopeSourceRef::Combination(id) => id,
                        };
                        return Err(EditError::DuplicateEnvelopeSource(combo.name.clone(), id));
                    }
                    seen.push(source);
                }
                Ok(())
            }
        }
    }

    /// Rename a load combination.
    pub fn rename_load_combination(&mut self, id: LoadCaseId, name: &str) -> Result<(), EditError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(EditError::InvalidSection(
                "load combination name must not be empty".to_string(),
            ));
        }
        let combo = self
            .combinations
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or(EditError::LoadCaseNotFound(id))?;
        if combo.name == name {
            return Ok(());
        }
        combo.name = name.to_string();
        self.bump_revision();
        Ok(())
    }

    /// Replace a **linear** combination's terms.
    ///
    /// Factors must be finite; duplicate cases are merged by summing their
    /// factors.  Every term must reference an existing load case.
    pub fn set_combination_terms(
        &mut self,
        id: LoadCaseId,
        terms: Vec<ComboTerm>,
    ) -> Result<(), EditError> {
        let current = self
            .combination(id)
            .ok_or(EditError::LoadCaseNotFound(id))?;
        if current.kind != CombinationKind::Linear {
            return Err(EditError::CombinationKindMismatch(current.name.clone()));
        }
        let mut merged: Vec<ComboTerm> = Vec::new();
        for t in terms {
            if !t.factor.is_finite() {
                return Err(EditError::NonFiniteLoad);
            }
            if self.load_case(t.case).is_none() {
                return Err(EditError::LoadCaseNotFound(t.case));
            }
            if let Some(existing) = merged.iter_mut().find(|e| e.case == t.case) {
                existing.factor += t.factor;
            } else {
                merged.push(t);
            }
        }
        let combo = self
            .combinations
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or(EditError::LoadCaseNotFound(id))?;
        if combo.terms == merged {
            return Ok(());
        }
        combo.terms = merged;
        self.bump_revision();
        Ok(())
    }

    /// Delete a load combination (the referenced cases are untouched).
    pub fn delete_load_combination(&mut self, id: LoadCaseId) -> Result<(), EditError> {
        if self.combinations.iter().all(|c| c.id != id) {
            return Err(EditError::LoadCaseNotFound(id));
        }
        self.combinations.retain(|c| c.id != id);
        self.bump_revision();
        Ok(())
    }

    /// All load-case IDs referenced by a combination.
    ///
    /// For a linear combination these are its terms' cases; for an envelope
    /// only the `Case` sources (combination sources are not cases).
    pub fn combination_cases(&self, id: LoadCaseId) -> Vec<LoadCaseId> {
        self.combination(id)
            .map(|c| match c.kind {
                CombinationKind::Linear => c.terms.iter().map(|t| t.case).collect(),
                CombinationKind::Envelope => c
                    .envelope_sources
                    .iter()
                    .filter_map(|s| match s {
                        EnvelopeSourceRef::Case(case) => Some(*case),
                        EnvelopeSourceRef::Combination(_) => None,
                    })
                    .collect(),
            })
            .unwrap_or_default()
    }

    /// Load cases a combination references that no longer exist.
    ///
    /// A non-empty list means the combination cannot be solved; the UI
    /// surfaces it next to the combination so the user can repair it.
    pub fn dangling_combination_cases(&self, id: LoadCaseId) -> Vec<LoadCaseId> {
        self.combination(id)
            .map(|c| {
                c.terms
                    .iter()
                    .filter(|t| self.load_case(t.case).is_none())
                    .map(|t| t.case)
                    .collect()
            })
            .unwrap_or_default()
    }

    // ── Case-tagged nodal load operations ──────────────────────────────

    /// Set the nodal load at a node in the **active** case.
    ///
    /// One load record per (node, case).  All components must be finite.
    pub fn set_nodal_load(&mut self, id: NodeId, spec: NodalLoadSpec) -> Result<(), EditError> {
        if self.nodes.iter().all(|n| n.id != id) {
            return Err(EditError::NodeNotFound(id));
        }
        if !spec.is_finite() {
            return Err(EditError::NonFiniteCoordinate);
        }
        let case = self.active_case;
        if let Some((_, existing, _)) = self
            .nodal_loads
            .iter_mut()
            .find(|(nid, _, c)| *nid == id && *c == case)
        {
            if *existing == spec {
                return Ok(());
            }
            *existing = spec;
        } else {
            self.nodal_loads.push((id, spec, case));
        }
        self.bump_revision();
        Ok(())
    }

    /// Clear the nodal load at a node in the **active** case.
    pub fn clear_nodal_load(&mut self, id: NodeId) -> Result<(), EditError> {
        if self.nodes.iter().all(|n| n.id != id) {
            return Err(EditError::NodeNotFound(id));
        }
        let case = self.active_case;
        let had_load = self
            .nodal_loads
            .iter()
            .any(|(nid, _, c)| *nid == id && *c == case);
        if !had_load {
            return Ok(());
        }
        self.nodal_loads
            .retain(|(nid, _, c)| !(*nid == id && *c == case));
        self.bump_revision();
        Ok(())
    }

    /// Nodal load at a node in the **active** case, if any.
    pub fn nodal_load(&self, id: NodeId) -> Option<&NodalLoadSpec> {
        let case = self.active_case;
        self.nodal_loads
            .iter()
            .find(|(nid, _, c)| *nid == id && *c == case)
            .map(|(_, spec, _)| spec)
    }

    /// Does the node have a nodal load in the active case?
    pub fn has_nodal_load(&self, id: NodeId) -> bool {
        self.nodal_loads
            .iter()
            .any(|(nid, _, c)| *nid == id && *c == self.active_case)
    }

    /// Nodal loads of the **active** case (node ID + spec), in insertion order.
    pub fn nodal_loads(&self) -> Vec<(NodeId, NodalLoadSpec)> {
        self.nodal_loads
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .map(|(nid, spec, _)| (*nid, *spec))
            .collect()
    }

    /// Nodal loads of a **specific** case (node ID + spec).
    pub fn nodal_loads_in(&self, case: LoadCaseId) -> Vec<(NodeId, NodalLoadSpec)> {
        self.nodal_loads
            .iter()
            .filter(|(_, _, c)| *c == case)
            .map(|(nid, spec, _)| (*nid, *spec))
            .collect()
    }

    /// Nodal loads of **every** case, with their case tag.
    pub fn nodal_loads_all(&self) -> &[(NodeId, NodalLoadSpec, LoadCaseId)] {
        &self.nodal_loads
    }

    /// Number of nodal load records in the active case.
    pub fn n_nodal_loads(&self) -> usize {
        self.nodal_loads
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .count()
    }

    // ── Case-tagged member uniform load operations ─────────────────────

    /// Set the uniform distributed load on a member in the **active** case,
    /// replacing any existing load for that (member, case).
    pub fn set_member_uniform_load(
        &mut self,
        id: MemberId,
        load: MemberUniformLoad3D,
    ) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        if !load.is_finite() {
            return Err(EditError::NonFiniteLoad);
        }
        let case = self.active_case;
        if let Some((_, existing, _)) = self
            .member_uniform_loads
            .iter_mut()
            .find(|(mid, _, c)| *mid == id && *c == case)
        {
            if *existing == load {
                return Ok(());
            }
            *existing = load;
        } else {
            self.member_uniform_loads.push((id, load, case));
        }
        self.bump_revision();
        Ok(())
    }

    /// Clear the uniform distributed load on a member in the **active** case.
    pub fn clear_member_uniform_load(&mut self, id: MemberId) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        let case = self.active_case;
        let had_load = self
            .member_uniform_loads
            .iter()
            .any(|(mid, _, c)| *mid == id && *c == case);
        if !had_load {
            return Ok(());
        }
        self.member_uniform_loads
            .retain(|(mid, _, c)| !(*mid == id && *c == case));
        self.bump_revision();
        Ok(())
    }

    /// Uniform distributed load on a member in the **active** case, if any.
    pub fn member_uniform_load(&self, id: MemberId) -> Option<&MemberUniformLoad3D> {
        let case = self.active_case;
        self.member_uniform_loads
            .iter()
            .find(|(mid, _, c)| *mid == id && *c == case)
            .map(|(_, load, _)| load)
    }

    /// Does the member have a uniform load in the active case?
    pub fn has_member_uniform_load(&self, id: MemberId) -> bool {
        self.member_uniform_loads
            .iter()
            .any(|(mid, _, c)| *mid == id && *c == self.active_case)
    }

    /// Member uniform loads of the **active** case (member ID + spec).
    pub fn member_uniform_loads(&self) -> Vec<(MemberId, MemberUniformLoad3D)> {
        self.member_uniform_loads
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .map(|(mid, load, _)| (*mid, *load))
            .collect()
    }

    /// Member uniform loads of a **specific** case (member ID + spec).
    pub fn member_uniform_loads_in(
        &self,
        case: LoadCaseId,
    ) -> Vec<(MemberId, MemberUniformLoad3D)> {
        self.member_uniform_loads
            .iter()
            .filter(|(_, _, c)| *c == case)
            .map(|(mid, load, _)| (*mid, *load))
            .collect()
    }

    /// Member uniform loads of **every** case, with their case tag.
    pub fn member_uniform_loads_all(&self) -> &[(MemberId, MemberUniformLoad3D, LoadCaseId)] {
        &self.member_uniform_loads
    }

    /// Number of member uniform loads in the active case.
    pub fn n_member_uniform_loads(&self) -> usize {
        self.member_uniform_loads
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .count()
    }

    // ── Case-tagged member point load operations ───────────────────────

    /// Add a concentrated force at a position along a member in the
    /// **active** case.
    ///
    /// Multiple point loads per member are allowed — each call appends
    /// a new entry.  `xi` must be in [0, 1] and all force components
    /// must be finite.
    pub fn add_member_point_load(
        &mut self,
        id: MemberId,
        load: MemberPointLoad3D,
    ) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        if !load.is_finite() {
            return Err(EditError::NonFiniteLoad);
        }
        if !(0.0..=1.0).contains(&load.xi) {
            return Err(EditError::InvalidLoadPosition);
        }
        self.member_point_loads.push((id, load, self.active_case));
        self.bump_revision();
        Ok(())
    }

    /// Update the point load at the given index within a member's loads
    /// (active case only).
    pub fn update_member_point_load(
        &mut self,
        id: MemberId,
        index: usize,
        load: MemberPointLoad3D,
    ) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        if !load.is_finite() {
            return Err(EditError::NonFiniteLoad);
        }
        if !(0.0..=1.0).contains(&load.xi) {
            return Err(EditError::InvalidLoadPosition);
        }
        let mut count = 0;
        let mut found = false;
        for (mid, existing, c) in &mut self.member_point_loads {
            if *mid == id && *c == self.active_case {
                if count == index {
                    if *existing == load {
                        return Ok(());
                    }
                    *existing = load;
                    found = true;
                    break;
                }
                count += 1;
            }
        }
        if !found {
            return Err(EditError::MemberNotFound(id));
        }
        self.bump_revision();
        Ok(())
    }

    /// Remove the point load at the given index within a member's loads
    /// (active case only).
    pub fn remove_member_point_load(
        &mut self,
        id: MemberId,
        index: usize,
    ) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        let mut count = 0;
        let mut global_idx = None;
        for (i, (mid, _, c)) in self.member_point_loads.iter().enumerate() {
            if *mid == id && *c == self.active_case {
                if count == index {
                    global_idx = Some(i);
                    break;
                }
                count += 1;
            }
        }
        let Some(gi) = global_idx else {
            return Err(EditError::MemberNotFound(id));
        };
        self.member_point_loads.remove(gi);
        self.bump_revision();
        Ok(())
    }

    /// Remove all point loads on a member in the **active** case.
    pub fn clear_member_point_loads(&mut self, id: MemberId) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        let case = self.active_case;
        let before = self.member_point_loads.len();
        self.member_point_loads
            .retain(|(mid, _, c)| !(*mid == id && *c == case));
        if self.member_point_loads.len() != before {
            self.bump_revision();
        }
        Ok(())
    }

    /// Get all point loads for a member in the **active** case.
    pub fn member_point_loads_for(&self, id: MemberId) -> Vec<MemberPointLoad3D> {
        self.member_point_loads
            .iter()
            .filter(|(mid, _, c)| *mid == id && *c == self.active_case)
            .map(|(_, load, _)| *load)
            .collect()
    }

    /// Point loads of a **specific** case (member ID + spec).
    pub fn member_point_loads_in(&self, case: LoadCaseId) -> Vec<(MemberId, MemberPointLoad3D)> {
        self.member_point_loads
            .iter()
            .filter(|(_, _, c)| *c == case)
            .map(|(mid, load, _)| (*mid, *load))
            .collect()
    }

    /// Member point loads of **every** case, with their case tag.
    pub fn member_point_loads_all(&self) -> &[(MemberId, MemberPointLoad3D, LoadCaseId)] {
        &self.member_point_loads
    }

    /// All member temperature loads across all cases (member ID + spec + case).
    pub fn member_temperature_loads_all(
        &self,
    ) -> &[(MemberId, MemberTemperatureLoad3D, LoadCaseId)] {
        &self.member_temperature_loads
    }

    /// Does the member have any point loads in the active case?
    pub fn has_member_point_loads(&self, id: MemberId) -> bool {
        self.member_point_loads
            .iter()
            .any(|(mid, _, c)| *mid == id && *c == self.active_case)
    }

    /// Member point loads of the **active** case (member ID + spec).
    pub fn member_point_loads(&self) -> Vec<(MemberId, MemberPointLoad3D)> {
        self.member_point_loads
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .map(|(mid, load, _)| (*mid, *load))
            .collect()
    }

    // ── Member temperature loads ─────────────────────────────────────

    /// Set the temperature load on a member in the **active** case.
    ///
    /// Replaces any existing temperature load on that member in the active
    /// case.  A zero load is stored (not removed) so the UI can display it;
    /// use [`clear_member_temperature`](Self::clear_member_temperature) to
    /// remove the entry.
    pub fn set_member_temperature(
        &mut self,
        id: MemberId,
        load: MemberTemperatureLoad3D,
    ) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        if !load.is_finite() {
            return Err(EditError::NonFiniteLoad);
        }
        let case = self.active_case;
        if let Some((_, existing, _)) = self
            .member_temperature_loads
            .iter_mut()
            .find(|(mid, _, c)| *mid == id && *c == case)
        {
            if *existing == load {
                return Ok(());
            }
            *existing = load;
        } else {
            self.member_temperature_loads.push((id, load, case));
        }
        self.bump_revision();
        Ok(())
    }

    /// Clear the temperature load on a member in the **active** case.
    pub fn clear_member_temperature(&mut self, id: MemberId) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        let case = self.active_case;
        let had_load = self
            .member_temperature_loads
            .iter()
            .any(|(mid, _, c)| *mid == id && *c == case);
        if !had_load {
            return Ok(());
        }
        self.member_temperature_loads
            .retain(|(mid, _, c)| !(*mid == id && *c == case));
        self.bump_revision();
        Ok(())
    }

    /// Temperature load on a member in the **active** case, if any.
    pub fn member_temperature(&self, id: MemberId) -> Option<&MemberTemperatureLoad3D> {
        let case = self.active_case;
        self.member_temperature_loads
            .iter()
            .find(|(mid, _, c)| *mid == id && *c == case)
            .map(|(_, load, _)| load)
    }

    /// Does the member have a temperature load in the active case?
    pub fn has_member_temperature(&self, id: MemberId) -> bool {
        self.member_temperature_loads
            .iter()
            .any(|(mid, _, c)| *mid == id && *c == self.active_case)
    }

    /// Member temperature loads of the **active** case (member ID + spec).
    pub fn member_temperature_loads(&self) -> Vec<(MemberId, MemberTemperatureLoad3D)> {
        self.member_temperature_loads
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .map(|(mid, load, _)| (*mid, *load))
            .collect()
    }

    /// Member temperature loads of a **specific** case (member ID + spec).
    pub fn member_temperature_loads_in(
        &self,
        case: LoadCaseId,
    ) -> Vec<(MemberId, MemberTemperatureLoad3D)> {
        self.member_temperature_loads
            .iter()
            .filter(|(_, _, c)| *c == case)
            .map(|(mid, load, _)| (*mid, *load))
            .collect()
    }

    // ── Member trapezoidal loads ──────────────────────────────────────

    /// Set the trapezoidal load on a member in the **active** case.
    pub fn set_member_trapezoidal(
        &mut self,
        id: MemberId,
        load: MemberTrapezoidalLoad3D,
    ) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        if !load.is_finite() {
            return Err(EditError::NonFiniteLoad);
        }
        let case = self.active_case;
        if let Some((_, existing, _)) = self
            .member_trapezoidal_loads
            .iter_mut()
            .find(|(mid, _, c)| *mid == id && *c == case)
        {
            if *existing == load {
                return Ok(());
            }
            *existing = load;
        } else {
            self.member_trapezoidal_loads.push((id, load, case));
        }
        self.bump_revision();
        Ok(())
    }

    /// Clear the trapezoidal load on a member in the **active** case.
    pub fn clear_member_trapezoidal(&mut self, id: MemberId) -> Result<(), EditError> {
        if self.members.iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        let case = self.active_case;
        let had_load = self
            .member_trapezoidal_loads
            .iter()
            .any(|(mid, _, c)| *mid == id && *c == case);
        if !had_load {
            return Ok(());
        }
        self.member_trapezoidal_loads
            .retain(|(mid, _, c)| !(*mid == id && *c == case));
        self.bump_revision();
        Ok(())
    }

    /// Trapezoidal load on a member in the **active** case, if any.
    pub fn member_trapezoidal(&self, id: MemberId) -> Option<&MemberTrapezoidalLoad3D> {
        let case = self.active_case;
        self.member_trapezoidal_loads
            .iter()
            .find(|(mid, _, c)| *mid == id && *c == case)
            .map(|(_, load, _)| load)
    }

    /// Does the member have a trapezoidal load in the active case?
    pub fn has_member_trapezoidal(&self, id: MemberId) -> bool {
        self.member_trapezoidal_loads
            .iter()
            .any(|(mid, _, c)| *mid == id && *c == self.active_case)
    }

    /// Member trapezoidal loads of the **active** case (member ID + spec).
    pub fn member_trapezoidal_loads(&self) -> Vec<(MemberId, MemberTrapezoidalLoad3D)> {
        self.member_trapezoidal_loads
            .iter()
            .filter(|(_, _, c)| *c == self.active_case)
            .map(|(mid, load, _)| (*mid, *load))
            .collect()
    }

    /// Member trapezoidal loads of a **specific** case (member ID + spec).
    pub fn member_trapezoidal_loads_in(
        &self,
        case: LoadCaseId,
    ) -> Vec<(MemberId, MemberTrapezoidalLoad3D)> {
        self.member_trapezoidal_loads
            .iter()
            .filter(|(_, _, c)| *c == case)
            .map(|(mid, load, _)| (*mid, *load))
            .collect()
    }

    /// All member trapezoidal loads (all cases).
    pub fn member_trapezoidal_loads_all(
        &self,
    ) -> &[(MemberId, MemberTrapezoidalLoad3D, LoadCaseId)] {
        &self.member_trapezoidal_loads
    }

    // ── Queries ───────────────────────────────────────────────────────

    /// Number of nodes.
    pub fn n_nodes(&self) -> usize {
        self.nodes.len()
    }

    /// Number of members.
    pub fn n_members(&self) -> usize {
        self.members.len()
    }

    /// Get a node by ID.
    pub fn node(&self, id: NodeId) -> Option<&EditNode> {
        self.nodes.iter().find(|n| n.id == id)
    }

    /// Get a member by ID.
    pub fn member(&self, id: MemberId) -> Option<&EditMember> {
        self.members.iter().find(|m| m.id == id)
    }

    /// All nodes.
    pub fn nodes(&self) -> &[EditNode] {
        &self.nodes
    }

    /// All members.
    pub fn members(&self) -> &[EditMember] {
        &self.members
    }

    /// Next node ID that will be assigned by `add_node`.
    pub fn next_node_id(&self) -> u32 {
        self.next_node_id
    }

    /// Next member ID that will be assigned by `add_member`.
    pub fn next_member_id(&self) -> u32 {
        self.next_member_id
    }

    /// Next connector ID that will be assigned.
    pub fn next_connector_id(&self) -> u32 {
        self.next_connector_id
    }

    /// Next rigid-link ID that will be assigned.
    pub fn next_rigid_link_id(&self) -> u32 {
        self.next_rigid_link_id
    }

    /// Next load case ID that will be assigned.
    pub fn next_load_case_id(&self) -> u32 {
        self.next_case_id
    }

    /// Next load combination ID that will be assigned.
    pub fn next_combination_id(&self) -> u32 {
        self.next_combo_id
    }

    /// Vec index of a node ID, for viewport rendering.
    pub fn node_index(&self, id: NodeId) -> Option<usize> {
        self.nodes.iter().position(|n| n.id == id)
    }

    /// Vec index of a member ID, for viewport rendering.
    pub fn member_index(&self, id: MemberId) -> Option<usize> {
        self.members.iter().position(|m| m.id == id)
    }

    /// Member IDs that reference the given node.
    pub fn members_referencing_node(&self, id: NodeId) -> Vec<MemberId> {
        self.members
            .iter()
            .filter(|m| m.node_i == id || m.node_j == id)
            .map(|m| m.id)
            .collect()
    }

    /// Length of a member.
    pub fn member_length(&self, id: MemberId) -> Option<f64> {
        let m = self.member(id)?;
        let ni = self.node(m.node_i)?;
        let nj = self.node(m.node_j)?;
        let dx = nj.x - ni.x;
        let dy = nj.y - ni.y;
        let dz = nj.z - ni.z;
        Some(dx.hypot(dy).hypot(dz))
    }

    /// Is the model empty (no nodes and no members)?
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty() && self.members.is_empty()
    }

    // ── Conversion to FrameModel3D ────────────────────────────────────

    /// Convert the **active** load case to a `FrameModel3D` for analysis.
    ///
    /// For the case-aware form (solving every case in turn) see
    /// [`to_frame_model_for_case`](Self::to_frame_model_for_case).
    pub fn to_frame_model(&self) -> Result<FrameModel3D, EditError> {
        self.to_frame_model_for_case(self.active_case)
    }

    /// Convert one load case to a `FrameModel3D`.
    ///
    /// Nodes and members are added in storage order; supports transfer with
    /// their prescribed values / spring stiffnesses.  Only the loads tagged
    /// with `case` are applied, plus **self weight** (members, shells and
    /// solids) when the case has
    /// [`self_weight`](EditLoadCase::self_weight) enabled.
    ///
    /// Shells are added in storage order (so shell index == position in
    /// [`shells`](Self::shells)) with their material table entry resolved to
    /// `E` / `ν`; their pressures are added along the element's positive
    /// normal.  A shell without a material is refused with
    /// [`EditError::ShellMaterialMissing`] rather than guessing one.
    ///
    /// **Member self weight** is a global `−Y` line load `ρ·g·A`.  A member
    /// whose density is zero (or missing) is excluded — it already contributed
    /// exactly zero — and listed by [`Self::self_weight_warnings`], the same
    /// channel shells and solids use.
    ///
    /// **Shell self weight is applied** when the case enables it, as a body
    /// load `ρ·g·t` along global `−Y` (not a pressure: a wall's normal is
    /// horizontal).  A shell whose material has zero density is excluded and
    /// listed by [`Self::self_weight_warnings`].
    ///
    /// Solids are added in group order (all `Tet4`s, then all `Hex8`s) with
    /// their material resolved to `E` / `ν`; a solid without a material is
    /// refused with [`EditError::SolidMaterialMissing`].  Body loads are stored
    /// as a total force and converted to force per unit volume by the element
    /// volume.  **Solid self weight is applied** as `ρ·g` (N/m³) along global
    /// `−Y`, with the same zero-density exclusion and reporting as shells.
    pub fn to_frame_model_for_case(&self, case: LoadCaseId) -> Result<FrameModel3D, EditError> {
        let case_def = self
            .load_case(case)
            .ok_or(EditError::LoadCaseNotFound(case))?;
        let mut model = FrameModel3D::new();
        let mut id_to_idx: HashMap<NodeId, usize> = HashMap::new();

        for node in &self.nodes {
            let idx = model
                .add_node(node.x, node.y, node.z)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            id_to_idx.insert(node.id, idx);
        }

        for member in &self.members {
            let ni = *id_to_idx
                .get(&member.node_i)
                .ok_or(EditError::NodeNotFound(member.node_i))?;
            let nj = *id_to_idx
                .get(&member.node_j)
                .ok_or(EditError::NodeNotFound(member.node_j))?;
            let idx = if let Some(sec_j) = member.section_j {
                model
                    .add_member_with_tapered_section(
                        ni, nj, member.section, sec_j, member.ref_vec,
                    )
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?
            } else {
                model
                    .add_member(ni, nj, member.section, member.ref_vec)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?
            };
            model
                .set_member_releases(idx, EndReleases3D::from_array(member.releases))
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            if member.offsets.iter().any(|&v| v != 0.0) {
                model
                    .set_member_offsets(
                        idx,
                        RigidEndOffsets3D {
                            start: [member.offsets[0], member.offsets[1], member.offsets[2]],
                            end: [member.offsets[3], member.offsets[4], member.offsets[5]],
                        },
                    )
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
        }

        // Shells share the frame's global DOF, so a shell node and a member
        // node are the same node.  Index == storage position, which is what
        // the pressure loads below (and the bridge's prepared cases) use.
        let mut shell_id_to_idx: HashMap<ShellId, usize> = HashMap::new();
        for shell in &self.shells {
            let material_id = shell
                .material_id
                .ok_or(EditError::ShellMaterialMissing(shell.id))?;
            let material = self
                .material(material_id)
                .ok_or(EditError::MaterialNotFound(material_id))?;
            let shell_material = structural_analysis::ShellMaterial::new(
                material.e,
                poisson_from(material.e, material.g),
            )
            .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            let mut nodes = [0usize; 4];
            for (index, node) in shell.nodes.iter().enumerate() {
                nodes[index] = *id_to_idx.get(node).ok_or(EditError::NodeNotFound(*node))?;
            }
            let idx = model
                .add_shell_quad4_with_shear(
                    nodes,
                    shell_material,
                    shell.thickness,
                    shell.shear_correction,
                )
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            shell_id_to_idx.insert(shell.id, idx);
        }

        // Solids reference a material table entry for `E` / `ν`, exactly like
        // shells.  Both kinds share one id space; the analysis numbers them
        // Tet4s first then Hex8s (the order added below), which is exactly
        // `EditModel::solid_index`'s contract.
        let mut solid_id_to_idx: HashMap<SolidId, usize> = HashMap::new();
        for solid in &self.solid_tet4s {
            let solid_material = self.solid_material_for_analysis(solid.material_id, solid.id)?;
            let mut nodes = [0usize; 4];
            for (index, node) in solid.nodes.iter().enumerate() {
                nodes[index] = *id_to_idx.get(node).ok_or(EditError::NodeNotFound(*node))?;
            }
            let idx = model
                .add_solid_tet4(nodes, solid_material)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            solid_id_to_idx.insert(solid.id, idx);
        }
        for solid in &self.solid_hex8s {
            let solid_material = self.solid_material_for_analysis(solid.material_id, solid.id)?;
            let mut nodes = [0usize; 8];
            for (index, node) in solid.nodes.iter().enumerate() {
                nodes[index] = *id_to_idx.get(node).ok_or(EditError::NodeNotFound(*node))?;
            }
            let idx = model
                .add_solid_hex8(nodes, solid_material)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            solid_id_to_idx.insert(solid.id, idx);
        }

        for (nid, spec) in &self.supports {
            let idx = *id_to_idx.get(nid).ok_or(EditError::NodeNotFound(*nid))?;
            if spec.is_fixed() {
                // A solid-only node carries translations only, so "fixed" can
                // only mean its three translations (the core rejects a
                // rotational restraint on a DOF that does not exist).
                if model.node_dof_set(idx) == Some(NodeDofSet::TranslationsOnly) {
                    model.pin_node(idx)
                } else {
                    model.fix_node(idx)
                }
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            } else if spec.is_pinned() {
                model
                    .pin_node(idx)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            } else if let Some(angle) = spec.skew_angle() {
                let mut constrained = [false; 6];
                let mut prescribed = [None; 6];
                for dof in Dof3D::ALL {
                    if let Some(value) = spec.dof(dof) {
                        constrained[dof.index()] = true;
                        prescribed[dof.index()] = Some(value);
                    }
                }
                model
                    .add_inclined_support(idx, angle, constrained, prescribed)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            } else {
                for dof in Dof3D::ALL {
                    if let Some(value) = spec.dof(dof) {
                        model
                            .fix_dof(idx, dof, value)
                            .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
                    }
                }
            }
        }

        for (nid, spec, c) in &self.nodal_loads {
            if *c != case {
                continue;
            }
            let idx = *id_to_idx.get(nid).ok_or(EditError::NodeNotFound(*nid))?;
            model
                .add_nodal_load(idx, spec.fx, spec.fy, spec.fz, spec.mx, spec.my, spec.mz)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        for spring in &self.springs {
            let ni = *id_to_idx
                .get(&spring.node_i)
                .ok_or(EditError::NodeNotFound(spring.node_i))?;
            let nj = *id_to_idx
                .get(&spring.node_j)
                .ok_or(EditError::NodeNotFound(spring.node_j))?;
            model
                .add_spring(ni, nj, spring.stiffness, spring.ref_vec)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }
        for gs in &self.ground_springs {
            let ni = *id_to_idx
                .get(&gs.node)
                .ok_or(EditError::NodeNotFound(gs.node))?;
            model
                .add_ground_spring(ni, gs.dof, gs.stiffness)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        for rl in &self.rigid_links {
            let mi = *id_to_idx
                .get(&rl.master)
                .ok_or(EditError::NodeNotFound(rl.master))?;
            let si = *id_to_idx
                .get(&rl.slave)
                .ok_or(EditError::NodeNotFound(rl.slave))?;
            model
                .add_rigid_link(mi, si)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        let member_id_to_idx: HashMap<MemberId, usize> = self
            .members
            .iter()
            .enumerate()
            .map(|(i, m)| (m.id, i))
            .collect();

        for (mid, load, c) in &self.member_uniform_loads {
            if *c != case {
                continue;
            }
            let idx = *member_id_to_idx
                .get(mid)
                .ok_or(EditError::MemberNotFound(*mid))?;
            if load.qx != 0.0 {
                model
                    .add_uniform_axial(idx, load.qx)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
            if load.qy != 0.0 {
                model
                    .add_uniform_y(idx, load.qy)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
            if load.qz != 0.0 {
                model
                    .add_uniform_z(idx, load.qz)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
        }

        for (mid, load, c) in &self.member_point_loads {
            if *c != case {
                continue;
            }
            let idx = *member_id_to_idx
                .get(mid)
                .ok_or(EditError::MemberNotFound(*mid))?;
            model
                .add_point_load(idx, load.xi, load.fx, load.fy, load.fz)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        for (mid, load, c) in &self.member_temperature_loads {
            if *c != case {
                continue;
            }
            let idx = *member_id_to_idx
                .get(mid)
                .ok_or(EditError::MemberNotFound(*mid))?;
            model
                .add_member_temperature(idx, load.delta_t, load.grad_y, load.grad_z)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        for (mid, load, c) in &self.member_trapezoidal_loads {
            if *c != case {
                continue;
            }
            let idx = *member_id_to_idx
                .get(mid)
                .ok_or(EditError::MemberNotFound(*mid))?;
            if load.qy_i != 0.0 || load.qy_j != 0.0 {
                model
                    .add_linear_y(idx, load.qy_i, load.qy_j)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
            if load.qz_i != 0.0 || load.qz_j != 0.0 {
                model
                    .add_linear_z(idx, load.qz_i, load.qz_j)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
        }

        // Shell pressures act on the element's flat reference surface, along
        // its positive normal (fixed, not a follower load).
        for (shell, pressure, c) in &self.shell_pressures {
            if *c != case {
                continue;
            }
            let idx = *shell_id_to_idx
                .get(shell)
                .ok_or(EditError::ShellNotFound(*shell))?;
            model
                .add_shell_pressure(idx, *pressure)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        // Solid body loads: the model stores the **total** force (N) along a
        // unit direction; the analysis wants force per unit volume (N/m³).
        for (solid, direction, magnitude, c) in &self.solid_loads {
            if *c != case {
                continue;
            }
            let idx = *solid_id_to_idx
                .get(solid)
                .ok_or(EditError::SolidNotFound(*solid))?;
            let volume = self
                .solid_volume(*solid)
                .ok_or(EditError::SolidNotFound(*solid))?;
            if volume <= 0.0 {
                return Err(EditError::InvalidSolidGeometry(format!(
                    "solid So{} has non-positive volume",
                    solid.0
                )));
            }
            model
                .add_solid_load(idx, *direction, *magnitude / volume)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        // Self weight: a global −Y line load of `w = ρ·g·A` per member length,
        // resolved into the member's (constant) local axes.  For a vertical
        // member this degenerates to a pure axial load, which is correct.
        //
        // Shells and solids get **body loads along gravity**, never pressures:
        // a vertical wall's normal is horizontal, so a pressure would load it
        // sideways.  Shells use `ρ·g·t` (N/m²), solids `ρ·g` (N/m³).
        if case_def.self_weight {
            for member in &self.members {
                let node_i = self
                    .node(member.node_i)
                    .ok_or(EditError::NodeNotFound(member.node_i))?;
                let idx = *member_id_to_idx
                    .get(&member.id)
                    .ok_or(EditError::MemberNotFound(member.id))?;
                let gravity = [0.0, -1.0, 0.0];
                self.add_self_weight(&mut model, idx, member, node_i, gravity)?;
            }

            let gravity = [0.0, -1.0, 0.0];
            for (idx, shell) in self.shells.iter().enumerate() {
                model
                    .add_shell_self_weight(
                        idx,
                        self.material_density(shell.material_id),
                        gravity,
                        GRAVITY,
                        1.0,
                    )
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
            for (id, material_id) in self.solid_material_refs() {
                let idx = *solid_id_to_idx
                    .get(&id)
                    .ok_or(EditError::SolidNotFound(id))?;
                model
                    .add_solid_self_weight(
                        idx,
                        self.material_density(material_id),
                        gravity,
                        GRAVITY,
                        1.0,
                    )
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
        }

        Ok(model)
    }

    /// Build a `FrameModel3D` containing only the `active_members` of a
    /// construction stage, with loads for the given case.
    ///
    /// Nodes, supports, springs and rigid links are always included (they
    /// exist independent of which members are active).  Member loads and
    /// self-weight are added only for active members.  Shells and solids are
    /// excluded — staged construction is a frame-member feature.
    pub fn to_frame_model_for_stage(
        &self,
        stage: ConstructionStageId,
        case: LoadCaseId,
    ) -> Result<FrameModel3D, EditError> {
        let stage_def = self
            .construction_stages
            .iter()
            .find(|s| s.id == stage)
            .ok_or(EditError::ConstructionStageNotFound(stage))?;
        let case_def = self
            .load_case(case)
            .ok_or(EditError::LoadCaseNotFound(case))?;
        let active: std::collections::HashSet<MemberId> =
            stage_def.active_members.iter().copied().collect();

        let mut model = FrameModel3D::new();
        let mut id_to_idx: HashMap<NodeId, usize> = HashMap::new();

        for node in &self.nodes {
            let idx = model
                .add_node(node.x, node.y, node.z)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            id_to_idx.insert(node.id, idx);
        }

        // Only active members contribute to the stiffness.
        let mut member_id_to_idx: HashMap<MemberId, usize> = HashMap::new();
        for member in &self.members {
            if !active.contains(&member.id) {
                continue;
            }
            let ni = *id_to_idx
                .get(&member.node_i)
                .ok_or(EditError::NodeNotFound(member.node_i))?;
            let nj = *id_to_idx
                .get(&member.node_j)
                .ok_or(EditError::NodeNotFound(member.node_j))?;
            let idx = if let Some(sec_j) = member.section_j {
                model
                    .add_member_with_tapered_section(
                        ni, nj, member.section, sec_j, member.ref_vec,
                    )
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?
            } else {
                model
                    .add_member(ni, nj, member.section, member.ref_vec)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?
            };
            model
                .set_member_releases(idx, EndReleases3D::from_array(member.releases))
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            if member.offsets.iter().any(|&v| v != 0.0) {
                model
                    .set_member_offsets(
                        idx,
                        RigidEndOffsets3D {
                            start: [member.offsets[0], member.offsets[1], member.offsets[2]],
                            end: [member.offsets[3], member.offsets[4], member.offsets[5]],
                        },
                    )
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
            member_id_to_idx.insert(member.id, idx);
        }

        for (nid, spec) in &self.supports {
            let idx = *id_to_idx.get(nid).ok_or(EditError::NodeNotFound(*nid))?;
            if spec.is_fixed() {
                if model.node_dof_set(idx) == Some(NodeDofSet::TranslationsOnly) {
                    model.pin_node(idx)
                } else {
                    model.fix_node(idx)
                }
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            } else if spec.is_pinned() {
                model
                    .pin_node(idx)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            } else if let Some(angle) = spec.skew_angle() {
                let mut constrained = [false; 6];
                let mut prescribed = [None; 6];
                for dof in Dof3D::ALL {
                    if let Some(value) = spec.dof(dof) {
                        constrained[dof.index()] = true;
                        prescribed[dof.index()] = Some(value);
                    }
                }
                model
                    .add_inclined_support(idx, angle, constrained, prescribed)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            } else {
                for dof in Dof3D::ALL {
                    if let Some(value) = spec.dof(dof) {
                        model
                            .fix_dof(idx, dof, value)
                            .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
                    }
                }
            }
        }

        for (nid, spec, c) in &self.nodal_loads {
            if *c != case {
                continue;
            }
            let idx = *id_to_idx.get(nid).ok_or(EditError::NodeNotFound(*nid))?;
            model
                .add_nodal_load(idx, spec.fx, spec.fy, spec.fz, spec.mx, spec.my, spec.mz)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        for spring in &self.springs {
            let ni = *id_to_idx
                .get(&spring.node_i)
                .ok_or(EditError::NodeNotFound(spring.node_i))?;
            let nj = *id_to_idx
                .get(&spring.node_j)
                .ok_or(EditError::NodeNotFound(spring.node_j))?;
            model
                .add_spring(ni, nj, spring.stiffness, spring.ref_vec)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }
        for gs in &self.ground_springs {
            let ni = *id_to_idx
                .get(&gs.node)
                .ok_or(EditError::NodeNotFound(gs.node))?;
            model
                .add_ground_spring(ni, gs.dof, gs.stiffness)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        for rl in &self.rigid_links {
            let mi = *id_to_idx
                .get(&rl.master)
                .ok_or(EditError::NodeNotFound(rl.master))?;
            let si = *id_to_idx
                .get(&rl.slave)
                .ok_or(EditError::NodeNotFound(rl.slave))?;
            model
                .add_rigid_link(mi, si)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        // Member loads only for active members.
        for (mid, load, c) in &self.member_uniform_loads {
            if *c != case {
                continue;
            }
            let idx = *member_id_to_idx
                .get(mid)
                .ok_or(EditError::MemberNotFound(*mid))?;
            if load.qx != 0.0 {
                model
                    .add_uniform_axial(idx, load.qx)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
            if load.qy != 0.0 {
                model
                    .add_uniform_y(idx, load.qy)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
            if load.qz != 0.0 {
                model
                    .add_uniform_z(idx, load.qz)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
        }

        for (mid, load, c) in &self.member_point_loads {
            if *c != case {
                continue;
            }
            let idx = *member_id_to_idx
                .get(mid)
                .ok_or(EditError::MemberNotFound(*mid))?;
            model
                .add_point_load(idx, load.xi, load.fx, load.fy, load.fz)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        for (mid, load, c) in &self.member_temperature_loads {
            if *c != case {
                continue;
            }
            let idx = *member_id_to_idx
                .get(mid)
                .ok_or(EditError::MemberNotFound(*mid))?;
            model
                .add_member_temperature(idx, load.delta_t, load.grad_y, load.grad_z)
                .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
        }

        for (mid, load, c) in &self.member_trapezoidal_loads {
            if *c != case {
                continue;
            }
            let idx = *member_id_to_idx
                .get(mid)
                .ok_or(EditError::MemberNotFound(*mid))?;
            if load.qy_i != 0.0 || load.qy_j != 0.0 {
                model
                    .add_linear_y(idx, load.qy_i, load.qy_j)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
            if load.qz_i != 0.0 || load.qz_j != 0.0 {
                model
                    .add_linear_z(idx, load.qz_i, load.qz_j)
                    .map_err(|e| EditError::FrameModelBuild(format!("{e}")))?;
            }
        }

        // Self-weight only for active members.
        if case_def.self_weight {
            for member in &self.members {
                if !active.contains(&member.id) {
                    continue;
                }
                let node_i = self
                    .node(member.node_i)
                    .ok_or(EditError::NodeNotFound(member.node_i))?;
                let idx = *member_id_to_idx
                    .get(&member.id)
                    .ok_or(EditError::MemberNotFound(member.id))?;
                let gravity = [0.0, -1.0, 0.0];
                self.add_self_weight(&mut model, idx, member, node_i, gravity)?;
            }
        }

        Ok(model)
    }

    /// Material density (kg/m³) for an element's material reference.
    ///
    /// `None` when the element names no material or the entry is missing.
    /// A zero density is returned as `Some(0.0)`; the core's self-weight
    /// helpers turn that into an explicit exclusion.
    pub(crate) fn material_density(&self, material_id: Option<MaterialId>) -> Option<f64> {
        material_id.and_then(|id| self.material(id)).map(|m| m.rho)
    }

    /// `(id, material)` for every solid, `Tet4`s first then `Hex8`s — the
    /// order the analysis numbers them in.
    pub(crate) fn solid_material_refs(&self) -> Vec<(SolidId, Option<MaterialId>)> {
        self.solid_tet4s
            .iter()
            .map(|s| (s.id, s.material_id))
            .chain(self.solid_hex8s.iter().map(|s| (s.id, s.material_id)))
            .collect()
    }

    /// Warnings for elements **excluded** from `case`'s self weight.
    ///
    /// Empty when the case does not enable self weight, or when every member,
    /// shell and solid has a positive density.  A zero (or missing) density
    /// means the material declares no mass, so the element contributes no
    /// weight; it is listed here rather than silently treated as massless.
    /// Members use the same rule, wording and channel as shells and solids —
    /// the zero is unchanged, only the silence is gone.
    pub fn self_weight_warnings(&self, case: LoadCaseId) -> Vec<String> {
        let Some(case_def) = self.load_case(case) else {
            return Vec::new();
        };
        if !case_def.self_weight {
            return Vec::new();
        }
        let mut warnings = Vec::new();
        for member in &self.members {
            if member_self_weight_status(member) == SelfWeightStatus::NoDensity {
                warnings.push(format!(
                    "Self weight: member M{} skipped \u{2014} its material has no density \
                     (rho = 0 or missing).",
                    member.id.0
                ));
            }
        }
        for shell in &self.shells {
            if usable_density(self.material_density(shell.material_id)).is_none() {
                warnings.push(format!(
                    "Self weight: shell SH{} skipped \u{2014} its material has no density \
                     (rho = 0 or missing).",
                    shell.id.0
                ));
            }
        }
        for (id, material_id) in self.solid_material_refs() {
            if usable_density(self.material_density(material_id)).is_none() {
                warnings.push(format!(
                    "Self weight: solid So{} skipped \u{2014} its material has no density \
                     (rho = 0 or missing).",
                    id.0
                ));
            }
        }
        warnings
    }

    /// Resolve a solid's material table entry to the analysis `E` / `ν`.
    fn solid_material_for_analysis(
        &self,
        material_id: Option<MaterialId>,
        solid: SolidId,
    ) -> Result<SolidMaterial, EditError> {
        let material_id = material_id.ok_or(EditError::SolidMaterialMissing(solid))?;
        let material = self
            .material(material_id)
            .ok_or(EditError::MaterialNotFound(material_id))?;
        SolidMaterial::new(material.e, poisson_from(material.e, material.g))
            .map_err(|e| EditError::FrameModelBuild(format!("{e}")))
    }

    /// Append one member's self-weight line load to a `FrameModel3D`.
    ///
    /// Private helper for [`to_frame_model_for_case`](Self::to_frame_model_for_case):
    /// mirrors `FrameElement3D::local_axes` to resolve the global `−Y` load
    /// into local `q` components, so the magnitude a solver sees is exactly
    /// `ρ·g·A` per unit length.  A member with no usable density adds nothing
    /// and returns [`SelfWeightStatus::NoDensity`] — the same classification
    /// the core's shell/solid helpers use — so the caller can report it
    /// instead of silently dropping its weight.  Returns silently when the
    /// member's local axes are degenerate (mirrored ref vec); the analysis
    /// itself would reject the element later with a clear error anyway.
    fn add_self_weight(
        &self,
        model: &mut FrameModel3D,
        member_idx: usize,
        member: &EditMember,
        node_i: &EditNode,
        gravity_dir: [f64; 3],
    ) -> Result<SelfWeightStatus, EditError> {
        let build = |e: structural_analysis::FemError| EditError::FrameModelBuild(format!("{e}"));
        if member_self_weight_status(member) == SelfWeightStatus::NoDensity {
            return Ok(SelfWeightStatus::NoDensity);
        }
        let nj = self
            .node(member.node_j)
            .ok_or(EditError::NodeNotFound(member.node_j))?;
        let dx = nj.x - node_i.x;
        let dy = nj.y - node_i.y;
        let dz = nj.z - node_i.z;
        let len = dx.hypot(dy).hypot(dz);
        if len < 1e-12 {
            return Err(EditError::ZeroLengthMember);
        }
        let x_hat = [dx / len, dy / len, dz / len];
        let rv = member.ref_vec;
        let ref_norm = rv[0].hypot(rv[1]).hypot(rv[2]);
        if ref_norm < 1e-12 {
            return Err(EditError::InvalidRefVec(
                "reference vector must be nonzero".to_string(),
            ));
        }
        let cross = [
            x_hat[1] * rv[2] - x_hat[2] * rv[1],
            x_hat[2] * rv[0] - x_hat[0] * rv[2],
            x_hat[0] * rv[1] - x_hat[1] * rv[0],
        ];
        let cross_norm = cross[0].hypot(cross[1]).hypot(cross[2]);
        if cross_norm / ref_norm < PARALLEL_TOL {
            return Err(EditError::InvalidRefVec(
                "reference vector parallel to member axis".to_string(),
            ));
        }
        let z_hat = [
            cross[0] / cross_norm,
            cross[1] / cross_norm,
            cross[2] / cross_norm,
        ];
        let y_hat = [
            z_hat[1] * x_hat[2] - z_hat[2] * x_hat[1],
            z_hat[2] * x_hat[0] - z_hat[0] * x_hat[2],
            z_hat[0] * x_hat[1] - z_hat[1] * x_hat[0],
        ];
        let w = member.density * GRAVITY * member.section.area();
        let q = [gravity_dir[0] * w, gravity_dir[1] * w, gravity_dir[2] * w];
        let qx = q[0] * x_hat[0] + q[1] * x_hat[1] + q[2] * x_hat[2];
        let qy = q[0] * y_hat[0] + q[1] * y_hat[1] + q[2] * y_hat[2];
        let qz = q[0] * z_hat[0] + q[1] * z_hat[1] + q[2] * z_hat[2];
        if qx != 0.0 {
            model.add_uniform_axial(member_idx, qx).map_err(build)?;
        }
        if qy != 0.0 {
            model.add_uniform_y(member_idx, qy).map_err(build)?;
        }
        if qz != 0.0 {
            model.add_uniform_z(member_idx, qz).map_err(build)?;
        }
        Ok(SelfWeightStatus::Applied)
    }
}

/// Default steel I-section for MVP.
fn default_section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap()
}

/// Validate the four baked section properties of a table entry.
pub fn validate_section_properties(area: f64, iy: f64, iz: f64, j: f64) -> Result<(), EditError> {
    for (label, value) in [("A", area), ("Iy", iy), ("Iz", iz), ("J", j)] {
        if !value.is_finite() {
            return Err(EditError::InvalidSection(format!(
                "{label} must be finite, got {value}"
            )));
        }
        if value <= 0.0 {
            return Err(EditError::InvalidSection(format!(
                "{label} must be positive, got {value}"
            )));
        }
    }
    Ok(())
}

/// Validate a material table entry.  Density may be zero (a massless
/// placeholder, matching schema v5 and `Material::is_valid`).
fn validate_material(e: f64, g: f64, rho: f64) -> Result<(), EditError> {
    for (label, value) in [("E", e), ("G", g)] {
        if !value.is_finite() || value <= 0.0 {
            return Err(EditError::InvalidMaterial(format!(
                "{label} must be finite and positive, got {value}"
            )));
        }
    }
    if !rho.is_finite() || rho < 0.0 {
        return Err(EditError::InvalidMaterial(format!(
            "density must be finite and non-negative, got {rho}"
        )));
    }
    Ok(())
}

/// The core's self-weight classification for a member.
///
/// Members carry a baked density scalar rather than a live material reference,
/// so the "missing" case is a stored zero (schema v5 lets a material declare
/// `rho = 0`, and the bridge caches it).  The rule is the one the core applies
/// to shells and solids: only a finite, strictly positive density
/// contributes, so a zero member still contributes exactly nothing while now
/// being reportable.
fn member_self_weight_status(member: &EditMember) -> SelfWeightStatus {
    if usable_density(Some(member.density)).is_some() {
        SelfWeightStatus::Applied
    } else {
        SelfWeightStatus::NoDensity
    }
}

/// A density usable for self weight: present, finite and strictly positive.
/// Zero is the schema's "massless placeholder", so it is not usable.
pub(crate) fn usable_density(density: Option<f64>) -> Option<f64> {
    density.filter(|d| d.is_finite() && *d > 0.0)
}

/// A shell thickness must be a positive finite number of metres.
/// Relative node-weld tolerance for mesh generation.
///
/// A generated node is welded onto an existing one when the two positions are
/// at most `MESH_WELD_TOL_RELATIVE × max(|u|, |v|[, |w|])` apart — i.e. the
/// tolerance scales with the size of the region being meshed, so a 100 m panel
/// and a 0.1 m detail both weld at a physically comparable precision.  For a
/// 1 m edge this is **1 µm**, far above the rounding noise of
/// `origin + u·(i/nu) + v·(j/nv)` yet far below any real structural offset.
///
/// Do not loosen this to "make meshes connect": two panels whose seams are
/// deliberately offset by more than the tolerance are *not* connected, and
/// that is a modelling error the analysis (not the welder) must expose.
pub const MESH_WELD_TOL_RELATIVE: f64 = 1.0e-6;

/// Largest number of nodes one mesh command may touch (before welding).
pub const MESH_MAX_NODES: usize = 50_000;

/// Largest number of elements one mesh command may create.
pub const MESH_MAX_ELEMENTS: usize = 50_000;

/// The weld tolerance for a mesh whose longest edge is `scale`:
/// `MESH_WELD_TOL_RELATIVE × scale`.
pub fn mesh_weld_tolerance(scale: f64) -> f64 {
    MESH_WELD_TOL_RELATIVE * scale
}

/// A finite, non-zero mesh edge vector; returns its length.
fn mesh_edge_length(name: &str, edge: [f64; 3]) -> Result<f64, EditError> {
    if edge.iter().any(|value| !value.is_finite()) {
        return Err(EditError::InvalidMeshSpec(format!(
            "the edge vector {name} must have finite components, got {edge:?}"
        )));
    }
    let length = edge[0].hypot(edge[1]).hypot(edge[2]);
    if length == 0.0 {
        return Err(EditError::InvalidMeshSpec(format!(
            "the edge vector {name} must be non-zero"
        )));
    }
    Ok(length)
}

/// The mesh origin must be finite.
fn mesh_origin(origin: [f64; 3]) -> Result<(), EditError> {
    if origin.iter().any(|value| !value.is_finite()) {
        return Err(EditError::NonFiniteCoordinate);
    }
    Ok(())
}

/// `u × v` must define a plane: neither vector may be zero (checked by the
/// caller) and they must not be parallel.  Returns the unit normal.
///
/// Parallelism is judged relatively (`|u × v| ≤ 1e-12·|u|·|v|`) so the test is
/// independent of the region's size; a planar grid needs a well-defined
/// normal for its winding and pressure direction.
fn mesh_normal(
    u: [f64; 3],
    v: [f64; 3],
    length_u: f64,
    length_v: f64,
) -> Result<[f64; 3], EditError> {
    let normal = cross3(u, v);
    let length = normal[0].hypot(normal[1]).hypot(normal[2]);
    if !length.is_finite() || length <= 1e-12 * length_u * length_v {
        return Err(EditError::InvalidMeshSpec(
            "u and v must not be parallel: |u × v| is zero, so the grid has no normal".into(),
        ));
    }
    Ok([normal[0] / length, normal[1] / length, normal[2] / length])
}

/// Grid dimensions of a `nu × nv` shell region: `(nodes, elements)`, checked
/// against [`MESH_MAX_NODES`] / [`MESH_MAX_ELEMENTS`].
fn mesh_counts(nu: usize, nv: usize) -> Result<(usize, usize), EditError> {
    let nodes = nu.saturating_add(1).saturating_mul(nv.saturating_add(1));
    let elements = nu.saturating_mul(nv);
    check_mesh_size(nodes, elements)?;
    Ok((nodes, elements))
}

/// Grid dimensions of a `nu × nv × nw` block: `(nodes, elements)`, checked
/// against the same caps.
fn mesh_counts_3(nu: usize, nv: usize, nw: usize) -> Result<(usize, usize), EditError> {
    let nodes = nu
        .saturating_add(1)
        .saturating_mul(nv.saturating_add(1))
        .saturating_mul(nw.saturating_add(1));
    let elements = nu.saturating_mul(nv).saturating_mul(nw);
    check_mesh_size(nodes, elements)?;
    Ok((nodes, elements))
}

fn check_mesh_size(nodes: usize, elements: usize) -> Result<(), EditError> {
    if nodes > MESH_MAX_NODES || elements > MESH_MAX_ELEMENTS {
        return Err(EditError::MeshTooLarge {
            nodes,
            elements,
            max_nodes: MESH_MAX_NODES,
            max_elements: MESH_MAX_ELEMENTS,
        });
    }
    Ok(())
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// A mesh's node plan: the `NodeId` for every requested grid position, the
/// nodes it would create, and the position of every referenced node.
struct MeshNodePlan {
    /// `NodeId` per grid position, in the order the positions were supplied.
    ids: Vec<NodeId>,
    /// Nodes that do not exist yet, in id order.
    created: Vec<(NodeId, [f64; 3])>,
    /// Position of every id in `ids` (welded and newly reserved).
    positions: HashMap<NodeId, [f64; 3]>,
}

impl MeshNodePlan {
    fn position(&self, id: NodeId) -> [f64; 3] {
        *self
            .positions
            .get(&id)
            .expect("every planned id resolved to a position")
    }

    /// Append the planned nodes to `nodes`, reserve their ids, and return
    /// `(created, reused)`.
    fn commit_nodes(&self, nodes: &mut Vec<EditNode>, next_node_id: &mut u32) -> (usize, usize) {
        for (id, position) in &self.created {
            nodes.push(EditNode {
                id: *id,
                x: position[0],
                y: position[1],
                z: position[2],
            });
            *next_node_id = next_node_id.saturating_add(1);
        }
        (self.created.len(), self.ids.len() - self.created.len())
    }
}

/// Integer cell of the weld spatial hash.
type WeldCell = (i64, i64, i64);
/// Nodes sharing one weld cell.
type WeldBucket = Vec<(NodeId, [f64; 3])>;

/// Spatial hash used to weld a generated grid onto the nodes that already
/// exist.  The cell size is the tolerance itself, so any two points within
/// `tol` necessarily fall in the same or an adjacent cell: a lookup checks
/// the 27 surrounding cells and nothing else, keeping mesh generation
/// `O(nodes)` instead of quadratic.
struct NodeWelder {
    tol: f64,
    cells: HashMap<WeldCell, WeldBucket>,
}

impl NodeWelder {
    fn new(existing: &[EditNode], tol: f64) -> Self {
        let tol = tol.max(f64::MIN_POSITIVE);
        let mut welder = Self {
            tol,
            cells: HashMap::new(),
        };
        for node in existing {
            welder.insert(node.id, [node.x, node.y, node.z]);
        }
        welder
    }

    fn cell(&self, position: [f64; 3]) -> WeldCell {
        (
            (position[0] / self.tol).floor() as i64,
            (position[1] / self.tol).floor() as i64,
            (position[2] / self.tol).floor() as i64,
        )
    }

    /// The lowest-id node within `tol` of `position`, if any.  Choosing the
    /// lowest id (rather than whichever the hash map yields first) makes the
    /// result deterministic.
    fn find(&self, position: [f64; 3]) -> Option<NodeId> {
        let (cx, cy, cz) = self.cell(position);
        let tol2 = self.tol * self.tol;
        let mut best: Option<NodeId> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(candidates) = self.cells.get(&(cx + dx, cy + dy, cz + dz)) else {
                        continue;
                    };
                    for (id, other) in candidates {
                        let d = [
                            other[0] - position[0],
                            other[1] - position[1],
                            other[2] - position[2],
                        ];
                        if d[0] * d[0] + d[1] * d[1] + d[2] * d[2] <= tol2
                            && best.is_none_or(|current| id.0 < current.0)
                        {
                            best = Some(*id);
                        }
                    }
                }
            }
        }
        best
    }

    fn insert(&mut self, id: NodeId, position: [f64; 3]) {
        let cell = self.cell(position);
        self.cells.entry(cell).or_default().push((id, position));
    }
}

fn validate_shell_thickness(thickness: f64) -> Result<(), EditError> {
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(EditError::InvalidShellThickness(format!(
            "must be finite and positive, got {thickness}"
        )));
    }
    Ok(())
}

/// A Mindlin shear correction factor must be finite and lie in `(0, 1]`.
fn validate_shear_correction(shear_correction: f64) -> Result<(), EditError> {
    if !shear_correction.is_finite() || shear_correction <= 0.0 || shear_correction > 1.0 {
        return Err(EditError::InvalidShearCorrection(format!(
            "must be finite and in (0, 1], got {shear_correction}"
        )));
    }
    Ok(())
}

/// Poisson's ratio from the app's `E`/`G` pair: `ν = E/(2G) − 1`.
///
/// The app stores `E` and `G` but not `ν`, while a shell element (like schema
/// v5's `Material.nu`) needs one.  The inversion is used when the result is
/// physically admissible (`-1 < ν < 0.5`); otherwise the usual steel default
/// `0.3` is kept.  The v5 bridge applies exactly the same rule, so a shell
/// behaves identically before and after a save/load.
pub(crate) fn poisson_from(e: f64, g: f64) -> f64 {
    let derived = e / (2.0 * g) - 1.0;
    if derived.is_finite() && derived > -1.0 && derived < 0.5 {
        derived
    } else {
        0.3
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // ── Node tests ───────────────────────────────────────────────────

    #[test]
    fn add_node_success() {
        let mut m = EditModel::new();
        let id = m.add_node(1.0, 2.0, 3.0).unwrap();
        assert_eq!(m.n_nodes(), 1);
        assert_eq!(m.node(id).unwrap().x, 1.0);
    }

    #[test]
    fn add_node_rejects_nan() {
        let mut m = EditModel::new();
        assert_eq!(
            m.add_node(f64::NAN, 0.0, 0.0),
            Err(EditError::NonFiniteCoordinate)
        );
        assert_eq!(m.n_nodes(), 0);
    }

    #[test]
    fn add_node_rejects_infinity() {
        let mut m = EditModel::new();
        assert_eq!(
            m.add_node(f64::INFINITY, 0.0, 0.0),
            Err(EditError::NonFiniteCoordinate)
        );
        assert_eq!(m.n_nodes(), 0);
    }

    #[test]
    fn update_node_success() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.update_node(id, 5.0, 6.0, 7.0).unwrap();
        let n = m.node(id).unwrap();
        assert_eq!(n.x, 5.0);
        assert_eq!(n.y, 6.0);
        assert_eq!(n.z, 7.0);
    }

    #[test]
    fn update_node_rejects_non_finite() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        let err = m.update_node(id, f64::NAN, 0.0, 0.0);
        assert_eq!(err, Err(EditError::NonFiniteCoordinate));
        assert_eq!(m.node(id).unwrap().x, 0.0);
    }

    #[test]
    fn update_node_not_found() {
        let mut m = EditModel::new();
        assert_eq!(
            m.update_node(NodeId(99), 1.0, 2.0, 3.0),
            Err(EditError::NodeNotFound(NodeId(99)))
        );
    }

    #[test]
    fn delete_node_success() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.delete_node(id).unwrap();
        assert_eq!(m.n_nodes(), 0);
    }

    #[test]
    fn delete_node_in_use_fails() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let _mid = m.add_member(a, b).unwrap();
        let err = m.delete_node(a).unwrap_err();
        assert!(matches!(err, EditError::NodeInUse(_)));
        assert_eq!(m.n_nodes(), 2);
    }

    #[test]
    fn delete_node_not_found() {
        let mut m = EditModel::new();
        assert_eq!(
            m.delete_node(NodeId(99)),
            Err(EditError::NodeNotFound(NodeId(99)))
        );
    }

    #[test]
    fn failed_add_does_not_change_model() {
        let mut m = EditModel::new();
        let _ = m.add_node(1.0, 0.0, 0.0).unwrap();
        let err = m.add_node(f64::NAN, 0.0, 0.0);
        assert!(err.is_err());
        assert_eq!(m.n_nodes(), 1);
    }

    #[test]
    fn node_ids_are_unique() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0, 0.0).unwrap();
        assert_ne!(a, b);
        assert_ne!(b, c);
        assert_ne!(a, c);
    }

    #[test]
    fn deleted_node_id_not_reused() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.delete_node(a).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        assert_ne!(a, b);
    }

    // ── Member tests ──────────────────────────────────────────────────

    #[test]
    fn add_member_success() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        assert_eq!(m.n_members(), 1);
        assert_eq!(m.member(mid).unwrap().node_i, a);
        assert_eq!(m.member(mid).unwrap().node_j, b);
    }

    #[test]
    fn add_member_rejects_nonexistent_node() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        assert_eq!(
            m.add_member(a, NodeId(99)),
            Err(EditError::NodeNotFound(NodeId(99)))
        );
        assert_eq!(m.n_members(), 0);
    }

    #[test]
    fn add_member_rejects_self_connection() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        assert_eq!(m.add_member(a, a), Err(EditError::SelfConnection));
        assert_eq!(m.n_members(), 0);
    }

    #[test]
    fn add_member_rejects_zero_length() {
        let mut m = EditModel::new();
        let a = m.add_node(1.0, 2.0, 3.0).unwrap();
        let b = m.add_node(1.0, 2.0, 3.0).unwrap();
        assert_eq!(m.add_member(a, b), Err(EditError::ZeroLengthMember));
        assert_eq!(m.n_members(), 0);
    }

    #[test]
    fn add_member_rejects_near_zero_length() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1e-13, 0.0, 0.0).unwrap();
        assert_eq!(m.add_member(a, b), Err(EditError::ZeroLengthMember));
    }

    #[test]
    fn add_member_rejects_duplicate() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        assert_eq!(m.add_member(a, b), Err(EditError::DuplicateMember));
        assert_eq!(m.n_members(), 1);
    }

    #[test]
    fn add_member_rejects_reverse_duplicate() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        assert_eq!(m.add_member(b, a), Err(EditError::DuplicateMember));
    }

    #[test]
    fn delete_member_success() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.delete_member(mid).unwrap();
        assert_eq!(m.n_members(), 0);
        assert_eq!(m.n_nodes(), 2);
    }

    #[test]
    fn delete_member_not_found() {
        let mut m = EditModel::new();
        assert_eq!(
            m.delete_member(MemberId(99)),
            Err(EditError::MemberNotFound(MemberId(99)))
        );
    }

    #[test]
    fn failed_member_add_does_not_change_model() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let err = m.add_member(a, NodeId(99));
        assert!(err.is_err());
        assert_eq!(m.n_members(), 0);
    }

    // ── Query tests ───────────────────────────────────────────────────

    #[test]
    fn members_referencing_node() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let _m1 = m.add_member(a, b).unwrap();
        let _m2 = m.add_member(a, c).unwrap();
        let refs = m.members_referencing_node(a);
        assert_eq!(refs.len(), 2);
    }

    #[test]
    fn member_length_correct() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 4.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        assert_eq!(m.member_length(mid).unwrap(), 5.0);
    }

    // ── Conversion tests ──────────────────────────────────────────────

    #[test]
    fn to_frame_model_empty() {
        let m = EditModel::new();
        let fm = m.to_frame_model().unwrap();
        assert_eq!(fm.n_nodes(), 0);
        assert_eq!(fm.n_members(), 0);
    }

    #[test]
    fn to_frame_model_with_nodes_and_members() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        m.add_member(a, c).unwrap();
        m.add_member(c, b).unwrap();
        m.add_member(b, a).unwrap();
        let fm = m.to_frame_model().unwrap();
        assert_eq!(fm.n_nodes(), 3);
        assert_eq!(fm.n_members(), 3);
    }

    #[test]
    fn to_frame_model_with_fixes_and_loads() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        m.add_member(a, c).unwrap();
        m.add_member(c, b).unwrap();
        m.add_member(b, a).unwrap();
        m.fix_node(a).unwrap();
        m.fix_node(b).unwrap();
        m.set_nodal_load(c, NodalLoadSpec::new(5e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let fm = m.to_frame_model().unwrap();
        assert_eq!(fm.n_nodes(), 3);
        assert_eq!(fm.n_members(), 3);
        let result = fm.solve();
        assert!(
            result.is_ok(),
            "portal frame should solve: {:?}",
            result.err()
        );
    }

    // ── Error message tests ───────────────────────────────────────────

    #[test]
    fn error_messages() {
        assert!(EditError::NonFiniteCoordinate.message().contains("finite"));
        assert!(EditError::SelfConnection.message().contains("different"));
        assert!(EditError::ZeroLengthMember.message().contains("zero"));
        assert!(
            EditError::DuplicateMember
                .message()
                .contains("already exists")
        );
        let e = EditError::NodeNotFound(NodeId(5));
        assert!(e.message().contains("N5"));
        let e = EditError::NodeInUse(vec![MemberId(3)]);
        assert!(e.message().contains("M3"));
    }

    // ── SupportSpec tests ─────────────────────────────────────────────

    #[test]
    fn support_fixed_constrains_all() {
        let s = SupportSpec::fixed();
        assert!(s.is_fixed());
        assert!(!s.is_pinned());
        assert!(!s.is_free());
        assert_eq!(s.n_constrained(), 6);
        assert_eq!(s.label(), "Fixed");
        for dof in Dof3D::ALL {
            assert_eq!(s.dof(dof), Some(0.0));
        }
    }

    #[test]
    fn support_pinned_constrains_translations_only() {
        let s = SupportSpec::pinned();
        assert!(!s.is_fixed());
        assert!(s.is_pinned());
        assert!(!s.is_free());
        assert_eq!(s.n_constrained(), 3);
        assert_eq!(s.label(), "Pinned");
        assert_eq!(s.dof(Dof3D::Ux), Some(0.0));
        assert_eq!(s.dof(Dof3D::Uy), Some(0.0));
        assert_eq!(s.dof(Dof3D::Uz), Some(0.0));
        assert_eq!(s.dof(Dof3D::Rx), None);
        assert_eq!(s.dof(Dof3D::Ry), None);
        assert_eq!(s.dof(Dof3D::Rz), None);
    }

    #[test]
    fn support_free_constrains_none() {
        let s = SupportSpec::free();
        assert!(!s.is_fixed());
        assert!(!s.is_pinned());
        assert!(s.is_free());
        assert_eq!(s.n_constrained(), 0);
        assert_eq!(s.label(), "Free");
    }

    #[test]
    fn support_custom() {
        let dofs = [Some(0.0), None, Some(0.0), None, None, Some(0.0)];
        let s = SupportSpec::custom(dofs);
        assert!(!s.is_fixed());
        assert!(!s.is_pinned());
        assert!(!s.is_free());
        assert_eq!(s.n_constrained(), 3);
        assert_eq!(s.label(), "Custom");
    }

    #[test]
    fn support_set_dof() {
        let mut s = SupportSpec::free();
        s.set_dof(Dof3D::Ux, Some(0.0));
        s.set_dof(Dof3D::Rz, Some(0.0));
        assert_eq!(s.n_constrained(), 2);
        assert_eq!(s.dof(Dof3D::Ux), Some(0.0));
        assert_eq!(s.dof(Dof3D::Rz), Some(0.0));
        assert_eq!(s.dof(Dof3D::Uy), None);
        assert_eq!(s.label(), "Custom");
    }

    #[test]
    fn support_default_is_free() {
        assert_eq!(SupportSpec::default(), SupportSpec::free());
    }

    #[test]
    fn support_dofs_roundtrip() {
        let s = SupportSpec::fixed();
        let dofs = s.dofs();
        let s2 = SupportSpec::custom(dofs);
        assert_eq!(s, s2);
    }

    // ── Support operation tests ───────────────────────────────────────

    #[test]
    fn set_support_fixed() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_support(id, SupportSpec::fixed()).unwrap();
        assert!(m.has_support(id));
        assert!(m.support(id).unwrap().is_fixed());
    }

    #[test]
    fn set_support_pinned() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_support(id, SupportSpec::pinned()).unwrap();
        assert!(m.support(id).unwrap().is_pinned());
    }

    #[test]
    fn set_support_replaces_existing() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_support(id, SupportSpec::fixed()).unwrap();
        m.set_support(id, SupportSpec::pinned()).unwrap();
        assert!(m.support(id).unwrap().is_pinned());
        assert!(!m.support(id).unwrap().is_fixed());
    }

    #[test]
    fn clear_support() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_support(id, SupportSpec::fixed()).unwrap();
        assert!(m.has_support(id));
        m.clear_support(id).unwrap();
        assert!(!m.has_support(id));
        assert!(m.support(id).is_none());
    }

    #[test]
    fn clear_support_nonexistent_is_ok() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.clear_support(id).unwrap();
    }

    #[test]
    fn set_support_nonexistent_node_fails() {
        let mut m = EditModel::new();
        assert_eq!(
            m.set_support(NodeId(99), SupportSpec::fixed()),
            Err(EditError::NodeNotFound(NodeId(99)))
        );
    }

    #[test]
    fn fix_node_delegates_to_set_support() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.fix_node(id).unwrap();
        assert!(m.support(id).unwrap().is_fixed());
    }

    #[test]
    fn fix_dof_creates_custom_support() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.fix_dof(id, Dof3D::Ux).unwrap();
        let s = m.support(id).unwrap();
        assert_eq!(s.n_constrained(), 1);
        assert_eq!(s.dof(Dof3D::Ux), Some(0.0));
        assert_eq!(s.dof(Dof3D::Uy), None);
        assert_eq!(s.label(), "Custom");
    }

    #[test]
    fn fix_dof_merges_into_existing() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.fix_dof(id, Dof3D::Ux).unwrap();
        m.fix_dof(id, Dof3D::Uy).unwrap();
        m.fix_dof(id, Dof3D::Uz).unwrap();
        let s = m.support(id).unwrap();
        assert_eq!(s.n_constrained(), 3);
        assert!(s.is_pinned());
    }

    #[test]
    fn fix_dof_merges_into_fixed() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.fix_node(id).unwrap();
        m.fix_dof(id, Dof3D::Ux).unwrap();
        let s = m.support(id).unwrap();
        assert!(s.is_fixed());
        assert_eq!(s.n_constrained(), 6);
    }

    #[test]
    fn delete_node_removes_support() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        assert!(m.has_support(b));
        m.delete_member(m.members()[0].id).unwrap();
        m.delete_node(b).unwrap();
        assert!(!m.has_support(b));
    }

    #[test]
    fn supports_list() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(b, SupportSpec::pinned()).unwrap();
        let sups = m.supports();
        assert_eq!(sups.len(), 2);
    }

    // ── Conversion with supports ─────────────────────────────────────

    #[test]
    fn to_frame_model_with_pinned_support_solves() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let d = m.add_node(4.0, 3.0, 0.0).unwrap();
        m.add_member(a, c).unwrap();
        m.add_member(c, d).unwrap();
        m.add_member(b, d).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(c, NodalLoadSpec::new(5e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let fm = m.to_frame_model().unwrap();
        assert!(fm.solve().is_ok());
    }

    #[test]
    fn to_frame_model_custom_support_solves() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let d = m.add_node(4.0, 3.0, 0.0).unwrap();
        m.add_member(a, c).unwrap();
        m.add_member(c, d).unwrap();
        m.add_member(b, d).unwrap();
        let mut spec = SupportSpec::fixed();
        spec.set_dof(Dof3D::Rz, None);
        m.set_support(a, spec).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(c, NodalLoadSpec::new(5e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let fm = m.to_frame_model().unwrap();
        assert!(fm.solve().is_ok());
    }

    // ── NodalLoadSpec tests ───────────────────────────────────────────

    #[test]
    fn nodal_load_default_is_zero() {
        let s = NodalLoadSpec::default();
        assert!(s.is_zero());
        assert!(s.is_finite());
    }

    #[test]
    fn nodal_load_zero() {
        let s = NodalLoadSpec::zero();
        assert!(s.is_zero());
        assert_eq!(s.fx, 0.0);
        assert_eq!(s.mz, 0.0);
    }

    #[test]
    fn nodal_load_new() {
        let s = NodalLoadSpec::new(1e3, -2e3, 3e3, 4e2, -5e2, 6e2);
        assert!(!s.is_zero());
        assert!(s.is_finite());
        assert_eq!(s.fx, 1e3);
        assert_eq!(s.fy, -2e3);
        assert_eq!(s.fz, 3e3);
        assert_eq!(s.mx, 4e2);
        assert_eq!(s.my, -5e2);
        assert_eq!(s.mz, 6e2);
    }

    #[test]
    fn nodal_load_is_finite_rejects_nan() {
        let s = NodalLoadSpec::new(f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0);
        assert!(!s.is_finite());
    }

    #[test]
    fn nodal_load_is_finite_rejects_infinity() {
        let s = NodalLoadSpec::new(0.0, f64::INFINITY, 0.0, 0.0, 0.0, 0.0);
        assert!(!s.is_finite());
    }

    #[test]
    fn nodal_load_force_magnitude() {
        let s = NodalLoadSpec::new(3.0, 4.0, 0.0, 0.0, 0.0, 0.0);
        assert!((s.force_magnitude() - 5.0).abs() < 1e-15);
    }

    #[test]
    fn nodal_load_moment_magnitude() {
        let s = NodalLoadSpec::new(0.0, 0.0, 0.0, 0.0, 3.0, 4.0);
        assert!((s.moment_magnitude() - 5.0).abs() < 1e-15);
    }

    #[test]
    fn nodal_load_as_array() {
        let s = NodalLoadSpec::new(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        assert_eq!(s.as_array(), [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
    }

    // ── Nodal load operation tests ───────────────────────────────────

    #[test]
    fn set_nodal_load_success() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_nodal_load(id, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        assert!(m.has_nodal_load(id));
        let load = m.nodal_load(id).unwrap();
        assert_eq!(load.fx, 1e3);
    }

    #[test]
    fn set_nodal_load_replaces_existing() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_nodal_load(id, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        m.set_nodal_load(id, NodalLoadSpec::new(2e3, 1e3, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let load = m.nodal_load(id).unwrap();
        assert_eq!(load.fx, 2e3);
        assert_eq!(load.fy, 1e3);
    }

    #[test]
    fn set_nodal_load_rejects_nonexistent_node() {
        let mut m = EditModel::new();
        assert_eq!(
            m.set_nodal_load(NodeId(99), NodalLoadSpec::zero()),
            Err(EditError::NodeNotFound(NodeId(99)))
        );
    }

    #[test]
    fn set_nodal_load_rejects_nan() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        assert_eq!(
            m.set_nodal_load(id, NodalLoadSpec::new(f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0)),
            Err(EditError::NonFiniteCoordinate)
        );
    }

    #[test]
    fn set_nodal_load_rejects_infinity() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        assert_eq!(
            m.set_nodal_load(
                id,
                NodalLoadSpec::new(0.0, 0.0, 0.0, 0.0, f64::INFINITY, 0.0)
            ),
            Err(EditError::NonFiniteCoordinate)
        );
    }

    #[test]
    fn clear_nodal_load() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_nodal_load(id, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        assert!(m.has_nodal_load(id));
        m.clear_nodal_load(id).unwrap();
        assert!(!m.has_nodal_load(id));
        assert!(m.nodal_load(id).is_none());
    }

    #[test]
    fn clear_nodal_load_nonexistent_is_ok() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.clear_nodal_load(id).unwrap();
    }

    #[test]
    fn clear_nodal_load_nonexistent_node_fails() {
        let mut m = EditModel::new();
        assert_eq!(
            m.clear_nodal_load(NodeId(99)),
            Err(EditError::NodeNotFound(NodeId(99)))
        );
    }

    #[test]
    fn delete_node_removes_load() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        assert!(m.has_nodal_load(b));
        m.delete_member(m.members()[0].id).unwrap();
        m.delete_node(b).unwrap();
        assert!(!m.has_nodal_load(b));
    }

    #[test]
    fn nodal_loads_list() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.set_nodal_load(a, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, 2e3, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let loads = m.nodal_loads();
        assert_eq!(loads.len(), 2);
    }

    #[test]
    fn zero_load_is_valid() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_nodal_load(id, NodalLoadSpec::zero()).unwrap();
        assert!(m.has_nodal_load(id));
        assert!(m.nodal_load(id).unwrap().is_zero());
    }

    #[test]
    fn support_and_load_coexist() {
        let mut m = EditModel::new();
        let id = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.set_support(id, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(id, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        assert!(m.has_support(id));
        assert!(m.has_nodal_load(id));
    }

    #[test]
    fn to_frame_model_with_edited_load_solves() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let d = m.add_node(4.0, 3.0, 0.0).unwrap();
        m.add_member(a, c).unwrap();
        m.add_member(c, d).unwrap();
        m.add_member(b, d).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(c, NodalLoadSpec::new(0.0, -1e4, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let fm = m.to_frame_model().unwrap();
        assert!(fm.solve().is_ok());
    }

    // ── Member section / ref_vec tests ───────────────────────────────

    #[test]
    fn set_member_section_success() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.set_member_section(mid, 210e9, 81e9, 2e-3, 4e-6, 3e-6, 5e-6)
            .unwrap();
        let s = m.member_section(mid).unwrap();
        assert!((s.E() - 210e9).abs() < 1e-3);
        assert!((s.G() - 81e9).abs() < 1e-3);
        assert!((s.area() - 2e-3).abs() < 1e-15);
        assert!((s.iy() - 4e-6).abs() < 1e-15);
        assert!((s.iz() - 3e-6).abs() < 1e-15);
        assert!((s.j() - 5e-6).abs() < 1e-15);
    }

    #[test]
    fn set_member_section_rejects_nonexistent() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        let err = m
            .set_member_section(MemberId(99), 200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap_err();
        assert!(matches!(err, EditError::MemberNotFound(MemberId(99))));
    }

    #[test]
    fn set_member_section_rejects_zero() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let err = m
            .set_member_section(mid, 0.0, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap_err();
        assert!(matches!(err, EditError::InvalidSection(_)));
    }

    #[test]
    fn set_member_section_rejects_negative() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let err = m
            .set_member_section(mid, 200e9, 80e9, -1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap_err();
        assert!(matches!(err, EditError::InvalidSection(_)));
    }

    #[test]
    fn set_member_section_rejects_nan() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let err = m
            .set_member_section(mid, f64::NAN, 80e9, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap_err();
        assert!(matches!(err, EditError::InvalidSection(_)));
    }

    #[test]
    fn set_member_section_rejects_infinity() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let err = m
            .set_member_section(mid, 200e9, f64::INFINITY, 1e-3, 2e-6, 1e-6, 3e-6)
            .unwrap_err();
        assert!(matches!(err, EditError::InvalidSection(_)));
    }

    #[test]
    fn set_member_section_atomic_on_failure() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let original = m.member_section(mid).unwrap().E();
        let _ = m.set_member_section(mid, -1.0, 80e9, 1e-3, 2e-6, 1e-6, 3e-6);
        assert!((m.member_section(mid).unwrap().E() - original).abs() < 1e-15);
    }

    #[test]
    fn set_member_section_does_not_affect_others() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(6.0, 0.0, 0.0).unwrap();
        let m1 = m.add_member(a, b).unwrap();
        let m2 = m.add_member(b, c).unwrap();
        m.set_member_section(m1, 210e9, 81e9, 2e-3, 4e-6, 3e-6, 5e-6)
            .unwrap();
        let s2 = m.member_section(m2).unwrap();
        assert!((s2.E() - 200e9).abs() < 1e-3);
    }

    #[test]
    fn member_section_query_none_for_nonexistent() {
        let m = EditModel::new();
        assert!(m.member_section(MemberId(99)).is_none());
    }

    #[test]
    fn set_member_ref_vec_success() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.set_member_ref_vec(mid, [0.0, 1.0, 0.0]).unwrap();
        assert_eq!(m.member_ref_vec(mid).unwrap(), [0.0, 1.0, 0.0]);
    }

    #[test]
    fn set_member_ref_vec_rejects_nonexistent() {
        let mut m = EditModel::new();
        let err = m
            .set_member_ref_vec(MemberId(99), [0.0, 0.0, 1.0])
            .unwrap_err();
        assert!(matches!(err, EditError::MemberNotFound(MemberId(99))));
    }

    #[test]
    fn set_member_ref_vec_rejects_zero() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let err = m.set_member_ref_vec(mid, [0.0, 0.0, 0.0]).unwrap_err();
        assert!(matches!(err, EditError::InvalidRefVec(_)));
    }

    #[test]
    fn set_member_ref_vec_rejects_nan() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let err = m.set_member_ref_vec(mid, [f64::NAN, 0.0, 1.0]).unwrap_err();
        assert!(matches!(err, EditError::InvalidRefVec(_)));
    }

    #[test]
    fn set_member_ref_vec_rejects_parallel() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let err = m.set_member_ref_vec(mid, [1.0, 0.0, 0.0]).unwrap_err();
        assert!(matches!(err, EditError::InvalidRefVec(_)));
    }

    #[test]
    fn set_member_ref_vec_rejects_near_parallel() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let err = m.set_member_ref_vec(mid, [1.0, 1e-10, 0.0]).unwrap_err();
        assert!(matches!(err, EditError::InvalidRefVec(_)));
    }

    #[test]
    fn set_member_ref_vec_atomic_on_failure() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let original = m.member_ref_vec(mid).unwrap();
        let _ = m.set_member_ref_vec(mid, [1.0, 0.0, 0.0]);
        assert_eq!(m.member_ref_vec(mid).unwrap(), original);
    }

    #[test]
    fn member_ref_vec_query_none_for_nonexistent() {
        let m = EditModel::new();
        assert!(m.member_ref_vec(MemberId(99)).is_none());
    }

    #[test]
    fn section_edit_preserves_connectivity() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.set_member_section(mid, 210e9, 81e9, 2e-3, 4e-6, 3e-6, 5e-6)
            .unwrap();
        let member = m.member(mid).unwrap();
        assert_eq!(member.node_i, a);
        assert_eq!(member.node_j, b);
    }

    #[test]
    fn section_edit_preserves_supports_and_loads() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        m.set_member_section(mid, 210e9, 81e9, 2e-3, 4e-6, 3e-6, 5e-6)
            .unwrap();
        assert!(m.has_support(a));
        assert!(m.has_nodal_load(b));
    }

    #[test]
    fn to_frame_model_uses_edited_section() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.set_member_section(mid, 210e9, 81e9, 2e-3, 4e-6, 3e-6, 5e-6)
            .unwrap();
        let fm = m.to_frame_model().unwrap();
        let sec = fm.member(0).unwrap().section();
        assert!((sec.E() - 210e9).abs() < 1e-3);
        assert!((sec.area() - 2e-3).abs() < 1e-15);
    }

    #[test]
    fn to_frame_model_uses_edited_ref_vec() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.set_member_ref_vec(mid, [0.0, 1.0, 0.0]).unwrap();
        let fm = m.to_frame_model().unwrap();
        let rv = fm.member(0).unwrap().ref_vec();
        assert!((rv[1] - 1.0).abs() < 1e-15);
    }

    #[test]
    fn default_section_is_steel() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let s = m.member_section(mid).unwrap();
        assert!((s.E() - 200e9).abs() < 1e-3);
        assert!((s.G() - 80e9).abs() < 1e-3);
        assert!((s.area() - 1e-3).abs() < 1e-15);
        assert!((s.iy() - 2e-6).abs() < 1e-15);
        assert!((s.iz() - 1e-6).abs() < 1e-15);
        assert!((s.j() - 3e-6).abs() < 1e-15);
    }

    // ── Cascade delete ────────────────────────────────────────────────

    #[test]
    fn cascade_delete_removes_attached_members() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let m1 = m.add_member(a, b).unwrap();
        let m2 = m.add_member(a, c).unwrap();
        let m3 = m.add_member(b, c).unwrap();

        let removed = m.delete_node_cascade(a).unwrap();
        assert_eq!(removed.len(), 2);
        assert!(removed.contains(&m1));
        assert!(removed.contains(&m2));
        assert!(m.member(m3).is_some(), "unrelated member must survive");
        assert_eq!(m.n_nodes(), 2);
        assert_eq!(m.n_members(), 1);
        // The surviving member still references existing nodes.
        let surv = m.member(m3).unwrap();
        assert!(m.node(surv.node_i).is_some());
        assert!(m.node(surv.node_j).is_some());
    }

    #[test]
    fn cascade_delete_removes_member_loads_and_node_support_load() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.set_member_uniform_load(mid, MemberUniformLoad3D::new(0.0, -1.0, 0.0))
            .unwrap();
        m.add_member_point_load(mid, MemberPointLoad3D::new(0.5, 0.0, -1.0, 0.0))
            .unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();

        m.delete_node_cascade(b).unwrap();
        assert_eq!(m.n_nodes(), 1);
        assert_eq!(m.n_members(), 0);
        assert!(m.member_uniform_loads().is_empty());
        assert!(m.member_point_loads().is_empty());
        assert!(!m.has_support(b));
        assert!(!m.has_nodal_load(b));
    }

    #[test]
    fn cascade_delete_not_found() {
        let mut m = EditModel::new();
        assert_eq!(
            m.delete_node_cascade(NodeId(99)),
            Err(EditError::NodeNotFound(NodeId(99)))
        );
    }

    #[test]
    fn cascade_delete_keeps_ids_stable() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let d = m.add_node(0.0, 0.0, 3.0).unwrap();
        m.add_member(a, b).unwrap();
        let keep = m.add_member(c, d).unwrap();

        m.delete_node_cascade(a).unwrap();
        // Remaining nodes keep their IDs and the surviving member its ID.
        let ids: Vec<NodeId> = m.nodes().iter().map(|n| n.id).collect();
        assert_eq!(ids, vec![b, c, d]);
        assert!(m.member(keep).is_some());
        // Rebuild a frame model to prove the surviving structure is consistent.
        assert!(m.to_frame_model().is_ok());
    }

    // ── Connectivity edit ─────────────────────────────────────────────

    #[test]
    fn set_member_nodes_success() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.set_member_nodes(mid, b, c).unwrap();
        let mm = m.member(mid).unwrap();
        assert_eq!(mm.node_i, b);
        assert_eq!(mm.node_j, c);
    }

    #[test]
    fn set_member_nodes_noop_is_ok() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        let rev = m.revision();
        m.set_member_nodes(mid, a, b).unwrap();
        assert_eq!(m.revision(), rev);
    }

    #[test]
    fn set_member_nodes_rejects_bad_inputs() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(6.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        m.add_member(b, c).unwrap();

        assert_eq!(
            m.set_member_nodes(mid, a, a),
            Err(EditError::SelfConnection)
        );
        assert_eq!(
            m.set_member_nodes(mid, a, NodeId(99)),
            Err(EditError::NodeNotFound(NodeId(99)))
        );
        // Re-wiring a—b onto b—c duplicates the existing b—c member.
        assert_eq!(
            m.set_member_nodes(mid, b, c),
            Err(EditError::DuplicateMember)
        );
        // Unchanged after every rejected attempt.
        assert_eq!(m.member(mid).unwrap().node_i, a);
        assert_eq!(m.member(mid).unwrap().node_j, b);
    }

    #[test]
    fn set_member_nodes_rejects_zero_length() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let d = m.add_node(0.0, 3.0, 0.0).unwrap(); // coincident with c
        let mid = m.add_member(a, b).unwrap();
        assert_eq!(
            m.set_member_nodes(mid, c, d),
            Err(EditError::ZeroLengthMember)
        );
    }

    // ── Load cases (MIDAS-style multi-case workflows) ─────────────────

    #[test]
    fn new_model_has_one_default_case() {
        let m = EditModel::new();
        assert_eq!(m.n_load_cases(), 1);
        let case = &m.load_cases()[0];
        assert_eq!(case.id, LoadCaseId(0));
        assert_eq!(case.name, DEFAULT_CASE_NAME);
        assert!(!case.self_weight);
        assert_eq!(m.active_case(), LoadCaseId(0));
        assert_eq!(m.next_load_case_id(), 1);
        assert_eq!(m.n_combinations(), 0);
    }

    #[test]
    fn add_load_case_becomes_active() {
        let mut m = EditModel::new();
        let ll = m.add_load_case("LL").unwrap();
        assert_eq!(m.active_case(), ll);
        assert_eq!(m.n_load_cases(), 2);
        assert!(m.load_case(ll).is_some());
        assert_eq!(m.load_case(ll).unwrap().name, "LL");
        assert_eq!(m.next_load_case_id(), 2);
    }

    #[test]
    fn add_load_case_rejects_empty_name() {
        let mut m = EditModel::new();
        assert!(m.add_load_case("   ").is_err());
        assert_eq!(m.n_load_cases(), 1);
    }

    #[test]
    fn loads_are_scoped_to_their_case() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        assert_eq!(m.n_nodal_loads(), 1);

        // A new case starts empty — the DL load is not visible in LL.
        let ll = m.add_load_case("LL").unwrap();
        assert_eq!(m.n_nodal_loads(), 0);
        assert!(!m.has_nodal_load(b));
        assert!(m.nodal_load(b).is_none());
        assert!(m.nodal_loads().is_empty());

        // The load is still there in its own case.
        assert_eq!(m.nodal_loads_in(LoadCaseId(0)).len(), 1);
        assert_eq!(m.nodal_loads_all().len(), 1);

        // Two loads of the same node in different cases are independent.
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, -5e3, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        assert_eq!(m.nodal_loads_all().len(), 2);
        assert_eq!(m.nodal_loads_in(ll).len(), 1);

        // Switching back restores the DL view.
        m.set_active_case(LoadCaseId(0)).unwrap();
        assert_eq!(m.nodal_load(b).unwrap().fx, 1e3);
    }

    #[test]
    fn set_active_case_rejects_unknown_case() {
        let mut m = EditModel::new();
        assert!(m.set_active_case(LoadCaseId(42)).is_err());
        assert_eq!(m.active_case(), LoadCaseId(0));
    }

    #[test]
    fn delete_load_case_removes_only_its_loads() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -1e3, 0.0))
            .unwrap();
        m.add_member_point_load(mem, MemberPointLoad3D::new(0.5, 0.0, -2e3, 0.0))
            .unwrap();

        m.delete_load_case(ll).unwrap();
        assert_eq!(m.n_load_cases(), 1);
        // Deleting the active case selects the first remaining case.
        assert_eq!(m.active_case(), LoadCaseId(0));
        // The surviving case's load is untouched.
        assert_eq!(m.n_nodal_loads(), 1);
        m.set_active_case(LoadCaseId(0)).unwrap();
        assert_eq!(m.nodal_load(b).unwrap().fx, 1e3);
        assert_eq!(m.nodal_loads_all().len(), 1);
        assert!(m.member_uniform_loads_all().is_empty());
        assert!(m.member_point_loads_all().is_empty());
    }

    #[test]
    fn cannot_delete_the_last_load_case() {
        let mut m = EditModel::new();
        assert_eq!(
            m.delete_load_case(LoadCaseId(0)),
            Err(EditError::LastLoadCase)
        );
        assert_eq!(m.n_load_cases(), 1);
    }

    #[test]
    fn delete_unknown_load_case_errors() {
        let mut m = EditModel::new();
        assert!(matches!(
            m.delete_load_case(LoadCaseId(9)),
            Err(EditError::LoadCaseNotFound(_))
        ));
    }

    #[test]
    fn rename_load_case_updates_name() {
        let mut m = EditModel::new();
        m.rename_load_case(LoadCaseId(0), "Dead").unwrap();
        assert_eq!(m.load_case(LoadCaseId(0)).unwrap().name, "Dead");
        m.rename_load_case(LoadCaseId(0), "  Padded  ").unwrap();
        assert_eq!(m.load_case(LoadCaseId(0)).unwrap().name, "Padded");
        assert!(m.rename_load_case(LoadCaseId(0), "").is_err());
        assert!(m.rename_load_case(LoadCaseId(7), "Nope").is_err());
    }

    #[test]
    fn self_weight_flag_toggles() {
        let mut m = EditModel::new();
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();
        assert!(m.load_case(LoadCaseId(0)).unwrap().self_weight);
        // Idempotent — no revision bump on a no-op.
        let rev = m.revision();
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();
        assert_eq!(m.revision(), rev);
        assert!(m.set_case_self_weight(LoadCaseId(5), true).is_err());
    }

    #[test]
    fn duplicate_load_case_copies_all_loads() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(2e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -1e3, 0.0))
            .unwrap();
        m.add_member_point_load(mem, MemberPointLoad3D::new(0.5, 0.0, -3e3, 0.0))
            .unwrap();
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();

        let new = m.duplicate_load_case(LoadCaseId(0), "LL").unwrap();
        assert_eq!(m.n_load_cases(), 2);
        assert_eq!(m.active_case(), new);
        assert_eq!(m.load_case(new).unwrap().name, "LL");
        assert!(m.load_case(new).unwrap().self_weight);

        m.set_active_case(new).unwrap();
        assert_eq!(m.nodal_load(b).unwrap().fx, 2e3);
        assert_eq!(m.member_uniform_load(mem).unwrap().qy, -1e3);
        let pts = m.member_point_loads_for(mem);
        assert_eq!(pts.len(), 1);
        assert_eq!(pts[0].fy, -3e3);

        m.set_active_case(LoadCaseId(0)).unwrap();
        assert_eq!(m.nodal_load(b).unwrap().fx, 2e3);
        assert_eq!(m.member_uniform_load(mem).unwrap().qy, -1e3);
    }

    #[test]
    fn duplicate_load_case_rejects_empty_name() {
        let mut m = EditModel::new();
        assert!(m.duplicate_load_case(LoadCaseId(0), "").is_err());
        assert!(m.duplicate_load_case(LoadCaseId(0), "  ").is_err());
    }

    #[test]
    fn duplicate_load_case_rejects_unknown_source() {
        let mut m = EditModel::new();
        assert!(m.duplicate_load_case(LoadCaseId(9), "LL").is_err());
    }

    #[test]
    fn member_density_setters_and_self_weight() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        // Default is structural steel.
        assert_eq!(m.member_density(mem), Some(DEFAULT_DENSITY));
        // Weight of a 4 m steel member with A = 1e-3 m².
        let expected = DEFAULT_DENSITY * GRAVITY * m.member(mem).unwrap().section.area() * 4.0;
        assert!((m.member_self_weight(mem).unwrap() - expected).abs() < 1e-9);

        m.set_member_density(mem, 2700.0).unwrap();
        assert_eq!(m.member_density(mem), Some(2700.0));
        assert!(m.set_member_density(mem, 0.0).is_err());
        assert!(m.set_member_density(mem, f64::NAN).is_err());
        assert!(m.set_member_density(MemberId(42), 2700.0).is_err());
    }

    #[test]
    fn to_frame_model_carries_solids_and_converts_body_loads() {
        let mut m = EditModel::new();
        let material = m.add_material("Steel", 200e9, 80e9, 7850.0).unwrap();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(0.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 0.0, 1.0).unwrap();
        let solid = m.add_solid_tet4([n0, n1, n2, n3], Some(material)).unwrap();
        // 6000 N down (−Y): the schema stores the total force, the analysis
        // wants N/m³, so the unit tetrahedron (V = 1/6 m³) carries 36000 N/m³.
        m.set_solid_load(solid, [0.0, -2.0, 0.0], 6000.0).unwrap();

        let frame = m.to_frame_model().unwrap();
        assert_eq!(frame.n_solids(), 1);
        let load = &frame.solid_loads()[0];
        assert_eq!(load.element, 0);
        assert_eq!(load.direction, [0.0, -1.0, 0.0], "direction normalised");
        assert!(
            (load.magnitude - 36_000.0).abs() < 1e-9,
            "total force / volume, got {}",
            load.magnitude
        );
    }

    #[test]
    fn solid_node_and_material_cascades_are_explicit() {
        let mut m = EditModel::new();
        let material = m.add_material("Steel", 200e9, 80e9, 7850.0).unwrap();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(0.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 0.0, 1.0).unwrap();
        let solid = m.add_solid_tet4([n0, n1, n2, n3], Some(material)).unwrap();
        m.set_solid_load(solid, [0.0, -1.0, 0.0], 10.0).unwrap();

        // A direct node delete refuses while a solid uses it.
        assert!(matches!(
            m.delete_node(n0),
            Err(EditError::NodeInUseBySolids(found)) if found == vec![solid]
        ));
        // A direct material delete refuses while a solid uses it.
        assert!(matches!(
            m.delete_material(material),
            Err(EditError::MaterialInUseBySolids { material: found, solids })
                if found == material && solids == vec![solid]
        ));

        // The cascade removes the solid and its body load in one step.
        let revision = m.revision();
        let (_, _, solids) = m.delete_node_cascade_with_solids(n0).unwrap();
        assert_eq!(solids, vec![solid]);
        assert_eq!(m.n_solids(), 0);
        assert_eq!(m.solid_load(solid), None);
        assert_eq!(m.revision(), revision + 1, "one bump for the whole cascade");
        // With no solid left, the material can go.
        assert!(m.delete_material(material).is_ok());
    }

    #[test]
    fn to_frame_model_refuses_a_solid_without_material() {
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(0.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 0.0, 1.0).unwrap();
        let solid = m.add_solid_tet4([n0, n1, n2, n3], None).unwrap();
        assert!(matches!(
            m.to_frame_model(),
            Err(EditError::SolidMaterialMissing(found)) if found == solid
        ));
    }

    #[test]
    fn to_frame_model_for_case_includes_only_that_case() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(1e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, -5e3, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        // Solve each case through the to_frame_model boundary: the DL
        // FrameModel must carry the DL load only, LL the LL load only.
        let fm_dl = m.to_frame_model_for_case(LoadCaseId(0)).unwrap();
        let fm_ll = m.to_frame_model_for_case(ll).unwrap();
        // A fixed-free model under a single load: the tip displacement must
        // differ between cases (different loads -> different response).
        let res_dl = fm_dl.solve().unwrap();
        let res_ll = fm_ll.solve().unwrap();
        assert_ne!(res_dl.displacements, res_ll.displacements);

        // An unknown case is rejected.
        assert!(m.to_frame_model_for_case(LoadCaseId(99)).is_err());
    }

    #[test]
    fn self_weight_matches_equivalent_uniform_load() {
        // Cantilever along +X, area 1e-3, steel 7850 kg/m³.
        let mut sw = EditModel::new();
        let a = sw.add_node(0.0, 0.0, 0.0).unwrap();
        let b = sw.add_node(2.0, 0.0, 0.0).unwrap();
        let mem = sw.add_member(a, b).unwrap();
        sw.set_support(a, SupportSpec::fixed()).unwrap();
        sw.set_case_self_weight(LoadCaseId(0), true).unwrap();

        // Self weight of the member: ρ·g·A·L (N) pointing −Y.
        let weight = DEFAULT_DENSITY * GRAVITY * sw.member(mem).unwrap().section.area() * 2.0;
        let sw_res = sw.to_frame_model().unwrap().solve().unwrap();
        let fy_reaction = sw_res.reactions[1];
        assert!(
            (fy_reaction - weight).abs() / weight < 1e-12,
            "vertical reaction {fy_reaction} should equal the weight {weight}"
        );

        // The same deflected shape results from the equivalent explicit
        // load: a uniform −Y line load of w = ρ·g·A (N/m).
        let w = DEFAULT_DENSITY * GRAVITY * sw.member(mem).unwrap().section.area();
        let mut manual = sw.clone();
        manual.set_case_self_weight(LoadCaseId(0), false).unwrap();
        manual
            .set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, 0.0, w))
            .unwrap();
        let manual_res = manual.to_frame_model().unwrap().solve().unwrap();
        for (x, y) in sw_res
            .displacements
            .iter()
            .zip(manual_res.displacements.iter())
        {
            assert!((x - y).abs() < 1e-12 * (1.0 + x.abs()), "disp {x} vs {y}");
        }

        // Analytic tip deflection: δ = w·L⁴ / (8·E·I) — the load resolves
        // onto the strong axis (local y = global Z, local z = −Y) so the
        // governing inertia is `iy`.
        let iy = sw.member(mem).unwrap().section.iy();
        let e = sw.member(mem).unwrap().section.E();
        let analytic = w * (2.0_f64).powi(4) / (8.0 * e * iy);
        // Node B (index 1) is the free tip; its global-Y displacement sits
        // at DOF index 6·1 + 1.
        let tip_uy = sw_res.displacements[7];
        assert!(
            (tip_uy.abs() - analytic).abs() / analytic < 1e-9,
            "tip deflection {tip_uy} vs analytic {analytic}"
        );
        // Gravity points down.
        assert!(tip_uy < 0.0, "self weight must push the tip down");
    }

    #[test]
    fn self_weight_of_inclined_member_balances() {
        // A 45° rafter: self weight is still global −Y, so the vertical
        // components of the two support reactions must add up to the weight.
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 3.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();

        let weight = m.member_self_weight(mem).unwrap();
        let res = m.to_frame_model().unwrap().solve().unwrap();
        let ry = res.reactions[1] + res.reactions[6 + 1];
        assert!(
            (ry - weight).abs() / weight < 1e-12,
            "ΣRy {ry} should equal weight {weight}"
        );
    }

    /// A member with `rho == 0` is excluded from self weight **and reported**,
    /// with the same wording and channel a zero-density shell uses.
    #[test]
    fn zero_density_member_is_reported_not_silent() {
        let mut m = EditModel::new();

        // A member linked to a material that declares rho = 0.  Create it
        // first so the default steel material exists, then hand it the
        // massless one.
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let member = m.add_member(a, b).unwrap();
        let massless = m.add_material("Massless", 200e9, 80e9, 0.0).unwrap();
        m.assign_material(member, massless).unwrap();
        assert_eq!(m.member_density(member), Some(0.0));
        assert_eq!(
            m.member_self_weight(member),
            Some(0.0),
            "the contribution is still exactly zero"
        );
        m.set_support(a, SupportSpec::fixed()).unwrap();

        // A shell on the same material, standing beside it, for the wording.
        let s0 = m.add_node(10.0, 0.0, 0.0).unwrap();
        let s1 = m.add_node(12.0, 0.0, 0.0).unwrap();
        let s2 = m.add_node(12.0, 2.0, 0.0).unwrap();
        let s3 = m.add_node(10.0, 2.0, 0.0).unwrap();
        m.add_shell([s0, s1, s2, s3], Some(massless), 0.2).unwrap();
        for node in [s0, s1, s2, s3] {
            m.set_support(node, SupportSpec::fixed()).unwrap();
        }
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();

        let warnings = m.self_weight_warnings(LoadCaseId(0));
        assert_eq!(
            warnings,
            [
                "Self weight: member M0 skipped \u{2014} its material has no density \
                 (rho = 0 or missing)."
                    .to_string(),
                "Self weight: shell SH0 skipped \u{2014} its material has no density \
                 (rho = 0 or missing)."
                    .to_string(),
            ],
            "one exclusion per element, member first, same channel and style"
        );

        // The Analysis panel reads `ModelSummary::warnings`; the member must
        // reach that list, not just the model-local helper.
        let summary = crate::app_state::ModelSummary::from_model(&m);
        assert!(
            summary
                .warnings
                .iter()
                .any(|warning| warning.contains("member M0") && warning.contains("no density")),
            "ModelSummary must surface the excluded member: {:?}",
            summary.warnings
        );

        // Excluded means excluded: this model carries no load at all.
        let r = m.to_frame_model().unwrap().solve().unwrap();
        assert!(
            r.reactions.iter().all(|v| *v == 0.0),
            "reactions must stay exactly zero: {:?}",
            r.reactions
        );
        assert!(
            r.displacements.iter().all(|v| *v == 0.0),
            "displacements must stay exactly zero"
        );
    }

    /// The reporting change must not move a single bit: a zero-density member
    /// contributes no load, so the self-weight solve is identical to one where
    /// only the positive-density member's load is replayed explicitly.
    #[test]
    fn zero_density_numbers_unchanged() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(2.0, 0.0, 0.0).unwrap();
        let c = m.add_node(4.0, 0.0, 0.0).unwrap();
        let steel_member = m.add_member(a, b).unwrap();
        let zero_member = m.add_member(b, c).unwrap();
        let massless = m.add_material("Massless", 200e9, 80e9, 0.0).unwrap();
        m.assign_material(zero_member, massless).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();
        assert_eq!(m.member(steel_member).unwrap().density, DEFAULT_DENSITY);
        assert_eq!(m.member_self_weight(zero_member), Some(0.0));

        let with_self_weight = m.to_frame_model().unwrap().solve().unwrap();

        // Replay the steel member's self weight as an explicit uniform load,
        // resolved through the same `local_axes` the self-weight path uses, on
        // a copy with self weight switched off.  Everything about the model is
        // otherwise identical, including the massless member's stiffness.
        let mut manual = m.clone();
        manual.set_case_self_weight(LoadCaseId(0), false).unwrap();
        let (qx, qy, qz) = {
            let frame = manual.to_frame_model().unwrap();
            let element = frame.member(0).unwrap();
            let pi = frame.node(element.node_i()).unwrap();
            let pj = frame.node(element.node_j()).unwrap();
            let (x_hat, y_hat, z_hat) = element
                .local_axes((pi.x(), pi.y(), pi.z()), (pj.x(), pj.y(), pj.z()))
                .unwrap();
            let steel = manual.member(steel_member).unwrap();
            let w = steel.density * GRAVITY * steel.section.area();
            let q = [0.0, -w, 0.0];
            (
                q[0] * x_hat[0] + q[1] * x_hat[1] + q[2] * x_hat[2],
                q[0] * y_hat[0] + q[1] * y_hat[1] + q[2] * y_hat[2],
                q[0] * z_hat[0] + q[1] * z_hat[1] + q[2] * z_hat[2],
            )
        };
        manual
            .set_member_uniform_load(steel_member, MemberUniformLoad3D::new(qx, qy, qz))
            .unwrap();
        let replayed = manual.to_frame_model().unwrap().solve().unwrap();

        let words = |values: &[f64]| values.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
        assert_eq!(
            words(&with_self_weight.displacements),
            words(&replayed.displacements),
            "displacements must be bit-identical"
        );
        assert_eq!(
            words(&with_self_weight.reactions),
            words(&replayed.reactions),
            "reactions must be bit-identical"
        );
        let end_forces = |r: &structural_analysis::FrameAnalysisResult3D| {
            words(
                &r.member_end_forces
                    .iter()
                    .flatten()
                    .copied()
                    .collect::<Vec<_>>(),
            )
        };
        assert_eq!(
            end_forces(&with_self_weight),
            end_forces(&replayed),
            "member end forces must be bit-identical"
        );

        // And the model really carries the steel member's weight.
        let total = with_self_weight.reactions[1] + with_self_weight.reactions[6 + 1];
        assert!(
            total > 0.0,
            "the positive-density member is loaded: total {total}, reactions {:?}",
            with_self_weight.reactions
        );
    }

    #[test]
    fn combinations_crud_and_validation() {
        let mut m = EditModel::new();
        let ll = m.add_load_case("LL").unwrap();
        let combo = m.add_load_combination("1.35DL+1.4LL").unwrap();

        // Unknown cases and non-finite factors are rejected.
        assert!(
            m.set_combination_terms(
                combo,
                vec![ComboTerm {
                    case: LoadCaseId(99),
                    factor: 1.0
                }]
            )
            .is_err()
        );
        assert!(
            m.set_combination_terms(
                combo,
                vec![ComboTerm {
                    case: LoadCaseId(0),
                    factor: f64::NAN
                }]
            )
            .is_err()
        );

        // Duplicate cases merge into a single summed factor.
        m.set_combination_terms(
            combo,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 1.35,
                },
                ComboTerm {
                    case: ll,
                    factor: 1.4,
                },
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 0.0,
                },
            ],
        )
        .unwrap();
        let terms = &m.combination(combo).unwrap().terms;
        assert_eq!(terms.len(), 2, "duplicate cases should merge");
        assert_eq!(
            m.combination_cases(combo),
            vec![LoadCaseId(0), ll],
            "reference list follows the merged terms"
        );
        assert!(m.dangling_combination_cases(combo).is_empty());

        // Rename and delete.
        m.rename_load_combination(combo, "Combo1").unwrap();
        assert_eq!(m.combination(combo).unwrap().name, "Combo1");
        m.delete_load_combination(combo).unwrap();
        assert_eq!(m.n_combinations(), 0);
        assert!(m.delete_load_combination(combo).is_err());
    }

    #[test]
    fn dangling_combination_cases_are_reported() {
        let mut m = EditModel::new();
        let combo = m.add_load_combination("1.4LL").unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![ComboTerm {
                case: ll,
                factor: 1.4,
            }],
        )
        .unwrap();
        m.delete_load_case(ll).unwrap();
        // The combination keeps its term (visible in the editor), but the
        // model reports the missing reference so the solve can fail loudly.
        assert_eq!(m.dangling_combination_cases(combo), vec![ll]);
    }

    #[test]
    fn fingerprint_changes_with_case_data() {
        let mut m = EditModel::new();
        let base = m.fingerprint();
        m.add_load_case("LL").unwrap();
        let with_case = m.fingerprint();
        assert_ne!(base, with_case);

        let combo = m.add_load_combination("1.4LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![ComboTerm {
                case: m.active_case(),
                factor: 1.4,
            }],
        )
        .unwrap();
        assert_ne!(with_case, m.fingerprint());

        m.set_member_density(MemberId(99), 100.0).ok();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_member_density(mem, 2700.0).unwrap();
        assert_ne!(m.fingerprint(), with_case);
    }
    // ── Member id stability after edits ───────────────────────────────

    #[test]
    fn member_indices_track_after_delete() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let m1 = m.add_member(a, b).unwrap();
        let m2 = m.add_member(b, c).unwrap();
        m.delete_member(m1).unwrap();
        // m2 is now at index 0 but keeps its stable ID.
        assert_eq!(m.member_index(m2), Some(0));
        assert_eq!(m.member_index(m1), None);
    }
    // ── Member end releases (pins) ─────────────────────────────────────

    #[test]
    fn new_members_are_rigid() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        assert_eq!(m.member_releases(mem), Some([false; 12]));
        assert_eq!(EditModel::release_label([false; 12]), None);
    }

    #[test]
    fn set_member_releases_validates_and_labels() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();

        let rz_i = [
            false, false, false, false, false, true, false, false, false, false, false, false,
        ];
        m.set_member_releases(mem, rz_i).unwrap();
        assert_eq!(m.member_releases(mem), Some(rz_i));
        assert_eq!(EditModel::release_label(rz_i), Some("Released i"));

        let all_rot = [
            false, false, false, true, true, true, false, false, false, true, true, true,
        ];
        m.set_member_releases(mem, all_rot).unwrap();
        assert_eq!(
            EditModel::release_label(m.member_releases(mem).unwrap()),
            Some("Released i+j")
        );

        // Unknown member.
        assert!(matches!(
            m.set_member_releases(MemberId(42), [true; 12]),
            Err(EditError::MemberNotFound(_))
        ));
        // No-op writes leave the revision alone.
        let rev = m.revision();
        m.set_member_releases(mem, all_rot).unwrap();
        assert_eq!(m.revision(), rev);
    }

    #[test]
    fn set_member_release_toggles_one_axis() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();

        m.set_member_release(mem, false, 5, true).unwrap();
        assert_eq!(
            m.member_releases(mem),
            Some([
                false, false, false, false, false, true, false, false, false, false, false, false
            ])
        );
        m.set_member_release(mem, true, 3, true).unwrap();
        assert_eq!(
            m.member_releases(mem),
            Some([
                false, false, false, false, false, true, false, false, false, true, false, false
            ])
        );

        // Out-of-range axis.
        assert!(m.set_member_release(mem, false, 6, true).is_err());
        assert_eq!(
            m.member_releases(mem),
            Some([
                false, false, false, false, false, true, false, false, false, true, false, false
            ])
        );
    }

    #[test]
    fn to_frame_model_carries_releases_into_the_solver() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_member_releases(
            MemberId(0),
            [
                false, false, false, false, false, false, false, false, false, false, false, true,
            ],
        )
        .unwrap();

        let fm = m.to_frame_model().unwrap();
        let releases = fm.member_releases(0).unwrap();
        assert!(releases.end_rz, "the release must reach FrameModel3D");
        assert!(!releases.start_rz);
        assert_eq!(fm.member_releases(1), None);
    }

    #[test]
    fn releases_change_the_fingerprint() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        let before = m.fingerprint();
        m.set_member_release(MemberId(0), true, 1, true).unwrap();
        assert_ne!(m.fingerprint(), before);
    }

    #[test]
    fn simply_supported_beam_via_release_matches_closed_form() {
        // End-to-end through EditModel → FrameModel3D: a beam whose far end
        // is pinned by the member release and rotationally restrained by a
        // sibling member reproduces the classic simply-supported rotation
        // qL³/(24 E I) at the free support.
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(0.0, 4.0, 0.0).unwrap();
        let c = m.add_node(6.0, 4.0, 0.0).unwrap();
        m.add_member(a, b).unwrap(); // column
        let beam = m.add_member(b, c).unwrap();
        // Pin the beam at the joint B (all three rotations released); the
        // sibling column restrains the joint's rotation, and C stays a
        // roller (translations only, rotations free through the rigid end).
        m.set_member_releases(
            beam,
            [
                false, false, false, true, true, true, false, false, false, false, false, false,
            ],
        )
        .unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        // Roller + twist restraint at C: releasing the beam's torsion at B
        // decouples the member from the joint twist, so C must carry it.
        m.set_support(
            c,
            SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), Some(0.0), None, None]),
        )
        .unwrap();
        m.set_member_uniform_load(beam, MemberUniformLoad3D::new(0.0, 0.0, 800.0))
            .unwrap();

        let res = m.to_frame_model().unwrap().solve().unwrap();
        let iy = m.member(beam).unwrap().section.iy();
        let e = m.member(beam).unwrap().section.E();
        let theta = 800.0 * 6.0_f64.powi(3) / (24.0 * e * iy);
        // Node C is the second node (index 2).
        let rz_c = res.displacements[2 * 6 + Dof3D::Rz.index()];
        assert!(
            (rz_c - theta).abs() / theta < 5e-4,
            "theta_C = {rz_c} vs {theta}"
        );
        // The pinned end carries no moment.
        let f = res.member_end_forces(1).unwrap();
        assert!(
            f[3].abs() < 1e-9 && f[4].abs() < 1e-9,
            "pin i: {:?}",
            &f[..5]
        );
    }

    #[test]
    fn connectors_add_validate_and_transfer() {
        use structural_analysis::SpringStiffness;
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();

        let id = m
            .add_spring(a, b, SpringStiffness::axial(1.0e6), [0.0, 0.0, 1.0])
            .unwrap();
        assert_eq!(id, ConnectorId(0));
        assert_eq!(m.springs().len(), 1);

        let gid = m.add_ground_spring(b, 0, 5.0e5).unwrap();
        assert_eq!(gid, ConnectorId(1));
        assert_eq!(m.ground_springs().len(), 1);

        // Bad input is rejected and changes nothing.
        let rev = m.revision();
        assert!(
            m.add_spring(a, a, SpringStiffness::axial(1.0), [0.0, 0.0, 1.0])
                .is_err()
        );
        assert!(
            m.add_spring(a, b, SpringStiffness::default(), [0.0, 0.0, 1.0])
                .is_err()
        );
        assert!(m.add_ground_spring(b, 7, 1.0).is_err());
        assert!(m.add_ground_spring(NodeId(99), 0, 1.0).is_err());
        assert_eq!(m.revision(), rev);

        // The springs transfer into the analysis model.
        let fm = m.to_frame_model().unwrap();
        assert_eq!(fm.n_springs(), 1);
        assert_eq!(fm.n_ground_springs(), 1);

        // Removal bumps the revision and drops the entry.
        let rev = m.revision();
        assert!(m.remove_spring(id));
        assert!(m.remove_ground_spring(gid));
        assert_ne!(m.revision(), rev);
        assert!(!m.remove_spring(id));
    }

    #[test]
    fn deleting_a_node_cascades_to_its_connectors() {
        use structural_analysis::SpringStiffness;
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0, 0.0).unwrap();
        m.add_spring(b, c, SpringStiffness::axial(1.0e6), [0.0, 0.0, 1.0])
            .unwrap();
        m.add_ground_spring(c, 0, 1.0e6).unwrap();
        m.delete_node_cascade(c).unwrap();
        assert!(m.springs().is_empty());
        assert!(m.ground_springs().is_empty());
        assert!(m.node(a).is_some() && m.node(b).is_some());
    }

    // ── Section / material identity + derived cache ───────────────────

    /// Three collinear nodes → two members, one section entry and one
    /// material entry, both assigned to member 0.
    fn table_fixture() -> (EditModel, MemberId, MemberId, SectionId, MaterialId) {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0, 0.0).unwrap();
        let m0 = m.add_member(a, b).unwrap();
        let m1 = m.add_member(b, c).unwrap();
        let section = m
            .add_section("Test S", 1.25e-3, 5.0e-6, 2.0e-6, 7.0e-6)
            .unwrap();
        let material = m.add_material("Test M", 69.0e9, 26.0e9, 2700.0).unwrap();
        m.assign_section(m0, section).unwrap();
        m.assign_material(m0, material).unwrap();
        (m, m0, m1, section, material)
    }

    /// Test 1: assigning table entries makes the scalars exactly the table
    /// values and records the ids.
    #[test]
    fn assigning_section_and_material_derives_member_scalars() {
        let (m, m0, _m1, section, material) = table_fixture();
        let member = m.member(m0).unwrap();
        assert_eq!(member.section_id, Some(section));
        assert_eq!(member.material_id, Some(material));

        let s = m.section(section).unwrap();
        let mat = m.material(material).unwrap();
        assert_eq!(member.section.area().to_bits(), s.area.to_bits());
        assert_eq!(member.section.iy().to_bits(), s.iy.to_bits());
        assert_eq!(member.section.iz().to_bits(), s.iz.to_bits());
        assert_eq!(member.section.j().to_bits(), s.j.to_bits());
        assert_eq!(member.section.E().to_bits(), mat.e.to_bits());
        assert_eq!(member.section.G().to_bits(), mat.g.to_bits());
        assert_eq!(member.density.to_bits(), mat.rho.to_bits());
        assert!(m.members_with_stale_properties().is_empty());
    }

    /// Test 2: editing a material refreshes all linked members in one model
    /// mutation; an unlinked member is untouched.
    #[test]
    fn material_edit_refreshes_linked_members_only() {
        let (mut m, m0, m1, section, material) = table_fixture();
        m.assign_material(m1, material).unwrap();
        // Make a genuinely unlinked third member.
        let d = m.add_node(3.0, 0.0, 0.0).unwrap();
        let e = m.add_node(4.0, 0.0, 0.0).unwrap();
        let m2 = m.add_member(d, e).unwrap();
        let unrelated_e = m.member(m2).unwrap().section.E();

        m.set_material_properties(material, 71.0e9, 27.0e9, 2800.0)
            .unwrap();
        for id in [m0, m1] {
            let member = m.member(id).unwrap();
            assert_eq!(member.section.E().to_bits(), 71.0e9f64.to_bits());
            assert_eq!(member.section.G().to_bits(), 27.0e9f64.to_bits());
            assert_eq!(member.density.to_bits(), 2800.0f64.to_bits());
        }
        assert_eq!(
            m.member(m2).unwrap().section.E().to_bits(),
            unrelated_e.to_bits()
        );
        assert_eq!(m.material(material).unwrap().rho, 2800.0);
        assert!(m.members_with_stale_properties().is_empty());
        // The section geometry is unaffected by a material edit.
        assert_eq!(
            m.member(m0).unwrap().section.area().to_bits(),
            m.section(section).unwrap().area.to_bits()
        );
    }

    /// Test 3: editing a section's A/I/J refreshes every linked member.
    #[test]
    fn section_edit_refreshes_linked_members_only() {
        let (mut m, m0, m1, section, _material) = table_fixture();
        m.assign_section(m1, section).unwrap();
        let d = m.add_node(3.0, 0.0, 0.0).unwrap();
        let e = m.add_node(4.0, 0.0, 0.0).unwrap();
        let m2 = m.add_member(d, e).unwrap();
        let unrelated_area = m.member(m2).unwrap().section.area();

        m.set_section_properties(section, 2.0e-3, 9.0e-6, 3.0e-6, 1.1e-5)
            .unwrap();
        for id in [m0, m1] {
            let member = m.member(id).unwrap();
            assert_eq!(member.section.area().to_bits(), 2.0e-3f64.to_bits());
            assert_eq!(member.section.iy().to_bits(), 9.0e-6f64.to_bits());
            assert_eq!(member.section.iz().to_bits(), 3.0e-6f64.to_bits());
            assert_eq!(member.section.j().to_bits(), 1.1e-5f64.to_bits());
        }
        assert_eq!(
            m.member(m2).unwrap().section.area().to_bits(),
            unrelated_area.to_bits()
        );
        assert!(m.members_with_stale_properties().is_empty());
        // The material values are unaffected by a section edit.
        let member = m.member(m0).unwrap();
        assert_eq!(
            member.section.E().to_bits(),
            m.material(member.material_id.unwrap()).unwrap().e.to_bits()
        );
    }

    /// Test 4: deleting a referenced entry is refused, with no mutation at
    /// all (the caller therefore has nothing to commit).
    #[test]
    fn deleting_referenced_section_or_material_is_refused() {
        let (mut m, m0, _m1, section, material) = table_fixture();
        let revision = m.revision();
        let section_err = m.delete_section(section).unwrap_err();
        assert!(
            matches!(section_err, EditError::SectionInUse { section: s, ref members } if s == section && members.as_slice() == [m0])
        );
        assert!(section_err.message().contains("still assigned"));
        let material_err = m.delete_material(material).unwrap_err();
        assert!(
            matches!(material_err, EditError::MaterialInUse { material: mat, ref members } if mat == material && members.as_slice() == [m0])
        );
        assert!(material_err.message().contains("still assigned"));
        assert_eq!(m.revision(), revision, "refused deletion must not mutate");
        assert!(m.section(section).is_some());
        assert!(m.material(material).is_some());

        // Once unreferenced, deletion is allowed.
        let other_section = m.add_section("Other", 1e-3, 1e-6, 1e-6, 1e-6).unwrap();
        let other_material = m.add_material("Other", 1e9, 1e9, 1.0).unwrap();
        m.assign_section(m0, other_section).unwrap();
        m.assign_material(m0, other_material).unwrap();
        m.delete_section(section).unwrap();
        m.delete_material(material).unwrap();
        assert!(m.section(section).is_none());
        assert!(m.material(material).is_none());
    }

    /// Test 7: a representative sequence (create → assign → edit table →
    /// add another member → edit again) never leaves `derived != stored`.
    #[test]
    fn representative_edit_sequence_keeps_derived_cache_current() {
        let (mut m, m0, m1, section, material) = table_fixture();
        m.assign_section(m1, section).unwrap();
        m.assign_material(m1, material).unwrap();
        assert!(m.members_with_stale_properties().is_empty());

        m.set_section_properties(section, 3.0e-3, 8.0e-6, 4.0e-6, 9.0e-6)
            .unwrap();
        assert!(m.members_with_stale_properties().is_empty());

        m.set_material_properties(material, 72.0e9, 28.0e9, 2750.0)
            .unwrap();
        assert!(m.members_with_stale_properties().is_empty());

        let d = m.add_node(3.0, 0.0, 0.0).unwrap();
        let e = m.add_node(4.0, 0.0, 0.0).unwrap();
        let m2 = m.add_member(d, e).unwrap();
        m.assign_section(m2, section).unwrap();
        m.assign_material(m2, material).unwrap();
        m.set_material_properties(material, 73.0e9, 29.0e9, 2760.0)
            .unwrap();
        m.set_section_properties(section, 3.5e-3, 8.5e-6, 4.5e-6, 9.5e-6)
            .unwrap();
        assert_eq!(m.members_with_stale_properties(), Vec::new());

        // Every linked member carries the final table values exactly.
        let s = m.section(section).unwrap().clone();
        let mat = m.material(material).unwrap().clone();
        for id in [m0, m1, m2] {
            let member = m.member(id).unwrap();
            assert_eq!(member.section_id, Some(s.id));
            assert_eq!(member.material_id, Some(mat.id));
            assert_eq!(member.section.area().to_bits(), s.area.to_bits());
            assert_eq!(member.section.iy().to_bits(), s.iy.to_bits());
            assert_eq!(member.section.iz().to_bits(), s.iz.to_bits());
            assert_eq!(member.section.j().to_bits(), s.j.to_bits());
            assert_eq!(member.section.E().to_bits(), mat.e.to_bits());
            assert_eq!(member.section.G().to_bits(), mat.g.to_bits());
            assert_eq!(member.density.to_bits(), mat.rho.to_bits());
        }
    }
}
