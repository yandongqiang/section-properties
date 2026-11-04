//! # structural-analysis
//!
//! 2D structural analysis: beam and frame finite element analysis,
//! solver selection, and mechanism diagnostics.
//!
//! ## Purpose
//!
//! Provides linear static analysis of 2D Euler–Bernoulli beam and frame
//! structures. Built on top of [`section-properties`](section_properties) for
//! cross-section properties, materials, and numerical infrastructure (sparse
//! matrix assembly, linear solvers).
//!
//! ## Current scope
//!
//! - **Elements**: 2D Euler–Bernoulli beam/frame element (3 DOF per node:
//!   `ux`, `uy`, `rz`) and 2D pin-jointed truss element (2 DOF per node:
//!   `ux`, `uy`)
//! - **Analysis**: linear static
//! - **Supports**: fixed, pinned, roller (x/y), inclined roller, spring,
//!   arbitrary DOF restraint
//! - **End releases**: hinge (rotation release) at either or both member
//!   ends — `EndRelease` for the 2-D beam and `EndReleases3D` (per-axis
//!   `rx`/`ry`/`rz` at each end) for the 3-D frame
//! - **Loads**: nodal forces, nodal moments, uniform distributed loads,
//!   trapezoidal distributed loads, member point loads, applied moments,
//!   uniform temperature changes with through-depth gradients, and member
//!   prestress (see [`FrameMemberLoad::Temperature`] and
//!   [`FrameMemberLoad::Prestress`])
//! - **Load cases & combinations**: named load cases with linear combination
//!   factors, plus per-component result envelopes over cases and linear
//!   combinations, with the governing source of every extremum (see
//!   [`envelope3d`])
//! - **Auto loads**: code-based lateral load generation — seismic equivalent
//!   lateral force (ASCE 7 / GB 50011) and static wind (see [`auto_load`])
//! - **Moving loads**: axle vehicles swept along straight member lanes, with
//!   influence lines and response envelopes (see [`moving_load`])
//! - **Results**: displacements, reactions, member end forces (local & global),
//!   section forces `N(x)`, `V(x)`, `M(x)`, force diagrams, multi-case envelopes
//! - **Diagnostics**: mechanism detection, rigid-body mode classification,
//!   ill-conditioning reporting, equilibrium verification (frame/beam/truss)
//! - **Solvers**: dense Gaussian, skyline LDLᵀ, sparse LU, CG, ICCG (via
//!   `section-properties`)
//!
//! - **2-D continuum**: plane stress / plane strain `Q4` (4-node isoparametric
//!   quadrilateral) and `T3` (constant-strain triangle) elements with two
//!   in-plane DOF per node. See [`plane`].
//! - **3-D continuum**: `Hex8` (8-node isoparametric hexahedron) and `Tet4`
//!   (constant-strain tetrahedron) elements with three translational DOF per
//!   node. See [`solid`].  Solid elements can also be added to
//!   [`FrameModel3D`], where they share the global system through a per-node
//!   DOF registry ([`DofMap`]): nodes used only by solids carry 3 DOFs, every
//!   other node keeps 6, and the all-6 numbering stays exactly `6·node + dof`.
//!   See [`dofmap`].
//! - **Cables**: tension-only 3-D axial members with an active-set iteration
//!   that slackens members in compression. See [`cable`].
//! - **Plates**: 4-node quadrilateral Mindlin–Reissner plate element with
//!   selective reduced integration (full 2×2 bending, 1-point shear) and three
//!   DOF per node (`w`, `φx`, `φy`). See [`plate`].
//! - **Shells**: general 4-node flat shell (plane-stress membrane + Mindlin
//!   bending) with six DOF per node and a local-frame transform, for modelling
//!   folded plates and 3-D shells. See [`shell`].
//! - **Modal analysis**: natural frequencies and mass-normalised mode shapes of
//!   3-D frames from a lumped mass matrix, via static condensation and a Jacobi
//!   eigensolver. See [`modal`] and [`FrameModel3D::modal`].
//! - **Linear buckling**: critical load factors and buckling mode shapes of 3-D
//!   frames from the consistent geometric stiffness of the reference static
//!   solution. See [`buckling`] and [`FrameModel3D::buckling`].
//! - **Response spectrum**: modal-superposition peak responses for a design
//!   spectrum and excitation direction, with SRSS / CQC / absolute-sum
//!   combination. See [`response_spectrum`].
//! - **Time history**: Newmark-β direct integration of a ground-motion
//!   acceleration record with Rayleigh damping. See [`time_history`].
//! - **Connectors**: two-node elastic-link (spring) elements, grounded nodal
//!   springs, and rigid links (master–slave constraints) for 3-D models. See
//!   [`connector`].
//! - **Steel design**: member-level AISC 360 LRFD and GB 50017 limit-state
//!   checks (tension, compression buckling, flexure, shear and combined
//!   axial–biaxial interaction). See [`steel_design`].
//! - **Concrete design**: member-level checks for rectangular
//!   reinforced-concrete members — ACI 318 and GB 50010 (SI) flexure, shear and
//!   axial interaction, plus a strain-compatibility P–M interaction diagram and
//!   a biaxial load-contour check. See [`rc_design`].
//! - **Contours & reports**: smoothed nodal scalar fields (von Mises stress,
//!   displacement magnitude, plate moments) for continuum and shell results,
//!   plus plain-text result and design reports. See [`contour`] and [`report`].
//!
//! **Not supported** (and not claimed): curved or laminated (composite) shell
//! elements, general nonlinear analysis (beyond the tension-only cable switch),
//! dampers, design code combinations.
//!
//! ## Architecture
//!
//! ```text
//! section-properties          ← cross-section properties, materials, solvers
//!         ↑
//!         │
//! structural-analysis         ← structural model, elements, loads, solve
//! ```
//!
//! `structural-analysis` depends on `section-properties` (one-way). The solver
//! infrastructure (`LinearSolver`, `SparseMatrix`, etc.) lives in
//! `section-properties::fea`; this crate provides the structural model and
//! delegates the linear algebra.
//!
//! ## Basic workflow
//!
//! ```text
//! create model → add nodes → add members → define supports
//!              → apply loads → solve → inspect results
//! ```
//!
//! Two API levels are available:
//!
//! - **`BeamModel` / `BeamSolver`** — lower-level API with raw node/element
//!   indices. See [`beam_fem`].
//! - **`FrameModel`** — higher-level façade with typed `NodeHandle` /
//!   `MemberHandle`, support vocabulary, load cases, and equilibrium
//!   reporting. See [`frame`].
//! - **`TrussModel`** — 2D truss analysis with pin-jointed elements (axial
//!   only, 2 DOF per node). See [`truss`].
//!
//! ## Quick start — frame analysis
//!
//! ```rust
//! use structural_analysis::{FrameModel, BeamSection, Dof};
//! use section_properties::Material;
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut frame = FrameModel::new();
//! let base = frame.add_node(0.0, 0.0)?;
//! let tip = frame.add_node(2.0, 0.0)?;
//! frame.add_member(base, tip, Material::new(200e9, 0.3, 7850.0, "Steel"),
//!                   BeamSection::new(5e-3, 2e-5))?;
//! frame.fix(base)?;
//! frame.nodal_load(tip, 0.0, -1.0e4)?;
//!
//! let result = frame.solve()?;
//! let uy = result.displacement(tip, Dof::Uy)?;
//! assert!((uy + 1.0e4 * 2.0f64.powi(3) / (3.0 * 200e9 * 2e-5)).abs() < 1e-12);
//! assert!(result.equilibrium().is_balanced());
//! # Ok(())
//! # }
//! ```
//!
//! ## Conventions
//!
//! - **Global DOF**: `[ux, uy, rz]` per node; `rz` is counter-clockwise
//!   positive. Index mapping: `dof(node, d) = 3*node + d`.
//! - **Nodal loads**: in **global** coordinates.
//! - **Member loads** (distributed, point): in the member's **local**
//!   coordinate system (local x from `node_i` to `node_j`, local y
//!   transverse).
//! - **Applied moments**: in **global** coordinates (counter-clockwise
//!   positive).
//! - **Reactions**: `R = K_original · u - f_global` (global).
//! - **Member end forces**: `f_end = f_equiv - K_e · u_e` (element-on-node,
//!   local axes by default; global variant available).
//! - **Section forces**: `N` (tension positive), `V` (dM/dx), `M` (sagging
//!   positive). See [`beam_fem::SectionForces`].
//! - **Springs**: `reaction = -k · displacement`; stiffness added to the
//!   global diagonal, DOF remains free.
//! - **Inclined rollers**: `(nx, ny)` is the constrained direction
//!   (auto-normalized); the orthogonal direction is free.
//! - **End releases**: remove the moment transfer between member end and node;
//!   the node's rotational DOF is **not** removed from the global system.
//!
//! ## Limitations
//!
//! - Only 2D (planar) analysis.
//! - Only Euler–Bernoulli beam kinematics (no shear deformation).
//! - Parallel members between the same node pair are rejected.
//! - A single connected structural system is required.
//! - `publish = false` — this crate is workspace-only, not on crates.io.

pub mod auto_load;
pub mod beam_fem;
pub mod buckling;
pub mod cable;
pub mod connector;
pub mod contour;
pub mod dofmap;
pub mod envelope3d;
pub mod frame;
pub mod frame3d;
pub mod harmonic;
pub mod load;
pub mod loadcase3d;
pub mod mechanism;
pub mod modal;
pub mod moving_load;
pub mod p_delta;
pub mod plane;
pub mod plate;
pub mod postprocessing;
pub mod rc_design;
pub mod report;
pub mod response_spectrum;
pub mod shell;
pub mod singularity;
pub mod solid;
pub mod vehicle_presets;
pub mod steel_design;
pub mod truss;
pub mod time_history;
pub mod pushover;
pub mod truss3d;

pub use crate::auto_load::{
    GlobalAxis, SeismicCode, SeismicLoad, Story, WindLoad, WindStory, apply_lateral_forces,
    apply_story_forces,
};
pub use crate::beam_fem::{
    BeamAnalysis, BeamElement, BeamModel, BeamNode, BeamSection, BeamSolver, Dof, EndRelease,
    FemError,
};
pub use crate::buckling::{BucklingResult3D, solve_buckling};
pub use crate::cable::{CableAnalysisResult, CableMember, CableModel};
pub use crate::connector::{
    ConnectorAnalysisResult, ConnectorModel, RigidLink, SpringElement, SpringStiffness,
};
pub use crate::contour::{
    ContourField, FrameShellContour, frame_shell_displacement_field, frame_shell_membrane_field,
    frame_shell_von_mises_field, plane_displacement_field, plane_von_mises_field,
    plate_deflection_field, plate_moment_field, shell_displacement_field, shell_von_mises_field,
    solid_displacement_field, solid_von_mises_field,
};
pub use crate::dofmap::{DofMap, FULL_NODE_DOFS, NodeDofSet, TRANSLATIONS_ONLY_NODE_DOFS};
pub use crate::envelope3d::{
    EnvelopeGoverning, EnvelopeSource, FrameEnvelope3D, FrameEnvelopeResult3D,
};
pub use crate::frame::{
    EquilibriumReport, FrameAnalysisResult, FrameModel, FrameSolver, MemberHandle, NodeHandle,
    PreparedFrameAnalysis, StructuralDiagnostic,
};
pub use crate::frame3d::{
    Dof3D, EndReleases3D, FrameAnalysisResult3D, FrameElement3D, FrameMemberLoad, FrameModel3D,
    FrameNode3D, FrameSection3D, FrameShellBodyLoad, FrameShellLoad, FrameSolidLoad, FrameSolver3D,
    FrameSpring, PreparedFrameAnalysis3D, RigidEndOffsets3D, SelfWeightStatus,
};
pub use crate::load::{LoadCase, LoadCombination, LoadCombinationTerm, LoadSource};
pub use crate::loadcase3d::{
    FrameCaseResult3D, FrameCaseSet3D, FrameCombinationResult3D, FrameLoadCase3D,
    FrameLoadCombination3D,
};
pub use crate::modal::{ModalResult3D, solve_modal};
pub use crate::moving_load::{
    Axle, InfluenceSample, Lane, MovingLoad, MovingLoadEnvelope, Vehicle, influence_line,
};
pub use crate::vehicle_presets::{StandardLoad, VehiclePreset};
pub use crate::plane::{
    PlaneAnalysisResult, PlaneElement, PlaneElementStress, PlaneKind, PlaneMaterial, PlaneModel,
    PlaneStress,
};
pub use crate::plate::{
    PlateAnalysisResult, PlateElement, PlateElementStress, PlateMaterial, PlateModel, PlateStress,
};
pub use crate::postprocessing::{
    Envelope, EnvelopeSample, Extremum, NodeDisplacementSample, NodeReactionSample,
    SectionForceSources, Truss3DAxialForceSample, Truss3DEnvelope, Truss3DNodeDisplacementSample,
    Truss3DNodeReactionSample, TrussAxialForceSample, TrussEnvelope, TrussNodeDisplacementSample,
    TrussNodeReactionSample,
};
pub use crate::rc_design::{
    ConcreteMaterial, PmDiagram, PmPoint, RcBiaxialCheck, RcDesignCode, RcDesignReport,
    RcLayeredSection, RcMemberCheck, RcMemberDesignSpec, RcSection, RebarLayer, RebarMaterial,
    check_biaxial, check_rc_members, design_pm_diagram, nominal_pm_diagram,
};
pub use crate::report::{
    Report, contour_report_text, frame3d_summary_report, rc_design_report_text,
    steel_design_report_text, write_text_report,
};
pub use crate::response_spectrum::{
    ExcitationDirection, ModalCombination, ResponseSpectrum, ResponseSpectrumResult3D,
    solve_response_spectrum,
};
pub use crate::shell::{
    ShellAnalysisResult, ShellElement, ShellElementStress, ShellMaterial, ShellModel,
    element_body_load, element_global_stiffness, element_pressure_load, element_stress_global,
};
pub use crate::solid::{
    SolidAnalysisResult, SolidElement, SolidElementStress, SolidMaterial, SolidModel, SolidStress,
    element_body_load as solid_element_body_load,
    element_global_stiffness as solid_element_global_stiffness,
    element_stress_global as solid_element_stress_global,
};
pub use crate::steel_design::{
    DesignCode, MemberDesignCheck, MemberDesignSpec, SectionSlenderness, SteelDesignReport,
    SteelMaterial, SteelSection, check_steel_members,
};
pub use crate::truss::{
    TrussAnalysisResult, TrussDof, TrussElement, TrussEquilibriumReport, TrussModel, TrussNode,
    TrussSolver,
};
pub use crate::truss3d::{
    TrussAnalysisResult3D, TrussDof3D, TrussElement3D, TrussEquilibriumReport3D, TrussModel3D,
    TrussNode3D, TrussSolver3D,
};
pub use crate::time_history::{
    GroundMotion, RayleighDamping, TimeHistoryResult, solve_time_history,
};
pub use crate::harmonic::{
    HarmonicResponseInput, HarmonicResponseResult3D, solve_harmonic_response,
};
pub use crate::p_delta::{
    PDeltaIterativeInput, PDeltaIterativeResult, solve_p_delta_iterative,
};
pub use crate::pushover::{
    HingeFormation, PushoverLoadPattern, PushoverParams, PushoverResult, PushoverStep,
    solve_pushover,
};
