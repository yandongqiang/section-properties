//! Application state types — project, analysis result, and messages.
//!
//! These types separate the user's engineering data (the [`Project`]) from
//! rendering concerns.  The GUI may inspect the project but must not mutate
//! analysis results directly; solving is an explicit operation via
//! [`Project::solve`].

use std::sync::Arc;

use serde::{Deserialize, Serialize};
use section_properties::SolverSelection;
use section_properties::fea::solver::LinearSolver;
use structural_analysis::{
    CableAnalysisResult, CableModel, EnvelopeGoverning, EnvelopeSource, ExcitationDirection,
    FrameAnalysisResult3D, FrameEnvelopeResult3D, FrameLoadCase3D, FrameLoadCombination3D,
    FrameModel3D, GroundMotion, HarmonicResponseInput, HarmonicResponseResult3D, LoadSource,
    ModalCombination, PDeltaIterativeInput, PushoverLoadPattern, PushoverParams, PushoverResult,
    RayleighDamping, ResponseSpectrum, ResponseSpectrumResult3D, BucklingResult3D,
    TimeHistoryResult, solve_harmonic_response, solve_pushover, solve_time_history,
};

use crate::display;
use crate::edit_model::{
    CombinationKind, ConstructionStageId, EditModel, EnvelopeSourceRef, LoadCaseId,
};
use crate::model_bridge;
use crate::scene::{EnvelopeDiagramData, EnvelopeDiagramSource, MemberLoadSet};

// ── Messages ───────────────────────────────────────────────────────────

/// Diagnostic message level for the status panel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MessageLevel {
    Info,
    Warning,
    Error,
}

/// A diagnostic message shown in the bottom status panel.
#[derive(Debug, Clone)]
pub struct AppMessage {
    pub level: MessageLevel,
    pub text: String,
}

impl AppMessage {
    pub fn info(text: impl Into<String>) -> Self {
        Self {
            level: MessageLevel::Info,
            text: text.into(),
        }
    }

    pub fn warning(text: impl Into<String>) -> Self {
        Self {
            level: MessageLevel::Warning,
            text: text.into(),
        }
    }

    pub fn error(text: impl Into<String>) -> Self {
        Self {
            level: MessageLevel::Error,
            text: text.into(),
        }
    }
}

// ── Analysis status ────────────────────────────────────────────────────

/// Coarse-grained status of the analysis result relative to the model.
///
/// Determined by comparing the model's revision counter against the
/// revision captured at solve time, plus a flag for the last solve
/// attempt.
///
/// # Priority
///
/// `Failed` takes priority over all other states — if the last solve
/// attempt failed, the user must be informed regardless of whether a
/// prior result exists.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AnalysisStatus {
    /// No analysis has ever been performed on the current model.
    NeverSolved,
    /// Results exist and match the current model revision.
    Current,
    /// Results exist but the model has been edited since the last solve.
    Stale,
    /// The last solve attempt failed.
    Failed,
}

// ── Solver options ─────────────────────────────────────────────────────

/// Linear-solver backend exposed in the Analysis job panel.
///
/// This is the **only** tunable the 3D frame solver actually honours.  It
/// maps 1:1 onto [`section_properties::SolverSelection`] and ultimately onto
/// [`structural_analysis::FrameSolver3D::set_solver`].  The default is
/// [`SolverBackend::Auto`], which reproduces the historical behaviour
/// (`FrameModel3D::solve` uses `SolverSelection::Auto`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SolverBackend {
    /// Registry-based automatic selection.
    #[default]
    Auto,
    /// Dense Gaussian elimination (general, any size; best for small systems).
    Dense,
    /// Skyline LDLᵀ (symmetric, positive definite only).
    SkylineLdlt,
    /// Sparse LU (general; best for medium/large systems).
    SparseLu,
    /// Conjugate gradient (symmetric, positive definite only).
    Cg,
    /// Incomplete-Cholesky preconditioned CG (symmetric, positive definite).
    Iccg,
}

impl SolverBackend {
    /// All backends in menu order.
    pub const ALL: [SolverBackend; 6] = [
        SolverBackend::Auto,
        SolverBackend::Dense,
        SolverBackend::SkylineLdlt,
        SolverBackend::SparseLu,
        SolverBackend::Cg,
        SolverBackend::Iccg,
    ];

    /// Short label for the GUI combo box.
    pub const fn label(self) -> &'static str {
        match self {
            SolverBackend::Auto => "Auto",
            SolverBackend::Dense => "Dense (Gaussian)",
            SolverBackend::SkylineLdlt => "Skyline LDLᵀ",
            SolverBackend::SparseLu => "Sparse LU",
            SolverBackend::Cg => "CG",
            SolverBackend::Iccg => "ICCG",
        }
    }

    /// Canonical registry name, or `None` for [`SolverBackend::Auto`].
    pub const fn name(self) -> Option<&'static str> {
        match self {
            SolverBackend::Auto => None,
            SolverBackend::Dense => Some("dense"),
            SolverBackend::SkylineLdlt => Some("skyline_ldlt"),
            SolverBackend::SparseLu => Some("sparse_lu"),
            SolverBackend::Cg => Some("cg"),
            SolverBackend::Iccg => Some("iccg"),
        }
    }

    /// Convert to the crate's solver selection.
    ///
    /// Explicit backends are *authoritative*: if the requested backend cannot
    /// legally handle the matrix, the solve returns an error (it is never
    /// silently substituted).
    pub fn to_selection(self) -> SolverSelection {
        match self.name() {
            Some(name) => SolverSelection::named(name),
            None => SolverSelection::Auto,
        }
    }
}

// ── Analysis type ──────────────────────────────────────────────────────

/// Which analysis the project runs when the user presses **Run**.
///
/// The 3-D frame crate offers a linear-static solve and an eigen-solver for
/// natural frequencies and mode shapes; the GUI exposes the choice here.
/// A modal run is stored as one "case" per mode (the mode shape becomes the
/// displacement field), so it flows through the existing result selector,
/// viewport and report unchanged.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum AnalysisKind {
    /// Linear static analysis (one solve per load case).
    #[default]
    Static,
    /// Linear static with P-Delta (geometric stiffness) correction.
    ///
    /// Each load case is solved twice: first a reference static solve to
    /// recover axial forces, then `(K + K_g)·u = f` with the geometric
    /// stiffness built from those axial forces.  Combinations superpose the
    /// per-case P-Delta results.  Shell and solid elements are not supported
    /// (their geometric stiffness is not implemented); a model containing them
    /// will fail with a solver error.
    StaticWithPDelta,
    /// Natural-frequency (modal) analysis.
    Modal,
    /// Linear eigenvalue (Euler) buckling analysis.
    Buckling,
    /// Response-spectrum analysis of a design spectrum.
    ResponseSpectrum,
    /// Tension-only (cable) analysis via active-set iteration.
    ///
    /// All members are treated as axial-only tension elements: a member that
    /// would go into compression is slackened (removed from the stiffness) and
    /// the system is re-solved until no active cable is in compression.
    Cable,
    /// Time-history (transient dynamic) analysis via Newmark-β direct
    /// integration with Rayleigh damping and a ground-motion acceleration
    /// record.
    TimeHistory,
    /// Nonlinear static (pushover) analysis with plastic-hinge tracking.
    Pushover,
    /// Steady-state harmonic (frequency-domain) response with Rayleigh damping.
    Harmonic,
    /// Iterative P-Delta (geometrically nonlinear static) analysis.
    ///
    /// Updates the geometric stiffness `K_g` from the latest displacements
    /// each iteration until convergence, giving a tighter approximation to
    /// the true geometrically nonlinear response than single-pass P-Delta.
    NonlinearStatic,
    /// Staged-construction (phased erection) analysis.
    ///
    /// Each construction stage defines a set of active members and a set of
    /// load cases.  The stiffness matrix is re-assembled and re-factorised
    /// per stage (different active members → different K), the stage's loads
    /// are solved, and incremental displacements are accumulated.  For a
    /// linear-elastic model the final accumulated result equals a single
    /// static solve with all members active.
    ConstructionStage,
}

impl AnalysisKind {
    /// All analysis types in menu order.
    pub const ALL: [AnalysisKind; 11] = [
        AnalysisKind::Static,
        AnalysisKind::StaticWithPDelta,
        AnalysisKind::Modal,
        AnalysisKind::Buckling,
        AnalysisKind::ResponseSpectrum,
        AnalysisKind::Cable,
        AnalysisKind::TimeHistory,
        AnalysisKind::Pushover,
        AnalysisKind::Harmonic,
        AnalysisKind::NonlinearStatic,
        AnalysisKind::ConstructionStage,
    ];

    /// Short label for the GUI combo box.
    pub const fn label(self) -> &'static str {
        match self {
            AnalysisKind::Static => "Static",
            AnalysisKind::StaticWithPDelta => "P-Delta",
            AnalysisKind::Modal => "Modal",
            AnalysisKind::Buckling => "Buckling",
            AnalysisKind::ResponseSpectrum => "Response spectrum",
            AnalysisKind::Cable => "Cable (tension-only)",
            AnalysisKind::TimeHistory => "Time history",
            AnalysisKind::Pushover => "Pushover",
            AnalysisKind::Harmonic => "Harmonic response",
            AnalysisKind::NonlinearStatic => "Nonlinear static",
            AnalysisKind::ConstructionStage => "Construction stage",
        }
    }

    /// One-line description for the GUI hint.
    pub const fn hint(self) -> &'static str {
        match self {
            AnalysisKind::Static => {
                "Linear static: one solve per load case, with reactions and member end forces."
            }
            AnalysisKind::StaticWithPDelta => {
                "Linear static with P-Delta (geometric stiffness). Each case is solved twice; \
                 combinations superpose per-case results."
            }
            AnalysisKind::Modal => {
                "Natural frequencies and mode shapes (lumped mass). Pick a mode in the result selector."
            }
            AnalysisKind::Buckling => {
                "Elastic critical load factors from the active load case. Pick a factor in the result selector."
            }
            AnalysisKind::ResponseSpectrum => {
                "Peak response to a design spectrum in one direction (modal superposition)."
            }
            AnalysisKind::Cable => {
                "Tension-only active-set iteration: members in compression are slackened and re-solved."
            }
            AnalysisKind::TimeHistory => {
                "Newmark-\u{03b2} direct integration of a ground-motion record with Rayleigh damping."
            }
            AnalysisKind::Pushover => {
                "Nonlinear static pushover with plastic-hinge formation (event-to-event strategy)."
            }
            AnalysisKind::Harmonic => {
                "Steady-state frequency-domain response (K + iωC − ω²M)u = f with Rayleigh damping."
            }
            AnalysisKind::NonlinearStatic => {
                "Iterative P-Delta: updates K_g from the latest displacements until convergence. \
                 Tighter than single-pass P-Delta for moment frames."
            }
            AnalysisKind::ConstructionStage => {
                "Phased erection: each stage re-assembles and re-factorises the stiffness with \
                 only its active members, then accumulates incremental displacements."
            }
        }
    }
}

/// Ground-motion direction for a response-spectrum analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SpectralAxis {
    /// Global X translation.
    #[default]
    X,
    /// Global Y translation.
    Y,
    /// Global Z translation.
    Z,
}

impl SpectralAxis {
    /// All axes in menu order.
    pub const ALL: [SpectralAxis; 3] = [SpectralAxis::X, SpectralAxis::Y, SpectralAxis::Z];

    /// Short label for the GUI combo box.
    pub const fn label(self) -> &'static str {
        match self {
            SpectralAxis::X => "X",
            SpectralAxis::Y => "Y",
            SpectralAxis::Z => "Z",
        }
    }

    fn to_direction(self) -> ExcitationDirection {
        match self {
            SpectralAxis::X => ExcitationDirection::X,
            SpectralAxis::Y => ExcitationDirection::Y,
            SpectralAxis::Z => ExcitationDirection::Z,
        }
    }
}

/// How peak modal responses are combined in a response-spectrum analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SpectralCombination {
    /// Square root of the sum of squares.
    #[default]
    Srss,
    /// Complete quadratic combination, 5 % damping.
    Cqc,
    /// Sum of absolute values (most conservative).
    AbsoluteSum,
}

impl SpectralCombination {
    /// All rules in menu order.
    pub const ALL: [SpectralCombination; 3] = [
        SpectralCombination::Srss,
        SpectralCombination::Cqc,
        SpectralCombination::AbsoluteSum,
    ];

    /// Short label for the GUI combo box.
    pub const fn label(self) -> &'static str {
        match self {
            SpectralCombination::Srss => "SRSS",
            SpectralCombination::Cqc => "CQC",
            SpectralCombination::AbsoluteSum => "Absolute sum",
        }
    }

    fn to_combination(self, cqc_damping: f64) -> ModalCombination {
        match self {
            SpectralCombination::Srss => ModalCombination::Srss,
            SpectralCombination::Cqc => ModalCombination::Cqc(cqc_damping),
            SpectralCombination::AbsoluteSum => ModalCombination::AbsoluteSum,
        }
    }
}

/// Default design spectrum: `(period [s], Sa [m/s²])` points.
pub const DEFAULT_SPECTRUM: [(f64, f64); 4] = [(0.0, 2.5), (0.5, 2.5), (2.0, 0.625), (4.0, 0.3125)];

/// Default number of modes requested by a modal analysis.
pub const DEFAULT_N_MODES: usize = 6;

/// Standard design-spectrum presets for quick selection in the UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpectrumPreset {
    /// Flat placeholder spectrum (the original default).
    Default,
    /// GB 50011 — 8-degree (0.2 g), group II, site class II.
    GB50011_8deg_0_2g,
    /// ASCE 7-22 — Ss = 2.5, S1 = 1.0, site class D.
    ASCE7_Ss2_5_S1_1_0,
    /// Eurocode 8 — Type B, ag = 0.25 g, q = 3.5.
    EC8_TypeB_0_25g,
}

impl SpectrumPreset {
    /// All presets in menu order.
    pub const ALL: [SpectrumPreset; 4] = [
        SpectrumPreset::Default,
        SpectrumPreset::GB50011_8deg_0_2g,
        SpectrumPreset::ASCE7_Ss2_5_S1_1_0,
        SpectrumPreset::EC8_TypeB_0_25g,
    ];

    /// Short label for the GUI combo box.
    pub const fn label(self) -> &'static str {
        match self {
            SpectrumPreset::Default => "Default (flat)",
            SpectrumPreset::GB50011_8deg_0_2g => "GB 50011 (8-deg, 0.2g)",
            SpectrumPreset::ASCE7_Ss2_5_S1_1_0 => "ASCE 7 (Ss=2.5, S1=1.0)",
            SpectrumPreset::EC8_TypeB_0_25g => "EC8 (Type B, 0.25g)",
        }
    }

    /// Generate `(period [s], Sa [m/s²])` points for this preset.
    pub fn points(self) -> Vec<(f64, f64)> {
        match self {
            SpectrumPreset::Default => DEFAULT_SPECTRUM.to_vec(),
            // GB 50011: 8-degree (αmax=0.16), group II (Tg=0.35s), site class II.
            // Sa = αmax * g * η * β,  β=2.25 plateau, 1/T decay.
            // Simplified: plateau Sa = 0.16*9.81*2.25 ≈ 3.53 m/s² from T=0 to Tg,
            // then 3.53*(Tg/T)^0.9 decay.
            SpectrumPreset::GB50011_8deg_0_2g => {
                let amax = 0.16;
                let g = 9.81;
                let tg = 0.35;
                let beta = 2.25;
                let plateau = amax * g * beta;
                let decay = |t: f64| plateau * (tg / t).powf(0.9);
                vec![
                    (0.0, plateau),
                    (tg, plateau),
                    (0.5, decay(0.5)),
                    (1.0, decay(1.0)),
                    (2.0, decay(2.0)),
                    (3.0, decay(3.0)),
                    (5.0, decay(5.0)),
                    (6.0, amax * g * 0.2),
                ]
            }
            // ASCE 7-22: Ss=2.5, S1=1.0, site class D.
            // SDS ≈ 2.5*0.667 ≈ 1.67, SD1 ≈ 1.0*0.667 ≈ 0.67.
            // Sa = SDS for T ≤ T0,  SD1/T for T > Ts.
            SpectrumPreset::ASCE7_Ss2_5_S1_1_0 => {
                let sds = 1.67;
                let sd1 = 0.67;
                let g = 9.81;
                let ts = sd1 / sds;
                let t0 = 0.2 * ts;
                let decay = |t: f64| sd1 / t;
                vec![
                    (0.0, 0.0),
                    (t0, sds),
                    (ts, sds),
                    (0.5, decay(0.5)),
                    (1.0, decay(1.0)),
                    (2.0, decay(2.0)),
                    (4.0, decay(4.0)),
                ]
                .into_iter()
                .map(|(t, sa)| (t, sa * g))
                .collect()
            }
            // Eurocode 8: Type B (Sb=1.20, Tb=0.15, Tc=0.50, Td=2.0),
            // ag=0.25g=2.45 m/s², q=3.5, η=1.0.
            // Se(T) = ag*S*η/q:
            //   plateau = ag*Sb/q for Tb ≤ T ≤ Tc
            //   decay = plateau*(Tc/T) for Tc < T ≤ Td
            //   tail  = plateau*(Tc*Td/T²) for T > Td
            SpectrumPreset::EC8_TypeB_0_25g => {
                let ag = 0.25 * 9.81;
                let sb = 1.20;
                let tb = 0.15;
                let tc = 0.50;
                let td = 2.0;
                let q = 3.5;
                let plateau = ag * sb / q;
                let decay = |t: f64| plateau * (tc / t);
                let tail = |t: f64| plateau * (tc * td / (t * t));
                vec![
                    (0.0, plateau * 0.1),
                    (tb, plateau),
                    (tc, plateau),
                    (0.75, decay(0.75)),
                    (1.0, decay(1.0)),
                    (td, decay(td)),
                    (3.0, tail(3.0)),
                    (5.0, tail(5.0)),
                ]
            }
        }
    }
}

// ── Steel design settings ───────────────────────────────────────────────

/// Default steel yield strength (Pa) — grade S250 / Q235-ish.
pub const DEFAULT_STEEL_FY: f64 = 250.0e6;

/// Default effective-length factor for buckling.
pub const DEFAULT_STEEL_K: f64 = 1.0;

// ── Analysis result ────────────────────────────────────────────────────

/// Which solved result the display surfaces: one load case, or one
/// load combination (built by linear superposition of its cases).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActiveResult {
    /// A load case's direct results (the default).
    #[default]
    Case,
    /// A load combination's superposed results.
    Combination,
}

/// Analysis result paired with the model revision and solver backend it was
/// produced from.
///
/// The [`solved_revision`](Self::solved_revision) is captured at solve
/// time so that subsequent edits can be detected by comparing it against
/// the model's current revision.  [`solved_backend`](Self::solved_backend)
/// records the requested solver so that changing the backend also marks the
/// result stale.
///
/// Every **load case** and every **combination** is produced by one prepared
/// Per-case summary of an iterative P-Delta (nonlinear static) analysis.
#[derive(Debug, Clone)]
pub struct NonlinearCaseSummary {
    /// Load case ID.
    pub case_id: LoadCaseId,
    /// Case name at solve time.
    pub case_name: String,
    /// Number of iterations performed.
    pub iterations: usize,
    /// Whether the iteration converged.
    pub converged: bool,
    /// Convergence history: relative displacement residual per iteration.
    pub convergence_history: Vec<f64>,
}

/// 3-D frame analysis: the stiffness is assembled, condensed and factorised
/// **once**, each case costs one back-substitution and each combination one
/// merged back-substitution.  The combination results come from the core
/// (`FrameCombinationResult3D`); this type stores them, it never computes a
/// sum itself.
pub struct AnalysisResult {
    /// Per-case results, in model case order.
    pub cases: Vec<CaseResult>,
    /// Per-combination results, in model combination order.
    pub combinations: Vec<ComboResult>,
    /// Tension-only cable result (populated only when `kind == Cable`).
    pub cable: Option<CableAnalysisResult>,
    /// Time-history result (populated only when `kind == TimeHistory`).
    pub time_history: Option<TimeHistoryResult>,
    /// Pushover result (populated only when `kind == Pushover`).
    pub pushover: Option<PushoverResult>,
    /// Response-spectrum result (populated only when `kind == ResponseSpectrum`).
    pub response_spectrum: Option<ResponseSpectrumResult3D>,
    /// Buckling result (populated only when `kind == Buckling`).
    pub buckling: Option<BucklingResult3D>,
    /// Harmonic response result (populated only when `kind == Harmonic`).
    pub harmonic: Option<HarmonicResponseResult3D>,
    /// Nonlinear static (iterative P-Delta) per-case summaries
    /// (populated only when `kind == NonlinearStatic`).
    pub nonlinear: Vec<NonlinearCaseSummary>,
    /// Construction-stage results (populated only when `kind == ConstructionStage`).
    pub construction_stages: Option<Vec<StageResult>>,
    solved_revision: u64,
    solved_backend: SolverBackend,
    kind: AnalysisKind,
}

/// One construction stage's solved result.
pub struct StageResult {
    /// The stage definition ID.
    pub stage: ConstructionStageId,
    /// Stage name at solve time.
    pub name: String,
    /// Per-case incremental results for this stage's load cases.
    pub cases: Vec<CaseResult>,
}

/// One load case's solved result.
pub struct CaseResult {
    /// The load case ID this result belongs to.
    pub case: LoadCaseId,
    /// Case name at solve time (for the result selector).
    pub name: String,
    /// The solved linear-static result.
    pub result: FrameAnalysisResult3D,
    /// The member loads of exactly this case, for the diagram sampler.
    pub loads: MemberLoadSet,
    /// Node-averaged von Mises stress field (shell membrane + solid),
    /// `NaN` at nodes touched by no shell/solid.  `None` when the model
    /// has no shells and no solids.
    pub shell_von_mises: Option<Vec<f64>>,
}

/// One load combination's solved result.
///
/// A **linear** combination stores only `result` (the factor-weighted sum);
/// an **envelope** stores the per-component maximum in `result` — so every
/// existing consumer keeps working — plus the minimum and the governing-source
/// indices in [`envelope`](Self::envelope).  An envelope result is therefore
/// *not* a sum: its label always says `ENV: … (max)` (see
/// [`display_label`](Self::display_label)) and
/// [`Project::analysis_result`] returns exactly that maximum.
pub struct ComboResult {
    /// The combination ID this result belongs to.
    pub combination: LoadCaseId,
    /// Combination name at solve time (for the result selector).
    pub name: String,
    /// How the combination was evaluated.
    pub kind: CombinationKind,
    /// The solved result: `Σ factor · case` for a linear combination, the
    /// per-component **maximum** for an envelope.
    pub result: FrameAnalysisResult3D,
    /// The **effective** member loads (`Σ factor · case loads`), used to
    /// sample the combination's diagrams — never the active editing case's.
    ///
    /// Envelopes have no single effective load set (their maximum is pieced
    /// together from different sources) and leave this empty; their per-source
    /// results and loads live in [`EnvelopePayload::diagrams`] and reach the
    /// sampler through [`diagram_loads`](Self::diagram_loads).
    pub loads: MemberLoadSet,
    /// Envelope-only payload: the minimum result and both governing vectors.
    pub envelope: Option<EnvelopePayload>,
    /// Node-averaged von Mises stress field (shell membrane + solid),
    /// `NaN` at nodes touched by no shell/solid.  `None` when the model
    /// has no shells and no solids.
    pub shell_von_mises: Option<Vec<f64>>,
}

/// The extra data an envelope result needs on top of its maximum.
pub struct EnvelopePayload {
    /// Per-component minimum.
    pub min: FrameAnalysisResult3D,
    /// Index into the envelope's sources of each maximum component.
    pub governing_max: EnvelopeGoverning,
    /// Index into the envelope's sources of each minimum component.
    pub governing_min: EnvelopeGoverning,
    /// Retained per-source results and loads, in source (tie-break) order.
    ///
    /// This is what lets the per-position bounds `max_k f_k(x)` / `min_k f_k(x)`
    /// be sampled without re-solving.  The cost is documented on
    /// [`EnvelopeDiagramSource`](crate::scene::EnvelopeDiagramSource):
    /// one result + one load set per source, kept for envelopes only.
    pub diagrams: Arc<EnvelopeDiagramData>,
}

// ── Von Mises stress field ────────────────────────────────────────────

/// Compute a node-averaged von Mises stress field from a solved frame model.
///
/// Shell membrane stresses (`PlaneStress::von_mises`) and solid stresses
/// (`SolidStress::von_mises`) are recovered per element, evaluated at each
/// element node, and averaged at shared nodes.  Nodes touched by no shell
/// or solid carry `NaN`; the result is `None` when the model has neither.
fn compute_von_mises_field(
    frame: &FrameModel3D,
    result: &FrameAnalysisResult3D,
) -> Option<Vec<f64>> {
    let n = frame.n_nodes();
    if n == 0 || (frame.n_shells() == 0 && frame.n_solids() == 0) {
        return None;
    }

    let mut sum = vec![0.0_f64; n];
    let mut count = vec![0u32; n];

    if frame.n_shells() > 0 {
        if let Ok(stresses) = frame.shell_stresses(result) {
            for (elem, s) in frame.shells().iter().zip(&stresses) {
                for i in 0..4 {
                    let node = elem.nodes[i];
                    sum[node] += s.membrane[i].von_mises();
                    count[node] += 1;
                }
            }
        }
    }

    if frame.n_solids() > 0 {
        if let Ok(stresses) = frame.solid_stresses(result) {
            for (elem, s) in frame.solids().iter().zip(&stresses) {
                for (i, &node) in elem.nodes().iter().enumerate() {
                    sum[node] += s.nodes[i].von_mises();
                    count[node] += 1;
                }
            }
        }
    }

    let mut values = vec![f64::NAN; n];
    for node in 0..n {
        if count[node] > 0 {
            values[node] = sum[node] / f64::from(count[node]);
        }
    }
    Some(values)
}

/// Compute a per-node stress field for the given [`ContourQuantity`].
///
/// Shell membrane stresses contribute `σxx`, `σyy`, `τxy` and in-plane
/// principals; solid stresses contribute all 6 components and 3 principals.
/// Values are node-averaged; untouched nodes carry `NaN`.
pub fn compute_stress_field(
    frame: &FrameModel3D,
    result: &FrameAnalysisResult3D,
    quantity: crate::display::ContourQuantity,
) -> Option<Vec<f64>> {
    use crate::display::ContourQuantity as Cq;
    use structural_analysis::{PlaneStress, SolidStress};

    let n = frame.n_nodes();
    if n == 0 || (frame.n_shells() == 0 && frame.n_solids() == 0) {
        return None;
    }

    let shell_value = |s: &PlaneStress| -> Option<f64> {
        match quantity {
            Cq::VonMises => Some(s.von_mises()),
            Cq::SigmaXx => Some(s.xx),
            Cq::SigmaYy => Some(s.yy),
            Cq::TauXy => Some(s.xy),
            Cq::Principal1 => Some(s.principal_stresses()[0]),
            Cq::Principal2 => Some(s.principal_stresses()[1]),
            _ => None,
        }
    };

    let solid_value = |s: &SolidStress| -> f64 {
        match quantity {
            Cq::VonMises => s.von_mises(),
            Cq::SigmaXx => s.xx,
            Cq::SigmaYy => s.yy,
            Cq::SigmaZz => s.zz,
            Cq::TauXy => s.xy,
            Cq::TauYz => s.yz,
            Cq::TauZx => s.zx,
            Cq::Principal1 => s.principal_stresses()[0],
            Cq::Principal2 => s.principal_stresses()[1],
            Cq::Principal3 => s.principal_stresses()[2],
            _ => 0.0,
        }
    };

    let mut sum = vec![0.0_f64; n];
    let mut count = vec![0u32; n];

    if frame.n_shells() > 0 {
        if let Ok(stresses) = frame.shell_stresses(result) {
            for (elem, s) in frame.shells().iter().zip(&stresses) {
                for i in 0..4 {
                    if let Some(v) = shell_value(&s.membrane[i]) {
                        let node = elem.nodes[i];
                        sum[node] += v;
                        count[node] += 1;
                    }
                }
            }
        }
    }

    if frame.n_solids() > 0 {
        if let Ok(stresses) = frame.solid_stresses(result) {
            for (elem, s) in frame.solids().iter().zip(&stresses) {
                for (i, &node) in elem.nodes().iter().enumerate() {
                    sum[node] += solid_value(&s.nodes[i]);
                    count[node] += 1;
                }
            }
        }
    }

    let mut values = vec![f64::NAN; n];
    for node in 0..n {
        if count[node] > 0 {
            values[node] = sum[node] / f64::from(count[node]);
        }
    }
    Some(values)
}

impl ComboResult {
    pub fn envelope_min(&self) -> Option<&FrameAnalysisResult3D> {
        self.envelope.as_ref().map(|e| &e.min)
    }

    /// Loads the internal-force sampler uses for this combination.
    ///
    /// A linear combination returns its effective `Σ factor · case` loads; an
    /// envelope returns a set carrying its retained sources (and no effective
    /// loads — there is no single load set behind a per-component maximum).
    pub fn diagram_loads(&self) -> MemberLoadSet {
        match &self.envelope {
            Some(payload) => MemberLoadSet::from_envelope(Arc::clone(&payload.diagrams)),
            None => self.loads.clone(),
        }
    }

    /// `true` when diagrams sampled from this combination are meaningful.
    ///
    /// True for a linear combination, whose stored loads describe its result,
    /// and for an envelope that retained its sources — its two bounds are then
    /// sampled per position from every source rather than drawn from one
    /// governing curve.
    pub fn diagrams_ready(&self) -> bool {
        match self.kind {
            CombinationKind::Linear => true,
            CombinationKind::Envelope => self
                .envelope
                .as_ref()
                .is_some_and(|payload| !payload.diagrams.sources.is_empty()),
        }
    }

    /// Name shown in the result selector and the result label.
    ///
    /// Envelopes are never presented as a plain sum: the label states that
    /// the displayed numbers are the **maximum**.
    pub fn display_label(&self) -> String {
        match self.kind {
            CombinationKind::Linear => self.name.clone(),
            CombinationKind::Envelope => format!("ENV: {} (max)", self.name),
        }
    }

    /// The envelope's headline summary of `quantity`, or `None` for a linear
    /// combination / a quantity that has no components.
    ///
    /// The reported component is the one with the largest absolute extreme
    /// (`max(|max[k]|, |min[k]|)`, lowest index on a tie).  Its maximum **and**
    /// minimum are reported, each with the source that governs it, because an
    /// envelope's extremes come from *different* sources — neither number is a
    /// sum.
    ///
    /// `sources` is the envelope's source list in model order, i.e. exactly the
    /// order the governing indices refer to.  An index that no name resolves is
    /// rendered `#index` instead of panicking.
    pub fn envelope_summary(
        &self,
        quantity: EnvelopeQuantity,
        sources: &[String],
    ) -> Option<EnvelopeSummary> {
        let envelope = self.envelope.as_ref()?;
        let governing_max = quantity.governing(&envelope.governing_max);
        let governing_min = quantity.governing(&envelope.governing_min);
        let count = quantity
            .components(&self.result)
            .min(quantity.components(&envelope.min))
            .min(governing_max.len())
            .min(governing_min.len());

        let mut worst: Option<(usize, f64)> = None;
        for k in 0..count {
            if !quantity.in_family(k) {
                continue;
            }
            let magnitude = quantity
                .component(&self.result, k)
                .abs()
                .max(quantity.component(&envelope.min, k).abs());
            if !magnitude.is_finite() {
                continue;
            }
            if worst.is_none_or(|(_, current)| magnitude > current) {
                worst = Some((k, magnitude));
            }
        }
        let (component, _) = worst?;

        Some(EnvelopeSummary {
            quantity,
            component,
            max: quantity.component(&self.result, component),
            min: quantity.component(&envelope.min, component),
            max_source: source_name(sources, governing_max[component]),
            min_source: source_name(sources, governing_min[component]),
        })
    }
}

/// Which family of solved scalars an envelope summary reports.
///
/// The families mirror the stored component layout, so one index picks the
/// same scalar out of `max`, `min` and both governing vectors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnvelopeQuantity {
    /// Member local end moments (`My`, `Mz`), reported in kN·m.
    MemberMoment,
    /// Member local end shears (`Vy`, `Vz`), reported in kN.
    MemberShear,
    /// Member local end axial forces (`N`), reported in kN.
    MemberAxial,
    /// Translational displacements, reported in m.
    Displacement,
    /// Reaction **forces** (`Rx`, `Ry`, `Rz`), reported in kN.
    Reaction,
}

impl EnvelopeQuantity {
    /// Name shown next to the envelope label.
    pub const fn label(self) -> &'static str {
        match self {
            Self::MemberMoment => "member moment M",
            Self::MemberShear => "member shear V",
            Self::MemberAxial => "member axial N",
            Self::Displacement => "displacement u",
            Self::Reaction => "reaction R",
        }
    }

    /// Unit the summary lines report.
    pub const fn unit(self) -> &'static str {
        match self {
            Self::MemberMoment => "kN\u{00b7}m",
            Self::MemberShear | Self::MemberAxial | Self::Reaction => "kN",
            Self::Displacement => "m",
        }
    }

    /// Decimals used for the reported value.
    const fn decimals(self) -> usize {
        match self {
            Self::Displacement => 3,
            Self::MemberMoment | Self::MemberShear | Self::MemberAxial | Self::Reaction => 1,
        }
    }

    /// The stored SI value (N, N·m, m) in the reported unit.
    fn reported(self, value: f64) -> f64 {
        match self {
            Self::Displacement => value,
            Self::MemberMoment | Self::MemberShear | Self::MemberAxial | Self::Reaction => {
                value / 1000.0
            }
        }
    }

    /// `true` when flattened component `k` belongs to this family.
    ///
    /// Forces and displacements carry mixed translation/rotation scalars, so
    /// only the translational triple of each 6-DOF block is used — otherwise a
    /// moment would be reported in kN.
    const fn in_family(self, k: usize) -> bool {
        match self {
            Self::MemberMoment => matches!(k % 12, 4 | 5),
            Self::MemberShear => matches!(k % 12, 1 | 2 | 7 | 8),
            Self::MemberAxial => matches!(k % 12, 0 | 6),
            Self::Displacement | Self::Reaction => k % 6 < 3,
        }
    }

    /// Component count of this family in `result`.
    fn components(self, result: &FrameAnalysisResult3D) -> usize {
        match self {
            Self::Displacement => result.displacements.len(),
            Self::Reaction => result.reactions.len(),
            Self::MemberMoment | Self::MemberShear | Self::MemberAxial => {
                result.member_end_forces.len() * 12
            }
        }
    }

    /// Flattened component `k` of `result` (caller keeps `k < components`).
    fn component(self, result: &FrameAnalysisResult3D, k: usize) -> f64 {
        match self {
            Self::Displacement => result.displacements[k],
            Self::Reaction => result.reactions[k],
            Self::MemberMoment | Self::MemberShear | Self::MemberAxial => {
                result.member_end_forces[k / 12][k % 12]
            }
        }
    }

    /// The governing-source vector matching this family.
    fn governing(self, governing: &EnvelopeGoverning) -> &[usize] {
        match self {
            Self::Displacement => &governing.displacements,
            Self::Reaction => &governing.reactions,
            Self::MemberMoment | Self::MemberShear | Self::MemberAxial => {
                &governing.member_end_forces
            }
        }
    }
}

/// One envelope component's two extremes and the sources that govern them.
#[derive(Debug, Clone, PartialEq)]
pub struct EnvelopeSummary {
    /// The family this component belongs to.
    pub quantity: EnvelopeQuantity,
    /// Flattened component index (member `component / 12`, scalar `% 12`).
    pub component: usize,
    /// Largest value of this component across the sources (SI).
    pub max: f64,
    /// Smallest value of this component across the sources (SI).
    pub min: f64,
    /// Name of the source the maximum comes from.
    pub max_source: String,
    /// Name of the source the minimum comes from.
    pub min_source: String,
}

impl EnvelopeSummary {
    /// e.g. `max 12.4 kN·m (governed by ULS-2)`.
    pub fn max_line(&self) -> String {
        self.line("max", self.max, &self.max_source)
    }

    /// e.g. `min −9.1 kN·m (governed by ULS-1)`.
    pub fn min_line(&self) -> String {
        self.line("min", self.min, &self.min_source)
    }

    fn line(&self, tag: &str, value: f64, source: &str) -> String {
        let text = format!(
            "{:.*}",
            self.quantity.decimals(),
            self.quantity.reported(value)
        );
        format!(
            "{tag} {} {} (governed by {source})",
            text.replace('-', "\u{2212}"),
            self.quantity.unit()
        )
    }
}

/// Name of source `index`, or `#index` when the list does not resolve it.
fn source_name(sources: &[String], index: usize) -> String {
    match sources.get(index) {
        Some(name) if !name.trim().is_empty() => name.clone(),
        _ => format!("#{index}"),
    }
}

impl AnalysisResult {
    pub fn new(
        cases: Vec<CaseResult>,
        combinations: Vec<ComboResult>,
        solved_revision: u64,
        solved_backend: SolverBackend,
        kind: AnalysisKind,
    ) -> Self {
        Self {
            cases,
            combinations,
            cable: None,
            time_history: None,
            pushover: None,
            response_spectrum: None,
            buckling: None,
            harmonic: None,
            nonlinear: Vec::new(),
            construction_stages: None,
            solved_revision,
            solved_backend,
            kind,
        }
    }

    /// Construct an analysis result holding a tension-only cable solution.
    pub fn new_cable(
        cable: CableAnalysisResult,
        solved_revision: u64,
        solved_backend: SolverBackend,
    ) -> Self {
        Self {
            cases: Vec::new(),
            combinations: Vec::new(),
            cable: Some(cable),
            time_history: None,
            pushover: None,
            response_spectrum: None,
            buckling: None,
            harmonic: None,
            nonlinear: Vec::new(),
            construction_stages: None,
            solved_revision,
            solved_backend,
            kind: AnalysisKind::Cable,
        }
    }

    /// Construct an analysis result holding a time-history solution.
    pub fn new_time_history(
        result: TimeHistoryResult,
        solved_revision: u64,
        solved_backend: SolverBackend,
    ) -> Self {
        Self {
            cases: Vec::new(),
            combinations: Vec::new(),
            cable: None,
            time_history: Some(result),
            pushover: None,
            response_spectrum: None,
            buckling: None,
            harmonic: None,
            nonlinear: Vec::new(),
            construction_stages: None,
            solved_revision,
            solved_backend,
            kind: AnalysisKind::TimeHistory,
        }
    }

    /// Construct an analysis result holding a pushover solution.
    pub fn new_pushover(
        result: PushoverResult,
        solved_revision: u64,
        solved_backend: SolverBackend,
    ) -> Self {
        Self {
            cases: Vec::new(),
            combinations: Vec::new(),
            cable: None,
            time_history: None,
            pushover: Some(result),
            response_spectrum: None,
            buckling: None,
            harmonic: None,
            nonlinear: Vec::new(),
            construction_stages: None,
            solved_revision,
            solved_backend,
            kind: AnalysisKind::Pushover,
        }
    }

    /// Construct an analysis result holding a harmonic-response solution.
    pub fn new_harmonic(
        result: HarmonicResponseResult3D,
        solved_revision: u64,
        solved_backend: SolverBackend,
    ) -> Self {
        Self {
            cases: Vec::new(),
            combinations: Vec::new(),
            cable: None,
            time_history: None,
            pushover: None,
            response_spectrum: None,
            buckling: None,
            harmonic: Some(result),
            nonlinear: Vec::new(),
            construction_stages: None,
            solved_revision,
            solved_backend,
            kind: AnalysisKind::Harmonic,
        }
    }

    /// Construct an analysis result holding a staged-construction solution.
    pub fn new_construction_stage(
        stages: Vec<StageResult>,
        solved_revision: u64,
        solved_backend: SolverBackend,
    ) -> Self {
        Self {
            cases: Vec::new(),
            combinations: Vec::new(),
            cable: None,
            time_history: None,
            pushover: None,
            response_spectrum: None,
            buckling: None,
            harmonic: None,
            nonlinear: Vec::new(),
            construction_stages: Some(stages),
            solved_revision,
            solved_backend,
            kind: AnalysisKind::ConstructionStage,
        }
    }

    /// The tension-only cable result, if this is a cable analysis.
    pub fn cable_result(&self) -> Option<&CableAnalysisResult> {
        self.cable.as_ref()
    }

    /// The time-history result, if this is a time-history analysis.
    pub fn time_history_result(&self) -> Option<&TimeHistoryResult> {
        self.time_history.as_ref()
    }

    /// The pushover result, if this is a pushover analysis.
    pub fn pushover_result(&self) -> Option<&PushoverResult> {
        self.pushover.as_ref()
    }

    /// The response-spectrum result, if this is a response-spectrum analysis.
    pub fn response_spectrum_result(&self) -> Option<&ResponseSpectrumResult3D> {
        self.response_spectrum.as_ref()
    }

    /// The buckling result, if this is a buckling analysis.
    pub fn buckling_result(&self) -> Option<&BucklingResult3D> {
        self.buckling.as_ref()
    }

    /// The harmonic-response result, if this is a harmonic analysis.
    pub fn harmonic_result(&self) -> Option<&HarmonicResponseResult3D> {
        self.harmonic.as_ref()
    }

    /// Per-case nonlinear (iterative P-Delta) summaries, if this is a
    /// nonlinear static analysis.
    pub fn nonlinear_summary(&self) -> &[NonlinearCaseSummary] {
        &self.nonlinear
    }

    /// Model revision this result was solved from.
    pub fn solved_revision(&self) -> u64 {
        self.solved_revision
    }

    /// Solver backend that produced this result.
    pub fn solved_backend(&self) -> SolverBackend {
        self.solved_backend
    }

    /// Analysis type that produced this result.
    pub fn kind(&self) -> AnalysisKind {
        self.kind
    }

    /// A load case's result, if that case was solved.
    pub fn case_result(&self, case: LoadCaseId) -> Option<&FrameAnalysisResult3D> {
        self.cases
            .iter()
            .find(|c| c.case == case)
            .map(|c| &c.result)
    }

    /// A combination's result, if that combination was solved.
    ///
    /// For an **envelope** combination this is the per-component **maximum**
    /// ([`ComboResult::result`]); the minimum and the governing-source indices
    /// are on [`ComboResult::envelope`].  The UI labels such a result
    /// `ENV: name (max)` so it is never mistaken for a linear sum.
    pub fn combination_result(&self, combination: LoadCaseId) -> Option<&FrameAnalysisResult3D> {
        self.combination_entry(combination).map(|c| &c.result)
    }

    /// Full stored combination result (kind, max, and any envelope payload).
    pub fn combination_entry(&self, combination: LoadCaseId) -> Option<&ComboResult> {
        self.combinations
            .iter()
            .find(|c| c.combination == combination)
    }

    /// A load case's von Mises stress field, if that case was solved.
    pub fn case_shell_von_mises(&self, case: LoadCaseId) -> Option<&[f64]> {
        self.cases
            .iter()
            .find(|c| c.case == case)
            .and_then(|c| c.shell_von_mises.as_deref())
    }

    /// A combination's von Mises stress field, if that combination was solved.
    pub fn combination_shell_von_mises(&self, combination: LoadCaseId) -> Option<&[f64]> {
        self.combinations
            .iter()
            .find(|c| c.combination == combination)
            .and_then(|c| c.shell_von_mises.as_deref())
    }

    /// `(case id, name)` pairs for the result selector, in case order.
    pub fn case_labels(&self) -> Vec<(LoadCaseId, String)> {
        self.cases
            .iter()
            .map(|c| (c.case, c.name.clone()))
            .collect()
    }

    /// `(combination id, name)` pairs for the result selector, in order.
    ///
    /// An envelope's label says `ENV: name (max)` — see
    /// [`ComboResult::display_label`].
    pub fn combination_labels(&self) -> Vec<(LoadCaseId, String)> {
        self.combinations
            .iter()
            .map(|c| (c.combination, c.display_label()))
            .collect()
    }
}

// ── Project ────────────────────────────────────────────────────────────

/// The user's engineering project.
///
/// Holds the structural model and an optional analysis result.  The GUI
/// must not mutate the analysis result directly — use [`Project::solve`]
/// to (re-)run the analysis.
pub struct Project {
    pub name: String,
    pub model: Option<EditModel>,
    pub analysis: Option<AnalysisResult>,
    /// Solver backend selected for the next solve.
    solver_backend: SolverBackend,
    /// Analysis type selected for the next solve.
    analysis_kind: AnalysisKind,
    /// Number of modes requested by the next modal solve.
    n_modes: usize,
    /// Ground-motion direction for the next response-spectrum solve.
    spectral_axis: SpectralAxis,
    /// Modal-combination rule for the next response-spectrum solve.
    spectral_combination: SpectralCombination,
    /// Damping ratio for CQC combination (e.g. 0.05 for 5 %).
    cqc_damping: f64,
    /// Design spectrum `(period [s], Sa [m/s²])` points.
    spectrum_points: Vec<(f64, f64)>,
    /// Time-history: time step (s).
    th_dt: f64,
    /// Time-history: total duration (s).
    th_total_time: f64,
    /// Time-history: peak ground acceleration (m/s²).
    th_pga: f64,
    /// Time-history: dominant frequency of the synthetic ground motion (Hz).
    th_dominant_freq: f64,
    /// Time-history: damping ratio (e.g. 0.05 for 5 %).
    th_damping_ratio: f64,
    /// Time-history: excitation direction.
    th_direction: SpectralAxis,
    /// Pushover: lateral load distribution pattern.
    pushover_pattern: PushoverLoadPattern,
    /// Pushover: lateral excitation direction.
    pushover_direction: SpectralAxis,
    /// Pushover: target roof displacement (m).  0 = ignore.
    pushover_target_disp: f64,
    /// Pushover: maximum hinge formations before stopping.
    pushover_max_steps: usize,
    /// Harmonic response: start frequency (Hz).
    harmonic_f_start: f64,
    /// Harmonic response: end frequency (Hz).
    harmonic_f_end: f64,
    /// Harmonic response: number of frequency intervals.
    harmonic_n_steps: usize,
    /// Harmonic response: damping ratio (e.g. 0.05 for 5 %).
    harmonic_damping_ratio: f64,
    /// Nonlinear static: maximum iterations.
    nonlinear_max_iterations: usize,
    /// Nonlinear static: convergence tolerance (relative displacement norm).
    nonlinear_tolerance: f64,
    /// Cable (tension-only): active-set iteration cap.  0 = automatic (`n_cables + 1`).
    cable_max_iterations: usize,
    /// Steel yield strength (Pa).
    steel_fy: f64,
    /// Effective-length factor for buckling about local y.
    steel_k_y: f64,
    /// Effective-length factor for buckling about local z.
    steel_k_z: f64,
    last_solve_failed: bool,
    /// Message from the most recent failed solve attempt (for the job panel).
    last_solve_error: Option<String>,
    /// ID of the load case / combination whose results are displayed.
    active_result_id: LoadCaseId,
    /// Whether [`active_result_id`](Self::active_result_id) names a load
    /// case or a load combination.
    active_result_kind: ActiveResult,
}

impl Default for Project {
    fn default() -> Self {
        Self::empty()
    }
}

impl Project {
    /// Create an empty project.
    pub fn empty() -> Self {
        Self {
            name: "Untitled".to_string(),
            model: None,
            analysis: None,
            solver_backend: SolverBackend::default(),
            analysis_kind: AnalysisKind::default(),
            n_modes: DEFAULT_N_MODES,
            spectral_axis: SpectralAxis::default(),
            spectral_combination: SpectralCombination::default(),
            cqc_damping: 0.05,
            spectrum_points: DEFAULT_SPECTRUM.to_vec(),
            th_dt: 0.01,
            th_total_time: 10.0,
            th_pga: 3.0,
            th_dominant_freq: 2.0,
            th_damping_ratio: 0.05,
            th_direction: SpectralAxis::X,
            pushover_pattern: PushoverLoadPattern::default(),
            pushover_direction: SpectralAxis::X,
            pushover_target_disp: 0.0,
            pushover_max_steps: 50,
            harmonic_f_start: 0.0,
            harmonic_f_end: 50.0,
            harmonic_n_steps: 100,
            harmonic_damping_ratio: 0.05,
            nonlinear_max_iterations: 20,
            nonlinear_tolerance: 1e-6,
            cable_max_iterations: 0,
            steel_fy: DEFAULT_STEEL_FY,
            steel_k_y: DEFAULT_STEEL_K,
            steel_k_z: DEFAULT_STEEL_K,
            last_solve_failed: false,
            last_solve_error: None,
            active_result_id: LoadCaseId(0),
            active_result_kind: ActiveResult::Case,
        }
    }

    /// `true` if no model is loaded.
    pub fn is_empty(&self) -> bool {
        self.model.is_none()
    }

    /// Current analysis status relative to the model.
    ///
    /// See [`AnalysisStatus`] for the priority rules.
    pub fn analysis_status(&self) -> AnalysisStatus {
        if self.last_solve_failed {
            return AnalysisStatus::Failed;
        }
        match (&self.model, &self.analysis) {
            (None, _) | (Some(_), None) => AnalysisStatus::NeverSolved,
            (Some(model), Some(a)) => {
                if a.solved_revision == model.revision()
                    && a.solved_backend == self.solver_backend
                    && a.kind == self.analysis_kind
                {
                    AnalysisStatus::Current
                } else {
                    AnalysisStatus::Stale
                }
            }
        }
    }

    /// Solver backend selected for the next solve.
    pub fn solver_backend(&self) -> SolverBackend {
        self.solver_backend
    }

    /// Select the solver backend.
    ///
    /// Existing results become [`AnalysisStatus::Stale`] when the backend
    /// differs from the one that produced them — the panel prompts a re-run
    /// rather than presenting results from a different solver as current.
    pub fn set_solver_backend(&mut self, backend: SolverBackend) {
        self.solver_backend = backend;
    }

    /// Reset solver options to their defaults (currently just the backend).
    pub fn reset_solver_options(&mut self) {
        self.solver_backend = SolverBackend::default();
    }

    /// Analysis type selected for the next solve.
    pub fn analysis_kind(&self) -> AnalysisKind {
        self.analysis_kind
    }

    /// Select the analysis type.
    ///
    /// Existing results become [`AnalysisStatus::Stale`] when the type
    /// differs from the one that produced them — the panel prompts a re-run
    /// rather than presenting a static result as a modal one (or vice versa).
    pub fn set_analysis_kind(&mut self, kind: AnalysisKind) {
        self.analysis_kind = kind;
    }

    /// Number of modes requested by a modal analysis.
    pub fn n_modes(&self) -> usize {
        self.n_modes
    }

    /// Set the number of modes for the next modal solve (clamped to at least 1).
    pub fn set_n_modes(&mut self, n_modes: usize) {
        self.n_modes = n_modes.max(1);
    }

    /// Ground-motion direction for the next response-spectrum solve.
    pub fn spectral_axis(&self) -> SpectralAxis {
        self.spectral_axis
    }

    /// Select the ground-motion direction.
    pub fn set_spectral_axis(&mut self, axis: SpectralAxis) {
        self.spectral_axis = axis;
    }

    /// Modal-combination rule for the next response-spectrum solve.
    pub fn spectral_combination(&self) -> SpectralCombination {
        self.spectral_combination
    }

    /// Select the modal-combination rule.
    pub fn set_spectral_combination(&mut self, combination: SpectralCombination) {
        self.spectral_combination = combination;
    }

    /// Damping ratio for CQC combination (e.g. 0.05 for 5 %).
    pub fn cqc_damping(&self) -> f64 {
        self.cqc_damping
    }

    /// Set the CQC damping ratio (clamped to [0.001, 1.0]).
    pub fn set_cqc_damping(&mut self, damping: f64) {
        if damping.is_finite() {
            self.cqc_damping = damping.clamp(0.001, 1.0);
        }
    }

    /// The design spectrum `(period [s], Sa [m/s²])` points.
    pub fn spectrum_points(&self) -> &[(f64, f64)] {
        &self.spectrum_points
    }

    /// Update one spectrum point (clamped index; non-finite input is ignored).
    pub fn set_spectrum_point(&mut self, index: usize, period: f64, sa: f64) {
        if !period.is_finite() || !sa.is_finite() {
            return;
        }
        if let Some(point) = self.spectrum_points.get_mut(index) {
            point.0 = period.max(0.0);
            point.1 = sa;
        }
    }

    /// Append a spectrum point (a short default tail keeps it valid).
    pub fn add_spectrum_point(&mut self) {
        let period = self
            .spectrum_points
            .last()
            .map(|p| p.0 + 1.0)
            .unwrap_or(0.0);
        let sa = self.spectrum_points.last().map(|p| p.1).unwrap_or(1.0);
        self.spectrum_points.push((period, sa));
    }

    /// Remove one spectrum point (never removes the last remaining point).
    pub fn remove_spectrum_point(&mut self, index: usize) {
        if self.spectrum_points.len() > 1 && index < self.spectrum_points.len() {
            self.spectrum_points.remove(index);
        }
    }

    /// Restore the built-in default design spectrum.
    pub fn reset_spectrum(&mut self) {
        self.spectrum_points = DEFAULT_SPECTRUM.to_vec();
    }

    /// Replace the design spectrum with a standard preset.
    pub fn apply_spectrum_preset(&mut self, preset: SpectrumPreset) {
        self.spectrum_points = preset.points();
    }

    /// Time-history: time step (s).
    pub fn th_dt(&self) -> f64 {
        self.th_dt
    }

    /// Set the time-history time step (s).  Non-finite or non-positive values
    /// are ignored.
    pub fn set_th_dt(&mut self, dt: f64) {
        if dt.is_finite() && dt > 0.0 {
            self.th_dt = dt;
        }
    }

    /// Time-history: total duration (s).
    pub fn th_total_time(&self) -> f64 {
        self.th_total_time
    }

    /// Set the time-history total duration (s).
    pub fn set_th_total_time(&mut self, t: f64) {
        if t.is_finite() && t > 0.0 {
            self.th_total_time = t;
        }
    }

    /// Time-history: peak ground acceleration (m/s²).
    pub fn th_pga(&self) -> f64 {
        self.th_pga
    }

    /// Set the time-history PGA (m/s²).
    pub fn set_th_pga(&mut self, pga: f64) {
        if pga.is_finite() && pga >= 0.0 {
            self.th_pga = pga;
        }
    }

    /// Time-history: dominant frequency (Hz).
    pub fn th_dominant_freq(&self) -> f64 {
        self.th_dominant_freq
    }

    /// Set the time-history dominant frequency (Hz).
    pub fn set_th_dominant_freq(&mut self, f: f64) {
        if f.is_finite() && f > 0.0 {
            self.th_dominant_freq = f;
        }
    }

    /// Time-history: damping ratio (e.g. 0.05 for 5 %).
    pub fn th_damping_ratio(&self) -> f64 {
        self.th_damping_ratio
    }

    /// Set the time-history damping ratio.  Clamped to [0, 1].
    pub fn set_th_damping_ratio(&mut self, zeta: f64) {
        if zeta.is_finite() {
            self.th_damping_ratio = zeta.clamp(0.0, 1.0);
        }
    }

    /// Time-history: excitation direction.
    pub fn th_direction(&self) -> SpectralAxis {
        self.th_direction
    }

    /// Set the time-history excitation direction.
    pub fn set_th_direction(&mut self, axis: SpectralAxis) {
        self.th_direction = axis;
    }

    // ── Harmonic-response parameters ───────────────────────────────────

    /// Harmonic response: start frequency (Hz).
    pub fn harmonic_f_start(&self) -> f64 {
        self.harmonic_f_start
    }

    /// Set the harmonic start frequency.  Clamped to ≥ 0.
    pub fn set_harmonic_f_start(&mut self, f: f64) {
        if f.is_finite() {
            self.harmonic_f_start = f.max(0.0);
        }
    }

    /// Harmonic response: end frequency (Hz).
    pub fn harmonic_f_end(&self) -> f64 {
        self.harmonic_f_end
    }

    /// Set the harmonic end frequency.  Clamped to ≥ 0.
    pub fn set_harmonic_f_end(&mut self, f: f64) {
        if f.is_finite() {
            self.harmonic_f_end = f.max(0.0);
        }
    }

    /// Harmonic response: number of frequency intervals.
    pub fn harmonic_n_steps(&self) -> usize {
        self.harmonic_n_steps
    }

    /// Set the harmonic step count.  Clamped to ≥ 1.
    pub fn set_harmonic_n_steps(&mut self, n: usize) {
        self.harmonic_n_steps = n.max(1);
    }

    /// Harmonic response: damping ratio (e.g. 0.05 for 5 %).
    pub fn harmonic_damping_ratio(&self) -> f64 {
        self.harmonic_damping_ratio
    }

    /// Set the harmonic damping ratio.  Clamped to [0, 1].
    pub fn set_harmonic_damping_ratio(&mut self, zeta: f64) {
        if zeta.is_finite() {
            self.harmonic_damping_ratio = zeta.clamp(0.0, 1.0);
        }
    }

    // ── Nonlinear static (iterative P-Delta) parameters ───────────────

    /// Nonlinear static: maximum iterations.
    pub fn nonlinear_max_iterations(&self) -> usize {
        self.nonlinear_max_iterations
    }

    /// Set the maximum iterations.  Clamped to ≥ 1.
    pub fn set_nonlinear_max_iterations(&mut self, n: usize) {
        self.nonlinear_max_iterations = n.max(1);
    }

    /// Nonlinear static: convergence tolerance.
    pub fn nonlinear_tolerance(&self) -> f64 {
        self.nonlinear_tolerance
    }

    /// Set the convergence tolerance.  Clamped to > 0.
    pub fn set_nonlinear_tolerance(&mut self, tol: f64) {
        if tol.is_finite() && tol > 0.0 {
            self.nonlinear_tolerance = tol;
        }
    }

    // ── Cable (tension-only) parameters ───────────────────────────────────

    /// Cable: active-set iteration cap.  0 = automatic (`n_cables + 1`).
    pub fn cable_max_iterations(&self) -> usize {
        self.cable_max_iterations
    }

    /// Set the cable active-set iteration cap.  Clamped to ≥ 0 (0 = automatic).
    pub fn set_cable_max_iterations(&mut self, n: usize) {
        self.cable_max_iterations = n;
    }

    // ── Pushover parameters ──────────────────────────────────────────────

    /// Pushover lateral load distribution pattern.
    pub fn pushover_pattern(&self) -> PushoverLoadPattern {
        self.pushover_pattern
    }

    /// Set the pushover load pattern.
    pub fn set_pushover_pattern(&mut self, pattern: PushoverLoadPattern) {
        self.pushover_pattern = pattern;
    }

    /// Pushover lateral excitation direction.
    pub fn pushover_direction(&self) -> SpectralAxis {
        self.pushover_direction
    }

    /// Set the pushover excitation direction.
    pub fn set_pushover_direction(&mut self, axis: SpectralAxis) {
        self.pushover_direction = axis;
    }

    /// Pushover target roof displacement (m).  0 = ignore.
    pub fn pushover_target_disp(&self) -> f64 {
        self.pushover_target_disp
    }

    /// Set the pushover target roof displacement (m).  Non-finite or negative
    /// values are ignored.
    pub fn set_pushover_target_disp(&mut self, d: f64) {
        if d.is_finite() && d >= 0.0 {
            self.pushover_target_disp = d;
        }
    }

    /// Pushover maximum hinge formations before stopping.
    pub fn pushover_max_steps(&self) -> usize {
        self.pushover_max_steps
    }

    /// Set the pushover max steps (clamped to `>= 1`).
    pub fn set_pushover_max_steps(&mut self, n: usize) {
        if n >= 1 {
            self.pushover_max_steps = n;
        }
    }

    /// Steel yield strength (Pa).
    pub fn steel_fy(&self) -> f64 {
        self.steel_fy
    }

    /// Set the steel yield strength (Pa).  Non-finite or non-positive values
    /// are ignored so the design input never becomes invalid.
    pub fn set_steel_fy(&mut self, fy: f64) {
        if fy.is_finite() && fy > 0.0 {
            self.steel_fy = fy;
        }
    }

    /// Effective-length factor for buckling about local y.
    pub fn steel_k_y(&self) -> f64 {
        self.steel_k_y
    }

    /// Set the local-y effective-length factor (clamped to `> 0`).
    pub fn set_steel_k_y(&mut self, k: f64) {
        if k.is_finite() && k > 0.0 {
            self.steel_k_y = k;
        }
    }

    /// Effective-length factor for buckling about local z.
    pub fn steel_k_z(&self) -> f64 {
        self.steel_k_z
    }

    /// Set the local-z effective-length factor (clamped to `> 0`).
    pub fn set_steel_k_z(&mut self, k: f64) {
        if k.is_finite() && k > 0.0 {
            self.steel_k_z = k;
        }
    }

    /// Message from the most recent failed solve attempt, if any.
    pub fn last_solve_error(&self) -> Option<&str> {
        self.last_solve_error.as_deref()
    }

    /// Solver backend that produced the current result, if results are current.
    pub fn solved_backend(&self) -> Option<SolverBackend> {
        if self.analysis_status() == AnalysisStatus::Current {
            self.analysis.as_ref().map(|a| a.solved_backend)
        } else {
            None
        }
    }

    /// `true` if analysis results are available and current.
    pub fn has_results(&self) -> bool {
        self.analysis_status() == AnalysisStatus::Current
    }

    /// `true` if results exist but are stale (model edited since solve).
    pub fn results_are_stale(&self) -> bool {
        self.analysis_status() == AnalysisStatus::Stale
    }

    /// `true` if the last solve attempt failed.
    pub fn solve_failed(&self) -> bool {
        self.analysis_status() == AnalysisStatus::Failed
    }

    /// Which result the display currently surfaces: a load case or a
    /// load combination.
    pub fn active_result_kind(&self) -> ActiveResult {
        self.active_result_kind
    }

    /// ID of the displayed result (a `LoadCaseId` or a combination ID,
    /// depending on [`active_result_kind`](Self::active_result_kind)).
    pub fn active_result_id(&self) -> LoadCaseId {
        self.active_result_id
    }

    /// Select which **load case**'s results to display.
    ///
    /// Ignored (leaves the current selection untouched) when that case was
    /// not solved — the selection can never point at a result that does
    /// not exist.
    pub fn set_active_case(&mut self, case: LoadCaseId) {
        if self
            .analysis
            .as_ref()
            .and_then(|a| a.case_result(case))
            .is_none()
        {
            return;
        }
        self.active_result_kind = ActiveResult::Case;
        self.active_result_id = case;
    }

    /// Select which **load combination**'s results to display.
    ///
    /// Ignored when that combination was not solved.
    pub fn set_active_combination(&mut self, combination: LoadCaseId) {
        if self
            .analysis
            .as_ref()
            .and_then(|a| a.combination_result(combination))
            .is_none()
        {
            return;
        }
        self.active_result_kind = ActiveResult::Combination;
        self.active_result_id = combination;
    }

    /// Short label of the displayed result (e.g. `Case DL`, `Combo 1.35DL+1.4LL`).
    pub fn active_result_label(&self) -> Option<String> {
        let a = self.analysis.as_ref()?;
        Some(match self.active_result_kind {
            ActiveResult::Case => {
                let c = a.cases.iter().find(|c| c.case == self.active_result_id)?;
                let prefix = match self.analysis_kind {
                    AnalysisKind::Static
                    | AnalysisKind::StaticWithPDelta
                    | AnalysisKind::NonlinearStatic => "Case ",
                    AnalysisKind::Modal
                    | AnalysisKind::Buckling
                    | AnalysisKind::ResponseSpectrum
                    | AnalysisKind::Cable
                    | AnalysisKind::TimeHistory
                    | AnalysisKind::Pushover
                    | AnalysisKind::Harmonic
                    | AnalysisKind::ConstructionStage => "",
                };
                format!("{prefix}{}", c.name)
            }
            ActiveResult::Combination => {
                let c = a
                    .combinations
                    .iter()
                    .find(|c| c.combination == self.active_result_id)?;
                match c.kind {
                    CombinationKind::Linear => format!("Combo {}", c.name),
                    CombinationKind::Envelope => c.display_label(),
                }
            }
        })
    }

    /// Raw (unprefixed) name of the currently displayed result.
    ///
    /// For an envelope this is [`ComboResult::display_label`] (`ENV: … (max)`):
    /// the stored result is the maximum, and a plain name would invite reading
    /// it as a linear sum.  Reports built from this name inherit that warning.
    pub fn active_result_name(&self) -> Option<String> {
        let a = self.analysis.as_ref()?;
        match self.active_result_kind {
            ActiveResult::Case => a
                .cases
                .iter()
                .find(|c| c.case == self.active_result_id)
                .map(|c| c.name.clone()),
            ActiveResult::Combination => a
                .combinations
                .iter()
                .find(|c| c.combination == self.active_result_id)
                .map(|c| match c.kind {
                    CombinationKind::Linear => c.name.clone(),
                    CombinationKind::Envelope => c.display_label(),
                }),
        }
    }

    /// The [`LoadSource`] describing the currently displayed result, for
    /// plain-text reports (a case or a combination, by name).
    pub fn active_result_source(&self) -> Option<LoadSource> {
        let name = self.active_result_name()?;
        Some(match self.active_result_kind {
            ActiveResult::Case => LoadSource::LoadCase {
                name,
                has_prescribed_displacements: false,
            },
            ActiveResult::Combination => LoadSource::LoadCombination {
                name,
                terms: Vec::new(),
            },
        })
    }

    /// Borrow the current analysis result, or `None` if stale/failed/none.
    ///
    /// Implements display Policy A: only [`AnalysisStatus::Current`]
    /// results are returned.  Stale, failed, or absent results are hidden
    /// so the UI never displays outdated diagnostics.
    ///
    /// When results are current this returns the result selected by
    /// [`set_active_case`](Self::set_active_case) /
    /// [`set_active_combination`](Self::set_active_combination).
    ///
    /// **Envelope combinations return the per-component maximum.**  The
    /// minimum is stored beside it (`ComboResult::envelope`) and the result
    /// label reads `ENV: name (max)`, so the maximum is never presented as a
    /// linear sum.
    pub fn analysis_result(&self) -> Option<&FrameAnalysisResult3D> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        let a = self.analysis.as_ref()?;
        match self.active_result_kind {
            ActiveResult::Case => a.case_result(self.active_result_id),
            ActiveResult::Combination => a.combination_result(self.active_result_id),
        }
    }

    /// The active result's node-averaged von Mises stress field, or `None`
    /// when results are stale / the model has no shells or solids.
    ///
    /// Same gating as [`analysis_result`](Self::analysis_result).
    pub fn shell_von_mises(&self) -> Option<&[f64]> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        let a = self.analysis.as_ref()?;
        match self.active_result_kind {
            ActiveResult::Case => a.case_shell_von_mises(self.active_result_id),
            ActiveResult::Combination => a.combination_shell_von_mises(self.active_result_id),
        }
    }

    /// The displayed combination's stored result — kind, maximum and envelope
    /// payload — or `None` when a load case is displayed or the results are
    /// stale (the same gate as [`analysis_result`](Self::analysis_result)).
    pub fn active_combo_result(&self) -> Option<&ComboResult> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        if self.active_result_kind != ActiveResult::Combination {
            return None;
        }
        self.analysis
            .as_ref()?
            .combination_entry(self.active_result_id)
    }

    /// Display names of an envelope combination's sources, in model order.
    ///
    /// The governing indices in [`ComboResult::envelope`] refer to exactly this
    /// order.  A source that no longer exists is named `#id` (never dropped, so
    /// an index always resolves to something).
    pub fn envelope_source_names(&self, id: LoadCaseId) -> Vec<String> {
        let Some(model) = self.model.as_ref() else {
            return Vec::new();
        };
        model
            .combination_envelope_sources(id)
            .into_iter()
            .map(|source| match source {
                EnvelopeSourceRef::Case(case) => model
                    .load_case(case)
                    .map(|c| c.name.clone())
                    .unwrap_or_else(|| format!("#{}", case.0)),
                EnvelopeSourceRef::Combination(combo) => model
                    .combination(combo)
                    .map(|c| c.name.clone())
                    .unwrap_or_else(|| format!("#{}", combo.0)),
            })
            .collect()
    }

    /// Load set used to sample the **displayed** result's internal-force
    /// diagrams.
    ///
    /// * a displayed load case → that case's own loads (which may differ from
    ///   the active *editing* case);
    /// * a displayed linear combination → the effective `Σ factor · case`
    ///   loads stored with the combination at solve time;
    /// * a displayed envelope → no effective loads, but the retained
    ///   per-source results and loads ([`ComboResult::diagram_loads`]), which
    ///   is what lets the overlay draw both bounds per position.
    ///
    /// While no result is current the active editing case's loads are
    /// returned, matching what the viewport draws (no diagrams are shown
    /// without a current result anyway).
    pub fn diagram_member_loads(&self) -> MemberLoadSet {
        if self.analysis_status() == AnalysisStatus::Current
            && let Some(a) = self.analysis.as_ref()
        {
            let loads = match self.active_result_kind {
                ActiveResult::Case => a
                    .cases
                    .iter()
                    .find(|c| c.case == self.active_result_id)
                    .map(|c| c.loads.clone()),
                ActiveResult::Combination => a
                    .combinations
                    .iter()
                    .find(|c| c.combination == self.active_result_id)
                    .map(ComboResult::diagram_loads),
            };
            if let Some(loads) = loads {
                return loads;
            }
        }
        self.model
            .as_ref()
            .map(|m| MemberLoadSet::from_case(m, m.active_case()))
            .unwrap_or_default()
    }

    /// Load a new model, replacing any current model.
    ///
    /// Existing analysis results are discarded — the new model has its
    /// own revision counter starting at 0, so any prior result is
    /// meaningless.  The failed flag is also reset.
    pub fn load_model(&mut self, name: String, model: EditModel) {
        self.name = name;
        self.select_active_case(model.active_case());
        self.model = Some(model);
        self.analysis = None;
        self.last_solve_failed = false;
        self.last_solve_error = None;
    }

    /// Run the FEM analysis on the current model.
    ///
    /// On success, stores the result tagged with the current model
    /// revision and clears the failed flag.  On failure, sets the
    /// failed flag but leaves any prior result intact (though it will
    /// not be displayed — see [`analysis_result`](Self::analysis_result)).
    ///
    /// This is the only way to produce a new analysis result — the GUI
    /// must not fabricate results.
    pub fn solve(&mut self) -> Result<(), String> {
        let outcome = self.run_analysis();
        self.last_solve_failed = outcome.is_err();
        self.last_solve_error = outcome.as_ref().err().cloned();
        outcome
    }

    /// Internal: produce a new analysis result without touching the
    /// failed flag.  Only modifies `self.analysis` on success.
    fn run_analysis(&mut self) -> Result<(), String> {
        // Refuse an over-large model **before** assembling/solving it: the
        // registry's dense-backed backends have hard size caps, and the
        // dense O(n³) factorisation is unusably slow well before they fail.
        // This keeps the failure a clear, actionable message instead of a
        // long stall or a raw solver error.
        if let Some(edit) = self.model.as_ref() {
            self.check_solver_capacity(edit)?;
        }
        match self.analysis_kind {
            AnalysisKind::Static => self.run_static_analysis(None),
            AnalysisKind::StaticWithPDelta => self.run_p_delta_analysis(),
            AnalysisKind::Modal => self.run_modal_analysis(),
            AnalysisKind::Buckling => self.run_buckling_analysis(),
            AnalysisKind::ResponseSpectrum => self.run_response_spectrum_analysis(),
            AnalysisKind::Cable => self.run_cable_analysis(),
            AnalysisKind::TimeHistory => self.run_time_history_analysis(),
            AnalysisKind::Pushover => self.run_pushover_analysis(),
            AnalysisKind::Harmonic => self.run_harmonic_analysis(),
            AnalysisKind::NonlinearStatic => self.run_nonlinear_static_analysis(),
            AnalysisKind::ConstructionStage => self.run_construction_stage_analysis(),
        }
    }

    /// Run a **static** analysis with a caller-supplied linear solver.
    ///
    /// Test-only: it exercises the production static path with a counting
    /// solver so a test can prove the whole run factorises once.  The model,
    /// load-case and combination handling is identical to [`Project::solve`].
    #[cfg(test)]
    pub(crate) fn solve_with_solver(
        &mut self,
        solver: Box<dyn LinearSolver>,
    ) -> Result<(), String> {
        let outcome = match self.model.as_ref() {
            Some(edit) => self
                .check_solver_capacity(edit)
                .and_then(|()| self.run_static_analysis(Some(solver))),
            None => Err("No model loaded".to_string()),
        };
        self.last_solve_failed = outcome.is_err();
        self.last_solve_error = outcome.as_ref().err().cloned();
        outcome
    }

    /// Pre-check the free-DOF count against the selected backend's cap.
    ///
    /// The caps mirror the solver registry in `section-properties`
    /// (`SolverCapabilities`): dense 500, Skyline LDLᵀ 10 000, Sparse LU
    /// 3 000 (dense-backed), CG/ICCG unlimited.  `Auto` may select the
    /// dense-backed Sparse LU for a large model, so 3 000 is its practical
    /// cap.  The matrix dimension is the number of **free** DOFs (constrained
    /// DOFs are eliminated), which is what `ModelSummary::free_dof` reports.
    fn check_solver_capacity(&self, model: &EditModel) -> Result<(), String> {
        let free = ModelSummary::from_model(model).free_dof();
        let message = match self.solver_backend {
            SolverBackend::Cg | SolverBackend::Iccg => return Ok(()),
            SolverBackend::Auto if free > 3_000 => format!(
                "model has {free} free DOF; the current dense-backed Sparse LU solver \
                 (Auto-selected above 500 DOF) supports up to 3000 DOF \u{2014} reduce \
                 the model or wait for a true sparse solver"
            ),
            SolverBackend::Auto => return Ok(()),
            SolverBackend::Dense if free > 500 => format!(
                "model has {free} free DOF; the dense solver supports up to 500 DOF \
                 \u{2014} reduce the model or choose Sparse LU (up to 3000)"
            ),
            SolverBackend::Dense => return Ok(()),
            SolverBackend::SkylineLdlt if free > 10_000 => format!(
                "model has {free} free DOF; the Skyline LDL\u{1d40} solver supports up to \
                 10000 DOF \u{2014} reduce the model or choose CG / ICCG (no size limit)"
            ),
            SolverBackend::SkylineLdlt => return Ok(()),
            SolverBackend::SparseLu if free > 3_000 => format!(
                "model has {free} free DOF; the dense-backed Sparse LU solver supports up to \
                 3000 DOF \u{2014} reduce the model, choose CG / ICCG (no size limit), or \
                 wait for a true sparse solver"
            ),
            SolverBackend::SparseLu => return Ok(()),
        };
        Err(message)
    }

    /// One **prepared** linear-static analysis.
    ///
    /// The stiffness matrix is assembled, condensed and factorised **once**
    /// ([`FrameModel3D::prepare_with`]); every load case then costs one
    /// back-substitution, every **linear** combination one merged
    /// back-substitution (`solve_all`) and every **envelope** one
    /// back-substitution per source (`solve_envelope`).  Nothing is
    /// re-factored and nothing is summed in the app layer: the per-case and
    /// per-combination results below are exactly what the core returns.
    ///
    /// `injected` supplies an external linear solver (used by the tests to
    /// count factorisations); production always passes `None`.
    fn run_static_analysis(
        &mut self,
        injected: Option<Box<dyn LinearSolver>>,
    ) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;

        // Validate the load combinations up-front: a combination that
        // references a deleted load case can never be solved, and failing
        // here names the culprit instead of producing silently wrong sums.
        for combo in edit.combinations() {
            match combo.kind {
                CombinationKind::Linear => {
                    let missing = edit.dangling_combination_cases(combo.id);
                    if !missing.is_empty() {
                        let ids: Vec<String> =
                            missing.iter().map(|m| format!("#{}", m.0)).collect();
                        return Err(format!(
                            "load combination '{}' references missing load case(s): {}",
                            combo.name,
                            ids.join(", ")
                        ));
                    }
                    if combo.terms.is_empty() {
                        return Err(format!(
                            "load combination '{}' has no terms defined",
                            combo.name
                        ));
                    }
                }
                // An envelope can become invalid *after* it was edited (a case
                // deleted, or a referenced combination switched to envelope),
                // so the whole combination is re-checked here.  The messages
                // name both the envelope and the offending source.
                CombinationKind::Envelope => {
                    edit.validate_combination(combo).map_err(|e| e.message())?;
                }
            }
        }

        // One stiffness model serves every case: geometry, sections, supports
        // and springs are case-independent, and `prepare` discards whatever
        // load vector the model carries.  `frame_load_cases` re-derives each
        // case's loads from the model instead of from this model's RHS.
        let base_case = edit
            .load_cases()
            .first()
            .ok_or("The model has no load cases")?
            .id;
        let frame = edit
            .to_frame_model_for_case(base_case)
            .map_err(|e| e.message())?;

        let case_models = model_bridge::frame_load_cases(edit, &frame).map_err(|e| e.message())?;
        let combo_models =
            model_bridge::frame_load_combinations(edit, &case_models).map_err(|e| e.message())?;
        let envelope_models = model_bridge::frame_envelopes(edit, &case_models, &combo_models)
            .map_err(|e| e.message())?;
        let load_cases: Vec<FrameLoadCase3D> = case_models.iter().map(|(_, c)| c.clone()).collect();
        let load_combos: Vec<FrameLoadCombination3D> =
            combo_models.iter().map(|(_, c)| c.clone()).collect();

        let prepared = match injected {
            Some(solver) => frame.prepare_with_solver(solver),
            None => frame.prepare_with(backend.to_selection()),
        }
        .map_err(|e| format!("{e}"))?;
        let solved = prepared
            .solve_all(&load_cases, &load_combos)
            .map_err(|e| format!("{e}"))?;

        // Envelopes reuse the same factorisation: one back-substitution per
        // source, exactly like a case or a linear combination.
        let mut envelope_results = Vec::with_capacity(envelope_models.len());
        for (_, envelope) in &envelope_models {
            envelope_results.push(
                prepared
                    .solve_envelope(envelope, &load_cases, &load_combos)
                    .map_err(|e| format!("{e}"))?,
            );
        }

        // Retain every source's solved result **and** resolved loads so the
        // per-position bounds can be sampled later without solving again.
        // These are exactly the results `solve_envelope` just used — the cases
        // and linear combinations were solved above — so keeping them costs no
        // extra back-substitution, only memory (one result + one load set per
        // source; see `EnvelopeDiagramSource`).
        let mut envelope_diagrams = Vec::with_capacity(envelope_models.len());
        for (_, envelope) in &envelope_models {
            let mut sources = Vec::with_capacity(envelope.sources.len());
            for (slot, source) in envelope.sources.iter().enumerate() {
                let (name, result, loads) = match *source {
                    EnvelopeSource::Case(index) => {
                        let def = edit.load_cases().get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' references case {index}, \
                                 which is not in the model",
                                envelope.name
                            )
                        })?;
                        let result = solved
                            .cases
                            .get(index)
                            .ok_or_else(|| {
                                format!(
                                    "internal error: envelope '{}' case source {index} \
                                     was not solved",
                                    envelope.name
                                )
                            })?
                            .result
                            .clone();
                        (
                            def.name.clone(),
                            result,
                            MemberLoadSet::from_case(edit, def.id),
                        )
                    }
                    EnvelopeSource::Combination(index) => {
                        let (id, _) = combo_models.get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' references combination \
                                 {index}, which is not in the model",
                                envelope.name
                            )
                        })?;
                        let def = edit.combination(*id).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' combination source {index} \
                                 has no definition",
                                envelope.name
                            )
                        })?;
                        let result = solved
                            .combinations
                            .get(index)
                            .ok_or_else(|| {
                                format!(
                                    "internal error: envelope '{}' combination source \
                                     {index} was not solved",
                                    envelope.name
                                )
                            })?
                            .result
                            .clone();
                        let terms: Vec<(LoadCaseId, f64)> =
                            def.terms.iter().map(|t| (t.case, t.factor)).collect();
                        (
                            def.name.clone(),
                            result,
                            MemberLoadSet::from_terms(edit, &terms),
                        )
                    }
                };
                sources.push(EnvelopeDiagramSource {
                    index: slot,
                    name,
                    result,
                    loads,
                });
            }
            envelope_diagrams.push(Arc::new(EnvelopeDiagramData { sources }));
        }

        // Zip the solved results back onto the model's own case/combination
        // definitions.  The prepared solve preserves the requested order, so
        // `solved.cases` pairs with `edit.load_cases()` and
        // `solved.combinations` with the **linear** combinations in order.
        let cases: Vec<CaseResult> = solved
            .cases
            .into_iter()
            .zip(edit.load_cases())
            .map(|(solved_case, def)| {
                let shell_von_mises = compute_von_mises_field(&frame, &solved_case.result);
                CaseResult {
                    case: def.id,
                    name: def.name.clone(),
                    result: solved_case.result,
                    loads: MemberLoadSet::from_case(edit, def.id),
                    shell_von_mises,
                }
            })
            .collect();

        let mut linear_iter = solved.combinations.into_iter();
        let mut envelope_iter = envelope_results.into_iter();
        let mut diagram_iter = envelope_diagrams.into_iter();
        let combinations: Vec<ComboResult> = edit
            .combinations()
            .iter()
            .map(|def| -> Result<ComboResult, String> {
                match def.kind {
                    CombinationKind::Linear => {
                        let solved_combo = linear_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: linear combination '{}' was not solved",
                                def.name
                            )
                        })?;
                        let shell_von_mises = compute_von_mises_field(&frame, &solved_combo.result);
                        Ok(ComboResult {
                            combination: def.id,
                            name: def.name.clone(),
                            kind: def.kind,
                            result: solved_combo.result,
                            // The combination's diagrams are sampled with its
                            // **effective** loads (`Σ factor · case`), never the
                            // active editing case's.
                            loads: MemberLoadSet::from_terms(
                                edit,
                                &def.terms
                                    .iter()
                                    .map(|t| (t.case, t.factor))
                                    .collect::<Vec<_>>(),
                            ),
                            envelope: None,
                            shell_von_mises,
                        })
                    }
                    CombinationKind::Envelope => {
                        let solved_envelope = envelope_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: envelope combination '{}' was not solved",
                                def.name
                            )
                        })?;
                        let diagrams = diagram_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: envelope combination '{}' has no retained sources",
                                def.name
                            )
                        })?;
                        let shell_von_mises = compute_von_mises_field(&frame, &solved_envelope.max);
                        Ok(ComboResult {
                            combination: def.id,
                            name: def.name.clone(),
                            kind: def.kind,
                            // The maximum is what every existing consumer
                            // reads; the label says `(max)` and the minimum
                            // travels alongside in `envelope`.
                            result: solved_envelope.max,
                            // An envelope has no single effective load set; the
                            // sampler gets its retained sources instead.
                            loads: MemberLoadSet::default(),
                            envelope: Some(EnvelopePayload {
                                min: solved_envelope.min,
                                governing_max: solved_envelope.governing_max,
                                governing_min: solved_envelope.governing_min,
                                diagrams,
                            }),
                            shell_von_mises,
                        })
                    }
                }
            })
            .collect::<Result<Vec<_>, _>>()?;

        self.analysis = Some(AnalysisResult::new(
            cases,
            combinations,
            revision,
            backend,
            AnalysisKind::Static,
        ));
        self.fixup_result_selection();
        Ok(())
    }

    /// Run a **staged-construction** analysis.
    ///
    /// For each construction stage the stiffness matrix is re-assembled with
    /// only that stage's active members, re-factorised, and the stage's load
    /// cases are solved.  Each `(stage, case)` pair produces an incremental
    /// `CaseResult`; the caller can sum them to get accumulated displacements.
    /// For a linear-elastic model the sum of all stages' incremental results
    /// equals a single static solve with all members active.
    fn run_construction_stage_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;

        let stages = edit.construction_stages();
        if stages.is_empty() {
            return Err("No construction stages defined — add stages with active \
                        members and load cases first"
                .into());
        }

        let mut stage_results = Vec::with_capacity(stages.len());
        for stage in stages {
            if stage.active_members.is_empty() {
                return Err(format!(
                    "construction stage '{}' has no active members",
                    stage.name
                ));
            }
            if stage.load_cases.is_empty() {
                return Err(format!(
                    "construction stage '{}' has no load cases",
                    stage.name
                ));
            }

            let mut case_results = Vec::with_capacity(stage.load_cases.len());
            for &case_id in &stage.load_cases {
                let case_def = edit.load_case(case_id).ok_or_else(|| {
                    format!(
                        "construction stage '{}' references missing load case #{}",
                        stage.name, case_id.0
                    )
                })?;

                let frame = edit
                    .to_frame_model_for_stage(stage.id, case_id)
                    .map_err(|e| e.message())?;
                let solved = frame.solve().map_err(|e| format!("{e}"))?;

                case_results.push(CaseResult {
                    case: case_id,
                    name: case_def.name.clone(),
                    result: solved,
                    loads: MemberLoadSet::from_case(edit, case_id),
                    shell_von_mises: None,
                });
            }

            stage_results.push(StageResult {
                stage: stage.id,
                name: stage.name.clone(),
                cases: case_results,
            });
        }

        self.analysis = Some(AnalysisResult::new_construction_stage(
            stage_results,
            revision,
            backend,
        ));
        self.fixup_result_selection();
        Ok(())
    }

    /// Run a **P-Delta** (geometric-stiffness) static analysis.
    ///
    /// Each load case is solved with [`FrameModel3D::solve_p_delta`]: a
    /// reference static solve recovers member axial forces, the geometric
    /// stiffness `K_g` is assembled from them, and `(K + K_g)·u = f` is
    /// solved.  Linear combinations superpose the per-case P-Delta results
    /// via [`FrameAnalysisResult3D::superpose`]; envelopes are computed from
    /// the pre-solved case/combination results via
    /// [`FrameEnvelopeResult3D::from_results`].
    ///
    /// Unlike [`run_static_analysis`](Self::run_static_analysis), each case
    /// builds and factorises its own `(K + K_g)` — there is no single
    /// factorisation shared across cases, because `K_g` depends on the
    /// axial forces from each case's reference solve.
    fn run_p_delta_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;

        // Validate the load combinations up-front (same checks as static).
        for combo in edit.combinations() {
            match combo.kind {
                CombinationKind::Linear => {
                    let missing = edit.dangling_combination_cases(combo.id);
                    if !missing.is_empty() {
                        let ids: Vec<String> =
                            missing.iter().map(|m| format!("#{}", m.0)).collect();
                        return Err(format!(
                            "load combination '{}' references missing load case(s): {}",
                            combo.name,
                            ids.join(", ")
                        ));
                    }
                    if combo.terms.is_empty() {
                        return Err(format!(
                            "load combination '{}' has no terms defined",
                            combo.name
                        ));
                    }
                }
                CombinationKind::Envelope => {
                    edit.validate_combination(combo).map_err(|e| e.message())?;
                }
            }
        }

        // Build the load-case / combination / envelope definitions once,
        // mirroring the static path.  The stiffness model built here is only
        // used for its topology (nodes, members, connectivity); each P-Delta
        // case rebuilds its own model with the correct loads.
        let base_case = edit
            .load_cases()
            .first()
            .ok_or("The model has no load cases")?
            .id;
        let frame = edit
            .to_frame_model_for_case(base_case)
            .map_err(|e| e.message())?;
        let case_models = model_bridge::frame_load_cases(edit, &frame).map_err(|e| e.message())?;
        let combo_models =
            model_bridge::frame_load_combinations(edit, &case_models).map_err(|e| e.message())?;
        let envelope_models = model_bridge::frame_envelopes(edit, &case_models, &combo_models)
            .map_err(|e| e.message())?;
        let load_combos: Vec<FrameLoadCombination3D> =
            combo_models.iter().map(|(_, c)| c.clone()).collect();

        // P-Delta per case: build a fresh model with that case's loads and
        // solve.  to_frame_model_for_case applies nodal forces, member loads,
        // shell pressures, solid body loads and self-weight for the case,
        // matching what frame_load_cases puts into the FrameLoadCase3D.
        let mut case_results: Vec<FrameAnalysisResult3D> = Vec::with_capacity(case_models.len());
        for (case_id, _) in &case_models {
            let model = edit
                .to_frame_model_for_case(*case_id)
                .map_err(|e| e.message())?;
            let result = model.solve_p_delta().map_err(|e| format!("{e}"))?;
            case_results.push(result);
        }

        // Linear combinations: superpose the per-case P-Delta results.
        // Linear P-Delta is not strictly superposable (K_g depends on the
        // loads), but superposition of per-case P-Delta results is the
        // standard engineering practice for linear P-Delta with load
        // combinations, and matches what commercial software does for
        // "linear P-Delta" analysis.
        let mut combo_results: Vec<FrameAnalysisResult3D> = Vec::with_capacity(load_combos.len());
        for combo in &load_combos {
            let terms: Vec<(&FrameAnalysisResult3D, f64)> = combo
                .terms
                .iter()
                .map(|(case_idx, factor)| (&case_results[*case_idx], *factor))
                .collect();
            let result = FrameAnalysisResult3D::superpose(&terms).map_err(|e| format!("{e}"))?;
            combo_results.push(result);
        }

        // Envelopes: compute from the pre-solved P-Delta case/combination
        // results, without any additional factorisation.
        let mut envelope_results = Vec::with_capacity(envelope_models.len());
        for (_, envelope) in &envelope_models {
            let mut source_results = Vec::with_capacity(envelope.sources.len());
            for source in &envelope.sources {
                let result = match *source {
                    EnvelopeSource::Case(index) => case_results
                        .get(index)
                        .ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' case source {index} was not solved",
                                envelope.name
                            )
                        })?
                        .clone(),
                    EnvelopeSource::Combination(index) => combo_results
                        .get(index)
                        .ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' combination source {index} \
                                 was not solved",
                                envelope.name
                            )
                        })?
                        .clone(),
                };
                source_results.push(result);
            }
            envelope_results.push(
                FrameEnvelopeResult3D::from_results(envelope, &source_results)
                    .map_err(|e| format!("{e}"))?,
            );
        }

        // Retain each source's solved result and resolved loads for the
        // per-position diagram sampler (same as static).
        let mut envelope_diagrams = Vec::with_capacity(envelope_models.len());
        for (_, envelope) in &envelope_models {
            let mut sources = Vec::with_capacity(envelope.sources.len());
            for (slot, source) in envelope.sources.iter().enumerate() {
                let (name, result, loads) = match *source {
                    EnvelopeSource::Case(index) => {
                        let def = edit.load_cases().get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' references case {index}, \
                                 which is not in the model",
                                envelope.name
                            )
                        })?;
                        let result = case_results.get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' case source {index} \
                                 was not solved",
                                envelope.name
                            )
                        })?;
                        (
                            def.name.clone(),
                            result.clone(),
                            MemberLoadSet::from_case(edit, def.id),
                        )
                    }
                    EnvelopeSource::Combination(index) => {
                        let (id, _) = combo_models.get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' references combination \
                                 {index}, which is not in the model",
                                envelope.name
                            )
                        })?;
                        let def = edit.combination(*id).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' combination source {index} \
                                 has no definition",
                                envelope.name
                            )
                        })?;
                        let result = combo_results.get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' combination source \
                                 {index} was not solved",
                                envelope.name
                            )
                        })?;
                        let terms: Vec<(LoadCaseId, f64)> =
                            def.terms.iter().map(|t| (t.case, t.factor)).collect();
                        (
                            def.name.clone(),
                            result.clone(),
                            MemberLoadSet::from_terms(edit, &terms),
                        )
                    }
                };
                sources.push(EnvelopeDiagramSource {
                    index: slot,
                    name,
                    result,
                    loads,
                });
            }
            envelope_diagrams.push(Arc::new(EnvelopeDiagramData { sources }));
        }

        // Zip the solved results back onto the model's own case/combination
        // definitions (same as static, but tagged StaticWithPDelta).
        let cases: Vec<CaseResult> = case_results
            .into_iter()
            .zip(edit.load_cases())
            .map(|(result, def)| {
                let shell_von_mises = compute_von_mises_field(&frame, &result);
                CaseResult {
                    case: def.id,
                    name: def.name.clone(),
                    result,
                    loads: MemberLoadSet::from_case(edit, def.id),
                    shell_von_mises,
                }
            })
            .collect();

        let mut combo_iter = combo_results.into_iter();
        let mut envelope_iter = envelope_results.into_iter();
        let mut diagram_iter = envelope_diagrams.into_iter();
        let combinations: Vec<ComboResult> = edit
            .combinations()
            .iter()
            .map(|def| -> Result<ComboResult, String> {
                match def.kind {
                    CombinationKind::Linear => {
                        let result = combo_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: linear combination '{}' was not solved",
                                def.name
                            )
                        })?;
                        let shell_von_mises = compute_von_mises_field(&frame, &result);
                        Ok(ComboResult {
                            combination: def.id,
                            name: def.name.clone(),
                            kind: def.kind,
                            result,
                            loads: MemberLoadSet::from_terms(
                                edit,
                                &def.terms
                                    .iter()
                                    .map(|t| (t.case, t.factor))
                                    .collect::<Vec<_>>(),
                            ),
                            envelope: None,
                            shell_von_mises,
                        })
                    }
                    CombinationKind::Envelope => {
                        let solved_envelope = envelope_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: envelope combination '{}' was not solved",
                                def.name
                            )
                        })?;
                        let diagrams = diagram_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: envelope combination '{}' has no retained sources",
                                def.name
                            )
                        })?;
                        let shell_von_mises = compute_von_mises_field(&frame, &solved_envelope.max);
                        Ok(ComboResult {
                            combination: def.id,
                            name: def.name.clone(),
                            kind: def.kind,
                            result: solved_envelope.max,
                            loads: MemberLoadSet::default(),
                            envelope: Some(EnvelopePayload {
                                min: solved_envelope.min,
                                governing_max: solved_envelope.governing_max,
                                governing_min: solved_envelope.governing_min,
                                diagrams,
                            }),
                            shell_von_mises,
                        })
                    }
                }
            })
            .collect::<Result<Vec<_>, _>>()?;

        self.analysis = Some(AnalysisResult::new(
            cases,
            combinations,
            revision,
            backend,
            AnalysisKind::StaticWithPDelta,
        ));
        self.fixup_result_selection();
        Ok(())
    }

    /// Iterative P-Delta (geometrically nonlinear static) analysis.
    ///
    /// Like [`run_p_delta_analysis`](Self::run_p_delta_analysis) but updates
    /// `K_g` each iteration until the displacements converge, giving a tighter
    /// approximation to the true geometrically nonlinear response.
    fn run_nonlinear_static_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;

        for combo in edit.combinations() {
            match combo.kind {
                CombinationKind::Linear => {
                    let missing = edit.dangling_combination_cases(combo.id);
                    if !missing.is_empty() {
                        let ids: Vec<String> =
                            missing.iter().map(|m| format!("#{}", m.0)).collect();
                        return Err(format!(
                            "load combination '{}' references missing load case(s): {}",
                            combo.name,
                            ids.join(", ")
                        ));
                    }
                    if combo.terms.is_empty() {
                        return Err(format!(
                            "load combination '{}' has no terms defined",
                            combo.name
                        ));
                    }
                }
                CombinationKind::Envelope => {
                    edit.validate_combination(combo).map_err(|e| e.message())?;
                }
            }
        }

        let base_case = edit
            .load_cases()
            .first()
            .ok_or("The model has no load cases")?
            .id;
        let frame = edit
            .to_frame_model_for_case(base_case)
            .map_err(|e| e.message())?;
        let case_models = model_bridge::frame_load_cases(edit, &frame).map_err(|e| e.message())?;
        let combo_models =
            model_bridge::frame_load_combinations(edit, &case_models).map_err(|e| e.message())?;
        let envelope_models = model_bridge::frame_envelopes(edit, &case_models, &combo_models)
            .map_err(|e| e.message())?;
        let load_combos: Vec<FrameLoadCombination3D> =
            combo_models.iter().map(|(_, c)| c.clone()).collect();

        let input = PDeltaIterativeInput::new(
            self.nonlinear_max_iterations,
            self.nonlinear_tolerance,
        );

        // Iterative P-Delta per case.
        let mut case_results: Vec<FrameAnalysisResult3D> = Vec::with_capacity(case_models.len());
        let mut nonlinear_summaries: Vec<NonlinearCaseSummary> = Vec::with_capacity(case_models.len());
        for (case_id, _) in &case_models {
            let model = edit
                .to_frame_model_for_case(*case_id)
                .map_err(|e| e.message())?;
            let iter_result = model
                .solve_p_delta_iterative(&input)
                .map_err(|e| format!("{e}"))?;
            let case_name = edit
                .load_cases()
                .iter()
                .find(|c| c.id == *case_id)
                .map(|c| c.name.clone())
                .unwrap_or_default();
            nonlinear_summaries.push(NonlinearCaseSummary {
                case_id: *case_id,
                case_name,
                iterations: iter_result.iterations,
                converged: iter_result.converged,
                convergence_history: iter_result.convergence_history,
            });
            case_results.push(iter_result.result);
        }

        // Combinations: superpose per-case results (same caveat as P-Delta).
        let mut combo_results: Vec<FrameAnalysisResult3D> = Vec::with_capacity(load_combos.len());
        for combo in &load_combos {
            let terms: Vec<(&FrameAnalysisResult3D, f64)> = combo
                .terms
                .iter()
                .map(|(case_idx, factor)| (&case_results[*case_idx], *factor))
                .collect();
            let result = FrameAnalysisResult3D::superpose(&terms).map_err(|e| format!("{e}"))?;
            combo_results.push(result);
        }

        // Envelopes.
        let mut envelope_results = Vec::with_capacity(envelope_models.len());
        for (_, envelope) in &envelope_models {
            let mut source_results = Vec::with_capacity(envelope.sources.len());
            for source in &envelope.sources {
                let result = match *source {
                    EnvelopeSource::Case(index) => case_results
                        .get(index)
                        .ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' case source {index} was not solved",
                                envelope.name
                            )
                        })?
                        .clone(),
                    EnvelopeSource::Combination(index) => combo_results
                        .get(index)
                        .ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' combination source {index} \
                                 was not solved",
                                envelope.name
                            )
                        })?
                        .clone(),
                };
                source_results.push(result);
            }
            envelope_results.push(
                FrameEnvelopeResult3D::from_results(envelope, &source_results)
                    .map_err(|e| format!("{e}"))?,
            );
        }

        let mut envelope_diagrams = Vec::with_capacity(envelope_models.len());
        for (_, envelope) in &envelope_models {
            let mut sources = Vec::with_capacity(envelope.sources.len());
            for (slot, source) in envelope.sources.iter().enumerate() {
                let (name, result, loads) = match *source {
                    EnvelopeSource::Case(index) => {
                        let def = edit.load_cases().get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' references case {index}, \
                                 which is not in the model",
                                envelope.name
                            )
                        })?;
                        let result = case_results.get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' case source {index} \
                                 was not solved",
                                envelope.name
                            )
                        })?;
                        (
                            def.name.clone(),
                            result.clone(),
                            MemberLoadSet::from_case(edit, def.id),
                        )
                    }
                    EnvelopeSource::Combination(index) => {
                        let (id, _) = combo_models.get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' references combination \
                                 {index}, which is not in the model",
                                envelope.name
                            )
                        })?;
                        let def = edit.combination(*id).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' combination source {index} \
                                 has no definition",
                                envelope.name
                            )
                        })?;
                        let result = combo_results.get(index).ok_or_else(|| {
                            format!(
                                "internal error: envelope '{}' combination source \
                                 {index} was not solved",
                                envelope.name
                            )
                        })?;
                        let terms: Vec<(LoadCaseId, f64)> =
                            def.terms.iter().map(|t| (t.case, t.factor)).collect();
                        (
                            def.name.clone(),
                            result.clone(),
                            MemberLoadSet::from_terms(edit, &terms),
                        )
                    }
                };
                sources.push(EnvelopeDiagramSource {
                    index: slot,
                    name,
                    result,
                    loads,
                });
            }
            envelope_diagrams.push(Arc::new(EnvelopeDiagramData { sources }));
        }

        let cases: Vec<CaseResult> = case_results
            .into_iter()
            .zip(edit.load_cases())
            .map(|(result, def)| {
                let shell_von_mises = compute_von_mises_field(&frame, &result);
                CaseResult {
                    case: def.id,
                    name: def.name.clone(),
                    result,
                    loads: MemberLoadSet::from_case(edit, def.id),
                    shell_von_mises,
                }
            })
            .collect();

        let mut combo_iter = combo_results.into_iter();
        let mut envelope_iter = envelope_results.into_iter();
        let mut diagram_iter = envelope_diagrams.into_iter();
        let combinations: Vec<ComboResult> = edit
            .combinations()
            .iter()
            .map(|def| -> Result<ComboResult, String> {
                match def.kind {
                    CombinationKind::Linear => {
                        let result = combo_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: linear combination '{}' was not solved",
                                def.name
                            )
                        })?;
                        let shell_von_mises = compute_von_mises_field(&frame, &result);
                        Ok(ComboResult {
                            combination: def.id,
                            name: def.name.clone(),
                            kind: def.kind,
                            result,
                            loads: MemberLoadSet::from_terms(
                                edit,
                                &def.terms
                                    .iter()
                                    .map(|t| (t.case, t.factor))
                                    .collect::<Vec<_>>(),
                            ),
                            envelope: None,
                            shell_von_mises,
                        })
                    }
                    CombinationKind::Envelope => {
                        let solved_envelope = envelope_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: envelope combination '{}' was not solved",
                                def.name
                            )
                        })?;
                        let diagrams = diagram_iter.next().ok_or_else(|| {
                            format!(
                                "internal error: envelope combination '{}' has no retained sources",
                                def.name
                            )
                        })?;
                        let shell_von_mises = compute_von_mises_field(&frame, &solved_envelope.max);
                        Ok(ComboResult {
                            combination: def.id,
                            name: def.name.clone(),
                            kind: def.kind,
                            result: solved_envelope.max,
                            loads: MemberLoadSet::default(),
                            envelope: Some(EnvelopePayload {
                                min: solved_envelope.min,
                                governing_max: solved_envelope.governing_max,
                                governing_min: solved_envelope.governing_min,
                                diagrams,
                            }),
                            shell_von_mises,
                        })
                    }
                }
            })
            .collect::<Result<Vec<_>, _>>()?;

        let mut result = AnalysisResult::new(
            cases,
            combinations,
            revision,
            backend,
            AnalysisKind::NonlinearStatic,
        );
        result.nonlinear = nonlinear_summaries;
        self.analysis = Some(result);
        self.fixup_result_selection();
        Ok(())
    }
    ///
    /// Mass comes from each member's `density × area` (the same mass used by
    /// self weight); `n_modes` shapes are computed and stored as one result
    /// "case" per mode, with zero reactions and end forces.  The existing
    /// deformed/displacement view then renders the selected mode shape.
    fn run_modal_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;
        let n_modes = self.n_modes.max(1);

        let mut frame_model = edit.to_frame_model().map_err(|e| e.message())?;
        for (mi, member) in edit.members().iter().enumerate() {
            let mass_per_length = member.density * member.section.area();
            frame_model
                .set_member_mass_per_length(mi, mass_per_length)
                .map_err(|e| format!("{e}"))?;
        }

        let modal = frame_model.modal(n_modes).map_err(|e| format!("{e}"))?;
        let shapes = (0..modal.len()).filter_map(|k| {
            let shape = modal.mode_shape(k)?.to_vec();
            let frequency = modal.frequency(k).unwrap_or(0.0);
            Some((format!("Mode {} (f = {frequency:.4} Hz)", k + 1), shape))
        });
        let cases = mode_cases_from_shapes(&frame_model, shapes);
        self.analysis = Some(AnalysisResult::new(
            cases,
            Vec::new(),
            revision,
            backend,
            AnalysisKind::Modal,
        ));
        self.fixup_result_selection();
        Ok(())
    }

    /// Elastic (linear / Euler) buckling analysis of the **active** load case.
    ///
    /// The active case supplies the reference axial forces; `n_modes` critical
    /// load factors are computed and stored as one result "case" per mode.
    /// A model with no compressive axial force has no critical load (the
    /// solver reports an error), which is surfaced rather than faked.
    fn run_buckling_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;
        let n_modes = self.n_modes.max(1);
        let case = edit.active_case();

        let frame_model = edit
            .to_frame_model_for_case(case)
            .map_err(|e| e.message())?;
        let buckling = frame_model.buckling(n_modes).map_err(|e| format!("{e}"))?;
        let shapes = (0..buckling.len()).filter_map(|k| {
            let shape = buckling.mode_shape(k)?.to_vec();
            let factor = buckling.load_factor(k).unwrap_or(0.0);
            Some((format!("Mode {} (\u{03bb} = {factor:.4})", k + 1), shape))
        });
        let cases = mode_cases_from_shapes(&frame_model, shapes);
        let mut analysis = AnalysisResult::new(
            cases,
            Vec::new(),
            revision,
            backend,
            AnalysisKind::Buckling,
        );
        analysis.buckling = Some(buckling);
        self.analysis = Some(analysis);
        self.fixup_result_selection();
        Ok(())
    }

    /// Response-spectrum analysis of the design spectrum in one direction.
    ///
    /// Mass comes from each member's `density × area`; the peak modal
    /// responses of `n_modes` modes are combined per
    /// [`spectral_combination`](Self::spectral_combination).  The single
    /// combined displacement field is stored as the sole result "case".
    fn run_response_spectrum_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;
        let n_modes = self.n_modes.max(1);
        let axis = self.spectral_axis;
        let combination = self.spectral_combination;
        let cqc_damping = self.cqc_damping;

        let spectrum =
            ResponseSpectrum::new(self.spectrum_points.clone()).map_err(|e| format!("{e}"))?;

        let mut frame_model = edit.to_frame_model().map_err(|e| e.message())?;
        for (mi, member) in edit.members().iter().enumerate() {
            let mass_per_length = member.density * member.section.area();
            frame_model
                .set_member_mass_per_length(mi, mass_per_length)
                .map_err(|e| format!("{e}"))?;
        }

        let result = frame_model
            .response_spectrum(
                &axis.to_direction(),
                &spectrum,
                combination.to_combination(cqc_damping),
                n_modes,
            )
            .map_err(|e| format!("{e}"))?;

        let name = format!(
            "Response Spectrum {} ({})",
            axis.label(),
            combination.label()
        );
        let cases = mode_cases_from_shapes(
            &frame_model,
            std::iter::once((name, result.displacements.clone())),
        );
        let mut analysis = AnalysisResult::new(
            cases,
            Vec::new(),
            revision,
            backend,
            AnalysisKind::ResponseSpectrum,
        );
        analysis.response_spectrum = Some(result);
        self.analysis = Some(analysis);
        self.fixup_result_selection();
        Ok(())
    }

    /// Tension-only (cable) analysis via active-set iteration.
    ///
    /// All frame members are treated as axial-only tension elements.  The
    /// active load case's nodal loads are applied; supports contribute
    /// translational restraints only (rotations are irrelevant for a 3-DOF
    /// cable model).  The result is stored via [`AnalysisResult::new_cable`].
    fn run_cable_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;
        let case = edit.active_case();

        let mut cable_model = CableModel::new();
        cable_model.set_solver(backend.to_selection());
        cable_model.set_max_iterations(self.cable_max_iterations);

        // Nodes — add in edit-model order so indices align.
        for n in edit.nodes() {
            cable_model
                .add_node(n.x, n.y, n.z)
                .map_err(|e| format!("{e}"))?;
        }

        // Cables — one per member, using E and area from the baked section.
        for m in edit.members() {
            let i = edit
                .node_index(m.node_i)
                .ok_or("member references a missing node")?;
            let j = edit
                .node_index(m.node_j)
                .ok_or("member references a missing node")?;
            let e = m.section.E();
            let area = m.section.area();
            if !e.is_finite() || e <= 0.0 {
                return Err(format!("member has invalid Young's modulus: {e}"));
            }
            if !area.is_finite() || area <= 0.0 {
                return Err(format!("member has invalid cross-sectional area: {area}"));
            }
            cable_model
                .add_cable(i, j, e, area)
                .map_err(|e| format!("{e}"))?;
        }

        // Restraints — translational DOFs only (cable model is 3-DOF per node).
        for (node_id, spec) in edit.supports() {
            let idx = edit
                .node_index(*node_id)
                .ok_or("support references a missing node")?;
            let ux = spec.dof(structural_analysis::Dof3D::Ux);
            let uy = spec.dof(structural_analysis::Dof3D::Uy);
            let uz = spec.dof(structural_analysis::Dof3D::Uz);
            if ux.is_some() {
                cable_model
                    .fix(idx, [true, false, false])
                    .map_err(|e| format!("{e}"))?;
            }
            if uy.is_some() {
                cable_model
                    .fix(idx, [false, true, false])
                    .map_err(|e| format!("{e}"))?;
            }
            if uz.is_some() {
                cable_model
                    .fix(idx, [false, false, true])
                    .map_err(|e| format!("{e}"))?;
            }
        }

        // Nodal loads from the active load case.
        for (node_id, load) in edit.nodal_loads_in(case) {
            let idx = edit
                .node_index(node_id)
                .ok_or("nodal load references a missing node")?;
            cable_model
                .nodal_load(idx, load.fx, load.fy, load.fz)
                .map_err(|e| format!("{e}"))?;
        }

        let result = cable_model.solve().map_err(|e| format!("{e}"))?;
        self.analysis = Some(AnalysisResult::new_cable(result, revision, backend));
        self.fixup_result_selection();
        Ok(())
    }

    /// The tension-only cable result, or `None` when results are stale or
    /// the current analysis is not a cable analysis.
    pub fn cable_result(&self) -> Option<&CableAnalysisResult> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        self.analysis.as_ref()?.cable_result()
    }

    /// Time-history (transient dynamic) analysis via Newmark-β direct
    /// integration.
    ///
    /// Mass comes from each member's `density × area`; a synthetic ground
    /// motion is generated from the project's PGA, dominant frequency, and
    /// duration.  Rayleigh damping is computed from the first two natural
    /// frequencies and the specified damping ratio.  The peak displacement
    /// field is stored as a pseudo-case for viewport visualisation; the full
    /// time history is stored in [`AnalysisResult::time_history`].
    fn run_time_history_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;

        let mut frame_model = edit.to_frame_model().map_err(|e| e.message())?;
        for (mi, member) in edit.members().iter().enumerate() {
            let mass_per_length = member.density * member.section.area();
            frame_model
                .set_member_mass_per_length(mi, mass_per_length)
                .map_err(|e| format!("{e}"))?;
        }

        let dir = match self.th_direction {
            SpectralAxis::X => 0,
            SpectralAxis::Y => 1,
            SpectralAxis::Z => 2,
        };

        let gm = GroundMotion::synthetic(
            self.th_pga,
            self.th_dt,
            self.th_total_time,
            self.th_dominant_freq,
            dir,
        );

        // Compute Rayleigh damping from the first two modal frequencies.
        let damping = if self.th_damping_ratio > 0.0 {
            match frame_model.modal(2) {
                Ok(mr) if mr.len() >= 2 => {
                    let f1 = mr.frequency(0).unwrap_or(0.0);
                    let f2 = mr.frequency(1).unwrap_or(0.0);
                    let w1 = 2.0 * std::f64::consts::PI * f1;
                    let w2 = 2.0 * std::f64::consts::PI * f2;
                    if w1 > 0.0 && w2 > 0.0 && (w1 - w2).abs() > 1e-12 {
                        RayleighDamping::from_two_modes(
                            w1,
                            self.th_damping_ratio,
                            w2,
                            self.th_damping_ratio,
                        )
                        .unwrap_or(RayleighDamping::NONE)
                    } else {
                        RayleighDamping::NONE
                    }
                }
                _ => RayleighDamping::NONE,
            }
        } else {
            RayleighDamping::NONE
        };

        let th_result = solve_time_history(
            &frame_model,
            &gm,
            &damping,
            0.25,
            0.5,
            Some(self.th_dt),
        )
        .map_err(|e| format!("{e}"))?;

        // Build a pseudo-case from the peak displacement step for the viewport.
        let n_nodes = frame_model.n_nodes();
        let peak_step = (0..th_result.n_steps + 1)
            .map(|s| {
                th_result.nodal_displacements[s]
                    .iter()
                    .map(|d| d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
                    .sum::<f64>()
            })
            .enumerate()
            .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
            .map(|(s, _)| s)
            .unwrap_or(0);

        let mut peak_disp = vec![0.0_f64; 6 * n_nodes];
        for node in 0..n_nodes {
            let d = th_result.nodal_displacements[peak_step][node];
            peak_disp[6 * node + 0] = d[0];
            peak_disp[6 * node + 1] = d[1];
            peak_disp[6 * node + 2] = d[2];
        }

        let name = format!(
            "Time History (PGA = {:.2} m/s\u{00b2}, dir = {}, {:.1} s)",
            th_result.pga,
            self.th_direction.label(),
            th_result.total_time,
        );
        let cases = mode_cases_from_shapes(
            &frame_model,
            std::iter::once((name, peak_disp)),
        );

        let mut result =
            AnalysisResult::new_time_history(th_result, revision, backend);
        result.cases = cases;
        self.analysis = Some(result);
        self.fixup_result_selection();
        Ok(())
    }

    /// Run a steady-state harmonic response sweep.
    ///
    /// The frequency range, step count, and damping ratio come from the
    /// project's harmonic-* fields.  Rayleigh damping is computed from the
    /// first two natural frequencies and the specified damping ratio.  The
    /// active load case provides the force vector.  The peak-amplitude
    /// frequency step is stored as a pseudo-case for viewport visualisation;
    /// the full frequency sweep is stored in [`AnalysisResult::harmonic`].
    fn run_harmonic_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;

        let mut frame_model = edit.to_frame_model().map_err(|e| e.message())?;
        for (mi, member) in edit.members().iter().enumerate() {
            let mass_per_length = member.density * member.section.area();
            frame_model
                .set_member_mass_per_length(mi, mass_per_length)
                .map_err(|e| format!("{e}"))?;
        }

        // Get the active load case as a FrameLoadCase3D.
        let all_cases = model_bridge::frame_load_cases(edit, &frame_model)
            .map_err(|e| e.message())?;
        let active_id = self.active_result_id;
        let lc = all_cases
            .iter()
            .find(|(id, _)| *id == active_id)
            .map(|(_, c)| c.clone())
            .or_else(|| all_cases.first().map(|(_, c)| c.clone()))
            .ok_or("No load cases defined — add a load case first")?;

        // Compute Rayleigh damping from the first two modal frequencies.
        let damping = if self.harmonic_damping_ratio > 0.0 {
            match frame_model.modal(3) {
                Ok(mr) if mr.len() >= 3 => {
                    let f1 = mr.frequency(0).unwrap_or(0.0);
                    let f3 = mr.frequency(2).unwrap_or(0.0);
                    let w1 = 2.0 * std::f64::consts::PI * f1;
                    let w3 = 2.0 * std::f64::consts::PI * f3;
                    if w1 > 0.0 && w3 > 0.0 && (w1 - w3).abs() > 1e-12 {
                        RayleighDamping::from_two_modes(
                            w1,
                            self.harmonic_damping_ratio,
                            w3,
                            self.harmonic_damping_ratio,
                        )
                        .unwrap_or(RayleighDamping::NONE)
                    } else {
                        RayleighDamping::NONE
                    }
                }
                _ => RayleighDamping::NONE,
            }
        } else {
            RayleighDamping::NONE
        };

        let input = HarmonicResponseInput::new(
            self.harmonic_f_start,
            self.harmonic_f_end,
            self.harmonic_n_steps,
            lc,
        )
        .with_damping(damping);

        let harmonic_result =
            solve_harmonic_response(&frame_model, &input).map_err(|e| format!("{e}"))?;

        // Build a pseudo-case from the peak-amplitude step for the viewport.
        let n_nodes = frame_model.n_nodes();
        let peak_step = (0..harmonic_result.frequencies.len())
            .map(|s| {
                harmonic_result.displacement_amplitudes[s]
                    .iter()
                    .map(|a| a * a)
                    .sum::<f64>()
            })
            .enumerate()
            .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
            .map(|(s, _)| s)
            .unwrap_or(0);

        let mut peak_disp = vec![0.0_f64; 6 * n_nodes];
        for node in 0..n_nodes {
            for dof in 0..6 {
                let idx = 6 * node + dof;
                peak_disp[idx] = harmonic_result.displacements_real[peak_step][idx];
            }
        }

        let name = format!(
            "Harmonic (f = {:.2} Hz, peak amp = {:.3e} m)",
            harmonic_result.frequencies[peak_step],
            harmonic_result.peak_amplitude(),
        );
        let cases = mode_cases_from_shapes(
            &frame_model,
            std::iter::once((name, peak_disp)),
        );

        let mut result = AnalysisResult::new_harmonic(harmonic_result, revision, backend);
        result.cases = cases;
        self.analysis = Some(result);
        self.fixup_result_selection();
        Ok(())
    }

    /// The time-history result, or `None` when results are stale or the
    /// current analysis is not a time-history analysis.
    pub fn time_history_result(&self) -> Option<&TimeHistoryResult> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        self.analysis.as_ref()?.time_history_result()
    }

    /// The harmonic-response result, or `None` when results are stale or the
    /// current analysis is not a harmonic analysis.
    pub fn harmonic_result(&self) -> Option<&HarmonicResponseResult3D> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        self.analysis.as_ref()?.harmonic_result()
    }

    /// Per-case nonlinear (iterative P-Delta) summaries, or empty when
    /// results are stale or the current analysis is not a nonlinear static
    /// analysis.
    pub fn nonlinear_summary(&self) -> &[NonlinearCaseSummary] {
        if self.analysis_status() != AnalysisStatus::Current {
            return &[];
        }
        self.analysis.as_ref().map(|a| a.nonlinear_summary()).unwrap_or(&[])
    }

    /// The response-spectrum result, or `None` when results are stale or the
    /// current analysis is not a response-spectrum analysis.
    pub fn response_spectrum_result(&self) -> Option<&ResponseSpectrumResult3D> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        self.analysis.as_ref()?.response_spectrum_result()
    }

    /// The buckling result, or `None` when results are stale or the
    /// current analysis is not a buckling analysis.
    pub fn buckling_result(&self) -> Option<&BucklingResult3D> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        self.analysis.as_ref()?.buckling_result()
    }

    /// Nonlinear static pushover analysis with plastic-hinge tracking.
    ///
    /// A lateral load pattern (uniform, triangular, or modal-proportional)
    /// is applied and scaled incrementally.  At each step the member with
    /// the highest `|M|/Mp` ratio forms a plastic hinge (rotational DOF
    /// released), and the structure is re-solved.  The pushover curve
    /// (base shear vs. roof displacement) and hinge sequence are stored in
    /// [`AnalysisResult::pushover`]; the final deformed shape is stored as a
    /// pseudo-case for viewport visualisation.
    fn run_pushover_analysis(&mut self) -> Result<(), String> {
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let revision = edit.revision();
        let backend = self.solver_backend;

        let mut frame_model = edit.to_frame_model().map_err(|e| e.message())?;
        for (mi, member) in edit.members().iter().enumerate() {
            let mass_per_length = member.density * member.section.area();
            frame_model
                .set_member_mass_per_length(mi, mass_per_length)
                .map_err(|e| format!("{e}"))?;
        }

        let dir = match self.pushover_direction {
            SpectralAxis::X => 0,
            SpectralAxis::Y => 1,
            SpectralAxis::Z => 2,
        };

        let params = PushoverParams {
            pattern: self.pushover_pattern,
            direction: dir,
            target_displacement: self.pushover_target_disp,
            max_steps: self.pushover_max_steps,
            yield_strength: self.steel_fy,
        };

        let po_result =
            solve_pushover(&frame_model, &params).map_err(|e| format!("{e}"))?;

        // Build a pseudo-case from the final displacement field for the viewport.
        let n_nodes = frame_model.n_nodes();
        let mut final_disp = vec![0.0_f64; 6 * n_nodes];
        for node in 0..n_nodes {
            let d = po_result.final_displacements[node];
            final_disp[6 * node + 0] = d[0];
            final_disp[6 * node + 1] = d[1];
            final_disp[6 * node + 2] = d[2];
        }

        let name = format!(
            "Pushover ({}, dir = {}, {} hinges{})",
            self.pushover_pattern.label(),
            self.pushover_direction.label(),
            po_result.n_hinges,
            if po_result.collapsed { ", collapsed" } else { "" },
        );
        let cases = mode_cases_from_shapes(
            &frame_model,
            std::iter::once((name, final_disp)),
        );

        let mut result = AnalysisResult::new_pushover(po_result, revision, backend);
        result.cases = cases;
        self.analysis = Some(result);
        self.fixup_result_selection();
        Ok(())
    }

    /// The pushover result, or `None` when results are stale or the current
    /// analysis is not a pushover analysis.
    pub fn pushover_result(&self) -> Option<&PushoverResult> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        self.analysis.as_ref()?.pushover_result()
    }

    /// Point the display selection at a solved result after a solve.
    ///
    /// If the previously selected case or combination no longer exists in
    /// the fresh result, fall back to the first solved load case.
    fn fixup_result_selection(&mut self) {
        let still_present = match self.active_result_kind {
            ActiveResult::Case => matches!(
                self.analysis.as_ref(),
                Some(a) if a.case_result(self.active_result_id).is_some()
            ),
            ActiveResult::Combination => matches!(
                self.analysis.as_ref(),
                Some(a) if a.combination_result(self.active_result_id).is_some()
            ),
        };
        if !still_present {
            self.active_result_kind = ActiveResult::Case;
            self.active_result_id = self
                .analysis
                .as_ref()
                .and_then(|a| a.cases.first())
                .map(|c| c.case)
                .unwrap_or(LoadCaseId(0));
        }
    }

    /// Replace the current model, preserving the project name.
    ///
    /// Invalidates any existing analysis result (the new model's revision
    /// will not match the prior `solved_revision`).  Does NOT reset the
    /// model's revision — the caller is responsible for ensuring the
    /// revision invariant (e.g. via `ensure_revision_at_least` for
    /// undo/redo).
    pub fn replace_model(&mut self, model: EditModel) {
        self.select_active_case(model.active_case());
        self.model = Some(model);
        self.analysis = None;
        self.last_solve_failed = false;
        self.last_solve_error = None;
    }

    /// Replace the current model as the result of an **in-place edit** (the
    /// new model is a modified copy of the previous one — every `commit_edit`
    /// candidate is).
    ///
    /// Unlike [`replace_model`], a previously-solved result is **retained**
    /// rather than discarded, so the bumped model revision is reported as
    /// [`AnalysisStatus::Stale`] instead of [`AnalysisStatus::NeverSolved`].
    /// The result stays hidden while stale: [`analysis_result`](Self::analysis_result)
    /// still applies Policy A and returns `None` unless the status is
    /// [`AnalysisStatus::Current`].  A model that was never solved has no
    /// result to retain and remains [`AnalysisStatus::NeverSolved`].
    ///
    /// The caller must ensure `model` really is an edit of the current model
    /// (its revision differs), so a retained result is never mistaken for
    /// current.
    pub fn replace_model_after_edit(&mut self, model: EditModel) {
        self.select_active_case(model.active_case());
        self.model = Some(model);
        self.last_solve_failed = false;
        self.last_solve_error = None;
    }

    /// Clear the project to the empty state.
    pub fn clear(&mut self) {
        self.name = "Untitled".to_string();
        self.model = None;
        self.analysis = None;
        self.last_solve_failed = false;
        self.last_solve_error = None;
        self.select_active_case(LoadCaseId(0));
    }

    /// Point the result selection at a load case (None if unsolved is a
    /// no-op — see [set_active_case](Self::set_active_case)).
    fn select_active_case(&mut self, case: LoadCaseId) {
        self.active_result_kind = ActiveResult::Case;
        self.active_result_id = case;
    }
}

// ── Eigen-mode result synthesis ────────────────────────────────────────

/// Build one result "case" per eigen-mode, sharing the model topology.
///
/// Modal and buckling results carry no load-dependent quantities, so the
/// per-mode displacement vector is the mode shape and the reactions and
/// member end forces are zero.  The synthesized [`FrameAnalysisResult3D`] is
/// topology-identical to a static result, so the existing result selector,
/// deformed/displacement viewport and report all work unchanged.
fn mode_cases_from_shapes(
    frame_model: &FrameModel3D,
    shapes: impl Iterator<Item = (String, Vec<f64>)>,
) -> Vec<CaseResult> {
    let n_nodes = frame_model.n_nodes();
    let n_members = frame_model.n_members();
    let n_dof = 6 * n_nodes;
    let node_coords: Vec<(f64, f64, f64)> = (0..n_nodes)
        .filter_map(|i| frame_model.node(i).map(|n| n.coords()))
        .collect();
    let member_nodes: Vec<(usize, usize)> = (0..n_members)
        .filter_map(|i| frame_model.member(i).map(|m| (m.node_i(), m.node_j())))
        .collect();
    let member_ref_vecs: Vec<[f64; 3]> = (0..n_members)
        .filter_map(|i| frame_model.member(i).map(|m| m.ref_vec()))
        .collect();

    shapes
        .enumerate()
        .map(|(k, (name, mut displacements))| {
            displacements.resize(n_dof, 0.0);
            let result = FrameAnalysisResult3D {
                displacements,
                reactions: vec![0.0; n_dof],
                member_end_forces: vec![[0.0; 12]; n_members],
                spring_forces: Vec::new(),
                ground_spring_forces: Vec::new(),
                node_coords: node_coords.clone(),
                member_nodes: member_nodes.clone(),
                member_ref_vecs: member_ref_vecs.clone(),
                constrained_dofs: Vec::new(),
                n_nodes,
                n_members,
            };
            let shell_von_mises = compute_von_mises_field(frame_model, &result);
            CaseResult {
                case: LoadCaseId(k as u32),
                name,
                result,
                // Eigen/response results carry no applied member loads (their
                // diagrams are not load-driven), so the sampler gets an empty
                // set rather than the active editing case's.
                loads: MemberLoadSet::empty(n_members),
                shell_von_mises,
            }
        })
        .collect()
}

// ── Model / result summaries ───────────────────────────────────────────

/// Read-only counts and validity warnings for the model, as shown in the
/// Analysis job panel.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ModelSummary {
    pub n_nodes: usize,
    pub n_members: usize,
    /// Total degrees of freedom (`6 × nodes`).
    pub total_dof: usize,
    /// DOFs constrained by supports.
    pub constrained_dof: usize,
    pub n_supports: usize,
    /// Nodal loads in the **active** load case.
    pub n_nodal_loads: usize,
    /// Uniform distributed loads + member point loads in the active case.
    pub n_member_loads: usize,
    /// Number of load cases (always ≥ 1).
    pub n_load_cases: usize,
    /// Number of load combinations.
    pub n_combinations: usize,
    /// Whether the active load case includes self weight (members, shells and
    /// solids).
    pub self_weight: bool,
    /// Distinct member materials, identified by their `(E, G)` pair.
    pub n_materials: usize,
    /// Human-readable model-validity warnings (empty = none).
    pub warnings: Vec<String>,
}

impl ModelSummary {
    /// Build a summary from an editable model.
    pub fn from_model(model: &EditModel) -> Self {
        let n_nodes = model.n_nodes();
        let n_members = model.n_members();
        let total_dof = n_nodes * 6;

        let n_supports = model.supports().len();
        let constrained_dof: usize = model
            .supports()
            .iter()
            .map(|(_, spec)| spec.n_constrained())
            .sum();

        let n_nodal_loads = model.n_nodal_loads();
        let n_member_loads = model.n_member_uniform_loads() + model.member_point_loads().len();
        let n_load_cases = model.n_load_cases();
        let n_combinations = model.n_combinations();
        let self_weight = model
            .load_case(model.active_case())
            .map(|c| c.self_weight)
            .unwrap_or(false);

        // Distinct materials by (E, G) bit patterns (f64 has no Hash/Eq).
        let mut materials: Vec<(u64, u64)> = Vec::new();
        for m in model.members() {
            let key = (m.section.E().to_bits(), m.section.G().to_bits());
            if !materials.contains(&key) {
                materials.push(key);
            }
        }

        let mut warnings = Vec::new();
        if n_nodes == 0 {
            warnings.push("Model has no nodes.".to_string());
        }
        if n_members == 0 {
            warnings.push("Model has no members.".to_string());
        }
        if n_nodes > 0 && n_supports == 0 {
            warnings.push(
                "No supports defined \u{2014} the structure is unconstrained and the solve \
                 will fail."
                    .to_string(),
            );
        }
        // Diagnostics from the schema-v5 load bridge (fields the model format
        // could not carry).  Surfaced here so the Analysis panel's
        // "Warnings / errors" list shows them instead of losing them.
        warnings.extend(model.load_warnings().iter().cloned());
        // Elements excluded from the active case's self weight because their
        // material has no density: the weight is missing, and the user must
        // see that rather than trust an under-reported total.
        warnings.extend(model.self_weight_warnings(model.active_case()));

        Self {
            n_nodes,
            n_members,
            total_dof,
            constrained_dof,
            n_supports,
            n_nodal_loads,
            n_member_loads,
            n_load_cases,
            n_combinations,
            self_weight,
            n_materials: materials.len(),
            warnings,
        }
    }

    /// Number of unconstrained (free) DOFs.
    pub fn free_dof(&self) -> usize {
        self.total_dof.saturating_sub(self.constrained_dof)
    }

    /// `true` if the model has no nodes.
    pub fn is_empty(&self) -> bool {
        self.n_nodes == 0
    }
}

/// Read-only headline figures from a successful analysis result.
///
/// The 3D frame solver returns displacements, reactions and member end
/// forces only — it exposes **no** equilibrium report, iteration count or
/// residual, so none are shown here.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ResultsSummary {
    pub n_nodes: usize,
    pub n_members: usize,
    pub total_dof: usize,
    pub constrained_dof: usize,
    /// Largest translational displacement magnitude `max |u|` (m).
    pub max_translation: f64,
    /// Largest rotational displacement magnitude `max |\u{03b8}|` (rad).
    pub max_rotation: f64,
    /// Largest absolute reaction component (N for forces, N\u{00b7}m for moments).
    pub max_reaction: f64,
}

impl ResultsSummary {
    /// Build a summary from an analysis result snapshot.
    pub fn from_result(result: &FrameAnalysisResult3D) -> Self {
        let n_nodes = result.n_nodes;
        let translations = display::displacement_magnitudes(&result.displacements, n_nodes);
        let max_translation = display::max_abs(&translations);

        let mut max_rotation = 0.0_f64;
        for i in 0..n_nodes {
            let base = i * 6 + 3;
            if base + 2 < result.displacements.len() {
                let r = (result.displacements[base] * result.displacements[base]
                    + result.displacements[base + 1] * result.displacements[base + 1]
                    + result.displacements[base + 2] * result.displacements[base + 2])
                    .sqrt();
                if r.is_finite() {
                    max_rotation = max_rotation.max(r);
                }
            }
        }

        Self {
            n_nodes,
            n_members: result.n_members,
            total_dof: n_nodes * 6,
            constrained_dof: result.constrained_dofs.len(),
            max_translation,
            max_rotation,
            max_reaction: display::max_abs(&result.reactions),
        }
    }

    /// Number of unconstrained (free) DOFs.
    pub fn free_dof(&self) -> usize {
        self.total_dof.saturating_sub(self.constrained_dof)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::{
        CombinationKind, ComboTerm, EditModel, EnvelopeSourceRef, MemberPointLoad3D,
        MemberUniformLoad3D, NodalLoadSpec, ShellId,
    };
    use crate::model;

    #[test]
    fn empty_project() {
        let p = Project::empty();
        assert!(p.is_empty());
        assert!(!p.has_results());
        assert!(!p.results_are_stale());
        assert_eq!(p.analysis_status(), AnalysisStatus::NeverSolved);
    }

    #[test]
    fn default_is_empty() {
        let p = Project::default();
        assert!(p.is_empty());
    }

    #[test]
    fn load_model_discards_prior_results() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        assert!(p.has_results());

        p.load_model("Inclined".into(), model::build_inclined_edit());
        assert!(!p.has_results());
        assert!(!p.results_are_stale());
        assert_eq!(p.analysis_status(), AnalysisStatus::NeverSolved);
    }

    #[test]
    fn load_model_without_prior_result() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        assert!(!p.results_are_stale());
        assert!(!p.has_results());
        assert_eq!(p.analysis_status(), AnalysisStatus::NeverSolved);
    }

    #[test]
    fn solve_produces_current_result() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        assert!(p.has_results());
        assert!(!p.results_are_stale());
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
    }

    #[test]
    fn solve_after_stale_produces_current() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        // Edit the model → revision bumps → status becomes Stale.
        let id = p.model.as_ref().unwrap().nodes()[0].id;
        p.model
            .as_mut()
            .unwrap()
            .update_node(id, 1.0, 0.0, 0.0)
            .unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Stale);
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
    }

    #[test]
    fn solve_without_model_errors_and_sets_failed() {
        let mut p = Project::empty();
        assert!(p.solve().is_err());
        assert_eq!(p.analysis_status(), AnalysisStatus::Failed);
    }

    #[test]
    fn failed_solve_then_successful_solve_clears_failed() {
        let mut p = Project::empty();
        // Solve with no model → Failed.
        assert!(p.solve().is_err());
        assert_eq!(p.analysis_status(), AnalysisStatus::Failed);
        // Load a valid model and solve → Current.
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
    }

    #[test]
    fn clear_resets_to_empty() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        p.clear();
        assert!(p.is_empty());
        assert!(!p.has_results());
        assert_eq!(p.name, "Untitled");
        assert_eq!(p.analysis_status(), AnalysisStatus::NeverSolved);
    }

    #[test]
    fn analysis_result_policy_a_hides_non_current() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        // NeverSolved → None.
        assert!(p.analysis_result().is_none());
        p.solve().unwrap();
        // Current → Some.
        assert!(p.analysis_result().is_some());
        // Edit → Stale → None (Policy A).
        let id = p.model.as_ref().unwrap().nodes()[0].id;
        p.model
            .as_mut()
            .unwrap()
            .update_node(id, 1.0, 0.0, 0.0)
            .unwrap();
        assert!(p.analysis_result().is_none());
    }

    // ── Edit-invalidation transitions ──

    /// Solve → edit → `Stale` (not `NeverSolved`), and the stale result is
    /// still hidden (Policy A).
    #[test]
    fn edit_after_solve_reports_stale() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);

        // An engineering edit: mutate a clone (bumps the revision) and commit.
        let mut edited = p.model.as_ref().unwrap().clone();
        let id = edited.nodes()[0].id;
        edited.update_node(id, 1.0, 0.0, 0.0).unwrap();
        assert_ne!(edited.revision(), p.model.as_ref().unwrap().revision());
        p.replace_model_after_edit(edited);

        assert_eq!(p.analysis_status(), AnalysisStatus::Stale);
        assert!(p.results_are_stale());
        assert!(!p.has_results());
        // Policy A: a stale result is never displayed.
        assert!(p.analysis_result().is_none());
    }

    /// Fresh model → edit → `NeverSolved` (nothing to retain).
    #[test]
    fn edit_before_any_solve_stays_never_solved() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        assert_eq!(p.analysis_status(), AnalysisStatus::NeverSolved);

        let mut edited = p.model.as_ref().unwrap().clone();
        let id = edited.nodes()[0].id;
        edited.update_node(id, 1.0, 0.0, 0.0).unwrap();
        p.replace_model_after_edit(edited);

        assert_eq!(p.analysis_status(), AnalysisStatus::NeverSolved);
        assert!(!p.results_are_stale());
        assert!(p.analysis_result().is_none());
    }

    /// Solve → edit → solve → `Current`.
    #[test]
    fn solving_after_an_edit_returns_to_current() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();

        let mut edited = p.model.as_ref().unwrap().clone();
        let id = edited.nodes()[0].id;
        edited.update_node(id, 1.0, 0.0, 0.0).unwrap();
        p.replace_model_after_edit(edited);
        assert_eq!(p.analysis_status(), AnalysisStatus::Stale);

        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        assert!(p.analysis_result().is_some());
    }

    #[test]
    fn message_constructors() {
        let m = AppMessage::info("hello");
        assert_eq!(m.level, MessageLevel::Info);
        assert_eq!(m.text, "hello");

        let m = AppMessage::warning("careful");
        assert_eq!(m.level, MessageLevel::Warning);

        let m = AppMessage::error("broken");
        assert_eq!(m.level, MessageLevel::Error);
    }

    // ── Load cases & combinations ──

    /// Build a small portal with **two independent load cases** sharing one
    /// structure: DL carries the lateral load at the left top node, LL the
    /// vertical load at the right top node (distinct nodes so neither case's
    /// load can mask the other's).
    fn two_case_portal() -> EditModel {
        let mut m = model::build_portal_edit();
        let ll = m.add_load_case("LL").unwrap();
        let top_right = m
            .nodes()
            .iter()
            .rev()
            .find(|n| n.y > 0.0)
            .map(|n| n.id)
            .expect("portal has elevated nodes");
        m.set_active_case(ll).unwrap();
        m.set_nodal_load(top_right, NodalLoadSpec::new(0.0, -3e3, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        // Leave the model viewing its default case (the active case is view
        // state, not data).
        m.set_active_case(LoadCaseId(0)).unwrap();
        m
    }

    #[test]
    fn solve_stores_every_load_case() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), two_case_portal());
        p.solve().unwrap();

        let a = p.analysis.as_ref().expect("result");
        assert_eq!(a.cases.len(), 2);
        assert_eq!(a.cases[0].name, "DL");
        assert_eq!(a.cases[1].name, "LL");
        // The two cases solve the same structure with different loads, so
        // the responses differ.
        assert_ne!(
            a.cases[0].result.displacements,
            a.cases[1].result.displacements
        );
        // The default display is the first load case.
        assert_eq!(p.active_result_kind(), ActiveResult::Case);
        assert_eq!(p.active_result_id(), LoadCaseId(0));
        assert_eq!(p.active_result_label().as_deref(), Some("Case DL"));
    }

    #[test]
    fn combination_result_is_the_weighted_sum_of_cases() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), two_case_portal());
        p.solve().unwrap();

        let disps = |p: &Project, kind: ActiveResult, id: LoadCaseId| -> Vec<f64> {
            match kind {
                ActiveResult::Case => p
                    .analysis
                    .as_ref()
                    .unwrap()
                    .case_result(id)
                    .unwrap()
                    .displacements
                    .clone(),
                ActiveResult::Combination => p
                    .analysis
                    .as_ref()
                    .unwrap()
                    .combination_result(id)
                    .unwrap()
                    .displacements
                    .clone(),
            }
        };

        // Superposition identity: 1.35·DL + 1.4·LL.
        let a = p.analysis.as_ref().unwrap();
        let dl = a.case_result(LoadCaseId(0)).unwrap().displacements.clone();
        let ll = a.case_result(LoadCaseId(1)).unwrap().displacements.clone();
        assert_ne!(dl, ll);

        // Now add the combination to the model and re-solve.
        let mut m = two_case_portal();
        let combo = m.add_load_combination("1.35DL+1.4LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 1.35,
                },
                ComboTerm {
                    case: LoadCaseId(1),
                    factor: 1.4,
                },
            ],
        )
        .unwrap();
        p.load_model("Portal".into(), m);
        p.solve().unwrap();

        let combined = disps(&p, ActiveResult::Combination, combo);
        for (i, (c, (d, l))) in combined.iter().zip(dl.iter().zip(ll.iter())).enumerate() {
            let want = 1.35 * d + 1.4 * l;
            assert!(
                (c - want).abs() < 1e-9 * (1.0 + want.abs()),
                "combined[{i}] = {c}, want {want}"
            );
        }

        // The combination's reactions superpose the same way.
        let a = p.analysis.as_ref().unwrap();
        let r_dl = a.case_result(LoadCaseId(0)).unwrap().reactions.clone();
        let r_ll = a.case_result(LoadCaseId(1)).unwrap().reactions.clone();
        let r_combo = a.combination_result(combo).unwrap().reactions.clone();
        for (i, (c, (d, l))) in r_combo.iter().zip(r_dl.iter().zip(r_ll.iter())).enumerate() {
            assert!(
                (c - (1.35 * d + 1.4 * l)).abs() < 1e-9 * (1.0 + c.abs()),
                "reaction[{i}] = {c}"
            );
        }
    }

    #[test]
    fn combination_result_matches_single_solve_of_the_same_loads() {
        // Cross-check the superposition against a *direct* solve: a model
        // where both cases' loads sit in one case must produce the same
        // displacements as the 1.0·DL + 1.0·LL combination.
        let combined_model = two_case_portal();
        let ll = combined_model.load_cases()[1].id;
        let mut merged = combined_model.clone();
        merged.set_active_case(LoadCaseId(0)).unwrap();
        for (node, load) in combined_model.nodal_loads_in(ll) {
            merged
                .set_nodal_load(
                    node,
                    NodalLoadSpec::new(load.fx, load.fy, load.fz, 0.0, 0.0, 0.0),
                )
                .unwrap();
        }
        // Keep the combined load exactly what 1.0·DL + 1.0·LL means: DL's
        // own load is already in case 0 (portal preset) and LL's was merged
        // additively per node by `set_nodal_load` above.

        let mut p = Project::empty();
        p.load_model("Portal".into(), two_case_portal());
        let combo = {
            let m = p.model.as_mut().unwrap();
            let c = m.add_load_combination("1.0DL+1.0LL").unwrap();
            m.set_combination_terms(
                c,
                vec![
                    ComboTerm {
                        case: LoadCaseId(0),
                        factor: 1.0,
                    },
                    ComboTerm {
                        case: LoadCaseId(1),
                        factor: 1.0,
                    },
                ],
            )
            .unwrap();
            c
        };
        p.solve().unwrap();
        let combo_disps = p
            .analysis
            .as_ref()
            .unwrap()
            .combination_result(combo)
            .unwrap()
            .displacements
            .clone();

        let mut q = Project::empty();
        q.load_model("Portal".into(), merged);
        q.solve().unwrap();
        let merged_disps = q.analysis_result().unwrap().displacements.clone();

        for (i, (c, m)) in combo_disps.iter().zip(merged_disps.iter()).enumerate() {
            assert!(
                (c - m).abs() < 1e-9 * (1.0 + m.abs()),
                "superposed[{i}] = {c}, direct = {m}"
            );
        }
    }

    /// Combination superposition must scale **spring** outputs with the same
    /// factors as displacements/reactions: elastic-link forces
    /// (`spring_forces`) and grounded-spring forces
    /// (`ground_spring_forces`).
    #[test]
    fn combination_scales_spring_forces_including_ground_springs() {
        use crate::edit_model::SupportSpec;
        use structural_analysis::SpringStiffness;

        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(2.0, 0.0, 0.0).unwrap();
        m.fix_node(a).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_member_ref_vec(mem, [0.0, 0.0, 1.0]).unwrap();
        // A parallel elastic link (axial) and a grounded transverse spring, so
        // both output vectors carry a non-zero force.
        m.add_spring(a, b, SpringStiffness::axial(1.0e6), [0.0, 0.0, 1.0])
            .unwrap();
        m.add_ground_spring(b, 1, 5.0e5).unwrap();
        // Constrain every DOF of `b` except ux/uy so the free model is stable
        // while both springs are exercised.
        let mut support = SupportSpec::free();
        for dof in structural_analysis::Dof3D::ALL {
            if !matches!(
                dof,
                structural_analysis::Dof3D::Ux | structural_analysis::Dof3D::Uy
            ) {
                support.set_dof(dof, Some(0.0));
            }
        }
        m.set_support(b, support).unwrap();

        // DL: axial 1 kN + transverse 0.2 kN.
        m.set_nodal_load(b, NodalLoadSpec::new(1.0e3, 0.2e3, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        // LL: axial 3 kN − transverse 0.5 kN.
        let ll = m.add_load_case("LL").unwrap();
        m.set_active_case(ll).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(3.0e3, -0.5e3, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();

        let combo = m.add_load_combination("0.5DL+2.0LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 0.5,
                },
                ComboTerm {
                    case: ll,
                    factor: 2.0,
                },
            ],
        )
        .unwrap();

        let mut p = Project::empty();
        p.load_model("Springs".into(), m);
        p.solve().unwrap();
        let a = p.analysis.as_ref().unwrap();
        let s_dl = &a.case_result(LoadCaseId(0)).unwrap().spring_forces;
        let s_ll = &a.case_result(ll).unwrap().spring_forces;
        let s_combo = &a.combination_result(combo).unwrap().spring_forces;
        assert_eq!(s_combo.len(), 1);
        assert!(
            s_dl[0].iter().any(|v| v.abs() > 1e-9),
            "the elastic link must carry a force"
        );
        for i in 0..6 {
            let want = 0.5 * s_dl[0][i] + 2.0 * s_ll[0][i];
            assert!(
                (s_combo[0][i] - want).abs() <= 1e-9 * (1.0 + want.abs()),
                "spring force[{i}] = {}, want {want}",
                s_combo[0][i]
            );
        }
        // Naive (unfactored) summation is a different number, so the test
        // would fail without the fix.
        let naive = s_dl[0][0] + s_ll[0][0];
        assert!(
            (s_combo[0][0] - naive).abs() > 1e-6 * (1.0 + naive.abs()),
            "the combined spring force must not equal the naive sum"
        );

        let g_dl = &a.case_result(LoadCaseId(0)).unwrap().ground_spring_forces;
        let g_ll = &a.case_result(ll).unwrap().ground_spring_forces;
        let g_combo = &a.combination_result(combo).unwrap().ground_spring_forces;
        assert_eq!(g_combo.len(), 1);
        assert!(
            g_dl[0].abs() > 1e-9,
            "the grounded spring must carry a force"
        );
        let want = 0.5 * g_dl[0] + 2.0 * g_ll[0];
        assert!(
            (g_combo[0] - want).abs() <= 1e-9 * (1.0 + want.abs()),
            "ground spring force = {}, want {want}",
            g_combo[0]
        );
    }

    /// The diagram sampler's loads follow the **displayed** result, not the
    /// active editing case: a combination carries `Σ factor·case` loads.
    #[test]
    fn diagram_loads_follow_the_displayed_combination() {
        use crate::edit_model::MemberUniformLoad3D;

        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(2.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.fix_node(a).unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -1000.0, 0.0))
            .unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_active_case(ll).unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -3000.0, 0.0))
            .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();
        let combo = m.add_load_combination("0.5DL+1.5LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 0.5,
                },
                ComboTerm {
                    case: ll,
                    factor: 1.5,
                },
            ],
        )
        .unwrap();

        let mut p = Project::empty();
        p.load_model("UDL".into(), m);
        p.solve().unwrap();
        p.set_active_combination(combo);

        // The *editing* case is now LL, which must not leak into the sampler.
        p.model.as_mut().unwrap().set_active_case(ll).unwrap();
        let loads = p.diagram_member_loads();
        let q = loads.uniform[0].expect("the combination has a UDL");
        assert!(
            (q.qy - (0.5 * -1000.0 + 1.5 * -3000.0)).abs() < 1e-9,
            "effective qy = {}",
            q.qy
        );

        // Displaying a case uses that case's own loads, even when another case
        // is the active editing case.
        p.set_active_case(LoadCaseId(0));
        let loads = p.diagram_member_loads();
        assert!((loads.uniform[0].unwrap().qy - -1000.0).abs() < 1e-9);
    }

    // ── B3a: envelope combinations end to end ─────────────────────────

    /// An envelope that became invalid *after* it was edited (a referenced
    /// combination turned into an envelope) and an envelope with no sources
    /// each fail the solve with a message naming the envelope, and store no
    /// result.
    #[test]
    fn envelope_combination_is_validated() {
        // ── nested: ENV references L1, which is later made an envelope ──
        let mut m = two_case_portal();
        let l1 = m.add_load_combination("L1").unwrap();
        m.set_combination_terms(
            l1,
            vec![ComboTerm {
                case: LoadCaseId(1),
                factor: 1.0,
            }],
        )
        .unwrap();
        let env = m
            .add_load_combination_with_kind("ENV", CombinationKind::Envelope)
            .unwrap();
        m.set_combination_envelope_sources(
            env,
            vec![
                EnvelopeSourceRef::Case(LoadCaseId(0)),
                EnvelopeSourceRef::Combination(l1),
            ],
        )
        .unwrap();
        // `L1` is a legitimate *linear* source at this point.  Turning it into
        // an envelope is an edit the setter cannot forbid (the reference may
        // legitimately be re-pointed later), so the solve must reject it.
        m.set_combination_kind(l1, CombinationKind::Envelope)
            .unwrap();
        m.set_combination_envelope_sources(l1, vec![EnvelopeSourceRef::Case(LoadCaseId(1))])
            .unwrap();

        let mut p = Project::empty();
        p.load_model("Nested".into(), m);
        let err = p.solve().unwrap_err();
        assert!(err.contains("ENV"), "error must name the envelope: {err}");
        assert!(
            err.contains("L1"),
            "error must name the nested source: {err}"
        );
        assert!(
            err.to_lowercase().contains("envelope"),
            "error must explain the kind problem: {err}"
        );
        assert!(p.analysis.is_none(), "no result may be stored");
        assert!(p.analysis_result().is_none());
        assert_eq!(p.analysis_status(), AnalysisStatus::Failed);

        // ── empty: an envelope with no sources ───────────────────────────
        let mut m = two_case_portal();
        m.add_load_combination_with_kind("EMPTY", CombinationKind::Envelope)
            .unwrap();
        let mut p = Project::empty();
        p.load_model("Empty".into(), m);
        let err = p.solve().unwrap_err();
        assert!(err.contains("EMPTY"), "error must name the envelope: {err}");
        assert!(
            err.to_lowercase().contains("no sources"),
            "error must explain the missing sources: {err}"
        );
        assert!(p.analysis.is_none());
        assert!(p.analysis_result().is_none());
    }

    /// The stored envelope result exposes the maximum (`analysis_result`), the
    /// minimum and both governing vectors — and its label says `(max)`.
    #[test]
    fn envelope_result_exposes_max_and_min() {
        // Cantilever with two opposing tip loads, so max and min differ in
        // sign at the tip and are governed by different sources.
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(2.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.fix_node(a).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, -1000.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_active_case(ll).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, 2000.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();

        let env = m
            .add_load_combination_with_kind("WIND", CombinationKind::Envelope)
            .unwrap();
        m.set_combination_envelope_sources(
            env,
            vec![
                EnvelopeSourceRef::Case(LoadCaseId(0)),
                EnvelopeSourceRef::Case(ll),
            ],
        )
        .unwrap();

        // A second envelope whose source is a **linear combination**: 3·DL is
        // more negative than DL, so the combination governs the minimum.
        let triple = m.add_load_combination("3DL").unwrap();
        m.set_combination_terms(
            triple,
            vec![ComboTerm {
                case: LoadCaseId(0),
                factor: 3.0,
            }],
        )
        .unwrap();
        let env_over_combo = m
            .add_load_combination_with_kind("WIND3", CombinationKind::Envelope)
            .unwrap();
        m.set_combination_envelope_sources(
            env_over_combo,
            vec![
                EnvelopeSourceRef::Case(ll),
                EnvelopeSourceRef::Combination(triple),
            ],
        )
        .unwrap();

        let mut p = Project::empty();
        p.load_model("Cantilever".into(), m);
        p.solve().unwrap();

        let (dl_uy, ll_uy, dl_reaction) = {
            let a = p.analysis.as_ref().unwrap();
            (
                a.case_result(LoadCaseId(0)).unwrap().displacements[7],
                a.case_result(ll).unwrap().displacements[7],
                a.case_result(LoadCaseId(0)).unwrap().reactions[1],
            )
        };
        assert!(dl_uy < 0.0 && ll_uy > 0.0, "opposing tip displacements");

        // `analysis_result()` returns the documented maximum.
        p.set_active_combination(env);
        let shown = p.analysis_result().expect("envelope result is current");
        assert_eq!(shown.displacements[7], ll_uy, "max is the LL tip uy");
        // Independent components: the base reaction maximum comes from the
        // other source, which is exactly what a per-component envelope means.
        assert_eq!(shown.reactions[1], dl_reaction);

        // The minimum is stored beside it.
        let combo = p
            .analysis
            .as_ref()
            .unwrap()
            .combination_entry(env)
            .expect("stored envelope combination");
        assert_eq!(combo.kind, CombinationKind::Envelope);
        let min = combo.envelope_min().expect("envelope stores its minimum");
        assert_eq!(min.displacements[7], dl_uy, "min is the DL tip uy");
        assert!(shown.displacements[7] >= min.displacements[7]);
        let payload = combo.envelope.as_ref().unwrap();
        assert_eq!(payload.governing_max.displacements[7], 1, "max from LL");
        assert_eq!(payload.governing_min.displacements[7], 0, "min from DL");
        assert_eq!(
            payload.governing_max.displacements.len(),
            shown.displacements.len(),
            "one governing index per displacement scalar"
        );

        // The label never presents the maximum as a linear sum.
        assert_eq!(p.active_result_label().as_deref(), Some("ENV: WIND (max)"));
        assert_eq!(p.active_result_name().as_deref(), Some("ENV: WIND (max)"));
        assert!(
            p.analysis
                .as_ref()
                .unwrap()
                .combination_labels()
                .iter()
                .any(|(id, label)| *id == env && label == "ENV: WIND (max)")
        );
        // Per-position diagrams are sampled from the retained sources, in the
        // envelope's own tie-break order.
        assert!(combo.diagrams_ready());
        let diagram_loads = p.diagram_member_loads();
        assert!(diagram_loads.uniform.is_empty());
        let retained = diagram_loads
            .envelope()
            .expect("an envelope carries its retained sources");
        assert_eq!(retained.sources.len(), 2);
        assert_eq!(retained.sources[0].name, "DL");
        assert_eq!(retained.sources[1].name, "LL");
        assert_eq!(retained.sources[0].index, 0);
        assert_eq!(retained.sources[1].index, 1);

        // The envelope over a linear combination: the combination's tip uy is
        // 3× the DL value and governs the minimum.
        let over_combo = p
            .analysis
            .as_ref()
            .unwrap()
            .combination_entry(env_over_combo)
            .unwrap();
        let min = over_combo.envelope_min().unwrap();
        assert!(
            (min.displacements[7] - 3.0 * dl_uy).abs() <= 1e-12 * (1.0 + 3.0 * dl_uy.abs()),
            "min uy {} should be 3·DL {}",
            min.displacements[7],
            3.0 * dl_uy
        );
        assert_eq!(
            over_combo
                .envelope
                .as_ref()
                .unwrap()
                .governing_min
                .displacements[7],
            1,
            "the linear combination is source 1 and governs the minimum"
        );
        assert_eq!(over_combo.result.displacements[7], ll_uy);
    }

    /// An over-cap model is refused with an actionable message **before** the
    /// solve, instead of stalling in the dense O(n³) path.
    #[test]
    fn oversized_model_is_refused_before_solving() {
        let mut m = EditModel::new();
        for i in 0..502 {
            m.add_node(i as f64, 0.0, 0.0).unwrap();
        }
        let mut p = Project::empty();
        p.load_model("Big".into(), m);
        p.set_solver_backend(SolverBackend::SparseLu);
        let err = p.solve().unwrap_err();
        assert!(
            err.contains("3012") && err.contains("3000") && err.contains("DOF"),
            "message should name the size and the cap: {err}"
        );
        assert_eq!(p.analysis_status(), AnalysisStatus::Failed);

        // Auto also lands on the dense-backed Sparse LU for this size.
        p.set_solver_backend(SolverBackend::Auto);
        let err = p.solve().unwrap_err();
        assert!(err.contains("3000"), "{err}");

        // An explicit Dense backend is capped at 500.
        let mut small = EditModel::new();
        for i in 0..84 {
            small.add_node(i as f64, 0.0, 0.0).unwrap();
        }
        p.load_model("Small-cap".into(), small);
        p.set_solver_backend(SolverBackend::Dense);
        let err = p.solve().unwrap_err();
        assert!(err.contains("504") && err.contains("500"), "{err}");
    }

    #[test]
    fn dangling_combination_fails_the_solve() {
        let mut m = two_case_portal();
        let combo = m.add_load_combination("1.4LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![ComboTerm {
                case: LoadCaseId(1),
                factor: 1.4,
            }],
        )
        .unwrap();
        // Delete the referenced case → the combination dangles.
        m.delete_load_case(LoadCaseId(1)).unwrap();

        let mut p = Project::empty();
        p.load_model("Portal".into(), m);
        let err = p.solve().unwrap_err();
        assert!(
            err.contains("load combination") && err.contains("1.4LL"),
            "error should name the combination, got: {err}"
        );
        assert_eq!(p.analysis_status(), AnalysisStatus::Failed);
    }

    #[test]
    fn empty_combination_fails_the_solve() {
        let mut m = two_case_portal();
        m.add_load_combination("Empty").unwrap();
        let mut p = Project::empty();
        p.load_model("Portal".into(), m);
        let err = p.solve().unwrap_err();
        assert!(
            err.contains("no terms"),
            "error should explain the missing terms, got: {err}"
        );
    }

    #[test]
    fn selecting_a_case_changes_the_displayed_result() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), two_case_portal());
        p.solve().unwrap();

        let dl = p.analysis_result().unwrap().displacements.clone();
        p.set_active_case(LoadCaseId(1));
        assert_eq!(p.active_result_id(), LoadCaseId(1));
        assert_eq!(p.active_result_label().as_deref(), Some("Case LL"));
        let ll = p.analysis_result().unwrap().displacements.clone();
        assert_ne!(dl, ll, "the displayed result must follow the selection");

        // Selecting an unsolved case is a no-op.
        p.set_active_case(LoadCaseId(77));
        assert_eq!(p.active_result_id(), LoadCaseId(1));
    }

    #[test]
    fn self_weight_option_changes_the_case_result() {
        let mut m = model::build_portal_edit();
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();
        let mut p = Project::empty();
        p.load_model("Portal".into(), m);
        p.solve().unwrap();
        let with_sw = p.analysis_result().unwrap().displacements.clone();

        let mut plain = model::build_portal_edit();
        plain.set_case_self_weight(LoadCaseId(0), false).unwrap();
        let mut q = Project::empty();
        q.load_model("Portal".into(), plain);
        q.solve().unwrap();
        assert_ne!(
            with_sw,
            q.analysis_result().unwrap().displacements,
            "enabling self weight must change the dead-load response"
        );
    }

    #[test]
    fn model_summary_reports_cases() {
        let m = two_case_portal();
        let s = ModelSummary::from_model(&m);
        assert_eq!(s.n_load_cases, 2);
        assert_eq!(s.n_combinations, 0);
        assert!(!s.self_weight);
    }

    #[test]
    fn message_clone() {
        let m = AppMessage::info("test");
        let m2 = m.clone();
        assert_eq!(m.level, m2.level);
        assert_eq!(m.text, m2.text);
    }

    // ── Solver options ──

    #[test]
    fn solver_backend_default_is_auto() {
        let p = Project::empty();
        assert_eq!(p.solver_backend(), SolverBackend::Auto);
        assert_eq!(SolverBackend::default(), SolverBackend::Auto);
    }

    #[test]
    fn solver_backend_names_and_selection() {
        assert_eq!(SolverBackend::Auto.name(), None);
        assert_eq!(SolverBackend::Dense.name(), Some("dense"));
        assert_eq!(SolverBackend::SkylineLdlt.name(), Some("skyline_ldlt"));
        assert_eq!(SolverBackend::SparseLu.name(), Some("sparse_lu"));
        assert_eq!(SolverBackend::Cg.name(), Some("cg"));
        assert_eq!(SolverBackend::Iccg.name(), Some("iccg"));

        assert_eq!(SolverBackend::Auto.to_selection(), SolverSelection::Auto);
        assert_eq!(
            SolverBackend::SparseLu.to_selection(),
            SolverSelection::named("sparse_lu")
        );
        // ALL has one entry per backend, all labels non-empty.
        assert_eq!(SolverBackend::ALL.len(), 6);
        for b in SolverBackend::ALL {
            assert!(!b.label().is_empty());
        }
    }

    #[test]
    fn changing_solver_backend_marks_results_stale() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);

        p.set_solver_backend(SolverBackend::SparseLu);
        assert_eq!(p.analysis_status(), AnalysisStatus::Stale);
        assert!(p.analysis_result().is_none());

        // Re-solving with the new backend restores Current.
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        assert_eq!(p.solved_backend(), Some(SolverBackend::SparseLu));
    }

    #[test]
    fn reset_solver_options_restores_default() {
        let mut p = Project::empty();
        p.set_solver_backend(SolverBackend::Cg);
        p.reset_solver_options();
        assert_eq!(p.solver_backend(), SolverBackend::Auto);
    }

    #[test]
    fn solve_records_solved_backend() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        assert_eq!(p.solved_backend(), None);
        p.solve().unwrap();
        assert_eq!(p.solved_backend(), Some(SolverBackend::Auto));
    }

    // ── Error surfacing ──

    #[test]
    fn failed_solve_records_and_clears_error() {
        let mut p = Project::empty();
        // No model → Failed with a stored message (never a silent zero).
        assert!(p.solve().is_err());
        assert!(p.last_solve_error().is_some());
        assert_eq!(p.analysis_status(), AnalysisStatus::Failed);

        // A successful solve clears the stored error.
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        assert!(p.last_solve_error().is_none());
    }

    // ── Model summary ──

    #[test]
    fn model_summary_portal() {
        let m = model::build_portal_edit();
        let s = ModelSummary::from_model(&m);
        assert_eq!(s.n_nodes, 4);
        assert_eq!(s.n_members, 3);
        assert_eq!(s.total_dof, 24);
        assert_eq!(s.constrained_dof, 12); // two fixed nodes × 6 DOF
        assert_eq!(s.free_dof(), 12);
        assert_eq!(s.n_supports, 2);
        assert_eq!(s.n_nodal_loads, 1);
        assert_eq!(s.n_member_loads, 0);
        assert_eq!(s.n_materials, 1);
        assert!(s.warnings.is_empty());
        assert!(!s.is_empty());
    }

    #[test]
    fn model_summary_empty_warns() {
        let s = ModelSummary::from_model(&EditModel::new());
        assert!(s.is_empty());
        assert_eq!(s.total_dof, 0);
        // "no nodes" + "no members" (no unsupported warning without nodes).
        assert_eq!(s.warnings.len(), 2);
    }

    // ── Results summary ──

    #[test]
    fn results_summary_portal() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        let r = p.analysis_result().unwrap();
        let s = ResultsSummary::from_result(r);
        assert_eq!(s.n_nodes, 4);
        assert_eq!(s.n_members, 3);
        assert_eq!(s.total_dof, 24);
        assert_eq!(s.constrained_dof, 12);
        assert_eq!(s.free_dof(), 12);
        assert!(s.max_translation > 0.0);
        assert!(s.max_reaction > 0.0);
    }

    #[test]
    fn results_summary_matches_model_counts() {
        let mut p = Project::empty();
        p.load_model("Inclined".into(), model::build_inclined_edit());
        p.solve().unwrap();
        let m = ModelSummary::from_model(p.model.as_ref().unwrap());
        let r = ResultsSummary::from_result(p.analysis_result().unwrap());
        assert_eq!(r.n_nodes, m.n_nodes);
        assert_eq!(r.n_members, m.n_members);
        assert_eq!(r.total_dof, m.total_dof);
        assert_eq!(r.constrained_dof, m.constrained_dof);
    }

    // ── Analysis type (modal) ──

    #[test]
    fn analysis_kind_defaults_to_static() {
        let p = Project::empty();
        assert_eq!(p.analysis_kind(), AnalysisKind::Static);
        assert_eq!(p.n_modes(), DEFAULT_N_MODES);
        assert_eq!(
            AnalysisKind::ALL,
            [
                AnalysisKind::Static,
                AnalysisKind::StaticWithPDelta,
                AnalysisKind::Modal,
                AnalysisKind::Buckling,
                AnalysisKind::ResponseSpectrum,
                AnalysisKind::Cable,
                AnalysisKind::TimeHistory,
                AnalysisKind::Pushover,
                AnalysisKind::Harmonic,
                AnalysisKind::NonlinearStatic,
                AnalysisKind::ConstructionStage,
            ]
        );
    }

    #[test]
    fn n_modes_is_clamped_to_at_least_one() {
        let mut p = Project::empty();
        p.set_n_modes(0);
        assert_eq!(p.n_modes(), 1);
        p.set_n_modes(7);
        assert_eq!(p.n_modes(), 7);
    }

    #[test]
    fn modal_solve_produces_one_case_per_mode() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.set_analysis_kind(AnalysisKind::Modal);
        p.set_n_modes(3);
        p.solve().unwrap();

        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        let a = p.analysis.as_ref().unwrap();
        assert_eq!(a.kind(), AnalysisKind::Modal);
        assert!(!a.cases.is_empty());
        assert!(a.combinations.is_empty());

        // The selected mode's shape becomes the displacement field, sized to
        // the full 6-DOF-per-node vector (so the existing renderer works).
        let r = p.analysis_result().unwrap();
        assert_eq!(r.displacements.len(), 6 * r.n_nodes);
        assert!(r.displacements.iter().any(|v| v.abs() > 1e-9));
        // Modal results carry no reactions or member end forces.
        assert!(r.reactions.iter().all(|&v| v == 0.0));
        assert!(
            r.member_end_forces
                .iter()
                .all(|f| f.iter().all(|&v| v == 0.0))
        );
    }

    #[test]
    fn modal_frequencies_are_positive_and_increasing() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.set_analysis_kind(AnalysisKind::Modal);
        p.set_n_modes(3);
        p.solve().unwrap();

        let a = p.analysis.as_ref().unwrap();
        let freq = |name: &str| -> f64 {
            name.split("f = ")
                .nth(1)
                .and_then(|s| s.split(" Hz").next())
                .and_then(|s| s.parse().ok())
                .expect("mode name embeds a frequency")
        };
        let mut previous = 0.0_f64;
        for (i, c) in a.cases.iter().enumerate() {
            assert!(c.name.starts_with(&format!("Mode {} ", i + 1)));
            let f = freq(&c.name);
            assert!(f > 0.0, "frequency must be positive");
            assert!(f >= previous, "frequencies must not decrease");
            previous = f;
        }
        assert_eq!(
            p.active_result_label().as_deref(),
            Some(a.cases[0].name.as_str())
        );
    }

    #[test]
    fn switching_analysis_kind_marks_results_stale() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);

        // Select-modal makes the static result stale and hidden (Policy A).
        p.set_analysis_kind(AnalysisKind::Modal);
        assert_eq!(p.analysis_status(), AnalysisStatus::Stale);
        assert!(p.analysis_result().is_none());

        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        assert_eq!(p.analysis.as_ref().unwrap().kind(), AnalysisKind::Modal);

        // Switching back to static is likewise stale until re-solved.
        p.set_analysis_kind(AnalysisKind::Static);
        assert_eq!(p.analysis_status(), AnalysisStatus::Stale);
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        assert_eq!(p.analysis.as_ref().unwrap().kind(), AnalysisKind::Static);
    }

    // ── Analysis type (cable / tension-only) ──

    #[test]
    fn cable_analysis_produces_tension_result() {
        let mut p = Project::empty();
        let mut m = EditModel::new();
        let top = m.add_node(0.0, 0.0, 3.0).unwrap();
        let bot = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.fix_node(top).unwrap();
        // Constrain the free end in x/y so the cable is not a mechanism;
        // only z (along the cable) is left free for the axial stretch.
        m.fix_dof(bot, structural_analysis::Dof3D::Ux).unwrap();
        m.fix_dof(bot, structural_analysis::Dof3D::Uy).unwrap();
        let member = m.add_member(top, bot).unwrap();
        m.set_member_ref_vec(member, [1.0, 0.0, 0.0]).unwrap();
        // Steel rod, 1 cm² cross-section.
        m.set_member_section(member, 2.1e11, 8.0e10, 1.0e-4, 8.33e-10, 8.33e-10, 1.67e-9)
            .unwrap();
        // 1 kN downward load at the free end → cable in tension.
        m.set_nodal_load(bot, NodalLoadSpec::new(0.0, 0.0, -1.0e3, 0.0, 0.0, 0.0))
            .unwrap();
        p.load_model("Cable".into(), m);
        p.set_analysis_kind(AnalysisKind::Cable);
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        let cable = p.cable_result().expect("cable result should be available");
        assert_eq!(cable.axial_forces.len(), 1);
        // Tension-positive: a downward load on a vertical cable produces
        // positive axial force (tension).
        assert!(
            cable.axial_forces[0] > 0.0,
            "cable should be in tension, got {}",
            cable.axial_forces[0]
        );
        assert!(cable.active[0], "cable should be active (taut)");
        assert_eq!(
            cable.iterations, 1,
            "single cable in tension converges in one iteration"
        );
    }

    #[test]
    fn cable_analysis_slack_cable_goes_inactive() {
        let mut p = Project::empty();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        // Fix both ends.
        m.fix_node(a).unwrap();
        m.fix_node(b).unwrap();
        let member = m.add_member(a, b).unwrap();
        m.set_member_ref_vec(member, [0.0, 0.0, 1.0]).unwrap();
        m.set_member_section(member, 2.1e11, 8.0e10, 1.0e-4, 8.33e-10, 8.33e-10, 1.67e-9)
            .unwrap();
        // Upward load at mid-span would put the cable in compression if it
        // were active; the active-set iteration should deactivate it.
        // Add a mid-span node with the load.
        let mid = m.add_node(1.5, 0.0, 0.0).unwrap();
        m.set_nodal_load(mid, NodalLoadSpec::new(0.0, 0.0, 1.0e3, 0.0, 0.0, 0.0))
            .unwrap();
        // Replace the single member with two cables: a-mid and mid-b.
        // (Remove the first member by building a fresh model.)
        let mut m2 = EditModel::new();
        let a2 = m2.add_node(0.0, 0.0, 0.0).unwrap();
        let mid2 = m2.add_node(1.5, 0.0, 0.0).unwrap();
        let b2 = m2.add_node(3.0, 0.0, 0.0).unwrap();
        m2.fix_node(a2).unwrap();
        m2.fix_node(b2).unwrap();
        let m1 = m2.add_member(a2, mid2).unwrap();
        let m2_id = m2.add_member(mid2, b2).unwrap();
        m2.set_member_ref_vec(m1, [0.0, 0.0, 1.0]).unwrap();
        m2.set_member_ref_vec(m2_id, [0.0, 0.0, 1.0]).unwrap();
        m2.set_member_section(m1, 2.1e11, 8.0e10, 1.0e-4, 8.33e-10, 8.33e-10, 1.67e-9)
            .unwrap();
        m2.set_member_section(m2_id, 2.1e11, 8.0e10, 1.0e-4, 8.33e-10, 8.33e-10, 1.67e-9)
            .unwrap();
        m2.set_nodal_load(mid2, NodalLoadSpec::new(0.0, 0.0, 1.0e3, 0.0, 0.0, 0.0))
            .unwrap();
        p.load_model("Slack".into(), m2);
        p.set_analysis_kind(AnalysisKind::Cable);
        // Both ends fixed, upward load at mid-span: cables would be in
        // compression, so both go slack.  With all cables slack the system
        // is a mechanism (mid node free), so the solve should fail.
        assert!(p.solve().is_err());
    }

    // ── Analysis type (time-history) ──

    #[test]
    fn time_history_analysis_runs() {
        let mut p = Project::empty();
        let mut m = EditModel::new();
        let base = m.add_node(0.0, 0.0, 0.0).unwrap();
        let top = m.add_node(0.0, 0.0, 3.0).unwrap();
        m.fix_node(base).unwrap();
        let member = m.add_member(base, top).unwrap();
        m.set_member_ref_vec(member, [1.0, 0.0, 0.0]).unwrap();
        // Steel column 0.2 × 0.2 m.
        m.set_member_section(member, 2.1e11, 8.0e10, 0.04, 1.333e-3, 1.333e-3, 2.666e-3)
            .unwrap();
        // Density is set by default (steel 7850 kg/m³), so mass is available.
        p.load_model("Column".into(), m);
        p.set_analysis_kind(AnalysisKind::TimeHistory);
        p.set_th_pga(2.0);
        p.set_th_dt(0.005);
        p.set_th_total_time(2.0);
        p.set_th_dominant_freq(2.0);
        p.set_th_damping_ratio(0.05);
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        let th = p.time_history_result().expect("time-history result");
        assert_eq!(th.n_nodes, 2);
        assert!(th.n_steps > 0);
        // Base node should have ~zero peak displacement (fixed).
        assert!(th.peak_displacement[0][0] < 1e-8);
        // Top node should have non-zero X displacement (excitation in X).
        assert!(
            th.peak_displacement[1][0] > 0.0,
            "top X displacement should be non-zero"
        );
    }

    #[test]
    fn time_history_params_have_defaults() {
        let p = Project::empty();
        assert!(p.th_dt() > 0.0);
        assert!(p.th_total_time() > 0.0);
        assert!(p.th_pga() > 0.0);
        assert!(p.th_dominant_freq() > 0.0);
        assert!(p.th_damping_ratio() >= 0.0);
        assert_eq!(p.th_direction(), SpectralAxis::X);
    }

    #[test]
    fn time_history_param_setters_clamp_invalid() {
        let mut p = Project::empty();
        p.set_th_dt(-1.0);
        assert!(p.th_dt() > 0.0);
        p.set_th_dt(0.0);
        assert!(p.th_dt() > 0.0);
        p.set_th_damping_ratio(-0.1);
        assert_eq!(p.th_damping_ratio(), 0.0);
        p.set_th_damping_ratio(2.0);
        assert_eq!(p.th_damping_ratio(), 1.0);
    }

    // ── Analysis type (pushover) ──

    #[test]
    fn pushover_analysis_runs() {
        let mut p = Project::empty();
        let mut m = EditModel::new();
        let base = m.add_node(0.0, 0.0, 0.0).unwrap();
        let mid = m.add_node(0.0, 0.0, 1.5).unwrap();
        let top = m.add_node(0.0, 0.0, 3.0).unwrap();
        m.fix_node(base).unwrap();
        for &(i, j) in &[(base, mid), (mid, top)] {
            let mem = m.add_member(i, j).unwrap();
            m.set_member_ref_vec(mem, [1.0, 0.0, 0.0]).unwrap();
            m.set_member_section(mem, 2.1e11, 8.0e10, 0.04, 1.333e-3, 1.333e-3, 2.666e-3)
                .unwrap();
        }
        p.load_model("Two-story column".into(), m);
        p.set_analysis_kind(AnalysisKind::Pushover);
        p.set_pushover_pattern(PushoverLoadPattern::Uniform);
        p.set_pushover_direction(SpectralAxis::X);
        p.set_pushover_max_steps(20);
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        let po = p.pushover_result().expect("pushover result");
        assert_eq!(po.n_nodes, 3);
        assert_eq!(po.n_members, 2);
        assert!(!po.steps.is_empty(), "should have at least one step");
        assert!(po.max_base_shear > 0.0, "base shear should be positive");
    }

    #[test]
    fn pushover_params_have_defaults() {
        let p = Project::empty();
        assert_eq!(p.pushover_pattern(), PushoverLoadPattern::Uniform);
        assert_eq!(p.pushover_direction(), SpectralAxis::X);
        assert_eq!(p.pushover_target_disp(), 0.0);
        assert!(p.pushover_max_steps() >= 1);
    }

    #[test]
    fn pushover_param_setters_clamp_invalid() {
        let mut p = Project::empty();
        p.set_pushover_target_disp(-1.0);
        assert_eq!(p.pushover_target_disp(), 0.0);
        p.set_pushover_target_disp(f64::NAN);
        assert_eq!(p.pushover_target_disp(), 0.0);
        p.set_pushover_max_steps(0);
        assert_eq!(p.pushover_max_steps(), 50);
        p.set_pushover_max_steps(10);
        assert_eq!(p.pushover_max_steps(), 10);
    }

    // ── Analysis type (buckling) ──

    /// A fixed-base cantilever column under a downward axial load, whose
    /// Euler critical load is comfortably above the applied load.
    fn compression_column_edit() -> EditModel {
        let mut m = EditModel::new();
        let base = m.add_node(0.0, 0.0, 0.0).unwrap();
        let top = m.add_node(0.0, 0.0, 3.0).unwrap();
        m.fix_node(base).unwrap();
        let member = m.add_member(base, top).unwrap();
        m.set_member_ref_vec(member, [1.0, 0.0, 0.0]).unwrap();
        m.set_member_section(member, 2.1e11, 8.0e10, 0.04, 1.333e-3, 1.333e-3, 2.666e-3)
            .unwrap();
        // Axial compression: 1 MN straight down the column.
        m.set_nodal_load(top, NodalLoadSpec::new(0.0, 0.0, -1.0e6, 0.0, 0.0, 0.0))
            .unwrap();
        m
    }

    #[test]
    fn buckling_solve_reports_critical_factors() {
        let mut p = Project::empty();
        p.load_model("Column".into(), compression_column_edit());
        p.set_analysis_kind(AnalysisKind::Buckling);
        p.set_n_modes(1);
        p.solve().unwrap();

        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        let a = p.analysis.as_ref().unwrap();
        assert_eq!(a.kind(), AnalysisKind::Buckling);
        assert!(a.combinations.is_empty());
        assert!(!a.cases.is_empty());

        // Name is "Mode k (λ = factor)".
        let name = &a.cases[0].name;
        assert!(name.starts_with("Mode 1 (\u{03bb} = "), "{name}");
        let factor: f64 = name
            .split("= ")
            .nth(1)
            .and_then(|s| s.split(')').next())
            .and_then(|s| s.parse().ok())
            .expect("mode name embeds a load factor");
        assert!(
            factor > 1.0,
            "critical factor should exceed the applied load: {factor}"
        );

        // The buckling mode renders through the generic displacement field.
        let r = p.analysis_result().unwrap();
        assert_eq!(r.displacements.len(), 6 * r.n_nodes);
        assert!(r.displacements.iter().any(|v| v.abs() > 1e-9));
        assert!(r.reactions.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn buckling_result_stores_factors_and_axial_forces() {
        let mut p = Project::empty();
        p.load_model("Column".into(), compression_column_edit());
        p.set_analysis_kind(AnalysisKind::Buckling);
        p.set_n_modes(2);
        p.solve().unwrap();

        let bk = p.buckling_result().expect("buckling result stored");
        assert_eq!(bk.len(), 2);
        assert_eq!(bk.load_factors.len(), 2);
        assert_eq!(bk.mode_shapes.len(), 2);
        assert!(!bk.axial_forces.is_empty());
        // Load factors are ascending.
        assert!(bk.load_factors[0] <= bk.load_factors[1]);
        // The compression column has a negative reference axial force.
        assert!(bk.axial_forces.iter().any(|&n| n < 0.0));
        // Critical load factor exceeds 1.0 (applied load < Euler load).
        assert!(bk.critical_load_factor().unwrap_or(0.0) > 1.0);
    }

    // ── Analysis type (response spectrum) ──

    #[test]
    fn spectrum_config_defaults_and_edits() {
        let mut p = Project::empty();
        assert_eq!(p.spectral_axis(), SpectralAxis::X);
        assert_eq!(p.spectral_combination(), SpectralCombination::Srss);
        assert_eq!(p.spectrum_points().len(), DEFAULT_SPECTRUM.len());

        p.set_spectral_axis(SpectralAxis::Y);
        p.set_spectral_combination(SpectralCombination::Cqc);
        assert_eq!(p.spectral_axis(), SpectralAxis::Y);
        assert_eq!(p.spectral_combination(), SpectralCombination::Cqc);

        p.set_spectrum_point(0, 0.1, 3.0);
        assert_eq!(p.spectrum_points()[0], (0.1, 3.0));
        // Non-finite input is ignored.
        p.set_spectrum_point(0, f64::NAN, 1.0);
        assert_eq!(p.spectrum_points()[0], (0.1, 3.0));

        let n = p.spectrum_points().len();
        p.add_spectrum_point();
        assert_eq!(p.spectrum_points().len(), n + 1);
        p.remove_spectrum_point(0);
        assert_eq!(p.spectrum_points().len(), n);

        // The list never drops below one point.
        while p.spectrum_points().len() > 1 {
            p.remove_spectrum_point(0);
        }
        p.remove_spectrum_point(0);
        assert_eq!(p.spectrum_points().len(), 1);

        p.reset_spectrum();
        assert_eq!(p.spectrum_points().len(), DEFAULT_SPECTRUM.len());
    }

    #[test]
    fn response_spectrum_solve_combines_modes() {
        let mut p = Project::empty();
        p.load_model("Column".into(), compression_column_edit());
        p.set_analysis_kind(AnalysisKind::ResponseSpectrum);
        p.set_n_modes(2);
        p.solve().unwrap();

        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        let a = p.analysis.as_ref().unwrap();
        assert_eq!(a.kind(), AnalysisKind::ResponseSpectrum);
        assert_eq!(a.cases.len(), 1);
        assert!(a.cases[0].name.starts_with("Response Spectrum X (SRSS)"));
        assert!(a.combinations.is_empty());

        let r = p.analysis_result().unwrap();
        assert_eq!(r.displacements.len(), 6 * r.n_nodes);
        assert!(r.displacements.iter().any(|v| v.abs() > 1e-12));
        assert!(r.reactions.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn cqc_damping_defaults_and_clamps() {
        let mut p = Project::empty();
        assert!((p.cqc_damping() - 0.05).abs() < 1e-15);
        p.set_cqc_damping(0.10);
        assert!((p.cqc_damping() - 0.10).abs() < 1e-15);
        // Clamped to [0.001, 1.0].
        p.set_cqc_damping(0.0);
        assert!((p.cqc_damping() - 0.001).abs() < 1e-15);
        p.set_cqc_damping(2.0);
        assert!((p.cqc_damping() - 1.0).abs() < 1e-15);
        // Non-finite ignored.
        p.set_cqc_damping(0.07);
        p.set_cqc_damping(f64::NAN);
        assert!((p.cqc_damping() - 0.07).abs() < 1e-15);
    }

    #[test]
    fn response_spectrum_result_stores_modal_data() {
        let mut p = Project::empty();
        p.load_model("Column".into(), compression_column_edit());
        p.set_analysis_kind(AnalysisKind::ResponseSpectrum);
        p.set_n_modes(2);
        p.solve().unwrap();

        let rs = p.response_spectrum_result().expect("RSA result stored");
        assert_eq!(rs.len(), 2);
        assert_eq!(rs.frequencies.len(), 2);
        assert_eq!(rs.periods.len(), 2);
        assert_eq!(rs.participation_factors.len(), 2);
        assert_eq!(rs.effective_masses.len(), 2);
        assert_eq!(rs.spectral_accelerations.len(), 2);
        assert!(rs.total_mass > 0.0);
        assert!(rs.mass_participation_ratio > 0.0);
        // Frequencies are ascending.
        assert!(rs.frequencies[0] <= rs.frequencies[1]);
        // Periods are the reciprocal of frequencies.
        for i in 0..2 {
            if rs.frequencies[i] > 0.0 {
                assert!((rs.periods[i] - 1.0 / rs.frequencies[i]).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn response_spectrum_with_cqc_damping() {
        let mut p = Project::empty();
        p.load_model("Column".into(), compression_column_edit());
        p.set_analysis_kind(AnalysisKind::ResponseSpectrum);
        p.set_spectral_combination(SpectralCombination::Cqc);
        p.set_cqc_damping(0.07);
        p.set_n_modes(2);
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        let a = p.analysis.as_ref().unwrap();
        assert!(a.cases[0].name.starts_with("Response Spectrum X (CQC)"));
    }

    #[test]
    fn spectrum_presets_generate_valid_points() {
        for preset in SpectrumPreset::ALL {
            let points = preset.points();
            assert!(!points.is_empty(), "{:?} produced no points", preset);
            for &(t, sa) in &points {
                assert!(t.is_finite() && t >= 0.0, "{:?} bad period {t}", preset);
                assert!(sa.is_finite(), "{:?} bad Sa {sa}", preset);
            }
        }
        // Default matches DEFAULT_SPECTRUM.
        let default_pts = SpectrumPreset::Default.points();
        assert_eq!(default_pts, DEFAULT_SPECTRUM.to_vec());
        // GB 50011 has more points than the default.
        let gb_pts = SpectrumPreset::GB50011_8deg_0_2g.points();
        assert!(gb_pts.len() > DEFAULT_SPECTRUM.len());
        // ASCE 7 starts from zero Sa at T=0.
        let asce_pts = SpectrumPreset::ASCE7_Ss2_5_S1_1_0.points();
        assert!((asce_pts[0].1).abs() < 1e-10);
        // EC8 has a plateau region.
        let ec8_pts = SpectrumPreset::EC8_TypeB_0_25g.points();
        assert!(ec8_pts.len() >= 6);
    }

    #[test]
    fn apply_spectrum_preset_replaces_points() {
        let mut p = Project::empty();
        let original_len = p.spectrum_points().len();
        p.apply_spectrum_preset(SpectrumPreset::GB50011_8deg_0_2g);
        assert_ne!(p.spectrum_points().len(), original_len);
        // Reset restores the default.
        p.reset_spectrum();
        assert_eq!(p.spectrum_points().len(), original_len);
    }

    // ── Steel design settings ──

    /// The values the Design panel feeds the adapter: Q235 yield and pinned
    /// effective lengths (`μ = 1.0`).  There is deliberately no "design type"
    /// any more — the panel is the one design surface.
    #[test]
    fn steel_design_settings_default_to_q235_pinned() {
        let p = Project::empty();
        assert_eq!(p.steel_fy(), DEFAULT_STEEL_FY);
        assert_eq!(p.steel_k_y(), DEFAULT_STEEL_K);
        assert_eq!(p.steel_k_z(), DEFAULT_STEEL_K);
    }

    #[test]
    fn steel_setters_reject_invalid_values() {
        let mut p = Project::empty();
        p.set_steel_fy(400.0e6);
        assert_eq!(p.steel_fy(), 400.0e6);
        p.set_steel_fy(-1.0);
        p.set_steel_fy(f64::NAN);
        assert_eq!(p.steel_fy(), 400.0e6);

        p.set_steel_k_y(2.0);
        p.set_steel_k_y(0.0);
        assert_eq!(p.steel_k_y(), 2.0);
        p.set_steel_k_z(0.7);
        assert_eq!(p.steel_k_z(), 0.7);
    }

    // ── B2: prepared (factor-once) analysis ────────────────────────────

    /// Representative model for the prepared-path tests: two sections /
    /// materials, three load cases (self weight + nodal, uniform + point,
    /// nodal + moment), an elastic link, a grounded spring and one combination.
    fn b2_frame() -> EditModel {
        use structural_analysis::SpringStiffness;

        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(4.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(0.0, 3.0, 0.0).unwrap();
        let n3 = m.add_node(4.0, 3.0, 0.0).unwrap();

        let c0 = m.add_member(n0, n2).unwrap();
        let beam = m.add_member(n2, n3).unwrap();
        let c1 = m.add_member(n1, n3).unwrap();
        // Two distinct materials/sections.
        for c in [c0, c1] {
            m.set_member_section(c, 205e9, 79e9, 1.2e-2, 9.0e-5, 4.0e-5, 1.5e-5)
                .unwrap();
        }
        m.set_member_section(beam, 200e9, 77e9, 8.0e-3, 6.0e-5, 2.0e-5, 1.0e-5)
            .unwrap();
        m.set_member_density(beam, 2700.0).unwrap();

        m.fix_node(n0).unwrap();
        m.fix_node(n1).unwrap();
        // Both spring output vectors carry a force.
        m.add_spring(n0, n2, SpringStiffness::axial(5.0e6), [0.0, 0.0, 1.0])
            .unwrap();
        m.add_ground_spring(n2, 0, 3.0e5).unwrap();

        // DL: self weight + a nodal force.
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();
        m.set_nodal_load(n2, NodalLoadSpec::new(5.0e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();

        // LL: uniform + point load on the beam.
        let ll = m.add_load_case("LL").unwrap();
        m.set_member_uniform_load(beam, MemberUniformLoad3D::new(0.0, -8.0e3, 0.0))
            .unwrap();
        m.add_member_point_load(beam, MemberPointLoad3D::new(0.4, 0.0, -2.0e3, 1.0e3))
            .unwrap();

        // WX: nodal force + moment.
        let _wx = m.add_load_case("WX").unwrap();
        m.set_nodal_load(n3, NodalLoadSpec::new(6.0e3, 0.0, 0.0, 0.0, 0.0, 1.0e3))
            .unwrap();

        m.set_active_case(LoadCaseId(0)).unwrap();
        let combo = m.add_load_combination("1.35DL+1.4LL").unwrap();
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
            ],
        )
        .unwrap();
        m
    }

    /// Assert two vectors agree to `tol·(1 + |expected|)`, element by element.
    fn assert_close(actual: &[f64], expected: &[f64], tol: f64, label: &str) {
        assert_eq!(
            actual.len(),
            expected.len(),
            "{label}: length mismatch ({} vs {})",
            actual.len(),
            expected.len()
        );
        for (i, (&a, &e)) in actual.iter().zip(expected).enumerate() {
            assert!(
                (a - e).abs() <= tol * (1.0 + e.abs()),
                "{label}[{i}]: got {a}, expected {e}"
            );
        }
    }

    fn flat_ends(r: &FrameAnalysisResult3D) -> Vec<f64> {
        r.member_end_forces.iter().flatten().copied().collect()
    }

    fn flat_springs(r: &FrameAnalysisResult3D) -> Vec<f64> {
        r.spring_forces.iter().flatten().copied().collect()
    }

    /// Compare every load-dependent output vector of two results.
    fn assert_results_match(
        got: &FrameAnalysisResult3D,
        want: &FrameAnalysisResult3D,
        tol: f64,
        label: &str,
    ) {
        assert_close(
            &got.displacements,
            &want.displacements,
            tol,
            &format!("{label}.displacements"),
        );
        assert_close(
            &got.reactions,
            &want.reactions,
            tol,
            &format!("{label}.reactions"),
        );
        assert_close(
            &flat_ends(got),
            &flat_ends(want),
            tol,
            &format!("{label}.member_end_forces"),
        );
        assert_close(
            &flat_springs(got),
            &flat_springs(want),
            tol,
            &format!("{label}.spring_forces"),
        );
        assert_close(
            &got.ground_spring_forces,
            &want.ground_spring_forces,
            tol,
            &format!("{label}.ground_spring_forces"),
        );
    }

    /// The **pre-B2** path, kept as the oracle: one full assembly and
    /// factorisation per load case, combinations by exact superposition of the
    /// case results.  Nothing in production calls this any more.
    fn legacy_per_case(
        edit: &EditModel,
    ) -> (
        Vec<(LoadCaseId, FrameAnalysisResult3D)>,
        Vec<(LoadCaseId, FrameAnalysisResult3D)>,
    ) {
        use structural_analysis::FrameSolver3D;

        let mut cases = Vec::new();
        for case in edit.load_cases() {
            let frame = edit.to_frame_model_for_case(case.id).unwrap();
            let result = FrameSolver3D::from_model(&frame).unwrap().solve().unwrap();
            cases.push((case.id, result));
        }
        let combos = edit
            .combinations()
            .iter()
            .map(|combo| {
                let terms: Vec<(&FrameAnalysisResult3D, f64)> = combo
                    .terms
                    .iter()
                    .map(|t| {
                        let (_, r) = cases.iter().find(|(id, _)| *id == t.case).unwrap();
                        (r, t.factor)
                    })
                    .collect();
                (combo.id, FrameAnalysisResult3D::superpose(&terms).unwrap())
            })
            .collect();
        (cases, combos)
    }

    /// **Equivalence**: the prepared path stores exactly the results the old
    /// per-case path produced, for every output vector.
    #[test]
    fn prepared_path_matches_the_legacy_per_case_path() {
        let model = b2_frame();
        let (legacy_cases, legacy_combos) = legacy_per_case(&model);

        let mut p = Project::empty();
        p.load_model("B2".into(), model.clone());
        p.solve().unwrap();
        let stored = p.analysis.as_ref().expect("analysis");

        assert_eq!(stored.cases.len(), legacy_cases.len());
        for (got, (id, want)) in stored.cases.iter().zip(&legacy_cases) {
            assert_eq!(got.case, *id);
            assert_results_match(&got.result, want, 1e-10, &format!("case {id:?}"));
            // Diagram loads are still the case's own resolved loads.
            assert_eq!(got.loads, MemberLoadSet::from_case(&model, *id));
        }

        assert_eq!(stored.combinations.len(), legacy_combos.len());
        for (got, (id, want)) in stored.combinations.iter().zip(&legacy_combos) {
            assert_eq!(got.combination, *id);
            assert_results_match(&got.result, want, 1e-10, &format!("combination {id:?}"));
        }

        // Guard against a vacuous comparison: every vector must be non-trivial.
        let first = &stored.cases[0].result;
        assert!(first.displacements.iter().any(|v| v.abs() > 1e-12));
        assert!(first.reactions.iter().any(|v| v.abs() > 1e-6));
        assert!(flat_ends(first).iter().any(|v| v.abs() > 1e-6));
        assert!(flat_springs(first).iter().any(|v| v.abs() > 1e-6));
        assert!(first.ground_spring_forces.iter().any(|v| v.abs() > 1e-6));
    }

    /// **Combination parity**: the stored combination equals both the
    /// superposition of the stored case results and an independent direct
    /// solve of the merged loads.
    #[test]
    fn prepared_combination_equals_superposition_and_a_direct_merged_solve() {
        use structural_analysis::FrameSolver3D;

        let model = b2_frame();
        let mut p = Project::empty();
        p.load_model("B2".into(), model.clone());
        p.solve().unwrap();
        let a = p.analysis.as_ref().unwrap();
        let combo = a.combinations[0].result.clone();
        let def = &model.combinations()[0];

        // (a) superpose the stored case results.
        let terms: Vec<(&FrameAnalysisResult3D, f64)> = def
            .terms
            .iter()
            .map(|t| (a.case_result(t.case).unwrap(), t.factor))
            .collect();
        let superposed = FrameAnalysisResult3D::superpose(&terms).unwrap();
        assert_results_match(&combo, &superposed, 1e-9, "combo/superpose");

        // (b) a direct solve of the merged loads on a load-free model.  An
        // extra empty case gives us the unloaded stiffness model.
        let mut merged_model = model.clone();
        let empty = merged_model.add_load_case("EMPTY").unwrap();
        let mut direct = merged_model.to_frame_model_for_case(empty).unwrap();

        let mut nodal: std::collections::BTreeMap<usize, [f64; 6]> =
            std::collections::BTreeMap::new();
        let mut member_loads = Vec::new();
        for t in &def.terms {
            for (node, load, case) in model.nodal_loads_all() {
                if *case != t.case {
                    continue;
                }
                let idx = model.node_index(*node).unwrap();
                let slot = nodal.entry(idx).or_insert([0.0; 6]);
                for (d, v) in [load.fx, load.fy, load.fz, load.mx, load.my, load.mz]
                    .into_iter()
                    .enumerate()
                {
                    slot[d] += t.factor * v;
                }
            }
        }
        // Member loads: resolved from the model, scaled by each term's factor.
        for t in &def.terms {
            for (member, load, case) in model.member_uniform_loads_all() {
                if *case != t.case {
                    continue;
                }
                let idx = model.member_index(*member).unwrap();
                if load.qx != 0.0 {
                    member_loads.push(structural_analysis::FrameMemberLoad::UniformAxial {
                        member_idx: idx,
                        q_x: t.factor * load.qx,
                    });
                }
                if load.qy != 0.0 {
                    member_loads.push(structural_analysis::FrameMemberLoad::UniformY {
                        member_idx: idx,
                        q_y: t.factor * load.qy,
                    });
                }
                if load.qz != 0.0 {
                    member_loads.push(structural_analysis::FrameMemberLoad::UniformZ {
                        member_idx: idx,
                        q_z: t.factor * load.qz,
                    });
                }
            }
            for (member, load, case) in model.member_point_loads_all() {
                if *case != t.case {
                    continue;
                }
                let idx = model.member_index(*member).unwrap();
                member_loads.push(structural_analysis::FrameMemberLoad::PointLoad {
                    member_idx: idx,
                    xi: load.xi,
                    f_x: t.factor * load.fx,
                    f_y: t.factor * load.fy,
                    f_z: t.factor * load.fz,
                });
            }
            // Self weight of the term's case, resolved exactly as the mapping
            // does (global −Y → local), so the direct solve sees the same load.
            if model.load_case(t.case).unwrap().self_weight {
                for (idx, m) in model.members().iter().enumerate() {
                    let element = direct.member(idx).unwrap();
                    let ni = model.node(m.node_i).unwrap();
                    let nj = model.node(m.node_j).unwrap();
                    let (x_hat, y_hat, z_hat) = element
                        .local_axes((ni.x, ni.y, ni.z), (nj.x, nj.y, nj.z))
                        .unwrap();
                    let w = m.density * crate::edit_model::GRAVITY * m.section.area();
                    let q = [0.0, -w, 0.0];
                    let (qx, qy, qz) = (
                        q[0] * x_hat[0] + q[1] * x_hat[1] + q[2] * x_hat[2],
                        q[0] * y_hat[0] + q[1] * y_hat[1] + q[2] * y_hat[2],
                        q[0] * z_hat[0] + q[1] * z_hat[1] + q[2] * z_hat[2],
                    );
                    for (component, value) in [qx, qy, qz].into_iter().enumerate() {
                        if value == 0.0 {
                            continue;
                        }
                        let load = if component == 0 {
                            structural_analysis::FrameMemberLoad::UniformAxial {
                                member_idx: idx,
                                q_x: t.factor * value,
                            }
                        } else if component == 1 {
                            structural_analysis::FrameMemberLoad::UniformY {
                                member_idx: idx,
                                q_y: t.factor * value,
                            }
                        } else {
                            structural_analysis::FrameMemberLoad::UniformZ {
                                member_idx: idx,
                                q_z: t.factor * value,
                            }
                        };
                        member_loads.push(load);
                    }
                }
            }
        }
        for (idx, f) in nodal {
            direct
                .add_nodal_load(idx, f[0], f[1], f[2], f[3], f[4], f[5])
                .unwrap();
        }
        for load in member_loads {
            direct.add_member_load(load).unwrap();
        }
        let direct_result = FrameSolver3D::from_model(&direct).unwrap().solve().unwrap();
        assert_results_match(&combo, &direct_result, 1e-9, "combo/direct");

        // The stored combination is not the same as either case alone.
        assert_ne!(combo.displacements, a.cases[0].result.displacements);
        assert_eq!(
            a.combinations[0].loads,
            MemberLoadSet::from_terms(
                &model,
                &def.terms
                    .iter()
                    .map(|t| (t.case, t.factor))
                    .collect::<Vec<_>>()
            )
        );
    }

    /// Counting backend: proves the whole run factorises **once**.
    struct CountingSolver {
        inner: Box<dyn LinearSolver>,
        factor_calls: std::sync::Arc<std::sync::atomic::AtomicUsize>,
        solve_calls: std::sync::Arc<std::sync::atomic::AtomicUsize>,
    }

    impl LinearSolver for CountingSolver {
        fn name(&self) -> &'static str {
            "counting"
        }
        fn capabilities(&self) -> section_properties::fea::solver::SolverCapabilities {
            self.inner.capabilities()
        }
        fn factor(
            &mut self,
            matrix: &section_properties::fea::SparseMatrix,
        ) -> Result<(), section_properties::fea::solver::SolverError> {
            self.factor_calls
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            self.inner.factor(matrix)
        }
        fn solve(
            &self,
            rhs: &[f64],
        ) -> Result<Vec<f64>, section_properties::fea::solver::SolverError> {
            self.solve_calls
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            self.inner.solve(rhs)
        }
    }

    #[test]
    fn whole_analysis_run_factorises_once() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicUsize, Ordering};

        let factor_calls = Arc::new(AtomicUsize::new(0));
        let solve_calls = Arc::new(AtomicUsize::new(0));
        let inner = section_properties::fea::solver::SolverRegistry::default()
            .create("dense")
            .expect("dense backend is registered by default");

        let model = b2_frame();
        let n_cases = model.n_load_cases();
        let n_combos = model.n_combinations();
        assert_eq!(n_cases, 3);
        assert_eq!(n_combos, 1);

        let mut p = Project::empty();
        p.load_model("B2".into(), model);
        p.solve_with_solver(Box::new(CountingSolver {
            inner,
            factor_calls: Arc::clone(&factor_calls),
            solve_calls: Arc::clone(&solve_calls),
        }))
        .unwrap();

        assert_eq!(
            factor_calls.load(Ordering::SeqCst),
            1,
            "the stiffness matrix must be factorised exactly once for cases + combinations"
        );
        assert_eq!(
            solve_calls.load(Ordering::SeqCst),
            n_cases + n_combos,
            "one back-substitution per case and one per combination"
        );
        assert!(p.has_results());
    }

    /// **Case switching**: every selection returns a reference into the stored
    /// set — no recomputation, no cross-case mix-up.
    #[test]
    fn selecting_a_case_or_combination_returns_the_stored_result() {
        let model = b2_frame();
        let combo_id = model.combinations()[0].id;
        let mut p = Project::empty();
        p.load_model("B2".into(), model);
        p.solve().unwrap();

        let stored = p.analysis.as_ref().unwrap() as *const AnalysisResult;
        let case_ids: Vec<LoadCaseId> = p
            .analysis
            .as_ref()
            .unwrap()
            .cases
            .iter()
            .map(|c| c.case)
            .collect();
        assert_eq!(case_ids.len(), 3);

        for (i, id) in case_ids.iter().enumerate() {
            p.set_active_case(*id);
            assert_eq!(p.active_result_kind(), ActiveResult::Case);
            assert_eq!(p.active_result_id(), *id);
            let shown = p.analysis_result().unwrap() as *const FrameAnalysisResult3D;
            let want = &p.analysis.as_ref().unwrap().cases[i].result as *const _;
            assert!(
                std::ptr::eq(shown, want),
                "case {i} must show its own stored result"
            );
            // Sanity: cases differ from each other.
            if i > 0 {
                assert_ne!(
                    p.analysis_result().unwrap().displacements,
                    p.analysis.as_ref().unwrap().cases[0].result.displacements
                );
            }
        }

        p.set_active_combination(combo_id);
        assert_eq!(p.active_result_kind(), ActiveResult::Combination);
        let shown = p.analysis_result().unwrap() as *const FrameAnalysisResult3D;
        let want = &p.analysis.as_ref().unwrap().combinations[0].result as *const _;
        assert!(std::ptr::eq(shown, want));
        assert!(p.diagram_member_loads() != MemberLoadSet::default());

        // The stored set is the same object throughout: selecting never solves.
        assert_eq!(
            p.analysis.as_ref().unwrap() as *const AnalysisResult,
            stored
        );
    }

    /// A solve failure still surfaces through the existing error path
    /// (`Err(message)` → `last_solve_error`), never as a silent unanalysed
    /// state.
    #[test]
    fn solve_failure_keeps_the_existing_error_path() {
        // Validation failure (unchanged pre-solve check).
        let mut m = two_case_portal();
        let combo = m.add_load_combination("1.4LL").unwrap();
        m.set_combination_terms(
            combo,
            vec![ComboTerm {
                case: LoadCaseId(1),
                factor: 1.4,
            }],
        )
        .unwrap();
        m.delete_load_case(LoadCaseId(1)).unwrap();
        let mut p = Project::empty();
        p.load_model("Portal".into(), m);
        let err = p.solve().unwrap_err();
        assert_eq!(
            err,
            "load combination '1.4LL' references missing load case(s): #1"
        );
        assert_eq!(p.last_solve_error(), Some(err.as_str()));
        assert_eq!(p.analysis_status(), AnalysisStatus::Failed);
        assert!(p.analysis_result().is_none());

        // A failure inside the prepared solve (factorisation) is propagated
        // with the solver's own message, not swallowed.
        struct FailingSolver;
        impl LinearSolver for FailingSolver {
            fn name(&self) -> &'static str {
                "failing"
            }
            fn capabilities(&self) -> section_properties::fea::solver::SolverCapabilities {
                section_properties::fea::solver::SolverCapabilities::dense()
            }
            fn factor(
                &mut self,
                _matrix: &section_properties::fea::SparseMatrix,
            ) -> Result<(), section_properties::fea::solver::SolverError> {
                Err(
                    section_properties::fea::solver::SolverError::SingularMatrix(
                        "injected failure".to_string(),
                    ),
                )
            }
            fn solve(
                &self,
                _rhs: &[f64],
            ) -> Result<Vec<f64>, section_properties::fea::solver::SolverError> {
                Err(
                    section_properties::fea::solver::SolverError::SingularMatrix(
                        "injected failure".to_string(),
                    ),
                )
            }
        }

        let mut q = Project::empty();
        q.load_model("B2".into(), b2_frame());
        let err = q.solve_with_solver(Box::new(FailingSolver)).unwrap_err();
        assert!(
            err.to_lowercase().contains("singular"),
            "the solver's message must reach the user, got: {err}"
        );
        assert_eq!(q.last_solve_error(), Some(err.as_str()));
        assert_eq!(q.analysis_status(), AnalysisStatus::Failed);
        assert!(q.analysis_result().is_none());
    }

    // ── Von Mises stress field ──

    #[test]
    fn shell_von_mises_is_none_for_model_without_shells() {
        let mut p = Project::empty();
        p.load_model("Portal".into(), model::build_portal_edit());
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        assert!(p.shell_von_mises().is_none(), "no shells → no field");
    }

    #[test]
    fn shell_von_mises_field_is_computed_for_shell_model() {
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(2.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(2.0, 2.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 2.0, 0.0).unwrap();

        let mat = m.add_material("Steel", 200e9, 80e9, 7850.0).unwrap();
        m.add_shell([n0, n1, n2, n3], Some(mat), 0.01).unwrap();

        m.fix_node(n0).unwrap();
        m.fix_node(n1).unwrap();
        m.fix_node(n2).unwrap();
        m.fix_node(n3).unwrap();

        m.set_shell_pressure(ShellId(0), -1.0e3).unwrap();

        let mut p = Project::empty();
        p.load_model("Shell".into(), m);
        p.solve().unwrap();
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);

        let field = p.shell_von_mises().expect("shell model → field");
        assert_eq!(field.len(), 4, "one value per node");
        for &v in field {
            assert!(v.is_finite(), "von Mises must be finite, got {v}");
            assert!(v >= 0.0, "von Mises is non-negative, got {v}");
        }
    }

    // ── Construction-stage analysis ──

    /// Build a portal frame with two columns and a beam, a nodal load on
    /// the top-left node, and two construction stages:
    ///   - Stage 0: both columns (no beam, no load)
    ///   - Stage 1: all three members (load applied here)
    ///
    /// When all load is applied in the final stage (where the stiffness
    /// equals the full model), the staged result must equal the static
    /// solve — this is the fundamental linear-elastic correctness property.
    fn build_staged_portal() -> EditModel {
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(4.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(0.0, 3.0, 0.0).unwrap();
        let n3 = m.add_node(4.0, 3.0, 0.0).unwrap();

        let col_l = m.add_member(n0, n2).unwrap();
        let beam = m.add_member(n2, n3).unwrap();
        let col_r = m.add_member(n1, n3).unwrap();

        m.fix_node(n0).unwrap();
        m.fix_node(n1).unwrap();

        m.set_nodal_load(n2, NodalLoadSpec::new(5e3, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();

        let dl = m.load_cases()[0].id;
        // Stage 1: columns only, no load (empty load_cases not allowed, so
        // create a separate empty load case).
        let empty_case = m.add_load_case("Stage 1 (no load)").unwrap();
        m.add_construction_stage("Columns", vec![col_l, col_r], vec![empty_case]);
        // Stage 2: all members, apply the real load.
        m.add_construction_stage(
            "Add beam",
            vec![col_l, col_r, beam],
            vec![dl],
        );

        m
    }

    #[test]
    fn construction_stage_analysis_runs() {
        let mut p = Project::empty();
        p.load_model("Staged portal".into(), build_staged_portal());
        p.set_analysis_kind(AnalysisKind::ConstructionStage);
        p.solve().expect("staged analysis should succeed");
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);

        let stages = p
            .analysis
            .as_ref()
            .and_then(|a| a.construction_stages.as_ref())
            .expect("construction stage results should be populated");
        assert_eq!(stages.len(), 2, "two stages");
        assert_eq!(stages[0].name, "Columns");
        assert_eq!(stages[1].name, "Add beam");
        assert_eq!(stages[0].cases.len(), 1, "one load case per stage");
        assert_eq!(stages[1].cases.len(), 1);
    }

    /// For a linear-elastic model, the **sum** of all stages' incremental
    /// displacements must equal a single static solve with all members
    /// active.  This is the fundamental correctness property of staged
    /// construction analysis in the linear regime.
    #[test]
    fn staged_displacements_sum_equals_static_solve() {
        let model = build_staged_portal();

        // --- Static solve (all members active) ---
        let mut p_static = Project::empty();
        p_static.load_model("Static".into(), model.clone());
        p_static.set_analysis_kind(AnalysisKind::Static);
        p_static.solve().expect("static solve");
        let static_result = p_static
            .analysis
            .as_ref()
            .and_then(|a| a.cases.first())
            .expect("static case result")
            .result
            .displacements
            .clone();

        // --- Staged solve ---
        let mut p_staged = Project::empty();
        p_staged.load_model("Staged".into(), model);
        p_staged.set_analysis_kind(AnalysisKind::ConstructionStage);
        p_staged.solve().expect("staged solve");
        let stages = p_staged
            .analysis
            .as_ref()
            .and_then(|a| a.construction_stages.as_ref())
            .expect("staged results");

        // Sum incremental displacements across all stages and cases.
        let n_dof = static_result.len();
        let mut accumulated = vec![0.0_f64; n_dof];
        for stage in stages {
            for case in &stage.cases {
                let disps = &case.result.displacements;
                assert_eq!(disps.len(), n_dof, "DOF count must match");
                for (i, &d) in disps.iter().enumerate() {
                    accumulated[i] += d;
                }
            }
        }

        // The accumulated displacement must match the static solve.
        let tol = 1e-6;
        for (i, (&a, &s)) in accumulated.iter().zip(static_result.iter()).enumerate() {
            assert!(
                (a - s).abs() < tol,
                "DOF {i}: accumulated {a} != static {s} (diff {})",
                (a - s).abs()
            );
        }
    }

    #[test]
    fn construction_stage_with_no_stages_errors() {
        let mut p = Project::empty();
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.add_member(n0, n1).unwrap();
        m.fix_node(n0).unwrap();
        m.fix_node(n1).unwrap();
        p.load_model("Empty stages".into(), m);
        p.set_analysis_kind(AnalysisKind::ConstructionStage);
        assert!(p.solve().is_err(), "should fail with no stages");
    }

    #[test]
    fn fingerprint_includes_construction_stages() {
        let mut m1 = EditModel::new();
        let n0 = m1.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m1.add_node(1.0, 0.0, 0.0).unwrap();
        let mem = m1.add_member(n0, n1).unwrap();
        m1.fix_node(n0).unwrap();
        m1.fix_node(n1).unwrap();
        let fp1 = m1.fingerprint();

        let dl = m1.load_cases()[0].id;
        m1.add_construction_stage("S1", vec![mem], vec![dl]);
        let fp2 = m1.fingerprint();

        assert_ne!(fp1, fp2, "adding a stage must change the fingerprint");
    }
}
