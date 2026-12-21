//! Application state types — project, analysis result, and messages.
//!
//! These types separate the user's engineering data (the [`Project`]) from
//! rendering concerns.  The GUI may inspect the project but must not mutate
//! analysis results directly; solving is an explicit operation via
//! [`Project::solve`].

use section_properties::SolverSelection;
use structural_analysis::{FrameAnalysisResult3D, FrameSolver3D};

use crate::edit_model::{ComboTerm, EditModel, LoadCaseId};
use crate::result_stats as display;
use nx_i18n::trf;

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
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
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
    /// A vibration mode shape (id = mode index, 0-based) — P6.
    Mode,
    /// A buckling mode shape (id = mode index, 0-based) — P6.
    Buckling,
    /// A response-spectrum load case (id = RS case id) — P6.
    Spectrum,
    /// Moving-load envelope maximum (id = moving case id) — P7.
    MovingMax,
    /// Moving-load envelope minimum (id = moving case id) — P7.
    MovingMin,
    /// Concurrent result of the moving tracer (id = moving case id) — P7.
    Tracer,
    /// Minimum side of a combination with RS / moving terms — P7.
    CombinationMin,
    /// Construction-stage step (id = step index) — P8.
    Stage,
    /// Final-stage CS case (id = index into `stage::CS_CASES`) — P8.
    CsCase,
    /// Geometric nonlinear cable case (id = load case id) — P10.
    Nonlinear,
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
/// Every **load case** is solved independently (the stiffness matrix is
/// identical, only the load vector differs), and every **combination** is
/// assembled from them by linear superposition — exact for a linear-static
/// analysis and far cheaper than re-solving.
#[derive(Clone)]
pub struct AnalysisResult {
    /// Per-case results, in model case order.
    pub cases: Vec<CaseResult>,
    /// Per-combination results, in model combination order.
    pub combinations: Vec<ComboResult>,
    /// Modal / buckling / P-Δ / response-spectrum results (P6).
    pub dynamics: crate::dynamics::DynamicResults,
    /// Moving-load results (P7; `None` without moving load cases).
    pub moving: Option<crate::moving::MovingResults>,
    /// Construction-stage results (P8; `None` without stages).
    pub stages: Option<crate::stage::StageResults>,
    /// Display copy of the selected stage step (P8).
    pub stage_display: Option<(u32, FrameAnalysisResult3D)>,
    /// Geometric nonlinear cable cases (P10; `None` without).
    pub cable: Option<crate::cable::CableResults>,
    /// Linear cable report: compressed cables + tension-only log (P10).
    pub cable_linear: crate::cable::LinearCableReport,
    /// B1a surface-spring report: compression-only iteration log +
    /// soil pressure per case / combination.
    pub surface_springs: crate::surface_spring::SurfaceSpringReport,
    /// B1b soil-spring report: m-method spring force / displacement
    /// / soil pressure per case / combination.
    pub soil_springs: crate::soil_spring::SoilSpringReport,
    solved_revision: u64,
    solved_backend: SolverBackend,
}

/// One load case's solved result.
#[derive(Clone)]
pub struct CaseResult {
    /// The load case ID this result belongs to.
    pub case: LoadCaseId,
    /// Case name at solve time (for the result selector).
    pub name: String,
    /// The solved linear-static result.
    pub result: FrameAnalysisResult3D,
}

/// One load combination's superposed result.
#[derive(Clone)]
pub struct ComboResult {
    /// The combination ID this result belongs to.
    pub combination: LoadCaseId,
    /// Combination name at solve time (for the result selector).
    pub name: String,
    /// The superposed result (`Σ factor · case result`); the **maximum**
    /// side when the combination has RS / moving-load terms.
    pub result: FrameAnalysisResult3D,
    /// Minimum side of a combination with RS / moving-load (interval)
    /// terms (P7); `None` for ordinary combinations.
    pub min: Option<FrameAnalysisResult3D>,
}

impl AnalysisResult {
    pub fn new(
        cases: Vec<CaseResult>,
        combinations: Vec<ComboResult>,
        solved_revision: u64,
        solved_backend: SolverBackend,
    ) -> Self {
        Self {
            cases,
            combinations,
            dynamics: crate::dynamics::DynamicResults::default(),
            moving: None,
            stages: None,
            stage_display: None,
            cable: None,
            cable_linear: crate::cable::LinearCableReport::default(),
            surface_springs: crate::surface_spring::SurfaceSpringReport::default(),
            soil_springs: crate::soil_spring::SoilSpringReport::default(),
            solved_revision,
            solved_backend,
        }
    }

    /// Model revision this result was solved from.
    pub fn solved_revision(&self) -> u64 {
        self.solved_revision
    }

    /// Solver backend that produced this result.
    pub fn solved_backend(&self) -> SolverBackend {
        self.solved_backend
    }

    /// A load case's result, if that case was solved.
    pub fn case_result(&self, case: LoadCaseId) -> Option<&FrameAnalysisResult3D> {
        self.cases
            .iter()
            .find(|c| c.case == case)
            .map(|c| &c.result)
    }

    /// A combination's result, if that combination was solved.
    pub fn combination_result(&self, combination: LoadCaseId) -> Option<&FrameAnalysisResult3D> {
        self.combinations
            .iter()
            .find(|c| c.combination == combination)
            .map(|c| &c.result)
    }

    /// Result of any selectable kind (case, combination, mode, buckling
    /// mode, RS case).
    pub fn result_of(&self, kind: ActiveResult, id: LoadCaseId) -> Option<&FrameAnalysisResult3D> {
        let d = &self.dynamics;
        match kind {
            ActiveResult::Case => self.case_result(id),
            ActiveResult::Combination => self.combination_result(id),
            ActiveResult::Mode => d.mode_display.get(id.0 as usize),
            ActiveResult::Buckling => d.buckling_display.get(id.0 as usize),
            ActiveResult::Spectrum => d.spectrum.iter().find(|s| s.id == id.0).map(|s| &s.result),
            ActiveResult::MovingMax => self.moving.as_ref()?.case(id.0).map(|c| &c.max),
            ActiveResult::MovingMin => self.moving.as_ref()?.case(id.0).map(|c| &c.min),
            ActiveResult::Tracer => self
                .moving
                .as_ref()?
                .tracer
                .as_ref()
                .filter(|t| t.case == id.0)
                .map(|t| &t.result),
            ActiveResult::CombinationMin => self
                .combinations
                .iter()
                .find(|c| c.combination == id)
                .and_then(|c| c.min.as_ref()),
            ActiveResult::Stage => self
                .stage_display
                .as_ref()
                .filter(|(s, _)| *s == id.0)
                .map(|(_, r)| r),
            ActiveResult::CsCase => self
                .stages
                .as_ref()?
                .cs_cases
                .get(id.0 as usize)
                .map(|(_, r)| r),
            ActiveResult::Nonlinear => self
                .cable
                .as_ref()?
                .nonlinear
                .iter()
                .find(|c| c.case == id.0)
                .map(|c| &c.result),
        }
    }

    /// P7: combine a combination with interval terms (RS ±, moving
    /// [min, max], sub-combinations with a min side).  Returns
    /// `(max side, min side)`; `None` when a referenced result is missing.
    #[allow(clippy::too_many_arguments)]
    pub fn combine_interval(
        cases: &[CaseResult],
        combos: &[ComboResult],
        dynamics: &crate::dynamics::DynamicResults,
        moving: Option<&crate::moving::MovingResults>,
        stages: Option<&crate::stage::StageResults>,
        terms: &[ComboTerm],
        sub: &[(u32, f64)],
        dyn_terms: &[crate::moving::DynTerm],
        kind: crate::loads::ComboKind,
    ) -> Option<(FrameAnalysisResult3D, FrameAnalysisResult3D)> {
        use crate::moving::{DynSource, Interval};
        let mut items: Vec<Interval> = Vec::new();
        for t in terms {
            items.push(Interval::value(
                &cases.iter().find(|c| c.case == t.case)?.result,
                t.factor,
            ));
        }
        for &(id, f) in sub {
            let c = combos.iter().find(|c| c.combination.0 == id)?;
            items.push(match &c.min {
                Some(mn) => Interval::range(mn, &c.result, f),
                None => Interval::value(&c.result, f),
            });
        }
        for t in dyn_terms {
            items.push(match t.source {
                DynSource::Rs => Interval::plus_minus(
                    &dynamics.spectrum.iter().find(|s| s.id == t.id)?.result,
                    t.factor,
                ),
                DynSource::Moving => {
                    let c = moving?.case(t.id)?;
                    Interval::range(&c.min, &c.max, t.factor)
                }
                DynSource::Cs => Interval::value(&stages?.cs_cases.get(t.id as usize)?.1, t.factor),
            });
        }
        let mut iv = Interval::fold(&items, kind)?;
        // Plate results are not enveloped (would be stale copies).
        iv.hi.shell_results.clear();
        iv.lo.shell_results.clear();
        iv.hi.solid_results.clear();
        iv.lo.solid_results.clear();
        Some((iv.hi, iv.lo))
    }

    /// `(case id, name)` pairs for the result selector, in case order.
    pub fn case_labels(&self) -> Vec<(LoadCaseId, String)> {
        self.cases
            .iter()
            .map(|c| (c.case, c.name.clone()))
            .collect()
    }

    /// `(combination id, name)` pairs for the result selector, in order.
    pub fn combination_labels(&self) -> Vec<(LoadCaseId, String)> {
        self.combinations
            .iter()
            .map(|c| (c.combination, c.name.clone()))
            .collect()
    }

    /// Superpose a combination's terms over the per-case results.
    ///
    /// Returns `None` when a term references a case that was not solved or
    /// the per-case results are topology-incompatible (they cannot be: all
    /// cases come from the same model revision).  Only the load-dependent
    /// vectors (`displacements`, `reactions`, `member_end_forces`) are scaled
    /// and summed; the model topology is copied from the first term.
    /// Combine a combination of any [`ComboKind`](crate::loads::ComboKind):
    /// case terms plus terms referencing already-solved combinations
    /// (`sub`, `(combination id, factor)`).  Every load-dependent component
    /// (displacements, reactions, member end forces) is folded
    /// independently, so envelopes are component-wise (not concurrent).
    pub fn combine_kind(
        cases: &[CaseResult],
        combos: &[ComboResult],
        terms: &[ComboTerm],
        sub: &[(u32, f64)],
        kind: crate::loads::ComboKind,
    ) -> Option<FrameAnalysisResult3D> {
        if kind == crate::loads::ComboKind::Add && sub.is_empty() {
            return Self::combine(cases, terms);
        }
        let mut items: Vec<(&FrameAnalysisResult3D, f64)> = Vec::new();
        for t in terms {
            items.push((&cases.iter().find(|c| c.case == t.case)?.result, t.factor));
        }
        for &(id, f) in sub {
            items.push((&combos.iter().find(|c| c.combination.0 == id)?.result, f));
        }
        let (first, _) = *items.first()?;
        let mut out = first.clone();
        let mut buf = vec![0.0; items.len()];
        let mut fold = |get: &dyn Fn(&FrameAnalysisResult3D) -> f64| {
            for (b, (r, f)) in buf.iter_mut().zip(&items) {
                *b = f * get(r);
            }
            kind.fold(&buf)
        };
        // Plate results of a non-linear fold (envelope / SRSS) are not
        // available; a linear sum is combined exactly.
        out.shell_results = if kind == crate::loads::ComboKind::Add {
            let v: Vec<(&[structural_analysis::ShellResult], f64)> = items
                .iter()
                .map(|(r, f)| (r.shell_results.as_slice(), *f))
                .collect();
            structural_analysis::combine_shell_results(&v)
        } else {
            Vec::new()
        };
        out.solid_results = if kind == crate::loads::ComboKind::Add {
            let v: Vec<(&[structural_analysis::SolidResult], f64)> = items
                .iter()
                .map(|(r, f)| (r.solid_results.as_slice(), *f))
                .collect();
            structural_analysis::combine_solid_results(&v)
        } else {
            Vec::new()
        };
        for i in 0..out.displacements.len() {
            out.displacements[i] = fold(&|r| r.displacements.get(i).copied().unwrap_or(0.0));
        }
        for i in 0..out.reactions.len() {
            out.reactions[i] = fold(&|r| r.reactions.get(i).copied().unwrap_or(0.0));
        }
        for m in 0..out.member_end_forces.len() {
            for k in 0..out.member_end_forces[m].len() {
                out.member_end_forces[m][k] = fold(&|r| {
                    r.member_end_forces
                        .get(m)
                        .and_then(|f| f.get(k))
                        .copied()
                        .unwrap_or(0.0)
                });
            }
        }
        // PP4b: only an Add fold keeps an equilibrium meaning — the
        // factor-weighted sum of the applied resultants (`None` when
        // any term has none).  Envelope/Abs/SRSS folds destroy
        // balance by construction.
        out.applied_resultant = if kind == crate::loads::ComboKind::Add {
            let mut acc = [0.0f64; 6];
            let mut ok = true;
            for (r, f) in &items {
                match r.applied_resultant {
                    Some(a) => {
                        for k in 0..6 {
                            acc[k] += f * a[k];
                        }
                    }
                    None => ok = false,
                }
            }
            ok.then_some(acc)
        } else {
            None
        };
        Some(out)
    }

    pub fn combine(cases: &[CaseResult], terms: &[ComboTerm]) -> Option<FrameAnalysisResult3D> {
        let mut iter = terms.iter();
        let first = iter.next()?;
        let base = cases.iter().find(|c| c.case == first.case)?;
        let mut out = base.result.clone();
        let scale = |v: &mut [f64], k: f64| {
            for x in v.iter_mut() {
                *x *= k;
            }
        };
        scale(&mut out.displacements, first.factor);
        scale(&mut out.reactions, first.factor);
        // PP4b: Add combination resultant = Σ factor · case resultant;
        // `None` as soon as one term has none.
        if let Some(a) = &mut out.applied_resultant {
            for v in a.iter_mut() {
                *v *= first.factor;
            }
        }
        for f in out.member_end_forces.iter_mut() {
            for x in f.iter_mut() {
                *x *= first.factor;
            }
        }
        let mut shell_items: Vec<(&[structural_analysis::ShellResult], f64)> =
            vec![(base.result.shell_results.as_slice(), first.factor)];
        let mut solid_items: Vec<(&[structural_analysis::SolidResult], f64)> =
            vec![(base.result.solid_results.as_slice(), first.factor)];
        for term in terms.iter().skip(1) {
            let src = cases.iter().find(|c| c.case == term.case)?;
            shell_items.push((src.result.shell_results.as_slice(), term.factor));
            solid_items.push((src.result.solid_results.as_slice(), term.factor));
        }
        out.shell_results = structural_analysis::combine_shell_results(&shell_items);
        out.solid_results = structural_analysis::combine_solid_results(&solid_items);
        for term in iter {
            let src = cases.iter().find(|c| c.case == term.case)?;
            for (o, &s) in out
                .displacements
                .iter_mut()
                .zip(src.result.displacements.iter())
            {
                *o += term.factor * s;
            }
            for (o, &s) in out.reactions.iter_mut().zip(src.result.reactions.iter()) {
                *o += term.factor * s;
            }
            for (o, s) in out
                .member_end_forces
                .iter_mut()
                .zip(src.result.member_end_forces.iter())
            {
                for (x, &y) in o.iter_mut().zip(s.iter()) {
                    *x += term.factor * y;
                }
            }
            match (out.applied_resultant.as_mut(), src.result.applied_resultant) {
                (Some(acc), Some(a)) => {
                    for k in 0..6 {
                        acc[k] += term.factor * a[k];
                    }
                }
                _ => out.applied_resultant = None,
            }
        }
        Some(out)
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
    last_solve_failed: bool,
    /// Message from the most recent failed solve attempt (for the job panel).
    last_solve_error: Option<String>,
    /// ID of the load case / combination whose results are displayed.
    active_result_id: LoadCaseId,
    /// Whether [`active_result_id`](Self::active_result_id) names a load
    /// case or a load combination.
    active_result_kind: ActiveResult,
    /// Result generation (polish round, item 5): bumped on every change of
    /// the stored analysis, its status or the displayed result selection,
    /// so the viewport geometry cache keys on this counter instead of
    /// hashing the result content every frame.
    result_gen: u64,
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
            last_solve_failed: false,
            last_solve_error: None,
            active_result_id: LoadCaseId(0),
            active_result_kind: ActiveResult::Case,
            result_gen: 0,
        }
    }

    /// Generation of the displayed result: changes whenever
    /// [`analysis_result`](Self::analysis_result) may return different data.
    pub fn result_gen(&self) -> u64 {
        self.result_gen
    }

    fn touch_result(&mut self) {
        self.result_gen = self.result_gen.wrapping_add(1);
    }

    /// Mutable access to the stored analysis; bumps the result generation
    /// (use this instead of `analysis.as_mut()` for in-place updates).
    pub fn analysis_mut(&mut self) -> Option<&mut AnalysisResult> {
        self.touch_result();
        self.analysis.as_mut()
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
                if a.solved_revision == model.revision() && a.solved_backend == self.solver_backend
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
        self.touch_result();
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
        self.touch_result();
    }

    /// Select a P6 result (mode / buckling mode index, or RS case id).
    /// Ignored when it does not exist.
    pub fn set_active_dynamic(&mut self, kind: ActiveResult, id: u32) {
        if kind == ActiveResult::Stage {
            // P8: materialise the step's cumulative result for display.
            if let Some(a) = self.analysis_mut() {
                let r = a.stages.as_ref().and_then(|s| s.step_result(id as usize));
                a.stage_display = r.map(|r| (id, r));
            }
        }
        if self
            .analysis
            .as_ref()
            .and_then(|a| a.result_of(kind, LoadCaseId(id)))
            .is_none()
        {
            return;
        }
        self.active_result_kind = kind;
        self.active_result_id = LoadCaseId(id);
        self.touch_result();
    }

    /// Show construction-stage step `id` from the **viewport stage slider**
    /// (results round).  `Total` is exactly the dialog's step click
    /// ([`Self::set_active_dynamic`]`(Stage, id)`): the same
    /// `StageResults::step_result` → bit-identical display.  `Increment` /
    /// `Final` materialise the step increment / the final stage result
    /// instead.  Display only: never re-solves, never touches the model.
    pub fn set_stage_step(&mut self, id: u32, source: crate::result_view::StageResultSource) {
        if source == crate::result_view::StageResultSource::Total {
            self.set_active_dynamic(ActiveResult::Stage, id);
            return;
        }
        let Some(a) = self.analysis_mut() else { return };
        let r = a
            .stages
            .as_ref()
            .and_then(|s| crate::result_view::stage_step_display(s, id as usize, source));
        let Some(r) = r else { return };
        a.stage_display = Some((id, r));
        self.active_result_kind = ActiveResult::Stage;
        self.active_result_id = LoadCaseId(id);
        self.touch_result();
    }

    /// Short label of the displayed result (e.g. `Case DL`, `Combo 1.35DL+1.4LL`).
    pub fn active_result_label(&self) -> Option<String> {
        let a = self.analysis.as_ref()?;
        Some(match self.active_result_kind {
            ActiveResult::Case => {
                let c = a.cases.iter().find(|c| c.case == self.active_result_id)?;
                format!("Case {}", c.name)
            }
            ActiveResult::Combination => {
                let c = a
                    .combinations
                    .iter()
                    .find(|c| c.combination == self.active_result_id)?;
                format!("Combo {}", c.name)
            }
            ActiveResult::Mode => {
                let m = a.dynamics.modal.as_ref()?;
                let i = self.active_result_id.0 as usize;
                format!(
                    "Mode {} (T = {:.4} s, f = {:.4} Hz)",
                    i + 1,
                    m.period.get(i)?,
                    m.frequency.get(i)?
                )
            }
            ActiveResult::Buckling => {
                let b = a.dynamics.buckling.as_ref()?;
                let i = self.active_result_id.0 as usize;
                format!("Buckling mode {} (λ = {:.4})", i + 1, b.factors.get(i)?)
            }
            ActiveResult::Spectrum => {
                let r = a
                    .dynamics
                    .spectrum
                    .iter()
                    .find(|s| s.id == self.active_result_id.0)?;
                format!("RS {}", r.name)
            }
            ActiveResult::MovingMax | ActiveResult::MovingMin => {
                let c = a.moving.as_ref()?.case(self.active_result_id.0)?;
                let side = if self.active_result_kind == ActiveResult::MovingMax {
                    "max"
                } else {
                    "min"
                };
                format!("MV {} ({side}, \u{3bc} = {:.4})", c.name, c.mu)
            }
            ActiveResult::Tracer => {
                let mv = a.moving.as_ref()?;
                let t = mv.tracer.as_ref()?;
                let c = mv.case(t.case)?;
                format!(
                    "Tracer {} ({}, value {:.4e})",
                    c.name,
                    if t.maximize { "max" } else { "min" },
                    t.value
                )
            }
            ActiveResult::CombinationMin => {
                let c = a
                    .combinations
                    .iter()
                    .find(|c| c.combination == self.active_result_id)?;
                format!("Combo {} (min)", c.name)
            }
            ActiveResult::Stage => {
                let s = a.stages.as_ref()?;
                format!("CS {}", s.step_label(self.active_result_id.0 as usize)?)
            }
            ActiveResult::CsCase => {
                let s = a.stages.as_ref()?;
                s.cs_cases.get(self.active_result_id.0 as usize)?.0.clone()
            }
            ActiveResult::Nonlinear => {
                let c = a
                    .cable
                    .as_ref()?
                    .nonlinear
                    .iter()
                    .find(|c| c.case == self.active_result_id.0)?;
                format!(
                    "NL {}{}",
                    c.name,
                    if c.converged { "" } else { " (not converged)" }
                )
            }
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
    pub fn analysis_result(&self) -> Option<&FrameAnalysisResult3D> {
        if self.analysis_status() != AnalysisStatus::Current {
            return None;
        }
        let a = self.analysis.as_ref()?;
        a.result_of(self.active_result_kind, self.active_result_id)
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
        self.touch_result();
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
        let edit = self.model.as_ref().ok_or("No model loaded")?;
        let result = compute_analysis(edit, self.solver_backend)?;
        self.install_analysis(result);
        Ok(())
    }

    /// Record a failed solve (background job) like [`Project::solve`] does.
    pub fn mark_solve_failed(&mut self, error: String) {
        self.touch_result();
        self.last_solve_failed = true;
        self.last_solve_error = Some(error);
    }

    /// Install a freshly computed analysis (synchronous solve or a finished
    /// background job) and keep the display selection valid.
    pub fn install_analysis(&mut self, result: AnalysisResult) {
        self.analysis = Some(result);
        self.last_solve_failed = false;
        self.last_solve_error = None;
        self.touch_result();

        // Keep the display selection valid: if the previously selected case
        // or combination no longer exists in the fresh result, fall back to
        // the first solved load case.
        let still_present = matches!(
            self.analysis.as_ref(),
            Some(a) if a.result_of(self.active_result_kind, self.active_result_id).is_some()
        );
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
        self.touch_result();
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
        self.touch_result();
    }

    /// Clear the project to the empty state.
    pub fn clear(&mut self) {
        self.name = "Untitled".to_string();
        self.model = None;
        self.analysis = None;
        self.last_solve_failed = false;
        self.last_solve_error = None;
        self.touch_result();
        self.select_active_case(LoadCaseId(0));
    }

    /// Point the result selection at a load case (None if unsolved is a
    /// no-op — see [set_active_case](Self::set_active_case)).
    fn select_active_case(&mut self, case: LoadCaseId) {
        self.active_result_kind = ActiveResult::Case;
        self.active_result_id = case;
        self.touch_result();
    }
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
    /// Whether the active load case includes member self weight.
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
    /// Largest absolute reaction **force** component (N).
    pub max_reaction_force: f64,
    /// Largest absolute reaction **moment** component (N\u{00b7}m).
    pub max_reaction_moment: f64,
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

        let (mut max_reaction_force, mut max_reaction_moment) = (0.0_f64, 0.0_f64);
        for (k, r) in result.reactions.iter().enumerate() {
            if !r.is_finite() {
                continue;
            }
            if k % 6 < 3 {
                max_reaction_force = max_reaction_force.max(r.abs());
            } else {
                max_reaction_moment = max_reaction_moment.max(r.abs());
            }
        }

        Self {
            max_reaction_force,
            max_reaction_moment,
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

/// Compute a full analysis of `edit` (load cases, P-Δ, dynamics, moving
/// load, construction stages, nonlinear cable cases, combinations) without
/// touching any project state — so it can run on a worker thread.  Reports
/// progress / honours cancellation through [`crate::progress::step`].
pub fn compute_analysis(
    edit: &EditModel,
    backend: SolverBackend,
) -> Result<AnalysisResult, String> {
    let revision = edit.revision();
    // Validate the load combinations up-front: a combination that
    // references a deleted load case can never be solved, and failing
    // here names the culprit instead of producing silently wrong sums.
    for combo in edit.combinations() {
        let missing = edit.dangling_combination_cases(combo.id);
        if !missing.is_empty() {
            let ids: Vec<String> = missing.iter().map(|m| format!("#{}", m.0)).collect();
            return Err(trf!(
                "load combination '{}' references missing load case(s): {}",
                "荷载组合“{}”引用了不存在的荷载工况：{}",
                combo.name,
                ids.join(", ")
            ));
        }
        let has_sub = edit
            .loads()
            .combo(combo.id.0)
            .is_some_and(|e| !e.sub.is_empty() || !e.dyn_terms.is_empty());
        if combo.terms.is_empty() && !has_sub {
            return Err(trf!(
                "load combination '{}' has no terms defined",
                "荷载组合“{}”未定义任何组合项",
                combo.name
            ));
        }
    }

    // Solve every load case.  The stiffness matrix is identical across
    // cases; only the load vector (and self weight) differs, so this is
    // a per-case re-solve rather than a full re-assembly each time.
    // P6: a P-Δ combination makes every static case use K + K_G(N),
    // N from the converged P-Δ iteration (identical K for all cases, so
    // combinations stay exact superpositions).
    crate::progress::step(0.02, "P-Delta")?;
    let p_delta = edit.run_p_delta()?;
    let axial = p_delta.as_ref().map(|p| p.axial.clone());
    let mut cases: Vec<CaseResult> = Vec::with_capacity(edit.n_load_cases());
    let mut cable_linear = crate::cable::LinearCableReport::default();
    let lin = edit.cable().linear.clone();
    let tension_only = lin.tension_only && !edit.cable().elements.is_empty();
    // B1a surface springs: expansion once (geometry only), one-sided
    // iteration on by default whenever one-sided definitions exist.
    let expansion = edit.surface_spring_expansion().map_err(|e| e.message())?;
    let sctl = edit.boundary().surface_spring_control;
    let face_one_sided = expansion
        .iter()
        .any(|g| g.kind != crate::boundary::SpringKind::Linear);
    let face_iter = sctl.enabled && face_one_sided;
    let bnd = edit.boundary();
    let manual_one_sided = bnd
        .point_springs
        .iter()
        .any(|s| s.kind != crate::boundary::SpringKind::Linear)
        || bnd
            .general_springs
            .iter()
            .any(|s| s.kind != crate::boundary::SpringKind::Linear)
        || bnd
            .elastic_links
            .iter()
            .any(|s| s.kind != crate::boundary::SpringKind::Linear);
    let mut surface_report = crate::surface_spring::SurfaceSpringReport {
        iterated: face_iter,
        switch_off: !sctl.enabled && face_one_sided,
        manual_one_sided,
        total_springs: expansion.len(),
        ..Default::default()
    };
    // B1b soil springs (m-method): expansion once (geometry only);
    // bidirectional linear springs, rows recovered from -K*u.
    let soil_expansion = edit.soil_spring_expansion().map_err(|e| e.message())?;
    let mut soil_report = crate::soil_spring::SoilSpringReport {
        total_springs: soil_expansion.len(),
        has_defs: !edit.soil_springs().is_empty(),
        one_sided: edit
            .soil_springs()
            .iter()
            .any(|d| d.kind != crate::boundary::SpringKind::Linear),
        inclined: soil_expansion.iter().any(|g| g.inclined),
        ..Default::default()
    };
    let n_cases = edit.n_load_cases().max(1);
    for (ci, case) in edit.load_cases().iter().enumerate() {
        crate::progress::step(
            crate::progress::sub(0.05, 0.35, ci as f32 / n_cases as f32),
            "Static load cases",
        )?;
        let frame_model = edit
            .to_frame_model_for_case(case.id)
            .map_err(|e| e.message())?;
        let solve =
            |fm: &structural_analysis::FrameModel3D| -> Result<FrameAnalysisResult3D, String> {
                let mut solver = FrameSolver3D::from_model_with_axial(fm, axial.as_deref())
                    .map_err(|e| format!("{e}"))?;
                solver.set_solver(backend.to_selection());
                solver.solve().map_err(|e| format!("{e}"))
            };
        let mut result = solve(&frame_model)?;
        // P10 tension-only cables + B1a compression-only surface
        // springs share one active-set iteration: compressed cables
        // and lifted face springs keep only their slack factor of
        // stiffness; iterate until both sets are stable (hysteresis
        // band on n·u for the springs), with oscillation detection.
        // P-Δ axial forces stay fixed at the pre-iteration values
        // (same note as the cable-only iteration).
        let mut slack: Vec<usize> = Vec::new();
        let mut lifted: Vec<usize> = Vec::new();
        let mut iterations = 0usize;
        let mut converged = true;
        let mut oscillated = false;
        if tension_only || face_iter {
            let max_iter = (if tension_only { lin.max_iterations } else { 0 }).max(if face_iter {
                sctl.max_iterations
            } else {
                0
            });
            let tol = (if tension_only {
                lin.tolerance
            } else {
                f64::MAX
            })
            .min(if face_iter { sctl.tolerance } else { f64::MAX });
            converged = false;
            let mut history: Vec<(Vec<usize>, Vec<usize>)> = Vec::new();
            let next_sets =
                |result: &FrameAnalysisResult3D, lifted: &[usize]| -> (Vec<usize>, Vec<usize>) {
                    let mut next_slack: Vec<usize> = if tension_only {
                        edit.cable_axial(result)
                            .into_iter()
                            .filter(|(_, _, n)| *n < 0.0)
                            .map(|(_, mi, _)| mi)
                            .collect()
                    } else {
                        Vec::new()
                    };
                    next_slack.sort_unstable();
                    let next_lifted: Vec<usize> = if face_iter {
                        expansion
                            .iter()
                            .enumerate()
                            .filter(|(i, g)| {
                                g.kind != crate::boundary::SpringKind::Linear
                                    && !crate::surface_spring::spring_active(
                                        g.kind,
                                        g.n_dot_u(&result.displacements),
                                        !lifted.contains(i),
                                        sctl.disp_band,
                                    )
                            })
                            .map(|(i, _)| i)
                            .collect()
                    } else {
                        Vec::new()
                    };
                    (next_slack, next_lifted)
                };
            while iterations < max_iter {
                iterations += 1;
                let next = next_sets(&result, &lifted);
                if next.0 == slack && next.1 == lifted {
                    // Solved with exactly this active set: fixed point.
                    converged = true;
                    break;
                }
                if history.contains(&next) {
                    // The set cycles back to a state already solved:
                    // keep the current result, flag it explicitly.
                    oscillated = true;
                    break;
                }
                history.push((slack.clone(), lifted.clone()));
                slack = next.0;
                lifted = next.1;
                let mut fm = frame_model.clone();
                for &mi in &slack {
                    fm.scale_member_moduli(mi, lin.slack_factor)
                        .map_err(|e| format!("{e}"))?;
                }
                for &i in &lifted {
                    fm.scale_spring(expansion[i].spring_index, sctl.slack_factor)
                        .map_err(|e| format!("{e}"))?;
                }
                let r = solve(&fm).map_err(|e| {
                    if face_iter && !lifted.is_empty() {
                        trf!(
                            "case '{}': solve failed with {} lifted surface spring(s) — the structure may overturn / become a mechanism once contact is lost (add supports or check the load): {e}",
                            "工况“{}”：{} 个面弹簧脱开后求解失败——失去接触后结构可能倾覆/成为机构（请增加支承或检查荷载）：{e}",
                            case.name,
                            lifted.len()
                        )
                    } else {
                        e
                    }
                })?;
                let du: f64 = r
                    .displacements
                    .iter()
                    .zip(&result.displacements)
                    .map(|(a, b)| (a - b) * (a - b))
                    .sum();
                let uu: f64 = r.displacements.iter().map(|a| a * a).sum();
                result = r;
                // Displacement error norm (Civil NX convergence
                // measure).  Cable-only keeps the legacy acceptance;
                // with face springs the set must also be consistent
                // (or differ only inside the hysteresis band).
                if uu > 0.0 && (du / uu).sqrt() < tol {
                    if !face_iter {
                        converged = true;
                        break;
                    }
                    let next = next_sets(&result, &lifted);
                    let band_only = next.0 == slack
                        && next
                            .1
                            .iter()
                            .filter(|i| !lifted.contains(i))
                            .chain(lifted.iter().filter(|i| !next.1.contains(i)))
                            .all(|&i| {
                                expansion[i].n_dot_u(&result.displacements).abs() <= sctl.disp_band
                            });
                    if (next.0 == slack && next.1 == lifted) || band_only {
                        converged = true;
                        break;
                    }
                }
            }
            if tension_only {
                let ids: Vec<u32> = edit
                    .cable_axial(&result)
                    .into_iter()
                    .filter(|(_, mi, _)| slack.contains(mi))
                    .map(|(m, _, _)| m)
                    .collect();
                cable_linear
                    .tension_only
                    .push(crate::cable::TensionOnlyCase {
                        case: case.id.0,
                        name: case.name.clone(),
                        iterations,
                        slack: ids,
                        converged,
                    });
            }
        }
        if !expansion.is_empty() {
            let lifted_set: std::collections::HashSet<usize> = lifted.iter().copied().collect();
            let pressures = edit.soil_pressure_rows(
                &expansion,
                &result.displacements,
                face_iter.then_some(&lifted_set),
            );
            let mut lifted_nodes: Vec<u32> = lifted.iter().map(|&i| expansion[i].node).collect();
            lifted_nodes.sort_unstable();
            lifted_nodes.dedup();
            surface_report
                .cases
                .push(crate::surface_spring::SurfaceSpringCaseReport {
                    case: case.id.0,
                    name: case.name.clone(),
                    iterations: if face_iter { iterations } else { 0 },
                    converged: if face_iter { converged } else { true },
                    oscillated,
                    lifted_nodes,
                    lifted: lifted.clone(),
                    pressures,
                });
        }
        if !soil_expansion.is_empty() {
            soil_report
                .cases
                .push(crate::soil_spring::SoilSpringCaseReport {
                    case: case.id.0,
                    name: case.name.clone(),
                    rows: edit.soil_spring_rows(&soil_expansion, &result.displacements),
                });
        }
        cases.push(CaseResult {
            case: case.id,
            name: case.name.clone(),
            result,
        });
    }

    // P6 dynamics and P7 moving loads first: response-spectrum and
    // moving-load cases may enter combinations (as ± / [min, max]).
    crate::progress::phase(0.35, 0.5, "Eigenvalue / buckling / spectrum")?;
    let dynamics = edit.run_dynamics(backend.to_selection(), p_delta)?;
    crate::progress::phase(0.5, 0.6, "Moving load")?;
    let moving = edit.run_moving(backend.to_selection(), dynamics.modal.as_ref())?;
    // P8: construction stages (final-stage CS cases enter combinations).
    crate::progress::phase(0.6, 0.8, "Construction stages")?;
    let stages = edit.run_stages()?;
    crate::progress::phase(0.8, 0.9, "Cable nonlinear cases")?;
    // P10: geometric nonlinear cable cases.
    let cable = edit.run_cable_nonlinear()?;

    // Combinations by linear superposition (exact for linear analysis).
    crate::progress::step(0.9, "Load combinations")?;
    let mut combinations: Vec<ComboResult> = Vec::with_capacity(edit.n_combinations());
    for combo in edit.combinations() {
        let ext = edit.loads().combo(combo.id.0);
        let kind = ext.map(|e| e.kind).unwrap_or_default();
        let sub: &[(u32, f64)] = ext.map(|e| e.sub.as_slice()).unwrap_or(&[]);
        let dyn_terms: &[crate::moving::DynTerm] =
            ext.map(|e| e.dyn_terms.as_slice()).unwrap_or(&[]);
        let interval = !dyn_terms.is_empty()
            || sub.iter().any(|(id, _)| {
                combinations
                    .iter()
                    .any(|c: &ComboResult| c.combination.0 == *id && c.min.is_some())
            });
        let err = || {
            format!(
                "load combination '{}' references an unsolved load case or a later combination",
                combo.name
            )
        };
        let (result, min) = if interval {
            let (hi, lo) = AnalysisResult::combine_interval(
                &cases,
                &combinations,
                &dynamics,
                moving.as_ref(),
                stages.as_ref(),
                &combo.terms,
                sub,
                dyn_terms,
                kind,
            )
            .ok_or_else(err)?;
            (hi, Some(lo))
        } else {
            let r = AnalysisResult::combine_kind(&cases, &combinations, &combo.terms, sub, kind)
                .ok_or_else(err)?;
            (r, None)
        };
        combinations.push(ComboResult {
            combination: combo.id,
            name: combo.name.clone(),
            result,
            min,
        });
    }

    let mut result = AnalysisResult::new(cases, combinations, revision, backend);
    result.dynamics = dynamics;
    result.moving = moving;
    result.stages = stages;
    result.cable = cable;
    // P10: compressed cables of the linear cases / combinations.
    if !edit.cable().elements.is_empty() {
        let pt = |c: LoadCaseId| edit.cable().pretensions.iter().any(|p| p.case == c.0);
        let sets = result
            .cases
            .iter()
            .map(|c| (c.name.clone(), pt(c.case), &c.result))
            .chain(
                result
                    .combinations
                    .iter()
                    .map(|c| (format!("Combo {}", c.name), false, &c.result)),
            );
        for (name, is_pt, r) in sets {
            let list = edit.compressed_cables(r);
            if list.is_empty() {
                continue;
            }
            if is_pt {
                cable_linear.compressed_pretension.push((name, list));
            } else {
                cable_linear.compressed.push((name, list));
            }
        }
    }
    result.cable_linear = cable_linear;
    // B1a combo soil pressure: Add combinations superpose the
    // per-case rows (each with its own contact state); envelope /
    // Abs / SRSS / interval combinations are cleared, like plate
    // results — no concurrent pressure exists for them.
    if !expansion.is_empty() {
        for combo in edit.combinations() {
            let ext = edit.loads().combo(combo.id.0);
            let kind = ext.map(|e| e.kind).unwrap_or_default();
            let has_dyn = ext.is_some_and(|e| !e.dyn_terms.is_empty());
            let rows = if kind == crate::loads::ComboKind::Add && !has_dyn {
                let mut acc: Option<Vec<crate::surface_spring::SoilPressureRow>> = None;
                let mut ok = true;
                let add_rows = |src: &[crate::surface_spring::SoilPressureRow],
                                    factor: f64,
                                    acc: &mut Option<Vec<crate::surface_spring::SoilPressureRow>>| {
                    match acc {
                        None => {
                            *acc = Some(
                                src.iter()
                                    .map(|r| {
                                        let mut r = r.clone();
                                        r.pressure *= factor;
                                        r.force *= factor;
                                        r
                                    })
                                    .collect(),
                            );
                        }
                        Some(rows) => {
                            for r in rows.iter_mut() {
                                if let Some(s) = src
                                    .iter()
                                    .find(|s| s.def_id == r.def_id && s.node == r.node)
                                {
                                    r.pressure += factor * s.pressure;
                                    r.force += factor * s.force;
                                    r.lifted |= s.lifted;
                                    r.fully_lifted &= s.fully_lifted;
                                }
                            }
                        }
                    }
                };
                for term in &combo.terms {
                    match surface_report.cases.iter().find(|c| c.case == term.case.0) {
                        Some(c) => {
                            let src = c.pressures.clone();
                            add_rows(&src, term.factor, &mut acc);
                        }
                        None => ok = false,
                    }
                }
                if let Some(e) = ext {
                    for &(id, factor) in &e.sub {
                        match surface_report
                            .combo_pressures
                            .iter()
                            .find(|(c, _)| *c == id)
                            .and_then(|(_, r)| r.clone())
                        {
                            Some(src) => add_rows(&src, factor, &mut acc),
                            None => ok = false,
                        }
                    }
                }
                if ok { acc } else { None }
            } else {
                None
            };
            surface_report.combo_pressures.push((combo.id.0, rows));
        }
    }
    // B1b combo soil-spring rows: Add combinations superpose the
    // per-case rows (linear springs, exact); envelope / Abs / SRSS
    // / interval combinations are cleared, like B1a soil pressure.
    if !soil_expansion.is_empty() {
        for combo in edit.combinations() {
            let ext = edit.loads().combo(combo.id.0);
            let kind = ext.map(|e| e.kind).unwrap_or_default();
            let has_dyn = ext.is_some_and(|e| !e.dyn_terms.is_empty());
            let rows = if kind == crate::loads::ComboKind::Add && !has_dyn {
                let mut acc: Option<Vec<crate::soil_spring::SoilSpringRow>> = None;
                let mut ok = true;
                let add_rows =
                    |src: &[crate::soil_spring::SoilSpringRow],
                     factor: f64,
                     acc: &mut Option<Vec<crate::soil_spring::SoilSpringRow>>| {
                        match acc {
                            None => {
                                *acc = Some(
                                    src.iter()
                                        .map(|r| {
                                            let mut r = r.clone();
                                            r.ux *= factor;
                                            r.uy *= factor;
                                            r.fx *= factor;
                                            r.fy *= factor;
                                            r.px *= factor;
                                            r.py *= factor;
                                            r
                                        })
                                        .collect(),
                                );
                            }
                            Some(rows) => {
                                for r in rows.iter_mut() {
                                    if let Some(s) = src
                                        .iter()
                                        .find(|s| s.def_id == r.def_id && s.node == r.node)
                                    {
                                        r.ux += factor * s.ux;
                                        r.uy += factor * s.uy;
                                        r.fx += factor * s.fx;
                                        r.fy += factor * s.fy;
                                        r.px += factor * s.px;
                                        r.py += factor * s.py;
                                    }
                                }
                            }
                        }
                    };
                for term in &combo.terms {
                    match soil_report.cases.iter().find(|c| c.case == term.case.0) {
                        Some(c) => {
                            let src = c.rows.clone();
                            add_rows(&src, term.factor, &mut acc);
                        }
                        None => ok = false,
                    }
                }
                if let Some(e) = ext {
                    for &(id, factor) in &e.sub {
                        match soil_report
                            .combo_rows
                            .iter()
                            .find(|(c, _)| *c == id)
                            .and_then(|(_, r)| r.clone())
                        {
                            Some(src) => add_rows(&src, factor, &mut acc),
                            None => ok = false,
                        }
                    }
                }
                if ok { acc } else { None }
            } else {
                None
            };
            soil_report.combo_rows.push((combo.id.0, rows));
        }
    }
    result.surface_springs = surface_report;
    result.soil_springs = soil_report;
    crate::progress::step(1.0, "done")?;
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::{ComboTerm, NodalLoadSpec};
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

    /// The viewport stage slider shows exactly what the dialog step click
    /// shows (bit for bit) and never re-solves or edits the model.
    #[test]
    fn stage_slider_equals_dialog_click_and_does_not_resolve() {
        use crate::result_view::StageResultSource;
        let mut p = Project::empty();
        p.load_model("P8".into(), crate::stage::p8_demo_bridge());
        p.solve().unwrap();
        let rev = p.model.as_ref().unwrap().revision();
        let solved = p.analysis.as_ref().unwrap().solved_revision();
        let n = p
            .analysis
            .as_ref()
            .unwrap()
            .stages
            .as_ref()
            .unwrap()
            .n_steps() as u32;
        assert!(n > 2);
        for id in [0, n / 2, n - 1] {
            p.set_active_dynamic(ActiveResult::Stage, id);
            let dialog = p.analysis_result().unwrap().clone();
            p.set_active_dynamic(ActiveResult::Case, 0); // switch away
            p.set_stage_step(id, StageResultSource::Total);
            assert_eq!(p.active_result_kind(), ActiveResult::Stage);
            assert_eq!(p.active_result_id().0, id);
            let slider = p.analysis_result().unwrap();
            let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
            assert_eq!(bits(&slider.displacements), bits(&dialog.displacements));
            assert_eq!(bits(&slider.reactions), bits(&dialog.reactions));
            let ef = |r: &FrameAnalysisResult3D| {
                r.member_end_forces
                    .iter()
                    .flatten()
                    .map(|x| x.to_bits())
                    .collect::<Vec<_>>()
            };
            assert_eq!(ef(slider), ef(&dialog));
        }
        // Increment / Final are display variants of the same solve.
        p.set_stage_step(1, StageResultSource::Final);
        assert_eq!(p.active_result_kind(), ActiveResult::Stage);
        p.set_stage_step(1, StageResultSource::Increment);
        assert_eq!(p.analysis_status(), AnalysisStatus::Current);
        assert_eq!(p.model.as_ref().unwrap().revision(), rev);
        assert_eq!(p.analysis.as_ref().unwrap().solved_revision(), solved);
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
            .find(|n| n.z > 0.0)
            .map(|n| n.id)
            .expect("portal has elevated nodes");
        m.set_active_case(ll).unwrap();
        m.set_nodal_load(top_right, NodalLoadSpec::new(0.0, 0.0, -3e3, 0.0, 0.0, 0.0))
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
                _ => unreachable!("static cases only"),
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
}
