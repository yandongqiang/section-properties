//! Envelopes over solved 3-D frame results: per-component extrema, governing
//! source indices, tie-break, validation and the one-factorisation contract.
//!
//! The model is a cantilever with three single-component tip loads, so every
//! expected extreme in `envelope_picks_per_component_extremes` is either a
//! closed-form cantilever value (`P L³/3EI`, `P L²/2EI`, `P L/EA`) or a
//! support reaction from statics.

#![allow(non_snake_case)]

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use section_properties::fea::SparseMatrix;
use section_properties::fea::solver::{
    LinearSolver, SolverCapabilities, SolverError, SolverRegistry,
};
use structural_analysis::{
    EnvelopeSource, FemError, FrameAnalysisResult3D, FrameEnvelope3D, FrameLoadCase3D,
    FrameLoadCombination3D, FrameModel3D, FrameSection3D,
};

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

const L: f64 = 2.0;
const E: f64 = 200e9;
const IY: f64 = 1e-6;
const IZ: f64 = 2e-6;
const AREA: f64 = 1e-3;

fn section() -> FrameSection3D {
    FrameSection3D::new(E, 80e9, AREA, IY, IZ, 3e-6).unwrap()
}

/// Cantilever along +X: node 0 fully fixed, node 1 free at `x = L`.
fn cantilever() -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(L, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), [0.0, 0.0, 1.0]).unwrap();
    m.fix_node(n0).unwrap();
    m
}

/// `A`: tip `Fy = −1000` N.
fn case_a() -> FrameLoadCase3D {
    let mut c = FrameLoadCase3D::new("A");
    c.add_nodal_load(1, 1, -1000.0).unwrap();
    c
}

/// `B`: tip `Fy = +2000` N (opposite sign, larger magnitude).
fn case_b() -> FrameLoadCase3D {
    let mut c = FrameLoadCase3D::new("B");
    c.add_nodal_load(1, 1, 2000.0).unwrap();
    c
}

/// `C`: tip `Fx = +5000` N (axial tension; no bending at all).
fn case_c() -> FrameLoadCase3D {
    let mut c = FrameLoadCase3D::new("C");
    c.add_nodal_load(1, 0, 5000.0).unwrap();
    c
}

fn three_cases() -> Vec<FrameLoadCase3D> {
    vec![case_a(), case_b(), case_c()]
}

fn flat_end_forces(result: &FrameAnalysisResult3D) -> Vec<f64> {
    result.member_end_forces.iter().flatten().copied().collect()
}

fn flat_springs(result: &FrameAnalysisResult3D) -> Vec<f64> {
    result.spring_forces.iter().flatten().copied().collect()
}

fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= tol * (1.0 + expected.abs()),
        "{label}: got {actual}, expected {expected} (tol {tol:e})"
    );
}

/// Every scalar of `max` / `min` is a copy of the governing source's scalar and
/// `max >= min` holds component by component, for one vector pair.
fn assert_extreme_pair(
    label: &str,
    max: &[f64],
    min: &[f64],
    governing_max: &[usize],
    governing_min: &[usize],
    sources: &[&[f64]],
) {
    assert_eq!(max.len(), min.len(), "{label}: max/min length mismatch");
    assert_eq!(
        max.len(),
        governing_max.len(),
        "{label}: governing_max length"
    );
    assert_eq!(
        max.len(),
        governing_min.len(),
        "{label}: governing_min length"
    );
    for i in 0..max.len() {
        assert!(
            max[i] >= min[i],
            "{label}[{i}]: max {} < min {}",
            max[i],
            min[i]
        );
        let from_max = sources[governing_max[i]][i];
        let from_min = sources[governing_min[i]][i];
        assert_eq!(
            max[i], from_max,
            "{label}[{i}]: max is not the governing source {}'s value",
            governing_max[i]
        );
        assert_eq!(
            min[i], from_min,
            "{label}[{i}]: min is not the governing source {}'s value",
            governing_min[i]
        );
    }
}

fn source_vectors<'a>(
    results: &'a [FrameAnalysisResult3D],
    pick: fn(&'a FrameAnalysisResult3D) -> Vec<f64>,
) -> Vec<Vec<f64>> {
    results.iter().map(pick).collect()
}

fn refs(vectors: &[Vec<f64>]) -> Vec<&[f64]> {
    vectors.iter().map(Vec::as_slice).collect()
}

// ---------------------------------------------------------------------------
// 1. per-component extremes with hand-computed governing sources
// ---------------------------------------------------------------------------

#[test]
fn envelope_picks_per_component_extremes() {
    let model = cantilever();
    let cases = three_cases();
    let prepared = model.prepare().unwrap();

    // The three source results, solved independently of the envelope.
    let sources: Vec<FrameAnalysisResult3D> = prepared
        .solve_cases(&cases)
        .unwrap()
        .into_iter()
        .map(|c| c.result)
        .collect();

    let mut envelope = FrameEnvelope3D::new("ENV");
    for i in 0..3 {
        envelope.add_source(EnvelopeSource::Case(i)).unwrap();
    }
    let env = prepared.solve_envelope(&envelope, &cases, &[]).unwrap();

    // ── displacements: 2 nodes × 6 ────────────────────────────────────
    // Node 0 is fixed (all exactly zero, tie → source 0).  Node 1:
    //   ux  — only C pulls axially, so max = C(2), min = A(0)'s zero.
    //   uy  — A negative, B positive, C zero: max = B(1), min = A(0).
    //   uz / rx / ry — identically zero: tie → source 0 for both.
    //   rz  — same ordering as uy: max = B(1), min = A(0).
    let expected_disp_max_gov = [0usize, 0, 0, 0, 0, 0, 2, 1, 0, 0, 0, 1];
    let expected_disp_min_gov = [0usize, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    assert_eq!(env.governing_max.displacements, expected_disp_max_gov);
    assert_eq!(env.governing_min.displacements, expected_disp_min_gov);

    // Closed-form values at the tip.  With `ref = +Z` a member along +X has
    // local `y = +Z`, `z = −Y`, so a **global** `Fy` bends about the local y
    // axis and therefore uses `Iy`:
    //   uy = P L³ / 3EI_y,  rz = P L² / 2EI_y,  ux = P L / EA.
    let ux_tip = 5000.0 * L / (E * AREA);
    let uy_a = -1000.0 * L.powi(3) / (3.0 * E * IY);
    let uy_b = 2000.0 * L.powi(3) / (3.0 * E * IY);
    let rz_a = -1000.0 * L.powi(2) / (2.0 * E * IY);
    let rz_b = 2000.0 * L.powi(2) / (2.0 * E * IY);

    assert_close(env.max.displacements[6], ux_tip, 1e-12, "max ux tip");
    assert_close(env.min.displacements[6], 0.0, 1e-12, "min ux tip");
    assert_close(env.max.displacements[7], uy_b, 1e-12, "max uy tip");
    assert_close(env.min.displacements[7], uy_a, 1e-12, "min uy tip");
    assert_close(env.max.displacements[11], rz_b, 1e-12, "max rz tip");
    assert_close(env.min.displacements[11], rz_a, 1e-12, "min rz tip");

    // ── reactions: node 0 only (node 1 is free → round-off noise) ─────
    //   Rx = −Fx of C only → max = A(0) (zero), min = C(2).
    //   Ry = −Fy → A(0) has +1000, B(1) has −2000.
    //   Rz / Mx / My = 0 → tie → source 0.
    //   Mz = −L·Fy → A(0) has +2000, B(1) has −4000.
    let expected_react_max_gov = [0usize, 0, 0, 0, 0, 0];
    let expected_react_min_gov = [2usize, 1, 0, 0, 0, 1];
    assert_eq!(
        &env.governing_max.reactions[..6],
        &expected_react_max_gov[..]
    );
    assert_eq!(
        &env.governing_min.reactions[..6],
        &expected_react_min_gov[..]
    );

    assert_close(env.max.reactions[0], 0.0, 1e-12, "max Rx");
    assert_close(env.min.reactions[0], -5000.0, 1e-12, "min Rx");
    assert_close(env.max.reactions[1], 1000.0, 1e-12, "max Ry");
    assert_close(env.min.reactions[1], -2000.0, 1e-12, "min Ry");
    assert_close(env.max.reactions[5], 2000.0, 1e-12, "max Mz");
    assert_close(env.min.reactions[5], -4000.0, 1e-12, "min Mz");

    // Free-DOF reactions are equilibrium zeros; only their ordering is
    // guaranteed, so check the range rather than a governing index.
    for dof in 6..12 {
        assert!(env.max.reactions[dof].abs() < 1e-6, "reaction[{dof}] max");
        assert!(env.min.reactions[dof].abs() < 1e-6, "reaction[{dof}] min");
    }

    // ── member end forces / springs / grounded springs ────────────────
    // Twelve local end-force components inherit the ordering of the load
    // components above; assert the governing-source contract on every one.
    let end_force_sources = source_vectors(&sources, flat_end_forces);
    assert_eq!(env.governing_max.member_end_forces.len(), 12);
    assert_eq!(env.governing_min.member_end_forces.len(), 12);
    assert_extreme_pair(
        "member_end_forces",
        &flat_end_forces(&env.max),
        &flat_end_forces(&env.min),
        &env.governing_max.member_end_forces,
        &env.governing_min.member_end_forces,
        &refs(&end_force_sources),
    );

    // This model has no connectors: the vectors are empty but the layouts
    // must still agree.
    assert!(env.max.spring_forces.is_empty());
    assert!(env.max.ground_spring_forces.is_empty());
    assert!(env.governing_max.spring_forces.is_empty());
    assert!(env.governing_max.ground_spring_forces.is_empty());

    // And the same contract on displacements and reactions (all components).
    let disp_sources = source_vectors(&sources, |r| r.displacements.clone());
    assert_extreme_pair(
        "displacements",
        &env.max.displacements,
        &env.min.displacements,
        &env.governing_max.displacements,
        &env.governing_min.displacements,
        &refs(&disp_sources),
    );
    let reaction_sources = source_vectors(&sources, |r| r.reactions.clone());
    assert_extreme_pair(
        "reactions",
        &env.max.reactions,
        &env.min.reactions,
        &env.governing_max.reactions,
        &env.governing_min.reactions,
        &refs(&reaction_sources),
    );

    // The envelope copies the structure description of the sources.
    assert_eq!(env.max.n_nodes, 2);
    assert_eq!(env.max.n_members, 1);
    assert_eq!(env.max.member_nodes, sources[0].member_nodes);
    assert_eq!(env.envelope.name, "ENV");
    assert_eq!(env.envelope.sources.len(), 3);
}

// ---------------------------------------------------------------------------
// 2. a linear combination may be a source
// ---------------------------------------------------------------------------

#[test]
fn envelope_over_combination_sources() {
    let model = cantilever();
    let cases = three_cases();
    let prepared = model.prepare().unwrap();

    // `c1 = A + B` → net tip Fy = +1000 N.
    let mut c1 = FrameLoadCombination3D::new("A+B");
    c1.add_term(0, 1.0).unwrap();
    c1.add_term(1, 1.0).unwrap();
    let combos = vec![c1];

    let combo_result = prepared.solve_combination(&combos[0], &cases).unwrap();
    let case_a_result = prepared.solve_case(&cases[0]).unwrap();

    let mut envelope = FrameEnvelope3D::new("ENV");
    envelope.add_source(EnvelopeSource::Case(0)).unwrap();
    envelope.add_source(EnvelopeSource::Combination(0)).unwrap();
    let env = prepared.solve_envelope(&envelope, &cases, &combos).unwrap();

    // Tip uy: A = −P L³/3EI_y, c1 = +P L³/3EI_y with the same magnitude.
    let value = 1000.0 * L.powi(3) / (3.0 * E * IY);
    assert_close(env.max.displacements[7], value, 1e-12, "max uy tip");
    assert_close(env.min.displacements[7], -value, 1e-12, "min uy tip");

    // The maximum is governed by the combination (source 1).
    assert_eq!(env.governing_max.displacements[7], 1);
    assert_eq!(env.governing_min.displacements[7], 0);

    // Exactness: the max component *is* the combination's value, not a
    // recomputation of it.
    assert_eq!(
        env.max.displacements[7],
        combo_result.result.displacements[7]
    );
    assert_eq!(
        env.min.displacements[7],
        case_a_result.result.displacements[7]
    );

    // Base Ry: the case has +1000 N, the combination (A + B) has
    // 1000 − 2000 = −1000 N, so they govern the max and the min respectively.
    assert_eq!(env.governing_max.reactions[1], 0);
    assert_eq!(env.governing_min.reactions[1], 1);
}

// ---------------------------------------------------------------------------
// 3. ties are broken by the earliest source
// ---------------------------------------------------------------------------

#[test]
fn envelope_tie_breaks_to_the_earliest_source() {
    let model = cantilever();
    // Two independent cases with identical loads.
    let cases = vec![case_a(), {
        let mut c = FrameLoadCase3D::new("A'");
        c.add_nodal_load(1, 1, -1000.0).unwrap();
        c
    }];
    let prepared = model.prepare().unwrap();

    let mut envelope = FrameEnvelope3D::new("ENV");
    envelope.add_source(EnvelopeSource::Case(0)).unwrap();
    envelope.add_source(EnvelopeSource::Case(1)).unwrap();
    let env = prepared.solve_envelope(&envelope, &cases, &[]).unwrap();

    // Identical results → every component ties → source 0 wins everywhere,
    // for both the maximum and the minimum.
    assert!(env.governing_max.displacements.iter().all(|&g| g == 0));
    assert!(env.governing_min.displacements.iter().all(|&g| g == 0));
    assert!(env.governing_max.reactions.iter().all(|&g| g == 0));
    assert!(env.governing_min.reactions.iter().all(|&g| g == 0));
    assert!(env.governing_max.member_end_forces.iter().all(|&g| g == 0));
    assert!(env.governing_min.member_end_forces.iter().all(|&g| g == 0));

    assert_eq!(env.max.displacements, env.min.displacements);
    assert_eq!(env.max.displacements, {
        let r = prepared.solve_case(&cases[1]).unwrap();
        r.result.displacements
    });
}

// ---------------------------------------------------------------------------
// 4. validation
// ---------------------------------------------------------------------------

#[test]
fn envelope_rejects_empty_and_out_of_range_and_nested() {
    let model = cantilever();
    let cases = three_cases();
    let mut c1 = FrameLoadCombination3D::new("c1");
    c1.add_term(0, 1.0).unwrap();
    let combos = vec![c1];
    let prepared = model.prepare().unwrap();

    // 4a. No sources at all.
    let empty = FrameEnvelope3D::new("EMPTY");
    let error = prepared
        .solve_envelope(&empty, &cases, &combos)
        .unwrap_err();
    assert!(matches!(error, FemError::InvalidInput(_)), "{error}");
    assert!(error.to_string().contains("no sources"), "{error}");

    // 4b. Case index out of range — the message names the offending index.
    let mut bad_case = FrameEnvelope3D::new("BAD_CASE");
    bad_case.add_source(EnvelopeSource::Case(7)).unwrap();
    let error = prepared
        .solve_envelope(&bad_case, &cases, &combos)
        .unwrap_err();
    assert!(matches!(error, FemError::InvalidInput(_)), "{error}");
    let text = error.to_string();
    assert!(text.contains('7') && text.contains("case 7"), "{error}");

    // 4c. Combination index out of range.  This is the only "nested" shape the
    // core can see: `FrameLoadCombination3D` terms index *cases*, so an
    // envelope-of-envelope cannot be constructed in this crate at all — the
    // app layer, which carries the linear/envelope kind, rejects nesting
    // (`envelope_combination_is_validated`).  Anything pointing outside the
    // supplied combination slice is rejected with the offending index.
    let mut bad_combo = FrameEnvelope3D::new("BAD_COMBO");
    bad_combo
        .add_source(EnvelopeSource::Combination(3))
        .unwrap();
    let error = prepared
        .solve_envelope(&bad_combo, &cases, &combos)
        .unwrap_err();
    assert!(matches!(error, FemError::InvalidInput(_)), "{error}");
    let text = error.to_string();
    assert!(text.contains("combination 3"), "{error}");

    // 4d. A duplicated source contributes nothing and is refused at
    // construction time.
    let mut duplicate = FrameEnvelope3D::new("DUP");
    duplicate.add_source(EnvelopeSource::Case(0)).unwrap();
    let error = duplicate.add_source(EnvelopeSource::Case(0)).unwrap_err();
    assert!(matches!(error, FemError::InvalidInput(_)), "{error}");
}

// ---------------------------------------------------------------------------
// 5. one factorisation, one back-substitution per source
// ---------------------------------------------------------------------------

struct CountingSolver {
    inner: Box<dyn LinearSolver>,
    factor_calls: Arc<AtomicUsize>,
    solve_calls: Arc<AtomicUsize>,
}

impl LinearSolver for CountingSolver {
    fn name(&self) -> &'static str {
        "counting"
    }
    fn capabilities(&self) -> SolverCapabilities {
        self.inner.capabilities()
    }
    fn factor(&mut self, matrix: &SparseMatrix) -> Result<(), SolverError> {
        self.factor_calls.fetch_add(1, Ordering::SeqCst);
        self.inner.factor(matrix)
    }
    fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, SolverError> {
        self.solve_calls.fetch_add(1, Ordering::SeqCst);
        self.inner.solve(rhs)
    }
}

#[test]
fn envelope_uses_one_factorization() {
    let factor_calls = Arc::new(AtomicUsize::new(0));
    let solve_calls = Arc::new(AtomicUsize::new(0));

    let inner = SolverRegistry::default()
        .create("dense")
        .expect("dense backend is registered by default");

    let model = cantilever();
    let prepared = model
        .prepare_with_solver(Box::new(CountingSolver {
            inner,
            factor_calls: Arc::clone(&factor_calls),
            solve_calls: Arc::clone(&solve_calls),
        }))
        .unwrap();
    assert_eq!(
        factor_calls.load(Ordering::SeqCst),
        1,
        "prepare factors once"
    );

    let cases = three_cases();
    let mut c1 = FrameLoadCombination3D::new("A+B");
    c1.add_term(0, 1.0).unwrap();
    c1.add_term(1, 1.0).unwrap();
    let combos = vec![c1];

    // Four sources: three cases and one linear combination.
    let mut envelope = FrameEnvelope3D::new("ENV");
    for i in 0..3 {
        envelope.add_source(EnvelopeSource::Case(i)).unwrap();
    }
    envelope.add_source(EnvelopeSource::Combination(0)).unwrap();

    let before = solve_calls.load(Ordering::SeqCst);
    let env = prepared.solve_envelope(&envelope, &cases, &combos).unwrap();
    let solves = solve_calls.load(Ordering::SeqCst) - before;

    assert_eq!(
        factor_calls.load(Ordering::SeqCst),
        1,
        "an envelope must reuse the single factorisation"
    );
    assert_eq!(
        solves, 4,
        "four sources must cost exactly four back-substitutions, got {solves}"
    );
    assert_eq!(env.governing_max.displacements.len(), 12);
}

// ---------------------------------------------------------------------------
// 6. a single source is that source
// ---------------------------------------------------------------------------

#[test]
fn envelope_single_source_equals_that_source() {
    let model = cantilever();
    let cases = three_cases();
    let prepared = model.prepare().unwrap();
    let source = prepared.solve_case(&cases[1]).unwrap();

    let mut envelope = FrameEnvelope3D::new("SINGLE");
    envelope.add_source(EnvelopeSource::Case(1)).unwrap();
    let env = prepared.solve_envelope(&envelope, &cases, &[]).unwrap();

    assert_eq!(env.max.displacements, source.result.displacements);
    assert_eq!(env.min.displacements, source.result.displacements);
    assert_eq!(env.max.reactions, source.result.reactions);
    assert_eq!(env.min.reactions, source.result.reactions);
    assert_eq!(flat_end_forces(&env.max), flat_end_forces(&source.result));
    assert_eq!(flat_end_forces(&env.min), flat_end_forces(&source.result));
    assert_eq!(flat_springs(&env.max), flat_springs(&source.result));
    assert_eq!(
        env.max.ground_spring_forces,
        source.result.ground_spring_forces
    );

    for governing in [&env.governing_max, &env.governing_min] {
        assert!(governing.displacements.iter().all(|&g| g == 0));
        assert!(governing.reactions.iter().all(|&g| g == 0));
        assert!(governing.member_end_forces.iter().all(|&g| g == 0));
        assert!(governing.spring_forces.iter().all(|&g| g == 0));
        assert!(governing.ground_spring_forces.iter().all(|&g| g == 0));
    }
}
