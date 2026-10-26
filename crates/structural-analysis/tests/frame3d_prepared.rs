//! `PreparedFrameAnalysis3D`: assemble/condense/factor once, then one
//! back-substitution per case or combination.
//!
//! Case results are compared against independent `FrameSolver3D` solves of the
//! same loads, so any divergence in the prepared path (missing equivalent
//! member loads, wrong condensation, stale factorisation) shows up as a
//! mismatch.

#![allow(non_snake_case)]

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use section_properties::fea::SparseMatrix;
use section_properties::fea::solver::{
    LinearSolver, SolverCapabilities, SolverError, SolverRegistry,
};
use structural_analysis::{
    Dof3D, FemError, FrameAnalysisResult3D, FrameLoadCase3D, FrameLoadCombination3D,
    FrameMemberLoad, FrameModel3D, FrameSection3D, SpringStiffness,
};

// ---------------------------------------------------------------------------
// Model + comparison helpers
// ---------------------------------------------------------------------------

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 1e-6, 2e-6, 3e-6).unwrap()
}

const REF: [f64; 3] = [0.0, 0.0, 1.0];
/// Reference vector for **vertical** members (global z axis).
const REF_COLUMN: [f64; 3] = [1.0, 0.0, 0.0];

/// Portal with a connector spring (1–2) and a grounded spring (node 1, ry),
/// and base node 0 settled by `n0_uz`.
///
/// ```text
///      1 ════════ 2        z = 3      ═══ = member + axial connector spring
///      │          │                  ⟂   = grounded spring on ry at node 1
///      0 ──────── 3        z = 0      (0 and 3 fully fixed)
/// ```
fn portal_with_settlement(n0_uz: f64) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(0.0, 0.0, 3.0).unwrap();
    let n2 = m.add_node(5.0, 0.0, 3.0).unwrap();
    let n3 = m.add_node(5.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF_COLUMN).unwrap();
    m.add_member(n1, n2, section(), REF).unwrap();
    m.add_member(n2, n3, section(), REF_COLUMN).unwrap();
    // Node 0 fixed DOF by DOF so the uz value can be offset.
    m.fix_dof(n0, Dof3D::Ux, 0.0).unwrap();
    m.fix_dof(n0, Dof3D::Uy, 0.0).unwrap();
    m.fix_dof(n0, Dof3D::Uz, n0_uz).unwrap();
    m.fix_dof(n0, Dof3D::Rx, 0.0).unwrap();
    m.fix_dof(n0, Dof3D::Ry, 0.0).unwrap();
    m.fix_dof(n0, Dof3D::Rz, 0.0).unwrap();
    m.fix_node(n3).unwrap();
    m.add_spring(n1, n2, SpringStiffness::axial(2.0e7), REF)
        .unwrap();
    m.add_ground_spring(n1, 4, 5.0e6).unwrap();
    m
}

fn portal() -> FrameModel3D {
    portal_with_settlement(0.0)
}

/// Apply a case verbatim to a model (the direct-solve oracle).
fn apply(model: &mut FrameModel3D, case: &FrameLoadCase3D) {
    let mut per_node: std::collections::BTreeMap<usize, [f64; 6]> =
        std::collections::BTreeMap::new();
    for &(node, dof, value) in &case.nodal_forces {
        per_node.entry(node).or_insert([0.0; 6])[dof] += value;
    }
    for (node, f) in per_node {
        model
            .add_nodal_load(node, f[0], f[1], f[2], f[3], f[4], f[5])
            .unwrap();
    }
    for load in &case.member_loads {
        model.add_member_load(*load).unwrap();
    }
}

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
            "{label}[{i}]: got {a}, expected {e} (tol {tol:e})"
        );
    }
}

fn end_forces(r: &FrameAnalysisResult3D) -> Vec<f64> {
    r.member_end_forces.iter().flatten().copied().collect()
}

fn spring_forces(r: &FrameAnalysisResult3D) -> Vec<f64> {
    r.spring_forces.iter().flatten().copied().collect()
}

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
        &end_forces(got),
        &end_forces(want),
        tol,
        &format!("{label}.member_end_forces"),
    );
    assert_close(
        &spring_forces(got),
        &spring_forces(want),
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

// ---------------------------------------------------------------------------
// 5. prepared == independent solves, for every result vector
// ---------------------------------------------------------------------------

fn five_cases() -> Vec<FrameLoadCase3D> {
    let mut c0 = FrameLoadCase3D::new("nodal");
    c0.add_nodal_load(1, 2, -1.0e4).unwrap();
    c0.add_nodal_load(2, 1, 2.0e3).unwrap();

    let mut c1 = FrameLoadCase3D::new("uniform");
    c1.add_member_load(FrameMemberLoad::UniformY {
        member_idx: 1,
        q_y: -5.0e3,
    })
    .unwrap();

    let mut c2 = FrameLoadCase3D::new("point");
    c2.add_member_load(FrameMemberLoad::PointLoad {
        member_idx: 1,
        xi: 0.4,
        f_x: 0.0,
        f_y: 0.0,
        f_z: -8.0e3,
    })
    .unwrap();

    let mut c3 = FrameLoadCase3D::new("mixed");
    c3.add_nodal_load(2, 0, 1.0e4).unwrap();
    c3.add_member_load(FrameMemberLoad::UniformZ {
        member_idx: 0,
        q_z: -2.0e3,
    })
    .unwrap();
    c3.add_member_load(FrameMemberLoad::LinearY {
        member_idx: 1,
        q_i: 0.0,
        q_j: -1.0e3,
    })
    .unwrap();

    let mut c4 = FrameLoadCase3D::new("torsion");
    c4.add_nodal_load(1, 4, 5.0e3).unwrap();
    c4.add_member_load(FrameMemberLoad::UniformAxial {
        member_idx: 0,
        q_x: 1.0e3,
    })
    .unwrap();

    vec![c0, c1, c2, c3, c4]
}

#[test]
fn prepared_matches_individual() {
    let model = portal();
    let cases = five_cases();

    let prepared = model.prepare().unwrap();
    assert!(
        prepared.solver_name().is_some(),
        "a model with free DOFs must have a factored solver"
    );
    let prepared_results = prepared.solve_cases(&cases).unwrap();
    assert_eq!(prepared_results.len(), cases.len());

    for (i, (case, got)) in cases.iter().zip(&prepared_results).enumerate() {
        let mut oracle_model = portal();
        apply(&mut oracle_model, case);
        let want = oracle_model.solve().unwrap();

        assert_results_match(
            &got.result,
            &want,
            1e-10,
            &format!("case{i}({})", case.name),
        );

        // The result echoes the case's own member loads.
        assert_eq!(got.member_loads.len(), case.member_loads.len());
        assert_eq!(got.case.name, case.name);

        // Guard against a vacuous comparison: the case must actually move
        // the structure, and at least one member end force must be non-zero.
        let max_u = want
            .displacements
            .iter()
            .fold(0.0f64, |a, b| a.max(b.abs()));
        assert!(max_u > 1e-14, "case {i} produced no displacement");
        let max_f = end_forces(&want).iter().fold(0.0f64, |a, b| a.max(b.abs()));
        assert!(max_f > 1e-6, "case {i} produced no member end forces");
    }
}

// ---------------------------------------------------------------------------
// 6. factor once, solve once per case/combination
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
fn factor_is_called_once() {
    let factor_calls = Arc::new(AtomicUsize::new(0));
    let solve_calls = Arc::new(AtomicUsize::new(0));

    let inner = SolverRegistry::default()
        .create("dense")
        .expect("dense backend is registered by default");
    // Factoring must not happen before `prepare` sees the reduced matrix.
    assert_eq!(factor_calls.load(Ordering::SeqCst), 0);

    let model = portal();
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
        "prepare must factor exactly once"
    );
    assert_eq!(
        solve_calls.load(Ordering::SeqCst),
        0,
        "prepare must not solve"
    );
    assert_eq!(prepared.solver_name(), Some("counting"));

    let cases = five_cases();
    let results = prepared.solve_cases(&cases).unwrap();
    assert_eq!(results.len(), 5);
    assert_eq!(
        solve_calls.load(Ordering::SeqCst),
        5,
        "each case needs exactly one back-substitution"
    );

    let mut c1 = FrameLoadCombination3D::new("c1");
    c1.add_term(0, 1.35).unwrap();
    c1.add_term(1, 1.4).unwrap();
    let mut c2 = FrameLoadCombination3D::new("c2");
    c2.add_term(2, 1.0).unwrap();
    c2.add_term(3, 0.9).unwrap();
    c2.add_term(4, 0.5).unwrap();
    prepared.solve_combination(&c1, &cases).unwrap();
    prepared.solve_combination(&c2, &cases).unwrap();

    assert_eq!(
        factor_calls.load(Ordering::SeqCst),
        1,
        "no case or combination may re-factorise"
    );
    assert_eq!(
        solve_calls.load(Ordering::SeqCst),
        7,
        "5 cases + 2 combinations = 7 back-substitutions"
    );
    println!(
        "counting solver: factor_calls={} solve_calls={}",
        factor_calls.load(Ordering::SeqCst),
        solve_calls.load(Ordering::SeqCst)
    );
}

// ---------------------------------------------------------------------------
// 7. merged RHS combination == direct solve of the merged case
// ---------------------------------------------------------------------------

#[test]
fn prepared_combination_equals_merged_rhs() {
    let cases = five_cases();
    let model = portal();
    let prepared = model.prepare().unwrap();

    let mut combo = FrameLoadCombination3D::new("1.35D+1.4L");
    combo.add_term(0, 1.35).unwrap();
    combo.add_term(1, 1.4).unwrap();
    let got = prepared.solve_combination(&combo, &cases).unwrap();

    // Independent reference: merge the loads by hand and solve from scratch.
    let mut merged_model = portal();
    for &(node, dof, value) in &cases[0].nodal_forces {
        let mut f = [0.0; 6];
        f[dof] = 1.35 * value;
        merged_model
            .add_nodal_load(node, f[0], f[1], f[2], f[3], f[4], f[5])
            .unwrap();
    }
    for &(node, dof, value) in &cases[1].nodal_forces {
        let mut f = [0.0; 6];
        f[dof] = 1.4 * value;
        merged_model
            .add_nodal_load(node, f[0], f[1], f[2], f[3], f[4], f[5])
            .unwrap();
    }
    for load in &cases[0].member_loads {
        merged_model
            .add_member_load(load.scaled(1.35).unwrap())
            .unwrap();
    }
    for load in &cases[1].member_loads {
        merged_model
            .add_member_load(load.scaled(1.4).unwrap())
            .unwrap();
    }
    let want = merged_model.solve().unwrap();

    assert_results_match(&got.result, &want, 1e-10, "combination");

    // The same answer must also come out of case results + superposition
    // (different summation point, same algebra).
    let case_results = prepared.solve_cases(&cases).unwrap();
    let by_superposition = FrameAnalysisResult3D::superpose(&[
        (&case_results[0].result, 1.35),
        (&case_results[1].result, 1.4),
    ])
    .unwrap();
    assert_results_match(&by_superposition, &want, 1e-9, "superposed");

    // Merged member loads are recorded on the combination result (case 0 is
    // nodal-only, case 1 carries one distributed load).
    assert_eq!(
        got.member_loads.len(),
        cases[0].member_loads.len() + cases[1].member_loads.len()
    );
}

// ---------------------------------------------------------------------------
// 8. a case may not add a constraint
// ---------------------------------------------------------------------------

#[test]
fn prepared_rejects_new_constraint() {
    let model = portal();
    let prepared = model.prepare().unwrap();

    // Node 2, DOF 0 (ux) is free in this model.
    let mut case = FrameLoadCase3D::new("bad");
    case.add_prescribed_displacement(2, 0, 1e-3).unwrap();
    let err = prepared.solve_case(&case).unwrap_err();
    assert!(
        matches!(err, FemError::InvalidInput(_)),
        "constraining a free DOF must be InvalidInput, got {err:?}"
    );

    // Overriding the *value* of an existing constraint is allowed (node 0 is
    // fully fixed at zero; a settlement of -2 mm is a load, not a new DOF).
    let mut settlement = FrameLoadCase3D::new("settlement");
    settlement.add_prescribed_displacement(0, 2, -2e-3).unwrap();
    let result = prepared.solve_case(&settlement).unwrap().result;
    let u = result.displacements[2];
    assert!((u + 2e-3).abs() < 1e-15, "settlement not enforced: u = {u}");

    // And it matches a model whose base was built with that offset.
    let want = portal_with_settlement(-2e-3).solve().unwrap();
    assert_results_match(&result, &want, 1e-10, "settlement");
}

// ---------------------------------------------------------------------------
// 9. fully constrained model: no free DOFs, no division by zero
// ---------------------------------------------------------------------------

#[test]
fn prepared_handles_fully_constrained_model() {
    let mut model = FrameModel3D::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 0.0, 2.0).unwrap();
    model.add_member(a, b, section(), REF_COLUMN).unwrap();
    model.fix_node(a).unwrap();
    model.fix_node(b).unwrap();

    let prepared = model.prepare().unwrap();
    assert!(
        prepared.solver_name().is_none(),
        "a fully constrained model has nothing to factorise"
    );

    let mut case = FrameLoadCase3D::new("axial");
    let p = -1.0e3;
    case.add_nodal_load(b, 2, p).unwrap();

    let result = prepared.solve_case(&case).unwrap().result;

    // Every DOF is prescribed to zero, so the displacement field is zero.
    assert_eq!(result.displacements.len(), 12);
    for (i, &u) in result.displacements.iter().enumerate() {
        assert_eq!(u, 0.0, "displacement[{i}] must be exactly zero");
    }

    // `R = K·u − f` with u = 0 leaves `R = −f`: the reactions balance the
    // applied load exactly at the loaded DOF.
    assert_eq!(result.reactions[6 + 2], -p);
    for (i, &r) in result.reactions.iter().enumerate() {
        if i != 6 + 2 {
            assert_eq!(r, 0.0, "reaction[{i}] must be zero");
        }
    }
    // Equilibrium: reactions + applied = 0.
    assert_eq!(result.reactions[6 + 2] + p, 0.0);

    // No member deformation, so no end forces.
    for (m, f) in result.member_end_forces.iter().enumerate() {
        for (k, &v) in f.iter().enumerate() {
            assert_eq!(v, 0.0, "end force [{m}][{k}] must be zero");
        }
    }

    // Combinations work on the same path.
    let mut combo = FrameLoadCombination3D::new("2×axial");
    combo.add_term(0, 2.0).unwrap();
    let combined = prepared
        .solve_combination(&combo, std::slice::from_ref(&case))
        .unwrap();
    assert_eq!(combined.result.reactions[6 + 2], -2.0 * p);
}
