//! Mechanism detection for the **constrained** 3-D frame system.
//!
//! The old solver-boundary guard (`validate_rotational_restraint`) inferred
//! singularity from the element list: "a solid node with a member framing into
//! it is held". That is a guess, and it is wrong for a member whose **far end
//! is free** — the member frames into the node but its torsional rotation is a
//! rigid-body spin of the member, so the node's rotation is unheld.
//!
//! The detector under test reads the pivots of the factorization the solver
//! actually computes:
//!
//! ```text
//! reject  ⇔  |pivot|_min < 1e-12 · |pivot|_max
//! ```
//!
//! and names the DOFs of the recovered null mode (shifted inverse iteration:
//! `K_ff + σI` is factorised once, `σ = 1e-9 · max K_ii`).
//!
//! The models below are deliberately small: every claim about *which* DOF is
//! named is checked against a hand-derived mechanism.

#![allow(non_snake_case)]

use std::time::Instant;

use section_properties::fea::SparseMatrix;
use section_properties::fea::solver::{
    LinearSolver, PivotScan, SolverCapabilities, SolverError,
    impls::dense_gaussian::DenseGaussianSolver, impls::skyline_ldlt::SkylineLdltSolver,
};
use structural_analysis::{
    Dof3D, FemError, FrameModel3D, FrameSection3D, ShellMaterial, SolidMaterial,
};

// ---------------------------------------------------------------------------
// Shared fixtures
// ---------------------------------------------------------------------------

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap()
}

fn solid_steel() -> SolidMaterial {
    SolidMaterial::new(200.0e9, 0.3).unwrap()
}

fn shell_steel() -> ShellMaterial {
    ShellMaterial::new(200.0e9, 0.3).unwrap()
}

/// A unit Tet4 at the origin with three of its four nodes pinned: the fourth
/// node's translations are held by the solid, its rotations by nothing.
fn pinned_tet(m: &mut FrameModel3D, origin: [f64; 3]) -> ([usize; 4], usize) {
    let [x, y, z] = origin;
    let a = m.add_node(x, y, z).unwrap();
    let b = m.add_node(x + 0.1, y, z).unwrap();
    let c = m.add_node(x, y + 0.1, z).unwrap();
    let d = m.add_node(x, y, z + 0.1).unwrap();
    m.add_solid_tet4([a, b, c, d], solid_steel()).unwrap();
    for n in [b, c, d] {
        m.pin_node(n).unwrap();
    }
    ([a, b, c, d], a)
}

/// The exact gap of the old heuristic: a solid node that a member frames into,
/// with the member's **far end free**.
///
/// The member (along +X) holds the shared node's `uy`/`uz`/`ry`/`rz` as a
/// cantilever, but nothing holds the **torsional** rotation `rx` at either end:
/// `rx_s = rx_t = 1` is a rigid spin of the whole member — a zero-energy mode.
///
/// With `far_translations_fixed` the far end is a slider (translations held,
/// rotations free). That removes the two bending rigid rotations and leaves
/// **only** the torsional mechanism, which is the sharpest way to show which
/// DOF is at fault: `rx` at both ends.
fn solid_node_with_free_ended_member(far_translations_fixed: bool) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    // Member first, so the shared node stays a 6-DOF frame node.
    let s = m.add_node(0.0, 0.0, 0.0).unwrap();
    let t = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.add_member(s, t, section(), [0.0, 0.0, 1.0]).unwrap();
    // Tet4 sharing `s`; its other three nodes are pinned.
    let b = m.add_node(0.1, 0.0, 0.0).unwrap();
    let c = m.add_node(0.0, 0.1, 0.0).unwrap();
    let d = m.add_node(0.0, 0.0, 0.1).unwrap();
    m.add_solid_tet4([s, b, c, d], solid_steel()).unwrap();
    for n in [b, c, d] {
        m.pin_node(n).unwrap();
    }
    if far_translations_fixed {
        for dof in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz] {
            m.fix_dof(t, dof, 0.0).unwrap();
        }
    }
    m.add_nodal_load(t, 0.0, 0.0, 1.0e3, 0.0, 0.0, 0.0).unwrap();
    m
}

/// A lone member released at both ends, resting on translational supports
/// only: the joint rotations are held by nothing.
fn doubly_released_lone_member() -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let i = m.add_node(0.0, 0.0, 0.0).unwrap();
    let j = m.add_node(4.0, 0.0, 0.0).unwrap();
    let idx = m.add_member(i, j, section(), [0.0, 0.0, 1.0]).unwrap();
    m.set_member_releases(
        idx,
        structural_analysis::EndReleases3D::from_array([
            false, false, false, true, true, true, false, false, false, true, true, true,
        ]),
    )
    .unwrap();
    for n in [i, j] {
        for d in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz] {
            m.fix_dof(n, d, 0.0).unwrap();
        }
    }
    m.add_nodal_load(j, 0.0, 0.0, 1.0e3, 0.0, 0.0, 0.0).unwrap();
    m
}

/// A solid node bolted to a free node by a **purely axial** spring: the node is
/// 6-DOF, but the bolt holds one translation and no rotation.
fn solid_node_with_axial_bolt() -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let (_, a) = pinned_tet(&mut m, [0.0, 0.0, 0.0]);
    let q = m.add_node(0.0, 0.0, 1.0).unwrap();
    m.add_spring(
        a,
        q,
        structural_analysis::SpringStiffness::axial(1.0e5),
        [0.0, 1.0, 0.0],
    )
    .unwrap();
    m.add_nodal_load(a, 1.0e3, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
    m
}

fn assert_named_mechanism(err: &FemError, expected_dof: &str) {
    let msg = err.to_string();
    let lower = msg.to_lowercase();
    assert!(
        lower.contains("mechanism") || lower.contains("singular"),
        "the error must say the system is singular: {msg}"
    );
    assert!(
        msg.contains("node "),
        "the error must name a node index: {msg}"
    );
    assert!(
        msg.contains(expected_dof),
        "the error must name the `{expected_dof}` DOF: {msg}"
    );
    assert!(
        !msg.contains("Solver error: singular matrix"),
        "the raw factorization error is not an actionable message: {msg}"
    );
}

// ---------------------------------------------------------------------------
// 1. The gap in the old heuristic
// ---------------------------------------------------------------------------

/// A solid node with a member framing into it **and a free far end** has an
/// unheld rotation (the member's own torsional spin). The old heuristic saw the
/// member and declared the node held, so this model was accepted and then
/// solved a singular system. It must now be rejected, naming DOFs.
///
/// The free far end also leaves the two bending rigid rotations free, so the
/// null space is three-dimensional (one rigid rotation about each axis); the
/// reported combination must still name a **rotation**, not only translations.
#[test]
fn free_ended_member_on_solid_node_is_rejected() {
    let m = solid_node_with_free_ended_member(false);
    let err = m
        .solve()
        .expect_err("a free-ended member holds no rotational stiffness, so the system is singular");
    println!("free-ended mechanism: {err}");
    assert_named_mechanism(&err, "rotation about");

    // Restrain the far end's translations (a slider: rotations still free).
    // The bending rigid rotations are gone and the **only** mechanism left is
    // the torsional spin of the member, so the message must name `rx`.
    let m = solid_node_with_free_ended_member(true);
    let err = m
        .solve()
        .expect_err("a slider at the far end still leaves the member's torsion unheld");
    println!("torsional mechanism: {err}");
    assert_named_mechanism(&err, "rotation about X");
}

// ---------------------------------------------------------------------------
// 2. Pre-existing mechanism cases
// ---------------------------------------------------------------------------

/// A member released at both ends on translational supports only: the joint
/// rotations it was released from have no stiffness at all.
#[test]
fn doubly_released_member_is_rejected() {
    let m = doubly_released_lone_member();
    let err = m
        .solve()
        .expect_err("a doubly-released lone member is a mechanism");
    println!("doubly-released mechanism: {err}");
    assert_named_mechanism(&err, "rotation");
}

/// The previous `solid_node_with_unrestrained_rotations_is_rejected` behaviour:
/// a solid node held by an axial bolt has rotations that nothing resists.
/// The message must name the node and the DOF, not merely say "singular".
#[test]
fn unrestrained_rotation_is_rejected_with_named_dofs() {
    let m = solid_node_with_axial_bolt();
    let err = m.solve().expect_err("an axial bolt restrains no rotation");
    println!("unrestrained rotation: {err}");
    assert_named_mechanism(&err, "rotation about");
    // The bolt holds the node, so one of the rotations must be the named one.
    let msg = err.to_string();
    assert!(
        msg.contains("node ")
            && (msg.contains("rotation about X")
                || msg.contains("rotation about Y")
                || msg.contains("rotation about Z")),
        "at least one rotation of the bolted node must be named: {msg}"
    );
}

// ---------------------------------------------------------------------------
// 3. No false positives
// ---------------------------------------------------------------------------

fn frame_only_model() -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.0, 3.0).unwrap();
    let c = m.add_node(4.0, 0.0, 3.0).unwrap();
    let d = m.add_node(4.0, 0.0, 0.0).unwrap();
    m.add_member(a, b, section(), [1.0, 0.0, 0.0]).unwrap();
    m.add_member(b, c, section(), [0.0, 0.0, 1.0]).unwrap();
    m.add_member(c, d, section(), [1.0, 0.0, 0.0]).unwrap();
    m.fix_node(a).unwrap();
    m.fix_node(d).unwrap();
    m.add_nodal_load(c, 1.0e4, -5.0e3, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    m
}

/// A 2 × 2 flat plate, clamped on all four edges, transverse load at the
/// centre. Stable on its own, and a member may share the centre node.
fn clamped_plate(n: usize, t: f64, p: f64) -> (FrameModel3D, usize) {
    let mut m = FrameModel3D::new();
    for j in 0..=n {
        for i in 0..=n {
            m.add_node(i as f64 / n as f64, j as f64 / n as f64, 0.0)
                .unwrap();
        }
    }
    for j in 0..n {
        for i in 0..n {
            m.add_shell_quad4(
                [
                    j * (n + 1) + i,
                    j * (n + 1) + i + 1,
                    (j + 1) * (n + 1) + i + 1,
                    (j + 1) * (n + 1) + i,
                ],
                shell_steel(),
                t,
            )
            .unwrap();
        }
    }
    for j in 0..=n {
        for i in 0..=n {
            if i == 0 || i == n || j == 0 || j == n {
                m.fix_node(j * (n + 1) + i).unwrap();
            }
        }
    }
    let centre = (n / 2) * (n + 1) + (n / 2);
    m.add_nodal_load(centre, 0.0, 0.0, -p, 0.0, 0.0, 0.0)
        .unwrap();
    (m, centre)
}

/// A single Hex8 cube, bottom face pinned, top face loaded.
///
/// Node order follows the solid convention: bottom face counter-clockwise,
/// then the top face in the same order.
fn solid_only_model() -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let bottom = [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 1.0, 0.0),
        (0.0, 1.0, 0.0),
    ];
    let mut nodes = [0usize; 8];
    for (k, slot) in nodes.iter_mut().enumerate() {
        let (x, y, z) = if k < 4 {
            bottom[k]
        } else {
            let (x, y, _) = bottom[k - 4];
            (x, y, 1.0)
        };
        *slot = m.add_node(x, y, z).unwrap();
    }
    m.add_solid_hex8(nodes, solid_steel()).unwrap();
    for &n in &nodes[..4] {
        m.pin_node(n).unwrap();
    }
    for &n in &nodes[4..] {
        m.add_nodal_load(n, 0.0, 0.0, -1.0e4, 0.0, 0.0, 0.0)
            .unwrap();
    }
    m
}

/// The clamped plate with a member standing on its centre node.
fn mixed_model() -> FrameModel3D {
    let (mut m, centre) = clamped_plate(2, 0.05, 1.0e3);
    let tip = m.add_node(0.5, 0.5, 2.0).unwrap();
    m.add_member(centre, tip, section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.add_nodal_load(tip, 1.0e3, 0.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    m
}

#[test]
fn stable_model_is_not_flagged() {
    let cases: [(&str, FrameModel3D); 4] = [
        ("frame-only", frame_only_model()),
        ("frame+shell", clamped_plate(2, 0.05, 1.0e3).0),
        ("solid-only", solid_only_model()),
        ("mixed", mixed_model()),
    ];
    for (name, m) in cases {
        let result = m.solve().unwrap_or_else(|e| {
            panic!("`{name}` is a stable structure and must not be rejected: {e}")
        });
        assert!(
            result.displacements.iter().all(|v| v.is_finite()),
            "`{name}` produced non-finite displacements"
        );
    }
}

/// A `1e-3 N/m` spring is **soft but real**. The criterion is relative to the
/// matrix's own largest pivot, so this must not be mistaken for a mechanism
/// (an absolute threshold would flag it).
///
/// The spring carries the axial DOF of a free node that is otherwise held by
/// the surrounding members (all other components are `1e8`), so the soft
/// stiffness really does produce a pivot ~10 orders below the largest.
#[test]
fn soft_spring_is_not_a_mechanism() {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.add_member(a, b, section(), [0.0, 0.0, 1.0]).unwrap();
    m.fix_node(a).unwrap();
    // A free node linked to the tip by a spring that is soft in **axial** only.
    let q = m.add_node(4.0, 0.0, 0.0).unwrap();
    let soft_axial = structural_analysis::SpringStiffness {
        axial: 1.0e-3,
        shear_y: 1.0e8,
        shear_z: 1.0e8,
        torsion: 1.0e8,
        bending_y: 1.0e8,
        bending_z: 1.0e8,
    };
    m.add_spring(b, q, soft_axial, [0.0, 0.0, 1.0]).unwrap();
    m.add_nodal_load(q, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m
        .solve()
        .expect("a 1e-3 N/m spring is a real support, not a mechanism");
    assert!(r.displacements.iter().all(|v| v.is_finite()));
    // The soft DOF really moves by the full load / stiffness.
    let ux = r.displacement(q, Dof3D::Ux).unwrap();
    assert!(
        ux > 1.0,
        "the soft axial support should absorb the unit load, got {ux}"
    );
}

/// A long, slender cantilever: large displacement, small stiffness, but a
/// perfectly determined system.
#[test]
fn slender_member_is_not_flagged() {
    let mut m = FrameModel3D::new();
    let thin = FrameSection3D::new(200e9, 80e9, 1.0e-4, 1.0e-9, 1.0e-9, 1.0e-9).unwrap();
    let mut prev = m.add_node(0.0, 0.0, 0.0).unwrap();
    m.fix_node(prev).unwrap();
    for i in 1..=4 {
        let n = m.add_node(10.0 * i as f64, 0.0, 0.0).unwrap();
        m.add_member(prev, n, thin, [0.0, 0.0, 1.0]).unwrap();
        prev = n;
    }
    m.add_nodal_load(prev, 0.0, -10.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    let r = m
        .solve()
        .expect("a slender cantilever is ill-conditioned, not singular");
    let tip = r.displacement(prev, Dof3D::Uy).unwrap();
    assert!(tip < 0.0 && tip.is_finite(), "tip deflection {tip}");
    assert!(tip.abs() > 0.01, "the tip must move appreciably: {tip}");
}

// ---------------------------------------------------------------------------
// 4. The message itself
// ---------------------------------------------------------------------------

#[test]
fn mechanism_message_names_the_dof() {
    let m = solid_node_with_free_ended_member(true);
    let err = m.solve().unwrap_err();
    let msg = err.to_string();
    println!("message: {msg}");
    // A node index …
    assert!(
        msg.contains("node 0") || msg.contains("node 1"),
        "expected a concrete node index: {msg}"
    );
    // … and a DOF name (the descriptive form, not just an index).
    assert!(
        msg.contains("rotation about") || msg.contains("translation"),
        "expected a DOF name: {msg}"
    );
    // … plus the pivot evidence that made the call.
    let lower = msg.to_lowercase();
    assert!(
        lower.contains("pivot") && lower.contains("relative"),
        "expected the pivot evidence in the message: {msg}"
    );
}

// ---------------------------------------------------------------------------
// 5. Bit identity
// ---------------------------------------------------------------------------

/// The three captured-bits gates must keep passing. They are separate test
/// targets (`--test mixed_shell_frame`, `--test mixed_solid_frame`,
/// `--test self_weight_shells_solids`) holding hex literals captured before
/// the 3-D solver was touched; duplicating those constants here would defeat
/// their purpose, so this gate asserts the literals are still in place **and**
/// proves directly that the new check does not perturb numerics: the same
/// model, the same backend, the same condensation, factorised once *with* the
/// pivot scan and once *without* it, must produce bit-identical results.
#[test]
fn bit_identity_gates_still_pass() {
    for name in [
        "mixed_shell_frame",
        "mixed_solid_frame",
        "self_weight_shells_solids",
    ] {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests")
            .join(format!("{name}.rs"));
        assert!(
            path.is_file(),
            "the captured-bits gate `{name}` must still exist at {path:?}"
        );
        let src = std::fs::read_to_string(&path).unwrap();
        assert!(
            src.contains("to_bits") || src.contains("_BITS"),
            "the captured-bits gate `{name}` must still compare raw bits"
        );
    }

    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    let case = mixed_load_case();

    // A/B on one model: identical work except the pivot scan the check reads.
    // Both use the dense backend, which is what `Auto` picks at this size.
    let m_checked = mixed_model();
    let checked = m_checked.prepare().unwrap().solve_case(&case).unwrap();
    let m_bare = mixed_model();
    let bare = m_bare
        .prepare_with_solver(Box::new(WithoutDetection(Box::new(
            DenseGaussianSolver::new(),
        ))))
        .unwrap()
        .solve_case(&case)
        .unwrap();

    assert_eq!(
        bits(&checked.result.displacements),
        bits(&bare.result.displacements),
        "the singularity check must not change a single bit of a healthy solve"
    );
    assert_eq!(
        bits(&checked.result.reactions),
        bits(&bare.result.reactions),
        "the singularity check must not change a single bit of a healthy solve"
    );

    // … and the same model solved twice is deterministic.
    let again = mixed_model().solve().unwrap();
    let first = mixed_model().solve().unwrap();
    assert_eq!(bits(&first.displacements), bits(&again.displacements));
}

/// The two loads `mixed_model()` carries, as an explicit case (a prepared
/// analysis assembles only the case's own loads).
fn mixed_load_case() -> structural_analysis::FrameLoadCase3D {
    let mut case = structural_analysis::FrameLoadCase3D::new("all");
    // node 4 = plate centre, node 9 = tip of the member standing on it.
    case.add_nodal_load(4, 2, -1.0e3).unwrap();
    case.add_nodal_load(9, 0, 1.0e3).unwrap();
    case
}

// ---------------------------------------------------------------------------
// 6. Cost
// ---------------------------------------------------------------------------

/// Solver wrapper that hides the pivot scan, i.e. exactly the pre-change
/// behaviour: a factorization with no singularity check. Wrapping the *same*
/// backend keeps an A/B comparison honest.
struct WithoutDetection(Box<dyn LinearSolver>);

impl LinearSolver for WithoutDetection {
    fn name(&self) -> &'static str {
        self.0.name()
    }
    fn capabilities(&self) -> SolverCapabilities {
        self.0.capabilities()
    }
    fn factor(&mut self, matrix: &SparseMatrix) -> Result<(), SolverError> {
        self.0.factor(matrix)
    }
    fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, SolverError> {
        self.0.solve(rhs)
    }
    fn pivot_scan(&self) -> Option<PivotScan> {
        None
    }
}

/// 20 parallel 25-member cantilever chains: 500 members, 520 nodes. Stable,
/// and large enough that the check sits on the skyline (not dense) path.
fn five_hundred_member_model() -> FrameModel3D {
    let mut m = FrameModel3D::new();
    for chain in 0..20 {
        let y = chain as f64 * 0.5;
        let mut prev = m.add_node(0.0, y, 0.0).unwrap();
        m.fix_node(prev).unwrap();
        for i in 1..=25 {
            let n = m.add_node(0.5 * i as f64, y, 0.0).unwrap();
            m.add_member(prev, n, section(), [0.0, 0.0, 1.0]).unwrap();
            prev = n;
        }
        m.add_nodal_load(prev, 0.0, -1.0e3, 0.0, 0.0, 0.0, 0.0)
            .unwrap();
    }
    m
}

/// Eager-mode timing. `prepare()` is the same work as `solve()`'s factor step
/// (assembly + condensation + one factorization), so comparing the two
/// measures what the check adds to a healthy solve.
#[test]
fn detection_cost_is_bounded() {
    let m = five_hundred_member_model();
    assert_eq!(m.n_members(), 500, "the cost model must have 500 members");

    // Warm up (page faults, allocator).
    m.solve().unwrap();

    let mut checked = f64::INFINITY;
    let mut bare = f64::INFINITY;
    for _ in 0..5 {
        let t0 = Instant::now();
        m.prepare().expect("healthy model must prepare");
        checked = checked.min(t0.elapsed().as_secs_f64());

        let t1 = Instant::now();
        m.prepare_with_solver(Box::new(WithoutDetection(Box::new(
            SkylineLdltSolver::new(),
        ))))
        .expect("healthy model must prepare without detection");
        bare = bare.min(t1.elapsed().as_secs_f64());
    }

    let ratio = checked / bare;
    println!(
        "500-member healthy solve: with detection {:.3} ms, bare {:.3} ms, ratio {:.3}",
        checked * 1e3,
        bare * 1e3,
        ratio
    );
    // Generous upper bound: the pivot scan is O(n) comparisons inside a loop
    // that already exists, so the expected ratio is ~1.0 (measured: see the
    // printed line). A per-solve eigen-analysis would be far above this.
    assert!(
        ratio < 2.0,
        "singularity detection must be cheap on the healthy path: {ratio:.3}× \
         ({:.3} ms vs {:.3} ms)",
        checked * 1e3,
        bare * 1e3
    );
}
