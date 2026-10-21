//! Adapter tests: a solved 3-D frame → GB 50017 member checks.
//!
//! The numbers here are hand-computed statics (`qL²/8`, `R·a`, `PL/4`) and the
//! open-form code expressions, not values copied from a previous run.

use design_codes::units::{SteelSectionMm, MM2_TO_M2, MM4_TO_M4};
use design_codes::{check_member, DesignInput};
use structural_analysis::{FrameAnalysisResult3D, FrameSection3D};
use viewport_poc::design::{
    run_design_checks, run_design_checks_with, DesignRun, DesignScope, DesignSettings, DesignSkip,
    DesignSource, MemberDesignInput, RESISTANCE_FACTOR,
};
use viewport_poc::edit_model::{
    EditMember, EditModel, LoadCaseId, MemberId, MemberPointLoad3D, MemberUniformLoad3D, NodeId,
    SupportSpec,
};
use viewport_poc::scene::{EnvelopeDiagramData, EnvelopeDiagramSource, MemberLoadSet, ViewportScene};

/// Simply supported beam along +X: pin at `i`, roller at `j`, torsion
/// restrained at `i` (the determinate member the diagram tests use).
fn simply_supported(length: f64) -> (EditModel, MemberId) {
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(length, 0.0, 0.0).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [0.0, 1.0, 0.0]).unwrap();
    model
        .set_support(
            a,
            SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), Some(0.0), None, None]),
        )
        .unwrap();
    model.set_support(b, SupportSpec::pinned()).unwrap();
    (model, member)
}

fn solve_case(model: &EditModel, case: LoadCaseId) -> FrameAnalysisResult3D {
    model.to_frame_model_for_case(case).unwrap().solve().unwrap()
}

fn checked_one(run: &DesignRun) -> &MemberDesignInput {
    assert_eq!(
        run.checked.len(),
        1,
        "expected exactly one checked member, skipped: {:?}",
        run.skipped
    );
    &run.checked[0]
}

fn check<'a>(checked: &'a MemberDesignInput, name: &str) -> &'a design_codes::CheckResult {
    checked
        .report
        .checks
        .iter()
        .find(|check| check.name == name)
        .unwrap_or_else(|| panic!("check `{name}` present"))
}

// ── 1. The proof: end forces would report zero bending ──────────────────

/// A uniform load on a simply supported beam has **zero end moments** and its
/// largest moment at mid-span.  An adapter that read `member_end_forces`
/// would report a bending utilisation of `0`; this test fails for exactly that
/// adapter.
#[test]
fn simply_supported_beam_uses_midspan_moment() {
    let l = 10.0;
    let q = 1000.0;
    let (mut model, member) = simply_supported(l);
    // Local z load: `iy > iz` in the default table, so this bends about the
    // strong axis, which the crate reports as `my`.
    model
        .set_member_uniform_load(member, MemberUniformLoad3D::new(0.0, 0.0, -q))
        .unwrap();
    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));

    let checked = checked_one(&run);
    assert_eq!(checked.member, member);

    // The trap: both end moments are zero.
    let ends = result.member_end_forces(0).unwrap();
    let expected = q * l * l / 8.0;
    assert!(ends[4].abs() <= 1e-9 * expected, "end My = {}", ends[4]);
    assert!(ends[5].abs() <= 1e-9 * expected, "end Mz = {}", ends[5]);

    // … yet the reported moment is the mid-span value qL²/8.
    assert!(
        (checked.input.forces.my.abs() - expected).abs() <= 1e-9 * expected,
        "reported my = {} must be qL²/8 = {expected}",
        checked.input.forces.my.abs()
    );
    assert!(
        (checked.governing_x - l / 2.0).abs() <= 1e-9 * l,
        "governing x = {} must be mid-span",
        checked.governing_x
    );

    // The bending utilisation is the hand-computed qL²/8 case:
    //   M / (γ_x · W_y · f)
    let capacity = 1.05 * checked.input.section.wy * checked.input.material.f;
    let want = expected / capacity;
    let bending = check(checked, "bending_major");
    assert!(
        (bending.utilization - want).abs() <= 1e-9 * want,
        "bending utilisation {} != qL²/8/(γ_x W_y f) = {want}",
        bending.utilization
    );
    assert!(checked.report.max_utilization > 0.0);
}

// ── 2. A point load off the base grid ──────────────────────────────────

/// A point load at `x = 3 m` of a 10 m span: the governing position is the
/// load, and the moment there is the exact `R·a`.  `ξ = 0.3` is **not** on the
/// uniform sampling grid, so this only passes if the adapter samples the
/// point-load position.
#[test]
fn governing_forces_are_the_max_along_the_member() {
    let l = 10.0;
    let p = 1000.0;
    let a = 3.0;
    let (mut model, member) = simply_supported(l);
    model
        .add_member_point_load(member, MemberPointLoad3D::new(a / l, 0.0, 0.0, -p))
        .unwrap();
    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));

    let checked = checked_one(&run);
    let expected = p * a * (l - a) / l;
    assert!(
        (checked.input.forces.my.abs() - expected).abs() <= 1e-9 * expected,
        "moment at the load = {} must be R·a = {expected}",
        checked.input.forces.my.abs()
    );
    assert!(
        (checked.governing_x - a).abs() <= 1e-12 * l,
        "governing x = {} must be the load position {a}",
        checked.governing_x
    );

    // The base grid's nearest positions straddle the load and give a smaller
    // moment — proof that the exact position had to be sampled.  These are
    // read through the same diagram sampler the overlay uses.
    let scene = ViewportScene::from_edit_model(&model);
    for xi in [0.28125, 0.3125] {
        let sampled = scene
            .member_section_forces_with_loads(0, xi, &result, &loads)
            .unwrap();
        assert!(
            sampled.my.abs() < expected,
            "grid sample at xi={xi} ({}) must be below the load's moment {expected}",
            sampled.my.abs()
        );
    }
}

// ── 3. Envelope: per-position bounds, not the end forces ───────────────

/// Source A is a UDL, source B a mid-span point load.  The reported forces
/// must be the per-position worst over the envelope's bounds — here B's
/// `P·L/4`, larger than A's `qL²/8` — and the source must say so.
#[test]
fn envelope_source_is_used_when_present() {
    let l = 10.0;
    let q = 1000.0;
    let p = 0.75 * q * l;
    let (mut model, member) = simply_supported(l);
    model
        .set_member_uniform_load(member, MemberUniformLoad3D::new(0.0, 0.0, -q))
        .unwrap();
    let b = model.add_load_case("B").unwrap();
    model.set_active_case(b).unwrap();
    model
        .add_member_point_load(member, MemberPointLoad3D::new(0.5, 0.0, 0.0, -p))
        .unwrap();
    model.set_active_case(LoadCaseId(0)).unwrap();

    let sources = vec![
        EnvelopeDiagramSource {
            index: 0,
            name: "A".to_string(),
            result: solve_case(&model, LoadCaseId(0)),
            loads: MemberLoadSet::from_case(&model, LoadCaseId(0)),
        },
        EnvelopeDiagramSource {
            index: 1,
            name: "B".to_string(),
            result: solve_case(&model, b),
            loads: MemberLoadSet::from_case(&model, b),
        },
    ];
    let data = EnvelopeDiagramData {
        sources: sources.clone(),
    };
    let run = run_design_checks(
        &model,
        &sources[0].result,
        &DesignScope::envelope("ENV-1", &data),
    );

    assert_eq!(run.source, DesignSource::Envelope("ENV-1".to_string()));
    let checked = checked_one(&run);
    assert_eq!(checked.source, run.source);

    // Every source has zero end moments: an end-forces adapter reports 0.
    for source in &sources {
        let ends = source.result.member_end_forces(0).unwrap();
        assert!(ends[4].abs() <= 1e-9 * p * l, "end My {} not zero", ends[4]);
        assert!(ends[5].abs() <= 1e-9 * p * l, "end Mz {} not zero", ends[5]);
    }

    // The envelope's worst at any position: B's PL/4 at mid-span.
    let expected = (p * l / 4.0).max(q * l * l / 8.0);
    assert!(
        (checked.input.forces.my.abs() - expected).abs() <= 1e-9 * expected,
        "envelope my = {} must be the per-position worst {expected}",
        checked.input.forces.my.abs()
    );
    assert!(
        (checked.governing_x - l / 2.0).abs() <= 1e-9 * l,
        "envelope governing x = {} must be mid-span",
        checked.governing_x
    );

    // And it is strictly worse than case A on its own.
    let loads_a = MemberLoadSet::from_case(&model, LoadCaseId(0));
    let run_a = run_design_checks(
        &model,
        &sources[0].result,
        &DesignScope::case("A", &loads_a),
    );
    assert!(
        checked.report.max_utilization > checked_one(&run_a).report.max_utilization,
        "the envelope must not report case A's smaller utilisation"
    );
}

// ── 4. Every skip is named ─────────────────────────────────────────────

/// A member with no section link, one with no material link, one with a
/// concrete material and one that the solved frame does not contain: each
/// appears in `skipped` with its own reason.
#[test]
fn skipped_members_are_reported_with_reasons() {
    let section = FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap();
    let mut members = Vec::new();
    let mut nodes = Vec::new();
    for step in 0..4u32 {
        nodes.push(viewport_poc::edit_model::EditNode {
            id: NodeId(step),
            x: step as f64 * 4.0,
            y: 0.0,
            z: 0.0,
        });
        if step > 0 {
            members.push(EditMember {
                id: MemberId(step - 1),
                node_i: NodeId(step - 1),
                node_j: NodeId(step),
                ref_vec: [0.0, 1.0, 0.0],
                section,
                density: 7850.0,
                releases: [false; 6],
                section_id: None,
                material_id: None,
            });
        }
    }
    let mut model = EditModel::from_parts_single_case(
        nodes,
        members,
        vec![(NodeId(0), SupportSpec::fixed())],
        Vec::new(),
        Vec::new(),
        Vec::new(),
        4,
        3,
    );
    // Member 0 keeps no links at all → NoSection.
    let section_id = model.add_section("R", 1e-3, 2e-6, 1e-6, 3e-6).unwrap();
    model.assign_section(MemberId(1), section_id).unwrap(); // no material → NoMaterial
    model.assign_section(MemberId(2), section_id).unwrap();
    let concrete = model.add_material("C30", 30e9, 12.5e9, 2400.0).unwrap();
    model.assign_material(MemberId(2), concrete).unwrap(); // non-steel

    let result = solve_case(&model, LoadCaseId(0));
    // A member added after the solve is not part of the solved frame.
    let extra_node = model.add_node(16.0, 0.0, 0.0).unwrap();
    let extra = model.add_member(NodeId(3), extra_node).unwrap();

    let loads = MemberLoadSet::from_case(&model, LoadCaseId(0));
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));

    let reason = |member: MemberId| {
        run.skipped
            .iter()
            .find(|(id, _)| *id == member)
            .map(|(_, skip)| *skip)
            .unwrap_or_else(|| panic!("M{} is missing from `skipped`", member.0))
    };
    assert_eq!(reason(MemberId(0)), DesignSkip::NoSection);
    assert_eq!(reason(MemberId(1)), DesignSkip::NoMaterial);
    assert_eq!(reason(MemberId(2)), DesignSkip::NonSteelMaterial);
    assert_eq!(reason(extra), DesignSkip::NotAFrameMember);
    assert!(
        run.checked.is_empty(),
        "no member here can be checked, checked: {}",
        run.checked.len()
    );

    // The reasons are distinct and non-empty, so the panel never shows a bare
    // "skipped".
    let mut reasons: Vec<&str> = run
        .skipped
        .iter()
        .map(|(_, skip)| skip.reason())
        .collect();
    reasons.sort_unstable();
    reasons.dedup();
    assert_eq!(reasons.len(), 4, "each skip needs its own reason");
}

// ── 5. One conversion path ─────────────────────────────────────────────

/// A 200 × 400 mm rectangle, written as its SI equivalents in the section
/// table, must produce exactly the section the crate's mm converter produces
/// from the same millimetres — and therefore the same utilisation.  A second,
/// hand-rolled conversion would not stay within `1e-12`.
#[test]
fn section_units_are_converted_once() {
    // b = 200 mm, h = 400 mm.
    let (b, h) = (200.0_f64, 400.0_f64);
    let area_mm2 = b * h;
    let iy_mm4 = b * h * h * h / 12.0;
    let iz_mm4 = h * b * b * b / 12.0;
    let wy_mm3 = iy_mm4 / (h / 2.0);
    let wz_mm3 = iz_mm4 / (b / 2.0);
    // The derivation takes `h_w = max(d_y, d_z)` and `t_w = A / h_w`.
    let hw_mm = h;
    let tw_mm = area_mm2 / hw_mm;

    let expected =
        SteelSectionMm::new(area_mm2, area_mm2, wy_mm3, wz_mm3, iy_mm4, iz_mm4, tw_mm, hw_mm)
            .to_si();

    let (mut model, member) = simply_supported(4.0);
    let section = model
        .add_section(
            "R200x400",
            area_mm2 * MM2_TO_M2,
            iy_mm4 * MM4_TO_M4,
            iz_mm4 * MM4_TO_M4,
            1e-4,
        )
        .unwrap();
    model.assign_section(member, section).unwrap();
    model
        .set_member_uniform_load(member, MemberUniformLoad3D::new(0.0, 0.0, -1.0e4))
        .unwrap();

    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));
    let checked = checked_one(&run);

    let got = checked.input.section;
    for (value, want, what) in [
        (got.area, expected.area, "area"),
        (got.wy, expected.wy, "wy"),
        (got.wz, expected.wz, "wz"),
        (got.iy, expected.iy, "iy"),
        (got.iz, expected.iz, "iz"),
        (got.tw, expected.tw, "tw"),
        (got.hw, expected.hw, "hw"),
    ] {
        let error = (value - want).abs() / want.abs().max(1.0);
        assert!(
            error <= 1e-12,
            "{what}: adapter {value:.17e} != crate converter {want:.17e} (rel {error:.2e})"
        );
    }

    // The same forces through the hand-built SI section give the same
    // utilisation.
    let expected_input = DesignInput {
        section: expected,
        ..checked.input
    };
    let expected_report = check_member(&expected_input).unwrap();
    let got_util = checked.report.max_utilization;
    let want_util = expected_report.max_utilization;
    assert!(
        (got_util - want_util).abs() <= 1e-12 * want_util.max(1.0),
        "utilisation {got_util:.17e} != equivalent SI input {want_util:.17e}"
    );
}

// ── Material rules ─────────────────────────────────────────────────────

/// The design strength is derived, never read from a table that has no `f`:
/// `f = fy / γ_R` with the documented factor, and a catalogue name supplies
/// `fy`.
#[test]
fn design_strength_is_derived_with_the_documented_factor() {
    let (mut model, member) = simply_supported(4.0);
    model
        .set_member_uniform_load(member, MemberUniformLoad3D::new(0.0, 0.0, -1.0e4))
        .unwrap();
    // Rename the table material to a catalogue steel so the catalogue `fy` is
    // used instead of the settings fallback.
    let material = model.materials()[0].id;
    model.rename_material(material, "Q345").unwrap();

    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));
    let checked = checked_one(&run);

    assert_eq!(checked.material_name, "Q345");
    assert_eq!(checked.input.material.fy, 345e6, "fy comes from the catalogue");
    assert!(
        (checked.input.material.f - 345e6 / RESISTANCE_FACTOR).abs() <= 1e-9,
        "f = fy / γ_R"
    );
    assert!(checked.input.material.f < checked.input.material.fy);

    // An unrecognised name falls back to the project's yield setting, still
    // with the derived `f` — never a silent zero.
    let settings = DesignSettings {
        fy: 250e6,
        ..DesignSettings::default()
    };
    let (mut plain, plain_member) = simply_supported(4.0);
    plain
        .set_member_uniform_load(plain_member, MemberUniformLoad3D::new(0.0, 0.0, -1.0e4))
        .unwrap();
    let plain_result = solve_case(&plain, LoadCaseId(0));
    let plain_loads = MemberLoadSet::from_case(&plain, LoadCaseId(0));
    let run = run_design_checks_with(
        &plain,
        &plain_result,
        &DesignScope::case("DL", &plain_loads),
        &settings,
    );
    let checked = checked_one(&run);
    assert_eq!(checked.material_name, "Steel");
    assert_eq!(checked.input.material.fy, 250e6);
    assert!(
        (checked.input.material.f - 250e6 / RESISTANCE_FACTOR).abs() <= 1e-9,
        "f = fy / γ_R for the fallback yield too"
    );
}
