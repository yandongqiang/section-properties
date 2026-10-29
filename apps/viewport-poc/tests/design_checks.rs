//! Adapter tests: a solved 3-D frame → GB 50017 member checks.
//!
//! The numbers here are hand-computed statics (`qL²/8`, `R·a`, `PL/4`) and the
//! open-form code expressions, not values copied from a previous run.
//!
//! # Sections
//!
//! The adapter takes a member's section from its **definition**, which it reads
//! back from the section table entry's name (the entry stores a name and baked
//! `A`/`Iy`/`Iz` only — no dimensions).  Every fixture therefore names its
//! section by a designation the app can build, and the properties come from
//! `section-properties`; a name it cannot resolve, or a family with no GB web
//! area, is *skipped* rather than checked with a guessed shear area.

use design_codes::gb50017::SHEAR_STRENGTH_RATIO;
use design_codes::units::{MM_TO_M, MM2_TO_M2, MM3_TO_M3, MM4_TO_M4, SteelSectionMm};
use design_codes::{DesignInput, check_member};
use section_properties::SectionProperties;
use structural_analysis::{FrameAnalysisResult3D, FrameSection3D};
use structural_model::SectionId;
use viewport_poc::design::{
    DesignRun, DesignScope, DesignSettings, DesignSkip, DesignSource, MemberDesignInput,
    RESISTANCE_FACTOR, run_design_checks, run_design_checks_with,
};
use viewport_poc::edit_model::{
    EditMember, EditModel, LoadCaseId, MemberId, MemberPointLoad3D, MemberUniformLoad3D,
    NodalLoadSpec, NodeId, SupportSpec,
};
use viewport_poc::scene::{
    EnvelopeDiagramData, EnvelopeDiagramSource, MemberLoadSet, ViewportScene,
};
use viewport_poc::section_def::{SectionDef, SectionKind};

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
    // A section the adapter can resolve: its name is the definition.
    assign_definition(&mut model, member, "RECT 100×200");
    (model, member)
}

/// Give `member` a section table entry built from a named definition.
///
/// The entry's `A`/`Iy`/`Iz` are the definition's own crate-computed values,
/// which is exactly what the Section module writes into the table.
fn assign_definition(model: &mut EditModel, member: MemberId, designation: &str) -> SectionId {
    let definition = SectionDef::from_designation(designation)
        .unwrap_or_else(|| panic!("{designation:?} must be a designation"));
    let (area, iy, iz, j) = definition_properties(&definition);
    let id = model
        .add_section(designation, area, iy, iz, j)
        .expect("valid section properties");
    model.assign_section(member, id).expect("member exists");
    id
}

/// `(A, Iy, Iz, J)` of a definition: `A`, `Iy` and `Iz` from the crate, `J`
/// from the app's own torsion path (unused by these checks, so a plain
/// positive value is used where the FEM would be slow).
fn definition_properties(definition: &SectionDef) -> (f64, f64, f64, f64) {
    let (_, geo) = definition
        .compute_geometry()
        .unwrap_or_else(|error| panic!("{definition:?}: {error}"));
    (geo.area, geo.iy, geo.iz, 1.0e-5)
}

fn solve_case(model: &EditModel, case: LoadCaseId) -> FrameAnalysisResult3D {
    model
        .to_frame_model_for_case(case)
        .unwrap()
        .solve()
        .unwrap()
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
        (checked.input.as_steel().forces.my.abs() - expected).abs() <= 1e-9 * expected,
        "reported my = {} must be qL²/8 = {expected}",
        checked.input.as_steel().forces.my.abs()
    );
    assert!(
        (checked.governing_x - l / 2.0).abs() <= 1e-9 * l,
        "governing x = {} must be mid-span",
        checked.governing_x
    );

    // The bending utilisation is the hand-computed qL²/8 case:
    //   M / (γ_x · W_y · f)
    let capacity = 1.05 * checked.input.as_steel().section.wy * checked.input.as_steel().material.f;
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
        (checked.input.as_steel().forces.my.abs() - expected).abs() <= 1e-9 * expected,
        "moment at the load = {} must be R·a = {expected}",
        checked.input.as_steel().forces.my.abs()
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
        (checked.input.as_steel().forces.my.abs() - expected).abs() <= 1e-9 * expected,
        "envelope my = {} must be the per-position worst {expected}",
        checked.input.as_steel().forces.my.abs()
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
    for step in 0..5u32 {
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
                releases: [false; 12],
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
        5,
        4,
    );
    // Member 0 keeps no links at all → NoSection.
    // The name is the section's only record of its shape, so a table entry the
    // adapter is meant to check must be named by a designation it can build.
    let rect = SectionDef::from_designation("RECT 100×200").unwrap();
    let (rect_a, rect_iy, rect_iz, _) = definition_properties(&rect);
    let section_id = model
        .add_section("RECT 100×200", rect_a, rect_iy, rect_iz, 3e-6)
        .unwrap();
    model.assign_section(MemberId(1), section_id).unwrap(); // no material → NoMaterial
    model.assign_section(MemberId(2), section_id).unwrap();
    let aluminium = model.add_material("Aluminium", 70e9, 26e9, 2700.0).unwrap();
    model.assign_material(MemberId(2), aluminium).unwrap(); // non-steel
    // A name that is not a designation → NoSectionDefinition, even though the
    // table's A/Iy/Iz are perfectly usable scalars.
    let opaque = model
        .add_section("R200x400", 1e-3, 2e-6, 1e-6, 3e-6)
        .unwrap();
    model.assign_section(MemberId(3), opaque).unwrap();

    let result = solve_case(&model, LoadCaseId(0));
    // A member added after the solve is not part of the solved frame.
    let extra_node = model.add_node(20.0, 0.0, 0.0).unwrap();
    let extra = model.add_member(NodeId(0), extra_node).unwrap();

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
    assert_eq!(reason(MemberId(3)), DesignSkip::NoSectionDefinition);
    assert_eq!(reason(extra), DesignSkip::NotAFrameMember);
    assert!(
        run.checked.is_empty(),
        "no member here can be checked, checked: {}",
        run.checked.len()
    );

    // The reasons are distinct and non-empty, so the panel never shows a bare
    // "skipped".
    let mut reasons: Vec<&str> = run.skipped.iter().map(|(_, skip)| skip.reason()).collect();
    reasons.sort_unstable();
    reasons.dedup();
    assert_eq!(reasons.len(), 5, "each skip needs its own reason");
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
    // Static moments, closed form for a solid rectangle: S = b·h²/8 and
    // S = h·b²/8 (the first moment of the half above/beside the NA).
    let sy_mm3 = b * h * h / 8.0;
    let sz_mm3 = h * b * b / 8.0;
    // A rectangle's web is the whole section: h_w = h, t_w = A / h_w.
    let hw_mm = h;
    let tw_mm = area_mm2 / hw_mm;

    let expected = SteelSectionMm::new(
        area_mm2, area_mm2, wy_mm3, wz_mm3, iy_mm4, iz_mm4, sy_mm3, sz_mm3, tw_mm, hw_mm, 0.0, 0.0,
        0.0, 0.0,
    )
    .to_si();

    let (mut model, member) = simply_supported(4.0);
    // Named by its designation, so the adapter recovers the definition from it.
    // A rectangle takes `member_section`'s exact pair, so the numbers are the
    // ones computed below — unchanged by the definition path.
    let section = model
        .add_section(
            "RECT 200×400",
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

    let got = checked.input.as_steel().section;
    for (value, want, what) in [
        (got.area, expected.area, "area"),
        (got.wy, expected.wy, "wy"),
        (got.wz, expected.wz, "wz"),
        (got.iy, expected.iy, "iy"),
        (got.iz, expected.iz, "iz"),
        (got.sy, expected.sy, "sy"),
        (got.sz, expected.sz, "sz"),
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
        ..*checked.input.as_steel()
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
    assert_eq!(
        checked.input.as_steel().material.fy,
        345e6,
        "fy comes from the catalogue"
    );
    assert!(
        (checked.input.as_steel().material.f - 345e6 / RESISTANCE_FACTOR).abs() <= 1e-9,
        "f = fy / γ_R"
    );
    assert!(checked.input.as_steel().material.f < checked.input.as_steel().material.fy);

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
    assert_eq!(checked.input.as_steel().material.fy, 250e6);
    assert!(
        (checked.input.as_steel().material.f - 250e6 / RESISTANCE_FACTOR).abs() <= 1e-9,
        "f = fy / γ_R for the fallback yield too"
    );
}

// ── 7. Section properties come from the definition ─────────────────────

/// A simply supported beam of the given section, loaded so it bends about its
/// strong axis and is also sheared.
fn beam_with(designation: &str, q: f64) -> (EditModel, MemberId) {
    let (mut model, member) = simply_supported(4.0);
    assign_definition(&mut model, member, designation);
    model
        .set_member_uniform_load(member, MemberUniformLoad3D::new(0.0, 0.0, -q))
        .unwrap();
    (model, member)
}

/// Run the adapter over a model whose only member carries `designation`.
fn run_for(designation: &str, q: f64) -> (DesignRun, MemberId) {
    let (model, member) = beam_with(designation, q);
    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    (
        run_design_checks(&model, &result, &DesignScope::case("DL", &loads)),
        member,
    )
}

/// `W_y` and `A_w` the adapter produced for `designation`, plus its run.
fn resolved(designation: &str) -> (f64, f64, DesignRun) {
    let (run, _) = run_for(designation, 1.0e4);
    let checked = checked_one(&run);
    (
        checked.input.as_steel().section.wy,
        checked.input.as_steel().section.web_area(),
        run,
    )
}

/// The `W_y` and `A_w` of the **equivalent-rectangle** derivation this adapter
/// replaced, for the same table entry.
///
/// It is reproduced here from the published formulas — `d_y = √(12·I_y/A)`,
/// `W_y = 2·I_y/d_y`, `h_w = max(d_y, d_z)`, `t_w = A/h_w`, `A_w = h_w·t_w` —
/// in the order the old code used, so the comparison is against the old rule
/// and not against another reimplementation.  The inputs are the table entry's
/// **SI** scalars, which is what the old derivation was called with.
///
/// `S_y`/`S_z` did not exist then; the removed derivation had no static moment.
/// They are supplied here as the **exact rectangle** values `S = A·d/8`
/// (= `b·h²/8`, since `d` *is* the rectangle's depth), so this helper describes
/// "the same section as the old adapter read it, with clause 6.1.3's `S`
/// supplied" — which is what isolates the effect of the peak form.
fn equivalent_rectangle(area: f64, iy: f64, iz: f64) -> design_codes::SteelSection {
    let d_y = (12.0 * iy / area).sqrt();
    let d_z = (12.0 * iz / area).sqrt();
    let wy = 2.0 * iy / d_y;
    let wz = 2.0 * iz / d_z;
    let h_w = d_y.max(d_z);
    let t_w = area / h_w;
    SteelSectionMm::new(
        area / MM2_TO_M2,
        area / MM2_TO_M2,
        wy / MM3_TO_M3,
        wz / MM3_TO_M3,
        iy / MM4_TO_M4,
        iz / MM4_TO_M4,
        // S_y = b·h²/8 with b = A/h and h = d  ⇒  S = A·d/8.
        area * d_y / 8.0 / MM3_TO_M3,
        area * d_z / 8.0 / MM3_TO_M3,
        t_w / MM_TO_M,
        h_w / MM_TO_M,
        // No flanges for a solid rectangle; torsion constants not provided.
        0.0,
        0.0,
        0.0,
        0.0,
    )
    .to_si()
}

/// An I-section's `W_y` is the **crate's own value for that shape**, not a
/// rectangle fitted to `A`/`I_y`/`I_z`.
///
/// The old derivation is wrong here in the direction that matters: fitting a
/// solid rectangle to a thin-walled profile's second moments *under*-states the
/// modulus.  So this test pins the fix in both directions — the adapter must
/// agree with `section-properties` to `1e-12`, and must differ measurably from
/// the equivalent rectangle, in the conservative direction.
#[test]
fn i_section_uses_computed_modulus_not_an_equivalent_rectangle() {
    // IPE300: h = 300, b = 150, t_w = 7.1, t_f = 10.7, r = 15 mm.
    let (computed_wy, computed_aw, run) = resolved("IPE300");

    // The crate's value, computed independently of the adapter.
    let definition = SectionDef::from_designation("IPE300").expect("IPE300");
    let props = SectionProperties::try_from_section(&definition.build_section().unwrap())
        .expect("IPE300 is a valid section");
    let crate_wy = props.section_modulus_x();

    assert!(
        (computed_wy - crate_wy).abs() <= 1e-12 * crate_wy.abs().max(1.0),
        "adapter W_y {computed_wy:.17e} != section-properties W_y {crate_wy:.17e}"
    );

    // And what the replaced derivation would have said for the same entry.
    let entry = definition_properties(&definition);
    let rectangle = equivalent_rectangle(entry.0, entry.1, entry.2);
    assert!(
        (rectangle.wy - crate_wy).abs() > 0.05 * crate_wy,
        "the test is only meaningful if the two derivations differ: \
         rectangle {:.6e} vs computed {:.6e}",
        rectangle.wy,
        crate_wy
    );
    // The rectangle is the smaller one: fitting a solid rectangle to a
    // thin-walled profile under-states W (the old conservative bias).
    assert!(
        rectangle.wy < crate_wy,
        "rectangle W_y {:.6e} should be below the computed {:.6e}",
        rectangle.wy,
        crate_wy
    );

    // The shear area is the web, not the whole section: A_w = (h − 2t_f)·t_w.
    let (area, _, _, _) = definition_properties(&definition);
    let h_w = definition.params.height - 2.0 * definition.params.thickness;
    assert!(
        (computed_aw - h_w * definition.params.web_thickness * 1e-6).abs() <= 1e-15 * h_w.max(1.0),
        "A_w must be h_w·t_w for the web, not A"
    );
    assert!(
        computed_aw < area,
        "A_w must be smaller than A for a thin-walled section"
    );

    // The utilisation follows the computed modulus.  The bending capacity is
    // γ_x·W_y·f, so it must be built from the computed W_y and must *not*
    // match the rectangle's.
    let checked = checked_one(&run);
    let gamma_x = checked.input.as_steel().gamma_x;
    let rect_capacity = gamma_x * rectangle.wy * checked.input.as_steel().material.f;
    let got_capacity = check(checked, "bending_major").capacity;
    assert!(
        (got_capacity - rect_capacity).abs() > 1e-6 * rect_capacity,
        "bending capacity {got_capacity:.6e} still matches the rectangle's {rect_capacity:.6e}"
    );
    let computed_capacity = gamma_x * computed_wy * checked.input.as_steel().material.f;
    assert!(
        (got_capacity - computed_capacity).abs() <= 1e-9 * computed_capacity,
        "bending capacity must be γ_x·W_y·f with the computed W_y"
    );
}

/// A solid rectangle's **geometry** is unchanged; its **shear number** moves to
/// clause 6.1.3's peak form, and that is the whole point of this test.
///
/// Two separate things are asserted:
///
/// 1. the geometry path is still **exact** for a rectangle — `A`, `I_y`, `I_z`,
///    `W_y`, `W_z`, `h_w` and `t_w` agree with the closed-form rectangle
///    expressions.  (This was previously a *bit-identity* assertion against a
///    dedicated equivalent-rectangle derivation; the adapter no longer has one
///    — every family, the rectangle included, is now built from the section
///    definition's own geometry — so the check is now a `1e-12` agreement.)
/// 2. the shear utilisation is **exactly 1.5×** the average-web one it
///    replaced, which is the documented consequence of using `τ = V·S/(I·t_w)`
///    instead of `V/(A_w·f_v)` on a solid rectangle (see
///    `rectangle_uses_the_three_halves_factor` in the crate).  Every other
///    check is bit-identical to the previous report.
#[test]
fn rectangular_section_geometry_is_exact_and_shear_moves_to_the_peak_form() {
    for designation in ["RECT 100×200", "RECT 200×400"] {
        let (run, _) = run_for(designation, 1.0e4);
        let checked = checked_one(&run);

        // The same rectangle expressed in closed form, through the crate's own
        // mm → SI converter.
        let definition = SectionDef::from_designation(designation).unwrap();
        let (area, iy, iz, _) = definition_properties(&definition);
        let rectangle = equivalent_rectangle(area, iy, iz);

        let got = checked.input.as_steel().section;
        for (value, want, what) in [
            (got.area, rectangle.area, "area"),
            (got.wy, rectangle.wy, "wy"),
            (got.wz, rectangle.wz, "wz"),
            (got.iy, rectangle.iy, "iy"),
            (got.iz, rectangle.iz, "iz"),
            (got.sy, rectangle.sy, "sy"),
            (got.sz, rectangle.sz, "sz"),
            (got.tw, rectangle.tw, "tw"),
            (got.hw, rectangle.hw, "hw"),
        ] {
            assert!(
                (value - want).abs() <= 1e-12 * want.abs().max(1.0),
                "{designation} {what}: {value:.17e} != the closed-form rectangle's {want:.17e}"
            );
        }

        // The removed average-web report for the very same section, forces and
        // material — the only difference between the two reports is the shear
        // expression, so everything else must match bit-for-bit.
        let previous = check_member(&DesignInput {
            section: rectangle,
            ..*checked.input.as_steel()
        })
        .unwrap();
        let previous_shear = check_named_in(&previous, "shear");
        let now_shear = check_named_in(&checked.report, "shear");

        // τ = 1.5·V/A now; the old form reported the average V/A.
        let v = checked
            .input
            .as_steel()
            .forces
            .vy
            .hypot(checked.input.as_steel().forces.vz);
        let fv = SHEAR_STRENGTH_RATIO * checked.input.as_steel().material.f;
        let average_util = v / (got.web_area() * fv);
        assert_rel(
            now_shear.utilization,
            1.5 * average_util,
            1.0e-12,
            &format!("{designation}: peak shear must be 1.5x the average-web form"),
        );
        // … which is exactly a 50 % increase on the number this adapter used to
        // report for a solid rectangle, in the unsafe direction the old form
        // was in.
        assert!(
            now_shear.utilization > previous_shear.utilization,
            "{designation}: the peak form must demand more than the average form"
        );

        // Every other check is untouched (within floating-point tolerance —
        // the section properties may differ by a few ULP between the adapter's
        // computed path and the closed-form rectangle).
        for (a, b) in previous
            .checks
            .iter()
            .zip(&checked.report.checks)
            .filter(|(a, _)| a.name != "shear")
        {
            assert_rel(
                a.utilization,
                b.utilization,
                1.0e-12,
                &format!("{designation} {} must be unchanged", a.name),
            );
        }
    }
}

/// Relative comparison with an absolute floor, so a zero expectation cannot
/// divide by zero.
fn assert_rel(got: f64, want: f64, tolerance: f64, what: &str) {
    let scale = want.abs().max(1.0);
    let error = (got - want).abs() / scale;
    assert!(
        error <= tolerance,
        "{what}: got {got:.17e}, want {want:.17e}, relative error {error:.3e}"
    );
}

fn check_named_in<'a>(
    report: &'a design_codes::MemberDesignReport,
    name: &str,
) -> &'a design_codes::CheckResult {
    report
        .checks
        .iter()
        .find(|c| c.name == name)
        .unwrap_or_else(|| panic!("check `{name}` present"))
}

/// One row of the web-geometry table: the depths in metres, the family the
/// adapter must report, and a one-line statement of the rule.
struct WebCase {
    /// Web depth `h_w` \[m\].
    hw: f64,
    /// Web thickness `t_w` \[m\].
    tw: f64,
    /// The shape family the adapter must report.
    kind: SectionKind,
    /// One-line statement of the family's rule.
    rule: &'static str,
}

/// The web **geometry** `(h_w, t_w)` follows the shape family, and `t_w` — not
/// `A_w` — is what the clause 6.1.3 check divides by.
#[test]
fn web_geometry_depends_on_the_shape_family() {
    // Each case: the designation, the documented `(h_w, t_w)` in metres, the
    // family the adapter must report, and a one-line statement of the rule.
    let cases: [(&str, Option<WebCase>); 4] = [
        // I/H: one web, h_w = h − 2·t_f clear depth, t_w = the web.
        (
            "IPE300",
            Some(WebCase {
                hw: (300.0 - 2.0 * 10.7) * 1e-3,
                tw: 7.1 * 1e-3,
                kind: SectionKind::IBeam,
                rule: "I/H: one web, t_w = web thickness, h_w = h − 2t_f",
            }),
        ),
        // Box: two webs, h_w = h − 2t clear depth, t_w = 2t.
        (
            "SHS 100×100×5.0",
            Some(WebCase {
                hw: (100.0 - 2.0 * 5.0) * 1e-3,
                tw: 2.0 * 5.0 * 1e-3,
                kind: SectionKind::Box,
                rule: "box: two webs, t_w = 2t, h_w = h − 2t",
            }),
        ),
        // Solid rectangle: the whole section is the web, t_w = b, h_w = h.
        (
            "RECT 100×200",
            Some(WebCase {
                hw: 200.0 * 1e-3,
                tw: 100.0 * 1e-3,
                kind: SectionKind::Rectangle,
                rule: "solid rectangle: t_w = b, h_w = h, A_w = A",
            }),
        ),
        // Circle: GB 50017 defines no web → skipped, never A_w = A / t_w = b.
        ("CIRC Ø100", None),
    ];

    for (designation, expected) in cases {
        let (run, _) = run_for(designation, 1.0e4);
        match expected {
            None => {
                // Skipped, with the family named in the reason.
                assert!(
                    run.checked.is_empty(),
                    "{designation} has no web and must not be checked"
                );
                assert_eq!(run.skipped.len(), 1, "{designation}");
                let (member, skip) = run.skipped[0];
                assert_eq!(skip, DesignSkip::NoWebArea, "{designation}");
                assert!(
                    skip.reason().contains("web area"),
                    "{designation}: the reason must name the missing web area, got {:?}",
                    skip.reason()
                );
                let _ = member;
            }
            Some(expected) => {
                let checked = checked_one(&run);
                let section = &checked.input.as_steel().section;
                assert!(
                    (section.hw - expected.hw).abs() <= 1.0e-12 * expected.hw.abs().max(1.0),
                    "{designation} ({}): h_w {:.17e} != {:.17e}",
                    expected.rule,
                    section.hw,
                    expected.hw
                );
                assert!(
                    (section.tw - expected.tw).abs() <= 1.0e-12 * expected.tw.abs().max(1.0),
                    "{designation} ({}): t_w {:.17e} != {:.17e}",
                    expected.rule,
                    section.tw,
                    expected.tw
                );

                // The shear demand is the *peak stress* built from t_w, so the
                // capacity is `f_v` and the demand follows `t_w` (and `S`, `I`).
                let shear = check(checked, "shear");
                let fv = SHEAR_STRENGTH_RATIO * checked.input.as_steel().material.f;
                assert!(
                    (shear.capacity - fv).abs() <= 1.0e-9 * fv.abs(),
                    "{designation}: the peak check's capacity is f_v, not A_w·f_v"
                );
                let v = checked
                    .input
                    .as_steel()
                    .forces
                    .vy
                    .hypot(checked.input.as_steel().forces.vz);
                let tau = v * section.sy / (section.iy * section.tw);
                assert!(
                    (shear.demand - tau).abs() <= 1.0e-9 * tau.abs().max(1.0),
                    "{designation}: τ must be V·S/(I·t_w), got {:.17e} vs {tau:.17e}",
                    shear.demand
                );
                // The family is reported, so the panel can name the rule.
                assert_eq!(checked.section_kind, expected.kind, "{designation}");
            }
        }
    }
}

/// The clause 6.1.3 peak form against the average-web form it replaced, for a
/// squared I-section with a hand-computable closed form, a real rolled profile,
/// a box and a solid rectangle.
///
/// The two are related exactly — both utilisations are `V·X/(A_w·f_v)` with a
/// different `X` — and the ratio reduces to a **property of the shape**:
///
/// ```text
/// u_peak / u_average = S·h_w / I          (A_w = h_w·t_w)
/// ```
///
/// Measured values, and the band they live in:
///
/// | section | ratio |
/// |---|---|
/// | `I 300×150×7×10` (closed form, no fillet) | **1.0554** |
/// | `IPE300` (real rolled, r = 15 mm root fillets) | **1.0475** |
/// | `SHS 100×100×5` (closed form) | **1.0638** |
/// | `RECT 100×200` (closed form) | **1.5** |
///
/// So the peak form is **never less demanding** than the average-web form it
/// replaced, but for an I-section with real flanges the margin is only ~5 %,
/// not the 10–20 % one might expect: `A_w = h_w·t_w` charges the whole of `V`
/// to the web, and the flanges already carry roughly a fifth of the shear, so
/// the two forms nearly agree.  The margin is large only where the old form
/// was clearly the wrong one — a **solid** rectangle, at 1.5×, the classic
/// `τ = 1.5·V/A`.
#[test]
fn peak_shear_is_more_demanding_than_the_average_form() {
    // `peak / average` for whatever the adapter resolved, and the identity that
    // makes it checkable.
    let ratio_of = |designation: &str| -> (f64, f64) {
        let (run, _) = run_for(designation, 1.0e4);
        let checked = checked_one(&run);
        let section = &checked.input.as_steel().section;
        let shear = check(checked, "shear");
        let fv = SHEAR_STRENGTH_RATIO * checked.input.as_steel().material.f;
        let v = checked
            .input
            .as_steel()
            .forces
            .vy
            .hypot(checked.input.as_steel().forces.vz);
        let average = v / (section.web_area() * fv);
        assert_rel(
            shear.utilization / average,
            section.sy * section.hw / section.iy,
            1.0e-12,
            "u_peak / u_average = S·h_w/I",
        );
        assert!(
            shear.utilization >= average,
            "{designation}: the peak form must be at least as demanding as the average-web form"
        );
        (shear.utilization, average)
    };

    // ── A squared I-section, with S and I in closed form ─────────────────
    // h = 300, b = 150, t_w = 7, t_f = 10 (mm), no root fillet:
    //   S_y = b·t_f·(h/2 − t_f/2) + t_w·(h/2 − t_f)²/2 = 286 100 mm³
    //   I_y = 2(b·t_f³/12 + b·t_f·(h/2 − t_f/2)²) + t_w·(h − 2t_f)³/12
    //       = 227 716 000 / 3 mm⁴
    let s_mm = 286_100.0_f64;
    let i_mm = 227_716_000.0 / 3.0;
    let (run, _) = run_for("I 300×150×7.0×10.0", 1.0e4);
    let section = &checked_one(&run).input.as_steel().section;
    assert_rel(section.sy, s_mm * 1e-9, 1.0e-9, "S_y, closed form");
    assert_rel(section.iy, i_mm * 1e-12, 1.0e-9, "I_y, closed form");
    ratio_of("I 300×150×7.0×10.0");
    assert_rel(
        section.sy * section.hw / section.iy,
        s_mm * 280.0 / i_mm,
        1.0e-9,
        "I-section ratio, closed form",
    );

    // ── A real rolled profile: same band, value from the integrated fillets ─
    let (run, _) = run_for("IPE300", 1.0e4);
    let section = &checked_one(&run).input.as_steel().section;
    let ipe_ratio = section.sy * section.hw / section.iy;
    assert!(
        (1.0..=1.1).contains(&ipe_ratio),
        "IPE300 peak/average ratio {ipe_ratio} is outside the documented 1.0–1.1 band"
    );
    ratio_of("IPE300");

    // ── A box, from its closed form ───────────────────────────────────────
    let (run, _) = run_for("SHS 100×100×5.0", 1.0e4);
    let section = &checked_one(&run).input.as_steel().section;
    let sz = 0.100_f64;
    let st = 0.005_f64;
    // S_y = h·(b/2)²/2 − (h − 2t)·((b − 2t)/2)²/2  (the hole is subtracted);
    // I_y = (b·h³ − (b − 2t)·(h − 2t)³)/12.
    let want_s =
        sz * (sz / 2.0).powi(2) / 2.0 - (sz - 2.0 * st) * ((sz - 2.0 * st) / 2.0).powi(2) / 2.0;
    let want_i = (sz * sz.powi(3) - (sz - 2.0 * st) * (sz - 2.0 * st).powi(3)) / 12.0;
    assert_rel(section.sy, want_s, 1.0e-9, "box S_y, closed form");
    assert_rel(section.iy, want_i, 1.0e-9, "box I_y, closed form");
    assert_rel(
        section.sy * section.hw / section.iy,
        want_s * (sz - 2.0 * st) / want_i,
        1.0e-9,
        "box ratio, closed form",
    );
    ratio_of("SHS 100×100×5.0");

    // ── A solid rectangle: the peak form is 1.5× the average form ─────────
    let (peak, average) = ratio_of("RECT 100×200");
    let (run, _) = run_for("RECT 100×200", 1.0e4);
    let checked = checked_one(&run);
    let section = &checked.input.as_steel().section;
    assert_rel(
        section.sy * section.hw / section.iy,
        1.5,
        1.0e-12,
        "rectangle",
    );
    assert_rel(peak / average, 1.5, 1.0e-12, "rectangle ratio");
    // τ = 1.5·V/A exactly.
    let v = checked
        .input
        .as_steel()
        .forces
        .vy
        .hypot(checked.input.as_steel().forces.vz);
    assert_rel(
        check(checked, "shear").demand,
        1.5 * v / section.area,
        1.0e-12,
        "rectangle τ = 1.5 V/A",
    );
}

/// A section with **no web** must be skipped with a specific reason — never
/// checked with `A_w = A`, never given an invented `t_w`, and never dropped
/// silently from the report.
#[test]
fn section_without_a_web_skips_the_shear_check() {
    for designation in ["CIRC Ø100", "CHS Ø100×5.0", "TRI 100×100"] {
        let (run, member) = run_for(designation, 1.0e4);

        // Skipped, listed, with a reason.
        assert_eq!(run.skipped.len(), 1, "{designation}");
        let (id, skip) = run.skipped[0];
        assert_eq!(id, member, "{designation}");
        assert_eq!(skip, DesignSkip::NoWebArea, "{designation}");

        let reason = skip.reason();
        // Specific: it names the missing web area, the quantity the peak form
        // divides by, and the refusal to substitute `A_w = A`.
        assert!(reason.contains("web area"), "{designation}: {reason:?}");
        assert!(reason.contains("t_w"), "{designation}: {reason:?}");
        assert!(reason.contains("6.1.3"), "{designation}: {reason:?}");
        assert!(reason.contains("A_w = A"), "{designation}: {reason:?}");

        // Never checked: there is no report, so no number can have been derived
        // from a guessed web.
        assert!(
            run.checked.is_empty(),
            "{designation} must not be checked, checked: {}",
            run.checked.len()
        );

        // And a family that *does* have a web is checked, with a real t_w — the
        // substitution `t_w = A` (⇒ `A_w = A`) is exactly what is being refused.
        let (run, _) = run_for("IPE300", 1.0e4);
        let section = &checked_one(&run).input.as_steel().section;
        assert!(
            section.web_area() < section.area,
            "an I-section's web area must be below its gross area"
        );
        assert!(
            section.tw < section.hw,
            "and t_w must be a thickness, not an area: {} vs {}",
            section.tw,
            section.hw
        );
    }
}

/// `A_w = A` would be a guess, and a wrong one: a family that cannot supply
/// the web geometry must appear in `skipped` with a specific reason instead.
#[test]
fn unavailable_geometry_skips_instead_of_assuming_a_full_area() {
    for designation in ["CIRC Ø100", "CHS Ø100×5.0", "TRI 100×100"] {
        let (run, member) = run_for(designation, 1.0e4);
        assert!(
            run.checked.is_empty(),
            "{designation} must be skipped, not checked"
        );
        assert_eq!(run.skipped.len(), 1, "{designation}");
        let (id, skip) = run.skipped[0];
        assert_eq!(id, member);
        assert_eq!(skip, DesignSkip::NoWebArea, "{designation}");

        // The reason is specific — it names the web area and the families that
        // do have one, rather than a bare "skipped".
        let reason = skip.reason();
        assert!(reason.contains("web area"), "{designation}: {reason:?}");
        assert!(
            reason.contains("I/H") && reason.contains("box") && reason.contains("rectangle"),
            "{designation}: the reason should list the families that do have a \
             web area, got {reason:?}"
        );

        // No report exists, so there is no number that could have been derived
        // from a guessed A_w = A.
        assert!(
            run.checked
                .iter()
                .all(|c| c.section_kind != SectionKind::Circle
                    && c.section_kind != SectionKind::Tube
                    && c.section_kind != SectionKind::Triangle),
            "{designation} must not appear as checked"
        );
    }

    // Contrast: a family that *can* supply it is checked, and its A_w really is
    // smaller than A — which is precisely what the old derivation got wrong.
    let (run, _) = run_for("IPE300", 1.0e4);
    let checked = checked_one(&run);
    let area = checked.input.as_steel().section.area;
    let aw = checked.input.as_steel().section.web_area();
    assert!(
        aw < area,
        "an I-section's web area {aw:.6e} must be below its gross area {area:.6e}"
    );
    assert!(
        aw < area * 0.5,
        "the web is a small fraction of an I-section: {aw:.6e} vs {area:.6e}"
    );
}

// ── Timber design checks ────────────────────────────────────────────────

/// A timber beam with GL24h material is checked with EN 1995-1-1, not skipped
/// as NonSteelMaterial.
#[test]
fn timber_member_is_checked_with_en1995() {
    use viewport_poc::design::DesignInputKind;

    let l = 4.0;
    let (mut model, member) = simply_supported(l);

    let timber = model
        .add_material("GL24h Timber", 11.6e9, 0.725e9, 420.0)
        .unwrap();
    model.assign_material(member, timber).unwrap();

    let q = 5.0e3;
    model
        .set_member_uniform_load(member, MemberUniformLoad3D::new(0.0, 0.0, -q))
        .unwrap();

    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));

    assert!(
        run.skipped.is_empty(),
        "timber member must not be skipped, but got: {:?}",
        run.skipped
    );
    let checked = checked_one(&run);
    assert!(
        matches!(checked.input, DesignInputKind::Timber(_)),
        "timber member must have a timber design input"
    );
    assert!(
        checked.report.max_utilization > 0.0,
        "a loaded timber beam must have a non-zero utilisation"
    );
    let check_names: Vec<&str> = checked.report.checks.iter().map(|c| c.name).collect();
    assert!(
        check_names.iter().any(|&n| n == "bending_major"),
        "timber checks must include bending_major, got {check_names:?}"
    );
    assert!(
        check_names.iter().any(|&n| n == "shear"),
        "timber checks must include shear, got {check_names:?}"
    );
}

/// A timber column under compression includes buckling checks.
#[test]
fn timber_column_includes_buckling_checks() {
    use viewport_poc::design::DesignInputKind;

    let l = 3.0;
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 0.0, l).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [1.0, 0.0, 0.0]).unwrap();
    model
        .set_support(a, SupportSpec::custom([Some(0.0); 6]))
        .unwrap();
    model
        .set_support(
            b,
            SupportSpec::custom([Some(0.0), Some(0.0), None, None, None, None]),
        )
        .unwrap();
    assign_definition(&mut model, member, "RECT 100×200");
    let timber = model
        .add_material("GL24h Timber", 11.6e9, 0.725e9, 420.0)
        .unwrap();
    model.assign_material(member, timber).unwrap();

    model
        .set_nodal_load(b, NodalLoadSpec::new(0.0, 0.0, -50e3, 0.0, 0.0, 0.0))
        .unwrap();

    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));

    assert!(
        run.skipped.is_empty(),
        "timber column must not be skipped, but got: {:?}",
        run.skipped
    );
    let checked = checked_one(&run);
    assert!(matches!(checked.input, DesignInputKind::Timber(_)));
    let check_names: Vec<&str> = checked.report.checks.iter().map(|c| c.name).collect();
    assert!(
        check_names.iter().any(|&n| n == "buckling_major"),
        "timber column must include buckling_major, got {check_names:?}"
    );
    assert!(
        check_names.iter().any(|&n| n == "axial_compression"),
        "timber column must include axial_compression, got {check_names:?}"
    );
}

// ── Concrete design checks ──────────────────────────────────────────────

/// A concrete beam with C30 material is checked with GB 50010, not skipped
/// as NonSteelMaterial.
#[test]
fn concrete_member_is_checked_with_gb50010() {
    use viewport_poc::design::DesignInputKind;

    let l = 4.0;
    let (mut model, member) = simply_supported(l);

    let concrete = model.add_material("C30", 30e9, 12.5e9, 2400.0).unwrap();
    model.assign_material(member, concrete).unwrap();

    let q = 10.0e3;
    model
        .set_member_uniform_load(member, MemberUniformLoad3D::new(0.0, 0.0, -q))
        .unwrap();

    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));

    assert!(
        run.skipped.is_empty(),
        "concrete member must not be skipped, but got: {:?}",
        run.skipped
    );
    let checked = checked_one(&run);
    assert!(
        matches!(checked.input, DesignInputKind::Concrete(_)),
        "concrete member must have a concrete design input"
    );
    assert!(
        checked.report.max_utilization > 0.0,
        "a loaded concrete beam must have a non-zero utilisation"
    );
    let check_names: Vec<&str> = checked.report.checks.iter().map(|c| c.name).collect();
    assert!(
        check_names.iter().any(|&n| n == "flexure_major"),
        "concrete checks must include flexure_major, got {check_names:?}"
    );
    assert!(
        check_names.iter().any(|&n| n == "shear"),
        "concrete checks must include shear, got {check_names:?}"
    );
}

/// A concrete column under compression includes axial checks.
#[test]
fn concrete_column_includes_axial_checks() {
    use viewport_poc::design::DesignInputKind;

    let l = 3.0;
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 0.0, l).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [1.0, 0.0, 0.0]).unwrap();
    model
        .set_support(a, SupportSpec::custom([Some(0.0); 6]))
        .unwrap();
    model
        .set_support(
            b,
            SupportSpec::custom([Some(0.0), Some(0.0), None, None, None, None]),
        )
        .unwrap();
    assign_definition(&mut model, member, "RECT 200×400");
    let concrete = model.add_material("C30", 30e9, 12.5e9, 2400.0).unwrap();
    model.assign_material(member, concrete).unwrap();

    model
        .set_nodal_load(b, NodalLoadSpec::new(0.0, 0.0, -200e3, 0.0, 0.0, 0.0))
        .unwrap();

    let case = LoadCaseId(0);
    let result = solve_case(&model, case);
    let loads = MemberLoadSet::from_case(&model, case);
    let run = run_design_checks(&model, &result, &DesignScope::case("DL", &loads));

    assert!(
        run.skipped.is_empty(),
        "concrete column must not be skipped, but got: {:?}",
        run.skipped
    );
    let checked = checked_one(&run);
    assert!(matches!(checked.input, DesignInputKind::Concrete(_)));
    let check_names: Vec<&str> = checked.report.checks.iter().map(|c| c.name).collect();
    assert!(
        check_names.iter().any(|&n| n == "axial_compression"),
        "concrete column must include axial_compression, got {check_names:?}"
    );
}
