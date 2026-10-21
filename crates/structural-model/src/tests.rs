//! Schema-v5 unit tests.
//!
//! Run with `cargo test -p structural-model`.

use crate::*;
use serde_json::Value;

fn rectangle(width: f64, height: f64) -> SectionShape {
    SectionShape::Parametric(ParametricShape::Rectangle { width, height })
}

/// Base fixture: a story, two nodes, a material and a section, no members.
fn base() -> (Model, StoryId, NodeId, NodeId, MaterialId, SectionId) {
    let mut model = Model::new();
    let story = model.add_story("Ground", 0.0);
    let n1 = model.add_node(0.0, 0.0, 0.0);
    let n2 = model.add_node(1.0, 0.0, 0.0);
    let material = model.add_material("Steel", 210.0e9, 0.3, 7850.0);
    let section = model.add_section("Rect", rectangle(0.2, 0.1));
    (model, story, n1, n2, material, section)
}

/// Fully populated fixture used by the round-trip test: two stories, three
/// nodes, two materials, one database + one parametric + one polygon-with-hole
/// section, three members (frame with releases/offsets, truss), supports with
/// springs, three load cases, linear + envelope combinations, and one nodal,
/// uniform, trapezoid and point load.
fn sample_model() -> Model {
    let mut model = Model::new();

    let ground = model.add_story("Ground", 0.0);
    let level_1 = model.add_story("Level 1", 3.2);

    let n1 = model.add_node(0.0, 0.0, 0.0);
    let n2 = model.add_node(4.0, 0.0, 0.0);
    let n3 = model.add_node(4.0, 3.0, 0.0);

    model.edit_node(n1, |node| {
        node.story = Some(ground);
        node.support = NodeSupport::fixed();
        node.support.prescribed[Dof::Ux.index()] = 0.005;
    });
    model.edit_node(n2, |node| {
        node.story = Some(ground);
        node.support = NodeSupport::free().restrain(Dof::Uz);
    });
    // Multiple springs on one node, including two on the same DOF, and names.
    model
        .add_node_spring(n2, Dof::Ux, 1.0e8, Some("K-UX".to_string()))
        .unwrap();
    model.add_node_spring(n2, Dof::Rz, 2.0e7, None).unwrap();
    model.add_node_spring(n2, Dof::Ux, 3.0e7, None).unwrap();
    model.edit_node(n3, |node| {
        node.story = Some(level_1);
    });

    let steel = model.add_material("S355", 210.0e9, 0.3, 7850.0);
    model.edit_material(steel, |material| {
        material.g = Some(80.8e9);
        material.thermal_expansion = 1.2e-5;
    });
    let concrete = model.add_material("C30/37", 33.0e9, 0.2, 2500.0);

    let database = model.add_section(
        "W12x26",
        SectionShape::Database(DatabaseSection::new(
            "AISC",
            "W12x26",
            SectionProperties::new(4.94e-3, 5.68e-5, 1.91e-6)
                .with_torsion_constant(1.76e-7)
                .with_warping_constant(1.22e-6)
                .with_shear_areas(2.02e-3, 8.90e-4),
        )),
    );
    let custom = model.add_section(
        "Custom",
        SectionShape::Polygon(PolygonSection::new(
            vec![
                Point2::new(0.0, 0.0),
                Point2::new(0.3, 0.0),
                Point2::new(0.3, 0.2),
                Point2::new(0.0, 0.2),
            ],
            vec![vec![
                Point2::new(0.1, 0.05),
                Point2::new(0.2, 0.05),
                Point2::new(0.2, 0.15),
                Point2::new(0.1, 0.15),
            ]],
        )),
    );
    let rectangle_section = model.add_section("200x100", rectangle(0.2, 0.1));

    let frame = model.add_member(n1, n2, database, steel);
    model.edit_member(frame, |member| {
        member.beta = 0.1;
        member.ref_vec = Some([0.0, 0.0, 2.0]);
        member.kind = ElementKind::Frame;
        member.releases = Some(EndReleases {
            i: [false, false, false, false, true, true],
            j: [false; 6],
        });
        member.offsets = Some(RigidEndOffsets {
            i: [0.15, 0.0, 0.0],
            j: [0.20, 0.0, 0.0],
        });
    });

    let truss = model.add_member(n2, n3, rectangle_section, concrete);
    model.edit_member(truss, |member| {
        member.kind = ElementKind::Truss;
    });

    let diagonal = model.add_member(n1, n3, custom, steel);

    let link = model.add_connector(n1, n3, [1.0e8, 0.0, 0.0, 0.0, 2.0e7, 0.0]);
    model.edit_connector(link, |connector| {
        connector.ref_vec = [0.0, 1.0, 0.0];
        connector.name = Some("Link 1".to_string());
    });

    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    model.edit_load_case(dead, |case| {
        case.self_weight = Some(1.0);
    });
    let live = model.add_load_case("Live", LoadCaseKind::Live);
    let wind = model.add_load_case("Wind", LoadCaseKind::Wind);

    let uls = model.add_combination(
        "ULS-1",
        CombinationKind::Linear,
        vec![(dead, 1.35), (live, 1.5), (wind, 0.9)],
    );
    // An envelope over a case and another (linear) combination: both source
    // kinds live in the fixture so the round trip covers them.
    let env = model.add_combination("ENV-1", CombinationKind::Envelope, Vec::new());
    model.edit_combination(env, |combination| {
        combination.envelope_sources =
            vec![EnvelopeSource::Case(dead), EnvelopeSource::Combination(uls)];
    });

    // One load of each kind; ids are 1..=4 in this order.
    assert_eq!(
        model
            .add_nodal_load(n2, live, [0.0, 0.0, -12_000.0, 0.0, 0.0, 0.0])
            .get(),
        1
    );
    assert_eq!(
        model
            .add_member_load(
                frame,
                dead,
                MemberLoadKind::uniform_projected(
                    -8_000.0,
                    LoadDirection::GlobalZ,
                    LoadProjection::Xy,
                ),
            )
            .get(),
        2
    );
    assert_eq!(
        model
            .add_member_load(
                diagonal,
                live,
                MemberLoadKind::trapezoid(0.0, -4_000.0, LoadDirection::LocalY),
            )
            .get(),
        3
    );
    assert_eq!(
        model
            .add_member_load(
                truss,
                wind,
                MemberLoadKind::point(3_000.0, 0.25, LoadDirection::LocalZ),
            )
            .get(),
        4
    );

    model
}

#[test]
fn v5_serde_round_trip_is_lossless() {
    let original = sample_model();
    if let Err(errors) = original.validate() {
        panic!("sample model should be valid: {errors:?}");
    }
    assert!(original.revision() > 0);
    let revision = original.revision();

    let json = original.to_json().expect("serialise v5 model");
    let value: Value = serde_json::from_str(&json).expect("valid JSON");
    assert_eq!(value["version"].as_u64(), Some(5));
    assert!(value["app"].is_null());
    assert_eq!(value["model"]["sections"].as_array().unwrap().len(), 3);
    assert_eq!(value["model"]["members"].as_array().unwrap().len(), 3);
    assert_eq!(value["model"]["connectors"].as_array().unwrap().len(), 1);
    assert_eq!(
        value["model"]["loads"]["nodal"].as_array().unwrap().len(),
        1
    );
    assert_eq!(
        value["model"]["loads"]["member"].as_array().unwrap().len(),
        3
    );
    // Ids are transparent u64 values.
    assert_eq!(value["model"]["nodes"][0]["id"].as_u64(), Some(1));
    // Prescribed support displacements, multiple named springs and ref_vec are
    // first-class schema fields.
    assert_eq!(
        value["model"]["nodes"][0]["support"]["prescribed"][0].as_f64(),
        Some(0.005)
    );
    assert_eq!(
        value["model"]["nodes"][1]["support"]["springs"]
            .as_array()
            .unwrap()
            .len(),
        3
    );
    assert_eq!(
        value["model"]["members"][0]["ref_vec"][2].as_f64(),
        Some(2.0)
    );
    // Combination terms are [LoadCaseId, factor] arrays.
    assert_eq!(
        value["model"]["load_combinations"][0]["terms"][0][0].as_u64(),
        Some(1)
    );
    // Load references and magnitudes keep their SI values and tags.
    assert_eq!(value["model"]["loads"]["nodal"][0]["id"].as_u64(), Some(1));
    assert_eq!(
        value["model"]["loads"]["nodal"][0]["node"].as_u64(),
        Some(2)
    );
    assert_eq!(
        value["model"]["loads"]["nodal"][0]["values"][2].as_f64(),
        Some(-12_000.0)
    );
    assert_eq!(
        value["model"]["loads"]["member"][0]["type"].as_str(),
        Some("uniform")
    );
    assert_eq!(
        value["model"]["loads"]["member"][0]["direction"].as_str(),
        Some("global_z")
    );
    assert_eq!(
        value["model"]["loads"]["member"][0]["projection"].as_str(),
        Some("XY")
    );
    assert_eq!(
        value["model"]["loads"]["member"][1]["type"].as_str(),
        Some("trapezoid")
    );
    assert_eq!(
        value["model"]["loads"]["member"][2]["type"].as_str(),
        Some("point")
    );
    assert_eq!(
        value["model"]["loads"]["member"][2]["position"].as_f64(),
        Some(0.25)
    );

    let restored = Model::from_json(&json).expect("deserialise v5 model");
    assert_eq!(
        restored, original,
        "ids, references, values, revision and id counters must round-trip"
    );
    assert_eq!(restored.nodal_loads(), original.nodal_loads());
    assert_eq!(restored.member_loads(), original.member_loads());
    assert_eq!(restored.nodal_loads()[0].id, LoadId::new(1));
    assert_eq!(restored.member_loads()[2].id, LoadId::new(4));
    assert_eq!(
        restored.member_loads()[2].kind,
        MemberLoadKind::point(3_000.0, 0.25, LoadDirection::LocalZ),
        "load kind, position and direction survive JSON"
    );
    assert_eq!(
        restored.revision(),
        revision,
        "revision is persisted, not re-derived"
    );

    // Counters are persisted too: the next allocated id matches on both sides.
    let mut before = original.clone();
    let mut after = restored;
    assert_eq!(
        before.add_node(9.0, 9.0, 9.0),
        after.add_node(9.0, 9.0, 9.0)
    );
}

#[test]
fn duplicate_ids_are_rejected_on_insert_and_detected_by_validation() {
    let mut model = Model::new();
    model
        .insert_node(Node::new(NodeId::new(1), 0.0, 0.0, 0.0))
        .expect("first insert");
    let revision = model.revision();

    let error = model
        .insert_node(Node::new(NodeId::new(1), 1.0, 0.0, 0.0))
        .expect_err("duplicate id must be rejected");
    assert_eq!(
        error,
        ModelError::DuplicateId {
            entity: EntityKind::Node,
            id: 1
        }
    );
    assert_eq!(
        model.revision(),
        revision,
        "a failed insert is not a mutation"
    );

    // Deserialisation can construct a duplicate that the public insertion API
    // refuses; validation must catch it.
    let json = r#"
    {
      "version": 5,
      "model": {
        "nodes": [
          {"id": 1, "x": 0.0, "y": 0.0, "z": 0.0},
          {"id": 1, "x": 1.0, "y": 0.0, "z": 0.0}
        ]
      },
      "app": null
    }
    "#;
    let deserialised = Model::from_json(json).expect("parse duplicate model");
    let errors = deserialised
        .validate()
        .expect_err("duplicate must be invalid");
    assert!(errors.contains(&ModelError::DuplicateId {
        entity: EntityKind::Node,
        id: 1
    }));
}

#[test]
fn validation_rejects_dangling_references() {
    let mut model = Model::new();
    let n1 = model.add_node(0.0, 0.0, 0.0);
    let n2 = model.add_node(1.0, 0.0, 0.0);

    let missing_section = SectionId::new(9001);
    let missing_material = MaterialId::new(9002);
    let member = model.add_member(n1, n2, missing_section, missing_material);

    let missing_case = LoadCaseId::new(9003);
    let combination =
        model.add_combination("C", CombinationKind::Linear, vec![(missing_case, 1.2)]);

    let missing_story = StoryId::new(9004);
    model.edit_node(n1, |node| node.story = Some(missing_story));

    let errors = model
        .validate()
        .expect_err("dangling references are invalid");

    assert!(errors.contains(&ModelError::DanglingReference {
        source: EntityKind::Member,
        source_id: member.get(),
        target: EntityKind::Section,
        target_id: missing_section.get(),
        field: "section",
    }));
    assert!(errors.contains(&ModelError::DanglingReference {
        source: EntityKind::Member,
        source_id: member.get(),
        target: EntityKind::Material,
        target_id: missing_material.get(),
        field: "material",
    }));
    assert!(errors.contains(&ModelError::DanglingReference {
        source: EntityKind::LoadCombination,
        source_id: combination.get(),
        target: EntityKind::LoadCase,
        target_id: missing_case.get(),
        field: "terms",
    }));
    assert!(errors.contains(&ModelError::DanglingReference {
        source: EntityKind::Node,
        source_id: n1.get(),
        target: EntityKind::Story,
        target_id: missing_story.get(),
        field: "story",
    }));
}

#[test]
fn identical_end_nodes_and_zero_length_members_are_rejected() {
    let mut model = Model::new();
    let material = model.add_material("Steel", 210.0e9, 0.3, 7850.0);
    let section = model.add_section("Rect", rectangle(0.2, 0.1));

    let n1 = model.add_node(0.0, 0.0, 0.0);
    let n2 = model.add_node(1.0, 0.0, 0.0);
    let n3 = model.add_node(1.0, 0.0, 0.0); // coincident with n2

    let identical = model.add_member(n1, n1, section, material);
    let zero_length = model.add_member(n2, n3, section, material);

    let errors = model
        .validate()
        .expect_err("degenerate members are invalid");

    assert!(errors.contains(&ModelError::IdenticalEndNodes {
        member: identical,
        node: n1,
    }));
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::ZeroLengthMember { member, length }
            if *member == zero_length && *length == 0.0
    )));
}

#[test]
fn invalid_material_constants_are_rejected() {
    let mut model = Model::new();
    let e_zero = model.add_material("E zero", 0.0, 0.3, 7850.0);
    let nu_at_limit = model.add_material("nu 0.5", 210.0e9, 0.5, 7850.0);
    let nu_at_negative_limit = model.add_material("nu -1", 210.0e9, -1.0, 7850.0);

    let errors = model.validate().expect_err("invalid materials are invalid");

    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidMaterialProperty { material, property: "E", .. }
            if *material == e_zero
    )));
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidMaterialPoisson { material, value }
            if *material == nu_at_limit && *value == 0.5
    )));
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidMaterialPoisson { material, value }
            if *material == nu_at_negative_limit && *value == -1.0
    )));
}

#[test]
fn invalid_section_properties_and_geometry_are_rejected() {
    let mut model = Model::new();

    let rectangle_with_zero_width = model.add_section("Bad rect", rectangle(0.0, 0.1));
    let database_with_negative_area = model.add_section(
        "Bad database",
        SectionShape::Database(DatabaseSection::new(
            "TEST",
            "BAD",
            SectionProperties::new(-1.0, 1.0e-6, 1.0e-6),
        )),
    );
    let polygon_with_two_vertices = model.add_section(
        "Bad polygon",
        SectionShape::Polygon(PolygonSection::new(
            vec![Point2::new(0.0, 0.0), Point2::new(1.0, 0.0)],
            Vec::new(),
        )),
    );

    let errors = model.validate().expect_err("invalid sections are invalid");

    assert!(errors.contains(&ModelError::InvalidSectionProperty {
        section: rectangle_with_zero_width,
        property: "width",
        value: 0.0,
    }));
    assert!(errors.contains(&ModelError::InvalidSectionProperty {
        section: database_with_negative_area,
        property: "area",
        value: -1.0,
    }));
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidSectionGeometry { section, message }
            if *section == polygon_with_two_vertices
                && message.contains("at least 3 vertices")
    )));
}

#[test]
fn removing_a_section_cascades_to_its_members() {
    let (mut model, _, n1, n2, material, section) = base();
    let member = model.add_member(n1, n2, section, material);
    let revision = model.revision();

    assert!(model.remove_section(section));

    assert!(model.section(section).is_none());
    assert!(model.member(member).is_none());
    assert_eq!(model.revision(), revision + 1);
}

#[test]
fn removing_a_material_cascades_to_its_members() {
    let (mut model, _, n1, n2, material, section) = base();
    let member = model.add_member(n1, n2, section, material);

    assert!(model.remove_material(material));

    assert!(model.material(material).is_none());
    assert!(model.member(member).is_none());
}

#[test]
fn removing_a_node_cascades_to_incident_members() {
    let (mut model, _, n1, n2, material, section) = base();
    let member = model.add_member(n1, n2, section, material);

    assert!(model.remove_node(n1));

    assert!(model.node(n1).is_none());
    assert!(model.node(n2).is_some());
    assert!(model.member(member).is_none());
}

#[test]
fn removing_a_story_detaches_nodes_without_deleting_them() {
    let (mut model, story, n1, n2, _, _) = base();
    model.edit_node(n1, |node| node.story = Some(story));
    model.edit_node(n2, |node| node.story = Some(story));

    assert!(model.remove_story(story));

    assert!(model.story(story).is_none());
    assert_eq!(model.node(n1).unwrap().story, None);
    assert_eq!(model.node(n2).unwrap().story, None);
    assert_eq!(model.nodes().len(), 2);
}

#[test]
fn removing_a_load_case_prunes_combination_terms_and_envelope_sources() {
    let mut model = Model::new();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let live = model.add_load_case("Live", LoadCaseKind::Live);
    let combination = model.add_combination(
        "ULS",
        CombinationKind::Linear,
        vec![(dead, 1.35), (live, 1.5)],
    );
    let envelope = model.add_combination("ENV", CombinationKind::Envelope, Vec::new());
    model.edit_combination(envelope, |combination| {
        combination.envelope_sources = vec![EnvelopeSource::Case(dead), EnvelopeSource::Case(live)];
    });

    assert!(model.remove_load_case(dead));

    let terms = &model.load_combination(combination).unwrap().terms;
    assert_eq!(terms.len(), 1);
    assert_eq!(terms[0].0, live);
    assert_eq!(terms[0].1, 1.5);

    assert_eq!(
        model.load_combination(envelope).unwrap().envelope_sources,
        vec![EnvelopeSource::Case(live)],
        "the removed case must leave envelope sources too"
    );
    model.validate().expect("pruning keeps the model valid");

    let revision = model.revision();
    assert!(!model.remove_load_case(dead), "already removed");
    assert_eq!(model.revision(), revision, "no-op removal does not bump");
}

#[test]
fn revision_bumps_on_mutation_and_not_on_read() {
    let mut model = Model::new();
    assert_eq!(model.revision(), 0);

    let n1 = model.add_node(0.0, 0.0, 0.0);
    assert_eq!(model.revision(), 1);

    let _ = model.nodes();
    let _ = model.node(n1);
    let _ = model.validate_report();
    let _ = model.to_json().unwrap();
    assert_eq!(model.revision(), 1, "reads must not bump revision");

    assert!(model.edit_node(n1, |node| node.x = 1.0));
    assert_eq!(model.revision(), 2);

    let n2 = model.add_node(1.0, 0.0, 0.0);
    assert_eq!(model.revision(), 3);

    assert!(model.remove_node(n2));
    assert_eq!(model.revision(), 4);
    assert!(!model.remove_node(n2));
    assert_eq!(model.revision(), 4, "a no-op removal does not bump");

    let error = model
        .insert_node(Node::new(n1, 2.0, 0.0, 0.0))
        .expect_err("duplicate id");
    assert_eq!(
        error,
        ModelError::DuplicateId {
            entity: EntityKind::Node,
            id: n1.get()
        }
    );
    assert_eq!(model.revision(), 4, "a failed insert does not bump");
}

#[test]
fn ids_are_not_reused_after_removal() {
    let mut model = Model::new();

    let first = model.add_node(0.0, 0.0, 0.0);
    assert_eq!(first.get(), 1);
    assert!(model.remove_node(first));

    let second = model.add_node(0.0, 0.0, 0.0);
    assert_eq!(second.get(), 2, "retired id 1 must not be reused");
    assert!(model.remove_node(second));

    let third = model.add_node(0.0, 0.0, 0.0);
    assert_eq!(third.get(), 3);

    // An explicitly inserted high id advances the counter; removing it must
    // not make it available again.
    model
        .insert_node(Node::new(NodeId::new(50), 2.0, 0.0, 0.0))
        .unwrap();
    assert!(model.remove_node(NodeId::new(50)));
    let after_high_id = model.add_node(0.0, 0.0, 0.0);
    assert_eq!(after_high_id.get(), 51);
}

#[test]
fn supports_prescribe_and_multiple_springs_round_trip() {
    let mut model = Model::new();
    let node = model.add_node(0.0, 0.0, 0.0);
    model.edit_node(node, |node| {
        node.support = NodeSupport::fixed()
            .prescribe(Dof::Ux, 0.012)
            .prescribe(Dof::Rz, -0.003);
    });
    let first = model
        .add_node_spring(node, Dof::Ux, 4.0e7, Some("K-UX-1".to_string()))
        .unwrap();
    let second = model.add_node_spring(node, Dof::Ux, 6.0e7, None).unwrap();
    let third = model
        .add_node_spring(node, Dof::Ry, 1.5e5, Some("K-RY".to_string()))
        .unwrap();

    let restored = Model::from_json(&model.to_json().unwrap()).unwrap();
    assert_eq!(restored, model);
    let support = &restored.node(node).unwrap().support;
    assert_eq!(support.prescribed(Dof::Ux).to_bits(), 0.012f64.to_bits());
    assert_eq!(support.prescribed(Dof::Rz).to_bits(), (-0.003f64).to_bits());
    assert_eq!(restored.next_ids().next_spring, 4);
    let ids: Vec<u64> = support
        .springs
        .iter()
        .map(|spring| spring.id.get())
        .collect();
    assert_eq!(ids, vec![first.get(), second.get(), third.get()]);
    assert_eq!(
        support
            .springs_on(Dof::Ux)
            .map(|spring| spring.stiffness)
            .collect::<Vec<_>>(),
        vec![4.0e7, 6.0e7],
        "several springs may act on the same DOF"
    );
    assert_eq!(support.springs[0].name.as_deref(), Some("K-UX-1"));
    assert_eq!(support.springs[1].name, None);
}

#[test]
fn node_support_missing_new_fields_uses_defaults() {
    // v5 is unreleased, but documents written before the fields existed must
    // still load: absent `prescribed`/`springs` mean zero/no springs.
    let json = r#"{"version":5,"model":{"nodes":[{"id":1,"x":0.0,"y":0.0,"z":0.0,"support":{"restrained":[true,false,false,false,false,false]}}]}}"#;
    let model = Model::from_json(json).expect("tolerant support deserialization");
    let support = &model.node(NodeId::new(1)).unwrap().support;
    assert_eq!(
        support.restrained,
        [true, false, false, false, false, false]
    );
    assert_eq!(support.prescribed, [0.0; 6]);
    assert!(support.springs.is_empty());
    assert!(model.validate().is_ok());
}

#[test]
fn validation_rejects_invalid_prescriptions_and_springs() {
    let (mut model, _, n1, n2, _, _) = base();

    // Prescribed value on an unrestrained DOF.
    model.edit_node(n1, |node| {
        node.support.prescribed[Dof::Ux.index()] = 0.02;
    });
    let errors = model.validate().expect_err("prescribed without restraint");
    assert!(errors.contains(&ModelError::PrescribedWithoutRestraint {
        node: n1,
        dof: Dof::Ux.name(),
        value: 0.02,
    }));
    // Restraining the DOF makes the same value valid.
    model.edit_node(n1, |node| node.support.restrained[Dof::Ux.index()] = true);
    assert!(model.validate().is_ok());

    // Non-finite prescribed value.
    model.edit_node(n1, |node| {
        node.support.prescribed[Dof::Uy.index()] = f64::NAN;
        node.support.restrained[Dof::Uy.index()] = true;
    });
    let errors = model.validate().expect_err("non-finite prescribed value");
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidSupportDisplacement { node, dof, .. }
            if *node == n1 && *dof == Dof::Uy.name()
    )));

    // Non-positive/non-finite stiffnesses, including several springs on one
    // node.
    model.edit_node(n1, |node| {
        node.support = NodeSupport::free();
        node.support.springs = vec![
            NodeSpring::new(SpringId::new(1), Dof::Ux, 0.0),
            NodeSpring::new(SpringId::new(2), Dof::Uy, -1.0),
            NodeSpring::new(SpringId::new(3), Dof::Uz, f64::NAN),
            NodeSpring::new(SpringId::new(4), Dof::Rx, f64::INFINITY),
        ];
    });
    let errors = model.validate().expect_err("invalid spring stiffnesses");
    let invalid: Vec<&'static str> = errors
        .iter()
        .filter_map(|error| match error {
            ModelError::InvalidSupport { node, dof, .. } if *node == n1 => Some(*dof),
            _ => None,
        })
        .collect();
    assert_eq!(invalid, vec!["UX", "UY", "UZ", "RX"]);

    // Duplicate spring ids are rejected even across nodes (the id space is
    // model-wide).
    model.edit_node(n1, |node| {
        node.support.springs = vec![
            NodeSpring::new(SpringId::new(7), Dof::Ux, 1.0e6),
            NodeSpring::new(SpringId::new(7), Dof::Uy, 2.0e6),
        ];
    });
    model.edit_node(n2, |node| {
        node.support.springs = vec![NodeSpring::new(SpringId::new(7), Dof::Uz, 3.0e6)];
    });
    let errors = model.validate().expect_err("duplicate spring id");
    assert!(errors.contains(&ModelError::DuplicateId {
        entity: EntityKind::Spring,
        id: 7,
    }));
}

#[test]
fn validation_rejects_invalid_member_ref_vectors() {
    let (mut model, _, n1, n2, material, section) = base();
    let member = model.add_member(n1, n2, section, material);

    model.edit_member(member, |member| {
        member.ref_vec = Some([f64::NAN, 0.0, 1.0]);
    });
    let errors = model.validate().expect_err("non-finite ref_vec");
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidMemberProperty {
            member: error_member,
            property: "ref_vec.x",
            value,
        } if *error_member == member && value.is_nan()
    )));

    model.edit_member(member, |member| member.ref_vec = Some([0.0, 0.0, 0.0]));
    let errors = model.validate().expect_err("zero ref_vec");
    assert!(errors.contains(&ModelError::InvalidMemberRefVec {
        member,
        message: "reference vector must be non-zero",
    }));

    model.edit_member(member, |member| member.ref_vec = Some([1.0, 0.0, 0.0]));
    let errors = model.validate().expect_err("parallel ref_vec");
    assert!(errors.contains(&ModelError::InvalidMemberRefVec {
        member,
        message: "reference vector is parallel to the member axis",
    }));

    // A non-unit perpendicular vector is valid; magnitude is not significant.
    model.edit_member(member, |member| member.ref_vec = Some([0.0, 0.0, 2.0]));
    assert!(model.validate().is_ok());
}

#[test]
fn removing_springs_and_nodes_cascades_and_retires_ids() {
    let (mut model, _, n1, n2, _, _) = base();
    let first = model
        .add_node_spring(n1, Dof::Ux, 1.0e6, Some("first".to_string()))
        .unwrap();
    let second = model.add_node_spring(n1, Dof::Uy, 2.0e6, None).unwrap();
    let third = model.add_node_spring(n2, Dof::Ux, 3.0e6, None).unwrap();
    assert_eq!(first.get(), 1);
    assert_eq!(second.get(), 2);
    assert_eq!(third.get(), 3);

    let revision = model.revision();
    assert!(model.remove_node_spring(n1, first));
    assert_eq!(model.revision(), revision + 1);
    assert!(!model.remove_node_spring(n1, first), "already removed");
    assert_eq!(model.revision(), revision + 1, "no-op does not bump");
    assert_eq!(
        model
            .node(n1)
            .unwrap()
            .support
            .springs
            .iter()
            .map(|spring| spring.id)
            .collect::<Vec<_>>(),
        vec![second]
    );

    // Removing the node removes the remaining spring on it.
    let revision = model.revision();
    assert!(model.remove_node(n1));
    assert_eq!(model.revision(), revision + 1);
    assert!(model.node(n1).is_none());
    assert_eq!(model.node(n2).unwrap().support.springs.len(), 1);

    // Ids 1..=3 are retired; the next spring gets 4 even though only one
    // spring remains.
    let fourth = model.add_node_spring(n2, Dof::Uz, 4.0e6, None).unwrap();
    assert_eq!(fourth.get(), 4);
    assert_eq!(model.next_ids().next_spring, 5);
}

#[test]
fn si_unit_convention_uses_metres() {
    // SI convention: a 200 x 100 mm section is entered as 0.2 x 0.1 m.
    let width_m: f64 = 0.2;
    let height_m: f64 = 0.1;
    let area_m2 = width_m * height_m;
    assert!((area_m2 - 0.02).abs() < 1.0e-12, "200 x 100 mm is 0.02 m^2");

    let mut model = Model::new();
    let parametric = model.add_section("200x100", rectangle(width_m, height_m));

    match &model.section(parametric).unwrap().shape {
        SectionShape::Parametric(ParametricShape::Rectangle { width, height }) => {
            assert_eq!(*width, 0.2, "the model stores metres, not millimetres");
            assert_eq!(*height, 0.1);
            assert!((width * height - area_m2).abs() < 1.0e-12);
        }
        other => panic!("unexpected shape: {other:?}"),
    }

    // Catalogue areas are stored directly in m², with no unit scaling.
    let database = model.add_section(
        "Catalogue 200x100",
        SectionShape::Database(DatabaseSection::new(
            "TEST",
            "R200x100",
            SectionProperties::new(area_m2, 1.0e-6, 1.0e-6),
        )),
    );
    let SectionShape::Database(profile) = &model.section(database).unwrap().shape else {
        panic!("expected database section");
    };
    assert!((profile.properties.area - 0.02).abs() < 1.0e-12);

    // Serialisation preserves the SI values unchanged.
    let restored = Model::from_json(&model.to_json().unwrap()).unwrap();
    assert_eq!(restored, model);
}

#[test]
fn unreferenced_entities_are_warnings_not_errors() {
    let mut model = Model::new();
    model.add_material("Unused material", 210.0e9, 0.3, 7850.0);
    model.add_section("Unused section", rectangle(0.2, 0.1));
    model.add_load_case("Unused case", LoadCaseKind::Dead);

    let report = model.validate_report();
    assert!(report.is_valid(), "warnings alone are valid");
    assert!(report.errors.is_empty());
    assert_eq!(report.warnings.len(), 3);
    assert!(
        report
            .warnings
            .iter()
            .any(|warning| matches!(warning, ModelError::UnusedMaterial { .. }))
    );
    assert!(
        report
            .warnings
            .iter()
            .any(|warning| matches!(warning, ModelError::UnusedSection { .. }))
    );
    assert!(
        report
            .warnings
            .iter()
            .any(|warning| matches!(warning, ModelError::UnusedLoadCase { .. }))
    );
    assert!(model.validate().is_ok());
}

#[test]
fn from_json_rejects_non_v5_documents() {
    let json = r#"{"version": 4, "model": {}}"#;
    match Model::from_json(json) {
        Err(ModelFileError::UnsupportedSchemaVersion {
            found: 4,
            supported: 5,
        }) => {}
        other => panic!("expected unsupported schema version, got {other:?}"),
    }

    let json = r#"{"model": {}}"#;
    assert!(matches!(
        Model::from_json(json),
        Err(ModelFileError::MissingSchemaVersion)
    ));
}

// ---------------------------------------------------------------------------
// Loads
// ---------------------------------------------------------------------------

#[test]
fn removing_a_node_cascades_to_nodal_and_incident_member_loads() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);
    let on_n1 = model.add_nodal_load(n1, case, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let on_n2 = model.add_nodal_load(n2, case, [2.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let on_member = model.add_member_load(
        member,
        case,
        MemberLoadKind::uniform(-1_000.0, LoadDirection::LocalY),
    );
    let revision = model.revision();

    assert!(model.remove_node(n1));

    assert!(model.nodal_load(on_n1).is_none(), "load on the node goes");
    assert!(model.nodal_load(on_n2).is_some(), "other node stays");
    assert!(
        model.member_load(on_member).is_none(),
        "load on the incident member goes with it"
    );
    assert_eq!(model.revision(), revision + 1, "cascade is one mutation");
}

#[test]
fn removing_a_member_cascades_to_its_member_loads_only() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);
    let nodal = model.add_nodal_load(n1, case, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let member_load = model.add_member_load(
        member,
        case,
        MemberLoadKind::trapezoid(0.0, -2_000.0, LoadDirection::LocalY),
    );

    assert!(model.remove_member(member));

    assert!(model.member_load(member_load).is_none());
    assert!(
        model.nodal_load(nodal).is_some(),
        "nodal loads are unrelated to the member"
    );
    assert!(
        model.nodes().len() == 2,
        "removing a member keeps its nodes"
    );
}

#[test]
fn removing_a_load_case_cascades_to_all_its_loads_and_combination_terms() {
    let (mut model, _, n1, n2, material, section) = base();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let live = model.add_load_case("Live", LoadCaseKind::Live);
    let member = model.add_member(n1, n2, section, material);

    let dead_nodal = model.add_nodal_load(n1, dead, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let dead_member = model.add_member_load(
        member,
        dead,
        MemberLoadKind::uniform(-1_000.0, LoadDirection::GlobalZ),
    );
    let live_nodal = model.add_nodal_load(n2, live, [2.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let live_member = model.add_member_load(
        member,
        live,
        MemberLoadKind::point(500.0, 0.5, LoadDirection::GlobalZ),
    );
    let combination = model.add_combination(
        "ULS",
        CombinationKind::Linear,
        vec![(dead, 1.35), (live, 1.5)],
    );

    assert!(model.remove_load_case(dead));

    assert!(model.nodal_load(dead_nodal).is_none());
    assert!(model.member_load(dead_member).is_none());
    assert!(model.nodal_load(live_nodal).is_some());
    assert!(model.member_load(live_member).is_some());
    assert_eq!(model.nodal_loads_for_case(dead).count(), 0);
    assert_eq!(model.member_loads_for_case(dead).count(), 0);
    assert_eq!(model.nodal_loads_for_case(live).count(), 1);
    assert_eq!(model.member_loads_for_case(live).count(), 1);

    let terms = &model.load_combination(combination).unwrap().terms;
    assert_eq!(terms.len(), 1);
    assert_eq!(terms[0].0, live);
}

#[test]
fn removing_a_combination_does_not_touch_loads() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);
    let nodal = model.add_nodal_load(n1, case, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let member_load = model.add_member_load(
        member,
        case,
        MemberLoadKind::uniform(1.0, LoadDirection::LocalX),
    );
    let combination = model.add_combination("ULS", CombinationKind::Linear, vec![(case, 1.0)]);

    assert!(model.remove_combination(combination));

    assert!(model.nodal_load(nodal).is_some());
    assert!(model.member_load(member_load).is_some());
}

#[test]
fn load_validation_rejects_dangling_references() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);

    let missing_case = LoadCaseId::new(9001);
    let missing_node = NodeId::new(9002);
    let missing_member = MemberId::new(9003);

    let bad_node = model.add_nodal_load(missing_node, case, [0.0; 6]);
    let bad_case = model.add_nodal_load(n1, missing_case, [0.0; 6]);
    let bad_member = model.add_member_load(
        missing_member,
        case,
        MemberLoadKind::point(1.0, 0.5, LoadDirection::LocalY),
    );
    let bad_member_case = model.add_member_load(
        member,
        missing_case,
        MemberLoadKind::uniform(1.0, LoadDirection::LocalY),
    );

    let errors = model
        .validate()
        .expect_err("dangling load references are invalid");

    let expected = [
        (bad_node, EntityKind::Node, missing_node.get(), "node"),
        (bad_case, EntityKind::LoadCase, missing_case.get(), "case"),
        (
            bad_member,
            EntityKind::Member,
            missing_member.get(),
            "member",
        ),
        (
            bad_member_case,
            EntityKind::LoadCase,
            missing_case.get(),
            "case",
        ),
    ];
    for (load, target, target_id, field) in expected {
        assert!(
            errors.contains(&ModelError::DanglingReference {
                source: EntityKind::Load,
                source_id: load.get(),
                target,
                target_id,
                field,
            }),
            "missing {target} reference for load {load} in `{field}`"
        );
    }
}

#[test]
fn load_validation_rejects_non_finite_values() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);

    let nodal = model.add_nodal_load(n1, case, [f64::NAN, 0.0, 0.0, 0.0, 0.0, f64::INFINITY]);
    let uniform = model.add_member_load(
        member,
        case,
        MemberLoadKind::uniform(f64::INFINITY, LoadDirection::LocalY),
    );
    let trapezoid = model.add_member_load(
        member,
        case,
        MemberLoadKind::trapezoid(0.0, f64::NEG_INFINITY, LoadDirection::LocalY),
    );
    let point = model.add_member_load(
        member,
        case,
        MemberLoadKind::point(f64::NAN, 0.5, LoadDirection::LocalY),
    );

    let errors = model.validate().expect_err("non-finite loads are invalid");

    for (load, field) in [
        (nodal, "Fx"),
        (nodal, "Mz"),
        (uniform, "intensity"),
        (trapezoid, "end"),
        (point, "intensity"),
    ] {
        assert!(
            errors.iter().any(|error| matches!(
                error,
                ModelError::InvalidLoad { load: bad, field: bad_field, .. }
                    if *bad == load && *bad_field == field
            )),
            "expected InvalidLoad for load {load}, field {field}: {errors:?}"
        );
    }
}

#[test]
fn point_load_position_must_be_within_unit_interval() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);

    let at_start = model.add_member_load(
        member,
        case,
        MemberLoadKind::point(1.0, 0.0, LoadDirection::LocalY),
    );
    let at_end = model.add_member_load(
        member,
        case,
        MemberLoadKind::point(1.0, 1.0, LoadDirection::LocalY),
    );
    let below = model.add_member_load(
        member,
        case,
        MemberLoadKind::point(1.0, -0.001, LoadDirection::LocalY),
    );
    let above = model.add_member_load(
        member,
        case,
        MemberLoadKind::point(1.0, 1.001, LoadDirection::LocalY),
    );
    let not_a_number = model.add_member_load(
        member,
        case,
        MemberLoadKind::point(1.0, f64::NAN, LoadDirection::LocalY),
    );

    let errors = model
        .validate()
        .expect_err("positions outside [0, 1] are invalid");

    for bad in [below, above, not_a_number] {
        assert!(
            errors.iter().any(|error| matches!(
                error,
                ModelError::InvalidPointLoadPosition { load, .. } if *load == bad
            )),
            "expected position error for load {bad}: {errors:?}"
        );
    }
    for good in [at_start, at_end] {
        assert!(
            !errors.iter().any(|error| matches!(
                error,
                ModelError::InvalidPointLoadPosition { load, .. } if *load == good
            )),
            "0 and 1 are valid positions"
        );
    }
}

#[test]
fn zero_load_intensity_is_valid() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);

    model.add_member_load(
        member,
        case,
        MemberLoadKind::uniform(0.0, LoadDirection::GlobalZ),
    );
    model.add_member_load(
        member,
        case,
        MemberLoadKind::trapezoid(0.0, 0.0, LoadDirection::GlobalZ),
    );
    model.add_member_load(
        member,
        case,
        MemberLoadKind::point(0.0, 0.5, LoadDirection::GlobalZ),
    );

    assert!(
        model.validate().is_ok(),
        "zero intensity is a legitimate (finite) load"
    );
}

#[test]
fn revision_bumps_on_load_mutations_and_not_on_reads() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);
    let revision = model.revision();

    let nodal = model.add_nodal_load(n1, case, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    assert_eq!(model.revision(), revision + 1);
    let member_load = model.add_member_load(
        member,
        case,
        MemberLoadKind::uniform(1.0, LoadDirection::LocalY),
    );
    assert_eq!(model.revision(), revision + 2);

    let _ = model.loads();
    let _ = model.nodal_load(nodal);
    let _ = model.member_load(member_load);
    let _ = model.nodal_loads_for_case(case).count();
    let _ = model.member_loads_for_case(case).count();
    let _ = model.nodal_loads_on_node(n1).count();
    let _ = model.member_loads_on_member(member).count();
    let _ = model.validate_report();
    assert_eq!(model.revision(), revision + 2, "reads do not bump");

    assert!(model.edit_nodal_load(nodal, |load| load.values[0] = 2.0));
    assert_eq!(model.revision(), revision + 3);
    assert!(model.edit_member_load(member_load, |load| load.case = case));
    assert_eq!(model.revision(), revision + 4);
    assert!(!model.edit_nodal_load(LoadId::new(999), |_| {}));
    assert_eq!(model.revision(), revision + 4, "missing edit does not bump");

    assert!(model.remove_nodal_load(nodal));
    assert_eq!(model.revision(), revision + 5);
    assert!(!model.remove_nodal_load(nodal));
    assert_eq!(
        model.revision(),
        revision + 5,
        "no-op removal does not bump"
    );
    assert!(model.remove_member_load(member_load));
    assert_eq!(model.revision(), revision + 6);
}

#[test]
fn load_ids_are_not_reused_after_removal() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);

    let first = model.add_nodal_load(n1, case, [0.0; 6]);
    assert_eq!(first.get(), 1);
    assert!(model.remove_nodal_load(first));

    let second = model.add_member_load(
        member,
        case,
        MemberLoadKind::uniform(1.0, LoadDirection::LocalY),
    );
    assert_eq!(
        second.get(),
        2,
        "nodal and member loads share one id namespace; id 1 is retired"
    );
    assert!(model.remove_member_load(second));

    let third = model.add_nodal_load(n1, case, [0.0; 6]);
    assert_eq!(third.get(), 3);

    model
        .insert_nodal_load(NodalLoad::new(LoadId::new(50), n1, case, [0.0; 6]))
        .unwrap();
    assert!(model.remove_nodal_load(LoadId::new(50)));
    let after_high_id = model.add_nodal_load(n1, case, [0.0; 6]);
    assert_eq!(after_high_id.get(), 51);
}

#[test]
fn duplicate_load_ids_are_rejected_across_kinds() {
    let (mut model, _, n1, n2, material, section) = base();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let member = model.add_member(n1, n2, section, material);

    model
        .insert_nodal_load(NodalLoad::new(LoadId::new(7), n1, case, [0.0; 6]))
        .expect("first insert");
    let revision = model.revision();

    let error = model
        .insert_member_load(MemberLoad::new(
            LoadId::new(7),
            member,
            case,
            MemberLoadKind::uniform(1.0, LoadDirection::LocalY),
        ))
        .expect_err("the shared id space must reject a duplicate");
    assert_eq!(
        error,
        ModelError::DuplicateId {
            entity: EntityKind::Load,
            id: 7
        }
    );
    assert_eq!(model.revision(), revision, "a failed insert does not bump");
}

// ── Connectors (two-node elastic links) ──────────────────────────────

/// Two nodes and nothing else; enough for connector tests.
fn connector_base() -> (Model, NodeId, NodeId) {
    let mut model = Model::new();
    let n1 = model.add_node(0.0, 0.0, 0.0);
    let n2 = model.add_node(1.0, 0.0, 0.0);
    (model, n1, n2)
}

#[test]
fn connector_serde_crud_and_ids() {
    let (mut model, n1, n2) = connector_base();
    let id = model.add_connector(n1, n2, [1.0e6, 2.0e6, 3.0e6, 4.0e6, 5.0e6, 6.0e6]);
    assert_eq!(id, ConnectorId::new(1));

    assert!(model.edit_connector(id, |connector| {
        connector.ref_vec = [0.0, 0.0, 2.0];
        connector.name = Some("K1".to_string());
    }));
    let connector = model.connector(id).expect("connector exists");
    assert_eq!(connector.start, n1);
    assert_eq!(connector.end, n2);
    assert_eq!(connector.ref_vec, [0.0, 0.0, 2.0]);
    assert_eq!(connector.name.as_deref(), Some("K1"));
    assert_eq!(
        connector.stiffness_components(),
        [
            ("axial", 1.0e6),
            ("shear_y", 2.0e6),
            ("shear_z", 3.0e6),
            ("torsion", 4.0e6),
            ("bending_y", 5.0e6),
            ("bending_z", 6.0e6),
        ]
    );
    assert!(model.validate().is_ok());
    assert!(!model.edit_connector(ConnectorId::new(99), |_| {}));

    let json = model.to_json().expect("serialise");
    let restored = Model::from_json(&json).expect("deserialise");
    assert_eq!(restored, model, "connectors and counters round-trip");

    let duplicate = model
        .insert_connector(Connector::new(id, n1, n2, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
        .expect_err("duplicate connector id");
    assert_eq!(
        duplicate,
        ModelError::DuplicateId {
            entity: EntityKind::Connector,
            id: 1
        }
    );

    model
        .insert_connector(Connector::new(
            ConnectorId::new(7),
            n1,
            n2,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
        .expect("explicit id");
    assert_eq!(
        model
            .add_connector(n1, n2, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            .get(),
        8,
        "explicit inserts advance the counter"
    );

    let revision = model.revision();
    assert!(model.remove_connector(id));
    assert_eq!(model.revision(), revision + 1);
    assert!(model.connector(id).is_none());
    assert!(!model.remove_connector(id), "second removal is a no-op");
}

#[test]
fn removing_a_node_cascades_to_incident_connectors_once() {
    let (mut model, n1, n2) = connector_base();
    let n3 = model.add_node(2.0, 0.0, 0.0);
    model.add_connector(n1, n2, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    model.add_connector(n2, n3, [2.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let survivor = model.add_connector(n1, n3, [3.0, 0.0, 0.0, 0.0, 0.0, 0.0]);

    let revision = model.revision();
    assert!(model.remove_node(n2));

    assert_eq!(
        model.connectors().len(),
        1,
        "only the non-incident link stays"
    );
    assert_eq!(model.connectors()[0].id, survivor);
    assert_eq!(
        model.revision(),
        revision + 1,
        "the cascade bumps the revision exactly once"
    );
}

#[test]
fn connector_validation_rejects_dangling_and_identical_ends() {
    let (mut model, n1, _) = connector_base();
    model
        .insert_connector(Connector::new(
            ConnectorId::new(1),
            n1,
            NodeId::new(42),
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
        .expect("insert");
    let errors = model.validate().expect_err("dangling end");
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::DanglingReference {
            source: EntityKind::Connector,
            field: "end",
            target: EntityKind::Node,
            ..
        }
    )));

    let (mut model, n1, _) = connector_base();
    model
        .insert_connector(Connector::new(
            ConnectorId::new(1),
            n1,
            n1,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
        .expect("insert");
    let errors = model.validate().expect_err("identical end nodes");
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::IdenticalConnectorEndNodes { connector, node } if *connector == ConnectorId::new(1) && *node == n1
    )));
}

#[test]
fn connector_validation_rejects_invalid_stiffness() {
    let (mut model, n1, n2) = connector_base();
    model
        .insert_connector(
            Connector::new(
                ConnectorId::new(1),
                n1,
                n2,
                [1.0, -2.0, f64::NAN, 0.0, 0.0, 0.0],
            )
            .with_ref_vec([0.0, f64::INFINITY, 1.0]),
        )
        .expect("insert");
    let errors = model.validate().expect_err("invalid stiffness/ref_vec");
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidConnector {
            field: "shear_y",
            ..
        }
    )));
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidConnector {
            field: "shear_z",
            ..
        }
    )));
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::InvalidConnector {
            field: "ref_vec.y",
            ..
        }
    )));

    let (mut model, n1, n2) = connector_base();
    model
        .insert_connector(Connector::new(ConnectorId::new(1), n1, n2, [0.0; 6]))
        .expect("insert");
    let errors = model.validate().expect_err("no stiffness");
    assert!(errors.iter().any(|error| matches!(
        error,
        ModelError::ZeroConnectorStiffness { connector } if *connector == ConnectorId::new(1)
    )));
}

#[test]
fn connector_ids_are_not_reused_after_removal() {
    let (mut model, n1, n2) = connector_base();
    let first = model.add_connector(n1, n2, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    assert!(model.remove_connector(first));
    let second = model.add_connector(n1, n2, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    assert_eq!(second.get(), first.get() + 1);
}

// ── Id-counter API (F2) ──────────────────────────────────────────────

#[test]
fn id_counters_survive_json_and_set_next_ids_does_not_bump_revision() {
    let mut model = sample_model();
    let mut counters = *model.next_ids();
    counters.next_story = 100;
    counters.next_node = 101;
    counters.next_material = 102;
    counters.next_section = 103;
    counters.next_member = 104;
    counters.next_connector = 105;
    counters.next_load_case = 106;
    counters.next_load_combination = 107;
    counters.next_load = 108;

    let revision = model.revision();
    model.set_next_ids(counters);
    assert_eq!(
        model.revision(),
        revision,
        "counters are not engineering data"
    );
    assert_eq!(*model.next_ids(), counters);

    let json = model.to_json().expect("serialise");
    let restored = Model::from_json(&json).expect("deserialise");
    assert_eq!(*restored.next_ids(), counters, "counters survive JSON");
    assert_eq!(restored.revision(), revision);
}

#[test]
fn set_next_ids_clamps_below_existing_ids() {
    let (mut model, _, n1, n2, material, section) = base();
    let member = model.add_member(n1, n2, section, material);
    let connector = model.add_connector(n1, n2, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let load = model.add_nodal_load(n1, case, [0.0; 6]);

    let mut stale = IdCounters::default();
    stale.next_story = 0;
    stale.next_node = 0;
    stale.next_material = 0;
    stale.next_section = 0;
    stale.next_member = 0;
    stale.next_connector = 0;
    stale.next_load_case = 0;
    stale.next_load_combination = 0;
    stale.next_load = 0;
    model.set_next_ids(stale);

    let counters = *model.next_ids();
    assert_eq!(counters.next_story, 2);
    assert_eq!(counters.next_node, n2.get() + 1);
    assert_eq!(counters.next_material, material.get() + 1);
    assert_eq!(counters.next_section, section.get() + 1);
    assert_eq!(counters.next_member, member.get() + 1);
    assert_eq!(counters.next_connector, connector.get() + 1);
    assert_eq!(counters.next_load_case, case.get() + 1);
    assert_eq!(counters.next_load_combination, 0);
    assert_eq!(counters.next_load, load.get() + 1);

    // A stale counter can never hand out a taken id.
    assert_eq!(
        model.add_member(n1, n2, section, material).get(),
        member.get() + 1
    );

    let mut empty = Model::new();
    empty.set_next_ids(stale);
    assert_eq!(
        empty.next_ids().next_node,
        0,
        "empty collections accept an application counter that starts at 0"
    );
}

// ── Envelope sources (schema v5, additive) ────────────────────────────

/// A model with two load cases and an envelope whose sources are set
/// verbatim (no validation), for exercising the validation rules.
fn envelope_fixture(
    sources: Vec<EnvelopeSource>,
) -> (Model, LoadCaseId, LoadCaseId, LoadCombinationId) {
    let mut model = Model::new();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let live = model.add_load_case("Live", LoadCaseKind::Live);
    let envelope = model.add_combination("ENV", CombinationKind::Envelope, Vec::new());
    model.edit_combination(envelope, |combination| {
        combination.envelope_sources = sources;
    });
    (model, dead, live, envelope)
}

#[test]
fn linear_combination_json_keeps_no_envelope_sources_key() {
    let mut model = Model::new();
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    let combination = model.add_combination("ULS", CombinationKind::Linear, vec![(case, 1.35)]);

    let json = model.to_json().expect("serialise");
    // Field order and formatting are unchanged from before envelope sources
    // existed: the key is skipped when the list is empty.
    assert!(
        json.contains(r#""id":1,"name":"ULS","kind":"linear","terms":[[1,1.35]]"#),
        "linear combination JSON must not change: {json}"
    );
    assert!(
        !json.contains("envelope_sources"),
        "an empty source list must be omitted: {json}"
    );

    let restored = Model::from_json(&json).expect("deserialise");
    let restored_combination = restored.load_combination(combination).unwrap();
    assert!(restored_combination.envelope_sources.is_empty());
    assert_eq!(restored_combination.terms, vec![(case, 1.35)]);
    assert_eq!(restored, model);
}

#[test]
fn envelope_sources_round_trip_in_order() {
    let mut model = Model::new();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let live = model.add_load_case("Live", LoadCaseKind::Live);
    let linear = model.add_combination(
        "1.35D+1.4L",
        CombinationKind::Linear,
        vec![(dead, 1.35), (live, 1.4)],
    );
    let envelope = model.add_combination("ENV", CombinationKind::Envelope, Vec::new());
    model.edit_combination(envelope, |combination| {
        combination.envelope_sources = vec![
            EnvelopeSource::Combination(linear),
            EnvelopeSource::Case(dead),
        ];
    });

    let json = model.to_json().expect("serialise");
    // Externally tagged, self-describing source JSON.
    assert!(
        json.contains(r#""envelope_sources":[{"combination":1},{"case":1}]"#),
        "source JSON shape: {json}"
    );

    let restored = Model::from_json(&json).expect("deserialise");
    let combination = restored.load_combination(envelope).unwrap();
    assert_eq!(
        combination.envelope_sources,
        vec![
            EnvelopeSource::Combination(linear),
            EnvelopeSource::Case(dead),
        ],
        "order is the envelope tie-break priority"
    );
    assert!(
        combination.terms.is_empty(),
        "an envelope carries sources, not terms"
    );
    assert_eq!(restored, model);
    restored
        .validate()
        .expect("a case + linear combination envelope is valid");
}

#[test]
fn pre_change_v5_document_loads_with_empty_envelope_sources() {
    // Written before `envelope_sources` existed: no such key anywhere. The
    // envelope's legacy factor-1 case list lives in `terms`.
    let json = r#"{
        "version": 5,
        "model": {
            "load_cases": [
                {"id": 1, "name": "DL", "kind": "dead"},
                {"id": 2, "name": "LL", "kind": "live"}
            ],
            "load_combinations": [
                {"id": 1, "name": "ULS", "kind": "linear", "terms": [[1, 1.35], [2, 1.4]]},
                {"id": 2, "name": "ENV", "kind": "envelope", "terms": [[1, 1.0], [2, 1.0]]}
            ]
        }
    }"#;

    let model = Model::from_json(json).expect("pre-change v5 must load");
    let linear = model.load_combination(LoadCombinationId::new(1)).unwrap();
    assert!(
        linear.envelope_sources.is_empty(),
        "a missing key is an empty list"
    );
    assert_eq!(linear.terms.len(), 2, "linear terms are untouched");

    // The legacy envelope shape is upgraded on read.
    let envelope = model.load_combination(LoadCombinationId::new(2)).unwrap();
    assert!(envelope.terms.is_empty());
    assert_eq!(
        envelope.envelope_sources,
        vec![
            EnvelopeSource::Case(LoadCaseId::new(1)),
            EnvelopeSource::Case(LoadCaseId::new(2)),
        ]
    );
    model.validate().expect("the upgraded document is valid");
}

#[test]
fn validation_rejects_an_envelope_without_sources() {
    let (model, _, _, envelope) = envelope_fixture(Vec::new());
    let errors = model.validate().expect_err("empty envelope is invalid");
    assert!(errors.contains(&ModelError::EnvelopeWithoutSources {
        combination: envelope,
    }));
}

#[test]
fn validation_rejects_a_duplicate_envelope_source() {
    let (model, dead, _, envelope) = envelope_fixture(Vec::new());
    let mut model = model;
    model.edit_combination(envelope, |combination| {
        combination.envelope_sources = vec![EnvelopeSource::Case(dead), EnvelopeSource::Case(dead)];
    });
    let errors = model.validate().expect_err("duplicate source is invalid");
    assert!(errors.contains(&ModelError::DuplicateEnvelopeSource {
        combination: envelope,
        source: EnvelopeSource::Case(dead),
    }));
}

#[test]
fn validation_rejects_a_dangling_envelope_case() {
    let missing = LoadCaseId::new(9001);
    let (model, _, _, envelope) = envelope_fixture(vec![EnvelopeSource::Case(missing)]);
    let errors = model.validate().expect_err("dangling case is invalid");
    assert!(errors.contains(&ModelError::DanglingReference {
        source: EntityKind::LoadCombination,
        source_id: envelope.get(),
        target: EntityKind::LoadCase,
        target_id: missing.get(),
        field: "envelope_sources",
    }));
}

#[test]
fn validation_rejects_a_dangling_envelope_combination() {
    let missing = LoadCombinationId::new(9002);
    let (model, _, _, envelope) = envelope_fixture(vec![EnvelopeSource::Combination(missing)]);
    let errors = model
        .validate()
        .expect_err("dangling combination is invalid");
    assert!(errors.contains(&ModelError::DanglingReference {
        source: EntityKind::LoadCombination,
        source_id: envelope.get(),
        target: EntityKind::LoadCombination,
        target_id: missing.get(),
        field: "envelope_sources",
    }));
}

#[test]
fn validation_rejects_a_nested_envelope_source() {
    let mut model = Model::new();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let inner = model.add_combination("ENV-INNER", CombinationKind::Envelope, Vec::new());
    model.edit_combination(inner, |combination| {
        combination.envelope_sources = vec![EnvelopeSource::Case(dead)];
    });
    let outer = model.add_combination("ENV-OUTER", CombinationKind::Envelope, Vec::new());
    model.edit_combination(outer, |combination| {
        combination.envelope_sources = vec![EnvelopeSource::Combination(inner)];
    });

    let errors = model.validate().expect_err("nested envelopes are invalid");
    assert!(errors.contains(&ModelError::NestedEnvelopeSource {
        combination: outer,
        nested: inner,
    }));
    assert!(
        !errors.contains(&ModelError::EnvelopeWithoutSources { combination: inner }),
        "the inner envelope itself is well formed: {errors:?}"
    );
}

#[test]
fn validation_rejects_a_self_referential_envelope() {
    let mut model = Model::new();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let envelope = LoadCombination::new_envelope(
        LoadCombinationId::new(7),
        "ENV-SELF",
        vec![
            EnvelopeSource::Case(dead),
            EnvelopeSource::Combination(LoadCombinationId::new(7)),
        ],
    );
    model.insert_combination(envelope).unwrap();

    let errors = model.validate().expect_err("a self-reference is invalid");
    assert!(errors.contains(&ModelError::SelfReferentialEnvelopeSource {
        combination: LoadCombinationId::new(7),
    }));
}

#[test]
fn validation_rejects_envelope_sources_on_a_linear_combination() {
    let mut model = Model::new();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let linear = model.add_combination("ULS", CombinationKind::Linear, vec![(dead, 1.35)]);
    model.edit_combination(linear, |combination| {
        combination.envelope_sources = vec![EnvelopeSource::Case(dead)];
    });

    let errors = model.validate().expect_err("mixed lists are invalid");
    assert!(errors.contains(&ModelError::EnvelopeSourcesOnLinear {
        combination: linear,
    }));
}

#[test]
fn validation_rejects_terms_on_an_envelope() {
    let mut model = Model::new();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let envelope = model.add_combination("ENV", CombinationKind::Envelope, vec![(dead, 1.0)]);
    model.edit_combination(envelope, |combination| {
        combination.envelope_sources = vec![EnvelopeSource::Case(dead)];
    });

    let errors = model.validate().expect_err("mixed lists are invalid");
    assert!(errors.contains(&ModelError::TermsOnEnvelope {
        combination: envelope,
    }));
}

#[test]
fn envelope_case_sources_count_as_using_a_load_case() {
    let mut model = Model::new();
    let dead = model.add_load_case("Dead", LoadCaseKind::Dead);
    let envelope = model.add_combination("ENV", CombinationKind::Envelope, Vec::new());
    model.edit_combination(envelope, |combination| {
        combination.envelope_sources = vec![EnvelopeSource::Case(dead)];
    });

    let report = model.validate_report();
    assert!(report.errors.is_empty(), "{:?}", report.errors);
    assert!(
        !report
            .warnings
            .iter()
            .any(|warning| matches!(warning, ModelError::UnusedLoadCase { .. })),
        "an envelope source is a real use: {:?}",
        report.warnings
    );
}

// ── Shells ─────────────────────────────────────────────────────────────

/// A flat 1 m × 1 m plate in the global XY plane, corners counter-clockwise
/// seen from `+Z`, plus one material.
fn plate() -> (Model, MaterialId, [NodeId; 4]) {
    let mut model = Model::new();
    let n0 = model.add_node(0.0, 0.0, 0.0);
    let n1 = model.add_node(1.0, 0.0, 0.0);
    let n2 = model.add_node(1.0, 1.0, 0.0);
    let n3 = model.add_node(0.0, 1.0, 0.0);
    let material = model.add_material("Steel", 210.0e9, 0.3, 7850.0);
    (model, material, [n0, n1, n2, n3])
}

#[test]
fn shell_serde_round_trip_and_pre_change_documents_load() {
    let (mut model, material, nodes) = plate();
    let case = model.add_load_case("Wind", LoadCaseKind::Wind);
    let shell = model.add_shell(nodes, material, 0.02);
    model.edit_shell(shell, |shell| {
        shell.shear_correction = 0.80;
        shell.name = Some("P1".to_string());
    });
    let load = model.add_shell_pressure(shell, case, -1500.0);
    assert_eq!(load, LoadId::new(1), "shell loads share the LoadId space");
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let json = model.to_json().expect("serialise");
    let restored = Model::from_json(&json).expect("deserialise");
    assert_eq!(restored, model, "shells and pressure loads round-trip");

    let shell = restored.shell(shell).expect("shell survives the trip");
    assert_eq!(shell.nodes, nodes, "node order is preserved");
    assert_eq!(shell.material, material);
    assert_eq!(shell.thickness, 0.02);
    assert_eq!(shell.shear_correction, 0.80);
    assert_eq!(shell.name.as_deref(), Some("P1"));
    assert_eq!(restored.shell_loads()[0].pressure, -1500.0);
    assert_eq!(restored.shell_loads()[0].case, case);

    // A pre-change document has neither a `shells` array nor a `shell` load
    // list. Remove both keys and check the document still loads.
    let mut legacy: Value = serde_json::from_str(&json).expect("json");
    legacy["model"]
        .as_object_mut()
        .expect("model object")
        .remove("shells");
    legacy["model"]["loads"]
        .as_object_mut()
        .expect("loads object")
        .remove("shell");
    let legacy = Model::from_json(&serde_json::to_string(&legacy).expect("json")).expect("load");
    assert!(legacy.shells().is_empty(), "absent shells default to empty");
    assert!(
        legacy.shell_loads().is_empty(),
        "absent loads default to empty"
    );
    assert_eq!(legacy.nodes(), model.nodes());
    assert_eq!(legacy.members(), model.members());
    assert_eq!(legacy.load_cases(), model.load_cases());
}

#[test]
fn shell_crud_and_ids_are_not_reused() {
    let (mut model, material, nodes) = plate();
    let id = model.add_shell(nodes, material, 0.02);
    assert_eq!(id, ShellId::new(1));
    assert_eq!(
        model.shell(id).expect("shell exists").shear_correction,
        DEFAULT_SHEAR_CORRECTION
    );

    let revision = model.revision();
    assert!(model.edit_shell(id, |shell| shell.thickness = 0.03));
    assert_eq!(model.revision(), revision + 1);
    assert_eq!(model.shell(id).expect("shell").thickness, 0.03);
    assert!(!model.edit_shell(ShellId::new(99), |_| {}));

    let duplicate = model
        .insert_shell(Shell::new(id, nodes, material, 0.02))
        .expect_err("duplicate shell id");
    assert_eq!(
        duplicate,
        ModelError::DuplicateId {
            entity: EntityKind::Shell,
            id: 1
        }
    );

    model
        .insert_shell(Shell::new(ShellId::new(7), nodes, material, 0.02))
        .expect("explicit id");
    assert_eq!(
        model.add_shell(nodes, material, 0.02).get(),
        8,
        "explicit inserts advance the counter"
    );

    let revision = model.revision();
    assert!(model.remove_shell(id));
    assert_eq!(model.revision(), revision + 1);
    assert!(model.shell(id).is_none());
    assert!(!model.remove_shell(id), "second removal is a no-op");
    assert_eq!(
        model.add_shell(nodes, material, 0.02).get(),
        9,
        "a removed shell id is never reused"
    );
    assert_eq!(model.revision(), revision + 2);
}

#[test]
fn shell_validation_rejects_bad_geometry_and_parameters() {
    let (mut model, material, nodes) = plate();

    // A well-formed shell is valid.
    let good = model.add_shell(nodes, material, 0.02);
    assert!(
        model.validate().is_ok(),
        "{:?}",
        model.validate_report().errors
    );

    // Duplicate corner.
    let repeated = model.add_shell([nodes[0], nodes[1], nodes[1], nodes[2]], material, 0.02);
    assert!(
        model
            .validate()
            .unwrap_err()
            .contains(&ModelError::DuplicateShellNode {
                shell: repeated,
                node: nodes[1],
            })
    );
    model.remove_shell(repeated);

    // Collinear nodes (zero area).
    let a = model.add_node(0.0, 2.0, 0.0);
    let b = model.add_node(1.0, 2.0, 0.0);
    let c = model.add_node(2.0, 2.0, 0.0);
    let d = model.add_node(3.0, 2.0, 0.0);
    let collinear = model.add_shell([a, b, c, d], material, 0.02);
    let errors = model.validate().expect_err("collinear quad");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::InvalidShellGeometry { shell, .. } if *shell == collinear
        )),
        "{errors:?}"
    );
    model.remove_shell(collinear);

    // Self-intersecting ("bow-tie") winding on a non-degenerate quad: the
    // crossed diagonals leave a non-zero shoelace area, so only the
    // segment-crossing test can reject it.
    let w0 = model.add_node(10.0, 0.0, 0.0);
    let w1 = model.add_node(13.0, 0.0, 0.0);
    let w2 = model.add_node(10.0, 1.0, 0.0);
    let w3 = model.add_node(11.0, 1.0, 0.0);
    let bowtie = model.add_shell([w0, w1, w2, w3], material, 0.02);
    let errors = model.validate().expect_err("self-intersecting quad");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::InvalidShellGeometry { message, .. }
                if message.contains("winds on itself")
        )),
        "{errors:?}"
    );
    model.remove_shell(bowtie);

    // Warped quad.
    let p0 = model.add_node(20.0, 0.0, 0.0);
    let p1 = model.add_node(21.0, 0.0, 0.0);
    let p2 = model.add_node(21.0, 1.0, 0.0);
    let p3 = model.add_node(20.0, 1.0, 0.1);
    let warped = model.add_shell([p0, p1, p2, p3], material, 0.02);
    let errors = model.validate().expect_err("warped quad");
    assert!(
        errors.iter().any(
            |error| matches!(error, ModelError::WarpedShell { shell, .. } if *shell == warped)
        ),
        "{errors:?}"
    );
    model.remove_shell(warped);

    // Thickness must be finite and positive; shear correction in (0, 1].
    for (property, set) in [
        (
            "thickness",
            Box::new(|shell: &mut Shell| shell.thickness = 0.0) as Box<dyn Fn(&mut Shell)>,
        ),
        (
            "thickness",
            Box::new(|shell: &mut Shell| shell.thickness = f64::NAN),
        ),
        (
            "shear_correction",
            Box::new(|shell: &mut Shell| shell.shear_correction = 0.0),
        ),
        (
            "shear_correction",
            Box::new(|shell: &mut Shell| shell.shear_correction = 1.5),
        ),
    ] {
        model.edit_shell(good, |shell| set(shell));
        let errors = model.validate().expect_err(property);
        assert!(
            errors.iter().any(|error| matches!(
                error,
                ModelError::InvalidShellProperty { shell, property: field, .. }
                    if *shell == good && *field == property
            )),
            "{property}: {errors:?}"
        );
    }
    model.edit_shell(good, |shell| {
        shell.thickness = 0.02;
        shell.shear_correction = DEFAULT_SHEAR_CORRECTION;
    });
    assert!(
        model.validate().is_ok(),
        "{:?}",
        model.validate_report().errors
    );

    // Missing material.
    let dangling_material = model.add_shell(nodes, MaterialId::new(999), 0.02);
    let errors = model.validate().expect_err("missing material");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::DanglingReference {
                target: EntityKind::Material,
                target_id,
                ..
            } if *target_id == 999
        )),
        "{errors:?}"
    );
    model.remove_shell(dangling_material);

    // Missing shell for a pressure load.
    let case = model.add_load_case("Wind", LoadCaseKind::Wind);
    let dangling_load = model.add_shell_pressure(ShellId::new(999), case, 1000.0);
    let errors = model.validate().expect_err("missing shell");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::DanglingReference {
                source: EntityKind::Load,
                source_id,
                target: EntityKind::Shell,
                ..
            } if *source_id == dangling_load.0
        )),
        "{errors:?}"
    );
    model.remove_shell_load(dangling_load);

    // A non-finite pressure is an InvalidLoad.
    let non_finite = model.add_shell_pressure(good, case, f64::INFINITY);
    let errors = model.validate().expect_err("non-finite pressure");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::InvalidLoad { load, field: "pressure", .. } if *load == non_finite
        )),
        "{errors:?}"
    );
    model.remove_shell_load(non_finite);
    assert!(
        model.validate().is_ok(),
        "{:?}",
        model.validate_report().errors
    );
}

/// Two quads sharing the edge 1–2 of a 2 m × 1 m strip, one material, one case.
fn shell_strip() -> (Model, MaterialId, LoadCaseId, [ShellId; 2]) {
    let mut model = Model::new();
    let n0 = model.add_node(0.0, 0.0, 0.0);
    let n1 = model.add_node(1.0, 0.0, 0.0);
    let n2 = model.add_node(1.0, 1.0, 0.0);
    let n3 = model.add_node(0.0, 1.0, 0.0);
    let n4 = model.add_node(2.0, 0.0, 0.0);
    let n5 = model.add_node(2.0, 1.0, 0.0);
    let material = model.add_material("Steel", 210.0e9, 0.3, 7850.0);
    let case = model.add_load_case("Wind", LoadCaseKind::Wind);
    let left = model.add_shell([n0, n1, n2, n3], material, 0.02);
    let right = model.add_shell([n1, n4, n5, n2], material, 0.02);
    (model, material, case, [left, right])
}

#[test]
fn shell_cascades_bump_the_revision_once() {
    let (mut model, material, case, [left, right]) = shell_strip();
    let left_load = model.add_shell_pressure(left, case, 900.0);
    let right_load = model.add_shell_pressure(right, case, -400.0);
    let nodal = model.add_nodal_load(NodeId::new(1), case, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    assert!(
        model.validate().is_ok(),
        "{:?}",
        model.validate_report().errors
    );

    // Shell removal prunes only that shell's loads.
    let revision = model.revision();
    assert!(model.remove_shell(left));
    assert_eq!(model.revision(), revision + 1, "one bump per mutation");
    assert!(model.shell_load(left_load).is_none());
    assert!(model.shell_load(right_load).is_some());
    assert!(
        model.nodal_load(nodal).is_some(),
        "other kinds are untouched"
    );

    // Material removal removes the remaining shell and its pressure load.
    let revision = model.revision();
    assert!(model.remove_material(material));
    assert_eq!(model.revision(), revision + 1, "one bump per mutation");
    assert!(model.shells().is_empty());
    assert!(model.shell_loads().is_empty(), "pressure loads cascade");
    assert!(model.shell_load(right_load).is_none());
    assert!(model.nodal_load(nodal).is_some());

    // Removing a load case prunes shell pressures (and nodal loads).
    let (mut model, _material, case, [shell, _]) = shell_strip();
    let load = model.add_shell_pressure(shell, case, 500.0);
    let revision = model.revision();
    assert!(model.remove_load_case(case));
    assert_eq!(model.revision(), revision + 1);
    assert!(model.shell_load(load).is_none());
    assert!(model.shell(shell).is_some(), "the shell itself stays");

    // Removing a shell load through the LoadId API.
    let case = model.add_load_case("Wind 2", LoadCaseKind::Wind);
    let load = model.add_shell_pressure(shell, case, 250.0);
    assert!(model.remove_shell_load(load));
    assert!(!model.remove_shell_load(load));
}

#[test]
fn removing_a_node_cascades_to_incident_shells_and_their_loads() {
    let (mut model, _material, case, _) = shell_strip();
    let n2 = NodeId::new(2);
    // Both strip shells use node 2, so removing it removes both.
    let left_load = model.add_shell_pressure(ShellId::new(1), case, 1000.0);
    let right_load = model.add_shell_pressure(ShellId::new(2), case, 1000.0);
    let revision = model.revision();
    assert!(model.remove_node(n2));
    assert_eq!(model.revision(), revision + 1);
    assert!(model.shells().is_empty(), "both shells touch node 2");
    assert!(model.shell_load(left_load).is_none());
    assert!(model.shell_load(right_load).is_none());
}

// ── Solid elements ───────────────────────────────────────────────────

/// Unit cube corners in the `Hex8` order: bottom face counter-clockwise,
/// then the top face in the same order.
fn cube_corners() -> [[f64; 3]; 8] {
    [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ]
}

/// Eight cube nodes, one material and one load case.
fn block() -> (Model, MaterialId, LoadCaseId, [NodeId; 8]) {
    let mut model = Model::new();
    let mut nodes = [NodeId::new(0); 8];
    for (index, corner) in cube_corners().iter().enumerate() {
        nodes[index] = model.add_node(corner[0], corner[1], corner[2]);
    }
    let material = model.add_material("Steel", 210.0e9, 0.3, 7850.0);
    let case = model.add_load_case("Dead", LoadCaseKind::Dead);
    (model, material, case, nodes)
}

#[test]
fn solid_serde_round_trip_and_pre_change_documents_load() {
    let (mut model, material, case, nodes) = block();
    // A Tet4 living inside the cube's corner (nodes 0, 1, 3, 4).
    let tet = model.add_solid_tet4([nodes[0], nodes[1], nodes[3], nodes[4]], material);
    model.edit_solid_tet4(tet, |solid| {
        solid.name = Some("T1".to_string());
    });
    let hex = model.add_solid_hex8(nodes, material);
    let tet_load = model.add_solid_load(tet, case, [0.0, 0.0, -2.0], 500.0);
    let hex_load = model.add_solid_load(hex, case, [0.0, -3.0, 0.0], -1200.0);
    // Direction is normalised on add.
    assert_eq!(
        model.solid_load(tet_load).expect("load").direction,
        [0.0, 0.0, -1.0]
    );
    assert!((model.solid_load(hex_load).expect("load").direction[1] + 1.0).abs() < 1e-12);
    assert!(
        model.validate().is_ok(),
        "{:?}",
        model.validate_report().errors
    );

    let json = model.to_json().expect("serialise");
    let restored = Model::from_json(&json).expect("deserialise");
    assert_eq!(restored, model, "solids and body loads round-trip");

    let tet = restored.solid_tet4(tet).expect("tet survives");
    assert_eq!(tet.nodes, [nodes[0], nodes[1], nodes[3], nodes[4]]);
    assert_eq!(tet.material, material);
    assert_eq!(tet.name.as_deref(), Some("T1"));
    let hex = restored.solid_hex8(hex).expect("hex survives");
    assert_eq!(hex.nodes, nodes, "node order is preserved");
    assert_eq!(restored.solid_loads().len(), 2);
    assert_eq!(
        restored.solid_load(tet_load).expect("load").magnitude,
        500.0
    );
    assert_eq!(
        restored.solid_load(hex_load).expect("load").magnitude,
        -1200.0
    );

    // A pre-change document has no solid collections and no solid load list.
    let mut legacy: Value = serde_json::from_str(&json).expect("json");
    legacy["model"]
        .as_object_mut()
        .expect("model object")
        .remove("solid_tet4");
    legacy["model"]
        .as_object_mut()
        .expect("model object")
        .remove("solid_hex8");
    legacy["model"]["loads"]
        .as_object_mut()
        .expect("loads object")
        .remove("solid");
    let legacy = Model::from_json(&serde_json::to_string(&legacy).expect("json")).expect("load");
    assert!(
        legacy.solid_tet4s().is_empty(),
        "absent tet4s default to empty"
    );
    assert!(
        legacy.solid_hex8s().is_empty(),
        "absent hex8s default to empty"
    );
    assert!(
        legacy.solid_loads().is_empty(),
        "absent loads default to empty"
    );
    assert_eq!(legacy.nodes(), model.nodes());
    assert_eq!(legacy.materials(), model.materials());
    assert_eq!(legacy.load_cases(), model.load_cases());
}

#[test]
fn solid_crud_and_ids_are_not_reused() {
    let (mut model, material, _case, nodes) = block();
    let tet = model.add_solid_tet4([nodes[0], nodes[1], nodes[3], nodes[4]], material);
    assert_eq!(tet, SolidId::new(1));
    let hex = model.add_solid_hex8(nodes, material);
    assert_eq!(hex, SolidId::new(2), "both kinds share one counter");

    let revision = model.revision();
    assert!(model.edit_solid_tet4(tet, |solid| solid.name = Some("T".into())));
    assert_eq!(model.revision(), revision + 1);
    assert!(model.edit_solid_hex8(hex, |solid| solid.name = Some("H".into())));
    assert_eq!(model.revision(), revision + 2);
    assert!(!model.edit_solid_tet4(SolidId::new(99), |_| {}));
    assert!(!model.edit_solid_hex8(SolidId::new(99), |_| {}));

    // Duplicate ids are refused across kinds (one shared id space).
    let duplicate = model
        .insert_solid_hex8(SolidHex8::new(tet, nodes, material))
        .expect_err("duplicate solid id across kinds");
    assert_eq!(
        duplicate,
        ModelError::DuplicateId {
            entity: EntityKind::Solid,
            id: 1
        }
    );
    let duplicate = model
        .insert_solid_tet4(SolidTet4::new(
            hex,
            [nodes[0], nodes[1], nodes[3], nodes[4]],
            material,
        ))
        .expect_err("duplicate solid id across kinds");
    assert_eq!(
        duplicate,
        ModelError::DuplicateId {
            entity: EntityKind::Solid,
            id: 2
        }
    );

    model
        .insert_solid_hex8(SolidHex8::new(SolidId::new(7), nodes, material))
        .expect("explicit id");
    assert_eq!(
        model
            .add_solid_tet4([nodes[0], nodes[1], nodes[3], nodes[4]], material)
            .get(),
        8,
        "explicit inserts advance the shared counter"
    );

    let revision = model.revision();
    assert!(model.remove_solid_tet4(tet));
    assert_eq!(model.revision(), revision + 1);
    assert!(model.solid_tet4(tet).is_none());
    assert!(!model.remove_solid_tet4(tet), "second removal is a no-op");
    assert!(
        !model.remove_solid_hex8(tet),
        "the other kind does not hold it"
    );
    assert_eq!(
        model.add_solid_hex8(nodes, material).get(),
        9,
        "a removed solid id is never reused"
    );
    assert_eq!(model.revision(), revision + 2);
}

#[test]
fn solid_validation_rejects_bad_geometry_and_references() {
    let (mut model, material, case, nodes) = block();

    // A well-formed pair is valid (and a solid-only material is "used").
    let tet = model.add_solid_tet4([nodes[0], nodes[1], nodes[3], nodes[4]], material);
    let hex = model.add_solid_hex8(nodes, material);
    assert!(model.has_solid(tet) && model.has_solid(hex));
    assert!(
        model.validate().is_ok(),
        "{:?}",
        model.validate_report().errors
    );
    assert!(
        model
            .validate_report()
            .warnings
            .iter()
            .all(|warning| !matches!(warning, ModelError::UnusedMaterial { .. })),
        "a material used only by solids is not unused"
    );

    // Duplicate node (Tet4 and Hex8).
    let repeated_tet = model.add_solid_tet4([nodes[0], nodes[1], nodes[1], nodes[4]], material);
    let repeated_hex = model.add_solid_hex8(
        [
            nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[0],
        ],
        material,
    );
    let errors = model.validate().expect_err("duplicate nodes");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::DuplicateSolidNode { solid, node } if *solid == repeated_tet && *node == nodes[1]
        )),
        "{errors:?}"
    );
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::DuplicateSolidNode { solid, node } if *solid == repeated_hex && *node == nodes[0]
        )),
        "{errors:?}"
    );
    model.remove_solid_tet4(repeated_tet);
    model.remove_solid_hex8(repeated_hex);

    // Degenerate Tet4: four collinear nodes (zero volume).
    let line: Vec<NodeId> = (0..4)
        .map(|index| model.add_node(index as f64, 0.0, 0.0))
        .collect();
    let flat = model.add_solid_tet4([line[0], line[1], line[2], line[3]], material);
    // Inverted Tet4: swapping two nodes negates the signed volume.
    let inverted = model.add_solid_tet4([nodes[1], nodes[0], nodes[3], nodes[4]], material);
    let errors = model.validate().expect_err("degenerate and inverted tets");
    for (solid, label) in [(flat, "flat"), (inverted, "inverted")] {
        assert!(
            errors.iter().any(|error| matches!(
                error,
                ModelError::InvalidSolidGeometry { solid: bad, .. } if *bad == solid
            )),
            "{label} Tet4 must be rejected: {errors:?}"
        );
    }
    model.remove_solid_tet4(flat);
    model.remove_solid_tet4(inverted);

    // A coplanar (zero-volume) Hex8 with eight distinct nodes.
    let mut coplanar = [NodeId::new(0); 8];
    for (index, (x, y)) in [
        (0.0, 0.0),
        (1.0, 0.0),
        (2.0, 0.0),
        (3.0, 0.0),
        (0.0, 1.0),
        (1.0, 1.0),
        (2.0, 1.0),
        (3.0, 1.0),
    ]
    .into_iter()
    .enumerate()
    {
        coplanar[index] = model.add_node(x, y, 0.0);
    }
    let flat_hex = model.add_solid_hex8(coplanar, material);
    let errors = model.validate().expect_err("coplanar Hex8");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::InvalidSolidGeometry { solid, .. } if *solid == flat_hex
        )),
        "{errors:?}"
    );
    model.remove_solid_hex8(flat_hex);

    // Dangling node and material references are reported, not panicked on.
    model
        .insert_solid_tet4(SolidTet4::new(
            SolidId::new(900),
            [nodes[0], nodes[1], nodes[3], NodeId::new(999)],
            material,
        ))
        .expect("explicit insert");
    model
        .insert_solid_tet4(SolidTet4::new(
            SolidId::new(901),
            [nodes[0], nodes[1], nodes[3], nodes[4]],
            MaterialId::new(999),
        ))
        .expect("explicit insert");
    // The two kinds share one SolidId space, so an id is unique across kinds.
    assert!(matches!(
        model.insert_solid_hex8(SolidHex8::new(SolidId::new(900), nodes, material)),
        Err(ModelError::DuplicateId {
            entity: EntityKind::Solid,
            id: 900
        })
    ));
    let errors = model.validate().expect_err("dangling solid references");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::DanglingReference {
                source: EntityKind::Solid,
                target: EntityKind::Node,
                target_id: 999,
                ..
            }
        )),
        "{errors:?}"
    );
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::DanglingReference {
                source: EntityKind::Solid,
                target: EntityKind::Material,
                target_id: 999,
                ..
            }
        )),
        "{errors:?}"
    );
    model.remove_solid_tet4(SolidId::new(900));
    model.remove_solid_tet4(SolidId::new(901));

    // Body-load validation: missing solid, missing case and zero direction.
    let dangling_load = model.add_solid_load(SolidId::new(999), case, [0.0, 0.0, -1.0], 10.0);
    let dangling_case_load =
        model.add_solid_load(tet, LoadCaseId::new(999), [0.0, 0.0, -1.0], 10.0);
    let zero_load = model.add_solid_load(tet, case, [0.0, 0.0, 0.0], 10.0);
    let errors = model.validate().expect_err("bad body loads");
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::DanglingReference {
                source: EntityKind::Load,
                source_id,
                target: EntityKind::Solid,
                target_id: 999,
                ..
            } if *source_id == dangling_load.get()
        )),
        "{errors:?}"
    );
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::DanglingReference {
                source: EntityKind::Load,
                source_id,
                target: EntityKind::LoadCase,
                target_id: 999,
                ..
            } if *source_id == dangling_case_load.get()
        )),
        "{errors:?}"
    );
    assert!(
        errors.iter().any(|error| matches!(
            error,
            ModelError::ZeroSolidLoadDirection { load } if *load == zero_load
        )),
        "{errors:?}"
    );
}
