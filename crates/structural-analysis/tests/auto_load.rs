use structural_analysis::{
    Dof3D, FrameModel3D, FrameSection3D, GlobalAxis, SeismicCode, SeismicLoad, Story, WindLoad,
    WindStory, apply_lateral_forces, apply_story_forces,
};

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-2, 1e-4, 2e-4, 3e-4).unwrap()
}

// ---------------------------------------------------------------------------
// Seismic
// ---------------------------------------------------------------------------

#[test]
fn asce_base_shear_and_distribution() {
    let stories = vec![
        Story::new(3.0, 1.0e6).unwrap(),
        Story::new(6.0, 1.0e6).unwrap(),
    ];
    let seismic = SeismicLoad::new(
        stories,
        0.4,
        1.0,
        8.0,
        SeismicCode::Asce7 {
            sds: 1.0,
            sd1: None,
        },
    );
    seismic.validate().unwrap();

    assert!((seismic.response_coefficient() - 0.125).abs() < 1e-12);
    assert!((seismic.base_shear() - 250_000.0).abs() < 1e-6);

    let f = seismic.story_forces();
    assert_eq!(f.len(), 2);
    assert!((f[0] - 83_333.333_333).abs() < 1e-3);
    assert!((f[1] - 166_666.666_667).abs() < 1e-3);
    assert!((f.iter().sum::<f64>() - seismic.base_shear()).abs() < 1e-6);
}

#[test]
fn asce_period_dependent_cap() {
    let stories = vec![
        Story::new(3.0, 1.0e6).unwrap(),
        Story::new(6.0, 1.0e6).unwrap(),
    ];
    let seismic = SeismicLoad::new(
        stories,
        2.0,
        1.0,
        8.0,
        SeismicCode::Asce7 {
            sds: 1.0,
            sd1: Some(0.8),
        },
    );
    assert!((seismic.response_coefficient() - 0.05).abs() < 1e-12);
    assert!((seismic.base_shear() - 100_000.0).abs() < 1e-6);

    let f = seismic.story_forces();
    assert!(f[1] > f[0]);
    assert!((f.iter().sum::<f64>() - seismic.base_shear()).abs() < 1e-6);
}

#[test]
fn gb_base_shear_and_distribution() {
    let stories = vec![
        Story::new(3.0, 1.0e6).unwrap(),
        Story::new(6.0, 1.0e6).unwrap(),
    ];
    let seismic = SeismicLoad::new(
        stories,
        0.4,
        1.0,
        1.0,
        SeismicCode::Gb50011 { alpha1: 0.08 },
    );
    assert!((seismic.effective_weight() - 1.7e6).abs() < 1e-6);
    assert!((seismic.base_shear() - 136_000.0).abs() < 1e-6);

    let f = seismic.story_forces();
    assert!((f[0] - 45_333.333_333).abs() < 1e-3);
    assert!((f[1] - 90_666.666_667).abs() < 1e-3);
}

#[test]
fn distribution_exponent_is_interpolated() {
    let mk = |t: f64| {
        SeismicLoad::new(
            vec![Story::new(3.0, 1.0).unwrap()],
            t,
            1.0,
            8.0,
            SeismicCode::Asce7 {
                sds: 1.0,
                sd1: None,
            },
        )
        .distribution_exponent()
    };
    assert!((mk(0.3) - 1.0).abs() < 1e-12);
    assert!((mk(0.5) - 1.0).abs() < 1e-12);
    assert!((mk(1.5) - 1.5).abs() < 1e-12);
    assert!((mk(2.5) - 2.0).abs() < 1e-12);
    assert!((mk(4.0) - 2.0).abs() < 1e-12);
}

// ---------------------------------------------------------------------------
// Wind
// ---------------------------------------------------------------------------

#[test]
fn wind_reference_pressure_and_forces() {
    let stories = vec![
        WindStory::new(1.0, 20.0).unwrap(),
        WindStory::new(1.2, 20.0).unwrap(),
    ];
    let wind = WindLoad::new(stories, 30.0, 1.25, 1.3);
    wind.validate().unwrap();

    assert!((wind.reference_pressure() - 562.5).abs() < 1e-9);

    let f = wind.story_forces();
    assert!((f[0] - 14_625.0).abs() < 1e-6);
    assert!((f[1] - 17_550.0).abs() < 1e-6);
    assert!((wind.base_shear() - 32_175.0).abs() < 1e-6);
}

// ---------------------------------------------------------------------------
// Application to a model
// ---------------------------------------------------------------------------

#[test]
fn applied_story_forces_reach_equilibrium() {
    let mut model = FrameModel3D::new();
    let base = model.add_node(0.0, 0.0, 0.0).unwrap();
    let mid = model.add_node(0.0, 0.0, 3.0).unwrap();
    let top = model.add_node(0.0, 0.0, 6.0).unwrap();
    model
        .add_member(base, mid, section(), [1.0, 0.0, 0.0])
        .unwrap();
    model
        .add_member(mid, top, section(), [1.0, 0.0, 0.0])
        .unwrap();
    model.fix_node(base).unwrap();

    let total =
        apply_story_forces(&mut model, &[1, 2], &[50_000.0, 75_000.0], GlobalAxis::X).unwrap();
    assert!((total - 125_000.0).abs() < 1e-9);

    let result = model.solve().unwrap();
    let rxn = result.reaction(base, Dof3D::Ux).unwrap();
    assert!(
        (rxn + total).abs() < 1.0,
        "base reaction {rxn} should oppose {total}"
    );
    assert!(result.displacement(top, Dof3D::Ux).unwrap() > 0.0);
}

#[test]
fn apply_helpers_validate_inputs() {
    let mut model = FrameModel3D::new();
    let n = model.add_node(0.0, 0.0, 0.0).unwrap();
    model.fix_node(n).unwrap();

    assert!(apply_lateral_forces(&mut model, &[(9, 1.0)], GlobalAxis::X).is_err());
    assert!(apply_lateral_forces(&mut model, &[(0, f64::NAN)], GlobalAxis::X).is_err());
    assert!(apply_story_forces(&mut model, &[0, 0], &[1.0], GlobalAxis::Y).is_err());
}

// ---------------------------------------------------------------------------
// Validation
// ---------------------------------------------------------------------------

#[test]
fn load_validation_errors() {
    assert!(Story::new(-1.0, 1.0).is_err());
    assert!(Story::new(1.0, -1.0).is_err());
    assert!(WindStory::new(-1.0, 1.0).is_err());
    assert!(WindStory::new(1.0, -1.0).is_err());

    let empty = SeismicLoad::new(
        vec![],
        1.0,
        1.0,
        8.0,
        SeismicCode::Asce7 {
            sds: 1.0,
            sd1: None,
        },
    );
    assert!(empty.validate().is_err());

    let bad_period = SeismicLoad::new(
        vec![Story::new(3.0, 1.0).unwrap()],
        -1.0,
        1.0,
        8.0,
        SeismicCode::Asce7 {
            sds: 1.0,
            sd1: None,
        },
    );
    assert!(bad_period.validate().is_err());

    let bad_i = SeismicLoad::new(
        vec![Story::new(3.0, 1.0).unwrap()],
        1.0,
        0.0,
        8.0,
        SeismicCode::Asce7 {
            sds: 1.0,
            sd1: None,
        },
    );
    assert!(bad_i.validate().is_err());

    let bad_r = SeismicLoad::new(
        vec![Story::new(3.0, 1.0).unwrap()],
        1.0,
        1.0,
        -8.0,
        SeismicCode::Gb50011 { alpha1: 0.1 },
    );
    assert!(bad_r.validate().is_err());

    assert!(WindLoad::new(vec![], 30.0, 1.25, 1.3).validate().is_err());
    assert!(
        WindLoad::new(vec![WindStory::new(1.0, 10.0).unwrap()], -1.0, 1.25, 1.3)
            .validate()
            .is_err()
    );
}
