use structural_analysis::{
    Axle, Dof3D, FrameModel3D, FrameSection3D, Lane, MovingLoad, Vehicle, influence_line,
};

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-2, 1e-4, 2e-4, 3e-4).unwrap()
}

fn cantilever() -> (FrameModel3D, usize, Vec<usize>) {
    let mut model = FrameModel3D::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(4.0, 0.0, 0.0).unwrap();
    let m = model
        .add_member(a, b, section(), [0.0, 0.0, 1.0])
        .unwrap();
    model.fix_node(a).unwrap();
    (model, a, vec![m])
}

fn cantilever_4seg() -> (FrameModel3D, usize, Vec<usize>) {
    let mut model = FrameModel3D::new();
    let nodes: Vec<usize> = (0..=4)
        .map(|i| model.add_node(i as f64, 0.0, 0.0).unwrap())
        .collect();
    let members = (0..4)
        .map(|i| {
            model
                .add_member(nodes[i], nodes[i + 1], section(), [0.0, 0.0, 1.0])
                .unwrap()
        })
        .collect();
    model.fix_node(nodes[0]).unwrap();
    (model, nodes[0], members)
}

#[test]
fn influence_line_is_linear_for_a_cantilever() {
    let (model, base, members) = cantilever_4seg();
    let lane = Lane::from_members(&model, &members).unwrap();
    assert!((lane.length() - 4.0).abs() < 1e-12);

    let samples = influence_line(&model, lane, [0.0, 0.0, -1.0], 1.0, |r| {
        r.reaction(base, Dof3D::Ry).unwrap().abs()
    })
    .unwrap();

    assert_eq!(samples.len(), 5);
    for (i, s) in samples.iter().enumerate() {
        assert!((s.position - i as f64).abs() < 1e-9);
        assert!(
            (s.value - i as f64).abs() < 1e-6,
            "base moment at position {} should be {} but was {}",
            s.position,
            i,
            s.value
        );
    }
}

#[test]
fn segment_lookup_maps_arc_length_to_member() {
    let (model, _, members) = cantilever_4seg();
    let lane = Lane::from_members(&model, &members).unwrap();

    assert_eq!(lane.segment_at(-0.1), None);
    assert_eq!(lane.segment_at(4.1), None);
    assert_eq!(lane.segment_at(0.5), Some((members[0], 0.5)));
    assert_eq!(lane.segment_at(1.0), Some((members[0], 1.0)));
    assert_eq!(lane.segment_at(2.5), Some((members[2], 0.5)));
    assert_eq!(lane.segment_at(4.0), Some((members[3], 1.0)));
}

#[test]
fn two_axle_vehicle_envelope_matches_statics() {
    let (model, base, members) = cantilever();
    let lane = Lane::from_members(&model, &members).unwrap();

    let vehicle = Vehicle::new(vec![
        Axle::new(0.0, 10.0).unwrap(),
        Axle::new(3.0, 20.0).unwrap(),
    ])
    .unwrap();
    assert!((vehicle.total_load() - 30.0).abs() < 1e-12);
    assert!((vehicle.max_offset() - 3.0).abs() < 1e-12);

    let moving = MovingLoad::new(lane, vehicle, [0.0, 0.0, -1.0]).unwrap();
    let env = moving
        .envelope(&model, 0.1, |r| r.reaction(base, Dof3D::Ry).unwrap().abs())
        .unwrap();

    let mx = env.max().unwrap();
    assert!((mx.position - 1.0).abs() < 1e-9);
    assert!((mx.value - 90.0).abs() < 1e-6, "max = {}", mx.value);

    assert!(env.min().unwrap().value <= 12.0);
    assert_eq!(env.len(), 41);
}

#[test]
fn positions_include_both_endpoints() {
    let (model, _, members) = cantilever();
    let lane = Lane::from_members(&model, &members).unwrap();
    let vehicle = Vehicle::new(vec![Axle::new(0.0, 1.0).unwrap()]).unwrap();
    let moving = MovingLoad::new(lane, vehicle, [0.0, 0.0, -1.0]).unwrap();

    let p = moving.positions(1.5).unwrap();
    assert_eq!(p.len(), 4);
    assert!((p[0] - 0.0).abs() < 1e-12);
    assert!((p[1] - 1.5).abs() < 1e-12);
    assert!((p[2] - 3.0).abs() < 1e-12);
    assert!((p[3] - 4.0).abs() < 1e-12);
}

#[test]
fn lane_and_load_validation() {
    let (model, base, members) = cantilever();
    let lane = Lane::from_members(&model, &members).unwrap();

    // Empty lane.
    assert!(Lane::from_members(&model, &[]).is_err());
    // Out-of-bounds member.
    assert!(Lane::from_members(&model, &[99]).is_err());

    // Disconnected chain.
    let mut disc = FrameModel3D::new();
    let a = disc.add_node(0.0, 0.0, 0.0).unwrap();
    let b = disc.add_node(4.0, 0.0, 0.0).unwrap();
    let c = disc.add_node(0.0, 1.0, 0.0).unwrap();
    let d = disc.add_node(4.0, 1.0, 0.0).unwrap();
    let m0 = disc.add_member(a, b, section(), [0.0, 0.0, 1.0]).unwrap();
    let m1 = disc.add_member(c, d, section(), [0.0, 0.0, 1.0]).unwrap();
    assert!(Lane::from_members(&disc, &[m0, m1]).is_err());

    // Non-collinear chain.
    let mut bent = FrameModel3D::new();
    let p0 = bent.add_node(0.0, 0.0, 0.0).unwrap();
    let p1 = bent.add_node(4.0, 0.0, 0.0).unwrap();
    let p2 = bent.add_node(4.0, 0.0, 3.0).unwrap();
    let n0 = bent.add_member(p0, p1, section(), [0.0, 0.0, 1.0]).unwrap();
    let n1 = bent.add_member(p1, p2, section(), [1.0, 0.0, 0.0]).unwrap();
    assert!(Lane::from_members(&bent, &[n0, n1]).is_err());

    // Axle / vehicle validation.
    assert!(Axle::new(-1.0, 1.0).is_err());
    assert!(Axle::new(0.0, f64::NAN).is_err());
    assert!(Vehicle::new(vec![]).is_err());

    // Direction / step validation.
    let vehicle = Vehicle::new(vec![Axle::new(0.0, 1.0).unwrap()]).unwrap();
    assert!(MovingLoad::new(lane.clone(), vehicle.clone(), [0.0, 0.0, 0.0]).is_err());
    assert!(MovingLoad::new(lane.clone(), vehicle.clone(), [f64::NAN, 0.0, 0.0]).is_err());

    let moving = MovingLoad::new(lane, vehicle, [0.0, 0.0, -1.0]).unwrap();
    assert!(moving.positions(0.0).is_err());
    assert!(moving.positions(-1.0).is_err());

    let mut m = model;
    assert!(moving.apply_at(&mut m, f64::NAN).is_err());
    let _ = base;
}
