//! Y-up side of the Z-up conversion evidence (see `zup_common/mod.rs`).
//!
//! Compiled and run **only in the last Y-up build** (`afee0c0`): it builds
//! the demo models in the Y-up frame, writes each as an (old, format v4)
//! project file `<name>.json` and dumps its results to `<name>.res`.
//! `#[ignore]`d; run with
//! `NX_ZUP_DIR=<dir> cargo test --release -p structural-model --test zup_old_dump -- --ignored`.

mod zup_common;

use structural_analysis::frame3d::Dof3D;
use structural_model::EditModel;
use structural_model::boundary::{
    ElasticLink, EndOffset, GeneralSpring, NodeAxes, OffsetCoord, PointSpring, RigidLink,
};
use structural_model::dynamics::{
    BucklingControl, BucklingTerm, DirCombination, EigenControl, Gb50011Params, ModalRule, RsCase,
    SpectrumFunction, SpectrumSource, gb50011_curve,
};
use structural_model::edit_model::{LoadCaseId, NodalLoadSpec, NodeId, SupportSpec};
use structural_model::loads::{LoadDir, NodalMass, SpecifiedDisplacement, TrapezoidLoad};

fn dynamics_controls(m: &mut EditModel, masses: &[(u32, [f64; 6])], rs_dirs: [f64; 3]) {
    let gb = Gb50011Params::default();
    m.edit_loads(|l| {
        for (n, mm) in masses {
            l.masses.push(NodalMass { node: *n, m: *mm });
        }
        let a = &mut l.analysis;
        a.eigen = Some(EigenControl {
            n_modes: 8,
            ..Default::default()
        });
        a.buckling = Some(BucklingControl {
            n_modes: 3,
            positive_only: true,
            terms: vec![BucklingTerm {
                case: 0,
                factor: 1.0,
                constant: false,
            }],
        });
        a.spectra.push(SpectrumFunction {
            id: 1,
            name: "GB".into(),
            points: gb50011_curve(&gb),
            damping: 0.05,
            source: SpectrumSource::Gb50011(gb),
        });
        a.rs_cases.push(RsCase {
            id: 1,
            name: "RS".into(),
            function: 1,
            dirs: rs_dirs,
            scale: 1.0,
            method: ModalRule::Cqc,
            dir_combination: DirCombination::Srss,
        });
    })
    .unwrap();
}

/// P6 frame with storey loads, masses, eigen / buckling / spectrum (Y-up).
fn p6() -> EditModel {
    let (mut m, tops) = structural_model::dynamics::p6_demo_frame();
    m.set_case_self_weight(LoadCaseId(0), true).unwrap();
    for &n in &tops {
        m.set_nodal_load(
            NodeId(n),
            NodalLoadSpec::new(0.0, -400.0e3, 0.0, 0.0, 0.0, 0.0),
        )
        .unwrap();
    }
    let masses: Vec<_> = tops
        .iter()
        .map(|&n| (n, [8000.0, 0.0, 8000.0, 0.0, 0.0, 0.0]))
        .collect();
    dynamics_controls(&mut m, &masses, [1.0, 0.0, 0.0]);
    m
}

/// Small frame exercising every stored direction (Y-up frame): node local
/// axes under a support, point + general springs, elastic and rigid links,
/// global end offsets, settlements, GlobalY / GlobalZ / local trapezoids,
/// nodal moments, masses with all six terms and an oblique spectrum.
fn misc() -> EditModel {
    let mut m = EditModel::new();
    let p = [
        [0.0, 0.0, 0.0],
        [0.0, 4.0, 0.0],
        [6.0, 4.0, 0.0],
        [6.0, 0.0, 0.0],
        [6.0, 4.0, 5.0],
        [0.0, 4.0, 5.0],
        [0.0, 4.0, 8.0],
        [6.5, 4.2, 0.3],
    ];
    let n: Vec<NodeId> = p
        .iter()
        .map(|q| m.add_node(q[0], q[1], q[2]).unwrap())
        .collect();
    let col0 = m.add_member(n[0], n[1]).unwrap();
    let beam = m.add_member(n[1], n[2]).unwrap();
    let _col3 = m.add_member(n[3], n[2]).unwrap();
    let b24 = m.add_member(n[2], n[4]).unwrap();
    let b45 = m.add_member(n[4], n[5]).unwrap();
    let b15 = m.add_member(n[1], n[5]).unwrap();
    m.set_member_ref_vec(b15, [0.2, 1.0, 0.1]).unwrap();
    m.set_member_ref_vec(col0, [0.0, 0.3, 1.0]).unwrap();
    m.set_support(n[0], SupportSpec::fixed()).unwrap();
    m.set_support(
        n[3],
        SupportSpec::custom([Some(0.0), Some(0.0), None, Some(0.0), None, Some(0.0)]),
    )
    .unwrap();
    m.set_support(n[6], SupportSpec::fixed()).unwrap();
    let u = |i: usize| n[i].0;
    m.edit_boundary(|b| {
        b.node_axes.push(NodeAxes {
            node: u(3),
            angles_deg: [10.0, 25.0, 5.0],
        });
        b.point_springs.push(PointSpring {
            node: u(5),
            k: [1e7, 2e7, 3e7, 1e6, 2e6, 3e6],
            kind: Default::default(),
        });
        let mut k = [[0.0; 6]; 6];
        for (i, row) in k.iter_mut().enumerate() {
            row[i] = 1e7 * (i + 1) as f64;
        }
        k[0][1] = 2e6;
        k[1][0] = 2e6;
        k[1][2] = -1.5e6;
        k[2][1] = -1.5e6;
        k[0][5] = 3e5;
        k[5][0] = 3e5;
        b.general_springs.push(GeneralSpring {
            node: u(4),
            k,
            kind: Default::default(),
        });
        b.elastic_links.push(ElasticLink {
            id: 1,
            node_i: u(5),
            node_j: u(6),
            k: [1e8, 2e7, 3e7, 1e5, 2e5, 3e5],
            ref_vec: [0.0, 1.0, 0.3],
            kind: Default::default(),
        });
        b.rigid_links.push(RigidLink {
            master: u(2),
            slaves: vec![u(7)],
            dofs: [true; 6],
        });
        b.end_offsets.push(EndOffset {
            member: beam.0,
            coord: OffsetCoord::Global,
            i: [0.2, 0.0, 0.0],
            j: [-0.3, 0.1, 0.0],
        });
    })
    .unwrap();
    m.set_case_self_weight(LoadCaseId(0), true).unwrap();
    m.set_nodal_load(n[2], NodalLoadSpec::new(1e3, -5e3, 2e3, 1e2, -3e2, 4e2))
        .unwrap();
    m.set_nodal_load(n[7], NodalLoadSpec::new(-2e3, 1e3, 3e3, 0.0, 0.0, 0.0))
        .unwrap();
    m.edit_loads(|l| {
        let tz = |member: u32, dir, q1, q2| TrapezoidLoad {
            case: 0,
            member,
            dir,
            xi1: 0.1,
            xi2: 0.9,
            q1,
            q2,
            projected: false,
        };
        l.trapezoids.push(tz(beam.0, LoadDir::GlobalY, -2e3, -4e3));
        l.trapezoids.push(tz(b45.0, LoadDir::GlobalZ, 1e3, 1.5e3));
        l.trapezoids.push(tz(b24.0, LoadDir::LocalY, 7e2, -3e2));
        l.trapezoids.push(tz(b15.0, LoadDir::GlobalX, 5e2, 5e2));
        l.settlements.push(SpecifiedDisplacement {
            case: 0,
            node: u(0),
            disp: [None, Some(-0.002), Some(0.001), Some(1e-4), None, None],
        });
    })
    .unwrap();
    let _ = Dof3D::Ux;
    dynamics_controls(
        &mut m,
        &[
            (u(2), [1000.0, 2000.0, 3000.0, 10.0, 20.0, 30.0]),
            (u(4), [1500.0, 1500.0, 2500.0, 5.0, 7.0, 9.0]),
        ],
        [0.3, 0.5, 0.8],
    );
    m
}

/// Scordelis–Lo roof (shell wizard, self weight), as the probe.
fn scordelis() -> EditModel {
    use structural_model::ucs::Ucs;
    use structural_model::wizards::{PlaceOptions, ShellInput, place, shell};
    let g = shell(&ShellInput::default()).unwrap();
    let mut lib = EditModel::new();
    let rho = 90.0 / (0.25 * structural_model::edit_model::GRAVITY);
    let mat = lib
        .add_material(structural_model::properties::MaterialProp::user(
            structural_model::properties::MaterialId(1),
            "SL",
            4.32e8,
            0.0,
            rho,
        ))
        .unwrap();
    let (mut m, rep) = place(
        &lib,
        &g,
        &PlaceOptions {
            material: vec![Some(mat)],
            ..Default::default()
        },
        Ucs::GLOBAL,
    )
    .unwrap();
    let crown = rep
        .nodes
        .iter()
        .copied()
        .find(|nid| {
            let q = m.node(*nid).unwrap();
            (q.x - 25.0).abs() < 1e-9 && q.z.abs() < 1e-9
        })
        .unwrap();
    let mut s = SupportSpec::free();
    s.set_dof(Dof3D::Ux, Some(0.0));
    m.set_support(crown, s).unwrap();
    let case = m.active_case();
    m.set_case_self_weight(case, true).unwrap();
    m
}

#[test]
#[ignore]
fn dump_old_y_up_models() {
    use structural_model::cable::{
        CableStayedInput, SuspensionInput, cable_stayed_wizard, suspension_wizard,
    };
    let dir = std::path::PathBuf::from(std::env::var("NX_ZUP_DIR").expect("NX_ZUP_DIR"));
    std::fs::create_dir_all(&dir).unwrap();
    let models: Vec<(&str, EditModel, bool, bool)> = vec![
        (
            "p9",
            structural_model::psc_design::p9_demo_bridge(),
            true,
            false,
        ),
        (
            "p7",
            structural_model::moving::p7_demo_bridge(),
            false,
            false,
        ),
        (
            "p8",
            structural_model::stage::p8_demo_bridge(),
            false,
            false,
        ),
        ("p6", p6(), false, false),
        ("misc", misc(), false, false),
        (
            "cs",
            cable_stayed_wizard(&CableStayedInput {
                stages: true,
                ..Default::default()
            })
            .unwrap(),
            false,
            true,
        ),
        (
            "susp",
            suspension_wizard(&SuspensionInput::default()).unwrap(),
            false,
            false,
        ),
        ("scordelis", scordelis(), false, false),
    ];
    for (name, m, psc, bw) in models {
        let json = structural_model::persistence::serialize_project(&m).unwrap();
        std::fs::write(dir.join(format!("{name}.json")), &json).unwrap();
        // Results of the model as re-loaded from its file (what a user gets).
        let back = structural_model::persistence::deserialize_project(&json).unwrap();
        let p = zup_common::solve(name, back);
        std::fs::write(
            dir.join(format!("{name}.res")),
            zup_common::dump(&p, psc, bw),
        )
        .unwrap();
        eprintln!("dumped {name}");
    }
}
