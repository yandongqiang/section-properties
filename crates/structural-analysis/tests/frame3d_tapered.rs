//! Tests for tapered (non-prismatic) 3D frame elements (P48).
//!
//! Covers:
//! - Degradation: tapered with identical sections == uniform (exact)
//! - Stiffness matrix symmetry
//! - Axial / torsion: exact trapezoidal average
//! - Cantilever tip deflection vs high-precision numerical integration
//! - `is_tapered` / `section_j` accessors
//! - Hand-computed bending entries for EI_j = 2·EI_i

use structural_analysis::{
    FrameElement3D, FrameLoadCase3D, FrameModel3D, FrameSection3D,
};

fn section_i() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-2, 1e-4, 2e-4, 3e-4).unwrap()
}

fn section_j() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 2e-2, 2e-4, 4e-4, 6e-4).unwrap()
}

const PI: (f64, f64, f64) = (0.0, 0.0, 0.0);
const PJ: (f64, f64, f64) = (0.0, 0.0, 5.0);
const L: f64 = 5.0;

#[test]
fn tapered_degenerates_to_uniform() {
    let e_uniform = FrameElement3D::new(0, 1, section_i(), [0.0, 1.0, 0.0]).unwrap();
    let e_tapered = FrameElement3D::new(0, 1, section_i(), [0.0, 1.0, 0.0])
        .unwrap()
        .with_tapered_section(section_i());

    let k_uniform = e_uniform.local_stiffness(PI, PJ).unwrap();
    let k_tapered = e_tapered.local_stiffness(PI, PJ).unwrap();

    for i in 0..12usize {
        for j in 0..12usize {
            assert!(
                (k_uniform[i][j] - k_tapered[i][j]).abs() < 1e-6,
                "k[{i}][{j}]: uniform={} vs tapered={}",
                k_uniform[i][j],
                k_tapered[i][j]
            );
        }
    }
}

#[test]
fn tapered_stiffness_is_symmetric() {
    let e = FrameElement3D::new(0, 1, section_i(), [0.0, 1.0, 0.0])
        .unwrap()
        .with_tapered_section(section_j());

    let k = e.local_stiffness(PI, PJ).unwrap();

    for i in 0..12usize {
        for j in 0..12usize {
            assert!(
                (k[i][j] - k[j][i]).abs() < 1e-6,
                "k[{i}][{j}]={} != k[{j}][{i}]={}",
                k[i][j],
                k[j][i]
            );
        }
    }
}

#[test]
fn tapered_axial_stiffness_is_trapezoidal() {
    let e = FrameElement3D::new(0, 1, section_i(), [0.0, 1.0, 0.0])
        .unwrap()
        .with_tapered_section(section_j());

    let k = e.local_stiffness(PI, PJ).unwrap();

    let ea_i = 200e9 * 1e-2;
    let ea_j = 200e9 * 2e-2;
    let expected = (ea_i + ea_j) / (2.0 * L);

    assert!((k[0][0] - expected).abs() / expected < 1e-12);
    assert!((k[6][6] - expected).abs() / expected < 1e-12);
    assert!((k[0][6] + expected).abs() / expected < 1e-12);
}

#[test]
fn tapered_torsion_stiffness_is_trapezoidal() {
    let e = FrameElement3D::new(0, 1, section_i(), [0.0, 1.0, 0.0])
        .unwrap()
        .with_tapered_section(section_j());

    let k = e.local_stiffness(PI, PJ).unwrap();

    let gj_i = 80e9 * 3e-4;
    let gj_j = 80e9 * 6e-4;
    let expected = (gj_i + gj_j) / (2.0 * L);

    assert!((k[3][3] - expected).abs() / expected < 1e-12);
    assert!((k[9][9] - expected).abs() / expected < 1e-12);
}

#[test]
fn tapered_cantilever_tip_deflection() {
    let e_mod = 200e9_f64;
    let iz_i = 2e-4_f64;
    let iz_j = 4e-4_f64;
    let p = 1000.0_f64;

    let sec_i = FrameSection3D::new(e_mod, 80e9, 1e-2, 1e-4, iz_i, 3e-4).unwrap();
    let sec_j = FrameSection3D::new(e_mod, 80e9, 1e-2, 1e-4, iz_j, 3e-4).unwrap();

    let mut model = FrameModel3D::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 0.0, L).unwrap();
    model
        .add_member_with_tapered_section(a, b, sec_i, sec_j, [0.0, 1.0, 0.0])
        .unwrap();
    model.fix_node(a).unwrap();

    let mut lc = FrameLoadCase3D::new("test");
    lc.add_nodal_load(b, 1, p).unwrap();
    let result = model.prepare().unwrap().solve_cases(&[lc]).unwrap();

    let delta_fem = result[0].result.displacements[b * 6 + 1];

    let ratio = iz_j / iz_i;
    let n = 100_000;
    let h = 1.0 / n as f64;
    let integral: f64 = (0..n)
        .map(|i| {
            let u = (i as f64 + 0.5) * h;
            (1.0 - u).powi(2) / (1.0 + (ratio - 1.0) * u)
        })
        .sum::<f64>()
        * h;
    let delta_exact = p * L.powi(3) / (e_mod * iz_i) * integral;

    assert!(delta_fem.abs() > 0.0);
    assert!(
        (delta_fem - delta_exact).abs() / delta_exact.abs() < 0.05,
        "FEM {delta_fem} vs exact {delta_exact}: {:.2}% error",
        (delta_fem - delta_exact).abs() / delta_exact.abs() * 100.0
    );
}

#[test]
fn tapered_is_tapered_flag() {
    let e = FrameElement3D::new(0, 1, section_i(), [0.0, 1.0, 0.0]).unwrap();
    assert!(!e.is_tapered());
    assert!(e.section_j().is_none());

    let e_tapered = FrameElement3D::new(0, 1, section_i(), [0.0, 1.0, 0.0])
        .unwrap()
        .with_tapered_section(section_j());
    assert!(e_tapered.is_tapered());
    assert!(e_tapered.section_j().is_some());
}

#[test]
fn tapered_bending_entries_ei_j_double() {
    let e_mod = 200e9_f64;
    let iz_i = 2e-4_f64;
    let iz_j = 2.0 * iz_i;
    let ei_i = e_mod * iz_i;

    let sec_i = FrameSection3D::new(e_mod, 80e9, 1e-2, 1e-4, iz_i, 3e-4).unwrap();
    let sec_j = FrameSection3D::new(e_mod, 80e9, 1e-2, 1e-4, iz_j, 3e-4).unwrap();

    let e = FrameElement3D::new(0, 1, sec_i, [0.0, 1.0, 0.0])
        .unwrap()
        .with_tapered_section(sec_j);

    let k = e.local_stiffness(PI, PJ).unwrap();

    let l = L;
    let l2 = l * l;
    let l3 = l2 * l;

    let cases = [
        (1usize, 1usize, 18.0 * ei_i / l3),
        (1usize, 5usize, 8.0 * ei_i / l2),
        (1usize, 7usize, -18.0 * ei_i / l3),
        (1usize, 11usize, 10.0 * ei_i / l2),
        (5usize, 5usize, 5.0 * ei_i / l),
        (5usize, 7usize, -8.0 * ei_i / l2),
        (5usize, 11usize, 3.0 * ei_i / l),
        (7usize, 7usize, 18.0 * ei_i / l3),
        (7usize, 11usize, -10.0 * ei_i / l2),
        (11usize, 11usize, 7.0 * ei_i / l),
    ];

    for (i, j, expected) in cases {
        assert!(
            (k[i][j] - expected).abs() / expected.abs() < 1e-10,
            "k[{i}][{j}]={} expected {expected}",
            k[i][j]
        );
    }
}

#[test]
fn tapered_set_clear_section_j() {
    let mut e = FrameElement3D::new(0, 1, section_i(), [0.0, 1.0, 0.0]).unwrap();
    assert!(!e.is_tapered());

    e.set_tapered_section(Some(section_j()));
    assert!(e.is_tapered());

    e.set_tapered_section(None);
    assert!(!e.is_tapered());
}

#[test]
fn tapered_model_solve_runs() {
    let mut model = FrameModel3D::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 0.0, L).unwrap();
    model
        .add_member_with_tapered_section(a, b, section_i(), section_j(), [0.0, 1.0, 0.0])
        .unwrap();
    model.fix_node(a).unwrap();

    let mut lc = FrameLoadCase3D::new("test");
    lc.add_nodal_load(b, 1, 1000.0).unwrap();
    let result = model.prepare().unwrap().solve_cases(&[lc]).unwrap();

    assert!(result[0].result.displacements.iter().all(|d| d.is_finite()));
}
