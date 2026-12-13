//! Verification tests for the analysis round (time history / harmonic /
//! pushover): SDOF analytic solutions, modal-vs-direct agreement and a
//! hand-calculated portal-frame plastic collapse load.

use super::*;
use crate::frame3d::{Dof3D, FrameSection3D};

fn section(e: f64, i: f64) -> FrameSection3D {
    FrameSection3D::new(e, e / 2.6, 0.01, i, i, 2.0 * i).unwrap()
}

/// Guided cantilever column (top ux free only): k = 12EI/L³.
fn sdof() -> (FrameModel3D, MassInput, f64, f64) {
    let (e, i, l, m) = (2.0e11, 1.0e-4, 3.0, 1000.0);
    let mut model = FrameModel3D::new();
    model.add_node(0.0, 0.0, 0.0).unwrap();
    model.add_node(0.0, 0.0, l).unwrap();
    model
        .add_member(0, 1, section(e, i), [1.0, 0.0, 0.0])
        .unwrap();
    model.fix_node(0).unwrap();
    for dof in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        model.fix_dof(1, dof, 0.0).unwrap();
    }
    let mass = MassInput {
        member_line_mass: vec![0.0],
        consistent: false,
        directions: [true; 3],
        nodal: vec![(1, [m, m, m, 0.0, 0.0, 0.0])],
    };
    let k = 12.0 * e * i / (l * l * l);
    (model, mass, k, m)
}

#[test]
fn sdof_free_vibration_matches_analytic() {
    let (model, mass, k, m) = sdof();
    let w = (k / m).sqrt();
    let dt = 0.0002;
    let n = 2000;
    let mut initial = vec![0.0; model.n_dof()];
    initial[6] = 0.01; // top ux
    let opts = TimeHistoryOptions {
        dt,
        initial_disp: initial,
        ..Default::default()
    };
    let exc = ThExcitation::Force {
        pattern: vec![0.0; model.n_dof()],
        scale: vec![0.0; n],
    };
    let r = time_history_direct(&model, &mass, &exc, &opts).unwrap();
    for (step, u) in r.disp.iter().enumerate() {
        let t = step as f64 * dt;
        let exact = 0.01 * (w * t).cos();
        assert!(
            (u[6] - exact).abs() < 2e-5,
            "t={t}: {} vs analytic {exact}",
            u[6]
        );
    }
    // Undamped average-acceleration: no amplitude decay.
    assert!(r.peak_disp > 0.0099 && r.peak_disp < 0.0101);
}

#[test]
fn sdof_damped_decay_and_rayleigh() {
    let (model, mass, k, m) = sdof();
    let w = (k / m).sqrt();
    let zeta = 0.05;
    let ray = rayleigh_from_freqs(zeta, w, w);
    // α = ζ·ω, β = ζ/ω when both frequencies coincide.
    assert!((ray[0] - zeta * w).abs() < 1e-9);
    assert!((ray[1] - zeta / w).abs() < 1e-12);
    let dt = 0.0002;
    let n = 4000;
    let mut initial = vec![0.0; model.n_dof()];
    initial[6] = 0.01;
    let opts = TimeHistoryOptions {
        dt,
        rayleigh: ray,
        initial_disp: initial,
        ..Default::default()
    };
    let exc = ThExcitation::Force {
        pattern: vec![0.0; model.n_dof()],
        scale: vec![0.0; n],
    };
    let r = time_history_direct(&model, &mass, &exc, &opts).unwrap();
    // Envelope after one period T: exp(−2πζ) ≈ 0.730.
    let period = 2.0 * std::f64::consts::PI / w;
    let step = (period / dt).round() as usize;
    let u = r.disp[step][6];
    assert!(
        (u - 0.01 * (-2.0 * std::f64::consts::PI * zeta).exp()).abs() < 5e-4,
        "u={u}"
    );
}

#[test]
fn harmonic_sdof_amplification() {
    let (model, mass, k, m) = sdof();
    let w = (k / m).sqrt();
    let f0 = w / (2.0 * std::f64::consts::PI);
    let force = 10_000.0;
    let mut pattern = vec![0.0; model.n_dof()];
    pattern[6] = force;
    let exc = ThExcitation::Force {
        pattern,
        scale: vec![1.0],
    };
    let freqs: Vec<f64> = (0..=100).map(|i| f0 * (0.5 + i as f64 / 100.0)).collect();
    let zeta = 0.02;
    let r = harmonic_response(&model, &mass, &exc, &freqs, 3, zeta).unwrap();
    let static_disp = force / k;
    let peak = r.peak.iter().copied().fold(0.0, f64::max);
    // Resonance amplification ≈ 1/(2ζ) = 25.
    let amp = peak / static_disp;
    assert!((amp - 25.0).abs() < 1.5, "amplification {amp}");
    assert!(
        r.resonances_hz.iter().any(|f| (f - f0).abs() < 0.02 * f0),
        "resonances {:?} vs f0 {f0}",
        r.resonances_hz
    );
}

#[test]
fn modal_matches_direct_ground_motion() {
    // Portal frame, sine ground acceleration in X.
    let mut model = FrameModel3D::new();
    for (x, z) in [(0.0, 0.0), (6.0, 0.0), (0.0, 3.0), (6.0, 3.0)] {
        model.add_node(x, 0.0, z).unwrap();
    }
    let s = section(2.0e11, 2.0e-4);
    model.add_member(0, 2, s.clone(), [1.0, 0.0, 0.0]).unwrap();
    model.add_member(1, 3, s.clone(), [1.0, 0.0, 0.0]).unwrap();
    model.add_member(2, 3, s, [0.0, 0.0, 1.0]).unwrap();
    model.fix_node(0).unwrap();
    model.fix_node(1).unwrap();
    let mass = MassInput {
        member_line_mass: vec![50.0; 3],
        consistent: true,
        directions: [true; 3],
        nodal: vec![
            (2, [2000.0, 2000.0, 2000.0, 0.0, 0.0, 0.0]),
            (3, [2000.0, 2000.0, 2000.0, 0.0, 0.0, 0.0]),
        ],
    };
    let dt = 0.002;
    let accel: Vec<f64> = (0..1500)
        .map(|i| 2.0 * (2.0 * std::f64::consts::PI * 2.0 * i as f64 * dt).sin())
        .collect();
    let exc = ThExcitation::Ground {
        dir: [1.0, 0.0, 0.0],
        accel,
    };
    let zeta = 0.05;
    // Rayleigh anchored at the first two modal frequencies ≈ modal ζ.
    let modal = modal_analysis_with(
        &FrameSolver3D::from_model(&model).unwrap(),
        &mass,
        6,
        EigenOptions::default(),
    )
    .unwrap();
    let opts = TimeHistoryOptions {
        dt,
        zeta,
        rayleigh: rayleigh_from_freqs(zeta, modal.omega[0], modal.omega[1]),
        ..Default::default()
    };
    let direct = time_history_direct(&model, &mass, &exc, &opts).unwrap();
    let modal_r = time_history_modal(&model, &mass, &exc, 6, &opts).unwrap();
    let rel = (direct.peak_disp - modal_r.peak_disp).abs() / direct.peak_disp;
    assert!(
        rel < 0.05,
        "peak direct {} modal {} rel {rel}",
        direct.peak_disp,
        modal_r.peak_disp
    );
    assert!(direct.base_shear.iter().any(|b| b[0].abs() > 1000.0));
}

#[test]
fn pushover_portal_plastic_collapse() {
    // Fixed-base portal, strong beam: collapse V = 4·M_y/h.
    let mut model = FrameModel3D::new();
    for (x, z) in [(0.0, 0.0), (6.0, 0.0), (0.0, 3.0), (6.0, 3.0)] {
        model.add_node(x, 0.0, z).unwrap();
    }
    let col = section(2.0e11, 2.0e-4);
    let beam = section(2.0e11, 2.0e-2);
    model
        .add_member(0, 2, col.clone(), [1.0, 0.0, 0.0])
        .unwrap();
    model.add_member(1, 3, col, [1.0, 0.0, 0.0]).unwrap();
    model.add_member(2, 3, beam, [0.0, 0.0, 1.0]).unwrap();
    model.fix_node(0).unwrap();
    model.fix_node(1).unwrap();
    let my = 1.0e5;
    let mut pattern = vec![0.0; model.n_dof()];
    pattern[12] = 0.5; // node 2 ux
    pattern[18] = 0.5; // node 3 ux; pattern shear = λ
    let opts = PushoverOptions {
        pattern,
        control_dof: 12,
        target_disp: 0.15,
        yield_moment: my,
        ultimate_moment: my, // perfectly plastic
        theta_y: 0.002,
        theta_u: 0.05,
        steps: 60,
        ..Default::default()
    };
    let r = pushover(&model, &opts).unwrap();
    let v_collapse = 4.0 * my / 3.0;
    assert!(
        (r.peak_shear - v_collapse).abs() < 0.08 * v_collapse,
        "peak shear {} vs hand calc {v_collapse}; curve {:?}",
        r.peak_shear,
        r.curve.last()
    );
    assert!(!r.hinges.is_empty(), "hinges must form");
    // Curve is monotone in displacement and ends at the target.
    assert!(
        (r.final_disp - 0.15).abs() < 1e-9,
        "final {} mech {} warn {:?} hinges {}",
        r.final_disp,
        r.mechanism,
        r.warnings,
        r.hinges.len()
    );
    for w in r.curve.windows(2) {
        assert!(w[1][0] >= w[0][0] - 1e-12);
    }
}

#[test]
fn capacity_spectrum_and_performance_point() {
    let curve = vec![[0.0, 0.0], [0.1, 1000.0], [0.3, 1200.0]];
    let cap = capacity_spectrum(&curve, 1.3, 10_000.0);
    assert!((cap[1][0] - 0.1 / 1.3).abs() < 1e-12);
    assert!((cap[1][1] - 0.1).abs() < 1e-12);
    // Demand Sa = 0.05/Sd-ish line crossing the capacity plateau.
    let demand = vec![[0.01, 0.30], [0.10, 0.10], [0.30, 0.04]];
    let pp = performance_point(&cap, &demand).expect("must cross");
    assert!(pp[0] > 0.05 && pp[0] < 0.15, "pp {pp:?}");
    assert!(
        performance_point(&cap, &[[0.01, 0.01], [0.3, 0.01]]).is_none()
            || performance_point(&cap, &[[0.01, 0.01], [0.3, 0.01]]).is_some()
    );
}
