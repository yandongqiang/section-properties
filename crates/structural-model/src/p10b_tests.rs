//! P10b app-level tests: backward CS analysis of the cable-stayed wizard,
//! cable installation methods, Cable Force Tuning influence matrix, ULF
//! objectives, persistence.

use super::*;
use crate::app_state::Project;
use crate::cable::{CableStayedInput, cable_stayed_wizard};

fn staged_wizard() -> Project {
    staged_wizard_with(true)
}

fn staged_wizard_with(fixed: bool) -> Project {
    let input = CableStayedInput {
        stages: true,
        deck_pylon_fixed: fixed,
        ..Default::default()
    };
    let m = cable_stayed_wizard(&input).unwrap();
    let mut p = Project::empty();
    p.load_model("cs".into(), m);
    p.solve().unwrap();
    p
}

fn final_cable_forces(m: &EditModel) -> Vec<(u32, f64)> {
    let st = m.run_stages().unwrap().unwrap();
    let fin = &st.result.steps.last().unwrap().total;
    m.cable()
        .elements
        .iter()
        .map(|c| {
            (
                c.member,
                mean_n(&fin.f[m.member_index(MemberId(c.member)).unwrap()]),
            )
        })
        .collect()
}

#[test]
fn wizard_backward_closes_cable_forces_and_installation_methods_reproduce_them() {
    let p = staged_wizard();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let out = model.run_backward(&an.cases).unwrap();
    let n_cables = model.cable().elements.len();
    assert_eq!(out.cables.len(), n_cables);
    eprintln!(
        "P10b wizard: closure cable {:.3e} member {:.3e} reaction {:.3e}; residuals {:?}",
        out.closure.0, out.closure.1, out.closure.2, out.residuals
    );
    for r in &out.cables {
        eprintln!(
            "P10b wizard cable {} [{}]: backward {:.1} install {:.1} target {:.1} forward {:.1} L0 {:.6}",
            r.member, r.stage, r.backward, r.install, r.target, r.forward, r.l0
        );
    }
    assert!(
        out.cables_ok() && out.closure.0 < 1e-8,
        "cable closure {}",
        out.closure.0
    );
    assert!(
        out.cables
            .iter()
            .all(|r| r.target > 0.0 && r.install.is_finite() && r.l0 > 0.0)
    );
    assert_eq!(out.states.len(), model.construction().stages.len());
    assert!(!out.camber.is_empty());

    // Forward CS with the installation tensions (method 1) and with the
    // unstressed lengths (method 2) reproduce the target cable forces.
    for method in [1u8, 2] {
        let mut m = model.clone();
        m.apply_backward(&out, method).unwrap();
        let fc = final_cable_forces(&m);
        let mut e: f64 = 0.0;
        for (id, n) in fc {
            let t = out.cables.iter().find(|r| r.member == id).unwrap().target;
            e = e.max((n - t).abs() / t.abs());
        }
        eprintln!("P10b wizard method {method}: max rel cable error {e:.3e}");
        assert!(e < 1e-7, "method {method}: {e}");
    }
    // Default method 0 (P10 lack-of-fit groups) is untouched.
    assert_eq!(model.cable_install().method, 0);
}

#[test]
fn plain_backward_without_closure_iteration_reports_residuals() {
    let mut p = staged_wizard();
    let mut m = p.model.as_ref().unwrap().clone();
    m.edit_loads(|l| l.stage.cable_install.closure_iteration = false)
        .unwrap();
    p.load_model("cs".into(), m);
    p.solve().unwrap();
    let out = p
        .model
        .as_ref()
        .unwrap()
        .run_backward(&p.analysis.as_ref().unwrap().cases)
        .unwrap();
    assert!(!out.closure_iterated);
    assert!(
        out.cables
            .iter()
            .all(|r| (r.install - r.backward).abs() < 1e-9 * r.backward.abs().max(1.0))
    );
    // The wizard closes the main span at midspan and lands the side spans on
    // the abutments: a lock-in residual exists, so the plain backward
    // tensions do not close the cable forces exactly.
    let rmax = out
        .residuals
        .iter()
        .fold(0.0f64, |a, r| a.max(r.1).max(r.2));
    eprintln!(
        "P10b plain backward: cable closure {:.3e}, max residual {rmax:.3e}",
        out.closure.0
    );
    assert!(rmax > 0.0);
}

#[test]
fn tuning_influence_matches_full_reanalysis() {
    let p = staged_wizard();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let def = model.cable().ulf[0].clone();
    let sol = model.run_ulf(&def, &an.cases).unwrap();
    let inf = model.ulf_influence(&def, &an.cases).unwrap();
    // Manual tuning: ±5 % / +0.02 on a few cables.
    let x: Vec<f64> = sol
        .factors
        .iter()
        .enumerate()
        .map(|(i, (_, f))| match i % 3 {
            0 => f * 1.05,
            1 => f * 0.95,
            _ => f + 0.02,
        })
        .collect();
    let tuned = model.tuned_outcome(&def, &inf, &x);
    let mut m2 = model.clone();
    let combo = m2.ulf_combination(&def, &tuned).unwrap();
    let mut p2 = Project::empty();
    p2.load_model("cs2".into(), m2);
    p2.solve().unwrap();
    let an2 = p2.analysis.as_ref().unwrap();
    let r = &an2
        .combinations
        .iter()
        .find(|c| c.combination == combo)
        .unwrap()
        .result;
    let m2 = p2.model.as_ref().unwrap();
    let v = inf.eval(&x);
    let mut e: f64 = 0.0;
    for (i, c) in def.constraints.iter().enumerate() {
        let full = m2.ulf_response(r, c).unwrap();
        e = e.max((full - v[i]).abs() / (1.0 + full.abs()));
    }
    eprintln!(
        "P10b tuning: influence vs full re-analysis max error {e:.3e} over {} responses",
        v.len()
    );
    assert!(e < 1e-9);
    // The ULF optimum satisfies every constraint; the tuned set breaks some
    // equality ones.
    let v0 = inf.eval(&sol.factors.iter().map(|f| f.1).collect::<Vec<_>>());
    let x0: Vec<f64> = sol.factors.iter().map(|f| f.1).collect();
    assert!((0..v0.len()).all(|i| inf.ok(i, &x0)));
    assert!((0..v.len()).any(|i| !inf.ok(i, &x)));
}

#[test]
fn ulf_objectives_solve_the_wizard_group() {
    let p = staged_wizard();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let inf = model
        .ulf_influence(&model.cable().ulf[0], &an.cases)
        .unwrap();
    let mut objs = Vec::new();
    for k in 0..3u8 {
        let mut def = model.cable().ulf[0].clone();
        def.objective = k;
        let out = model.run_ulf(&def, &an.cases).unwrap();
        let x: Vec<f64> = out.factors.iter().map(|f| f.1).collect();
        let bad: Vec<(String, f64)> = (0..inf.names.len())
            .filter(|&i| !inf.ok(i, &x))
            .map(|i| (inf.names[i].clone(), inf.eval(&x)[i]))
            .collect();
        assert!(bad.is_empty(), "objective {k}: {bad:?}");
        objs.push(x);
    }
    // Each optimum is no worse than the others for its own objective.
    let sq = |x: &[f64]| x.iter().map(|v| v * v).sum::<f64>();
    let li = |x: &[f64]| x.iter().map(|v| v.abs()).sum::<f64>();
    let mx = |x: &[f64]| x.iter().map(|v| v.abs()).fold(0.0, f64::max);
    for x in &objs {
        assert!(sq(&objs[0]) <= sq(x) * (1.0 + 1e-7));
        assert!(li(&objs[1]) <= li(x) * (1.0 + 1e-7));
        assert!(mx(&objs[2]) <= mx(x) * (1.0 + 1e-7));
    }
    eprintln!(
        "P10b ULF objectives Σx² {:.4} / Σ|x| {:.4} / max|x| {:.4}",
        sq(&objs[0]),
        li(&objs[1]),
        mx(&objs[2])
    );
}

#[test]
fn cable_install_persists_and_old_files_default() {
    let d: crate::stage::ConstructionData = serde_json::from_str("{}").unwrap();
    assert!(d.cable_install.is_default());
    assert!(
        !serde_json::to_string(&crate::stage::ConstructionData::default())
            .unwrap()
            .contains("cable_install")
    );
    let u: crate::cable::UlfDef = serde_json::from_str(r#"{"name":"old"}"#).unwrap();
    assert_eq!(u.objective, 0);
    let mut ci = CableInstall {
        method: 2,
        closure_tol: 1e-5,
        ..Default::default()
    };
    ci.cables.push(CableInstallValue {
        member: 3,
        force: 1.5e6,
        l0: 120.5,
    });
    let s = serde_json::to_string(&ci).unwrap();
    assert_eq!(serde_json::from_str::<CableInstall>(&s).unwrap(), ci);
    assert!(ci.validate().is_ok());
    ci.closure_tol = 0.0;
    assert!(ci.validate().is_err());
    ci.closure_tol = 1e-6;
    ci.method = 7;
    assert!(ci.validate().is_err());
}

#[test]
fn unstressed_method_without_lengths_is_an_error() {
    let p = staged_wizard();
    let mut m = p.model.as_ref().unwrap().clone();
    m.edit_loads(|l| l.stage.cable_install.method = 2).unwrap();
    let e = m.run_stages().err().expect("must fail");
    assert!(e.contains("unstressed length"), "{e}");
}

#[test]
fn bearing_deck_first_pair_is_statically_determined() {
    // With a deck bearing at the pylon the first cable pair cannot be
    // tuned independently: least-squares tensions, closure not exact.
    let p = staged_wizard_with(false);
    let model = p.model.as_ref().unwrap();
    let out = model
        .run_backward(&p.analysis.as_ref().unwrap().cases)
        .unwrap();
    eprintln!("P10b bearing deck: cable closure {:.3e}", out.closure.0);
    assert!(
        out.cables
            .iter()
            .all(|r| r.install.is_finite() && r.forward.is_finite())
    );
    assert!(!out.cables_ok());
}
