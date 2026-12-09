//! P10c app-level tests: wizard tower–deck connection option, installation
//! cable-force limit check (JTG/T 3365-01 style K factors), closure-segment
//! lock-in adjustment.

use super::*;
use crate::app_state::Project;
use crate::cable::{CableStayedInput, cable_stayed_wizard};

fn staged(input: CableStayedInput) -> Project {
    let m = cable_stayed_wizard(&CableStayedInput { stages: true, ..input }).unwrap();
    let mut p = Project::empty();
    p.load_model("cs".into(), m);
    p.solve().unwrap();
    p
}

fn backward(p: &Project) -> BackwardOutput {
    p.model.as_ref().unwrap().run_backward(&p.analysis.as_ref().unwrap().cases).unwrap()
}

#[test]
fn wizard_default_is_fixed_and_old_inputs_keep_the_bearing() {
    assert!(CableStayedInput::default().deck_pylon_fixed);
    // A stored P10 wizard input without the field: bearing (unchanged).
    let mut v = serde_json::to_value(CableStayedInput::default()).unwrap();
    v.as_object_mut().unwrap().remove("deck_pylon_fixed");
    let old: CableStayedInput = serde_json::from_value(v).unwrap();
    assert!(!old.deck_pylon_fixed);
    // Every other value of an old input equals the defaults.
    assert_eq!(CableStayedInput { deck_pylon_fixed: true, ..old }, CableStayedInput::default());
}

#[test]
fn fixed_closes_exactly_bearing_warns_with_lsq() {
    let fixed = backward(&staged(CableStayedInput::default()));
    assert!(!fixed.lsq && fixed.lsq_warning().is_none());
    assert!(fixed.cables_ok() && fixed.closure.0 < 1e-8, "{}", fixed.closure.0);
    let bearing = backward(&staged(CableStayedInput { deck_pylon_fixed: false, ..Default::default() }));
    eprintln!("P10c tower–deck: fixed cable closure {:.3e}; bearing {:.3e} (LSQ {})", fixed.closure.0, bearing.closure.0, bearing.lsq);
    assert!(bearing.lsq && !bearing.cables_ok());
    let w = bearing.lsq_warning().unwrap();
    assert!(w.contains("least-squares") && w.contains(&format!("{:.2e}", bearing.closure.0)), "{w}");
}

#[test]
fn cable_force_check_defaults_and_old_files() {
    let ci: CableInstall = serde_json::from_str("{}").unwrap();
    assert!(ci.is_default() && ci.check.enabled && !ci.check.bound_in_solve);
    assert_eq!((ci.check.fpk, ci.check.k_service, ci.check.k_construction), (1770e6, 2.5, 2.0));
    // Old P10b settings without `check`: defaults, identical results.
    let old: CableInstall = serde_json::from_str(r#"{"method":1,"closure_tol":1e-5}"#).unwrap();
    assert_eq!(old.check, CableForceCheck::default());
    // Hand check: A = 0.015 m², fpk 1770 MPa → 13.275 MN (K 2.0), 10.62 MN (K 2.5).
    let (c, s) = ci.check.allow(0.015);
    assert!((c - 13.275e6).abs() < 1e-6 && (s - 10.62e6).abs() < 1e-6);
    let mut bad = ci.clone();
    bad.check.k_construction = 0.0;
    assert!(bad.validate().is_err());
    let rt: CableInstall = serde_json::from_str(&serde_json::to_string(&bad).unwrap()).unwrap();
    assert_eq!(rt, bad);
}

#[test]
fn wizard_cable_force_check_and_install_bounds() {
    let p = staged(CableStayedInput::default());
    let out = backward(&p);
    let c = out.check.expect("check on by default");
    for r in &out.cables {
        let k = r.check(&c);
        eprintln!(
            "P10c limit cable {} [{}]: install {:.1} kN / {:.1} = {:.3}; erection max {:.1} kN ({:.3}); final {:.1} kN / {:.1} = {:.3}",
            r.member, r.stage, r.install / 1e3, k.allow_c / 1e3, k.r_install, r.max_erection / 1e3, k.r_erection, r.forward / 1e3, k.allow_s / 1e3, k.r_final
        );
        assert!((r.area - 0.015).abs() < 1e-12);
        assert!(r.max_erection >= r.install * (1.0 - 1e-9) - 1.0 && r.max_erection >= r.forward * (1.0 - 1e-9) - 1.0);
        assert!((k.r_install - r.install / 13.275e6).abs() < 1e-12);
    }
    // The demo's outermost side-span stays (backstays, CS8) exceed the
    // limits with A = 0.015 m²: installation 20.9 MN > 13.275 MN and final
    // 22.2 MN > 10.62 MN; every other stay is OK.
    let ng: Vec<u32> = out.cables.iter().filter(|r| !r.check(&c).ok()).map(|r| r.member).collect();
    let over: Vec<u32> = out.cables.iter().filter(|r| r.install > 13.275e6).map(|r| r.member).collect();
    eprintln!("P10c limit demo: NG {ng:?}, installation over the limit {over:?}");
    assert_eq!(out.check_counts().unwrap().1, ng.len());
    assert_eq!(ng.len(), 2);
    assert_eq!(over, ng);
    let an = p.analysis.as_ref().unwrap();
    // Bounds in the closure solve: the two backstays sit at the limit, the
    // target cable forces are no longer reachable.
    let mut m = p.model.as_ref().unwrap().clone();
    m.edit_loads(|l| l.stage.cable_install.check.bound_in_solve = true).unwrap();
    let b1 = m.run_backward(&an.cases).unwrap();
    let c1 = b1.check.unwrap();
    eprintln!("P10c bounds default K: at bound {:?}, cable closure {:.3e} (member {:.3e}, reaction {:.3e}), NG {:?}", b1.at_bound, b1.closure.0, b1.closure.1, b1.closure.2, b1.check_counts());
    for r in &b1.cables {
        if b1.at_bound.contains(&r.member) {
            eprintln!("P10c bounded cable {}: install {:.1} kN, final {:.1} kN (target {:.1})", r.member, r.install / 1e3, r.forward / 1e3, r.target / 1e3);
        }
    }
    assert!(b1.bounded);
    let mut ab = b1.at_bound.clone();
    ab.sort_unstable();
    let mut ov = over.clone();
    ov.sort_unstable();
    assert_eq!(ab, ov);
    for r in &b1.cables {
        assert!(r.check(&c1).r_install <= 1.0 + 1e-7, "{} {}", r.member, r.check(&c1).r_install);
    }
    assert!(b1.closure.0 > 1e-6);
    // Loose limit (K construction 1.0): bounds inactive, same tensions.
    m.edit_loads(|l| l.stage.cable_install.check.k_construction = 1.0).unwrap();
    let b0 = m.run_backward(&an.cases).unwrap();
    assert!(b0.bounded && b0.at_bound.is_empty());
    for (a, b) in b0.cables.iter().zip(&out.cables) {
        assert!((a.install - b.install).abs() < 1e-7 * b.install.abs(), "{} vs {}", a.install, b.install);
    }
}
