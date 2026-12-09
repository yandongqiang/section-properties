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
