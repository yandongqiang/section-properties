use super::*;
use crate::app_state::Project;

fn demo_results() -> (EditModel, BridgeResults) {
    let mut proj = Project::empty();
    proj.load_model("bridge design demo".into(), bridge_design_demo());
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    (model, res)
}

#[test]
fn demo_fatigue_stiffener_deck_bearing() {
    let (_m, res) = demo_results();
    assert!(res.warnings.is_empty(), "warnings: {:?}", res.warnings);
    for label in [
        "Fatigue damage (Miner)",
        "Stiffener spacing",
        "Stiffener inertia",
        "Web shear buckling",
        "Deck crack width",
        "Bearing pressure / sizing",
        "Expansion joint gap",
    ] {
        assert!(
            res.rows.iter().any(|r| r.label == label),
            "missing {label}: {:?}",
            res.rows.iter().map(|r| r.label).collect::<Vec<_>>()
        );
    }
    // Fatigue: live envelope range on composite section, category 90,
    // 2e6 cycles — damage finite and below 1 for the demo girder.
    for r in res
        .rows
        .iter()
        .filter(|r| r.label == "Fatigue damage (Miner)")
    {
        assert!(r.ratio.is_finite() && r.ratio >= 0.0, "{r:?}");
        let ds = r
            .detail
            .iter()
            .find(|(k, _)| *k == "delta_sigma_envelope_mpa")
            .unwrap()
            .1;
        assert!((0.0..90.0).contains(&ds), "Δσ {ds}");
    }
    let max_ds = res
        .rows
        .iter()
        .filter(|r| r.label == "Fatigue damage (Miner)")
        .map(|r| {
            r.detail
                .iter()
                .find(|(k, _)| *k == "delta_sigma_envelope_mpa")
                .unwrap()
                .1
        })
        .fold(0.0_f64, f64::max);
    assert!(max_ds > 10.0, "max Δσ {max_ds}");
    // Deck crack: required reinforcement reported; with provided
    // rebar (2500 mm² over 3 m b_eff = 833 mm²/m) crack may exceed —
    // honest outcome, but required As must close it when provided.
    let deck: Vec<_> = res
        .rows
        .iter()
        .filter(|r| r.label == "Deck crack width")
        .collect();
    assert_eq!(deck.len(), 12);
    let max_req = deck
        .iter()
        .map(|r| {
            r.detail
                .iter()
                .find(|(k, _)| *k == "required_as_mm2_per_m")
                .unwrap()
                .1
        })
        .fold(0.0_f64, f64::max);
    assert!(max_req > 833.0, "required deck As {max_req}");
    // Bearings: reaction from ULS combo, pot bearing sized.
    let brg: Vec<_> = res
        .rows
        .iter()
        .filter(|r| r.label == "Bearing pressure / sizing")
        .collect();
    assert_eq!(brg.len(), 2);
    for r in &brg {
        let reaction = r
            .detail
            .iter()
            .find(|(k, _)| *k == "reaction_kn")
            .unwrap()
            .1;
        assert!(reaction > 500.0, "reaction {reaction} kN");
    }
    assert_eq!(res.member_ratios().len(), 6);
}

#[test]
fn deck_crack_closes_with_required_reinforcement() {
    let mut proj = Project::empty();
    let mut model = bridge_design_demo();
    // Provide generous deck reinforcement: crack width must pass,
    // closing the composite demo deck-tension NG by crack control.
    model
        .edit_loads(|l| l.bridge_design.deck_as_per_m = 4000.0)
        .unwrap();
    proj.load_model("bridge design demo".into(), model);
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    for r in res.rows.iter().filter(|r| r.label == "Deck crack width") {
        assert!(r.ratio <= 1.0, "{r:?}");
    }
}

#[test]
fn histogram_and_manual_crack() {
    let mut proj = Project::empty();
    let mut model = bridge_design_demo();
    model
        .edit_loads(|l| {
            l.bridge_design.fatigue[0].histogram = vec![[90.0, 1.0e6], [45.0, 8.0e6]];
            l.bridge_design.cracks = vec![CrackParam {
                member: l.bridge_design.fatigue[0].member,
                sigma_ss: 180.0,
                ..Default::default()
            }];
        })
        .unwrap();
    proj.load_model("bridge design demo".into(), model);
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    assert!(res.rows.iter().any(|r| r.label == "Crack width (PSC/RC)"));
    let fat = res
        .rows
        .iter()
        .find(|r| r.label == "Fatigue damage (Miner)" && r.member == res.members[0].member)
        .unwrap();
    assert!(fat.demand > 0.5, "damage {}", fat.demand);
}

#[test]
fn persistence_default_skipped_and_roundtrip() {
    let data = BridgeDesignData::default();
    assert!(data.is_default());
    let mut d = BridgeDesignData::default();
    d.fatigue.push(FatigueParam::default());
    let json = serde_json::to_string(&d).unwrap();
    let back: BridgeDesignData = serde_json::from_str(&json).unwrap();
    assert_eq!(d, back);
    // Old file without the field opens with defaults.
    let old: BridgeDesignData = serde_json::from_str("{}").unwrap();
    assert!(old.is_default());
}
