//! Y-up → Z-up conversion evidence (crate-restructure round, Part 1.5).
//!
//! Old project files (format ≤ 4, Y up) are rotated on open by
//! (x, y, z)_old → (x, −z, y)_new.  These tests open files written by the
//! last Y-up build, re-solve them in the Z-up build and compare against the
//! results the Y-up build produced (see `zup_common/mod.rs` for the dump
//! format and how each quantity transforms).
//!
//! * `old_y_up_fixtures_convert_and_match` — committed fixtures
//!   (`tests/fixtures/zup/*.json|res`), always run.
//! * `old_y_up_demo_files_convert_and_match` — every demo (P9 PSC, P7
//!   moving load, P8 stages, P6 dynamics, cable-stayed + backward,
//!   suspension, Scordelis–Lo), `#[ignore]`d; run with
//!   `NX_ZUP_DIR=<dir with old/*.json|res> cargo test --release -p
//!   structural-model --test zup_conversion -- --ignored --nocapture`.

mod zup_common;

use std::collections::HashMap;
use std::fmt::Write as _;
use std::path::Path;

use zup_common::{Entry, dump, parse, solve};

/// Old component → (new component, sign) of a 6-vector.
fn map6(c: usize) -> (usize, f64) {
    let (b, k) = (c / 3 * 3, c % 3);
    match k {
        0 => (b, 1.0),
        1 => (b + 2, 1.0),
        _ => (b + 1, -1.0),
    }
}

/// Expected *old* values computed from the new dump for one entry.
fn expected_old(e: &Entry, new: &HashMap<String, Vec<f64>>) -> Vec<f64> {
    let nv = &new[&e.key];
    match e.kind.as_str() {
        "inv" => nv.clone(),
        "node6" => (0..nv.len())
            .map(|i| {
                let (c, s) = map6(i % 6);
                s * nv[i / 6 * 6 + c]
            })
            .collect(),
        "abs6" => (0..nv.len())
            .map(|i| nv[i / 6 * 6 + map6(i % 6).0].abs())
            .collect(),
        "vec3" => (0..nv.len())
            .map(|i| {
                let (c, s) = map6(i % 3);
                s * nv[i / 3 * 3 + c]
            })
            .collect(),
        "env_max" | "env_min" => {
            let base = &e.key[..e.key.len() - 3];
            let (mx, mn) = (&new[&format!("{base}max")], &new[&format!("{base}min")]);
            let is_max = e.kind == "env_max";
            (0..nv.len())
                .map(|i| {
                    let (c, s) = map6(i % 6);
                    let j = i / 6 * 6 + c;
                    match (is_max, s > 0.0) {
                        (true, true) => mx[j],
                        (true, false) => -mn[j],
                        (false, true) => mn[j],
                        (false, false) => -mx[j],
                    }
                })
                .collect()
        }
        k => panic!("unknown kind {k}"),
    }
}

/// Compares an old dump with a new one; returns (report, worst relative
/// difference).  Relative to the largest magnitude of each quantity.
fn compare(old: &str, new: &str, abs: bool) -> (String, f64) {
    let old = parse(old);
    let new_e = parse(new);
    let new: HashMap<String, Vec<f64>> =
        new_e.iter().map(|e| (e.key.clone(), e.v.clone())).collect();
    assert_eq!(old.len(), new_e.len(), "different result sets");
    let mut rep = String::new();
    let mut worst = 0.0f64;
    let (mut n_vals, mut n_exact) = (0usize, 0usize);
    for e in &old {
        assert!(new.contains_key(&e.key), "missing {}", e.key);
        let exp = expected_old(e, &new);
        assert_eq!(exp.len(), e.v.len(), "{}: length", e.key);
        let scale = e.v.iter().fold(0.0f64, |a, x| a.max(x.abs())).max(1e-300);
        let mut err = 0.0f64;
        for (a, b) in e.v.iter().zip(&exp) {
            let (a, b) = if abs { (a.abs(), b.abs()) } else { (*a, *b) };
            err = err.max((a - b).abs());
            n_exact += usize::from(a == b);
        }
        n_vals += e.v.len();
        let rel = err / scale;
        worst = worst.max(rel);
        writeln!(
            rep,
            "  {:<34} {:<7} n={:<6} max|Δ|/max|x| = {rel:.2e}",
            e.key,
            e.kind,
            e.v.len()
        )
        .unwrap();
    }
    writeln!(
        rep,
        "  values {n_vals}, bit-identical {n_exact} ({:.1} %), worst {worst:.2e}",
        100.0 * n_exact as f64 / n_vals.max(1) as f64
    )
    .unwrap();
    (rep, worst)
}

fn flags(name: &str) -> (bool, bool) {
    (name == "p9", name == "cs")
}

/// Opens an old file, checks it is converted, solves, compares.
fn check_converted(dir: &Path, name: &str, report: &mut String) -> f64 {
    let json = std::fs::read_to_string(dir.join(format!("{name}.json"))).unwrap();
    let old_res = std::fs::read_to_string(dir.join(format!("{name}.res"))).unwrap();
    assert!(
        json.contains("\"format_version\": 4"),
        "{name}: fixture must be an old (v4) file"
    );
    let loaded = structural_model::persistence::deserialize_loaded_project(&json).unwrap();
    assert!(loaded.converted_from_y_up, "{name}: not converted");
    // Saving writes the new format; re-opening does not rotate again.
    let saved = structural_model::persistence::serialize_project(&loaded.model).unwrap();
    assert!(saved.contains("\"format_version\": 5"));
    let again = structural_model::persistence::deserialize_loaded_project(&saved).unwrap();
    assert!(!again.converted_from_y_up);
    let n0: Vec<_> = loaded
        .model
        .nodes()
        .iter()
        .map(|n| (n.x, n.y, n.z))
        .collect();
    let n1: Vec<_> = again
        .model
        .nodes()
        .iter()
        .map(|n| (n.x, n.y, n.z))
        .collect();
    assert_eq!(n0, n1, "{name}: save/re-open changed the geometry");
    let (psc, bw) = flags(name);
    let p = solve(name, loaded.model);
    let new_res = dump(&p, psc, bw);
    let (rep, worst) = compare(&old_res, &new_res, false);
    writeln!(report, "{name} (old v4 file → converted):\n{rep}").unwrap();
    worst
}

const TOL: f64 = 1e-7;

#[test]
fn old_y_up_fixtures_convert_and_match() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/zup");
    let mut report = String::new();
    for name in ["misc", "p6"] {
        let worst = check_converted(&dir, name, &mut report);
        assert!(worst < TOL, "{name}: worst {worst:e}\n{report}");
    }
    eprintln!("{report}");
}

#[test]
#[ignore]
fn old_y_up_demo_files_convert_and_match() {
    let base = std::path::PathBuf::from(std::env::var("NX_ZUP_DIR").expect("NX_ZUP_DIR"));
    let dir = base.join("old");
    let mut report = String::new();
    let mut bad = Vec::new();
    for name in ["p9", "p7", "p8", "p6", "misc", "cs", "susp", "scordelis"] {
        let worst = check_converted(&dir, name, &mut report);
        if worst >= TOL {
            bad.push((name, worst));
        }
    }
    std::fs::write(base.join("compare-converted.txt"), &report).unwrap();
    eprintln!("{report}");
    assert!(bad.is_empty(), "{bad:?}");
}

/// The Z-up builders (wizards / demos) against the old Y-up results.
#[test]
#[ignore]
fn z_up_builders_match_old_y_up_results() {
    use structural_model::cable::{
        CableStayedInput, SuspensionInput, cable_stayed_wizard, suspension_wizard,
    };
    let base = std::path::PathBuf::from(std::env::var("NX_ZUP_DIR").expect("NX_ZUP_DIR"));
    let dir = base.join("old");
    let mut report = String::new();
    let mut bad = Vec::new();
    let models: Vec<(&str, structural_model::EditModel)> = vec![
        ("p9", structural_model::psc_design::p9_demo_bridge()),
        ("p7", structural_model::moving::p7_demo_bridge()),
        ("p8", structural_model::stage::p8_demo_bridge()),
        (
            "cs",
            cable_stayed_wizard(&CableStayedInput {
                stages: true,
                ..Default::default()
            })
            .unwrap(),
        ),
        (
            "susp",
            suspension_wizard(&SuspensionInput::default()).unwrap(),
        ),
    ];
    for (name, mut m) in models {
        // Geometry equivalence only: the old Y-up results are Euler-Bernoulli.
        m.set_shear_deformation(false);
        // …and gross-section PSC stresses (the old default).
        m.edit_loads(|l| l.psc.section_basis = 0).unwrap();
        let old_res = std::fs::read_to_string(dir.join(format!("{name}.res"))).unwrap();
        let json = structural_model::persistence::serialize_project(&m).unwrap();
        let back = structural_model::persistence::deserialize_project(&json).unwrap();
        let (psc, bw) = flags(name);
        let p = solve(name, back);
        let (rep, worst) = compare(&old_res, &dump(&p, psc, bw), false);
        writeln!(report, "{name} (Z-up builder):\n{rep}").unwrap();
        if worst >= TOL {
            bad.push((name, worst));
        }
    }
    std::fs::write(base.join("compare-builders.txt"), &report).unwrap();
    eprintln!("{report}");
    assert!(bad.is_empty(), "{bad:?}");
}
