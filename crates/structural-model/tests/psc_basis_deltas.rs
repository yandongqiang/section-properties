//! P9 PSC NG counts per §6.1.5 section basis (gross / net / transformed /
//! JTG §6.1.5), with shear deformation off and on.  Ignored (release).
//! `cargo test -p structural-model --release --test psc_basis_deltas -- --ignored --nocapture`

mod zup_common;

use std::collections::BTreeMap;
use std::fmt::Write as _;

#[test]
#[ignore]
fn psc_section_basis_ng_counts() {
    let mut out = String::new();
    for shear in [false, true] {
        let mut base: Vec<(String, f64)> = Vec::new();
        for basis in 0..4u8 {
            let mut m = structural_model::psc_design::p9_demo_bridge();
            m.set_shear_deformation(shear);
            m.edit_loads(|l| l.psc.section_basis = basis).unwrap();
            let p = zup_common::solve("p9", m);
            let r = structural_model::psc_design::run(
                p.model.as_ref().unwrap(),
                p.analysis.as_ref().unwrap(),
            )
            .unwrap();
            let mut by: BTreeMap<String, usize> = BTreeMap::new();
            for row in r.rows.iter().filter(|x| !x.ok()) {
                *by.entry(format!("{:?}", row.check)).or_default() += 1;
            }
            let cur: Vec<(String, f64)> = r
                .rows
                .iter()
                .map(|x| (format!("{:?}", x.check), x.demand))
                .collect();
            if basis == 0 {
                base = cur.clone();
                if !shear {
                    writeln!(out, "warnings: {:?}", r.warnings).unwrap();
                }
            }
            let mut worst: BTreeMap<String, (f64, f64, f64)> = BTreeMap::new();
            for ((k, a), (_, b)) in base.iter().zip(&cur) {
                let e = worst.entry(k.clone()).or_insert((0.0, 0.0, 0.0));
                if (b - a).abs() > e.0 {
                    *e = ((b - a).abs(), *a, *b);
                }
            }
            let worst: Vec<String> = worst
                .iter()
                .filter(|w| w.1.0 > 0.0)
                .map(|(k, w)| format!("{k}: max|Δ| {:.3} ({:.3}→{:.3})", w.0, w.1, w.2))
                .collect();
            writeln!(
                out,
                "shear {shear} basis {basis} ({}): rows {} NG {} {:?}; warnings {}",
                design_codes::stage_section::SECTION_BASIS[basis as usize],
                r.rows.len(),
                r.n_ng(),
                by,
                r.warnings.len()
            )
            .unwrap();
            if basis > 0 {
                writeln!(out, "    vs gross: {}", worst.join("; ")).unwrap();
            }
        }
    }
    let path = std::env::var("NX_PSC_OUT").unwrap_or_else(|_| "/tmp/psc-basis.txt".into());
    std::fs::write(path, &out).unwrap();
    eprintln!("{out}");
}
