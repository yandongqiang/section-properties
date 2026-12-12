//! Demo deltas of the 考虑剪切变形 (Timoshenko) option: each demo solved with
//! the option off (Euler-Bernoulli) and on.  Ignored by default (release,
//! minutes); writes `$NX_SHEAR_OUT` (default /tmp/shear-deltas.txt).
//!
//! `cargo test -p structural-model --release --test shear_demo_deltas -- --ignored --nocapture`

mod zup_common;

use std::fmt::Write as _;
use structural_model::EditModel;
use structural_model::app_state::Project;
use zup_common::solve;

struct Metrics {
    uz: Vec<(String, f64)>,
    omega: Vec<f64>,
    psc: Option<(usize, usize)>,
    closure: Option<String>,
}

fn metrics(p: &Project, psc: bool, bw: bool) -> Metrics {
    let an = p.analysis.as_ref().unwrap();
    let mut uz = Vec::new();
    for c in an.cases.iter().take(4) {
        let m = c
            .result
            .displacements
            .chunks(6)
            .map(|d| d[2].abs())
            .fold(0.0, f64::max);
        uz.push((c.name.clone(), m));
    }
    if let Some(mv) = &an.moving {
        for c in mv.cases.iter().take(2) {
            let m = c
                .min
                .displacements
                .chunks(6)
                .map(|d| d[2].abs())
                .fold(0.0, f64::max);
            uz.push((format!("moving {} min", c.name), m));
        }
    }
    let omega = an
        .dynamics
        .modal
        .as_ref()
        .map(|m| m.omega.iter().take(3).copied().collect())
        .unwrap_or_default();
    let model = p.model.as_ref().unwrap();
    let psc = psc.then(|| {
        let r = structural_model::psc_design::run(model, an).unwrap();
        (r.rows.len(), r.n_ng())
    });
    let closure = bw.then(|| format!("{:?}", model.run_backward(&an.cases).unwrap().closure));
    Metrics {
        uz,
        omega,
        psc,
        closure,
    }
}

#[test]
#[ignore]
fn shear_deformation_demo_deltas() {
    use structural_model::cable::{CableStayedInput, cable_stayed_wizard};
    let models: Vec<(&str, EditModel, bool, bool)> = vec![
        (
            "p9 PSC",
            structural_model::psc_design::p9_demo_bridge(),
            true,
            false,
        ),
        (
            "p7 moving",
            structural_model::moving::p7_demo_bridge(),
            false,
            false,
        ),
        (
            "p8 stages",
            structural_model::stage::p8_demo_bridge(),
            false,
            false,
        ),
        (
            "p6 frame",
            structural_model::dynamics::p6_demo_frame().0,
            false,
            false,
        ),
        (
            "cable-stayed",
            cable_stayed_wizard(&CableStayedInput {
                stages: true,
                ..Default::default()
            })
            .unwrap(),
            false,
            true,
        ),
        (
            "p9 variant: girder linked to its PSC box design section",
            p9_linked(),
            true,
            false,
        ),
        (
            "frame wizard 3 bays x 3 storeys, EN IPE400, self weight",
            frame_ipe(),
            false,
            false,
        ),
        (
            "transfer beam 6 m, rect 0.6 x 1.5, self weight",
            deep_beam(),
            false,
            false,
        ),
    ];
    let mut out = String::new();
    for (name, m, psc, bw) in models {
        let mut off = m.clone();
        off.set_shear_deformation(false);
        let mut on = m;
        on.set_shear_deformation(true);
        let a = metrics(&solve(name, off), psc, bw);
        let b = metrics(&solve(name, on), psc, bw);
        writeln!(out, "## {name}").unwrap();
        for ((k, x), (_, y)) in a.uz.iter().zip(&b.uz) {
            writeln!(
                out,
                "max|Uz| {k}: EB {x:.6e} Timo {y:.6e} Δ {:+.3}%",
                100.0 * (y - x) / x.max(1e-300)
            )
            .unwrap();
        }
        for (i, (x, y)) in a.omega.iter().zip(&b.omega).enumerate() {
            writeln!(
                out,
                "f{}: EB {:.5} Hz Timo {:.5} Hz Δ {:+.3}%",
                i + 1,
                x / std::f64::consts::TAU,
                y / std::f64::consts::TAU,
                100.0 * (y - x) / x
            )
            .unwrap();
        }
        if let (Some(x), Some(y)) = (a.psc, b.psc) {
            writeln!(out, "PSC rows/NG: EB {x:?} Timo {y:?}").unwrap();
        }
        if let (Some(x), Some(y)) = (&a.closure, &b.closure) {
            writeln!(out, "backward closure: EB {x} Timo {y}").unwrap();
        }
    }
    let path = std::env::var("NX_SHEAR_OUT").unwrap_or_else(|_| "/tmp/shear-deltas.txt".into());
    std::fs::write(path, &out).unwrap();
    eprintln!("{out}");
}

fn p9_linked() -> EditModel {
    use structural_model::edit_model::MemberId;
    use structural_model::properties::SectionId;
    let mut m = structural_model::psc_design::p9_demo_bridge();
    let sid = m.loads().psc.design_sections[0].1;
    let ids: Vec<MemberId> = m.members().iter().map(|x| x.id).collect();
    m.assign_properties(&ids, None, Some(SectionId(sid)))
        .unwrap();
    m
}

fn frame_ipe() -> EditModel {
    use structural_model::edit_model::MemberId;
    use structural_model::properties::{DbFamily, SectionShape};
    use structural_model::ucs::Ucs;
    use structural_model::wizards::{FrameInput, PlaceOptions, frame, place};
    let g = frame(&FrameInput::default()).unwrap();
    let (mut m, _) = place(
        &EditModel::new(),
        &g,
        &PlaceOptions {
            replace: true,
            ..Default::default()
        },
        Ucs::GLOBAL,
    )
    .unwrap();
    let sid = m
        .add_section(
            "IPE400",
            SectionShape::Db {
                family: DbFamily::EnI,
                designation: "IPE400".into(),
            },
        )
        .unwrap();
    let ids: Vec<MemberId> = m.members().iter().map(|x| x.id).collect();
    m.assign_properties(&ids, None, Some(sid)).unwrap();
    let c = m.active_case();
    m.set_case_self_weight(c, true).unwrap();
    m.edit_loads(|l| {
        l.analysis.eigen = Some(structural_model::dynamics::EigenControl {
            n_modes: 3,
            ..Default::default()
        })
    })
    .unwrap();
    m
}

fn deep_beam() -> EditModel {
    use structural_model::edit_model::SupportSpec;
    use structural_model::properties::{SectionShape, UserShape};
    let mut m = EditModel::new();
    let n: Vec<_> = (0..=6)
        .map(|k| m.add_node(k as f64, 0.0, 0.0).unwrap())
        .collect();
    let ids: Vec<_> = n
        .windows(2)
        .map(|w| m.add_member(w[0], w[1]).unwrap())
        .collect();
    let sid = m
        .add_section(
            "R",
            SectionShape::User(UserShape::SolidRect { b: 0.6, h: 1.5 }),
        )
        .unwrap();
    m.assign_properties(&ids, None, Some(sid)).unwrap();
    m.set_support(
        n[0],
        SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), Some(0.0), None, None]),
    )
    .unwrap();
    m.set_support(
        n[6],
        SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, None]),
    )
    .unwrap();
    let c = m.active_case();
    m.set_case_self_weight(c, true).unwrap();
    m.edit_loads(|l| {
        l.analysis.eigen = Some(structural_model::dynamics::EigenControl {
            n_modes: 3,
            ..Default::default()
        })
    })
    .unwrap();
    m
}
