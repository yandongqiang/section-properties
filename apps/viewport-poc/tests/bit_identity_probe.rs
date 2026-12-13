//! Bit-identity probe for refactors (crate-restructure round, 2026-12-11).
//!
//! `#[ignore]`d: run explicitly with `NX_PROBE_DIR=<dir> cargo test --release
//! --test bit_identity_probe -- --ignored --nocapture`.  Every value is written
//! with `{:?}` (shortest round-trip float formatting), so two dumps are
//! byte-identical iff the results are bit-identical.  Compare the files of two
//! builds with `sha256sum` / `diff`.

use std::fmt::Write as _;

use viewport_poc::app_state::{AnalysisResult, Project};

fn out_dir() -> std::path::PathBuf {
    let d = std::env::var("NX_PROBE_DIR").unwrap_or_else(|_| "probe-out".into());
    let p = std::path::PathBuf::from(d);
    std::fs::create_dir_all(&p).unwrap();
    p
}

fn dump_analysis(an: &AnalysisResult) -> String {
    let mut s = String::new();
    for c in &an.cases {
        writeln!(s, "case {} {:?}", c.name, c.result).unwrap();
    }
    for c in &an.combinations {
        writeln!(s, "combo {} {:?} min {:?}", c.name, c.result, c.min).unwrap();
    }
    writeln!(s, "dynamics {:?}", an.dynamics).unwrap();
    writeln!(s, "moving {:?}", an.moving).unwrap();
    if let Some(st) = &an.stages {
        writeln!(s, "stage names {:?}", st.stage_names).unwrap();
        for (n, r) in &st.cs_cases {
            writeln!(s, "cs {n} {r:?}").unwrap();
        }
        writeln!(s, "losses {:?}", st.tendon_losses).unwrap();
        writeln!(s, "birth {:?}", st.birth).unwrap();
    }
    writeln!(s, "cable {:?}", an.cable).unwrap();
    writeln!(s, "cable_linear {:?}", an.cable_linear).unwrap();
    s
}

fn solve(name: &str, m: viewport_poc::EditModel) -> Project {
    let mut p = Project::empty();
    p.load_model(name.into(), m);
    p.solve().unwrap();
    p
}

#[test]
#[ignore]
fn probe_dump() {
    let dir = out_dir();
    let mut summary = String::new();

    // P9 PSC demo: full analysis + PSC design rows.
    {
        let p = solve("p9", viewport_poc::psc_design::p9_demo_bridge());
        let an = p.analysis.as_ref().unwrap();
        let r = viewport_poc::psc_design::run(p.model.as_ref().unwrap(), an).unwrap();
        std::fs::write(dir.join("p9_analysis.txt"), dump_analysis(an)).unwrap();
        std::fs::write(dir.join("p9_psc.txt"), format!("{r:?}")).unwrap();
        writeln!(summary, "P9 PSC rows {} NG {}", r.rows.len(), r.n_ng()).unwrap();
    }
    // P7 moving-load demo.
    {
        let p = solve("p7", viewport_poc::moving::p7_demo_bridge());
        let an = p.analysis.as_ref().unwrap();
        std::fs::write(dir.join("p7_analysis.txt"), dump_analysis(an)).unwrap();
        if let Some(c) = an.combinations.first() {
            let _ = c;
        }
    }
    // P8 construction-stage demo.
    {
        let p = solve("p8", viewport_poc::stage::p8_demo_bridge());
        std::fs::write(
            dir.join("p8_analysis.txt"),
            dump_analysis(p.analysis.as_ref().unwrap()),
        )
        .unwrap();
    }
    // P6 dynamics demo.
    {
        let (m, _) = viewport_poc::dynamics::p6_demo_frame();
        let p = solve("p6", m);
        std::fs::write(
            dir.join("p6_analysis.txt"),
            dump_analysis(p.analysis.as_ref().unwrap()),
        )
        .unwrap();
    }
    // P10b backward CS of the cable-stayed wizard.
    {
        use viewport_poc::cable::{CableStayedInput, cable_stayed_wizard};
        let input = CableStayedInput {
            stages: true,
            ..Default::default()
        };
        let p = solve("cs", cable_stayed_wizard(&input).unwrap());
        let model = p.model.as_ref().unwrap();
        let an = p.analysis.as_ref().unwrap();
        let out = model.run_backward(&an.cases).unwrap();
        std::fs::write(dir.join("p10_analysis.txt"), dump_analysis(an)).unwrap();
        std::fs::write(dir.join("p10b_backward.txt"), format!("{out:?}")).unwrap();
        writeln!(summary, "P10b closure {:?}", out.closure).unwrap();
    }
    // Scordelis–Lo roof through the shell wizard.
    {
        use structural_analysis::Dof3D;
        use viewport_poc::SupportSpec;
        use viewport_poc::ucs::Ucs;
        use viewport_poc::wizards::{PlaceOptions, ShellInput, place, shell};
        let g = shell(&ShellInput::default()).unwrap();
        let mut lib = viewport_poc::EditModel::new();
        let rho = 90.0 / (0.25 * viewport_poc::edit_model::GRAVITY);
        let mat = lib
            .add_material(viewport_poc::properties::MaterialProp::user(
                viewport_poc::properties::MaterialId(1),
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
            .find(|n| {
                let q = m.node(*n).unwrap();
                (q.x - 25.0).abs() < 1e-9 && q.y.abs() < 1e-9
            })
            .unwrap();
        let mut s = SupportSpec::free();
        s.set_dof(Dof3D::Ux, Some(0.0));
        m.set_support(crown, s).unwrap();
        let case = m.active_case();
        m.set_case_self_weight(case, true).unwrap();
        let r = m.to_frame_model().unwrap().solve().unwrap();
        let edge = m
            .nodes()
            .iter()
            .position(|n| {
                (n.x - 25.0).abs() < 1e-9
                    && (n.y.abs() - 25.0 * 40f64.to_radians().sin()).abs() < 1e-9
            })
            .unwrap();
        // Z up (format v5): vertical = Uz (was Uy before Part 1.5).
        let uy = -r.displacements[edge * 6 + 2];
        std::fs::write(dir.join("scordelis.txt"), format!("{r:?}")).unwrap();
        writeln!(summary, "Scordelis-Lo uy {uy:?}").unwrap();
    }
    // Section properties of representative shapes.
    {
        use viewport_poc::properties::{PscKind, PscParams, SectionShape, UserShape, compute};
        let shapes = [
            SectionShape::Psc(PscParams::default_of(PscKind::OneCell)),
            SectionShape::Psc(PscParams::default_of(PscKind::NCell)),
            SectionShape::Psc(PscParams::default_of(PscKind::T)),
            SectionShape::User(UserShape::I {
                h: 0.3,
                b: 0.15,
                tw: 0.0071,
                tf: 0.0107,
            }),
            SectionShape::User(UserShape::Box {
                b: 0.2,
                h: 0.1,
                tw: 0.008,
                tf: 0.008,
            }),
        ];
        let mut s = String::new();
        for sh in &shapes {
            writeln!(s, "{:?}", compute(sh)).unwrap();
        }
        std::fs::write(dir.join("sections.txt"), s).unwrap();
    }
    std::fs::write(dir.join("summary.txt"), &summary).unwrap();
    println!("{summary}");
}
