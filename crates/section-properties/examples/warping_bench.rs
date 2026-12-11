//! Timing / accuracy bench for the warping FEM (`WarpingProperties::try_from_section`).
//!
//! Run: `cargo run --release -p section-properties --example warping_bench [-- --json out.json] [name-filter]`
//!
//! Prints wall time, mesh size and the key warping results (J, Iw, shear
//! centre, shear areas) for a set of representative library shapes.

use section_properties::geometry::{Point, Polygon};
use section_properties::mesh::MeshControl;
use section_properties::plastic::warping::WarpingProperties;
use section_properties::plastic::warping_fem::compute_fem_warping_solution;
use section_properties::section::Section;
use section_properties::section_library::ParametricSection;
use section_properties::section_library::primitive::{CircularSection, RectangularSection};
use section_properties::section_library::steel::{
    ChannelSection, ISection, RectangularHollowSection,
};
use section_properties::section_properties::SectionProperties;
use std::time::Instant;

fn poly(v: &[(f64, f64)]) -> Polygon {
    Polygon::new(v.iter().map(|&(x, y)| Point::new(x, y)).collect())
}

/// PSC single-cell box: 2.5 m deep, top 12 m, bottom 6.5 m, webs 0.45 m,
/// slabs 0.28/0.25 m, cantilevers tapering 0.5 → 0.2 m, 0.3 m haunches.
fn psc_single_cell() -> Section {
    let outer = poly(&[
        (-3.25, 0.0),
        (3.25, 0.0),
        (3.25, 2.0),
        (6.0, 2.3),
        (6.0, 2.5),
        (-6.0, 2.5),
        (-6.0, 2.3),
        (-3.25, 2.0),
    ]);
    let hole = poly(&[
        (-2.8, 0.25),
        (2.8, 0.25),
        (2.8, 1.92),
        (2.5, 2.22),
        (-2.5, 2.22),
        (-2.8, 1.92),
    ]);
    Section::new(outer, vec![hole])
}

/// PSC 3-cell box: bottom 10 m, top 16 m, 4 webs of 0.45 m.
fn psc_three_cell() -> Section {
    let outer = poly(&[
        (-5.0, 0.0),
        (5.0, 0.0),
        (5.0, 2.0),
        (8.0, 2.3),
        (8.0, 2.5),
        (-8.0, 2.5),
        (-8.0, 2.3),
        (-5.0, 2.0),
    ]);
    let cells = [(-4.55, -1.892), (-1.442, 1.442), (1.892, 4.55)];
    let holes = cells
        .iter()
        .map(|&(a, b)| poly(&[(a, 0.25), (b, 0.25), (b, 2.22), (a, 2.22)]))
        .collect();
    Section::new(outer, holes)
}

fn shapes() -> Vec<(&'static str, Section)> {
    vec![
        ("rect_400x800", RectangularSection::new(0.4, 0.8).build()),
        ("circle_r250", CircularSection::new(0.25).build()),
        (
            "IPE300",
            ISection::from_designation("IPE300").unwrap().build(),
        ),
        (
            "RHS200x100x8",
            RectangularHollowSection::from_designation("RHS200X100X8")
                .unwrap()
                .build(),
        ),
        (
            "UPN200",
            ChannelSection::from_designation("UPN200").unwrap().build(),
        ),
        ("PSC_box_1cell", psc_single_cell()),
        ("PSC_box_3cell", psc_three_cell()),
    ]
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut json_out: Option<String> = None;
    let mut filter: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--json" {
            json_out = args.get(i + 1).cloned();
            i += 2;
        } else {
            filter = Some(args[i].clone());
            i += 1;
        }
    }
    let mut rows = Vec::new();
    for (name, sec) in shapes() {
        if let Some(f) = &filter
            && !name.contains(f.as_str())
        {
            continue;
        }
        let props = SectionProperties::from_section(&sec);
        let t_mesh = Instant::now();
        let sol = compute_fem_warping_solution(&sec, &props, 0.3, MeshControl::Normal);
        let t_normal = t_mesh.elapsed().as_secs_f64();
        let (n_nodes, n_elems) = sol
            .as_ref()
            .map(|s| (s.tri6_mesh.nodes.len(), s.elements.len()))
            .unwrap_or((0, 0));
        let t0 = Instant::now();
        let w = WarpingProperties::try_from_section(&sec, 0.3);
        let dt = t0.elapsed().as_secs_f64();
        match w {
            Ok(w) => {
                println!(
                    "{name:<14} total {dt:8.3}s  (one Normal pass {t_normal:7.3}s)  tri6 nodes {n_nodes:6} elems {n_elems:6}  J={:.6e} Iw={:.6e} sc=({:.6e},{:.6e}) as11={:.6e} as22={:.6e} ay={:.6e} az={:.6e}",
                    w.j, w.iw, w.shear_center.x, w.shear_center.y, w.a_s11, w.a_s22, w.ay, w.az
                );
                rows.push(format!(
                    "{{\"name\":\"{name}\",\"time_s\":{dt},\"nodes\":{n_nodes},\"elems\":{n_elems},\"j\":{:e},\"iw\":{:e},\"scx\":{:e},\"scy\":{:e},\"as11\":{:e},\"as22\":{:e},\"ay\":{:e},\"az\":{:e},\"area\":{:e},\"tau\":{:e}}}",
                    w.j,
                    w.iw,
                    w.shear_center.x,
                    w.shear_center.y,
                    w.a_s11,
                    w.a_s22,
                    w.ay,
                    w.az,
                    w.area,
                    w.tau_sv_max_unit
                ));
            }
            Err(e) => println!("{name:<14} FAILED after {dt:.3}s: {e:?}"),
        }
    }
    if let Some(p) = json_out {
        std::fs::write(p, format!("[\n{}\n]\n", rows.join(",\n"))).unwrap();
    }
}
