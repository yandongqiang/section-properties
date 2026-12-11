//! Mesh-convergence check for the warping FEM: default mesh vs. one and two
//! extra uniform refinement passes (each ×4 elements).
//!
//! Run: `cargo run --release -p section-properties --example warping_converge -- <shape>`
//! Shapes: IPE300, RHS200x100x8, UPN200, circle, rect, PSC1, PSC3.

use section_properties::geometry::{Point, Polygon};
use section_properties::mesh::{MeshControl, mesh_params_from_control};
use section_properties::plastic::warping::ThinWalledCheck;
use section_properties::plastic::warping_fem::compute_fem_warping_solution_with_params;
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

fn psc(cells: usize) -> Section {
    if cells == 1 {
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
    } else {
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
        let holes = [(-4.55, -1.892), (-1.442, 1.442), (1.892, 4.55)]
            .iter()
            .map(|&(a, b)| poly(&[(a, 0.25), (b, 0.25), (b, 2.22), (a, 2.22)]))
            .collect();
        Section::new(outer, holes)
    }
}

fn main() {
    let name = std::env::args().nth(1).unwrap_or_else(|| "IPE300".into());
    let sec = match name.as_str() {
        "RHS200x100x8" => RectangularHollowSection::from_designation("RHS200X100X8")
            .unwrap()
            .build(),
        "UPN200" => ChannelSection::from_designation("UPN200").unwrap().build(),
        "circle" => CircularSection::new(0.25).build(),
        "rect" => RectangularSection::new(0.4, 0.8).build(),
        "PSC1" => psc(1),
        "PSC3" => psc(3),
        _ => ISection::from_designation("IPE300").unwrap().build(),
    };
    let props = SectionProperties::from_section(&sec);
    let b = sec.bounds();
    let max_dim = (b.1 - b.0).max(b.3 - b.2);
    let mut min_edge = f64::INFINITY;
    for p in std::iter::once(&sec.outer).chain(sec.holes.iter()) {
        let v = &p.vertices;
        for i in 0..v.len() {
            let q = v[(i + 1) % v.len()];
            let d = (q.x - v[i].x).hypot(q.y - v[i].y);
            if d > 1e-9 {
                min_edge = min_edge.min(d);
            }
        }
    }
    let base =
        mesh_params_from_control(MeshControl::Normal, max_dim, min_edge, sec.is_thin_walled());
    let mut prev: Option<[f64; 6]> = None;
    for extra in 0..3usize {
        let mut p = base;
        // Force exactly `default + extra` uniform passes.
        p.target_size = 1e-12;
        p.max_nodes = usize::MAX / 8;
        let default_passes = {
            // Count passes the default parameters would perform.
            let m = section_properties::mesh::mesh_section(&sec, base);
            let m0 = section_properties::mesh::mesh_section(
                &sec,
                section_properties::mesh::MeshParams {
                    max_iterations: 1,
                    target_size: 1e30,
                    ..base
                },
            );
            let mut k = 0;
            let mut e = m0.elements.len();
            while e < m.elements.len() {
                e *= 4;
                k += 1;
            }
            k
        };
        p.max_iterations = default_passes + extra;
        let t = Instant::now();
        match compute_fem_warping_solution_with_params(&sec, &props, 0.3, p) {
            Ok(s) => {
                let v = [
                    s.j,
                    s.iw,
                    s.shear_center.x,
                    s.shear_center.y,
                    s.a_sx,
                    s.a_sy,
                ];
                let rel = prev
                    .map(|pv| {
                        let r = |a: f64, b: f64| {
                            if b.abs() > 0.0 {
                                (a - b).abs() / b.abs()
                            } else {
                                0.0
                            }
                        };
                        format!(
                            "  dJ={:.1e} dIw={:.1e} dAsx={:.1e} dAsy={:.1e}",
                            r(pv[0], v[0]),
                            r(pv[1], v[1]),
                            r(pv[4], v[4]),
                            r(pv[5], v[5])
                        )
                    })
                    .unwrap_or_default();
                println!(
                    "passes {:2} {:7.3}s nodes {:6} J={:.6e} Iw={:.6e} sc=({:.4e},{:.4e}) a_sx={:.6e} a_sy={:.6e}{rel}",
                    p.max_iterations,
                    t.elapsed().as_secs_f64(),
                    s.tri6_mesh.nodes.len(),
                    s.j,
                    s.iw,
                    s.shear_center.x + props.centroid.x,
                    s.shear_center.y + props.centroid.y,
                    s.a_sx,
                    s.a_sy
                );
                prev = Some(v);
            }
            Err(e) => println!("passes {} failed: {e:?}", p.max_iterations),
        }
    }
}
