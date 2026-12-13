//! GUI-free result hover values (results & construction-stage display
//! round, 2026-12).
//!
//! The viewport picks the object under the cursor with the same 12 px
//! priority as selection (node > member > plate) and asks this module for
//! the numbers to show:
//!
//! * **node** — the six displacement components (Displacement / Deformed
//!   modes) or the six reaction components (Reaction mode, supported nodes);
//!   exactly the values of the result displacement / reaction tables;
//! * **member** — the section forces `N, Vy, Vz, T, My, Mz` at the hovered
//!   station (statics of the end forces + member loads, the same sampler as
//!   the force diagrams), plus the station `x`; at `x = 0` / `x = L` they
//!   are the table's `I` / `J` end forces in section sign convention;
//! * **plate** — the contour value at the hovered point (barycentric over
//!   the drawn triangles of the nodal-averaged values, i.e. what the colour
//!   shows) and the element-centre value of the plate result table.
//!
//! Values are SI; the GUI converts to display units.

use structural_analysis::{FrameAnalysisResult3D, ShellComponent, SolidComponent};

use crate::scene::{SectionForces3D, ViewportScene};

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Normalised position `ξ ∈ [0, 1]` on segment `pi–pj` closest to the ray
/// `origin + t·dir` (exact in perspective and orthographic views, unlike a
/// screen-space parameter).
pub fn member_xi_from_ray(pi: V3, pj: V3, origin: V3, dir: V3) -> Option<f64> {
    let u = sub(pj, pi);
    let w0 = sub(pi, origin);
    let (a, b, c) = (dot(u, u), dot(u, dir), dot(dir, dir));
    let (d, e) = (dot(u, w0), dot(dir, w0));
    let den = a * c - b * b;
    if a.is_nan() || a <= 1e-24 || !den.is_finite() {
        return None;
    }
    let s = if den.abs() < 1e-14 * a * c {
        0.5
    } else {
        (b * e - c * d) / den
    };
    s.is_finite().then(|| s.clamp(0.0, 1.0))
}

/// What the cursor is over.
#[derive(Debug, Clone, PartialEq)]
pub enum HoverValue {
    /// Node displacements `[ux, uy, uz, rx, ry, rz]`.
    NodeDisplacement { id: u32, u: [f64; 6] },
    /// Node reactions `[FX, FY, FZ, MX, MY, MZ]`.
    NodeReaction { id: u32, r: [f64; 6] },
    /// Member section forces at station `x` (m) of length `l`.
    Member {
        id: u32,
        x: f64,
        l: f64,
        f: SectionForces3D,
    },
    /// Plate contour value at the point and element-centre table value.
    Plate {
        id: u32,
        component: ShellComponent,
        at_point: f64,
        at_centre: f64,
    },
    /// Solid contour value at the point and element-centroid value.
    Solid {
        id: u32,
        component: SolidComponent,
        value: f64,
        at_centroid: f64,
    },
}

/// Node displacements of node index `ni`.
pub fn node_displacement(r: &FrameAnalysisResult3D, ni: usize) -> Option<[f64; 6]> {
    let s = r.displacements.get(6 * ni..6 * ni + 6)?;
    Some(std::array::from_fn(|k| s[k]))
}

/// Node reactions of node index `ni`.
pub fn node_reaction(r: &FrameAnalysisResult3D, ni: usize) -> Option<[f64; 6]> {
    let s = r.reactions.get(6 * ni..6 * ni + 6)?;
    Some(std::array::from_fn(|k| s[k]))
}

/// Member hover at `xi`.
pub fn member_value(
    scene: &ViewportScene,
    r: &FrameAnalysisResult3D,
    mi: usize,
    xi: f64,
) -> Option<HoverValue> {
    let l = scene.member_length(mi)?;
    let f = scene.member_section_forces_closed(mi, xi, r)?;
    Some(HoverValue::Member {
        id: scene.member_ids.get(mi)?.0,
        x: xi.clamp(0.0, 1.0) * l,
        l,
        f,
    })
}

/// Barycentric interpolation of corner `values` at `p` over the drawn
/// triangles (`[0,1,2]`, `[0,2,3]` for quads), as the contour colours.
pub fn plate_point_value(corners: &[V3], values: &[f64], p: V3) -> Option<f64> {
    let tris: &[[usize; 3]] = match corners.len() {
        3 => &[[0, 1, 2]],
        4 => &[[0, 1, 2], [0, 2, 3]],
        _ => return None,
    };
    if values.len() != corners.len() {
        return None;
    }
    let mut best: Option<(f64, f64)> = None; // (outside measure, value)
    for t in tris {
        let (a, b, c) = (corners[t[0]], corners[t[1]], corners[t[2]]);
        let n = cross(sub(b, a), sub(c, a));
        let nn = dot(n, n);
        if nn < 1e-30 {
            continue;
        }
        let l1 = dot(cross(sub(c, b), sub(p, b)), n) / nn;
        let l2 = dot(cross(sub(a, c), sub(p, c)), n) / nn;
        let l3 = 1.0 - l1 - l2;
        let v = l1 * values[t[0]] + l2 * values[t[1]] + l3 * values[t[2]];
        let outside = (-l1).max(-l2).max(-l3).max(0.0);
        if best.is_none_or(|(o, _)| outside < o) {
            best = Some((outside, v));
        }
    }
    best.map(|(_, v)| v)
}

/// Plate hover: plate index `k` of the result, hit point `p`, nodal-averaged
/// `nodal` values (from `nodal_averaged_shell_results`).
pub fn plate_value(
    r: &FrameAnalysisResult3D,
    k: usize,
    id: u32,
    corners: &[V3],
    nodal: &[f64],
    component: ShellComponent,
    p: V3,
) -> Option<HoverValue> {
    let sr = r.shell_results.get(k)?;
    let vals: Option<Vec<f64>> = sr.nodes.iter().map(|&n| nodal.get(n).copied()).collect();
    let at_point = plate_point_value(corners, &vals?, p)?;
    Some(HoverValue::Plate {
        id,
        component,
        at_point,
        at_centre: sr.at_centroid.value(component),
    })
}

/// Nodal-averaged solid component values (mean of the `at_nodes` values
/// of every solid sharing the node), indexed by node index; `NaN` where
/// no solid touches the node.  `n_nodes` sizes the output.
pub fn nodal_averaged_solid_values(
    r: &FrameAnalysisResult3D,
    c: SolidComponent,
    n_nodes: usize,
) -> Vec<f64> {
    let mut sum = vec![0.0f64; n_nodes];
    let mut cnt = vec![0usize; n_nodes];
    for sr in &r.solid_results {
        for (k, &n) in sr.nodes.iter().enumerate() {
            if let (Some(s), Some(p)) = (sum.get_mut(n), sr.at_nodes.get(k)) {
                *s += p.value(c);
                cnt[n] += 1;
            }
        }
    }
    sum.into_iter()
        .zip(cnt)
        .map(|(s, k)| if k > 0 { s / k as f64 } else { f64::NAN })
        .collect()
}

/// Solid hover: solid index `k` of the result, hit face corners and the
/// nodal-averaged `nodal` values (from
/// [`nodal_averaged_solid_values`]); the point value is barycentric over
/// the face, as the contour colours.
pub fn solid_value(
    r: &FrameAnalysisResult3D,
    k: usize,
    id: u32,
    face_corners: &[V3],
    face_nodes: &[usize],
    nodal: &[f64],
    component: SolidComponent,
    p: V3,
) -> Option<HoverValue> {
    let sr = r.solid_results.get(k)?;
    let vals: Option<Vec<f64>> = face_nodes.iter().map(|&n| nodal.get(n).copied()).collect();
    let value = plate_point_value(face_corners, &vals?, p)?;
    Some(HoverValue::Solid {
        id,
        component,
        value,
        at_centroid: sr.at_centroid.value(component),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use structural_model::edit_model::EditModel;

    #[test]
    fn ray_station_is_exact_in_3d() {
        // Member along X from 0 to 10; ray straight down through x = 3.
        let xi = member_xi_from_ray(
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [3.0, 5.0, 20.0],
            [0.0, 0.0, -1.0],
        )
        .unwrap();
        assert!((xi - 0.3).abs() < 1e-12);
        // Oblique ray (perspective-like) through x = 7.5.
        let o = [0.0, -10.0, 10.0];
        let d = sub([7.5, 0.0, 0.0], o);
        let xi = member_xi_from_ray([0.0, 0.0, 0.0], [10.0, 0.0, 0.0], o, d).unwrap();
        assert!((xi - 0.75).abs() < 1e-12);
        // Beyond the end clamps.
        let xi = member_xi_from_ray(
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [15.0, 0.0, 9.0],
            [0.0, 0.0, -1.0],
        )
        .unwrap();
        assert_eq!(xi, 1.0);
    }

    #[test]
    fn plate_point_value_is_linear_and_exact_at_corners() {
        let c = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let v = [1.0, 3.0, 5.0, 7.0];
        for (k, p) in c.iter().enumerate() {
            assert!((plate_point_value(&c, &v, *p).unwrap() - v[k]).abs() < 1e-12);
        }
        // Midpoint of the shared diagonal 0–2: average of 1 and 5.
        assert!((plate_point_value(&c, &v, [1.0, 0.5, 0.0]).unwrap() - 3.0).abs() < 1e-12);
        let tri = &c[..3];
        assert!((plate_point_value(tri, &v[..3], [2.0, 0.5, 0.0]).unwrap() - 4.0).abs() < 1e-12);
    }

    /// Hover numbers equal the result tables: node displacement / reaction
    /// rows, member `I` / `J` end-force rows (section sign convention), plate
    /// element-centre row and the nodal-averaged contour value at a node.
    #[test]
    fn hover_values_match_result_tables() {
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(4.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(8.0, 0.0, 3.0).unwrap();
        m.add_member(n0, n1).unwrap();
        m.add_member(n1, n2).unwrap();
        use structural_model::edit_model::{NodalLoadSpec, SupportSpec};
        m.set_support(n0, SupportSpec::fixed()).unwrap();
        m.set_support(n2, SupportSpec::pinned()).unwrap();
        m.set_nodal_load(
            n1,
            NodalLoadSpec::new(5.0e3, 2.0e3, -30.0e3, 0.0, 1.0e3, 0.0),
        )
        .unwrap();
        let case = m.active_case();
        m.set_case_self_weight(case, true).unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        let r = m.to_frame_model().unwrap().solve().unwrap();
        for ni in 0..3 {
            assert_eq!(
                node_displacement(&r, ni).unwrap().to_vec(),
                r.displacements[6 * ni..6 * ni + 6].to_vec()
            );
            assert_eq!(
                node_reaction(&r, ni).unwrap().to_vec(),
                r.reactions[6 * ni..6 * ni + 6].to_vec()
            );
        }
        for mi in 0..2 {
            let e = r.member_end_forces[mi];
            let HoverValue::Member { f: fi, x, .. } = member_value(&scene, &r, mi, 0.0).unwrap()
            else {
                panic!()
            };
            assert_eq!(x, 0.0);
            // I end: N = −Fx_i, Vy = Fy_i, Vz = Fz_i, T = −Mx_i, My = −My_i, Mz = −Mz_i.
            let tol = 1e-9 * e.iter().fold(1.0f64, |a, v| a.max(v.abs()));
            for (h, t) in [
                (fi.n, -e[0]),
                (fi.vy, e[1]),
                (fi.vz, e[2]),
                (fi.t, -e[3]),
                (fi.my, -e[4]),
                (fi.mz, -e[5]),
            ] {
                assert!((h - t).abs() <= tol, "I end {h} vs {t}");
            }
            // J end (equilibrium of the whole member): N = Fx_j, Vy = −Fy_j,
            // Vz = −Fz_j, T = Mx_j, My = My_j, Mz = Mz_j.
            let HoverValue::Member { f: fj, x, l, .. } = member_value(&scene, &r, mi, 1.0).unwrap()
            else {
                panic!()
            };
            assert_eq!(x, l);
            for (h, t) in [
                (fj.n, e[6]),
                (fj.vy, -e[7]),
                (fj.vz, -e[8]),
                (fj.t, e[9]),
                (fj.my, e[10]),
                (fj.mz, e[11]),
            ] {
                assert!(
                    (h - t).abs() <= tol,
                    "J end comp {} mi {mi}: {h} vs {t}",
                    [fj.n, fj.vy, fj.vz, fj.t, fj.my, fj.mz]
                        .iter()
                        .position(|v| *v == h)
                        .unwrap()
                );
            }
        }
    }

    /// Self-weight is not a scene member load: the closed sampler still
    /// gives wL²/8 at midspan of a simply supported beam (the plain statics
    /// sampler, which never saw the self-weight, gave wL²/4 there and a
    /// non-zero moment at the far support).
    #[test]
    fn self_weight_midspan_moment_is_exact() {
        use structural_model::edit_model::SupportSpec;
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(10.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::pinned()).unwrap();
        let mut roller = SupportSpec::free();
        use structural_analysis::Dof3D;
        for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx] {
            roller.set_dof(d, Some(0.0));
        }
        m.set_support(b, roller).unwrap();
        let case = m.active_case();
        m.set_case_self_weight(case, true).unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        let r = m.to_frame_model().unwrap().solve().unwrap();
        let e = r.member_end_forces[0];
        // Total vertical load = sum of the end shears (global Z, member along X).
        let w_l = (e[2] + e[8]).abs();
        assert!(w_l > 0.0);
        let HoverValue::Member { f, .. } = member_value(&scene, &r, 0, 0.5).unwrap() else {
            panic!()
        };
        let expect = w_l * 10.0 / 8.0;
        let mmax = f.my.abs().max(f.mz.abs());
        assert!((mmax - expect).abs() <= 1e-9 * expect, "{mmax} vs {expect}");
    }

    #[test]
    fn plate_hover_matches_plate_table_and_contour() {
        use structural_model::ucs::Ucs;
        use structural_model::wizards::{PlaceOptions, PlateInput, place, plate};
        let g = plate(&PlateInput::default()).unwrap();
        let (mut m, _) =
            place(&EditModel::new(), &g, &PlaceOptions::default(), Ucs::GLOBAL).unwrap();
        let case = m.active_case().0;
        m.edit_plates(|d| {
            for pl in d.plates.clone() {
                d.pressures.push(structural_model::plate::PlatePressure {
                    plate: pl.id,
                    case,
                    p: -10.0e3,
                    dir: structural_model::plate::PressureDir::GlobalZ,
                });
            }
        })
        .unwrap();
        let r = m.to_frame_model().unwrap().solve().unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        let c = ShellComponent::Mx;
        let nodal = structural_analysis::nodal_averaged_shell_results(&r, c);
        let k = r.shell_results.len() / 2;
        let sr = &r.shell_results[k];
        let corners: Vec<V3> = sr.nodes.iter().map(|&n| scene.node_positions[n]).collect();
        let id = m.plates().plates[k].id;
        // At a corner: the nodal average (contour value at that node).
        let HoverValue::Plate {
            at_point,
            at_centre,
            ..
        } = plate_value(&r, k, id, &corners, &nodal, c, corners[0]).unwrap()
        else {
            panic!()
        };
        assert!((at_point - nodal[sr.nodes[0]]).abs() <= 1e-12 * nodal[sr.nodes[0]].abs().max(1.0));
        // Element centre value = plate table row.
        assert_eq!(at_centre, sr.at_centroid.value(c));
    }
}
