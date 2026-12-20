//! GUI-free post-processing visualisation core (PP1, 2026-12):
//!
//! * **contour lines** — marching triangles over the drawn plate / solid
//!   surface triangles (`[0,1,2]`, `[0,2,3]` for quads, exactly the
//!   triangles the contour colours), linear interpolation of the
//!   nodal-averaged field, so a line is the level set of what is coloured;
//! * **extrema** — min / max node of a nodal field;
//! * **probe** — sampling along a beam axis (the hover section-force
//!   sampler, so probe numbers equal hover / diagram numbers) or along an
//!   arbitrary polyline over a surface field (barycentric, as hover);
//! * **section-cut resultant** — integration of the internal forces where
//!   a cut plane crosses members and plates: members contribute their
//!   section forces at the crossing station, plates contribute the
//!   membrane / bending / transverse-shear traction integrated along the
//!   intersection segment (2-point Gauss, nodal resultants interpolated).
//!
//! Approximations (labelled partial in the UI): the field is the
//! nodal-averaged contour field (not element Gauss-point values); plate
//! resultants are interpolated from nodal values; solids do not
//! contribute to the section resultant; a cut plane exactly through a
//! node / plate edge is not counted (strict sign change); moment-traction
//! sign follows the element local axes.  Isosurfaces are deferred.

use structural_analysis::FrameAnalysisResult3D;

use crate::scene::{SectionForces3D, ViewportScene};

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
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
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V3) -> Option<V3> {
    let l = norm(a);
    (l.is_finite() && l > 1e-300).then(|| scale(a, 1.0 / l))
}
fn lerp(a: V3, b: V3, t: f64) -> V3 {
    add(a, scale(sub(b, a), t))
}

// ── Contour lines ───────────────────────────────────────────────────────

/// One contour-line segment at `level` (model coordinates).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContourSegment {
    pub a: V3,
    pub b: V3,
    pub level: f64,
}

/// `n` interior contour levels, equally spaced over `[lo, hi]`
/// (`n = 8` → 8 lines at `lo + k·(hi−lo)/9`).  Empty for a degenerate
/// range.
pub fn contour_levels(lo: f64, hi: f64, n: u32) -> Vec<f64> {
    if !(lo.is_finite() && hi.is_finite()) || hi <= lo || n == 0 {
        return Vec::new();
    }
    (1..=n)
        .map(|k| lo + (hi - lo) * k as f64 / (n as f64 + 1.0))
        .collect()
}

/// Marching-triangles contour segments of the nodal field `values` over
/// `faces` (3- or 4-node faces, node indices into `positions`).  Faces
/// with a missing / non-finite corner value are skipped.
pub fn contour_segments(
    faces: &[Vec<usize>],
    positions: &[V3],
    values: &[f64],
    levels: &[f64],
) -> Vec<ContourSegment> {
    let mut out = Vec::new();
    for face in faces {
        let tris: &[[usize; 3]] = match face.len() {
            3 => &[[0, 1, 2]],
            4 => &[[0, 1, 2], [0, 2, 3]],
            _ => continue,
        };
        let Some(corners) = face
            .iter()
            .map(|&n| positions.get(n).copied())
            .collect::<Option<Vec<_>>>()
        else {
            continue;
        };
        let Some(vals) = face
            .iter()
            .map(|&n| values.get(n).copied().filter(|v| v.is_finite()))
            .collect::<Option<Vec<_>>>()
        else {
            continue;
        };
        for t in tris {
            let (p, v) = (
                [corners[t[0]], corners[t[1]], corners[t[2]]],
                [vals[t[0]], vals[t[1]], vals[t[2]]],
            );
            for &level in levels {
                // Edge crossings of the level set (strict sign change, or
                // a corner exactly on the level counted once per edge).
                let mut pts: Vec<V3> = Vec::new();
                for e in 0..3 {
                    let (i, j) = (e, (e + 1) % 3);
                    let (di, dj) = (v[i] - level, v[j] - level);
                    if (di < 0.0 && dj > 0.0) || (di > 0.0 && dj < 0.0) {
                        pts.push(lerp(p[i], p[j], di / (di - dj)));
                    } else if di == 0.0 && dj != 0.0 {
                        pts.push(p[i]);
                    }
                }
                if pts.len() == 2 && norm(sub(pts[0], pts[1])) > 0.0 {
                    out.push(ContourSegment {
                        a: pts[0],
                        b: pts[1],
                        level,
                    });
                }
            }
        }
    }
    out
}

// ── Extrema ─────────────────────────────────────────────────────────────

/// A field extremum at a node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Extremum {
    pub node: usize,
    pub pos: V3,
    pub value: f64,
}

/// `(min, max)` of the finite nodal values (`None` when there are none).
/// Ties keep the first node.
pub fn field_extrema(positions: &[V3], values: &[f64]) -> Option<(Extremum, Extremum)> {
    let mut lo: Option<Extremum> = None;
    let mut hi: Option<Extremum> = None;
    for (i, (&pos, &value)) in positions.iter().zip(values).enumerate() {
        if !value.is_finite() {
            continue;
        }
        let e = Extremum {
            node: i,
            pos,
            value,
        };
        if lo.is_none_or(|l| value < l.value) {
            lo = Some(e);
        }
        if hi.is_none_or(|h| value > h.value) {
            hi = Some(e);
        }
    }
    Some((lo?, hi?))
}

// ── Surface field + probe ───────────────────────────────────────────────

/// Barycentric weights of `p` over a 3- / 4-corner face (drawn triangles),
/// with the outside measure of the best triangle.  `None` for degenerate
/// faces.
fn bary_weights(corners: &[V3], p: V3) -> Option<(Vec<f64>, f64)> {
    let tris: &[[usize; 3]] = match corners.len() {
        3 => &[[0, 1, 2]],
        4 => &[[0, 1, 2], [0, 2, 3]],
        _ => return None,
    };
    let mut best: Option<(Vec<f64>, f64)> = None;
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
        let mut w = vec![0.0; corners.len()];
        w[t[0]] = l1;
        w[t[1]] = l2;
        w[t[2]] = l3;
        let outside = (-l1).max(-l2).max(-l3).max(0.0);
        if best.as_ref().is_none_or(|(_, o)| outside < *o) {
            best = Some((w, outside));
        }
    }
    best
}

/// Surface-field value at `p`: barycentric over the containing face
/// (small tolerance for points on a shared edge), `None` when `p` is not
/// on any face.  Linear scan — probe sample counts are small.
pub fn surface_value(faces: &[Vec<usize>], positions: &[V3], values: &[f64], p: V3) -> Option<f64> {
    let mut best: Option<(f64, f64)> = None; // (outside, value)
    for face in faces {
        let Some(corners) = face
            .iter()
            .map(|&n| positions.get(n).copied())
            .collect::<Option<Vec<_>>>()
        else {
            continue;
        };
        let Some(vals) = face
            .iter()
            .map(|&n| values.get(n).copied().filter(|v| v.is_finite()))
            .collect::<Option<Vec<_>>>()
        else {
            continue;
        };
        let Some((w, outside)) = bary_weights(&corners, p) else {
            continue;
        };
        if outside <= 1e-9 {
            let v: f64 = w.iter().zip(&vals).map(|(a, b)| a * b).sum();
            if best.is_none_or(|(o, _)| outside < o) {
                best = Some((outside, v));
            }
            if outside == 0.0 {
                break;
            }
        }
    }
    best.map(|(_, v)| v)
}

/// One probe sample: arc length `s` from the polyline start, position and
/// sampled value (`None` off the surface / without a result).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProbeSample {
    pub s: f64,
    pub pos: V3,
    pub value: Option<f64>,
}

/// `n` evenly spaced (by arc length) samples along a polyline.
pub fn sample_polyline(points: &[V3], n: usize, f: impl Fn(V3) -> Option<f64>) -> Vec<ProbeSample> {
    if points.len() < 2 || n < 2 {
        return Vec::new();
    }
    let mut cum = vec![0.0];
    for w in points.windows(2) {
        cum.push(cum.last().unwrap() + norm(sub(w[1], w[0])));
    }
    let total = *cum.last().unwrap();
    if !(total > 0.0) {
        return Vec::new();
    }
    (0..n)
        .map(|k| {
            let s = total * k as f64 / (n - 1) as f64;
            let seg = cum
                .windows(2)
                .position(|w| s <= w[1])
                .unwrap_or(cum.len() - 2);
            let (s0, s1) = (cum[seg], cum[seg + 1]);
            let t = if s1 > s0 { (s - s0) / (s1 - s0) } else { 0.0 };
            let pos = lerp(points[seg], points[seg + 1], t.clamp(0.0, 1.0));
            ProbeSample {
                s,
                pos,
                value: f(pos),
            }
        })
        .collect()
}

/// Beam section-force component a probe can plot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BeamComponent {
    N,
    Vy,
    Vz,
    T,
    My,
    Mz,
}

impl BeamComponent {
    pub const ALL: [BeamComponent; 6] = [
        BeamComponent::N,
        BeamComponent::Vy,
        BeamComponent::Vz,
        BeamComponent::T,
        BeamComponent::My,
        BeamComponent::Mz,
    ];
    pub fn label(self) -> &'static str {
        match self {
            BeamComponent::N => "N",
            BeamComponent::Vy => "Vy",
            BeamComponent::Vz => "Vz",
            BeamComponent::T => "T",
            BeamComponent::My => "My",
            BeamComponent::Mz => "Mz",
        }
    }
    pub fn value(self, f: &SectionForces3D) -> f64 {
        match self {
            BeamComponent::N => f.n,
            BeamComponent::Vy => f.vy,
            BeamComponent::Vz => f.vz,
            BeamComponent::T => f.t,
            BeamComponent::My => f.my,
            BeamComponent::Mz => f.mz,
        }
    }
    /// Moment / torque components are moments, the rest forces.
    pub fn is_moment(self) -> bool {
        matches!(
            self,
            BeamComponent::T | BeamComponent::My | BeamComponent::Mz
        )
    }
}

/// `n` section-force samples along member `mi` at stations `x`
/// (the hover sampler: numbers equal hover / diagram values).
pub fn sample_beam(
    scene: &ViewportScene,
    result: &FrameAnalysisResult3D,
    mi: usize,
    n: usize,
) -> Option<Vec<(f64, SectionForces3D)>> {
    if n < 2 {
        return None;
    }
    let l = scene.member_length(mi)?;
    (0..n)
        .map(|k| {
            let xi = k as f64 / (n - 1) as f64;
            scene
                .member_section_forces_closed(mi, xi, result)
                .map(|f| (xi * l, f))
        })
        .collect()
}

/// Probe CSV: `s,x,y,z,value` (SI; empty value off the surface).
pub fn probe_csv(samples: &[ProbeSample]) -> String {
    let mut out = String::from("s,x,y,z,value\n");
    for p in samples {
        let v = p.value.map(|v| format!("{v:.10e}")).unwrap_or_default();
        out.push_str(&format!(
            "{:.10e},{:.10e},{:.10e},{:.10e},{v}\n",
            p.s, p.pos[0], p.pos[1], p.pos[2]
        ));
    }
    out
}

/// Beam-probe CSV: `x,N,Vy,Vz,T,My,Mz` (SI).
pub fn beam_probe_csv(samples: &[(f64, SectionForces3D)]) -> String {
    let mut out = String::from("x,N,Vy,Vz,T,My,Mz\n");
    for (x, f) in samples {
        out.push_str(&format!(
            "{x:.10e},{:.10e},{:.10e},{:.10e},{:.10e},{:.10e},{:.10e}\n",
            f.n, f.vy, f.vz, f.t, f.my, f.mz
        ));
    }
    out
}

// ── Section-cut resultant ───────────────────────────────────────────────

/// Force / moment contributed by one crossed member or plate.  `moment`
/// is about the global origin; [`combine_cut`] moves it to the plane
/// point.  `seg` is the plate intersection segment, `point` the member
/// crossing (or segment midpoint).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutContribution {
    pub force: V3,
    pub moment: V3,
    pub seg: Option<(V3, V3)>,
    pub point: V3,
}

/// Member contribution: section forces `f` at the plane crossing,
/// transformed by the member local axes.  `None` when the member does not
/// strictly cross the plane `dot(n, p) = offset`.
pub fn member_cut(
    pa: V3,
    pb: V3,
    axes: (V3, V3, V3),
    f: &SectionForces3D,
    n: V3,
    offset: f64,
) -> Option<CutContribution> {
    let (da, db) = (dot(n, pa) - offset, dot(n, pb) - offset);
    // Strict crossing, or the I end exactly on the plane with the member
    // on the +n side (counts a node-on-plane once, not twice).
    if !((da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) || (da == 0.0 && db > 0.0)) {
        return None;
    }
    let t = da / (da - db);
    let point = lerp(pa, pb, t);
    let (x, y, z) = axes;
    let force = add(add(scale(x, f.n), scale(y, f.vy)), scale(z, f.vz));
    let mvec = add(add(scale(x, f.t), scale(y, f.my)), scale(z, f.mz));
    Some(CutContribution {
        force,
        moment: add(mvec, cross(point, force)),
        seg: None,
        point,
    })
}

/// Plate intersection segment with the plane (polygon edge crossings,
/// on-plane nodes included).  `None` unless exactly two distinct
/// crossings (partial: a non-convex intersection is not counted; a
/// shared on-plane edge is de-duplicated by the caller).
pub fn plate_cut_segment(corners: &[V3], n: V3, offset: f64) -> Option<(V3, V3)> {
    if corners.len() < 3 {
        return None;
    }
    let mut pts: Vec<V3> = Vec::new();
    for i in 0..corners.len() {
        let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
        let (da, db) = (dot(n, a) - offset, dot(n, b) - offset);
        let p = if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
            Some(lerp(a, b, da / (da - db)))
        } else if da == 0.0 && db != 0.0 {
            Some(a)
        } else if db == 0.0 && da != 0.0 {
            Some(b)
        } else {
            None
        };
        if let Some(p) = p
            && pts.iter().all(|q| norm(sub(*q, p)) > 1e-12)
        {
            pts.push(p);
        }
    }
    (pts.len() == 2).then(|| (pts[0], pts[1]))
}

/// Plate contribution: traction of the membrane / bending / transverse
/// shear resultants integrated along the intersection segment.
/// `nodal` = per-corner `[Nx, Ny, Nxy, Mx, My, Mxy, Qx, Qy]` (element
/// local axes `local_axes`, rows x / y / z), interpolated barycentrically
/// and integrated with 2-point Gauss.  The in-plane cut normal points to
/// the `+n` side, so the force is the traction exerted on that face
/// (partial sign convention, see module docs).
pub fn plate_cut(
    corners: &[V3],
    local_axes: [V3; 3],
    nodal: &[[f64; 8]],
    n: V3,
    offset: f64,
) -> Option<CutContribution> {
    if nodal.len() != corners.len() {
        return None;
    }
    let (a, b) = plate_cut_segment(corners, n, offset)?;
    let len = norm(sub(b, a));
    let that = unit(sub(b, a))?;
    let (ax, ay, az) = (local_axes[0], local_axes[1], local_axes[2]);
    let mut mhat = unit(cross(az, that))?;
    if dot(mhat, n) < 0.0 {
        mhat = scale(mhat, -1.0);
    }
    let (mx, my) = (dot(mhat, ax), dot(mhat, ay));
    let (mut force, mut moment) = ([0.0; 3], [0.0; 3]);
    for g in [0.5 - 0.5 / 3.0f64.sqrt(), 0.5 + 0.5 / 3.0f64.sqrt()] {
        let p = lerp(a, b, g);
        let (w, _) = bary_weights(corners, p)?;
        let r: [f64; 8] =
            std::array::from_fn(|k| w.iter().zip(nodal).map(|(wi, ri)| wi * ri[k]).sum());
        let (nx, ny, nxy, bmx, bmy, mxy, qx, qy) = (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
        let t_local = [nx * mx + nxy * my, nxy * mx + ny * my, qx * mx + qy * my];
        let m_local = [bmx * mx + mxy * my, mxy * mx + bmy * my, 0.0];
        let to_global = |v: V3| add(add(scale(ax, v[0]), scale(ay, v[1])), scale(az, v[2]));
        let fg = scale(to_global(t_local), len * 0.5);
        let mg = scale(to_global(m_local), len * 0.5);
        force = add(force, fg);
        moment = add(moment, add(mg, cross(p, fg)));
    }
    Some(CutContribution {
        force,
        moment,
        seg: Some((a, b)),
        point: lerp(a, b, 0.5),
    })
}

/// Combined section resultant about the plane point, decomposed into
/// normal force `N`, shear components `V_u / V_v`, torque `T` and
/// bending components `M_u / M_v` in the plane basis `(u, v, n)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionResultant {
    pub force: V3,
    /// Moment about `plane_point`.
    pub moment: V3,
    pub plane_point: V3,
    pub basis_u: V3,
    pub basis_v: V3,
    pub normal: V3,
    pub n_force: f64,
    pub v_u: f64,
    pub v_v: f64,
    pub t_moment: f64,
    pub m_u: f64,
    pub m_v: f64,
    pub members: usize,
    pub plates: usize,
}

/// Orthonormal plane basis `(u, v)` with `u × v = n`.
pub fn plane_basis(n: V3) -> (V3, V3) {
    let a = if n[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = unit(cross(a, n)).unwrap_or([1.0, 0.0, 0.0]);
    let v = cross(n, u);
    (u, v)
}

/// Sum contributions into the section resultant about the plane point
/// `n · offset`.
pub fn combine_cut(
    contribs: &[CutContribution],
    n: V3,
    offset: f64,
    members: usize,
    plates: usize,
) -> SectionResultant {
    let plane_point = scale(n, offset);
    let (mut force, mut moment) = ([0.0; 3], [0.0; 3]);
    for c in contribs {
        force = add(force, c.force);
        moment = add(moment, sub(c.moment, cross(plane_point, c.force)));
    }
    let (u, v) = plane_basis(n);
    SectionResultant {
        force,
        moment,
        plane_point,
        basis_u: u,
        basis_v: v,
        normal: n,
        n_force: dot(force, n),
        v_u: dot(force, u),
        v_v: dot(force, v),
        t_moment: dot(moment, n),
        m_u: dot(moment, u),
        m_v: dot(moment, v),
        members,
        plates,
    }
}

/// Section-resultant CSV (SI) plus the along-cut distribution samples
/// `dist` as `(coordinate along u, value)`.
pub fn section_csv(r: &SectionResultant, dist: &[(f64, f64)], component: &str) -> String {
    let mut out = String::from("quantity,value\n");
    for (k, v) in [
        ("N", r.n_force),
        ("V_u", r.v_u),
        ("V_v", r.v_v),
        ("T", r.t_moment),
        ("M_u", r.m_u),
        ("M_v", r.m_v),
        ("Fx", r.force[0]),
        ("Fy", r.force[1]),
        ("Fz", r.force[2]),
        ("Mx", r.moment[0]),
        ("My", r.moment[1]),
        ("Mz", r.moment[2]),
    ] {
        out.push_str(&format!("{k},{v:.10e}\n"));
    }
    out.push_str(&format!("members_crossed,{}\n", r.members));
    out.push_str(&format!("plates_crossed,{}\n", r.plates));
    out.push_str(&format!("\ncoordinate_u,{component}\n"));
    for (s, v) in dist {
        out.push_str(&format!("{s:.10e},{v:.10e}\n"));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid() -> (Vec<V3>, Vec<Vec<usize>>, Vec<f64>) {
        // 2×1 quads over x ∈ [0, 2], y ∈ [0, 1]; field v = x.
        let pos = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [2.0, 1.0, 0.0],
        ];
        let faces = vec![vec![0, 1, 4, 3], vec![1, 2, 5, 4]];
        let vals: Vec<f64> = pos.iter().map(|p| p[0]).collect();
        (pos, faces, vals)
    }

    /// Known field v = x: level 0.5 cuts only the left quad (2 triangle
    /// segments, all at x = 0.5, spanning y ∈ [0, 1]); level 1.5 the
    /// right one; a level outside the range gives nothing.
    #[test]
    fn contour_lines_of_known_field() {
        let (pos, faces, vals) = grid();
        assert_eq!(contour_levels(0.0, 2.0, 3), vec![0.5, 1.0, 1.5]);
        assert!(contour_levels(1.0, 1.0, 8).is_empty());
        let segs = contour_segments(&faces, &pos, &vals, &[0.5]);
        assert_eq!(segs.len(), 2, "{segs:?}");
        let mut ys: Vec<f64> = segs.iter().flat_map(|s| [s.a[1], s.b[1]]).collect();
        ys.sort_by(|a, b| a.total_cmp(b));
        assert!((ys[0] - 0.0).abs() < 1e-12 && (ys[3] - 1.0).abs() < 1e-12);
        for s in &segs {
            assert_eq!(s.level, 0.5);
            assert!((s.a[0] - 0.5).abs() < 1e-12 && (s.b[0] - 0.5).abs() < 1e-12);
        }
        let segs = contour_segments(&faces, &pos, &vals, &[1.5, 3.0]);
        assert_eq!(segs.len(), 2);
        assert!(segs.iter().all(|s| (s.a[0] - 1.5).abs() < 1e-12));
        // NaN corner value: face skipped, no panic.
        let mut bad = vals.clone();
        bad[0] = f64::NAN;
        assert_eq!(contour_segments(&faces, &pos, &bad, &[0.5]).len(), 0);
    }

    #[test]
    fn extrema_skip_nan_and_keep_first_tie() {
        let pos = vec![[0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [3.0, 0.0, 0.0]];
        let (lo, hi) = field_extrema(&pos, &[f64::NAN, -2.0, 5.0, 5.0]).unwrap();
        assert_eq!((lo.node, lo.value), (1, -2.0));
        assert_eq!((hi.node, hi.value), (2, 5.0));
        assert!(field_extrema(&pos, &[f64::NAN; 4]).is_none());
    }

    /// Analytic field v = x + 2y sampled along a polyline: exact values,
    /// arc lengths, and `None` off the surface.
    #[test]
    fn probe_polyline_matches_analytic_field() {
        let (pos, faces, _) = grid();
        let vals: Vec<f64> = pos.iter().map(|p| p[0] + 2.0 * p[1]).collect();
        let line = [[0.0, 0.0, 0.0], [2.0, 1.0, 0.0], [3.0, 1.0, 0.0]];
        let samples = sample_polyline(&line, 9, |p| surface_value(&faces, &pos, &vals, p));
        assert_eq!(samples.len(), 9);
        let total = 5.0f64.sqrt() + 1.0;
        assert!((samples[8].s - total).abs() < 1e-12);
        for sm in &samples[..6] {
            let expect = sm.pos[0] + 2.0 * sm.pos[1];
            assert!(
                (sm.value.unwrap() - expect).abs() < 1e-9,
                "s={} {:?} vs {expect}",
                sm.s,
                sm.value
            );
        }
        // Last sample is past the plate edge (x = 3 > 2).
        assert_eq!(samples[8].value, None);
        let csv = probe_csv(&samples);
        assert!(csv.starts_with("s,x,y,z,value\n"));
        assert_eq!(csv.lines().count(), 10);
    }

    /// Beam probe: simply supported L = 10, central P = 10 kN down.
    /// Moment at midspan = PL/4 = 25 kN·m, zero at the support, linear
    /// in between; samples equal the hover values at the same stations.
    #[test]
    fn beam_probe_matches_statics_and_hover() {
        use structural_model::edit_model::{EditModel, NodalLoadSpec, SupportSpec};
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let mid = m.add_node(5.0, 0.0, 0.0).unwrap();
        let b = m.add_node(10.0, 0.0, 0.0).unwrap();
        m.add_member(a, mid).unwrap();
        m.add_member(mid, b).unwrap();
        m.set_support(a, SupportSpec::pinned()).unwrap();
        let mut roller = SupportSpec::free();
        for d in [
            structural_analysis::Dof3D::Uy,
            structural_analysis::Dof3D::Uz,
            structural_analysis::Dof3D::Rx,
        ] {
            roller.set_dof(d, Some(0.0));
        }
        m.set_support(b, roller).unwrap();
        m.set_nodal_load(mid, NodalLoadSpec::new(0.0, 0.0, -10_000.0, 0.0, 0.0, 0.0))
            .unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        let r = m.to_frame_model().unwrap().solve().unwrap();
        let samples = sample_beam(&scene, &r, 0, 6).unwrap();
        assert_eq!(samples.len(), 6);
        let m_at = |k: usize| samples[k].1.my.abs().max(samples[k].1.mz.abs());
        assert!(m_at(0) < 1e-6, "support moment {}", m_at(0));
        assert!((m_at(5) - 25_000.0).abs() < 1e-6 * 25_000.0, "{}", m_at(5));
        assert!((m_at(2) - 10_000.0).abs() < 1e-6 * 25_000.0, "{}", m_at(2));
        // Shear is constant P/2 on this half.
        for (_, f) in &samples {
            assert!((f.vy.abs().max(f.vz.abs()) - 5_000.0).abs() < 1e-6 * 5_000.0);
        }
        for (k, (x, f)) in samples.iter().enumerate() {
            let xi = k as f64 / 5.0;
            let crate::hover::HoverValue::Member { f: hf, x: hx, .. } =
                crate::hover::member_value(&scene, &r, 0, xi).unwrap()
            else {
                panic!()
            };
            assert_eq!(*x, hx);
            assert_eq!(
                (f.n, f.vy, f.vz, f.t, f.my, f.mz),
                (hf.n, hf.vy, hf.vz, hf.t, hf.my, hf.mz)
            );
        }
        let csv = beam_probe_csv(&samples);
        assert!(csv.starts_with("x,N,Vy,Vz,T,My,Mz\n") && csv.lines().count() == 7);
    }

    /// Hand calc: plate x ∈ [0,2], y ∈ [0,1] (local = global axes),
    /// constant Nx = 1000, Mx = 500; cut plane x = 1 (n = +x).
    /// Segment length 1 along y, traction (1000, 0, 0) → F = (1000,0,0);
    /// moment about the plane point (1,0,0): bending traction (500,0,0)
    /// plus r×F with r = (0, ½, 0) → (500, 0, −500).
    #[test]
    fn plate_cut_resultant_hand_calc() {
        let corners = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let nodal = [[1000.0, 0.0, 0.0, 500.0, 0.0, 0.0, 0.0, 0.0]; 4];
        let c = plate_cut(&corners, axes, &nodal, [1.0, 0.0, 0.0], 1.0).unwrap();
        let (a, b) = c.seg.unwrap();
        assert!((norm(sub(b, a)) - 1.0).abs() < 1e-12);
        let r = combine_cut(&[c], [1.0, 0.0, 0.0], 1.0, 0, 1);
        assert!((r.force[0] - 1000.0).abs() < 1e-9, "{:?}", r.force);
        assert!(r.force[1].abs() < 1e-9 && r.force[2].abs() < 1e-9);
        assert!((r.moment[0] - 500.0).abs() < 1e-9, "{:?}", r.moment);
        assert!(r.moment[1].abs() < 1e-9);
        assert!((r.moment[2] + 500.0).abs() < 1e-9, "{:?}", r.moment);
        // Decomposition: N = 1000 along +x, no shear, torque = Mx part.
        assert!((r.n_force - 1000.0).abs() < 1e-9);
        assert!(r.v_u.abs() < 1e-9 && r.v_v.abs() < 1e-9);
        assert!((r.t_moment - 500.0).abs() < 1e-9);
        // Plane outside the plate: no contribution.  Through its edge
        // (x = 0): the edge segment counts (caller de-duplicates).
        assert!(plate_cut(&corners, axes, &nodal, [1.0, 0.0, 0.0], 3.0).is_none());
        let edge = plate_cut(&corners, axes, &nodal, [1.0, 0.0, 0.0], 0.0).unwrap();
        assert!((edge.force[0] - 1000.0).abs() < 1e-9, "{:?}", edge.force);
        // Linear Nx = 500·x (nodal 0 / 1000): at x = 1, Nx = 500.
        let nodal_lin = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ];
        let c = plate_cut(&corners, axes, &nodal_lin, [1.0, 0.0, 0.0], 1.0).unwrap();
        assert!((c.force[0] - 500.0).abs() < 1e-9, "{:?}", c.force);
    }

    /// Hand calc: member along X cut at x = 2, N = −3000, Vy = 100,
    /// Mz = 4000 (identity axes) → F = (−3000, 100, 0), moment about the
    /// plane point (2,0,0) = (0, 0, 4000); N (normal) = −3000.
    #[test]
    fn member_cut_resultant_hand_calc() {
        let f = SectionForces3D {
            n: -3000.0,
            vy: 100.0,
            vz: 0.0,
            t: 0.0,
            my: 0.0,
            mz: 4000.0,
        };
        let axes = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        let c = member_cut(
            [0.0, 0.0, 0.0],
            [5.0, 0.0, 0.0],
            axes,
            &f,
            [1.0, 0.0, 0.0],
            2.0,
        )
        .unwrap();
        assert_eq!(c.point, [2.0, 0.0, 0.0]);
        let r = combine_cut(&[c], [1.0, 0.0, 0.0], 2.0, 1, 0);
        assert_eq!(r.force, [-3000.0, 100.0, 0.0]);
        assert_eq!(r.moment, [0.0, 0.0, 4000.0]);
        assert_eq!(r.n_force, -3000.0);
        assert!((r.v_u.hypot(r.v_v) - 100.0).abs() < 1e-12);
        // Not crossed: no contribution.  Plane through the I node counts
        // (member on the +n side); through the J node it does not, so a
        // collinear pair sharing the node is counted once.
        assert!(member_cut([0.0; 3], [5.0, 0.0, 0.0], axes, &f, [1.0, 0.0, 0.0], 6.0).is_none());
        assert!(member_cut([0.0; 3], [5.0, 0.0, 0.0], axes, &f, [1.0, 0.0, 0.0], 0.0).is_some());
        assert!(member_cut([0.0; 3], [5.0, 0.0, 0.0], axes, &f, [1.0, 0.0, 0.0], 5.0).is_none());
        let csv = section_csv(&r, &[(0.0, 1.5), (1.0, -2.5)], "Mx");
        assert!(csv.contains("N,-3.0000000000e3"));
        assert!(csv.contains("coordinate_u,Mx"));
    }
}
