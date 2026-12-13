//! Real section outlines for the 3-D "solid" member view (GUI optimisation
//! round, render quality).
//!
//! A member's [`SectionShape`] is turned into its outline loops (outer CCW,
//! holes CW) in member-local `(u, v)` = `(y, z)` coordinates centred on the
//! section centroid, plus a cap triangulation (holes bridged), so the GPU
//! renderer can extrude PSC boxes, I / T shapes, tubes … instead of the
//! stiffness-equivalent rectangle.  Built once per section when the scene is
//! rebuilt (model edits), not per frame.

use crate::Polygon;
use crate::mesh::triangulation::triangulate_section_bridged;

use super::shapes::{SectionShape, shape_section};

/// Extrudable section outline in local `(y, z)` metres, centroid at origin.
#[derive(Debug, Clone, PartialEq)]
pub struct SectionSolid {
    /// Outline loops: `[0]` outer (CCW), the rest holes (CW).
    pub loops: Vec<Vec<[f64; 2]>>,
    /// Cap vertices and CCW triangles (outer minus holes).
    pub cap_pts: Vec<[f64; 2]>,
    pub cap_tris: Vec<[usize; 3]>,
}

fn signed_area(p: &[[f64; 2]]) -> f64 {
    let n = p.len();
    (0..n)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        * 0.5
}

fn centroid(p: &[[f64; 2]]) -> ([f64; 2], f64) {
    let a = signed_area(p);
    let n = p.len();
    let (mut cx, mut cy) = (0.0, 0.0);
    for i in 0..n {
        let (s, t) = (p[i], p[(i + 1) % n]);
        let cr = s[0] * t[1] - t[0] * s[1];
        cx += (s[0] + t[0]) * cr;
        cy += (s[1] + t[1]) * cr;
    }
    if a.abs() < 1e-30 {
        return ([0.0, 0.0], 0.0);
    }
    ([cx / (6.0 * a), cy / (6.0 * a)], a)
}

/// Outline of `shape` (tapered → its i end), or `None` for value-only /
/// degenerate sections (the renderer then keeps the equivalent rectangle).
pub fn from_shape(shape: &SectionShape) -> Option<SectionSolid> {
    let shape = match shape {
        SectionShape::Tapered { i, .. } => i.as_ref(),
        s => s,
    };
    if matches!(shape, SectionShape::Value(_)) {
        return None;
    }
    let section = shape_section(shape).ok()??;
    let to2 =
        |poly: &Polygon| -> Vec<[f64; 2]> { poly.vertices.iter().map(|p| [p.x, p.y]).collect() };
    let mut outer = to2(&section.outer);
    if outer.len() < 3 {
        return None;
    }
    if signed_area(&outer) < 0.0 {
        outer.reverse();
    }
    let mut holes: Vec<Vec<[f64; 2]>> = section
        .holes
        .iter()
        .map(to2)
        .filter(|h| h.len() >= 3)
        .collect();
    for h in &mut holes {
        if signed_area(h) > 0.0 {
            h.reverse();
        }
    }
    // Area-weighted centroid (holes have negative signed area).
    let (mut sx, mut sy, mut sa) = (0.0, 0.0, 0.0);
    for l in std::iter::once(&outer).chain(&holes) {
        let (c, a) = centroid(l);
        sx += c[0] * a;
        sy += c[1] * a;
        sa += a;
    }
    if !(sa.is_finite() && sa > 1e-12) {
        return None;
    }
    let c = [sx / sa, sy / sa];
    let shift = |l: &mut Vec<[f64; 2]>| l.iter_mut().for_each(|p| *p = [p[0] - c[0], p[1] - c[1]]);
    shift(&mut outer);
    holes.iter_mut().for_each(shift);

    let poly =
        |l: &[[f64; 2]]| Polygon::new(l.iter().map(|p| crate::Point::new(p[0], p[1])).collect());
    let hole_polys: Vec<Polygon> = holes.iter().map(|h| poly(h)).collect();
    let (pts, tris) = triangulate_section_bridged(&poly(&outer), &hole_polys);
    let cap_pts: Vec<[f64; 2]> = pts.iter().map(|p| [p.x, p.y]).collect();
    let cap_tris: Vec<[usize; 3]> = tris
        .into_iter()
        .filter(|t| t.iter().all(|&i| i < cap_pts.len()))
        .map(|[a, b, c]| {
            let (pa, pb, pc) = (cap_pts[a], cap_pts[b], cap_pts[c]);
            let cr = (pb[0] - pa[0]) * (pc[1] - pa[1]) - (pb[1] - pa[1]) * (pc[0] - pa[0]);
            if cr < 0.0 { [a, c, b] } else { [a, b, c] }
        })
        .collect();
    let mut loops = vec![outer];
    loops.extend(holes);
    Some(SectionSolid {
        loops,
        cap_pts,
        cap_tris,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::civil::shapes::{PscKind, PscParams};

    #[test]
    fn psc_box_has_a_hole_and_a_closed_cap() {
        let shape = SectionShape::Psc(PscParams::default_of(PscKind::OneCell));
        let s = from_shape(&shape).expect("PSC box outline");
        assert!(s.loops.len() >= 2, "box needs an inner cell");
        assert!(signed_area(&s.loops[0]) > 0.0);
        assert!(s.loops[1..].iter().all(|h| signed_area(h) < 0.0));
        // Cap area = outer − holes.
        let cap: f64 = s
            .cap_tris
            .iter()
            .map(|t| signed_area(&[s.cap_pts[t[0]], s.cap_pts[t[1]], s.cap_pts[t[2]]]))
            .sum();
        let net: f64 = s.loops.iter().map(|l| signed_area(l)).sum();
        assert!(
            (cap - net).abs() < 1e-6 * net.abs().max(1.0),
            "cap {cap} vs net {net}"
        );
        // Centroid at the origin.
        let (c, _) = centroid(&s.loops[0]);
        assert!(c[0].abs() < 1e-6 * 10.0);
    }
}
