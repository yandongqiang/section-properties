//! Net / transformed section properties of post-tensioned members
//! (JTG 3362-2018 §6.1.5 / §6.1.6), computed with the multi-material
//! [`ElasticComposite`] of the `section-properties` crate.
//!
//! * **Net section** `An, In`: concrete with the tendon ducts deducted, plus
//!   the longitudinal ordinary reinforcement transformed to concrete
//!   (`(αEs − 1)·As`).
//! * **Transformed section** `A0, I0`: the net section plus all bonded
//!   (grouted) internal tendons transformed to concrete.  The grouted duct is
//!   counted as concrete, so the tendon adds `(αEp − 1)·Ap` and the
//!   reinforcement `(αEs − 1)·As`.
//!
//! §6.1.5-2 (verified against the code text): for post-tensioned members the
//! stresses of actions before grouting use the net section, after bonding the
//! transformed section; stresses from internal prestress use the net section
//! unless stated otherwise.  §6.1.5-3 allows the gross section where it hardly
//! matters (the P9 behaviour).
//!
//! Units: the polygon unit of [`DesignSection`] (mm); areas mm², `y` measured
//! on the same axis as the polygon (depth axis, up).

use section_properties::composite::{CompositeComponent, ElasticComposite};
use section_properties::{Material, Point, Polygon, Section};

use crate::psc_design::{DesignSection, GrossProps};

/// Section basis of elastic stresses in the PSC checks.
pub const SECTION_BASIS: [&str; 4] = [
    "gross section (§6.1.5-3)",
    "net section",
    "transformed section",
    "§6.1.5: prestress on net, actions on transformed",
];

/// Default basis of new PSC design data: JTG 3362 §6.1.5 (index 3).
pub const SECTION_BASIS_DEFAULT: u8 = 3;

/// One tendon (duct) at a section.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DuctAt {
    /// Height of the duct centre (polygon axis, mm).
    pub y: f64,
    /// Duct diameter (mm).
    pub d: f64,
    /// Strand area Ap (mm²).
    pub ap: f64,
    /// αEp = Ep / Ec.
    pub alpha_ep: f64,
}

/// One layer of longitudinal ordinary reinforcement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RebarAt {
    pub y: f64,
    /// As (mm²).
    pub area: f64,
    /// αEs = Es / Ec.
    pub alpha_es: f64,
}

/// Net or transformed properties; `area`, `yc` and `inertia` change, the
/// geometric fields (`y_top`, `y_bot`, `s0`, `b_centroid`) stay those of
/// the gross concrete outline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StageProps {
    pub props: GrossProps,
    /// Ducts that did not fit the material at their height and were
    /// deducted algebraically (area + parallel axis) instead of as holes.
    pub ducts_algebraic: usize,
}

/// Material intervals `[x0, x1]` of the section along the line `y`.
fn intervals(sec: &DesignSection, y: f64) -> Vec<(f64, f64)> {
    let mut xs = Vec::new();
    for l in std::iter::once(&sec.outer).chain(sec.holes.iter()) {
        let n = l.len();
        for k in 0..n {
            let (a, b) = (l[k], l[(k + 1) % n]);
            if (a[1] <= y) != (b[1] <= y) {
                xs.push(a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]));
            }
        }
    }
    xs.sort_by(f64::total_cmp);
    xs.chunks_exact(2).map(|c| (c[0], c[1])).collect()
}

fn ngon(cx: f64, cy: f64, d: f64) -> Polygon {
    // 24-gon with the area of the circle (radius scaled).
    const N: usize = 24;
    let t = std::f64::consts::TAU / N as f64;
    let r = d / 2.0 * (std::f64::consts::PI / (0.5 * N as f64 * t.sin())).sqrt();
    Polygon::new(
        (0..N)
            .map(|k| Point::new(cx + r * (k as f64 * t).cos(), cy + r * (k as f64 * t).sin()))
            .collect(),
    )
}

fn square(cx: f64, cy: f64, area: f64) -> Polygon {
    let h = area.sqrt() / 2.0;
    Polygon::new(vec![
        Point::new(cx - h, cy - h),
        Point::new(cx + h, cy - h),
        Point::new(cx + h, cy + h),
        Point::new(cx - h, cy + h),
    ])
}

fn poly(l: &[[f64; 2]]) -> Polygon {
    Polygon::new(l.iter().map(|q| Point::new(q[0], q[1])).collect())
}

/// x of a point inside the material at height `y` (middle of the widest
/// interval), for placing steel components.
fn inside_x(sec: &DesignSection, y: f64) -> f64 {
    intervals(sec, y)
        .into_iter()
        .max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)))
        .map(|(a, b)| 0.5 * (a + b))
        .unwrap_or_else(|| sec.outer.iter().map(|q| q[0]).sum::<f64>() / sec.outer.len() as f64)
}

/// Net (`transformed = false`) or transformed (`true`) section properties.
///
/// Ducts are cut as 24-gon holes of the duct area, placed left to right in
/// the material intervals at their height (only `∫y² dA` matters for the
/// vertical bending properties); a duct that does not fit (2 mm clearance)
/// is deducted algebraically and counted in `ducts_algebraic`.  Steel is
/// added as square components of the bar / strand area with modulus
/// `(α − 1)·Ec` (Ec = reference).
pub fn stage_props(
    sec: &DesignSection,
    ducts: &[DuctAt],
    rebar: &[RebarAt],
    transformed: bool,
) -> Result<StageProps, String> {
    let gross = sec.gross();
    const GAP: f64 = 2.0;
    let mut holes: Vec<Polygon> = sec.holes.iter().map(|h| poly(h)).collect();
    let mut algebraic = Vec::new();
    if !transformed {
        // Greedy placement per height.
        let mut used: Vec<(f64, f64, f64)> = Vec::new(); // (y, x0, x1) of placed ducts
        for d in ducts {
            if d.d <= 0.0 {
                continue;
            }
            let mut placed = false;
            for (a, b) in intervals(sec, d.y - d.d / 2.0 - GAP)
                .into_iter()
                .zip(intervals(sec, d.y + d.d / 2.0 + GAP))
                .map(|(p, q)| (p.0.max(q.0), p.1.min(q.1)))
            {
                if b - a < d.d + 2.0 * GAP {
                    continue;
                }
                let mut x = a + GAP;
                for &(yy, x0, x1) in &used {
                    if (yy - d.y).abs() < d.d + GAP && x1 + GAP > x && x0 < x + d.d + GAP {
                        x = x1 + GAP;
                    }
                }
                if x + d.d + GAP <= b {
                    holes.push(ngon(x + d.d / 2.0, d.y, d.d));
                    used.push((d.y, x, x + d.d));
                    placed = true;
                    break;
                }
            }
            if !placed {
                algebraic.push(*d);
            }
        }
    }
    let concrete = Material::new(1.0, 0.2, 2500.0, "concrete");
    let mut comps = vec![
        CompositeComponent::new(Section::new(poly(&sec.outer), holes), concrete)
            .map_err(|e| format!("{e:?}"))?,
    ];
    let mut steel = |y: f64, area: f64, alpha: f64| -> Result<(), String> {
        if area > 0.0 && alpha > 1.0 {
            let m = Material::new(alpha - 1.0, 0.3, 7850.0, "steel");
            comps.push(
                CompositeComponent::new(
                    Section::new(square(inside_x(sec, y), y, area), Vec::new()),
                    m,
                )
                .map_err(|e| format!("{e:?}"))?,
            );
        }
        Ok(())
    };
    for r in rebar {
        steel(r.y, r.area, r.alpha_es)?;
    }
    if transformed {
        for d in ducts {
            steel(d.y, d.ap, d.alpha_ep)?;
        }
    }
    let res = ElasticComposite::new(comps)
        .map_err(|e| format!("{e:?}"))?
        .analyze(&concrete)
        .map_err(|e| format!("{e:?}"))?;
    let (mut a, mut sy, mut iyy) = (
        res.area,
        res.area * res.centroid.y,
        res.ix + res.area * res.centroid.y * res.centroid.y,
    );
    for d in &algebraic {
        let ad = std::f64::consts::PI * d.d * d.d / 4.0;
        a -= ad;
        sy -= ad * d.y;
        iyy -= ad * d.y * d.y + ad * d.d * d.d / 16.0;
    }
    let yc = sy / a;
    let mut props = gross;
    props.area = a;
    props.yc = yc;
    props.inertia = iyy - a * yc * yc;
    Ok(StageProps {
        props,
        ducts_algebraic: algebraic.len(),
    })
}

/// Fibre stress (compression +) at height `y` of the axial force `nc`
/// (compression +, acting at the gross centroid — the member axis of the
/// frame analysis) and moment `m` (about the gross centroid), on the
/// section `p`: the moment is transferred to the centroid of `p`.
/// With `p == gross` this is exactly `nc/A + m·(y − yc)/I`.
pub fn fibre_on(p: &GrossProps, gross: &GrossProps, nc: f64, m: f64, y: f64) -> f64 {
    let m2 = m + nc * (gross.yc - p.yc);
    nc / p.area + m2 * (y - p.yc) / p.inertia
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Hand check: rectangle 400 × 800 mm, one Φ80 duct at y = 100 mm with
    /// Ap = 1000 mm², αEp = 195000 / 34500, no rebar.
    #[test]
    fn rectangle_one_duct_one_tendon_matches_hand_calc() {
        let sec = DesignSection::rectangle(400.0, 800.0);
        let alpha = 195_000.0 / 34_500.0;
        let duct = DuctAt {
            y: 100.0,
            d: 80.0,
            ap: 1000.0,
            alpha_ep: alpha,
        };
        let (b, h) = (400.0_f64, 800.0_f64);
        let (ag, yg, ig) = (b * h, h / 2.0, b * h.powi(3) / 12.0);
        // Net: deduct the 24-gon of circle area (its own I ≈ A d²/16 + tiny
        // polygon difference — use the exact 24-gon formula).
        let ad = std::f64::consts::PI * 80.0 * 80.0 / 4.0;
        let n = 24.0_f64;
        let t = std::f64::consts::TAU / n;
        let r2 = ad / (0.5 * n * t.sin());
        let i_poly = n * r2 * r2 / 24.0 * t.sin() * (2.0 + t.cos());
        let an = ag - ad;
        let yn = (ag * yg - ad * 100.0) / an;
        let i_n = ig + ag * (yg - yn).powi(2) - (i_poly + ad * (100.0 - yn).powi(2));
        let net = stage_props(&sec, &[duct], &[], false).unwrap();
        assert_eq!(net.ducts_algebraic, 0);
        assert!(
            (net.props.area - an).abs() / an < 1e-12,
            "{} {an}",
            net.props.area
        );
        assert!((net.props.yc - yn).abs() < 1e-9, "{} {yn}", net.props.yc);
        assert!(
            (net.props.inertia - i_n).abs() / i_n < 1e-12,
            "{} {i_n}",
            net.props.inertia
        );
        // Transformed: gross + (αEp − 1)·Ap at y = 100 (square of side √Ap).
        let at = (alpha - 1.0) * 1000.0;
        let a0 = ag + at;
        let y0 = (ag * yg + at * 100.0) / a0;
        let i0 = ig
            + ag * (yg - y0).powi(2)
            + at * (100.0 - y0).powi(2)
            + (alpha - 1.0) * 1000.0 * 1000.0 / 12.0;
        let tr = stage_props(&sec, &[duct], &[], true).unwrap();
        assert!((tr.props.area - a0).abs() / a0 < 1e-12);
        assert!((tr.props.yc - y0).abs() < 1e-9);
        assert!(
            (tr.props.inertia - i0).abs() / i0 < 1e-12,
            "{} {i0}",
            tr.props.inertia
        );
        // Readable magnitudes (report): An, yn, In, A0, y0, I0.
        eprintln!(
            "An {an:.1} yn {yn:.4} In {i_n:.6e} | A0 {a0:.1} y0 {y0:.4} I0 {i0:.6e} | Ig {ig:.6e}"
        );
    }

    #[test]
    fn rebar_is_transformed_in_both_and_fibre_on_gross_is_exact() {
        let sec = DesignSection::rectangle(300.0, 600.0);
        let g = sec.gross();
        let r = [RebarAt {
            y: 50.0,
            area: 1500.0,
            alpha_es: 2.0e5 / 3.45e4,
        }];
        let n = stage_props(&sec, &[], &r, false).unwrap().props;
        let t = stage_props(&sec, &[], &r, true).unwrap().props;
        assert!((n.area - t.area).abs() < 1e-9 && n.area > g.area);
        for &(nc, m, y) in &[(1.0e6, 2.0e8, 600.0), (-3.0e5, -1.0e8, 0.0)] {
            assert_eq!(
                fibre_on(&g, &g, nc, m, y),
                nc / g.area + m * (y - g.yc) / g.inertia
            );
        }
    }

    #[test]
    fn box_ducts_are_cut_in_the_webs() {
        // 2000 × 1200 box, 200 walls; four ducts at y = 600 (two per web).
        let mut sec = DesignSection::rectangle(2000.0, 1200.0);
        sec.holes.push(vec![
            [200.0, 200.0],
            [1800.0, 200.0],
            [1800.0, 1000.0],
            [200.0, 1000.0],
        ]);
        let d = DuctAt {
            y: 600.0,
            d: 70.0,
            ap: 1260.0,
            alpha_ep: 5.65,
        };
        let net = stage_props(&sec, &[d, d, d, d], &[], false).unwrap();
        assert_eq!(net.ducts_algebraic, 0);
        let g = sec.gross();
        let ad = std::f64::consts::PI * 70.0 * 70.0 / 4.0;
        assert!((net.props.area - (g.area - 4.0 * ad)).abs() < 1e-6 * g.area);
    }
}
