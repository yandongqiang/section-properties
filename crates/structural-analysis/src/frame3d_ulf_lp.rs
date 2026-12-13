//! Unknown Load Factor objectives (Civil NX: *Linear* / *Square* /
//! *Max Abs*).
//!
//! `Square` delegates to the active-set QP
//! [`super::solve_unknown_load_factors`].  `Linear` (`Σ wᵢ·|xᵢ|`) and
//! `MaxAbs` (`max wᵢ·|xᵢ|`) are linear programmes solved here with a small
//! dense two-phase primal simplex (Bland's rule, so degenerate problems
//! cannot cycle).
//!
//! Free factors are split as `x = p − q` with `p, q ≥ 0`; the columns of
//! `p` and `q` are exact negatives in every constraint row, so a basic
//! solution never has both non-zero.  For `MaxAbs` an extra variable
//! `t ≥ 0` with `−t ≤ wᵢ·xᵢ ≤ t` is minimised.
//!
//! Tied / degenerate optima: the simplex returns *an* optimal vertex; which
//! one is unspecified (e.g. for `MaxAbs` factors not attaining the maximum
//! may take any value inside the optimal set).

use super::{FemError, UlfBound, UlfConstraint, UlfSolution, solve_unknown_load_factors};

/// Objective of the Unknown Load Factor problem.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UlfObjective {
    /// `Σ wᵢ·xᵢ²` (quadratic programme).
    #[default]
    Square,
    /// `Σ wᵢ·|xᵢ|` (linear programme).
    Linear,
    /// `max wᵢ·|xᵢ|` (linear programme).
    MaxAbs,
}

impl UlfObjective {
    pub const ALL: [Self; 3] = [Self::Square, Self::Linear, Self::MaxAbs];

    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Square => "Square Σw·x²",
            Self::Linear => "Linear Σw·|x|",
            Self::MaxAbs => "Max Abs max w·|x|",
        }
    }
}

const MAX_PIVOTS: usize = 10_000;
const INFEASIBLE_MSG: &str = "unknown load factor: the constraints cannot be met together with the factor bounds (infeasible)";

/// Solve the Unknown Load Factor problem with the chosen objective, subject
/// to the response constraints and the factor bounds `lo_i ≤ x_i ≤ hi_i`
/// (`None` = unbounded).
///
/// `iterations` is the active-set iteration count for `Square` and the
/// number of simplex pivots (both phases) otherwise.
///
/// # Errors
///
/// Inconsistent sizes, non-positive weights, non-finite data, an infeasible
/// constraint set, an unbounded LP (impossible for positive weights) or no
/// termination within the iteration cap.
pub fn solve_ulf(
    objective: UlfObjective,
    weights: &[f64],
    bounds: &[(Option<f64>, Option<f64>)],
    constraints: &[UlfConstraint],
) -> Result<UlfSolution, FemError> {
    if objective == UlfObjective::Square {
        return solve_unknown_load_factors(weights, bounds, constraints);
    }
    let value = |x: &[f64]| -> f64 {
        let t = weights.iter().zip(x).map(|(w, v)| w * v.abs());
        match objective {
            UlfObjective::MaxAbs => t.fold(0.0, f64::max),
            _ => t.sum(),
        }
    };
    let simplex = solve_ulf_simplex(objective, weights, bounds, constraints);
    // The dense simplex can break down numerically on badly scaled data
    // (the cable-stayed wizard's displacement rows ~1e-6 against force
    // rows ~1e10), and round-off in the influence data differs between
    // platforms: it may fail, or its feasibility polish may land on a
    // feasible but non-optimal point.  The Square optimum is feasible, so
    // a simplex result worse than it is certainly not optimal; then (or on
    // failure) use the LDP/NNLS-based method — bisection on the bound t for
    // `MaxAbs`, proximal-point iterations for `Linear` — and keep the
    // better of the two.
    let square = solve_unknown_load_factors(weights, bounds, constraints).ok();
    if let (Ok(s), Some(q)) = (&simplex, &square) {
        if value(&s.factors) <= value(&q.factors) * (1.0 + 1e-9) {
            return simplex;
        }
    } else if simplex.is_ok() {
        return simplex;
    }
    let fallback = match objective {
        UlfObjective::MaxAbs => max_abs_by_bisection(weights, bounds, constraints),
        _ => linear_by_proximal_point(weights, bounds, constraints),
    };
    match (simplex, fallback) {
        (Ok(s), Some(f)) => Ok(if value(&f.factors) < value(&s.factors) {
            f
        } else {
            s
        }),
        (Ok(s), None) => Ok(s),
        (Err(_), Some(f)) => Ok(f),
        (Err(e), None) => Err(e),
    }
}

/// `min Σ wᵢ·|xᵢ|` by the proximal-point method: `x ← proj(x − ρ·c)`
/// with `c = w∘sign`, each projection an exact LDP/NNLS solve.  For a
/// linear objective the iteration terminates finitely at an optimal vertex.
/// The sign pattern is taken from the `Square` optimum (each factor is
/// kept in that orthant), so for factors bounded below by 0 — the cable
/// case — the result is the global optimum.
fn linear_by_proximal_point(
    weights: &[f64],
    bounds: &[(Option<f64>, Option<f64>)],
    constraints: &[UlfConstraint],
) -> Option<UlfSolution> {
    let start = solve_unknown_load_factors(weights, bounds, constraints).ok()?;
    let n = weights.len();
    let sign: Vec<f64> = start
        .factors
        .iter()
        .zip(bounds)
        .map(|(x, (lo, _))| {
            if *x > 0.0 || lo.is_some_and(|l| l >= 0.0) {
                1.0
            } else if *x < 0.0 {
                -1.0
            } else {
                1.0
            }
        })
        .collect();
    let orth: Vec<(Option<f64>, Option<f64>)> = bounds
        .iter()
        .zip(&sign)
        .map(|(&(lo, hi), s)| {
            if *s > 0.0 {
                (Some(lo.map_or(0.0, |l| l.max(0.0))), hi)
            } else {
                (lo, Some(hi.map_or(0.0, |h| h.min(0.0))))
            }
        })
        .collect();
    let c: Vec<f64> = weights.iter().zip(&sign).map(|(w, s)| w * s).collect();
    let obj = |x: &[f64]| -> f64 { weights.iter().zip(x).map(|(w, v)| w * v.abs()).sum() };
    let cn = c.iter().map(|v| v * v).sum::<f64>().sqrt();
    let mut x = start.factors.clone();
    let rho0 = (x.iter().map(|v| v * v).sum::<f64>().sqrt() / cn).max(1.0);
    let mut rho = rho0;
    let ones = vec![1.0; n];
    let mut iterations = start.iterations;
    let mut stalled = 0;
    for _ in 0..400 {
        // proj(t): minimise ‖d‖², d = x' − t.
        let t: Vec<f64> = x.iter().zip(&c).map(|(x, c)| x - rho * c).collect();
        let bd: Vec<(Option<f64>, Option<f64>)> = orth
            .iter()
            .zip(&t)
            .map(|(&(lo, hi), t)| (lo.map(|l| l - t), hi.map(|h| h - t)))
            .collect();
        let cs: Vec<UlfConstraint> = constraints
            .iter()
            .map(|k| UlfConstraint {
                base: k.base + k.coeffs.iter().zip(&t).map(|(a, t)| a * t).sum::<f64>(),
                coeffs: k.coeffs.clone(),
                bound: k.bound,
            })
            .collect();
        let d = solve_unknown_load_factors(&ones, &bd, &cs).ok()?;
        iterations += d.iterations;
        let xn: Vec<f64> = t.iter().zip(&d.factors).map(|(t, d)| t + d).collect();
        let (f0, f1) = (obj(&x), obj(&xn));
        let step = x
            .iter()
            .zip(&xn)
            .map(|(a, b)| (a - b) * (a - b))
            .sum::<f64>()
            .sqrt();
        let xs = xn.iter().map(|v| v * v).sum::<f64>().sqrt();
        // Accept an improving feasible step (or any step while the
        // current point is still infeasible).
        if (!violated(constraints, &xn) && f1 <= f0) || violated(constraints, &x) {
            x = xn;
        }
        if step <= 1e-12 * (1.0 + xs) || (f0 - f1).abs() <= 1e-14 * (1.0 + f0) {
            stalled += 1;
            if stalled >= 3 {
                break;
            }
        } else {
            stalled = 0;
        }
        // Growing ρ speeds up the finite termination; capped so that the
        // shifted problem keeps its precision.
        rho = (rho * 2.0).min(1e3 * rho0);
    }
    if violated(constraints, &x) {
        return None;
    }
    let responses = constraints
        .iter()
        .map(|k| k.base + k.coeffs.iter().zip(&x).map(|(a, x)| a * x).sum::<f64>())
        .collect();
    Some(UlfSolution {
        objective: obj(&x),
        factors: x,
        responses,
        iterations,
    })
}

/// `min max wᵢ·|xᵢ|` by bisection on `t`: feasible iff the QP with the
/// extra bounds `|xᵢ| ≤ t / wᵢ` is feasible.  Starts from the `Square`
/// optimum (feasible, gives the upper bound); relative accuracy 1e-12.
fn max_abs_by_bisection(
    weights: &[f64],
    bounds: &[(Option<f64>, Option<f64>)],
    constraints: &[UlfConstraint],
) -> Option<UlfSolution> {
    let start = solve_unknown_load_factors(weights, bounds, constraints).ok()?;
    if violated(constraints, &start.factors) {
        return None;
    }
    let tmax = |x: &[f64]| {
        weights
            .iter()
            .zip(x)
            .map(|(w, x)| w * x.abs())
            .fold(0.0, f64::max)
    };
    let try_t = |t: f64| -> Option<Vec<f64>> {
        let b: Vec<(Option<f64>, Option<f64>)> = bounds
            .iter()
            .zip(weights)
            .map(|(&(lo, hi), w)| {
                let c = t / w;
                (
                    Some(lo.map_or(-c, |l| l.max(-c))),
                    Some(hi.map_or(c, |h| h.min(c))),
                )
            })
            .collect();
        if b.iter().any(|(l, h)| l.unwrap() > h.unwrap()) {
            return None;
        }
        let r = solve_unknown_load_factors(weights, &b, constraints).ok()?;
        (!violated(constraints, &r.factors)).then_some(r.factors)
    };
    let (mut lo, mut hi) = (0.0f64, tmax(&start.factors));
    let mut best = start.factors;
    let mut iterations = 0;
    while hi - lo > 1e-12 * hi && iterations < 200 {
        iterations += 1;
        let mid = 0.5 * (lo + hi);
        match try_t(mid) {
            Some(x) => {
                hi = tmax(&x).min(mid);
                best = x;
            }
            None => lo = mid,
        }
    }
    let responses = constraints
        .iter()
        .map(|c| c.base + c.coeffs.iter().zip(&best).map(|(a, x)| a * x).sum::<f64>())
        .collect();
    Some(UlfSolution {
        objective: tmax(&best),
        factors: best,
        responses,
        iterations,
    })
}

fn solve_ulf_simplex(
    objective: UlfObjective,
    weights: &[f64],
    bounds: &[(Option<f64>, Option<f64>)],
    constraints: &[UlfConstraint],
) -> Result<UlfSolution, FemError> {
    if bounds.len() != weights.len() || constraints.iter().any(|c| c.coeffs.len() != weights.len())
    {
        return Err(FemError::InvalidInput(
            "unknown load factor: inconsistent sizes".into(),
        ));
    }
    // P10b: column scaling x = s·y (s = 1 / max |coefficient| of the
    // factor) — the wizard's displacement coefficients (~1e-6) against
    // factors ~1e4 otherwise defeat the absolute pivot tolerances.
    let sc: Vec<f64> = (0..weights.len())
        .map(|j| {
            let m = constraints
                .iter()
                .fold(0.0f64, |a, c| a.max(c.coeffs[j].abs()));
            if m.is_finite() && m > 0.0 {
                1.0 / m
            } else {
                1.0
            }
        })
        .collect();
    let w2: Vec<f64> = weights.iter().zip(&sc).map(|(w, s)| w * s).collect();
    let b2: Vec<(Option<f64>, Option<f64>)> = bounds
        .iter()
        .zip(&sc)
        .map(|((l, h), s)| (l.map(|v| v / s), h.map(|v| v / s)))
        .collect();
    let c2: Vec<UlfConstraint> = constraints
        .iter()
        .map(|c| UlfConstraint {
            base: c.base,
            coeffs: c.coeffs.iter().zip(&sc).map(|(a, s)| a * s).collect(),
            bound: c.bound,
        })
        .collect();
    let mut sol = solve_lp(objective, &w2, &b2, &c2)?;
    for (x, s) in sol.factors.iter_mut().zip(&sc) {
        *x *= s;
    }
    // Round-off of the dense tableau (hundreds of pivots on badly scaled
    // data) can leave the vertex slightly infeasible: polish it by an exact
    // least-distance correction Δx that keeps the vertex's active set
    // (active rows as equalities, zero / bound factors fixed).
    if violated(constraints, &sol.factors) {
        let x = sol.factors.clone();
        let ymax = x
            .iter()
            .zip(&sc)
            .fold(0.0f64, |m, (x, s)| m.max((x / s).abs()));
        let mut cons = Vec::new();
        for c in constraints {
            let v = c.base + c.coeffs.iter().zip(&x).map(|(a, x)| a * x).sum::<f64>();
            let scale = c.base.abs()
                + c.coeffs
                    .iter()
                    .zip(&x)
                    .map(|(a, x)| (a * x).abs())
                    .sum::<f64>();
            let near = |r: f64| (v - r).abs() <= 1e-2 * scale.max(1e-300);
            let bound = match c.bound {
                UlfBound::Upper(r) | UlfBound::Lower(r) if near(r) => UlfBound::Equal(r),
                UlfBound::Range(lo, _) if near(lo) => UlfBound::Equal(lo),
                UlfBound::Range(_, hi) if near(hi) => UlfBound::Equal(hi),
                bd => bd,
            };
            cons.push(UlfConstraint {
                base: v,
                coeffs: c.coeffs.clone(),
                bound,
            });
        }
        let fix: Vec<(Option<f64>, Option<f64>)> = (0..x.len())
            .map(|i| {
                let y = (x[i] / sc[i]).abs();
                let at = |b: Option<f64>| {
                    b.is_some_and(|b| (x[i] - b).abs() <= 1e-9 * ymax.max(1.0) * sc[i])
                };
                if y <= 1e-9 * ymax.max(1.0) || at(bounds[i].0) || at(bounds[i].1) {
                    (Some(0.0), Some(0.0))
                } else {
                    (bounds[i].0.map(|l| l - x[i]), bounds[i].1.map(|h| h - x[i]))
                }
            })
            .collect();
        let wq: Vec<f64> = vec![1.0; x.len()];
        // Fallbacks: active set + fixed factors → active set → nearest
        // feasible point of the original constraints (scaled norm).
        let free: Vec<(Option<f64>, Option<f64>)> = (0..x.len())
            .map(|i| (bounds[i].0.map(|l| l - x[i]), bounds[i].1.map(|h| h - x[i])))
            .collect();
        let orig: Vec<UlfConstraint> = constraints
            .iter()
            .map(|c| UlfConstraint {
                base: c.base + c.coeffs.iter().zip(&x).map(|(a, x)| a * x).sum::<f64>(),
                coeffs: c.coeffs.clone(),
                bound: c.bound,
            })
            .collect();
        for (bd, cs) in [(&fix, &cons), (&free, &cons), (&free, &orig)] {
            let r = solve_unknown_load_factors(&wq, bd, cs);
            if let Ok(d) = r {
                let xs: Vec<f64> = x.iter().zip(&d.factors).map(|(a, b)| a + b).collect();
                if !violated(constraints, &xs) {
                    sol.objective = match objective {
                        UlfObjective::Linear => {
                            weights.iter().zip(&xs).map(|(w, x)| w * x.abs()).sum()
                        }
                        _ => weights
                            .iter()
                            .zip(&xs)
                            .map(|(w, x)| w * x.abs())
                            .fold(0.0, f64::max),
                    };
                    sol.factors = xs;
                    break;
                }
            }
        }
    }
    if !snap_to_bounds(&mut sol.factors, bounds) || violated(constraints, &sol.factors) {
        return Err(FemError::InvalidInput(
            "unknown load factor: simplex result violates a constraint (ill-conditioned problem)"
                .into(),
        ));
    }
    sol.responses = constraints
        .iter()
        .map(|c| {
            c.base
                + c.coeffs
                    .iter()
                    .zip(&sol.factors)
                    .map(|(a, x)| a * x)
                    .sum::<f64>()
        })
        .collect();
    Ok(sol)
}

/// Move factors that miss their bounds by round-off (`1e-7·(1 + ‖x‖)`)
/// onto the bound; `false` if a bound is violated by more than that.
fn snap_to_bounds(x: &mut [f64], bounds: &[(Option<f64>, Option<f64>)]) -> bool {
    let tol = 1e-7 * (1.0 + x.iter().map(|v| v * v).sum::<f64>().sqrt());
    for (xi, (lo, hi)) in x.iter_mut().zip(bounds) {
        if let Some(l) = lo {
            if *xi < *l {
                if *l - *xi > tol {
                    return false;
                }
                *xi = *l;
            }
        }
        if let Some(h) = hi {
            if *xi > *h {
                if *xi - *h > tol {
                    return false;
                }
                *xi = *h;
            }
        }
    }
    true
}

/// A constraint violated by `x` (tolerance 1e-7 relative to the terms).
fn violated(constraints: &[UlfConstraint], x: &[f64]) -> bool {
    constraints.iter().any(|c| {
        let v = c.base + c.coeffs.iter().zip(x).map(|(a, x)| a * x).sum::<f64>();
        let scale = c.base.abs()
            + c.coeffs
                .iter()
                .zip(x)
                .map(|(a, x)| (a * x).abs())
                .sum::<f64>();
        let tol = 1e-7 * scale + 1e-12;
        !match c.bound {
            UlfBound::Equal(r) => (v - r).abs() <= tol + 1e-9 * r.abs(),
            UlfBound::Upper(r) => v <= r + tol,
            UlfBound::Lower(r) => v >= r - tol,
            UlfBound::Range(a, b) => v >= a - tol && v <= b + tol,
        }
    })
}

fn solve_lp(
    objective: UlfObjective,
    weights: &[f64],
    bounds: &[(Option<f64>, Option<f64>)],
    constraints: &[UlfConstraint],
) -> Result<UlfSolution, FemError> {
    let n = weights.len();
    if bounds.len() != n || constraints.iter().any(|c| c.coeffs.len() != n) {
        return Err(FemError::InvalidInput(
            "unknown load factor: inconsistent sizes".into(),
        ));
    }
    if weights.iter().any(|w| !(w.is_finite() && *w > 0.0)) {
        return Err(FemError::InvalidInput(
            "unknown load factor: weights must be > 0".into(),
        ));
    }
    let finite_bound = |b: &UlfBound| match *b {
        UlfBound::Equal(v) | UlfBound::Upper(v) | UlfBound::Lower(v) => v.is_finite(),
        UlfBound::Range(lo, hi) => lo.is_finite() && hi.is_finite(),
    };
    let bad = constraints.iter().any(|c| {
        !c.base.is_finite() || c.coeffs.iter().any(|v| !v.is_finite()) || !finite_bound(&c.bound)
    }) || bounds
        .iter()
        .any(|(l, h)| l.is_some_and(|v| v.is_nan()) || h.is_some_and(|v| v.is_nan()));
    if bad {
        return Err(FemError::InvalidInput(
            "unknown load factor: non-finite input".into(),
        ));
    }

    // LP variables: p (n), q (n) [, t].
    let nv = if objective == UlfObjective::MaxAbs {
        2 * n + 1
    } else {
        2 * n
    };
    let split = |a: &[f64]| -> Vec<f64> {
        let mut r = vec![0.0; nv];
        for (i, &v) in a.iter().enumerate() {
            r[i] = v;
            r[n + i] = -v;
        }
        r
    };
    let mut rows: Vec<(Vec<f64>, Sense, f64)> = Vec::new();
    for c in constraints {
        let a = split(&c.coeffs);
        match c.bound {
            UlfBound::Equal(v) => rows.push((a, Sense::Eq, v - c.base)),
            UlfBound::Upper(v) => rows.push((a, Sense::Le, v - c.base)),
            UlfBound::Lower(v) => rows.push((a, Sense::Ge, v - c.base)),
            UlfBound::Range(lo, hi) => {
                rows.push((a.clone(), Sense::Ge, lo - c.base));
                rows.push((a, Sense::Le, hi - c.base));
            }
        }
    }
    for (i, (lo, hi)) in bounds.iter().enumerate() {
        let mut e = vec![0.0; n];
        e[i] = 1.0;
        if let Some(l) = lo.filter(|v| v.is_finite()) {
            rows.push((split(&e), Sense::Ge, l));
        } else if lo.is_some_and(|v| v == f64::INFINITY) {
            return Err(FemError::InvalidInput(INFEASIBLE_MSG.into()));
        }
        if let Some(h) = hi.filter(|v| v.is_finite()) {
            rows.push((split(&e), Sense::Le, h));
        } else if hi.is_some_and(|v| v == f64::NEG_INFINITY) {
            return Err(FemError::InvalidInput(INFEASIBLE_MSG.into()));
        }
    }
    let mut cost = vec![0.0; nv];
    match objective {
        UlfObjective::Linear => {
            cost[..n].copy_from_slice(weights);
            cost[n..].copy_from_slice(weights);
        }
        UlfObjective::MaxAbs => {
            cost[2 * n] = 1.0;
            for (i, &w) in weights.iter().enumerate() {
                let mut a = vec![0.0; nv];
                a[i] = w;
                a[n + i] = -w;
                a[2 * n] = -1.0;
                rows.push((a.clone(), Sense::Le, 0.0));
                for v in &mut a[..2 * n] {
                    *v = -*v;
                }
                rows.push((a, Sense::Le, 0.0));
            }
        }
        UlfObjective::Square => unreachable!(),
    }

    let (y, pivots) = simplex(&cost, &rows).map_err(|e| {
        FemError::InvalidInput(match e {
            LpError::Infeasible => INFEASIBLE_MSG.into(),
            LpError::Unbounded => "unknown load factor: the objective is unbounded".into(),
            LpError::IterationLimit => "unknown load factor: simplex did not terminate".into(),
            LpError::Cancelled => crate::progress::CANCELLED.into(),
        })
    })?;
    let x: Vec<f64> = (0..n).map(|i| y[i] - y[n + i]).collect();
    let responses = constraints
        .iter()
        .map(|c| c.base + c.coeffs.iter().zip(&x).map(|(p, q)| p * q).sum::<f64>())
        .collect();
    let obj = match objective {
        UlfObjective::Linear => weights.iter().zip(&x).map(|(w, v)| w * v.abs()).sum(),
        _ => weights
            .iter()
            .zip(&x)
            .map(|(w, v)| w * v.abs())
            .fold(0.0, f64::max),
    };
    Ok(UlfSolution {
        factors: x,
        responses,
        objective: obj,
        iterations: pivots,
    })
}

// ---------------------------------------------------------------------------
// Dense two-phase primal simplex
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Sense {
    Le,
    Ge,
    Eq,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LpError {
    Infeasible,
    Unbounded,
    IterationLimit,
    /// The job's cancel checkpoint fired (every 64 pivots).
    Cancelled,
}

struct Tableau {
    /// `m` rows of `ncol + 1` entries (last = rhs).
    t: Vec<Vec<f64>>,
    /// Reduced-cost row; `obj[ncol] = −objective`.
    obj: Vec<f64>,
    basis: Vec<usize>,
    ncol: usize,
    pivots: usize,
}

impl Tableau {
    fn pivot(&mut self, r: usize, e: usize) {
        let p = self.t[r][e];
        for v in &mut self.t[r] {
            *v /= p;
        }
        self.t[r][e] = 1.0;
        let prow = self.t[r].clone();
        for (k, row) in self.t.iter_mut().enumerate() {
            let f = row[e];
            if k != r && f != 0.0 {
                for (v, pv) in row.iter_mut().zip(&prow) {
                    *v -= f * pv;
                }
                row[e] = 0.0;
            }
        }
        let f = self.obj[e];
        if f != 0.0 {
            for (v, pv) in self.obj.iter_mut().zip(&prow) {
                *v -= f * pv;
            }
            self.obj[e] = 0.0;
        }
        self.basis[r] = e;
        self.pivots += 1;
    }

    /// Bland's rule: lowest-index improving column, min-ratio row with ties
    /// broken by lowest basic index.
    fn optimise(&mut self, allowed: usize, tol_d: f64) -> Result<(), LpError> {
        let rhs = self.ncol;
        loop {
            let Some(e) = (0..allowed).find(|&j| self.obj[j] < -tol_d) else {
                return Ok(());
            };
            if self.pivots >= MAX_PIVOTS {
                return Err(LpError::IterationLimit);
            }
            if self.pivots % 64 == 63 && crate::progress::check().is_err() {
                return Err(LpError::Cancelled);
            }
            let mut best: Option<(usize, f64)> = None;
            for (r, row) in self.t.iter().enumerate() {
                if row[e] > 1e-11 {
                    let ratio = row[rhs].max(0.0) / row[e];
                    best = match best {
                        None => Some((r, ratio)),
                        Some((br, bv)) => {
                            let tie = (ratio - bv).abs() <= 1e-12 * (1.0 + bv.abs());
                            if (tie && self.basis[r] < self.basis[br]) || (!tie && ratio < bv) {
                                Some((r, ratio))
                            } else {
                                Some((br, bv))
                            }
                        }
                    };
                }
            }
            let Some((r, _)) = best else {
                return Err(LpError::Unbounded);
            };
            self.pivot(r, e);
        }
    }
}

/// Minimise `c·y` subject to `rows` and `y ≥ 0`.  Returns `(y, pivots)`.
fn simplex(c: &[f64], rows: &[(Vec<f64>, Sense, f64)]) -> Result<(Vec<f64>, usize), LpError> {
    let nv = c.len();
    // Normalise rows (max |aᵢ| = 1) and make rhs ≥ 0.
    let mut norm: Vec<(Vec<f64>, Sense, f64)> = Vec::new();
    for (a, s, b) in rows {
        let scale = a.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        if scale == 0.0 {
            let tol = 1e-12 * (1.0 + b.abs());
            let ok = match s {
                Sense::Le => *b >= -tol,
                Sense::Ge => *b <= tol,
                Sense::Eq => b.abs() <= tol,
            };
            if !ok {
                return Err(LpError::Infeasible);
            }
            continue;
        }
        let (mut a, mut s, mut b) = (
            a.iter().map(|v| v / scale).collect::<Vec<_>>(),
            *s,
            b / scale,
        );
        if b < 0.0 {
            a.iter_mut().for_each(|v| *v = -*v);
            b = -b;
            s = match s {
                Sense::Le => Sense::Ge,
                Sense::Ge => Sense::Le,
                Sense::Eq => Sense::Eq,
            };
        }
        norm.push((a, s, b));
    }
    let m = norm.len();
    let n_slack = norm.iter().filter(|r| r.1 != Sense::Eq).count();
    let n_art = norm.iter().filter(|r| r.1 != Sense::Le).count();
    let art0 = nv + n_slack;
    let ncol = art0 + n_art;
    let mut t = vec![vec![0.0; ncol + 1]; m];
    let mut basis = vec![0; m];
    let (mut ks, mut ka) = (nv, art0);
    for (r, (a, s, b)) in norm.iter().enumerate() {
        t[r][..nv].copy_from_slice(a);
        t[r][ncol] = *b;
        match s {
            Sense::Le => {
                t[r][ks] = 1.0;
                basis[r] = ks;
                ks += 1;
            }
            Sense::Ge => {
                t[r][ks] = -1.0;
                ks += 1;
                t[r][ka] = 1.0;
                basis[r] = ka;
                ka += 1;
            }
            Sense::Eq => {
                t[r][ka] = 1.0;
                basis[r] = ka;
                ka += 1;
            }
        }
    }
    let bmax = norm.iter().fold(1.0f64, |mx, r| mx.max(r.2));
    // Phase 1: minimise Σ artificials.
    let mut obj = vec![0.0; ncol + 1];
    obj[art0..ncol].fill(1.0);
    for (r, row) in t.iter().enumerate() {
        if basis[r] >= art0 {
            for (o, v) in obj.iter_mut().zip(row) {
                *o -= v;
            }
        }
    }
    let mut tab = Tableau {
        t,
        obj,
        basis,
        ncol,
        pivots: 0,
    };
    tab.optimise(ncol, 1e-11)?;
    if -tab.obj[ncol] > 1e-9 * bmax {
        return Err(LpError::Infeasible);
    }
    // Drive zero-level artificials out of the basis; drop redundant rows.
    let mut r = 0;
    while r < tab.t.len() {
        if tab.basis[r] >= art0 {
            if let Some(j) = (0..art0).find(|&j| tab.t[r][j].abs() > 1e-9) {
                tab.pivot(r, j);
            } else {
                tab.t.remove(r);
                tab.basis.remove(r);
                continue;
            }
        }
        r += 1;
    }
    for row in &mut tab.t {
        if row[ncol] < 0.0 {
            row[ncol] = 0.0;
        }
    }
    // Phase 2.
    let cost = |j: usize| if j < nv { c[j] } else { 0.0 };
    let mut obj = vec![0.0; ncol + 1];
    obj[..nv].copy_from_slice(c);
    for (row, &bj) in tab.t.iter().zip(&tab.basis) {
        let cb = cost(bj);
        if cb != 0.0 {
            for (o, v) in obj.iter_mut().zip(row) {
                *o -= cb * v;
            }
        }
    }
    tab.obj = obj;
    let cscale = c.iter().fold(1.0f64, |mx, v| mx.max(v.abs()));
    tab.optimise(art0, 1e-11 * cscale)?;
    let mut y = vec![0.0; nv];
    for (row, &bj) in tab.t.iter().zip(&tab.basis) {
        if bj < nv {
            y[bj] = row[ncol].max(0.0);
        }
    }
    Ok((y, tab.pivots))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn con(base: f64, coeffs: &[f64], bound: UlfBound) -> UlfConstraint {
        UlfConstraint {
            base,
            coeffs: coeffs.to_vec(),
            bound,
        }
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-9 * (1.0 + a.abs().max(b.abs()))
    }

    fn satisfied(
        s: &UlfSolution,
        cs: &[UlfConstraint],
        bounds: &[(Option<f64>, Option<f64>)],
    ) -> bool {
        let tol = |v: f64| 1e-9 * (1.0 + v.abs());
        cs.iter().zip(&s.responses).all(|(c, &r)| match c.bound {
            UlfBound::Equal(v) => (r - v).abs() <= tol(v),
            UlfBound::Upper(v) => r <= v + tol(v),
            UlfBound::Lower(v) => r >= v - tol(v),
            UlfBound::Range(lo, hi) => r >= lo - tol(lo) && r <= hi + tol(hi),
        }) && s.factors.iter().zip(bounds).all(|(&x, (lo, hi))| {
            lo.is_none_or(|l| x >= l - tol(l)) && hi.is_none_or(|h| x <= h + tol(h))
        })
    }

    #[test]
    fn ulf_lp_labels_and_default() {
        assert_eq!(UlfObjective::default(), UlfObjective::Square);
        assert_eq!(UlfObjective::ALL.len(), 3);
        assert_eq!(UlfObjective::Linear.label(), "Linear Σw·|x|");
    }

    #[test]
    fn ulf_lp_single_lower() {
        let cs = [con(0.0, &[2.0], UlfBound::Lower(4.0))];
        let s = solve_ulf(UlfObjective::Linear, &[1.0], &[(None, None)], &cs).unwrap();
        assert!(close(s.factors[0], 2.0) && close(s.objective, 2.0), "{s:?}");
        let s = solve_ulf(UlfObjective::MaxAbs, &[1.0], &[(None, None)], &cs).unwrap();
        assert!(close(s.factors[0], 2.0) && close(s.objective, 2.0), "{s:?}");
    }

    #[test]
    fn ulf_lp_sum_equal_three_objectives() {
        let cs = [con(0.0, &[1.0, 1.0], UlfBound::Equal(3.0))];
        let b = [(None, None); 2];
        let s = solve_ulf(UlfObjective::Linear, &[1.0, 2.0], &b, &cs).unwrap();
        assert!(
            close(s.factors[0], 3.0) && close(s.factors[1], 0.0) && close(s.objective, 3.0),
            "{s:?}"
        );
        let s = solve_ulf(UlfObjective::MaxAbs, &[1.0, 1.0], &b, &cs).unwrap();
        assert!(
            close(s.factors[0], 1.5) && close(s.factors[1], 1.5) && close(s.objective, 1.5),
            "{s:?}"
        );
        let s = solve_ulf(UlfObjective::Square, &[1.0, 2.0], &b, &cs).unwrap();
        assert!(
            close(s.factors[0], 2.0) && close(s.factors[1], 1.0) && close(s.objective, 6.0),
            "{s:?}"
        );
        assert!(satisfied(&s, &cs, &b));
    }

    #[test]
    fn ulf_lp_range_and_factor_bounds_active() {
        // 2 ≤ x1 + x2 ≤ 5, x1 ≤ 0.5 (bound), w = (1, 3): Linear wants x1
        // as large as allowed → x = (0.5, 1.5), obj 0.5 + 4.5 = 5.
        let cs = [con(0.0, &[1.0, 1.0], UlfBound::Range(2.0, 5.0))];
        let b = [(None, Some(0.5)), (None, None)];
        let s = solve_ulf(UlfObjective::Linear, &[1.0, 3.0], &b, &cs).unwrap();
        assert!(
            close(s.factors[0], 0.5) && close(s.factors[1], 1.5) && close(s.objective, 5.0),
            "{s:?}"
        );
        assert!(satisfied(&s, &cs, &b));
        // MaxAbs w = (1,1): x1 ≤ 0.5 → x2 = 1.5, obj 1.5.
        let s = solve_ulf(UlfObjective::MaxAbs, &[1.0, 1.0], &b, &cs).unwrap();
        assert!(close(s.objective, 1.5) && close(s.factors[1], 1.5), "{s:?}");
        assert!(satisfied(&s, &cs, &b));
        // Lower factor bound active: x1 ≥ 4 with r ≤ 5 range → x = (4, 0).
        let b = [(Some(4.0), None), (None, None)];
        let s = solve_ulf(UlfObjective::Linear, &[1.0, 3.0], &b, &cs).unwrap();
        assert!(
            close(s.factors[0], 4.0) && close(s.factors[1], 0.0) && close(s.objective, 4.0),
            "{s:?}"
        );
    }

    #[test]
    fn ulf_lp_infeasible() {
        let cs = [con(0.0, &[1.0], UlfBound::Lower(3.0))];
        for obj in [UlfObjective::Linear, UlfObjective::MaxAbs] {
            let e = solve_ulf(obj, &[1.0], &[(None, Some(2.0))], &cs).unwrap_err();
            assert!(format!("{e:?}").contains("cannot be met"), "{e:?}");
        }
        let cs = [con(0.0, &[1.0], UlfBound::Range(2.0, 1.0))];
        assert!(solve_ulf(UlfObjective::Linear, &[1.0], &[(None, None)], &cs).is_err());
        // Bad input.
        assert!(solve_ulf(UlfObjective::Linear, &[0.0], &[(None, None)], &cs).is_err());
        assert!(solve_ulf(UlfObjective::Linear, &[1.0, 1.0], &[(None, None)], &cs).is_err());
    }

    #[test]
    fn ulf_lp_negative_solution() {
        // r = 1 + x ≤ 0 → x ≤ −1; w = 2 → |x| = 1, obj 2.
        let cs = [con(1.0, &[1.0], UlfBound::Upper(0.0))];
        let s = solve_ulf(UlfObjective::Linear, &[2.0], &[(None, None)], &cs).unwrap();
        assert!(
            close(s.factors[0], -1.0) && close(s.objective, 2.0),
            "{s:?}"
        );
        assert!(close(s.responses[0], 0.0));
        let s = solve_ulf(UlfObjective::MaxAbs, &[2.0], &[(None, None)], &cs).unwrap();
        assert!(
            close(s.factors[0], -1.0) && close(s.objective, 2.0),
            "{s:?}"
        );
    }

    #[test]
    fn ulf_lp_random_vs_qp() {
        let mut seed: u64 = 0x2545_F491_4F6C_DD1D;
        let mut rnd = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            ((seed >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
        };
        let mut qp_ok = 0;
        for _case in 0..20 {
            let n = 4;
            let x0: Vec<f64> = (0..n).map(|_| 3.0 * rnd()).collect();
            let w: Vec<f64> = (0..n).map(|_| 0.5 + rnd().abs()).collect();
            let mut cs = Vec::new();
            for k in 0..6 {
                let coeffs: Vec<f64> = (0..n).map(|_| 10.0 * rnd()).collect();
                let base = 100.0 * rnd();
                let r0 = base + coeffs.iter().zip(&x0).map(|(a, b)| a * b).sum::<f64>();
                let bound = match k % 3 {
                    0 => UlfBound::Lower(r0 - rnd().abs()),
                    1 => UlfBound::Upper(r0 + rnd().abs()),
                    _ => UlfBound::Range(r0 - 1.0, r0 + 0.5),
                };
                cs.push(con(base, &coeffs, bound));
            }
            let b = vec![(Some(-10.0), Some(10.0)); n];
            // P10b: the Square objective (Lawson–Hanson LDP) must solve
            // every feasible case and beat the known feasible point x0.
            let qp = match solve_ulf(UlfObjective::Square, &w, &b, &cs) {
                Ok(qp) => {
                    assert!(satisfied(&qp, &cs, &b));
                    let sq = |x: &[f64]| w.iter().zip(x).map(|(a, v)| a * v * v).sum::<f64>();
                    assert!(qp.objective <= sq(&x0) * (1.0 + 1e-9) + 1e-12);
                    qp_ok += 1;
                    qp.factors
                }
                Err(_) => x0.clone(),
            };
            let lin = solve_ulf(UlfObjective::Linear, &w, &b, &cs).unwrap();
            let mx = solve_ulf(UlfObjective::MaxAbs, &w, &b, &cs).unwrap();
            assert!(satisfied(&lin, &cs, &b), "{lin:?}");
            assert!(satisfied(&mx, &cs, &b), "{mx:?}");
            let lin_at = |x: &[f64]| w.iter().zip(x).map(|(a, v)| a * v.abs()).sum::<f64>();
            let max_at = |x: &[f64]| {
                w.iter()
                    .zip(x)
                    .map(|(a, v)| a * v.abs())
                    .fold(0.0, f64::max)
            };
            for x in [&qp, &x0, &mx.factors] {
                assert!(lin.objective <= lin_at(x) * (1.0 + 1e-9) + 1e-12);
            }
            for x in [&qp, &x0, &lin.factors] {
                assert!(mx.objective <= max_at(x) * (1.0 + 1e-9) + 1e-12);
            }
        }
        eprintln!("QP succeeded in {qp_ok}/20 random cases");
        assert_eq!(qp_ok, 20, "QP succeeded only {qp_ok}/20");
    }

    #[test]
    fn ulf_lp_degenerate_no_cycling() {
        // Beale's classic cycling example (cycles under Dantzig's rule):
        // max ¾x₁ − 150x₂ + x₃/50 − 6x₄, optimum 1/20 at (1/25, 0, 1, 0).
        let rows = vec![
            (vec![0.25, -60.0, -0.04, 9.0], Sense::Le, 0.0),
            (vec![0.5, -90.0, -0.02, 3.0], Sense::Le, 0.0),
            (vec![0.0, 0.0, 1.0, 0.0], Sense::Le, 1.0),
        ];
        let (y, piv) = simplex(&[-0.75, 150.0, -0.02, 6.0], &rows).unwrap();
        assert!(piv < 50);
        assert!(
            close(y[0], 0.04) && close(y[2], 1.0) && close(y[1], 0.0) && close(y[3], 0.0),
            "{y:?}"
        );
        // ULF with many redundant constraints through the optimum.
        let cs = [
            con(0.0, &[1.0, 1.0], UlfBound::Lower(2.0)),
            con(0.0, &[1.0, 1.0], UlfBound::Lower(2.0)),
            con(0.0, &[2.0, 2.0], UlfBound::Lower(4.0)),
            con(0.0, &[1.0, 0.0], UlfBound::Lower(1.0)),
            con(0.0, &[0.0, 1.0], UlfBound::Lower(1.0)),
            con(0.0, &[1.0, -1.0], UlfBound::Equal(0.0)),
        ];
        let b = [(Some(1.0), None); 2];
        for obj in [UlfObjective::Linear, UlfObjective::MaxAbs] {
            let s = solve_ulf(obj, &[1.0, 1.0], &b, &cs).unwrap();
            assert!(
                close(s.factors[0], 1.0) && close(s.factors[1], 1.0),
                "{s:?}"
            );
            assert!(satisfied(&s, &cs, &b));
        }
    }
}
