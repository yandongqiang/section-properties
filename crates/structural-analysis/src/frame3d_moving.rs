//! Civil NX P7: moving load analysis.
//!
//! * Influence lines (Müller-Breslau by direct unit-load solves): a unit
//!   force along `load_dir` (plus the torque of the lane eccentricity) is
//!   placed at every lane station; one factorisation of `K` serves all
//!   stations.  Ordinates are kept for **every** response component
//!   (node displacements, reactions, member end forces) so the moving-load
//!   envelope and the concurrent forces of any critical arrangement come
//!   from the same table.
//! * Lane load (uniform `q` over the adverse part of the influence line +
//!   concentrated `P` at its extreme ordinate) is evaluated exactly on the
//!   piecewise-linear line (zero crossings split).
//! * Vehicles (axle trains) are evaluated exactly: the response of a
//!   moving axle train over a piecewise-linear influence line is itself
//!   piecewise linear in the vehicle position, so its extremes lie at
//!   breakpoints where an axle stands on a station.
//! * Multi-lane: the `k` most adverse lanes, times the multi-lane factor
//!   `ξ_k`, maximised over the allowed `k`.
//! * JTG D60-2015 helpers (lane load `Pk`, impact factor `μ`, lane
//!   factors) in [`jtg_d60`].

use super::*;

/// One lane station: a load point on a member.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LaneStation {
    /// Member index.
    pub member: usize,
    /// Nondimensional position on the member (0 = node i, 1 = node j).
    pub xi: f64,
    /// Distance along the lane from its start (m).
    pub s: f64,
    /// Global coordinates of the station on the member axis.
    pub point: [f64; 3],
}

/// Geometry of a traffic lane: an ordered, continuous chain of members.
#[derive(Debug, Clone, PartialEq)]
pub struct LaneGeometry {
    /// Ordered member chain (each shares a node with the next).
    pub members: Vec<usize>,
    /// Transverse eccentricity of the lane centre from the member axis
    /// (m), positive to the side `t × up` (`up = −load_dir`; for a lane
    /// along +X with gravity −Y this is +Z).
    pub eccentricity: f64,
    /// Stations per member (≥ 1 segments; 1 = nodes only).
    pub subdivisions: usize,
}

/// Response component index layout of [`InfluenceTable::values`]:
/// `6·n_nodes` displacements, `6·n_nodes` reactions, `12·n_members`
/// member end forces (local).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ResponseComponent {
    /// Node displacement (global), dof 0..6.
    Displacement { node: usize, dof: usize },
    /// Node reaction (global), dof 0..6.
    Reaction { node: usize, dof: usize },
    /// Member end force (local), index 0..12 (0..6 at i, 6..12 at j).
    MemberForce { member: usize, index: usize },
}

impl ResponseComponent {
    /// Flat index for a model with `n_nodes` nodes.
    pub fn index(self, n_nodes: usize) -> usize {
        match self {
            Self::Displacement { node, dof } => node * 6 + dof,
            Self::Reaction { node, dof } => 6 * n_nodes + node * 6 + dof,
            Self::MemberForce { member, index } => 12 * n_nodes + member * 12 + index,
        }
    }

    /// Inverse of [`index`](Self::index).
    pub fn from_index(i: usize, n_nodes: usize) -> Self {
        if i < 6 * n_nodes {
            Self::Displacement { node: i / 6, dof: i % 6 }
        } else if i < 12 * n_nodes {
            let k = i - 6 * n_nodes;
            Self::Reaction { node: k / 6, dof: k % 6 }
        } else {
            let k = i - 12 * n_nodes;
            Self::MemberForce { member: k / 12, index: k % 12 }
        }
    }

    /// Shear-type component (member local Fy/Fz, or a support reaction
    /// force), for the JTG D60 `1.2·Pk` rule.
    pub fn is_shear(self) -> bool {
        match self {
            Self::MemberForce { index, .. } => matches!(index % 6, 1 | 2),
            Self::Reaction { dof, .. } => dof < 3,
            Self::Displacement { .. } => false,
        }
    }
}

/// Influence ordinates of all response components for one lane.
#[derive(Debug, Clone)]
pub struct InfluenceTable {
    /// Lane stations, ascending `s`.
    pub stations: Vec<LaneStation>,
    /// `values[k][c]` = response component `c` for a unit load at station `k`.
    pub values: Vec<Vec<f64>>,
    /// Nodes of the model (for [`ResponseComponent::index`]).
    pub n_nodes: usize,
    /// Members of the model.
    pub n_members: usize,
}

impl InfluenceTable {
    /// Number of response components.
    pub fn n_components(&self) -> usize {
        12 * self.n_nodes + 12 * self.n_members
    }

    /// Station distances.
    pub fn s(&self) -> Vec<f64> {
        self.stations.iter().map(|st| st.s).collect()
    }

    /// Influence line (ordinate per station) of component `c`.
    pub fn line(&self, c: usize) -> Vec<f64> {
        self.values.iter().map(|v| v[c]).collect()
    }

    /// Response vector of a load pattern given as station weights.
    pub fn apply(&self, w: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; self.n_components()];
        for (wk, row) in w.iter().zip(&self.values) {
            if *wk != 0.0 {
                for (o, v) in out.iter_mut().zip(row) {
                    *o += wk * v;
                }
            }
        }
        out
    }

    /// Unpack a response vector into a [`FrameAnalysisResult3D`] shaped
    /// like `template` (geometry fields are copied; `shell_results` is
    /// left empty).
    pub fn to_result(&self, r: &[f64], template: &FrameAnalysisResult3D) -> FrameAnalysisResult3D {
        let n6 = 6 * self.n_nodes;
        let mut out = template.clone();
        out.displacements = r[..n6].to_vec();
        out.reactions = r[n6..2 * n6].to_vec();
        out.member_end_forces = (0..self.n_members)
            .map(|m| {
                let mut f = [0.0; 12];
                f.copy_from_slice(&r[2 * n6 + 12 * m..2 * n6 + 12 * m + 12]);
                f
            })
            .collect();
        // Influence rows carry no shell values; recompute them from the
        // displacements with `FrameModel3D::shell_results` if needed.
        out.shell_results.clear();
        out
    }
}

fn sub3(a: (f64, f64, f64), b: (f64, f64, f64)) -> [f64; 3] {
    [a.0 - b.0, a.1 - b.1, a.2 - b.2]
}
fn norm3(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

impl FrameModel3D {
    /// Stations of a lane, ascending distance `s` from the lane start.
    /// The first member's direction is fixed by the node it shares with
    /// the second one (a single-member lane runs i → j).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for an empty or discontinuous chain or an
    /// out-of-range member.
    pub fn lane_stations(&self, lane: &LaneGeometry) -> Result<Vec<LaneStation>, FemError> {
        if lane.members.is_empty() {
            return Err(FemError::InvalidInput("lane has no elements".into()));
        }
        for &m in &lane.members {
            if m >= self.members.len() {
                return Err(FemError::InvalidInput(format!("lane element {m} out of range")));
            }
        }
        let ends = |m: usize| (self.members[m].node_i, self.members[m].node_j);
        // Start node of the chain.
        let (a0, b0) = ends(lane.members[0]);
        let mut cur = if lane.members.len() > 1 {
            let (a1, b1) = ends(lane.members[1]);
            if b0 == a1 || b0 == b1 {
                a0
            } else if a0 == a1 || a0 == b1 {
                b0
            } else {
                return Err(FemError::InvalidInput(
                    "lane elements 1 and 2 do not share a node".into(),
                ));
            }
        } else {
            a0
        };
        let nsub = lane.subdivisions.max(1);
        let mut out: Vec<LaneStation> = Vec::new();
        let mut s0 = 0.0;
        for (k, &m) in lane.members.iter().enumerate() {
            let (a, b) = ends(m);
            let reversed = if cur == a {
                false
            } else if cur == b {
                true
            } else {
                return Err(FemError::InvalidInput(format!(
                    "lane is discontinuous at element #{} (index {m})",
                    k + 1
                )));
            };
            let pa = self.nodes[a].coords();
            let pb = self.nodes[b].coords();
            let len = norm3(sub3(pb, pa));
            for step in 0..=nsub {
                // Interior nodes get two stations at the same `s` (end of
                // the previous member, start of this one) so member-end
                // force lines keep their jump at the node.
                let t = step as f64 / nsub as f64;
                let xi = if reversed { 1.0 - t } else { t };
                let point = [
                    pa.0 + xi * (pb.0 - pa.0),
                    pa.1 + xi * (pb.1 - pa.1),
                    pa.2 + xi * (pb.2 - pa.2),
                ];
                out.push(LaneStation { member: m, xi, s: s0 + t * len, point });
            }
            s0 += len;
            cur = if reversed { a } else { b };
        }
        Ok(out)
    }
}

impl FrameSolver3D {
    /// Influence table of `stations`: one solve per station with a unit
    /// force along `load_dir` (global, normalised internally) plus the
    /// torque `e·n × F` of the lane eccentricity about the member axis
    /// (consistent nodal torques).  `K` is factored once; prescribed
    /// displacements count as zero and the model's own loads are ignored.
    ///
    /// # Errors
    ///
    /// Solver errors (singular `K`), invalid stations or direction.
    pub fn influence_table(
        &self,
        stations: &[LaneStation],
        load_dir: [f64; 3],
        eccentricity: f64,
    ) -> Result<InfluenceTable, FemError> {
        let dn = norm3(load_dir);
        if dn.is_nan() || dn <= 0.0 || !dn.is_finite() || !eccentricity.is_finite() {
            return Err(FemError::InvalidInput("invalid moving-load direction".into()));
        }
        let dir = [load_dir[0] / dn, load_dir[1] / dn, load_dir[2] / dn];
        let up = [-dir[0], -dir[1], -dir[2]];
        let n_dof = self.n_dof;
        let model = &self.model;
        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n_dof];
        for i in 0..n_dof {
            let dep = self.dependent.get(i).is_some_and(|d| d.is_some());
            if !self.fixed_dofs[i] && !dep {
                global_to_free[i] = Some(free_to_global.len());
                free_to_global.push(i);
            }
        }
        if free_to_global.is_empty() {
            return Err(FemError::InvalidModel("all DOFs are constrained".into()));
        }
        let mut kc = self.k_global.clone();
        kc.compress();
        let (rp, cols, vals) = (kc.row_ptr(), kc.csr_cols(), kc.csr_vals());
        let mut k_ff = SparseMatrix::new(free_to_global.len());
        for (fi, &g) in free_to_global.iter().enumerate() {
            for idx in rp[g]..rp[g + 1] {
                if let Some(fj) = global_to_free[csr_cols_at(cols, idx)] {
                    k_ff.add(fi, fj, vals[idx]);
                }
            }
        }
        k_ff.compress();
        let registry = SolverRegistry::default();
        let mut solver = registry
            .create_selected(&k_ff, &self.solver_selection)
            .map_err(FemError::from)?;
        solver.factor(&k_ff)?;

        let mut values = Vec::with_capacity(stations.len());
        for st in stations {
            if st.member >= model.members.len() || !(0.0..=1.0).contains(&st.xi) {
                return Err(FemError::InvalidInput("invalid lane station".into()));
            }
            let m = &model.members[st.member];
            let (pi, pj) = m.flexible_ends(
                model.nodes[m.node_i].coords(),
                model.nodes[m.node_j].coords(),
            );
            let len = m.length(pi, pj);
            let (xh, yh, zh) = m.local_axes(pi, pj)?;
            let load = FrameMemberLoad::PointLoad {
                member_idx: st.member,
                xi: st.xi,
                f_x: dot3(xh, dir),
                f_y: dot3(yh, dir),
                f_z: dot3(zh, dir),
            };
            let mut f_eq = m.equivalent_loads_local(&load, len);
            if eccentricity != 0.0 {
                // Lane offset r = e·n, n = unit(t × up); M = r × F.
                let n = cross3(xh, up);
                let nn = norm3(n);
                if nn > 1e-12 {
                    let r = [
                        eccentricity * n[0] / nn,
                        eccentricity * n[1] / nn,
                        eccentricity * n[2] / nn,
                    ];
                    let mt = dot3(cross3(r, dir), xh);
                    f_eq[3] += mt * (1.0 - st.xi);
                    f_eq[9] += mt * st.xi;
                }
            }
            if !m.releases().is_empty() {
                let k_local = m.local_stiffness(pi, pj)?;
                f_eq = m.condense_equivalent_loads(f_eq, &k_local);
            }
            let t = m.transformation_matrix(pi, pj)?;
            let mut f_g = [0.0f64; 12];
            for (a, fa) in f_g.iter_mut().enumerate() {
                for b in 0..12 {
                    *fa += t[b][a] * f_eq[b];
                }
            }
            let f_g = model.to_node_frame_vec(m, f_g);
            let mut f_full = vec![0.0; n_dof];
            for a in 0..12 {
                let node = if a < 6 { m.node_i } else { m.node_j };
                f_full[model.dof_index(node, a % 6)] += f_g[a];
            }
            // Cᵀ f for rigid-link slaves.
            let mut f_red = f_full.clone();
            if !self.dependent.is_empty() {
                for (g, dep) in self.dependent.iter().enumerate() {
                    if let Some(terms) = dep {
                        for &(a, c) in terms {
                            f_red[a] += c * f_full[g];
                        }
                        f_red[g] = 0.0;
                    }
                }
            }
            let rhs: Vec<f64> = free_to_global.iter().map(|&g| f_red[g]).collect();
            let u_free = solver.solve(&rhs)?;
            let mut u = vec![0.0; n_dof];
            for (fi, &g) in free_to_global.iter().enumerate() {
                u[g] = u_free[fi];
            }
            for (g, dep) in self.dependent.iter().enumerate() {
                if let Some(terms) = dep {
                    u[g] = terms.iter().map(|&(a, c)| c * u[a]).sum();
                }
            }
            let rec = self.recover_custom(u, &f_full, st.member, &f_eq)?;
            let mut row = Vec::with_capacity(12 * model.nodes.len() + 12 * model.members.len());
            row.extend_from_slice(&rec.displacements);
            row.extend_from_slice(&rec.reactions);
            for f in &rec.member_end_forces {
                row.extend_from_slice(f);
            }
            values.push(row);
        }
        Ok(InfluenceTable {
            stations: stations.to_vec(),
            values,
            n_nodes: model.nodes.len(),
            n_members: model.members.len(),
        })
    }
}

#[inline]
fn csr_cols_at(cols: &[usize], idx: usize) -> usize {
    cols[idx]
}

// ---------------------------------------------------------------------------
// Piecewise-linear influence line evaluation
// ---------------------------------------------------------------------------

/// Locates `x` on the station axis: `Exact(k)` when `x` coincides with
/// station `k` (the first of a duplicate group for the left limit, the
/// last for the right limit), `Between(k)` for `s[k-1] < x < s[k]`, or
/// `Outside`.
enum Locate {
    Exact(usize),
    Between(usize),
    Outside,
}

fn locate(s: &[f64], x: f64, right: bool) -> Locate {
    let n = s.len();
    if n == 0 {
        return Locate::Outside;
    }
    let tol = 1e-9 * (1.0 + s[n - 1].abs());
    if right {
        let k = s.partition_point(|&v| v <= x + tol);
        if k > 0 && (s[k - 1] - x).abs() <= tol {
            // right limit at the lane end is off the lane
            return if k == n { Locate::Outside } else { Locate::Exact(k - 1) };
        }
        if k == 0 || k >= n { Locate::Outside } else { Locate::Between(k) }
    } else {
        let k = s.partition_point(|&v| v < x - tol);
        if k < n && (s[k] - x).abs() <= tol {
            return if k == 0 { Locate::Outside } else { Locate::Exact(k) };
        }
        if k == 0 || k >= n { Locate::Outside } else { Locate::Between(k) }
    }
}

/// One-sided ordinate of the piecewise-linear line `(s, eta)` at `x`
/// (`right` = limit from the right); 0 off the lane.  Duplicate stations
/// carry jumps.
pub fn ordinate_side(s: &[f64], eta: &[f64], x: f64, right: bool) -> f64 {
    match locate(s, x, right) {
        Locate::Exact(k) => eta[k],
        Locate::Between(k) => {
            let t = (x - s[k - 1]) / (s[k] - s[k - 1]);
            eta[k - 1] + t * (eta[k] - eta[k - 1])
        }
        Locate::Outside => 0.0,
    }
}

/// Ordinate at `x`: the right limit, except at the lane end (left limit).
pub fn ordinate(s: &[f64], eta: &[f64], x: f64) -> f64 {
    let n = s.len();
    if n > 0 && (x - s[n - 1]).abs() <= 1e-9 * (1.0 + s[n - 1].abs()) {
        return ordinate_side(s, eta, x, false);
    }
    ordinate_side(s, eta, x, true)
}

/// Adds the station weights of a point load `p` at `x` (one-sided) to `w`.
fn add_point_weight(s: &[f64], x: f64, p: f64, right: bool, w: &mut [f64]) {
    match locate(s, x, right) {
        Locate::Exact(k) => w[k] += p,
        Locate::Between(k) => {
            let t = (x - s[k - 1]) / (s[k] - s[k - 1]);
            w[k - 1] += p * (1.0 - t);
            w[k] += p * t;
        }
        Locate::Outside => {}
    }
}

/// Station weights of a uniform load `q` on `[a, b]` within segment
/// `k-1..k` (exact for piecewise-linear lines).
fn add_segment_uniform(s: &[f64], k: usize, a: f64, b: f64, q: f64, w: &mut [f64]) {
    let (s0, s1) = (s[k - 1], s[k]);
    let h = s1 - s0;
    if h <= 0.0 || b <= a {
        return;
    }
    let ta = (a - s0) / h;
    let tb = (b - s0) / h;
    // ∫ (1−t) and ∫ t over [ta, tb], times h.
    let i1 = h * ((tb - ta) - 0.5 * (tb * tb - ta * ta));
    let i2 = h * 0.5 * (tb * tb - ta * ta);
    w[k - 1] += q * i1;
    w[k] += q * i2;
}

/// Critical lane-load arrangement for one lane.
#[derive(Debug, Clone, PartialEq)]
pub struct LanePattern {
    /// Loaded intervals `[a, b]` of the uniform load.
    pub intervals: Vec<(f64, f64)>,
    /// Position `s` of the concentrated load (`None` when no adverse area).
    pub point: Option<f64>,
    /// Station of the concentrated load (side of a jump).
    pub point_station: Option<usize>,
    /// Uniform intensity used.
    pub q: f64,
    /// Concentrated load used.
    pub p: f64,
}

/// Extreme of a lane load (`q` on the adverse part, `p` at the extreme
/// ordinate).  `maximize = false` gives the minimum (most negative).
/// Returns `(value, pattern)`; value is `0` when nothing is adverse.
pub fn lane_load_extreme(s: &[f64], eta: &[f64], q: f64, p: f64, maximize: bool) -> (f64, LanePattern) {
    let sg = if maximize { 1.0 } else { -1.0 };
    let mut value = 0.0;
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    for k in 1..s.len() {
        let (s0, s1) = (s[k - 1], s[k]);
        let (e0, e1) = (sg * eta[k - 1], sg * eta[k]);
        if s1 <= s0 {
            continue;
        }
        let (a, b) = if e0 >= 0.0 && e1 >= 0.0 {
            (s0, s1)
        } else if e0 <= 0.0 && e1 <= 0.0 {
            continue;
        } else {
            let x0 = s0 + (s1 - s0) * e0 / (e0 - e1);
            if e0 > 0.0 { (s0, x0) } else { (x0, s1) }
        };
        let at = |x: f64| eta[k - 1] + (x - s0) / (s1 - s0) * (eta[k] - eta[k - 1]);
        let ea = at(a) * sg;
        let eb = at(b) * sg;
        let area = 0.5 * (ea + eb) * (b - a);
        if area > 0.0 {
            value += q * area;
            match intervals.last_mut() {
                Some((_, lb)) if (*lb - a).abs() < 1e-12 => *lb = b,
                _ => intervals.push((a, b)),
            }
        }
    }
    let mut point = None;
    let mut point_station = None;
    let mut best = 0.0;
    for (k, &e) in eta.iter().enumerate() {
        if sg * e > best {
            best = sg * e;
            point = Some(s[k]);
            point_station = Some(k);
        }
    }
    value += p * best;
    (sg * value, LanePattern { intervals, point, point_station, q, p })
}

impl LanePattern {
    /// Station weights of the pattern (for concurrent responses).
    pub fn weights(&self, s: &[f64]) -> Vec<f64> {
        let mut w = vec![0.0; s.len()];
        for &(a, b) in &self.intervals {
            for k in 1..s.len() {
                let lo = a.max(s[k - 1]);
                let hi = b.min(s[k]);
                if hi > lo {
                    add_segment_uniform(s, k, lo, hi, self.q, &mut w);
                }
            }
        }
        if let Some(k) = self.point_station {
            w[k] += self.p;
        }
        w
    }
}

/// An axle train: `(offset from the front axle (m), load)`.
#[derive(Debug, Clone, PartialEq)]
pub struct AxleTrain {
    /// Axles, offsets ascending from 0 (front).
    pub axles: Vec<(f64, f64)>,
}

/// Travel directions considered.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TravelDirection {
    /// Along increasing `s` only.
    Forward,
    /// Along decreasing `s` only.
    Backward,
    /// Both.
    #[default]
    Both,
}

/// Critical vehicle position.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehiclePattern {
    /// Front-axle position `s`.
    pub front: f64,
    /// `true` when travelling towards decreasing `s`.
    pub backward: bool,
    /// One-sided limit used at jumps (`true` = from the right).
    pub right: bool,
}

impl AxleTrain {
    /// Axle positions (s) for a front-axle position.
    pub fn positions(&self, front: f64, backward: bool) -> Vec<(f64, f64)> {
        self.axles
            .iter()
            .map(|&(d, p)| (if backward { front + d } else { front - d }, p))
            .collect()
    }

    /// Response at a position (generic point: right limits, except at
    /// the lane end).
    pub fn response(&self, s: &[f64], eta: &[f64], front: f64, backward: bool) -> f64 {
        self.positions(front, backward)
            .iter()
            .map(|&(x, p)| p * ordinate(s, eta, x))
            .sum()
    }

    /// One-sided response (all axles take the same side limit).
    pub fn response_side(&self, s: &[f64], eta: &[f64], front: f64, backward: bool, right: bool) -> f64 {
        self.positions(front, backward)
            .iter()
            .map(|&(x, p)| p * ordinate_side(s, eta, x, right))
            .sum()
    }

    /// Extreme over all positions (exact: breakpoints).  The vehicle may
    /// stand partly off the lane; value ≥ 0 for max (≤ 0 for min) since a
    /// vehicle fully off the lane gives 0.
    pub fn extreme(
        &self,
        s: &[f64],
        eta: &[f64],
        dirs: TravelDirection,
        maximize: bool,
    ) -> (f64, Option<VehiclePattern>) {
        let sg = if maximize { 1.0 } else { -1.0 };
        let mut best = 0.0f64;
        let mut pat = None;
        let both = [false, true];
        for &backward in &both {
            match dirs {
                TravelDirection::Forward if backward => continue,
                TravelDirection::Backward if !backward => continue,
                _ => {}
            }
            for &sk in s {
                for &(d, _) in &self.axles {
                    let front = if backward { sk - d } else { sk + d };
                    for right in [false, true] {
                        let v = sg * self.response_side(s, eta, front, backward, right);
                        if v > best + 1e-15 * best.abs().max(1.0) {
                            best = v;
                            pat = Some(VehiclePattern { front, backward, right });
                        }
                    }
                }
            }
        }
        (sg * best, pat)
    }

    /// Station weights of the vehicle at a position.
    pub fn weights(&self, s: &[f64], pat: VehiclePattern) -> Vec<f64> {
        let mut w = vec![0.0; s.len()];
        for (x, p) in self.positions(pat.front, pat.backward) {
            add_point_weight(s, x, p, pat.right, &mut w);
        }
        w
    }
}

/// A moving-load model applied per lane.
#[derive(Debug, Clone, PartialEq)]
pub enum MovingLoadModel {
    /// Lane load: uniform `q` + concentrated `p` (`p_shear` for shear
    /// components).
    Lane { q: f64, p: f64, p_shear: f64 },
    /// Axle train.
    Vehicle { train: AxleTrain, dirs: TravelDirection },
}

/// Critical arrangement on one lane.
#[derive(Debug, Clone, PartialEq)]
pub enum LaneArrangement {
    /// Lane load.
    Lane(LanePattern),
    /// Vehicle.
    Vehicle(VehiclePattern),
}

/// Moving-load case: lanes (influence tables), load model, multi-lane
/// factors and a global multiplier (scale × (1+μ) × longitudinal factor).
#[derive(Debug, Clone)]
pub struct MovingCase<'a> {
    /// Influence tables, one per lane.
    pub lanes: Vec<&'a InfluenceTable>,
    /// Load model.
    pub model: MovingLoadModel,
    /// Minimum number of loaded lanes (≥ 1).
    pub min_lanes: usize,
    /// Maximum number of loaded lanes.
    pub max_lanes: usize,
    /// `factors[k-1]` = multi-lane factor with `k` lanes loaded (missing
    /// entries repeat the last one; empty = 1.0).
    pub lane_factors: Vec<f64>,
    /// Global multiplier.
    pub multiplier: f64,
}

/// Critical arrangement of a component extreme.
#[derive(Debug, Clone, PartialEq)]
pub struct CriticalArrangement {
    /// Loaded lanes `(lane index, arrangement)`.
    pub lanes: Vec<(usize, LaneArrangement)>,
    /// Multi-lane factor used.
    pub lane_factor: f64,
    /// Extreme value (multiplier and lane factor included).
    pub value: f64,
}

/// Max / min envelope of all components.
#[derive(Debug, Clone)]
pub struct MovingEnvelope {
    /// Maximum per component.
    pub max: Vec<f64>,
    /// Minimum per component.
    pub min: Vec<f64>,
}

impl MovingCase<'_> {
    fn factor(&self, k: usize) -> f64 {
        if self.lane_factors.is_empty() {
            1.0
        } else {
            self.lane_factors[(k - 1).min(self.lane_factors.len() - 1)]
        }
    }

    fn lane_extreme(&self, l: usize, c: usize, maximize: bool) -> (f64, Option<LaneArrangement>) {
        let t = self.lanes[l];
        let s = t.s();
        let eta = t.line(c);
        self.lane_extreme_line(&s, &eta, c, t.n_nodes, maximize)
    }

    fn lane_extreme_line(
        &self,
        s: &[f64],
        eta: &[f64],
        c: usize,
        n_nodes: usize,
        maximize: bool,
    ) -> (f64, Option<LaneArrangement>) {
        match &self.model {
            MovingLoadModel::Lane { q, p, p_shear } => {
                let pk = if ResponseComponent::from_index(c, n_nodes).is_shear() { *p_shear } else { *p };
                let (v, pat) = lane_load_extreme(s, eta, *q, pk, maximize);
                if v == 0.0 { (0.0, None) } else { (v, Some(LaneArrangement::Lane(pat))) }
            }
            MovingLoadModel::Vehicle { train, dirs } => {
                let (v, pat) = train.extreme(s, eta, *dirs, maximize);
                (v, pat.map(LaneArrangement::Vehicle))
            }
        }
    }

    fn combine(&self, per_lane: &mut [(usize, f64)], maximize: bool) -> (f64, usize, f64) {
        let sg = if maximize { 1.0 } else { -1.0 };
        per_lane.sort_by(|a, b| (sg * b.1).partial_cmp(&(sg * a.1)).unwrap_or(std::cmp::Ordering::Equal));
        let n = per_lane.len();
        let kmin = self.min_lanes.max(1).min(n);
        let kmax = self.max_lanes.max(kmin).min(n);
        let mut best = (0.0, 0usize, 1.0);
        let mut sum = 0.0;
        for k in 1..=kmax {
            sum += per_lane[k - 1].1;
            if k < kmin {
                continue;
            }
            let f = self.factor(k);
            let v = sg * sum * f;
            if v > sg * best.0 || best.1 == 0 {
                best = (sg * v, k, f);
            }
        }
        if sg * best.0 < 0.0 {
            best.0 = 0.0;
        }
        best
    }

    /// Envelope of all components.
    pub fn envelope(&self) -> MovingEnvelope {
        let nc = self.lanes.first().map_or(0, |t| t.n_components());
        let mut max = vec![0.0; nc];
        let mut min = vec![0.0; nc];
        let ss: Vec<Vec<f64>> = self.lanes.iter().map(|t| t.s()).collect();
        let n_nodes = self.lanes.first().map_or(0, |t| t.n_nodes);
        for c in 0..nc {
            for (maximize, slot) in [(true, &mut max), (false, &mut min)] {
                let mut per: Vec<(usize, f64)> = (0..self.lanes.len())
                    .map(|l| {
                        let eta = self.lanes[l].line(c);
                        (l, self.lane_extreme_line(&ss[l], &eta, c, n_nodes, maximize).0)
                    })
                    .collect();
                let (v, _, _) = self.combine(&mut per, maximize);
                slot[c] = v * self.multiplier;
            }
        }
        MovingEnvelope { max, min }
    }

    /// Moving tracer: critical arrangement of component `c`.
    pub fn critical(&self, c: usize, maximize: bool) -> CriticalArrangement {
        let mut per = Vec::new();
        let mut arr = Vec::new();
        for l in 0..self.lanes.len() {
            let (v, a) = self.lane_extreme(l, c, maximize);
            per.push((l, v));
            arr.push(a);
        }
        let (v, k, f) = self.combine(&mut per, maximize);
        let lanes = per
            .iter()
            .take(k)
            .filter_map(|&(l, _)| arr[l].clone().map(|a| (l, a)))
            .collect();
        CriticalArrangement { lanes, lane_factor: f, value: v * self.multiplier }
    }

    /// Concurrent response vector (all components) of an arrangement.
    pub fn concurrent(&self, arr: &CriticalArrangement) -> Vec<f64> {
        let nc = self.lanes.first().map_or(0, |t| t.n_components());
        let mut out = vec![0.0; nc];
        for (l, a) in &arr.lanes {
            let t = self.lanes[*l];
            let s = t.s();
            let w = match (a, &self.model) {
                (LaneArrangement::Lane(p), _) => p.weights(&s),
                (LaneArrangement::Vehicle(p), MovingLoadModel::Vehicle { train, .. }) => train.weights(&s, *p),
                _ => continue,
            };
            for (o, v) in out.iter_mut().zip(t.apply(&w)) {
                *o += v;
            }
        }
        let f = arr.lane_factor * self.multiplier;
        out.iter_mut().for_each(|v| *v *= f);
        out
    }
}

/// JTG D60-2015 (公路桥涵设计通用规范) helpers.  Units: kN, m, Hz.
///
/// Every code value is carried in [`jtg_d60::Params`] (its `Default` is the
/// code value) so callers can let the user override each one; the free
/// functions use the defaults.
pub mod jtg_d60 {
    /// Highway load class.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum HighwayClass {
        /// 公路-I级.
        I,
        /// 公路-II级 (`class_ii_ratio` × 公路-I级, 0.75 by default).
        II,
    }

    /// User-editable JTG D60 moving-load values (defaults = code values).
    #[derive(Debug, Clone, PartialEq)]
    pub struct Params {
        /// Uniform lane load qk of 公路-I级 (kN/m).
        pub qk: f64,
        /// Pk (kN) for L0 ≤ `pk_span_lo`.
        pub pk_lo: f64,
        /// Pk (kN) for L0 ≥ `pk_span_hi`.
        pub pk_hi: f64,
        /// Lower span breakpoint of Pk (m).
        pub pk_span_lo: f64,
        /// Upper span breakpoint of Pk (m); linear in between (= 2(L0+130)
        /// with the code values).
        pub pk_span_hi: f64,
        /// 公路-II级 / 公路-I级 ratio of qk and Pk.
        pub class_ii_ratio: f64,
        /// Multiplier on Pk for shear effects.
        pub pk_shear_factor: f64,
        /// Transverse multi-lane factors ξk for k = 1..8 loaded lanes.
        pub lane_factors: [f64; 8],
        /// Longitudinal reduction: `(L0 lower bound m, factor)` ascending;
        /// 1.0 below the first bound.
        pub longitudinal: Vec<(f64, f64)>,
        /// Impact μ = `mu_a`·ln f − `mu_b` for `mu_f_lo` ≤ f ≤ `mu_f_hi`.
        pub mu_a: f64,
        /// See `mu_a`.
        pub mu_b: f64,
        /// Lower frequency bound (Hz).
        pub mu_f_lo: f64,
        /// Upper frequency bound (Hz).
        pub mu_f_hi: f64,
        /// μ below `mu_f_lo`.
        pub mu_lo: f64,
        /// μ above `mu_f_hi`.
        pub mu_hi: f64,
    }

    impl Default for Params {
        fn default() -> Self {
            Self {
                qk: 10.5,
                pk_lo: 270.0,
                pk_hi: 360.0,
                pk_span_lo: 5.0,
                pk_span_hi: 50.0,
                class_ii_ratio: 0.75,
                pk_shear_factor: 1.2,
                lane_factors: LANE_FACTORS,
                longitudinal: vec![
                    (150.0, 0.97),
                    (400.0, 0.96),
                    (600.0, 0.95),
                    (800.0, 0.94),
                    (1000.0, 0.93),
                ],
                mu_a: 0.1767,
                mu_b: 0.0157,
                mu_f_lo: 1.5,
                mu_f_hi: 14.0,
                mu_lo: 0.05,
                mu_hi: 0.45,
            }
        }
    }

    impl Params {
        /// Lane load `(qk kN/m, Pk kN)` for the computed span `l0` (m).
        pub fn lane_load(&self, class: HighwayClass, l0: f64) -> (f64, f64) {
            let pk = if l0 <= self.pk_span_lo {
                self.pk_lo
            } else if l0 >= self.pk_span_hi {
                self.pk_hi
            } else {
                let t = (l0 - self.pk_span_lo) / (self.pk_span_hi - self.pk_span_lo);
                self.pk_lo + t * (self.pk_hi - self.pk_lo)
            };
            let f = match class {
                HighwayClass::I => 1.0,
                HighwayClass::II => self.class_ii_ratio,
            };
            (self.qk * f, pk * f)
        }

        /// Longitudinal reduction factor for the span `l0` (m).
        pub fn longitudinal_factor(&self, l0: f64) -> f64 {
            let mut f = 1.0;
            for &(lo, v) in &self.longitudinal {
                if l0 >= lo {
                    f = v;
                }
            }
            f
        }

        /// Impact factor μ of the fundamental frequency `f` (Hz).
        pub fn impact_factor(&self, f: f64) -> f64 {
            if f < self.mu_f_lo {
                self.mu_lo
            } else if f <= self.mu_f_hi {
                self.mu_a * f.ln() - self.mu_b
            } else {
                self.mu_hi
            }
        }

        /// Problems with user-edited values (empty = OK).
        pub fn validate(&self) -> Vec<String> {
            let mut e = Vec::new();
            let pos = |v: f64| v.is_finite() && v > 0.0;
            if !pos(self.qk) || !pos(self.pk_lo) || !pos(self.pk_hi) {
                e.push("qk and Pk must be positive".into());
            }
            if !(self.pk_span_hi > self.pk_span_lo && self.pk_span_lo >= 0.0) {
                e.push("Pk span breakpoints: need 0 ≤ lower < upper".into());
            }
            if !pos(self.class_ii_ratio) || !pos(self.pk_shear_factor) {
                e.push("Class II ratio and shear factor must be positive".into());
            }
            if self.lane_factors.iter().any(|v| !v.is_finite() || *v < 0.0) {
                e.push("multi-lane factors must be ≥ 0".into());
            }
            if self.longitudinal.windows(2).any(|w| w[1].0 <= w[0].0)
                || self.longitudinal.iter().any(|p| !pos(p.1))
            {
                e.push("longitudinal table: spans strictly ascending, factors > 0".into());
            }
            if !(self.mu_f_hi > self.mu_f_lo && self.mu_f_lo > 0.0) {
                e.push("impact factor frequency bounds: need 0 < lower < upper".into());
            }
            e
        }
    }

    /// Lane load `(qk kN/m, Pk kN)` for the computed span `l0` (m),
    /// §4.3.1-4: qk = 10.5; Pk = 270 (l0 ≤ 5), 360 (l0 ≥ 50), linear
    /// between (= 2(l0 + 130)); 公路-II级 = 0.75 ×.
    pub fn lane_load(class: HighwayClass, l0: f64) -> (f64, f64) {
        Params::default().lane_load(class, l0)
    }

    /// Shear-effect multiplier on Pk (§4.3.1-4).
    pub const PK_SHEAR_FACTOR: f64 = 1.2;

    /// Standard 550 kN vehicle (车辆荷载): `(offset from front axle m, axle load kN)`.
    pub const STANDARD_TRUCK: [(f64, f64); 5] = [
        (0.0, 30.0),
        (3.0, 120.0),
        (4.4, 120.0),
        (11.4, 140.0),
        (12.8, 140.0),
    ];

    /// Transverse multi-lane factors (横向车道布载系数), k = 1..8.
    pub const LANE_FACTORS: [f64; 8] = [1.20, 1.00, 0.78, 0.67, 0.60, 0.55, 0.52, 0.50];

    /// Longitudinal reduction factor (纵向折减系数) for the span `l0` (m).
    pub fn longitudinal_factor(l0: f64) -> f64 {
        Params::default().longitudinal_factor(l0)
    }

    /// Impact factor μ of the fundamental frequency `f` (Hz), §4.3.2.
    pub fn impact_factor(f: f64) -> f64 {
        Params::default().impact_factor(f)
    }
}
