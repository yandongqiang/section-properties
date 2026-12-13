//! Backward (dismantling) construction-stage analysis — Civil NX P10b.
//!
//! Starting from a **target final state** (typically the completed-bridge
//! analysis with the cable forces from the Unknown Load Factor), the stages
//! are undone in reverse order.  Each stage `s` (forward: one
//! instantaneous step in which the new members are attached stress-free and
//! the tensioned members are jacked to their force, see
//! [`ConstructionStage::tension_members`]) is reversed exactly:
//!
//! 1. the axial force of each member tensioned in `s` at the end of `s` is
//!    its **installation tension** (Civil NX *initial force control*);
//! 2. the stage's loads and tendon loads are removed;
//! 3. the jacking is released: the lack of fit that brings the tensioned
//!    members back to zero force is applied (linear, exact);
//! 4. the members and boundaries activated in `s` are removed.  A
//!    stress-free (forward) installation means they should carry nothing
//!    now — whatever they still carry is reported as the **closure
//!    residual** (lock-in that a forward analysis with stress-free
//!    activation cannot reproduce, e.g. a closure segment) and released.
//!
//! The analysis is **linear** (small displacements, step moduli as in the
//! forward instantaneous steps).  Creep / shrinkage, tendon time losses,
//! removal of members / boundaries / loads during the erection and
//! unstressed-length members are not supported (clear error) — partial.
//!
//! Feeding the installation tensions back as `tension_members` reproduces
//! the target exactly when all residuals are zero (linear superposition).

use super::*;

/// The state at the end of one stage (forward sense) from the backward
/// analysis.
#[derive(Debug, Clone)]
pub struct BackwardStage {
    /// Stage index.
    pub stage: usize,
    /// Cumulative state at the end of the stage.
    pub state: StageResponse,
    /// Installation tension of each tensioned member `(member, N)` (N,
    /// tension +; mean axial force at the end of its installation stage).
    pub installation: Vec<(usize, f64)>,
    /// Forces still carried by the stress-free members when they are
    /// removed `(member, local end forces)` — non-zero = closure residual.
    pub member_residual: Vec<(usize, [f64; 12])>,
    /// Reactions still carried by the boundaries activated in the stage
    /// when they are removed `(node, dof, reaction)`.
    pub reaction_residual: Vec<(usize, usize, f64)>,
}

/// Result of [`StagedModel::analyze_backward`].
#[derive(Debug, Clone)]
pub struct BackwardResult {
    /// One entry per stage, forward order.
    pub stages: Vec<BackwardStage>,
    /// State left after removing everything (zero for a consistent target).
    pub remainder: StageResponse,
    /// Geometry template.
    pub template: FrameAnalysisResult3D,
}

impl BackwardResult {
    /// Installation tensions of all stages `(stage, member, N)`.
    pub fn installation_forces(&self) -> Vec<(usize, usize, f64)> {
        self.stages
            .iter()
            .flat_map(|s| s.installation.iter().map(move |&(m, n)| (s.stage, m, n)))
            .collect()
    }

    /// Largest closure residual: `(max |member end force|, max |reaction|)`.
    pub fn max_residual(&self) -> (f64, f64) {
        let mf = self
            .stages
            .iter()
            .flat_map(|s| s.member_residual.iter().flat_map(|(_, f)| f.iter()))
            .fold(0.0f64, |a, v| a.max(v.abs()));
        let mr = self
            .stages
            .iter()
            .flat_map(|s| s.reaction_residual.iter().map(|r| r.2))
            .fold(0.0f64, |a, v| a.max(v.abs()));
        (mf, mr)
    }

    /// Displacement each node undergoes after the end of the stage in
    /// which it is first activated, up to the final state (6 per node; zero
    /// for nodes never activated) — the construction camber to add at
    /// installation is its negative.
    pub fn camber(&self, first_stage_of_node: &[Option<usize>]) -> Vec<f64> {
        let fin = &self
            .stages
            .last()
            .map(|s| s.state.u.clone())
            .unwrap_or_default();
        let mut out = vec![0.0; fin.len()];
        for (n, s) in first_stage_of_node.iter().enumerate() {
            if let Some(s) = s
                && let Some(bs) = self.stages.get(*s)
            {
                for d in 0..6 {
                    out[n * 6 + d] = fin[n * 6 + d] - bs.state.u[n * 6 + d];
                }
            }
        }
        out
    }
}

impl StagedModel {
    /// Unstressed (stress-free) length of member `m` in a state:
    /// `L0 = Lc − N̄·L/(E·A)` with the linearised chord `Lc = L + e·(uⱼ − uᵢ)`
    /// and the mean axial force `N̄ = (Nⱼ − Nᵢ)/2` (tension +; the mean is
    /// exact for a uniform axial load on the member).  Feeding `L0` back as
    /// [`ConstructionStage::unstressed_members`] reproduces the state.
    ///
    /// # Errors
    ///
    /// Member out of range, zero length or a state of the wrong size.
    pub fn unstressed_length(&self, m: usize, state: &StageResponse) -> Result<f64, FemError> {
        if m >= self.base.members.len()
            || state.f.len() != self.base.members.len()
            || state.u.len() != self.base.nodes.len() * 6
        {
            return Err(FemError::InvalidInput(format!(
                "unstressed length: member {m} / state size"
            )));
        }
        let (l, e) = self.chord(m)?;
        let el = &self.base.members[m];
        let du: f64 = (0..3)
            .map(|k| e[k] * (state.u[el.node_j * 6 + k] - state.u[el.node_i * 6 + k]))
            .sum();
        let n = 0.5 * (state.f[m][6] - state.f[m][0]);
        Ok(l + du - n * l / (el.section.E() * el.section.area()))
    }

    /// Stage in which each node is first part of the active structure.
    pub fn node_first_stage(&self) -> Vec<Option<usize>> {
        let mut out = vec![None; self.base.n_nodes()];
        for (si, s) in self.stages.iter().enumerate() {
            let mems = s
                .activate_members
                .iter()
                .map(|&(m, _)| m)
                .chain(s.tension_members.iter().map(|&(m, _)| m))
                .chain(s.unstressed_members.iter().map(|&(m, _)| m));
            for m in mems {
                let el = &self.base.members[m];
                for n in [el.node_i, el.node_j] {
                    if out[n].is_none() {
                        out[n] = Some(si);
                    }
                }
            }
        }
        out
    }

    /// Backward (dismantling) analysis from the target final state
    /// `target` (module doc).
    ///
    /// # Errors
    ///
    /// Invalid input, unsupported stage content (removals, creep /
    /// shrinkage, tendon time losses, unstressed-length members), a target
    /// of the wrong size or a singular intermediate structure.
    pub fn analyze_backward(&self, target: &StageResponse) -> Result<BackwardResult, FemError> {
        self.validate()?;
        let nm = self.base.n_members();
        let nn = self.base.n_nodes();
        let unsupported = |w: &str| {
            Err(FemError::InvalidInput(format!(
                "backward analysis (linear) does not support {w} yet"
            )))
        };
        if self.control.creep || self.control.shrinkage {
            return unsupported("creep / shrinkage — switch them off in the analysis control");
        }
        if self.tendons.iter().any(|t| !t.remaining.is_empty()) {
            return unsupported("tendon time-dependent losses");
        }
        for s in &self.stages {
            if !s.deactivate_members.is_empty()
                || !s.deactivate_boundaries.is_empty()
                || !s.deactivate_loads.is_empty()
            {
                return unsupported(&format!(
                    "removal of elements, boundaries or loads during the erection (stage {})",
                    s.name
                ));
            }
            if !s.unstressed_members.is_empty() {
                return unsupported(&format!(
                    "unstressed-length members (stage {}); use tensioned members",
                    s.name
                ));
            }
        }
        if target.u.len() != nn * 6 || target.r.len() != nn * 6 || target.f.len() != nm {
            return Err(FemError::InvalidInput(
                "backward analysis: target state does not match the model size".into(),
            ));
        }
        // Forward bookkeeping: activation time and age of every member,
        // active sets at each stage end.
        let mut cast = vec![0.0; nm];
        let mut act_stage: Vec<Option<usize>> = vec![None; nm];
        let mut bnd_stage: Vec<Option<usize>> = vec![None; self.boundaries.len()];
        let mut stage_time = Vec::with_capacity(self.stages.len());
        let mut time = 0.0;
        for (si, s) in self.stages.iter().enumerate() {
            stage_time.push(time);
            for &(m, age) in &s.activate_members {
                if act_stage[m].is_none() {
                    act_stage[m] = Some(si);
                    cast[m] = time - age;
                }
            }
            for &(m, _) in &s.tension_members {
                if act_stage[m].is_none() {
                    act_stage[m] = Some(si);
                    cast[m] = time - 28.0;
                }
            }
            for &b in &s.activate_boundaries {
                if bnd_stage[b].is_none() {
                    bnd_stage[b] = Some(si);
                }
            }
            time += s.duration;
        }
        let mut st: Vec<MemberState> = (0..nm)
            .map(|m| MemberState {
                active: act_stage[m].is_some(),
                cast: cast[m],
                hist: Vec::new(),
            })
            .collect();
        let mut bnd: Vec<bool> = bnd_stage.iter().map(|s| s.is_some()).collect();
        let mut pk_stage: Vec<Option<usize>> = vec![None; self.packets.len()];
        let mut td_stage: Vec<Option<usize>> = vec![None; self.tendons.len()];
        for (si, s) in self.stages.iter().enumerate() {
            for &p in &s.activate_loads {
                pk_stage[p].get_or_insert(si);
            }
            for &t in &s.activate_tendons {
                td_stage[t].get_or_insert(si);
            }
        }
        let mut total = target.clone();
        let mut by_src: Vec<StageResponse> =
            (0..5).map(|_| StageResponse::zero(nn * 6, nm)).collect();
        let mut template: Option<FrameAnalysisResult3D> = None;
        let mut out: Vec<BackwardStage> = Vec::new();
        for si in (0..self.stages.len()).rev() {
            crate::progress::report(
                (self.stages.len() - si) as f32 / self.stages.len().max(1) as f32,
                "backward stage",
            )?;
            let s = &self.stages[si];
            let t = stage_time[si];
            let mods: Vec<f64> = (0..nm)
                .map(|m| {
                    if st[m].active {
                        self.ratio(m, t - st[m].cast)
                    } else {
                        1.0
                    }
                })
                .collect();
            let taus = vec![0.0; nm];
            let state = total.clone();
            let tensioned: Vec<usize> = s
                .tension_members
                .iter()
                .map(|&(m, _)| m)
                .filter(|&m| act_stage[m] == Some(si))
                .collect();
            // Loads of the stage (packets first activated here + tendons).
            let mut loads = LoadPacket::default();
            for (p, ps) in pk_stage.iter().enumerate() {
                if *ps == Some(si) {
                    append(&mut loads, &self.packets[p].scaled(-1.0));
                }
            }
            for (k, ts) in td_stage.iter().enumerate() {
                if *ts == Some(si) {
                    append(&mut loads, &self.tendons[k].loads.scaled(-1.0));
                }
            }
            // 1. installation tensions = forces at the end of the stage.
            let installation: Vec<(usize, f64)> = tensioned
                .iter()
                .map(|&m| (m, 0.5 * (total.f[m][6] - total.f[m][0])))
                .collect();
            // 2. remove the stage's loads (tensioned members still attached).
            if !loads.is_empty() {
                let src = one(loads);
                let inc = self.solve_step(&st, &bnd, &mods, &src, &mut template)?;
                self.record(&mut st, &taus, &inc, &src, &mut total, &mut by_src);
            }
            // 3. release the jacking: lack of fit that brings the tensioned
            //    members back to zero force.
            if !tensioned.is_empty() {
                let zero: [LoadPacket; 5] = Default::default();
                let eps = self.lack_of_fit_for(
                    &st,
                    &bnd,
                    &mods,
                    &taus,
                    &zero,
                    &total,
                    &by_src,
                    &tensioned,
                    &vec![0.0; tensioned.len()],
                    &mut template,
                )?;
                let mut src: [LoadPacket; 5] = Default::default();
                for (k, &m) in tensioned.iter().enumerate() {
                    src[1].member.push(FrameMemberLoad::Thermal {
                        member_idx: m,
                        strain: eps[k],
                        curv_z: 0.0,
                        curv_y: 0.0,
                    });
                }
                let inc = self.solve_step(&st, &bnd, &mods, &src, &mut template)?;
                self.record(&mut st, &taus, &inc, &src, &mut total, &mut by_src);
            }
            // 4. members and boundaries activated in the stage.
            let mut rel = LoadPacket::default();
            let mut member_residual = Vec::new();
            for m in 0..nm {
                if act_stage[m] == Some(si) && st[m].active {
                    let f = total.f[m];
                    member_residual.push((m, f));
                    self.release(m, &f, &mut rel)?;
                    st[m].active = false;
                    total.f[m] = [0.0; 12];
                }
            }
            let mut reaction_residual = Vec::new();
            for b in 0..self.boundaries.len() {
                if bnd_stage[b] != Some(si) {
                    continue;
                }
                bnd[b] = false;
                if let StageBoundary::Fix { node, dofs } = self.boundaries[b] {
                    let mut f = [0.0; 6];
                    for d in 0..6 {
                        if dofs[d] && !self.restrained_by_other(&bnd, node, d) {
                            let r = total.r[node * 6 + d];
                            reaction_residual.push((node, d, r));
                            f[d] = -r;
                            total.r[node * 6 + d] = 0.0;
                        }
                    }
                    if f.iter().any(|v| *v != 0.0) {
                        rel.nodal.push((node, f));
                    }
                }
            }
            if !rel.is_empty() && st.iter().any(|m| m.active) {
                let src = one(rel);
                let inc = self.solve_step(&st, &bnd, &mods, &src, &mut template)?;
                self.record(&mut st, &taus, &inc, &src, &mut total, &mut by_src);
            }
            // Displacements of nodes that left the structure stay as the
            // remainder (zero for a consistent target).
            out.push(BackwardStage {
                stage: si,
                state,
                installation,
                member_residual,
                reaction_residual,
            });
        }
        out.reverse();
        let template = match template {
            Some(t) => t,
            None => {
                // Every stage empty of solves: build the template from a
                // forward run of the structure.
                return Err(FemError::InvalidModel(
                    "backward analysis: nothing to analyse".into(),
                ));
            }
        };
        Ok(BackwardResult {
            stages: out,
            remainder: total,
            template,
        })
    }

    /// Nodal loads equivalent to removing member `m` with end forces `f`.
    fn release(&self, m: usize, f: &[f64; 12], into: &mut LoadPacket) -> Result<(), FemError> {
        let fg = self.member_global(m, f)?;
        let el = &self.base.members[m];
        let mut a = [0.0; 6];
        let mut b = [0.0; 6];
        a.copy_from_slice(&fg[..6]);
        b.copy_from_slice(&fg[6..]);
        into.nodal
            .push((el.node_i, self.to_node_frame(el.node_i, a)));
        into.nodal
            .push((el.node_j, self.to_node_frame(el.node_j, b)));
        Ok(())
    }
}

fn one(p: LoadPacket) -> [LoadPacket; 5] {
    let mut a: [LoadPacket; 5] = Default::default();
    a[0] = p;
    a
}

impl StagedModel {
    /// Forward–backward closure iteration (linear, exact in one step):
    /// installation tensions of the `tension_members` of every stage such
    /// that the **final cable forces** of the forward analysis equal the
    /// target's mean axial forces.
    ///
    /// The forward final state is affine in the installation tensions
    /// `t`, so `N_final(t) = N₀ + G·t` is built from one forward run with
    /// `t = 0` and one per tensioned member, then `G·t = N_target − N₀` is
    /// solved.  When the backward residuals are zero this reproduces
    /// [`BackwardResult::installation_forces`]; with a closure lock-in
    /// (statically indeterminate erection) only the cable forces are
    /// matched — the girder keeps the locked-in difference.
    ///
    /// Returns `(stage, member, N)` in stage order.
    ///
    /// # Errors
    ///
    /// No tensioned members, a member tensioned twice, creep / shrinkage on
    /// (not affine in time), a singular influence matrix or analysis
    /// errors.
    pub fn match_cable_forces(
        &self,
        target: &StageResponse,
    ) -> Result<Vec<(usize, usize, f64)>, FemError> {
        self.match_cable_forces_info(target).map(|r| r.0)
    }

    /// [`Self::match_cable_forces`] plus whether the influence matrix was
    /// well conditioned (`true`: exact solve) or the minimum-norm
    /// least-squares fallback was used (`false`: a stage's cable forces are
    /// statically determined, e.g. a balanced cantilever on a bearing).
    ///
    /// # Errors
    ///
    /// As [`Self::match_cable_forces`].
    pub fn match_cable_forces_info(
        &self,
        target: &StageResponse,
    ) -> Result<(Tensions, bool), FemError> {
        if self.control.creep || self.control.shrinkage {
            return Err(FemError::InvalidInput(
                "cable force closure: switch creep / shrinkage off (linear superposition)".into(),
            ));
        }
        let slots: Vec<(usize, usize)> = self
            .stages
            .iter()
            .enumerate()
            .flat_map(|(si, s)| s.tension_members.iter().map(move |&(m, _)| (si, m)))
            .collect();
        if slots.is_empty() {
            return Err(FemError::InvalidInput(
                "cable force closure: no tensioned members".into(),
            ));
        }
        let mut seen = std::collections::HashSet::new();
        if !slots.iter().all(|(_, m)| seen.insert(*m)) {
            return Err(FemError::InvalidInput(
                "cable force closure: a member is tensioned twice".into(),
            ));
        }
        if target.f.len() != self.base.n_members() {
            return Err(FemError::InvalidInput(
                "cable force closure: target size".into(),
            ));
        }
        let run = |t: &[f64]| -> Result<Vec<f64>, FemError> {
            let mut sm = self.clone();
            let mut k = 0;
            for s in &mut sm.stages {
                for p in &mut s.tension_members {
                    p.1 = t[k];
                    k += 1;
                }
            }
            let r = sm.analyze()?;
            let fin = &r
                .steps
                .last()
                .ok_or_else(|| FemError::InvalidModel("no stage step".into()))?
                .total;
            Ok(slots
                .iter()
                .map(|&(_, m)| 0.5 * (fin.f[m][6] - fin.f[m][0]))
                .collect())
        };
        let n = slots.len();
        let n0 = run(&vec![0.0; n])?;
        let scale = slots
            .iter()
            .map(|&(_, m)| (0.5 * (target.f[m][6] - target.f[m][0])).abs())
            .fold(1.0f64, f64::max);
        let mut a: Vec<Vec<f64>> = vec![vec![0.0; n + 1]; n];
        for j in 0..n {
            crate::progress::check()?;
            let mut t = vec![0.0; n];
            t[j] = scale;
            let nj = run(&t)?;
            for i in 0..n {
                a[i][j] = (nj[i] - n0[i]) / scale;
            }
        }
        for (i, &(_, m)) in slots.iter().enumerate() {
            a[i][n] = 0.5 * (target.f[m][6] - target.f[m][0]) - n0[i];
        }
        // Exact solve; with a rank-deficient influence (cable forces of a
        // stage statically determined) the least-squares minimum-norm
        // tensions — the closure table then shows the remaining error.
        let exact = gauss(a.clone()).filter(|_| well_conditioned(&a));
        let ok = exact.is_some();
        let t = exact.unwrap_or_else(|| min_norm(&a));
        Ok((
            slots
                .iter()
                .zip(t)
                .map(|(&(si, m), v)| (si, m, v))
                .collect(),
            ok,
        ))
    }
}

/// Gaussian elimination with partial pivoting on an augmented `n × (n+1)`
/// matrix.
pub(super) fn gauss(mut a: Vec<Vec<f64>>) -> Option<Vec<f64>> {
    let n = a.len();
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-14 {
            return None;
        }
        a.swap(c, p);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            if f != 0.0 {
                for k in c..=n {
                    a[r][k] -= f * a[c][k];
                }
            }
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let mut s = a[r][n];
        for k in r + 1..n {
            s -= a[r][k] * x[k];
        }
        x[r] = s / a[r][r];
    }
    Some(x)
}

/// Rough conditioning test of an augmented `n × (n+1)` matrix: smallest
/// pivot of a partial-pivoting LU relative to the largest entry.
pub(super) fn well_conditioned(a: &[Vec<f64>]) -> bool {
    let n = a.len();
    let mut m: Vec<Vec<f64>> = a.iter().map(|r| r[..n].to_vec()).collect();
    let big = m.iter().flatten().fold(0.0f64, |x, v| x.max(v.abs()));
    if big == 0.0 {
        return false;
    }
    for c in 0..n {
        let p = (c..n)
            .max_by(|&i, &j| m[i][c].abs().total_cmp(&m[j][c].abs()))
            .unwrap_or(c);
        if m[p][c].abs() < 1e-9 * big {
            return false;
        }
        m.swap(c, p);
        for r in c + 1..n {
            let f = m[r][c] / m[c][c];
            for k in c..n {
                m[r][k] -= f * m[c][k];
            }
        }
    }
    true
}

/// Minimum-norm least-squares solution of an augmented `n × (n+1)` system
/// (Tikhonov-regularised normal equations, λ = 1e-10·trace/n).
pub(super) fn min_norm(a: &[Vec<f64>]) -> Vec<f64> {
    let n = a.len();
    let mut ata = vec![vec![0.0; n + 1]; n];
    for i in 0..n {
        for j in 0..n {
            ata[i][j] = (0..n).map(|k| a[k][i] * a[k][j]).sum();
        }
        ata[i][n] = (0..n).map(|k| a[k][i] * a[k][n]).sum();
    }
    let tr: f64 = (0..n).map(|i| ata[i][i]).sum::<f64>() / n.max(1) as f64;
    for (i, r) in ata.iter_mut().enumerate() {
        r[i] += 1e-10 * tr.max(1e-300);
    }
    gauss(ata).unwrap_or_else(|| vec![0.0; n])
}

// ---------------------------------------------------------------------------
// P10c: closure solve with installation-force bounds and closure-segment
// adjustments (counterweight / jacking).
// ---------------------------------------------------------------------------

/// Installation tensions `(stage, member, N)` in stage order.
pub type Tensions = Vec<(usize, usize, f64)>;

/// An extra unknown of the closure solve: a unit load applied in the step
/// of `apply_stage` (before the closure) and removed again in the step of
/// `remove_stage` (after the closure members are attached, so the removal
/// acts on the closed structure).  The net load is zero; what is left is a
/// self-equilibrated lock-in that cancels part of the closure residual.
#[derive(Debug, Clone, Default)]
pub struct ClosureAdjustment {
    /// Display name (e.g. "counterweight node 12").
    pub name: String,
    pub apply_stage: usize,
    pub remove_stage: usize,
    /// Unit load (node frame) scaled by the unknown factor.
    pub load: LoadPacket,
    /// Lower bound of the factor (e.g. `Some(0)`: a counterweight only
    /// pushes down).
    pub lower: Option<f64>,
}

/// A closure detected in the stage sequence: the non-cable members
/// activated in `stage` connect the previously active nodes `tips` (two
/// cantilever tips for an ordinary closure segment).
#[derive(Debug, Clone, PartialEq)]
pub struct ClosureSite {
    pub stage: usize,
    pub tips: Vec<usize>,
    pub members: Vec<usize>,
}

/// Options of [`StagedModel::solve_closure`].
#[derive(Debug, Clone, Default)]
pub struct ClosureSolveOptions {
    pub adjustments: Vec<ClosureAdjustment>,
    /// Row weights: cable forces (relative to max |N target|), member end
    /// forces and reactions (relative to max |target end force|).
    pub w_cable: f64,
    pub w_member: f64,
    pub w_reaction: f64,
    /// Members whose end forces enter the objective.
    pub members: Vec<usize>,
    /// Upper bound of each installation tension in slot (stage) order
    /// (`None` = free; empty = no bounds).
    pub upper: Vec<Option<f64>>,
}

/// Result of [`StagedModel::solve_closure`].
#[derive(Debug, Clone, PartialEq)]
pub struct ClosureSolution {
    /// `(stage, member, N)` in stage order.
    pub tensions: Vec<(usize, usize, f64)>,
    /// Factors of the adjustments.
    pub factors: Vec<f64>,
    /// `false`: the normal matrix is (near) singular — minimum-norm
    /// regularised least squares.
    pub well_conditioned: bool,
    /// Tension slots at their upper bound.
    pub active_upper: Vec<usize>,
    /// Adjustments at their lower bound.
    pub active_lower: Vec<usize>,
}

impl StagedModel {
    /// `(stage, member)` of every tensioned member, stage order.
    pub fn tension_slots(&self) -> Vec<(usize, usize)> {
        self.stages
            .iter()
            .enumerate()
            .flat_map(|(si, s)| s.tension_members.iter().map(move |&(m, _)| (si, m)))
            .collect()
    }

    /// A global nodal load `[Fx, Fy, Fz, Mx, My, Mz]` in the node frame.
    pub fn nodal_in_node_frame(&self, node: usize, v: [f64; 6]) -> [f64; 6] {
        self.to_node_frame(node, v)
    }

    /// Copy with the closure adjustments applied with `factors`.
    pub fn with_closure_adjustments(
        &self,
        adj: &[ClosureAdjustment],
        factors: &[f64],
    ) -> StagedModel {
        let mut sm = self.clone();
        for (a, &f) in adj.iter().zip(factors) {
            if f == 0.0 || a.apply_stage >= sm.stages.len() || a.remove_stage >= sm.stages.len() {
                continue;
            }
            sm.stages[a.apply_stage]
                .activate_loads
                .push(sm.packets.len());
            sm.packets.push(a.load.scaled(f));
            sm.stages[a.remove_stage]
                .activate_loads
                .push(sm.packets.len());
            sm.packets.push(a.load.scaled(-f));
        }
        sm
    }

    /// Closures of the stage sequence: in each stage `s ≥ 1`, the newly
    /// activated non-cable members are grouped into connected components;
    /// a component touching two or more nodes that were already active
    /// before `s` closes the structure between them.
    pub fn closure_sites(&self) -> Vec<ClosureSite> {
        let first = self.node_first_stage();
        let mut out = Vec::new();
        for (si, s) in self.stages.iter().enumerate().skip(1) {
            let mems: Vec<usize> = s
                .activate_members
                .iter()
                .map(|&(m, _)| m)
                .filter(|&m| !self.cable_members.get(m).copied().unwrap_or(false))
                .collect();
            let mut seen = vec![false; mems.len()];
            for start in 0..mems.len() {
                if seen[start] {
                    continue;
                }
                seen[start] = true;
                let mut comp = vec![mems[start]];
                let mut k = 0;
                while k < comp.len() {
                    let e = &self.base.members[comp[k]];
                    let (a, b) = (e.node_i, e.node_j);
                    for (j, &m) in mems.iter().enumerate() {
                        if seen[j] {
                            continue;
                        }
                        let f = &self.base.members[m];
                        // Connect through new nodes only (old nodes are the
                        // tips the component closes between).
                        let shared = [f.node_i, f.node_j]
                            .into_iter()
                            .any(|n| (n == a || n == b) && first[n].is_some_and(|fs| fs >= si));
                        if shared {
                            seen[j] = true;
                            comp.push(m);
                        }
                    }
                    k += 1;
                }
                let mut tips: Vec<usize> = comp
                    .iter()
                    .flat_map(|&m| {
                        let e = &self.base.members[m];
                        [e.node_i, e.node_j]
                    })
                    .filter(|&n| first[n].is_some_and(|fs| fs < si))
                    .collect();
                tips.sort_unstable();
                tips.dedup();
                if tips.len() >= 2 {
                    comp.sort_unstable();
                    out.push(ClosureSite {
                        stage: si,
                        tips,
                        members: comp,
                    });
                }
            }
        }
        out
    }

    /// Closure solve (P10c): installation tensions `t` (and adjustment
    /// factors `a`) minimising the weighted least-squares misfit of the
    /// forward final state against `target` — cable mean forces, the end
    /// forces of `opts.members` and the reactions — subject to
    /// `t ≤ upper` and the adjustments' lower bounds (Lawson–Hanson
    /// LSI → LDP / NNLS).  The forward state is affine in `(t, a)`: one
    /// forward run at zero plus one per unknown builds the influence
    /// matrix.  Without adjustments, the cable rows alone are used and the
    /// square system is solved exactly when well conditioned and within
    /// the bounds (= [`Self::match_cable_forces`]).
    ///
    /// # Errors
    ///
    /// As [`Self::match_cable_forces`]; infeasible bounds.
    pub fn solve_closure(
        &self,
        target: &StageResponse,
        opts: &ClosureSolveOptions,
    ) -> Result<ClosureSolution, FemError> {
        if self.control.creep || self.control.shrinkage {
            return Err(FemError::InvalidInput(
                "closure solve: switch creep / shrinkage off (linear superposition)".into(),
            ));
        }
        let slots = self.tension_slots();
        if slots.is_empty() && opts.adjustments.is_empty() {
            return Err(FemError::InvalidInput(
                "closure solve: no unknowns (tensioned members / adjustments)".into(),
            ));
        }
        let mut seen = std::collections::HashSet::new();
        if !slots.iter().all(|(_, m)| seen.insert(*m)) {
            return Err(FemError::InvalidInput(
                "closure solve: a member is tensioned twice".into(),
            ));
        }
        let nm = self.base.n_members();
        if target.f.len() != nm || target.r.len() != self.base.n_nodes() * 6 {
            return Err(FemError::InvalidInput("closure solve: target size".into()));
        }
        if opts.members.iter().any(|&m| m >= nm) {
            return Err(FemError::InvalidInput("closure solve: member index".into()));
        }
        let adj = &opts.adjustments;
        let (n, na) = (slots.len(), adj.len());
        let nx = n + na;
        let mean = |f: &[f64; 12]| 0.5 * (f[6] - f[0]);
        let sc = slots
            .iter()
            .map(|&(_, m)| mean(&target.f[m]).abs())
            .fold(1.0f64, f64::max);
        let sf = target
            .f
            .iter()
            .flat_map(|f| f.iter())
            .fold(1e-300f64, |a, v| a.max(v.abs()));
        let (wm, wr) = if na == 0 {
            (0.0, 0.0)
        } else {
            (opts.w_member, opts.w_reaction)
        };
        let wc = if na == 0 { 1.0 } else { opts.w_cable };
        let resp = |s: &StageResponse| -> Vec<f64> {
            let mut v: Vec<f64> = slots
                .iter()
                .map(|&(_, m)| wc / sc * mean(&s.f[m]))
                .collect();
            if wm != 0.0 {
                for &m in &opts.members {
                    v.extend(s.f[m].iter().map(|x| wm / sf * x));
                }
            }
            if wr != 0.0 {
                v.extend(s.r.iter().map(|x| wr / sf * x));
            }
            v
        };
        let run = |t: &[f64], a: &[f64]| -> Result<StageResponse, FemError> {
            let mut sm = self.with_closure_adjustments(adj, a);
            let mut k = 0;
            for s in &mut sm.stages {
                for p in &mut s.tension_members {
                    p.1 = t[k];
                    k += 1;
                }
            }
            let r = sm.analyze()?;
            Ok(r.steps
                .last()
                .ok_or_else(|| FemError::InvalidModel("no stage step".into()))?
                .total
                .clone())
        };
        let r0 = resp(&run(&vec![0.0; n], &vec![0.0; na])?);
        let b: Vec<f64> = resp(target).iter().zip(&r0).map(|(t, z)| t - z).collect();
        let rows = b.len();
        // Columns: tension j per unit `sc`, adjustment k per unit factor;
        // then normalised to unit length.
        let mut cols: Vec<Vec<f64>> = Vec::with_capacity(nx);
        for j in 0..n {
            crate::progress::check()?;
            let mut t = vec![0.0; n];
            t[j] = sc;
            let r = resp(&run(&t, &vec![0.0; na])?);
            cols.push(r.iter().zip(&r0).map(|(a, z)| a - z).collect());
        }
        for k in 0..na {
            crate::progress::check()?;
            let mut a = vec![0.0; na];
            a[k] = 1.0;
            let r = resp(&run(&vec![0.0; n], &a)?);
            cols.push(r.iter().zip(&r0).map(|(a, z)| a - z).collect());
        }
        let unit: Vec<f64> = (0..nx).map(|j| if j < n { sc } else { 1.0 }).collect();
        let norm: Vec<f64> = cols
            .iter()
            .map(|c| {
                let v = c.iter().map(|x| x * x).sum::<f64>().sqrt();
                if v > 0.0 { v } else { 1.0 }
            })
            .collect();
        for (c, s) in cols.iter_mut().zip(&norm) {
            c.iter_mut().for_each(|x| *x /= s);
        }
        // Bounds in y = x·norm (x in column units): rows g·y ≥ h.
        let mut cons: Vec<(Vec<f64>, f64, usize, bool)> = Vec::new();
        for j in 0..n {
            if let Some(u) = opts.upper.get(j).copied().flatten() {
                let mut g = vec![0.0; nx];
                g[j] = -1.0;
                cons.push((g, -u / unit[j] * norm[j], j, true));
            }
        }
        for (k, a) in adj.iter().enumerate() {
            if let Some(l) = a.lower {
                let mut g = vec![0.0; nx];
                g[n + k] = 1.0;
                cons.push((g, l * norm[n + k], k, false));
            }
        }
        let feasible = |y: &[f64]| {
            cons.iter().all(|(g, h, _, _)| {
                g.iter().zip(y).map(|(a, b)| a * b).sum::<f64>() >= h - 1e-10 * h.abs().max(1.0)
            })
        };
        // Normal equations (regularised) and Cholesky.
        let mut ata = vec![vec![0.0; nx]; nx];
        let mut atb = vec![0.0; nx];
        for i in 0..nx {
            for j in i..nx {
                let v: f64 = cols[i].iter().zip(&cols[j]).map(|(a, b)| a * b).sum();
                ata[i][j] = v;
                ata[j][i] = v;
            }
            atb[i] = cols[i].iter().zip(&b).map(|(a, b)| a * b).sum();
        }
        let _ = rows;
        let lam = 1e-10;
        for (i, r) in ata.iter_mut().enumerate() {
            r[i] += lam;
        }
        let l = cholesky(&ata).ok_or_else(|| {
            FemError::InvalidModel("closure solve: singular normal matrix".into())
        })?;
        let dmax = (0..nx).map(|i| l[i][i] * l[i][i]).fold(0.0f64, f64::max);
        let dmin = (0..nx)
            .map(|i| l[i][i] * l[i][i])
            .fold(f64::INFINITY, f64::min);
        let mut well = dmin > 1e-9 * dmax;
        // Exact square solve without adjustments (P10b path).
        let mut y: Option<Vec<f64>> = None;
        if na == 0 {
            let mut a: Vec<Vec<f64>> = (0..n)
                .map(|i| {
                    let mut r: Vec<f64> = (0..n).map(|j| cols[j][i]).collect();
                    r.push(b[i]);
                    r
                })
                .collect();
            if well_conditioned(&a) {
                if let Some(v) = gauss(std::mem::take(&mut a)) {
                    y = Some(v);
                }
            } else {
                well = false;
            }
        }
        let d = forward_sub(&l, &atb);
        let y = match y {
            Some(v) if feasible(&v) => v,
            _ => {
                let y0 = back_sub(&l, &d);
                if feasible(&y0) {
                    y0
                } else {
                    // LSI → LDP: z = Rᵀ… with R = Lᵀ: y = R⁻¹(z + d).
                    let g: Vec<(Vec<f64>, f64)> = cons
                        .iter()
                        .map(|(g, h, _, _)| {
                            let w = forward_sub(&l, g); // R⁻ᵀ g
                            let hd = h - w.iter().zip(&d).map(|(a, b)| a * b).sum::<f64>();
                            (w, hd)
                        })
                        .collect();
                    let (z, _) = crate::frame3d::cable::least_distance(nx, &g).map_err(|_| {
                        FemError::InvalidInput(
                            "closure solve: the installation-force limits and bounds cannot be met together (infeasible)"
                                .into(),
                        )
                    })?;
                    let zd: Vec<f64> = z.iter().zip(&d).map(|(a, b)| a + b).collect();
                    back_sub(&l, &zd)
                }
            }
        };
        let mut active_upper = Vec::new();
        let mut active_lower = Vec::new();
        // Activity tolerance relative to the solution size (a zero bound
        // has no scale of its own; rows / columns are normalised, so an
        // absolute floor of 1e-9 is a relative 1e-9 of the weighted target).
        let ys = y.iter().fold(0.0f64, |a, v| a.max(v.abs()));
        for (g, h, idx, up) in &cons {
            let v: f64 = g.iter().zip(&y).map(|(a, b)| a * b).sum();
            let gs = g.iter().fold(0.0f64, |a, v| a.max(v.abs()));
            if (v - h).abs() <= 1e-7 * h.abs().max(gs * ys).max(1e-2) {
                if *up {
                    active_upper.push(*idx);
                } else {
                    active_lower.push(*idx);
                }
            }
        }
        let x: Vec<f64> = (0..nx).map(|j| y[j] / norm[j] * unit[j]).collect();
        Ok(ClosureSolution {
            tensions: slots
                .iter()
                .zip(&x)
                .map(|(&(si, m), &v)| (si, m, v))
                .collect(),
            factors: x[n..].to_vec(),
            well_conditioned: well,
            active_upper,
            active_lower,
        })
    }
}

/// Cholesky `A = L·Lᵀ` (lower triangular), `None` if not positive definite.
fn cholesky(a: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    let n = a.len();
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let s: f64 = a[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            if i == j {
                if s <= 0.0 {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    Some(l)
}

/// Solve `L·x = b`.
fn forward_sub(l: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let n = b.len();
    let mut x = vec![0.0; n];
    for i in 0..n {
        x[i] = (b[i] - (0..i).map(|k| l[i][k] * x[k]).sum::<f64>()) / l[i][i];
    }
    x
}

/// Solve `Lᵀ·x = b`.
fn back_sub(l: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let n = b.len();
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        x[i] = (b[i] - (i + 1..n).map(|k| l[k][i] * x[k]).sum::<f64>()) / l[i][i];
    }
    x
}
