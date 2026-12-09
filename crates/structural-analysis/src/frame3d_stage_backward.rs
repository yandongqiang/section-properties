//! Backward (dismantling) construction-stage analysis — Civil NX P10b.
//!
//! Starting from a **target final state** (typically the completed-bridge
//! analysis with the cable forces from the Unknown Load Factor), the stages
//! are undone in reverse order.  Each stage `s` (forward order:
//! instantaneous step → tension sub-step → loads on the tensioned members,
//! see [`ConstructionStage::tension_members`]) is reversed exactly:
//!
//! 1. the stage's loads on its tensioned members are removed (structure as
//!    at the end of `s`);
//! 2. the tensioned members are released: their current end forces act on
//!    the remaining structure and the axial force just before the release is
//!    the **installation tension** (Civil NX *initial force control*);
//! 3. the stage's other loads and tendon loads are removed;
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
    /// tension +; force just after stressing, before its own self weight).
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
            let (on_tensioned, rest): (Vec<_>, Vec<_>) = loads
                .member
                .into_iter()
                .partition(|l| tensioned.contains(&l.member_idx()));
            // 1. loads on the tensioned members.
            if !on_tensioned.is_empty() {
                let src = one(LoadPacket {
                    nodal: Vec::new(),
                    member: on_tensioned,
                });
                let inc = self.solve_step(&st, &bnd, &mods, &src, &mut template)?;
                self.record(&mut st, &taus, &inc, &src, &mut total, &mut by_src);
            }
            // 2. release the tensioned members.
            let mut installation = Vec::new();
            if !tensioned.is_empty() {
                let mut rel = LoadPacket::default();
                for &m in &tensioned {
                    let f = total.f[m];
                    installation.push((m, 0.5 * (f[6] - f[0])));
                    self.release(m, &f, &mut rel)?;
                    st[m].active = false;
                    total.f[m] = [0.0; 12];
                }
                let src = one(rel);
                let inc = self.solve_step(&st, &bnd, &mods, &src, &mut template)?;
                self.record(&mut st, &taus, &inc, &src, &mut total, &mut by_src);
            }
            // 3. the stage's other loads.
            if !rest.is_empty() || !loads.nodal.is_empty() {
                let src = one(LoadPacket {
                    nodal: loads.nodal,
                    member: rest,
                });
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
        let t = gauss(a).ok_or_else(|| {
            FemError::InvalidModel("cable force closure: singular cable influence matrix".into())
        })?;
        Ok(slots
            .iter()
            .zip(t)
            .map(|(&(si, m), v)| (si, m, v))
            .collect())
    }
}

/// Gaussian elimination with partial pivoting on an augmented `n × (n+1)`
/// matrix.
fn gauss(mut a: Vec<Vec<f64>>) -> Option<Vec<f64>> {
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
