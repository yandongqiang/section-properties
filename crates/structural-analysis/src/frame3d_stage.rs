//! Construction-stage analysis (Civil NX P8): staged erection with
//! time-dependent concrete (creep, shrinkage, modulus development) and
//! prestress tendons applied as equivalent loads.
//!
//! # Method
//!
//! The structure is analysed **incrementally**.  Every stage starts with an
//! *instantaneous* step (activation / removal of members, boundaries, load
//! groups and tendons), followed by creep steps through the stage duration
//! (log-uniform spacing plus user steps).  Each step solves the currently
//! active structure for the load increment only and adds the result to the
//! running totals, so a member activated later is installed stress-free at
//! its undeformed position (its nodes start accumulating displacement when
//! they first become active; Civil NX's "tangential" initial displacement
//! of new nodes is not modelled).
//!
//! Creep uses the **step-by-step method** (Bažant 1972, midpoint rule) on
//! the full stress history: with the compliance
//! `J(t, τ) = 1/E(τ) + φ(t, τ)/E₂₈` (the JTG 3362 / CEB-FIP 1990 convention:
//! φ refers to the 28-day modulus), a step `t_{n−1} → t_n` applies the creep
//! strain of all earlier increments,
//! `Δε* = Σ_k Δσ_k/E₂₈ · [φ(t_n, τ_k) − φ(t_{n−1}, τ_k)]`, as an imposed
//! strain on a structure with the *step* modulus `E″ = 1/J(t_n, τ_n)`,
//! `τ_n = √(t_{n−1} t_n)` (ages).  Instantaneous steps use `E(t)`.
//! Generalised stresses per member are the mean axial force and the mean
//! bending moments over the member (exact for prismatic members, from the
//! end forces plus the mean simply-supported moment of the step's member
//! loads); creep of torsion is ignored.  Shrinkage increments of each step
//! act as uniform imposed strains.  Imposed strains go through
//! [`FrameMemberLoad::Thermal`].
//!
//! Results are kept per step as totals and, at stage ends, split by source
//! (loads, tendons, creep, shrinkage, erection = released reactions /
//! removed members) so the final stage can enter load combinations as
//! Civil NX-style "CS" cases.

use std::sync::Arc;

use super::*;

/// Time-dependent concrete behaviour seen by the staged solver.  Ages are in
/// days from casting.
pub trait TimeDependentLaw: std::fmt::Debug + Send + Sync {
    /// Creep coefficient `φ(t, t0)` (`t ≥ t0`), referred to the 28-day
    /// modulus.
    fn creep(&self, t: f64, t0: f64) -> f64;
    /// Shrinkage strain magnitude at age `t` (positive = shortening).
    fn shrinkage(&self, t: f64) -> f64;
    /// Modulus ratio `E(t)/E₂₈`.
    fn modulus_ratio(&self, t: f64) -> f64;
}

/// A boundary condition owned by a boundary group.
#[derive(Debug, Clone, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum StageBoundary {
    /// Restrained DOFs `[ux, uy, uz, rx, ry, rz]` of a node (value 0).
    Fix { node: usize, dofs: [bool; 6] },
    /// Node spring (no force release on removal).
    Spring(NodeSpring3D),
    /// Elastic / rigid link (no force release on removal).
    Link(Link3D),
}

/// Loads of a load group: nodal loads (node frames) and member loads.
#[derive(Debug, Clone, Default)]
pub struct LoadPacket {
    /// `(node, [Fx, Fy, Fz, Mx, My, Mz])`.
    pub nodal: Vec<(usize, [f64; 6])>,
    /// Member loads (member indices of the base model).
    pub member: Vec<FrameMemberLoad>,
}

impl LoadPacket {
    fn is_empty(&self) -> bool {
        self.nodal.is_empty() && self.member.is_empty()
    }

    fn scaled(&self, s: f64) -> LoadPacket {
        let member = self
            .member
            .iter()
            .map(|l| scale_member_load(l, s))
            .collect();
        let nodal = self
            .nodal
            .iter()
            .map(|(n, f)| (*n, f.map(|v| v * s)))
            .collect();
        LoadPacket { nodal, member }
    }
}

fn scale_member_load(l: &FrameMemberLoad, s: f64) -> FrameMemberLoad {
    use FrameMemberLoad as L;
    match *l {
        L::UniformAxial { member_idx, q_x } => L::UniformAxial {
            member_idx,
            q_x: q_x * s,
        },
        L::UniformY { member_idx, q_y } => L::UniformY {
            member_idx,
            q_y: q_y * s,
        },
        L::UniformZ { member_idx, q_z } => L::UniformZ {
            member_idx,
            q_z: q_z * s,
        },
        L::LinearY {
            member_idx,
            q_i,
            q_j,
        } => L::LinearY {
            member_idx,
            q_i: q_i * s,
            q_j: q_j * s,
        },
        L::LinearZ {
            member_idx,
            q_i,
            q_j,
        } => L::LinearZ {
            member_idx,
            q_i: q_i * s,
            q_j: q_j * s,
        },
        L::PointLoad {
            member_idx,
            xi,
            f_x,
            f_y,
            f_z,
        } => L::PointLoad {
            member_idx,
            xi,
            f_x: f_x * s,
            f_y: f_y * s,
            f_z: f_z * s,
        },
        L::Trapezoid {
            member_idx,
            dir,
            xi1,
            xi2,
            q1,
            q2,
        } => L::Trapezoid {
            member_idx,
            dir,
            xi1,
            xi2,
            q1: q1 * s,
            q2: q2 * s,
        },
        L::Thermal {
            member_idx,
            strain,
            curv_z,
            curv_y,
        } => L::Thermal {
            member_idx,
            strain: strain * s,
            curv_z: curv_z * s,
            curv_y: curv_y * s,
        },
    }
}

fn remap_member_load(l: &FrameMemberLoad, to: usize) -> FrameMemberLoad {
    let mut c = *l;
    match &mut c {
        FrameMemberLoad::UniformAxial { member_idx, .. }
        | FrameMemberLoad::UniformY { member_idx, .. }
        | FrameMemberLoad::UniformZ { member_idx, .. }
        | FrameMemberLoad::LinearY { member_idx, .. }
        | FrameMemberLoad::LinearZ { member_idx, .. }
        | FrameMemberLoad::PointLoad { member_idx, .. }
        | FrameMemberLoad::Trapezoid { member_idx, .. }
        | FrameMemberLoad::Thermal { member_idx, .. } => *member_idx = to,
    }
    c
}

/// A tendon as seen by the staged solver: its equivalent loads at the
/// force after the immediate losses, and the remaining force fraction over
/// time (relaxation and creep/shrinkage losses).
#[derive(Debug, Clone, Default)]
pub struct StageTendon {
    /// Equivalent loads at the transfer force.
    pub loads: LoadPacket,
    /// Remaining fraction of the transfer force vs days after stressing,
    /// piecewise linear (`(0, 1)` implied; constant after the last point).
    pub remaining: Vec<(f64, f64)>,
    /// F4 station-varying time-dependent losses: per-span equivalent
    /// load packets (their sum should equal `loads`) each with its
    /// own remaining-fraction curve in `span_remaining`.  Empty =
    /// uniform `remaining` over the whole tendon (pre-F4 behaviour).
    pub span_loads: Vec<LoadPacket>,
    pub span_remaining: Vec<Vec<(f64, f64)>>,
}

impl StageTendon {
    /// Remaining fraction of span `i` (falls back to the uniform
    /// curve when no per-span curve exists).
    pub fn fraction_span(&self, i: usize, days: f64) -> f64 {
        match self.span_remaining.get(i) {
            Some(curve) if !curve.is_empty() => fraction_of(curve, days),
            _ => self.fraction(days),
        }
    }
    /// Remaining force fraction `days` after stressing.
    pub fn fraction(&self, days: f64) -> f64 {
        fraction_of(&self.remaining, days)
    }
}

fn fraction_of(remaining: &[(f64, f64)], days: f64) -> f64 {
    let mut prev = (0.0, 1.0);
    for &(t, f) in remaining {
        if days <= t {
            if t - prev.0 <= 0.0 {
                return f;
            }
            return prev.1 + (f - prev.1) * (days - prev.0) / (t - prev.0);
        }
        prev = (t, f);
    }
    prev.1
}

/// One construction stage.
#[derive(Debug, Clone, Default)]
pub struct ConstructionStage {
    /// Name.
    pub name: String,
    /// Duration (days).
    pub duration: f64,
    /// Members activated `(member, age at activation in days)`.
    pub activate_members: Vec<(usize, f64)>,
    /// Members removed (their end forces are released onto the nodes).
    pub deactivate_members: Vec<usize>,
    /// Boundaries activated (indices into [`StagedModel::boundaries`]).
    pub activate_boundaries: Vec<usize>,
    /// Boundaries removed (restraint reactions are released).
    pub deactivate_boundaries: Vec<usize>,
    /// Load packets applied at the stage start.
    pub activate_loads: Vec<usize>,
    /// Load packets removed at the stage start.
    pub deactivate_loads: Vec<usize>,
    /// Tendons stressed at the stage start.
    pub activate_tendons: Vec<usize>,
    /// Additional step times (days from the stage start).
    pub extra_steps: Vec<f64>,
    /// P10b: cables / trusses installed **with a given tension** `(member,
    /// N)` (N, tension +; Civil NX *initial force control*).  The member is
    /// attached stress-free in the stage's instantaneous step and jacked:
    /// its lack of fit is solved (linear, one extra solve per member) so
    /// that its mean axial force at the end of the step — with the stage's
    /// other loads and its own self weight acting — is exactly `N`.  This
    /// is the exact inverse of [`StagedModel::analyze_backward`], whose
    /// installation forces reproduce the target when fed back here.
    pub tension_members: Vec<(usize, f64)>,
    /// P10b: cables / trusses installed by their **unstressed length**
    /// `(member, L0)` (m).  Activated in the instantaneous step with the
    /// lack-of-fit strain `ε₀ = (L0 − Lc)/L`, `Lc = L + e·(uⱼ − uᵢ)` the
    /// current (linearised) chord at activation.  In linear analysis the
    /// final state only depends on `L0`, not on the erection sequence.
    pub unstressed_members: Vec<(usize, f64)>,
}

/// Staged-analysis control (Civil NX *Construction Stage Analysis Control*).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StageControl {
    /// Include creep.
    pub creep: bool,
    /// Include shrinkage.
    pub shrinkage: bool,
    /// Automatic time steps per stage with a non-zero duration (log-uniform
    /// from `min(1 day, D/n)` to the stage duration `D`).
    pub auto_steps: usize,
}

impl Default for StageControl {
    fn default() -> Self {
        Self {
            creep: true,
            shrinkage: true,
            auto_steps: 10,
        }
    }
}

/// Input of a staged analysis.
#[derive(Debug, Clone, Default)]
pub struct StagedModel {
    /// Nodes and **all** members with 28-day sections.  Its supports,
    /// loads, springs and links are ignored (use boundaries / packets).
    pub base: FrameModel3D,
    /// Time-dependent laws.
    pub laws: Vec<Arc<dyn TimeDependentLaw>>,
    /// Law of each member (`None` = not time dependent).
    pub member_law: Vec<Option<usize>>,
    /// Boundary conditions referenced by the stages.
    pub boundaries: Vec<StageBoundary>,
    /// Load packets (load groups).
    pub packets: Vec<LoadPacket>,
    /// Tendons.
    pub tendons: Vec<StageTendon>,
    /// Stages in order.
    pub stages: Vec<ConstructionStage>,
    /// Control data.
    pub control: StageControl,
    /// Members that are cable / truss elements for the singularity
    /// auto-constraint (P10): at every step, an active node whose active
    /// members are all flagged here and that has no active support gets
    /// its rotations restrained, plus the global translations along which
    /// none of its active cables has a component (Civil NX auto-constraint
    /// of truss / cable nodes).  Empty = no auto-constraint.
    pub cable_members: Vec<bool>,
}

/// Result sources.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StageSource {
    /// Load groups (dead loads, erection loads).
    Load = 0,
    /// Tendon equivalent loads (primary + secondary).
    Tendon = 1,
    /// Creep (secondary effects).
    Creep = 2,
    /// Shrinkage (secondary effects).
    Shrinkage = 3,
    /// Released reactions and removed members.
    Erection = 4,
}

impl StageSource {
    /// All sources in index order.
    pub const ALL: [StageSource; 5] = [
        StageSource::Load,
        StageSource::Tendon,
        StageSource::Creep,
        StageSource::Shrinkage,
        StageSource::Erection,
    ];

    /// Civil NX-style label.
    pub fn label(self) -> &'static str {
        match self {
            StageSource::Load => "Dead Load",
            StageSource::Tendon => "Tendon",
            StageSource::Creep => "Creep Secondary",
            StageSource::Shrinkage => "Shrinkage Secondary",
            StageSource::Erection => "Erection Load",
        }
    }
}

/// Accumulated response (node frames, member local forces).
#[derive(Debug, Clone, PartialEq)]
pub struct StageResponse {
    /// Displacements, 6 per node.
    pub u: Vec<f64>,
    /// Reactions, 6 per node.
    pub r: Vec<f64>,
    /// Member end forces (local), per base member.
    pub f: Vec<[f64; 12]>,
}

impl StageResponse {
    fn zero(n_dof: usize, n_mem: usize) -> Self {
        Self {
            u: vec![0.0; n_dof],
            r: vec![0.0; n_dof],
            f: vec![[0.0; 12]; n_mem],
        }
    }

    fn add(&mut self, o: &StageResponse) {
        for (a, b) in self.u.iter_mut().zip(&o.u) {
            *a += b;
        }
        for (a, b) in self.r.iter_mut().zip(&o.r) {
            *a += b;
        }
        for (a, b) in self.f.iter_mut().zip(&o.f) {
            for k in 0..12 {
                a[k] += b[k];
            }
        }
    }
}

/// One analysed step.
#[derive(Debug, Clone)]
pub struct StageStep {
    /// Stage index.
    pub stage: usize,
    /// Step index within the stage (0 = instantaneous).
    pub step: usize,
    /// Global time (days).
    pub time: f64,
    /// Cumulative total.
    pub total: StageResponse,
}

/// Cumulative results at the end of a stage, split by source.
#[derive(Debug, Clone)]
pub struct StageEnd {
    /// Stage index.
    pub stage: usize,
    /// Global time (days) at the stage end.
    pub time: f64,
    /// Cumulative response per [`StageSource`].
    pub by_source: Vec<StageResponse>,
    /// Members active at the stage end.
    pub active_members: Vec<bool>,
}

/// Result of [`StagedModel::analyze`].
#[derive(Debug, Clone)]
pub struct StagedResult {
    /// Every step, in time order.
    pub steps: Vec<StageStep>,
    /// Stage-end summaries.
    pub stage_ends: Vec<StageEnd>,
    /// Geometry template (coordinates, connectivity, axes).
    pub template: FrameAnalysisResult3D,
}

impl StagedResult {
    /// A full [`FrameAnalysisResult3D`] of a response.
    pub fn to_result(&self, r: &StageResponse) -> FrameAnalysisResult3D {
        let mut out = self.template.clone();
        out.displacements = r.u.clone();
        out.reactions = r.r.clone();
        out.member_end_forces = r.f.clone();
        out.shell_results.clear();
        out.solid_results.clear();
        // Stage totals accumulate several load patterns / time effects;
        // no single applied resultant is tracked (PP4b, partial).
        out.applied_resultant = None;
        out
    }

    /// Cumulative total at the end of `stage`.
    pub fn stage_total(&self, stage: usize) -> Option<&StageResponse> {
        self.steps
            .iter()
            .rev()
            .find(|s| s.stage == stage)
            .map(|s| &s.total)
    }
}

/// History entry of one member: stress increment at age `tau`.
#[derive(Debug, Clone, Copy)]
struct Hist {
    tau: f64,
    /// Mean `[N, m_y, m_z]` increment (see module doc).
    d: [f64; 3],
}

#[derive(Clone)]
struct MemberState {
    active: bool,
    cast: f64,
    hist: Vec<Hist>,
}

impl StagedModel {
    /// Validate indices and data.
    pub fn validate(&self) -> Result<(), FemError> {
        let nm = self.base.n_members();
        let bad = |s: String| Err(FemError::InvalidInput(s));
        if self.member_law.len() != nm {
            return bad(format!(
                "member_law has {} entries, model has {nm} members",
                self.member_law.len()
            ));
        }
        if let Some(l) = self
            .member_law
            .iter()
            .flatten()
            .find(|&&l| l >= self.laws.len())
        {
            return bad(format!("time-dependent law {l} does not exist"));
        }
        if self.stages.is_empty() {
            return bad("no construction stage defined".into());
        }
        for (si, s) in self.stages.iter().enumerate() {
            let n = &s.name;
            if !(s.duration.is_finite() && s.duration >= 0.0) {
                return bad(format!("stage {n}: duration must be ≥ 0"));
            }
            for &(m, age) in &s.activate_members {
                if m >= nm {
                    return bad(format!("stage {n}: member {m} out of range"));
                }
                if !(age.is_finite() && age > 0.0) {
                    return bad(format!(
                        "stage {n}: age at activation must be > 0 (member {m})"
                    ));
                }
            }
            if s.deactivate_members.iter().any(|&m| m >= nm)
                || s.activate_boundaries
                    .iter()
                    .chain(&s.deactivate_boundaries)
                    .any(|&b| b >= self.boundaries.len())
                || s.activate_loads
                    .iter()
                    .chain(&s.deactivate_loads)
                    .any(|&p| p >= self.packets.len())
                || s.activate_tendons.iter().any(|&t| t >= self.tendons.len())
            {
                return bad(format!("stage {n} (#{si}): reference out of range"));
            }
            for &(m, v) in s.tension_members.iter().chain(&s.unstressed_members) {
                if m >= nm {
                    return bad(format!("stage {n}: member {m} out of range"));
                }
                if !v.is_finite() {
                    return bad(format!(
                        "stage {n}: cable value of member {m} must be finite"
                    ));
                }
            }
            if let Some(&(m, _)) = s.unstressed_members.iter().find(|(_, l0)| *l0 <= 0.0) {
                return bad(format!(
                    "stage {n}: unstressed length of member {m} must be > 0"
                ));
            }
            if s.extra_steps
                .iter()
                .any(|&t| !(t.is_finite() && t > 0.0 && t <= s.duration))
            {
                return bad(format!(
                    "stage {n}: additional steps must lie in (0, duration]"
                ));
            }
        }
        Ok(())
    }

    /// Step times (days from the stage start) of a stage, excluding the
    /// instantaneous step at 0.
    pub fn step_times(&self, stage: usize) -> Vec<f64> {
        let s = &self.stages[stage];
        if s.duration <= 0.0 {
            return Vec::new();
        }
        let n = self.control.auto_steps.max(1);
        let d = s.duration;
        // Log-uniform from min(1 day, D/n) to D (uniform for short stages).
        let t1 = (d / n as f64).min(1.0);
        let auto: Vec<f64> = if n == 1 {
            vec![d]
        } else if d <= 1.0 {
            (1..=n).map(|i| d * i as f64 / n as f64).collect()
        } else {
            (0..n)
                .map(|i| t1 * (d / t1).powf(i as f64 / (n - 1) as f64))
                .collect()
        };
        let mut v: Vec<f64> = auto
            .into_iter()
            .chain(s.extra_steps.iter().copied())
            .collect();
        v.sort_by(f64::total_cmp);
        v.dedup_by(|a, b| (*a - *b).abs() <= 1e-9 * s.duration.max(1.0));
        v
    }

    fn ratio(&self, m: usize, age: f64) -> f64 {
        match self.member_law[m] {
            Some(l) => self.laws[l].modulus_ratio(age.max(1e-6)),
            None => 1.0,
        }
    }

    /// Run the staged analysis.
    ///
    /// # Errors
    ///
    /// Invalid input, or a singular stage structure (e.g. an unsupported
    /// active part).
    pub fn analyze(&self) -> Result<StagedResult, FemError> {
        self.validate()?;
        let nm = self.base.n_members();
        let nn = self.base.n_nodes();
        let n_dof = nn * 6;
        let mut st: Vec<MemberState> = (0..nm)
            .map(|_| MemberState {
                active: false,
                cast: 0.0,
                hist: Vec::new(),
            })
            .collect();
        let mut bnd_active = vec![false; self.boundaries.len()];
        let mut pk_active = vec![false; self.packets.len()];
        // Tendons: stressing time and fraction already applied.
        let mut tendon_state: Vec<Option<(f64, Vec<f64>)>> = vec![None; self.tendons.len()];
        let mut total = StageResponse::zero(n_dof, nm);
        let mut by_src: Vec<StageResponse> =
            (0..5).map(|_| StageResponse::zero(n_dof, nm)).collect();
        let mut steps = Vec::new();
        let mut ends = Vec::new();
        let mut template: Option<FrameAnalysisResult3D> = None;
        let mut time = 0.0;
        for (si, s) in self.stages.iter().enumerate() {
            crate::progress::report(
                si as f32 / self.stages.len().max(1) as f32,
                "construction stage",
            )?;
            // ---- instantaneous step --------------------------------------
            let mut src: [LoadPacket; 5] = Default::default();
            for &m in &s.deactivate_members {
                if st[m].active {
                    // Release the member's end forces onto its nodes.
                    let fg = self.member_global(m, &total.f[m])?;
                    let el = &self.base.members[m];
                    let mut a = [0.0; 6];
                    let mut b = [0.0; 6];
                    a.copy_from_slice(&fg[..6]);
                    b.copy_from_slice(&fg[6..]);
                    src[4]
                        .nodal
                        .push((el.node_i, self.to_node_frame(el.node_i, a)));
                    src[4]
                        .nodal
                        .push((el.node_j, self.to_node_frame(el.node_j, b)));
                    st[m].active = false;
                    st[m].hist.clear();
                    total.f[m] = [0.0; 12];
                    for r in &mut by_src {
                        r.f[m] = [0.0; 12];
                    }
                }
            }
            for &(m, age) in &s.activate_members {
                if !st[m].active {
                    st[m] = MemberState {
                        active: true,
                        cast: time - age,
                        hist: Vec::new(),
                    };
                }
            }
            // P10b: tensioned members are attached stress-free in the
            // instantaneous step; their lack of fit is solved below so that
            // they carry exactly N at the end of the step.
            let tensioned: Vec<(usize, f64)> = s
                .tension_members
                .iter()
                .copied()
                .filter(|&(m, _)| !st[m].active)
                .collect();
            for &(m, _) in &tensioned {
                st[m] = MemberState {
                    active: true,
                    cast: time - 28.0,
                    hist: Vec::new(),
                };
            }
            // P10b: unstressed-length members (lack of fit from the current
            // chord).
            for &(m, l0) in &s.unstressed_members {
                if st[m].active {
                    continue;
                }
                st[m] = MemberState {
                    active: true,
                    cast: time - 28.0,
                    hist: Vec::new(),
                };
                let (l, e) = self.chord(m)?;
                let el = &self.base.members[m];
                let du: f64 = (0..3)
                    .map(|k| e[k] * (total.u[el.node_j * 6 + k] - total.u[el.node_i * 6 + k]))
                    .sum();
                let lc = l + du;
                src[1].member.push(FrameMemberLoad::Thermal {
                    member_idx: m,
                    strain: (l0 - lc) / l,
                    curv_z: 0.0,
                    curv_y: 0.0,
                });
            }
            for &b in &s.deactivate_boundaries {
                if bnd_active[b] {
                    bnd_active[b] = false;
                    if let StageBoundary::Fix { node, dofs } = self.boundaries[b] {
                        let mut f = [0.0; 6];
                        for d in 0..6 {
                            if dofs[d] && !self.restrained_by_other(&bnd_active, node, d) {
                                f[d] = -total.r[node * 6 + d];
                                total.r[node * 6 + d] = 0.0;
                                for r in &mut by_src {
                                    r.r[node * 6 + d] = 0.0;
                                }
                            }
                        }
                        if f.iter().any(|v| *v != 0.0) {
                            src[4].nodal.push((node, f));
                        }
                    }
                }
            }
            for &b in &s.activate_boundaries {
                bnd_active[b] = true;
            }
            for &p in &s.deactivate_loads {
                if pk_active[p] {
                    pk_active[p] = false;
                    append(&mut src[0], &self.packets[p].scaled(-1.0));
                }
            }
            for &p in &s.activate_loads {
                if !pk_active[p] {
                    pk_active[p] = true;
                    append(&mut src[0], &self.packets[p]);
                }
            }
            for &t in &s.activate_tendons {
                if tendon_state[t].is_none() {
                    let n_span = self.tendons[t].span_loads.len().max(1);
                    tendon_state[t] = Some((time, vec![1.0; n_span]));
                    if self.tendons[t].span_loads.is_empty() {
                        append(&mut src[1], &self.tendons[t].loads);
                    } else {
                        for span in &self.tendons[t].span_loads {
                            append(&mut src[1], span);
                        }
                    }
                }
            }
            let mods: Vec<f64> = (0..nm)
                .map(|m| {
                    if st[m].active {
                        self.ratio(m, time - st[m].cast)
                    } else {
                        1.0
                    }
                })
                .collect();
            let taus: Vec<f64> = (0..nm).map(|m| time - st[m].cast).collect();
            if !tensioned.is_empty() {
                let ms: Vec<usize> = tensioned.iter().map(|x| x.0).collect();
                let target: Vec<f64> = tensioned.iter().map(|x| x.1).collect();
                let eps = self.lack_of_fit_for(
                    &st,
                    &bnd_active,
                    &mods,
                    &taus,
                    &src,
                    &total,
                    &by_src,
                    &ms,
                    &target,
                    &mut template,
                )?;
                for (k, &m) in ms.iter().enumerate() {
                    src[1].member.push(FrameMemberLoad::Thermal {
                        member_idx: m,
                        strain: eps[k],
                        curv_z: 0.0,
                        curv_y: 0.0,
                    });
                }
            }
            let inc = self.solve_step(&st, &bnd_active, &mods, &src, &mut template)?;
            self.record(&mut st, &taus, &inc, &src, &mut total, &mut by_src);
            steps.push(StageStep {
                stage: si,
                step: 0,
                time,
                total: total.clone(),
            });
            // ---- time steps ------------------------------------------------
            let t0 = time;
            let mut prev = time;
            for (k, dt) in self.step_times(si).into_iter().enumerate() {
                crate::progress::check()?;
                let tn = t0 + dt;
                let mut src: [LoadPacket; 5] = Default::default();
                let mut mods = vec![1.0; nm];
                let mut taus = vec![0.0; nm];
                for m in 0..nm {
                    if !st[m].active {
                        continue;
                    }
                    let (a0, a1) = (prev - st[m].cast, tn - st[m].cast);
                    let tau = (a0 * a1).sqrt();
                    taus[m] = tau;
                    let Some(l) = self.member_law[m] else {
                        continue;
                    };
                    let law = &self.laws[l];
                    let jr = 1.0 / law.modulus_ratio(tau) + law.creep(a1, tau);
                    mods[m] = 1.0 / jr;
                    let sec = &self.base.members[m].section;
                    let (ea, eiy, eiz) = (sec.E * sec.area, sec.E * sec.iy, sec.E * sec.iz);
                    if self.control.creep && !st[m].hist.is_empty() {
                        let mut e = [0.0; 3];
                        for h in &st[m].hist {
                            let dphi = law.creep(a1, h.tau) - law.creep(a0.max(h.tau), h.tau);
                            for c in 0..3 {
                                e[c] += h.d[c] * dphi;
                            }
                        }
                        let strain = e[0] / ea;
                        // Mechanical curvature conjugates (module doc):
                        // m_z ↔ +curv_z, m_y ↔ −curv_y.
                        let curv_y = -e[1] / eiy;
                        let curv_z = e[2] / eiz;
                        if strain != 0.0 || curv_y != 0.0 || curv_z != 0.0 {
                            src[2].member.push(FrameMemberLoad::Thermal {
                                member_idx: m,
                                strain,
                                curv_z,
                                curv_y,
                            });
                        }
                    }
                    if self.control.shrinkage {
                        let d = law.shrinkage(a1) - law.shrinkage(a0);
                        if d != 0.0 {
                            src[3].member.push(FrameMemberLoad::Thermal {
                                member_idx: m,
                                strain: -d,
                                curv_z: 0.0,
                                curv_y: 0.0,
                            });
                        }
                    }
                }
                for (ti, tsd) in tendon_state.iter_mut().enumerate() {
                    if let Some((ts, applied)) = tsd {
                        if self.tendons[ti].span_loads.is_empty() {
                            let f = self.tendons[ti].fraction(tn - *ts);
                            let d = f - applied[0];
                            if d != 0.0 {
                                append(&mut src[1], &self.tendons[ti].loads.scaled(d));
                                applied[0] = f;
                            }
                        } else {
                            for (si, span) in self.tendons[ti].span_loads.iter().enumerate() {
                                let f = self.tendons[ti].fraction_span(si, tn - *ts);
                                let d = f - applied[si];
                                if d != 0.0 {
                                    append(&mut src[1], &span.scaled(d));
                                    applied[si] = f;
                                }
                            }
                        }
                    }
                }
                let inc = self.solve_step(&st, &bnd_active, &mods, &src, &mut template)?;
                self.record(&mut st, &taus, &inc, &src, &mut total, &mut by_src);
                steps.push(StageStep {
                    stage: si,
                    step: k + 1,
                    time: tn,
                    total: total.clone(),
                });
                prev = tn;
            }
            time = t0 + s.duration;
            ends.push(StageEnd {
                stage: si,
                time,
                by_source: by_src.clone(),
                active_members: st.iter().map(|m| m.active).collect(),
            });
        }
        let template = match template {
            Some(t) => t,
            None => return Err(FemError::InvalidModel("no stage could be analysed".into())),
        };
        Ok(StagedResult {
            steps,
            stage_ends: ends,
            template,
        })
    }

    /// Undeformed length and unit chord vector `i → j` of a member.
    fn chord(&self, m: usize) -> Result<(f64, [f64; 3]), FemError> {
        let el = &self.base.members[m];
        let (pi, pj) = (&self.base.nodes[el.node_i], &self.base.nodes[el.node_j]);
        let d = [pj.x - pi.x, pj.y - pi.y, pj.z - pi.z];
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if l <= 0.0 {
            return Err(FemError::InvalidModel(format!(
                "member {m} has zero length"
            )));
        }
        Ok((l, [d[0] / l, d[1] / l, d[2] / l]))
    }

    fn restrained_by_other(&self, active: &[bool], node: usize, d: usize) -> bool {
        self.boundaries.iter().zip(active).any(|(b, &a)| {
            a && matches!(b, StageBoundary::Fix { node: n, dofs } if *n == node && dofs[d])
        })
    }

    fn member_global(&self, m: usize, f: &[f64; 12]) -> Result<[f64; 12], FemError> {
        let el = &self.base.members[m];
        let pi = self.base.nodes[el.node_i].coords();
        let pj = self.base.nodes[el.node_j].coords();
        let (x, y, z) = el.local_axes(pi, pj)?;
        let mut g = [0.0; 12];
        for blk in 0..4 {
            let o = blk * 3;
            for i in 0..3 {
                g[o + i] = f[o] * x[i] + f[o + 1] * y[i] + f[o + 2] * z[i];
            }
        }
        Ok(g)
    }

    fn to_node_frame(&self, node: usize, v: [f64; 6]) -> [f64; 6] {
        match self.base.node_axes(node) {
            None => v,
            Some(r) => {
                let mut o = [0.0; 6];
                for blk in 0..2 {
                    for a in 0..3 {
                        o[blk * 3 + a] = (0..3).map(|c| r[a][c] * v[blk * 3 + c]).sum();
                    }
                }
                o
            }
        }
    }

    /// Auto-constrained `(node, dof)` pairs for the active `members` (see
    /// [`StagedModel::cable_members`]); DOFs already in `fixed` are skipped.
    fn cable_auto_constraints(
        &self,
        active: &[usize],
        node_on: &[bool],
        fixed: &[(usize, usize, f64)],
    ) -> Vec<(usize, usize)> {
        if !self.cable_members.iter().any(|&c| c) {
            return Vec::new();
        }
        let nn = node_on.len();
        // Per node: any non-cable active member, and the axes used by cables.
        let mut non_cable = vec![false; nn];
        let mut used = vec![[false; 3]; nn];
        for &i in active {
            let el = &self.base.members[i];
            let is_cable = self.cable_members.get(i).copied().unwrap_or(false);
            let (pi, pj) = (&self.base.nodes[el.node_i], &self.base.nodes[el.node_j]);
            let d = [pj.x - pi.x, pj.y - pi.y, pj.z - pi.z];
            let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-300);
            for n in [el.node_i, el.node_j] {
                if !is_cable {
                    non_cable[n] = true;
                    continue;
                }
                for (ax, dv) in d.iter().enumerate() {
                    if (dv / l).abs() > 1e-9 {
                        used[n][ax] = true;
                    }
                }
            }
        }
        let supported = |n: usize| fixed.iter().any(|&(f, _, _)| f == n);
        let mut out = Vec::new();
        for n in 0..nn {
            if !node_on[n] || non_cable[n] || supported(n) {
                continue;
            }
            for d in 3..6 {
                out.push((n, d));
            }
            for (ax, &u) in used[n].iter().enumerate() {
                if !u {
                    out.push((n, ax));
                }
            }
        }
        out
    }

    /// P10b: lack-of-fit strains of members `ms` such that their mean
    /// axial forces after the step with loads `src` equal `target` — linear,
    /// exact:
    /// `N = a + B·ε` from one solve per member.
    #[allow(clippy::too_many_arguments)]
    fn lack_of_fit_for(
        &self,
        st: &[MemberState],
        bnd: &[bool],
        mods: &[f64],
        taus: &[f64],
        src: &[LoadPacket; 5],
        total: &StageResponse,
        by_src: &[StageResponse],
        ms: &[usize],
        target: &[f64],
        template: &mut Option<FrameAnalysisResult3D>,
    ) -> Result<Vec<f64>, FemError> {
        let forces = |src: &[LoadPacket; 5],
                      template: &mut Option<FrameAnalysisResult3D>|
         -> Result<Vec<f64>, FemError> {
            let inc = self.solve_step(st, bnd, mods, src, template)?;
            let mut st2: Vec<MemberState> = st.to_vec();
            let mut tot = total.clone();
            let mut bs: Vec<StageResponse> = by_src.to_vec();
            self.record(&mut st2, taus, &inc, src, &mut tot, &mut bs);
            Ok(ms
                .iter()
                .map(|&m| 0.5 * (tot.f[m][6] - tot.f[m][0]))
                .collect())
        };
        let a = forces(src, template)?;
        let n = ms.len();
        let unit = 1e-3;
        let mut mat = vec![vec![0.0; n + 1]; n];
        for (j, &m) in ms.iter().enumerate() {
            crate::progress::check()?;
            let mut sj: [LoadPacket; 5] = src.clone();
            sj[1].member.push(FrameMemberLoad::Thermal {
                member_idx: m,
                strain: unit,
                curv_z: 0.0,
                curv_y: 0.0,
            });
            let fj = forces(&sj, template)?;
            for i in 0..n {
                mat[i][j] = (fj[i] - a[i]) / unit;
            }
        }
        for i in 0..n {
            mat[i][n] = target[i] - a[i];
        }
        // Exact when the members' forces are independent; otherwise (forces
        // statically fixed by a mechanism-free but determinate part, e.g. a
        // freely rotating deck carried by two stays) the least-squares
        // minimum-norm lack of fit (the forces then follow equilibrium).
        Ok(backward::gauss(mat.clone())
            .filter(|x| x.iter().all(|v| v.is_finite()))
            .filter(|_| backward::well_conditioned(&mat))
            .unwrap_or_else(|| backward::min_norm(&mat)))
    }

    /// Solve one step for each non-empty source with the active structure
    /// and modulus ratios `mods`.
    fn solve_step(
        &self,
        st: &[MemberState],
        bnd: &[bool],
        mods: &[f64],
        src: &[LoadPacket; 5],
        template: &mut Option<FrameAnalysisResult3D>,
    ) -> Result<[Option<StageResponse>; 5], FemError> {
        if self.base.n_shells() > 0 {
            return Err(FemError::InvalidModel(
                "construction-stage analysis does not support shell elements".into(),
            ));
        }
        let nm = self.base.n_members();
        let nn = self.base.n_nodes();
        let mut m = self.base.clone();
        m.nodal_forces.clear();
        m.fixed_dofs.clear();
        m.member_loads.clear();
        m.springs.clear();
        m.links.clear();
        let mut map = vec![None; nm];
        let mut members = Vec::new();
        let mut node_on = vec![false; nn];
        let mut active_idx = Vec::new();
        for (i, el) in self.base.members.iter().enumerate() {
            if st[i].active {
                let mut e = el.clone();
                let s = mods[i];
                e.section.E *= s;
                e.section.G *= s;
                map[i] = Some(members.len());
                active_idx.push(i);
                node_on[e.node_i] = true;
                node_on[e.node_j] = true;
                members.push(e);
            }
        }
        if members.is_empty() {
            return Ok(Default::default());
        }
        m.members = members;
        for (b, &on) in self.boundaries.iter().zip(bnd) {
            if !on {
                continue;
            }
            match b {
                StageBoundary::Fix { node, dofs } => {
                    for (d, &f) in dofs.iter().enumerate() {
                        if f && !m.fixed_dofs.iter().any(|&(n, dd, _)| n == *node && dd == d) {
                            m.fixed_dofs.push((*node, d, 0.0));
                        }
                    }
                }
                StageBoundary::Spring(s) => {
                    if node_on[s.node] {
                        m.springs.push(*s);
                    }
                }
                StageBoundary::Link(l) => {
                    let (a, c) = match *l {
                        Link3D::Elastic { node_i, node_j, .. } => (node_i, node_j),
                        Link3D::Rigid { master, slave, .. } => (master, slave),
                    };
                    if node_on[a] && node_on[c] {
                        m.links.push(*l);
                    }
                }
            }
        }
        // P10: singularity auto-constraint of nodes carried only by active
        // cables (re-derived per step from the active members; the base
        // model's own fixed DOFs are cleared above).
        for (n, d) in self.cable_auto_constraints(&active_idx, &node_on, &m.fixed_dofs) {
            m.fixed_dofs.push((n, d, 0.0));
        }
        // Nodes outside the active structure are held.
        for (n, &on) in node_on.iter().enumerate() {
            if !on {
                for d in 0..6 {
                    if !m.fixed_dofs.iter().any(|&(nn2, dd, _)| nn2 == n && dd == d) {
                        m.fixed_dofs.push((n, d, 0.0));
                    }
                }
            }
        }
        let mut out: [Option<StageResponse>; 5] = Default::default();
        for (k, p) in src.iter().enumerate() {
            if p.is_empty() && template.is_some() {
                continue;
            }
            let mut mk = m.clone();
            for (n, f) in &p.nodal {
                if node_on[*n] {
                    for (d, &fd) in f.iter().enumerate() {
                        if fd != 0.0 {
                            mk.nodal_forces.push((*n, d, fd));
                        }
                    }
                }
            }
            for l in &p.member {
                if let Some(to) = map[l.member_idx()] {
                    mk.member_loads.push(remap_member_load(l, to));
                }
            }
            let res = mk.solve()?;
            if template.is_none() {
                let mut t = res.clone();
                // Template over the full base model geometry.
                t.n_members = nm;
                t.member_nodes = self
                    .base
                    .members
                    .iter()
                    .map(|e| (e.node_i, e.node_j))
                    .collect();
                t.member_ref_vecs = self.base.members.iter().map(|e| e.ref_vec).collect();
                t.member_end_forces = vec![[0.0; 12]; nm];
                *template = Some(t);
                if p.is_empty() {
                    continue;
                }
            }
            let mut r = StageResponse::zero(nn * 6, nm);
            r.u = res.displacements;
            r.r = res.reactions;
            for (i, to) in map.iter().enumerate() {
                if let Some(j) = to {
                    r.f[i] = res.member_end_forces[*j];
                }
            }
            out[k] = Some(r);
        }
        Ok(out)
    }

    /// Add the step increments to the totals and the members' histories.
    fn record(
        &self,
        st: &mut [MemberState],
        taus: &[f64],
        inc: &[Option<StageResponse>; 5],
        src: &[LoadPacket; 5],
        total: &mut StageResponse,
        by_src: &mut [StageResponse],
    ) {
        let nm = self.base.n_members();
        let mut sum_f = vec![[0.0; 12]; nm];
        for (k, r) in inc.iter().enumerate() {
            if let Some(r) = r {
                total.add(r);
                by_src[k].add(r);
                for i in 0..nm {
                    for c in 0..12 {
                        sum_f[i][c] += r.f[i][c];
                    }
                }
            }
        }
        // Mean simply-supported correction of the step's mechanical loads.
        let mut corr = vec![[0.0; 12]; nm];
        for p in src {
            for l in &p.member {
                if matches!(l, FrameMemberLoad::Thermal { .. }) {
                    continue;
                }
                let i = l.member_idx();
                if !st[i].active {
                    continue;
                }
                let el = &self.base.members[i];
                let len = el.length(
                    self.base.nodes[el.node_i].coords(),
                    self.base.nodes[el.node_j].coords(),
                );
                let q = el.equivalent_loads_local(l, len);
                for c in 0..12 {
                    corr[i][c] += q[c];
                }
            }
        }
        for i in 0..nm {
            if !st[i].active || self.member_law[i].is_none() {
                continue;
            }
            let f = &sum_f[i];
            let q = &corr[i];
            let d = [
                (f[6] - f[0]) / 2.0 + (q[6] - q[0]) / 2.0,
                (f[4] - f[10]) / 2.0 + (q[4] - q[10]) / 2.0,
                (f[11] - f[5]) / 2.0 + (q[11] - q[5]) / 2.0,
            ];
            if d.iter().any(|v| *v != 0.0) {
                st[i].hist.push(Hist { tau: taus[i], d });
            }
        }
    }
}

/// Local end forces of a member carrying the axial force `n` (tension +).
fn append(a: &mut LoadPacket, b: &LoadPacket) {
    a.nodal.extend(b.nodal.iter().cloned());
    a.member.extend(b.member.iter().cloned());
}

/// One member of a tendon path: parabolic eccentricity through `e = [i,
/// mid, j]` in local axis `dir` (1 = y, 2 = z) and the tendon force at the
/// i and j ends (linear in between, e.g. after friction losses).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TendonSpan {
    /// Base-model member index.
    pub member: usize,
    /// Local axis of the eccentricity: 1 = y, 2 = z.
    pub dir: usize,
    /// Eccentricity at the i end, the midpoint and the j end (m).
    pub e: [f64; 3],
    /// Tendon force at the i and j ends (N, tension positive).
    pub p: [f64; 2],
}

/// Equivalent loads on the concrete of a tendon along `path` (any number of
/// members, each with its own parabola and force variation).
///
/// Per member the tendon acts on the concrete with `d(P·t)/ds` along its
/// length plus `±P·t` at the member ends (cut forces of adjacent members
/// cancel except for kinks; the anchorages are the free ends).  With
/// `e(x)` the parabola and `P(x)` linear:
///
/// * axial `q_x = P′` (friction drag),
/// * transverse `q = (P·e′)′ + e′·P′` — the second term is the distributed
///   moment `−e·P′` of the eccentric drag converted to an equivalent
///   transverse load (consistent for Euler–Bernoulli beams, with end
///   forces `∓e·P′`),
/// * end forces / moments `P·t` and `P·e` (applied to the nodes in global
///   axes, so member forces are reported inside the member).
///
/// For a constant force and a parabola with sag `f` this is the classic
/// `w = 8·P·f/L²` plus the anchorage forces `P`, `P·e′`, `P·e`.
///
/// # Errors
///
/// Out-of-range member or a bad axis.
pub fn tendon_packet(base: &FrameModel3D, path: &[TendonSpan]) -> Result<LoadPacket, FemError> {
    let mut out = LoadPacket::default();
    for s in path {
        if s.member >= base.n_members() || !(s.dir == 1 || s.dir == 2) {
            return Err(FemError::InvalidInput(format!(
                "tendon span on member {} / axis {} is invalid",
                s.member, s.dir
            )));
        }
        let el = &base.members[s.member];
        let pi = base.nodes[el.node_i].coords();
        let pj = base.nodes[el.node_j].coords();
        let len = el.length(pi, pj);
        let [ei, em, ej] = s.e;
        let c = 2.0 * (ei - 2.0 * em + ej) / (len * len);
        let b = (ej - ei) / len - c * len;
        let d0 = b;
        let d1 = b + 2.0 * c * len;
        let [p0, p1] = s.p;
        let dp = (p1 - p0) / len;
        // Transverse line load at both ends: (P e')' + e' P' = 2 P' e' + 2 c P.
        let q0 = 2.0 * dp * d0 + 2.0 * c * p0;
        let q1 = 2.0 * dp * d1 + 2.0 * c * p1;
        let m = s.member;
        if dp != 0.0 {
            out.member.push(FrameMemberLoad::UniformAxial {
                member_idx: m,
                q_x: dp,
            });
        }
        if q0 != 0.0 || q1 != 0.0 {
            out.member.push(if s.dir == 1 {
                FrameMemberLoad::LinearY {
                    member_idx: m,
                    q_i: q0,
                    q_j: q1,
                }
            } else {
                FrameMemberLoad::LinearZ {
                    member_idx: m,
                    q_i: q0,
                    q_j: q1,
                }
            });
        }
        // End actions in local axes: force (x, transverse) and moment.
        let mut f = [0.0; 12];
        let t = s.dir; // transverse slot
        f[0] = p0;
        f[t] = p0 * d0 + ei * dp;
        f[6] = -p1;
        f[6 + t] = -p1 * d1 - ej * dp;
        if s.dir == 1 {
            f[5] = -ei * p0;
            f[11] = ej * p1;
        } else {
            f[4] = ei * p0;
            f[10] = -ej * p1;
        }
        let (x, y, z) = el.local_axes(pi, pj)?;
        for (end, node) in [(0usize, el.node_i), (6usize, el.node_j)] {
            let mut g = [0.0; 6];
            for blk in 0..2 {
                let o = end + blk * 3;
                for k in 0..3 {
                    g[blk * 3 + k] = f[o] * x[k] + f[o + 1] * y[k] + f[o + 2] * z[k];
                }
            }
            let g = match base.node_axes(node) {
                None => g,
                Some(r) => {
                    let mut o = [0.0; 6];
                    for blk in 0..2 {
                        for a in 0..3 {
                            o[blk * 3 + a] = (0..3).map(|c| r[a][c] * g[blk * 3 + c]).sum();
                        }
                    }
                    o
                }
            };
            out.nodal.push((node, g));
        }
    }
    Ok(out)
}

// P10b: backward (dismantling) analysis.
#[path = "frame3d_stage_backward.rs"]
mod backward;
pub use backward::{
    BackwardResult, BackwardStage, ClosureAdjustment, ClosureSite, ClosureSolution,
    ClosureSolveOptions,
};
