//! Civil NX roadmap phase P10b: **backward (dismantling) construction-stage
//! analysis** of cable-stayed bridges and the cable installation methods of
//! the forward analysis.
//!
//! * Target = the completed-bridge state of an Unknown Load Factor group
//!   (`base + Σ xᵢ·PTᵢ`, linear superposition of the linear case results —
//!   e.g. the ULF-optimised cable forces of the wizard's "Deck profile").
//! * The stages are disassembled in reverse
//!   ([`structural_analysis::stage::StagedModel::analyze_backward`]): every
//!   cable activated in a stage is released and its force at that moment is
//!   its **installation tension**; the deck displacement after a node's
//!   installation is its **pre-camber**; forces still carried by stress-free
//!   members or boundaries when they are removed are **closure residuals**
//!   (a statically indeterminate erection, e.g. a closure segment or an
//!   abutment bearing, cannot reach the completed-state girder forces).
//! * Optional **cable force closure** (forward–backward iteration, linear,
//!   exact in one step): installation tensions that reproduce the target
//!   cable forces in the forward analysis even with closure residuals.
//! * **Forward check**: forward CS with the installation tensions; closure
//!   error of cable forces, member forces and reactions vs the target.
//! * **Unstressed lengths** `L0 = Lc − N̄·L/EA` from the forward final state
//!   (cross-check: forward with unstressed lengths gives the same state).
//!
//! Linear, creep / shrinkage off (both required).  Cable installation
//! method of the forward CS analysis ([`CableInstall::method`]): 0 = P10
//! pretension load groups (lack of fit, default), 1 = installation
//! tensions, 2 = unstressed lengths; with 1 / 2 the pretension-only load
//! groups are skipped and every cable activated by a structure group is
//! installed by its value below.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;
use structural_analysis::stage::{
    ClosureAdjustment, ClosureSolveOptions, LoadPacket, StageResponse, StagedModel,
};

use crate::app_state::CaseResult;
use crate::edit_model::{EditError, EditModel, MemberId};
use nx_i18n::trf;

/// Cable installation methods of the forward CS analysis.
pub const INSTALL_METHODS: [&str; 3] = [
    "Pretension load groups (lack of fit)",
    "Installation tensions (backward)",
    "Unstressed lengths",
];

/// One cable's installation values.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct CableInstallValue {
    pub member: u32,
    /// Installation tension (N, tension +).
    pub force: f64,
    /// Unstressed length (m, 0 = not set).
    pub l0: f64,
}

/// P10c: installation cable-force limit check `T ≤ T_allow = fpk·A / K`
/// (JTG/T 3365-01-2020 style safety factors; see the P10c verification
/// note): installation force and maximum force during erection vs
/// `K_construction`, final force vs `K_service`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CableForceCheck {
    /// Show the check (OK / NG columns, not enforced).
    pub enabled: bool,
    /// Standard tensile strength of the stay cable steel (Pa).
    pub fpk: f64,
    /// Safety factor, completed bridge / service (持久状况).
    pub k_service: f64,
    /// Safety factor, construction (施工阶段).
    pub k_construction: f64,
    /// Add `t ≤ fpk·A/K_construction` as inequality constraints of the
    /// closure solve (LSI → LDP / NNLS).
    pub bound_in_solve: bool,
}

impl Default for CableForceCheck {
    fn default() -> Self {
        Self {
            enabled: true,
            fpk: FPK_DEFAULT,
            k_service: K_SERVICE_DEFAULT,
            k_construction: K_CONSTRUCTION_DEFAULT,
            bound_in_solve: false,
        }
    }
}

/// JTG/T 3365-01-2020 §3.3.2: strand standard strength not below 1770 MPa
/// (§3.3.1 wire: 1670 MPa) — minimum, verified.
pub const FPK_DEFAULT: f64 = 1770.0e6;
/// Stay cable safety factor, completed bridge (2.5) / construction (2.0):
/// DB32/T 1367-2009 §9.5.2 (secondary); the JTG/T 3365-01-2020 cable
/// strength clause itself was not seen (it uses γ0·Nd ≤ fd·A/φd).
pub const K_SERVICE_DEFAULT: f64 = 2.5;
pub const K_CONSTRUCTION_DEFAULT: f64 = 2.0;
/// Verification status labels.
pub const FPK_STATUS: &str =
    "JTG/T 3365-01-2020 §3.3.2 strand minimum 1770 MPa (wire 1670 MPa) — verified";
pub const K_STATUS: &str = "K service 2.5 / K construction 2.0 — JTG/T 3365-01-2020 (construction stage), verified-secondary (DB32/T 1367-2009 §9.5.2 corroborates)";

impl CableForceCheck {
    pub fn validate(&self) -> Result<(), String> {
        if !(self.fpk.is_finite() && self.fpk > 0.0) {
            return Err(crate::i18n::tr("cable force check: fpk must be > 0").into());
        }
        if !(self.k_service.is_finite()
            && self.k_service > 0.0
            && self.k_construction.is_finite()
            && self.k_construction > 0.0)
        {
            return Err(crate::i18n::tr("cable force check: safety factors must be > 0").into());
        }
        Ok(())
    }

    /// `(T_allow construction, T_allow service)` for area `a` (N).
    pub fn allow(&self, a: f64) -> (f64, f64) {
        (
            self.fpk * a / self.k_construction,
            self.fpk * a / self.k_service,
        )
    }
}

/// P10c: closure-segment lock-in adjustment — extra unknowns of the
/// closure solve at every closure detected in the stage sequence (non-cable
/// members of a stage joining ≥ 2 previously erected nodes): counterweight
/// (vertical force at each closure tip, applied in the stage before the
/// closure, removed after it) and jacking (horizontal force pair across a
/// two-tip closure pushing the tips apart, released after closure).  Solved
/// with the installation tensions by weighted least squares on the target
/// cable forces, girder end forces and reactions.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ClosureAdjustSettings {
    pub counterweight: bool,
    pub jacking: bool,
    /// Counterweights may only push down (factor ≥ 0).
    pub downward_only: bool,
    /// Row weights of the least squares (relative scales).
    pub w_cable: f64,
    pub w_girder: f64,
    pub w_reaction: f64,
}

impl Default for ClosureAdjustSettings {
    fn default() -> Self {
        Self {
            counterweight: false,
            jacking: false,
            downward_only: false,
            w_cable: 1.0,
            w_girder: 1.0,
            w_reaction: 1.0,
        }
    }
}

impl ClosureAdjustSettings {
    pub fn enabled(&self) -> bool {
        self.counterweight || self.jacking
    }

    pub fn validate(&self) -> Result<(), String> {
        let w = [self.w_cable, self.w_girder, self.w_reaction];
        if w.iter().any(|v| !(v.is_finite() && *v >= 0.0)) || w.iter().all(|v| *v == 0.0) {
            return Err(
                crate::i18n::tr("closure adjustment: weights must be ≥ 0, not all 0").into(),
            );
        }
        Ok(())
    }
}

/// P10c: a solved closure adjustment load at one node, persisted with the
/// installation values and applied by the forward CS analysis (methods 1 /
/// 2): global force `force` added in `apply_stage`, removed in
/// `remove_stage`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct ClosureLoadValue {
    /// "counterweight" / "jacking".
    pub kind: String,
    pub node: u32,
    pub apply_stage: String,
    pub remove_stage: String,
    /// Global force (N).
    pub force: [f64; 3],
}

/// Backward analysis settings + cable installation of the forward CS
/// analysis (persisted in `ConstructionData::cable_install`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CableInstall {
    /// Index into [`INSTALL_METHODS`] (0 default: P10 behaviour).
    pub method: u8,
    pub cables: Vec<CableInstallValue>,
    /// ULF group giving the target (empty = the first group).
    pub target_ulf: String,
    /// Match the target cable forces in the forward analysis
    /// (forward–backward closure iteration) instead of the plain backward
    /// tensions.
    pub closure_iteration: bool,
    /// Relative closure tolerance for the OK / NG status.
    pub closure_tol: f64,
    /// P10c: installation cable-force limit check.
    pub check: CableForceCheck,
    /// P10c: closure-segment lock-in adjustment (default off).
    pub adjust: ClosureAdjustSettings,
    /// P10c: solved adjustment loads used by the forward CS analysis.
    pub adjust_loads: Vec<ClosureLoadValue>,
}

impl Default for CableInstall {
    fn default() -> Self {
        Self {
            method: 0,
            cables: Vec::new(),
            target_ulf: String::new(),
            closure_iteration: true,
            closure_tol: 1e-6,
            check: CableForceCheck::default(),
            adjust: ClosureAdjustSettings::default(),
            adjust_loads: Vec::new(),
        }
    }
}

impl CableInstall {
    pub fn is_default(&self) -> bool {
        self == &CableInstall::default()
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.method as usize >= INSTALL_METHODS.len() {
            return Err("cable installation: unknown method".into());
        }
        if !(self.closure_tol.is_finite() && self.closure_tol > 0.0) {
            return Err("backward analysis: closure tolerance must be > 0".into());
        }
        if self
            .cables
            .iter()
            .any(|c| !(c.force.is_finite() && c.l0.is_finite() && c.l0 >= 0.0))
        {
            return Err("cable installation: values must be finite, L0 ≥ 0".into());
        }
        if self
            .adjust_loads
            .iter()
            .any(|a| a.force.iter().any(|v| !v.is_finite()))
        {
            return Err(crate::i18n::tr("closure adjustment loads must be finite").into());
        }
        self.adjust.validate()?;
        self.check.validate()
    }
}

/// One row of the backward cable table.
#[derive(Debug, Clone, PartialEq)]
pub struct BackwardCableRow {
    pub stage: String,
    pub member: u32,
    /// Plain backward installation tension (N).
    pub backward: f64,
    /// Installation tension used (backward or closure-iterated) (N).
    pub install: f64,
    /// Target final (completed-bridge) mean force (N).
    pub target: f64,
    /// Forward CS final mean force with `install` (N).
    pub forward: f64,
    /// Unstressed length from the forward final state (m).
    pub l0: f64,
    /// P10c: cable area (m²).
    pub area: f64,
    /// P10c: maximum mean force during the erection (forward check, from
    /// its installation stage to the end) (N).
    pub max_erection: f64,
}

/// P10c: limit-check result of one cable row.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CableCheckRow {
    /// `fpk·A/K_construction`, `fpk·A/K_service` (N).
    pub allow_c: f64,
    pub allow_s: f64,
    /// `install / allow_c`, `max_erection / allow_c`, `final / allow_s`.
    pub r_install: f64,
    pub r_erection: f64,
    pub r_final: f64,
}

impl CableCheckRow {
    pub fn ok(&self) -> bool {
        self.r_install <= 1.0 && self.r_erection <= 1.0 && self.r_final <= 1.0
    }
}

impl BackwardCableRow {
    /// Limit check of the row.
    pub fn check(&self, c: &CableForceCheck) -> CableCheckRow {
        let (allow_c, allow_s) = c.allow(self.area);
        CableCheckRow {
            allow_c,
            allow_s,
            r_install: self.install / allow_c,
            r_erection: self.max_erection / allow_c,
            r_final: self.forward / allow_s,
        }
    }
}

/// Backward analysis output.
#[derive(Debug, Clone)]
pub struct BackwardOutput {
    pub ulf: String,
    /// ULF factors of the target.
    pub factors: Vec<(u32, f64)>,
    pub cables: Vec<BackwardCableRow>,
    /// `(stage, max |member residual end force|, max |reaction residual|)`.
    pub residuals: Vec<(String, f64, f64)>,
    /// `(node id, first stage name, [dx, dy, dz] camber)`.
    pub camber: Vec<(u32, String, [f64; 3])>,
    /// Backward state at the end of each stage (forward sense).
    pub states: Vec<(String, FrameAnalysisResult3D)>,
    /// Forward-check final state.
    pub forward_final: FrameAnalysisResult3D,
    /// Closure: `(max |ΔN cable| / max |N|, max |Δ end force| / scale,
    /// max |Δ reaction| / scale)` forward vs target.
    pub closure: (f64, f64, f64),
    pub closure_iterated: bool,
    pub tol: f64,
    /// P10c: the closure iteration fell back to minimum-norm least squares
    /// (rank-deficient influence: a stage's cable forces are statically
    /// determined, e.g. tower–deck on a bearing) — cable forces cannot be
    /// matched exactly.
    pub lsq: bool,
    /// P10c: limit check settings used (`None` = check off).
    pub check: Option<CableForceCheck>,
    /// P10c: install-force bounds were part of the closure solve.
    pub bounded: bool,
    /// P10c: members whose installation force is at its bound.
    pub at_bound: Vec<u32>,
    /// P10c: closure adjustments solved (empty = off).
    pub adjust: Vec<ClosureAdjustRow>,
    /// P10c: closure without the adjustments (cable-force closure only) —
    /// for the before / after comparison.
    pub closure_before: Option<(f64, f64, f64)>,
}

/// P10c: one solved closure adjustment.
#[derive(Debug, Clone, PartialEq)]
pub struct ClosureAdjustRow {
    pub kind: &'static str,
    /// Node ids (1 counterweight, 2 jacking pair).
    pub nodes: Vec<u32>,
    pub apply_stage: String,
    pub remove_stage: String,
    /// Factor of the unit load (N): counterweight downward +, jacking
    /// pushing apart +.
    pub factor: f64,
    /// Unit global force direction at each node.
    pub dirs: Vec<[f64; 3]>,
    pub at_lower: bool,
}

impl BackwardOutput {
    /// Cable forces closed within the tolerance.
    pub fn cables_ok(&self) -> bool {
        self.closure.0 <= self.tol
    }

    /// Whole state (girder too) closed within the tolerance.
    pub fn state_ok(&self) -> bool {
        self.closure.0 <= self.tol && self.closure.1 <= self.tol && self.closure.2 <= self.tol
    }

    /// P10c: warning text when the closure is a least-squares compromise.
    pub fn lsq_warning(&self) -> Option<String> {
        self.lsq.then(|| {
            trf!(
                "Backward CS: cable force closure is a minimum-norm least-squares compromise (rank-deficient influence matrix — e.g. tower–deck connection on a bearing makes the first stay pair statically determinate); cable closure error {:.2e}. Use a fixed tower–deck connection for an exact closure.",
                "倒拆：索力合龙为最小范数最小二乘折中（影响矩阵秩亏——例如塔梁支座连接使首对索静定）；索合龙误差 {:.2e}。如需精确合龙请用塔梁固结。",
                self.closure.0
            )
        })
    }

    /// P10c: `(checked rows, NG rows)`.
    pub fn check_counts(&self) -> Option<(usize, usize)> {
        let c = self.check?;
        Some((
            self.cables.len(),
            self.cables.iter().filter(|r| !r.check(&c).ok()).count(),
        ))
    }

    /// P10c: adjustment loads to persist.
    pub fn adjust_loads(&self) -> Vec<ClosureLoadValue> {
        self.adjust
            .iter()
            .flat_map(|a| {
                a.nodes
                    .iter()
                    .zip(&a.dirs)
                    .map(move |(&n, d)| ClosureLoadValue {
                        kind: a.kind.into(),
                        node: n,
                        apply_stage: a.apply_stage.clone(),
                        remove_stage: a.remove_stage.clone(),
                        force: d.map(|v| v * a.factor),
                    })
            })
            .collect()
    }

    /// Install values to persist (forward check force + L0).
    pub fn install_values(&self) -> Vec<CableInstallValue> {
        self.cables
            .iter()
            .map(|r| CableInstallValue {
                member: r.member,
                force: r.install,
                l0: r.l0,
            })
            .collect()
    }
}

/// `(ULF group name, factors, completed state)`.
pub type UlfTarget = (String, Vec<(u32, f64)>, StageResponse);

fn mean_n(f: &[f64; 12]) -> f64 {
    0.5 * (f[6] - f[0])
}

impl EditModel {
    /// The cable installation settings.
    pub fn cable_install(&self) -> &CableInstall {
        &self.construction().cable_install
    }

    /// Target completed state of a ULF group: `base + Σ x·unknown`.
    pub fn ulf_target(&self, ulf: &str, cases: &[CaseResult]) -> Result<UlfTarget, String> {
        let defs = &self.cable().ulf;
        let def = if ulf.trim().is_empty() {
            defs.first()
        } else {
            defs.iter().find(|d| d.name == ulf)
        }
        .ok_or_else(|| {
            trf!(
                "backward analysis: no Unknown Load Factor group '{ulf}' (target)",
                "倒拆分析：不存在未知荷载系数组“{ulf}”（目标）"
            )
        })?;
        let out = self.run_ulf(def, cases)?;
        let res = |c: u32| {
            cases
                .iter()
                .find(|r| r.case.0 == c)
                .map(|r| &r.result)
                .ok_or(trf!(
                    "load case #{c} has no result",
                    "荷载工况 #{c} 没有结果"
                ))
        };
        let mut terms: Vec<(u32, f64)> = def.base.clone();
        terms.extend(out.factors.iter().copied());
        let first = res(terms.first().ok_or("backward analysis: empty target")?.0)?;
        let mut t = StageResponse {
            u: vec![0.0; first.displacements.len()],
            r: vec![0.0; first.reactions.len()],
            f: vec![[0.0; 12]; first.member_end_forces.len()],
        };
        for (c, k) in &terms {
            let r = res(*c)?;
            for (a, b) in t.u.iter_mut().zip(&r.displacements) {
                *a += k * b;
            }
            for (a, b) in t.r.iter_mut().zip(&r.reactions) {
                *a += k * b;
            }
            for (a, b) in t.f.iter_mut().zip(&r.member_end_forces) {
                for q in 0..12 {
                    a[q] += k * b[q];
                }
            }
        }
        Ok((def.name.clone(), out.factors, t))
    }

    /// Backward CS analysis from the ULF target + forward check.
    pub fn run_backward(&self, cases: &[CaseResult]) -> Result<BackwardOutput, String> {
        let ci = self.cable_install().clone();
        ci.validate()?;
        let (name, factors, target) = self.ulf_target(&ci.target_ulf, cases)?;
        let (sm, _) = self
            .staged_model_with(1, &[])?
            .ok_or("backward analysis: no construction stages")?;
        if !sm.stages.iter().any(|s| !s.tension_members.is_empty()) {
            return Err("backward analysis: no cable is activated by a construction stage".into());
        }
        let b = sm
            .analyze_backward(&target)
            .map_err(|e| trf!("backward analysis: {e}", "倒拆分析：{e}"))?;
        let plain = b.installation_forces();
        let members = self.members();
        let bounded = ci.closure_iteration && ci.check.enabled && ci.check.bound_in_solve;
        let adj_on = ci.closure_iteration && ci.adjust.enabled();
        let adj = if adj_on {
            self.closure_adjustments(&sm, &ci.adjust)
        } else {
            Vec::new()
        };
        if adj_on && adj.is_empty() {
            return Err(crate::i18n::tr("closure adjustment: no closure (stage joining two erected parts) found in the stage sequence").into());
        }
        let mut at_bound = Vec::new();
        let mut factors_adj = Vec::new();
        let mut at_lower = Vec::new();
        let (used, lsq) = if bounded || adj_on {
            let slots = sm.tension_slots();
            let upper = slots
                .iter()
                .map(|&(_, m)| {
                    Some(
                        ci.check
                            .allow(sm.base.member(m).map_or(0.0, |e| e.section().area()))
                            .0,
                    )
                })
                .collect();
            let opts = ClosureSolveOptions {
                adjustments: adj.iter().map(|a| a.0.clone()).collect(),
                w_cable: ci.adjust.w_cable,
                w_member: ci.adjust.w_girder,
                w_reaction: ci.adjust.w_reaction,
                members: (0..members.len())
                    .filter(|&m| !sm.cable_members.get(m).copied().unwrap_or(false))
                    .collect(),
                upper: if bounded { upper } else { Vec::new() },
            };
            let sol = sm
                .solve_closure(&target, &opts)
                .map_err(|e| trf!("cable force closure: {e}", "索力合龙：{e}"))?;
            at_bound = sol
                .active_upper
                .iter()
                .map(|&k| members[slots[k].1].id.0)
                .collect();
            factors_adj = sol.factors;
            at_lower = sol.active_lower;
            (sol.tensions, !sol.well_conditioned)
        } else if ci.closure_iteration {
            let (t, exact) = sm
                .match_cable_forces_info(&target)
                .map_err(|e| trf!("cable force closure: {e}", "索力合龙：{e}"))?;
            (t, !exact)
        } else {
            (plain.clone(), false)
        };
        let unit: Vec<_> = adj.iter().map(|a| a.0.clone()).collect();
        let fwd = set_tensions(&sm.with_closure_adjustments(&unit, &factors_adj), &used);
        let r = fwd
            .analyze()
            .map_err(|e| trf!("forward check: {e}", "正装校核：{e}"))?;
        let fin = r
            .steps
            .last()
            .ok_or("forward check: no step")?
            .total
            .clone();
        let closure_before = if adj_on {
            let (t0, _) = sm
                .match_cable_forces_info(&target)
                .map_err(|e| trf!("cable force closure: {e}", "索力合龙：{e}"))?;
            let r0 = set_tensions(&sm, &t0)
                .analyze()
                .map_err(|e| trf!("forward check: {e}", "正装校核：{e}"))?;
            Some(closure_of(
                &target,
                &r0.steps.last().ok_or("forward check: no step")?.total,
                &t0,
            ))
        } else {
            None
        };
        let stage_names: Vec<String> = sm.stages.iter().map(|s| s.name.clone()).collect();
        let mut cables = Vec::new();
        for (k, &(si, m, n)) in used.iter().enumerate() {
            let (t, fw) = (mean_n(&target.f[m]), mean_n(&fin.f[m]));
            cables.push(BackwardCableRow {
                stage: stage_names[si].clone(),
                member: members[m].id.0,
                backward: plain.get(k).map_or(f64::NAN, |p| p.2),
                install: n,
                target: t,
                forward: fw,
                l0: fwd.unstressed_length(m, &fin).map_err(|e| format!("{e}"))?,
                area: sm.base.member(m).map_or(0.0, |e| e.section().area()),
                max_erection: r
                    .steps
                    .iter()
                    .filter(|s| s.stage >= si)
                    .map(|s| mean_n(&s.total.f[m]))
                    .fold(f64::NEG_INFINITY, f64::max),
            });
        }
        let closure = closure_of(&target, &fin, &used);
        let nodes = self.nodes();
        let adjust = adj
            .iter()
            .zip(&factors_adj)
            .enumerate()
            .map(|(k, (a, &f))| ClosureAdjustRow {
                kind: a.1,
                nodes: a.2.iter().map(|&i| nodes[i].id.0).collect(),
                apply_stage: stage_names[a.0.apply_stage].clone(),
                remove_stage: stage_names[a.0.remove_stage].clone(),
                factor: f,
                dirs: a.3.clone(),
                at_lower: at_lower.contains(&k),
            })
            .collect();
        let first = sm.node_first_stage();
        let camber_v = b.camber(&first);
        let camber = nodes
            .iter()
            .enumerate()
            .filter_map(|(i, n)| {
                let s = first[i]?;
                Some((
                    n.id.0,
                    stage_names[s].clone(),
                    [camber_v[i * 6], camber_v[i * 6 + 1], camber_v[i * 6 + 2]],
                ))
            })
            .collect();
        let residuals = b
            .stages
            .iter()
            .map(|s| {
                let mf = s
                    .member_residual
                    .iter()
                    .flat_map(|(_, f)| f.iter())
                    .fold(0.0f64, |a, v| a.max(v.abs()));
                let mr = s
                    .reaction_residual
                    .iter()
                    .fold(0.0f64, |a, x| a.max(x.2.abs()));
                (stage_names[s.stage].clone(), mf, mr)
            })
            .collect();
        let states = b
            .stages
            .iter()
            .map(|s| (stage_names[s.stage].clone(), r.to_result(&s.state)))
            .collect();
        Ok(BackwardOutput {
            ulf: name,
            factors,
            cables,
            residuals,
            camber,
            states,
            forward_final: r.to_result(&fin),
            closure,
            closure_iterated: ci.closure_iteration,
            tol: ci.closure_tol,
            lsq,
            check: ci.check.enabled.then_some(ci.check),
            bounded,
            at_bound,
            adjust,
            closure_before,
        })
    }

    /// Store the installation values of a backward run and switch the
    /// forward CS analysis to `method` (1 tensions / 2 unstressed lengths).
    pub fn apply_backward(&mut self, out: &BackwardOutput, method: u8) -> Result<(), EditError> {
        let v = out.install_values();
        let a = out.adjust_loads();
        self.edit_loads(|l| {
            l.stage.cable_install.cables = v;
            l.stage.cable_install.adjust_loads = a;
            l.stage.cable_install.method = method.min(2);
        })
    }

    /// Cable installation values of the forward analysis by member index.
    /// P10c: unit closure adjustments `(adjustment, kind, node indices,
    /// unit global directions)` at the closures of the stage sequence.
    fn closure_adjustments(
        &self,
        sm: &StagedModel,
        s: &ClosureAdjustSettings,
    ) -> Vec<UnitAdjustment> {
        let nodes = self.nodes();
        let mut out = Vec::new();
        let packet = |dirs: &[(usize, [f64; 3])]| LoadPacket {
            nodal: dirs
                .iter()
                .map(|&(i, d)| {
                    (
                        i,
                        sm.nodal_in_node_frame(i, [d[0], d[1], d[2], 0.0, 0.0, 0.0]),
                    )
                })
                .collect(),
            member: Vec::new(),
        };
        for site in sm.closure_sites() {
            let (apply_stage, remove_stage) = (site.stage - 1, site.stage);
            if s.counterweight {
                for &t in &site.tips {
                    let d = crate::edit_model::GRAVITY_DIR;
                    out.push((
                        ClosureAdjustment {
                            name: format!("counterweight node {}", nodes[t].id.0),
                            apply_stage,
                            remove_stage,
                            load: packet(&[(t, d)]),
                            lower: s.downward_only.then_some(0.0),
                        },
                        "counterweight",
                        vec![t],
                        vec![d],
                    ));
                }
            }
            if s.jacking && site.tips.len() == 2 {
                let (a, b) = (site.tips[0], site.tips[1]);
                let (na, nb) = (&nodes[a], &nodes[b]);
                // Horizontal (X–Y) jacking direction between the two tips.
                let (dx, dy) = (nb.x - na.x, nb.y - na.y);
                let l = dx.hypot(dy);
                if l > 1e-9 {
                    let d = [dx / l, dy / l, 0.0];
                    let m = [-d[0], -d[1], 0.0];
                    out.push((
                        ClosureAdjustment {
                            name: format!("jacking nodes {}–{}", na.id.0, nb.id.0),
                            apply_stage,
                            remove_stage,
                            load: packet(&[(a, m), (b, d)]),
                            lower: None,
                        },
                        "jacking",
                        vec![a, b],
                        vec![m, d],
                    ));
                }
            }
        }
        out
    }

    pub(crate) fn install_by_index(&self) -> HashMap<usize, CableInstallValue> {
        self.cable_install()
            .cables
            .iter()
            .filter_map(|c| Some((self.member_index(MemberId(c.member))?, *c)))
            .collect()
    }
}

/// `(adjustment, kind, node indices, unit global directions)`.
type UnitAdjustment = (ClosureAdjustment, &'static str, Vec<usize>, Vec<[f64; 3]>);

/// Closure `(cable, end force, reaction)` of `fin` vs `target`.
fn closure_of(
    target: &StageResponse,
    fin: &StageResponse,
    used: &[(usize, usize, f64)],
) -> (f64, f64, f64) {
    let (mut nmax, mut dn) = (0.0f64, 0.0f64);
    for &(_, m, _) in used {
        let t = mean_n(&target.f[m]);
        nmax = nmax.max(t.abs());
        dn = dn.max((mean_n(&fin.f[m]) - t).abs());
    }
    let scale = target
        .f
        .iter()
        .flat_map(|f| f.iter())
        .fold(1e-300f64, |a, v| a.max(v.abs()));
    let df = fin
        .f
        .iter()
        .zip(&target.f)
        .flat_map(|(a, b)| a.iter().zip(b).map(|(x, y)| (x - y).abs()))
        .fold(0.0, f64::max);
    let dr = fin
        .r
        .iter()
        .zip(&target.r)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    (dn / nmax.max(1e-300), df / scale, dr / scale)
}

fn set_tensions(sm: &StagedModel, t: &[(usize, usize, f64)]) -> StagedModel {
    let mut s = sm.clone();
    for &(si, m, n) in t {
        if let Some(p) = s.stages[si].tension_members.iter_mut().find(|p| p.0 == m) {
            p.1 = n;
        }
    }
    s
}

#[cfg(test)]
#[path = "p10b_tests.rs"]
mod tests;

#[cfg(test)]
#[path = "p10c_tests.rs"]
mod p10c_tests;

#[cfg(test)]
#[path = "cancel_latency_tests.rs"]
mod cancel_latency;
