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
use structural_analysis::stage::{StageResponse, StagedModel};

use crate::app_state::CaseResult;
use crate::edit_model::{EditModel, EditError, MemberId};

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
}

impl Default for CableInstall {
    fn default() -> Self {
        Self {
            method: 0,
            cables: Vec::new(),
            target_ulf: String::new(),
            closure_iteration: true,
            closure_tol: 1e-6,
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
        if self.cables.iter().any(|c| !(c.force.is_finite() && c.l0.is_finite() && c.l0 >= 0.0)) {
            return Err("cable installation: values must be finite, L0 ≥ 0".into());
        }
        Ok(())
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
            format!(
                "Backward CS: cable force closure is a minimum-norm least-squares compromise (rank-deficient influence matrix — \
                 e.g. tower–deck connection on a bearing makes the first stay pair statically determinate); cable closure error {:.2e}. \
                 Use a fixed tower–deck connection for an exact closure.",
                self.closure.0
            )
        })
    }

    /// Install values to persist (forward check force + L0).
    pub fn install_values(&self) -> Vec<CableInstallValue> {
        self.cables
            .iter()
            .map(|r| CableInstallValue { member: r.member, force: r.install, l0: r.l0 })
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
        let def = if ulf.trim().is_empty() { defs.first() } else { defs.iter().find(|d| d.name == ulf) }
            .ok_or_else(|| format!("backward analysis: no Unknown Load Factor group '{ulf}' (target)"))?;
        let out = self.run_ulf(def, cases)?;
        let res = |c: u32| {
            cases.iter().find(|r| r.case.0 == c).map(|r| &r.result).ok_or(format!("load case #{c} has no result"))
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
        let (sm, _) = self.staged_model_with(1, &[])?.ok_or("backward analysis: no construction stages")?;
        if !sm.stages.iter().any(|s| !s.tension_members.is_empty()) {
            return Err("backward analysis: no cable is activated by a construction stage".into());
        }
        let b = sm.analyze_backward(&target).map_err(|e| format!("backward analysis: {e}"))?;
        let plain = b.installation_forces();
        let (used, lsq) = if ci.closure_iteration {
            let (t, exact) = sm.match_cable_forces_info(&target).map_err(|e| format!("cable force closure: {e}"))?;
            (t, !exact)
        } else {
            (plain.clone(), false)
        };
        let fwd = set_tensions(&sm, &used);
        let r = fwd.analyze().map_err(|e| format!("forward check: {e}"))?;
        let fin = r.steps.last().ok_or("forward check: no step")?.total.clone();
        let members = self.members();
        let stage_names: Vec<String> = sm.stages.iter().map(|s| s.name.clone()).collect();
        let mut cables = Vec::new();
        let mut nmax: f64 = 0.0;
        let mut dn: f64 = 0.0;
        for (k, &(si, m, n)) in used.iter().enumerate() {
            let (t, fw) = (mean_n(&target.f[m]), mean_n(&fin.f[m]));
            nmax = nmax.max(t.abs());
            dn = dn.max((fw - t).abs());
            cables.push(BackwardCableRow {
                stage: stage_names[si].clone(),
                member: members[m].id.0,
                backward: plain.get(k).map_or(f64::NAN, |p| p.2),
                install: n,
                target: t,
                forward: fw,
                l0: fwd.unstressed_length(m, &fin).map_err(|e| format!("{e}"))?,
            });
        }
        let scale = target.f.iter().flat_map(|f| f.iter()).fold(1e-300f64, |a, v| a.max(v.abs()));
        let df = fin.f.iter().zip(&target.f).flat_map(|(a, b)| a.iter().zip(b).map(|(x, y)| (x - y).abs())).fold(0.0, f64::max);
        let dr = fin.r.iter().zip(&target.r).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        let nodes = self.nodes();
        let first = sm.node_first_stage();
        let camber_v = b.camber(&first);
        let camber = nodes
            .iter()
            .enumerate()
            .filter_map(|(i, n)| {
                let s = first[i]?;
                Some((n.id.0, stage_names[s].clone(), [camber_v[i * 6], camber_v[i * 6 + 1], camber_v[i * 6 + 2]]))
            })
            .collect();
        let residuals = b
            .stages
            .iter()
            .map(|s| {
                let mf = s.member_residual.iter().flat_map(|(_, f)| f.iter()).fold(0.0f64, |a, v| a.max(v.abs()));
                let mr = s.reaction_residual.iter().fold(0.0f64, |a, x| a.max(x.2.abs()));
                (stage_names[s.stage].clone(), mf, mr)
            })
            .collect();
        let states = b.stages.iter().map(|s| (stage_names[s.stage].clone(), r.to_result(&s.state))).collect();
        Ok(BackwardOutput {
            ulf: name,
            factors,
            cables,
            residuals,
            camber,
            states,
            forward_final: r.to_result(&fin),
            closure: (dn / nmax.max(1e-300), df / scale, dr / scale),
            closure_iterated: ci.closure_iteration,
            tol: ci.closure_tol,
            lsq,
        })
    }

    /// Store the installation values of a backward run and switch the
    /// forward CS analysis to `method` (1 tensions / 2 unstressed lengths).
    pub fn apply_backward(&mut self, out: &BackwardOutput, method: u8) -> Result<(), EditError> {
        let v = out.install_values();
        self.edit_loads(|l| {
            l.stage.cable_install.cables = v;
            l.stage.cable_install.method = method.min(2);
        })
    }

    /// Cable installation values of the forward analysis by member index.
    pub(crate) fn install_by_index(&self) -> HashMap<usize, CableInstallValue> {
        self.cable_install()
            .cables
            .iter()
            .filter_map(|c| Some((self.member_index(MemberId(c.member))?, *c)))
            .collect()
    }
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
