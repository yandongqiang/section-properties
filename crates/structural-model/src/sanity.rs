//! PP4b: result sanity checks (GUI-free, hint level only).
//!
//! Three checks over one solved result:
//!
//! * **Balance** — the solver-exposed applied-load resultant
//!   ([`FrameAnalysisResult3D::applied_resultant`]) against the sum of
//!   the *constrained* reactions (force, and moment about the origin
//!   including the `r × F` term the old AI digest lacked).  Only load
//!   cases and Add combinations carry a resultant; envelope / Abs /
//!   SRSS folds, response spectrum, moving-load envelopes, stages and
//!   cable-nonlinear results report `passed = None` (not checked),
//!   never a fake pass.  Ground springs / devices and prescribed
//!   displacements live in the stiffness, not in the applied load, so
//!   a residual is *expected* in those models and the note says so.
//! * **Magnitude outliers** — per component series (node
//!   displacements / reactions, member end forces), values whose
//!   magnitude exceeds a GUI-editable multiple of the median magnitude
//!   of the non-zero values.  Hint only: a support reaction or a
//!   transfer member can legitimately dwarf its neighbours.
//! * **Adjacency jumps** — member ends sharing a node whose global
//!   end-force component magnitudes differ by more than a
//!   GUI-editable ratio.  Suppressed (each switch GUI-editable) at
//!   supports, at released ends (moment components) and across a
//!   section change, where a jump is legitimate.  Hint only.
//!
//! Nothing here mutates the model or the result; the GUI renders the
//! lists with click-to-locate, the AI layer reads
//! [`crate::external_compare::external_sanity_summary`].

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;

use crate::edit_model::EditModel;
use crate::model_compare::DiffGroup;

/// Sanity-check settings (PP4b).  Stored by the integrator in the
/// project `views` (not written at defaults); every threshold is
/// GUI-editable with a reset.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SanitySettings {
    /// Relative balance-residual tolerance (force and moment sides
    /// separately), same order as the 2D `EquilibriumReport`.
    pub balance_tol: f64,
    /// Flag a component value whose magnitude is at least this
    /// multiple of the series median magnitude (non-zero values).
    pub outlier_ratio: f64,
    /// Minimum non-zero values in a series before outliers are
    /// judged (small series have no meaningful median).
    pub outlier_min_count: usize,
    /// Flag an adjacency pair whose end-force component magnitudes
    /// differ by at least this ratio.
    pub jump_ratio: f64,
    /// Denominator floor (N / N·m) for the jump ratio: pairs whose
    /// smaller magnitude is below it are ignored (near-zero noise).
    pub jump_floor: f64,
    /// Suppress jumps at supported nodes (reaction discontinuity).
    pub suppress_supports: bool,
    /// Suppress moment-component jumps at released member ends.
    pub suppress_releases: bool,
    /// Suppress jumps across a section change (different assigned
    /// section, or section area / inertia differing by > 2×).
    pub suppress_section_change: bool,
}

impl Default for SanitySettings {
    fn default() -> Self {
        Self {
            balance_tol: 1e-6,
            outlier_ratio: 20.0,
            outlier_min_count: 8,
            jump_ratio: 10.0,
            jump_floor: 1.0,
            suppress_supports: true,
            suppress_releases: true,
            suppress_section_change: true,
        }
    }
}

impl SanitySettings {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Sanitised copy (hand-edited project files cannot break the GUI).
    pub fn sanitised(mut self) -> Self {
        let d = Self::default();
        let pos = |v: f64, dv: f64| if v.is_finite() && v > 0.0 { v } else { dv };
        self.balance_tol = pos(self.balance_tol, d.balance_tol);
        self.outlier_ratio = pos(self.outlier_ratio, d.outlier_ratio).max(1.0);
        self.outlier_min_count = self.outlier_min_count.clamp(3, 100_000);
        self.jump_ratio = pos(self.jump_ratio, d.jump_ratio).max(1.0);
        self.jump_floor = if self.jump_floor.is_finite() && self.jump_floor >= 0.0 {
            self.jump_floor
        } else {
            d.jump_floor
        };
        self
    }
}

/// Global-equilibrium balance of one result.
#[derive(Debug, Clone, PartialEq)]
pub struct BalanceReport {
    /// Applied-load resultant `[Fx..Mz]` (moment about the origin),
    /// `None` when the result carries none (see module doc).
    pub applied: Option<[f64; 6]>,
    /// Sum of the constrained reactions, same layout (moment about
    /// the origin, `Σ r × F + M` over constrained DOFs only — free
    /// DOF residuals and spring forces are *not* mixed in).
    pub reaction_resultant: [f64; 6],
    /// `applied + reaction_resultant`; zero in exact equilibrium.
    pub residual: Option<[f64; 6]>,
    /// `|residual force| / max(|applied force|, |reaction force|)`.
    pub rel_force: Option<f64>,
    /// `|residual moment| / max(|applied moment|, |reaction moment|)`.
    pub rel_moment: Option<f64>,
    /// Tolerance the verdict used.
    pub tol: f64,
    /// `Some(true/false)` when checked, `None` when the result has
    /// no applied resultant (not checked — labelled, not hidden).
    pub passed: Option<bool>,
    /// Semantics note for the GUI / AI summary.
    pub note: String,
}

/// Balance check of one result at relative tolerance `tol`.
pub fn balance_check(result: &FrameAnalysisResult3D, tol: f64) -> BalanceReport {
    let tol = if tol.is_finite() && tol > 0.0 {
        tol
    } else {
        SanitySettings::default().balance_tol
    };
    let mut reaction = [0.0f64; 6];
    for &(node, dof) in &result.constrained_dofs {
        let Some(&v) = result.reactions.get(6 * node + dof) else {
            continue;
        };
        if !v.is_finite() {
            continue;
        }
        let (x, y, z) = result
            .node_coords
            .get(node)
            .copied()
            .unwrap_or((0.0, 0.0, 0.0));
        match dof {
            0 => {
                reaction[0] += v;
                reaction[4] += z * v;
                reaction[5] -= y * v;
            }
            1 => {
                reaction[1] += v;
                reaction[3] -= z * v;
                reaction[5] += x * v;
            }
            2 => {
                reaction[2] += v;
                reaction[3] += y * v;
                reaction[4] -= x * v;
            }
            3..=5 => reaction[dof] += v,
            _ => {}
        }
    }
    let Some(applied) = result.applied_resultant else {
        return BalanceReport {
            applied: None,
            reaction_resultant: reaction,
            residual: None,
            rel_force: None,
            rel_moment: None,
            tol,
            passed: None,
            note: "not checked: result carries no applied-load resultant \
                   (envelope/Abs/SRSS combination, response spectrum, \
                   moving-load envelope, construction stage or cable \
                   nonlinear); balance is only defined for load cases \
                   and Add combinations"
                .to_string(),
        };
    };
    let mut residual = [0.0f64; 6];
    for k in 0..6 {
        residual[k] = applied[k] + reaction[k];
    }
    let mag = |a: &[f64; 6], lo: usize| {
        (a[lo] * a[lo] + a[lo + 1] * a[lo + 1] + a[lo + 2] * a[lo + 2]).sqrt()
    };
    let rel = |lo: usize| {
        let denom = mag(&applied, lo).max(mag(&reaction, lo));
        if denom <= 0.0 {
            0.0
        } else {
            mag(&residual, lo) / denom
        }
    };
    let rel_force = rel(0);
    let rel_moment = rel(3);
    let passed = rel_force <= tol && rel_moment <= tol;
    BalanceReport {
        applied: Some(applied),
        reaction_resultant: reaction,
        residual: Some(residual),
        rel_force: Some(rel_force),
        rel_moment: Some(rel_moment),
        tol,
        passed: Some(passed),
        note: if passed {
            "applied resultant balances the constrained reactions \
             (force and moment about the origin)"
                .to_string()
        } else {
            "residual beyond tolerance: check for ground springs/devices \
             or prescribed displacements (in the stiffness, no applied \
             counterpart), rigid-link masters, or a genuine modelling error"
                .to_string()
        },
    }
}

/// One magnitude-outlier hint.
#[derive(Debug, Clone, PartialEq)]
pub struct OutlierHint {
    pub group: DiffGroup,
    /// Node or member id (per `group`).
    pub id: u32,
    /// Component label (`DX`..`RZ`, `FX`..`MZ`, `I Fx` / `J My` …).
    pub component: String,
    pub value: f64,
    /// Median magnitude of the non-zero values of this series.
    pub median_abs: f64,
    /// 90th-percentile magnitude of the series (context for the GUI).
    pub p90_abs: f64,
    /// `|value| / median_abs`.
    pub ratio: f64,
}

const DISP_NAMES: [&str; 6] = ["DX", "DY", "DZ", "RX", "RY", "RZ"];
const REAC_NAMES: [&str; 6] = ["FX", "FY", "FZ", "MX", "MY", "MZ"];
const FORCE_NAMES: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];

fn median(sorted: &[f64]) -> f64 {
    let n = sorted.len();
    if n == 0 {
        0.0
    } else if n % 2 == 1 {
        sorted[n / 2]
    } else {
        0.5 * (sorted[n / 2 - 1] + sorted[n / 2])
    }
}

fn percentile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * q).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

fn outliers_of_series(
    group: DiffGroup,
    component: &str,
    series: &[(u32, f64)],
    settings: &SanitySettings,
    out: &mut Vec<OutlierHint>,
) {
    let nz: Vec<&(u32, f64)> = series
        .iter()
        .filter(|(_, v)| v.is_finite() && *v != 0.0)
        .collect();
    if nz.len() < settings.outlier_min_count {
        return;
    }
    let mut mags: Vec<f64> = nz.iter().map(|(_, v)| v.abs()).collect();
    mags.sort_by(|a, b| a.total_cmp(b));
    let med = median(&mags);
    if med <= 0.0 {
        return;
    }
    let p90 = percentile(&mags, 0.9);
    for (id, v) in nz {
        let ratio = v.abs() / med;
        if ratio >= settings.outlier_ratio {
            out.push(OutlierHint {
                group,
                id: *id,
                component: component.to_string(),
                value: *v,
                median_abs: med,
                p90_abs: p90,
                ratio,
            });
        }
    }
}

/// Magnitude outliers over every displacement / reaction / member
/// end-force component series, worst ratio first.
pub fn magnitude_outliers(
    model: &EditModel,
    result: &FrameAnalysisResult3D,
    settings: &SanitySettings,
) -> Vec<OutlierHint> {
    let s = settings.clone().sanitised();
    let mut out = Vec::new();
    for a in 0..6 {
        let disp: Vec<(u32, f64)> = model
            .nodes()
            .iter()
            .enumerate()
            .filter_map(|(i, n)| result.displacements.get(6 * i + a).map(|&v| (n.id.0, v)))
            .collect();
        outliers_of_series(
            DiffGroup::NodeDisplacement,
            DISP_NAMES[a],
            &disp,
            &s,
            &mut out,
        );
        let reac: Vec<(u32, f64)> = model
            .nodes()
            .iter()
            .enumerate()
            .filter_map(|(i, n)| result.reactions.get(6 * i + a).map(|&v| (n.id.0, v)))
            .collect();
        outliers_of_series(DiffGroup::NodeReaction, REAC_NAMES[a], &reac, &s, &mut out);
    }
    for (part, off) in [("I", 0usize), ("J", 6usize)] {
        for a in 0..6 {
            let series: Vec<(u32, f64)> = model
                .members()
                .iter()
                .enumerate()
                .filter_map(|(i, m)| {
                    result
                        .member_end_forces
                        .get(i)
                        .map(|f| (m.id.0, f[off + a]))
                })
                .collect();
            outliers_of_series(
                DiffGroup::MemberEndForce,
                &format!("{part} {}", FORCE_NAMES[a]),
                &series,
                &s,
                &mut out,
            );
        }
    }
    out.sort_by(|a, b| b.ratio.total_cmp(&a.ratio));
    out
}

/// One adjacency-jump hint: two member ends at a shared node whose
/// global end-force component magnitudes differ sharply.
#[derive(Debug, Clone, PartialEq)]
pub struct JumpHint {
    pub node_id: u32,
    pub member_a: u32,
    pub member_b: u32,
    /// Global component label (`FX`..`MZ`).
    pub component: String,
    /// Global end-force component of `member_a` at the node.
    pub value_a: f64,
    /// Global end-force component of `member_b` at the node.
    pub value_b: f64,
    /// `max(|a|,|b|) / min(|a|,|b|)`.
    pub ratio: f64,
}

fn section_change(a: &crate::edit_model::EditMember, b: &crate::edit_model::EditMember) -> bool {
    if let (Some(x), Some(y)) = (a.section_id, b.section_id)
        && x != y
    {
        return true;
    }
    let ratio = |u: f64, v: f64| {
        if u > 0.0 && v > 0.0 {
            (u / v).max(v / u)
        } else {
            1.0
        }
    };
    ratio(a.section.area(), b.section.area()) > 2.0
        || ratio(a.section.iy(), b.section.iy()) > 2.0
        || ratio(a.section.iz(), b.section.iz()) > 2.0
}

/// Adjacency end-force jumps at shared nodes, worst ratio first.
///
/// End forces are compared in **global** components (local axes of
/// neighbouring members generally differ).  Pairs at a node are
/// examined component by component; see the module doc for the
/// suppression rules.  Concentrated nodal loads and rigid-joint
/// moment distribution can legitimately produce a jump — hint only.
pub fn adjacency_jumps(
    model: &EditModel,
    result: &FrameAnalysisResult3D,
    settings: &SanitySettings,
) -> Vec<JumpHint> {
    let s = settings.clone().sanitised();
    let supported: std::collections::HashSet<u32> =
        model.supports().iter().map(|(id, _)| id.0).collect();
    // node index -> [(member index, end 0=I/1=J)]
    let mut incident: HashMap<usize, Vec<(usize, usize)>> = HashMap::new();
    for (mi, m) in model.members().iter().enumerate() {
        if let Some(i) = model.node_index(m.node_i) {
            incident.entry(i).or_default().push((mi, 0));
        }
        if let Some(j) = model.node_index(m.node_j) {
            incident.entry(j).or_default().push((mi, 1));
        }
    }
    // Global end forces per member (fall back to local on error —
    // geometry is solver-validated, so this is only defensive).
    let global: Vec<[f64; 12]> = (0..model.members().len())
        .map(|mi| {
            result.member_end_forces_global(mi).unwrap_or_else(|_| {
                result
                    .member_end_forces
                    .get(mi)
                    .copied()
                    .unwrap_or([0.0; 12])
            })
        })
        .collect();
    let mut out = Vec::new();
    for (node_idx, ends) in &incident {
        if ends.len() < 2 {
            continue;
        }
        let node_id = model.nodes()[*node_idx].id.0;
        if s.suppress_supports && supported.contains(&node_id) {
            continue;
        }
        for x in 0..ends.len() {
            for y in (x + 1)..ends.len() {
                let (ma, ea) = ends[x];
                let (mb, eb) = ends[y];
                if ma == mb {
                    continue;
                }
                let (mem_a, mem_b) = (&model.members()[ma], &model.members()[mb]);
                if s.suppress_section_change && section_change(mem_a, mem_b) {
                    continue;
                }
                // Rotational releases at the two ends (rx,ry,rz).
                let rel_a = [
                    mem_a.releases[3 * ea],
                    mem_a.releases[3 * ea + 1],
                    mem_a.releases[3 * ea + 2],
                ];
                let rel_b = [
                    mem_b.releases[3 * eb],
                    mem_b.releases[3 * eb + 1],
                    mem_b.releases[3 * eb + 2],
                ];
                for c in 0..6 {
                    if s.suppress_releases
                        && c >= 3
                        && (rel_a.iter().any(|&r| r) || rel_b.iter().any(|&r| r))
                    {
                        continue;
                    }
                    let va = global[ma][6 * ea + c];
                    let vb = global[mb][6 * eb + c];
                    if !va.is_finite() || !vb.is_finite() {
                        continue;
                    }
                    let (hi, lo) = (va.abs().max(vb.abs()), va.abs().min(vb.abs()));
                    if lo <= s.jump_floor {
                        continue;
                    }
                    let ratio = hi / lo;
                    if ratio >= s.jump_ratio {
                        out.push(JumpHint {
                            node_id,
                            member_a: mem_a.id.0,
                            member_b: mem_b.id.0,
                            component: REAC_NAMES[c].to_string(),
                            value_a: va,
                            value_b: vb,
                            ratio,
                        });
                    }
                }
            }
        }
    }
    out.sort_by(|a, b| b.ratio.total_cmp(&a.ratio));
    out
}

/// All sanity checks of one result.
#[derive(Debug, Clone, PartialEq)]
pub struct SanityReport {
    pub balance: BalanceReport,
    pub outliers: Vec<OutlierHint>,
    pub jumps: Vec<JumpHint>,
}

/// Run balance + outliers + jumps with one settings set.
pub fn sanity_check(
    model: &EditModel,
    result: &FrameAnalysisResult3D,
    settings: &SanitySettings,
) -> SanityReport {
    let s = settings.clone().sanitised();
    SanityReport {
        balance: balance_check(result, s.balance_tol),
        outliers: magnitude_outliers(model, result, &s),
        jumps: adjacency_jumps(model, result, &s),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::SupportSpec;

    fn result_with(
        disp: Vec<f64>,
        reac: Vec<f64>,
        forces: Vec<[f64; 12]>,
    ) -> FrameAnalysisResult3D {
        let mut r = FrameAnalysisResult3D::default();
        r.displacements = disp;
        r.reactions = reac;
        r.member_end_forces = forces;
        r
    }

    /// Chain of `n` collinear members along +X (nodes 0..=n).
    fn chain(n: usize) -> EditModel {
        let mut m = EditModel::new();
        let mut prev = m.add_node(0.0, 0.0, 0.0).unwrap();
        for i in 1..=n {
            let node = m.add_node(i as f64 * 5.0, 0.0, 0.0).unwrap();
            m.add_member(prev, node).unwrap();
            prev = node;
        }
        m
    }

    #[test]
    fn balance_pass_and_fail() {
        // Cantilever tip load Fz=-1000 at x=5: applied M_y = -5*(-1000)
        // with sign r x F = (0, 5000, 0)... r=(5,0,0), F=(0,0,-1000):
        // My = z*Fx - x*Fz = 5000.  Reaction at origin balances.
        let mut r = result_with(vec![0.0; 12], vec![0.0; 12], vec![]);
        r.node_coords = vec![(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)];
        r.constrained_dofs = (0..6).map(|d| (0, d)).collect();
        r.reactions[2] = 1000.0;
        r.reactions[4] = -5000.0;
        r.applied_resultant = Some([0.0, 0.0, -1000.0, 0.0, 5000.0, 0.0]);
        let b = balance_check(&r, 1e-6);
        assert_eq!(b.passed, Some(true), "{b:?}");
        assert!(b.rel_force.unwrap() < 1e-12 && b.rel_moment.unwrap() < 1e-12);
        // Reaction 10 % short -> fail, residual visible.
        r.reactions[2] = 900.0;
        let b = balance_check(&r, 1e-6);
        assert_eq!(b.passed, Some(false));
        assert!((b.residual.unwrap()[2] + 100.0).abs() < 1e-9);
        assert!(b.rel_force.unwrap() > 0.09);
        // No resultant -> not checked, never a fake pass.
        r.applied_resultant = None;
        let b = balance_check(&r, 1e-6);
        assert_eq!(b.passed, None);
        assert!(b.note.contains("not checked"));
        // Free-DOF reaction values must not pollute the sum.
        r.applied_resultant = Some([0.0, 0.0, -1000.0, 0.0, 5000.0, 0.0]);
        r.reactions[2] = 1000.0;
        r.reactions[6 + 2] = 777.0; // free node residual (spring etc.)
        let b = balance_check(&r, 1e-6);
        assert_eq!(b.passed, Some(true), "{b:?}");
    }

    #[test]
    fn outlier_detection() {
        let model = chain(12);
        // DZ ~ -1 mm everywhere, node 7 at -500 mm.
        let mut disp = vec![0.0; 13 * 6];
        for i in 0..13 {
            disp[6 * i + 2] = -0.001;
        }
        disp[6 * 7 + 2] = -0.5;
        let r = result_with(disp, vec![0.0; 13 * 6], vec![[0.0; 12]; 12]);
        let hints = magnitude_outliers(&model, &r, &SanitySettings::default());
        assert_eq!(hints.len(), 1, "{hints:?}");
        assert_eq!(hints[0].id, 7);
        assert_eq!(hints[0].component, "DZ");
        assert!((hints[0].ratio - 500.0).abs() < 1e-9);
        // Raising the threshold above the ratio clears it.
        let s = SanitySettings {
            outlier_ratio: 1000.0,
            ..Default::default()
        };
        assert!(magnitude_outliers(&model, &r, &s).is_empty());
    }

    #[test]
    fn jump_detection_and_suppression() {
        let mut model = chain(2);
        // Member 0 J-end My=100, member 1 I-end My=10000 (local; both
        // members along +X with the same ref vec, global My tracks it).
        let mut f0 = [0.0; 12];
        f0[6 + 4] = 100.0;
        let mut f1 = [0.0; 12];
        f1[4] = 10_000.0;
        let mut r = result_with(vec![0.0; 18], vec![0.0; 18], vec![f0, f1]);
        r.node_coords = vec![(0.0, 0.0, 0.0), (5.0, 0.0, 0.0), (10.0, 0.0, 0.0)];
        r.member_nodes = vec![(0, 1), (1, 2)];
        r.member_ref_vecs = vec![[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]];
        r.n_nodes = 3;
        r.n_members = 2;
        let hints = adjacency_jumps(&model, &r, &SanitySettings::default());
        assert_eq!(hints.len(), 1, "{hints:?}");
        assert_eq!(hints[0].node_id, 1);
        assert!((hints[0].ratio - 100.0).abs() < 1e-9);
        // Support at the shared node suppresses it.
        let node1 = model.nodes()[1].id;
        model.set_support(node1, SupportSpec::fixed()).unwrap();
        assert!(adjacency_jumps(&model, &r, &SanitySettings::default()).is_empty());
        let s = SanitySettings {
            suppress_supports: false,
            ..Default::default()
        };
        assert_eq!(adjacency_jumps(&model, &r, &s).len(), 1);
    }

    #[test]
    fn jump_suppressed_at_release() {
        let mut model = chain(2);
        let mut f0 = [0.0; 12];
        f0[6 + 4] = 100.0;
        let mut f1 = [0.0; 12];
        f1[4] = 10_000.0;
        let mut r = result_with(vec![0.0; 18], vec![0.0; 18], vec![f0, f1]);
        r.node_coords = vec![(0.0, 0.0, 0.0), (5.0, 0.0, 0.0), (10.0, 0.0, 0.0)];
        r.member_nodes = vec![(0, 1), (1, 2)];
        r.member_ref_vecs = vec![[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]];
        // Release ry at member 1 I end.
        let mid = model.members()[1].id;
        model
            .set_member_releases(mid, [false, true, false, false, false, false])
            .unwrap();
        assert!(adjacency_jumps(&model, &r, &SanitySettings::default()).is_empty());
    }

    #[test]
    fn combine_resultant_propagation() {
        use crate::app_state::{AnalysisResult, CaseResult};
        use crate::edit_model::{ComboTerm, LoadCaseId};
        use crate::loads::ComboKind;
        let case = |id: u32, resultant: Option<[f64; 6]>| {
            let mut r = result_with(vec![0.0; 6], vec![0.0; 6], vec![]);
            r.applied_resultant = resultant;
            CaseResult {
                case: LoadCaseId(id),
                name: format!("C{id}"),
                result: r,
            }
        };
        let cases = vec![
            case(0, Some([0.0, 0.0, -100.0, 0.0, 500.0, 0.0])),
            case(1, Some([10.0, 0.0, -50.0, 0.0, 100.0, 0.0])),
            case(2, None),
        ];
        let terms = vec![
            ComboTerm {
                case: LoadCaseId(0),
                factor: 1.4,
            },
            ComboTerm {
                case: LoadCaseId(1),
                factor: 0.5,
            },
        ];
        // Add: factor-weighted sum.
        let out = AnalysisResult::combine(&cases, &terms).unwrap();
        assert_eq!(
            out.applied_resultant,
            Some([5.0, 0.0, -165.0, 0.0, 750.0, 0.0])
        );
        // combine_kind Add with sub-combinations absent = same.
        let out = AnalysisResult::combine_kind(&cases, &[], &terms, &[], ComboKind::Add).unwrap();
        assert_eq!(out.applied_resultant.unwrap()[2], -165.0);
        // Envelope / SRSS folds: no resultant.
        for kind in [ComboKind::EnvelopeMax, ComboKind::Abs, ComboKind::Srss] {
            let out = AnalysisResult::combine_kind(&cases, &[], &terms, &[], kind).unwrap();
            assert_eq!(out.applied_resultant, None, "{kind:?}");
        }
        // A term without a resultant poisons the Add sum.
        let terms2 = vec![
            ComboTerm {
                case: LoadCaseId(0),
                factor: 1.0,
            },
            ComboTerm {
                case: LoadCaseId(2),
                factor: 1.0,
            },
        ];
        let out = AnalysisResult::combine(&cases, &terms2).unwrap();
        assert_eq!(out.applied_resultant, None);
    }

    #[test]
    fn settings_serde_and_sanitise() {
        let s = SanitySettings {
            balance_tol: 1e-4,
            ..Default::default()
        };
        let json = serde_json::to_string(&s).unwrap();
        let back: SanitySettings = serde_json::from_str(&json).unwrap();
        assert_eq!(back, s);
        let old: SanitySettings = serde_json::from_str("{}").unwrap();
        assert!(old.is_default());
        let bad = SanitySettings {
            balance_tol: -1.0,
            outlier_ratio: f64::NAN,
            jump_floor: -5.0,
            ..Default::default()
        }
        .sanitised();
        assert_eq!(bad.balance_tol, SanitySettings::default().balance_tol);
        assert_eq!(bad.outlier_ratio, SanitySettings::default().outlier_ratio);
        assert_eq!(bad.jump_floor, SanitySettings::default().jump_floor);
    }
}
