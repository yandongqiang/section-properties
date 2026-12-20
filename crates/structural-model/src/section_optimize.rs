//! F4 section optimisation （截面优化）: discrete iterative resizing
//! of steel members to a target governing ratio.
//!
//! Members are grouped by their current section; each iteration
//! re-analyses a clone of the model and runs the GB 50017 steel
//! design check, then moves each group to the smallest candidate
//! section (from the model's section library, sorted by area)
//! whose area-scaling prediction meets the target ratio.  The
//! result is a *proposal* — applying it is a separate confirmed
//! GUI action with one undo step.  Partial: steel only, ratio
//! prediction by area power law (exponent GUI-editable), no
//! discrete catalogue beyond the model's own sections, no
//! deflection/period constraints.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

use crate::app_state::{SolverBackend, compute_analysis};
use crate::edit_model::{EditModel, MemberId};
use crate::properties::SectionId;
use nx_i18n::trf;

/// Optimiser settings (persisted in `LoadsData::optimize`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct OptimizeSettings {
    /// Target governing ratio (≤ 1).
    pub target_ratio: f64,
    pub max_iterations: u32,
    /// Ratio ∝ (A_old / A_new)^exponent prediction exponent.
    pub exponent: f64,
    /// Candidate section ids (empty = whole section library).
    pub candidate_ids: Vec<u32>,
}

impl Default for OptimizeSettings {
    fn default() -> Self {
        Self {
            target_ratio: 0.9,
            max_iterations: 8,
            exponent: 1.0,
            candidate_ids: Vec::new(),
        }
    }
}

impl OptimizeSettings {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
}

/// One group of the proposal (members sharing a section).
#[derive(Debug, Clone, PartialEq)]
pub struct OptimizeGroupRow {
    pub member_ids: Vec<u32>,
    pub from_section: u32,
    pub from_name: String,
    pub to_section: u32,
    pub to_name: String,
    pub ratio_before: f64,
    pub ratio_after: f64,
    pub weight_before_kg: f64,
    pub weight_after_kg: f64,
}

/// Optimisation proposal (not yet applied).
#[derive(Debug, Clone, PartialEq)]
pub struct OptimizeProposal {
    pub groups: Vec<OptimizeGroupRow>,
    pub iterations: usize,
    pub converged: bool,
    pub max_ratio_before: f64,
    pub max_ratio_after: f64,
    pub weight_before_kg: f64,
    pub weight_after_kg: f64,
    pub warnings: Vec<String>,
}

impl OptimizeProposal {
    pub fn summary(&self) -> String {
        trf!(
            "Section optimisation: {} group(s), max ratio {:.3} → {:.3}, weight {:.0} → {:.0} kg ({} iteration(s){})",
            "截面优化：{} 组，最大应力比 {:.3} → {:.3}，重量 {:.0} → {:.0} kg（{} 次迭代{}）",
            self.groups.len(),
            self.max_ratio_before,
            self.max_ratio_after,
            self.weight_before_kg,
            self.weight_after_kg,
            self.iterations,
            if self.converged {
                ""
            } else {
                "，未收敛到目标"
            }
        )
    }
}

const STEEL_DENSITY: f64 = 7850.0;

fn evaluate(model: &EditModel) -> Result<(HashMap<u32, f64>, f64), String> {
    let an = compute_analysis(model, SolverBackend::Auto)?;
    let res = crate::steel_design::run(model, &an)?;
    let ratios = res.member_ratios();
    let max = ratios.values().copied().fold(0.0, f64::max);
    Ok((ratios, max))
}

fn group_weight(model: &EditModel, members: &[u32], section: SectionId) -> f64 {
    let area = model
        .sections()
        .iter()
        .find(|s| s.id == section)
        .map(|s| s.values.area)
        .unwrap_or(0.0);
    members
        .iter()
        .map(|&id| model.member_length(MemberId(id)).unwrap_or(0.0))
        .sum::<f64>()
        * area
        * STEEL_DENSITY
}

/// Run the optimiser on a clone; the input model is untouched.
pub fn optimize_sections(
    model: &EditModel,
    s: &OptimizeSettings,
) -> Result<OptimizeProposal, String> {
    let target = s.target_ratio.clamp(0.1, 1.0);
    let exponent = s.exponent.clamp(0.2, 3.0);
    // Candidate sections sorted by area.
    let mut candidates: Vec<(SectionId, String, f64)> = model
        .sections()
        .iter()
        .filter(|sec| s.candidate_ids.is_empty() || s.candidate_ids.contains(&sec.id.0))
        .filter(|sec| sec.values.area > 0.0)
        .map(|sec| (sec.id, sec.name.clone(), sec.values.area))
        .collect();
    candidates.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));
    if candidates.is_empty() {
        return Err(trf!(
            "no candidate sections in the section library",
            "截面库中没有候选截面"
        ));
    }
    // Groups by current section (only members with a section).
    let mut groups: Vec<(SectionId, Vec<u32>)> = Vec::new();
    for m in model.members() {
        let Some(sec) = m.section_id else { continue };
        match groups.iter_mut().find(|(g, _)| *g == sec) {
            Some((_, ids)) => ids.push(m.id.0),
            None => groups.push((sec, vec![m.id.0])),
        }
    }
    if groups.is_empty() {
        return Err(trf!(
            "no members with an assigned section",
            "没有已赋截面的单元"
        ));
    }
    let mut warnings = vec![trf!(
        "steel members only; ratio prediction by area power law; proposal only until applied (partial)",
        "仅钢构件；应力比按面积幂律预测；应用前仅为建议（partial）"
    )];
    let mut work = model.clone();
    let (ratios0, max0) = evaluate(&work)?;
    let group_ratio = |ratios: &HashMap<u32, f64>, ids: &[u32]| {
        ids.iter()
            .map(|id| ratios.get(id).copied().unwrap_or(0.0))
            .fold(0.0, f64::max)
    };
    let mut current: Vec<SectionId> = groups.iter().map(|(sec, _)| *sec).collect();
    // (sections, ratios, max ratio, weight) of the best state seen.
    type BestState = (Vec<SectionId>, HashMap<u32, f64>, f64, f64);
    let mut best: Option<BestState> = None;
    let mut iterations = 0usize;
    let mut converged = false;
    for it in 0..s.max_iterations.max(1) as usize {
        iterations = it + 1;
        let (ratios, max_ratio) = if it == 0 {
            (ratios0.clone(), max0)
        } else {
            evaluate(&work)?
        };
        let weight: f64 = groups
            .iter()
            .zip(&current)
            .map(|((_, ids), sec)| group_weight(model, ids, *sec))
            .sum();
        let feasible = max_ratio <= target * 1.02;
        let better = match &best {
            None => true,
            Some((_, _, bmax, bweight)) => {
                let bfeasible = *bmax <= target * 1.02;
                match (feasible, bfeasible) {
                    (true, false) => true,
                    (false, true) => false,
                    (true, true) => weight < *bweight,
                    (false, false) => max_ratio < *bmax,
                }
            }
        };
        if better {
            best = Some((current.clone(), ratios.clone(), max_ratio, weight));
        }
        // Propose next sections.
        let mut changed = false;
        let mut next = current.clone();
        for (gi, (_, ids)) in groups.iter().enumerate() {
            let ratio = group_ratio(&ratios, ids);
            let cur_area = candidates
                .iter()
                .find(|(id, _, _)| *id == current[gi])
                .map(|c| c.2)
                .unwrap_or_else(|| {
                    model
                        .sections()
                        .iter()
                        .find(|sec| sec.id == current[gi])
                        .map(|sec| sec.values.area)
                        .unwrap_or(0.0)
                });
            if cur_area <= 0.0 || ratio <= 0.0 {
                continue;
            }
            // Smallest candidate predicted to meet the target.
            let pick = candidates
                .iter()
                .find(|(_, _, area)| ratio * (cur_area / area).powf(exponent) <= target);
            let pick = match pick {
                Some(c) => c.0,
                None => candidates.last().unwrap().0,
            };
            if pick != current[gi] {
                next[gi] = pick;
                changed = true;
            }
        }
        if !changed {
            converged = max_ratio <= target * 1.02;
            break;
        }
        for (gi, (_, ids)) in groups.iter().enumerate() {
            if next[gi] != current[gi] {
                let member_ids: Vec<MemberId> = ids.iter().map(|&id| MemberId(id)).collect();
                work.assign_properties(&member_ids, None, Some(next[gi]))
                    .map_err(|e| e.message())?;
            }
        }
        current = next;
        if it + 1 == s.max_iterations.max(1) as usize {
            // Evaluate the final state too.
            let (ratios, max_ratio) = evaluate(&work)?;
            let weight: f64 = groups
                .iter()
                .zip(&current)
                .map(|((_, ids), sec)| group_weight(model, ids, *sec))
                .sum();
            let feasible = max_ratio <= target * 1.02;
            let better = match &best {
                None => true,
                Some((_, _, bmax, bweight)) => {
                    let bfeasible = *bmax <= target * 1.02;
                    match (feasible, bfeasible) {
                        (true, false) => true,
                        (false, true) => false,
                        (true, true) => weight < *bweight,
                        (false, false) => max_ratio < *bmax,
                    }
                }
            };
            if better {
                best = Some((current.clone(), ratios, max_ratio, weight));
            }
            converged = feasible;
        }
    }
    let (best_secs, best_ratios, max_after, weight_after) = best.expect("at least one evaluation");
    if !converged && max_after > target * 1.02 {
        warnings.push(trf!(
            "target ratio {:.3} not reached (best {:.3}) — add larger candidate sections or raise the target",
            "未达到目标应力比 {:.3}（最好 {:.3}）——请增加更大候选截面或提高目标",
            target,
            max_after
        ));
    }
    let name_of = |id: SectionId| {
        model
            .sections()
            .iter()
            .find(|s| s.id == id)
            .map(|s| s.name.clone())
            .unwrap_or_default()
    };
    let rows: Vec<OptimizeGroupRow> = groups
        .iter()
        .zip(&best_secs)
        .map(|((from, ids), to)| OptimizeGroupRow {
            member_ids: ids.clone(),
            from_section: from.0,
            from_name: name_of(*from),
            to_section: to.0,
            to_name: name_of(*to),
            ratio_before: group_ratio(&ratios0, ids),
            ratio_after: group_ratio(&best_ratios, ids),
            weight_before_kg: group_weight(model, ids, *from),
            weight_after_kg: group_weight(model, ids, *to),
        })
        .collect();
    Ok(OptimizeProposal {
        weight_before_kg: rows.iter().map(|r| r.weight_before_kg).sum(),
        weight_after_kg: weight_after,
        groups: rows,
        iterations,
        converged,
        max_ratio_before: max0,
        max_ratio_after: max_after,
        warnings,
    })
}

/// Apply a proposal to the model (caller wraps in one undo step).
pub fn apply_proposal(model: &mut EditModel, p: &OptimizeProposal) -> Result<usize, String> {
    let mut changed = 0usize;
    for g in &p.groups {
        if g.from_section != g.to_section {
            let ids: Vec<MemberId> = g.member_ids.iter().map(|&id| MemberId(id)).collect();
            model
                .assign_properties(&ids, None, Some(SectionId(g.to_section)))
                .map_err(|e| e.message())?;
            changed += ids.len();
        }
    }
    Ok(changed)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::properties::{SectionShape, UserShape};

    #[test]
    fn optimizer_reduces_or_keeps_weight_and_meets_target() {
        let mut m = crate::steel_design::steel_demo_frame();
        // Candidate library: a ladder of H sections around the demo's.
        for (name, h, b, tw, tf) in [
            ("H250x150x6x9", 0.25, 0.15, 0.006, 0.009),
            ("H300x150x6.5x9", 0.30, 0.15, 0.0065, 0.009),
            ("H350x175x7x11", 0.35, 0.175, 0.007, 0.011),
            ("H450x200x9x14", 0.45, 0.20, 0.009, 0.014),
            ("H550x220x10x16", 0.55, 0.22, 0.010, 0.016),
            ("H650x250x12x18", 0.65, 0.25, 0.012, 0.018),
        ] {
            m.add_section(name, SectionShape::User(UserShape::I { h, b, tw, tf }))
                .unwrap();
        }
        let p = optimize_sections(&m, &OptimizeSettings::default()).unwrap();
        assert!(!p.groups.is_empty());
        assert!(p.max_ratio_before > 0.0);
        // Either feasible at target, or no heavier than needed and
        // no worse than the starting point.
        assert!(
            p.max_ratio_after <= 0.92 || p.max_ratio_after <= p.max_ratio_before,
            "before {} after {}",
            p.max_ratio_before,
            p.max_ratio_after
        );
        if p.max_ratio_before <= 0.9 {
            assert!(p.weight_after_kg <= p.weight_before_kg + 1.0);
        }
        // Applying changes only section assignments.
        let mut m2 = m.clone();
        let changed = apply_proposal(&mut m2, &p).unwrap();
        let expect: usize = p
            .groups
            .iter()
            .filter(|g| g.from_section != g.to_section)
            .map(|g| g.member_ids.len())
            .sum();
        assert_eq!(changed, expect);
    }
}
