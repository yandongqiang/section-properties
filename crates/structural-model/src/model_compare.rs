//! PP4a: dual-model comparison (GUI-free).
//!
//! A second (reference) `.saproject` model is loaded read-only and
//! solved in memory — project files store no results, so both models'
//! results live only in memory and the comparison session is never
//! saved (only the reference path + case mapping + tolerances persist,
//! in `views.compare`).  Entities match by `(kind, id)`; results are
//! stored by array index, so each side builds its own id → index map
//! before any diff (storage order may differ even with equal id sets).
//!
//! Semantics (locked in the PP4 scope check, 2026-12-21):
//!
//! * Only load cases and combinations diff (envelope combinations
//!   diff max side against max side, min against min); response
//!   spectrum / moving / construction-stage results are deferred and
//!   labelled partial in the UI.  Plate / solid nodal-averaged fields
//!   exist only for cases and Add combinations (the envelope fold
//!   clears them), so those fields come out NaN there — reported, not
//!   hidden.
//! * Unmatched entities are listed per kind, never silently dropped;
//!   same-id nodes whose coordinates differ beyond the (GUI-editable)
//!   tolerance are warned about.  No coordinate / topology fallback
//!   matching in this round.
//! * Every row carries the absolute difference and the relative
//!   difference `100·(current − reference) / max(|reference|, floor)`,
//!   the floor GUI-editable per quantity family so near-zero reference
//!   values cannot explode the percentage.
//! * The diff cloud is a nodal field in current-model node order
//!   (NaN = unmatched / no value), injected into the renderer as a
//!   custom field; its legend defaults to vertical on the right with a
//!   symmetric ± range and magenta out-of-range (PP1 legend machinery).

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;

use crate::app_state::AnalysisResult;
use crate::edit_model::EditModel;

/// Legend key of the diff cloud (per-key default: symmetric ±,
/// magenta out-of-range, vertical right — see the GUI `legend_for`).
pub const COMPARE_LEGEND_KEY: &str = "compare:diff";

/// One persisted case/combination mapping row (by name, so it
/// survives id renumbering; `kind` is `case` / `combo` / `combo_min`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CaseMapEntry {
    pub kind: String,
    pub current: String,
    pub reference: String,
}

/// Dual-model comparison settings (PP4a), stored in the project file
/// (`views.compare`); not written at defaults, older files load with
/// defaults.  Every value is GUI-editable with a reset.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CompareSettings {
    /// Reference `.saproject` path (reloaded + re-solved on demand;
    /// results and diffs are never stored).
    pub reference_path: String,
    /// Same-id node coordinate tolerance (m): beyond it the pair is
    /// warned about (still diffed — the warning is the point).
    pub coord_tol: f64,
    /// Relative-difference denominator floor for displacements /
    /// rotations (m / rad).
    pub rel_floor_disp: f64,
    /// Relative-difference denominator floor for forces / moments
    /// (N / N·m).
    pub rel_floor_force: f64,
    /// Manual case/combination mapping overrides (by name).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub case_map: Vec<CaseMapEntry>,
}

impl Default for CompareSettings {
    fn default() -> Self {
        Self {
            reference_path: String::new(),
            coord_tol: 0.001,
            rel_floor_disp: 1e-6,
            rel_floor_force: 1.0,
            case_map: Vec::new(),
        }
    }
}

impl CompareSettings {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Sanitised copy (hand-edited project files cannot break the GUI).
    pub fn sanitised(mut self) -> Self {
        let d = Self::default();
        let pos = |v: f64, dv: f64| {
            if v.is_finite() && v >= 0.0 { v } else { dv }
        };
        self.coord_tol = pos(self.coord_tol, d.coord_tol);
        self.rel_floor_disp = pos(self.rel_floor_disp, d.rel_floor_disp);
        self.rel_floor_force = pos(self.rel_floor_force, d.rel_floor_force);
        self.case_map
            .retain(|e| !e.current.trim().is_empty() && !e.reference.trim().is_empty());
        self
    }
}

/// Which stored result a comparison side picks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DiffKind {
    Case,
    Combination,
    CombinationMin,
}

impl DiffKind {
    pub fn tag(self) -> &'static str {
        match self {
            DiffKind::Case => "case",
            DiffKind::Combination => "combo",
            DiffKind::CombinationMin => "combo_min",
        }
    }
    pub fn from_tag(s: &str) -> Option<Self> {
        match s {
            "case" => Some(DiffKind::Case),
            "combo" => Some(DiffKind::Combination),
            "combo_min" => Some(DiffKind::CombinationMin),
            _ => None,
        }
    }
    /// Short display tag (`ST` / `CB` / `CB min`, as in result tables).
    pub fn kind_tag(self) -> &'static str {
        match self {
            DiffKind::Case => "ST",
            DiffKind::Combination => "CB",
            DiffKind::CombinationMin => "CB min",
        }
    }
}

/// One diffable result of one model (case or combination side).
#[derive(Debug, Clone, PartialEq)]
pub struct ResultChoice {
    pub kind: DiffKind,
    pub id: u32,
    pub name: String,
}

impl ResultChoice {
    pub fn label(&self) -> String {
        format!("{} {}", self.kind.kind_tag(), self.name)
    }
}

/// Every diffable result of an analysis: cases, then combinations
/// (min side right after its max side when present).
pub fn result_choices(an: &AnalysisResult) -> Vec<ResultChoice> {
    let mut out = Vec::new();
    for c in &an.cases {
        out.push(ResultChoice {
            kind: DiffKind::Case,
            id: c.case.0,
            name: c.name.clone(),
        });
    }
    for c in &an.combinations {
        out.push(ResultChoice {
            kind: DiffKind::Combination,
            id: c.combination.0,
            name: c.name.clone(),
        });
        if c.min.is_some() {
            out.push(ResultChoice {
                kind: DiffKind::CombinationMin,
                id: c.combination.0,
                name: c.name.clone(),
            });
        }
    }
    out
}

/// The stored result behind a choice.
pub fn result_of<'a>(
    an: &'a AnalysisResult,
    choice: &ResultChoice,
) -> Option<&'a FrameAnalysisResult3D> {
    match choice.kind {
        DiffKind::Case => an
            .cases
            .iter()
            .find(|c| c.case.0 == choice.id)
            .map(|c| &c.result),
        DiffKind::Combination => an
            .combinations
            .iter()
            .find(|c| c.combination.0 == choice.id)
            .map(|c| &c.result),
        DiffKind::CombinationMin => an
            .combinations
            .iter()
            .find(|c| c.combination.0 == choice.id)
            .and_then(|c| c.min.as_ref()),
    }
}

/// Match every current choice to a reference choice: a persisted
/// manual mapping (by kind + name) wins, then same kind + same name,
/// then same kind + same id.  `None` = unmatched (reported in the UI,
/// never silently paired).
pub fn auto_match(
    current: &[ResultChoice],
    reference: &[ResultChoice],
    saved: &[CaseMapEntry],
) -> Vec<Option<ResultChoice>> {
    current
        .iter()
        .map(|c| {
            let same_kind = |r: &&ResultChoice| r.kind == c.kind;
            if let Some(e) = saved
                .iter()
                .find(|e| e.kind == c.kind.tag() && e.current == c.name)
                && let Some(r) = reference
                    .iter()
                    .find(|r| same_kind(r) && r.name == e.reference)
            {
                return Some(r.clone());
            }
            reference
                .iter()
                .find(|r| same_kind(r) && r.name == c.name)
                .or_else(|| reference.iter().find(|r| same_kind(r) && r.id == c.id))
                .cloned()
        })
        .collect()
}

/// Entity kinds matched by id (independent id spaces — the kind is
/// part of the key).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityKind {
    Node,
    Member,
    Plate,
    Solid,
}

impl EntityKind {
    pub const ALL: [EntityKind; 4] = [
        EntityKind::Node,
        EntityKind::Member,
        EntityKind::Plate,
        EntityKind::Solid,
    ];
    pub fn label(self) -> &'static str {
        match self {
            EntityKind::Node => "Node",
            EntityKind::Member => "Element",
            EntityKind::Plate => "Plate",
            EntityKind::Solid => "Solid",
        }
    }
}

/// Id matching of one entity kind between the two models.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct KindMapping {
    /// `(id, current index, reference index)` in current order.
    pub matched: Vec<(u32, usize, usize)>,
    /// Ids only in the current model (current order).
    pub only_current: Vec<u32>,
    /// Ids only in the reference model (reference order).
    pub only_reference: Vec<u32>,
}

fn map_ids(current: &[u32], reference: &[u32]) -> KindMapping {
    let ref_index: HashMap<u32, usize> = reference
        .iter()
        .enumerate()
        .map(|(i, &id)| (id, i))
        .collect();
    let cur_ids: std::collections::HashSet<u32> = current.iter().copied().collect();
    let mut m = KindMapping::default();
    for (i, &id) in current.iter().enumerate() {
        match ref_index.get(&id) {
            Some(&j) => m.matched.push((id, i, j)),
            None => m.only_current.push(id),
        }
    }
    for &id in reference {
        if !cur_ids.contains(&id) {
            m.only_reference.push(id);
        }
    }
    m
}

/// Full id mapping + same-id node coordinate warnings.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct IdMapping {
    pub nodes: KindMapping,
    pub members: KindMapping,
    pub plates: KindMapping,
    pub solids: KindMapping,
    /// `(node id, distance m)` beyond the tolerance, worst first.
    pub coord_mismatch: Vec<(u32, f64)>,
}

impl IdMapping {
    pub fn kind(&self, k: EntityKind) -> &KindMapping {
        match k {
            EntityKind::Node => &self.nodes,
            EntityKind::Member => &self.members,
            EntityKind::Plate => &self.plates,
            EntityKind::Solid => &self.solids,
        }
    }
}

/// Build the id mapping of two models (coordinate tolerance in m).
pub fn build_mapping(current: &EditModel, reference: &EditModel, coord_tol: f64) -> IdMapping {
    let ids = |v: Vec<u32>| v;
    let nodes = map_ids(
        &ids(current.nodes().iter().map(|n| n.id.0).collect()),
        &reference.nodes().iter().map(|n| n.id.0).collect::<Vec<_>>(),
    );
    let mut coord_mismatch: Vec<(u32, f64)> = nodes
        .matched
        .iter()
        .filter_map(|&(id, i, j)| {
            let a = &current.nodes()[i];
            let b = &reference.nodes()[j];
            let d = ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt();
            (d > coord_tol).then_some((id, d))
        })
        .collect();
    coord_mismatch.sort_by(|a, b| b.1.total_cmp(&a.1));
    IdMapping {
        members: map_ids(
            &current.members().iter().map(|m| m.id.0).collect::<Vec<_>>(),
            &reference
                .members()
                .iter()
                .map(|m| m.id.0)
                .collect::<Vec<_>>(),
        ),
        plates: map_ids(
            &current
                .plates()
                .plates
                .iter()
                .map(|p| p.id)
                .collect::<Vec<_>>(),
            &reference
                .plates()
                .plates
                .iter()
                .map(|p| p.id)
                .collect::<Vec<_>>(),
        ),
        solids: map_ids(
            &current
                .solids()
                .solids
                .iter()
                .map(|s| s.id)
                .collect::<Vec<_>>(),
            &reference
                .solids()
                .solids
                .iter()
                .map(|s| s.id)
                .collect::<Vec<_>>(),
        ),
        nodes,
        coord_mismatch,
    }
}

/// Row groups of the diff table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiffGroup {
    NodeDisplacement,
    NodeReaction,
    MemberEndForce,
}

impl DiffGroup {
    pub const ALL: [DiffGroup; 3] = [
        DiffGroup::NodeDisplacement,
        DiffGroup::NodeReaction,
        DiffGroup::MemberEndForce,
    ];
    pub fn label(self) -> &'static str {
        match self {
            DiffGroup::NodeDisplacement => "Node displacements",
            DiffGroup::NodeReaction => "Node reactions",
            DiffGroup::MemberEndForce => "Element end forces",
        }
    }
}

/// One component difference (SI, unrounded).
#[derive(Debug, Clone, PartialEq)]
pub struct DiffRow {
    pub group: DiffGroup,
    pub id: u32,
    pub component: String,
    pub current: f64,
    pub reference: f64,
    /// `current − reference`.
    pub abs_diff: f64,
    /// `100·(current − reference) / max(|reference|, floor)` (%).
    pub rel_pct: f64,
}

/// Worst row of one group (by |relative %|, then |absolute|).
#[derive(Debug, Clone, PartialEq)]
pub struct GroupSummary {
    pub group: DiffGroup,
    pub n_rows: usize,
    pub max_abs: Option<DiffRow>,
    pub max_rel: Option<DiffRow>,
}

/// A computed comparison of one current result against one reference
/// result.
#[derive(Debug, Clone, PartialEq)]
pub struct DiffReport {
    pub mapping: IdMapping,
    pub rows: Vec<DiffRow>,
}

impl DiffReport {
    pub fn summary(&self, group: DiffGroup) -> GroupSummary {
        let rows: Vec<&DiffRow> = self.rows.iter().filter(|r| r.group == group).collect();
        let worst = |key: &dyn Fn(&DiffRow) -> f64| {
            rows.iter()
                .max_by(|a, b| key(a).total_cmp(&key(b)))
                .map(|r| (*r).clone())
        };
        GroupSummary {
            group,
            n_rows: rows.len(),
            max_abs: worst(&|r| r.abs_diff.abs()),
            max_rel: worst(&|r| r.rel_pct.abs()),
        }
    }

    /// Rows sorted by |relative %| descending (the dialog's top list).
    pub fn top_by_rel(&self, n: usize) -> Vec<&DiffRow> {
        let mut rows: Vec<&DiffRow> = self.rows.iter().collect();
        rows.sort_by(|a, b| {
            b.rel_pct
                .abs()
                .total_cmp(&a.rel_pct.abs())
                .then_with(|| b.abs_diff.abs().total_cmp(&a.abs_diff.abs()))
        });
        rows.truncate(n);
        rows
    }
}

fn rel_pct(current: f64, reference: f64, floor: f64) -> f64 {
    100.0 * (current - reference) / reference.abs().max(floor.abs()).max(1e-300)
}

const DISP_NAMES: [&str; 6] = ["DX", "DY", "DZ", "RX", "RY", "RZ"];
const REAC_NAMES: [&str; 6] = ["FX", "FY", "FZ", "MX", "MY", "MZ"];
const FORCE_NAMES: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];

/// Diff one current result against one reference result over the
/// matched nodes / members (displacements, reactions, end forces).
pub fn compute_diff(
    current: &EditModel,
    cur: &FrameAnalysisResult3D,
    reference: &EditModel,
    refr: &FrameAnalysisResult3D,
    settings: &CompareSettings,
) -> DiffReport {
    let s = settings.clone().sanitised();
    let mapping = build_mapping(current, reference, s.coord_tol);
    let mut rows = Vec::new();
    let mut push = |group, id, component: String, c: f64, r: f64, floor: f64| {
        if c.is_finite() && r.is_finite() {
            rows.push(DiffRow {
                group,
                id,
                component,
                current: c,
                reference: r,
                abs_diff: c - r,
                rel_pct: rel_pct(c, r, floor),
            });
        }
    };
    for &(id, i, j) in &mapping.nodes.matched {
        for a in 0..6 {
            if let (Some(&c), Some(&r)) = (
                cur.displacements.get(6 * i + a),
                refr.displacements.get(6 * j + a),
            ) {
                push(
                    DiffGroup::NodeDisplacement,
                    id,
                    DISP_NAMES[a].to_string(),
                    c,
                    r,
                    s.rel_floor_disp,
                );
            }
            if let (Some(&c), Some(&r)) =
                (cur.reactions.get(6 * i + a), refr.reactions.get(6 * j + a))
            {
                push(
                    DiffGroup::NodeReaction,
                    id,
                    REAC_NAMES[a].to_string(),
                    c,
                    r,
                    s.rel_floor_force,
                );
            }
        }
    }
    for &(id, i, j) in &mapping.members.matched {
        if let (Some(cf), Some(rf)) = (cur.member_end_forces.get(i), refr.member_end_forces.get(j))
        {
            for (part, off) in [("I", 0usize), ("J", 6usize)] {
                for a in 0..6 {
                    push(
                        DiffGroup::MemberEndForce,
                        id,
                        format!("{part} {}", FORCE_NAMES[a]),
                        cf[off + a],
                        rf[off + a],
                        s.rel_floor_force,
                    );
                }
            }
        }
    }
    DiffReport { mapping, rows }
}

/// CSV of a diff report (SI, full precision; unmatched and coordinate
/// warnings as leading comment lines so nothing is silently lost).
pub fn diff_csv(report: &DiffReport, current_name: &str, reference_name: &str) -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "# dual-model comparison: current={current_name}, reference={reference_name}\n"
    ));
    for k in EntityKind::ALL {
        let m = report.mapping.kind(k);
        out.push_str(&format!(
            "# {} matched={} only_current={:?} only_reference={:?}\n",
            k.label(),
            m.matched.len(),
            m.only_current,
            m.only_reference
        ));
    }
    for (id, d) in &report.mapping.coord_mismatch {
        out.push_str(&format!("# node {id} coordinate mismatch {d:.6} m\n"));
    }
    out.push_str("group,id,component,current,reference,abs_diff,rel_pct\n");
    for r in &report.rows {
        out.push_str(&format!(
            "{},{},{},{:.10e},{:.10e},{:.10e},{:.6}\n",
            r.group.label(),
            r.id,
            r.component,
            r.current,
            r.reference,
            r.abs_diff,
            r.rel_pct
        ));
    }
    out
}

/// Which nodal quantity the diff cloud shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiffField {
    /// Displacement component 0..6 (DX..RZ).
    Displacement(usize),
    /// Displacement magnitude |u| (translation part).
    DisplacementMag,
    /// Reaction component 0..6 (FX..MZ).
    Reaction(usize),
}

impl DiffField {
    pub fn label(self) -> String {
        match self {
            DiffField::Displacement(a) => format!("{} diff", DISP_NAMES[a.min(5)]),
            DiffField::DisplacementMag => "|u| diff".to_string(),
            DiffField::Reaction(a) => format!("{} diff", REAC_NAMES[a.min(5)]),
        }
    }
    fn floor(self, s: &CompareSettings) -> f64 {
        match self {
            DiffField::Displacement(_) | DiffField::DisplacementMag => s.rel_floor_disp,
            DiffField::Reaction(_) => s.rel_floor_force,
        }
    }
    fn value(self, r: &FrameAnalysisResult3D, node: usize) -> Option<f64> {
        match self {
            DiffField::Displacement(a) => r.displacements.get(6 * node + a.min(5)).copied(),
            DiffField::Reaction(a) => r.reactions.get(6 * node + a.min(5)).copied(),
            DiffField::DisplacementMag => {
                let d = r.displacements.get(6 * node..6 * node + 3)?;
                Some((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt())
            }
        }
    }
}

/// Nodal diff field in current-model node order (`percent` = relative
/// % against the reference, else absolute SI difference); NaN where
/// the node is unmatched or a value is missing.
pub fn node_diff_field(
    current: &EditModel,
    cur: &FrameAnalysisResult3D,
    reference: &EditModel,
    refr: &FrameAnalysisResult3D,
    field: DiffField,
    percent: bool,
    settings: &CompareSettings,
) -> Vec<f64> {
    let s = settings.clone().sanitised();
    let mapping = build_mapping(current, reference, s.coord_tol);
    let mut out = vec![f64::NAN; current.nodes().len()];
    for &(_, i, j) in &mapping.nodes.matched {
        if let (Some(c), Some(r)) = (field.value(cur, i), field.value(refr, j))
            && c.is_finite()
            && r.is_finite()
        {
            out[i] = if percent {
                rel_pct(c, r, field.floor(&s))
            } else {
                c - r
            };
        }
    }
    out
}

/// Diff of two nodal-averaged fields (plate / solid components)
/// already evaluated per model in its own node order, remapped by
/// node id into current order.  NaN propagates (envelope-folded
/// results have no plate / solid field — that stays visible).
pub fn nodal_field_diff(
    current: &EditModel,
    cur_values: &[f64],
    reference: &EditModel,
    ref_values: &[f64],
    percent: bool,
    floor: f64,
) -> Vec<f64> {
    let ref_by_id: HashMap<u32, f64> = reference
        .nodes()
        .iter()
        .enumerate()
        .filter_map(|(j, n)| ref_values.get(j).map(|&v| (n.id.0, v)))
        .collect();
    current
        .nodes()
        .iter()
        .enumerate()
        .map(|(i, n)| {
            let (Some(&c), Some(&r)) = (cur_values.get(i), ref_by_id.get(&n.id.0)) else {
                return f64::NAN;
            };
            if c.is_finite() && r.is_finite() {
                if percent { rel_pct(c, r, floor) } else { c - r }
            } else {
                f64::NAN
            }
        })
        .collect()
}

/// Per-member governing end-force difference (signed value of the
/// component with the largest |relative %|, or largest |absolute|
/// when `percent` is false), in current member order; `None` =
/// unmatched / no forces.  Drives the coloured-segment overlay.
pub fn member_diff_values(
    current: &EditModel,
    cur: &FrameAnalysisResult3D,
    reference: &EditModel,
    refr: &FrameAnalysisResult3D,
    percent: bool,
    settings: &CompareSettings,
) -> Vec<Option<f64>> {
    let s = settings.clone().sanitised();
    let mapping = build_mapping(current, reference, s.coord_tol);
    let mut out = vec![None; current.members().len()];
    for &(_, i, j) in &mapping.members.matched {
        if let (Some(cf), Some(rf)) = (cur.member_end_forces.get(i), refr.member_end_forces.get(j))
        {
            let mut best: Option<f64> = None;
            for a in 0..12 {
                let (c, r) = (cf[a], rf[a]);
                if c.is_finite() && r.is_finite() {
                    let v = if percent {
                        rel_pct(c, r, s.rel_floor_force)
                    } else {
                        c - r
                    };
                    if best.is_none_or(|b| v.abs() > b.abs()) {
                        best = Some(v);
                    }
                }
            }
            out[i] = best;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_state::{CaseResult, ComboResult};
    use crate::edit_model::LoadCaseId;

    fn result(disp: Vec<f64>, reac: Vec<f64>, forces: Vec<[f64; 12]>) -> FrameAnalysisResult3D {
        let mut r = FrameAnalysisResult3D::default();
        r.displacements = disp;
        r.reactions = reac;
        r.member_end_forces = forces;
        r
    }

    /// Current: nodes 0,1,2 (x=0,5,10), members 0,1.
    /// Reference: same ids but stored in reverse order, node 2 moved
    /// 2 mm, plus extra node 9 / member 7; node 1 missing in current
    /// is not the case — instead current has extra node 3.
    fn models() -> (EditModel, EditModel) {
        let mut cur = EditModel::new();
        let a = cur.add_node(0.0, 0.0, 0.0).unwrap();
        let b = cur.add_node(5.0, 0.0, 0.0).unwrap();
        let c = cur.add_node(10.0, 0.0, 0.0).unwrap();
        let _extra = cur.add_node(15.0, 0.0, 0.0).unwrap();
        cur.add_member(a, b).unwrap();
        cur.add_member(b, c).unwrap();

        let mut refr = EditModel::new();
        // Build then reorder storage is not an API; instead create in
        // an order that gives different indices for the same ids by
        // deleting + re-adding is id-changing, so simulate storage
        // order difference via a fresh model whose ids differ in
        // position: nodes created 2,1,0 would get ids 0,1,2 — not
        // the same ids.  The mapping test below therefore uses the
        // pure map_ids path for order, and models for coordinates.
        let a = refr.add_node(0.0, 0.0, 0.0).unwrap();
        let b = refr.add_node(5.0, 0.0, 0.0).unwrap();
        let c = refr.add_node(10.002, 0.0, 0.0).unwrap();
        refr.add_member(a, b).unwrap();
        refr.add_member(b, c).unwrap();
        (cur, refr)
    }

    #[test]
    fn map_ids_handles_storage_order_and_unmatched() {
        let m = map_ids(&[0, 1, 2, 3], &[2, 0, 9, 1]);
        assert_eq!(m.matched, vec![(0, 0, 1), (1, 1, 3), (2, 2, 0)]);
        assert_eq!(m.only_current, vec![3]);
        assert_eq!(m.only_reference, vec![9]);
    }

    #[test]
    fn diff_rows_summary_and_coord_warning() {
        let (cur, refr) = models();
        // Current DZ: node0 0, node1 -0.010, node2 -0.020, node3 -0.03.
        let mut cd = vec![0.0; 24];
        cd[6 + 2] = -0.010;
        cd[12 + 2] = -0.020;
        cd[18 + 2] = -0.030;
        let mut rd = vec![0.0; 18];
        rd[6 + 2] = -0.008;
        rd[12 + 2] = -0.020;
        let cf = vec![[100.0; 12], [200.0; 12]];
        let rf = vec![[80.0; 12], [200.0; 12]];
        let cur_r = result(cd, vec![0.0; 24], cf);
        let ref_r = result(rd, vec![0.0; 18], rf);
        let s = CompareSettings::default();
        let rep = compute_diff(&cur, &cur_r, &refr, &ref_r, &s);
        // Node 3 only in current; node 2 moved 2 mm > 1 mm tolerance.
        assert_eq!(rep.mapping.nodes.only_current, vec![3]);
        assert!(rep.mapping.nodes.only_reference.is_empty());
        assert_eq!(rep.mapping.coord_mismatch.len(), 1);
        assert_eq!(rep.mapping.coord_mismatch[0].0, 2);
        assert!((rep.mapping.coord_mismatch[0].1 - 0.002).abs() < 1e-12);
        // DZ node1: -0.010 vs -0.008 -> abs -0.002, rel -25 %.
        let row = rep
            .rows
            .iter()
            .find(|r| r.group == DiffGroup::NodeDisplacement && r.id == 1 && r.component == "DZ")
            .unwrap();
        assert!((row.abs_diff + 0.002).abs() < 1e-15);
        assert!((row.rel_pct + 25.0).abs() < 1e-9);
        // Member 0 forces: 100 vs 80 -> +25 % governing.
        let sum = rep.summary(DiffGroup::MemberEndForce);
        assert_eq!(sum.n_rows, 24);
        assert!((sum.max_rel.unwrap().rel_pct - 25.0).abs() < 1e-9);
        // Identical member 1 -> zero diff rows still present.
        assert!(
            rep.rows
                .iter()
                .filter(|r| r.group == DiffGroup::MemberEndForce && r.id == 1)
                .all(|r| r.abs_diff == 0.0)
        );
        // CSV carries unmatched + warning comments.
        let csv = diff_csv(&rep, "CB1", "CB1");
        assert!(csv.contains("only_current=[3]"));
        assert!(csv.contains("coordinate mismatch"));
        assert!(csv.contains("Node displacements,1,DZ"));
    }

    #[test]
    fn rel_floor_prevents_explosion() {
        // Reference ~0, current 1e-4 m: floor 1e-6 -> 100*1e-4/1e-6.
        assert!((rel_pct(1e-4, 0.0, 1e-6) - 10_000.0).abs() < 1e-6);
        // With a 1 mm floor the same pair reads 10 %.
        assert!((rel_pct(1e-4, 0.0, 1e-3) - 10.0).abs() < 1e-9);
    }

    #[test]
    fn node_field_percent_and_nan_unmatched() {
        let (cur, refr) = models();
        let mut cd = vec![0.0; 24];
        cd[6 + 2] = -0.010;
        let mut rd = vec![0.0; 18];
        rd[6 + 2] = -0.008;
        let cur_r = result(cd, vec![], vec![]);
        let ref_r = result(rd, vec![], vec![]);
        let s = CompareSettings::default();
        let f = node_diff_field(
            &cur,
            &cur_r,
            &refr,
            &ref_r,
            DiffField::Displacement(2),
            true,
            &s,
        );
        assert_eq!(f.len(), 4);
        assert!((f[1] + 25.0).abs() < 1e-9);
        assert!(f[3].is_nan(), "unmatched node is NaN");
        let abs = node_diff_field(
            &cur,
            &cur_r,
            &refr,
            &ref_r,
            DiffField::DisplacementMag,
            false,
            &s,
        );
        assert!((abs[1] - 0.002).abs() < 1e-15);
    }

    #[test]
    fn nodal_field_diff_remaps_by_id() {
        let (cur, refr) = models();
        // Reference values in its own order (3 nodes), current 4.
        let f = nodal_field_diff(
            &cur,
            &[10.0, 20.0, 30.0, 40.0],
            &refr,
            &[5.0, 20.0, f64::NAN],
            true,
            1.0,
        );
        assert!((f[0] - 100.0).abs() < 1e-9);
        assert_eq!(f[1], 0.0);
        assert!(f[2].is_nan(), "NaN reference field stays NaN");
        assert!(f[3].is_nan(), "unmatched node is NaN");
    }

    #[test]
    fn member_diff_governing_signed() {
        let (cur, refr) = models();
        let mut cf = vec![[0.0; 12], [0.0; 12]];
        cf[0][4] = 150.0; // I My
        cf[0][0] = 90.0;
        let mut rf = vec![[0.0; 12], [0.0; 12]];
        rf[0][4] = 100.0;
        rf[0][0] = 100.0;
        let cur_r = result(vec![], vec![], cf);
        let ref_r = result(vec![], vec![], rf);
        let v = member_diff_values(
            &cur,
            &cur_r,
            &refr,
            &ref_r,
            true,
            &CompareSettings::default(),
        );
        assert!((v[0].unwrap() - 50.0).abs() < 1e-9);
        assert_eq!(v[1], Some(0.0));
    }

    #[test]
    fn auto_match_name_then_id_then_saved() {
        let cur = vec![
            ResultChoice {
                kind: DiffKind::Case,
                id: 0,
                name: "DL".into(),
            },
            ResultChoice {
                kind: DiffKind::Case,
                id: 1,
                name: "LL".into(),
            },
            ResultChoice {
                kind: DiffKind::Combination,
                id: 0,
                name: "ULS".into(),
            },
            ResultChoice {
                kind: DiffKind::CombinationMin,
                id: 0,
                name: "ULS".into(),
            },
        ];
        // Reference: ids shifted, LL renamed, ULS present both sides.
        let refr = vec![
            ResultChoice {
                kind: DiffKind::Case,
                id: 5,
                name: "DL".into(),
            },
            ResultChoice {
                kind: DiffKind::Case,
                id: 1,
                name: "LIVE".into(),
            },
            ResultChoice {
                kind: DiffKind::Combination,
                id: 3,
                name: "ULS".into(),
            },
            ResultChoice {
                kind: DiffKind::CombinationMin,
                id: 3,
                name: "ULS".into(),
            },
        ];
        let m = auto_match(&cur, &refr, &[]);
        assert_eq!(m[0].as_ref().unwrap().id, 5, "name beats id");
        assert_eq!(m[1].as_ref().unwrap().name, "LIVE", "id fallback");
        assert_eq!(m[2].as_ref().unwrap().kind, DiffKind::Combination);
        assert_eq!(m[3].as_ref().unwrap().kind, DiffKind::CombinationMin);
        // Saved mapping wins over both.
        let saved = vec![CaseMapEntry {
            kind: "case".into(),
            current: "DL".into(),
            reference: "LIVE".into(),
        }];
        let m2 = auto_match(&cur, &refr, &saved);
        assert_eq!(m2[0].as_ref().unwrap().name, "LIVE");
    }

    #[test]
    fn choices_and_result_of() {
        let an = AnalysisResult::new(
            vec![CaseResult {
                case: LoadCaseId(0),
                name: "DL".into(),
                result: result(vec![1.0], vec![], vec![]),
            }],
            vec![ComboResult {
                combination: LoadCaseId(0),
                name: "ENV".into(),
                result: result(vec![2.0], vec![], vec![]),
                min: Some(result(vec![-2.0], vec![], vec![])),
            }],
            0,
            Default::default(),
        );
        let ch = result_choices(&an);
        assert_eq!(ch.len(), 3);
        assert_eq!(result_of(&an, &ch[2]).unwrap().displacements[0], -2.0);
    }

    #[test]
    fn settings_serde_round_trip_and_sanitise() {
        let s = CompareSettings {
            reference_path: "ref.saproject".into(),
            coord_tol: 0.005,
            ..Default::default()
        };
        let json = serde_json::to_string(&s).unwrap();
        let back: CompareSettings = serde_json::from_str(&json).unwrap();
        assert_eq!(back, s);
        // Old files (empty object) load with defaults.
        let old: CompareSettings = serde_json::from_str("{}").unwrap();
        assert!(old.is_default());
        let bad = CompareSettings {
            coord_tol: -1.0,
            rel_floor_disp: f64::NAN,
            ..Default::default()
        }
        .sanitised();
        assert_eq!(bad.coord_tol, CompareSettings::default().coord_tol);
        assert_eq!(
            bad.rel_floor_disp,
            CompareSettings::default().rel_floor_disp
        );
    }
}
