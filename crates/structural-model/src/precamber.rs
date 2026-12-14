//! Precamber （预拱度） control / graph / table (roadmap round 2).
//!
//! Camber ordinates are computed from solved displacements:
//!
//! ```text
//! camber = −(k_construction · u_construction
//!          + k_creep · u_creep
//!          + k_live · u_live) + offset
//! ```
//!
//! with upward positive.  When construction-stage results exist,
//! `u_construction` is the final *Summation (CS)* displacement minus the
//! *Creep Secondary (CS)* part and `u_creep` is that creep-secondary
//! part, so creep is never double counted; the coefficients are editable
//! (defaults 1.0 / 1.0 / 0.5 — wizard defaults, **partial**: no code
//! clause prescribes this split, JTG 3362 §6.5.5 only requires the
//! long-term deflection camber in general terms).  The live part is the
//! moving-load minimum (most downward) envelope, or a chosen load case /
//! combination.  Without stages the construction part falls back to a
//! chosen case/combination and creep is zero.
//!
//! Rows are persisted in the project (`LoadsData::precamber`) so the
//! table/graph survive reopening; applying the camber offsets node Z by
//! the *change* since the last application (one undo step in the GUI),
//! so re-applying after a recompute never double-offsets the geometry.

use nx_i18n::trf;
use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;

use crate::app_state::AnalysisResult;
use crate::edit_model::{EditModel, NodeId};

/// Where the live-load deflection comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum LiveSource {
    /// Moving-load minimum envelope (first moving case, or `live_id`).
    #[default]
    MovingMin,
    /// A load case id.
    Case,
    /// A load combination id.
    Combination,
    /// No live part.
    None,
}

impl LiveSource {
    pub const ALL: [LiveSource; 4] = [
        LiveSource::MovingMin,
        LiveSource::Case,
        LiveSource::Combination,
        LiveSource::None,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            LiveSource::MovingMin => "Moving load (min envelope)",
            LiveSource::Case => "Load case",
            LiveSource::Combination => "Load combination",
            LiveSource::None => "None",
        }
    }
}

/// One precamber ordinate row.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CamberRow {
    pub node: u32,
    /// Girder line index (0-based) the node belongs to.
    pub line: usize,
    /// Station along the bridge (m, node X).
    pub station: f64,
    pub y: f64,
    /// Vertical displacements (m, + up) of the three parts.
    pub u_construction: f64,
    pub u_creep: f64,
    pub u_live: f64,
    /// Camber ordinate (m, + up).
    pub camber: f64,
}

impl Default for CamberRow {
    fn default() -> Self {
        Self {
            node: 0,
            line: 0,
            station: 0.0,
            y: 0.0,
            u_construction: 0.0,
            u_creep: 0.0,
            u_live: 0.0,
            camber: 0.0,
        }
    }
}

/// Persisted precamber control + computed rows.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PrecamberData {
    pub k_construction: f64,
    pub k_creep: f64,
    pub k_live: f64,
    /// Constant added ordinate (m), e.g. grade / bearing preset.
    pub offset: f64,
    /// Round ordinates to this increment (m); 0 = no rounding.
    pub rounding: f64,
    pub live_source: LiveSource,
    /// Moving case / load case / combination id for the live part.
    pub live_id: u32,
    /// Use construction-stage results when available.
    pub use_stages: bool,
    /// Fallback construction case/combination id (no stages).
    pub construction_id: u32,
    pub construction_is_combo: bool,
    pub rows: Vec<CamberRow>,
    /// `(node, applied offset)` already written into the geometry.
    pub applied: Vec<(u32, f64)>,
    /// Model revision the rows were computed from.
    pub computed_revision: u64,
    /// Human-readable source summary of the last computation.
    pub source_note: String,
}

impl Default for PrecamberData {
    fn default() -> Self {
        Self {
            k_construction: 1.0,
            k_creep: 1.0,
            k_live: 0.5,
            offset: 0.0,
            rounding: 0.001,
            live_source: LiveSource::MovingMin,
            live_id: 1,
            use_stages: true,
            construction_id: 0,
            construction_is_combo: false,
            rows: Vec::new(),
            applied: Vec::new(),
            computed_revision: 0,
            source_note: String::new(),
        }
    }
}

impl PrecamberData {
    pub fn is_default(&self) -> bool {
        self == &Self::default()
    }
    pub fn validate(&self) -> Result<(), String> {
        for (n, v) in [
            ("construction coefficient", self.k_construction),
            ("creep coefficient", self.k_creep),
            ("live-load coefficient", self.k_live),
            ("rounding increment", self.rounding),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                return Err(trf!("{n} must be ≥ 0", "{n} 必须 ≥ 0"));
            }
        }
        if !self.offset.is_finite() {
            return Err(trf!("offset must be finite", "附加预拱量必须为有限值"));
        }
        Ok(())
    }
    /// Camber ordinate from the three displacement parts.
    pub fn ordinate(&self, u_construction: f64, u_creep: f64, u_live: f64) -> f64 {
        let mut c =
            -(self.k_construction * u_construction + self.k_creep * u_creep + self.k_live * u_live)
                + self.offset;
        if self.rounding > 0.0 {
            c = (c / self.rounding).round() * self.rounding;
        }
        c
    }
}

fn uz(result: &FrameAnalysisResult3D, node_index: usize) -> f64 {
    result
        .displacements
        .get(node_index * 6 + 2)
        .copied()
        .unwrap_or(0.0)
}

/// Girder lines for precamber: wizard metadata if present, else the
/// selected nodes as one line, else nodes at the highest Z band grouped
/// by Y (deck-level lines), each sorted by X.
pub fn camber_lines(model: &EditModel, selected: &[u32]) -> Vec<Vec<u32>> {
    let meta = &model.loads().bridge.girder_lines;
    let valid: Vec<Vec<u32>> = meta
        .iter()
        .map(|line| {
            line.iter()
                .copied()
                .filter(|n| model.node(NodeId(*n)).is_some())
                .collect::<Vec<_>>()
        })
        .filter(|line| line.len() >= 2)
        .collect();
    if !valid.is_empty() {
        return valid;
    }
    if selected.len() >= 2 {
        let mut line: Vec<u32> = selected
            .iter()
            .copied()
            .filter(|n| model.node(NodeId(*n)).is_some())
            .collect();
        line.sort_by(|a, b| {
            let (na, nb) = (
                model.node(NodeId(*a)).unwrap(),
                model.node(NodeId(*b)).unwrap(),
            );
            na.x.partial_cmp(&nb.x).unwrap()
        });
        line.dedup();
        if line.len() >= 2 {
            return vec![line];
        }
    }
    // Deck-level fallback: nodes within 0.6 m of the maximum Z, grouped
    // by Y (0.25 m tolerance), groups with ≥ 2 nodes sorted by X.
    let z_max = model
        .nodes()
        .iter()
        .map(|n| n.z)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut groups: Vec<(f64, Vec<u32>)> = Vec::new();
    for n in model.nodes() {
        if n.z < z_max - 0.6 {
            continue;
        }
        match groups.iter_mut().find(|(y, _)| (*y - n.y).abs() < 0.25) {
            Some((_, ids)) => ids.push(n.id.0),
            None => groups.push((n.y, vec![n.id.0])),
        }
    }
    let mut lines: Vec<Vec<u32>> = groups
        .into_iter()
        .map(|(_, mut ids)| {
            ids.sort_by(|a, b| {
                let (na, nb) = (
                    model.node(NodeId(*a)).unwrap(),
                    model.node(NodeId(*b)).unwrap(),
                );
                na.x.partial_cmp(&nb.x).unwrap()
            });
            ids
        })
        .filter(|ids| ids.len() >= 2)
        .collect();
    lines.sort_by_key(|ids| ids.first().copied().unwrap_or(0));
    lines
}

/// Compute precamber rows from the analysis result.  `selected` is the
/// GUI selection (used only without wizard metadata).
pub fn compute_precamber(
    model: &EditModel,
    analysis: &AnalysisResult,
    data: &PrecamberData,
    selected: &[u32],
) -> Result<(Vec<CamberRow>, String), String> {
    data.validate()?;
    let lines = camber_lines(model, selected);
    if lines.is_empty() {
        return Err(trf!(
            "no girder line found: generate a bridge with a wizard or select at least two nodes along the girder",
            "未找到主梁线：请用向导生成桥梁，或沿主梁选择至少两个节点"
        ));
    }
    let index_of = |id: u32| model.nodes().iter().position(|n| n.id.0 == id);
    // Construction / creep parts.
    let mut note = String::new();
    let (construction, creep): (Vec<f64>, Vec<f64>) = if data.use_stages
        && let Some(st) = analysis.stages.as_ref()
    {
        let sum = &st.cs_cases[5].1;
        let cr = &st.cs_cases[2].1;
        note.push_str(&trf!(
            "construction = Summation (CS) − Creep Secondary (CS); creep = Creep Secondary (CS)",
            "施工部分 = 合计 (CS) − 徐变二次 (CS)；徐变部分 = 徐变二次 (CS)"
        ));
        (
            (0..model.nodes().len())
                .map(|i| uz(sum, i) - uz(cr, i))
                .collect(),
            (0..model.nodes().len()).map(|i| uz(cr, i)).collect(),
        )
    } else {
        let result = if data.construction_is_combo {
            analysis.combination_result(crate::edit_model::LoadCaseId(data.construction_id))
        } else {
            analysis.case_result(crate::edit_model::LoadCaseId(data.construction_id))
        }
        .ok_or_else(|| {
            trf!(
                "construction source #{} is not in the analysis results — solve first",
                "施工来源 #{} 不在分析结果中——请先求解",
                data.construction_id
            )
        })?;
        note.push_str(&trf!(
            "construction = selected case/combination; creep = 0 (no stage results)",
            "施工部分 = 所选工况/组合；徐变 = 0（无施工阶段结果）"
        ));
        (
            (0..model.nodes().len()).map(|i| uz(result, i)).collect(),
            vec![0.0; model.nodes().len()],
        )
    };
    // Live part.
    let live: Vec<f64> = match data.live_source {
        LiveSource::None => vec![0.0; model.nodes().len()],
        LiveSource::MovingMin => {
            let mv = analysis.moving.as_ref().ok_or_else(|| {
                trf!(
                    "no moving-load results — solve with a moving load case or change the live source",
                    "无移动荷载结果——请带移动荷载工况求解，或更换活载来源"
                )
            })?;
            let case = mv
                .case(data.live_id)
                .or_else(|| mv.cases.first())
                .ok_or_else(|| trf!("no moving load case solved", "未求解任何移动荷载工况"))?;
            note.push_str(&trf!(
                "; live = moving case {} minimum envelope",
                "；活载 = 移动荷载工况 {} 最小包络",
                case.id
            ));
            (0..model.nodes().len()).map(|i| uz(&case.min, i)).collect()
        }
        LiveSource::Case => {
            let r = analysis
                .case_result(crate::edit_model::LoadCaseId(data.live_id))
                .ok_or_else(|| {
                    trf!(
                        "live load case #{} is not in the analysis results",
                        "活载工况 #{} 不在分析结果中",
                        data.live_id
                    )
                })?;
            (0..model.nodes().len()).map(|i| uz(r, i)).collect()
        }
        LiveSource::Combination => {
            let r = analysis
                .combination_result(crate::edit_model::LoadCaseId(data.live_id))
                .ok_or_else(|| {
                    trf!(
                        "live combination #{} is not in the analysis results",
                        "活载组合 #{} 不在分析结果中",
                        data.live_id
                    )
                })?;
            (0..model.nodes().len()).map(|i| uz(r, i)).collect()
        }
    };
    let mut rows = Vec::new();
    for (line_idx, line) in lines.iter().enumerate() {
        for &id in line {
            let Some(i) = index_of(id) else { continue };
            let n = model.node(NodeId(id)).unwrap();
            let (uc, ucr, ul) = (construction[i], creep[i], live[i]);
            rows.push(CamberRow {
                node: id,
                line: line_idx,
                station: n.x,
                y: n.y,
                u_construction: uc,
                u_creep: ucr,
                u_live: ul,
                camber: data.ordinate(uc, ucr, ul),
            });
        }
    }
    if rows.is_empty() {
        return Err(trf!("no camber rows computed", "未计算出预拱度行"));
    }
    Ok((rows, note))
}

/// Apply the computed camber as a Z offset on the row nodes.  Only the
/// change since the previous application is written, so re-applying is
/// idempotent.  Returns the number of nodes moved.
pub fn apply_precamber(model: &mut EditModel) -> Result<usize, String> {
    let data = model.loads().precamber.clone();
    if data.rows.is_empty() {
        return Err(trf!(
            "no precamber rows — compute first",
            "无预拱度数据——请先计算"
        ));
    }
    let applied: std::collections::HashMap<u32, f64> = data.applied.iter().copied().collect();
    let mut moved = 0;
    let mut new_applied: Vec<(u32, f64)> = Vec::new();
    for row in &data.rows {
        let old = applied.get(&row.node).copied().unwrap_or(0.0);
        let delta = row.camber - old;
        if delta.abs() > 1e-12 {
            let n = model
                .node(NodeId(row.node))
                .ok_or_else(|| trf!("node {} does not exist", "节点 {} 不存在", row.node))?;
            let (x, y, z) = (n.x, n.y, n.z + delta);
            model
                .update_node(NodeId(row.node), x, y, z)
                .map_err(|e| e.message())?;
            moved += 1;
        }
        new_applied.push((row.node, row.camber));
    }
    model
        .edit_loads(|l| l.precamber.applied = new_applied)
        .map_err(|e| e.message())?;
    Ok(moved)
}

/// Remove a previously applied camber offset from the geometry.
pub fn remove_precamber(model: &mut EditModel) -> Result<usize, String> {
    let applied = model.loads().precamber.applied.clone();
    let mut moved = 0;
    for (id, offset) in &applied {
        if offset.abs() > 1e-12 {
            if let Some(n) = model.node(NodeId(*id)) {
                let (x, y, z) = (n.x, n.y, n.z - offset);
                model
                    .update_node(NodeId(*id), x, y, z)
                    .map_err(|e| e.message())?;
                moved += 1;
            }
        }
    }
    model
        .edit_loads(|l| l.precamber.applied.clear())
        .map_err(|e| e.message())?;
    Ok(moved)
}

/// CSV text of the camber table (mm ordinates, m stations).
pub fn precamber_csv(data: &PrecamberData) -> String {
    let mut s =
        String::from("line,node,station_m,y_m,u_construction_mm,u_creep_mm,u_live_mm,camber_mm\n");
    for r in &data.rows {
        s.push_str(&format!(
            "{},{},{:.3},{:.3},{:.2},{:.2},{:.2},{:.2}\n",
            r.line + 1,
            r.node,
            r.station,
            r.y,
            r.u_construction * 1000.0,
            r.u_creep * 1000.0,
            r.u_live * 1000.0,
            r.camber * 1000.0
        ));
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_state::Project;
    use crate::bridge_wizards::{PscBoxWizardInput, psc_box_wizard};

    #[test]
    fn ordinate_arithmetic_and_rounding() {
        let d = PrecamberData {
            k_construction: 1.0,
            k_creep: 1.0,
            k_live: 0.5,
            offset: 0.01,
            rounding: 0.001,
            ..Default::default()
        };
        // Downward construction 40 mm + creep 10 mm + live 20 mm:
        // camber = 40 + 10 + 0.5·20 + 10 = 70 mm up.
        assert!((d.ordinate(-0.040, -0.010, -0.020) - 0.070).abs() < 1e-12);
        // Upward (prestress camber) construction displacement reduces it.
        assert!((d.ordinate(0.030, 0.0, 0.0) + 0.020).abs() < 1e-12);
        let d2 = PrecamberData {
            rounding: 0.005,
            offset: 0.0,
            ..d.clone()
        };
        assert!((d2.ordinate(-0.0412, 0.0, 0.0) - 0.040).abs() < 1e-12);
    }

    #[test]
    fn compute_apply_remove_on_psc_wizard_model() {
        let built = psc_box_wizard(&PscBoxWizardInput::default()).unwrap();
        let mut p = Project::empty();
        p.load_model("psc".into(), built.model);
        p.solve().unwrap();
        let model = p.model.as_ref().unwrap();
        let data = PrecamberData::default();
        let (rows, note) = compute_precamber(model, p.analysis.as_ref().unwrap(), &data, &[])
            .expect("precamber computes");
        assert!(!note.is_empty());
        assert_eq!(rows.len(), model.loads().bridge.girder_lines[0].len());
        // Ordinate identity per row.
        for r in &rows {
            let expect = data.ordinate(r.u_construction, r.u_creep, r.u_live);
            assert!((r.camber - expect).abs() < 1e-12);
        }
        // Supports: near-zero camber (displacements restrained).
        for r in &rows {
            if [0.0, 30.0, 70.0, 100.0].contains(&r.station) {
                assert!(r.camber.abs() < 0.02, "support camber {}", r.camber);
            }
        }
        let max_camber = rows
            .iter()
            .map(|r| r.camber)
            .fold(f64::NEG_INFINITY, f64::max);
        eprintln!("precamber max {max_camber:.4} m over {} rows", rows.len());
        // Apply → geometry offset; re-apply is idempotent; remove restores.
        let mut model = p.model.take().unwrap();
        model
            .edit_loads(|l| {
                l.precamber.rows = rows.clone();
            })
            .unwrap();
        let z0: Vec<f64> = rows
            .iter()
            .map(|r| model.node(NodeId(r.node)).unwrap().z)
            .collect();
        let moved = apply_precamber(&mut model).unwrap();
        assert!(moved > 0);
        for (r, &z) in rows.iter().zip(&z0) {
            let nz = model.node(NodeId(r.node)).unwrap().z;
            assert!((nz - z - r.camber).abs() < 1e-12);
        }
        assert_eq!(apply_precamber(&mut model).unwrap(), 0, "idempotent");
        remove_precamber(&mut model).unwrap();
        for (r, &z) in rows.iter().zip(&z0) {
            assert!((model.node(NodeId(r.node)).unwrap().z - z).abs() < 1e-12);
        }
        // CSV shape.
        let csv = precamber_csv(&model.loads().precamber);
        assert_eq!(csv.lines().count(), rows.len() + 1);
        // Persistence round trip + old files.
        let s = serde_json::to_string(&model.loads().precamber).unwrap();
        let back: PrecamberData = serde_json::from_str(&s).unwrap();
        assert_eq!(back.rows.len(), rows.len());
        let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
        assert!(old.precamber.is_default() && old.bridge.is_default());
    }
}
