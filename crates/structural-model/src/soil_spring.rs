//! B1b: **soil springs** — pile soil springs by the m-method
//! (Civil NX *Soil Spring*).
//!
//! Model: a [`SoilSpringDef`] names a set of pile members (one or
//! more connected chains, so a pile group may share one
//! definition), an m coefficient, calculated widths `b0x` / `b0y`
//! (times a GUI-editable conversion factor, default 1.0) and a
//! ground-surface elevation `ground_z`.  At assembly every pile
//! node below ground gets horizontal springs in the **global**
//! X/Y directions
//!
//! ```text
//! kh(z) = m·z          z = ground_z − node_z  (depth, m)
//! Kx = kh·b0x·L        Ky = kh·b0y·L
//! ```
//!
//! with `L` the node's tributary length along its chain (mean of
//! the adjacent segment lengths, half a segment at the chain
//! ends).  Nodes at or above ground get no spring, so a high pile
//! cap's free length is expressed directly; put a node at ground
//! level for a sharp spring start (the tributary length is not
//! clipped at the ground surface — partial, labelled in the UI).
//!
//! Sign / result convention (pinned): spring force on the pile
//! `F = −K·u` per direction; soil pressure `p = −kh·u`
//! (force per unit pile face area `b0·L`), reported per direction
//! plus the resultant magnitude.  The springs are bidirectional
//! (`Linear` default — soil on both sides of the pile); a
//! one-sided kind is stored but analysed as linear (generic
//! one-sided iteration is B2).  Inclined piles still get global
//! X/Y springs (not perpendicular to the pile axis — partial,
//! flagged in the report when a segment leans more than
//! [`INCLINED_SIN`] from vertical).  Vertical pile-tip / shaft
//! springs stay manual point springs.  Because the springs are
//! ordinary generated point/general springs, construction-stage
//! boundary groups (by node) and dynamics see them like manual
//! springs; the result rows below are recovered from `−K·u` for
//! the linear static cases / Add combinations (envelope
//! combinations are cleared, like the B1a soil pressure).

use std::collections::{HashMap, HashSet};

use nx_i18n::trf;

use crate::boundary::{SoilSpringDef, SpringKind};
use crate::edit_model::{EditError, EditModel, MemberId, NodeId};

/// Segment lean from vertical above which a pile is flagged
/// inclined (sin of the angle; ≈10°).  The global-X/Y spring
/// directions are then visibly not perpendicular to the pile axis
/// (partial).
pub const INCLINED_SIN: f64 = 0.173_648; // sin(10°)

/// One m-coefficient preset tier.  The values are order-of-
/// magnitude tiers from secondary sources / memory — **partial**,
/// not verified against a printed standard; selecting a tier only
/// fills the editable `m` of the definition being edited.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MPreset {
    pub label: &'static str,
    /// m coefficient (N/m⁴).
    pub m: f64,
    /// Row quality (material-library style): always `partial` here.
    pub quality: &'static str,
    pub source: &'static str,
}

/// `m` preset tiers (partial/secondary — re-check against the
/// printed standard / site investigation before design use).
pub const M_PRESETS: [MPreset; 5] = [
    MPreset {
        label: "Soft soil (partial)",
        m: 4.0e6,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
    MPreset {
        label: "General soil (partial)",
        m: 1.0e7,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
    MPreset {
        label: "Stiff / hard soil (partial)",
        m: 2.0e7,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
    MPreset {
        label: "Dense gravel / weathered rock (partial)",
        m: 4.0e7,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
    MPreset {
        label: "Rock (partial)",
        m: 1.0e8,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
];

/// One generated soil spring (per definition / chain / node below
/// ground).  `spring_index` is its index in the solver model's
/// spring list: manual point + general springs first, then the
/// B1a generated surface springs, then these (an invariant pinned
/// by tests).
#[derive(Debug, Clone, PartialEq)]
pub struct GeneratedSoilSpring {
    pub def_id: u32,
    pub def_name: String,
    /// Chain number within the definition (0-based, top node first
    /// in expansion order).
    pub chain: usize,
    pub node: u32,
    /// Node position in model storage order (= solver node index).
    pub node_index: usize,
    /// Depth below ground `z` (m, > 0).
    pub depth: f64,
    /// Horizontal subgrade coefficient `kh = m·z` (N/m³).
    pub kh: f64,
    /// Tributary length along the chain `L` (m).
    pub trib: f64,
    /// Effective calculated widths `(b0x, b0y)` (m, factor applied).
    pub b0: (f64, f64),
    /// Spring stiffnesses `(Kx, Ky) = kh·b0·L` (N/m), global axes.
    pub k: (f64, f64),
    pub kind: SpringKind,
    /// An adjacent segment leans more than ~10° from vertical.
    pub inclined: bool,
    pub spring_index: usize,
}

/// Soil-spring result row of one (definition, node): spring force
/// / displacement / soil pressure recovered from `−K·u`.
/// Pressures are per direction (`p = −kh·u`, Pa); the resultant
/// magnitude is [`SoilSpringRow::pressure`].
#[derive(Debug, Clone, PartialEq)]
pub struct SoilSpringRow {
    pub def_id: u32,
    pub def_name: String,
    pub node: u32,
    pub node_index: usize,
    pub depth: f64,
    pub kh: f64,
    pub trib: f64,
    pub kx: f64,
    pub ky: f64,
    pub ux: f64,
    pub uy: f64,
    /// Spring force on the pile `(Fx, Fy) = −K·u` (N).
    pub fx: f64,
    pub fy: f64,
    /// Soil pressure per direction `(px, py) = −kh·u` (Pa).
    pub px: f64,
    pub py: f64,
}

impl SoilSpringRow {
    /// Horizontal displacement magnitude (m).
    pub fn disp(&self) -> f64 {
        self.ux.hypot(self.uy)
    }
    /// Resultant spring force magnitude (N).
    pub fn force(&self) -> f64 {
        self.fx.hypot(self.fy)
    }
    /// Resultant soil-pressure magnitude (Pa).
    pub fn pressure(&self) -> f64 {
        self.px.hypot(self.py)
    }
}

/// Per-case soil-spring outcome.
#[derive(Debug, Clone, PartialEq)]
pub struct SoilSpringCaseReport {
    pub case: u32,
    pub name: String,
    pub rows: Vec<SoilSpringRow>,
}

/// Soil-spring report of a whole analysis.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SoilSpringReport {
    pub cases: Vec<SoilSpringCaseReport>,
    /// `(combination id, rows)`; `None` = cleared (envelope / Abs /
    /// SRSS / interval combinations have no concurrent spring
    /// force, same rule as the B1a soil pressure).
    pub combo_rows: Vec<(u32, Option<Vec<SoilSpringRow>>)>,
    /// Generated springs in the expansion.
    pub total_springs: usize,
    /// Definitions exist (even when every node is above ground).
    pub has_defs: bool,
    /// A definition is marked one-sided (analysed linear, B2).
    pub one_sided: bool,
    /// A generated spring sits on an inclined segment (partial).
    pub inclined: bool,
}

impl SoilSpringReport {
    pub fn is_empty(&self) -> bool {
        self.cases.is_empty() && !self.has_defs
    }

    /// Rows of a case / combination result.
    pub fn rows_of(
        &self,
        kind: crate::app_state::ActiveResult,
        id: u32,
    ) -> Option<&[SoilSpringRow]> {
        use crate::app_state::ActiveResult as A;
        match kind {
            A::Case => self
                .cases
                .iter()
                .find(|c| c.case == id)
                .map(|c| c.rows.as_slice()),
            A::Combination => self
                .combo_rows
                .iter()
                .find(|(c, _)| *c == id)
                .and_then(|(_, r)| r.as_deref()),
            _ => None,
        }
    }

    /// Solver-log / Problems lines `(is_warning, text)`.
    pub fn messages(&self) -> Vec<(bool, String)> {
        let mut out = Vec::new();
        if !self.has_defs {
            return out;
        }
        if self.total_springs == 0 {
            out.push((
                true,
                trf!(
                    "Soil springs: definitions exist but no pile node is below the ground elevation — no spring was generated (check ground_z).",
                    "土弹簧：已有定义，但没有桩节点位于地面标高以下——未生成任何弹簧（请检查地面标高 ground_z）。"
                ),
            ));
        } else {
            out.push((
                false,
                trf!(
                    "Soil springs (m-method): {} generated horizontal spring(s), kh = m·z, bidirectional in global X/Y; vertical pile-tip / shaft springs are manual (partial).",
                    "土弹簧（m 法）：已生成 {} 个水平弹簧，kh = m·z，全局 X/Y 双向；桩端/桩侧竖向弹簧需手工设置（partial）。",
                    self.total_springs
                ),
            ));
        }
        if self.one_sided {
            out.push((
                true,
                trf!(
                    "Soil springs marked compression/tension-only are analysed as linear (generic one-sided iteration is B2); pile-side soil is bidirectional by default.",
                    "土弹簧标记的仅受压/仅受拉仍按线性计算（通用单向迭代为 B2）；桩侧土默认双向。"
                ),
            ));
        }
        if self.inclined {
            out.push((
                true,
                trf!(
                    "Soil springs on inclined pile segments act in global X/Y, not perpendicular to the pile axis (partial).",
                    "斜桩段上的土弹簧沿全局 X/Y 作用，并非垂直于桩轴（partial）。"
                ),
            ));
        }
        out
    }
}

/// Nodal resultant soil-pressure field in node storage order
/// (NaN = no soil spring at the node).  A node shared by several
/// definitions shows the magnitude of the vector-summed pressure;
/// the table keeps the per-definition rows.
pub fn soil_spring_field(rows: &[SoilSpringRow], n_nodes: usize) -> Vec<f64> {
    let mut px = vec![0.0; n_nodes];
    let mut py = vec![0.0; n_nodes];
    let mut has = vec![false; n_nodes];
    for r in rows {
        if r.node_index < n_nodes {
            px[r.node_index] += r.px;
            py[r.node_index] += r.py;
            has[r.node_index] = true;
        }
    }
    (0..n_nodes)
        .map(|i| if has[i] { px[i].hypot(py[i]) } else { f64::NAN })
        .collect()
}

impl EditModel {
    /// Soil-spring definitions.
    pub fn soil_springs(&self) -> &[SoilSpringDef] {
        &self.boundary().soil_springs
    }

    /// Default ground elevation for a member selection: the highest
    /// node of the selected members (chain top), `None` when empty.
    pub fn soil_ground_default(&self, members: &[u32]) -> Option<f64> {
        let mut top: Option<f64> = None;
        for &id in members {
            let m = self.member(MemberId(id))?;
            for n in [m.node_i, m.node_j] {
                let z = self.node(n)?.z;
                top = Some(top.map_or(z, |t: f64| t.max(z)));
            }
        }
        top
    }

    /// Section bounding-box `(width, depth)` of a member's assigned
    /// section (for the one-click `b0` fill), `None` when the
    /// member has no section-library section — the equivalent
    /// rectangle of a bare frame section is never silently used as
    /// a pile width.
    pub fn member_section_b0(&self, member: u32) -> Option<(f64, f64)> {
        let m = self.member(MemberId(member))?;
        let sid = m.section_id?;
        let sec = self.sections().iter().find(|s| s.id == sid)?;
        let (w, d) = (sec.values.width, sec.values.depth);
        (w > 0.0 && d > 0.0).then_some((w, d))
    }

    /// Expand one definition to generated springs (chain / node
    /// order, top node first).  This is the dialog preview: it does
    /// not touch the model, and `spring_index` is relative to the
    /// definition.  A missing member, a branching / closed chain
    /// or a duplicate member is an explicit error naming the
    /// definition — never a silent skip.
    pub fn soil_spring_preview(
        &self,
        def: &SoilSpringDef,
    ) -> Result<Vec<GeneratedSoilSpring>, EditError> {
        let err = |msg: String| EditError::InvalidOperation(msg);
        // Adjacency: node -> [(member, other node)].
        let mut adj: HashMap<u32, Vec<(u32, u32)>> = HashMap::new();
        let mut seen: HashSet<u32> = HashSet::new();
        for &id in &def.members {
            if !seen.insert(id) {
                return Err(err(trf!(
                    "soil spring {}: element {} listed twice",
                    "土弹簧 {}：单元 {} 重复列出",
                    def.id,
                    id
                )));
            }
            let m = self.member(MemberId(id)).ok_or_else(|| {
                err(trf!(
                    "soil spring {}: element {} does not exist",
                    "土弹簧 {}：单元 {} 不存在",
                    def.id,
                    id
                ))
            })?;
            adj.entry(m.node_i.0).or_default().push((id, m.node_j.0));
            adj.entry(m.node_j.0).or_default().push((id, m.node_i.0));
        }
        for (&n, v) in &adj {
            if v.len() > 2 {
                return Err(err(trf!(
                    "soil spring {}: pile chain branches at node {} — split the definition",
                    "土弹簧 {}：桩链在节点 {} 处分支——请拆分定义",
                    def.id,
                    n
                )));
            }
        }
        // Connected components, each ordered as a simple path from
        // its higher end (top of pile first).
        let mut visited: HashSet<u32> = HashSet::new();
        let mut chains: Vec<Vec<u32>> = Vec::new(); // node sequences
        let mut starts: Vec<u32> = adj.keys().copied().collect();
        starts.sort_unstable();
        for s in starts {
            if visited.contains(&s) {
                continue;
            }
            // Collect the component.
            let mut comp: Vec<u32> = Vec::new();
            let mut stack = vec![s];
            let mut in_comp: HashSet<u32> = HashSet::new();
            while let Some(n) = stack.pop() {
                if !in_comp.insert(n) {
                    continue;
                }
                comp.push(n);
                for &(_, o) in &adj[&n] {
                    stack.push(o);
                }
            }
            for &n in &comp {
                visited.insert(n);
            }
            let ends: Vec<u32> = comp.iter().copied().filter(|n| adj[n].len() == 1).collect();
            if ends.len() != 2 {
                return Err(err(trf!(
                    "soil spring {}: pile chain is a closed loop — split the definition",
                    "土弹簧 {}：桩链为闭合环——请拆分定义",
                    def.id
                )));
            }
            let z = |n: u32| self.node(NodeId(n)).map_or(0.0, |q| q.z);
            let start = if z(ends[0]) >= z(ends[1]) {
                ends[0]
            } else {
                ends[1]
            };
            let mut seq = vec![start];
            let mut prev: Option<u32> = None;
            let mut at = start;
            loop {
                let next = adj[&at].iter().map(|&(_, o)| o).find(|&o| Some(o) != prev);
                match next {
                    Some(o) => {
                        seq.push(o);
                        prev = Some(at);
                        at = o;
                    }
                    None => break,
                }
            }
            chains.push(seq);
        }
        // Deterministic chain order: highest top node first.
        let z = |n: u32| self.node(NodeId(n)).map_or(0.0, |q| q.z);
        chains.sort_by(|a, b| {
            z(b[0])
                .total_cmp(&z(a[0]))
                .then(a[0].cmp(&b[0]))
                .then(a.len().cmp(&b.len()))
        });
        let b0 = def.b0_eff();
        let mut out = Vec::new();
        for (ci, seq) in chains.iter().enumerate() {
            let pos: Vec<[f64; 3]> = seq
                .iter()
                .map(|&n| {
                    self.node(NodeId(n))
                        .map(|q| [q.x, q.y, q.z])
                        .ok_or(EditError::NodeNotFound(NodeId(n)))
                })
                .collect::<Result<_, _>>()?;
            let seg: Vec<f64> = pos
                .windows(2)
                .map(|w| {
                    (w[1][0] - w[0][0])
                        .hypot(w[1][1] - w[0][1])
                        .hypot(w[1][2] - w[0][2])
                })
                .collect();
            let seg_inclined: Vec<bool> = pos
                .windows(2)
                .zip(&seg)
                .map(|(w, &l)| {
                    l > 0.0 && (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]) / l > INCLINED_SIN
                })
                .collect();
            for (j, &node) in seq.iter().enumerate() {
                let depth = def.ground_z - pos[j][2];
                if depth <= 0.0 {
                    continue; // at / above ground: no spring
                }
                let trib = match (j.checked_sub(1), seg.get(j)) {
                    (Some(a), Some(&b)) => 0.5 * (seg[a] + b),
                    (Some(a), None) => 0.5 * seg[a],
                    (None, Some(&b)) => 0.5 * b,
                    (None, None) => 0.0,
                };
                let kh = def.m * depth;
                let inclined =
                    (j > 0 && seg_inclined[j - 1]) || seg_inclined.get(j).copied().unwrap_or(false);
                out.push(GeneratedSoilSpring {
                    def_id: def.id,
                    def_name: def.name.clone(),
                    chain: ci,
                    node,
                    node_index: self
                        .node_index(NodeId(node))
                        .ok_or(EditError::NodeNotFound(NodeId(node)))?,
                    depth,
                    kh,
                    trib,
                    b0,
                    k: (kh * b0.0 * trib, kh * b0.1 * trib),
                    kind: def.kind,
                    inclined,
                    spring_index: out.len(),
                });
            }
        }
        Ok(out)
    }

    /// Expand every definition (definition order) with solver
    /// `spring_index` after the manual and B1a generated springs.
    pub fn soil_spring_expansion(&self) -> Result<Vec<GeneratedSoilSpring>, EditError> {
        let b = self.boundary();
        // B1a generated-spring count (per plate node), computed
        // arithmetically so a soil preview never depends on the
        // surface expansion succeeding.
        let surface_count: usize = b
            .surface_springs
            .iter()
            .flat_map(|d| d.plates.iter())
            .map(|&p| self.plates().plate(p).map_or(0, |pl| pl.nodes.len()))
            .sum();
        let offset = b.point_springs.len() + b.general_springs.len() + surface_count;
        let mut out = Vec::new();
        for def in &b.soil_springs {
            for mut g in self.soil_spring_preview(def)? {
                g.spring_index = offset + out.len();
                out.push(g);
            }
        }
        Ok(out)
    }

    /// Result rows of a displacement vector (global axes, 6 DOF
    /// per node in storage order), recovered from `−K·u`.
    pub fn soil_spring_rows(
        &self,
        expansion: &[GeneratedSoilSpring],
        displacements: &[f64],
    ) -> Vec<SoilSpringRow> {
        expansion
            .iter()
            .map(|g| {
                let b = g.node_index * 6;
                let ux = displacements.get(b).copied().unwrap_or(0.0);
                let uy = displacements.get(b + 1).copied().unwrap_or(0.0);
                SoilSpringRow {
                    def_id: g.def_id,
                    def_name: g.def_name.clone(),
                    node: g.node,
                    node_index: g.node_index,
                    depth: g.depth,
                    kh: g.kh,
                    trib: g.trib,
                    kx: g.k.0,
                    ky: g.k.1,
                    ux,
                    uy,
                    fx: -g.k.0 * ux,
                    fy: -g.k.1 * uy,
                    px: -g.kh * ux,
                    py: -g.kh * uy,
                }
            })
            .collect()
    }
}

#[cfg(test)]
#[path = "soil_spring_tests.rs"]
mod tests;
