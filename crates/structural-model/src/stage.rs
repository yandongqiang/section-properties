//! Civil NX roadmap phase P8: construction stage analysis data and the
//! glue to the staged solver in `structural_analysis::stage`.
//!
//! * **Groups** — Structure Groups (elements), Boundary Groups (support /
//!   spring nodes) and Load Groups (the loads of whole static load cases;
//!   a case's self weight is applied to each element as it is activated).
//! * **Construction stages** — activate / deactivate element groups (with
//!   the concrete age at activation), boundary groups, load groups and
//!   tendons; stage duration and additional steps.
//! * **CS Analysis Control** — creep / shrinkage switches, time steps,
//!   tendon time-dependent losses.
//! * **Time-dependent materials** and **tendons** live in
//!   [`crate::prestress_data`].
//!
//! Supports, springs and links that are in no boundary group are active
//! from the first stage; elements in no structure group are active from
//! the first stage with the first stage's default age.
//!
//! Everything is persisted in `LoadsData::stage` (optional, absent in older
//! projects) and edited through `EditModel::edit_loads` (one undo step).

use std::collections::HashMap;
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;
use structural_analysis::stage::{
    ConstructionStage, LoadPacket, StageBoundary, StageControl, StageSource, StageTendon,
    StagedModel, StagedResult, TimeDependentLaw,
};

use crate::edit_model::{EditModel, LoadCaseId};
use crate::prestress_data::{TdMaterial, TendonData, TendonLossRow};
use nx_i18n::trf;

/// A named group of elements (Structure Group) or nodes (Boundary Group).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct NamedGroup {
    pub name: String,
    /// Element ids (structure groups) or node ids (boundary groups).
    #[serde(default)]
    pub ids: Vec<u32>,
}

/// A Load Group: the loads of the listed static load cases.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct LoadGroup {
    pub name: String,
    #[serde(default)]
    pub cases: Vec<u32>,
}

/// An element-group activation: group name and concrete age (days).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GroupActivation {
    pub group: String,
    pub age: f64,
}

/// One construction stage (Civil NX *Define Construction Stage*).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct StageDef {
    pub name: String,
    /// Duration (days).
    pub duration: f64,
    pub elements_on: Vec<GroupActivation>,
    pub elements_off: Vec<String>,
    pub boundaries_on: Vec<String>,
    pub boundaries_off: Vec<String>,
    pub loads_on: Vec<String>,
    pub loads_off: Vec<String>,
    /// Tendons stressed at the stage start (tendon profile names).
    pub tendons_on: Vec<String>,
    /// Additional step times (days from the stage start).
    pub extra_steps: Vec<f64>,
}

/// Construction Stage Analysis Control.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CsControl {
    pub creep: bool,
    pub shrinkage: bool,
    /// Automatic time steps per stage (log-uniform).
    pub auto_steps: usize,
    /// Apply the tendons' time-dependent losses (relaxation, creep /
    /// shrinkage) over time.
    pub tendon_time_losses: bool,
}

impl Default for CsControl {
    fn default() -> Self {
        Self {
            creep: true,
            shrinkage: true,
            auto_steps: 10,
            tendon_time_losses: true,
        }
    }
}

/// All construction-stage input.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct ConstructionData {
    pub structure_groups: Vec<NamedGroup>,
    pub boundary_groups: Vec<NamedGroup>,
    pub load_groups: Vec<LoadGroup>,
    pub stages: Vec<StageDef>,
    pub control: CsControl,
    /// Time-dependent materials (creep / shrinkage / strength development)
    /// and their links to model materials.
    pub td_materials: Vec<TdMaterial>,
    /// `(material id, td material name)`.
    pub td_links: Vec<(u32, String)>,
    /// Tendon properties and profiles.
    pub tendons: TendonData,
    /// P10b: backward analysis settings / cable installation method.
    #[serde(skip_serializing_if = "crate::backward::CableInstall::is_default")]
    pub cable_install: crate::backward::CableInstall,
}

impl ConstructionData {
    pub fn is_default(&self) -> bool {
        self == &ConstructionData::default()
    }

    /// Validate names / references against the model.
    pub fn validate(&self, model: &EditModel) -> Result<(), String> {
        let uniq = |kind: &str, names: Vec<&str>| -> Result<(), String> {
            let mut seen = std::collections::HashSet::new();
            for n in names {
                if n.trim().is_empty() {
                    return Err(trf!("{kind}: empty name", "{kind}：名称为空"));
                }
                if !seen.insert(n) {
                    return Err(trf!(
                        "{kind} '{n}' is defined twice",
                        "{kind} '{n}' 重复定义"
                    ));
                }
            }
            Ok(())
        };
        uniq(
            "Structure group",
            self.structure_groups
                .iter()
                .map(|g| g.name.as_str())
                .collect(),
        )?;
        uniq(
            "Boundary group",
            self.boundary_groups
                .iter()
                .map(|g| g.name.as_str())
                .collect(),
        )?;
        uniq(
            "Load group",
            self.load_groups.iter().map(|g| g.name.as_str()).collect(),
        )?;
        uniq(
            "Construction stage",
            self.stages.iter().map(|g| g.name.as_str()).collect(),
        )?;
        uniq(
            "Time dependent material",
            self.td_materials.iter().map(|g| g.name.as_str()).collect(),
        )?;
        let members: std::collections::HashSet<u32> =
            model.members().iter().map(|m| m.id.0).collect();
        let nodes: std::collections::HashSet<u32> = model.nodes().iter().map(|n| n.id.0).collect();
        for g in &self.structure_groups {
            if let Some(i) = g.ids.iter().find(|i| !members.contains(i)) {
                return Err(trf!(
                    "Structure group '{}': element {i} does not exist",
                    "结构组 '{}'：单元 {i} 不存在",
                    g.name
                ));
            }
        }
        for g in &self.boundary_groups {
            if let Some(i) = g.ids.iter().find(|i| !nodes.contains(i)) {
                return Err(trf!(
                    "Boundary group '{}': node {i} does not exist",
                    "边界组 '{}'：节点 {i} 不存在",
                    g.name
                ));
            }
        }
        for g in &self.load_groups {
            if let Some(c) = g
                .cases
                .iter()
                .find(|c| model.load_case(LoadCaseId(**c)).is_none())
            {
                return Err(trf!(
                    "Load group '{}': load case #{c} does not exist",
                    "荷载组 '{}'：荷载工况 #{c} 不存在",
                    g.name
                ));
            }
        }
        let has = |v: &[NamedGroup], n: &str| v.iter().any(|g| g.name == n);
        for s in &self.stages {
            let bad = |what: &str, n: &str| {
                Err(trf!(
                    "Stage '{}': {what} '{n}' does not exist",
                    "施工阶段 '{}'：{what} '{n}' 不存在",
                    s.name
                ))
            };
            if !(s.duration.is_finite() && s.duration >= 0.0) {
                return Err(trf!(
                    "Stage '{}': duration must be ≥ 0",
                    "施工阶段 '{}'：持续时间必须 ≥ 0",
                    s.name
                ));
            }
            for a in &s.elements_on {
                if !has(&self.structure_groups, &a.group) {
                    return bad("structure group", &a.group);
                }
                if !(a.age.is_finite() && a.age > 0.0) {
                    return Err(trf!(
                        "Stage '{}': age of '{}' must be > 0 days",
                        "施工阶段 '{}'：'{}' 的龄期必须 > 0 天",
                        s.name,
                        a.group
                    ));
                }
            }
            for n in &s.elements_off {
                if !has(&self.structure_groups, n) {
                    return bad("structure group", n);
                }
            }
            for n in s.boundaries_on.iter().chain(&s.boundaries_off) {
                if !has(&self.boundary_groups, n) {
                    return bad("boundary group", n);
                }
            }
            for n in s.loads_on.iter().chain(&s.loads_off) {
                if !self.load_groups.iter().any(|g| &g.name == n) {
                    return bad("load group", n);
                }
            }
            for n in &s.tendons_on {
                if !self.tendons.profiles.iter().any(|t| &t.name == n) {
                    return bad("tendon", n);
                }
            }
            if let Some(t) = s
                .extra_steps
                .iter()
                .find(|t| !(t.is_finite() && **t > 0.0 && **t <= s.duration))
            {
                return Err(trf!(
                    "Stage '{}': additional step {t} d is outside (0, duration]",
                    "施工阶段 '{}'：追加步骤 {t} d 超出 (0, 持续时间] 范围",
                    s.name
                ));
            }
        }
        for (mid, td) in &self.td_links {
            if !model.materials().iter().any(|m| m.id.0 == *mid) {
                return Err(trf!(
                    "Time dependent link: material #{mid} does not exist",
                    "时间依存性材料连接：材料 #{mid} 不存在"
                ));
            }
            if !self.td_materials.iter().any(|t| &t.name == td) {
                return Err(trf!(
                    "Time dependent link: '{td}' is not defined",
                    "时间依存性材料连接：'{td}' 未定义"
                ));
            }
        }
        for t in &self.td_materials {
            t.validate().map_err(|e| {
                trf!(
                    "Time dependent material '{}': {e}",
                    "时间依存性材料 '{}'：{e}",
                    t.name
                )
            })?;
        }
        self.tendons.validate(model)?;
        Ok(())
    }
}

/// Construction-stage results kept with the analysis.
#[derive(Clone)]
pub struct StageResults {
    pub stage_names: Vec<String>,
    pub result: StagedResult,
    /// Final-stage "CS" cases: one per [`StageSource`] plus `Summation`
    /// (index 5).
    pub cs_cases: Vec<(String, FrameAnalysisResult3D)>,
    /// Tendon loss table (immediate + time-dependent, per tendon / point).
    pub tendon_losses: Vec<TendonLossRow>,
    /// Members active at each stage end (model order).
    pub active: Vec<Vec<bool>>,
    /// Per member (model order): `(global time of first activation, concrete
    /// age at activation)` in days — `None` if never activated.
    pub birth: Vec<Option<(f64, f64)>>,
}

/// Names of the CS cases (index = `DynSource::Cs` id).
pub const CS_CASES: [&str; 6] = [
    "Dead Load (CS)",
    "Tendon (CS)",
    "Creep Secondary (CS)",
    "Shrinkage Secondary (CS)",
    "Erection Load (CS)",
    "Summation (CS)",
];

impl StageResults {
    /// Number of steps.
    pub fn n_steps(&self) -> usize {
        self.result.steps.len()
    }

    /// Full result of a step.
    pub fn step_result(&self, step: usize) -> Option<FrameAnalysisResult3D> {
        let s = self.result.steps.get(step)?;
        Some(self.result.to_result(&s.total))
    }

    /// Concrete age (days) of member `mi` at global time `t`.
    pub fn concrete_age(&self, mi: usize, t: f64) -> Option<f64> {
        let (t0, a0) = (*self.birth.get(mi)?)?;
        Some(a0 + (t - t0).max(0.0))
    }

    /// Label of a step.
    pub fn step_label(&self, step: usize) -> Option<String> {
        let s = self.result.steps.get(step)?;
        let name = self.stage_names.get(s.stage)?;
        Some(if s.step == 0 {
            format!("{name}: First step (t = {:.2} d)", s.time)
        } else {
            format!("{name}: step {} (t = {:.2} d)", s.step, s.time)
        })
    }

    /// Index of the last step of each stage.
    pub fn stage_last_steps(&self) -> Vec<usize> {
        let mut v = Vec::new();
        for (i, s) in self.result.steps.iter().enumerate() {
            if self
                .result
                .steps
                .get(i + 1)
                .is_none_or(|n| n.stage != s.stage)
            {
                v.push(i);
            }
        }
        v
    }
}

impl ConstructionData {
    /// Effective time-dependent material of an element: the linked TD
    /// material with, when `h_auto` is on and the element has a section
    /// polygon, h = 2A/u of that section (P9).  Returns the material and
    /// the section id the notional size came from (`None` = manual h).
    pub fn member_td(
        &self,
        model: &EditModel,
        m: &crate::edit_model::EditMember,
    ) -> Option<(TdMaterial, Option<u32>)> {
        let mid = m.material?.0;
        let (_, name) = self.td_links.iter().find(|(id, _)| *id == mid)?;
        let mut td = self.td_materials.iter().find(|t| &t.name == name)?.clone();
        if td.h_auto
            && let Some(h) =
                crate::psc_design::member_notional_size(model, m, td.inner_perimeter_factor)
        {
            td.h_mm = h;
            return Some((td, m.section_id.map(|s| s.0)));
        }
        Some((td, None))
    }
}

/// Per-material time-dependent law with a fixed notional size (from the
/// TD material) — adapter to the solver trait.
#[derive(Debug)]
struct LawAdapter(TdMaterial);

impl TimeDependentLaw for LawAdapter {
    fn creep(&self, t: f64, t0: f64) -> f64 {
        self.0.creep(t, t0)
    }
    fn shrinkage(&self, t: f64) -> f64 {
        self.0.shrinkage(t)
    }
    fn modulus_ratio(&self, t: f64) -> f64 {
        self.0.modulus_ratio(t)
    }
}

impl EditModel {
    /// Construction-stage input.
    pub fn construction(&self) -> &ConstructionData {
        &self.loads().stage
    }

    /// Build the staged model.  Returns `None` without stages.
    pub fn staged_model(&self) -> Result<Option<(StagedModel, Vec<TendonLossRow>)>, String> {
        let ci = &self.construction().cable_install;
        let values: Vec<_> = self.install_by_index().into_iter().collect();
        let r = self.staged_model_with(ci.method, &values)?;
        if ci.method == 0 || ci.adjust_loads.is_empty() {
            return Ok(r);
        }
        // P10c: solved closure adjustment loads (counterweight / jacking).
        let Some((sm, rows)) = r else { return Ok(None) };
        let mut adj = Vec::new();
        for a in &ci.adjust_loads {
            let node = self
                .nodes()
                .iter()
                .position(|n| n.id.0 == a.node)
                .ok_or_else(|| {
                    trf!(
                        "closure adjustment: node {} not found",
                        "合龙调整：节点 {} 未找到",
                        a.node
                    )
                })?;
            let stage = |name: &str| {
                sm.stages
                    .iter()
                    .position(|s| s.name == name)
                    .ok_or_else(|| {
                        trf!(
                            "closure adjustment: stage '{name}' not found",
                            "合龙调整：施工阶段“{name}”未找到"
                        )
                    })
            };
            adj.push(structural_analysis::stage::ClosureAdjustment {
                name: a.kind.clone(),
                apply_stage: stage(&a.apply_stage)?,
                remove_stage: stage(&a.remove_stage)?,
                load: structural_analysis::stage::LoadPacket {
                    nodal: vec![(
                        node,
                        sm.nodal_in_node_frame(
                            node,
                            [a.force[0], a.force[1], a.force[2], 0.0, 0.0, 0.0],
                        ),
                    )],
                    member: Vec::new(),
                },
                lower: None,
            });
        }
        let ones = vec![1.0; adj.len()];
        Ok(Some((sm.with_closure_adjustments(&adj, &ones), rows)))
    }

    /// P10b: staged model with the cable installation `method` (0 pretension
    /// load groups, 1 tensions, 2 unstressed lengths; values by member
    /// index, missing tension = 0).
    pub fn staged_model_with(
        &self,
        method: u8,
        values: &[(usize, crate::backward::CableInstallValue)],
    ) -> Result<Option<(StagedModel, Vec<TendonLossRow>)>, String> {
        let cs = self.construction();
        if cs.stages.is_empty() {
            return Ok(None);
        }
        cs.validate(self)?;
        cs.cable_install.validate()?;
        let first = self
            .load_cases()
            .first()
            .ok_or("Construction stage analysis needs at least one load case")?
            .id;
        let base = self
            .to_frame_model_for_case(first)
            .map_err(|e| e.message())?;
        let node_idx: HashMap<u32, usize> = self
            .nodes()
            .iter()
            .enumerate()
            .map(|(i, n)| (n.id.0, i))
            .collect();
        let mem_idx: HashMap<u32, usize> = self
            .members()
            .iter()
            .enumerate()
            .map(|(i, m)| (m.id.0, i))
            .collect();
        let nm = self.members().len();

        // ── Time-dependent laws per member (via material links). ─────────
        // P9: with auto notional size, one law per (TD material, section).
        let mut laws: Vec<Arc<dyn TimeDependentLaw>> = Vec::new();
        let mut law_of: HashMap<(String, Option<u32>), usize> = HashMap::new();
        let member_law: Vec<Option<usize>> = self
            .members()
            .iter()
            .map(|m| {
                let (td, key_sec) = cs.member_td(self, m)?;
                let key = (td.name.clone(), key_sec);
                Some(*law_of.entry(key).or_insert_with(|| {
                    laws.push(Arc::new(LawAdapter(td)));
                    laws.len() - 1
                }))
            })
            .collect();

        // ── Boundaries. ──────────────────────────────────────────────────
        let mut boundaries = Vec::new();
        // node index → boundary indices (supports + springs).
        let mut at_node: HashMap<usize, Vec<usize>> = HashMap::new();
        for (nid, spec) in self.supports() {
            let n = node_idx[&nid.0];
            let d = spec.dofs();
            at_node.entry(n).or_default().push(boundaries.len());
            boundaries.push(StageBoundary::Fix {
                node: n,
                dofs: std::array::from_fn(|k| d[k].is_some()),
            });
        }
        for s in base.springs() {
            at_node.entry(s.node).or_default().push(boundaries.len());
            boundaries.push(StageBoundary::Spring(*s));
        }
        let first_links = boundaries.len();
        for l in base.links() {
            boundaries.push(StageBoundary::Link(*l));
        }
        let group_bnd = |g: &str| -> Vec<usize> {
            cs.boundary_groups
                .iter()
                .filter(|b| b.name == g)
                .flat_map(|b| b.ids.iter())
                .filter_map(|id| at_node.get(&node_idx[id]))
                .flatten()
                .copied()
                .collect()
        };
        let mut grouped_bnd = vec![false; boundaries.len()];
        for g in &cs.boundary_groups {
            for b in group_bnd(&g.name) {
                grouped_bnd[b] = true;
            }
        }
        for g in grouped_bnd.iter_mut().skip(first_links) {
            *g = false;
        }

        // ── Load packets: non-self-weight loads per load group. ──────────
        let mut packets: Vec<LoadPacket> = Vec::new();
        let mut lg_packet: HashMap<&str, usize> = HashMap::new();
        let mut lg_sw: HashMap<&str, bool> = HashMap::new();
        for g in &cs.load_groups {
            let mut pk = LoadPacket::default();
            let mut sw = false;
            for &c in &g.cases {
                let id = LoadCaseId(c);
                let case = self.load_case(id).ok_or("load case vanished")?;
                sw |= case.self_weight;
                let mut tmp = self.clone();
                tmp.set_case_self_weight(id, false)
                    .map_err(|e| e.message())?;
                let fm = tmp.to_frame_model_for_case(id).map_err(|e| e.message())?;
                let mut nodal: HashMap<usize, [f64; 6]> = HashMap::new();
                for &(n, d, v) in fm.nodal_forces() {
                    nodal.entry(n).or_insert([0.0; 6])[d] += v;
                }
                let mut nodal: Vec<_> = nodal.into_iter().collect();
                nodal.sort_by_key(|(n, _)| *n);
                pk.nodal.extend(nodal);
                pk.member.extend(fm.member_loads().iter().copied());
            }
            lg_packet.insert(g.name.as_str(), packets.len());
            lg_sw.insert(g.name.as_str(), sw);
            packets.push(pk);
        }
        // Self-weight loads of every member (applied per activation).
        let sw_loads = self.self_weight_member_loads().map_err(|e| e.message())?;

        // ── Tendons. ─────────────────────────────────────────────────────
        let (tendons, tendon_names, loss_rows) = cs.tendons.stage_tendons(self, &base, cs)?;

        // ── Stages. ──────────────────────────────────────────────────────
        let sg_members = |g: &str| -> Vec<usize> {
            cs.structure_groups
                .iter()
                .filter(|s| s.name == g)
                .flat_map(|s| s.ids.iter())
                .filter_map(|id| mem_idx.get(id).copied())
                .collect()
        };
        let mut grouped_mem = vec![false; nm];
        for g in &cs.structure_groups {
            for m in sg_members(&g.name) {
                grouped_mem[m] = true;
            }
        }
        let mut stages = Vec::new();
        let mut active = vec![false; nm];
        let mut lg_active: HashMap<&str, bool> = HashMap::new();
        // Self-weight packets currently applied per load group.
        let mut sw_packets: HashMap<&str, Vec<usize>> = HashMap::new();
        for (si, s) in cs.stages.iter().enumerate() {
            let mut st = ConstructionStage {
                name: s.name.clone(),
                duration: s.duration,
                extra_steps: s.extra_steps.clone(),
                ..Default::default()
            };
            let mut newly = Vec::new();
            if si == 0 {
                let age0 = s.elements_on.first().map_or(28.0, |a| a.age);
                for (m, &grouped) in grouped_mem.iter().enumerate().take(nm) {
                    if !grouped {
                        st.activate_members.push((m, age0));
                        newly.push(m);
                    }
                }
                for (b, g) in grouped_bnd.iter().enumerate() {
                    if !g {
                        st.activate_boundaries.push(b);
                    }
                }
            }
            for g in &s.elements_off {
                for m in sg_members(g) {
                    if active[m] {
                        st.deactivate_members.push(m);
                        active[m] = false;
                    }
                }
            }
            for a in &s.elements_on {
                for m in sg_members(&a.group) {
                    if !active[m] && !newly.contains(&m) {
                        st.activate_members.push((m, a.age));
                        newly.push(m);
                    }
                }
            }
            for &m in &newly {
                active[m] = true;
            }
            for g in &s.boundaries_off {
                st.deactivate_boundaries.extend(group_bnd(g));
            }
            for g in &s.boundaries_on {
                st.activate_boundaries.extend(group_bnd(g));
            }
            for g in &s.loads_off {
                if lg_active.insert(g.as_str(), false) == Some(true) {
                    st.deactivate_loads.push(lg_packet[g.as_str()]);
                    st.deactivate_loads
                        .extend(sw_packets.remove(g.as_str()).unwrap_or_default());
                }
            }
            // Self weight of newly activated members for already active groups.
            let sw_of = |members: &[usize]| -> LoadPacket {
                LoadPacket {
                    nodal: Vec::new(),
                    member: members
                        .iter()
                        .flat_map(|&m| sw_loads[m].iter().copied())
                        .collect(),
                }
            };
            for (g, on) in lg_active.iter() {
                if *on && lg_sw[g] && !newly.is_empty() {
                    let pk = sw_of(&newly);
                    if !pk.member.is_empty() {
                        sw_packets.entry(g).or_default().push(packets.len());
                        st.activate_loads.push(packets.len());
                        packets.push(pk);
                    }
                }
            }
            for g in &s.loads_on {
                if lg_active.insert(g.as_str(), true) != Some(true) {
                    st.activate_loads.push(lg_packet[g.as_str()]);
                    if lg_sw[g.as_str()] {
                        let on: Vec<usize> = (0..nm).filter(|&m| active[m]).collect();
                        let pk = sw_of(&on);
                        if !pk.member.is_empty() {
                            sw_packets
                                .entry(g.as_str())
                                .or_default()
                                .push(packets.len());
                            st.activate_loads.push(packets.len());
                            packets.push(pk);
                        }
                    }
                }
            }
            for t in &s.tendons_on {
                if let Some(k) = tendon_names.iter().position(|n| n == t) {
                    st.activate_tendons.push(k);
                }
            }
            stages.push(st);
        }
        let control = StageControl {
            creep: cs.control.creep,
            shrinkage: cs.control.shrinkage,
            auto_steps: cs.control.auto_steps.max(1),
        };
        let tendons: Vec<StageTendon> = if cs.control.tendon_time_losses {
            tendons
        } else {
            tendons
                .into_iter()
                .map(|t| StageTendon {
                    remaining: Vec::new(),
                    span_remaining: Vec::new(),
                    ..t
                })
                .collect()
        };
        let cable_members: Vec<bool> = self
            .members()
            .iter()
            .map(|m| self.cable().element(m.id.0).is_some())
            .collect();
        if method != 0 {
            // P10b: cables of structure groups are installed by tension /
            // unstressed length; pretension-only load groups are skipped.
            let pt_cases: std::collections::HashSet<u32> =
                self.cable().pretensions.iter().map(|p| p.case).collect();
            let skip: Vec<usize> = cs
                .load_groups
                .iter()
                .filter(|g| !g.cases.is_empty() && g.cases.iter().all(|c| pt_cases.contains(c)))
                .filter_map(|g| lg_packet.get(g.name.as_str()).copied())
                .collect();
            let val: HashMap<usize, crate::backward::CableInstallValue> =
                values.iter().copied().collect();
            for (si, st) in stages.iter_mut().enumerate() {
                st.activate_loads.retain(|p| !skip.contains(p));
                st.deactivate_loads.retain(|p| !skip.contains(p));
                if si == 0 {
                    // Ungrouped cables stay stress-free members of stage 0.
                    continue;
                }
                let (cab, rest): (Vec<_>, Vec<_>) = st
                    .activate_members
                    .drain(..)
                    .partition(|(m, _)| cable_members[*m]);
                st.activate_members = rest;
                for (m, _) in cab {
                    let v = val.get(&m).copied().unwrap_or_default();
                    if method == 1 {
                        st.tension_members.push((m, v.force));
                    } else {
                        if v.l0 <= 0.0 {
                            return Err(trf!(
                                "stage '{}': cable {} has no unstressed length — run the backward analysis and apply it first",
                                "施工阶段 '{}'：索 {} 无无应力长度 — 请先运行倒拆分析并应用结果",
                                st.name,
                                self.members()[m].id.0
                            ));
                        }
                        st.unstressed_members.push((m, v.l0));
                    }
                }
            }
        }
        Ok(Some((
            StagedModel {
                base,
                laws,
                member_law,
                boundaries,
                packets,
                tendons,
                stages,
                control,
                cable_members,
            },
            loss_rows,
        )))
    }

    /// Run the construction-stage analysis (`None` without stages).
    pub fn run_stages(&self) -> Result<Option<StageResults>, String> {
        let Some((sm, tendon_losses)) = self.staged_model()? else {
            return Ok(None);
        };
        let result = sm
            .analyze()
            .map_err(|e| trf!("construction stage analysis: {e}", "施工阶段分析：{e}"))?;
        let mut birth: Vec<Option<(f64, f64)>> = vec![None; self.members().len()];
        for (si, st) in sm.stages.iter().enumerate() {
            let Some(t0) = result.steps.iter().find(|s| s.stage == si).map(|s| s.time) else {
                continue;
            };
            for &(m, age) in &st.activate_members {
                if let Some(b) = birth.get_mut(m)
                    && b.is_none()
                {
                    *b = Some((t0, age));
                }
            }
        }
        let end = result
            .stage_ends
            .last()
            .ok_or("construction stage analysis produced no stage")?;
        let mut cs_cases: Vec<(String, FrameAnalysisResult3D)> = StageSource::ALL
            .iter()
            .map(|s| {
                (
                    CS_CASES[*s as usize].to_string(),
                    result.to_result(&end.by_source[*s as usize]),
                )
            })
            .collect();
        let last = result.steps.last().ok_or("no step")?;
        cs_cases.push((CS_CASES[5].to_string(), result.to_result(&last.total)));
        let active = result
            .stage_ends
            .iter()
            .map(|e| e.active_members.clone())
            .collect();
        Ok(Some(StageResults {
            stage_names: self
                .construction()
                .stages
                .iter()
                .map(|s| s.name.clone())
                .collect(),
            result,
            cs_cases,
            tendon_losses,
            active,
            birth,
        }))
    }
}

/// P8 demo: the P7 30+40+30 m girder built span by span (three stages of
/// 14 d, one parabolic tendon per span stressed with its span), then the
/// pavement and 10 years of creep and shrinkage.  JTG C50, RH 80 %.
pub fn p8_demo_bridge() -> EditModel {
    use crate::edit_model::MemberUniformLoad3D;
    use crate::prestress_data::{TendonProfileDef, TendonProperty};
    let mut m = crate::moving::p7_demo_bridge();
    let row = crate::properties::material_db_lookup("JTG 3362-2018", "C50").expect("C50 row");
    let mid = m
        .add_material(crate::properties::MaterialProp::from_db(
            m.next_material_id(),
            row,
        ))
        .unwrap();
    let ids: Vec<crate::edit_model::MemberId> = m.members().iter().map(|x| x.id).collect();
    m.assign_properties(&ids, Some(mid), None).unwrap();
    let sidl = m.add_load_case("SIDL").unwrap();
    m.set_active_case(sidl).unwrap();
    for id in &ids {
        // Pavement + barriers ≈ 45 kN/m, downward (local z = global +Y).
        m.set_member_uniform_load(
            *id,
            MemberUniformLoad3D {
                qx: 0.0,
                qy: 0.0,
                qz: -45.0e3,
            },
        )
        .unwrap();
    }
    m.set_active_case(LoadCaseId(0)).unwrap();
    let node_at = |m: &EditModel, x: f64| {
        m.nodes()
            .iter()
            .find(|n| (n.x - x).abs() < 1e-6)
            .map(|n| n.id.0)
            .unwrap()
    };
    let (n0, n30, n70, n100) = (
        node_at(&m, 0.0),
        node_at(&m, 30.0),
        node_at(&m, 70.0),
        node_at(&m, 100.0),
    );
    let span = |a: f64, b: f64| -> Vec<u32> {
        m.members()
            .iter()
            .filter(|e| {
                let xi = m.node(e.node_i).unwrap().x;
                xi >= a - 1e-6 && xi < b - 1e-6
            })
            .map(|e| e.id.0)
            .collect()
    };
    let (s1, s2, s3) = (span(0.0, 30.0), span(30.0, 70.0), span(70.0, 100.0));
    let dl = m.load_cases()[0].id.0;
    m.edit_loads(|l| {
        let c = &mut l.stage;
        for (n, ids) in [("S1", &s1), ("S2", &s2), ("S3", &s3)] {
            c.structure_groups.push(NamedGroup {
                name: n.into(),
                ids: ids.clone(),
            });
        }
        for (n, ids) in [("B1", vec![n0, n30]), ("B2", vec![n70]), ("B3", vec![n100])] {
            c.boundary_groups.push(NamedGroup {
                name: n.into(),
                ids,
            });
        }
        c.load_groups.push(LoadGroup {
            name: "Self weight".into(),
            cases: vec![dl],
        });
        c.load_groups.push(LoadGroup {
            name: "Pavement".into(),
            cases: vec![sidl.0],
        });
        c.td_materials.push(crate::prestress_data::TdMaterial {
            name: "C50 (JTG)".into(),
            h_mm: 400.0,
            ..Default::default()
        });
        c.td_links.push((mid.0, "C50 (JTG)".into()));
        c.tendons.properties.push(TendonProperty {
            name: "15.2-19 x4".into(),
            area: 4.0 * 19.0 * 140.0e-6,
            ..Default::default()
        });
        for (n, ids, l) in [("T1", &s1, 30.0), ("T2", &s2, 40.0), ("T3", &s3, 30.0)] {
            c.tendons.profiles.push(TendonProfileDef {
                name: n.into(),
                property: "15.2-19 x4".into(),
                members: ids.clone(),
                // Eccentricity along local z (up): 0.9 m below the centroid.
                axis: 2,
                points: vec![[0.0, 0.0], [l / 2.0, -0.9], [l, 0.0]],
                jacking: 2,
                ..Default::default()
            });
        }
        let st = |name: &str, dur: f64, g: &str, b: &str, t: &str| StageDef {
            name: name.into(),
            duration: dur,
            elements_on: vec![GroupActivation {
                group: g.into(),
                age: 7.0,
            }],
            boundaries_on: vec![b.into()],
            tendons_on: vec![t.into()],
            ..Default::default()
        };
        let mut cs1 = st("CS1", 14.0, "S1", "B1", "T1");
        cs1.loads_on.push("Self weight".into());
        c.stages.push(cs1);
        c.stages.push(st("CS2", 14.0, "S2", "B2", "T2"));
        c.stages.push(st("CS3", 14.0, "S3", "B3", "T3"));
        c.stages.push(StageDef {
            name: "CS4 (10 years)".into(),
            duration: 3650.0,
            loads_on: vec!["Pavement".into()],
            ..Default::default()
        });
    })
    .unwrap();
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_state::{ActiveResult, Project};

    #[test]
    fn demo_bridge_stages_run_and_round_trip() {
        let m = p8_demo_bridge();
        let s = serde_json::to_string(&m.loads().stage).unwrap();
        let back: ConstructionData = serde_json::from_str(&s).unwrap();
        assert_eq!(&back, m.construction());
        // Old projects: no `stage` key.
        let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
        assert!(old.stage.is_default());
        let mut p = Project::empty();
        p.load_model("p8".into(), m);
        p.solve().unwrap();
        let a = p.analysis.as_ref().unwrap();
        let st = a.stages.as_ref().unwrap();
        assert_eq!(st.stage_last_steps().len(), 4);
        assert_eq!(st.cs_cases.len(), 6);
        // Stage 1: only span 1 active.
        assert!(st.active[0].iter().filter(|x| **x).count() == 6);
        assert!(st.active[3].iter().all(|x| *x));
        // Summation = sum of the sources (index 4 = My, vertical bending
        // with the Civil NX axes: local z up).
        let sum = &st.cs_cases[5].1;
        let parts: f64 = (0..5)
            .map(|k| st.cs_cases[k].1.member_end_forces[10][4])
            .sum();
        assert!(
            (parts - sum.member_end_forces[10][4]).abs()
                < 1e-6 * sum.member_end_forces[10][4].abs().max(1.0)
        );
        // Creep changes the forces of this indeterminate girder.
        assert!(st.cs_cases[2].1.member_end_forces[10][4].abs() > 1.0);
        // Tendon losses: friction + anchorage at every station, final < transfer.
        assert!(!st.tendon_losses.is_empty());
        for r in &st.tendon_losses {
            assert!(r.final_stress < r.after_es && r.after_es <= r.after_anchorage + 1e-6);
        }
        eprintln!("first rows {:?}", &st.tendon_losses[..2]);
        // Stage step selectable for display.
        p.set_active_dynamic(ActiveResult::Stage, 0);
        assert!(p.analysis_result().is_some());
        p.set_active_dynamic(ActiveResult::CsCase, 5);
        assert!(p.analysis_result().is_some());
    }

    #[test]
    fn validation_errors() {
        let m = p8_demo_bridge();
        let mut c = m.construction().clone();
        c.stages[0].elements_on[0].group = "nope".into();
        assert!(c.validate(&m).is_err());
        let mut c = m.construction().clone();
        c.stages[1].extra_steps = vec![99.0];
        assert!(c.validate(&m).is_err());
        let mut c = m.construction().clone();
        c.tendons.profiles[0].points.pop();
        assert!(c.validate(&m).is_err());
        let mut c = m.construction().clone();
        c.tendons.properties[0].con_ratio = 0.9;
        assert!(c.validate(&m).is_err());
    }
}
