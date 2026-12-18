//! Material/contact nonlinear analysis (nonlinear-deepening round):
//! concentrated plastic hinges with a softening backbone, compression-/
//! tension-only gap links with simplified friction, load / displacement /
//! cylindrical arc-length control and construction-stage carry-over,
//! wrapping `structural_analysis::nonlinear_frame` / `nonlinear_stages`.
//!
//! The load pattern is a whole static load case: its nodal loads plus the
//! equivalent nodal loads of its member loads (via
//! `FrameSolver3D::load_vector_global`, the same helper the pushover
//! gravity preload uses) are scaled by λ; an optional gravity case acts
//! in full as a constant preload.  Member loads therefore act only as
//! lumped equivalent nodal loads — their within-member distribution does
//! not interact with hinge formation (**partial**, warned at run time).
//!
//! Honest limits (partial): frame members only (shells/solids/links/
//! springs are not in the tangent), small-displacement stiffness (no
//! P-Δ/corotational update in this solver), total-deformation hinge
//! backbone (unloading retraces it; no hysteresis, cyclic degradation or
//! axial–moment interaction), simplified Coulomb friction without slip
//! history.  Backbone defaults are partial (no verified FEMA 356 table);
//! every value is GUI-editable with reset.

use serde::{Deserialize, Serialize};
use structural_analysis::{
    ControlMode, FrameSolver3D, GapKind, GapLink, HingeAssignment, HingeBackbone, HingeState,
    NonlinearOptions, nonlinear_frame, nonlinear_stages,
};

use crate::edit_model::{EditModel, LoadCaseId, MemberId, NodalLoadSpec, NodeId};
use nx_i18n::trf;

/// One explicitly assigned hinge (selected-members mode).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct HingeAssignDef {
    pub member_id: u32,
    /// 0 = i end, 1 = j end.
    pub end: u8,
    /// Local bending axis: 1 = y, 2 = z.
    pub axis: u8,
    /// Yield-moment override M_y (kN·m); 0 = the default backbone M_y.
    /// M_u scales with the override (0 default M_u ⇒ 1.1·M_y).
    pub my_knm: f64,
}

impl Default for HingeAssignDef {
    fn default() -> Self {
        Self {
            member_id: 0,
            end: 0,
            axis: 2,
            my_knm: 0.0,
        }
    }
}

/// One gap link definition (node ids, GUI units).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GapDef {
    pub node_i: u32,
    pub node_j: u32,
    /// Closure direction (global, normalised by the solver): the
    /// direction in which `u_j − u_i` closes the gap.
    pub dir: [f64; 3],
    /// Axial stiffness k (kN/m).
    pub stiffness_kn_m: f64,
    /// Initial opening / slack (mm).
    pub gap_mm: f64,
    /// 0 = compression-only (contact), 1 = tension-only (slack tie).
    pub kind: u8,
    /// Friction coefficient μ (0 = frictionless, partial model).
    pub friction_mu: f64,
}

impl Default for GapDef {
    fn default() -> Self {
        Self {
            node_i: 0,
            node_j: 0,
            dir: [0.0, 0.0, 1.0],
            stiffness_kn_m: 100_000.0,
            gap_mm: 0.0,
            kind: 0,
            friction_mu: 0.0,
        }
    }
}

/// Nonlinear settings (persisted in `LoadsData::nonlinear`).
/// Backbone defaults are partial; every value is GUI-editable.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct NonlinearSettings {
    /// 0 = load control, 1 = displacement control, 2 = arc-length.
    pub control: u8,
    /// Pattern load case id (u32::MAX = first case), scaled by λ.
    pub pattern_case: u32,
    /// Gravity preload case id (u32::MAX = none), applied in full.
    pub gravity_case: u32,
    /// Control node id (0 = highest node).
    pub control_node: u32,
    /// Control direction 0/1/2 = X/Y/Z.
    pub control_dir: u8,
    /// Target control displacement (m; displacement/arc-length control).
    pub target_disp: f64,
    /// Target load factor λ (load control).
    pub target_lambda: f64,
    pub steps: u32,
    pub max_iterations: u32,
    pub tolerance: f64,
    /// Arc-length ψ scale (0 = automatic).
    pub arc_length_scale: f64,
    /// Default hinge backbone: M_y (kN·m).
    pub my_knm: f64,
    /// M_u (kN·m); 0 = 1.1·M_y.
    pub mu_knm: f64,
    pub theta_y: f64,
    pub theta_u: f64,
    /// Residual moment after softening, as a ratio of M_u (1 = plateau).
    pub residual_ratio: f64,
    /// 0 = hinges at all member ends (both bending axes, released ends
    /// skipped), 1 = only the explicit `assignments`.
    pub hinge_mode: u8,
    pub assignments: Vec<HingeAssignDef>,
    pub gaps: Vec<GapDef>,
    /// Run `stage_cases` sequentially with state carry-over (partial:
    /// pattern/gravity are stage totals, λ is the factor on each new
    /// stage's pattern — see `nonlinear_stages`).
    pub stage_mode: bool,
    pub stage_cases: Vec<u32>,
}

impl Default for NonlinearSettings {
    fn default() -> Self {
        Self {
            control: 1,
            pattern_case: u32::MAX,
            gravity_case: u32::MAX,
            control_node: 0,
            control_dir: 0,
            target_disp: 0.15,
            target_lambda: 1.0,
            steps: 50,
            max_iterations: 50,
            tolerance: 1.0e-8,
            arc_length_scale: 0.0,
            my_knm: 100.0,
            mu_knm: 0.0,
            theta_y: 0.005,
            theta_u: 0.02,
            residual_ratio: 1.0,
            hinge_mode: 0,
            assignments: Vec::new(),
            gaps: Vec::new(),
            stage_mode: false,
            stage_cases: Vec::new(),
        }
    }
}

impl NonlinearSettings {
    pub fn is_default(&self) -> bool {
        self == &Self::default()
    }

    /// Backbone for a hinge whose M_y is `my_knm` (kN·m).
    fn backbone(&self, my_knm: f64) -> HingeBackbone {
        let mu_knm = if self.mu_knm > 0.0 {
            // Scale the entered M_u with the M_y override ratio.
            self.mu_knm * my_knm / self.my_knm.max(1e-12)
        } else {
            1.1 * my_knm
        };
        HingeBackbone {
            my: my_knm * 1000.0,
            mu: mu_knm.max(my_knm) * 1000.0,
            theta_y: self.theta_y,
            theta_u: self.theta_u,
            residual_ratio: self.residual_ratio,
        }
    }
}

/// Per-hinge result row (model ids, GUI units).
#[derive(Debug, Clone, PartialEq)]
pub struct NonlinearHingeRow {
    pub member_id: u32,
    pub end: usize,
    pub axis: usize,
    pub theta: f64,
    pub moment_knm: f64,
    /// "elastic" / "yielded" / "ultimate" / "residual".
    pub state: &'static str,
}

/// Per-gap result row (model ids, GUI units).
#[derive(Debug, Clone, PartialEq)]
pub struct NonlinearGapRow {
    pub node_i: u32,
    pub node_j: u32,
    /// 0 = compression-only, 1 = tension-only.
    pub kind: u8,
    pub active: bool,
    pub force_kn: f64,
    pub closure_mm: f64,
    pub friction_kn: f64,
}

/// One construction stage's headline numbers (stage mode).
#[derive(Debug, Clone, PartialEq)]
pub struct NonlinearStageRow {
    pub case_name: String,
    pub final_lambda: f64,
    pub final_disp: f64,
    pub converged_steps: usize,
    pub mechanism: bool,
}

/// Output bundle of one nonlinear run (job payload / GUI state).
#[derive(Debug, Clone, PartialEq)]
pub struct NonlinearOutput {
    /// Settings the run used (report export).
    pub settings: NonlinearSettings,
    /// (control displacement m, λ) curve, stages concatenated.
    pub curve: Vec<[f64; 2]>,
    pub peak_lambda: f64,
    pub peak_disp: f64,
    pub final_lambda: f64,
    pub final_disp: f64,
    pub converged_steps: usize,
    pub iterations_total: usize,
    pub gap_switches: usize,
    /// Stopped before the target (mechanism / Newton failure).
    pub mechanism: bool,
    pub hinges: Vec<NonlinearHingeRow>,
    pub gaps: Vec<NonlinearGapRow>,
    pub stages: Vec<NonlinearStageRow>,
    pub warnings: Vec<String>,
    /// Final full displacement vector (global DOF order).
    pub final_displacements: Vec<f64>,
}

impl NonlinearOutput {
    pub fn summary(&self) -> String {
        let yielded = self.hinges.iter().filter(|h| h.state != "elastic").count();
        trf!(
            "Nonlinear: {} hinges ({} yielded), peak λ = {:.3} at {:.3} m, final λ = {:.3}{}",
            "非线性：{} 个铰（{} 个屈服），峰值 λ = {:.3}（位移 {:.3} m），最终 λ = {:.3}{}",
            self.hinges.len(),
            yielded,
            self.peak_lambda,
            self.peak_disp,
            self.final_lambda,
            if self.mechanism {
                trf!(" (stopped: mechanism)", "（已停止：机构）")
            } else {
                String::new()
            }
        )
    }
}

fn highest_node(model: &EditModel) -> Option<usize> {
    model
        .nodes()
        .iter()
        .enumerate()
        .max_by(|a, b| {
            a.1.z
                .partial_cmp(&b.1.z)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
}

/// Load vector of one case (nodal + equivalent nodal member loads).
fn case_load_vector(model: &EditModel, case: LoadCaseId) -> Result<Vec<f64>, String> {
    let frame = model
        .to_frame_model_for_case(case)
        .map_err(|e| e.message())?;
    Ok(FrameSolver3D::from_model(&frame)
        .map_err(|e| format!("{e}"))?
        .load_vector_global())
}

/// Run the nonlinear analysis from the stored settings.
pub fn run_nonlinear(model: &EditModel) -> Result<NonlinearOutput, String> {
    run_nonlinear_settings(model, &model.loads().nonlinear.clone())
}

/// Run with explicit settings (tests / demo).
pub fn run_nonlinear_settings(
    model: &EditModel,
    s: &NonlinearSettings,
) -> Result<NonlinearOutput, String> {
    let mut warnings: Vec<String> = Vec::new();
    let first_case = model
        .load_cases()
        .first()
        .ok_or_else(|| trf!("no load case", "没有荷载工况"))?
        .id;
    let resolve_case = |id: u32| -> Option<LoadCaseId> {
        if id == u32::MAX {
            None
        } else {
            model.load_case(LoadCaseId(id)).map(|c| c.id)
        }
    };
    let pattern_case = resolve_case(s.pattern_case).unwrap_or(first_case);
    let frame = model
        .to_frame_model_for_case(pattern_case)
        .map_err(|e| e.message())?;
    let gravity = match resolve_case(s.gravity_case) {
        Some(g) => case_load_vector(model, g)?,
        None => Vec::new(),
    };

    // Hinges.
    let mut hinges: Vec<HingeAssignment> = Vec::new();
    let mut hinge_ids: Vec<u32> = Vec::new();
    if s.hinge_mode == 0 {
        let mut skipped = 0usize;
        for (mi, m) in model.members().iter().enumerate() {
            for end in 0..2 {
                for axis in 1..=2 {
                    if m.releases[end * 3 + axis] {
                        skipped += 1;
                        continue;
                    }
                    hinges.push(HingeAssignment {
                        member: mi,
                        end,
                        axis,
                        backbone: s.backbone(s.my_knm),
                    });
                    hinge_ids.push(m.id.0);
                }
            }
        }
        if skipped > 0 {
            warnings.push(trf!(
                "{} released member end(s) skipped (a pin carries no hinge moment)",
                "已跳过 {} 个释放杆端（铰接端不承受铰弯矩）",
                skipped
            ));
        }
    } else {
        for a in &s.assignments {
            let Some(mi) = model.member_index(MemberId(a.member_id)) else {
                warnings.push(trf!(
                    "hinge assignment: member {} not found — skipped",
                    "铰指定：未找到单元 {}——已跳过",
                    a.member_id
                ));
                continue;
            };
            let (end, axis) = ((a.end.min(1)) as usize, (a.axis.clamp(1, 2)) as usize);
            if hinges
                .iter()
                .any(|h| h.member == mi && h.end == end && h.axis == axis)
            {
                warnings.push(trf!(
                    "hinge assignment: duplicate at member {} end {} axis {} — skipped",
                    "铰指定：单元 {} 端 {} 轴 {} 重复——已跳过",
                    a.member_id,
                    end,
                    axis
                ));
                continue;
            }
            if model.members()[mi].releases[end * 3 + axis] {
                warnings.push(trf!(
                    "hinge assignment: member {} end {} axis {} is released (pin) — skipped",
                    "铰指定：单元 {} 端 {} 轴 {} 已释放（铰接）——已跳过",
                    a.member_id,
                    end,
                    axis
                ));
                continue;
            }
            let my = if a.my_knm > 0.0 { a.my_knm } else { s.my_knm };
            hinges.push(HingeAssignment {
                member: mi,
                end,
                axis,
                backbone: s.backbone(my),
            });
            hinge_ids.push(a.member_id);
        }
    }

    // Gaps.
    let mut gaps: Vec<GapLink> = Vec::new();
    let mut gap_defs: Vec<GapDef> = Vec::new();
    for g in &s.gaps {
        let (Some(ni), Some(nj)) = (
            model.node_index(NodeId(g.node_i)),
            model.node_index(NodeId(g.node_j)),
        ) else {
            warnings.push(trf!(
                "gap link: node {} or {} not found — skipped",
                "间隙连接：未找到节点 {} 或 {}——已跳过",
                g.node_i,
                g.node_j
            ));
            continue;
        };
        gaps.push(GapLink {
            node_i: ni,
            node_j: nj,
            direction: g.dir,
            stiffness: g.stiffness_kn_m * 1000.0,
            gap: g.gap_mm / 1000.0,
            kind: if g.kind == 1 {
                GapKind::TensionOnly
            } else {
                GapKind::CompressionOnly
            },
            friction_mu: g.friction_mu,
        });
        gap_defs.push(*g);
    }

    let control = if s.control_node != 0 {
        model.node_index(NodeId(s.control_node)).ok_or_else(|| {
            trf!(
                "control node {} not found",
                "未找到控制节点 {}",
                s.control_node
            )
        })?
    } else {
        highest_node(model).ok_or_else(|| trf!("no nodes", "没有节点"))?
    };
    let control_dof = 6 * control + (s.control_dir.min(2)) as usize;

    let base = NonlinearOptions {
        pattern: Vec::new(),
        gravity,
        control_dof,
        target_disp: s.target_disp,
        target_lambda: s.target_lambda,
        steps: s.steps.max(1) as usize,
        max_iterations: s.max_iterations.max(1) as usize,
        tolerance: s.tolerance,
        control: match s.control {
            0 => ControlMode::Load,
            2 => ControlMode::ArcLength,
            _ => ControlMode::Displacement,
        },
        arc_length_scale: s.arc_length_scale,
        hinges,
        gaps,
        initial_state: None,
    };

    warnings.push(trf!(
        "member loads act as lumped equivalent nodal loads only; within-member distribution does not interact with hinge formation (partial)",
        "杆件荷载仅以等效节点荷载作用；杆内分布不与铰形成耦合（partial）"
    ));

    let (results, stage_rows) = if s.stage_mode {
        if s.stage_cases.is_empty() {
            return Err(trf!(
                "stage mode is on but no stage cases are listed",
                "已开启施工阶段模式，但未列出阶段工况"
            ));
        }
        let mut opts_list = Vec::new();
        let mut names = Vec::new();
        for &cid in &s.stage_cases {
            let case = resolve_case(cid)
                .ok_or_else(|| trf!("stage load case {} not found", "未找到阶段工况 {}", cid))?;
            let pattern = case_load_vector(model, case)?;
            if pattern.iter().all(|v| *v == 0.0) {
                return Err(trf!(
                    "stage load case {} has no loads — the pattern is zero",
                    "阶段工况 {} 没有荷载——荷载模式为零",
                    cid
                ));
            }
            let mut o = base.clone();
            o.pattern = pattern;
            opts_list.push(o);
            names.push(
                model
                    .load_case(case)
                    .map(|c| c.name.clone())
                    .unwrap_or_default(),
            );
        }
        let results = nonlinear_stages(&frame, &opts_list).map_err(|e| format!("{e}"))?;
        let rows = results
            .iter()
            .zip(&names)
            .map(|(r, name)| NonlinearStageRow {
                case_name: name.clone(),
                final_lambda: r.final_lambda,
                final_disp: r.final_disp,
                converged_steps: r.converged_steps,
                mechanism: r.mechanism,
            })
            .collect();
        (results, rows)
    } else {
        let pattern = case_load_vector(model, pattern_case)?;
        if pattern.iter().all(|v| *v == 0.0) {
            return Err(trf!(
                "pattern load case has no loads — add nodal/member loads or pick another case",
                "模式工况没有荷载——请添加节点/杆件荷载或改选工况"
            ));
        }
        let mut o = base;
        o.pattern = pattern;
        let r = nonlinear_frame(&frame, &o).map_err(|e| format!("{e}"))?;
        (vec![r], Vec::new())
    };

    // Merge stage results: curve concatenated, statuses from the last.
    let mut curve: Vec<[f64; 2]> = Vec::new();
    let (mut steps, mut iters, mut switches) = (0usize, 0usize, 0usize);
    for (i, r) in results.iter().enumerate() {
        // Skip the duplicated joint point between stages.
        let skip = if i == 0 { 0 } else { 1 };
        curve.extend(r.curve.iter().skip(skip).copied());
        steps += r.converged_steps;
        iters += r.iterations_total;
        switches += r.gap_switches;
        for w in &r.warnings {
            // The frame was built from the pattern case, so it still
            // carries that case's loads; they act through the extracted
            // pattern/gravity vectors, not as extra model loads.
            if w.starts_with("nonlinear ignores model member/nodal loads") {
                continue;
            }
            if !warnings.contains(w) {
                warnings.push(w.clone());
            }
        }
    }
    let last = results.last().expect("at least one result");
    let (peak_disp, peak_lambda) = curve
        .iter()
        .max_by(|a, b| a[1].partial_cmp(&b[1]).unwrap_or(std::cmp::Ordering::Equal))
        .map(|p| (p[0], p[1]))
        .unwrap_or((0.0, 0.0));
    let hinges = last
        .hinge_status
        .iter()
        .enumerate()
        .map(|(i, h)| NonlinearHingeRow {
            member_id: hinge_ids.get(i).copied().unwrap_or(0),
            end: h.end,
            axis: h.axis,
            theta: h.theta,
            moment_knm: h.moment / 1000.0,
            state: match h.state {
                HingeState::Elastic => "elastic",
                HingeState::Yielded => "yielded",
                HingeState::Ultimate => "ultimate",
                HingeState::Residual => "residual",
            },
        })
        .collect();
    let gaps = last
        .gap_status
        .iter()
        .enumerate()
        .map(|(i, g)| {
            let d = gap_defs.get(i).copied().unwrap_or_default();
            NonlinearGapRow {
                node_i: d.node_i,
                node_j: d.node_j,
                kind: d.kind,
                active: g.active,
                force_kn: g.force / 1000.0,
                closure_mm: g.closure * 1000.0,
                friction_kn: g.friction_force / 1000.0,
            }
        })
        .collect();
    Ok(NonlinearOutput {
        settings: s.clone(),
        curve,
        peak_lambda,
        peak_disp,
        final_lambda: last.final_lambda,
        final_disp: last.final_disp,
        converged_steps: steps,
        iterations_total: iters,
        gap_switches: switches,
        mechanism: last.mechanism,
        hinges,
        gaps,
        stages: stage_rows,
        warnings,
        final_displacements: last.final_state.displacement.clone(),
    })
}

/// CSV of the load–displacement curve + hinge/gap status tables.
pub fn nonlinear_csv(out: &NonlinearOutput) -> String {
    let mut s = String::from("control_disp_m,lambda\n");
    for p in &out.curve {
        s.push_str(&format!("{:.8e},{:.8e}\n", p[0], p[1]));
    }
    s.push_str("\nhinge,member_id,end,axis,theta_rad,moment_kNm,state\n");
    for (i, h) in out.hinges.iter().enumerate() {
        s.push_str(&format!(
            "{},{},{},{},{:.8e},{:.4},{}\n",
            i + 1,
            h.member_id,
            h.end,
            h.axis,
            h.theta,
            h.moment_knm,
            h.state
        ));
    }
    s.push_str("\ngap,node_i,node_j,kind,active,force_kN,closure_mm,friction_kN\n");
    for (i, g) in out.gaps.iter().enumerate() {
        s.push_str(&format!(
            "{},{},{},{},{},{:.4},{:.4},{:.4}\n",
            i + 1,
            g.node_i,
            g.node_j,
            if g.kind == 1 {
                "tension-only"
            } else {
                "compression-only"
            },
            g.active,
            g.force_kn,
            g.closure_mm,
            g.friction_kn
        ));
    }
    s
}

/// Markdown report of one run (settings headline + curve peak + status
/// tables + warnings; partial limits stated).
pub fn nonlinear_report(s: &NonlinearSettings, out: &NonlinearOutput) -> String {
    let mut r = String::new();
    r.push_str(&trf!(
        "# Nonlinear analysis (hinge / gap / arc-length)\n\n",
        "# 非线性分析（塑性铰 / 间隙 / 弧长法）\n\n"
    ));
    r.push_str(&trf!(
        "- Control: {} · steps {} · max iterations {} · tolerance {:.1e}\n",
        "- 控制方式：{} · 步数 {} · 最大迭代 {} · 容差 {:.1e}\n",
        match s.control {
            0 => trf!("load", "荷载"),
            2 => trf!("arc-length", "弧长法"),
            _ => trf!("displacement", "位移"),
        },
        s.steps,
        s.max_iterations,
        s.tolerance
    ));
    r.push_str(&trf!(
        "- Hinge backbone (partial defaults): My = {:.1} kN·m, Mu = {}, θy = {:.4}, θu = {:.4}, residual ratio = {:.2}\n",
        "- 铰骨架（partial 默认值）：My = {:.1} kN·m，Mu = {}，θy = {:.4}，θu = {:.4}，残余比 = {:.2}\n",
        s.my_knm,
        if s.mu_knm > 0.0 {
            format!("{:.1} kN·m", s.mu_knm)
        } else {
            "1.1·My".to_string()
        },
        s.theta_y,
        s.theta_u,
        s.residual_ratio
    ));
    r.push_str(&format!("- {}\n", out.summary()));
    r.push_str(&trf!(
        "- Converged steps {}, Newton iterations {}, gap switches {}{}\n\n",
        "- 收敛步 {}，Newton 迭代 {}，间隙开合切换 {}{}\n\n",
        out.converged_steps,
        out.iterations_total,
        out.gap_switches,
        if out.mechanism {
            trf!(
                ", stopped before target (mechanism)",
                "，未达目标即停止（机构）"
            )
        } else {
            String::new()
        }
    ));
    if !out.stages.is_empty() {
        r.push_str(&trf!(
            "## Stages\n\n| Case | Final λ | Final disp (m) | Steps | Mechanism |\n|---|---|---|---|---|\n",
            "## 施工阶段\n\n| 工况 | 最终 λ | 最终位移 (m) | 步数 | 机构 |\n|---|---|---|---|---|\n"
        ));
        for st in &out.stages {
            r.push_str(&format!(
                "| {} | {:.4} | {:.4} | {} | {} |\n",
                st.case_name, st.final_lambda, st.final_disp, st.converged_steps, st.mechanism
            ));
        }
        r.push('\n');
    }
    r.push_str(&trf!(
        "## Hinges\n\n| Member | End | Axis | θ (rad) | M (kN·m) | State |\n|---|---|---|---|---|---|\n",
        "## 塑性铰\n\n| 单元 | 端 | 轴 | θ (rad) | M (kN·m) | 状态 |\n|---|---|---|---|---|---|\n"
    ));
    for h in &out.hinges {
        r.push_str(&format!(
            "| {} | {} | {} | {:.5} | {:.2} | {} |\n",
            h.member_id, h.end, h.axis, h.theta, h.moment_knm, h.state
        ));
    }
    if !out.gaps.is_empty() {
        r.push_str(&trf!(
            "\n## Gap links\n\n| Node i | Node j | Kind | Active | Force (kN) | Closure (mm) | Friction (kN) |\n|---|---|---|---|---|---|---|\n",
            "\n## 间隙连接\n\n| 节点 i | 节点 j | 类型 | 激活 | 力 (kN) | 闭合 (mm) | 摩擦 (kN) |\n|---|---|---|---|---|---|---|\n"
        ));
        for g in &out.gaps {
            r.push_str(&format!(
                "| {} | {} | {} | {} | {:.2} | {:.3} | {:.2} |\n",
                g.node_i,
                g.node_j,
                if g.kind == 1 {
                    "tension-only"
                } else {
                    "compression-only"
                },
                g.active,
                g.force_kn,
                g.closure_mm,
                g.friction_kn
            ));
        }
    }
    r.push_str(&trf!(
        "\n## Limits (partial)\n\nFrame members only; small-displacement stiffness (no P-Δ/corotational); total-deformation backbone (no hysteresis or axial–moment interaction); member loads lumped to equivalent nodal loads; simplified friction without slip history.\n",
        "\n## 局限（partial）\n\n仅框架杆件；小位移刚度（无 P-Δ/共转更新）；全变形骨架（无滞回与轴力-弯矩耦合）；杆件荷载集总为等效节点荷载；简化摩擦无滑移历史。\n"
    ));
    if !out.warnings.is_empty() {
        r.push_str(&trf!("\n## Warnings\n\n", "\n## 警告\n\n"));
        for w in &out.warnings {
            r.push_str(&format!("- {w}\n"));
        }
    }
    r
}

/// Demo preset: portal frame with a gravity case, a lateral pattern case,
/// softening hinges at all ends and a slack tension-only diagonal gap
/// tie, ready to run from the Nonlinear dialog.
pub fn nonlinear_demo() -> EditModel {
    let mut m = crate::model::build_portal_edit();
    // Portal nodes in storage order: base L/R, roof L/R.
    let (base_l, roof_l, roof_r) = (m.nodes()[0].id, m.nodes()[2].id, m.nodes()[3].id);
    // DL (active, first case): gravity nodal loads at the roof; clear the
    // portal's built-in lateral load first.
    m.set_nodal_load(
        roof_l,
        NodalLoadSpec::new(0.0, 0.0, -20_000.0, 0.0, 0.0, 0.0),
    )
    .expect("demo gravity load");
    m.set_nodal_load(
        roof_r,
        NodalLoadSpec::new(0.0, 0.0, -20_000.0, 0.0, 0.0, 0.0),
    )
    .expect("demo gravity load");
    let dl = m.load_cases()[0].id;
    let push = m.add_load_case("NL-PUSH").expect("demo pattern case");
    m.set_active_case(push).expect("demo active case");
    m.set_nodal_load(
        roof_l,
        NodalLoadSpec::new(25_000.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    )
    .expect("demo pattern load");
    m.set_nodal_load(
        roof_r,
        NodalLoadSpec::new(25_000.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    )
    .expect("demo pattern load");
    m.set_active_case(dl).expect("demo active case");
    let settings = NonlinearSettings {
        pattern_case: push.0,
        gravity_case: dl.0,
        control_node: roof_l.0,
        target_disp: 0.15,
        steps: 40,
        my_knm: 15.0,
        theta_y: 0.004,
        residual_ratio: 0.85,
        gaps: vec![GapDef {
            node_i: base_l.0,
            node_j: roof_r.0,
            // Closure direction = −diagonal: extension of the tie
            // (roof moving +X) is −closure, engaging the tension-only gap.
            dir: [-0.8, 0.0, -0.6],
            stiffness_kn_m: 1_000.0,
            gap_mm: 5.0,
            kind: 1,
            friction_mu: 0.0,
        }],
        ..Default::default()
    };
    m.edit_loads(|d| d.nonlinear = settings)
        .expect("demo nonlinear settings");
    m
}

#[cfg(test)]
#[path = "nonlinear_tests.rs"]
mod tests;
