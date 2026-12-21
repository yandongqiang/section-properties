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
    ConcreteParams, ControlMode, DeviceKind, DeviceLink, EigenOptions, FibreAssignment,
    FibreGeometry, FibreSection, FibreShape, FrameModel3D, FrameSolver3D, GapKind, GapLink,
    HingeAssignment, HingeBackbone, HingeState, HysteresisModel, HysteresisParams,
    NonlinearOptions, NonlinearThOptions, NonlinearThResult, SteelModel, SteelParams, ThExcitation,
    generate_section, hysteresis_loop, modal_analysis_with, moment_curvature, nonlinear_frame,
    nonlinear_stages, nonlinear_time_history, pm_interaction, rayleigh_from_freqs,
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

/// Fibre section definition + assignment (F2).  GUI units
/// (mm / MPa / GPa); defaults partial, every value editable.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FibreSettings {
    /// 0 = off, 1 = all members, 2 = selected `member_ids`.
    pub assign_mode: u8,
    pub member_ids: Vec<u32>,
    /// 0 RC rectangle, 1 RC circle, 2 steel I, 3 steel box, 4 steel tube.
    pub shape: u8,
    /// Depth (local y) / diameter (mm).
    pub depth_mm: f64,
    /// Width (local z) (mm).
    pub width_mm: f64,
    /// Cover to rebar centroid (mm).
    pub cover_mm: f64,
    /// Flange / wall thickness (mm).
    pub flange_t_mm: f64,
    /// Web / side-wall thickness (mm).
    pub web_t_mm: f64,
    pub bar_dia_mm: f64,
    pub bars_layer: u32,
    pub bars_side: u32,
    pub bars_ring: u32,
    pub grid_y: u32,
    pub grid_z: u32,
    /// Gauss-Lobatto points per sub-element.
    pub ip_count: u32,
    /// Internal sub-elements per member.
    pub sub_elements: u32,
    // Concrete (partial defaults).
    pub fck_mpa: f64,
    pub ec_gpa: f64,
    pub eps_c0: f64,
    pub eps_cu: f64,
    pub ft_mpa: f64,
    /// Confinement factor K >= 1 (Mander-lite, partial).
    pub confinement: f64,
    pub concrete_residual: f64,
    pub tension_factor: f64,
    // Steel (partial defaults).
    pub fy_mpa: f64,
    pub es_gpa: f64,
    pub hardening_ratio: f64,
    /// 0 bilinear kinematic, 1 Menegotto-Pinto.
    pub steel_model: u8,
    pub mp_r0: f64,
    pub mp_a1: f64,
    /// M-phi preview: axial force (kN, tension +), phi max (1/m),
    /// axis 1 = y / 2 = z.
    pub mphi_axial_kn: f64,
    pub mphi_phi_max: f64,
    pub mphi_axis: u8,
}

impl Default for FibreSettings {
    fn default() -> Self {
        Self {
            assign_mode: 0,
            member_ids: Vec::new(),
            shape: 0,
            depth_mm: 600.0,
            width_mm: 300.0,
            cover_mm: 40.0,
            flange_t_mm: 16.0,
            web_t_mm: 10.0,
            bar_dia_mm: 20.0,
            bars_layer: 3,
            bars_side: 0,
            bars_ring: 8,
            grid_y: 20,
            grid_z: 6,
            ip_count: 5,
            sub_elements: 4,
            fck_mpa: 30.0,
            ec_gpa: 30.0,
            eps_c0: 0.002,
            eps_cu: 0.0035,
            ft_mpa: 2.0,
            confinement: 1.0,
            concrete_residual: 0.2,
            tension_factor: 10.0,
            fy_mpa: 400.0,
            es_gpa: 200.0,
            hardening_ratio: 0.01,
            steel_model: 0,
            mp_r0: 20.0,
            mp_a1: 0.0,
            mphi_axial_kn: 0.0,
            mphi_phi_max: 0.06,
            mphi_axis: 2,
        }
    }
}

impl FibreSettings {
    /// Build the fibre section (SI) from these settings.
    pub fn build_section(&self) -> Result<FibreSection, String> {
        let shape = match self.shape {
            1 => FibreShape::RcCircle,
            2 => FibreShape::SteelI,
            3 => FibreShape::SteelBox,
            4 => FibreShape::SteelTube,
            _ => FibreShape::RcRectangle,
        };
        let g = FibreGeometry {
            shape,
            depth: self.depth_mm / 1000.0,
            width: self.width_mm / 1000.0,
            cover: self.cover_mm / 1000.0,
            flange_t: self.flange_t_mm / 1000.0,
            web_t: self.web_t_mm / 1000.0,
            bar_dia: self.bar_dia_mm / 1000.0,
            bars_layer: self.bars_layer as usize,
            bars_side: self.bars_side as usize,
            bars_ring: self.bars_ring as usize,
            grid_y: self.grid_y.max(1) as usize,
            grid_z: self.grid_z.max(1) as usize,
        };
        let concrete = ConcreteParams {
            fck: self.fck_mpa * 1.0e6,
            ec: self.ec_gpa * 1.0e9,
            eps_c0: self.eps_c0,
            eps_cu: self.eps_cu,
            ft: self.ft_mpa * 1.0e6,
            confinement: self.confinement,
            residual_ratio: self.concrete_residual,
            tension_ultimate_factor: self.tension_factor,
        };
        let steel = SteelParams {
            fy: self.fy_mpa * 1.0e6,
            es: self.es_gpa * 1.0e9,
            hardening_ratio: self.hardening_ratio,
            model: if self.steel_model == 1 {
                SteelModel::MenegottoPinto
            } else {
                SteelModel::BilinearKinematic
            },
            mp_r0: self.mp_r0,
            mp_a1: self.mp_a1,
        };
        generate_section(&g, concrete, steel).map_err(|e| format!("{e}"))
    }
}

/// Hinge hysteresis settings (F2; defaults partial).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct HysteresisSettings {
    /// 0 backbone, 1 bilinear kinematic, 2 Clough, 3 Takeda.
    pub model: u8,
    /// Unloading stiffness degradation exponent alpha.
    pub alpha: f64,
    /// Takeda pinching point ratios.
    pub pinch_theta: f64,
    pub pinch_moment: f64,
    /// Preview loop amplitude as a multiple of theta_y.
    pub loop_amplitude_ratio: f64,
}

impl Default for HysteresisSettings {
    fn default() -> Self {
        Self {
            model: 0,
            alpha: 0.4,
            pinch_theta: 0.5,
            pinch_moment: 0.25,
            loop_amplitude_ratio: 4.0,
        }
    }
}

impl HysteresisSettings {
    pub fn params(&self) -> HysteresisParams {
        HysteresisParams {
            model: match self.model {
                1 => HysteresisModel::BilinearKinematic,
                2 => HysteresisModel::Clough,
                3 => HysteresisModel::Takeda,
                _ => HysteresisModel::Backbone,
            },
            alpha: self.alpha,
            pinch_theta: self.pinch_theta,
            pinch_moment: self.pinch_moment,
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
    /// Fibre section definition + assignment (F2).
    pub fibre: FibreSettings,
    /// Hinge hysteresis law (F2).
    pub hysteresis: HysteresisSettings,
    /// F4: include seismic isolation/damping devices as nonlinear
    /// links (two horizontal directions; vertical/rotational
    /// equivalent springs stay linear-model only, partial).
    pub use_devices: bool,
    /// F4 nonlinear time history: adaptive sub-step depth.
    pub th_substep_depth: u32,
    /// PP2b hysteresis recording cap (points per hinge / device /
    /// fibre series; 0 = off).  Default 10 000.
    #[serde(default = "default_th_history_max_points")]
    pub th_history_max_points: u32,
}

fn default_th_history_max_points() -> u32 {
    10_000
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
            fibre: FibreSettings::default(),
            hysteresis: HysteresisSettings::default(),
            use_devices: true,
            th_substep_depth: 5,
            th_history_max_points: 10_000,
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
    /// Dissipated hysteresis energy (J; F2).
    pub dissipated_j: f64,
}

/// Per-fibre-element result row (model ids, GUI units; F2).
#[derive(Debug, Clone, PartialEq)]
pub struct NonlinearFibreRow {
    pub member_id: u32,
    pub max_curvature: f64,
    pub max_moment_knm: f64,
    pub axial_kn: f64,
    pub yielded_fibres: usize,
    pub total_fibres: usize,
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

/// Per-device-link result row (F4; two rows per seismic device,
/// global X and Y).
#[derive(Debug, Clone, PartialEq)]
pub struct NonlinearDeviceRow {
    pub device_id: u32,
    /// 0 = global X, 1 = global Y.
    pub dir: usize,
    pub deform_mm: f64,
    pub force_kn: f64,
    pub peak_deform_mm: f64,
    pub peak_force_kn: f64,
    pub dissipated_j: f64,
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
    /// Fibre element status (F2; empty when fibre is off).
    pub fibres: Vec<NonlinearFibreRow>,
    /// Device link status (F4).
    pub devices: Vec<NonlinearDeviceRow>,
    pub stages: Vec<NonlinearStageRow>,
    pub warnings: Vec<String>,
    /// Final full displacement vector (global DOF order).
    pub final_displacements: Vec<f64>,
}

impl NonlinearOutput {
    pub fn summary(&self) -> String {
        let yielded = self.hinges.iter().filter(|h| h.state != "elastic").count();
        if !self.fibres.is_empty() {
            let fy: usize = self.fibres.iter().map(|f| f.yielded_fibres).sum();
            let ft: usize = self.fibres.iter().map(|f| f.total_fibres).sum();
            return trf!(
                "Nonlinear (fibre): {} fibre elements ({}/{} fibres yielded), peak λ = {:.3} at {:.3} m, final λ = {:.3}{}",
                "非线性（纤维）：{} 个纤维单元（{}/{} 根纤维屈服），峰值 λ = {:.3}（位移 {:.3} m），最终 λ = {:.3}{}",
                self.fibres.len(),
                fy,
                ft,
                self.peak_lambda,
                self.peak_disp,
                self.final_lambda,
                if self.mechanism {
                    trf!(" (stopped: mechanism)", "（已停止：机构）")
                } else {
                    String::new()
                }
            );
        }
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

struct BuiltNonlinear {
    frame: FrameModel3D,
    base: NonlinearOptions,
    hinge_ids: Vec<u32>,
    gap_defs: Vec<GapDef>,
    fibre_ids: Vec<u32>,
    device_meta: Vec<(u32, usize)>,
    warnings: Vec<String>,
    pattern_case: LoadCaseId,
}

fn build_nonlinear(model: &EditModel, s: &NonlinearSettings) -> Result<BuiltNonlinear, String> {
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

    // Fibre elements (F2).  Members with end releases are skipped
    // (the fibre element has no release condensation, partial);
    // hinges on fibre members are dropped (one nonlinearity per
    // member).
    let mut fibres: Vec<FibreAssignment> = Vec::new();
    let mut fibre_ids: Vec<u32> = Vec::new();
    if s.fibre.assign_mode != 0 {
        let section = s.fibre.build_section()?;
        let wanted: Vec<usize> = if s.fibre.assign_mode == 1 {
            (0..model.members().len()).collect()
        } else {
            let mut v = Vec::new();
            for id in &s.fibre.member_ids {
                match model.member_index(MemberId(*id)) {
                    Some(mi) => v.push(mi),
                    None => warnings.push(trf!(
                        "fibre assignment: member {} not found — skipped",
                        "纤维指定：未找到单元 {}——已跳过",
                        id
                    )),
                }
            }
            v
        };
        let mut skipped_release = 0usize;
        for mi in wanted {
            if fibres.iter().any(|f: &FibreAssignment| f.member == mi) {
                continue;
            }
            if model.members()[mi].releases.iter().any(|r| *r) {
                skipped_release += 1;
                continue;
            }
            fibres.push(FibreAssignment {
                member: mi,
                section: section.clone(),
                ip_count: s.fibre.ip_count.clamp(2, 12) as usize,
                sub_elements: s.fibre.sub_elements.clamp(1, 16) as usize,
            });
            fibre_ids.push(model.members()[mi].id.0);
        }
        if skipped_release > 0 {
            warnings.push(trf!(
                "{} member(s) with end releases skipped for fibre assignment (partial)",
                "已跳过 {} 个带杆端释放的单元的纤维指定（partial）",
                skipped_release
            ));
        }
        if !fibres.is_empty() {
            let before = hinges.len();
            let kept: Vec<usize> = (0..hinges.len())
                .filter(|&i| !fibres.iter().any(|f| f.member == hinges[i].member))
                .collect();
            if kept.len() < before {
                warnings.push(trf!(
                    "{} hinge(s) on fibre members dropped (one nonlinearity per member)",
                    "已移除纤维单元上的 {} 个铰（每单元一种非线性）",
                    before - kept.len()
                ));
                hinges = kept.iter().map(|&i| hinges[i]).collect();
                hinge_ids = kept.iter().map(|&i| hinge_ids[i]).collect();
            }
        }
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

    // Seismic devices (F4): two horizontal nonlinear links each.
    // The linear model carries them as equivalent-stiffness links,
    // which the nonlinear tangent ignores, so there is no double
    // counting; vertical/rotational springs are not carried
    // (partial, warned).
    let mut devices: Vec<DeviceLink> = Vec::new();
    let mut device_meta: Vec<(u32, usize)> = Vec::new();
    if s.use_devices {
        for d in &model.boundary().seismic_devices {
            let (Some(ni), Some(nj)) = (
                model.node_index(NodeId(d.node_i)),
                model.node_index(NodeId(d.node_j)),
            ) else {
                warnings.push(trf!(
                    "seismic device {}: node not found — skipped",
                    "隔震/减震装置 {}：未找到节点——已跳过",
                    d.id
                ));
                continue;
            };
            for dir in 0..2 {
                let mut direction = [0.0; 3];
                direction[dir] = 1.0;
                let link = match d.kind {
                    1 => DeviceLink {
                        node_i: ni,
                        node_j: nj,
                        direction,
                        kind: DeviceKind::Bilinear,
                        k1: d.weight / d.radius.max(1.0e-9) + d.mu * d.weight / d.dy.max(1.0e-4),
                        k2: d.weight / d.radius.max(1.0e-9),
                        qd: d.mu * d.weight,
                        dy: d.dy,
                        ..Default::default()
                    },
                    2 => DeviceLink {
                        node_i: ni,
                        node_j: nj,
                        direction,
                        kind: DeviceKind::Viscous,
                        c_damp: d.c_damp,
                        alpha_exp: d.alpha_exp,
                        f_max: d.f_max,
                        ..Default::default()
                    },
                    _ => DeviceLink {
                        node_i: ni,
                        node_j: nj,
                        direction,
                        kind: DeviceKind::Bilinear,
                        k1: d.k1,
                        k2: d.k2,
                        qd: d.qd,
                        dy: d.dy,
                        ..Default::default()
                    },
                };
                devices.push(link);
                device_meta.push((d.id, dir));
            }
        }
        if !devices.is_empty() {
            warnings.push(trf!(
            "seismic devices act as horizontal nonlinear links; vertical/rotational equivalent springs are not in the nonlinear tangent (partial)",
            "隔震/减震装置以水平非线性连接作用；竖向/转动等效弹簧不在非线性切线内（partial）"
        ));
        }
    }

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
        fibres,
        hysteresis: s.hysteresis.params(),
        devices,
        initial_state: None,
    };
    Ok(BuiltNonlinear {
        frame,
        base,
        hinge_ids,
        gap_defs,
        fibre_ids,
        device_meta,
        warnings,
        pattern_case,
    })
}

/// Run with explicit settings (tests / demo).
pub fn run_nonlinear_settings(
    model: &EditModel,
    s: &NonlinearSettings,
) -> Result<NonlinearOutput, String> {
    let BuiltNonlinear {
        frame,
        base,
        hinge_ids,
        gap_defs,
        fibre_ids,
        device_meta,
        mut warnings,
        pattern_case,
    } = build_nonlinear(model, s)?;
    let resolve_case = |id: u32| -> Option<LoadCaseId> {
        if id == u32::MAX {
            None
        } else {
            model.load_case(LoadCaseId(id)).map(|c| c.id)
        }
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
            dissipated_j: h.dissipated,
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
    let fibre_rows = last
        .fibre_status
        .iter()
        .enumerate()
        .map(|(i, f)| NonlinearFibreRow {
            member_id: fibre_ids.get(i).copied().unwrap_or(0),
            max_curvature: f.max_curvature,
            max_moment_knm: f.max_moment / 1000.0,
            axial_kn: f.axial / 1000.0,
            yielded_fibres: f.yielded_fibres,
            total_fibres: f.total_fibres,
        })
        .collect();
    let device_rows = last
        .device_status
        .iter()
        .enumerate()
        .map(|(i, d)| {
            let (device_id, dir) = device_meta.get(i).copied().unwrap_or((0, 0));
            NonlinearDeviceRow {
                device_id,
                dir,
                deform_mm: d.deform * 1000.0,
                force_kn: d.force / 1000.0,
                peak_deform_mm: d.peak_deform * 1000.0,
                peak_force_kn: d.peak_force / 1000.0,
                dissipated_j: d.dissipated,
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
        fibres: fibre_rows,
        devices: device_rows,
        stages: stage_rows,
        warnings,
        final_displacements: last.final_state.displacement.clone(),
    })
}

/// One selectable hysteresis loop (PP2b): a hinge, a device link
/// or a fibre member-end section, with display scaling from the
/// SI series stored in the result.
#[derive(Debug, Clone, PartialEq)]
pub struct HysteresisEntry {
    pub label: String,
    /// "hinge" / "device" / "fibre".
    pub kind: &'static str,
    /// Index into the matching history vec of the result
    /// (fibre: member index; `axis` picks My-ky / Mz-kz).
    pub index: usize,
    pub axis: usize,
    pub deform_unit: &'static str,
    pub force_unit: &'static str,
    pub deform_scale: f64,
    pub force_scale: f64,
}

/// Nonlinear time-history output bundle (F4).
#[derive(Debug, Clone)]
pub struct NonlinearThOutput {
    pub result: NonlinearThResult,
    pub devices: Vec<NonlinearDeviceRow>,
    /// Fibre final status rows (PP2b).
    pub fibres: Vec<NonlinearFibreRow>,
    /// Selectable hysteresis loops (PP2b; empty when recording
    /// was off or no hinge/device/fibre was assigned).
    pub hysteresis: Vec<HysteresisEntry>,
    pub warnings: Vec<String>,
}

impl NonlinearThOutput {
    /// The recorded series of one entry (SI units).
    pub fn series(&self, e: &HysteresisEntry) -> Option<&structural_analysis::HysteresisSeries> {
        match e.kind {
            "hinge" => self.result.hinge_history.get(e.index),
            "device" => self.result.device_history.get(e.index),
            "fibre" => self
                .result
                .fibre_history
                .get(e.index)
                .map(|pair| &pair[e.axis.min(1)]),
            _ => None,
        }
    }
}

/// CSV of every recorded hysteresis loop (PP2b), long format in
/// display units, plus backbone polylines.
pub fn hysteresis_csv(out: &NonlinearThOutput) -> String {
    let mut s =
        String::from("series,kind,label,index,deform,force,dissipated_J,deform_unit,force_unit\n");
    for (si, e) in out.hysteresis.iter().enumerate() {
        let Some(series) = out.series(e) else {
            continue;
        };
        for (i, p) in series.points.iter().enumerate() {
            s.push_str(&format!(
                "{},{},{},{},{:.8e},{:.8e},{:.4},{},{}\n",
                si + 1,
                e.kind,
                e.label.replace(',', ";"),
                i,
                p[0] * e.deform_scale,
                p[1] * e.force_scale,
                p[2],
                e.deform_unit,
                e.force_unit
            ));
        }
    }
    s.push_str("\nbackbone_series,kind,label,index,deform,force\n");
    for (si, e) in out.hysteresis.iter().enumerate() {
        let Some(series) = out.series(e) else {
            continue;
        };
        for (i, p) in series.backbone.iter().enumerate() {
            s.push_str(&format!(
                "{},{},{},{},{:.8e},{:.8e}\n",
                si + 1,
                e.kind,
                e.label.replace(',', ";"),
                i,
                p[0] * e.deform_scale,
                p[1] * e.force_scale
            ));
        }
    }
    s
}

impl NonlinearThOutput {
    pub fn summary(&self) -> String {
        trf!(
            "Nonlinear time history: peak |u| = {:.4} m at {:.2} s, dissipated {:.1} kJ, {} iterations{}{}",
            "非线性时程：峰值 |u| = {:.4} m（{:.2} s），耗能 {:.1} kJ，{} 次迭代{}{}",
            self.result.peak_disp,
            self.result.peak_time,
            self.result.dissipated_total / 1000.0,
            self.result.iterations_total,
            if self.result.substeps > 0 {
                trf!(", {} sub-steps", "，{} 个子步", self.result.substeps)
            } else {
                String::new()
            },
            if self.result.failed {
                trf!(" (stopped: no convergence)", "（已停止：不收敛）")
            } else {
                String::new()
            }
        )
    }
}

/// Run nonlinear time history (F4) with the stored nonlinear
/// settings (hinges / fibre / gaps / devices / gravity preload)
/// under a ground-acceleration record along global `dir` (0/1/2).
pub fn run_nonlinear_th(
    model: &EditModel,
    dt: f64,
    accel: Vec<f64>,
    dir: usize,
    gamma: f64,
    beta: f64,
    zeta: f64,
) -> Result<NonlinearThOutput, String> {
    let s = model.loads().nonlinear.clone();
    let built = build_nonlinear(model, &s)?;
    let mass = model.mass_input()?;
    let solver = FrameSolver3D::from_model(&built.frame).map_err(|e| format!("{e}"))?;
    let rayleigh = match modal_analysis_with(&solver, &mass, 2, EigenOptions::default()) {
        Ok(m) if m.omega.len() >= 2 => rayleigh_from_freqs(zeta, m.omega[0], m.omega[1]),
        Ok(m) if m.omega.len() == 1 => rayleigh_from_freqs(zeta, m.omega[0], m.omega[0]),
        _ => [0.0, 0.0],
    };
    let mut d = [0.0; 3];
    d[dir.min(2)] = 1.0;
    let exc = ThExcitation::Ground { dir: d, accel };
    let result = nonlinear_time_history(
        &built.frame,
        &mass,
        &exc,
        &built.base,
        &NonlinearThOptions {
            dt,
            gamma,
            beta,
            rayleigh,
            max_iterations: s.max_iterations.max(1) as usize,
            tolerance: s.tolerance,
            max_substep_depth: s.th_substep_depth.min(10) as usize,
            max_history_points: s.th_history_max_points.min(200_000) as usize,
            ..Default::default()
        },
    )
    .map_err(|e| format!("{e}"))?;
    let devices = result
        .device_status
        .iter()
        .enumerate()
        .map(|(i, dev)| {
            let (device_id, dir) = built.device_meta.get(i).copied().unwrap_or((0, 0));
            NonlinearDeviceRow {
                device_id,
                dir,
                deform_mm: dev.deform * 1000.0,
                force_kn: dev.force / 1000.0,
                peak_deform_mm: dev.peak_deform * 1000.0,
                peak_force_kn: dev.peak_force / 1000.0,
                dissipated_j: dev.dissipated,
            }
        })
        .collect();
    let mut warnings = built.warnings;
    for w in &result.warnings {
        if !warnings.contains(w) {
            warnings.push(w.clone());
        }
    }
    let fibres = result
        .fibre_status
        .iter()
        .enumerate()
        .map(|(i, f)| NonlinearFibreRow {
            member_id: built.fibre_ids.get(i).copied().unwrap_or(0),
            max_curvature: f.max_curvature,
            max_moment_knm: f.max_moment / 1000.0,
            axial_kn: f.axial / 1000.0,
            yielded_fibres: f.yielded_fibres,
            total_fibres: f.total_fibres,
        })
        .collect();
    let mut hysteresis: Vec<HysteresisEntry> = Vec::new();
    for (i, h) in result.hinge_status.iter().enumerate() {
        if result
            .hinge_history
            .get(i)
            .is_some_and(|s| !s.points.is_empty())
        {
            hysteresis.push(HysteresisEntry {
                label: format!(
                    "hinge member {} end {} axis {}",
                    built.hinge_ids.get(i).copied().unwrap_or(0),
                    h.end,
                    h.axis
                ),
                kind: "hinge",
                index: i,
                axis: 0,
                deform_unit: "rad",
                force_unit: "kN·m",
                deform_scale: 1.0,
                force_scale: 0.001,
            });
        }
    }
    for (i, (device_id, dir)) in built.device_meta.iter().enumerate() {
        if result
            .device_history
            .get(i)
            .is_some_and(|s| !s.points.is_empty())
        {
            hysteresis.push(HysteresisEntry {
                label: format!("device {} {}", device_id, if *dir == 0 { "X" } else { "Y" }),
                kind: "device",
                index: i,
                axis: 0,
                deform_unit: "mm",
                force_unit: "kN",
                deform_scale: 1000.0,
                force_scale: 0.001,
            });
        }
    }
    for (i, axes) in result.fibre_history.iter().enumerate() {
        for (axis, series) in axes.iter().enumerate() {
            if !series.points.is_empty() {
                hysteresis.push(HysteresisEntry {
                    label: format!(
                        "fibre member {} {}",
                        built.fibre_ids.get(i).copied().unwrap_or(0),
                        if axis == 0 { "My-ky" } else { "Mz-kz" }
                    ),
                    kind: "fibre",
                    index: i,
                    axis,
                    deform_unit: "1/m",
                    force_unit: "kN·m",
                    deform_scale: 1.0,
                    force_scale: 0.001,
                });
            }
        }
    }
    Ok(NonlinearThOutput {
        result,
        devices,
        fibres,
        hysteresis,
        warnings,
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
    if !out.fibres.is_empty() {
        s.push_str("\nfibre,member_id,max_curvature_1_m,max_moment_kNm,axial_kN,yielded_fibres,total_fibres\n");
        for (i, f) in out.fibres.iter().enumerate() {
            s.push_str(&format!(
                "{},{},{:.8e},{:.4},{:.4},{},{}\n",
                i + 1,
                f.member_id,
                f.max_curvature,
                f.max_moment_knm,
                f.axial_kn,
                f.yielded_fibres,
                f.total_fibres
            ));
        }
    }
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
    if s.fibre.assign_mode != 0 {
        r.push_str(&trf!(
            "- Fibre section (partial defaults): shape {}, depth {:.0} mm, width {:.0} mm, grid {}x{}, {} Gauss-Lobatto points x {} sub-elements, concrete fck = {:.1} MPa / eps_cu = {:.4} / confinement K = {:.2}, steel fy = {:.0} MPa / hardening {:.3}{}\n",
            "- 纤维截面（partial 默认值）：形状 {}，高 {:.0} mm，宽 {:.0} mm，网格 {}x{}，{} 个 Gauss-Lobatto 点 x {} 子单元，混凝土 fck = {:.1} MPa / eps_cu = {:.4} / 约束系数 K = {:.2}，钢筋 fy = {:.0} MPa / 硬化比 {:.3}{}\n",
            s.fibre.shape,
            s.fibre.depth_mm,
            s.fibre.width_mm,
            s.fibre.grid_y,
            s.fibre.grid_z,
            s.fibre.ip_count,
            s.fibre.sub_elements,
            s.fibre.fck_mpa,
            s.fibre.eps_cu,
            s.fibre.confinement,
            s.fibre.fy_mpa,
            s.fibre.hardening_ratio,
            if s.fibre.steel_model == 1 {
                trf!(" (Menegotto-Pinto)", "（Menegotto-Pinto）")
            } else {
                String::new()
            }
        ));
    }
    if s.hysteresis.model != 0 {
        r.push_str(&trf!(
            "- Hinge hysteresis (partial): model {}, alpha = {:.2}, pinching {:.2}/{:.2}\n",
            "- 铰滞回（partial）：模型 {}，alpha = {:.2}，捏拢 {:.2}/{:.2}\n",
            s.hysteresis.model,
            s.hysteresis.alpha,
            s.hysteresis.pinch_theta,
            s.hysteresis.pinch_moment
        ));
    }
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
    if !out.fibres.is_empty() {
        r.push_str(&trf!(
            "\n## Fibre elements\n\n| Member | Max curvature (1/m) | Max moment (kN·m) | Axial (kN) | Yielded fibres |\n|---|---|---|---|---|\n",
            "\n## 纤维单元\n\n| 单元 | 最大曲率 (1/m) | 最大弯矩 (kN·m) | 轴力 (kN) | 屈服纤维 |\n|---|---|---|---|---|\n"
        ));
        for f in &out.fibres {
            r.push_str(&format!(
                "| {} | {:.5} | {:.2} | {:.2} | {}/{} |\n",
                f.member_id,
                f.max_curvature,
                f.max_moment_knm,
                f.axial_kn,
                f.yielded_fibres,
                f.total_fibres
            ));
        }
    }
    let diss: f64 = out.hinges.iter().map(|h| h.dissipated_j).sum();
    if diss > 0.0 {
        r.push_str(&trf!(
            "\nHinge hysteresis dissipated energy: {:.1} J\n",
            "\n铰滞回耗能：{:.1} J\n",
            diss
        ));
    }
    r.push_str(&trf!(
        "\n## Limits (partial)\n\nFrame members only; small-displacement stiffness (no P-Δ/corotational); member loads lumped to equivalent nodal loads; simplified friction without slip history; fibre elements displacement-based (shear/torsion elastic, no bond slip, confinement is a factor not stirrup geometry); hysteresis rules simplified (no inner-loop memory or cyclic degradation); time-history remains linear (no fibre/hysteresis dynamics).\n",
        "\n## 局限（partial）\n\n仅框架杆件；小位移刚度（无 P-Δ/共转更新）；杆件荷载集总为等效节点荷载；简化摩擦无滑移历史；纤维单元为位移型（剪切/扭转弹性、无粘结滑移、约束为系数而非箍筋几何）；滞回规则简化（无内环记忆与循环退化）；时程分析仍为线性（无纤维/滞回动力）。\n"
    ));
    if !out.warnings.is_empty() {
        r.push_str(&trf!("\n## Warnings\n\n", "\n## 警告\n\n"));
        for w in &out.warnings {
            r.push_str(&format!("- {w}\n"));
        }
    }
    r
}

/// Fibre preview bundle for the GUI (M-phi / P-M / hysteresis
/// loop), GUI units.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FibrePreview {
    /// (phi 1/m, M kN·m)
    pub mphi: Vec<[f64; 2]>,
    pub mphi_yield: Option<[f64; 2]>,
    pub mphi_peak: Option<[f64; 2]>,
    pub mphi_ultimate: Option<[f64; 2]>,
    /// Initial stiffness EI (kN·m²).
    pub mphi_ei_knm2: f64,
    /// (N kN, M kN·m)
    pub pm: Vec<[f64; 2]>,
    pub pm_balanced: Option<[f64; 2]>,
    pub pm_n_compression_kn: f64,
    pub pm_n_tension_kn: f64,
    /// (theta rad, M kN·m) cyclic hinge loop.
    pub loop_points: Vec<[f64; 2]>,
    /// Dissipated energy of the last full cycle (J).
    pub loop_energy_j: f64,
    pub fibre_count: usize,
    pub warnings: Vec<String>,
}

/// Compute the fibre preview from the nonlinear settings (section
/// definition + hinge backbone for the loop).
pub fn fibre_preview(s: &NonlinearSettings) -> Result<FibrePreview, String> {
    let section = s.fibre.build_section()?;
    let axis = if s.fibre.mphi_axis == 1 { 1 } else { 2 };
    let curve = moment_curvature(
        &section,
        axis,
        s.fibre.mphi_axial_kn * 1000.0,
        s.fibre.mphi_phi_max,
        120,
    )
    .map_err(|e| format!("{e}"))?;
    let pm = pm_interaction(&section, axis, 60).map_err(|e| format!("{e}"))?;
    let bb = s.backbone(s.my_knm);
    let amp = s.hysteresis.loop_amplitude_ratio.max(0.1) * s.theta_y;
    let (loop_points, loop_energy_j) = hysteresis_loop(&bb, &s.hysteresis.params(), amp, 2, 60);
    let mut warnings = curve.warnings.clone();
    warnings.extend(pm.warnings.iter().cloned());
    Ok(FibrePreview {
        mphi: curve
            .points
            .iter()
            .map(|p| [p.phi, p.moment / 1000.0])
            .collect(),
        mphi_yield: curve.yield_point.map(|p| [p[0], p[1] / 1000.0]),
        mphi_peak: curve.peak_point.map(|p| [p[0], p[1] / 1000.0]),
        mphi_ultimate: curve.ultimate_point.map(|p| [p[0], p[1] / 1000.0]),
        mphi_ei_knm2: curve.initial_stiffness / 1000.0,
        pm: pm
            .points
            .iter()
            .map(|p| [p[0] / 1000.0, p[1] / 1000.0])
            .collect(),
        pm_balanced: pm.balanced.map(|p| [p[0] / 1000.0, p[1] / 1000.0]),
        pm_n_compression_kn: pm.n_compression / 1000.0,
        pm_n_tension_kn: pm.n_tension / 1000.0,
        loop_points: loop_points.iter().map(|p| [p[0], p[1] / 1000.0]).collect(),
        loop_energy_j,
        fibre_count: section.fibres.len(),
        warnings,
    })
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
