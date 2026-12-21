//! Civil NX roadmap phase P5: the **Load** tab data beyond the original
//! nodal / uniform / concentrated loads — temperature loads, partial-span
//! trapezoidal beam loads, per-load-case specified displacements, nodal
//! masses (stored for the dynamic phase) and the load-combination type
//! (Add / Envelope / ABS / SRSS, combinations of combinations).
//!
//! Everything is plain data stored in [`crate::edit_model::EditModel`],
//! persisted additively in the project file (an absent `loads` field reads
//! as empty) and handed to the solver by
//! `EditModel::to_frame_model_for_case`.  Load-case / combination / node /
//! member references are the stable ids (`u32`).  Units are SI.

use nx_i18n::trf;
use serde::{Deserialize, Serialize};

/// Default thermal expansion coefficient when a member has no material
/// (structural steel, 1/K).
pub const DEFAULT_ALPHA: f64 = 1.2e-5;

/// Direction of a beam load (Civil NX *Element Beam Loads → Direction*).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum LoadDir {
    LocalX,
    LocalY,
    #[default]
    LocalZ,
    GlobalX,
    GlobalY,
    GlobalZ,
}

impl LoadDir {
    pub const ALL: [LoadDir; 6] = [
        LoadDir::LocalX,
        LoadDir::LocalY,
        LoadDir::LocalZ,
        LoadDir::GlobalX,
        LoadDir::GlobalY,
        LoadDir::GlobalZ,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            LoadDir::LocalX => "Local x",
            LoadDir::LocalY => "Local y",
            LoadDir::LocalZ => "Local z",
            LoadDir::GlobalX => "Global X",
            LoadDir::GlobalY => "Global Y",
            LoadDir::GlobalZ => "Global Z",
        }
    }

    /// Global unit vector (`None` for local directions).
    pub fn global_vector(self) -> Option<[f64; 3]> {
        match self {
            LoadDir::GlobalX => Some([1.0, 0.0, 0.0]),
            LoadDir::GlobalY => Some([0.0, 1.0, 0.0]),
            LoadDir::GlobalZ => Some([0.0, 0.0, 1.0]),
            _ => None,
        }
    }

    /// L1 projected-load scale: a load specified per unit *projected*
    /// length (projection plane normal = the global load direction, the
    /// snow-load convention of shell `ProjectedGlobalZ`) acts per unit
    /// member length scaled by `sqrt(1 - (axis·n)^2)`, so the resultant
    /// is `q · L_proj`.  Local directions have no projection plane and
    /// scale by 1 (partial: Global projection subset only).
    pub fn projected_factor(self, member_axis: [f64; 3]) -> f64 {
        match self.global_vector() {
            Some(n) => {
                let d = member_axis[0] * n[0] + member_axis[1] * n[1] + member_axis[2] * n[2];
                (1.0 - d * d).max(0.0).sqrt()
            }
            None => 1.0,
        }
    }

    /// Unit vector in the member's local axes (`axes` rows = local x, y, z
    /// in global coordinates).
    pub fn local_components(self, axes: &[[f64; 3]; 3]) -> [f64; 3] {
        let g = match self {
            LoadDir::LocalX => return [1.0, 0.0, 0.0],
            LoadDir::LocalY => return [0.0, 1.0, 0.0],
            LoadDir::LocalZ => return [0.0, 0.0, 1.0],
            LoadDir::GlobalX => [1.0, 0.0, 0.0],
            LoadDir::GlobalY => [0.0, 1.0, 0.0],
            LoadDir::GlobalZ => [0.0, 0.0, 1.0],
        };
        [0, 1, 2].map(|r| axes[r][0] * g[0] + axes[r][1] * g[1] + axes[r][2] * g[2])
    }
}

/// Civil NX *Element Beam Loads* of the trapezoidal / partial type: the
/// intensity varies linearly from `q1` at `xi1` to `q2` at `xi2`
/// (relative distances, Civil NX "Relative").
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrapezoidLoad {
    pub case: u32,
    pub member: u32,
    #[serde(default)]
    pub dir: LoadDir,
    pub xi1: f64,
    pub xi2: f64,
    /// N/m at `xi1`.
    pub q1: f64,
    /// N/m at `xi2`.
    pub q2: f64,
    /// L1: `q1`/`q2` are per unit projected length (Global directions
    /// only; see [`LoadDir::projected_factor`]).  Additive: absent in
    /// older files = not projected.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub projected: bool,
}

/// L1 *Typical Beam Loads* template item kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum TemplateLoadKind {
    /// Uniform over `[xi1, xi2]` at `q1` (N/m).
    #[default]
    Uniform,
    /// Linear from `q1` at `xi1` to `q2` at `xi2` (N/m).
    Trapezoid,
    /// Concentrated force `q1` (N) at relative position `xi1`.
    Point,
}

impl TemplateLoadKind {
    pub const ALL: [TemplateLoadKind; 3] = [
        TemplateLoadKind::Uniform,
        TemplateLoadKind::Trapezoid,
        TemplateLoadKind::Point,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            TemplateLoadKind::Uniform => "Uniform",
            TemplateLoadKind::Trapezoid => "Trapezoidal",
            TemplateLoadKind::Point => "Concentrated",
        }
    }
}

/// One relative-position load of a typical-beam-load template (L1).
/// Applying a template expands each item into existing load records
/// (trapezoidal / concentrated) — no new solver type and **no binding**
/// afterwards (partial: editing the template does not update loads
/// already applied).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TemplateLoad {
    #[serde(default)]
    pub kind: TemplateLoadKind,
    #[serde(default)]
    pub dir: LoadDir,
    pub xi1: f64,
    pub xi2: f64,
    /// N/m (uniform/trapezoid start) or N (point).
    pub q1: f64,
    /// N/m at `xi2` (trapezoid only).
    #[serde(default)]
    pub q2: f64,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub projected: bool,
}

impl Default for TemplateLoad {
    fn default() -> Self {
        Self {
            kind: TemplateLoadKind::Uniform,
            dir: LoadDir::GlobalZ,
            xi1: 0.0,
            xi2: 1.0,
            q1: -10_000.0,
            q2: -10_000.0,
            projected: false,
        }
    }
}

impl TemplateLoad {
    /// Validate one item; `what` prefixes the error.
    pub fn validate(&self, what: &str) -> Result<(), String> {
        if ![self.xi1, self.xi2, self.q1, self.q2]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(trf!(
                "{what}: values must be finite",
                "{what}：数值必须为有限值"
            ));
        }
        let ok = match self.kind {
            TemplateLoadKind::Point => (0.0..=1.0).contains(&self.xi1),
            _ => {
                (0.0..=1.0).contains(&self.xi1)
                    && (0.0..=1.0).contains(&self.xi2)
                    && self.xi2 > self.xi1
            }
        };
        if !ok {
            return Err(trf!(
                "{what}: needs 0 ≤ x1 < x2 ≤ 1 (point: 0 ≤ x ≤ 1)",
                "{what}：需满足 0 ≤ x1 < x2 ≤ 1（集中力 0 ≤ x ≤ 1）"
            ));
        }
        Ok(())
    }
}

/// A named typical-beam-load template (L1), stored cross-project in
/// the app settings (not in the project file).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BeamLoadTemplate {
    pub name: String,
    #[serde(default)]
    pub items: Vec<TemplateLoad>,
}

impl BeamLoadTemplate {
    pub fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() {
            return Err(trf!("template name must not be empty", "模板名称不能为空"));
        }
        if self.items.is_empty() {
            return Err(trf!(
                "template \"{}\" has no load items",
                "模板“{}”没有荷载项",
                self.name
            ));
        }
        for (i, it) in self.items.iter().enumerate() {
            it.validate(&format!("{} #{}", self.name, i + 1))?;
        }
        Ok(())
    }
}

/// Civil NX *System Temperature*: every element of the model changes from
/// `initial` to `final_t` (°C) in this load case.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SystemTemperature {
    pub case: u32,
    pub initial: f64,
    pub final_t: f64,
}

/// Civil NX *Element Temperatures*: uniform temperature change ΔT (K).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ElementTemperature {
    pub case: u32,
    pub member: u32,
    pub dt: f64,
}

/// Civil NX *Temperature Gradient* (beam): linear temperature difference
/// between the +y and −y faces (`dt_y = T(+y) − T(−y)`, over depth `h_y`)
/// and between the +z and −z faces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TemperatureGradient {
    pub case: u32,
    pub member: u32,
    pub dt_y: f64,
    pub h_y: f64,
    pub dt_z: f64,
    pub h_z: f64,
}

/// Civil NX *Beam Section Temperatures* — **partial**: a linear profile
/// across the depth `h` in local `dir` (1 = y, 2 = z) from `t_bottom` at the
/// −face to `t_top` at the +face, i.e. its uniform part plus its gradient.
/// The self-equilibrating (non-linear) part of a general profile is not
/// modelled.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BeamSectionTemperature {
    pub case: u32,
    pub member: u32,
    pub dir: u8,
    pub h: f64,
    pub t_top: f64,
    pub t_bottom: f64,
}

/// Civil NX *Specified Displacements of Supports* as a **load** of one
/// load case.  Every specified DOF must be restrained by a support (so the
/// stiffness is identical across cases and superposition stays exact).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpecifiedDisplacement {
    pub case: u32,
    pub node: u32,
    /// `[Dx, Dy, Dz, Rx, Ry, Rz]` (m, rad); `None` = not specified.
    pub disp: [Option<f64>; 6],
}

/// Civil NX *Nodal Masses* (stored for the modal / dynamic phase P6; not
/// used by the linear-static solver).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodalMass {
    pub node: u32,
    /// `[mX, mY, mZ]` (kg) and `[rmX, rmY, rmZ]` (kg·m²).
    pub m: [f64; 6],
}

/// Civil NX load-combination type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ComboKind {
    /// `Σ f·R` (linear superposition).
    #[default]
    Add,
    /// Component-wise maximum of the factored terms.
    EnvelopeMax,
    /// Component-wise minimum of the factored terms.
    EnvelopeMin,
    /// Component-wise largest absolute value (sign kept).
    EnvelopeAbsMax,
    /// `Σ |f·R|`.
    Abs,
    /// `√Σ (f·R)²`.
    Srss,
}

impl ComboKind {
    pub const ALL: [ComboKind; 6] = [
        ComboKind::Add,
        ComboKind::EnvelopeMax,
        ComboKind::EnvelopeMin,
        ComboKind::EnvelopeAbsMax,
        ComboKind::Abs,
        ComboKind::Srss,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            ComboKind::Add => "Add",
            ComboKind::EnvelopeMax => "Envelope (max)",
            ComboKind::EnvelopeMin => "Envelope (min)",
            ComboKind::EnvelopeAbsMax => "Envelope (absmax)",
            ComboKind::Abs => "ABS",
            ComboKind::Srss => "SRSS",
        }
    }

    pub const fn is_envelope(self) -> bool {
        matches!(
            self,
            ComboKind::EnvelopeMax | ComboKind::EnvelopeMin | ComboKind::EnvelopeAbsMax
        )
    }

    /// Combine factored values `v` (one per term) into one value.
    pub fn fold(self, v: &[f64]) -> f64 {
        if v.is_empty() {
            return 0.0;
        }
        match self {
            ComboKind::Add => v.iter().sum(),
            ComboKind::EnvelopeMax => v.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            ComboKind::EnvelopeMin => v.iter().copied().fold(f64::INFINITY, f64::min),
            ComboKind::EnvelopeAbsMax => v
                .iter()
                .copied()
                .fold(0.0, |a, x| if x.abs() > a.abs() { x } else { a }),
            ComboKind::Abs => v.iter().map(|x| x.abs()).sum(),
            ComboKind::Srss => v.iter().map(|x| x * x).sum::<f64>().sqrt(),
        }
    }
}

/// P5 extension of a load combination: its type and terms that reference
/// **other combinations** (which must come earlier in the combination
/// list, so there are no cycles).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComboExt {
    pub combo: u32,
    #[serde(default)]
    pub kind: ComboKind,
    /// `(combination id, factor)`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sub: Vec<(u32, f64)>,
    /// P7: response-spectrum (±) and moving-load ([min, max]) terms.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub dyn_terms: Vec<crate::moving::DynTerm>,
}

/// All P5 load data of a model.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct LoadsData {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub trapezoids: Vec<TrapezoidLoad>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub system_temps: Vec<SystemTemperature>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub element_temps: Vec<ElementTemperature>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub gradients: Vec<TemperatureGradient>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub section_temps: Vec<BeamSectionTemperature>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub settlements: Vec<SpecifiedDisplacement>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub masses: Vec<NodalMass>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub combos: Vec<ComboExt>,
    /// P6 analysis control (masses, eigen / buckling / P-Δ, spectra).
    #[serde(
        default,
        skip_serializing_if = "crate::dynamics::AnalysisControl::is_default"
    )]
    pub analysis: crate::dynamics::AnalysisControl,
    /// P7 moving load (code, lanes, vehicles, moving cases, control).
    #[serde(
        default,
        skip_serializing_if = "crate::moving::MovingLoadData::is_default"
    )]
    pub moving: crate::moving::MovingLoadData,
    /// P8 construction stages, groups, time-dependent materials, tendons.
    #[serde(
        default,
        skip_serializing_if = "crate::stage::ConstructionData::is_default"
    )]
    pub stage: crate::stage::ConstructionData,
    /// P9 PSC design input (JTG 3362-2018).
    #[serde(
        default,
        skip_serializing_if = "crate::psc_design::PscDesignData::is_default"
    )]
    pub psc: crate::psc_design::PscDesignData,
    /// P10 cables, pretension loads, nonlinear control, unknown load
    /// factors, bridge wizard inputs.
    #[serde(default, skip_serializing_if = "crate::cable::CableData::is_default")]
    pub cable: crate::cable::CableData,
    /// Steel design input (GB 50017-2017, legacy-rewrite round 1).
    #[serde(
        default,
        skip_serializing_if = "crate::steel_design::SteelDesignData::is_default"
    )]
    pub steel: crate::steel_design::SteelDesignData,
    /// RC design input (GB 50010-2010 2015 ed., legacy-rewrite round 2).
    #[serde(
        default,
        skip_serializing_if = "crate::concrete_design::ConcreteDesignData::is_default"
    )]
    pub concrete: crate::concrete_design::ConcreteDesignData,
    /// AISC 360-22 / EN 1993-1-1 steel design input (legacy-rewrite round 3).
    #[serde(
        default,
        skip_serializing_if = "crate::steel_intl_design::SteelIntlData::is_default"
    )]
    pub steel_intl: crate::steel_intl_design::SteelIntlData,
    /// Timber design input (GB 50005-2017 / EN 1995-1-1, round 4).
    #[serde(
        default,
        skip_serializing_if = "crate::timber_design::TimberData::is_default"
    )]
    pub timber: crate::timber_design::TimberData,
    /// Steel connection design input (GB 50017 Ch. 11 / AISC Ch. J, round 4).
    #[serde(
        default,
        skip_serializing_if = "crate::connection_design::ConnectionData::is_default"
    )]
    pub connections: crate::connection_design::ConnectionData,
    /// Analysis-round settings (time history / pushover / harmonic /
    /// auto combinations / lateral generators).
    #[serde(
        default,
        skip_serializing_if = "crate::analysis_round::AnalysisRoundData::is_default"
    )]
    pub analysis_round: crate::analysis_round::AnalysisRoundData,
    /// Seismic design input (GB 50011-2010, seismic round).
    #[serde(
        default,
        skip_serializing_if = "crate::seismic_design::SeismicData::is_default"
    )]
    pub seismic: crate::seismic_design::SeismicData,
    /// Composite bridge design input (JTG/T D64-01 / GB 50917 style,
    /// composite round).
    #[serde(
        default,
        skip_serializing_if = "crate::composite_design::CompositeData::is_default"
    )]
    pub composite: crate::composite_design::CompositeData,
    /// Bridge wizard inputs + generated girder-line metadata (round 2).
    #[serde(
        default,
        skip_serializing_if = "crate::bridge_wizards::BridgeWizardData::is_default"
    )]
    pub bridge: crate::bridge_wizards::BridgeWizardData,
    /// General wizard inputs (beam/column/arch/frame/truss/plate/shell
    /// + placement, MODELING M3).  Additive: absent → defaults.
    #[serde(
        default,
        skip_serializing_if = "crate::wizards::GeneralWizardData::is_default"
    )]
    pub wizards: crate::wizards::GeneralWizardData,
    /// F4 section optimisation settings.
    #[serde(
        default,
        skip_serializing_if = "crate::section_optimize::OptimizeSettings::is_default"
    )]
    pub optimize: crate::section_optimize::OptimizeSettings,
    /// Precamber control + ordinate rows (round 2).
    #[serde(
        default,
        skip_serializing_if = "crate::precamber::PrecamberData::is_default"
    )]
    pub precamber: crate::precamber::PrecamberData,
    /// Storey / grid + floor / plane / hydrostatic / earth loads,
    /// group temperatures, settlement groups, BOM (round 3).
    #[serde(default, skip_serializing_if = "crate::storey::StoreyData::is_default")]
    pub storey: crate::storey::StoreyData,
    /// Building design input (SRC + plate/wall RC + punching +
    /// frame K, round 4 phase 1).
    #[serde(
        default,
        skip_serializing_if = "crate::building_design::BuildingDesignData::is_default"
    )]
    pub building: crate::building_design::BuildingDesignData,
    /// Bridge design deepening input (fatigue / stiffeners / crack
    /// width / bearings, round 4 bridge-leaning).
    #[serde(
        default,
        skip_serializing_if = "crate::bridge_design::BridgeDesignData::is_default"
    )]
    pub bridge_design: crate::bridge_design::BridgeDesignData,
    /// Material/contact nonlinear settings (hinges / gaps / arc-length,
    /// nonlinear-deepening round).
    #[serde(
        default,
        skip_serializing_if = "crate::nonlinear::NonlinearSettings::is_default"
    )]
    pub nonlinear: crate::nonlinear::NonlinearSettings,
    /// F3 isolation / damping design input (GB 50011 / JGJ 297 style,
    /// partial coefficients).
    #[serde(
        default,
        skip_serializing_if = "crate::isolation::IsolationData::is_default"
    )]
    pub isolation: crate::isolation::IsolationData,
}

impl LoadsData {
    pub fn is_empty(&self) -> bool {
        self == &LoadsData::default()
    }

    /// Combination extension (type / sub-combinations), if any.
    pub fn combo(&self, id: u32) -> Option<&ComboExt> {
        self.combos.iter().find(|c| c.combo == id)
    }

    /// Combination type (default Add).
    pub fn combo_kind(&self, id: u32) -> ComboKind {
        self.combo(id).map(|c| c.kind).unwrap_or_default()
    }

    /// Number of load items of a load case (for tables / case deletion).
    pub fn n_in_case(&self, case: u32) -> usize {
        self.trapezoids.iter().filter(|l| l.case == case).count()
            + self.system_temps.iter().filter(|l| l.case == case).count()
            + self.element_temps.iter().filter(|l| l.case == case).count()
            + self.gradients.iter().filter(|l| l.case == case).count()
            + self.section_temps.iter().filter(|l| l.case == case).count()
            + self.settlements.iter().filter(|l| l.case == case).count()
            + self.storey.n_in_case(case)
    }

    pub fn remove_case(&mut self, case: u32) {
        self.storey.remove_case(case);
        self.cable.remove_case(case);
        self.trapezoids.retain(|l| l.case != case);
        self.system_temps.retain(|l| l.case != case);
        self.element_temps.retain(|l| l.case != case);
        self.gradients.retain(|l| l.case != case);
        self.section_temps.retain(|l| l.case != case);
        self.settlements.retain(|l| l.case != case);
        let a = &mut self.analysis;
        a.loads_to_masses.retain(|l| l.case != case);
        if let Some(b) = &mut a.buckling {
            b.terms.retain(|t| t.case != case);
            if !b.terms.iter().any(|t| !t.constant && t.factor != 0.0) {
                a.buckling = None;
            }
        }
        if let Some(p) = &mut a.p_delta {
            p.terms.retain(|t| t.0 != case);
            if p.terms.is_empty() {
                a.p_delta = None;
            }
        }
    }

    pub fn remove_combo(&mut self, combo: u32) {
        self.combos.retain(|c| c.combo != combo);
        for c in &mut self.combos {
            c.sub.retain(|(s, _)| *s != combo);
        }
    }

    pub fn remove_node(&mut self, n: u32) {
        self.storey.remove_node(n);
        self.settlements.retain(|s| s.node != n);
        self.masses.retain(|s| s.node != n);
        for line in &mut self.bridge.girder_lines {
            line.retain(|x| *x != n);
        }
        self.precamber.rows.retain(|r| r.node != n);
        self.precamber.applied.retain(|(x, _)| *x != n);
    }

    /// Drop combination terms whose RS / moving case no longer exists.
    pub fn prune_dyn_terms(&mut self) {
        let rs: Vec<u32> = self.analysis.rs_cases.iter().map(|r| r.id).collect();
        let mv: Vec<u32> = self.moving.cases.iter().map(|c| c.id).collect();
        for c in &mut self.combos {
            c.dyn_terms.retain(|t| match t.source {
                crate::moving::DynSource::Rs => rs.contains(&t.id),
                crate::moving::DynSource::Moving => mv.contains(&t.id),
                crate::moving::DynSource::Cs => (t.id as usize) < crate::stage::CS_CASES.len(),
            });
        }
    }

    pub fn remove_member(&mut self, m: u32) {
        self.storey.remove_member(m);
        self.cable.remove_member(m);
        self.moving.remove_member(m);
        self.trapezoids.retain(|l| l.member != m);
        self.element_temps.retain(|l| l.member != m);
        self.gradients.retain(|l| l.member != m);
        self.section_temps.retain(|l| l.member != m);
    }

    /// Validate values and references.  `combos` are the combination ids
    /// in list order (sub-combinations must reference an earlier one).
    pub fn validate(
        &self,
        nodes: &[u32],
        members: &[u32],
        cases: &[u32],
        combos: &[u32],
    ) -> Result<(), String> {
        let case = |c: u32| {
            if cases.contains(&c) {
                Ok(())
            } else {
                Err(trf!(
                    "load case #{c} does not exist",
                    "荷载工况 #{c} 不存在"
                ))
            }
        };
        let member = |m: u32| {
            if members.contains(&m) {
                Ok(())
            } else {
                Err(trf!("element {m} does not exist", "单元 {m} 不存在"))
            }
        };
        let node = |n: u32| {
            if nodes.contains(&n) {
                Ok(())
            } else {
                Err(trf!("node {n} does not exist", "节点 {n} 不存在"))
            }
        };
        let fin = |v: &[f64], what: &str| {
            if v.iter().all(|x| x.is_finite()) {
                Ok(())
            } else {
                Err(trf!(
                    "{what}: values must be finite",
                    "{what}：数值必须为有限值"
                ))
            }
        };
        for l in &self.trapezoids {
            case(l.case)?;
            member(l.member)?;
            fin(&[l.xi1, l.xi2, l.q1, l.q2], "trapezoidal load")?;
            if !(0.0..=1.0).contains(&l.xi1) || !(0.0..=1.0).contains(&l.xi2) || l.xi2 <= l.xi1 {
                return Err(trf!(
                    "element {}: trapezoidal load needs 0 ≤ x1 < x2 ≤ 1",
                    "单元 {}：梯形荷载需满足 0 ≤ x1 < x2 ≤ 1",
                    l.member
                ));
            }
        }
        let mut seen = std::collections::HashSet::new();
        for t in &self.system_temps {
            case(t.case)?;
            fin(&[t.initial, t.final_t], "system temperature")?;
            if !seen.insert(t.case) {
                return Err(trf!(
                    "load case #{} has more than one system temperature",
                    "荷载工况 #{} 有多个系统温度",
                    t.case
                ));
            }
        }
        for t in &self.element_temps {
            case(t.case)?;
            member(t.member)?;
            fin(&[t.dt], "element temperature")?;
        }
        for g in &self.gradients {
            case(g.case)?;
            member(g.member)?;
            fin(&[g.dt_y, g.h_y, g.dt_z, g.h_z], "temperature gradient")?;
            if (g.dt_y != 0.0 && g.h_y <= 0.0) || (g.dt_z != 0.0 && g.h_z <= 0.0) {
                return Err(trf!(
                    "element {}: temperature gradient needs a positive depth",
                    "单元 {}：温度梯度需要正的截面高度",
                    g.member
                ));
            }
        }
        for t in &self.section_temps {
            case(t.case)?;
            member(t.member)?;
            fin(&[t.h, t.t_top, t.t_bottom], "beam section temperature")?;
            if t.h <= 0.0 || !(1..=2).contains(&t.dir) {
                return Err(trf!(
                    "element {}: beam section temperature needs h > 0 and direction y or z",
                    "单元 {}：梁截面温度需要 h > 0 且方向为 y 或 z",
                    t.member
                ));
            }
        }
        let mut seen = std::collections::HashSet::new();
        for s in &self.settlements {
            case(s.case)?;
            node(s.node)?;
            if s.disp.iter().flatten().any(|v| !v.is_finite()) {
                return Err("specified displacement must be finite".into());
            }
            if !seen.insert((s.case, s.node)) {
                return Err(trf!(
                    "node {} has two specified displacements in one load case",
                    "节点 {} 在同一荷载工况中有两个支座强制位移",
                    s.node
                ));
            }
        }
        for m in &self.masses {
            node(m.node)?;
            if m.m.iter().any(|v| !v.is_finite() || *v < 0.0) {
                return Err(trf!(
                    "node {}: masses must be finite and ≥ 0",
                    "节点 {}：质量必须为有限值且 ≥ 0",
                    m.node
                ));
            }
        }
        let mut seen = std::collections::HashSet::new();
        for c in &self.combos {
            let Some(pos) = combos.iter().position(|x| *x == c.combo) else {
                return Err(trf!(
                    "load combination #{} does not exist",
                    "荷载组合 #{} 不存在",
                    c.combo
                ));
            };
            if !seen.insert(c.combo) {
                return Err(trf!(
                    "load combination #{} has two type records",
                    "荷载组合 #{} 有两条类型记录",
                    c.combo
                ));
            }
            for (s, f) in &c.sub {
                if !f.is_finite() {
                    return Err("combination factor must be finite".into());
                }
                match combos.iter().position(|x| x == s) {
                    Some(p) if p < pos => {}
                    Some(_) => {
                        return Err(trf!(
                            "load combination #{} may only reference combinations listed before it (#{s})",
                            "荷载组合 #{} 只能引用排在其前面的组合（#{s}）",
                            c.combo
                        ));
                    }
                    None => {
                        return Err(trf!(
                            "load combination #{s} does not exist",
                            "荷载组合 #{s} 不存在"
                        ));
                    }
                }
            }
        }
        self.analysis.validate(cases)?;
        self.moving.validate(members)?;
        for c in &self.combos {
            for t in &c.dyn_terms {
                if !t.factor.is_finite() {
                    return Err("combination factor must be finite".into());
                }
                let ok = match t.source {
                    crate::moving::DynSource::Rs => {
                        self.analysis.rs_cases.iter().any(|r| r.id == t.id)
                    }
                    crate::moving::DynSource::Moving => self.moving.case(t.id).is_some(),
                    crate::moving::DynSource::Cs => {
                        !self.stage.stages.is_empty()
                            && (t.id as usize) < crate::stage::CS_CASES.len()
                    }
                };
                if !ok {
                    return Err(trf!(
                        "load combination #{}: {} case #{} does not exist",
                        "荷载组合 #{}：{} 工况 #{} 不存在",
                        c.combo,
                        crate::i18n::trs(t.source.label()),
                        t.id
                    ));
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn combo_kinds_fold() {
        let v = [3.0, -5.0, 1.0];
        assert_eq!(ComboKind::Add.fold(&v), -1.0);
        assert_eq!(ComboKind::EnvelopeMax.fold(&v), 3.0);
        assert_eq!(ComboKind::EnvelopeMin.fold(&v), -5.0);
        assert_eq!(ComboKind::EnvelopeAbsMax.fold(&v), -5.0);
        assert_eq!(ComboKind::Abs.fold(&v), 9.0);
        assert!((ComboKind::Srss.fold(&v) - 35f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn global_direction_resolves_into_local_axes() {
        // Member along global Y: local x = Y, local y = −X, local z = Z.
        let axes = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
        assert_eq!(LoadDir::GlobalY.local_components(&axes), [1.0, 0.0, 0.0]);
        assert_eq!(LoadDir::GlobalX.local_components(&axes), [0.0, -1.0, 0.0]);
        assert_eq!(LoadDir::LocalZ.local_components(&axes), [0.0, 0.0, 1.0]);
    }

    #[test]
    fn validation_and_cleanup() {
        let mut d = LoadsData::default();
        d.trapezoids.push(TrapezoidLoad {
            case: 0,
            member: 1,
            dir: LoadDir::GlobalY,
            xi1: 0.2,
            xi2: 0.8,
            q1: -1.0,
            q2: -2.0,
            projected: false,
        });
        d.settlements.push(SpecifiedDisplacement {
            case: 1,
            node: 2,
            disp: [None, Some(-0.01), None, None, None, None],
        });
        d.combos.push(ComboExt {
            dyn_terms: Vec::new(),
            combo: 5,
            kind: ComboKind::EnvelopeMax,
            sub: vec![(4, 1.0)],
        });
        assert!(d.validate(&[1, 2], &[1], &[0, 1], &[4, 5]).is_ok());
        assert!(
            d.validate(&[1, 2], &[1], &[0, 1], &[5, 4]).is_err(),
            "forward reference"
        );
        assert!(
            d.validate(&[1, 2], &[1], &[0], &[4, 5]).is_err(),
            "missing case"
        );
        let mut bad = d.clone();
        bad.trapezoids[0].xi2 = 0.1;
        assert!(bad.validate(&[1, 2], &[1], &[0, 1], &[4, 5]).is_err());
        assert_eq!(d.n_in_case(0), 1);
        d.remove_case(0);
        d.remove_node(2);
        d.remove_combo(4);
        assert!(d.trapezoids.is_empty() && d.settlements.is_empty() && d.combos[0].sub.is_empty());
    }
}
