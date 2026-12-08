//! Civil NX P7: moving load data (code, traffic lanes, vehicles, moving
//! load cases, analysis control), the moving-load analysis (influence
//! lines → max / min envelopes, tracer) and the interval arithmetic that
//! lets response-spectrum and moving-load results enter load combinations.
//!
//! Units are SI (N, m).  The JTG D60-2015 values of
//! [`structural_analysis::moving::jtg_d60`] are in kN and converted here.
//!
//! JTG D60-2015 verification status (see the P7 notes in the feature map):
//! qk / Pk (incl. 2(L0+130)), the 1.2·Pk shear rule, the 550 kN vehicle and
//! the impact-factor formula were checked against secondary sources that
//! quote the clauses; the multi-lane factors (the one-lane 1.20 value),
//! the longitudinal reduction table and 公路-II级 = 0.75 × 公路-I级 are
//! **partial** (not seen in a primary text).

use serde::{Deserialize, Serialize};
use structural_analysis::moving::{
    AxleTrain, CriticalArrangement, InfluenceTable, LaneArrangement, LaneGeometry,
    MovingCase as SolverCase, MovingLoadModel, ResponseComponent, TravelDirection, jtg_d60,
};
use structural_analysis::{FrameAnalysisResult3D, FrameSolver3D, ModalResult};

use crate::edit_model::EditModel;

/// Moving load code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MovingCode {
    /// China JTG D60-2015 (公路桥涵设计通用规范).
    #[default]
    JtgD60_2015,
}

impl MovingCode {
    pub const fn label(self) -> &'static str {
        match self {
            MovingCode::JtgD60_2015 => "China JTG D60-2015",
        }
    }
}

/// Lane travel direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum LaneDirection {
    Forward,
    Backward,
    #[default]
    Both,
}

impl LaneDirection {
    pub const ALL: [LaneDirection; 3] = [
        LaneDirection::Forward,
        LaneDirection::Backward,
        LaneDirection::Both,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            LaneDirection::Forward => "Forward",
            LaneDirection::Backward => "Backward",
            LaneDirection::Both => "Both",
        }
    }
    fn to_solver(self) -> TravelDirection {
        match self {
            LaneDirection::Forward => TravelDirection::Forward,
            LaneDirection::Backward => TravelDirection::Backward,
            LaneDirection::Both => TravelDirection::Both,
        }
    }
}

fn default_sub() -> u32 {
    4
}
fn one() -> f64 {
    1.0
}
fn yes() -> bool {
    true
}

/// Traffic line lane (Civil NX *Traffic Line Lanes*): an ordered element
/// chain with an eccentricity from the element axis.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrafficLane {
    pub id: u32,
    pub name: String,
    /// Element ids in travel order (continuous chain).
    pub members: Vec<u32>,
    /// Eccentricity of the lane centre (m), positive to the `+Z` side of a
    /// lane along `+X` (`t × up`, gravity −Y).
    #[serde(default)]
    pub eccentricity: f64,
    /// Lane width (m) — display and lateral-distribution placeholder.
    #[serde(default = "default_width")]
    pub width: f64,
    #[serde(default)]
    pub direction: LaneDirection,
    /// Load stations per element (segments).
    #[serde(default = "default_sub")]
    pub subdivisions: u32,
}

fn default_width() -> f64 {
    3.5
}

/// 公路 load class.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum JtgClass {
    #[default]
    I,
    II,
}

impl JtgClass {
    pub const fn label(self) -> &'static str {
        match self {
            JtgClass::I => "Highway Class I",
            JtgClass::II => "Highway Class II",
        }
    }
    fn to_solver(self) -> jtg_d60::HighwayClass {
        match self {
            JtgClass::I => jtg_d60::HighwayClass::I,
            JtgClass::II => jtg_d60::HighwayClass::II,
        }
    }
}

/// Vehicle definition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum VehicleKind {
    /// JTG D60 车道荷载 (qk + span-dependent Pk; 1.2·Pk for shear).
    JtgLane { class: JtgClass },
    /// JTG D60 车辆荷载: standard 550 kN vehicle.
    JtgTruck,
    /// User lane load: `q` (N/m), `p` (N), `p_shear` (N).
    UserLane { q: f64, p: f64, p_shear: f64 },
    /// User axle train: `[spacing from the previous axle (m), axle load (N)]`.
    UserTruck { axles: Vec<[f64; 2]> },
}

impl VehicleKind {
    pub fn label(&self) -> String {
        match self {
            VehicleKind::JtgLane { class } => format!("JTG lane load, {}", class.label()),
            VehicleKind::JtgTruck => "JTG vehicle load 550 kN".into(),
            VehicleKind::UserLane { .. } => "User lane load".into(),
            VehicleKind::UserTruck { .. } => "User vehicle (axle train)".into(),
        }
    }

    /// Axle offsets from the front axle and loads (N), for trucks.
    pub fn train(&self) -> Option<AxleTrain> {
        match self {
            VehicleKind::JtgTruck => Some(AxleTrain {
                axles: jtg_d60::STANDARD_TRUCK
                    .iter()
                    .map(|&(d, p)| (d, p * 1e3))
                    .collect(),
            }),
            VehicleKind::UserTruck { axles } => {
                let mut d = 0.0;
                Some(AxleTrain {
                    axles: axles
                        .iter()
                        .enumerate()
                        .map(|(i, a)| {
                            if i > 0 {
                                d += a[0];
                            }
                            (d, a[1])
                        })
                        .collect(),
                })
            }
            _ => None,
        }
    }
}

/// Vehicle library entry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Vehicle {
    pub id: u32,
    pub name: String,
    pub kind: VehicleKind,
}

/// Moving load case.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MovingLoadCase {
    pub id: u32,
    pub name: String,
    pub vehicle: u32,
    pub lanes: Vec<u32>,
    #[serde(default = "one_u32")]
    pub min_lanes: u32,
    #[serde(default = "one_u32")]
    pub max_lanes: u32,
    #[serde(default = "one")]
    pub scale: f64,
    /// Computed span L0 (m) for Pk and the longitudinal reduction;
    /// `0` = automatic (longest distance between vertical supports on the
    /// loaded lanes).
    #[serde(default)]
    pub span: f64,
    /// Apply the JTG multi-lane (横向车道布载) factors.
    #[serde(default = "yes")]
    pub lane_factors: bool,
}

fn one_u32() -> u32 {
    1
}

/// Impact factor option.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum ImpactMode {
    /// No impact.
    None,
    /// JTG D60 §4.3.2 from a user fundamental frequency (Hz).
    JtgFrequency { f: f64 },
    /// JTG D60 §4.3.2 from eigen mode `mode` (1-based) of the eigenvalue
    /// analysis.
    #[default]
    JtgMode,
    /// Fixed μ.
    Fixed { mu: f64 },
}

/// Moving load analysis control.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MovingControl {
    #[serde(default)]
    pub impact: ImpactMode,
    /// Eigen mode used by [`ImpactMode::JtgMode`] (1-based).
    #[serde(default = "one_u32")]
    pub impact_mode: u32,
    /// Apply the 1.2·Pk shear rule to support reactions too.
    #[serde(default = "yes")]
    pub pk_shear_reactions: bool,
    /// Apply the JTG longitudinal reduction for L0 ≥ 150 m.
    #[serde(default = "yes")]
    pub longitudinal: bool,
}

impl Default for MovingControl {
    fn default() -> Self {
        Self {
            impact: ImpactMode::JtgMode,
            impact_mode: 1,
            pk_shear_reactions: true,
            longitudinal: true,
        }
    }
}

/// All moving-load input of a model (persisted in `LoadsData::moving`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct MovingLoadData {
    #[serde(default)]
    pub code: MovingCode,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub lanes: Vec<TrafficLane>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub vehicles: Vec<Vehicle>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cases: Vec<MovingLoadCase>,
    #[serde(default)]
    pub control: MovingControl,
}

impl MovingLoadData {
    pub fn is_default(&self) -> bool {
        self == &Self::default()
    }

    pub fn lane(&self, id: u32) -> Option<&TrafficLane> {
        self.lanes.iter().find(|l| l.id == id)
    }
    pub fn vehicle(&self, id: u32) -> Option<&Vehicle> {
        self.vehicles.iter().find(|v| v.id == id)
    }
    pub fn case(&self, id: u32) -> Option<&MovingLoadCase> {
        self.cases.iter().find(|c| c.id == id)
    }

    /// Next free id of a list.
    pub fn next_id(ids: impl Iterator<Item = u32>) -> u32 {
        ids.max().map_or(1, |m| m + 1)
    }

    /// Drop deleted elements from lane chains (empty lanes are removed,
    /// and with them their references in moving cases).
    pub fn remove_member(&mut self, m: u32) {
        for l in &mut self.lanes {
            l.members.retain(|x| *x != m);
        }
        let gone: Vec<u32> = self
            .lanes
            .iter()
            .filter(|l| l.members.is_empty())
            .map(|l| l.id)
            .collect();
        self.lanes.retain(|l| !l.members.is_empty());
        for c in &mut self.cases {
            c.lanes.retain(|l| !gone.contains(l));
        }
    }

    /// Validate values and references.
    pub fn validate(&self, members: &[u32]) -> Result<(), String> {
        let mut ids = std::collections::HashSet::new();
        for l in &self.lanes {
            if !ids.insert(l.id) {
                return Err(format!("duplicate lane id {}", l.id));
            }
            if l.members.is_empty() {
                return Err(format!("lane '{}' has no elements", l.name));
            }
            for m in &l.members {
                if !members.contains(m) {
                    return Err(format!("lane '{}': element {m} does not exist", l.name));
                }
            }
            if !l.eccentricity.is_finite() || !(l.width.is_finite() && l.width > 0.0) {
                return Err(format!(
                    "lane '{}': eccentricity / width must be finite, width > 0",
                    l.name
                ));
            }
            if !(1..=50).contains(&l.subdivisions) {
                return Err(format!("lane '{}': 1–50 stations per element", l.name));
            }
        }
        let mut ids = std::collections::HashSet::new();
        for v in &self.vehicles {
            if !ids.insert(v.id) {
                return Err(format!("duplicate vehicle id {}", v.id));
            }
            match &v.kind {
                VehicleKind::UserLane { q, p, p_shear } => {
                    if ![*q, *p, *p_shear]
                        .iter()
                        .all(|x| x.is_finite() && *x >= 0.0)
                    {
                        return Err(format!(
                            "vehicle '{}': loads must be finite and ≥ 0",
                            v.name
                        ));
                    }
                }
                VehicleKind::UserTruck { axles } => {
                    if axles.is_empty() {
                        return Err(format!("vehicle '{}' has no axles", v.name));
                    }
                    if axles.iter().flatten().any(|x| !x.is_finite() || *x < 0.0) {
                        return Err(format!(
                            "vehicle '{}': spacings / loads must be finite and ≥ 0",
                            v.name
                        ));
                    }
                }
                _ => {}
            }
        }
        let mut ids = std::collections::HashSet::new();
        for c in &self.cases {
            if !ids.insert(c.id) {
                return Err(format!("duplicate moving load case id {}", c.id));
            }
            if self.vehicle(c.vehicle).is_none() {
                return Err(format!(
                    "moving load case '{}': vehicle #{} does not exist",
                    c.name, c.vehicle
                ));
            }
            if c.lanes.is_empty() {
                return Err(format!("moving load case '{}' has no lanes", c.name));
            }
            for l in &c.lanes {
                if self.lane(*l).is_none() {
                    return Err(format!(
                        "moving load case '{}': lane #{l} does not exist",
                        c.name
                    ));
                }
            }
            if c.min_lanes < 1 || c.max_lanes < c.min_lanes {
                return Err(format!(
                    "moving load case '{}': need 1 ≤ min ≤ max loaded lanes",
                    c.name
                ));
            }
            if !c.scale.is_finite() || !c.span.is_finite() || c.span < 0.0 {
                return Err(format!(
                    "moving load case '{}': scale / span must be finite (span ≥ 0)",
                    c.name
                ));
            }
        }
        match self.control.impact {
            ImpactMode::JtgFrequency { f } if !(f.is_finite() && f > 0.0) => {
                return Err("impact factor: frequency must be > 0".into());
            }
            ImpactMode::Fixed { mu } if !(mu.is_finite() && mu >= 0.0) => {
                return Err("impact factor: μ must be ≥ 0".into());
            }
            _ => {}
        }
        Ok(())
    }
}

// ── Dynamic combination terms (RS / moving) ────────────────────────────

/// Source of a combination term that is an interval rather than a value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DynSource {
    /// Response-spectrum case (±|R|).
    Rs,
    /// Moving-load case ([min, max]).
    Moving,
}

impl DynSource {
    pub const fn label(self) -> &'static str {
        match self {
            DynSource::Rs => "RS",
            DynSource::Moving => "MV",
        }
    }
}

/// A combination term referencing an RS or moving-load case.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DynTerm {
    pub source: DynSource,
    pub id: u32,
    pub factor: f64,
}

/// `[lo, hi]` of every result component.
#[derive(Debug, Clone)]
pub struct Interval {
    pub lo: FrameAnalysisResult3D,
    pub hi: FrameAnalysisResult3D,
}

fn zip_map(
    a: &FrameAnalysisResult3D,
    b: &FrameAnalysisResult3D,
    f: impl Fn(f64, f64) -> f64,
) -> FrameAnalysisResult3D {
    let mut o = a.clone();
    for (x, y) in o.displacements.iter_mut().zip(&b.displacements) {
        *x = f(*x, *y);
    }
    for (x, y) in o.reactions.iter_mut().zip(&b.reactions) {
        *x = f(*x, *y);
    }
    for (x, y) in o.member_end_forces.iter_mut().zip(&b.member_end_forces) {
        for (p, q) in x.iter_mut().zip(y) {
            *p = f(*p, *q);
        }
    }
    o
}

fn map1(a: &FrameAnalysisResult3D, f: impl Fn(f64) -> f64) -> FrameAnalysisResult3D {
    zip_map(a, a, |x, _| f(x))
}

impl Interval {
    /// A plain value `f·r`.
    pub fn value(r: &FrameAnalysisResult3D, f: f64) -> Self {
        let v = map1(r, |x| f * x);
        Self {
            lo: v.clone(),
            hi: v,
        }
    }
    /// `±|f·r|` (RS results are absolute values).
    pub fn plus_minus(r: &FrameAnalysisResult3D, f: f64) -> Self {
        Self {
            lo: map1(r, |x| -(f * x).abs()),
            hi: map1(r, |x| (f * x).abs()),
        }
    }
    /// `f·[min, max]` (swapped for negative factors).
    pub fn range(min: &FrameAnalysisResult3D, max: &FrameAnalysisResult3D, f: f64) -> Self {
        let a = map1(min, |x| f * x);
        let b = map1(max, |x| f * x);
        Self {
            lo: zip_map(&a, &b, f64::min),
            hi: zip_map(&a, &b, f64::max),
        }
    }

    /// Fold intervals with a combination type.
    pub fn fold(items: &[Interval], kind: crate::loads::ComboKind) -> Option<Interval> {
        use crate::loads::ComboKind as K;
        let first = items.first()?;
        let mag = |i: &Interval| zip_map(&i.lo, &i.hi, |a, b| a.abs().max(b.abs()));
        Some(match kind {
            K::Add => {
                let mut acc = first.clone();
                for i in &items[1..] {
                    acc.lo = zip_map(&acc.lo, &i.lo, |a, b| a + b);
                    acc.hi = zip_map(&acc.hi, &i.hi, |a, b| a + b);
                }
                acc
            }
            K::EnvelopeMax | K::EnvelopeMin => {
                let mut acc = first.clone();
                for i in &items[1..] {
                    acc.lo = zip_map(&acc.lo, &i.lo, f64::min);
                    acc.hi = zip_map(&acc.hi, &i.hi, f64::max);
                }
                acc
            }
            K::EnvelopeAbsMax => {
                // Signed value of the largest magnitude over both bounds.
                let pick = |a: f64, b: f64| if a.abs() >= b.abs() { a } else { b };
                let mut acc = zip_map(&first.lo, &first.hi, pick);
                for i in &items[1..] {
                    let v = zip_map(&i.lo, &i.hi, pick);
                    acc = zip_map(&acc, &v, pick);
                }
                Interval {
                    lo: acc.clone(),
                    hi: acc,
                }
            }
            K::Abs => {
                let mut acc = mag(first);
                for i in &items[1..] {
                    acc = zip_map(&acc, &mag(i), |a, b| a + b);
                }
                Interval {
                    lo: acc.clone(),
                    hi: acc,
                }
            }
            K::Srss => {
                let mut acc = map1(&mag(first), |a| a * a);
                for i in &items[1..] {
                    acc = zip_map(&acc, &mag(i), |a, b| a + b * b);
                }
                let v = map1(&acc, f64::sqrt);
                Interval {
                    lo: v.clone(),
                    hi: v,
                }
            }
        })
    }
}

// ── Results ────────────────────────────────────────────────────────────

/// Influence table of one lane.
#[derive(Debug, Clone)]
pub struct LaneInfluence {
    pub id: u32,
    pub name: String,
    pub table: InfluenceTable,
    pub eccentricity: f64,
    pub width: f64,
}

/// One solved moving load case.
#[derive(Debug, Clone)]
pub struct MovingCaseResult {
    pub id: u32,
    pub name: String,
    pub max: FrameAnalysisResult3D,
    pub min: FrameAnalysisResult3D,
    /// Impact factor μ used, and the frequency it came from.
    pub mu: f64,
    pub frequency: Option<f64>,
    /// Span L0 used (m).
    pub l0: f64,
    /// Lane load (q N/m, P N) for lane-load vehicles.
    pub lane_load: Option<(f64, f64)>,
    /// Longitudinal reduction factor used.
    pub longitudinal: f64,
    /// Indices into [`MovingResults::lanes`].
    pub lane_idx: Vec<usize>,
    pub model: MovingLoadModel,
    pub min_lanes: usize,
    pub max_lanes: usize,
    pub factors: Vec<f64>,
    pub multiplier: f64,
}

/// Moving tracer output.
#[derive(Debug, Clone)]
pub struct TracerResult {
    pub case: u32,
    pub component: ResponseComponent,
    pub maximize: bool,
    pub value: f64,
    pub arrangement: CriticalArrangement,
    /// Concurrent result of the critical arrangement.
    pub result: FrameAnalysisResult3D,
    /// Drawn loads: `(lane index, loads)`.
    pub loads: Vec<(usize, Vec<TracerLoad>)>,
}

/// A drawn tracer load.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TracerLoad {
    /// Concentrated load (N) at lane distance `s`.
    Point { s: f64, p: f64 },
    /// Uniform load (N/m) on `[a, b]`.
    Uniform { a: f64, b: f64, q: f64 },
}

/// All moving-load results.
#[derive(Debug, Clone, Default)]
pub struct MovingResults {
    pub lanes: Vec<LaneInfluence>,
    pub cases: Vec<MovingCaseResult>,
    pub tracer: Option<TracerResult>,
}

impl MovingResults {
    pub fn case(&self, id: u32) -> Option<&MovingCaseResult> {
        self.cases.iter().find(|c| c.id == id)
    }

    fn solver_case<'a>(&'a self, c: &'a MovingCaseResult) -> SolverCase<'a> {
        SolverCase {
            lanes: c.lane_idx.iter().map(|&i| &self.lanes[i].table).collect(),
            model: c.model.clone(),
            min_lanes: c.min_lanes,
            max_lanes: c.max_lanes,
            lane_factors: c.factors.clone(),
            multiplier: c.multiplier,
        }
    }

    /// Moving tracer: critical arrangement + concurrent result of
    /// `component` (max or min) of moving case `case`.
    pub fn trace(
        &self,
        case: u32,
        component: ResponseComponent,
        maximize: bool,
        template: &FrameAnalysisResult3D,
    ) -> Result<TracerResult, String> {
        let c = self.case(case).ok_or("moving load case not solved")?;
        let sc = self.solver_case(c);
        let nn = sc.lanes.first().map_or(0, |t| t.n_nodes);
        let ci = component.index(nn);
        if sc.lanes.first().is_none_or(|t| ci >= t.n_components()) {
            return Err("response component out of range".into());
        }
        let arr = sc.critical(ci, maximize);
        let conc = sc.concurrent(&arr);
        let result = sc.lanes[0].to_result(&conc, template);
        let mut loads = Vec::new();
        let f = arr.lane_factor * c.multiplier;
        for (li, a) in &arr.lanes {
            let lane = c.lane_idx[*li];
            let v = match a {
                LaneArrangement::Lane(p) => {
                    let mut v: Vec<TracerLoad> = p
                        .intervals
                        .iter()
                        .map(|&(a, b)| TracerLoad::Uniform { a, b, q: p.q * f })
                        .collect();
                    if let Some(s) = p.point {
                        v.push(TracerLoad::Point { s, p: p.p * f });
                    }
                    v
                }
                LaneArrangement::Vehicle(p) => match &c.model {
                    MovingLoadModel::Vehicle { train, .. } => {
                        let end = self.lanes[lane].table.stations.last().map_or(0.0, |s| s.s);
                        train
                            .positions(p.front, p.backward)
                            .into_iter()
                            .filter(|(s, _)| *s >= -1e-9 && *s <= end + 1e-9)
                            .map(|(s, p)| TracerLoad::Point { s, p: p * f })
                            .collect()
                    }
                    MovingLoadModel::Lane { .. } => Vec::new(),
                },
            };
            loads.push((lane, v));
        }
        Ok(TracerResult {
            case,
            component,
            maximize,
            value: arr.value,
            arrangement: arr,
            result,
            loads,
        })
    }
}

/// 3-D point of lane distance `s` (on the lane centre: member axis plus
/// the eccentricity offset).
pub fn lane_point(lane: &LaneInfluence, s: f64) -> Option<[f64; 3]> {
    let st = &lane.table.stations;
    if st.is_empty() {
        return None;
    }
    let k = st
        .partition_point(|x| x.s <= s)
        .clamp(1, st.len().max(2) - 1)
        .min(st.len() - 1);
    let (a, b) = if st.len() == 1 {
        (&st[0], &st[0])
    } else {
        (&st[k - 1], &st[k])
    };
    let t = if b.s > a.s {
        ((s - a.s) / (b.s - a.s)).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let p = [
        a.point[0] + t * (b.point[0] - a.point[0]),
        a.point[1] + t * (b.point[1] - a.point[1]),
        a.point[2] + t * (b.point[2] - a.point[2]),
    ];
    // Offset: e·unit(t × up), up = +Y.
    let first = &st[0];
    let last = &st[st.len() - 1];
    let mut dir = [
        last.point[0] - first.point[0],
        0.0,
        last.point[2] - first.point[2],
    ];
    if (b.s - a.s) > 0.0 {
        dir = [b.point[0] - a.point[0], 0.0, b.point[2] - a.point[2]];
    }
    let n = [-dir[2], 0.0, dir[0]]; // dir × (0,1,0) = (−dz, 0, dx)
    let nn = (n[0] * n[0] + n[2] * n[2]).sqrt();
    if nn > 1e-12 {
        Some([
            p[0] + lane.eccentricity * n[0] / nn,
            p[1],
            p[2] + lane.eccentricity * n[2] / nn,
        ])
    } else {
        Some(p)
    }
}

impl EditModel {
    /// P7 moving-load input.
    pub fn moving(&self) -> &MovingLoadData {
        &self.loads().moving
    }

    /// Automatic span L0: the longest distance between consecutive nodes
    /// with a vertical (Dy) restraint along the lanes; the lane length when
    /// a lane has fewer than two.
    fn auto_span(&self, tables: &[&LaneInfluence]) -> f64 {
        let mut best = 0.0f64;
        for t in tables {
            let mut sup: Vec<f64> = Vec::new();
            let st = &t.table.stations;
            for (k, s) in st.iter().enumerate() {
                let m = &self.members()[s.member];
                let node = if s.xi <= 1e-12 {
                    Some(m.node_i)
                } else if s.xi >= 1.0 - 1e-12 {
                    Some(m.node_j)
                } else {
                    None
                };
                if let Some(n) = node
                    && self
                        .support(n)
                        .is_some_and(|sp| sp.dof(structural_analysis::Dof3D::Uy).is_some())
                    && sup.last().is_none_or(|x| (x - s.s).abs() > 1e-9)
                {
                    sup.push(s.s);
                }
                let _ = k;
            }
            let len = st.last().map_or(0.0, |s| s.s);
            if sup.len() < 2 {
                best = best.max(len);
            } else {
                for w in sup.windows(2) {
                    best = best.max(w[1] - w[0]);
                }
            }
        }
        best
    }

    /// Run the moving-load analysis (`None` when no moving case exists).
    /// `modal` supplies the fundamental frequency for the impact factor.
    pub fn run_moving(
        &self,
        selection: section_properties::SolverSelection,
        modal: Option<&ModalResult>,
    ) -> Result<Option<MovingResults>, String> {
        let data = self.moving();
        if data.cases.is_empty() {
            return Ok(None);
        }
        let first_case = self
            .load_cases()
            .first()
            .map(|c| c.id)
            .ok_or("no load case")?;
        let base = self
            .to_frame_model_for_case(first_case)
            .map_err(|e| e.message())?;
        let mut solver = FrameSolver3D::from_model(&base).map_err(|e| format!("{e}"))?;
        solver.set_solver(selection);
        // Geometry template of the result vectors (values are overwritten).
        let template = solver.solve().map_err(|e| format!("{e}"))?;
        let used: std::collections::BTreeSet<u32> = data
            .cases
            .iter()
            .flat_map(|c| c.lanes.iter().copied())
            .collect();
        let mut out = MovingResults::default();
        for lane in data.lanes.iter().filter(|l| used.contains(&l.id)) {
            let members: Vec<usize> = lane
                .members
                .iter()
                .map(|&m| {
                    self.member_index(crate::edit_model::MemberId(m))
                        .ok_or_else(|| format!("lane '{}': element {m} missing", lane.name))
                })
                .collect::<Result<_, _>>()?;
            let geo = LaneGeometry {
                members,
                eccentricity: lane.eccentricity,
                subdivisions: lane.subdivisions as usize,
            };
            let st = base
                .lane_stations(&geo)
                .map_err(|e| format!("lane '{}': {e}", lane.name))?;
            let table = solver
                .influence_table(&st, [0.0, -1.0, 0.0], lane.eccentricity)
                .map_err(|e| format!("lane '{}' influence lines: {e}", lane.name))?;
            out.lanes.push(LaneInfluence {
                id: lane.id,
                name: lane.name.clone(),
                table,
                eccentricity: lane.eccentricity,
                width: lane.width,
            });
        }
        let ctl = data.control;
        let (mu, freq) = match ctl.impact {
            ImpactMode::None => (0.0, None),
            ImpactMode::Fixed { mu } => (mu, None),
            ImpactMode::JtgFrequency { f } => (jtg_d60::impact_factor(f), Some(f)),
            ImpactMode::JtgMode => {
                let m = modal.ok_or(
                    "impact factor from the eigen mode needs an eigenvalue analysis (Analysis → Eigenvalue Analysis Control) or a user frequency",
                )?;
                let i = (ctl.impact_mode.max(1) - 1) as usize;
                let f = *m
                    .frequency
                    .get(i)
                    .ok_or("impact factor: eigen mode not computed")?;
                (jtg_d60::impact_factor(f), Some(f))
            }
        };
        for c in &data.cases {
            let v = data.vehicle(c.vehicle).ok_or("missing vehicle")?;
            let lane_idx: Vec<usize> = c
                .lanes
                .iter()
                .map(|l| {
                    out.lanes
                        .iter()
                        .position(|x| x.id == *l)
                        .ok_or("missing lane")
                })
                .collect::<Result<_, _>>()?;
            let tabs: Vec<&LaneInfluence> = lane_idx.iter().map(|&i| &out.lanes[i]).collect();
            let l0 = if c.span > 0.0 {
                c.span
            } else {
                self.auto_span(&tabs)
            };
            let dirs = data
                .lane(c.lanes[0])
                .map_or(LaneDirection::Both, |l| l.direction);
            let (model, lane_load) = match &v.kind {
                VehicleKind::JtgLane { class } => {
                    let (q, p) = jtg_d60::lane_load(class.to_solver(), l0);
                    let (q, p) = (q * 1e3, p * 1e3);
                    let ps = p * jtg_d60::PK_SHEAR_FACTOR;
                    (MovingLoadModel::Lane { q, p, p_shear: ps }, Some((q, p)))
                }
                VehicleKind::UserLane { q, p, p_shear } => (
                    MovingLoadModel::Lane {
                        q: *q,
                        p: *p,
                        p_shear: *p_shear,
                    },
                    Some((*q, *p)),
                ),
                k => (
                    MovingLoadModel::Vehicle {
                        train: k.train().ok_or("vehicle has no axles")?,
                        dirs: dirs.to_solver(),
                    },
                    None,
                ),
            };
            let longitudinal = if ctl.longitudinal {
                jtg_d60::longitudinal_factor(l0)
            } else {
                1.0
            };
            let factors = if c.lane_factors {
                jtg_d60::LANE_FACTORS.to_vec()
            } else {
                vec![1.0]
            };
            let multiplier = c.scale * (1.0 + mu) * longitudinal;
            let mut res = MovingCaseResult {
                id: c.id,
                name: c.name.clone(),
                max: template.clone(),
                min: template.clone(),
                mu,
                frequency: freq,
                l0,
                lane_load,
                longitudinal,
                lane_idx,
                model,
                min_lanes: c.min_lanes as usize,
                max_lanes: c.max_lanes as usize,
                factors,
                multiplier,
            };
            let sc = out.solver_case(&res);
            let mut env = sc.envelope();
            // 1.2·Pk applies to member shear always; to reactions only if
            // enabled — recompute reactions with the plain Pk otherwise.
            if !ctl.pk_shear_reactions
                && let MovingLoadModel::Lane { q, p, .. } = &res.model
            {
                let plain = SolverCase {
                    model: MovingLoadModel::Lane {
                        q: *q,
                        p: *p,
                        p_shear: *p,
                    },
                    ..sc.clone()
                };
                let e2 = plain.envelope();
                let n6 = 6 * base.n_nodes();
                for i in n6..2 * n6 {
                    env.max[i] = e2.max[i];
                    env.min[i] = e2.min[i];
                }
            }
            let t0 = &out.lanes[res.lane_idx[0]].table;
            res.max = t0.to_result(&env.max, &template);
            res.min = t0.to_result(&env.min, &template);
            out.cases.push(res);
        }
        Ok(Some(out))
    }
}

/// The P7 demo / screenshot bridge: 3-span continuous girder 30 + 40 + 30 m
/// along X (5 m elements), C50 box-like section, two lanes at ±1.75 m,
/// JTG lane load / 550 kN vehicle cases, eigen control for the impact
/// factor.
#[doc(hidden)]
pub fn p7_demo_bridge() -> EditModel {
    use crate::edit_model::SupportSpec;
    let mut m = EditModel::new();
    let mut nodes = Vec::new();
    let mut x = 0.0;
    nodes.push(m.add_node(0.0, 0.0, 0.0).unwrap());
    let mut sup = vec![nodes[0]];
    for span in [30.0, 40.0, 30.0] {
        let n = (span / 5.0) as usize;
        for k in 1..=n {
            nodes.push(
                m.add_node(x + span * k as f64 / n as f64, 0.0, 0.0)
                    .unwrap(),
            );
        }
        x += span;
        sup.push(*nodes.last().unwrap());
    }
    for w in nodes.windows(2) {
        let id = m.add_member(w[0], w[1]).unwrap();
        // C50: E 3.45e10, G 1.38e10; A 6.5 m², Iy (lateral) 45 m⁴,
        // Iz (vertical) 5.2 m⁴, J 9.0 m⁴.
        m.set_member_section(id, 3.45e10, 1.38e10, 6.5, 45.0, 5.2, 9.0)
            .unwrap();
    }
    for (i, n) in sup.iter().enumerate() {
        let spec = if i == 1 {
            SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), Some(0.0), None, None])
        } else {
            SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, None])
        };
        m.set_support(*n, spec).unwrap();
    }
    let members: Vec<u32> = m.members().iter().map(|x| x.id.0).collect();
    m.edit_loads(|l| {
        l.analysis.eigen = Some(crate::dynamics::EigenControl {
            n_modes: 6,
            ..Default::default()
        });
        let mv = &mut l.moving;
        for (id, e, name) in [(1u32, 1.75, "Lane 1"), (2, -1.75, "Lane 2")] {
            mv.lanes.push(TrafficLane {
                id,
                name: name.into(),
                members: members.clone(),
                eccentricity: e,
                width: 3.5,
                direction: LaneDirection::Both,
                subdivisions: 4,
            });
        }
        mv.vehicles.push(Vehicle {
            id: 1,
            name: "CH-CD (Class I)".into(),
            kind: VehicleKind::JtgLane { class: JtgClass::I },
        });
        mv.vehicles.push(Vehicle {
            id: 2,
            name: "CH-CL (550 kN)".into(),
            kind: VehicleKind::JtgTruck,
        });
        mv.cases.push(MovingLoadCase {
            id: 1,
            name: "MV-Lane".into(),
            vehicle: 1,
            lanes: vec![1, 2],
            min_lanes: 1,
            max_lanes: 2,
            scale: 1.0,
            span: 0.0,
            lane_factors: true,
        });
        mv.cases.push(MovingLoadCase {
            id: 2,
            name: "MV-Truck".into(),
            vehicle: 2,
            lanes: vec![1, 2],
            min_lanes: 1,
            max_lanes: 2,
            scale: 1.0,
            span: 0.0,
            lane_factors: true,
        });
    })
    .unwrap();
    m.set_case_self_weight(crate::edit_model::LoadCaseId(0), true)
        .unwrap();
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_state::{ActiveResult, Project};
    use crate::edit_model::{ComboTerm, LoadCaseId};
    use crate::loads::{ComboExt, ComboKind};

    #[test]
    fn serde_roundtrip_and_backward_compat() {
        let m = p7_demo_bridge();
        let s = serde_json::to_string(&m.loads().moving).unwrap();
        let back: MovingLoadData = serde_json::from_str(&s).unwrap();
        assert_eq!(&back, m.moving());
        // Old projects have no `moving` key at all.
        let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
        assert!(old.moving.is_default());
        // A minimal lane record gets defaults.
        let l: TrafficLane = serde_json::from_str(r#"{"id":1,"name":"L","members":[1]}"#).unwrap();
        assert_eq!(
            (l.width, l.subdivisions, l.direction),
            (3.5, 4, LaneDirection::Both)
        );
        let c: ComboExt = serde_json::from_str(r#"{"combo":1,"kind":"Add"}"#).unwrap();
        assert!(c.dyn_terms.is_empty());
    }

    #[test]
    fn validation_and_member_cleanup() {
        let model = p7_demo_bridge();
        let ids: Vec<u32> = model.members().iter().map(|m| m.id.0).collect();
        let mut d = model.moving().clone();
        assert!(d.validate(&ids).is_ok());
        assert!(d.validate(&ids[..2]).is_err());
        d.cases[0].min_lanes = 3;
        d.cases[0].max_lanes = 2;
        assert!(d.validate(&ids).is_err());
        let mut d = model.moving().clone();
        for &m in &ids {
            d.remove_member(m);
        }
        assert!(d.lanes.is_empty());
        assert!(d.cases.iter().all(|c| c.lanes.is_empty()));
    }

    #[test]
    fn demo_bridge_moving_analysis_and_tracer() {
        let m = p7_demo_bridge();
        let mut p = Project::empty();
        p.load_model("p7".into(), m);
        p.solve().unwrap();
        let a = p.analysis.as_ref().unwrap();
        let mv = a.moving.as_ref().unwrap();
        assert_eq!(mv.cases.len(), 2);
        let st = a.dynamics.modal.as_ref().unwrap().sturm.unwrap();
        assert!(st.passed() && st.found == 6, "{st:?}");
        // This girder triggers the retry (tol 1e-8 missed 7 modes).
        assert!(st.retries >= 1, "{st:?}");
        eprintln!("demo sturm {st:?}");
        let lane = &mv.cases[0];
        // Auto span = 40 m → Pk = 2(40+130) = 340 kN; qk 10.5 kN/m.
        assert!((lane.l0 - 40.0).abs() < 1e-9);
        assert_eq!(lane.lane_load, Some((10.5e3, 340.0e3)));
        let f1 = a.dynamics.modal.as_ref().unwrap().frequency[0];
        assert!((lane.mu - jtg_d60::impact_factor(f1)).abs() < 1e-12);
        // Envelope brackets zero and the tracer reproduces the extreme.
        // Vertical bending moment component of element 10 (local My or Mz
        // depending on the default orientation): the larger envelope.
        let mi = 9;
        let k = if lane.min.member_end_forces[mi][4].abs() > lane.min.member_end_forces[mi][5].abs()
        {
            4
        } else {
            5
        };
        let comp = ResponseComponent::MemberForce {
            member: mi,
            index: k,
        };
        let tpl = &a.cases[0].result;
        let tr = mv.trace(1, comp, false, tpl).unwrap();
        let v = lane.min.member_end_forces[mi][k];
        assert!(
            v < 0.0 && lane.max.member_end_forces[mi][k] > 0.0,
            "envelope [{v}, {}]",
            lane.max.member_end_forces[mi][k]
        );
        assert!((tr.result.member_end_forces[mi][k] - v).abs() < 1e-6 * v.abs());
        assert!((tr.value - v).abs() < 1e-6 * v.abs());
        assert!(!tr.loads.is_empty());
        // Truck tracer: axles on the lane, value reproduced.
        let tt = mv.trace(2, comp, false, tpl).unwrap();
        let vt = mv.cases[1].min.member_end_forces[mi][k];
        assert!((tt.result.member_end_forces[mi][k] - vt).abs() < 1e-6 * vt.abs());
        assert!(
            tt.loads
                .iter()
                .all(|(_, l)| l.iter().all(|x| matches!(x, TracerLoad::Point { .. })))
        );
        // Results selectable.
        p.set_active_dynamic(ActiveResult::MovingMax, 1);
        assert!(p.analysis_result().is_some());
    }

    #[test]
    fn rs_and_moving_terms_enter_load_combinations() {
        let mut m = p7_demo_bridge();
        m.edit_loads(|l| {
            use crate::dynamics::*;
            let gb = Gb50011Params::default();
            l.analysis.structure.self_weight_mass = true;
            l.analysis.spectra.push(SpectrumFunction {
                id: 1,
                name: "GB".into(),
                points: gb50011_curve(&gb),
                damping: 0.05,
                source: SpectrumSource::Gb50011(gb),
            });
            l.analysis.rs_cases.push(RsCase {
                id: 1,
                name: "RZ".into(),
                function: 1,
                dirs: [0.0, 0.0, 1.0],
                scale: 1.0,
                method: ModalRule::Cqc,
                dir_combination: DirCombination::Srss,
            });
        })
        .unwrap();
        let c1 = m.add_load_combination("DL+RS").unwrap();
        m.set_combination_terms(
            c1,
            vec![ComboTerm {
                case: LoadCaseId(0),
                factor: 1.0,
            }],
        )
        .unwrap();
        let c2 = m.add_load_combination("1.2DL+1.4MV").unwrap();
        m.set_combination_terms(
            c2,
            vec![ComboTerm {
                case: LoadCaseId(0),
                factor: 1.2,
            }],
        )
        .unwrap();
        m.edit_loads(|l| {
            l.combos.push(ComboExt {
                combo: c1.0,
                kind: ComboKind::Add,
                sub: Vec::new(),
                dyn_terms: vec![DynTerm {
                    source: DynSource::Rs,
                    id: 1,
                    factor: 1.0,
                }],
            });
            l.combos.push(ComboExt {
                combo: c2.0,
                kind: ComboKind::Add,
                sub: Vec::new(),
                dyn_terms: vec![DynTerm {
                    source: DynSource::Moving,
                    id: 1,
                    factor: 1.4,
                }],
            });
        })
        .unwrap();
        let mut p = Project::empty();
        p.load_model("p7".into(), m);
        p.solve().unwrap();
        let a = p.analysis.as_ref().unwrap();
        let dl = &a.cases[0].result;
        let rs = &a.dynamics.spectrum[0].result;
        let cr = a.combinations.iter().find(|c| c.combination == c1).unwrap();
        let cmin = cr
            .min
            .as_ref()
            .expect("interval combination has a min side");
        for i in 0..dl.reactions.len() {
            let (d, r) = (dl.reactions[i], rs.reactions[i].abs());
            assert!((cr.result.reactions[i] - (d + r)).abs() < 1e-6 * (d.abs() + r).max(1.0));
            assert!((cmin.reactions[i] - (d - r)).abs() < 1e-6 * (d.abs() + r).max(1.0));
        }
        let mv = &a.moving.as_ref().unwrap().cases[0];
        let cr2 = a.combinations.iter().find(|c| c.combination == c2).unwrap();
        let mi = 9;
        for k in 0..12 {
            let d = 1.2 * dl.member_end_forces[mi][k];
            let hi = d + 1.4 * mv.max.member_end_forces[mi][k];
            let lo = d + 1.4 * mv.min.member_end_forces[mi][k];
            let tol = 1e-6 * hi.abs().max(lo.abs()).max(1.0);
            assert!((cr2.result.member_end_forces[mi][k] - hi).abs() < tol);
            assert!((cr2.min.as_ref().unwrap().member_end_forces[mi][k] - lo).abs() < tol);
        }
        // Without interval terms the min side is absent (old behaviour).
        assert!(
            a.combinations
                .iter()
                .all(|c| c.combination == c1 || c.combination == c2 || c.min.is_none())
        );
        p.set_active_dynamic(ActiveResult::CombinationMin, c1.0);
        assert!(p.analysis_result().is_some());
    }

    #[test]
    fn interval_fold_rules() {
        let m = p7_demo_bridge();
        let r = m
            .to_frame_model_for_case(LoadCaseId(0))
            .unwrap()
            .solve()
            .unwrap();
        let a = Interval::value(&r, 1.0);
        let b = Interval::plus_minus(&r, 0.5);
        let add = Interval::fold(&[a.clone(), b.clone()], ComboKind::Add).unwrap();
        let i = (0..r.reactions.len())
            .find(|&i| r.reactions[i].abs() > 1.0)
            .unwrap();
        let v = r.reactions[i];
        assert!((add.hi.reactions[i] - (v + 0.5 * v.abs())).abs() < 1e-6);
        assert!((add.lo.reactions[i] - (v - 0.5 * v.abs())).abs() < 1e-6);
        let srss = Interval::fold(&[a, b], ComboKind::Srss).unwrap();
        assert!((srss.hi.reactions[i] - (v * v + 0.25 * v * v).sqrt()).abs() < 1e-6);
        let neg = Interval::range(&r, &map1(&r, |x| 2.0 * x), -1.0);
        assert!(neg.lo.reactions[i] <= neg.hi.reactions[i]);
    }
}
