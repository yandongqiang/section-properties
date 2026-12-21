//! Civil NX P10: cable elements, pretension loads, geometric nonlinear
//! analysis of cable structures, Unknown Load Factor, and the cable-stayed
//! / suspension bridge wizards.
//!
//! * **Cable element** (Civil NX *Element Type › Cable*): a member listed in
//!   [`CableData::elements`].  Linear analysis — *equivalent truss* with the
//!   Ernst modulus `E/(1 + (γ·L_h)²E/(12σ³))` at the element's reference
//!   tension (moments released); geometric nonlinear analysis — *elastic
//!   catenary* (or tension-only truss) with the unstressed length from the
//!   element pretension (tension at end i, horizontal force, or Lu).  This
//!   follows the Civil NX help ("cable element is automatically transformed
//!   to an equivalent truss element for linear analysis … elastic catenary
//!   cable element only in geometric nonlinear analysis").
//! * **Pretension Loads** (per load case): linear — an initial strain
//!   `−T/(E_eq·A)`; nonlinear — the unstressed length is shortened by
//!   `T·L/(EA)`.
//! * **Nonlinear analysis** of the listed load cases: Newton–Raphson with
//!   load steps (beams linear + optional P-Δ of their axial forces).
//! * **Unknown Load Factor**: square objective with equality / inequality
//!   constraints on displacements, beam forces, reactions or cable forces
//!   of the linear case results (active-set QP).
//! * **Wizards**: cable-stayed (fan / harp, two pylons, unit pretension case
//!   per symmetric cable group, ULF set-up, optional forward stages) and a
//!   3-span suspension bridge (funicular main cable from sag and hanger
//!   loads, catenary unstressed lengths, nonlinear dead-load case).
//!   Backward construction-stage analysis is a placeholder.
//!
//! Every default is GUI-editable (P10 dialogs) with reset.

// `!(x > 0.0)` is deliberate throughout: it also rejects NaN inputs.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;
use structural_analysis::cable::{
    CableElement3D, CableFormulation, CableNlOptions, Catenary, UlfBound, UlfConstraint,
    UlfObjective, ernst_modulus, funicular_shape, solve_cable_nonlinear, solve_ulf,
};

use crate::edit_model::{
    ComboTerm, EditError, EditMember, EditModel, LoadCaseId, MemberId, MemberUniformLoad3D, NodeId,
    SupportSpec,
};
use nx_i18n::trf;

/// Standard gravity used for the cable weight (m/s²) — same as self weight.
pub const G: f64 = 9.80665;

/// Element pretension input kind (Civil NX *Cable › Pretension / Horizontal
/// / Lu*).
pub const PRETENSION_KINDS: [&str; 3] = [
    "Tension (i-end)",
    "Horizontal force",
    "Unstressed length Lu",
];

/// A cable element definition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CableDef {
    pub member: u32,
    /// 0 tension at end i (N), 1 horizontal force (N), 2 unstressed length (m).
    pub kind: u8,
    pub value: f64,
    /// Linear analysis: Ernst equivalent modulus (otherwise plain truss).
    pub ernst: bool,
}

impl Default for CableDef {
    fn default() -> Self {
        Self {
            member: 0,
            kind: 0,
            value: 1.0e6,
            ernst: true,
        }
    }
}

/// A pretension load of a load case (Civil NX *Pretension Loads*).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct PretensionLoad {
    pub case: u32,
    pub member: u32,
    /// Pretension (N, tension +).
    pub force: f64,
}

/// Nonlinear analysis control (Civil NX *Nonlinear Analysis Control*:
/// large displacement, Newton–Raphson, load steps).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct NonlinearControl {
    /// Load cases analysed geometrically nonlinear.
    pub cases: Vec<u32>,
    pub load_steps: usize,
    pub max_iterations: usize,
    pub tolerance: f64,
    /// P-Δ of the beam axial forces (outer iterations).
    pub beam_geometric: bool,
    /// Cable formulation: elastic catenary (default) or tension-only truss.
    pub catenary: bool,
}

impl Default for NonlinearControl {
    fn default() -> Self {
        Self {
            cases: Vec::new(),
            load_steps: 5,
            max_iterations: 50,
            tolerance: 1e-8,
            beam_geometric: true,
            catenary: true,
        }
    }
}

/// Response kinds of an Unknown Load Factor constraint.
pub const ULF_KINDS: [&str; 4] = ["Displacement", "Beam force", "Reaction", "Cable force"];
/// Bound types.
pub const ULF_BOUNDS: [&str; 4] = ["=", "≤", "≥", "range"];

/// One Unknown Load Factor constraint.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct UlfConstraintDef {
    pub name: String,
    /// Index into [`ULF_KINDS`].
    pub kind: u8,
    /// Node (displacement / reaction) or element (beam / cable force) id.
    pub id: u32,
    /// Beam force at end j.
    pub j_end: bool,
    /// Component 0..5 (Dx…Rz / Fx…Mz).
    pub comp: u8,
    /// Index into [`ULF_BOUNDS`].
    pub bound: u8,
    pub v1: f64,
    pub v2: f64,
}

/// An Unknown Load Factor group.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct UlfDef {
    pub name: String,
    /// Known part: `(load case, factor)`.
    pub base: Vec<(u32, f64)>,
    /// Unknown load cases (one factor each).
    pub unknowns: Vec<u32>,
    /// Objective weights `Σ wᵢ·xᵢ²` (1.0 default).
    pub weights: Vec<f64>,
    pub lower: Vec<Option<f64>>,
    pub upper: Vec<Option<f64>>,
    pub constraints: Vec<UlfConstraintDef>,
    /// P10b: objective, index into [`ULF_OBJECTIVES`] (0 Square = P10 /
    /// Civil NX default, 1 Linear Σw·|x|, 2 Max Abs max w·|x|).
    pub objective: u8,
}

/// ULF objectives (P10b).
pub const ULF_OBJECTIVES: [&str; 3] = ["Square Σw·x²", "Linear Σw·|x|", "Max Abs max w·|x|"];

/// Objective of an index into [`ULF_OBJECTIVES`].
pub fn ulf_objective(k: u8) -> UlfObjective {
    match k {
        1 => UlfObjective::Linear,
        2 => UlfObjective::MaxAbs,
        _ => UlfObjective::Square,
    }
}

/// Linear influence of the unknown factors on the ULF constraint responses
/// (Cable Force Tuning): `response = base + Σ coeffs[i][j]·x_j`.
#[derive(Debug, Clone, PartialEq)]
pub struct UlfInfluence {
    pub names: Vec<String>,
    pub base: Vec<f64>,
    /// `[constraint][unknown]`.
    pub coeffs: Vec<Vec<f64>>,
    pub bounds: Vec<UlfBound>,
}

impl UlfInfluence {
    /// Responses for factors `x`.
    pub fn eval(&self, x: &[f64]) -> Vec<f64> {
        self.base
            .iter()
            .zip(&self.coeffs)
            .map(|(b, c)| b + c.iter().zip(x).map(|(a, v)| a * v).sum::<f64>())
            .collect()
    }

    /// Constraint `i` satisfied by factors `x`: tolerance 1e-7 relative to
    /// the magnitude of the terms `|base| + Σ|cᵢⱼ·xⱼ|` (round-off of the
    /// superposition), at least 1e-6 relative to the bound.
    pub fn ok(&self, i: usize, x: &[f64]) -> bool {
        let v = self.eval(x)[i];
        let scale = self.base[i].abs()
            + self.coeffs[i]
                .iter()
                .zip(x)
                .map(|(c, x)| (c * x).abs())
                .sum::<f64>();
        let tol = |r: f64| {
            (1e-7 * scale)
                .max(1e-6 * (1.0 + r.abs()) * if scale > 0.0 { 1.0 } else { 0.0 })
                .max(1e-12)
        };
        match self.bounds[i] {
            UlfBound::Equal(r) => (v - r).abs() <= tol(r),
            UlfBound::Upper(r) => v <= r + tol(r),
            UlfBound::Lower(r) => v >= r - tol(r),
            UlfBound::Range(a, b) => v >= a - tol(a) && v <= b + tol(b),
        }
    }

    /// Bound text.
    pub fn bound_text(&self, i: usize) -> String {
        match self.bounds[i] {
            UlfBound::Equal(r) => format!("= {r}"),
            UlfBound::Upper(r) => format!("≤ {r}"),
            UlfBound::Lower(r) => format!("≥ {r}"),
            UlfBound::Range(a, b) => format!("[{a}, {b}]"),
        }
    }
}

/// Cable-stayed wizard input (every value editable, defaults below).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CableStayedInput {
    /// 0 fan, 1 harp.
    pub layout: u8,
    pub side_span: f64,
    pub main_span: f64,
    /// Pylon height above the deck and below it (to the foundation).
    pub pylon_height: f64,
    pub pylon_below: f64,
    /// Cables per pylon side.
    pub cables: usize,
    /// Fan: anchor zone height at the pylon top (anchors spread over it).
    pub fan_zone: f64,
    /// Harp: lowest anchor height above the deck.
    pub harp_bottom: f64,
    pub girder: [f64; 6],
    pub girder_density: f64,
    pub pylon: [f64; 6],
    pub pylon_density: f64,
    pub cable_e: f64,
    pub cable_area: f64,
    pub cable_density: f64,
    /// Superimposed dead load on the deck (N/m).
    pub sidl: f64,
    /// Unit pretension of the PT cases (N).
    pub unit_pretension: f64,
    /// ULF: allowed |dy| of the side-span anchors (m).
    pub ulf_side_tolerance: f64,
    /// ULF: minimum cable force under DL + SIDL + PT (N, linear model).
    pub ulf_min_cable_force: f64,
    /// Generate forward construction stages.
    pub stages: bool,
    /// P10b: deck rigidly connected to the pylons (塔梁固结: in-plane
    /// rotation restrained at the deck–pylon node) instead of a bearing.
    /// With a bearing, the first cable pair of a balanced cantilever is
    /// statically determinate (the deck rotates freely about the bearing),
    /// so its two installation forces cannot be chosen independently.
    ///
    /// P10c: wizard default = fixed (backward CS closes exactly); the
    /// field-level `serde(default)` keeps `false` (bearing — the P10 / P10b
    /// behaviour) for stored wizard inputs written before the field existed.
    #[serde(default)]
    pub deck_pylon_fixed: bool,
}

impl Default for CableStayedInput {
    fn default() -> Self {
        Self {
            layout: 0,
            side_span: 100.0,
            main_span: 240.0,
            pylon_height: 60.0,
            pylon_below: 30.0,
            cables: 8,
            fan_zone: 10.0,
            harp_bottom: 15.0,
            // E, G, A, Iy (vertical), Iz (lateral), J
            girder: [3.45e10, 1.38e10, 8.0, 6.0, 120.0, 10.0],
            girder_density: 2600.0,
            pylon: [3.45e10, 1.38e10, 20.0, 60.0, 60.0, 80.0],
            pylon_density: 2600.0,
            cable_e: 1.95e11,
            cable_area: 0.015,
            cable_density: 8500.0,
            sidl: 60.0e3,
            unit_pretension: 1.0e3,
            ulf_side_tolerance: 0.05,
            ulf_min_cable_force: 1.0e6,
            stages: false,
            deck_pylon_fixed: true,
        }
    }
}

/// Suspension wizard input.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SuspensionInput {
    pub main_span: f64,
    pub side_span: f64,
    /// Main-cable sag at midspan below the tower tops.
    pub sag: f64,
    /// Lowest cable point above the deck.
    pub clearance: f64,
    pub hanger_spacing: f64,
    /// Deck dead load carried by the hangers (N/m).
    pub deck_load: f64,
    pub cable_e: f64,
    pub cable_area: f64,
    pub cable_density: f64,
    pub hanger_area: f64,
    pub girder: [f64; 6],
    /// Girder density (its weight is carried by the hangers too).
    pub girder_density: f64,
    pub tower: [f64; 6],
    pub tower_below: f64,
    /// Main-cable weight per arc length in the form finding (iterations).
    pub arc_weight_iterations: usize,
}

impl Default for SuspensionInput {
    fn default() -> Self {
        Self {
            main_span: 400.0,
            side_span: 120.0,
            sag: 40.0,
            clearance: 4.0,
            hanger_spacing: 20.0,
            deck_load: 120.0e3,
            cable_e: 1.95e11,
            cable_area: 0.25,
            cable_density: 8000.0,
            hanger_area: 4.0e-3,
            girder: [2.06e11, 7.9e10, 1.2, 2.5, 60.0, 4.0],
            girder_density: 7850.0,
            tower: [3.45e10, 1.38e10, 30.0, 300.0, 300.0, 400.0],
            tower_below: 30.0,
            arc_weight_iterations: 3,
        }
    }
}

/// Linear analysis of cable elements (Civil NX: a cable element is an
/// equivalent (Ernst) truss in linear analysis, so it may go into
/// compression).  Optional tension-only iteration in the spirit of Civil NX
/// *Main Control Data › Tension/Compression Truss Element* (iterate the
/// linear analysis; results are then no longer linearly superposable).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LinearCableControl {
    /// Iterate each linear static case, removing compressed cables.
    /// Default off (Civil NX: cable = equivalent truss in linear analysis).
    pub tension_only: bool,
    /// Number of iterations per load case.
    pub max_iterations: usize,
    /// Convergence tolerance (relative displacement error norm).
    pub tolerance: f64,
    /// Stiffness factor kept by a slack cable (keeps its nodes connected).
    pub slack_factor: f64,
}

impl Default for LinearCableControl {
    fn default() -> Self {
        Self {
            tension_only: false,
            max_iterations: 20,
            tolerance: 1e-6,
            slack_factor: 1e-6,
        }
    }
}

impl LinearCableControl {
    pub fn validate(&self) -> Result<(), String> {
        if !(1..=1000).contains(&self.max_iterations) {
            return Err("linear cable control: 1–1000 iterations per load case".into());
        }
        if !(self.tolerance.is_finite() && self.tolerance > 0.0) {
            return Err("linear cable control: tolerance must be > 0".into());
        }
        if !(self.slack_factor.is_finite() && self.slack_factor > 0.0 && self.slack_factor < 1.0) {
            return Err("linear cable control: slack stiffness factor must be in (0, 1)".into());
        }
        Ok(())
    }
}

/// Tension-only iteration record of one linear load case.
#[derive(Debug, Clone, PartialEq)]
pub struct TensionOnlyCase {
    pub case: u32,
    pub name: String,
    pub iterations: usize,
    /// Cable members slack (removed) in the converged state.
    pub slack: Vec<u32>,
    pub converged: bool,
}

/// Linear cable report: compressed cables per result + tension-only log.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LinearCableReport {
    /// `(result name, [(member, N)])` with mean N < 0 (compression, N).
    pub compressed: Vec<(String, Vec<(u32, f64)>)>,
    /// Same for load cases that carry pretension loads (unit PT cases of
    /// the wizards compress the other cables by design; logged as info).
    pub compressed_pretension: Vec<(String, Vec<(u32, f64)>)>,
    pub tension_only: Vec<TensionOnlyCase>,
}

impl LinearCableReport {
    /// Solver-log / Problems lines (warnings for compressed cables).
    pub fn messages(&self) -> Vec<(bool, String)> {
        let mut out = Vec::new();
        for t in &self.tension_only {
            out.push((
                !t.converged,
                format!(
                    "Tension-only cables, case '{}': {} iteration(s), {} slack cable(s){}{}",
                    t.name,
                    t.iterations,
                    t.slack.len(),
                    if t.slack.is_empty() {
                        String::new()
                    } else {
                        format!(" ({})", list_ids(&t.slack))
                    },
                    if t.converged {
                        ""
                    } else {
                        " \u{2014} NOT converged"
                    }
                ),
            ));
        }
        if !self.tension_only.is_empty() {
            out.push((
                false,
                "Tension-only iteration on: combinations of these cases are superposed and are not exact (Civil NX: \
                 analyse such a combination as one load case)."
                    .into(),
            ));
        }
        if !self.compressed_pretension.is_empty() {
            let n: usize = self
                .compressed_pretension
                .iter()
                .map(|(_, l)| l.len())
                .sum();
            out.push((
                false,
                format!(
                    "{} pretension load case(s) shorten their cables and relieve others ({} compressed cable result(s)) \
                     \u{2014} expected for unit pretension (PT) cases; only their combinations matter.",
                    self.compressed_pretension.len(),
                    n
                ),
            ));
        }
        for (name, list) in &self.compressed {
            let worst = list.iter().map(|(_, n)| *n).fold(0.0_f64, f64::min);
            let ids: Vec<u32> = list.iter().map(|(m, _)| *m).collect();
            out.push((
                true,
                format!(
                    "Linear analysis '{}': {} cable(s) in compression (min N = {:.1} kN; {}) \u{2014} cables are \
                     equivalent trusses in linear analysis; run the geometric nonlinear analysis or enable \
                     tension-only iteration (Cable \u{203a} Nonlinear Analysis Control).",
                    name,
                    list.len(),
                    worst / 1e3,
                    list_ids(&ids)
                ),
            ));
        }
        out
    }
}

fn list_ids(ids: &[u32]) -> String {
    let mut v: Vec<String> = ids.iter().take(8).map(|i| format!("E{i}")).collect();
    if ids.len() > 8 {
        v.push(format!("… +{}", ids.len() - 8));
    }
    v.join(", ")
}

/// All P10 input (stored in `LoadsData::cable`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct CableData {
    pub elements: Vec<CableDef>,
    pub pretensions: Vec<PretensionLoad>,
    pub control: NonlinearControl,
    /// Linear analysis of cables (tension-only iteration option).
    #[serde(skip_serializing_if = "is_default_linear")]
    pub linear: LinearCableControl,
    pub ulf: Vec<UlfDef>,
    /// Last wizard inputs (so the dialogs reopen with them).
    pub stayed: Option<CableStayedInput>,
    pub suspension: Option<SuspensionInput>,
}

impl CableData {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    pub fn element(&self, member: u32) -> Option<&CableDef> {
        self.elements.iter().find(|c| c.member == member)
    }

    pub fn remove_member(&mut self, m: u32) {
        self.elements.retain(|c| c.member != m);
        self.pretensions.retain(|p| p.member != m);
    }

    pub fn remove_case(&mut self, c: u32) {
        self.pretensions.retain(|p| p.case != c);
        self.control.cases.retain(|x| *x != c);
        for u in &mut self.ulf {
            u.base.retain(|(x, _)| *x != c);
            let keep: Vec<bool> = u.unknowns.iter().map(|x| *x != c).collect();
            fn filt<T>(v: &mut Vec<T>, keep: &[bool]) {
                let mut k = keep.iter();
                v.retain(|_| *k.next().unwrap_or(&true));
            }
            filt(&mut u.weights, &keep);
            filt(&mut u.lower, &keep);
            filt(&mut u.upper, &keep);
            u.unknowns.retain(|x| *x != c);
        }
    }

    /// Validate values and references.
    pub fn validate(&self, nodes: &[u32], members: &[u32], cases: &[u32]) -> Result<(), String> {
        self.linear.validate()?;
        for c in &self.elements {
            if !members.contains(&c.member) {
                return Err(trf!(
                    "cable element {} does not exist",
                    "索单元 {} 不存在",
                    c.member
                ));
            }
            if c.kind > 2 || !(c.value.is_finite() && c.value > 0.0) {
                return Err(trf!(
                    "cable element {}: pretension must be > 0",
                    "索单元 {}：初拉力必须 > 0",
                    c.member
                ));
            }
        }
        for p in &self.pretensions {
            if !members.contains(&p.member) || !cases.contains(&p.case) {
                return Err(trf!(
                    "pretension load on element {} / case #{} is dangling",
                    "单元 {} / 工况 #{} 上的初拉力荷载悬空（引用无效）",
                    p.member,
                    p.case
                ));
            }
            if !p.force.is_finite() {
                return Err("pretension load must be finite".into());
            }
        }
        let n = &self.control;
        if n.cases.iter().any(|c| !cases.contains(c)) {
            return Err("nonlinear analysis references a missing load case".into());
        }
        if !(1..=1000).contains(&n.load_steps)
            || !(1..=1000).contains(&n.max_iterations)
            || !(n.tolerance > 0.0 && n.tolerance < 1.0)
        {
            return Err(
                "nonlinear control: load steps / iterations 1..1000, 0 < tolerance < 1".into(),
            );
        }
        for u in &self.ulf {
            let k = u.unknowns.len();
            if u.weights.len() != k || u.lower.len() != k || u.upper.len() != k {
                return Err(trf!(
                    "unknown load factor '{}': inconsistent factor data",
                    "未知荷载系数“{}”：系数数据不一致",
                    u.name
                ));
            }
            if u.unknowns
                .iter()
                .chain(u.base.iter().map(|(c, _)| c))
                .any(|c| !cases.contains(c))
            {
                return Err(trf!(
                    "unknown load factor '{}' references a missing load case",
                    "未知荷载系数“{}”引用了不存在的荷载工况",
                    u.name
                ));
            }
            for c in &u.constraints {
                let ok = match c.kind {
                    0 | 2 => nodes.contains(&c.id),
                    1 | 3 => members.contains(&c.id),
                    _ => false,
                };
                if !ok || c.comp > 5 || c.bound > 3 {
                    return Err(trf!(
                        "unknown load factor '{}': constraint '{}' is invalid",
                        "未知荷载系数“{}”：约束条件“{}”无效",
                        u.name,
                        c.name
                    ));
                }
            }
        }
        Ok(())
    }
}

/// Unknown Load Factor outcome.
#[derive(Debug, Clone, PartialEq)]
pub struct UlfOutcome {
    pub factors: Vec<(u32, f64)>,
    /// `(constraint name, value, bound text)`.
    pub responses: Vec<(String, f64, String)>,
    pub objective: f64,
}

/// One nonlinear case result.
#[derive(Debug, Clone)]
pub struct NonlinearCase {
    pub case: u32,
    pub name: String,
    /// Full-model result (cable members carry their axial end forces).
    pub result: FrameAnalysisResult3D,
    /// `(member id, T_i, T_j, H, slack)`.
    pub cables: Vec<(u32, f64, f64, f64, bool)>,
    pub iterations: Vec<usize>,
    /// Relative residual history of the last load step.
    pub history: Vec<f64>,
    pub converged: bool,
}

/// P10 results.
#[derive(Debug, Clone, Default)]
pub struct CableResults {
    pub nonlinear: Vec<NonlinearCase>,
}

fn is_default_linear(c: &LinearCableControl) -> bool {
    *c == LinearCableControl::default()
}

fn op(e: impl Into<String>) -> EditError {
    EditError::InvalidOperation(e.into())
}

impl EditModel {
    /// Axial force N (tension +, N) of every cable member in a linear
    /// result: `(member id, member index, N)`.
    pub fn cable_axial(&self, r: &FrameAnalysisResult3D) -> Vec<(u32, usize, f64)> {
        self.cable()
            .elements
            .iter()
            .filter_map(|d| {
                let mi = self.member_index(MemberId(d.member))?;
                let f = r.member_end_forces.get(mi)?;
                Some((d.member, mi, 0.5 * (f[6] - f[0])))
            })
            .collect()
    }

    /// Compressed cables (N < −tol) of a linear result.
    pub fn compressed_cables(&self, r: &FrameAnalysisResult3D) -> Vec<(u32, f64)> {
        self.cable_axial(r)
            .into_iter()
            .filter(|(_, _, n)| *n < -1e-6 * n.abs().max(1.0))
            .map(|(m, _, n)| (m, n))
            .collect()
    }

    pub fn cable(&self) -> &CableData {
        &self.loads().cable
    }

    fn member_geometry(&self, m: &EditMember) -> Option<([f64; 3], [f64; 3])> {
        let (a, b) = (self.node(m.node_i)?, self.node(m.node_j)?);
        Some(([a.x, a.y, a.z], [b.x, b.y, b.z]))
    }

    /// Reference tension of a cable for the Ernst modulus (N).
    pub fn cable_reference_tension(&self, m: &EditMember, def: &CableDef) -> f64 {
        let Some((a, b)) = self.member_geometry(m) else {
            return 0.0;
        };
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let lh = (d[0] * d[0] + d[1] * d[1]).sqrt(); // horizontal (X–Y) projection
        let ea = m.section.E() * m.section.area();
        match def.kind {
            0 => def.value,
            1 => {
                if lh > 1e-9 {
                    def.value * l / lh
                } else {
                    def.value
                }
            }
            _ => (ea * (l - def.value) / def.value).max(0.0),
        }
    }

    /// Linear-analysis modulus of a cable element (Ernst, or E).
    pub fn cable_linear_modulus(&self, m: &EditMember, def: &CableDef) -> f64 {
        let e = m.section.E();
        if !def.ernst {
            return e;
        }
        let Some((a, b)) = self.member_geometry(m) else {
            return e;
        };
        let lh = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        let t = self.cable_reference_tension(m, def);
        ernst_modulus(e, m.density * self.gravity(), lh, t / m.section.area())
    }

    /// Solver section, releases and initial strain hooks for the frame
    /// model of a cable member (`None` for ordinary members).
    pub(crate) fn cable_frame_section(
        &self,
        m: &EditMember,
    ) -> Option<(structural_analysis::FrameSection3D, [bool; 6])> {
        let def = self.cable().element(m.id.0)?;
        let mut s = m.section;
        s.set_E(self.cable_linear_modulus(m, def)).ok()?;
        Some((s, [false, true, true, true, true, true]))
    }

    /// Nodes whose every element is a cable and that have no support:
    /// their rotations are restrained (Civil NX auto-constraint of truss
    /// nodes).
    pub fn cable_only_nodes(&self) -> Vec<NodeId> {
        let c = self.cable();
        if c.elements.is_empty() {
            return Vec::new();
        }
        let mut out = Vec::new();
        for n in self.nodes() {
            if self.support(n.id).is_some() {
                continue;
            }
            let mut any = false;
            let mut all_cable = true;
            for m in self
                .members()
                .iter()
                .filter(|m| m.node_i == n.id || m.node_j == n.id)
            {
                any = true;
                if c.element(m.id.0).is_none() {
                    all_cable = false;
                    break;
                }
            }
            if any && all_cable {
                out.push(n.id);
            }
        }
        out
    }

    /// Global translation axes (0 = X, 1 = Y, 2 = Z) of a cable-only node
    /// along which none of its cables has a component: a cable net in a
    /// global plane has no stiffness normal to that plane in linear
    /// analysis (truss), so that translation is restrained like the
    /// rotations (Civil NX singularity auto-constraint).  A nodal load along
    /// a restrained axis goes into the reaction.
    pub fn cable_only_free_axes(&self, nid: NodeId) -> Vec<usize> {
        let pos = |id: NodeId| {
            self.nodes()
                .iter()
                .find(|n| n.id == id)
                .map(|n| [n.x, n.y, n.z])
        };
        let Some(p) = pos(nid) else { return Vec::new() };
        let mut used = [false; 3];
        for m in self
            .members()
            .iter()
            .filter(|m| m.node_i == nid || m.node_j == nid)
        {
            let other = if m.node_i == nid { m.node_j } else { m.node_i };
            let Some(q) = pos(other) else { continue };
            let d = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
            let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-300);
            for k in 0..3 {
                if (d[k] / l).abs() > 1e-9 {
                    used[k] = true;
                }
            }
        }
        (0..3).filter(|&k| !used[k]).collect()
    }

    /// Linear initial strain of the pretension loads of `case` on `m`.
    pub(crate) fn pretension_strain(&self, m: &EditMember, case: LoadCaseId) -> f64 {
        let t: f64 = self
            .cable()
            .pretensions
            .iter()
            .filter(|p| p.case == case.0 && p.member == m.id.0)
            .map(|p| p.force)
            .sum();
        if t == 0.0 {
            return 0.0;
        }
        let e = self
            .cable()
            .element(m.id.0)
            .map_or(m.section.E(), |d| self.cable_linear_modulus(m, d));
        -t / (e * m.section.area())
    }

    /// Unstressed length of a cable for the nonlinear analysis.
    pub fn cable_unstressed_length(
        &self,
        m: &EditMember,
        def: &CableDef,
        catenary: bool,
    ) -> Result<f64, String> {
        let (a, b) = self.member_geometry(m).ok_or("cable nodes missing")?;
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let lh = (d[0] * d[0] + d[1] * d[1]).sqrt(); // horizontal (X–Y) projection
        let ea = m.section.E() * m.section.area();
        let w = m.density * self.gravity() * m.section.area();
        if def.kind == 2 {
            return Ok(def.value);
        }
        let cat = catenary && w > 0.0 && lh > 1e-3 * l;
        if cat {
            let r = if def.kind == 1 {
                Catenary::l0_for_horizontal(ea, w, lh, d[2], def.value)
            } else {
                Catenary::l0_for_tension_i(ea, w, lh, d[2], def.value)
            };
            return r.map_err(|e| trf!("cable element {}: {e}", "索单元 {}：{e}", m.id.0));
        }
        let t = self.cable_reference_tension(m, def);
        Ok(l / (1.0 + t / ea))
    }

    /// Geometric nonlinear analysis of the listed cases (`None` without).
    pub fn run_cable_nonlinear(&self) -> Result<Option<CableResults>, String> {
        let c = self.cable();
        if c.control.cases.is_empty() {
            return Ok(None);
        }
        let ctl = &c.control;
        let node_index = |id: NodeId| self.nodes().iter().position(|n| n.id == id);
        let mut out = CableResults::default();
        for &case in &ctl.cases {
            let cid = LoadCaseId(case);
            let name = self
                .load_case(cid)
                .map(|x| x.name.clone())
                .ok_or("nonlinear case missing")?;
            let mut cables = Vec::new();
            let mut ids = Vec::new();
            for def in &c.elements {
                let m = self
                    .member(MemberId(def.member))
                    .ok_or("cable element missing")?;
                let mut l0 = self.cable_unstressed_length(m, def, ctl.catenary)?;
                let ea = m.section.E() * m.section.area();
                let (a, b) = self.member_geometry(m).ok_or("cable nodes missing")?;
                let l =
                    ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
                let tp: f64 = c
                    .pretensions
                    .iter()
                    .filter(|p| p.case == case && p.member == def.member)
                    .map(|p| p.force)
                    .sum();
                l0 -= tp * l / ea;
                if !(l0 > 0.0) {
                    return Err(trf!(
                        "cable element {}: pretension load exceeds its length",
                        "索单元 {}：初拉力荷载超过其长度",
                        def.member
                    ));
                }
                // L1: factor applies; the catenary weight is a scalar
                // along -Z, so a tilted direction contributes its -Z
                // component only (partial, labelled in the registry).
                let sw_factor = self
                    .load_case(cid)
                    .filter(|x| x.self_weight)
                    .map(|x| -x.self_weight_vector()[2]);
                cables.push(CableElement3D {
                    node_i: node_index(m.node_i).ok_or("node")?,
                    node_j: node_index(m.node_j).ok_or("node")?,
                    ea,
                    w: match sw_factor {
                        Some(f) => f * m.density * self.gravity() * m.section.area(),
                        None => 0.0,
                    },
                    l0,
                    formulation: if ctl.catenary {
                        CableFormulation::Catenary
                    } else {
                        CableFormulation::Truss
                    },
                });
                ids.push(def.member);
            }
            // Beam model: the model without its cable elements.
            let mut beams = self.clone();
            for id in &ids {
                beams
                    .delete_member(MemberId(*id))
                    .map_err(|e| e.message())?;
            }
            let fm = beams
                .to_frame_model_for_case(cid)
                .map_err(|e| e.message())?;
            let opts = CableNlOptions {
                load_steps: ctl.load_steps,
                max_iterations: ctl.max_iterations,
                tolerance: ctl.tolerance,
                beam_geometric: ctl.beam_geometric,
                vertical_axis: crate::edit_model::VERTICAL_AXIS,
            };
            let r = solve_cable_nonlinear(&fm, &cables, &opts)
                .map_err(|e| trf!("nonlinear case '{name}': {e}", "非线性工况“{name}”：{e}"))?;
            // Full-model result in model member order.
            let mut res = r.result.clone();
            let mut forces = Vec::with_capacity(self.members().len());
            let mut nodes = Vec::new();
            let mut refs = Vec::new();
            let mut bi = 0;
            for m in self.members() {
                if let Some(k) = ids.iter().position(|x| *x == m.id.0) {
                    let f = r.cables[k];
                    let mut e = [0.0; 12];
                    e[0] = -f.t_i;
                    e[6] = f.t_j;
                    forces.push(e);
                } else {
                    forces.push(r.result.member_end_forces[bi]);
                    bi += 1;
                }
                nodes.push((
                    node_index(m.node_i).unwrap_or(0),
                    node_index(m.node_j).unwrap_or(0),
                ));
                refs.push(m.ref_vec);
            }
            // Beam-submodel resultant misses cable weight (already
            // `None` from the cable solver; keep it explicit).
            res.applied_resultant = None;
            res.member_end_forces = forces;
            res.member_nodes = nodes;
            res.member_ref_vecs = refs;
            res.n_members = self.members().len();
            out.nonlinear.push(NonlinearCase {
                case,
                name,
                result: res,
                cables: ids
                    .iter()
                    .zip(&r.cables)
                    .map(|(id, f)| (*id, f.t_i, f.t_j, f.h, f.slack))
                    .collect(),
                iterations: r.iterations,
                history: r.history,
                converged: r.converged,
            });
        }
        Ok(Some(out))
    }

    /// Response of a ULF constraint in a result.
    pub fn ulf_response(&self, r: &FrameAnalysisResult3D, c: &UlfConstraintDef) -> Option<f64> {
        let comp = c.comp.min(5) as usize;
        match c.kind {
            0 | 2 => {
                let ni = self.nodes().iter().position(|n| n.id.0 == c.id)?;
                let v = if c.kind == 0 {
                    &r.displacements
                } else {
                    &r.reactions
                };
                v.get(ni * 6 + comp).copied()
            }
            1 => {
                let mi = self.member_index(MemberId(c.id))?;
                r.member_end_forces
                    .get(mi)
                    .map(|f| f[if c.j_end { 6 } else { 0 } + comp])
            }
            3 => {
                let mi = self.member_index(MemberId(c.id))?;
                r.member_end_forces.get(mi).map(|f| 0.5 * (f[6] - f[0]))
            }
            _ => None,
        }
    }

    /// Influence matrix of a ULF group from the linear case results.
    pub fn ulf_influence(
        &self,
        def: &UlfDef,
        cases: &[crate::app_state::CaseResult],
    ) -> Result<UlfInfluence, String> {
        if def.unknowns.is_empty() {
            return Err("no unknown load cases".into());
        }
        if def.constraints.is_empty() {
            return Err("no constraints".into());
        }
        let res = |c: u32| {
            cases
                .iter()
                .find(|r| r.case.0 == c)
                .map(|r| &r.result)
                .ok_or(trf!(
                    "load case #{c} has no result",
                    "荷载工况 #{c} 没有结果"
                ))
        };
        let mut inf = UlfInfluence {
            names: Vec::new(),
            base: Vec::new(),
            coeffs: Vec::new(),
            bounds: Vec::new(),
        };
        for c in &def.constraints {
            let mut base = 0.0;
            for (case, f) in &def.base {
                base += f * self.ulf_response(res(*case)?, c).ok_or("bad constraint")?;
            }
            let coeffs = def
                .unknowns
                .iter()
                .map(|u| {
                    self.ulf_response(res(*u)?, c)
                        .ok_or_else(|| "bad constraint".to_string())
                })
                .collect::<Result<Vec<f64>, String>>()?;
            inf.bounds.push(match c.bound {
                0 => UlfBound::Equal(c.v1),
                1 => UlfBound::Upper(c.v1),
                2 => UlfBound::Lower(c.v1),
                _ => UlfBound::Range(c.v1.min(c.v2), c.v1.max(c.v2)),
            });
            inf.names.push(c.name.clone());
            inf.base.push(base);
            inf.coeffs.push(coeffs);
        }
        Ok(inf)
    }

    /// Solve an Unknown Load Factor group from the linear case results
    /// (objective [`UlfDef::objective`]).
    pub fn run_ulf(
        &self,
        def: &UlfDef,
        cases: &[crate::app_state::CaseResult],
    ) -> Result<UlfOutcome, String> {
        let inf = self.ulf_influence(def, cases)?;
        let cons: Vec<UlfConstraint> = inf
            .base
            .iter()
            .zip(&inf.coeffs)
            .zip(&inf.bounds)
            .map(|((b, c), bd)| UlfConstraint {
                base: *b,
                coeffs: c.clone(),
                bound: *bd,
            })
            .collect();
        let bounds: Vec<(Option<f64>, Option<f64>)> = def
            .lower
            .iter()
            .copied()
            .zip(def.upper.iter().copied())
            .collect();
        let s = solve_ulf(ulf_objective(def.objective), &def.weights, &bounds, &cons)
            .map_err(|e| format!("{e}"))?;
        Ok(UlfOutcome {
            factors: def
                .unknowns
                .iter()
                .copied()
                .zip(s.factors.iter().copied())
                .collect(),
            responses: (0..inf.names.len())
                .map(|i| (inf.names[i].clone(), s.responses[i], inf.bound_text(i)))
                .collect(),
            objective: s.objective,
        })
    }

    /// Outcome of manually tuned factors `x` (Cable Force Tuning).
    pub fn tuned_outcome(&self, def: &UlfDef, inf: &UlfInfluence, x: &[f64]) -> UlfOutcome {
        let v = inf.eval(x);
        let w = |i: usize| def.weights.get(i).copied().unwrap_or(1.0);
        let objective = match def.objective {
            1 => x.iter().enumerate().map(|(i, x)| w(i) * x.abs()).sum(),
            2 => x
                .iter()
                .enumerate()
                .map(|(i, x)| w(i) * x.abs())
                .fold(0.0, f64::max),
            _ => x.iter().enumerate().map(|(i, x)| w(i) * x * x).sum(),
        };
        UlfOutcome {
            factors: def
                .unknowns
                .iter()
                .copied()
                .zip(x.iter().copied())
                .collect(),
            responses: (0..inf.names.len())
                .map(|i| (inf.names[i].clone(), v[i], inf.bound_text(i)))
                .collect(),
            objective,
        }
    }

    /// Create a load combination `base + Σ xᵢ·unknownᵢ` from a ULF outcome.
    pub fn ulf_combination(
        &mut self,
        def: &UlfDef,
        out: &UlfOutcome,
    ) -> Result<LoadCaseId, EditError> {
        let id = self.add_load_combination(&format!("{} (ULF)", def.name))?;
        let mut terms: Vec<ComboTerm> = def
            .base
            .iter()
            .map(|(c, f)| ComboTerm {
                case: LoadCaseId(*c),
                factor: *f,
            })
            .collect();
        terms.extend(out.factors.iter().map(|(c, f)| ComboTerm {
            case: LoadCaseId(*c),
            factor: *f,
        }));
        self.set_combination_terms(id, terms)?;
        Ok(id)
    }

    /// Scale the pretension loads of every unknown case by its factor (so
    /// the PT cases carry the solved pretensions, e.g. for stages).
    pub fn apply_ulf_to_pretensions(&mut self, out: &UlfOutcome) -> Result<(), EditError> {
        self.edit_loads(|l| {
            for p in &mut l.cable.pretensions {
                if let Some((_, f)) = out.factors.iter().find(|(c, _)| *c == p.case) {
                    p.force *= f;
                }
            }
        })
    }
}

// ── Wizards ──────────────────────────────────────────────────────────────

fn set_section(
    m: &mut EditModel,
    id: MemberId,
    s: &[f64; 6],
    density: f64,
) -> Result<(), EditError> {
    m.set_member_section(id, s[0], s[1], s[2], s[3], s[4], s[5])?;
    m.set_member_density(id, density)
}

/// Build a two-pylon cable-stayed bridge (single cable plane y = 0, Z up).
///
/// Deck along +X at z = 0 from 0 to `2·side + main`; pylons at `side` and
/// `side + main`; cable anchors on the deck every `side / n` (side span)
/// and `main / (2n)` (main span).  Load cases: `DL` (self weight), `SIDL`,
/// and one unit-pretension case per symmetric cable group (`PT-S1…n` side
/// span, `PT-M1…n` main span; both pylons).  A ULF group "Deck profile"
/// asks for zero vertical deck displacement at the anchors of the left
/// half under DL + SIDL.
///
/// # Errors
///
/// Non-positive dimensions or too few cables.
pub fn cable_stayed_wizard(p: &CableStayedInput) -> Result<EditModel, EditError> {
    let n = p.cables;
    if !(1..=40).contains(&n) || !(p.side_span > 0.0 && p.main_span > 0.0 && p.pylon_height > 0.0) {
        return Err(op(
            "cable-stayed wizard: spans, pylon height > 0 and 1–40 cables per side",
        ));
    }
    let mut m = EditModel::new();
    let total = 2.0 * p.side_span + p.main_span;
    let (px1, px2) = (p.side_span, p.side_span + p.main_span);
    // Deck stations.
    // Side spans: n + 1 segments (the outermost cable anchors one segment
    // before the abutment); main span: 2n segments.
    let ns = (n + 1) as f64;
    let mut xs: Vec<f64> = (0..=n + 1).map(|k| p.side_span * k as f64 / ns).collect();
    xs.extend((1..=2 * n).map(|k| px1 + p.main_span * k as f64 / (2 * n) as f64));
    xs.extend(
        (1..=n + 1)
            .map(|k| px2 + p.side_span * k as f64 / ns)
            .collect::<Vec<_>>(),
    );
    let deck: Vec<NodeId> = xs
        .iter()
        .map(|&x| m.add_node(x, 0.0, 0.0))
        .collect::<Result<_, _>>()?;
    let mut deck_el = Vec::new();
    for w in deck.windows(2) {
        let id = m.add_member(w[0], w[1])?;
        set_section(&mut m, id, &p.girder, p.girder_density)?;
        deck_el.push(id);
    }
    // Pylon anchor heights (index 0 = lowest cable, n-1 = outermost).
    let anchor_h: Vec<f64> = (0..n)
        .map(|k| {
            let t = if n == 1 {
                1.0
            } else {
                k as f64 / (n - 1) as f64
            };
            if p.layout == 0 {
                p.pylon_height - p.fan_zone * (1.0 - t)
            } else {
                p.harp_bottom + (p.pylon_height - p.harp_bottom) * t
            }
        })
        .collect();
    let mut pylon_tops = Vec::new();
    let mut cable_groups: Vec<Vec<MemberId>> = vec![Vec::new(); 2 * n];
    let mut stage_cables: Vec<Vec<MemberId>> = vec![Vec::new(); n];
    for (pi, &px) in [px1, px2].iter().enumerate() {
        let base = m.add_node(px, 0.0, -p.pylon_below)?;
        m.set_support(base, SupportSpec::fixed())?;
        let mut hs: Vec<f64> = anchor_h.clone();
        hs.sort_by(f64::total_cmp);
        hs.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        let mut prev = base;
        let mut at: Vec<(f64, NodeId)> = Vec::new();
        for &h in &hs {
            let nd = m.add_node(px, 0.0, h)?;
            let e = m.add_member(prev, nd)?;
            set_section(&mut m, e, &p.pylon, p.pylon_density)?;
            at.push((h, nd));
            prev = nd;
        }
        pylon_tops.push(prev);
        // Deck at the pylon: vertical + lateral bearings (two lateral
        // bearings also restrain the rotation about the vertical axis, so
        // the balanced cantilevers of the stages are laterally stable);
        // longitudinal fixed at both pylons — with a free Dx the cantilever
        // of a stage would rotate about the common anchor of its first
        // cable pair (mechanism).
        let di = xs.iter().position(|x| (x - px).abs() < 1e-9).unwrap_or(0);
        // Free (bearing) rotation: Ry = in-plane bending of the deck.
        m.set_support(
            deck[di],
            SupportSpec::custom([
                Some(0.0),
                Some(0.0),
                Some(0.0),
                Some(0.0),
                p.deck_pylon_fixed.then_some(0.0),
                Some(0.0),
            ]),
        )?;
        for k in 0..n {
            let anchor = at
                .iter()
                .find(|(h, _)| (h - anchor_h[k]).abs() < 1e-6)
                .map(|x| x.1)
                .unwrap_or(prev);
            // Outward k: deck index offset (k + 1) from the pylon.
            for (side, sgn) in [(0usize, -1i64), (1, 1)] {
                let idx = di as i64 + sgn * (k as i64 + 1);
                let dn = deck[idx as usize];
                let e = m.add_member(dn, anchor)?;
                let i = round_bar_inertia(p.cable_area);
                m.set_member_section(e, p.cable_e, p.cable_e / 2.6, p.cable_area, i, i, 2.0 * i)?;
                m.set_member_density(e, p.cable_density)?;
                // Side-span cables: pylon 1 left / pylon 2 right.
                let is_side = (pi == 0 && side == 0) || (pi == 1 && side == 1);
                cable_groups[if is_side { k } else { n + k }].push(e);
                stage_cables[k].push(e);
            }
        }
    }
    for end in [deck[0], *deck.last().unwrap()] {
        m.set_support(
            end,
            SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, None]),
        )?;
    }
    let dl = m.load_cases()[0].id;
    m.rename_load_case(dl, "DL")?;
    m.set_case_self_weight(dl, true)?;
    let sidl = m.add_load_case("SIDL")?;
    m.set_active_case(sidl)?;
    for &e in &deck_el {
        m.set_member_uniform_load(e, MemberUniformLoad3D::new(0.0, 0.0, -p.sidl))?;
    }
    let mut pt_cases = Vec::new();
    for g in 0..2 * n {
        let name = if g < n {
            format!("PT-S{}", g + 1)
        } else {
            format!("PT-M{}", g - n + 1)
        };
        pt_cases.push(m.add_load_case(&name)?);
    }
    m.set_active_case(dl)?;
    let cable_ids: Vec<MemberId> = cable_groups.iter().flatten().copied().collect();
    // Left-half anchors: side-span anchors of pylon 1 and main-span anchors
    // up to midspan.
    let di1 = n + 1;
    // "Zero displacement" targets: main-span anchors dz = 0, pylon-top
    // dx = 0 (backstays balance the pylon), side-span anchors |dz| ≤ tol;
    // factors ≥ 0.  Square objective Σx².
    let tol = p.ulf_side_tolerance;
    let mut cons = Vec::new();
    for k in 0..n {
        cons.push(UlfConstraintDef {
            name: format!("dz main {}", k + 1),
            kind: 0,
            id: deck[di1 + k + 1].0,
            comp: 2,
            bound: 0,
            ..Default::default()
        });
    }
    cons.push(UlfConstraintDef {
        name: "dx pylon top".into(),
        kind: 0,
        id: pylon_tops[0].0,
        comp: 0,
        bound: 0,
        ..Default::default()
    });
    for k in 0..n {
        cons.push(UlfConstraintDef {
            name: format!("dz side {}", k + 1),
            kind: 0,
            id: deck[di1 - (k + 1)].0,
            comp: 2,
            bound: 3,
            v1: -tol,
            v2: tol,
            ..Default::default()
        });
    }
    for e in cable_groups.iter().flatten() {
        cons.push(UlfConstraintDef {
            name: format!("T cable {}", e.0),
            kind: 3,
            id: e.0,
            bound: 2,
            v1: p.ulf_min_cable_force,
            ..Default::default()
        });
    }
    let pinput = p.clone();
    m.edit_loads(|l| {
        let c = &mut l.cable;
        for &e in &cable_ids {
            c.elements.push(CableDef {
                member: e.0,
                kind: 0,
                value: 2.0e6,
                ernst: true,
            });
        }
        for (g, ids) in cable_groups.iter().enumerate() {
            for e in ids {
                c.pretensions.push(PretensionLoad {
                    case: pt_cases[g].0,
                    member: e.0,
                    force: pinput.unit_pretension,
                });
            }
        }
        let k = pt_cases.len();
        c.ulf.push(UlfDef {
            name: "Deck profile".into(),
            base: vec![(dl.0, 1.0), (sidl.0, 1.0)],
            unknowns: pt_cases.iter().map(|c| c.0).collect(),
            weights: vec![1.0; k],
            lower: vec![Some(0.0); k],
            upper: vec![None; k],
            constraints: cons,
            objective: 0,
        });
        c.stayed = Some(pinput.clone());
        if pinput.stages {
            // Forward stages: pylons + deck at the pylons, then segment k
            // with cable group k (both sides, both pylons) and its PT cases.
            let st = &mut l.stage;
            let pylon_and_root: Vec<u32> = Vec::new();
            st.structure_groups.push(crate::stage::NamedGroup {
                name: "Pylons".into(),
                ids: pylon_and_root,
            });
            st.load_groups.push(crate::stage::LoadGroup {
                name: "DL".into(),
                cases: vec![dl.0],
            });
            let mut stages = vec![crate::stage::StageDef {
                name: "CS0 pylons".into(),
                duration: 10.0,
                elements_on: vec![crate::stage::GroupActivation {
                    group: "Pylons".into(),
                    age: 28.0,
                }],
                boundaries_on: Vec::new(),
                loads_on: vec!["DL".into()],
                ..Default::default()
            }];
            for k in 0..n {
                let gname = format!("Seg{}", k + 1);
                st.structure_groups.push(crate::stage::NamedGroup {
                    name: gname.clone(),
                    ids: Vec::new(),
                });
                st.load_groups.push(crate::stage::LoadGroup {
                    name: format!("PT{}", k + 1),
                    cases: vec![pt_cases[k].0, pt_cases[n + k].0],
                });
                stages.push(crate::stage::StageDef {
                    name: format!("CS{} segment + cables {}", k + 1, k + 1),
                    duration: 7.0,
                    elements_on: vec![crate::stage::GroupActivation {
                        group: gname,
                        age: 28.0,
                    }],
                    loads_on: vec![format!("PT{}", k + 1)],
                    ..Default::default()
                });
            }
            st.load_groups.push(crate::stage::LoadGroup {
                name: "SIDL".into(),
                cases: vec![sidl.0],
            });
            stages.push(crate::stage::StageDef {
                name: "CS final SIDL".into(),
                duration: 30.0,
                loads_on: vec!["SIDL".into()],
                ..Default::default()
            });
            st.stages = stages;
            st.control.creep = false;
            st.control.shrinkage = false;
        }
    })?;
    if p.stages {
        // Fill the stage groups: pylon members + the deck elements adjacent
        // to the pylons in CS0; segment k = deck elements at distance k+1
        // from each pylon (both sides) + cables of group k.
        let pylon_ids: Vec<u32> = m
            .members()
            .iter()
            .filter(|e| {
                let (a, b) = (m.node(e.node_i).unwrap(), m.node(e.node_j).unwrap());
                (a.x - b.x).abs() < 1e-9
                    && (a.z - b.z).abs() < 1e-9
                    && cable_ids.iter().all(|c| *c != e.id)
            })
            .map(|e| e.id.0)
            .collect();
        let deck_ids: Vec<(f64, u32)> = deck_el
            .iter()
            .map(|e| {
                let mm = m.member(*e).unwrap();
                let xa = m.node(mm.node_i).unwrap().x;
                (xa, e.0)
            })
            .collect();
        let seg = |k: usize| -> Vec<u32> {
            // Elements whose start lies k elements away from a pylon.
            let mut v = Vec::new();
            for px in [px1, px2] {
                let di = xs.iter().position(|x| (x - px).abs() < 1e-9).unwrap();
                let (d, k) = (di as i64, k as i64);
                let mut idxs = vec![d - 1 - k, d + k];
                if k as usize == n - 1 {
                    // The abutment segment of the side span.
                    idxs.push(if px == px1 { d - 2 - k } else { d + k + 1 });
                }
                for idx in idxs {
                    if idx >= 0 && (idx as usize) < deck_ids.len() {
                        v.push(deck_ids[idx as usize].1);
                    }
                }
            }
            v
        };
        let mut groups: Vec<(String, Vec<u32>)> = vec![("Pylons".into(), pylon_ids)];
        for (k, sc) in stage_cables.iter().enumerate().take(n) {
            let mut ids = seg(k);
            ids.extend(sc.iter().map(|e| e.0));
            groups.push((format!("Seg{}", k + 1), ids));
        }
        let _ = total;
        m.edit_loads(|l| {
            for (name, ids) in groups {
                if let Some(g) = l.stage.structure_groups.iter_mut().find(|g| g.name == name) {
                    g.ids = ids;
                }
            }
        })?;
    }
    Ok(m)
}

/// Deck line load carried by the hangers: superimposed + girder weight.
pub fn deck_line_load(p: &SuspensionInput) -> f64 {
    p.deck_load + p.girder_density * G * p.girder[2]
}

/// Main-cable geometry of the suspension wizard: `(H, hanger x, cable y at
/// the hangers, side-span sag)`; y measured from the tower tops (down
/// negative).  Weight per arc length is iterated `arc_weight_iterations`
/// times (0 = per horizontal length, parabolic).
pub fn suspension_form(p: &SuspensionInput) -> Result<(f64, Vec<f64>, Vec<f64>, f64), String> {
    if !(p.main_span > 0.0 && p.sag > 0.0 && p.hanger_spacing > 0.0 && p.side_span >= 0.0) {
        return Err("suspension wizard: spans, sag, hanger spacing must be > 0".into());
    }
    let nh = (p.main_span / p.hanger_spacing).round().max(2.0) as usize;
    let s = p.main_span / nh as f64;
    let xs: Vec<f64> = (0..=nh).map(|k| k as f64 * s).collect();
    let hx: Vec<f64> = xs[1..nh].to_vec();
    let wc = p.cable_density * G * p.cable_area;
    let p_h = deck_line_load(p) * s;
    let loads: Vec<(f64, f64)> = hx.iter().map(|&x| (x, p_h)).collect();
    let (mut h, mut ys) =
        funicular_shape(p.main_span, 0.0, wc, &loads, p.main_span / 2.0, p.sag, &xs)
            .map_err(|e| e.to_string())?;
    for _ in 0..p.arc_weight_iterations {
        // Cable weight per arc length lumped at the hanger points.
        let mut ld = loads.clone();
        for (k, l) in ld.iter_mut().enumerate() {
            let i = k + 1;
            let arc =
                |a: usize, b: usize| ((xs[b] - xs[a]).powi(2) + (ys[b] - ys[a]).powi(2)).sqrt();
            l.1 += wc * 0.5 * (arc(i - 1, i) + arc(i, i + 1));
        }
        let (h2, y2) = funicular_shape(p.main_span, 0.0, 0.0, &ld, p.main_span / 2.0, p.sag, &xs)
            .map_err(|e| e.to_string())?;
        h = h2;
        ys = y2;
    }
    let side_sag = if p.side_span > 0.0 {
        wc * p.side_span * p.side_span / (8.0 * h)
    } else {
        0.0
    };
    Ok((h, xs, ys, side_sag))
}

/// Build a 3-span suspension bridge (single cable plane): deck at y = 0,
/// towers at x = 0 and L, main cable through the funicular form, side
/// cables to anchors at deck level, vertical hangers.  The DL case (self
/// weight + deck load) is analysed geometrically nonlinear; the cable
/// unstressed lengths come from the form finding (catenary segments at the
/// form-finding H, hangers at their loads), so the dead-load state should
/// reproduce the target geometry.
///
/// # Errors
///
/// Invalid input or a form finding failure.
pub fn suspension_wizard(p: &SuspensionInput) -> Result<EditModel, EditError> {
    let (h, xs, ys, side_sag) = suspension_form(p).map_err(op)?;
    let mut m = EditModel::new();
    let top = p.sag + p.clearance;
    let nh = xs.len() - 1;
    // Deck.
    let x0 = -p.side_span;
    let mut deck_x: Vec<f64> = Vec::new();
    if p.side_span > 0.0 {
        let ns = (p.side_span / p.hanger_spacing).round().max(1.0) as usize;
        deck_x.extend((0..ns).map(|k| x0 + p.side_span * k as f64 / ns as f64));
    }
    deck_x.extend(xs.iter().copied());
    if p.side_span > 0.0 {
        let ns = (p.side_span / p.hanger_spacing).round().max(1.0) as usize;
        deck_x.extend((1..=ns).map(|k| p.main_span + p.side_span * k as f64 / ns as f64));
    }
    let deck: Vec<NodeId> = deck_x
        .iter()
        .map(|&x| m.add_node(x, 0.0, 0.0))
        .collect::<Result<_, _>>()?;
    let mut deck_el = Vec::new();
    for w in deck.windows(2) {
        let e = m.add_member(w[0], w[1])?;
        set_section(&mut m, e, &p.girder, p.girder_density)?;
        deck_el.push(e);
    }
    let di0 = deck_x.iter().position(|x| x.abs() < 1e-9).unwrap();
    let di1 = deck_x
        .iter()
        .position(|x| (x - p.main_span).abs() < 1e-9)
        .unwrap();
    // Unsuspended side spans: simply supported girders (vertical-bending
    // hinge at the towers), so their hogging does not unload the hangers.
    if p.side_span > 0.0 {
        m.set_member_releases(deck_el[di0 - 1], [false, false, false, false, true, false])?;
        m.set_member_releases(deck_el[di1], [false, true, false, false, false, false])?;
    }
    // Towers.
    let mut tops = Vec::new();
    for (k, &tx) in [0.0, p.main_span].iter().enumerate() {
        let b = m.add_node(tx, 0.0, -p.tower_below)?;
        m.set_support(b, SupportSpec::fixed())?;
        let mid = m.add_node(tx, 0.0, top * 0.5)?;
        let t = m.add_node(tx, 0.0, top)?;
        for (a, c) in [(b, mid), (mid, t)] {
            let e = m.add_member(a, c)?;
            set_section(&mut m, e, &p.tower, 2600.0)?;
        }
        tops.push(t);
        let di = if k == 0 { di0 } else { di1 };
        m.set_support(
            deck[di],
            SupportSpec::custom([
                if k == 0 { Some(0.0) } else { None },
                Some(0.0),
                Some(0.0),
                Some(0.0),
                None,
                None,
            ]),
        )?;
    }
    for end in [deck[0], *deck.last().unwrap()] {
        m.set_support(
            end,
            SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, None]),
        )?;
    }
    // Main cable nodes at the hanger stations.
    let mut cab_nodes = vec![tops[0]];
    for i in 1..nh {
        cab_nodes.push(m.add_node(xs[i], 0.0, top + ys[i])?);
    }
    cab_nodes.push(tops[1]);
    let ea = p.cable_e * p.cable_area;
    let wc = p.cable_density * G * p.cable_area;
    let mut cables: Vec<(MemberId, u8, f64)> = Vec::new();
    let mk_cable =
        |m: &mut EditModel, a: NodeId, b: NodeId, area: f64| -> Result<MemberId, EditError> {
            let e = m.add_member(a, b)?;
            let i = round_bar_inertia(area);
            m.set_member_section(e, p.cable_e, p.cable_e / 2.6, area, i, i, 2.0 * i)?;
            m.set_member_density(e, p.cable_density)?;
            Ok(e)
        };
    for w in cab_nodes.windows(2) {
        let e = mk_cable(&mut m, w[0], w[1], p.cable_area)?;
        cables.push((e, 1, h));
    }
    // Side cables: tower top → anchor at the deck end (one catenary each).
    if p.side_span > 0.0 {
        for (t, ax) in [(tops[0], x0), (tops[1], p.main_span + p.side_span)] {
            let an = m.add_node(ax, 0.0, 0.0)?;
            m.set_support(an, SupportSpec::fixed())?;
            let e = mk_cable(&mut m, an, t, p.cable_area)?;
            cables.push((e, 1, h));
        }
    }
    // Hangers carry the deck load of their spacing.
    let s = p.main_span / nh as f64;
    for i in 1..nh {
        let e = mk_cable(&mut m, deck[di0 + i], cab_nodes[i], p.hanger_area)?;
        cables.push((e, 0, deck_line_load(p) * s));
    }
    let dl = m.load_cases()[0].id;
    m.rename_load_case(dl, "DL")?;
    m.set_case_self_weight(dl, true)?;
    for &e in &deck_el {
        m.set_member_uniform_load(e, MemberUniformLoad3D::new(0.0, 0.0, -p.deck_load))?;
    }
    let pinput = p.clone();
    let _ = (ea, wc, side_sag);
    m.edit_loads(|l| {
        for (e, kind, v) in &cables {
            l.cable.elements.push(CableDef {
                member: e.0,
                kind: *kind,
                value: *v,
                ernst: true,
            });
        }
        l.cable.control.cases = vec![dl.0];
        l.cable.suspension = Some(pinput);
    })?;
    Ok(m)
}

/// Second moment of a solid round bar of area `a` (I = A²/(4π)).  Cable
/// members are moment-released, so this only gives the viewport a
/// round-bar-sized section instead of a flat plate.
fn round_bar_inertia(a: f64) -> f64 {
    a * a / (4.0 * std::f64::consts::PI)
}

#[cfg(test)]
#[path = "cable_tests.rs"]
mod tests;
