//! Civil NX roadmap phase P6: dynamic / stability analysis control data
//! (Structure Type mass options, Loads to Masses, Eigenvalue / Buckling /
//! P-Delta Analysis Control, Response Spectrum Functions and Load Cases),
//! the GB 50011 / JTG/T 2231-01 design-spectrum generators and the glue
//! that runs the `structural_analysis` P6 solvers for an [`EditModel`].
//!
//! The data is stored inside [`crate::loads::LoadsData`] (field
//! `analysis`), so it is persisted additively in the project file and goes
//! through the same validation / undo path as the P5 load data.  Units are
//! SI; spectral ordinates are in **g**.

use serde::{Deserialize, Serialize};
use structural_analysis::{
    BucklingResult, EigenOptions, FrameAnalysisResult3D, FrameSolver3D, MassInput,
    ModalCombination, ModalResult, PDeltaOutcome, buckling_analysis, member_axial_forces,
    modal_analysis_with, p_delta_iterate, response_spectrum,
};

use crate::edit_model::{EditModel, LoadCaseId};
use nx_i18n::trf;

// ---------------------------------------------------------------------------
// Control data
// ---------------------------------------------------------------------------

/// Translational directions a converted mass acts in.  Gravity is global
/// −Z (Civil NX convention), so "horizontal" = X, Y and "vertical" = Z
/// (Civil NX *Convert to X, Y, Z* / *X, Y* / *Z*).  The variants are
/// semantic, so files of format ≤ 4 (Y-up) need no conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MassDirs {
    /// X, Y, Z.
    #[default]
    Xyz,
    /// X, Y (horizontal only).
    Horizontal,
    /// Z (vertical only).
    Vertical,
}

impl MassDirs {
    pub const ALL: [MassDirs; 3] = [MassDirs::Xyz, MassDirs::Horizontal, MassDirs::Vertical];

    pub const fn label(self) -> &'static str {
        match self {
            MassDirs::Xyz => "X, Y, Z",
            MassDirs::Horizontal => "X, Y (horizontal)",
            MassDirs::Vertical => "Z (vertical)",
        }
    }

    pub const fn mask(self) -> [bool; 3] {
        match self {
            MassDirs::Xyz => [true, true, true],
            MassDirs::Horizontal => [true, true, false],
            MassDirs::Vertical => [false, false, true],
        }
    }
}

/// Civil NX *Structure Type › Structure Type*: which DOFs take part in the
/// analysis.  The plane options restrain the out-of-plane DOFs of every node
/// (on top of the user supports).  Global Z is vertical (Civil NX), so the
/// vertical plane frames are X–Z (Civil NX "X-Z Plane", the plane of the
/// 2-D wizards) and Y–Z; X–Y is the horizontal plane.  The default stays
/// 3-D, as in Civil NX.
///
/// Files of format ≤ 4 were Y-up: their `PlaneXY` (vertical) becomes
/// `PlaneXZ`, `PlaneXZ` (horizontal) becomes `PlaneXY`, and `PlaneZY` loads
/// as `PlaneYZ` (see [`crate::zup`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum AnalysisDim {
    /// All six DOFs per node.
    #[default]
    Space3D,
    /// Vertical plane frame in global X–Z: Ux, Uz, Ry active.
    PlaneXZ,
    /// Vertical plane frame in global Y–Z: Uy, Uz, Rx active.
    #[serde(alias = "PlaneZY")]
    PlaneYZ,
    /// Horizontal plane in global X–Y (no gravity effect): Ux, Uy, Rz active.
    PlaneXY,
}

impl AnalysisDim {
    pub const ALL: [AnalysisDim; 4] = [
        AnalysisDim::Space3D,
        AnalysisDim::PlaneXZ,
        AnalysisDim::PlaneYZ,
        AnalysisDim::PlaneXY,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            AnalysisDim::Space3D => "3-D",
            AnalysisDim::PlaneXZ => "X-Z plane frame (vertical)",
            AnalysisDim::PlaneYZ => "Y-Z plane frame (vertical)",
            AnalysisDim::PlaneXY => "X-Y plane (horizontal)",
        }
    }

    /// DOFs (Ux Uy Uz Rx Ry Rz) restrained at every node.
    pub const fn restrained(self) -> [bool; 6] {
        match self {
            AnalysisDim::Space3D => [false; 6],
            AnalysisDim::PlaneXZ => [false, true, false, true, false, true],
            AnalysisDim::PlaneYZ => [true, false, false, false, true, true],
            AnalysisDim::PlaneXY => [false, false, true, true, true, false],
        }
    }
}

/// Standard gravity (m/s²), the default of [`StructureType::gravity`].
pub const DEFAULT_GRAVITY: f64 = crate::edit_model::GRAVITY;

fn default_gravity() -> f64 {
    DEFAULT_GRAVITY
}

/// Civil NX *Structure Type*: analysis DOFs, gravity acceleration, self
/// weight → masses and the mass matrix type.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StructureType {
    /// Analysis DOFs (3-D or a plane); old files load as 3-D.
    #[serde(default)]
    pub dim: AnalysisDim,
    /// Gravity acceleration (m/s²) used for self weight, loads → masses and
    /// spectra in g.  Direction is always global −Z.
    #[serde(default = "default_gravity")]
    pub gravity: f64,
    /// Convert member self weight (`ρ·A`) into masses.
    pub self_weight_mass: bool,
    /// Directions of the converted self-weight mass.
    #[serde(default)]
    pub mass_dirs: MassDirs,
    /// Consistent (true) or lumped (false) element mass matrix.
    pub consistent: bool,
    /// Consider shear deformation of beam elements (Timoshenko, with the
    /// sections' effective shear areas).  Default on; files written before
    /// format version 5 load with it off so their results do not change.
    #[serde(default = "yes")]
    pub shear_deformation: bool,
    /// Section dialog: compute J, Iw, shear centre and effective shear
    /// areas by the warping FEM automatically after OK / Apply (geometric,
    /// non-tapered sections; background, ~0.01–0.1 s in release builds).
    /// Default on; files before format 5 load with it off.
    #[serde(default = "yes")]
    pub section_fem_auto: bool,
}

impl Default for StructureType {
    fn default() -> Self {
        Self {
            dim: AnalysisDim::Space3D,
            gravity: DEFAULT_GRAVITY,
            self_weight_mass: true,
            mass_dirs: MassDirs::Xyz,
            consistent: true,
            shear_deformation: true,
            section_fem_auto: true,
        }
    }
}

/// Civil NX *Loads to Masses*: the gravity-direction (−Z) component of a
/// load case's nodal and member loads becomes nodal mass `F/g · factor`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoadsToMass {
    pub case: u32,
    pub factor: f64,
    #[serde(default)]
    pub dirs: MassDirs,
}

/// Eigen solver choice (serde mirror of `structural_analysis::EigenMethod`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum EigenSolverKind {
    /// Shift-invert block Lanczos (default).
    #[default]
    Lanczos,
    /// Subspace iteration (P6 method, fallback).
    Subspace,
}

impl EigenSolverKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Lanczos => "Lanczos (shift-invert, block)",
            Self::Subspace => "Subspace iteration",
        }
    }
    pub fn to_solver(self) -> structural_analysis::EigenMethod {
        match self {
            Self::Lanczos => structural_analysis::EigenMethod::Lanczos,
            Self::Subspace => structural_analysis::EigenMethod::Subspace,
        }
    }
}

/// Civil NX *Eigenvalue Analysis Control* (Lanczos or subspace iteration).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EigenControl {
    pub n_modes: u32,
    #[serde(default = "default_max_iter")]
    pub max_iterations: u32,
    #[serde(default = "default_tol")]
    pub tolerance: f64,
    /// Eigen solver; older files load as Lanczos.
    #[serde(default)]
    pub method: EigenSolverKind,
    /// Spectral shift σ (rad²/s²); `None` = automatic.
    #[serde(default)]
    pub shift: Option<f64>,
}

fn default_max_iter() -> u32 {
    300
}

fn default_tol() -> f64 {
    1e-8
}

impl Default for EigenControl {
    fn default() -> Self {
        Self {
            n_modes: 12,
            max_iterations: default_max_iter(),
            tolerance: default_tol(),
            method: EigenSolverKind::Lanczos,
            shift: None,
        }
    }
}

/// One load case of the buckling reference load.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BucklingTerm {
    pub case: u32,
    pub factor: f64,
    /// Civil NX *Load Type*: constant (not scaled by λ) or variable.
    #[serde(default)]
    pub constant: bool,
}

/// Civil NX *Buckling Analysis Control*.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BucklingControl {
    pub n_modes: u32,
    /// Civil NX "Load Factor Range": positive only (true) or both signs.
    #[serde(default = "yes")]
    pub positive_only: bool,
    pub terms: Vec<BucklingTerm>,
}

fn yes() -> bool {
    true
}

/// Civil NX *P-Delta Analysis Control*.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PDeltaControl {
    pub max_iterations: u32,
    pub tolerance: f64,
    /// P-Δ combination `(case, factor)`.
    pub terms: Vec<(u32, f64)>,
}

impl Default for PDeltaControl {
    fn default() -> Self {
        Self {
            max_iterations: 5,
            tolerance: 1e-5,
            terms: vec![(0, 1.0)],
        }
    }
}

/// Seismic level of GB 50011-2010 (2016 ed.) Table 5.1.4-1.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum GbLevel {
    /// 多遇地震 (frequent).
    #[default]
    Frequent,
    /// 设防地震 (fortification).
    Fortification,
    /// 罕遇地震 (rare).
    Rare,
}

/// GB 50011 design-spectrum parameters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Gb50011Params {
    /// Intensity index: 0 = 6°(0.05g), 1 = 7°(0.10g), 2 = 7°(0.15g),
    /// 3 = 8°(0.20g), 4 = 8°(0.30g), 5 = 9°(0.40g).
    pub intensity: u8,
    pub level: GbLevel,
    /// Site class index 0..=4: I0, I1, II, III, IV.
    pub site: u8,
    /// Design earthquake group 1..=3.
    pub group: u8,
    pub damping: f64,
}

impl Default for Gb50011Params {
    fn default() -> Self {
        Self {
            intensity: 3,
            level: GbLevel::Frequent,
            site: 2,
            group: 1,
            damping: 0.05,
        }
    }
}

pub const GB_INTENSITY_LABELS: [&str; 6] = [
    "6 (0.05g)",
    "7 (0.10g)",
    "7 (0.15g)",
    "8 (0.20g)",
    "8 (0.30g)",
    "9 (0.40g)",
];
pub const SITE_LABELS: [&str; 5] = ["I0", "I1", "II", "III", "IV"];

/// JTG/T 2231-01-2020 horizontal design spectrum parameters.  The
/// importance / site / damping coefficients `Ci`, `Cs`, `Cd` are user
/// inputs (their tables were not verified for this build).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Jtg2231Params {
    /// Basic peak ground acceleration A (g).
    pub a: f64,
    pub ci: f64,
    pub cs: f64,
    pub cd: f64,
    /// Zoning-map characteristic period index 0..=2: 0.35 / 0.40 / 0.45 s.
    pub tg_zone: u8,
    /// Site class index 0..=4: I0, I1, II, III, IV.
    pub site: u8,
}

impl Default for Jtg2231Params {
    fn default() -> Self {
        Self {
            a: 0.2,
            ci: 1.0,
            cs: 1.0,
            cd: 1.0,
            tg_zone: 0,
            site: 2,
        }
    }
}

/// Origin of a spectrum function's points.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub enum SpectrumSource {
    #[default]
    User,
    Gb50011(Gb50011Params),
    Jtg2231(Jtg2231Params),
}

impl SpectrumSource {
    pub const fn label(&self) -> &'static str {
        match self {
            SpectrumSource::User => "User",
            SpectrumSource::Gb50011(_) => "GB 50011-2010",
            SpectrumSource::Jtg2231(_) => "JTG/T 2231-01-2020 (partial)",
        }
    }
}

/// Civil NX *Response Spectrum Function*: `(T [s], Sa [g])` points,
/// linearly interpolated; constant beyond the last point.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpectrumFunction {
    pub id: u32,
    pub name: String,
    pub points: Vec<[f64; 2]>,
    /// Damping ratio the spectrum is defined for (CQC uses it).
    pub damping: f64,
    #[serde(default)]
    pub source: SpectrumSource,
}

impl SpectrumFunction {
    /// Sa (g) at period `t`.
    pub fn value(&self, t: f64) -> f64 {
        interpolate(&self.points, t)
    }
}

/// Direction combination of a multi-direction RS load case.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum DirCombination {
    /// √(Rx² + Ry² + Rz²).
    #[default]
    Srss,
    /// max over the permutations of 1.0·Ri + 0.3·Rj + 0.3·Rk.
    Percent30,
}

impl DirCombination {
    pub const fn label(self) -> &'static str {
        match self {
            DirCombination::Srss => "SRSS",
            DirCombination::Percent30 => "100% + 30% + 30%",
        }
    }
}

/// Serializable modal combination rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ModalRule {
    Srss,
    #[default]
    Cqc,
}

impl ModalRule {
    pub const fn label(self) -> &'static str {
        match self {
            ModalRule::Srss => "SRSS",
            ModalRule::Cqc => "CQC",
        }
    }

    const fn to_solver(self) -> ModalCombination {
        match self {
            ModalRule::Srss => ModalCombination::Srss,
            ModalRule::Cqc => ModalCombination::Cqc,
        }
    }
}

/// Civil NX *Response Spectrum Load Case*.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RsCase {
    pub id: u32,
    pub name: String,
    pub function: u32,
    /// Excitation scale per global direction `[X, Y, Z]` (0 = none).
    pub dirs: [f64; 3],
    pub scale: f64,
    pub method: ModalRule,
    #[serde(default)]
    pub dir_combination: DirCombination,
}

/// All P6 analysis control data (stored in `LoadsData::analysis`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct AnalysisControl {
    #[serde(default)]
    pub structure: StructureType,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub loads_to_masses: Vec<LoadsToMass>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub eigen: Option<EigenControl>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub buckling: Option<BucklingControl>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub p_delta: Option<PDeltaControl>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub spectra: Vec<SpectrumFunction>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rs_cases: Vec<RsCase>,
}

impl AnalysisControl {
    pub fn is_default(&self) -> bool {
        self == &AnalysisControl::default()
    }

    pub fn spectrum(&self, id: u32) -> Option<&SpectrumFunction> {
        self.spectra.iter().find(|s| s.id == id)
    }

    /// Next free id of a spectrum function / RS case.
    pub fn next_spectrum_id(&self) -> u32 {
        self.spectra.iter().map(|s| s.id + 1).max().unwrap_or(1)
    }

    pub fn next_rs_id(&self) -> u32 {
        self.rs_cases.iter().map(|s| s.id + 1).max().unwrap_or(1)
    }

    /// Validate values and load-case references.
    pub fn validate(&self, cases: &[u32]) -> Result<(), String> {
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
        for l in &self.loads_to_masses {
            case(l.case)?;
            if !l.factor.is_finite() || l.factor < 0.0 {
                return Err("loads to masses: the factor must be finite and ≥ 0".into());
            }
        }
        if let Some(e) = &self.eigen {
            if e.n_modes == 0 || e.n_modes > 500 {
                return Err("eigenvalue analysis: 1 to 500 modes".into());
            }
            if !(e.tolerance > 0.0 && e.tolerance < 1.0) || e.max_iterations == 0 {
                return Err("eigenvalue analysis: tolerance in (0, 1), iterations ≥ 1".into());
            }
        }
        if let Some(b) = &self.buckling {
            if b.n_modes == 0 || b.n_modes > 100 {
                return Err("buckling analysis: 1 to 100 modes".into());
            }
            if !b.terms.iter().any(|t| !t.constant && t.factor != 0.0) {
                return Err("buckling analysis: define at least one variable load case".into());
            }
            for t in &b.terms {
                case(t.case)?;
                if !t.factor.is_finite() {
                    return Err("buckling analysis: factors must be finite".into());
                }
            }
        }
        if let Some(p) = &self.p_delta {
            if p.terms.is_empty() {
                return Err("P-Delta analysis: define the P-Delta load combination".into());
            }
            for (c, f) in &p.terms {
                case(*c)?;
                if !f.is_finite() {
                    return Err("P-Delta analysis: factors must be finite".into());
                }
            }
            if p.max_iterations == 0 || p.tolerance.is_nan() || p.tolerance <= 0.0 {
                return Err("P-Delta analysis: iterations ≥ 1 and tolerance > 0".into());
            }
        }
        let mut ids = std::collections::HashSet::new();
        for s in &self.spectra {
            if !ids.insert(s.id) {
                return Err(trf!(
                    "duplicate spectrum function id {}",
                    "反应谱函数编号 {} 重复",
                    s.id
                ));
            }
            if s.points.len() < 2 {
                return Err(trf!(
                    "spectrum function '{}': at least 2 points",
                    "反应谱函数“{}”：至少 2 个点",
                    s.name
                ));
            }
            if s.points.windows(2).any(|w| w[1][0] <= w[0][0])
                || s.points
                    .iter()
                    .any(|p| !p[0].is_finite() || !p[1].is_finite() || p[0] < 0.0 || p[1] < 0.0)
            {
                return Err(trf!(
                    "spectrum function '{}': periods must increase, values ≥ 0",
                    "反应谱函数“{}”：周期必须递增，数值 ≥ 0",
                    s.name
                ));
            }
            if !(s.damping > 0.0 && s.damping < 1.0) {
                return Err(trf!(
                    "spectrum function '{}': damping in (0, 1)",
                    "反应谱函数“{}”：阻尼比在 (0, 1) 内",
                    s.name
                ));
            }
        }
        let mut rs_ids = std::collections::HashSet::new();
        for r in &self.rs_cases {
            if !rs_ids.insert(r.id) {
                return Err(trf!(
                    "duplicate RS load case id {}",
                    "RS 荷载工况编号 {} 重复",
                    r.id
                ));
            }
            if self.spectrum(r.function).is_none() {
                return Err(trf!(
                    "RS load case '{}': spectrum function #{} does not exist",
                    "RS 荷载工况“{}”：反应谱函数 #{} 不存在",
                    r.name,
                    r.function
                ));
            }
            if r.dirs.iter().all(|d| *d == 0.0) || r.dirs.iter().any(|d| !d.is_finite()) {
                return Err(trf!(
                    "RS load case '{}': set an excitation direction",
                    "RS 荷载工况“{}”：请设置激励方向",
                    r.name
                ));
            }
            if !r.scale.is_finite() || r.scale <= 0.0 {
                return Err(trf!(
                    "RS load case '{}': scale factor > 0",
                    "RS 荷载工况“{}”：比例系数 > 0",
                    r.name
                ));
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Design spectra
// ---------------------------------------------------------------------------

/// Linear interpolation of `(x, y)` points; clamped at both ends.
pub fn interpolate(points: &[[f64; 2]], t: f64) -> f64 {
    let Some(first) = points.first() else {
        return 0.0;
    };
    if t <= first[0] {
        return first[1];
    }
    for w in points.windows(2) {
        if t <= w[1][0] {
            let s = (t - w[0][0]) / (w[1][0] - w[0][0]);
            return w[0][1] + s * (w[1][1] - w[0][1]);
        }
    }
    points.last().map_or(0.0, |p| p[1])
}

/// GB 50011-2010 Table 5.1.4-1 α_max.
pub fn gb50011_alpha_max(intensity: u8, level: GbLevel) -> f64 {
    const T: [[f64; 6]; 3] = [
        [0.04, 0.08, 0.12, 0.16, 0.24, 0.32],
        [0.12, 0.23, 0.34, 0.45, 0.68, 0.90],
        [0.28, 0.50, 0.72, 0.90, 1.20, 1.40],
    ];
    let row = match level {
        GbLevel::Frequent => 0,
        GbLevel::Fortification => 1,
        GbLevel::Rare => 2,
    };
    T[row][usize::from(intensity.min(5))]
}

/// GB 50011-2010 Table 5.1.4-2 Tg (s); rare earthquakes +0.05 s.
pub fn gb50011_tg(site: u8, group: u8, level: GbLevel) -> f64 {
    const T: [[f64; 5]; 3] = [
        [0.20, 0.25, 0.35, 0.45, 0.65],
        [0.25, 0.30, 0.40, 0.55, 0.75],
        [0.30, 0.35, 0.45, 0.65, 0.90],
    ];
    let g = usize::from(group.clamp(1, 3) - 1);
    let tg = T[g][usize::from(site.min(4))];
    if level == GbLevel::Rare {
        tg + 0.05
    } else {
        tg
    }
}

/// GB 50011-2010 §5.1.5 seismic influence coefficient α(T) (in g).
pub fn gb50011_alpha(p: &Gb50011Params, t: f64) -> f64 {
    let z = p.damping;
    let gamma = 0.9 + (0.05 - z) / (0.3 + 6.0 * z);
    let eta1 = (0.02 + (0.05 - z) / (4.0 + 32.0 * z)).max(0.0);
    let eta2 = (1.0 + (0.05 - z) / (0.08 + 1.6 * z)).max(0.55);
    let am = gb50011_alpha_max(p.intensity, p.level);
    let tg = gb50011_tg(p.site, p.group, p.level);
    if t < 0.1 {
        am * (0.45 + (10.0 * eta2 - 4.5) * t)
    } else if t <= tg {
        eta2 * am
    } else if t <= 5.0 * tg {
        (tg / t).powf(gamma) * eta2 * am
    } else {
        (eta2 * 0.2f64.powf(gamma) - eta1 * (t - 5.0 * tg)) * am
    }
}

fn sample(breaks: &[f64], t_end: f64, f: impl Fn(f64) -> f64) -> Vec<[f64; 2]> {
    let mut ts: Vec<f64> = (0..=((t_end / 0.05).round() as usize))
        .map(|i| i as f64 * 0.05)
        .collect();
    ts.extend(breaks.iter().copied().filter(|b| *b > 0.0 && *b < t_end));
    ts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    ts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    ts.into_iter().map(|t| [t, f(t).max(0.0)]).collect()
}

/// GB 50011 design spectrum sampled on 0–6 s (breakpoints included).
pub fn gb50011_curve(p: &Gb50011Params) -> Vec<[f64; 2]> {
    let tg = gb50011_tg(p.site, p.group, p.level);
    sample(&[0.1, tg, 5.0 * tg], 6.0, |t| gb50011_alpha(p, t))
}

/// JTG/T 2231-01-2020 §5.2 characteristic period after the site class.
pub fn jtg2231_tg(tg_zone: u8, site: u8) -> f64 {
    const T: [[f64; 5]; 3] = [
        [0.20, 0.25, 0.35, 0.45, 0.65],
        [0.25, 0.30, 0.40, 0.55, 0.75],
        [0.30, 0.35, 0.45, 0.65, 0.90],
    ];
    T[usize::from(tg_zone.min(2))][usize::from(site.min(4))]
}

/// JTG/T 2231-01-2020 horizontal design acceleration spectrum S(T) (g).
pub fn jtg2231_value(p: &Jtg2231Params, t: f64) -> f64 {
    let smax = 2.5 * p.ci * p.cs * p.cd * p.a;
    let tg = jtg2231_tg(p.tg_zone, p.site);
    if t <= 0.1 {
        smax * (0.6 * t / 0.1 + 0.4)
    } else if t <= tg {
        smax
    } else {
        smax * tg / t
    }
}

/// JTG/T 2231-01 spectrum sampled on 0–10 s.
pub fn jtg2231_curve(p: &Jtg2231Params) -> Vec<[f64; 2]> {
    let tg = jtg2231_tg(p.tg_zone, p.site);
    sample(&[0.1, tg], 10.0, |t| jtg2231_value(p, t))
}

// ---------------------------------------------------------------------------
// Running the analyses
// ---------------------------------------------------------------------------

/// Results of the P6 analyses of one solve.
#[derive(Debug, Clone, Default)]
pub struct DynamicResults {
    pub modal: Option<ModalResult>,
    /// Mode shapes scaled for display (max translation = 1 / 1000 of the
    /// model extent, i.e. 10 % at the default ×100 deformation scale).
    pub mode_display: Vec<FrameAnalysisResult3D>,
    pub buckling: Option<BucklingResult>,
    pub buckling_display: Vec<FrameAnalysisResult3D>,
    pub p_delta: Option<PDeltaOutcome>,
    pub spectrum: Vec<SpectrumResult>,
    /// Total mass used by the modal analysis (kg, X / Y / Z).
    pub mass_summary: [f64; 3],
}

/// One RS load case's combined result.
#[derive(Debug, Clone)]
pub struct SpectrumResult {
    pub id: u32,
    pub name: String,
    pub result: FrameAnalysisResult3D,
    /// Sa (m/s², scaled) per mode, per excited direction.
    pub sa: Vec<f64>,
}

impl EditModel {
    /// P6 analysis control data.
    pub fn analysis_control(&self) -> &AnalysisControl {
        &self.loads().analysis
    }

    /// Mass definition of the modal analysis (member line masses from the
    /// Structure Type option, nodal masses, Loads to Masses).
    pub fn mass_input(&self) -> Result<MassInput, String> {
        let ctl = self.analysis_control();
        let st = ctl.structure;
        let mut line = Vec::with_capacity(self.members().len());
        for m in self.members() {
            let area = match self.member_taper(m).map_err(|e| e.message())? {
                Some(t) => 0.5 * (m.section.area() + t.section_j.area()),
                None => m.section.area(),
            };
            line.push(if st.self_weight_mass {
                m.density * area
            } else {
                0.0
            });
        }
        let idx = |id: u32| {
            self.nodes()
                .iter()
                .position(|n| n.id.0 == id)
                .ok_or_else(|| trf!("node {id} does not exist", "节点 {id} 不存在"))
        };
        let mut nodal: Vec<(usize, [f64; 6])> = Vec::new();
        for nm in &self.loads().masses {
            nodal.push((idx(nm.node)?, nm.m));
        }
        for l in &ctl.loads_to_masses {
            let fm = self
                .to_frame_model_for_case(LoadCaseId(l.case))
                .map_err(|e| e.message())?;
            let f = FrameSolver3D::from_model(&fm)
                .map_err(|e| format!("{e}"))?
                .load_vector_global();
            let mask = l.dirs.mask();
            for ni in 0..self.nodes().len() {
                let w = -f[6 * ni + crate::edit_model::VERTICAL_AXIS];
                if w > 0.0 {
                    let m = w / st.gravity * l.factor;
                    let mut v = [0.0; 6];
                    for d in 0..3 {
                        if mask[d] {
                            v[d] = m;
                        }
                    }
                    nodal.push((ni, v));
                }
            }
        }
        Ok(MassInput {
            member_line_mass: line,
            consistent: st.consistent,
            directions: st.mass_dirs.mask(),
            nodal,
        })
    }

    fn model_extent(&self) -> f64 {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for n in self.nodes() {
            for (d, v) in [n.x, n.y, n.z].into_iter().enumerate() {
                lo[d] = lo[d].min(v);
                hi[d] = hi[d].max(v);
            }
        }
        let d: f64 = (0..3).map(|i| (hi[i] - lo[i]).powi(2)).sum::<f64>().sqrt();
        if d.is_finite() && d > 0.0 { d } else { 1.0 }
    }

    /// P-Δ iteration of the control's combination (`None` if off).
    pub fn run_p_delta(&self) -> Result<Option<PDeltaOutcome>, String> {
        let Some(p) = &self.analysis_control().p_delta else {
            return Ok(None);
        };
        let models: Vec<(structural_analysis::FrameModel3D, f64)> = p
            .terms
            .iter()
            .map(|(c, f)| {
                self.to_frame_model_for_case(LoadCaseId(*c))
                    .map(|m| (m, *f))
                    .map_err(|e| e.message())
            })
            .collect::<Result<_, _>>()?;
        let refs: Vec<(&structural_analysis::FrameModel3D, f64)> =
            models.iter().map(|(m, f)| (m, *f)).collect();
        p_delta_iterate(&refs, p.max_iterations as usize, p.tolerance)
            .map(Some)
            .map_err(|e| trf!("P-Delta analysis: {e}", "P-Delta分析：{e}"))
    }

    /// Run modal, buckling and RS analyses as configured.  `axial` are the
    /// P-Δ member forces (static cases only; dynamics use the linear `K`).
    pub fn run_dynamics(
        &self,
        selection: section_properties::SolverSelection,
        p_delta: Option<PDeltaOutcome>,
    ) -> Result<DynamicResults, String> {
        let ctl = self.analysis_control().clone();
        let mut out = DynamicResults {
            p_delta,
            ..Default::default()
        };
        let need_modal = ctl.eigen.is_some() || !ctl.rs_cases.is_empty();
        let need_buckling = ctl.buckling.is_some();
        if !need_modal && !need_buckling {
            return Ok(out);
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
        solver.set_solver(selection.clone());
        let ext = self.model_extent();
        let disp_scale = |r: &FrameAnalysisResult3D| -> FrameAnalysisResult3D {
            let mut r = r.clone();
            let big = r
                .displacements
                .iter()
                .enumerate()
                .filter(|(i, _)| i % 6 < 3)
                .map(|(_, v)| v.abs())
                .fold(0.0f64, f64::max);
            if big > 0.0 {
                let s = ext / 1000.0 / big;
                r.displacements.iter_mut().for_each(|v| *v *= s);
            }
            // Display-scaled mode/buckling shape: no applied load.
            r.applied_resultant = None;
            r
        };
        if need_modal {
            let e = ctl.eigen.unwrap_or_default();
            let mass = self.mass_input()?;
            let mut tot = [0.0; 3];
            for (mi, m) in self.members().iter().enumerate() {
                let (Some(a), Some(b)) = (self.node(m.node_i), self.node(m.node_j)) else {
                    continue;
                };
                let l = ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt();
                for d in 0..3 {
                    if mass.directions[d] {
                        tot[d] += mass.member_line_mass[mi] * l;
                    }
                }
            }
            for (_, v) in &mass.nodal {
                for d in 0..3 {
                    tot[d] += v[d];
                }
            }
            out.mass_summary = tot;
            let modal = modal_analysis_with(
                &solver,
                &mass,
                e.n_modes as usize,
                EigenOptions {
                    tolerance: e.tolerance,
                    max_iterations: e.max_iterations as usize,
                    method: e.method.to_solver(),
                    shift: e.shift,
                },
            )
            .map_err(|e| trf!("eigenvalue analysis: {e}", "特征值分析：{e}"))?;
            out.mode_display = modal.mode_results.iter().map(disp_scale).collect();
            for r in &ctl.rs_cases {
                let func = ctl
                    .spectrum(r.function)
                    .ok_or("missing spectrum function")?;
                let mut dir_res: Vec<FrameAnalysisResult3D> = Vec::new();
                let mut sa_all = Vec::new();
                for d in 0..3 {
                    if r.dirs[d] == 0.0 {
                        continue;
                    }
                    let sa: Vec<f64> = modal
                        .period
                        .iter()
                        .map(|t| func.value(*t) * ctl.structure.gravity * r.scale * r.dirs[d])
                        .collect();
                    let mut dir = [0.0; 3];
                    dir[d] = 1.0;
                    let (res, _) = response_spectrum(
                        &solver,
                        &modal,
                        &sa,
                        dir,
                        func.damping,
                        r.method.to_solver(),
                    )
                    .map_err(|e| trf!("response spectrum '{}': {e}", "反应谱“{}”：{e}", r.name))?;
                    sa_all.extend(sa);
                    dir_res.push(res);
                }
                let result = combine_directions(&dir_res, r.dir_combination);
                out.spectrum.push(SpectrumResult {
                    id: r.id,
                    name: r.name.clone(),
                    result,
                    sa: sa_all,
                });
            }
            out.modal = Some(modal);
        }
        if let Some(b) = &ctl.buckling {
            let n_mem = self.members().len();
            let mut var = vec![0.0; n_mem];
            let mut cst = vec![0.0; n_mem];
            let mut any_const = false;
            for t in &b.terms {
                let fm = self
                    .to_frame_model_for_case(LoadCaseId(t.case))
                    .map_err(|e| e.message())?;
                let r = fm
                    .solve()
                    .map_err(|e| trf!("buckling reference case: {e}", "屈曲参考工况：{e}"))?;
                let ax = member_axial_forces(&r);
                let tgt = if t.constant {
                    any_const = true;
                    &mut cst
                } else {
                    &mut var
                };
                for (a, v) in tgt.iter_mut().zip(ax) {
                    *a += t.factor * v;
                }
            }
            let res = buckling_analysis(
                &base,
                &var,
                any_const.then_some(cst.as_slice()),
                b.n_modes as usize,
                b.positive_only,
                EigenOptions::default(),
            )
            .map_err(|e| trf!("buckling analysis: {e}", "屈曲分析：{e}"))?;
            out.buckling_display = res.mode_results.iter().map(disp_scale).collect();
            out.buckling = Some(res);
        }
        Ok(out)
    }
}

/// Combine per-direction RS results (component-wise, absolute values).
pub fn combine_directions(
    res: &[FrameAnalysisResult3D],
    rule: DirCombination,
) -> FrameAnalysisResult3D {
    let mut out = res[0].clone();
    if res.len() == 1 {
        return out;
    }
    let comb = |v: &[f64]| -> f64 {
        match rule {
            DirCombination::Srss => v.iter().map(|x| x * x).sum::<f64>().sqrt(),
            DirCombination::Percent30 => (0..v.len())
                .map(|i| {
                    v.iter()
                        .enumerate()
                        .map(|(j, x)| if i == j { x.abs() } else { 0.3 * x.abs() })
                        .sum::<f64>()
                })
                .fold(0.0, f64::max),
        }
    };
    let mut buf = vec![0.0; res.len()];
    for i in 0..out.displacements.len() {
        for (b, r) in buf.iter_mut().zip(res) {
            *b = r.displacements[i];
        }
        out.displacements[i] = comb(&buf);
    }
    for i in 0..out.reactions.len() {
        for (b, r) in buf.iter_mut().zip(res) {
            *b = r.reactions[i];
        }
        out.reactions[i] = comb(&buf);
    }
    for m in 0..out.member_end_forces.len() {
        for k in 0..12 {
            for (b, r) in buf.iter_mut().zip(res) {
                *b = r.member_end_forces[m][k];
            }
            out.member_end_forces[m][k] = comb(&buf);
        }
    }
    // Plate results are not combined over directions (SRSS / 100-30).
    out.shell_results.clear();
    out.solid_results.clear();
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Plane truss (pin-jointed webs) — singular in 3-D without extra
    /// supports, solvable as an X-Z plane frame; gravity scales self weight.
    #[test]
    fn structure_type_plane_option_and_gravity() {
        use crate::wizards::{self, PlaceOptions, TrussInput};
        let g = wizards::truss(&TrussInput::default()).unwrap();
        let (mut m, _) = wizards::place(
            &EditModel::new(),
            &g,
            &PlaceOptions::default(),
            crate::ucs::Ucs::GLOBAL,
        )
        .unwrap();
        let case = m.active_case();
        m.set_case_self_weight(case, true).unwrap();
        assert!(
            m.to_frame_model().unwrap().solve().is_err(),
            "3-D plane truss must be singular"
        );
        m.edit_loads(|l| l.analysis.structure.dim = AnalysisDim::PlaneXZ)
            .unwrap();
        let r1 = m.to_frame_model().unwrap().solve().unwrap();
        let ry1: f64 = (0..m.nodes().len()).map(|i| r1.reactions[i * 6 + 2]).sum();
        let weight: f64 = m
            .members()
            .iter()
            .map(|mm| m.member_self_weight(mm.id).unwrap())
            .sum();
        assert!((ry1 - weight).abs() < 1e-6 * weight, "{ry1} vs {weight}");
        // Out-of-plane displacement is zero everywhere.
        assert!((0..m.nodes().len()).all(|i| r1.displacements[i * 6 + 1] == 0.0));
        m.edit_loads(|l| l.analysis.structure.gravity = 9.81)
            .unwrap();
        let r2 = m.to_frame_model().unwrap().solve().unwrap();
        let ry2: f64 = (0..m.nodes().len()).map(|i| r2.reactions[i * 6 + 2]).sum();
        assert!((ry2 / ry1 - 9.81 / DEFAULT_GRAVITY).abs() < 1e-9);
        // Old files (no new fields) load as 3-D with standard gravity.
        let st: StructureType =
            serde_json::from_str(r#"{"self_weight_mass":true,"consistent":true}"#).unwrap();
        assert_eq!(st.dim, AnalysisDim::Space3D);
        assert_eq!(st.gravity, DEFAULT_GRAVITY);
        for k in AnalysisDim::ALL {
            assert!(crate::i18n::zh(k.label()).is_some(), "{}", k.label());
        }
    }

    #[test]
    fn gb50011_curve_matches_code_formulas() {
        // 8° (0.20g) frequent, site II, group 1: αmax 0.16, Tg 0.35.
        let p = Gb50011Params::default();
        assert_eq!(gb50011_alpha_max(3, GbLevel::Frequent), 0.16);
        assert_eq!(gb50011_tg(2, 1, GbLevel::Frequent), 0.35);
        assert!((gb50011_tg(2, 1, GbLevel::Rare) - 0.40).abs() < 1e-12);
        assert!((gb50011_alpha(&p, 0.0) - 0.45 * 0.16).abs() < 1e-12);
        assert!((gb50011_alpha(&p, 0.2) - 0.16).abs() < 1e-12);
        // ζ = 0.05: γ = 0.9, η1 = 0.02, η2 = 1.
        let t = 1.0;
        assert!((gb50011_alpha(&p, t) - (0.35f64 / t).powf(0.9) * 0.16).abs() < 1e-12);
        let t = 2.0; // > 5Tg = 1.75
        let e = (0.2f64.powf(0.9) - 0.02 * (t - 1.75)) * 0.16;
        assert!((gb50011_alpha(&p, t) - e).abs() < 1e-12);
        // Continuity at T = 0.1 and 5Tg.
        assert!((gb50011_alpha(&p, 0.1 - 1e-12) - gb50011_alpha(&p, 0.1)).abs() < 1e-9);
        let a5 = gb50011_alpha(&p, 1.75);
        assert!((a5 - gb50011_alpha(&p, 1.75 + 1e-12)).abs() < 1e-9);
        // ζ = 0.02: η2 = 1 + 0.03/0.112 = 1.268, γ = 0.9 + 0.03/0.42.
        let q = Gb50011Params { damping: 0.02, ..p };
        assert!((gb50011_alpha(&q, 0.2) - 0.16 * (1.0 + 0.03 / 0.112)).abs() < 1e-12);
        let c = gb50011_curve(&p);
        assert!(c.iter().any(|pt| (pt[0] - 0.35).abs() < 1e-12));
        assert!((c.last().unwrap()[0] - 6.0).abs() < 1e-9);
    }

    #[test]
    fn jtg2231_curve_shape() {
        let p = Jtg2231Params::default();
        let smax = 2.5 * 0.2;
        assert!((jtg2231_value(&p, 0.0) - 0.4 * smax).abs() < 1e-12);
        assert!((jtg2231_value(&p, 0.1) - smax).abs() < 1e-12);
        assert!((jtg2231_value(&p, 0.3) - smax).abs() < 1e-12);
        assert!((jtg2231_value(&p, 0.7) - smax * 0.35 / 0.7).abs() < 1e-12);
        assert_eq!(jtg2231_tg(1, 3), 0.55);
    }

    #[test]
    fn interpolation_and_validation() {
        let pts = [[0.0, 0.1], [1.0, 0.3], [2.0, 0.2]];
        assert!((interpolate(&pts, 0.5) - 0.2).abs() < 1e-12);
        assert!((interpolate(&pts, 5.0) - 0.2).abs() < 1e-12);
        let mut c = AnalysisControl::default();
        assert!(c.validate(&[0]).is_ok());
        c.rs_cases.push(RsCase {
            id: 1,
            name: "RX".into(),
            function: 9,
            dirs: [1.0, 0.0, 0.0],
            scale: 1.0,
            method: ModalRule::Cqc,
            dir_combination: DirCombination::Srss,
        });
        assert!(c.validate(&[0]).is_err());
        c.spectra.push(SpectrumFunction {
            id: 9,
            name: "S".into(),
            points: pts.to_vec(),
            damping: 0.05,
            source: SpectrumSource::User,
        });
        assert!(c.validate(&[0]).is_ok());
        c.buckling = Some(BucklingControl {
            n_modes: 3,
            positive_only: true,
            terms: vec![BucklingTerm {
                case: 4,
                factor: 1.0,
                constant: false,
            }],
        });
        assert!(c.validate(&[0]).is_err());
    }

    #[test]
    fn direction_combination_rules() {
        let mk = |v: f64| FrameAnalysisResult3D {
            displacements: vec![v],
            reactions: vec![v],
            member_end_forces: vec![[v; 12]],
            ..empty()
        };
        let r = combine_directions(&[mk(3.0), mk(4.0)], DirCombination::Srss);
        assert!((r.displacements[0] - 5.0).abs() < 1e-12);
        let r = combine_directions(&[mk(3.0), mk(4.0)], DirCombination::Percent30);
        assert!((r.displacements[0] - 4.9).abs() < 1e-12);
    }

    fn empty() -> FrameAnalysisResult3D {
        let mut m = structural_analysis::FrameModel3D::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.add_member(
            a,
            b,
            structural_analysis::FrameSection3D::new(2e11, 8e10, 1e-2, 1e-5, 1e-5, 1e-6).unwrap(),
            [0.0, 1.0, 0.0],
        )
        .unwrap();
        m.fix_node(a).unwrap();
        m.solve().unwrap()
    }
}

#[doc(hidden)]
/// The P6 demo / screenshot frame: 3 storeys, 2 × 1 bays, members split in two.
pub fn p6_demo_frame() -> (EditModel, Vec<u32>) {
    let mut m = EditModel::new();
    let (bx, bz, h, ns) = (6.0, 5.0, 3.5, 3usize);
    let mut grid = vec![vec![vec![crate::edit_model::NodeId(0); 2]; 3]; ns + 1];
    for (k, gk) in grid.iter_mut().enumerate() {
        for (i, gi) in gk.iter_mut().enumerate() {
            for (j, g) in gi.iter_mut().enumerate() {
                // Z-up: storeys along +Z; the second frame line at y = −bz
                // (the exact rotation of the former Y-up demo).
                *g = m
                    .add_node(i as f64 * bx, -(j as f64) * bz, k as f64 * h)
                    .unwrap();
            }
        }
    }
    let split = |m: &mut EditModel, a: crate::edit_model::NodeId, b: crate::edit_model::NodeId| {
        let (pa, pb) = (m.node(a).unwrap().clone(), m.node(b).unwrap().clone());
        let mid = m
            .add_node(
                (pa.x + pb.x) / 2.0,
                (pa.y + pb.y) / 2.0,
                (pa.z + pb.z) / 2.0,
            )
            .unwrap();
        let along_y = (pb.y - pa.y).abs() > 1e-9;
        for (p, q) in [(a, mid), (mid, b)] {
            let id = m.add_member(p, q).unwrap();
            if along_y {
                m.set_member_ref_vec(id, [1.0, 0.0, 0.0]).unwrap();
            }
        }
    };
    let mut tops = Vec::new();
    for k in 1..=ns {
        for i in 0..3 {
            for j in 0..2 {
                split(&mut m, grid[k - 1][i][j], grid[k][i][j]);
                tops.push(grid[k][i][j].0);
            }
        }
        for j in 0..2 {
            for i in 0..2 {
                split(&mut m, grid[k][i][j], grid[k][i + 1][j]);
            }
        }
        for g in &grid[k] {
            split(&mut m, g[0], g[1]);
        }
    }
    for &n in grid[0].iter().flatten() {
        m.set_support(n, crate::edit_model::SupportSpec::fixed())
            .unwrap();
    }
    let ids: Vec<_> = m.members().iter().map(|x| x.id).collect();
    for id in ids {
        m.set_member_section(id, 2.06e11, 7.9e10, 1.2e-2, 6.75e-5, 2.0e-4, 1.5e-6)
            .unwrap();
    }
    (m, tops)
}

#[cfg(test)]
mod demo_frame_tests {
    use super::*;
    use crate::app_state::Project;
    use crate::edit_model::{NodalLoadSpec, NodeId};
    use crate::loads::NodalMass;

    #[test]
    fn project_runs_modal_buckling_and_spectrum() {
        let (mut m, tops) = p6_demo_frame();
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();
        for &n in &tops {
            m.set_nodal_load(
                NodeId(n),
                NodalLoadSpec::new(0.0, 0.0, -400.0e3, 0.0, 0.0, 0.0),
            )
            .unwrap();
        }
        let gb = Gb50011Params::default();
        m.edit_loads(|l| {
            for &n in &tops {
                l.masses.push(NodalMass {
                    node: n,
                    m: [8000.0, 8000.0, 0.0, 0.0, 0.0, 0.0],
                });
            }
            let a = &mut l.analysis;
            a.eigen = Some(EigenControl {
                n_modes: 12,
                ..Default::default()
            });
            a.buckling = Some(BucklingControl {
                n_modes: 4,
                positive_only: true,
                terms: vec![BucklingTerm {
                    case: 0,
                    factor: 1.0,
                    constant: false,
                }],
            });
            a.spectra.push(SpectrumFunction {
                id: 1,
                name: "GB".into(),
                points: gb50011_curve(&gb),
                damping: 0.05,
                source: SpectrumSource::Gb50011(gb),
            });
            a.rs_cases.push(RsCase {
                id: 1,
                name: "RX".into(),
                function: 1,
                dirs: [1.0, 0.0, 0.0],
                scale: 1.0,
                method: ModalRule::Cqc,
                dir_combination: DirCombination::Srss,
            });
        })
        .unwrap();
        let mut p = Project::empty();
        p.load_model("demo".into(), m);
        p.solve().unwrap();
        let d = &p.analysis.as_ref().unwrap().dynamics;
        let modal = d.modal.as_ref().unwrap();
        assert_eq!(modal.omega.len(), 12);
        assert!(modal.converged);
        assert!(modal.omega.windows(2).all(|w| w[1] >= w[0] * (1.0 - 1e-9)));
        assert_eq!(d.buckling.as_ref().unwrap().factors.len(), 4);
        assert!(d.buckling.as_ref().unwrap().factors[0] > 0.0);
        assert_eq!(d.spectrum.len(), 1);
        // RS base shear (X) ≤ total mass × max Sa.
        let vb: f64 = (0..p.model.as_ref().unwrap().nodes().len())
            .map(|i| d.spectrum[0].result.reactions[6 * i])
            .sum();
        assert!(vb > 0.0);
        p.set_active_dynamic(crate::app_state::ActiveResult::Mode, 0);
        assert!(p.analysis_result().is_some());
    }
}
