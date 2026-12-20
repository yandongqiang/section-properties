//! PP2a: envelope governing-source derivation (GUI-free).
//!
//! The 3-D combination fold (`AnalysisResult::combine_kind` /
//! `combine_interval`) keeps only the extreme value per component and
//! discards which term produced it.  Every term result is still in
//! memory, so the governing source of one component is recomputed on
//! demand here — no solver change, no stored index arrays.
//!
//! Semantics (locked in the PP2 scope check, 2026-12-20):
//!
//! * Only the three envelope kinds (`EnvelopeMax` / `EnvelopeMin` /
//!   `EnvelopeAbsMax`) have a governing source; `Add` / `Abs` / `Srss`
//!   return `None`.
//! * The envelope value is the **factored** term value (`factor · raw`);
//!   jumping to the source shows the raw result, so the factor is
//!   reported alongside and must be labelled in the UI.
//! * A sub-combination term governs as the sub-combination itself (the
//!   jump lands on it, not recursively on one of its cases).  When the
//!   sub-combination has a min side, the bound that governed decides
//!   whether the jump shows its max or its min side.
//! * Interval terms (response spectrum ±, moving-load [min, max],
//!   construction-stage case) follow `Interval::fold`: an envelope
//!   combination with interval terms stores both sides — the displayed
//!   max side is the largest upper bound, the min side the smallest
//!   lower bound, for `EnvelopeMax` and `EnvelopeMin` alike;
//!   `EnvelopeAbsMax` keeps the signed bound of largest magnitude.
//! * Ties keep the first term (same rule as `ComboKind::fold`).
//!
//! Deferred (partial, labelled in the UI): moving-load station source
//! inside a moving case, plate / solid envelope sources (those results
//! are cleared by the fold), and in-member ξ governing (only member
//! end-force components are addressable).

use structural_analysis::FrameAnalysisResult3D;

use crate::app_state::{ActiveResult, AnalysisResult};
use crate::edit_model::{EditModel, LoadCaseId};
use crate::loads::ComboKind;
use crate::moving::DynSource;

/// One addressable result component (indices are positions in the
/// model / result arrays, not entity ids).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResultComponent {
    /// Node displacement, `dof` 0..6 (DX..RZ).
    Displacement { node: usize, dof: usize },
    /// Node reaction, `dof` 0..6 (FX..MZ).
    Reaction { node: usize, dof: usize },
    /// Member end force, `index` 0..12 (0..6 at I, 6..12 at J).
    MemberEndForce { member: usize, index: usize },
}

impl ResultComponent {
    /// The component's value in `r` (`None` when out of range).
    pub fn value(self, r: &FrameAnalysisResult3D) -> Option<f64> {
        match self {
            ResultComponent::Displacement { node, dof } => {
                r.displacements.get(6 * node + dof).copied()
            }
            ResultComponent::Reaction { node, dof } => r.reactions.get(6 * node + dof).copied(),
            ResultComponent::MemberEndForce { member, index } => {
                r.member_end_forces.get(member)?.get(index).copied()
            }
        }
    }
}

/// Which stored side of an interval combination is displayed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnvelopeSide {
    /// `ComboResult::result` (the max side).
    Max,
    /// `ComboResult::min` (the min side).
    Min,
}

/// Typed identity of the term that governed one envelope component.
#[derive(Debug, Clone, PartialEq)]
pub enum GoverningSource {
    /// A plain load-case term.
    Case { case: LoadCaseId, name: String },
    /// A sub-combination term; `side` is the bound that governed
    /// (`Max` for a plain sub-combination without a min side).
    Combination {
        combination: LoadCaseId,
        name: String,
        side: EnvelopeSide,
    },
    /// An interval term (RS / moving / CS).  `side` is the bound that
    /// governed: for RS, `Max` = the `+|R|` bound; for moving, the
    /// max / min envelope result; CS is a plain value (`Max`).
    Dynamic {
        source: DynSource,
        id: u32,
        name: String,
        side: EnvelopeSide,
    },
}

impl GoverningSource {
    /// Display name of the source (solve-time name).
    pub fn name(&self) -> &str {
        match self {
            GoverningSource::Case { name, .. }
            | GoverningSource::Combination { name, .. }
            | GoverningSource::Dynamic { name, .. } => name,
        }
    }

    /// Short kind tag (`ST` / `CB` / `CB min` / `RS` / `MV max` / …),
    /// matching the result-table Type column.
    pub fn kind_tag(&self) -> &'static str {
        match self {
            GoverningSource::Case { .. } => "ST",
            GoverningSource::Combination { side, .. } => match side {
                EnvelopeSide::Max => "CB",
                EnvelopeSide::Min => "CB min",
            },
            GoverningSource::Dynamic { source, side, .. } => match (source, side) {
                (DynSource::Rs, _) => "RS",
                (DynSource::Moving, EnvelopeSide::Max) => "MV max",
                (DynSource::Moving, EnvelopeSide::Min) => "MV min",
                (DynSource::Cs, _) => "CS",
            },
        }
    }

    /// Where a click-to-jump lands: `(result kind, id)` for
    /// `Project::set_active_case` / `set_active_combination` /
    /// `set_active_dynamic`.
    pub fn jump_target(&self) -> (ActiveResult, u32) {
        match self {
            GoverningSource::Case { case, .. } => (ActiveResult::Case, case.0),
            GoverningSource::Combination {
                combination, side, ..
            } => (
                match side {
                    EnvelopeSide::Max => ActiveResult::Combination,
                    EnvelopeSide::Min => ActiveResult::CombinationMin,
                },
                combination.0,
            ),
            GoverningSource::Dynamic {
                source, id, side, ..
            } => (
                match (source, side) {
                    (DynSource::Rs, _) => ActiveResult::Spectrum,
                    (DynSource::Moving, EnvelopeSide::Max) => ActiveResult::MovingMax,
                    (DynSource::Moving, EnvelopeSide::Min) => ActiveResult::MovingMin,
                    (DynSource::Cs, _) => ActiveResult::CsCase,
                },
                *id,
            ),
        }
    }
}

/// The governing term of one envelope component.
#[derive(Debug, Clone, PartialEq)]
pub struct Governing {
    pub source: GoverningSource,
    /// Combination factor of the governing term.
    pub factor: f64,
    /// Value in the source result (what the jump shows).  For an RS
    /// term this is the stored absolute value; the governed bound may
    /// be its negation (see `factored_value`).
    pub raw_value: f64,
    /// `factor · raw_value` bound that entered the fold — equal to the
    /// envelope component value (up to the RS sign convention above).
    pub factored_value: f64,
}

/// One candidate term with its factored interval bounds.
struct Candidate {
    source: GoverningSource,
    factor: f64,
    /// `(raw value, factored bound)` of the lower / upper bound.
    lo: (f64, f64),
    hi: (f64, f64),
    /// Source with the side flipped to the lower bound (interval
    /// terms); equal to `source` for plain values.
    lo_source: GoverningSource,
}

impl Candidate {
    fn value(source: GoverningSource, factor: f64, raw: f64) -> Self {
        let b = (raw, factor * raw);
        Self {
            lo_source: source.clone(),
            source,
            factor,
            lo: b,
            hi: b,
        }
    }
}

/// Governing source of `component` in envelope combination
/// `combination`, for the displayed `side`.  `None` when the
/// combination is not an envelope kind, was not solved, has no terms,
/// or the component is out of range.
///
/// For a plain (non-interval) envelope the stored result is the fold
/// itself, so `side` is ignored and the kind decides (max / min /
/// abs-max).  For an interval envelope both sides are stored and
/// `side` picks the bound being displayed.
pub fn governing_source(
    model: &EditModel,
    an: &AnalysisResult,
    combination: LoadCaseId,
    component: ResultComponent,
    side: EnvelopeSide,
) -> Option<Governing> {
    let combo = model.combination(combination)?;
    let ext = model.loads().combo(combination.0);
    let kind = ext.map(|e| e.kind).unwrap_or_default();
    if !kind.is_envelope() {
        return None;
    }
    // The combination must have been solved (stale definitions whose
    // terms reference unsolved results yield no candidates anyway).
    an.combinations
        .iter()
        .find(|c| c.combination == combination)?;

    let mut cands: Vec<Candidate> = Vec::new();
    let mut interval = false;
    for t in &combo.terms {
        let c = an.cases.iter().find(|c| c.case == t.case)?;
        let raw = component.value(&c.result)?;
        cands.push(Candidate::value(
            GoverningSource::Case {
                case: t.case,
                name: c.name.clone(),
            },
            t.factor,
            raw,
        ));
    }
    for &(id, f) in ext.map(|e| e.sub.as_slice()).unwrap_or(&[]) {
        let c = an.combinations.iter().find(|c| c.combination.0 == id)?;
        let hi_raw = component.value(&c.result)?;
        match &c.min {
            Some(mn) => {
                interval = true;
                let lo_raw = component.value(mn)?;
                // f·[min, max], swapped for negative factors — exactly
                // `Interval::range`.
                let (lo, hi, lo_side, hi_side) = if f >= 0.0 {
                    (
                        (lo_raw, f * lo_raw),
                        (hi_raw, f * hi_raw),
                        EnvelopeSide::Min,
                        EnvelopeSide::Max,
                    )
                } else {
                    (
                        (hi_raw, f * hi_raw),
                        (lo_raw, f * lo_raw),
                        EnvelopeSide::Max,
                        EnvelopeSide::Min,
                    )
                };
                let mk = |side| GoverningSource::Combination {
                    combination: LoadCaseId(id),
                    name: c.name.clone(),
                    side,
                };
                cands.push(Candidate {
                    source: mk(hi_side),
                    lo_source: mk(lo_side),
                    factor: f,
                    lo,
                    hi,
                });
            }
            None => cands.push(Candidate::value(
                GoverningSource::Combination {
                    combination: LoadCaseId(id),
                    name: c.name.clone(),
                    side: EnvelopeSide::Max,
                },
                f,
                hi_raw,
            )),
        }
    }
    for t in ext.map(|e| e.dyn_terms.as_slice()).unwrap_or(&[]) {
        interval = true;
        let f = t.factor;
        let cand = match t.source {
            DynSource::Rs => {
                let s = an.dynamics.spectrum.iter().find(|s| s.id == t.id)?;
                let raw = component.value(&s.result)?;
                let mag = (f * raw).abs();
                let mk = |side| GoverningSource::Dynamic {
                    source: DynSource::Rs,
                    id: t.id,
                    name: s.name.clone(),
                    side,
                };
                Candidate {
                    source: mk(EnvelopeSide::Max),
                    lo_source: mk(EnvelopeSide::Min),
                    factor: f,
                    lo: (raw, -mag),
                    hi: (raw, mag),
                }
            }
            DynSource::Moving => {
                let c = an.moving.as_ref()?.case(t.id)?;
                let max_raw = component.value(&c.max)?;
                let min_raw = component.value(&c.min)?;
                let (lo, hi, lo_side, hi_side) = if f >= 0.0 {
                    (
                        (min_raw, f * min_raw),
                        (max_raw, f * max_raw),
                        EnvelopeSide::Min,
                        EnvelopeSide::Max,
                    )
                } else {
                    (
                        (max_raw, f * max_raw),
                        (min_raw, f * min_raw),
                        EnvelopeSide::Max,
                        EnvelopeSide::Min,
                    )
                };
                let mk = |side| GoverningSource::Dynamic {
                    source: DynSource::Moving,
                    id: t.id,
                    name: c.name.clone(),
                    side,
                };
                Candidate {
                    source: mk(hi_side),
                    lo_source: mk(lo_side),
                    factor: f,
                    lo,
                    hi,
                }
            }
            DynSource::Cs => {
                let (name, r) = an.stages.as_ref()?.cs_cases.get(t.id as usize)?;
                let raw = component.value(r)?;
                Candidate::value(
                    GoverningSource::Dynamic {
                        source: DynSource::Cs,
                        id: t.id,
                        name: name.clone(),
                        side: EnvelopeSide::Max,
                    },
                    f,
                    raw,
                )
            }
        };
        cands.push(cand);
    }
    if cands.is_empty() {
        return None;
    }

    // Pick the governing bound, mirroring the fold that produced the
    // stored result.  Strict comparisons keep the first term on ties.
    let pick = |better: &dyn Fn(f64, f64) -> bool,
                bound: &dyn Fn(&Candidate) -> (f64, f64),
                lo_side: bool|
     -> Governing {
        let mut best = &cands[0];
        for c in &cands[1..] {
            if better(bound(c).1, bound(best).1) {
                best = c;
            }
        }
        let (raw, factored) = bound(best);
        Governing {
            source: if lo_side {
                best.lo_source.clone()
            } else {
                best.source.clone()
            },
            factor: best.factor,
            raw_value: raw,
            factored_value: factored,
        }
    };
    let gt = |a: f64, b: f64| a > b;
    let lt = |a: f64, b: f64| a < b;
    Some(if interval {
        match (kind, side) {
            (ComboKind::EnvelopeAbsMax, _) => {
                // Signed bound of largest magnitude over both bounds
                // of every term (`Interval::fold` abs-max).
                let mut best: Option<Governing> = None;
                for c in &cands {
                    for (lo_side, (raw, factored)) in [(true, c.lo), (false, c.hi)] {
                        let better = best
                            .as_ref()
                            .is_none_or(|b| factored.abs() > b.factored_value.abs());
                        if better {
                            best = Some(Governing {
                                source: if lo_side {
                                    c.lo_source.clone()
                                } else {
                                    c.source.clone()
                                },
                                factor: c.factor,
                                raw_value: raw,
                                factored_value: factored,
                            });
                        }
                    }
                }
                best?
            }
            (_, EnvelopeSide::Max) => pick(&gt, &|c| c.hi, false),
            (_, EnvelopeSide::Min) => pick(&lt, &|c| c.lo, true),
        }
    } else {
        match kind {
            ComboKind::EnvelopeMax => pick(&gt, &|c| c.hi, false),
            ComboKind::EnvelopeMin => pick(&lt, &|c| c.lo, true),
            ComboKind::EnvelopeAbsMax => pick(&|a, b| a.abs() > b.abs(), &|c| c.hi, false),
            _ => return None,
        }
    })
}

/// Cross-combination envelope of one component: `(min, max)` over all
/// combinations (both stored sides), or over the load cases when
/// there are no combinations — the pool of the CSV envelope tables,
/// with typed sources.  `factor` is 1 (the combination result itself
/// governs); a jump lands on that combination / case.
pub fn cross_combination_envelope(
    an: &AnalysisResult,
    component: ResultComponent,
) -> Option<(Governing, Governing)> {
    let mut pool: Vec<(GoverningSource, f64)> = Vec::new();
    if an.combinations.is_empty() {
        for c in &an.cases {
            pool.push((
                GoverningSource::Case {
                    case: c.case,
                    name: c.name.clone(),
                },
                component.value(&c.result)?,
            ));
        }
    } else {
        for c in &an.combinations {
            pool.push((
                GoverningSource::Combination {
                    combination: c.combination,
                    name: c.name.clone(),
                    side: EnvelopeSide::Max,
                },
                component.value(&c.result)?,
            ));
            if let Some(mn) = &c.min {
                pool.push((
                    GoverningSource::Combination {
                        combination: c.combination,
                        name: c.name.clone(),
                        side: EnvelopeSide::Min,
                    },
                    component.value(mn)?,
                ));
            }
        }
    }
    let (mut lo, mut hi) = (pool.first()?.clone(), pool.first()?.clone());
    for p in &pool[1..] {
        if p.1 < lo.1 {
            lo = p.clone();
        }
        if p.1 > hi.1 {
            hi = p.clone();
        }
    }
    let mk = |(source, v): (GoverningSource, f64)| Governing {
        source,
        factor: 1.0,
        raw_value: v,
        factored_value: v,
    };
    Some((mk(lo), mk(hi)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_state::{CaseResult, ComboResult};
    use crate::edit_model::{ComboTerm, EditModel, LoadCaseId};
    use crate::loads::{ComboExt, ComboKind};
    use crate::moving::DynTerm;

    fn result(disp0: f64, force: f64) -> FrameAnalysisResult3D {
        let mut r = FrameAnalysisResult3D::default();
        r.displacements = vec![disp0, 0.0, 0.0, 0.0, 0.0, 0.0];
        r.reactions = vec![0.0; 6];
        r.member_end_forces = vec![[force; 12]];
        r
    }

    /// Model with cases DL(0)/LL(1)/WL(2) and combinations built by
    /// the caller through `add_combo`.
    fn model_with_cases() -> EditModel {
        let mut m = EditModel::new();
        // Default case DL (0) exists; add LL and WL.
        m.add_load_case("LL").unwrap();
        m.add_load_case("WL").unwrap();
        m
    }

    fn add_combo(
        m: &mut EditModel,
        name: &str,
        terms: &[(u32, f64)],
        kind: ComboKind,
        sub: Vec<(u32, f64)>,
        dyn_terms: Vec<DynTerm>,
    ) -> LoadCaseId {
        let id = m.add_load_combination(name).unwrap();
        m.set_combination_terms(
            id,
            terms
                .iter()
                .map(|&(case, factor)| ComboTerm {
                    case: LoadCaseId(case),
                    factor,
                })
                .collect(),
        )
        .unwrap();
        m.edit_loads(|l| {
            l.combos.push(ComboExt {
                combo: id.0,
                kind,
                sub,
                dyn_terms,
            })
        })
        .unwrap();
        id
    }

    fn analysis(cases: Vec<(u32, &str, f64)>, combos: Vec<ComboResult>) -> AnalysisResult {
        AnalysisResult::new(
            cases
                .into_iter()
                .map(|(id, name, v)| CaseResult {
                    case: LoadCaseId(id),
                    name: name.into(),
                    result: result(v, v * 10.0),
                })
                .collect(),
            combos,
            0,
            Default::default(),
        )
    }

    fn combo_result(id: u32, name: &str, v: f64, min: Option<f64>) -> ComboResult {
        ComboResult {
            combination: LoadCaseId(id),
            name: name.into(),
            result: result(v, v * 10.0),
            min: min.map(|m| result(m, m * 10.0)),
        }
    }

    const DISP: ResultComponent = ResultComponent::Displacement { node: 0, dof: 0 };

    #[test]
    fn envelope_max_min_absmax_governing_and_factor() {
        // DL=2, LL=-5, WL=3; terms 1.35·DL=2.7, 1.4·LL=-7, 0.9·WL=2.7.
        let mut m = model_with_cases();
        let terms = [(0, 1.35), (1, 1.4), (2, 0.9)];
        let cases = vec![(0, "DL", 2.0), (1, "LL", -5.0), (2, "WL", 3.0)];
        for (kind, want_name, want_factored, want_raw) in [
            (ComboKind::EnvelopeMax, "DL", 2.7, 2.0), // tie DL/WL: first wins
            (ComboKind::EnvelopeMin, "LL", -7.0, -5.0),
            (ComboKind::EnvelopeAbsMax, "LL", -7.0, -5.0),
        ] {
            let id = add_combo(&mut m, "ENV", &terms, kind, vec![], vec![]);
            let an = analysis(
                cases.clone(),
                vec![combo_result(id.0, "ENV", want_factored, None)],
            );
            let g = governing_source(&m, &an, id, DISP, EnvelopeSide::Max).unwrap();
            assert_eq!(g.source.name(), want_name, "{kind:?}");
            assert!((g.factored_value - want_factored).abs() < 1e-12);
            assert!((g.raw_value - want_raw).abs() < 1e-12);
            // The factored value equals the stored envelope component
            // and the fold of the factored terms.
            let folded = kind.fold(&[2.7, -7.0, 2.7]);
            assert!((g.factored_value - folded).abs() < 1e-12);
            assert_eq!(g.source.jump_target().0, ActiveResult::Case);
        }
        // Non-envelope kinds have no governing source.
        for kind in [ComboKind::Add, ComboKind::Abs, ComboKind::Srss] {
            let id = add_combo(&mut m, "X", &terms, kind, vec![], vec![]);
            let an = analysis(cases.clone(), vec![combo_result(id.0, "X", 0.0, None)]);
            assert!(governing_source(&m, &an, id, DISP, EnvelopeSide::Max).is_none());
        }
    }

    #[test]
    fn member_force_component_and_out_of_range() {
        let mut m = model_with_cases();
        let id = add_combo(
            &mut m,
            "ENV",
            &[(0, 1.0), (1, 1.0)],
            ComboKind::EnvelopeMax,
            vec![],
            vec![],
        );
        let an = analysis(
            vec![(0, "DL", 2.0), (1, "LL", 5.0)],
            vec![combo_result(id.0, "ENV", 5.0, None)],
        );
        let g = governing_source(
            &m,
            &an,
            id,
            ResultComponent::MemberEndForce {
                member: 0,
                index: 11,
            },
            EnvelopeSide::Max,
        )
        .unwrap();
        assert_eq!(g.source.name(), "LL");
        assert!((g.factored_value - 50.0).abs() < 1e-12);
        assert!(
            governing_source(
                &m,
                &an,
                id,
                ResultComponent::Displacement { node: 9, dof: 0 },
                EnvelopeSide::Max
            )
            .is_none()
        );
    }

    #[test]
    fn sub_combination_governs_as_itself() {
        // SUB = 1.35DL+1.4LL (Add, value 10); ENV = max(1.0·SUB, 2.0·WL=6).
        let mut m = model_with_cases();
        let sub = add_combo(
            &mut m,
            "SUB",
            &[(0, 1.35), (1, 1.4)],
            ComboKind::Add,
            vec![],
            vec![],
        );
        let env = add_combo(
            &mut m,
            "ENV",
            &[(2, 2.0)],
            ComboKind::EnvelopeMax,
            vec![(sub.0, 1.0)],
            vec![],
        );
        let an = analysis(
            vec![(0, "DL", 2.0), (1, "LL", 5.0), (2, "WL", 3.0)],
            vec![
                combo_result(sub.0, "SUB", 10.0, None),
                combo_result(env.0, "ENV", 10.0, None),
            ],
        );
        let g = governing_source(&m, &an, env, DISP, EnvelopeSide::Max).unwrap();
        assert_eq!(g.source.name(), "SUB");
        assert_eq!(
            g.source.jump_target(),
            (ActiveResult::Combination, sub.0),
            "sub-combination jumps to itself, not to a case"
        );
    }

    #[test]
    fn interval_terms_both_sides_and_rs_sign() {
        // ENV (EnvelopeMax) with interval terms: 1.0·DL=2,
        // RS term 1.3·|4|=±5.2, MV term 1.0·[-8, 3].
        // Stored max side = 5.2 (RS + bound), min side = -8 (MV min).
        let mut m = model_with_cases();
        let n1 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(10.0, 0.0, 0.0).unwrap();
        let member = m.add_member(n1, n2).unwrap();
        // Define the RS / moving cases so `prune_dyn_terms` keeps
        // the combination terms.
        m.edit_loads(|l| {
            use crate::dynamics::{
                DirCombination, ModalRule, RsCase, SpectrumFunction, SpectrumSource,
            };
            l.analysis.spectra.push(SpectrumFunction {
                id: 1,
                name: "F".into(),
                points: vec![[0.0, 1.0], [1.0, 1.0]],
                damping: 0.05,
                source: SpectrumSource::User,
            });
            l.analysis.rs_cases.push(RsCase {
                id: 7,
                name: "RS1".into(),
                function: 1,
                dirs: [1.0, 0.0, 0.0],
                scale: 1.0,
                method: ModalRule::Cqc,
                dir_combination: DirCombination::Srss,
            });
            l.moving.lanes.push(crate::moving::TrafficLane {
                id: 1,
                name: "L1".into(),
                members: vec![member.0],
                eccentricity: 0.0,
                width: 3.5,
                direction: crate::moving::LaneDirection::Both,
                subdivisions: 4,
            });
            l.moving.vehicles.push(crate::moving::Vehicle {
                id: 0,
                name: "V".into(),
                kind: crate::moving::VehicleKind::JtgTruck,
            });
            l.moving.cases.push(crate::moving::MovingLoadCase {
                id: 3,
                name: "MV1".into(),
                vehicle: 0,
                lanes: vec![1],
                min_lanes: 1,
                max_lanes: 1,
                scale: 1.0,
                span: 0.0,
                lane_factors: true,
            });
        })
        .unwrap();
        let env = add_combo(
            &mut m,
            "ENV",
            &[(0, 1.0)],
            ComboKind::EnvelopeMax,
            vec![],
            vec![
                DynTerm {
                    source: DynSource::Rs,
                    id: 7,
                    factor: 1.3,
                },
                DynTerm {
                    source: DynSource::Moving,
                    id: 3,
                    factor: 1.0,
                },
            ],
        );
        let mut an = analysis(
            vec![(0, "DL", 2.0), (1, "LL", 0.0), (2, "WL", 0.0)],
            vec![combo_result(env.0, "ENV", 5.2, Some(-8.0))],
        );
        an.dynamics.spectrum.push(crate::dynamics::SpectrumResult {
            id: 7,
            name: "RS1".into(),
            result: result(4.0, 40.0),
            sa: vec![],
        });
        let mut mv = crate::moving::MovingResults::default();
        mv.cases.push(crate::moving::MovingCaseResult {
            id: 3,
            name: "MV1".into(),
            max: result(3.0, 30.0),
            min: result(-8.0, -80.0),
            mu: 0.0,
            frequency: None,
            l0: 0.0,
            lane_load: None,
            longitudinal: 1.0,
            lane_idx: vec![],
            model: structural_analysis::moving::MovingLoadModel::Lane {
                q: 0.0,
                p: 0.0,
                p_shear: 0.0,
            },
            min_lanes: 1,
            max_lanes: 1,
            factors: vec![],
            multiplier: 1.0,
        });
        an.moving = Some(mv);

        let hi = governing_source(&m, &an, env, DISP, EnvelopeSide::Max).unwrap();
        assert_eq!(hi.source.name(), "RS1");
        assert!((hi.factored_value - 5.2).abs() < 1e-12);
        assert!((hi.raw_value - 4.0).abs() < 1e-12, "RS raw is |R|");
        assert_eq!(hi.source.jump_target(), (ActiveResult::Spectrum, 7));

        let lo = governing_source(&m, &an, env, DISP, EnvelopeSide::Min).unwrap();
        assert_eq!(lo.source.name(), "MV1");
        assert_eq!(lo.source.kind_tag(), "MV min");
        assert!((lo.factored_value + 8.0).abs() < 1e-12);
        assert_eq!(lo.source.jump_target(), (ActiveResult::MovingMin, 3));

        // Negative factor on the moving term swaps the bounds:
        // -1·[-8,3] = [-3, 8]; max side governed by MV min result.
        let env2 = add_combo(
            &mut m,
            "ENV2",
            &[],
            ComboKind::EnvelopeMin,
            vec![],
            vec![DynTerm {
                source: DynSource::Moving,
                id: 3,
                factor: -1.0,
            }],
        );
        an.combinations
            .push(combo_result(env2.0, "ENV2", 8.0, Some(-3.0)));
        let hi2 = governing_source(&m, &an, env2, DISP, EnvelopeSide::Max).unwrap();
        assert_eq!(hi2.source.kind_tag(), "MV min");
        assert!((hi2.factored_value - 8.0).abs() < 1e-12);
        assert!((hi2.raw_value + 8.0).abs() < 1e-12);
        let lo2 = governing_source(&m, &an, env2, DISP, EnvelopeSide::Min).unwrap();
        assert_eq!(lo2.source.kind_tag(), "MV max");
        assert!((lo2.factored_value + 3.0).abs() < 1e-12);
    }

    #[test]
    fn cross_combination_envelope_typed() {
        let an = analysis(
            vec![(0, "DL", 100.0)],
            vec![
                combo_result(0, "CB1", 5.0, Some(-9.0)),
                combo_result(1, "CB2", 7.0, None),
            ],
        );
        let (lo, hi) = cross_combination_envelope(&an, DISP).unwrap();
        assert_eq!(lo.source.name(), "CB1");
        assert_eq!(lo.source.kind_tag(), "CB min");
        assert_eq!(lo.factored_value, -9.0);
        assert_eq!(hi.source.name(), "CB2");
        assert_eq!(hi.factored_value, 7.0);
        // No combinations: pool falls back to the cases.
        let an2 = analysis(vec![(0, "DL", -2.0), (1, "LL", 3.0)], vec![]);
        let (lo, hi) = cross_combination_envelope(&an2, DISP).unwrap();
        assert_eq!((lo.source.name(), hi.source.name()), ("DL", "LL"));
    }
}
