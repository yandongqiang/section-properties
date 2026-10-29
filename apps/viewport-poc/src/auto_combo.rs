//! Automatic load-combination generation (GB 50068 / ASCE 7).
//!
//! Given a set of load cases classified by [`LoadCaseKind`], this module
//! generates standard ULS and SLS combinations as named linear combinations
//! ready to insert into an [`EditModel`](crate::edit_model::EditModel).
//!
//! Load-case types are inferred from names via
//! [`model_bridge::load_case_kind`], matching the v5 schema's descriptive
//! metadata.  Cases whose type is [`LoadCaseKind::Other`] are included in
//! every ULS combination with a factor of 1.0 (conservative — the user can
//! edit afterwards).

use structural_model::LoadCaseKind;

use crate::edit_model::{ComboTerm, LoadCaseId};
use crate::model_bridge;

// ── Standards ───────────────────────────────────────────────────────

/// Design-standard combination rules.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CombinationStandard {
    /// GB 50068-2018 + GB 50011-2010 seismic.
    #[default]
    Gb50068,
    /// ASCE 7-22 LRFD.
    Asce7,
}

impl CombinationStandard {
    /// Short label for GUI.
    pub const fn label(self) -> &'static str {
        match self {
            CombinationStandard::Gb50068 => "GB 50068",
            CombinationStandard::Asce7 => "ASCE 7",
        }
    }

    /// All standards in display order.
    pub const ALL: [CombinationStandard; 2] =
        [CombinationStandard::Gb50068, CombinationStandard::Asce7];
}

// ── Generated combination ────────────────────────────────────────────

/// One generated combination: a name and its linear terms.
#[derive(Debug, Clone, PartialEq)]
pub struct GeneratedCombo {
    pub name: String,
    pub terms: Vec<ComboTerm>,
}

// ── Case classification ──────────────────────────────────────────────

/// A load case ID plus its inferred type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TypedCase {
    id: LoadCaseId,
    kind: LoadCaseKind,
}

/// Classify load cases by name into typed cases.
fn classify(cases: &[(LoadCaseId, &str)]) -> Vec<TypedCase> {
    cases
        .iter()
        .map(|&(id, name)| TypedCase {
            id,
            kind: model_bridge::load_case_kind(name),
        })
        .collect()
}

/// Split typed cases by kind.
struct CaseGroups {
    dead: Vec<LoadCaseId>,
    live: Vec<LoadCaseId>,
    wind: Vec<LoadCaseId>,
    seismic: Vec<LoadCaseId>,
    snow: Vec<LoadCaseId>,
    temp: Vec<LoadCaseId>,
    other: Vec<LoadCaseId>,
}

fn group(typed: &[TypedCase]) -> CaseGroups {
    let mut g = CaseGroups {
        dead: Vec::new(),
        live: Vec::new(),
        wind: Vec::new(),
        seismic: Vec::new(),
        snow: Vec::new(),
        temp: Vec::new(),
        other: Vec::new(),
    };
    for &t in typed {
        match t.kind {
            LoadCaseKind::Dead => g.dead.push(t.id),
            LoadCaseKind::Live => g.live.push(t.id),
            LoadCaseKind::Wind => g.wind.push(t.id),
            LoadCaseKind::Seismic => g.seismic.push(t.id),
            LoadCaseKind::Snow => g.snow.push(t.id),
            LoadCaseKind::Temperature => g.temp.push(t.id),
            LoadCaseKind::Other => g.other.push(t.id),
        }
    }
    g
}

// ── Combination builders ─────────────────────────────────────────────

/// Build terms for `factor_d * D + factor_l * L + extra`, including `other`
/// cases with `factor_other`.
fn make_terms(
    groups: &CaseGroups,
    factor_d: f64,
    factor_l: f64,
    extra: &[(LoadCaseId, f64)],
    factor_other: f64,
) -> Vec<ComboTerm> {
    let mut terms = Vec::new();
    for &id in &groups.dead {
        terms.push(ComboTerm {
            case: id,
            factor: factor_d,
        });
    }
    for &id in &groups.live {
        terms.push(ComboTerm {
            case: id,
            factor: factor_l,
        });
    }
    for &(id, f) in extra {
        terms.push(ComboTerm {
            case: id,
            factor: f,
        });
    }
    for &id in &groups.other {
        terms.push(ComboTerm {
            case: id,
            factor: factor_other,
        });
    }
    terms
}

// ── GB 50068-2018 ───────────────────────────────────────────────────

/// gamma_G for dead load (GB 50068 Table 4.0.6).
const GB_GAMMA_G: f64 = 1.3;
/// gamma_Q for live load (GB 50068 Table 4.0.6).
const GB_GAMMA_Q: f64 = 1.5;
/// psi_c for live load (combination value).
const GB_PSI_L: f64 = 0.7;
/// psi_c for wind load.
const GB_PSI_W: f64 = 0.6;
/// psi_c for snow load.
const GB_PSI_S: f64 = 0.7;
/// Seismic live-load reduction factor (GB 50011 5.4.1).
const GB_SEISMIC_LIVE: f64 = 0.5;
/// Seismic load factor (GB 50011 5.4.1, gamma_Eh = 1.3).
const GB_GAMMA_E: f64 = 1.3;

fn generate_gb50068(groups: &CaseGroups) -> Vec<GeneratedCombo> {
    let mut combos = Vec::new();
    let has_live = !groups.live.is_empty();
    let has_wind = !groups.wind.is_empty();
    let has_snow = !groups.snow.is_empty();
    let has_seismic = !groups.seismic.is_empty();

    // ── ULS: non-seismic ──
    combos.push(GeneratedCombo {
        name: "ULS-1: 1.3D".into(),
        terms: make_terms(groups, GB_GAMMA_G, 0.0, &[], 1.0),
    });

    if has_live {
        combos.push(GeneratedCombo {
            name: "ULS-2: 1.3D+1.5L".into(),
            terms: make_terms(groups, GB_GAMMA_G, GB_GAMMA_Q, &[], 1.0),
        });
    }

    if has_live && has_wind {
        let w_factor = GB_GAMMA_Q * GB_PSI_W;
        for &wid in &groups.wind {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("ULS-3: 1.3D+1.5L{}{:.1}W", s, w_factor * sign),
                    terms: make_terms(
                        groups,
                        GB_GAMMA_G,
                        GB_GAMMA_Q,
                        &[(wid, w_factor * sign)],
                        1.0,
                    ),
                });
            }
        }
    }

    if has_wind {
        let l_factor = GB_GAMMA_Q * GB_PSI_L;
        for &wid in &groups.wind {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("ULS-4: 1.3D{}{:.1}W+{:.2}L", s, GB_GAMMA_Q * sign, l_factor),
                    terms: make_terms(
                        groups,
                        GB_GAMMA_G,
                        l_factor,
                        &[(wid, GB_GAMMA_Q * sign)],
                        1.0,
                    ),
                });
            }
        }
    }

    if has_live && has_snow {
        let s_factor = GB_GAMMA_Q * GB_PSI_S;
        for &sid in &groups.snow {
            combos.push(GeneratedCombo {
                name: format!("ULS-5: 1.3D+1.5L+{:.2}S", s_factor),
                terms: make_terms(groups, GB_GAMMA_G, GB_GAMMA_Q, &[(sid, s_factor)], 1.0),
            });
        }
    }

    if has_wind {
        for &wid in &groups.wind {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("ULS-6: 0.9D{}{:.1}W", s, GB_GAMMA_Q * sign),
                    terms: make_terms(groups, 0.9, 0.0, &[(wid, GB_GAMMA_Q * sign)], 1.0),
                });
            }
        }
    }

    // ── ULS: seismic (GB 50011 5.4.1) ──
    if has_seismic {
        let l_factor = if has_live { GB_SEISMIC_LIVE } else { 0.0 };
        for &eid in &groups.seismic {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("ULS-E: 1.0D+0.5L{}{:.1}E", s, GB_GAMMA_E * sign),
                    terms: make_terms(groups, 1.0, l_factor, &[(eid, GB_GAMMA_E * sign)], 1.0),
                });
            }
        }
    }

    // ── SLS: characteristic ──
    if has_live {
        combos.push(GeneratedCombo {
            name: "SLS-1: 1.0D+1.0L".into(),
            terms: make_terms(groups, 1.0, 1.0, &[], 1.0),
        });
    }

    if has_live && has_wind {
        for &wid in &groups.wind {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("SLS-2: 1.0D+1.0L{}{:.1}W", s, GB_PSI_W * sign),
                    terms: make_terms(groups, 1.0, 1.0, &[(wid, GB_PSI_W * sign)], 1.0),
                });
            }
        }
    }

    combos
}

// ── ASCE 7-22 LRFD ──────────────────────────────────────────────────

fn generate_asce7(groups: &CaseGroups) -> Vec<GeneratedCombo> {
    let mut combos = Vec::new();
    let has_live = !groups.live.is_empty();
    let has_wind = !groups.wind.is_empty();
    let has_seismic = !groups.seismic.is_empty();

    combos.push(GeneratedCombo {
        name: "LRFD-1: 1.4D".into(),
        terms: make_terms(groups, 1.4, 0.0, &[], 1.0),
    });

    if has_live {
        combos.push(GeneratedCombo {
            name: "LRFD-2: 1.2D+1.6L".into(),
            terms: make_terms(groups, 1.2, 1.6, &[], 1.0),
        });
    }

    if has_live && has_wind {
        for &wid in &groups.wind {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("LRFD-3: 1.2D+1.6L{}0.8W", s),
                    terms: make_terms(groups, 1.2, 1.6, &[(wid, 0.8 * sign)], 1.0),
                });
            }
        }
    }

    if has_wind {
        let l_factor = if has_live { 0.5 } else { 0.0 };
        for &wid in &groups.wind {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("LRFD-4: 1.2D{}1.0W+0.5L", s),
                    terms: make_terms(groups, 1.2, l_factor, &[(wid, 1.0 * sign)], 1.0),
                });
            }
        }
    }

    if has_wind {
        for &wid in &groups.wind {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("LRFD-5: 0.9D{}1.0W", s),
                    terms: make_terms(groups, 0.9, 0.0, &[(wid, 1.0 * sign)], 1.0),
                });
            }
        }
    }

    if has_seismic {
        let l_factor = if has_live { 1.0 } else { 0.0 };
        for &eid in &groups.seismic {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("LRFD-E: 1.2D{}1.0E+L", s),
                    terms: make_terms(groups, 1.2, l_factor, &[(eid, 1.0 * sign)], 1.0),
                });
            }
        }
        for &eid in &groups.seismic {
            for &sign in &[1.0, -1.0] {
                let s = if sign > 0.0 { "+" } else { "-" };
                combos.push(GeneratedCombo {
                    name: format!("LRFD-E2: 0.9D{}1.0E", s),
                    terms: make_terms(groups, 0.9, 0.0, &[(eid, 1.0 * sign)], 1.0),
                });
            }
        }
    }

    if has_live {
        combos.push(GeneratedCombo {
            name: "SLS: D+L".into(),
            terms: make_terms(groups, 1.0, 1.0, &[], 1.0),
        });
    }

    combos
}

// ── Public API ──────────────────────────────────────────────────────

/// Generate standard load combinations for the given cases and standard.
///
/// `cases` is a slice of `(LoadCaseId, &str)` pairs (id + name).  The
/// function infers each case's type from its name and generates the
/// appropriate ULS/SLS combinations.  Returns an empty vec when there are
/// no cases or only `Other`-typed cases.
pub fn generate_combinations(
    cases: &[(LoadCaseId, &str)],
    standard: CombinationStandard,
) -> Vec<GeneratedCombo> {
    if cases.is_empty() {
        return Vec::new();
    }
    let typed = classify(cases);
    let groups = group(&typed);

    if groups.dead.is_empty()
        && groups.live.is_empty()
        && groups.wind.is_empty()
        && groups.seismic.is_empty()
        && groups.snow.is_empty()
        && groups.temp.is_empty()
    {
        return Vec::new();
    }

    match standard {
        CombinationStandard::Gb50068 => generate_gb50068(&groups),
        CombinationStandard::Asce7 => generate_asce7(&groups),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn case(id: u32, name: &str) -> (LoadCaseId, &str) {
        (LoadCaseId(id), name)
    }

    #[test]
    fn empty_cases_produce_no_combinations() {
        let combos = generate_combinations(&[], CombinationStandard::Gb50068);
        assert!(combos.is_empty());
    }

    #[test]
    fn only_other_cases_produce_no_combinations() {
        let cases = [case(0, "FOO"), case(1, "BAR")];
        let combos = generate_combinations(&cases, CombinationStandard::Gb50068);
        assert!(combos.is_empty());
    }

    #[test]
    fn gb50068_dead_only() {
        let cases = [case(0, "DL")];
        let combos = generate_combinations(&cases, CombinationStandard::Gb50068);
        assert_eq!(combos.len(), 1);
        assert!(combos[0].name.contains("1.3D"));
        assert_eq!(
            combos[0].terms,
            vec![ComboTerm {
                case: LoadCaseId(0),
                factor: 1.3
            }]
        );
    }

    #[test]
    fn gb50068_dead_plus_live() {
        let cases = [case(0, "DL"), case(1, "LL")];
        let combos = generate_combinations(&cases, CombinationStandard::Gb50068);
        assert!(combos.len() >= 3);
        let uls2 = combos
            .iter()
            .find(|c| c.name.contains("1.3D+1.5L"))
            .unwrap();
        assert_eq!(
            uls2.terms,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 1.3
                },
                ComboTerm {
                    case: LoadCaseId(1),
                    factor: 1.5
                },
            ]
        );
    }

    #[test]
    fn gb50068_with_wind_generates_signed_pairs() {
        let cases = [case(0, "DL"), case(1, "LL"), case(2, "WX")];
        let combos = generate_combinations(&cases, CombinationStandard::Gb50068);
        let wind_combos: Vec<_> = combos.iter().filter(|c| c.name.contains('W')).collect();
        assert!(
            wind_combos.len() % 2 == 0,
            "wind combinations come in +/- pairs"
        );
    }

    #[test]
    fn gb50068_seismic_combinations() {
        let cases = [case(0, "DL"), case(1, "LL"), case(2, "EL")];
        let combos = generate_combinations(&cases, CombinationStandard::Gb50068);
        let seismic: Vec<_> = combos.iter().filter(|c| c.name.contains("ULS-E")).collect();
        assert_eq!(seismic.len(), 2, "+/- seismic");
        let s = seismic[0];
        assert!(
            s.terms
                .iter()
                .any(|t| t.case == LoadCaseId(2) && (t.factor - 1.3).abs() < 1e-15)
        );
        assert!(
            s.terms
                .iter()
                .any(|t| t.case == LoadCaseId(1) && (t.factor - 0.5).abs() < 1e-15)
        );
    }

    #[test]
    fn asce7_dead_only() {
        let cases = [case(0, "DL")];
        let combos = generate_combinations(&cases, CombinationStandard::Asce7);
        assert_eq!(combos.len(), 1);
        assert!(combos[0].name.contains("1.4D"));
    }

    #[test]
    fn asce7_dead_plus_live() {
        let cases = [case(0, "DL"), case(1, "LL")];
        let combos = generate_combinations(&cases, CombinationStandard::Asce7);
        let lrfd2 = combos
            .iter()
            .find(|c| c.name.contains("1.2D+1.6L"))
            .unwrap();
        assert_eq!(
            lrfd2.terms,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 1.2
                },
                ComboTerm {
                    case: LoadCaseId(1),
                    factor: 1.6
                },
            ]
        );
    }

    #[test]
    fn standard_labels() {
        assert_eq!(CombinationStandard::Gb50068.label(), "GB 50068");
        assert_eq!(CombinationStandard::Asce7.label(), "ASCE 7");
    }

    #[test]
    fn other_cases_included_with_factor_1() {
        let cases = [case(0, "DL"), case(1, "CUSTOM")];
        let combos = generate_combinations(&cases, CombinationStandard::Gb50068);
        let uls1 = combos.iter().find(|c| c.name.contains("ULS-1")).unwrap();
        assert!(
            uls1.terms
                .iter()
                .any(|t| t.case == LoadCaseId(1) && (t.factor - 1.0).abs() < 1e-15)
        );
    }
}
