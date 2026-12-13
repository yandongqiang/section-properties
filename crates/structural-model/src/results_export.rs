//! Results output (import/export round, 2026-12): analysis and design
//! results as plain tables rendered to **CSV / TSV** for Excel
//! (Civil NX *Print Result / Excel Report* and *Design Result Tables*,
//! without an xlsx dependency).  UTF-8 BOM is optional so Chinese
//! headers open correctly in Excel.
//!
//! All values are SI (N, m, Pa) with the unit in the header; the GUI
//! dialog says so.  Beam stress is the extreme-fibre estimate
//! `σ = N/A ± My·(h/2)/Iy ± Mz·(w/2)/Iz` with `h`/`w` from the linked
//! section (or `√(12I/A)` when unlinked) — labelled partial, it is not
//! a section-point stress recovery.

use structural_analysis::FrameAnalysisResult3D;

use crate::app_state::AnalysisResult;
use crate::concrete_design::ConcreteResults;
use crate::connection_design::ConnResults;
use crate::edit_model::EditModel;
use crate::steel_design::SteelResults;
use crate::steel_intl_design::IntlResults;
use crate::timber_design::TimberResults;

/// A plain result table: title, header row, string cells.
#[derive(Debug, Clone, PartialEq)]
pub struct ResultTable {
    pub title: String,
    pub header: Vec<String>,
    pub rows: Vec<Vec<String>>,
}

/// Delimiter choice for the rendered text.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Delimiter {
    #[default]
    Comma,
    Tab,
}

impl Delimiter {
    pub fn ch(self) -> char {
        match self {
            Delimiter::Comma => ',',
            Delimiter::Tab => '\t',
        }
    }
    pub fn extension(self) -> &'static str {
        match self {
            Delimiter::Comma => "csv",
            Delimiter::Tab => "tsv",
        }
    }
}

fn fmt(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let s = format!("{v:.10e}");
    let (m, e) = s.split_once('e').unwrap();
    let m = m.trim_end_matches('0').trim_end_matches('.');
    // Plain decimal for the everyday range, scientific outside it.
    if (-4..=9).contains(&e.parse::<i32>().unwrap_or(0)) {
        let p = format!("{v:.10}");
        p.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        format!("{m}e{e}")
    }
}

fn cell(s: &str, delim: char) -> String {
    if s.contains(delim) || s.contains('"') || s.contains('\n') {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

/// Render one table as CSV/TSV text.  `bom` prefixes the UTF-8 BOM
/// (Excel then detects UTF-8 and Chinese headers survive).
pub fn render_table(table: &ResultTable, delim: Delimiter, bom: bool) -> String {
    let d = delim.ch();
    let mut out = String::new();
    if bom {
        out.push('\u{feff}');
    }
    let line = |cells: &[String]| -> String {
        cells
            .iter()
            .map(|c| cell(c, d))
            .collect::<Vec<_>>()
            .join(&d.to_string())
    };
    out.push_str(&line(&table.header));
    out.push('\n');
    for row in &table.rows {
        out.push_str(&line(row));
        out.push('\n');
    }
    out
}

/// Render several tables into one file, separated by a title line and a
/// blank line (the Excel-report shape).
pub fn render_tables(tables: &[ResultTable], delim: Delimiter, bom: bool) -> String {
    let mut out = String::new();
    if bom {
        out.push('\u{feff}');
    }
    for (i, t) in tables.iter().enumerate() {
        if i > 0 {
            out.push('\n');
        }
        out.push_str(&cell(&t.title, delim.ch()));
        out.push('\n');
        out.push_str(&render_table(t, delim, false));
    }
    out
}

/// One solved result set (case or combination side) with its label.
struct Set<'a> {
    name: String,
    kind: &'static str,
    result: &'a FrameAnalysisResult3D,
}

fn sets(an: &AnalysisResult) -> Vec<Set<'_>> {
    let mut v: Vec<Set> = an
        .cases
        .iter()
        .map(|c| Set {
            name: c.name.clone(),
            kind: "ST",
            result: &c.result,
        })
        .collect();
    for c in &an.combinations {
        v.push(Set {
            name: c.name.clone(),
            kind: if c.min.is_some() { "CB max" } else { "CB" },
            result: &c.result,
        });
        if let Some(mn) = &c.min {
            v.push(Set {
                name: c.name.clone(),
                kind: "CB min",
                result: mn,
            });
        }
    }
    v
}

const DOFS: [&str; 6] = ["DX", "DY", "DZ", "RX", "RY", "RZ"];
const REACTIONS: [&str; 6] = ["FX", "FY", "FZ", "MX", "MY", "MZ"];
const FORCES: [&str; 6] = [
    "Axial", "Shear-y", "Shear-z", "Torsion", "Moment-y", "Moment-z",
];

/// Nodal displacements of every case / combination.
pub fn displacement_table(model: &EditModel, an: &AnalysisResult) -> ResultTable {
    let mut header = vec!["Node".into(), "Load".into(), "Type".into()];
    header.extend(DOFS.iter().map(|d| format!("{d} (m/rad)")));
    let mut rows = Vec::new();
    for (ni, node) in model.nodes().iter().enumerate() {
        for s in sets(an) {
            let mut row = vec![node.id.0.to_string(), s.name.clone(), s.kind.into()];
            for a in 0..6 {
                row.push(fmt(s
                    .result
                    .displacements
                    .get(6 * ni + a)
                    .copied()
                    .unwrap_or(0.0)));
            }
            rows.push(row);
        }
    }
    ResultTable {
        title: "Nodal displacements".into(),
        header,
        rows,
    }
}

/// Support reactions of every case / combination.
pub fn reaction_table(model: &EditModel, an: &AnalysisResult) -> ResultTable {
    let mut header = vec!["Node".into(), "Load".into(), "Type".into()];
    header.extend(REACTIONS.iter().map(|d| format!("{d} (N/N·m)")));
    let mut rows = Vec::new();
    for (ni, node) in model.nodes().iter().enumerate() {
        if model.support(node.id).is_none() {
            continue;
        }
        for s in sets(an) {
            let mut row = vec![node.id.0.to_string(), s.name.clone(), s.kind.into()];
            for a in 0..6 {
                row.push(fmt(s
                    .result
                    .reactions
                    .get(6 * ni + a)
                    .copied()
                    .unwrap_or(0.0)));
            }
            rows.push(row);
        }
    }
    ResultTable {
        title: "Support reactions".into(),
        header,
        rows,
    }
}

/// Beam end forces (local) of every case / combination.
pub fn beam_force_table(model: &EditModel, an: &AnalysisResult) -> ResultTable {
    let mut header = vec!["Elem".into(), "Load".into(), "Type".into(), "Part".into()];
    header.extend(FORCES.iter().map(|d| format!("{d} (N/N·m)")));
    let mut rows = Vec::new();
    for (mi, m) in model.members().iter().enumerate() {
        for s in sets(an) {
            let Some(e) = s.result.member_end_forces.get(mi) else {
                continue;
            };
            for (part, off) in [("I", 0usize), ("J", 6usize)] {
                let mut row = vec![
                    m.id.0.to_string(),
                    s.name.clone(),
                    s.kind.into(),
                    part.into(),
                ];
                row.extend((0..6).map(|a| fmt(e[off + a])));
                rows.push(row);
            }
        }
    }
    ResultTable {
        title: "Beam end forces (local)".into(),
        header,
        rows,
    }
}

/// Extreme-fibre stress estimate per member end (partial, see module doc).
pub fn beam_stress_table(model: &EditModel, an: &AnalysisResult) -> ResultTable {
    let header = vec![
        "Elem".into(),
        "Load".into(),
        "Type".into(),
        "Part".into(),
        "Axial stress (Pa)".into(),
        "Bending-y stress (Pa)".into(),
        "Bending-z stress (Pa)".into(),
        "Max |sigma| (Pa)".into(),
    ];
    let mut rows = Vec::new();
    for (mi, m) in model.members().iter().enumerate() {
        let s = m.section;
        let (depth, width) = match m.section_id.and_then(|id| model.section_prop(id)) {
            Some(p) if p.values.depth > 0.0 && p.values.width > 0.0 => {
                (p.values.depth, p.values.width)
            }
            _ => (
                (12.0 * s.iy() / s.area()).sqrt(),
                (12.0 * s.iz() / s.area()).sqrt(),
            ),
        };
        for set in sets(an) {
            let Some(e) = set.result.member_end_forces.get(mi) else {
                continue;
            };
            for (part, off) in [("I", 0usize), ("J", 6usize)] {
                let axial = e[off] / s.area();
                let by = e[off + 4] * (depth / 2.0) / s.iy();
                let bz = e[off + 5] * (width / 2.0) / s.iz();
                let max = (axial.abs() + by.abs() + bz.abs()).abs();
                rows.push(vec![
                    m.id.0.to_string(),
                    set.name.clone(),
                    set.kind.into(),
                    part.into(),
                    fmt(axial),
                    fmt(by),
                    fmt(bz),
                    fmt(max),
                ]);
            }
        }
    }
    ResultTable {
        title: "Beam extreme-fibre stress estimate (partial)".into(),
        header,
        rows,
    }
}

/// Combination envelope: component-wise min/max over the combinations
/// (over the cases when there are no combinations), with the governing
/// combination named.  Two tables: displacements, beam end forces.
pub fn envelope_tables(model: &EditModel, an: &AnalysisResult) -> Vec<ResultTable> {
    let all = sets(an);
    let combos: Vec<&Set> = all.iter().filter(|s| s.kind.starts_with("CB")).collect();
    let pool: Vec<&Set> = if combos.is_empty() {
        all.iter().collect()
    } else {
        combos
    };
    let mut disp_rows = Vec::new();
    for (ni, node) in model.nodes().iter().enumerate() {
        for (a, dof) in DOFS.iter().enumerate() {
            let mut lo = (f64::INFINITY, String::new());
            let mut hi = (f64::NEG_INFINITY, String::new());
            for s in &pool {
                let v = s
                    .result
                    .displacements
                    .get(6 * ni + a)
                    .copied()
                    .unwrap_or(0.0);
                if v < lo.0 {
                    lo = (v, format!("{} {}", s.name, s.kind));
                }
                if v > hi.0 {
                    hi = (v, format!("{} {}", s.name, s.kind));
                }
            }
            if lo.0.is_finite() {
                disp_rows.push(vec![
                    node.id.0.to_string(),
                    (*dof).into(),
                    fmt(lo.0),
                    lo.1,
                    fmt(hi.0),
                    hi.1,
                ]);
            }
        }
    }
    let mut force_rows = Vec::new();
    for (mi, m) in model.members().iter().enumerate() {
        for (part, off) in [("I", 0usize), ("J", 6usize)] {
            for a in 0..6 {
                let mut lo = (f64::INFINITY, String::new());
                let mut hi = (f64::NEG_INFINITY, String::new());
                for s in &pool {
                    let Some(e) = s.result.member_end_forces.get(mi) else {
                        continue;
                    };
                    let v = e[off + a];
                    if v < lo.0 {
                        lo = (v, format!("{} {}", s.name, s.kind));
                    }
                    if v > hi.0 {
                        hi = (v, format!("{} {}", s.name, s.kind));
                    }
                }
                if lo.0.is_finite() {
                    force_rows.push(vec![
                        m.id.0.to_string(),
                        part.into(),
                        FORCES[a].into(),
                        fmt(lo.0),
                        lo.1,
                        fmt(hi.0),
                        hi.1,
                    ]);
                }
            }
        }
    }
    vec![
        ResultTable {
            title: "Displacement envelope (combinations)".into(),
            header: vec![
                "Node".into(),
                "DOF".into(),
                "Min (m/rad)".into(),
                "Governing (min)".into(),
                "Max (m/rad)".into(),
                "Governing (max)".into(),
            ],
            rows: disp_rows,
        },
        ResultTable {
            title: "Beam force envelope (combinations)".into(),
            header: vec![
                "Elem".into(),
                "Part".into(),
                "Component".into(),
                "Min (N/N·m)".into(),
                "Governing (min)".into(),
                "Max (N/N·m)".into(),
                "Governing (max)".into(),
            ],
            rows: force_rows,
        },
    ]
}

// ── Design result tables ───────────────────────────────────────────────

fn design_header() -> Vec<String> {
    [
        "Design",
        "Member",
        "Position",
        "Check",
        "Clause",
        "Ratio",
        "Demand",
        "Capacity",
        "Combination",
        "OK/NG",
        "Detail",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect()
}

fn position_label(p: u8) -> &'static str {
    match p {
        0 => "i",
        1 => "mid",
        _ => "j",
    }
}

fn detail_text(detail: &[(&'static str, f64)]) -> String {
    detail
        .iter()
        .map(|(k, v)| format!("{k}={}", fmt(*v)))
        .collect::<Vec<_>>()
        .join("; ")
}

#[allow(clippy::too_many_arguments)]
fn design_row(
    design: &str,
    member: u32,
    position: &str,
    check: &str,
    clause: &str,
    ratio: f64,
    demand: f64,
    capacity: f64,
    combo: &str,
    detail: &[(&'static str, f64)],
) -> Vec<String> {
    vec![
        design.into(),
        member.to_string(),
        position.into(),
        check.into(),
        clause.into(),
        fmt(ratio),
        fmt(demand),
        fmt(capacity),
        combo.into(),
        if ratio <= 1.0 { "OK" } else { "NG" }.into(),
        detail_text(detail),
    ]
}

/// GB 50017 steel design results as a table.
pub fn steel_design_table(r: &SteelResults) -> ResultTable {
    ResultTable {
        title: "Steel design results (GB 50017)".into(),
        header: design_header(),
        rows: r
            .rows
            .iter()
            .map(|x| {
                design_row(
                    "GB 50017 steel",
                    x.member,
                    position_label(x.position),
                    x.kind.label(),
                    x.kind.clause(),
                    x.ratio,
                    x.demand,
                    x.capacity,
                    &x.combo,
                    &x.detail,
                )
            })
            .collect(),
    }
}

/// GB 50010 concrete design results as a table.
pub fn concrete_design_table(r: &ConcreteResults) -> ResultTable {
    ResultTable {
        title: "Concrete design results (GB 50010)".into(),
        header: design_header(),
        rows: r
            .rows
            .iter()
            .map(|x| {
                design_row(
                    "GB 50010 concrete",
                    x.member,
                    position_label(x.position),
                    x.kind.label(),
                    x.kind.clause(),
                    x.ratio,
                    x.demand,
                    x.capacity,
                    &x.combo,
                    &x.detail,
                )
            })
            .collect(),
    }
}

/// AISC 360 / EC3 steel design results as a table.
pub fn steel_intl_design_table(r: &IntlResults) -> ResultTable {
    ResultTable {
        title: format!("Steel design results ({})", r.code_label),
        header: design_header(),
        rows: r
            .rows
            .iter()
            .map(|x| {
                design_row(
                    &r.code_label,
                    x.member,
                    position_label(x.position),
                    x.label,
                    x.clause,
                    x.ratio,
                    x.demand,
                    x.capacity,
                    &x.combo,
                    &x.detail,
                )
            })
            .collect(),
    }
}

/// Timber design results as a table.
pub fn timber_design_table(r: &TimberResults) -> ResultTable {
    ResultTable {
        title: format!("Timber design results ({})", r.code_label),
        header: design_header(),
        rows: r
            .rows
            .iter()
            .map(|x| {
                design_row(
                    &r.code_label,
                    x.member,
                    position_label(x.position),
                    x.label,
                    x.clause,
                    x.ratio,
                    x.demand,
                    x.capacity,
                    &x.combo,
                    &x.detail,
                )
            })
            .collect(),
    }
}

/// Connection design results as a table (position = member end).
pub fn connection_design_table(r: &ConnResults) -> ResultTable {
    ResultTable {
        title: format!("Connection design results ({})", r.code_label),
        header: design_header(),
        rows: r
            .rows
            .iter()
            .map(|x| {
                design_row(
                    &r.code_label,
                    x.member,
                    if x.end == 0 { "i" } else { "j" },
                    x.label,
                    x.clause,
                    x.ratio,
                    x.demand,
                    x.capacity,
                    &x.combo,
                    &x.detail,
                )
            })
            .collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_state::Project;
    use crate::model::PresetModel;

    fn solved_portal() -> (EditModel, AnalysisResult) {
        let model = PresetModel::Portal.build_edit();
        let mut project = Project::default();
        project.load_model("portal".into(), model.clone());
        project.solve().expect("portal solves");
        let an = project.analysis.clone().expect("analysis present");
        (model, an)
    }

    #[test]
    fn csv_rendering_quoting_and_bom() {
        let t = ResultTable {
            title: "T".into(),
            header: vec!["a".into(), "b,c".into()],
            rows: vec![vec!["1".into(), "x\"y".into()]],
        };
        let csv = render_table(&t, Delimiter::Comma, true);
        assert!(csv.starts_with('\u{feff}'));
        assert!(csv.contains("a,\"b,c\""));
        assert!(csv.contains("1,\"x\"\"y\""));
        let tsv = render_table(&t, Delimiter::Tab, false);
        assert!(tsv.contains("a\tb,c"));
        assert!(!tsv.starts_with('\u{feff}'));
        let both = render_tables(&[t.clone(), t], Delimiter::Comma, false);
        assert_eq!(both.matches("a,\"b,c\"").count(), 2);
    }

    #[test]
    fn analysis_tables_have_expected_shape() {
        let (model, an) = solved_portal();
        let disp = displacement_table(&model, &an);
        assert_eq!(disp.rows.len(), model.n_nodes() * an.cases.len());
        assert_eq!(disp.header.len(), 9);
        let react = reaction_table(&model, &an);
        assert_eq!(react.rows.len(), model.supports().len() * an.cases.len());
        let forces = beam_force_table(&model, &an);
        assert_eq!(forces.rows.len(), model.n_members() * 2 * an.cases.len());
        let stress = beam_stress_table(&model, &an);
        assert_eq!(stress.rows.len(), forces.rows.len());
        // Reactions balance the applied horizontal load (sign aside):
        // sum of FX reactions = -sum of applied FX.
        let applied: f64 = model.nodal_loads_all().iter().map(|(_, l, _)| l.fx).sum();
        let reacted: f64 = react
            .rows
            .iter()
            .map(|r| r[3].parse::<f64>().unwrap())
            .sum();
        assert!(
            (applied + reacted).abs() <= 1e-6 * applied.abs().max(1.0),
            "applied {applied}, reacted {reacted}"
        );
    }

    #[test]
    fn envelope_picks_governing_combination() {
        let (mut model, _) = solved_portal();
        // Add a second case + two combinations with opposite signs.
        let ll = model.add_load_case("LL").unwrap();
        model.set_active_case(ll).unwrap();
        let top = model
            .nodes()
            .iter()
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .unwrap()
            .id;
        model
            .set_nodal_load(
                top,
                crate::edit_model::NodalLoadSpec::new(5000.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            )
            .unwrap();
        let c1 = model.add_load_combination("C1").unwrap();
        model
            .set_combination_terms(
                c1,
                vec![
                    crate::edit_model::ComboTerm {
                        case: crate::edit_model::LoadCaseId(0),
                        factor: 1.0,
                    },
                    crate::edit_model::ComboTerm {
                        case: ll,
                        factor: 1.0,
                    },
                ],
            )
            .unwrap();
        let c2 = model.add_load_combination("C2").unwrap();
        model
            .set_combination_terms(
                c2,
                vec![crate::edit_model::ComboTerm {
                    case: ll,
                    factor: -1.0,
                }],
            )
            .unwrap();
        let mut project = Project::default();
        project.load_model("p".into(), model.clone());
        project.solve().unwrap();
        let an = project.analysis.clone().unwrap();
        let tables = envelope_tables(&model, &an);
        assert_eq!(tables.len(), 2);
        let disp = &tables[0];
        // Some DX row must be governed by C1 on the max side.
        assert!(
            disp.rows
                .iter()
                .any(|r| r[1] == "DX" && r[5].contains("C1")),
            "rows: {:?}",
            &disp.rows[..disp.rows.len().min(8)]
        );
        assert!(disp.rows.iter().any(|r| r[3].contains("C2")));
        for r in &disp.rows {
            let lo: f64 = r[2].parse().unwrap();
            let hi: f64 = r[4].parse().unwrap();
            assert!(lo <= hi);
        }
    }

    #[test]
    fn design_tables_render_rows() {
        let steel = SteelResults {
            rows: vec![crate::steel_design::SteelRow {
                member: 3,
                kind: design_codes::gb50017::CheckKind::AxialStrength,
                ratio: 0.5,
                demand: 100.0,
                capacity: 200.0,
                combo: "ULS,1".into(),
                position: 1,
                detail: vec![("N", 100.0)],
            }],
            members: Vec::new(),
            warnings: Vec::new(),
            n_skipped: 0,
        };
        let t = steel_design_table(&steel);
        assert_eq!(t.rows.len(), 1);
        assert_eq!(t.rows[0][2], "mid");
        assert_eq!(t.rows[0][9], "OK");
        let csv = render_table(&t, Delimiter::Comma, false);
        assert!(csv.contains("\"ULS,1\""), "{csv}");
    }
}
