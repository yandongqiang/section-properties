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
use crate::bridge_design::BridgeResults;
use crate::building_design::BuildingResults;
use crate::composite_design::CompositeResults;
use crate::concrete_design::ConcreteResults;
use crate::connection_design::ConnResults;
use crate::edit_model::EditModel;
use crate::psc_design::PscResults;
use crate::seismic_design::SeismicResults;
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

/// B1a soil pressure of the generated surface springs (manual
/// springs never counted), compression positive; lifted rows are
/// exactly 0, negative rows are tension / lift-off indicators.
/// Envelope / Abs / SRSS combinations are cleared (one note row).
pub fn soil_pressure_table(model: &EditModel, an: &AnalysisResult) -> ResultTable {
    let header = vec![
        "Def".into(),
        "Name".into(),
        "Node".into(),
        "Load".into(),
        "Type".into(),
        "Area (m2)".into(),
        "Pressure (Pa)".into(),
        "Force (N)".into(),
        "Status".into(),
    ];
    let mut rows = Vec::new();
    let rep = &an.surface_springs;
    for c in &rep.cases {
        for r in &c.pressures {
            rows.push(vec![
                r.def_id.to_string(),
                r.def_name.clone(),
                r.node.to_string(),
                c.name.clone(),
                "ST".into(),
                fmt(r.area),
                fmt(r.pressure),
                fmt(r.force),
                r.status().into(),
            ]);
        }
    }
    for combo in &an.combinations {
        match rep
            .combo_pressures
            .iter()
            .find(|(id, _)| *id == combo.combination.0)
            .and_then(|(_, r)| r.as_ref())
        {
            Some(pressures) => {
                for r in pressures {
                    rows.push(vec![
                        r.def_id.to_string(),
                        r.def_name.clone(),
                        r.node.to_string(),
                        combo.name.clone(),
                        "CB".into(),
                        fmt(r.area),
                        fmt(r.pressure),
                        fmt(r.force),
                        r.status().into(),
                    ]);
                }
            }
            None => rows.push(vec![
                String::new(),
                String::new(),
                String::new(),
                combo.name.clone(),
                "CB".into(),
                String::new(),
                String::new(),
                String::new(),
                "cleared (envelope/Abs/SRSS: no concurrent soil pressure)".into(),
            ]),
        }
    }
    let _ = model;
    ResultTable {
        title: "Soil pressure (generated surface springs only, compression +)".into(),
        header,
        rows,
    }
}

/// B1b soil-spring (m-method) results of the generated pile
/// springs: depth / kh / tributary length, spring stiffness,
/// displacement, spring force and soil pressure per direction
/// plus resultants.  Envelope / Abs / SRSS combinations are
/// cleared (one note row).
pub fn soil_spring_table(model: &EditModel, an: &AnalysisResult) -> ResultTable {
    let header = vec![
        "Def".into(),
        "Name".into(),
        "Node".into(),
        "Load".into(),
        "Type".into(),
        "Depth z (m)".into(),
        "kh (N/m3)".into(),
        "Trib L (m)".into(),
        "Kx (N/m)".into(),
        "Ky (N/m)".into(),
        "Ux (m)".into(),
        "Uy (m)".into(),
        "Fx (N)".into(),
        "Fy (N)".into(),
        "F (N)".into(),
        "px (Pa)".into(),
        "py (Pa)".into(),
        "p (Pa)".into(),
    ];
    let mut rows = Vec::new();
    let rep = &an.soil_springs;
    let push = |rows: &mut Vec<Vec<String>>,
                name: &str,
                ty: &str,
                src: &[crate::soil_spring::SoilSpringRow]| {
        for r in src {
            rows.push(vec![
                r.def_id.to_string(),
                r.def_name.clone(),
                r.node.to_string(),
                name.to_string(),
                ty.into(),
                fmt(r.depth),
                fmt(r.kh),
                fmt(r.trib),
                fmt(r.kx),
                fmt(r.ky),
                fmt(r.ux),
                fmt(r.uy),
                fmt(r.fx),
                fmt(r.fy),
                fmt(r.force()),
                fmt(r.px),
                fmt(r.py),
                fmt(r.pressure()),
            ]);
        }
    };
    for c in &rep.cases {
        push(&mut rows, &c.name, "ST", &c.rows);
    }
    for combo in &an.combinations {
        match rep
            .combo_rows
            .iter()
            .find(|(id, _)| *id == combo.combination.0)
            .and_then(|(_, r)| r.as_ref())
        {
            Some(src) => push(&mut rows, &combo.name, "CB", src),
            None => {
                let mut row = vec![String::new(); 18];
                row[3] = combo.name.clone();
                row[4] = "CB".into();
                row[17] = "cleared (envelope/Abs/SRSS: no concurrent spring force)".into();
                rows.push(row);
            }
        }
    }
    let _ = model;
    ResultTable {
        title: "Soil springs m-method (generated pile springs, kh = m*z)".into(),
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
/// PP2a: computed through the typed
/// [`crate::envelope::cross_combination_envelope`] derivation (the
/// same source the Table window and hover show).
pub fn envelope_tables(model: &EditModel, an: &AnalysisResult) -> Vec<ResultTable> {
    use crate::envelope::{ResultComponent, cross_combination_envelope};
    let gov =
        |g: &crate::envelope::Governing| format!("{} {}", g.source.name(), g.source.kind_tag());
    let mut disp_rows = Vec::new();
    for (ni, node) in model.nodes().iter().enumerate() {
        for (a, dof) in DOFS.iter().enumerate() {
            if let Some((lo, hi)) =
                cross_combination_envelope(an, ResultComponent::Displacement { node: ni, dof: a })
            {
                disp_rows.push(vec![
                    node.id.0.to_string(),
                    (*dof).into(),
                    fmt(lo.factored_value),
                    gov(&lo),
                    fmt(hi.factored_value),
                    gov(&hi),
                ]);
            }
        }
    }
    let mut force_rows = Vec::new();
    for (mi, m) in model.members().iter().enumerate() {
        for (part, off) in [("I", 0usize), ("J", 6usize)] {
            for a in 0..6 {
                if let Some((lo, hi)) = cross_combination_envelope(
                    an,
                    ResultComponent::MemberEndForce {
                        member: mi,
                        index: off + a,
                    },
                ) {
                    force_rows.push(vec![
                        m.id.0.to_string(),
                        part.into(),
                        FORCES[a].into(),
                        fmt(lo.factored_value),
                        gov(&lo),
                        fmt(hi.factored_value),
                        gov(&hi),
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

/// PSC design results (JTG 3362) as a table, incl. torsion / eccentric.
pub fn psc_design_table(r: &PscResults) -> ResultTable {
    ResultTable {
        title: "PSC design results (JTG 3362)".into(),
        header: design_header(),
        rows: r
            .rows
            .iter()
            .map(|x| {
                let mut row = design_row(
                    "JTG 3362 PSC",
                    x.member,
                    x.part,
                    x.check.label(),
                    x.tag.as_str(),
                    x.ratio(),
                    x.demand,
                    x.capacity,
                    &x.load,
                    &[],
                );
                // design_row derives OK/NG from the ratio; honour extra_ng
                // and keep the detail text + unit.
                row[9] = if x.ok() { "OK".into() } else { "NG".into() };
                row[10] = format!(
                    "[{}] {}{}",
                    x.unit,
                    x.detail,
                    x.extra_ng
                        .as_ref()
                        .map_or(String::new(), |e| format!("; NG: {e}"))
                );
                row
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

/// Solid element stresses at the centroid (σx σy σz τxy τyz τzx,
/// von Mises, principal) of every case / combination.  Sets without
/// solid results (envelope folds) are skipped.
pub fn solid_stress_table(model: &EditModel, an: &AnalysisResult) -> ResultTable {
    let header: Vec<String> = [
        "Elem",
        "Load",
        "Type",
        "Kind",
        "Sxx (Pa)",
        "Syy (Pa)",
        "Szz (Pa)",
        "Sxy (Pa)",
        "Syz (Pa)",
        "Szx (Pa)",
        "Von Mises (Pa)",
        "Principal 1 (Pa)",
        "Principal 2 (Pa)",
        "Principal 3 (Pa)",
        "Mean stress (Pa)",
        "Volume (m3)",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect();
    let mut rows = Vec::new();
    for set in sets(an) {
        if set.result.solid_results.len() != model.solids().solids.len() {
            continue;
        }
        for (s, r) in model.solids().solids.iter().zip(&set.result.solid_results) {
            let c = &r.at_centroid;
            let mut row = vec![
                s.id.to_string(),
                set.name.clone(),
                set.kind.into(),
                format!("{:?}", s.kind),
            ];
            row.extend(c.stress.iter().map(|v| fmt(*v)));
            row.push(fmt(c.von_mises));
            row.extend(c.principal.iter().map(|v| fmt(*v)));
            row.push(fmt(c.mean_stress));
            row.push(fmt(r.volume));
            rows.push(row);
        }
    }
    ResultTable {
        title: "Solid stresses (centroid)".into(),
        header,
        rows,
    }
}

/// Section forces `(N, My, Mz, T)` (tension / sagging conventions of
/// `mesh_gen::SectionForces`) from local member end forces at one end.
fn section_forces(e: &[f64; 12], j_end: bool) -> crate::mesh_gen::SectionForces {
    if j_end {
        crate::mesh_gen::SectionForces {
            n: e[6],
            my: e[10],
            mz: e[11],
            t: e[9],
        }
    } else {
        crate::mesh_gen::SectionForces {
            n: -e[0],
            my: -e[4],
            mz: -e[5],
            t: -e[3],
        }
    }
}

/// Beam section stress recovery at the four corner stress points of the
/// (linked or equivalent-rectangle) section: σ = N/A + My·z/Iy − Mz·y/Iz
/// per member end and case / combination, plus the torsional shear
/// estimate τ = T·r/J (partial for non-circular sections) and the
/// corner envelope over combinations (max/min σ with the governing
/// combination; `Part` = `Env I` / `Env J`).
pub fn beam_section_stress_table(model: &EditModel, an: &AnalysisResult) -> ResultTable {
    let header: Vec<String> = [
        "Elem",
        "Load",
        "Type",
        "Part",
        "Sigma max (Pa)",
        "Sigma min (Pa)",
        "Max |tau| torsion est. (Pa)",
        "Max von Mises est. (Pa)",
        "Section source",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect();
    let mut rows = Vec::new();
    let all = sets(an);
    for (mi, m) in model.members().iter().enumerate() {
        let s = m.section;
        let (depth, width, source) = match m.section_id.and_then(|id| model.section_prop(id)) {
            Some(p) if p.values.depth > 0.0 && p.values.width > 0.0 => {
                (p.values.depth, p.values.width, "linked section")
            }
            _ => (
                (12.0 * s.iy() / s.area()).sqrt(),
                (12.0 * s.iz() / s.area()).sqrt(),
                "equivalent rectangle (estimate)",
            ),
        };
        let section = crate::mesh_gen::BeamSection {
            area: s.area(),
            iy: s.iy(),
            iz: s.iz(),
            torsion_constant: if s.j() > 0.0 { Some(s.j()) } else { None },
        };
        let Ok(points) = crate::mesh_gen::corner_stress_points(width, depth) else {
            continue;
        };
        for j_end in [false, true] {
            let part = if j_end { "J" } else { "I" };
            let mut named: Vec<crate::mesh_gen::NamedSectionForces> = Vec::new();
            for set in &all {
                let Some(e) = set.result.member_end_forces.get(mi) else {
                    continue;
                };
                let f = section_forces(e, j_end);
                named.push(crate::mesh_gen::NamedSectionForces {
                    name: format!("{} {}", set.name, set.kind),
                    forces: f,
                });
                if let Ok(r) = crate::mesh_gen::recover_section_stress(&f, &section, &points) {
                    let tau = r
                        .points
                        .iter()
                        .filter_map(|p| p.tau_torsion)
                        .fold(0.0f64, |a, v| a.max(v.abs()));
                    let vm = r.points.iter().fold(0.0f64, |a, p| a.max(p.von_mises));
                    rows.push(vec![
                        m.id.0.to_string(),
                        set.name.clone(),
                        set.kind.into(),
                        part.into(),
                        fmt(r.max_sigma.sigma),
                        fmt(r.min_sigma.sigma),
                        fmt(tau),
                        fmt(vm),
                        source.into(),
                    ]);
                }
            }
            // Envelope over combinations (cases when no combinations).
            let pool: Vec<&crate::mesh_gen::NamedSectionForces> = {
                let combos: Vec<_> = named
                    .iter()
                    .filter(|n| n.name.ends_with("CB") || n.name.contains(" CB "))
                    .collect();
                if combos.is_empty() {
                    named.iter().collect()
                } else {
                    combos
                }
            };
            if pool.len() > 1 {
                let owned: Vec<crate::mesh_gen::NamedSectionForces> =
                    pool.iter().map(|n| (*n).clone()).collect();
                if let Ok(env) = crate::mesh_gen::section_stress_envelope(&owned, &section, &points)
                {
                    let (mut hi, mut hi_name) = (f64::NEG_INFINITY, String::new());
                    let (mut lo, mut lo_name) = (f64::INFINITY, String::new());
                    let mut tau = 0.0f64;
                    for p in &env {
                        if p.max_sigma > hi {
                            hi = p.max_sigma;
                            hi_name = p.max_combination_name.clone();
                        }
                        if p.min_sigma < lo {
                            lo = p.min_sigma;
                            lo_name = p.min_combination_name.clone();
                        }
                        if let Some((t, _, _)) = p.max_abs_tau {
                            tau = tau.max(t);
                        }
                    }
                    rows.push(vec![
                        m.id.0.to_string(),
                        format!("max: {hi_name} / min: {lo_name}"),
                        "ENV".into(),
                        format!("Env {part}"),
                        fmt(hi),
                        fmt(lo),
                        fmt(tau),
                        fmt(0.0),
                        source.into(),
                    ]);
                }
            }
        }
    }
    ResultTable {
        title: "Beam section stress recovery (corner points)".into(),
        header,
        rows,
    }
}

/// GB 50011 seismic design results as a table (global rows first,
/// member 0 = global).
pub fn seismic_design_table(r: &SeismicResults) -> ResultTable {
    ResultTable {
        title: "Seismic design results (GB 50011)".into(),
        header: design_header(),
        rows: r
            .global_rows
            .iter()
            .chain(r.rows.iter())
            .map(|x| {
                design_row(
                    "GB 50011 seismic",
                    x.member,
                    if x.member == 0 { "global" } else { "-" },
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

/// Composite bridge design results as a table (one row per check per
/// member end).
pub fn composite_design_table(r: &CompositeResults) -> ResultTable {
    ResultTable {
        title: "Composite design results (JTG/T D64-01 / GB 50917 style)".into(),
        header: design_header(),
        rows: r
            .rows
            .iter()
            .map(|x| {
                design_row(
                    "Composite bridge",
                    x.member,
                    x.end,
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

/// Building-design results (SRC + plate/wall RC + punching) as three
/// tables for the design-tables CSV export.
pub fn building_design_tables(r: &BuildingResults) -> Vec<ResultTable> {
    let src = ResultTable {
        title: "SRC design results (JGJ 138 style, partial)".into(),
        header: design_header(),
        rows: r
            .src_rows
            .iter()
            .map(|x| {
                design_row(
                    "SRC",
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
    };
    let plate = ResultTable {
        title: "Plate/wall RC design results (Wood-Armer, partial)".into(),
        header: design_header(),
        rows: r
            .plate_rows
            .iter()
            .filter(|x| x.plate > 0)
            .map(|x| {
                design_row(
                    "Plate/wall RC",
                    x.plate,
                    &format!("point {}", x.point),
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
    };
    let punching = ResultTable {
        title: "Punching shear results (GB 50010 6.5 style, partial)".into(),
        header: design_header(),
        rows: r
            .plate_rows
            .iter()
            .filter(|x| x.plate == 0)
            .map(|x| {
                design_row(
                    "Punching",
                    x.node,
                    "node",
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
    };
    vec![src, plate, punching]
}

/// Bridge-design deepening results as one table for the
/// design-tables CSV export.
pub fn bridge_design_table(r: &BridgeResults) -> ResultTable {
    ResultTable {
        title: "Bridge design results (fatigue/stiffeners/crack/bearings, partial)".into(),
        header: design_header(),
        rows: r
            .rows
            .iter()
            .map(|x| {
                design_row(
                    if x.is_node { "Bearing node" } else { "Bridge" },
                    x.member,
                    x.end,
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
