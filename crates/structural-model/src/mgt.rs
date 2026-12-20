//! MIDAS Civil **MGT / MCT text command** interchange (import/export
//! round, 2026-12): export of the editable model to the Civil text
//! command subset and a tolerant parser for the same subset, shared by
//! *File › Import / Export* and the *MCT Command Shell*.
//!
//! # Supported subset (partial — read this)
//!
//! No sample `.mct` / `.mgt` exported by a real Civil NX was available
//! when this was written, so the dialect below follows the publicly
//! documented MGT section layout (`*UNIT`, `*NODE`, `*ELEMENT`,
//! `*MATERIAL`, `*SECTION`, `*THICKNESS`, `*CONSTRAINT`, `*FRAME-RLS`,
//! `*STLDCASE`, `*USE-STLD`, `*SELFWEIGHT`, `*CONLOAD`, `*BEAMLOAD`,
//! `*LOADCOMB`) but the exact field order of the less common records
//! (`*MATERIAL` elastic constants, `*BEAMLOAD`, `*LOADCOMB` terms) is
//! **our documented subset, labelled partial in the UI** until a real
//! Civil NX file calibrates it.  Export → import round-trips losslessly
//! for everything in the subset (tested); unknown sections on import
//! are skipped with a warning, never silently misread.
//!
//! Records (comma separated, `;` starts a comment, keywords and type
//! tokens are case-insensitive):
//!
//! ```text
//! *UNIT            ; force, length, heat, temperature
//!    N, M, KJ, C
//! *NODE            ; id, x, y, z
//! *MATERIAL        ; id, STEEL|CONC|USER, name, E, nu, alpha, density, G, strength
//! *SECTION         ; id, VALUE, name   (+ value line below)
//!    area, asy, asz, j, iy, iz, depth, width
//! *THICKNESS       ; id, VALUE, name, thickness
//! *ELEMENT         ; id, BEAM|TRUSS, mat, sec, n1, n2, beta_deg
//!                  ; id, PLATE, mat, thk, n1, n2, n3, n4 (n4 = 0: triangle)
//! *CONSTRAINT      ; node, mask(6 chars Dx Dy Dz Rx Ry Rz, 1 = fixed), group
//! *FRAME-RLS       ; elem, mask(6 chars, 1 = released), group
//! *STLDCASE        ; name, type, description
//! *USE-STLD, name  ; following loads belong to this case
//! *SELFWEIGHT      ; gx, gy, gz (direction factors; -1 in z = self weight)
//! *CONLOAD         ; node, fx, fy, fz, mx, my, mz, group
//! *BEAMLOAD        ; elem, UNILOAD|CONLOAD, LX|LY|LZ, x1, x2, p1, p2
//!                  ;   UNILOAD: uniform q = p1 along the local axis
//!                  ;   CONLOAD: point load p1 at ratio x1 (0..1)
//! *LOADCOMB        ; name, GEN, ACTIVE, 0, description
//!    ST, case_name, factor        (one term per line)
//! ```
//!
//! Node / element numbers are exported as `id + 1` (Civil numbers from
//! 1; our internal IDs may start at 0).  Import keeps the file numbers.
//! Units: the force/length tokens scale every quantity to SI on import
//! (`KN`, `TONF`, `KGF`, `MM`, `CM` understood); density is read as
//! kg/m³ (partial: Civil stores weight density in some locales).

use std::collections::HashMap;

use structural_analysis::FrameSection3D;

use crate::edit_model::{
    ComboTerm, EditLoadCase, EditLoadCombination, EditMember, EditModel, EditNode, LoadCaseId,
    MemberId, MemberPointLoad3D, MemberUniformLoad3D, NodalLoadSpec, NodeId, SupportSpec,
    civil_nx_beta, civil_nx_ref_vec,
};
use crate::plate::{EditPlate, PlateData};
use crate::properties::{
    MATERIAL_DB, MaterialId, MaterialProp, MaterialType, SectionId, SectionProp, SectionShape,
    ValueSection,
};

/// Outcome notes of an import (counts + non-fatal warnings).
#[derive(Debug, Default, Clone)]
pub struct ImportReport {
    pub nodes: usize,
    pub members: usize,
    pub plates: usize,
    pub materials: usize,
    pub sections: usize,
    pub load_cases: usize,
    pub combinations: usize,
    pub warnings: Vec<String>,
}

impl ImportReport {
    /// One-line summary for the message window.
    pub fn summary(&self) -> String {
        format!(
            "{} nodes, {} elements, {} plates, {} materials, {} sections, {} load cases, {} combinations, {} warning(s)",
            self.nodes,
            self.members,
            self.plates,
            self.materials,
            self.sections,
            self.load_cases,
            self.combinations,
            self.warnings.len()
        )
    }
}

/// Format a float with enough digits for an exact-enough round trip.
fn num(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let s = format!("{v:.12e}");
    // Trim trailing zeros in the mantissa for readability.
    let (m, e) = s.split_once('e').unwrap();
    let m = m.trim_end_matches('0').trim_end_matches('.');
    format!("{m}e{e}")
}

/// Names must not break the comma/semicolon record layout.
fn clean_name(name: &str, fallback: &str) -> String {
    let n: String = name
        .chars()
        .map(|c| if c == ',' || c == ';' { '_' } else { c })
        .collect();
    let n = n.trim().to_string();
    if n.is_empty() {
        fallback.to_string()
    } else {
        n
    }
}

/// Export the model as MGT text (subset documented above).
///
/// Returns the text plus warnings for data the subset cannot carry
/// (prescribed support displacements, plate pressure loads, boundary
/// springs/links, stages, tendons, design data, …).
pub fn export_mgt(model: &EditModel) -> (String, Vec<String>) {
    let mut warnings = Vec::new();
    let mut out = String::new();
    out.push_str("; MGT text command file (SectionProperties export)\n");
    out.push_str(
        "; Subset: UNIT NODE MATERIAL SECTION THICKNESS ELEMENT CONSTRAINT FRAME-RLS\n\
         ; STLDCASE USE-STLD SELFWEIGHT CONLOAD BEAMLOAD LOADCOMB (partial dialect,\n\
         ; not yet calibrated against a real Civil NX export).\n",
    );
    out.push_str("*VERSION\n   1.0\n");
    out.push_str("*UNIT    ; Force, Length, Heat, Temperature\n   N, M, KJ, C\n");

    // ── Materials: library entries + synthesised ones for unlinked members.
    let mut materials: Vec<MaterialProp> = model.materials().to_vec();
    let mut next_mat = materials.iter().map(|m| m.id.0).max().unwrap_or(0) + 1;
    let mut auto_mat: HashMap<(u64, u64, u64), MaterialId> = HashMap::new();
    let mut member_mat: HashMap<MemberId, MaterialId> = HashMap::new();
    for m in model.members() {
        if let Some(id) = m.material {
            member_mat.insert(m.id, id);
            continue;
        }
        let key = (
            m.section.E().to_bits(),
            m.section.G().to_bits(),
            m.density.to_bits(),
        );
        let id = *auto_mat.entry(key).or_insert_with(|| {
            let id = MaterialId(next_mat);
            next_mat += 1;
            let mut p = MaterialProp::user(
                id,
                &format!("MAT-AUTO-{}", id.0),
                m.section.E(),
                0.3,
                m.density,
            );
            p.g = m.section.G();
            materials.push(p);
            id
        });
        member_mat.insert(m.id, id);
    }
    // Plates without a material link get the first material (or a default).
    let plate_mat = |p: &EditPlate, materials: &mut Vec<MaterialProp>, next: &mut u32| -> u32 {
        if let Some(id) = p.material {
            return id;
        }
        if let Some(m) = materials.first() {
            return m.id.0;
        }
        let id = *next;
        *next += 1;
        materials.push(MaterialProp::user(
            MaterialId(id),
            "MAT-AUTO-PLATE",
            206.0e9,
            0.3,
            7850.0,
        ));
        id
    };
    let mut plate_mats: HashMap<u32, u32> = HashMap::new();
    for p in &model.plates().plates {
        let id = plate_mat(p, &mut materials, &mut next_mat);
        plate_mats.insert(p.id, id);
    }

    out.push_str("*MATERIAL    ; id, type, name, E, nu, alpha, density, G, strength\n");
    for m in &materials {
        let ty = match m.kind {
            MaterialType::Steel => "STEEL",
            MaterialType::Concrete => "CONC",
            MaterialType::User => "USER",
        };
        out.push_str(&format!(
            "   {}, {}, {}, {}, {}, {}, {}, {}, {}\n",
            m.id.0,
            ty,
            clean_name(&m.name, "MAT"),
            num(m.e),
            num(m.nu),
            num(m.alpha),
            num(m.density),
            num(m.g),
            num(m.strength)
        ));
    }

    // ── Sections: library entries (as VALUE) + synthesised for unlinked.
    let mut sections: Vec<(SectionId, String, ValueSection)> = model
        .sections()
        .iter()
        .map(|s| {
            (
                s.id,
                s.name.clone(),
                ValueSection {
                    area: s.values.area,
                    iy: s.values.iy,
                    iz: s.values.iz,
                    j: s.values.j,
                    depth: s.values.depth,
                    width: s.values.width,
                    asy: s.values.asy,
                    asz: s.values.asz,
                },
            )
        })
        .collect();
    let mut next_sec = sections.iter().map(|s| s.0.0).max().unwrap_or(0) + 1;
    let mut auto_sec: HashMap<[u64; 6], SectionId> = HashMap::new();
    let mut member_sec: HashMap<MemberId, SectionId> = HashMap::new();
    for m in model.members() {
        if let Some(id) = m.section_id {
            member_sec.insert(m.id, id);
            continue;
        }
        let s = m.section;
        let [asy, asz] = s.shear_areas();
        let key = [
            s.area().to_bits(),
            s.iy().to_bits(),
            s.iz().to_bits(),
            s.j().to_bits(),
            asy.to_bits(),
            asz.to_bits(),
        ];
        let id = *auto_sec.entry(key).or_insert_with(|| {
            let id = SectionId(next_sec);
            next_sec += 1;
            sections.push((
                id,
                format!("SEC-AUTO-{}", id.0),
                ValueSection {
                    area: s.area(),
                    iy: s.iy(),
                    iz: s.iz(),
                    j: s.j(),
                    depth: 0.0,
                    width: 0.0,
                    asy,
                    asz,
                },
            ));
            id
        });
        member_sec.insert(m.id, id);
    }
    out.push_str("*SECTION    ; id, VALUE, name / area, asy, asz, j, iy, iz, depth, width\n");
    for (id, name, v) in &sections {
        out.push_str(&format!(
            "   {}, VALUE, {}\n   {}, {}, {}, {}, {}, {}, {}, {}\n",
            id.0,
            clean_name(name, "SEC"),
            num(v.area),
            num(v.asy),
            num(v.asz),
            num(v.j),
            num(v.iy),
            num(v.iz),
            num(v.depth),
            num(v.width)
        ));
    }

    // ── Plate thicknesses (one entry per distinct thickness).
    let mut thicknesses: Vec<(u32, f64)> = Vec::new();
    let mut plate_thk: HashMap<u32, u32> = HashMap::new();
    for p in &model.plates().plates {
        let id = match thicknesses.iter().find(|(_, t)| *t == p.thickness) {
            Some((id, _)) => *id,
            None => {
                let id = thicknesses.len() as u32 + 1;
                thicknesses.push((id, p.thickness));
                id
            }
        };
        plate_thk.insert(p.id, id);
    }
    if !thicknesses.is_empty() {
        out.push_str("*THICKNESS    ; id, VALUE, name, thickness\n");
        for (id, t) in &thicknesses {
            out.push_str(&format!("   {id}, VALUE, THK-{id}, {}\n", num(*t)));
        }
    }

    out.push_str("*NODE    ; id, x, y, z\n");
    for n in model.nodes() {
        out.push_str(&format!(
            "   {}, {}, {}, {}\n",
            n.id.0 + 1,
            num(n.x),
            num(n.y),
            num(n.z)
        ));
    }

    out.push_str("*ELEMENT    ; id, type, mat, pro, nodes..., beta\n");
    for m in model.members() {
        let truss = m.releases.iter().all(|r| *r);
        let (a, b) = (
            model
                .node(m.node_i)
                .map(|n| [n.x, n.y, n.z])
                .unwrap_or([0.0; 3]),
            model
                .node(m.node_j)
                .map(|n| [n.x, n.y, n.z])
                .unwrap_or([0.0; 3]),
        );
        let dir = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let beta = civil_nx_beta(dir, m.ref_vec).unwrap_or(0.0);
        out.push_str(&format!(
            "   {}, {}, {}, {}, {}, {}, {}\n",
            m.id.0 + 1,
            if truss { "TRUSS" } else { "BEAM" },
            member_mat[&m.id].0,
            member_sec[&m.id].0,
            m.node_i.0 + 1,
            m.node_j.0 + 1,
            num(beta)
        ));
    }
    for p in &model.plates().plates {
        let ns: Vec<String> = (0..4)
            .map(|k| {
                p.nodes
                    .get(k)
                    .map(|n| (n + 1).to_string())
                    .unwrap_or_else(|| "0".into())
            })
            .collect();
        out.push_str(&format!(
            "   {}, PLATE, {}, {}, {}\n",
            p.id + 1,
            plate_mats[&p.id],
            plate_thk[&p.id],
            ns.join(", ")
        ));
    }
    if !model.solids().solids.is_empty() {
        warnings.push(format!(
            "{} solid element(s) not exported (subset has no solid record; MGT calibration pending)",
            model.solids().solids.len()
        ));
    }
    if !model.plates().pressures.is_empty() {
        warnings.push(format!(
            "{} plate pressure load(s) not exported (subset has no pressure record)",
            model.plates().pressures.len()
        ));
    }

    // ── Supports.
    let mut prescribed = 0usize;
    if !model.supports().is_empty() {
        out.push_str("*CONSTRAINT    ; node, mask, group\n");
        for (id, spec) in model.supports() {
            let mask: String = spec
                .dofs()
                .iter()
                .map(|d| match d {
                    Some(v) => {
                        if *v != 0.0 {
                            prescribed += 1;
                        }
                        '1'
                    }
                    None => '0',
                })
                .collect();
            if mask != "000000" {
                out.push_str(&format!("   {}, {mask}, \n", id.0 + 1));
            }
        }
    }
    if prescribed > 0 {
        warnings.push(format!(
            "{prescribed} prescribed support displacement(s) exported as fixed (subset carries no values)"
        ));
    }

    // ── End releases (truss elements already imply full release).
    let released: Vec<&EditMember> = model
        .members()
        .iter()
        .filter(|m| m.releases.iter().any(|r| *r) && !m.releases.iter().all(|r| *r))
        .collect();
    if !released.is_empty() {
        out.push_str("*FRAME-RLS    ; elem, mask, group\n");
        for m in released {
            let mask: String = m
                .releases
                .iter()
                .map(|r| if *r { '1' } else { '0' })
                .collect();
            out.push_str(&format!("   {}, {mask}, \n", m.id.0 + 1));
        }
    }

    // ── Load cases and loads.
    out.push_str("*STLDCASE    ; name, type, description\n");
    for c in model.load_cases() {
        let ty = if c.name.eq_ignore_ascii_case("DL") {
            "DEAD"
        } else {
            "USER"
        };
        out.push_str(&format!("   {}, {ty}, \n", clean_name(&c.name, "CASE")));
    }
    for c in model.load_cases() {
        out.push_str(&format!("*USE-STLD, {}\n", clean_name(&c.name, "CASE")));
        if c.self_weight {
            out.push_str("*SELFWEIGHT    ; gx, gy, gz\n   0, 0, -1\n");
        }
        let nodal = model.nodal_loads_in(c.id);
        if !nodal.is_empty() {
            out.push_str("*CONLOAD    ; node, fx, fy, fz, mx, my, mz, group\n");
            for (id, l) in nodal {
                out.push_str(&format!(
                    "   {}, {}, {}, {}, {}, {}, {}, \n",
                    id.0 + 1,
                    num(l.fx),
                    num(l.fy),
                    num(l.fz),
                    num(l.mx),
                    num(l.my),
                    num(l.mz)
                ));
            }
        }
        let uniform = model.member_uniform_loads_in(c.id);
        let point = model.member_point_loads_in(c.id);
        if !uniform.is_empty() || !point.is_empty() {
            out.push_str("*BEAMLOAD    ; elem, type, dir, x1, x2, p1, p2\n");
            for (id, q) in uniform {
                for (dir, v) in [("LX", q.qx), ("LY", q.qy), ("LZ", q.qz)] {
                    if v != 0.0 {
                        out.push_str(&format!(
                            "   {}, UNILOAD, {dir}, 0, 1, {}, {}\n",
                            id.0 + 1,
                            num(v),
                            num(v)
                        ));
                    }
                }
            }
            for (id, p) in point {
                for (dir, v) in [("LX", p.fx), ("LY", p.fy), ("LZ", p.fz)] {
                    if v != 0.0 {
                        out.push_str(&format!(
                            "   {}, CONLOAD, {dir}, {}, {}, {}, 0\n",
                            id.0 + 1,
                            num(p.xi),
                            num(p.xi),
                            num(v)
                        ));
                    }
                }
            }
        }
    }

    // ── Combinations.
    if !model.combinations().is_empty() {
        out.push_str("*LOADCOMB    ; name, kind, active, type, description / ST, case, factor\n");
        for c in model.combinations() {
            out.push_str(&format!(
                "   {}, GEN, ACTIVE, 0, \n",
                clean_name(&c.name, "COMB")
            ));
            for t in &c.terms {
                let name = model
                    .load_case(t.case)
                    .map(|lc| clean_name(&lc.name, "CASE"))
                    .unwrap_or_else(|| format!("#{}", t.case.0));
                out.push_str(&format!("   ST, {name}, {}\n", num(t.factor)));
            }
        }
    }
    out.push_str("*ENDDATA\n");

    // Data the subset does not carry — say so instead of dropping silently.
    let b = model.boundary();
    let n_boundary = b.point_springs.len()
        + b.general_springs.len()
        + b.elastic_links.len()
        + b.seismic_devices.len()
        + b.rigid_links.len()
        + b.end_offsets.len()
        + b.node_axes.len();
    if n_boundary > 0 {
        warnings.push(format!(
            "{n_boundary} boundary item(s) (springs / links / offsets / node axes) not exported"
        ));
    }
    if !model.tapered_groups().is_empty() {
        warnings.push("tapered section groups exported as plain VALUE sections".into());
    }
    (out, warnings)
}

// ── Parser ─────────────────────────────────────────────────────────────

struct Scales {
    force: f64,  // newtons per file force unit
    length: f64, // metres per file length unit
}

impl Default for Scales {
    fn default() -> Self {
        Scales {
            force: 1.0,
            length: 1.0,
        }
    }
}

fn fields(line: &str) -> Vec<String> {
    let line = line.split(';').next().unwrap_or("");
    line.split(',').map(|f| f.trim().to_string()).collect()
}

fn fnum(f: &[String], i: usize) -> Option<f64> {
    f.get(i).and_then(|s| {
        if s.is_empty() {
            None
        } else {
            s.parse::<f64>().ok().filter(|v| v.is_finite())
        }
    })
}

fn inum(f: &[String], i: usize) -> Option<i64> {
    f.get(i).and_then(|s| s.parse::<i64>().ok())
}

/// Parse MGT/MCT text (subset above) into a fresh model.
///
/// Tolerant: comments, blank lines, mixed-case keywords, unknown
/// sections (skipped + warned).  Malformed records of known sections
/// are errors with line numbers — a half-read model is worse than none.
pub fn import_mgt(text: &str) -> Result<(EditModel, ImportReport), String> {
    let mut report = ImportReport::default();
    let mut scales = Scales::default();
    let mut nodes: Vec<EditNode> = Vec::new();
    let mut materials: Vec<MaterialProp> = Vec::new();
    let mut sections: Vec<SectionProp> = Vec::new();
    let mut thicknesses: HashMap<u32, f64> = HashMap::new();
    // Raw element records, resolved after all sections are read (MGT
    // files are not guaranteed to order sections as we export them).
    struct RawElem {
        id: u32,
        kind: String,
        mat: u32,
        pro: u32,
        nodes: Vec<u32>,
        beta: f64,
        line: usize,
    }
    let mut elems: Vec<RawElem> = Vec::new();
    let mut supports: Vec<(NodeId, SupportSpec)> = Vec::new();
    let mut releases: HashMap<u32, [bool; 6]> = HashMap::new();
    let mut cases: Vec<EditLoadCase> = Vec::new();
    let mut case_by_name: HashMap<String, LoadCaseId> = HashMap::new();
    let mut nodal: Vec<(NodeId, NodalLoadSpec, LoadCaseId)> = Vec::new();
    let mut uniform: Vec<(MemberId, MemberUniformLoad3D, LoadCaseId)> = Vec::new();
    let mut point: Vec<(MemberId, MemberPointLoad3D, LoadCaseId)> = Vec::new();
    let mut combos: Vec<EditLoadCombination> = Vec::new();
    let mut current_case: Option<LoadCaseId> = None;
    let mut section = String::new();
    let mut pending_section: Option<(u32, String)> = None; // (id, name) awaiting values
    let mut pending_combo: Option<usize> = None; // index into combos
    let mut unknown_sections: Vec<String> = Vec::new();

    let ensure_case = |name: &str,
                       cases: &mut Vec<EditLoadCase>,
                       by_name: &mut HashMap<String, LoadCaseId>|
     -> LoadCaseId {
        let key = name.to_ascii_uppercase();
        if let Some(id) = by_name.get(&key) {
            return *id;
        }
        let id = LoadCaseId(cases.len() as u32);
        cases.push(EditLoadCase {
            id,
            name: name.to_string(),
            self_weight: false,
        });
        by_name.insert(key, id);
        id
    };

    for (ln, raw) in text.lines().enumerate() {
        let line_no = ln + 1;
        let trimmed = raw.split(';').next().unwrap_or("").trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix('*') {
            let (kw, arg) = match rest.split_once(',') {
                Some((k, a)) => (k.trim().to_ascii_uppercase(), a.trim().to_string()),
                None => (rest.trim().to_ascii_uppercase(), String::new()),
            };
            section = kw.clone();
            pending_section = None;
            if kw != "LOADCOMB" {
                pending_combo = None;
            }
            match kw.as_str() {
                "USE-STLD" => {
                    let name = if arg.is_empty() { "DL" } else { &arg };
                    current_case = Some(ensure_case(name, &mut cases, &mut case_by_name));
                }
                "VERSION" | "UNIT" | "NODE" | "MATERIAL" | "SECTION" | "THICKNESS" | "ELEMENT"
                | "CONSTRAINT" | "FRAME-RLS" | "STLDCASE" | "SELFWEIGHT" | "CONLOAD"
                | "BEAMLOAD" | "LOADCOMB" | "ENDDATA" => {}
                _ => {
                    if !unknown_sections.contains(&kw) {
                        unknown_sections.push(kw);
                    }
                }
            }
            continue;
        }
        let f = fields(raw);
        let err = |what: &str| format!("line {line_no}: malformed {what} record: {}", raw.trim());
        match section.as_str() {
            "VERSION" | "ENDDATA" => {}
            "UNIT" => {
                let force = f
                    .first()
                    .map(|s| s.to_ascii_uppercase())
                    .unwrap_or_default();
                scales.force = match force.as_str() {
                    "N" => 1.0,
                    "KN" => 1.0e3,
                    "KGF" => 9.806_65,
                    "TONF" | "TF" => 9_806.65,
                    other => {
                        report
                            .warnings
                            .push(format!("unknown force unit '{other}', read as N"));
                        1.0
                    }
                };
                let length = f.get(1).map(|s| s.to_ascii_uppercase()).unwrap_or_default();
                scales.length = match length.as_str() {
                    "M" => 1.0,
                    "CM" => 0.01,
                    "MM" => 0.001,
                    other => {
                        report
                            .warnings
                            .push(format!("unknown length unit '{other}', read as m"));
                        1.0
                    }
                };
            }
            "NODE" => {
                let id = inum(&f, 0).ok_or_else(|| err("*NODE"))?;
                let (x, y, z) = (
                    fnum(&f, 1).ok_or_else(|| err("*NODE"))?,
                    fnum(&f, 2).ok_or_else(|| err("*NODE"))?,
                    fnum(&f, 3).unwrap_or(0.0),
                );
                if id < 0 {
                    return Err(err("*NODE (negative id)"));
                }
                nodes.push(EditNode {
                    id: NodeId(id as u32),
                    x: x * scales.length,
                    y: y * scales.length,
                    z: z * scales.length,
                });
            }
            "MATERIAL" => {
                let id = inum(&f, 0).ok_or_else(|| err("*MATERIAL"))?;
                let ty = f.get(1).map(|s| s.to_ascii_uppercase()).unwrap_or_default();
                let name = f.get(2).cloned().unwrap_or_else(|| format!("MAT-{id}"));
                let kind = match ty.as_str() {
                    "STEEL" => MaterialType::Steel,
                    "CONC" | "CONCRETE" => MaterialType::Concrete,
                    _ => MaterialType::User,
                };
                let stress = scales.force / (scales.length * scales.length);
                let mut e = fnum(&f, 3).unwrap_or(0.0) * stress;
                let nu = fnum(&f, 4).unwrap_or(0.3);
                let alpha = fnum(&f, 5).unwrap_or(1.2e-5);
                let density = fnum(&f, 6).unwrap_or(7850.0);
                let mut g = fnum(&f, 7).unwrap_or(0.0) * stress;
                let strength = fnum(&f, 8).unwrap_or(0.0) * stress;
                if e <= 0.0 {
                    // Real Civil DB materials carry no E in the record;
                    // resolve the grade name against our material DB.
                    match MATERIAL_DB
                        .iter()
                        .find(|r| r.grade.eq_ignore_ascii_case(name.trim()))
                    {
                        Some(row) => {
                            e = row.e;
                            g = row.g();
                            report.warnings.push(format!(
                                "material '{name}': E from database row {} {}",
                                row.standard, row.grade
                            ));
                        }
                        None => {
                            return Err(format!(
                                "line {line_no}: material '{name}' has no E and no database grade match"
                            ));
                        }
                    }
                }
                if g <= 0.0 {
                    g = e / (2.0 * (1.0 + nu));
                }
                materials.push(MaterialProp {
                    id: MaterialId(id as u32),
                    name,
                    kind,
                    standard: "User".into(),
                    grade: String::new(),
                    e,
                    nu,
                    g,
                    density,
                    alpha,
                    strength,
                    time_dependent: None,
                });
            }
            "SECTION" => {
                if let Some((id, name)) = pending_section.take() {
                    let l2 = scales.length.powi(2);
                    let l4 = scales.length.powi(4);
                    let v = ValueSection {
                        area: fnum(&f, 0).ok_or_else(|| err("*SECTION values"))? * l2,
                        asy: fnum(&f, 1).unwrap_or(0.0) * l2,
                        asz: fnum(&f, 2).unwrap_or(0.0) * l2,
                        j: fnum(&f, 3).ok_or_else(|| err("*SECTION values"))? * l4,
                        iy: fnum(&f, 4).ok_or_else(|| err("*SECTION values"))? * l4,
                        iz: fnum(&f, 5).ok_or_else(|| err("*SECTION values"))? * l4,
                        depth: fnum(&f, 6).unwrap_or(0.0) * scales.length,
                        width: fnum(&f, 7).unwrap_or(0.0) * scales.length,
                    };
                    let mut prop =
                        SectionProp::new(SectionId(id), &name, SectionShape::Value(v.clone()))
                            .map_err(|e| format!("line {line_no}: section '{name}': {e}"))?;
                    // Keep the file's exact values (compute() may derive
                    // depth/width placeholders for VALUE sections).
                    prop.values.area = v.area;
                    prop.values.iy = v.iy;
                    prop.values.iz = v.iz;
                    prop.values.j = v.j;
                    prop.values.asy = v.asy;
                    prop.values.asz = v.asz;
                    if v.depth > 0.0 {
                        prop.values.depth = v.depth;
                    }
                    if v.width > 0.0 {
                        prop.values.width = v.width;
                    }
                    sections.push(prop);
                } else {
                    let id = inum(&f, 0).ok_or_else(|| err("*SECTION"))?;
                    let name = f.get(2).cloned().unwrap_or_else(|| format!("SEC-{id}"));
                    pending_section = Some((id as u32, name));
                }
            }
            "THICKNESS" => {
                let id = inum(&f, 0).ok_or_else(|| err("*THICKNESS"))?;
                let t = fnum(&f, 3)
                    .or_else(|| fnum(&f, 2))
                    .ok_or_else(|| err("*THICKNESS"))?;
                thicknesses.insert(id as u32, t * scales.length);
            }
            "ELEMENT" => {
                let id = inum(&f, 0).ok_or_else(|| err("*ELEMENT"))?;
                let kind = f.get(1).map(|s| s.to_ascii_uppercase()).unwrap_or_default();
                let mat = inum(&f, 2).unwrap_or(0) as u32;
                let pro = inum(&f, 3).unwrap_or(0) as u32;
                let ns: Vec<u32> = (4..8)
                    .filter_map(|i| inum(&f, i))
                    .filter(|n| *n > 0)
                    .map(|n| n as u32)
                    .collect();
                let beta = if kind == "PLATE" {
                    0.0
                } else {
                    fnum(&f, 6).unwrap_or(0.0)
                };
                elems.push(RawElem {
                    id: id as u32,
                    kind,
                    mat,
                    pro,
                    nodes: ns,
                    beta,
                    line: line_no,
                });
            }
            "CONSTRAINT" => {
                let node = inum(&f, 0).ok_or_else(|| err("*CONSTRAINT"))?;
                let mask = f.get(1).cloned().unwrap_or_default();
                let mut dofs = [None; 6];
                for (i, c) in mask.chars().take(6).enumerate() {
                    if c == '1' {
                        dofs[i] = Some(0.0);
                    }
                }
                supports.push((NodeId(node as u32), SupportSpec::custom(dofs)));
            }
            "FRAME-RLS" => {
                let elem = inum(&f, 0).ok_or_else(|| err("*FRAME-RLS"))?;
                let mask = f.get(1).cloned().unwrap_or_default();
                let mut rel = [false; 6];
                for (i, c) in mask.chars().take(6).enumerate() {
                    rel[i] = c == '1';
                }
                releases.insert(elem as u32, rel);
            }
            "STLDCASE" => {
                let name = f.first().cloned().unwrap_or_default();
                if !name.is_empty() {
                    ensure_case(&name, &mut cases, &mut case_by_name);
                }
            }
            "SELFWEIGHT" => {
                let gz = fnum(&f, 2).unwrap_or(-1.0);
                let case = match current_case {
                    Some(c) => c,
                    None => ensure_case("DL", &mut cases, &mut case_by_name),
                };
                if gz < 0.0 {
                    if let Some(c) = cases.iter_mut().find(|c| c.id == case) {
                        c.self_weight = true;
                    }
                } else {
                    report
                        .warnings
                        .push("self weight with gz >= 0 ignored (only -Z supported)".into());
                }
            }
            "CONLOAD" => {
                let node = inum(&f, 0).ok_or_else(|| err("*CONLOAD"))?;
                let case = match current_case {
                    Some(c) => c,
                    None => ensure_case("DL", &mut cases, &mut case_by_name),
                };
                let fv = scales.force;
                let mv = scales.force * scales.length;
                nodal.push((
                    NodeId(node as u32),
                    NodalLoadSpec::new(
                        fnum(&f, 1).unwrap_or(0.0) * fv,
                        fnum(&f, 2).unwrap_or(0.0) * fv,
                        fnum(&f, 3).unwrap_or(0.0) * fv,
                        fnum(&f, 4).unwrap_or(0.0) * mv,
                        fnum(&f, 5).unwrap_or(0.0) * mv,
                        fnum(&f, 6).unwrap_or(0.0) * mv,
                    ),
                    case,
                ));
            }
            "BEAMLOAD" => {
                let elem = inum(&f, 0).ok_or_else(|| err("*BEAMLOAD"))? as u32;
                let ty = f.get(1).map(|s| s.to_ascii_uppercase()).unwrap_or_default();
                let dir = f.get(2).map(|s| s.to_ascii_uppercase()).unwrap_or_default();
                let case = match current_case {
                    Some(c) => c,
                    None => ensure_case("DL", &mut cases, &mut case_by_name),
                };
                let axis = match dir.as_str() {
                    "LX" | "GX" => 0,
                    "LY" | "GY" => 1,
                    _ => 2,
                };
                if dir.starts_with('G') {
                    report.warnings.push(format!(
                        "line {line_no}: global-direction beam load read as local (partial)"
                    ));
                }
                match ty.as_str() {
                    "UNILOAD" | "UNIMOMENT" => {
                        let q = fnum(&f, 5).unwrap_or(0.0) * scales.force / scales.length;
                        // Merge into an existing uniform load of this
                        // element+case (one record per direction).
                        let entry = uniform
                            .iter_mut()
                            .find(|(m, _, c)| m.0 == elem && *c == case);
                        let load = match entry {
                            Some((_, l, _)) => l,
                            None => {
                                uniform.push((MemberId(elem), MemberUniformLoad3D::zero(), case));
                                &mut uniform.last_mut().unwrap().1
                            }
                        };
                        match axis {
                            0 => load.qx += q,
                            1 => load.qy += q,
                            _ => load.qz += q,
                        }
                    }
                    "CONLOAD" | "CONMOMENT" => {
                        let xi = fnum(&f, 3).unwrap_or(0.5).clamp(0.0, 1.0);
                        let p = fnum(&f, 5).unwrap_or(0.0) * scales.force;
                        let mut load = MemberPointLoad3D::new(xi, 0.0, 0.0, 0.0);
                        match axis {
                            0 => load.fx = p,
                            1 => load.fy = p,
                            _ => load.fz = p,
                        }
                        // Merge same-position point loads.
                        if let Some((_, l, _)) = point
                            .iter_mut()
                            .find(|(m, l, c)| m.0 == elem && *c == case && l.xi == xi)
                        {
                            l.fx += load.fx;
                            l.fy += load.fy;
                            l.fz += load.fz;
                        } else {
                            point.push((MemberId(elem), load, case));
                        }
                    }
                    other => {
                        report.warnings.push(format!(
                            "line {line_no}: beam load type '{other}' skipped (subset: UNILOAD/CONLOAD)"
                        ));
                    }
                }
            }
            "LOADCOMB" => {
                let first = f
                    .first()
                    .map(|s| s.to_ascii_uppercase())
                    .unwrap_or_default();
                if first == "ST" || first == "CB" || first == "RS" || first == "MV" {
                    let name = f.get(1).cloned().unwrap_or_default();
                    let factor = fnum(&f, 2).unwrap_or(1.0);
                    match pending_combo {
                        Some(idx) => {
                            let case = ensure_case(&name, &mut cases, &mut case_by_name);
                            combos[idx].terms.push(ComboTerm { case, factor });
                        }
                        None => {
                            report.warnings.push(format!(
                                "line {line_no}: combination term without a *LOADCOMB header, skipped"
                            ));
                        }
                    }
                } else {
                    let name = f.first().cloned().unwrap_or_else(|| "COMB".into());
                    combos.push(EditLoadCombination {
                        id: LoadCaseId(combos.len() as u32),
                        name,
                        terms: Vec::new(),
                    });
                    pending_combo = Some(combos.len() - 1);
                }
            }
            _ => {} // unknown section: skipped, warned once below
        }
    }
    for kw in unknown_sections {
        report.warnings.push(format!(
            "section *{kw} not in the supported subset, skipped"
        ));
    }
    if nodes.is_empty() {
        return Err("no *NODE records found".into());
    }
    if cases.is_empty() {
        ensure_case("DL", &mut cases, &mut case_by_name);
    }

    // Later records win on duplicate ids (the MCT shell appends
    // commands to an exported model and re-imports).
    let mut seen = std::collections::HashSet::new();
    nodes.reverse();
    nodes.retain(|n| seen.insert(n.id.0));
    nodes.reverse();
    let mut sup_seen = std::collections::HashSet::new();
    supports.reverse();
    supports.retain(|(id, _)| sup_seen.insert(id.0));
    supports.reverse();
    let mut load_seen = std::collections::HashSet::new();
    nodal.reverse();
    nodal.retain(|(id, _, c)| load_seen.insert((id.0, c.0)));
    nodal.reverse();

    // ── Resolve elements against materials / sections / nodes.
    let node_by_id: HashMap<u32, &EditNode> = nodes.iter().map(|n| (n.id.0, n)).collect();
    let mut members: Vec<EditMember> = Vec::new();
    let mut plates: Vec<EditPlate> = Vec::new();
    for e in &elems {
        match e.kind.as_str() {
            "BEAM" | "TRUSS" | "TENSTR" | "COMPTR" => {
                if e.nodes.len() < 2 {
                    return Err(format!("line {}: element {} needs 2 nodes", e.line, e.id));
                }
                let (ni, nj) = (e.nodes[0], e.nodes[1]);
                let (a, b) = match (node_by_id.get(&ni), node_by_id.get(&nj)) {
                    (Some(a), Some(b)) => (*a, *b),
                    _ => {
                        return Err(format!(
                            "line {}: element {} references unknown node",
                            e.line, e.id
                        ));
                    }
                };
                let mat = materials.iter().find(|m| m.id.0 == e.mat);
                let sec = sections.iter().find(|s| s.id.0 == e.pro);
                let (e_mod, g_mod, density) = match mat {
                    Some(m) => (m.e, m.g, m.density),
                    None => {
                        report.warnings.push(format!(
                            "element {}: material {} not defined, steel defaults used",
                            e.id, e.mat
                        ));
                        (206.0e9, 79.0e9, 7850.0)
                    }
                };
                let (area, iy, iz, j, asy, asz) = match sec {
                    Some(s) => (
                        s.values.area,
                        s.values.iy,
                        s.values.iz,
                        s.values.j,
                        s.values.asy,
                        s.values.asz,
                    ),
                    None => {
                        return Err(format!(
                            "line {}: element {} references undefined section {}",
                            e.line, e.id, e.pro
                        ));
                    }
                };
                let section = FrameSection3D::new(e_mod, g_mod, area, iy, iz, j)
                    .and_then(|s| s.with_shear_areas(asy, asz))
                    .map_err(|err| format!("line {}: element {}: {err:?}", e.line, e.id))?;
                let dir = [b.x - a.x, b.y - a.y, b.z - a.z];
                let ref_vec = civil_nx_ref_vec(dir, e.beta).unwrap_or([0.0, 0.0, 1.0]);
                let rel = if e.kind == "BEAM" {
                    releases.get(&e.id).copied().unwrap_or([false; 6])
                } else {
                    [true; 6]
                };
                members.push(EditMember {
                    id: MemberId(e.id),
                    node_i: NodeId(ni),
                    node_j: NodeId(nj),
                    ref_vec,
                    section,
                    density,
                    releases: rel,
                    material: mat.map(|m| m.id),
                    section_id: sec.map(|s| s.id),
                });
            }
            "PLATE" | "WALL" => {
                if e.nodes.len() < 3 {
                    return Err(format!("line {}: plate {} needs 3-4 nodes", e.line, e.id));
                }
                let thickness = thicknesses.get(&e.pro).copied().unwrap_or_else(|| {
                    report.warnings.push(format!(
                        "plate {}: thickness {} not defined, 0.2 m used",
                        e.id, e.pro
                    ));
                    0.2
                });
                plates.push(EditPlate {
                    id: e.id,
                    nodes: e.nodes.clone(),
                    thickness,
                    material: (e.mat != 0).then_some(e.mat),
                    kind: Default::default(),
                });
            }
            other => {
                report.warnings.push(format!(
                    "line {}: element type '{other}' skipped (subset: BEAM/TRUSS/PLATE)",
                    e.line
                ));
            }
        }
    }

    report.nodes = nodes.len();
    report.members = members.len();
    report.plates = plates.len();
    report.materials = materials.len();
    report.sections = sections.len();
    report.load_cases = cases.len();
    report.combinations = combos.len();

    let next_node = nodes.iter().map(|n| n.id.0).max().unwrap_or(0) + 1;
    let next_member = members
        .iter()
        .map(|m| m.id.0)
        .chain(plates.iter().map(|p| p.id))
        .max()
        .unwrap_or(0)
        + 1;
    let active = cases.first().map(|c| c.id).unwrap_or(LoadCaseId(0));
    let mut model = EditModel::from_parts(
        nodes,
        members,
        supports,
        cases.clone(),
        combos,
        active,
        nodal,
        uniform,
        point,
        cases.len() as u32,
        report.combinations as u32,
        next_node,
        next_member,
    );
    model.set_property_parts(materials, sections, Vec::new());
    let next_plate = plates.iter().map(|p| p.id).max().unwrap_or(0) + 1;
    model.set_plates_parts(PlateData {
        plates,
        pressures: Vec::new(),
        next_id: next_plate,
    });
    Ok((model, report))
}

/// Merge `src` into `dst`: every entity is renumbered above the current
/// maxima, load cases / combinations are appended (renamed on clash).
/// Returns the report of what was added.  Used by *Import › Merge* and
/// the MCT shell's merge mode; the caller commits it as one undo step.
pub fn merge_models(dst: &mut EditModel, src: &EditModel) -> ImportReport {
    let mut report = ImportReport::default();
    // Node / member offsets.
    let node_off = dst
        .nodes()
        .iter()
        .map(|n| n.id.0)
        .max()
        .map_or(0, |m| m + 1);
    let member_off = dst
        .members()
        .iter()
        .map(|m| m.id.0)
        .chain(dst.plates().plates.iter().map(|p| p.id))
        .max()
        .map_or(0, |m| m + 1);
    let mat_off = dst.materials().iter().map(|m| m.id.0).max().unwrap_or(0);
    let sec_off = dst.sections().iter().map(|s| s.id.0).max().unwrap_or(0);
    let plate_off = member_off;

    let mut merged = dst.clone();
    // Rebuild through from_parts with combined vectors.
    let mut nodes: Vec<EditNode> = merged.nodes().to_vec();
    for n in src.nodes() {
        nodes.push(EditNode {
            id: NodeId(n.id.0 + node_off),
            ..*n
        });
    }
    let mut members: Vec<EditMember> = merged.members().to_vec();
    for m in src.members() {
        let mut m = m.clone();
        m.id = MemberId(m.id.0 + member_off);
        m.node_i = NodeId(m.node_i.0 + node_off);
        m.node_j = NodeId(m.node_j.0 + node_off);
        m.material = m.material.map(|id| MaterialId(id.0 + mat_off));
        m.section_id = m.section_id.map(|id| SectionId(id.0 + sec_off));
        members.push(m);
    }
    let mut supports: Vec<(NodeId, SupportSpec)> = merged.supports().to_vec();
    for (id, spec) in src.supports() {
        supports.push((NodeId(id.0 + node_off), *spec));
    }
    // Load cases: append with fresh ids, rename on name clash.
    let mut cases: Vec<EditLoadCase> = merged.load_cases().to_vec();
    let mut case_map: HashMap<u32, LoadCaseId> = HashMap::new();
    for c in src.load_cases() {
        let id = LoadCaseId(cases.iter().map(|x| x.id.0).max().unwrap_or(0) + 1);
        let mut name = c.name.clone();
        if cases.iter().any(|x| x.name.eq_ignore_ascii_case(&name)) {
            name = format!("{name}-IMP{}", id.0);
        }
        case_map.insert(c.id.0, id);
        cases.push(EditLoadCase {
            id,
            name,
            self_weight: c.self_weight,
        });
    }
    let mut combos: Vec<EditLoadCombination> = merged.combinations().to_vec();
    for c in src.combinations() {
        let id = LoadCaseId(combos.iter().map(|x| x.id.0).max().map_or(0, |m| m + 1));
        combos.push(EditLoadCombination {
            id,
            name: c.name.clone(),
            terms: c
                .terms
                .iter()
                .filter_map(|t| {
                    case_map.get(&t.case.0).map(|case| ComboTerm {
                        case: *case,
                        factor: t.factor,
                    })
                })
                .collect(),
        });
    }
    let mut nodal: Vec<(NodeId, NodalLoadSpec, LoadCaseId)> = merged.nodal_loads_all().to_vec();
    for (id, l, c) in src.nodal_loads_all() {
        if let Some(case) = case_map.get(&c.0) {
            nodal.push((NodeId(id.0 + node_off), *l, *case));
        }
    }
    let mut uniform: Vec<(MemberId, MemberUniformLoad3D, LoadCaseId)> =
        merged.member_uniform_loads_all().to_vec();
    for (id, l, c) in src.member_uniform_loads_all() {
        if let Some(case) = case_map.get(&c.0) {
            uniform.push((MemberId(id.0 + member_off), *l, *case));
        }
    }
    let mut point: Vec<(MemberId, MemberPointLoad3D, LoadCaseId)> =
        merged.member_point_loads_all().to_vec();
    for (id, l, c) in src.member_point_loads_all() {
        if let Some(case) = case_map.get(&c.0) {
            point.push((MemberId(id.0 + member_off), *l, *case));
        }
    }
    let active = merged.active_case();
    let settings = *merged.settings();
    let boundary = merged.boundary().clone();
    let loads = merged.loads().clone();
    let mut plates = merged.plates().clone();
    for p in &src.plates().plates {
        let mut p = p.clone();
        p.id += plate_off;
        p.nodes.iter_mut().for_each(|n| *n += node_off);
        p.material = p.material.map(|id| id + mat_off);
        plates.plates.push(p);
    }
    plates.next_id = plates.plates.iter().map(|p| p.id).max().unwrap_or(0) + 1;
    let mut materials: Vec<MaterialProp> = merged.materials().to_vec();
    for m in src.materials() {
        let mut m = m.clone();
        m.id = MaterialId(m.id.0 + mat_off);
        materials.push(m);
    }
    let mut sections: Vec<SectionProp> = merged.sections().to_vec();
    for s in src.sections() {
        let mut s = s.clone();
        s.id = SectionId(s.id.0 + sec_off);
        sections.push(s);
    }
    let tapered = merged.tapered_groups().to_vec();
    let next_node = nodes.iter().map(|n| n.id.0).max().unwrap_or(0) + 1;
    let next_member = members.iter().map(|m| m.id.0).max().unwrap_or(0) + 1;
    let next_case = cases.iter().map(|c| c.id.0).max().unwrap_or(0) + 1;
    let next_combo = combos.iter().map(|c| c.id.0).max().map_or(0, |m| m + 1);
    let n_combos = combos.len();
    merged = EditModel::from_parts(
        nodes,
        members,
        supports,
        cases,
        combos,
        active,
        nodal,
        uniform,
        point,
        next_case,
        next_combo,
        next_node,
        next_member,
    );
    merged.set_settings(settings);
    merged.set_property_parts(materials, sections, tapered);
    merged.set_boundary_parts(boundary);
    merged.set_loads_parts(loads);
    merged.set_plates_parts(plates);
    merged.ensure_revision_at_least(dst.revision() + 1);
    report.nodes = src.n_nodes();
    report.members = src.n_members();
    report.plates = src.plates().plates.len();
    report.materials = src.materials().len();
    report.sections = src.sections().len();
    report.load_cases = src.load_cases().len();
    report.combinations = n_combos - dst.combinations().len();
    *dst = merged;
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::PresetModel;

    fn sorted_coords(m: &EditModel) -> Vec<(i64, i64, i64)> {
        let mut v: Vec<_> = m
            .nodes()
            .iter()
            .map(|n| {
                (
                    (n.x * 1e9).round() as i64,
                    (n.y * 1e9).round() as i64,
                    (n.z * 1e9).round() as i64,
                )
            })
            .collect();
        v.sort();
        v
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0)
    }

    #[test]
    fn portal_round_trip() {
        let model = PresetModel::Portal.build_edit();
        let (text, warnings) = export_mgt(&model);
        assert!(warnings.is_empty(), "{warnings:?}");
        let (back, report) = import_mgt(&text).unwrap();
        assert_eq!(report.nodes, model.n_nodes());
        assert_eq!(report.members, model.n_members());
        assert_eq!(sorted_coords(&back), sorted_coords(&model));
        // Member section values survive.
        let mut a: Vec<_> = model
            .members()
            .iter()
            .map(|m| (m.section.area(), m.section.iy(), m.section.E()))
            .collect();
        let mut b: Vec<_> = back
            .members()
            .iter()
            .map(|m| (m.section.area(), m.section.iy(), m.section.E()))
            .collect();
        a.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
        b.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
        for (x, y) in a.iter().zip(&b) {
            assert!(close(x.0, y.0) && close(x.1, y.1) && close(x.2, y.2));
        }
        assert_eq!(back.supports().len(), model.supports().len());
        assert_eq!(back.load_cases().len(), model.load_cases().len());
        let loads: f64 = back
            .nodal_loads_all()
            .iter()
            .map(|(_, l, _)| l.fx + l.fz)
            .sum();
        let loads0: f64 = model
            .nodal_loads_all()
            .iter()
            .map(|(_, l, _)| l.fx + l.fz)
            .sum();
        assert!(close(loads, loads0), "{loads} vs {loads0}");
    }

    #[test]
    fn synthetic_round_trip_with_everything() {
        // Two cases, self weight, uniform + point loads, combination,
        // releases, a plate, beta angle, linked material/section.
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(6.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(6.0, 4.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 4.0, 3.0).unwrap();
        let beam = m.add_member(n0, n1).unwrap();
        let col = m.add_member(n1, n2).unwrap();
        let diag = m.add_member(n2, n3).unwrap();
        m.fix_node(n0).unwrap();
        m.set_support(
            n1,
            SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), None, None, None]),
        )
        .unwrap();
        m.set_member_releases(beam, [false, true, true, false, false, false])
            .unwrap();
        m.set_member_releases(diag, [true; 6]).unwrap(); // -> TRUSS
        let ll = m.add_load_case("LL").unwrap();
        m.set_case_self_weight(LoadCaseId(0), true).unwrap();
        m.set_nodal_load(
            n3,
            NodalLoadSpec::new(1000.0, 0.0, -2000.0, 0.0, 300.0, 0.0),
        )
        .unwrap();
        m.set_member_uniform_load(beam, MemberUniformLoad3D::new(0.0, 0.0, -5000.0))
            .unwrap();
        m.set_active_case(ll).unwrap();
        m.add_member_point_load(beam, MemberPointLoad3D::new(0.25, 0.0, 0.0, -9000.0))
            .unwrap();
        let combo = m.add_load_combination("ULS1").unwrap();
        m.set_combination_terms(
            combo,
            vec![
                ComboTerm {
                    case: LoadCaseId(0),
                    factor: 1.35,
                },
                ComboTerm {
                    case: ll,
                    factor: 1.5,
                },
            ],
        )
        .unwrap();
        // Plate on the four nodes.
        let mut plates = m.plates().clone();
        plates.plates.push(EditPlate {
            id: 7,
            nodes: vec![n0.0, n1.0, n2.0, n3.0],
            thickness: 0.25,
            material: None,
            kind: Default::default(),
        });
        plates.next_id = 8;
        m.set_plates(plates).unwrap();
        let _ = col;

        let (text, warnings) = export_mgt(&m);
        assert!(warnings.is_empty(), "{warnings:?}\n{text}");
        let (back, report) = import_mgt(&text).unwrap();
        assert_eq!(report.nodes, 4);
        assert_eq!(report.members, 3);
        assert_eq!(report.plates, 1);
        assert_eq!(report.load_cases, 2);
        assert_eq!(report.combinations, 1);
        assert!(back.load_cases()[0].self_weight);
        assert_eq!(back.combinations()[0].terms.len(), 2);
        assert!(close(back.combinations()[0].terms[0].factor, 1.35));
        assert!(close(back.combinations()[0].terms[1].factor, 1.5));
        // Truss member keeps full releases; beam keeps partial releases.
        let truss = back
            .members()
            .iter()
            .find(|x| x.releases.iter().all(|r| *r))
            .expect("truss member");
        assert_eq!(truss.node_i.0, n2.0 + 1);
        assert!(
            back.members()
                .iter()
                .any(|x| x.releases == [false, true, true, false, false, false])
        );
        // Loads: uniform qz and point fz at xi=0.25.
        assert!(
            back.member_uniform_loads_all()
                .iter()
                .any(|(_, q, _)| close(q.qz, -5000.0))
        );
        assert!(
            back.member_point_loads_all()
                .iter()
                .any(|(_, p, _)| close(p.xi, 0.25) && close(p.fz, -9000.0))
        );
        assert!(close(back.plates().plates[0].thickness, 0.25));
        // Second export is stable (idempotent dialect).
        let (text2, _) = export_mgt(&back);
        let (back2, _) = import_mgt(&text2).unwrap();
        assert_eq!(sorted_coords(&back2), sorted_coords(&back));
        assert_eq!(back2.n_members(), 3);
    }

    #[test]
    fn parser_tolerance_and_units() {
        let text = "\
; a comment
*unit
   kn, mm, kj, c
*Node
   1, 0, 0, 0
   2, 4000, 0, 3000   ; inline comment
*material
   1, steel, Q355, 0, 0.3, 0, 7850, 0, 0
*section
   1, value, SEC1
   10000, 0, 0, 1e6, 2e8, 1e8, 300, 200
*element
   1, beam, 1, 1, 1, 2, 0
*constraint
   1, 111111,
*stldcase
   DL, DEAD,
*use-stld, DL
*conload
   2, 10, 0, -20, 0, 0, 0,
*unknown-section
   1, 2, 3
";
        let (m, report) = import_mgt(text).unwrap();
        assert_eq!(report.nodes, 2);
        let n2 = m.node(NodeId(2)).unwrap();
        assert!(close(n2.x, 4.0) && close(n2.z, 3.0));
        let member = &m.members()[0];
        assert!(close(member.section.area(), 0.01));
        assert!(close(member.section.iy(), 2e-4));
        assert!(close(member.section.E(), 206.0e9)); // Q355 from DB
        let load = &m.nodal_loads_all()[0].1;
        assert!(close(load.fx, 10_000.0) && close(load.fz, -20_000.0));
        assert!(
            report
                .warnings
                .iter()
                .any(|w| w.contains("UNKNOWN-SECTION"))
        );
    }

    #[test]
    fn malformed_input_errors() {
        assert!(import_mgt("*NODE\n  x, 0, 0, 0\n").is_err());
        assert!(import_mgt("*ELEMENT\n 1, BEAM, 1, 1, 1, 2, 0\n").is_err()); // no nodes
        let bad_sec = "*NODE\n1,0,0,0\n2,1,0,0\n*MATERIAL\n1,USER,M,2e11,0.3,1e-5,7850,8e10,0\n*ELEMENT\n1,BEAM,1,9,1,2,0\n";
        assert!(import_mgt(bad_sec).is_err());
    }

    #[test]
    fn shell_append_overrides_support_and_load() {
        // MCT shell semantics: export, append commands, re-import.
        let model = PresetModel::Portal.build_edit();
        let (mut text, _) = export_mgt(&model);
        text.push_str(
            "*CONSTRAINT\n   1, 000000, \n*USE-STLD, DL\n*CONLOAD\n   2, 12345, 0, 0, 0, 0, 0, \n",
        );
        let (back, _) = import_mgt(&text).unwrap();
        // Node 1 (file id) support cleared by the later record.
        assert!(back.support(NodeId(1)).is_none() || back.support(NodeId(1)).unwrap().is_free());
        assert!(
            back.nodal_loads_all()
                .iter()
                .any(|(id, l, _)| id.0 == 2 && close(l.fx, 12345.0))
        );
    }

    #[test]
    fn merge_renumbers_and_appends() {
        let mut dst = PresetModel::Portal.build_edit();
        let (n0, m0, c0) = (dst.n_nodes(), dst.n_members(), dst.load_cases().len());
        let src = PresetModel::Portal.build_edit();
        let report = merge_models(&mut dst, &src);
        assert_eq!(dst.n_nodes(), n0 * 2);
        assert_eq!(dst.n_members(), m0 * 2);
        assert_eq!(dst.load_cases().len(), c0 * 2);
        assert_eq!(report.nodes, n0);
        // No duplicate node/member ids.
        let mut ids: Vec<u32> = dst.nodes().iter().map(|n| n.id.0).collect();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), dst.n_nodes());
        let mut mids: Vec<u32> = dst.members().iter().map(|m| m.id.0).collect();
        mids.sort();
        mids.dedup();
        assert_eq!(mids.len(), dst.n_members());
        // Renamed duplicate case.
        assert!(dst.load_cases().iter().any(|c| c.name.contains("IMP")));
    }
}
