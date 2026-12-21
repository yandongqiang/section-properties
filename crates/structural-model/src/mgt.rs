//! MIDAS Civil **MGT / MCT text command** interchange and Civil NX
//! **JSON (DBG)** import, shared by *File › Import / Export* and the
//! *MCT Command Shell*.
//!
//! # Calibration status (PP4b, 2026-12-21)
//!
//! The importer is calibrated against a real **Civil NX 9.6.5** sample
//! (one model exported as both `.mct`, GBK-encoded, KN/M, 39 sections,
//! and `.json` with a `DBG` wrapper of 211 keys; the sample itself is
//! not in the repo, tests use synthetic fixtures mirroring its record
//! shapes).  Real-format records now read: `*MATERIAL` DATA1 type 1
//! (standard/DB grade, `ELAST` last) and type 2 (E/ν/α/density),
//! `*SECTION` `DBUSER`/`DB` database names (`HW 100x100x6/8`,
//! `C 10.0`, `P 50x3` pipe) resolved against the crate section tables,
//! real `*THICKNESS`, `*ELEMENT` node extraction by kind (angle/sub
//! fields are not nodes), space-separated `*CONSTRAINT` node lists,
//! two-line `*FRAME-RLS` (`FLAG_I`/`FLAG_J`), real `*BEAMLOAD`
//! (`D1,P1,D2,P2` pairs) and `*PRESSURE`, `NAME=` `*LOADCOMB` headers
//! with several `ST,name,factor` triples per line, and GBK/UTF-8
//! auto-decoding ([`decode_text_bytes`], [`import_mgt_bytes`]).
//! [`import_civil_json`] reads the DBG JSON dialect for the same core
//! tables.  Every import returns a per-section coverage table
//! ([`ImportReport::coverage`]): imported / partial /
//! skipped-metadata / skipped-unsupported, with record counts and
//! reasons — nothing is dropped silently.
//!
//! Remaining partials (honest list): material ν/α/density are not in
//! the type-1 record and come from our material DB by grade (or kind
//! defaults); section offsets / shear-deformation / warping flags are
//! ignored; unknown DB section names are skipped with a warning and
//! elements referencing them then fail with a clear error;
//! translational and warping end releases are unsupported (rotational
//! `Mx/My/Mz` map to member releases); global-direction beam loads are
//! mapped to the same-index local axis (exact only for horizontal
//! members under `GZ`), trapezoidal loads use the mean intensity and
//! partial-span loads are applied over the full length, all warned;
//! self-weight factors other than −1 warn (the model stores a bool);
//! groups, design overrides (`*DGN-*`), plane-load types, load-to-mass
//! and member grouping are reported in coverage but not applied;
//! tapered/PSC/user-dimension sections, springs/links, stages,
//! tendons and design data are not imported.  Export still writes the
//! documented subset below (not the full real dialect); export →
//! import round-trips losslessly for everything in the subset
//! (tested), and the importer keeps reading that subset.
//!
//! Export subset records (comma separated, `;` starts a comment,
//! keywords and type tokens are case-insensitive):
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
//! (`KN`, `TONF`, `KGF`, `MM`, `CM` understood).

use std::collections::HashMap;

use structural_analysis::FrameSection3D;

use crate::edit_model::{
    ComboTerm, EditLoadCase, EditLoadCombination, EditMember, EditModel, EditNode, LoadCaseId,
    MemberId, MemberPointLoad3D, MemberUniformLoad3D, NodalLoadSpec, NodeId, SupportSpec,
    civil_nx_beta, civil_nx_ref_vec,
};
use crate::plate::{EditPlate, PlateData, PlatePressure, PressureDir};
use crate::properties::{
    DbFamily, MATERIAL_DB, MaterialId, MaterialProp, MaterialType, SectionId, SectionProp,
    SectionShape, UserShape, ValueSection,
};

/// How one input section / JSON key was treated by the importer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoverageStatus {
    /// Read into the model.
    Imported,
    /// Read, but with approximations or dropped sub-fields (see note).
    Partial,
    /// Known Civil metadata with no model meaning here (colours,
    /// project info, groups, analysis control, …); skipped on purpose.
    SkippedMetadata,
    /// Not understood / not implemented; skipped with a warning.
    SkippedUnsupported,
}

impl CoverageStatus {
    pub fn label(self) -> &'static str {
        match self {
            CoverageStatus::Imported => "imported",
            CoverageStatus::Partial => "partial",
            CoverageStatus::SkippedMetadata => "skipped-metadata",
            CoverageStatus::SkippedUnsupported => "skipped-unsupported",
        }
    }
}

/// Coverage of one input section (`*NODE`, …) or JSON key (`NODE`, …).
#[derive(Debug, Clone)]
pub struct SectionCoverage {
    pub section: String,
    /// Data records seen under the section (comment/blank lines excluded).
    pub records: usize,
    pub status: CoverageStatus,
    /// Reason for partial / skipped, empty when fully imported.
    pub note: String,
}

/// Outcome notes of an import (counts + coverage + non-fatal warnings).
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
    /// Per-section coverage in first-seen order (empty for importers
    /// that do not classify, e.g. DXF/IFC/merge).
    pub coverage: Vec<SectionCoverage>,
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

    /// Summary plus one line per coverage entry, for reports / logs.
    pub fn summary_lines(&self) -> Vec<String> {
        let mut lines = vec![self.summary()];
        for c in &self.coverage {
            if c.note.is_empty() {
                lines.push(format!(
                    "{}: {} record(s), {}",
                    c.section,
                    c.records,
                    c.status.label()
                ));
            } else {
                lines.push(format!(
                    "{}: {} record(s), {} ({})",
                    c.section,
                    c.records,
                    c.status.label(),
                    c.note
                ));
            }
        }
        lines
    }
}

/// Sections that carry no model data for us (display / project /
/// grouping metadata): skipped, but classified, not warned as unknown.
fn metadata_note(section: &str) -> Option<&'static str> {
    Some(match section {
        "VERSION" | "PRODUCT-SOLVER-TYPE" | "ENDDATA" => "file header",
        "PROJINFO" => "project information",
        "STRUCTYPE" => "structure-type / design-code settings",
        "REBAR-MATL-CODE" => "rebar material code (design)",
        "GROUP" | "BNDR-GROUP" => "group definitions (membership not imported)",
        "DOMAIN-ELEMENT" | "MAIN-DOMAIN" => "domain / display grouping",
        "ANAL-CTRL" => "analysis control settings",
        "MEMBER" => "member grouping for design checks",
        _ if section.ends_with("-COLOR") => "display colours",
        _ if section.starts_with("SECTION MANAGER") => "section-manager stiffener data",
        _ => return None,
    })
}

/// Known sections we understand but deliberately do not apply.
fn partial_note(section: &str) -> Option<&'static str> {
    Some(match section {
        "DGN-SECT" => "design section overrides not applied",
        "DGN-MATL" => "design material overrides not applied",
        "LOADTOMASS" => "load-to-mass conversion not applied",
        "PNLOADTYPE" => "plane-load type definitions not applied",
        _ => return None,
    })
}

/// Record (or extend) the coverage entry for `section`.
fn coverage_touch(coverage: &mut Vec<SectionCoverage>, section: &str) -> usize {
    if let Some(i) = coverage.iter().position(|c| c.section == section) {
        return i;
    }
    coverage.push(SectionCoverage {
        section: section.to_string(),
        records: 0,
        status: CoverageStatus::Imported,
        note: String::new(),
    });
    coverage.len() - 1
}

/// Downgrade a section to partial, appending the reason once.
fn coverage_partial(coverage: &mut Vec<SectionCoverage>, section: &str, note: &str) {
    let i = coverage_touch(coverage, section);
    let c = &mut coverage[i];
    if c.status == CoverageStatus::Imported {
        c.status = CoverageStatus::Partial;
    }
    if !c.note.contains(note) {
        if !c.note.is_empty() {
            c.note.push_str("; ");
        }
        c.note.push_str(note);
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
         ; STLDCASE USE-STLD SELFWEIGHT CONLOAD BEAMLOAD LOADCOMB (export subset;\n\
         ; the importer also reads the real Civil NX 9.6.5 dialect).\n",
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

/// Decode Civil text bytes: UTF-8 (with/without BOM) and UTF-16 BOMs
/// are honoured, anything else that is not valid UTF-8 falls back to
/// GBK (Civil NX Chinese exports and Chinese Excel CSVs).  Returns the
/// text and the encoding label actually used.
pub fn decode_text_bytes(bytes: &[u8]) -> (String, &'static str) {
    if let Some(rest) = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]) {
        return (String::from_utf8_lossy(rest).into_owned(), "UTF-8");
    }
    if bytes.starts_with(&[0xFF, 0xFE]) {
        return (
            encoding_rs::UTF_16LE.decode(bytes).0.into_owned(),
            "UTF-16LE",
        );
    }
    if bytes.starts_with(&[0xFE, 0xFF]) {
        return (
            encoding_rs::UTF_16BE.decode(bytes).0.into_owned(),
            "UTF-16BE",
        );
    }
    match std::str::from_utf8(bytes) {
        Ok(text) => (text.to_string(), "UTF-8"),
        Err(_) => (encoding_rs::GBK.decode(bytes).0.into_owned(), "GBK"),
    }
}

/// Resolve a Civil DB section name (`HW 100x100x6/8`, `C 10.0`,
/// `P 50x3`, `I20a`, …) to a crate section shape.  Normalisation:
/// upper-case, spaces dropped, `/` → `X`, a trailing `.0` dropped
/// (`C10.0` → `C10`); then every [`DbFamily`] designation is tried,
/// and finally the pipe pattern `P<d>X<t>` (mm) becomes a user pipe.
/// `None` = not in our tables (caller warns and skips the section).
pub fn resolve_db_section(name: &str) -> Option<SectionShape> {
    let norm: String = name
        .trim()
        .to_ascii_uppercase()
        .chars()
        .filter(|c| !c.is_whitespace())
        .map(|c| if c == '/' || c == '×' { 'X' } else { c })
        .collect();
    let mut variants = vec![norm.clone()];
    if let Some(v) = norm.strip_suffix(".0") {
        variants.push(v.to_string());
    }
    // Civil writes GB channels as `C 10.0`; our GbChannel table keys
    // them `[10` (GB/T 706 notation).
    if let Some(rest) = norm.strip_prefix('C') {
        variants.push(format!("[{rest}"));
        if let Some(v) = rest.strip_suffix(".0") {
            variants.push(format!("[{v}"));
        }
    }
    for v in &variants {
        for family in DbFamily::ALL {
            if let Some(d) = family
                .designations()
                .iter()
                .find(|d| d.eq_ignore_ascii_case(v))
            {
                return Some(SectionShape::Db {
                    family,
                    designation: d.to_string(),
                });
            }
        }
    }
    // Pipe: P50X3 (outer diameter × wall, mm in Civil DB names).
    if let Some(rest) = norm.strip_prefix('P') {
        if let Some((d, t)) = rest.split_once('X') {
            if let (Ok(d), Ok(t)) = (d.parse::<f64>(), t.parse::<f64>()) {
                if d > 0.0 && t > 0.0 && 2.0 * t < d {
                    return Some(SectionShape::User(UserShape::Pipe {
                        d: d / 1000.0,
                        t: t / 1000.0,
                    }));
                }
            }
        }
    }
    None
}

/// True for a 6/7-char Civil flag mask (`111000`, `0000110`).
fn is_mask(s: &str) -> bool {
    (6..=7).contains(&s.len()) && s.chars().all(|c| c == '0' || c == '1')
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

/// Map Civil `FLAG_I`/`FLAG_J` masks (Fx Fy Fz Mx My Mz [warping]) to
/// member rotational releases `[rx_i, ry_i, rz_i, rx_j, ry_j, rz_j]`.
/// Translational / warping releases have no model counterpart: warned
/// once and marked partial, never silently dropped.
fn release_flags(
    flag_i: &str,
    flag_j: &str,
    report: &mut ImportReport,
    warned: &mut std::collections::HashSet<String>,
) -> [bool; 6] {
    let mut rel = [false; 6];
    for (end, flag) in [(0usize, flag_i), (3usize, flag_j)] {
        let chars: Vec<char> = flag.chars().collect();
        for (k, c) in chars.iter().enumerate() {
            if *c != '1' {
                continue;
            }
            match k {
                0..=2 => {
                    warn_once(
                        report,
                        warned,
                        "frame-rls-translational",
                        "translational end release (Fx/Fy/Fz) unsupported, ignored (partial)"
                            .into(),
                    );
                    coverage_partial(
                        &mut report.coverage,
                        "FRAME-RLS",
                        "translational releases unsupported",
                    );
                }
                3..=5 => rel[end + (k - 3)] = true,
                _ => {
                    warn_once(
                        report,
                        warned,
                        "frame-rls-warping",
                        "warping end release unsupported, ignored (partial)".into(),
                    );
                    coverage_partial(
                        &mut report.coverage,
                        "FRAME-RLS",
                        "warping release unsupported",
                    );
                }
            }
        }
    }
    rel
}

fn warn_once(
    report: &mut ImportReport,
    warned: &mut std::collections::HashSet<String>,
    key: &str,
    msg: String,
) {
    if warned.insert(key.to_string()) {
        report.warnings.push(msg);
    }
}

/// Parse MGT/MCT text into a fresh model: the real Civil NX 9.6.5
/// dialect (module doc) plus our export subset.
///
/// Tolerant: comments, blank lines, mixed-case keywords, unknown
/// sections (skipped + warned, classified in the coverage table).
/// Malformed records of known sections are errors with line numbers —
/// a half-read model is worse than none.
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
    let mut pressures: Vec<PlatePressure> = Vec::new();
    let mut warned: std::collections::HashSet<String> = std::collections::HashSet::new();
    // Two-line *FRAME-RLS: (elem, FLAG_I) awaiting the FLAG_J line.
    let mut pending_release: Option<(u32, String)> = None;
    // Unsupported *SECTION type: swallow its continuation lines.
    let mut section_skip_rest = false;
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
            section_skip_rest = false;
            if kw != "LOADCOMB" {
                pending_combo = None;
            }
            if let Some((elem, flag_i)) = pending_release.take() {
                report.warnings.push(format!(
                    "line {line_no}: *FRAME-RLS for element {elem} missing its FLAG_J line, J end read as unreleased"
                ));
                releases.insert(
                    elem,
                    release_flags(&flag_i, "000000", &mut report, &mut warned),
                );
            }
            coverage_touch(&mut report.coverage, &kw);
            match kw.as_str() {
                "USE-STLD" => {
                    let name = if arg.is_empty() { "DL" } else { &arg };
                    current_case = Some(ensure_case(name, &mut cases, &mut case_by_name));
                }
                "VERSION" | "UNIT" | "NODE" | "MATERIAL" | "SECTION" | "THICKNESS" | "ELEMENT"
                | "CONSTRAINT" | "FRAME-RLS" | "STLDCASE" | "SELFWEIGHT" | "CONLOAD"
                | "BEAMLOAD" | "PRESSURE" | "LOADCOMB" | "ENDDATA" => {}
                _ if metadata_note(&kw).is_some() || partial_note(&kw).is_some() => {}
                _ => {
                    if !unknown_sections.contains(&kw) {
                        unknown_sections.push(kw);
                    }
                }
            }
            continue;
        }
        let f = fields(raw);
        if !section.is_empty() {
            let i = coverage_touch(&mut report.coverage, &section.clone());
            report.coverage[i].records += 1;
        }
        if section_skip_rest {
            continue;
        }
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
                let name = f
                    .get(2)
                    .map(|s| s.trim().to_string())
                    .filter(|s| !s.is_empty())
                    .unwrap_or_else(|| format!("MAT-{id}"));
                let kind = match ty.as_str() {
                    "STEEL" => MaterialType::Steel,
                    "CONC" | "CONCRETE" => MaterialType::Concrete,
                    _ => MaterialType::User,
                };
                let stress = scales.force / (scales.length * scales.length);
                // Real Civil record: id, TYPE, name, SPHEAT, HEATCO,
                // PLAST, TUNIT, bMASS, DAMPRATIO, DATA1... where DATA1
                // type 1 = 1, STANDARD, CODE, DB, USEELAST, ELAST and
                // type 2 = 2, ELAST, POISN, THERMAL, DEN, MASS.  Our
                // export subset (9 fields, E at index 3) stays readable.
                let real = f.len() >= 10 && matches!(f[9].trim(), "1" | "2");
                let (mut e, nu, alpha, density, mut g, strength, standard, grade);
                if real && f[9].trim() == "1" {
                    standard = f.get(10).cloned().unwrap_or_default();
                    grade = f
                        .get(12)
                        .map(|s| s.trim().to_string())
                        .filter(|s| !s.is_empty())
                        .unwrap_or_else(|| name.clone());
                    e = fnum(&f, 14).unwrap_or(0.0) * stress;
                    // ν/α/density/strength are not in the record: take
                    // them from our material DB by grade, else kind
                    // defaults (partial, noted in coverage).
                    let row = MATERIAL_DB
                        .iter()
                        .find(|r| r.grade.eq_ignore_ascii_case(&grade));
                    match row {
                        Some(r) => {
                            nu = r.nu;
                            alpha = r.alpha;
                            density = r.density;
                            strength = r.strength;
                            if e <= 0.0 {
                                e = r.e;
                            }
                        }
                        None => {
                            let (d_nu, d_alpha, d_density) = match kind {
                                MaterialType::Concrete => (0.2, 1.0e-5, 2500.0),
                                _ => (0.3, 1.2e-5, 7850.0),
                            };
                            nu = d_nu;
                            alpha = d_alpha;
                            density = d_density;
                            strength = 0.0;
                        }
                    }
                    g = 0.0;
                    coverage_partial(
                        &mut report.coverage,
                        "MATERIAL",
                        "ν/α/density/strength from material DB or kind defaults (not in record)",
                    );
                } else if real {
                    standard = "User".into();
                    grade = String::new();
                    e = fnum(&f, 10).unwrap_or(0.0) * stress;
                    nu = fnum(&f, 11).unwrap_or(0.3);
                    alpha = fnum(&f, 12).unwrap_or(1.2e-5);
                    // DEN is weight density in file units in Civil;
                    // a value that scales to a plausible mass density
                    // is read as mass density instead (partial).
                    let den = fnum(&f, 13).unwrap_or(0.0);
                    let weight = den * scales.force / scales.length.powi(3);
                    density = if weight > 20_000.0 {
                        weight / 9.806_65
                    } else if den > 0.0 {
                        den
                    } else {
                        7850.0
                    };
                    g = 0.0;
                    strength = 0.0;
                } else {
                    standard = "User".into();
                    grade = String::new();
                    e = fnum(&f, 3).unwrap_or(0.0) * stress;
                    nu = fnum(&f, 4).unwrap_or(0.3);
                    alpha = fnum(&f, 5).unwrap_or(1.2e-5);
                    density = fnum(&f, 6).unwrap_or(7850.0);
                    g = fnum(&f, 7).unwrap_or(0.0) * stress;
                    strength = fnum(&f, 8).unwrap_or(0.0) * stress;
                    if e <= 0.0 {
                        // DB materials in the subset carry no E; resolve
                        // the grade name against our material DB.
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
                }
                if e <= 0.0 {
                    return Err(format!("line {line_no}: material '{name}' has no usable E"));
                }
                if g <= 0.0 {
                    g = e / (2.0 * (1.0 + nu));
                }
                materials.push(MaterialProp {
                    id: MaterialId(id as u32),
                    name,
                    kind,
                    standard,
                    grade,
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
                    let ty = f.get(1).map(|s| s.to_ascii_uppercase()).unwrap_or_default();
                    let name = f
                        .get(2)
                        .map(|s| s.trim().to_string())
                        .filter(|s| !s.is_empty())
                        .unwrap_or_else(|| format!("SEC-{id}"));
                    match ty.as_str() {
                        "VALUE" | "" => pending_section = Some((id as u32, name)),
                        "DBUSER" | "DB" => {
                            // Real record: id, DBUSER, name, OFFSET...,
                            // bSD, bWE, SHAPE, 1, DB_NAME, DB_SECT_NAME.
                            // Offsets / shear / warping flags are not
                            // applied (partial).
                            let db_name = f.last().map(|s| s.trim().to_string());
                            let shape = resolve_db_section(&name)
                                .or_else(|| db_name.as_deref().and_then(resolve_db_section));
                            match shape {
                                Some(shape) => {
                                    let prop = SectionProp::new(SectionId(id as u32), &name, shape)
                                        .map_err(|e| {
                                            format!("line {line_no}: section '{name}': {e}")
                                        })?;
                                    sections.push(prop);
                                    coverage_partial(
                                        &mut report.coverage,
                                        "SECTION",
                                        "DB sections resolved by name; offsets/shear/warping flags ignored",
                                    );
                                }
                                None => {
                                    // Skip only this section; elements
                                    // referencing it fail clearly below.
                                    report.warnings.push(format!(
                                        "line {line_no}: DB section '{name}' not in the section tables, skipped (elements referencing section {id} will fail)"
                                    ));
                                    coverage_partial(
                                        &mut report.coverage,
                                        "SECTION",
                                        "unresolved DB section name(s) skipped",
                                    );
                                }
                            }
                        }
                        other => {
                            report.warnings.push(format!(
                                "line {line_no}: section type '{other}' ('{name}') unsupported, skipped (subset: VALUE/DBUSER/DB)"
                            ));
                            coverage_partial(
                                &mut report.coverage,
                                "SECTION",
                                "unsupported section type(s) skipped",
                            );
                            section_skip_rest = true;
                        }
                    }
                }
            }
            "THICKNESS" => {
                let id = inum(&f, 0).ok_or_else(|| err("*THICKNESS"))?;
                // Real: id, VALUE, name, YES/NO, t_in, t_out, ...;
                // subset: id, VALUE, name, t.
                let real = matches!(
                    f.get(3).map(|s| s.to_ascii_uppercase()).as_deref(),
                    Some("YES" | "NO")
                );
                let t = if real {
                    fnum(&f, 4)
                } else {
                    fnum(&f, 3).or_else(|| fnum(&f, 2))
                }
                .ok_or_else(|| err("*THICKNESS"))?;
                thicknesses.insert(id as u32, t * scales.length);
            }
            "ELEMENT" => {
                let id = inum(&f, 0).ok_or_else(|| err("*ELEMENT"))?;
                let kind = f.get(1).map(|s| s.to_ascii_uppercase()).unwrap_or_default();
                let mat = inum(&f, 2).unwrap_or(0) as u32;
                let pro = inum(&f, 3).unwrap_or(0) as u32;
                // Nodes by kind: frame elements carry 2 nodes then
                // ANGLE, iSUB (never nodes); plates carry 4 nodes
                // (0 = triangle corner) then type fields.
                let (ns, beta): (Vec<u32>, f64) = match kind.as_str() {
                    "PLATE" | "WALL" => (
                        (4..8)
                            .filter_map(|i| inum(&f, i))
                            .filter(|n| *n > 0)
                            .map(|n| n as u32)
                            .collect(),
                        0.0,
                    ),
                    "BEAM" | "TRUSS" | "TENSTR" | "COMPTR" => (
                        (4..6)
                            .filter_map(|i| inum(&f, i))
                            .filter(|n| *n > 0)
                            .map(|n| n as u32)
                            .collect(),
                        fnum(&f, 6).unwrap_or(0.0),
                    ),
                    _ => (Vec::new(), 0.0),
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
                // Real Civil lists several nodes space-separated in
                // field 0 (`1 12, 111000,`); the mask may carry a 7th
                // warping digit, which we do not model.
                let mask = f.get(1).map(|s| s.trim().to_string()).unwrap_or_default();
                let mut dofs = [None; 6];
                for (i, c) in mask.chars().take(6).enumerate() {
                    if c == '1' {
                        dofs[i] = Some(0.0);
                    }
                }
                if mask.chars().nth(6) == Some('1') {
                    warn_once(
                        &mut report,
                        &mut warned,
                        "constraint-warping",
                        "warping constraint (7th mask digit) unsupported, ignored (partial)".into(),
                    );
                    coverage_partial(
                        &mut report.coverage,
                        "CONSTRAINT",
                        "warping constraint unsupported",
                    );
                }
                let nodes_field = f.first().cloned().unwrap_or_default();
                let mut any = false;
                for tok in nodes_field.split_whitespace() {
                    let node: i64 = tok.parse().map_err(|_| err("*CONSTRAINT"))?;
                    supports.push((NodeId(node as u32), SupportSpec::custom(dofs)));
                    any = true;
                }
                if !any {
                    return Err(err("*CONSTRAINT"));
                }
            }
            "FRAME-RLS" => {
                if let Some((elem, flag_i)) = pending_release.take() {
                    // FLAG_J line: mask, values...
                    let flag_j = f.first().map(|s| s.trim().to_string()).unwrap_or_default();
                    if !is_mask(&flag_j) {
                        return Err(err("*FRAME-RLS (FLAG_J line)"));
                    }
                    let rel = release_flags(&flag_i, &flag_j, &mut report, &mut warned);
                    releases.insert(elem, rel);
                } else {
                    let elem = inum(&f, 0).ok_or_else(|| err("*FRAME-RLS"))?;
                    let f1 = f
                        .get(1)
                        .map(|s| s.trim().to_ascii_uppercase())
                        .unwrap_or_default();
                    if (f1 == "YES" || f1 == "NO")
                        && f.get(2).map(|s| is_mask(s.trim())).unwrap_or(false)
                    {
                        // Real two-line record: elem, bVALUE, FLAG_I,
                        // values... / FLAG_J, values...
                        if f1 == "YES"
                            && (3..9).any(|i| fnum(&f, i).map(|v| v != 0.0).unwrap_or(false))
                        {
                            warn_once(
                                &mut report,
                                &mut warned,
                                "frame-rls-values",
                                "end-release spring values ignored, read as fully released (partial)"
                                    .into(),
                            );
                            coverage_partial(
                                &mut report.coverage,
                                "FRAME-RLS",
                                "release spring values ignored",
                            );
                        }
                        pending_release = Some((elem as u32, f[2].trim().to_string()));
                    } else {
                        // Export subset: elem, mask6, group.
                        let mask = f.get(1).cloned().unwrap_or_default();
                        let mut rel = [false; 6];
                        for (i, c) in mask.chars().take(6).enumerate() {
                            rel[i] = c == '1';
                        }
                        releases.insert(elem as u32, rel);
                    }
                }
            }
            "STLDCASE" => {
                let name = f.first().cloned().unwrap_or_default();
                if !name.is_empty() {
                    ensure_case(&name, &mut cases, &mut case_by_name);
                }
            }
            "SELFWEIGHT" => {
                let gx = fnum(&f, 0).unwrap_or(0.0);
                let gy = fnum(&f, 1).unwrap_or(0.0);
                let gz = fnum(&f, 2).unwrap_or(-1.0);
                if gz < 0.0 && (gz + 1.0).abs() > 1e-9 {
                    report.warnings.push(format!(
                        "line {line_no}: self-weight factor {gz} read as -1 (model stores a bool; partial)"
                    ));
                    coverage_partial(
                        &mut report.coverage,
                        "SELFWEIGHT",
                        "factor other than -1 read as -1",
                    );
                }
                if gx != 0.0 || gy != 0.0 {
                    warn_once(
                        &mut report,
                        &mut warned,
                        "selfweight-xy",
                        "self-weight X/Y direction factors unsupported, ignored (partial)".into(),
                    );
                    coverage_partial(
                        &mut report.coverage,
                        "SELFWEIGHT",
                        "X/Y direction factors unsupported",
                    );
                }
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
                let case = match current_case {
                    Some(c) => c,
                    None => ensure_case("DL", &mut cases, &mut case_by_name),
                };
                // Real: elem, BEAM, TYPE, DIR, bPROJ, bECC, ..., D1,
                // P1, D2, P2, ... (D at 10, P at 11/13).  Subset:
                // elem, TYPE, DIR, x1, x2, p1, p2.
                let real = matches!(
                    f.get(1).map(|s| s.to_ascii_uppercase()).as_deref(),
                    Some("BEAM" | "TRUSS")
                );
                let (ty, dir) = if real {
                    (
                        f.get(2).map(|s| s.to_ascii_uppercase()).unwrap_or_default(),
                        f.get(3).map(|s| s.to_ascii_uppercase()).unwrap_or_default(),
                    )
                } else {
                    (
                        f.get(1).map(|s| s.to_ascii_uppercase()).unwrap_or_default(),
                        f.get(2).map(|s| s.to_ascii_uppercase()).unwrap_or_default(),
                    )
                };
                let axis = match dir.as_str() {
                    "LX" | "GX" => 0,
                    "LY" | "GY" => 1,
                    _ => 2,
                };
                if dir.starts_with('G') {
                    // Member loads are local qx/qy/qz; a global load is
                    // mapped to the same-index local axis (exact for
                    // GZ on horizontal members), warned as partial.
                    warn_once(
                        &mut report,
                        &mut warned,
                        "beamload-global",
                        "global-direction beam load mapped to same-index local axis (partial)"
                            .into(),
                    );
                    coverage_partial(
                        &mut report.coverage,
                        "BEAMLOAD",
                        "global direction mapped to local axis",
                    );
                }
                match ty.as_str() {
                    "UNILOAD" => {
                        let (d1, d2, p1, p2) = if real {
                            (
                                fnum(&f, 10).unwrap_or(0.0),
                                fnum(&f, 12).unwrap_or(1.0),
                                fnum(&f, 11).unwrap_or(0.0),
                                fnum(&f, 13).unwrap_or(0.0),
                            )
                        } else {
                            (
                                fnum(&f, 3).unwrap_or(0.0),
                                fnum(&f, 4).unwrap_or(1.0),
                                fnum(&f, 5).unwrap_or(0.0),
                                fnum(&f, 6).unwrap_or(0.0),
                            )
                        };
                        if d1 > 1e-9 || d2 < 1.0 - 1e-9 {
                            warn_once(
                                &mut report,
                                &mut warned,
                                "beamload-span",
                                "partial-span uniform load applied over the full length (partial)"
                                    .into(),
                            );
                            coverage_partial(
                                &mut report.coverage,
                                "BEAMLOAD",
                                "partial span applied full-length",
                            );
                        }
                        if (p1 - p2).abs() > 1e-12 * p1.abs().max(p2.abs()).max(1.0) {
                            warn_once(
                                &mut report,
                                &mut warned,
                                "beamload-trapezoid",
                                "trapezoidal uniform load read as mean intensity (partial)".into(),
                            );
                            coverage_partial(
                                &mut report.coverage,
                                "BEAMLOAD",
                                "trapezoid read as mean intensity",
                            );
                        }
                        let q = 0.5 * (p1 + p2) * scales.force / scales.length;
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
                    "CONLOAD" => {
                        let (xi, p) = if real {
                            (
                                fnum(&f, 10).unwrap_or(0.5).clamp(0.0, 1.0),
                                fnum(&f, 11).unwrap_or(0.0) * scales.force,
                            )
                        } else {
                            (
                                fnum(&f, 3).unwrap_or(0.5).clamp(0.0, 1.0),
                                fnum(&f, 5).unwrap_or(0.0) * scales.force,
                            )
                        };
                        let mut load = MemberPointLoad3D::new(xi, 0.0, 0.0, 0.0);
                        match axis {
                            0 => load.fx = p,
                            1 => load.fy = p,
                            _ => load.fz = p,
                        }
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
                        warn_once(
                            &mut report,
                            &mut warned,
                            &format!("beamload-type-{other}"),
                            format!(
                                "beam load type '{other}' skipped (subset: UNILOAD/CONLOAD; partial)"
                            ),
                        );
                        coverage_partial(
                            &mut report.coverage,
                            "BEAMLOAD",
                            "unsupported load type(s) skipped",
                        );
                    }
                }
            }
            "PRESSURE" => {
                // Real: elem, PRES, PLATE, FACE, DIR, ..., PU at 9.
                let elem = inum(&f, 0).ok_or_else(|| err("*PRESSURE"))? as u32;
                let case = match current_case {
                    Some(c) => c,
                    None => ensure_case("DL", &mut cases, &mut case_by_name),
                };
                let face = f.get(3).map(|s| s.to_ascii_uppercase()).unwrap_or_default();
                if !face.is_empty() && face != "FACE" {
                    warn_once(
                        &mut report,
                        &mut warned,
                        "pressure-edge",
                        "edge pressure load read as face pressure (partial)".into(),
                    );
                    coverage_partial(
                        &mut report.coverage,
                        "PRESSURE",
                        "edge pressure read as face pressure",
                    );
                }
                let dir = match f.get(4).map(|s| s.to_ascii_uppercase()).as_deref() {
                    Some("GX") => PressureDir::GlobalX,
                    Some("GY") => PressureDir::GlobalY,
                    Some("GZ") => PressureDir::GlobalZ,
                    _ => PressureDir::LocalZ,
                };
                let pu = fnum(&f, 9).ok_or_else(|| err("*PRESSURE"))?;
                pressures.push(PlatePressure {
                    plate: elem,
                    case: case.0,
                    p: pu * scales.force / (scales.length * scales.length),
                    dir,
                });
            }
            "LOADCOMB" => {
                let first = f.first().cloned().unwrap_or_default();
                let first_up = first.to_ascii_uppercase();
                if matches!(first_up.as_str(), "ST" | "CB" | "RS" | "MV") {
                    // Term line: one or more TYPE,name,factor triples
                    // (real Civil packs several per line).
                    let mut i = 0;
                    while i + 2 < f.len() + 1 && i + 1 < f.len() {
                        let ty = f[i].to_ascii_uppercase();
                        if !matches!(ty.as_str(), "ST" | "CB" | "RS" | "MV") {
                            break;
                        }
                        let name = f.get(i + 1).cloned().unwrap_or_default();
                        let factor = fnum(&f, i + 2).unwrap_or(1.0);
                        if ty != "ST" {
                            warn_once(
                                &mut report,
                                &mut warned,
                                &format!("loadcomb-type-{ty}"),
                                format!(
                                    "combination term type '{ty}' skipped (only ST static cases; partial)"
                                ),
                            );
                            coverage_partial(
                                &mut report.coverage,
                                "LOADCOMB",
                                "non-ST terms skipped",
                            );
                        } else {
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
                        }
                        i += 3;
                    }
                } else {
                    // Header: NAME=xxx, GEN, ACTIVE, ... (real) or the
                    // subset's plain name, GEN, ACTIVE, 0, description.
                    let name = first
                        .strip_prefix("NAME=")
                        .or_else(|| first.strip_prefix("name="))
                        .unwrap_or(&first)
                        .trim()
                        .to_string();
                    let name = if name.is_empty() { "COMB".into() } else { name };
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
    if let Some((elem, flag_i)) = pending_release.take() {
        report.warnings.push(format!(
            "*FRAME-RLS for element {elem} missing its FLAG_J line, J end read as unreleased"
        ));
        releases.insert(
            elem,
            release_flags(&flag_i, "000000", &mut report, &mut warned),
        );
    }
    for kw in unknown_sections {
        report.warnings.push(format!(
            "section *{kw} not in the supported subset, skipped"
        ));
        let i = coverage_touch(&mut report.coverage, &kw);
        report.coverage[i].status = CoverageStatus::SkippedUnsupported;
        report.coverage[i].note = "unknown section".into();
    }
    // Classify known-but-not-applied sections in the coverage table.
    for c in &mut report.coverage {
        if c.status != CoverageStatus::Imported {
            continue;
        }
        if let Some(note) = metadata_note(&c.section) {
            c.status = CoverageStatus::SkippedMetadata;
            c.note = note.into();
        } else if let Some(note) = partial_note(&c.section) {
            c.status = CoverageStatus::Partial;
            c.note = note.into();
        }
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
                coverage_partial(
                    &mut report.coverage,
                    "ELEMENT",
                    "unsupported element type(s) skipped",
                );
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
        pressures,
        next_id: next_plate,
    });
    Ok((model, report))
}

/// Import MGT/MCT from raw bytes, auto-decoding GBK / UTF-8 / UTF-16
/// (see [`decode_text_bytes`]).  Non-UTF-8 input is noted in warnings.
pub fn import_mgt_bytes(bytes: &[u8]) -> Result<(EditModel, ImportReport), String> {
    let (text, encoding) = decode_text_bytes(bytes);
    let (model, mut report) = import_mgt(&text)?;
    if encoding != "UTF-8" {
        report.warnings.push(format!("input decoded as {encoding}"));
    }
    Ok((model, report))
}

// ── Civil NX JSON (DBG) import ─────────────────────────────────────────
//
// Calibrated against the same Civil NX 9.6.5 sample: root `{"DBG":
// {KEY: {id: record, ...}, ...}}` with 211 keys, most empty.  The
// core tables are converted to equivalent real-dialect MCT text and
// fed through `import_mgt`, so unit scaling, DB section resolution
// and warnings are shared; the coverage table is then rebuilt per
// JSON key (every key present is classified imported / partial /
// skipped-metadata / skipped-unsupported).

/// JSON keys read into the model.
const JSON_IMPORTED: &[&str] = &[
    "UNIT", "NODE", "ELEM", "MATL", "SECT", "THIK", "CONS", "FRLS", "STLD", "BODF", "CNLD", "BMLD",
    "PRES", "LCOM-GEN",
];
/// JSON keys understood but not applied (grouping / design / mass).
const JSON_PARTIAL: &[(&str, &str)] = &[
    ("GRUP", "group definitions not imported"),
    ("BNGR", "boundary groups not imported"),
    ("LDGR", "load groups not imported"),
    ("LTOM", "load-to-mass conversion not applied"),
    ("PNLD", "plane loads not applied"),
    ("MEMB", "member grouping for design checks"),
    ("DOEL", "domain / display grouping"),
    ("MADO", "domain / display grouping"),
    ("MATD", "design material overrides not applied"),
    ("ACTL", "analysis control settings"),
];

fn json_f64(v: &serde_json::Value, keys: &[&str]) -> f64 {
    for k in keys {
        if let Some(x) = v.get(k).and_then(|x| x.as_f64()) {
            return x;
        }
    }
    0.0
}

fn json_str<'a>(v: &'a serde_json::Value, keys: &[&str]) -> &'a str {
    for k in keys {
        if let Some(x) = v.get(k).and_then(|x| x.as_str()) {
            return x;
        }
    }
    ""
}

/// Entries of a `{id: record}` table sorted by numeric id.
fn json_table<'a>(
    dbg: &'a serde_json::Map<String, serde_json::Value>,
    key: &str,
) -> Vec<(String, &'a serde_json::Value)> {
    let mut rows: Vec<(String, &serde_json::Value)> = match dbg.get(key) {
        Some(serde_json::Value::Object(map)) => map.iter().map(|(k, v)| (k.clone(), v)).collect(),
        _ => Vec::new(),
    };
    rows.sort_by(|a, b| {
        let ka = a.0.parse::<i64>().unwrap_or(i64::MAX);
        let kb = b.0.parse::<i64>().unwrap_or(i64::MAX);
        ka.cmp(&kb).then_with(|| a.0.cmp(&b.0))
    });
    rows
}

/// Import a Civil NX JSON export (`DBG` wrapper, or the inner object
/// directly).  See the module doc for calibration and partials.
pub fn import_civil_json(text: &str) -> Result<(EditModel, ImportReport), String> {
    let root: serde_json::Value =
        serde_json::from_str(text).map_err(|e| format!("invalid JSON: {e}"))?;
    let dbg = match root.get("DBG") {
        Some(serde_json::Value::Object(map)) => map.clone(),
        _ => match &root {
            serde_json::Value::Object(map) if map.contains_key("NODE") => map.clone(),
            _ => return Err("no DBG object (or NODE table) in JSON".into()),
        },
    };
    let mut out = String::new();
    // UNIT
    let unit = json_table(&dbg, "UNIT")
        .first()
        .map(|(_, v)| (*v).clone())
        .unwrap_or(serde_json::Value::Null);
    let force = {
        let f = json_str(&unit, &["FORCE"]);
        if f.is_empty() { "N" } else { f }
    };
    let dist = {
        let d = json_str(&unit, &["DIST"]);
        if d.is_empty() { "M" } else { d }
    };
    out.push_str(&format!("*UNIT\n   {force}, {dist}, KJ, C\n"));
    // NODE
    out.push_str("*NODE\n");
    for (id, v) in json_table(&dbg, "NODE") {
        out.push_str(&format!(
            "   {id}, {}, {}, {}\n",
            num(json_f64(v, &["X"])),
            num(json_f64(v, &["Y"])),
            num(json_f64(v, &["Z"]))
        ));
    }
    // MATL (emit the real DATA1 record shape)
    out.push_str("*MATERIAL\n");
    for (id, v) in json_table(&dbg, "MATL") {
        let ty = {
            let t = json_str(v, &["TYPE"]);
            if t.is_empty() { "USER" } else { t }
        };
        let name = clean_name(json_str(v, &["NAME"]), "MAT");
        let param = v
            .get("PARAM")
            .and_then(|p| p.as_array())
            .and_then(|a| a.first())
            .cloned()
            .unwrap_or(serde_json::Value::Null);
        let p_type = json_f64(&param, &["P_TYPE"]) as i64;
        if p_type == 2 {
            out.push_str(&format!(
                "   {id}, {ty}, {name}, 0, 0, , C, NO, 0, 2, {}, {}, {}, {}, {}\n",
                num(json_f64(&param, &["ELAST"])),
                num(json_f64(&param, &["POISN", "POISSON"])),
                num(json_f64(&param, &["THERMAL"])),
                num(json_f64(&param, &["DEN", "DENSITY"])),
                num(json_f64(&param, &["MASS"]))
            ));
        } else {
            out.push_str(&format!(
                "   {id}, {ty}, {name}, 0, 0, , C, NO, 0, 1, {}, {}, {}, NO, {}\n",
                clean_name(json_str(&param, &["STANDARD"]), "User"),
                clean_name(json_str(&param, &["CODE"]), ""),
                clean_name(json_str(&param, &["DB"]), &name),
                num(json_f64(&param, &["ELAST"]))
            ));
        }
    }
    // SECT
    out.push_str("*SECTION\n");
    for (id, v) in json_table(&dbg, "SECT") {
        let before = v
            .get("SECT_BEFORE")
            .cloned()
            .unwrap_or(serde_json::Value::Null);
        let sect_i = before
            .get("SECT_I")
            .cloned()
            .unwrap_or(serde_json::Value::Null);
        let name = {
            let n = json_str(&sect_i, &["SECT_NAME"]);
            if n.is_empty() {
                json_str(v, &["SECT_NAME"])
            } else {
                n
            }
        };
        let shape = {
            let sh = json_str(&before, &["SHAPE"]);
            if sh.is_empty() { "H" } else { sh }
        };
        let db = {
            let d = json_str(&sect_i, &["DB_NAME"]);
            if d.is_empty() { "GB-YB05" } else { d }
        };
        out.push_str(&format!(
            "   {id}, DBUSER, {}, CC, 0, 0, 0, 0, 0, 0, YES, NO, {shape}, 1, {db}, {}\n",
            clean_name(name, "SEC"),
            clean_name(name, "SEC")
        ));
    }
    // THIK
    out.push_str("*THICKNESS\n");
    for (id, v) in json_table(&dbg, "THIK") {
        out.push_str(&format!(
            "   {id}, VALUE, {}, YES, {}, {}, NO, 0, 0\n",
            clean_name(json_str(v, &["NAME"]), "THK"),
            num(json_f64(v, &["T_IN"])),
            num(json_f64(v, &["T_OUT"]))
        ));
    }
    // ELEM
    out.push_str("*ELEMENT\n");
    for (id, v) in json_table(&dbg, "ELEM") {
        let ty = {
            let t = json_str(v, &["TYPE"]);
            if t.is_empty() { "BEAM" } else { t }
        };
        let mat = json_f64(v, &["MATL"]) as i64;
        let pro = json_f64(v, &["SECT"]) as i64;
        let nodes: Vec<i64> = v
            .get("NODE")
            .and_then(|n| n.as_array())
            .map(|a| a.iter().map(|x| x.as_i64().unwrap_or(0)).collect())
            .unwrap_or_default();
        let node = |i: usize| nodes.get(i).copied().unwrap_or(0);
        if ty.eq_ignore_ascii_case("PLATE") || ty.eq_ignore_ascii_case("WALL") {
            out.push_str(&format!(
                "   {id}, {ty}, {mat}, {pro}, {}, {}, {}, {}, 0, 0\n",
                node(0),
                node(1),
                node(2),
                node(3)
            ));
        } else {
            out.push_str(&format!(
                "   {id}, {ty}, {mat}, {pro}, {}, {}, {}, 0\n",
                node(0),
                node(1),
                num(json_f64(v, &["ANGLE"]))
            ));
        }
    }
    // CONS: key = node, ITEMS[].CONSTRAINT is a 7-char mask.
    out.push_str("*CONSTRAINT\n");
    for (node, v) in json_table(&dbg, "CONS") {
        if let Some(items) = v.get("ITEMS").and_then(|i| i.as_array()) {
            for item in items {
                let mask = json_str(item, &["CONSTRAINT"]);
                if !mask.is_empty() {
                    out.push_str(&format!("   {node}, {mask},\n"));
                }
            }
        }
    }
    // FRLS: key = element, ITEMS[].FLAG_I / FLAG_J (7-char masks).
    out.push_str("*FRAME-RLS\n");
    for (elem, v) in json_table(&dbg, "FRLS") {
        if let Some(items) = v.get("ITEMS").and_then(|i| i.as_array()) {
            for item in items {
                let flag_i = json_str(item, &["FLAG_I"]);
                let flag_j = json_str(item, &["FLAG_J"]);
                let flag_i = if flag_i.is_empty() { "000000" } else { flag_i };
                let flag_j = if flag_j.is_empty() { "000000" } else { flag_j };
                out.push_str(&format!(
                    "   {elem}, NO, {flag_i}, 0, 0, 0, 0, 0, 0\n   {flag_j}, 0, 0, 0, 0, 0, 0,\n"
                ));
            }
        }
    }
    // STLD + per-case loads (BODF / CNLD / BMLD / PRES carry LCNAME).
    let mut cases: Vec<String> = Vec::new();
    out.push_str("*STLDCASE\n");
    for (_, v) in json_table(&dbg, "STLD") {
        let name = json_str(v, &["NAME"]).to_string();
        if name.is_empty() {
            continue;
        }
        let ty = {
            let t = json_str(v, &["TYPE"]);
            if t.is_empty() { "USER" } else { t }
        };
        out.push_str(&format!("   {}, {ty}, \n", clean_name(&name, "CASE")));
        cases.push(name);
    }
    // Collect load records per case name, preserving STLD order and
    // appending any case only referenced by loads.
    let mut per_case: Vec<(String, String)> = Vec::new();
    let push_case = |per_case: &mut Vec<(String, String)>, case: &str, text: String| {
        let case = if case.is_empty() { "DL" } else { case };
        match per_case.iter_mut().find(|(c, _)| c == case) {
            Some((_, buf)) => buf.push_str(&text),
            None => per_case.push((case.to_string(), text)),
        }
    };
    for (_, v) in json_table(&dbg, "BODF") {
        let fv: Vec<f64> = v
            .get("FV")
            .and_then(|a| a.as_array())
            .map(|a| a.iter().map(|x| x.as_f64().unwrap_or(0.0)).collect())
            .unwrap_or_default();
        let g = |i: usize| fv.get(i).copied().unwrap_or(0.0);
        push_case(
            &mut per_case,
            json_str(v, &["LCNAME"]),
            format!(
                "*SELFWEIGHT\n   {}, {}, {},\n",
                num(g(0)),
                num(g(1)),
                num(g(2))
            ),
        );
    }
    for (node, v) in json_table(&dbg, "CNLD") {
        if let Some(items) = v.get("ITEMS").and_then(|i| i.as_array()) {
            for item in items {
                push_case(
                    &mut per_case,
                    json_str(item, &["LCNAME"]),
                    format!(
                        "*CONLOAD\n   {node}, {}, {}, {}, {}, {}, {}, ,\n",
                        num(json_f64(item, &["FX"])),
                        num(json_f64(item, &["FY"])),
                        num(json_f64(item, &["FZ"])),
                        num(json_f64(item, &["MX"])),
                        num(json_f64(item, &["MY"])),
                        num(json_f64(item, &["MZ"]))
                    ),
                );
            }
        }
    }
    for (elem, v) in json_table(&dbg, "BMLD") {
        if let Some(items) = v.get("ITEMS").and_then(|i| i.as_array()) {
            for item in items {
                let arr = |key: &str| -> Vec<f64> {
                    item.get(key)
                        .and_then(|a| a.as_array())
                        .map(|a| a.iter().map(|x| x.as_f64().unwrap_or(0.0)).collect())
                        .unwrap_or_default()
                };
                let (d, p) = (arr("D"), arr("P"));
                let g = |a: &[f64], i: usize| a.get(i).copied().unwrap_or(0.0);
                let ty = {
                    let t = json_str(item, &["TYPE"]);
                    if t.is_empty() { "UNILOAD" } else { t }
                };
                let dir = {
                    let t = json_str(item, &["DIRECTION"]);
                    if t.is_empty() { "GZ" } else { t }
                };
                push_case(
                    &mut per_case,
                    json_str(item, &["LCNAME"]),
                    format!(
                        "*BEAMLOAD\n   {elem}, BEAM, {ty}, {dir}, NO, NO, LY, , , , {}, {}, {}, {}, 0, 0, 0, 0, , NO, 0, 0, NO,\n",
                        num(g(&d, 0)),
                        num(g(&p, 0)),
                        num(g(&d, 1)),
                        num(g(&p, 1))
                    ),
                );
            }
        }
    }
    for (elem, v) in json_table(&dbg, "PRES") {
        if let Some(items) = v.get("ITEMS").and_then(|i| i.as_array()) {
            for item in items {
                let forces: Vec<f64> = item
                    .get("FORCES")
                    .and_then(|a| a.as_array())
                    .map(|a| a.iter().map(|x| x.as_f64().unwrap_or(0.0)).collect())
                    .unwrap_or_default();
                let dir = {
                    let t = json_str(item, &["DIRECTION"]);
                    if t.is_empty() { "GZ" } else { t }
                };
                push_case(
                    &mut per_case,
                    json_str(item, &["LCNAME"]),
                    format!(
                        "*PRESSURE\n   {elem}, PRES, PLATE, FACE, {dir}, 0, 0, 0, NO, {}, 0, 0, 0, 0, ,0\n",
                        num(forces.first().copied().unwrap_or(0.0))
                    ),
                );
            }
        }
    }
    // Emit cases in STLD order first, then load-only cases.
    let mut emitted: Vec<String> = Vec::new();
    for case in cases.iter().chain(per_case.iter().map(|(c, _)| c)) {
        if emitted.contains(case) {
            continue;
        }
        emitted.push(case.clone());
        if let Some((_, buf)) = per_case.iter().find(|(c, _)| c == case) {
            out.push_str(&format!("*USE-STLD, {}\n", clean_name(case, "CASE")));
            out.push_str(buf);
        }
    }
    // LCOM-GEN
    out.push_str("*LOADCOMB\n");
    for (_, v) in json_table(&dbg, "LCOM-GEN") {
        let name = clean_name(json_str(v, &["NAME"]), "COMB");
        out.push_str(&format!(
            "   NAME={name}, GEN, ACTIVE, 0, 0, , 0, 0, 0, 1\n"
        ));
        if let Some(terms) = v.get("vCOMB").and_then(|t| t.as_array()) {
            let parts: Vec<String> = terms
                .iter()
                .map(|t| {
                    format!(
                        "{}, {}, {}",
                        {
                            let a = json_str(t, &["ANAL"]);
                            if a.is_empty() { "ST" } else { a }
                        },
                        clean_name(json_str(t, &["LCNAME"]), "CASE"),
                        num(json_f64(t, &["FACTOR"]))
                    )
                })
                .collect();
            if !parts.is_empty() {
                out.push_str(&format!("   {}\n", parts.join(", ")));
            }
        }
    }
    out.push_str("*ENDDATA\n");

    let (model, mut report) = import_mgt(&out)?;
    // Rebuild coverage per JSON key: every key present is classified.
    let mut coverage: Vec<SectionCoverage> = Vec::new();
    for (key, value) in &dbg {
        let records = match value {
            serde_json::Value::Object(map) => map.len(),
            serde_json::Value::Array(a) => a.len(),
            _ => 1,
        };
        let (status, note) = if JSON_IMPORTED.contains(&key.as_str()) {
            (CoverageStatus::Imported, String::new())
        } else if matches!(key.as_str(), "PJCF" | "STYP" | "MDGN") {
            (
                CoverageStatus::SkippedMetadata,
                "project / structure-type / design settings".to_string(),
            )
        } else if let Some((_, note)) = JSON_PARTIAL.iter().find(|(k, _)| *k == key) {
            (CoverageStatus::Partial, note.to_string())
        } else if records == 0 {
            (CoverageStatus::SkippedMetadata, "empty table".to_string())
        } else if key.starts_with("CO_") || key.starts_with("LCOM-") {
            (
                CoverageStatus::SkippedMetadata,
                "colour / design-combination table".to_string(),
            )
        } else {
            (
                CoverageStatus::SkippedUnsupported,
                "not imported".to_string(),
            )
        };
        coverage.push(SectionCoverage {
            section: key.clone(),
            records,
            status,
            note,
        });
    }
    coverage.sort_by(|a, b| a.section.cmp(&b.section));
    report.coverage = coverage;
    Ok((model, report))
}

/// Import Civil NX JSON from raw bytes (GBK / UTF-8 auto-decode).
pub fn import_civil_json_bytes(bytes: &[u8]) -> Result<(EditModel, ImportReport), String> {
    let (text, encoding) = decode_text_bytes(bytes);
    let (model, mut report) = import_civil_json(&text)?;
    if encoding != "UTF-8" {
        report.warnings.push(format!("input decoded as {encoding}"));
    }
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
    for pr in &src.plates().pressures {
        if let Some(case) = case_map.get(&pr.case) {
            plates.pressures.push(PlatePressure {
                plate: pr.plate + plate_off,
                case: case.0,
                ..*pr
            });
        }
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
    /// Synthetic fixture mirroring the real Civil NX 9.6.5 record
    /// shapes (KN/M, GBK sample): every calibrated format at once.
    const REAL_MCT: &str = "\
*VERSION
   9.6.5
*UNIT    ; Unit System
   KN   , M, KJ, C
*PROJINFO
   USER=SYNTHETIC
*NODE
   1, 0, 0, 0
   2, 4, 0, 0
   3, 4, 0, 3
   4, 0, 0, 3
   5, 4, 4, 0
*MATERIAL
   1, STEEL, Q235, 60, 0, , C, NO, 0.02, 1, GB50017-17(S), , Q235, NO, 2.06e+08
   2, CONC , C30 , 0, 0, , C, NO, 0.05, 1, GB/T10(RC), , C30, NO, 2.9791e+07
   3, USER , U1  , 0, 0, , C, NO, 0, 2, 2.0e+08, 0.3, 1.2e-05, 76.982, 0
*MATL-COLOR
   1, 131, 131, 131, 178, 178, 178, 131, 131, 131, NO, 0.5
*SECTION
   1, DBUSER, HW 100x100x6/8, CC, 0, 0, 0, 0, 0, 0, YES, NO, H, 1, GB-YB05, HW 100x100x6/8
   2, DBUSER, P 50x3, CC, 0, 0, 0, 0, 0, 0, YES, NO, P, 1, GB-YB05, P 50x3
   3, DBUSER, C 10.0, CC, 0, 0, 0, 0, 0, 0, YES, NO, C, 1, GB-YB05, C 10.0
*DGN-SECT
   1, DBUSER, HW 100x100x6/8, CC, 0, 0, 0, 0, 0, 0, YES, NO, H, 1, GB-YB05, HW 100x100x6/8
*THICKNESS
   1, VALUE, 1, YES, 0.12, 0, NO, 0, 0
*ELEMENT
   1, BEAM , 1, 1, 1, 2, 0, 7
   2, BEAM , 1, 3, 2, 3, 0, 0
   3, TRUSS, 1, 2, 3, 4, 0, 0
   4, PLATE, 2, 1, 1, 2, 5, 0, 3, 0
*GROUP
   G1, , , 0
*STLDCASE
   SW, D,
   DL, D,
   LL, L,
*CONSTRAINT
   1 5, 111000,
   4, 001000,
*FRAME-RLS
   1, NO, 100011, 0, 0, 0, 0, 0, 0
   000100, 0, 0, 0, 0, 0, 0,
*USE-STLD, SW
*SELFWEIGHT
   0, 0, -1.1,
*USE-STLD, DL
*PRESSURE
   4, PRES, PLATE, FACE, GZ, 0, 0, 0, NO, -2, 0, 0, 0, 0, ,0
*USE-STLD, LL
*CONLOAD
   3, 0, 0, -5, 0, 0, 0, ,
*BEAMLOAD
   1, BEAM, UNILOAD, GZ, NO, NO, LY, , , , 0, -5, 1, -5, 0, 0, 0, 0, , NO, 0, 0, NO,
   2, BEAM, UNILOAD, GZ, NO, NO, LY, , , , 0, -4, 1, -6, 0, 0, 0, 0, , NO, 0, 0, NO,
   2, BEAM, CONLOAD, GZ, NO, NO, LY, , , , 0.25, -10, 0.25, -10, 0, 0, 0, 0, , NO, 0, 0, NO,
*PNLOADTYPE
   NAME=PL1, POINT,
*LOADCOMB
   NAME=ULS, GEN, ACTIVE, 0, 0, , 0, 0, 0, 1
   ST, SW, 1.3, ST, DL, 1.3, ST, LL, 1.5
*UNKNOWN-X
   1, 2, 3
*ENDDATA
";

    fn coverage_of<'a>(report: &'a ImportReport, section: &str) -> &'a SectionCoverage {
        report
            .coverage
            .iter()
            .find(|c| c.section == section)
            .unwrap_or_else(|| panic!("no coverage for {section}: {:?}", report.summary_lines()))
    }

    #[test]
    fn real_civil_nx_mct_calibration() {
        let (m, report) = import_mgt(REAL_MCT).unwrap();
        assert_eq!(
            (report.nodes, report.members, report.plates),
            (5, 3, 1),
            "{:?}",
            report.summary_lines()
        );
        assert_eq!((report.materials, report.sections), (3, 3));
        assert_eq!((report.load_cases, report.combinations), (3, 1));
        // Materials: ELAST last in DATA1 type 1 (kN/m² → Pa); type 2.
        let q235 = m.materials().iter().find(|x| x.name == "Q235").unwrap();
        assert!(close(q235.e, 2.06e11), "{}", q235.e);
        assert!(close(q235.density, 7850.0));
        let c30 = m.materials().iter().find(|x| x.name == "C30").unwrap();
        assert!(close(c30.e, 2.9791e10), "{}", c30.e);
        let u1 = m.materials().iter().find(|x| x.name == "U1").unwrap();
        assert!(close(u1.e, 2.0e11) && (u1.density - 7850.0).abs() < 1.0);
        // DB sections resolved by Civil name.
        let shapes: Vec<String> = m
            .sections()
            .iter()
            .map(|x| format!("{:?}", x.shape))
            .collect();
        assert!(
            shapes
                .iter()
                .any(|x| x.contains("GbH") && x.contains("HW100X100X6X8")),
            "{shapes:?}"
        );
        assert!(
            shapes
                .iter()
                .any(|x| x.contains("GbChannel") && x.contains("\"[10\"")),
            "{shapes:?}"
        );
        assert!(shapes.iter().any(|x| x.contains("Pipe")), "{shapes:?}");
        // Angle/sub fields are not nodes; plate triangle keeps 3 nodes.
        let beam1 = m.members().iter().find(|x| x.id.0 == 1).unwrap();
        assert_eq!((beam1.node_i.0, beam1.node_j.0), (1, 2));
        assert_eq!(m.plates().plates[0].nodes, vec![1, 2, 5]);
        assert!(close(m.plates().plates[0].thickness, 0.12));
        // Space-separated constraint node list.
        assert!(m.support(NodeId(1)).is_some() && m.support(NodeId(5)).is_some());
        assert!(m.support(NodeId(4)).is_some());
        // FRAME-RLS: My/Mz at I, Mx at J; translational Fx warned.
        assert_eq!(beam1.releases, [false, true, true, true, false, false]);
        assert!(report.warnings.iter().any(|w| w.contains("translational")));
        // Self-weight factor -1.1 warned, bool set on SW.
        assert!(m.load_cases()[0].self_weight);
        assert!(report.warnings.iter().any(|w| w.contains("-1.1")));
        // Pressure: -2 kN/m² global Z on plate 4 in DL.
        let pr = &m.plates().pressures;
        assert_eq!(pr.len(), 1);
        assert!(close(pr[0].p, -2000.0) && pr[0].dir == PressureDir::GlobalZ);
        assert_eq!(pr[0].case, m.load_cases()[1].id.0);
        // Beam loads: uniform GZ → qz, trapezoid mean, point load.
        let uniform = m.member_uniform_loads_all();
        assert!(
            uniform
                .iter()
                .any(|(id, q, _)| id.0 == 1 && close(q.qz, -5000.0))
        );
        assert!(
            uniform
                .iter()
                .any(|(id, q, _)| id.0 == 2 && close(q.qz, -5000.0))
        );
        assert!(report.warnings.iter().any(|w| w.contains("trapezoidal")));
        assert!(
            report
                .warnings
                .iter()
                .any(|w| w.contains("global-direction"))
        );
        let point = m.member_point_loads_all();
        assert!(
            point
                .iter()
                .any(|(id, p, _)| id.0 == 2 && close(p.xi, 0.25) && close(p.fz, -10_000.0))
        );
        // Combination: NAME= header + three triples on one line.
        assert_eq!(m.combinations()[0].name, "ULS");
        assert_eq!(m.combinations()[0].terms.len(), 3);
        assert!(close(m.combinations()[0].terms[2].factor, 1.5));
        // Coverage classification.
        assert_eq!(
            coverage_of(&report, "NODE").status,
            CoverageStatus::Imported
        );
        assert_eq!(coverage_of(&report, "NODE").records, 5);
        assert_eq!(coverage_of(&report, "ELEMENT").records, 4);
        assert_eq!(coverage_of(&report, "FRAME-RLS").records, 2);
        assert_eq!(
            coverage_of(&report, "FRAME-RLS").status,
            CoverageStatus::Partial
        );
        assert_eq!(
            coverage_of(&report, "GROUP").status,
            CoverageStatus::SkippedMetadata
        );
        assert_eq!(
            coverage_of(&report, "MATL-COLOR").status,
            CoverageStatus::SkippedMetadata
        );
        assert_eq!(
            coverage_of(&report, "DGN-SECT").status,
            CoverageStatus::Partial
        );
        assert_eq!(
            coverage_of(&report, "PNLOADTYPE").status,
            CoverageStatus::Partial
        );
        assert_eq!(
            coverage_of(&report, "BEAMLOAD").status,
            CoverageStatus::Partial
        );
        assert_eq!(
            coverage_of(&report, "SELFWEIGHT").status,
            CoverageStatus::Partial
        );
        assert_eq!(
            coverage_of(&report, "UNKNOWN-X").status,
            CoverageStatus::SkippedUnsupported
        );
        assert!(report.warnings.iter().any(|w| w.contains("UNKNOWN-X")));
    }

    #[test]
    fn gbk_bytes_decode_and_import() {
        let text = REAL_MCT.replace("SW", "自重");
        let (bytes, _, had_errors) = encoding_rs::GBK.encode(&text);
        assert!(!had_errors);
        let (decoded, label) = decode_text_bytes(&bytes);
        assert_eq!(label, "GBK");
        assert!(decoded.contains("自重"));
        let (m, report) = import_mgt_bytes(&bytes).unwrap();
        assert_eq!(m.load_cases()[0].name, "自重");
        assert!(m.load_cases()[0].self_weight);
        assert!(report.warnings.iter().any(|w| w.contains("GBK")));
        // UTF-8 BOM and plain UTF-8 stay UTF-8.
        assert_eq!(decode_text_bytes("\u{feff}*NODE".as_bytes()).1, "UTF-8");
        assert_eq!(decode_text_bytes("*NODE".as_bytes()).1, "UTF-8");
    }

    #[test]
    fn unknown_db_section_skips_then_element_fails_clearly() {
        let base = "\
*UNIT
   KN, M, KJ, C
*NODE
   1, 0, 0, 0
   2, 1, 0, 0
*MATERIAL
   1, STEEL, Q235, 60, 0, , C, NO, 0.02, 1, GB50017-17(S), , Q235, NO, 2.06e+08
*SECTION
   9, DBUSER, XX 999x999, CC, 0, 0, 0, 0, 0, 0, YES, NO, H, 1, GB-YB05, XX 999x999
";
        let (_, report) = import_mgt(base).unwrap();
        assert!(report.warnings.iter().any(|w| w.contains("XX 999x999")));
        let with_elem = format!("{base}*ELEMENT\n   1, BEAM, 1, 9, 1, 2, 0, 0\n");
        let err = import_mgt(&with_elem).unwrap_err();
        assert!(err.contains("undefined section 9"), "{err}");
        // Name normalisation units.
        assert!(resolve_db_section("HW 100x100x6/8").is_some());
        assert!(resolve_db_section("C 10.0").is_some());
        assert!(matches!(
            resolve_db_section("P 50x3"),
            Some(SectionShape::User(UserShape::Pipe { d, t }))
                if close(d, 0.05) && close(t, 0.003)
        ));
        assert!(resolve_db_section("XX 999").is_none());
    }

    #[test]
    fn civil_json_dbg_import() {
        // Synthetic DBG fixture mirroring the 9.6.5 sample shapes.
        let text = r#"{"DBG":{
          "UNIT":{"1":{"FORCE":"KN","DIST":"M","HEAT":"KJ","TEMPER":"C"}},
          "NODE":{"1":{"X":0,"Y":0,"Z":0},"2":{"X":4,"Y":0,"Z":0},"3":{"X":4,"Y":4,"Z":0},"4":{"X":0,"Y":4,"Z":0}},
          "MATL":{"1":{"TYPE":"STEEL","NAME":"Q235","PARAM":[{"P_TYPE":1,"STANDARD":"GB50017-17(S)","CODE":"","DB":"Q235","bELAST":false,"ELAST":206000000.0}]},
                  "2":{"TYPE":"CONC","NAME":"C30","PARAM":[{"P_TYPE":1,"STANDARD":"GB/T10(RC)","CODE":"","DB":"C30","bELAST":false,"ELAST":29791000.0}]}},
          "SECT":{"1":{"SECTTYPE":"DBUSER","SECT_NAME":"HW 100x100x6/8","SECT_BEFORE":{"SHAPE":"H","SECT_I":{"DB_NAME":"GB-YB05","SECT_NAME":"HW 100x100x6/8"}}}},
          "THIK":{"1":{"NAME":"1","TYPE":"VALUE","T_IN":0.12,"T_OUT":0}},
          "ELEM":{"1":{"TYPE":"BEAM","MATL":1,"SECT":1,"NODE":[1,2,0,0,0,0,0,0],"ANGLE":0},
                  "2":{"TYPE":"PLATE","MATL":2,"SECT":1,"NODE":[1,2,3,4,0,0,0,0],"ANGLE":0}},
          "CONS":{"1":{"ITEMS":[{"ID":1,"GROUP_NAME":"","CONSTRAINT":"1110000"}]}},
          "FRLS":{"1":{"ITEMS":[{"ID":1,"FLAG_I":"0000110","FLAG_J":"0000000"}]}},
          "STLD":{"1":{"NO":1,"NAME":"SW","TYPE":"D"},"2":{"NO":2,"NAME":"DL","TYPE":"D"},"3":{"NO":3,"NAME":"LL","TYPE":"L"}},
          "BODF":{"1":{"LCNAME":"SW","FV":[0,0,-1.1]}},
          "CNLD":{"3":{"ITEMS":[{"LCNAME":"LL","FX":0,"FY":0,"FZ":-5,"MX":0,"MY":0,"MZ":0}]}},
          "BMLD":{"1":{"ITEMS":[{"LCNAME":"LL","TYPE":"UNILOAD","DIRECTION":"GZ","D":[0,1,0,0],"P":[-5,-5,0,0]}]}},
          "PRES":{"2":{"ITEMS":[{"LCNAME":"DL","DIRECTION":"GZ","FORCES":[-2,0,0,0,0]}]}},
          "LCOM-GEN":{"2":{"NO":1,"NAME":"ULS","ACTIVE":"ACTIVE","vCOMB":[{"ANAL":"ST","LCNAME":"SW","FACTOR":1.3},{"ANAL":"ST","LCNAME":"LL","FACTOR":1.5}]}},
          "GRUP":{"1":{"NAME":"G1"}},
          "NPLN":{},
          "ZZZZ":{"1":{"X":1}}
        }}"#;
        let (m, report) = import_civil_json(text).unwrap();
        assert_eq!((report.nodes, report.members, report.plates), (4, 1, 1));
        assert_eq!((report.load_cases, report.combinations), (3, 1));
        assert!(close(m.materials()[0].e, 2.06e11));
        assert_eq!(
            m.members()[0].releases,
            [false, true, true, false, false, false]
        );
        assert!(m.support(NodeId(1)).is_some());
        assert!(m.load_cases()[0].self_weight);
        assert!(close(m.plates().plates[0].thickness, 0.12));
        assert_eq!(m.plates().pressures.len(), 1);
        assert!(close(m.plates().pressures[0].p, -2000.0));
        assert!(
            m.member_uniform_loads_all()
                .iter()
                .any(|(_, q, _)| close(q.qz, -5000.0))
        );
        assert_eq!(m.combinations()[0].terms.len(), 2);
        // Every JSON key classified.
        assert_eq!(report.coverage.len(), 17);
        assert_eq!(
            coverage_of(&report, "NODE").status,
            CoverageStatus::Imported
        );
        assert_eq!(coverage_of(&report, "GRUP").status, CoverageStatus::Partial);
        assert_eq!(
            coverage_of(&report, "NPLN").status,
            CoverageStatus::SkippedMetadata
        );
        assert_eq!(
            coverage_of(&report, "ZZZZ").status,
            CoverageStatus::SkippedUnsupported
        );
        assert!(import_civil_json("{}").is_err());
        assert!(import_civil_json("not json").is_err());
    }
}
