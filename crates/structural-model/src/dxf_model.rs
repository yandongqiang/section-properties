//! Whole-model **DXF** wireframe export / import (import/export round,
//! 2026-12): nodes as `POINT`, members as `LINE` on `BEAMS` / `TRUSS`
//! layers, plates as `3DFACE` on `PLATES`, and optionally the deformed
//! shape as `LINE` on `DEFORMED`.  ASCII DXF (R12 subset, metres).
//!
//! The section-level DXF writer in `section-properties::io::dxf`
//! draws section outlines; a model wireframe shares nothing but the
//! group-code layout, so this is a separate small writer (documented
//! deviation from "reuse the writer layer": there is no shared layer
//! to reuse without refactoring the section writer).
//!
//! Import (MODELING M4a, 2026-12-20) reads real drawing entities —
//! `LINE` / `POINT` / `LWPOLYLINE` / `POLYLINE` (bulge arcs
//! discretised) / `ARC` / `CIRCLE` / `INSERT` blocks expanded one
//! level — with `$INSUNITS` unit conversion, a GUI-editable merge
//! tolerance and a persisted layer→kind/section/material mapping.
//! Everything not imported (text, dimensions, hatches, splines,
//! nested blocks, OCS-extruded entities, …) is counted in the
//! preview report: no silent skipping.  The same linework feeds the
//! read-only **DXF underlay** （底图描图）: path + transform stored in
//! the project file, snap points for direct modeling.  Partial: no
//! real PKPM/YJK/AutoCAD sample has calibrated this yet, DWG is not
//! read (save as DXF), and supports/loads are not in a drawing.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use structural_analysis::FrameSection3D;

use crate::edit_model::{EditMember, EditModel, EditNode, MemberId, NodeId};
use crate::mgt::ImportReport;
use crate::properties::{MaterialId, MaterialProp, SectionId, SectionProp};

fn pair(out: &mut String, code: i32, value: &str) {
    out.push_str(&format!("{code:3}\n{value}\n"));
}

fn num(v: f64) -> String {
    format!("{v:.10}")
}

/// Export options.
#[derive(Debug, Clone, Copy, Default)]
pub struct DxfOptions {
    /// Also write the deformed shape (needs `displacements`).
    pub deformed: bool,
    /// Deformed-shape magnification.
    pub deformed_scale: f64,
}

/// Export the model wireframe.  `displacements` is the solver vector
/// (6 per node, model order) used when `options.deformed` is set.
pub fn export_dxf(model: &EditModel, options: DxfOptions, displacements: Option<&[f64]>) -> String {
    let mut out = String::new();
    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "HEADER");
    pair(&mut out, 9, "$ACADVER");
    pair(&mut out, 1, "AC1009");
    pair(&mut out, 9, "$INSUNITS");
    pair(&mut out, 70, "6"); // metres
    pair(&mut out, 0, "ENDSEC");

    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "TABLES");
    pair(&mut out, 0, "TABLE");
    pair(&mut out, 2, "LAYER");
    let layers = [
        ("NODES", 7),
        ("BEAMS", 5),
        ("TRUSS", 3),
        ("PLATES", 2),
        ("DEFORMED", 1),
    ];
    pair(&mut out, 70, &layers.len().to_string());
    for (name, colour) in layers {
        pair(&mut out, 0, "LAYER");
        pair(&mut out, 2, name);
        pair(&mut out, 70, "0");
        pair(&mut out, 62, &colour.to_string());
        pair(&mut out, 6, "CONTINUOUS");
    }
    pair(&mut out, 0, "ENDTAB");
    pair(&mut out, 0, "ENDSEC");

    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "ENTITIES");
    let coord =
        |id: NodeId| -> [f64; 3] { model.node(id).map(|n| [n.x, n.y, n.z]).unwrap_or([0.0; 3]) };
    for n in model.nodes() {
        pair(&mut out, 0, "POINT");
        pair(&mut out, 8, "NODES");
        pair(&mut out, 10, &num(n.x));
        pair(&mut out, 20, &num(n.y));
        pair(&mut out, 30, &num(n.z));
    }
    let line = |out: &mut String, layer: &str, a: [f64; 3], b: [f64; 3]| {
        pair(out, 0, "LINE");
        pair(out, 8, layer);
        pair(out, 10, &num(a[0]));
        pair(out, 20, &num(a[1]));
        pair(out, 30, &num(a[2]));
        pair(out, 11, &num(b[0]));
        pair(out, 21, &num(b[1]));
        pair(out, 31, &num(b[2]));
    };
    for m in model.members() {
        let layer = if m.releases.iter().all(|r| *r) {
            "TRUSS"
        } else {
            "BEAMS"
        };
        line(&mut out, layer, coord(m.node_i), coord(m.node_j));
    }
    for p in &model.plates().plates {
        let pts: Vec<[f64; 3]> = p.nodes.iter().map(|n| coord(NodeId(*n))).collect();
        if pts.len() >= 3 {
            pair(&mut out, 0, "3DFACE");
            pair(&mut out, 8, "PLATES");
            for k in 0..4 {
                let pt = pts[k.min(pts.len() - 1)];
                pair(&mut out, 10 + k as i32, &num(pt[0]));
                pair(&mut out, 20 + k as i32, &num(pt[1]));
                pair(&mut out, 30 + k as i32, &num(pt[2]));
            }
        }
    }
    if options.deformed {
        if let Some(disp) = displacements {
            let scale = if options.deformed_scale == 0.0 {
                1.0
            } else {
                options.deformed_scale
            };
            let index: HashMap<NodeId, usize> = model
                .nodes()
                .iter()
                .enumerate()
                .map(|(i, n)| (n.id, i))
                .collect();
            let moved = |id: NodeId| -> [f64; 3] {
                let c = coord(id);
                let i = index.get(&id).copied().unwrap_or(0);
                [
                    c[0] + scale * disp.get(6 * i).copied().unwrap_or(0.0),
                    c[1] + scale * disp.get(6 * i + 1).copied().unwrap_or(0.0),
                    c[2] + scale * disp.get(6 * i + 2).copied().unwrap_or(0.0),
                ]
            };
            for m in model.members() {
                line(&mut out, "DEFORMED", moved(m.node_i), moved(m.node_j));
            }
        }
    }
    pair(&mut out, 0, "ENDSEC");
    pair(&mut out, 0, "EOF");
    out
}

/// Default segments for a full circle / 360° of arc (GUI-editable,
/// MODELING M4a decision 3).
pub const DEFAULT_ARC_SEGMENTS: u32 = 36;
/// Default endpoint merge tolerance (mm, GUI-editable; M4a decision 2
/// companion — replaces the hard-coded 1e-6 m of the first round).
pub const DEFAULT_MERGE_TOL_MM: f64 = 1.0;
/// Status of the M4a defaults (no Civil NX / AutoCAD default is
/// documented for these; they are GUI choices).
pub const DXF_DEFAULTS_STATUS: &str = "partial";

/// What a DXF layer becomes on model import (M4a layer mapping).
/// `Beam` / `Column` are both rigid members — the model has no member
/// kind field, so the difference is the default section/material the
/// mapping carries and the reference vector (columns get a horizontal
/// reference so a vertical member's local axes stay defined).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum LayerKind {
    #[default]
    Beam,
    Column,
    Truss,
    Ignore,
}

impl LayerKind {
    pub const ALL: [LayerKind; 4] = [
        LayerKind::Beam,
        LayerKind::Column,
        LayerKind::Truss,
        LayerKind::Ignore,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            LayerKind::Beam => "Beam",
            LayerKind::Column => "Column",
            LayerKind::Truss => "Truss",
            LayerKind::Ignore => "Ignore",
        }
    }
}

/// One persisted layer mapping.  Section / material are referenced by
/// **name** (cross-project reuse of a layer standard, M4a decision 7):
/// on import the name is resolved against the open model's library and
/// the entry is copied into the imported model; an unresolved name is
/// reported and the member keeps the steel default (never silent).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct LayerMapping {
    pub layer: String,
    pub kind: LayerKind,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub section: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
}

/// Persisted DXF import preferences (local app settings, key `"dxf"`;
/// additive — absent in older settings files → defaults, written only
/// when non-default).  Every value is GUI-editable in the import /
/// underlay dialogs with a reset.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DxfPrefs {
    /// Endpoint merge tolerance (mm).
    pub tol_mm: f64,
    /// Segments per full circle when discretising ARC / CIRCLE / bulge.
    pub arc_segments: u32,
    /// Layer mapping table (reused across projects).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub mappings: Vec<LayerMapping>,
    /// Cap on underlay intersection snap points (large drawings);
    /// hitting the cap is reported in the underlay dialog.
    pub intersection_cap: usize,
}

/// Default underlay intersection snap-point cap.
pub const DEFAULT_INTERSECTION_CAP: usize = 20_000;

impl Default for DxfPrefs {
    fn default() -> Self {
        Self {
            tol_mm: DEFAULT_MERGE_TOL_MM,
            arc_segments: DEFAULT_ARC_SEGMENTS,
            mappings: Vec::new(),
            intersection_cap: DEFAULT_INTERSECTION_CAP,
        }
    }
}

impl DxfPrefs {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        if !(self.tol_mm.is_finite() && (0.0..=10_000.0).contains(&self.tol_mm)) {
            self.tol_mm = DEFAULT_MERGE_TOL_MM;
        }
        self.arc_segments = self.arc_segments.clamp(4, 720);
        self.intersection_cap = self.intersection_cap.min(1_000_000);
        let mut seen = std::collections::HashSet::new();
        self.mappings
            .retain(|m| !m.layer.trim().is_empty() && seen.insert(m.layer.to_ascii_uppercase()));
        self
    }

    /// The mapping for `layer` (case-insensitive), if the user set one.
    pub fn mapping_for(&self, layer: &str) -> Option<&LayerMapping> {
        self.mappings
            .iter()
            .find(|m| m.layer.eq_ignore_ascii_case(layer))
    }

    /// Insert or replace the mapping for its layer.
    pub fn upsert(&mut self, mapping: LayerMapping) {
        if let Some(m) = self
            .mappings
            .iter_mut()
            .find(|m| m.layer.eq_ignore_ascii_case(&mapping.layer))
        {
            *m = mapping;
        } else {
            self.mappings.push(mapping);
        }
    }
}

/// Options for one DXF import / preview / underlay load.
#[derive(Debug, Clone, PartialEq)]
pub struct DxfImportOptions {
    /// Endpoint merge tolerance (m, model units).
    pub tol_m: f64,
    /// Segments per full circle (clamped 4..=720).
    pub arc_segments: u32,
    /// Scale to metres assumed when the file carries no usable
    /// `$INSUNITS` (the dialog defaults to millimetres, 0.001 — M4a
    /// decision 2).  A file unit always wins over this.
    pub assumed_scale: f64,
    /// Layer mappings applied to the import (empty = all layers beam,
    /// except the legacy `TRUSS` / `DEFORMED` layer names).
    pub mappings: Vec<LayerMapping>,
}

impl Default for DxfImportOptions {
    fn default() -> Self {
        Self {
            tol_m: DEFAULT_MERGE_TOL_MM / 1000.0,
            arc_segments: DEFAULT_ARC_SEGMENTS,
            assumed_scale: 0.001,
            mappings: Vec::new(),
        }
    }
}

impl DxfImportOptions {
    pub fn from_prefs(prefs: &DxfPrefs, assumed_scale: f64) -> Self {
        Self {
            tol_m: prefs.tol_mm / 1000.0,
            arc_segments: prefs.arc_segments,
            assumed_scale,
            mappings: prefs.mappings.clone(),
        }
    }

    fn mapping_for(&self, layer: &str) -> Option<&LayerMapping> {
        self.mappings
            .iter()
            .find(|m| m.layer.eq_ignore_ascii_case(layer))
    }

    /// Effective kind of a layer: explicit mapping, else the legacy
    /// `TRUSS` name, else beam.
    fn kind_of(&self, layer: &str) -> LayerKind {
        if let Some(m) = self.mapping_for(layer) {
            return m.kind;
        }
        if layer.eq_ignore_ascii_case("TRUSS") {
            LayerKind::Truss
        } else {
            LayerKind::Beam
        }
    }
}

/// `$INSUNITS` code → (unit name, scale to metres).  `None` for
/// unitless (0), unknown codes and the surveyor units we do not
/// convert (the dialog then asks, default mm).  Codes per the DXF
/// reference HEADER variables.
pub fn insunits_name_scale(code: i32) -> Option<(&'static str, f64)> {
    Some(match code {
        1 => ("inch", 0.0254),
        2 => ("foot", 0.3048),
        3 => ("mile", 1609.344),
        4 => ("mm", 0.001),
        5 => ("cm", 0.01),
        6 => ("m", 1.0),
        7 => ("km", 1000.0),
        8 => ("microinch", 2.54e-8),
        9 => ("mil", 2.54e-5),
        10 => ("yard", 0.9144),
        11 => ("angstrom", 1.0e-10),
        12 => ("nm", 1.0e-9),
        13 => ("micron", 1.0e-6),
        14 => ("dm", 0.1),
        15 => ("dam", 10.0),
        16 => ("hm", 100.0),
        17 => ("gigameter", 1.0e9),
        _ => return None,
    })
}

/// Import preview / report (M4a item ①): what the file contains and
/// what will happen to it — nothing is skipped silently.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DxfPreview {
    /// `$INSUNITS` as written in the file, if present.
    pub insunits: Option<i32>,
    /// Unit name actually used ("mm", "m", …).
    pub unit_name: String,
    /// Scale from drawing units to metres actually used.
    pub unit_scale: f64,
    /// The unit came from the file (vs. the dialog assumption).
    pub unit_from_file: bool,
    /// Top-level + block-expanded entity counts by type.
    pub entity_counts: Vec<(String, usize)>,
    /// Segment counts by layer (after expansion/discretisation).
    pub layer_counts: Vec<(String, usize)>,
    /// Everything not imported, by reason ("TEXT", "SPLINE",
    /// "INSERT (nested)", "3DFACE (plate outline)", …).
    pub skipped: Vec<(String, usize)>,
    /// Member segments that will be created (model import).
    pub segments: usize,
    /// Standalone POINT entities.
    pub points: usize,
    /// Segments produced by arc/circle/bulge discretisation.
    pub arc_segments_created: usize,
    /// INSERTs expanded (one level).
    pub inserts_expanded: usize,
    /// Nested INSERTs inside blocks (partial: not expanded).
    pub nested_inserts_skipped: usize,
    /// Segments dropped by an Ignore layer mapping / DEFORMED layer.
    pub ignored_segments: usize,
    pub warnings: Vec<String>,
}

impl DxfPreview {
    /// Layer names present (for the mapping table), sorted.
    pub fn layers(&self) -> Vec<String> {
        self.layer_counts.iter().map(|(l, _)| l.clone()).collect()
    }
}

// ── DXF parsing ──────────────────────────────────────────────────────

#[derive(Debug, Clone, Default)]
struct Vertex {
    p: [f64; 3],
    bulge: f64,
}

#[derive(Debug, Clone, Default)]
struct RawEntity {
    kind: String,
    layer: String,
    groups: Vec<(i32, String)>,
    /// POLYLINE vertices (VERTEX sub-entities).
    vertices: Vec<Vertex>,
}

impl RawEntity {
    fn num(&self, code: i32) -> Option<f64> {
        self.groups
            .iter()
            .find(|(c, _)| *c == code)
            .and_then(|(_, v)| v.trim().parse().ok())
    }
    fn text(&self, code: i32) -> Option<&str> {
        self.groups
            .iter()
            .find(|(c, _)| *c == code)
            .map(|(_, v)| v.trim())
    }
    fn point(&self, base: i32) -> [f64; 3] {
        [
            self.num(base).unwrap_or(0.0),
            self.num(base + 10).unwrap_or(0.0),
            self.num(base + 20).unwrap_or(0.0),
        ]
    }
    /// OCS extrusion (210/220/230) other than +Z: ARC / CIRCLE /
    /// LWPOLYLINE coordinates are then in a rotated object plane,
    /// which this round does not transform (partial, reported).
    fn has_ocs_extrusion(&self) -> bool {
        let e = [
            self.num(210).unwrap_or(0.0),
            self.num(220).unwrap_or(0.0),
            self.num(230).unwrap_or(1.0),
        ];
        e[0].abs() > 1e-9 || e[1].abs() > 1e-9 || (e[2] - 1.0).abs() > 1e-9
    }
}

#[derive(Default)]
struct Parsed {
    insunits: Option<i32>,
    entities: Vec<RawEntity>,
    /// Block name (upper-case) → (base point, entities).
    blocks: HashMap<String, ([f64; 3], Vec<RawEntity>)>,
}

fn parse_dxf(text: &str) -> Parsed {
    let lines: Vec<&str> = text.lines().collect();
    let mut pairs: Vec<(i32, &str)> = Vec::new();
    let mut i = 0;
    while i + 1 < lines.len() {
        if let Ok(code) = lines[i].trim().parse::<i32>() {
            pairs.push((code, lines[i + 1]));
            i += 2;
        } else {
            i += 1;
        }
    }
    let mut parsed = Parsed::default();
    let mut section = String::new();
    let mut cur: Option<RawEntity> = None;
    // POLYLINE collecting VERTEX sub-entities.
    let mut polyline: Option<RawEntity> = None;
    // Block being defined: (name, base, entities).
    let mut block: Option<(String, [f64; 3], Vec<RawEntity>)> = None;
    let mut header_var = String::new();

    let finish = |cur: &mut Option<RawEntity>,
                  polyline: &mut Option<RawEntity>,
                  block: &mut Option<(String, [f64; 3], Vec<RawEntity>)>,
                  parsed: &mut Parsed,
                  section: &str| {
        let Some(e) = cur.take() else { return };
        match e.kind.as_str() {
            "VERTEX" => {
                if let Some(p) = polyline.as_mut() {
                    p.vertices.push(Vertex {
                        p: e.point(10),
                        bulge: e.num(42).unwrap_or(0.0),
                    });
                }
            }
            "SEQEND" => {
                if let Some(p) = polyline.take() {
                    push_entity(p, block, parsed, section);
                }
            }
            "POLYLINE" => {
                // A previous polyline without SEQEND: flush it first.
                if let Some(p) = polyline.take() {
                    push_entity(p, block, parsed, section);
                }
                *polyline = Some(e);
            }
            "BLOCK" => {
                let name = e.text(2).unwrap_or("").to_ascii_uppercase();
                *block = Some((name, e.point(10), Vec::new()));
            }
            "ENDBLK" => {
                if let Some(p) = polyline.take() {
                    push_entity(p, block, parsed, section);
                }
                if let Some((name, base, ents)) = block.take()
                    && !name.is_empty()
                {
                    parsed.blocks.insert(name, (base, ents));
                }
            }
            _ => push_entity(e, block, parsed, section),
        }
    };

    for (code, value) in &pairs {
        let value = value.trim();
        match *code {
            0 => {
                finish(&mut cur, &mut polyline, &mut block, &mut parsed, &section);
                let kind = value.to_ascii_uppercase();
                if kind == "SECTION" || kind == "ENDSEC" || kind == "EOF" {
                    if kind == "ENDSEC" {
                        section.clear();
                    }
                    cur = None;
                } else {
                    cur = Some(RawEntity {
                        kind,
                        ..Default::default()
                    });
                }
                header_var.clear();
            }
            2 if cur.is_none() => {
                // SECTION name.
                section = value.to_ascii_uppercase();
            }
            9 if section == "HEADER" => header_var = value.to_ascii_uppercase(),
            70 if section == "HEADER" && header_var == "$INSUNITS" => {
                parsed.insunits = value.parse().ok();
            }
            _ => {
                if let Some(e) = cur.as_mut() {
                    if *code == 8 {
                        e.layer = value.to_string();
                    }
                    e.groups.push((*code, value.to_string()));
                }
            }
        }
    }
    finish(&mut cur, &mut polyline, &mut block, &mut parsed, &section);
    if let Some(p) = polyline.take() {
        push_entity(p, &mut block, &mut parsed, &section);
    }
    parsed
}

fn push_entity(
    e: RawEntity,
    block: &mut Option<(String, [f64; 3], Vec<RawEntity>)>,
    parsed: &mut Parsed,
    section: &str,
) {
    if let Some((_, _, ents)) = block.as_mut() {
        ents.push(e);
    } else if section == "ENTITIES" || section.is_empty() {
        parsed.entities.push(e);
    }
    // Entities in TABLES / other sections are definitions, not drawing
    // content — not counted as skipped drawing entities.
}

// ── Segment generation ───────────────────────────────────────────────

/// Affine transform (row-major 3×3 + translation), drawing units.
#[derive(Clone, Copy)]
struct Affine {
    m: [[f64; 3]; 3],
    t: [f64; 3],
}

impl Affine {
    fn identity() -> Self {
        Self {
            m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [0.0; 3],
        }
    }
    fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        [
            self.m[0][0] * p[0] + self.m[0][1] * p[1] + self.m[0][2] * p[2] + self.t[0],
            self.m[1][0] * p[0] + self.m[1][1] * p[1] + self.m[1][2] * p[2] + self.t[1],
            self.m[2][0] * p[0] + self.m[2][1] * p[1] + self.m[2][2] * p[2] + self.t[2],
        ]
    }
    /// `self ∘ inner` (apply `inner` first).
    fn compose(&self, inner: &Affine) -> Affine {
        let mut m = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                m[r][c] = (0..3).map(|k| self.m[r][k] * inner.m[k][c]).sum();
            }
        }
        Affine {
            m,
            t: self.apply(inner.t),
        }
    }
}

#[derive(Debug, Clone)]
struct Seg {
    a: [f64; 3],
    b: [f64; 3],
    layer: String,
    /// 3DFACE edge: underlay linework, not a model member.
    face_edge: bool,
}

#[derive(Default)]
struct Gen {
    segs: Vec<Seg>,
    points: Vec<([f64; 3], String)>,
    entity_counts: Vec<(String, usize)>,
    skipped: Vec<(String, usize)>,
    arc_segments_created: usize,
    inserts_expanded: usize,
    nested_inserts_skipped: usize,
}

impl Gen {
    fn count(list: &mut Vec<(String, usize)>, key: &str) {
        if let Some(e) = list.iter_mut().find(|(k, _)| k == key) {
            e.1 += 1;
        } else {
            list.push((key.to_string(), 1));
        }
    }
    fn entity(&mut self, kind: &str) {
        Self::count(&mut self.entity_counts, kind);
    }
    fn skip(&mut self, reason: &str) {
        Self::count(&mut self.skipped, reason);
    }
}

/// Segments for an arc sweep: proportional to the sweep angle against
/// the full-circle count, at least 1.
fn arc_steps(sweep_rad: f64, full: u32) -> usize {
    let n = (sweep_rad.abs() / std::f64::consts::TAU * full as f64).ceil() as usize;
    n.max(1)
}

/// Discretise a circular arc (centre, radius, start/sweep in radians,
/// constant z) into segments in drawing coordinates.
fn arc_points(centre: [f64; 3], radius: f64, start: f64, sweep: f64, full: u32) -> Vec<[f64; 3]> {
    let n = arc_steps(sweep, full);
    (0..=n)
        .map(|i| {
            let a = start + sweep * i as f64 / n as f64;
            [
                centre[0] + radius * a.cos(),
                centre[1] + radius * a.sin(),
                centre[2],
            ]
        })
        .collect()
}

/// Points along a bulge arc from `a` to `b` (bulge = tan(θ/4), sign =
/// CCW positive, per the DXF reference).  Returns interior + end
/// points (the start is the caller's current point).  Planar: z is
/// interpolated between the vertices.
fn bulge_points(a: [f64; 3], b: [f64; 3], bulge: f64, full: u32) -> Vec<[f64; 3]> {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let chord = dx.hypot(dy);
    if chord <= 0.0 || bulge == 0.0 || !bulge.is_finite() {
        return vec![b];
    }
    let theta = 4.0 * bulge.atan();
    // Centre: midpoint + left normal · (chord/2)·(1−b²)/(2b).
    let off = chord * 0.5 * (1.0 - bulge * bulge) / (2.0 * bulge);
    let centre = [
        (a[0] + b[0]) * 0.5 - dy / chord * off,
        (a[1] + b[1]) * 0.5 + dx / chord * off,
        a[2],
    ];
    let radius = (chord * 0.5).hypot(off);
    let start = (a[1] - centre[1]).atan2(a[0] - centre[0]);
    let n = arc_steps(theta, full);
    (1..=n)
        .map(|i| {
            let ang = start + theta * i as f64 / n as f64;
            [
                centre[0] + radius * ang.cos(),
                centre[1] + radius * ang.sin(),
                a[2] + (b[2] - a[2]) * i as f64 / n as f64,
            ]
        })
        .collect()
}

fn push_polyline(g: &mut Gen, verts: &[Vertex], closed: bool, layer: &str, xf: &Affine, full: u32) {
    if verts.len() < 2 {
        g.skip("POLYLINE/LWPOLYLINE (<2 vertices)");
        return;
    }
    let n = verts.len();
    let edges = if closed { n } else { n - 1 };
    for i in 0..edges {
        let va = &verts[i];
        let vb = &verts[(i + 1) % n];
        if va.bulge != 0.0 {
            let pts = bulge_points(va.p, vb.p, va.bulge, full);
            let mut prev = va.p;
            for p in pts {
                g.segs.push(Seg {
                    a: xf.apply(prev),
                    b: xf.apply(p),
                    layer: layer.to_string(),
                    face_edge: false,
                });
                g.arc_segments_created += 1;
                prev = p;
            }
        } else {
            g.segs.push(Seg {
                a: xf.apply(va.p),
                b: xf.apply(vb.p),
                layer: layer.to_string(),
                face_edge: false,
            });
        }
    }
}

fn gen_entities(
    entities: &[RawEntity],
    parsed: &Parsed,
    xf: &Affine,
    depth: usize,
    inherit_layer: Option<&str>,
    full: u32,
    g: &mut Gen,
) {
    for e in entities {
        g.entity(&e.kind);
        // Layer "0" inside a block takes the INSERT's layer (AutoCAD).
        let layer: &str = if e.layer.is_empty() || e.layer == "0" {
            inherit_layer.unwrap_or(if e.layer.is_empty() { "0" } else { &e.layer })
        } else {
            &e.layer
        };
        match e.kind.as_str() {
            "POINT" => g.points.push((xf.apply(e.point(10)), layer.to_string())),
            "LINE" => g.segs.push(Seg {
                a: xf.apply(e.point(10)),
                b: xf.apply(e.point(11)),
                layer: layer.to_string(),
                face_edge: false,
            }),
            "LWPOLYLINE" => {
                if e.has_ocs_extrusion() {
                    g.skip("LWPOLYLINE (OCS extrusion, partial)");
                    continue;
                }
                let z = e.num(38).unwrap_or(0.0);
                let mut verts: Vec<Vertex> = Vec::new();
                let mut pending: Option<Vertex> = None;
                for (code, value) in &e.groups {
                    match *code {
                        10 => {
                            if let Some(v) = pending.take() {
                                verts.push(v);
                            }
                            pending = Some(Vertex {
                                p: [value.trim().parse().unwrap_or(0.0), 0.0, z],
                                bulge: 0.0,
                            });
                        }
                        20 => {
                            if let Some(v) = pending.as_mut() {
                                v.p[1] = value.trim().parse().unwrap_or(0.0);
                            }
                        }
                        42 => {
                            if let Some(v) = pending.as_mut() {
                                v.bulge = value.trim().parse().unwrap_or(0.0);
                            }
                        }
                        _ => {}
                    }
                }
                if let Some(v) = pending.take() {
                    verts.push(v);
                }
                let closed = e.num(70).unwrap_or(0.0) as i64 & 1 != 0;
                push_polyline(g, &verts, closed, layer, xf, full);
            }
            "POLYLINE" => {
                let flags = e.num(70).unwrap_or(0.0) as i64;
                if flags & (16 | 32 | 64) != 0 {
                    g.skip("POLYLINE (polygon/polyface mesh, partial)");
                    continue;
                }
                if e.has_ocs_extrusion() {
                    g.skip("POLYLINE (OCS extrusion, partial)");
                    continue;
                }
                push_polyline(g, &e.vertices, flags & 1 != 0, layer, xf, full);
            }
            "ARC" | "CIRCLE" => {
                if e.has_ocs_extrusion() {
                    g.skip(&format!("{} (OCS extrusion, partial)", e.kind));
                    continue;
                }
                let centre = e.point(10);
                let radius = e.num(40).unwrap_or(0.0);
                if radius <= 0.0 || !radius.is_finite() {
                    g.skip(&format!("{} (invalid radius)", e.kind));
                    continue;
                }
                let (start, sweep) = if e.kind == "CIRCLE" {
                    (0.0, std::f64::consts::TAU)
                } else {
                    let s = e.num(50).unwrap_or(0.0).to_radians();
                    let mut en = e.num(51).unwrap_or(360.0).to_radians();
                    while en <= s {
                        en += std::f64::consts::TAU;
                    }
                    (s, en - s)
                };
                let pts = arc_points(centre, radius, start, sweep, full);
                for w in pts.windows(2) {
                    g.segs.push(Seg {
                        a: xf.apply(w[0]),
                        b: xf.apply(w[1]),
                        layer: layer.to_string(),
                        face_edge: false,
                    });
                    g.arc_segments_created += 1;
                }
            }
            "INSERT" => {
                if depth >= 1 {
                    g.nested_inserts_skipped += 1;
                    g.skip("INSERT (nested in block, partial)");
                    continue;
                }
                let name = e.text(2).unwrap_or("").to_ascii_uppercase();
                let Some((base, block_ents)) = parsed.blocks.get(&name) else {
                    g.skip("INSERT (block not defined)");
                    continue;
                };
                let at = e.point(10);
                let sx = e.num(41).unwrap_or(1.0);
                let sy = e.num(42).unwrap_or(1.0);
                let sz = e.num(43).unwrap_or(1.0);
                let rot = e.num(50).unwrap_or(0.0).to_radians();
                let cols = (e.num(70).unwrap_or(1.0) as i64).clamp(1, 1000);
                let rows = (e.num(71).unwrap_or(1.0) as i64).clamp(1, 1000);
                let col_sp = e.num(44).unwrap_or(0.0);
                let row_sp = e.num(45).unwrap_or(0.0);
                let (sin, cos) = rot.sin_cos();
                for r in 0..rows {
                    for c in 0..cols {
                        // translate(at + grid) · rotZ · scale · translate(−base)
                        let local = Affine {
                            m: [
                                [cos * sx, -sin * sy, 0.0],
                                [sin * sx, cos * sy, 0.0],
                                [0.0, 0.0, sz],
                            ],
                            t: [
                                at[0] + c as f64 * col_sp
                                    - (cos * sx * base[0] - sin * sy * base[1]),
                                at[1] + r as f64 * row_sp
                                    - (sin * sx * base[0] + cos * sy * base[1]),
                                at[2] - sz * base[2],
                            ],
                        };
                        gen_entities(
                            block_ents,
                            parsed,
                            &xf.compose(&local),
                            depth + 1,
                            Some(layer),
                            full,
                            g,
                        );
                    }
                }
                g.inserts_expanded += 1;
            }
            "3DFACE" => {
                let pts = [e.point(10), e.point(11), e.point(12), e.point(13)];
                let n = if pts[3] == pts[2] { 3 } else { 4 };
                for i in 0..n {
                    g.segs.push(Seg {
                        a: xf.apply(pts[i]),
                        b: xf.apply(pts[(i + 1) % n]),
                        layer: layer.to_string(),
                        face_edge: true,
                    });
                }
            }
            // Everything else is reported, never silently dropped.
            other => g.skip(other),
        }
    }
}

struct Generated {
    g: Gen,
    preview: DxfPreview,
}

fn generate(text: &str, options: &DxfImportOptions) -> Generated {
    let parsed = parse_dxf(text);
    let full = options.arc_segments.clamp(4, 720);
    let mut g = Gen::default();
    gen_entities(
        &parsed.entities,
        &parsed,
        &Affine::identity(),
        0,
        None,
        full,
        &mut g,
    );
    let (unit_name, unit_scale, unit_from_file) =
        match parsed.insunits.and_then(insunits_name_scale) {
            Some((name, scale)) => (name.to_string(), scale, true),
            None => {
                let scale = if options.assumed_scale > 0.0 && options.assumed_scale.is_finite() {
                    options.assumed_scale
                } else {
                    0.001
                };
                let name = if (scale - 0.001).abs() < 1e-12 {
                    "mm (assumed)"
                } else if (scale - 1.0).abs() < 1e-12 {
                    "m (assumed)"
                } else {
                    "assumed scale"
                };
                (name.to_string(), scale, false)
            }
        };
    // Scale drawing units → metres.
    for s in &mut g.segs {
        for p in [&mut s.a, &mut s.b] {
            *p = [p[0] * unit_scale, p[1] * unit_scale, p[2] * unit_scale];
        }
    }
    for (p, _) in &mut g.points {
        *p = [p[0] * unit_scale, p[1] * unit_scale, p[2] * unit_scale];
    }
    let mut layer_counts: Vec<(String, usize)> = Vec::new();
    let mut segments = 0;
    let mut ignored = 0;
    let mut face_edges = 0;
    for s in &g.segs {
        Gen::count(&mut layer_counts, &s.layer);
        if s.face_edge {
            face_edges += 1;
        } else if s.layer.eq_ignore_ascii_case("DEFORMED")
            || options.kind_of(&s.layer) == LayerKind::Ignore
        {
            ignored += 1;
        } else {
            segments += 1;
        }
    }
    layer_counts.sort_by_key(|a| a.0.to_ascii_uppercase());
    let mut skipped = g.skipped.clone();
    if face_edges > 0 {
        skipped.push(("3DFACE (plate outline, underlay only)".into(), face_edges));
    }
    if ignored > 0 {
        skipped.push(("ignored layer / DEFORMED".into(), ignored));
    }
    let mut warnings = Vec::new();
    if !unit_from_file {
        warnings.push(format!(
            "no usable $INSUNITS in file; assuming {unit_name} (×{unit_scale} to metres)"
        ));
    }
    if g.nested_inserts_skipped > 0 {
        warnings.push(format!(
            "{} nested INSERT(s) inside blocks not expanded (partial: one level only)",
            g.nested_inserts_skipped
        ));
    }
    let preview = DxfPreview {
        insunits: parsed.insunits,
        unit_name,
        unit_scale,
        unit_from_file,
        entity_counts: g.entity_counts.clone(),
        layer_counts,
        skipped,
        segments,
        points: g.points.len(),
        arc_segments_created: g.arc_segments_created,
        inserts_expanded: g.inserts_expanded,
        nested_inserts_skipped: g.nested_inserts_skipped,
        ignored_segments: ignored,
        warnings,
    };
    Generated { g, preview }
}

/// Preview a DXF file without importing: units, entity/layer counts
/// and the explicit skipped list (M4a item ①).
pub fn preview_dxf(text: &str, options: &DxfImportOptions) -> DxfPreview {
    generate(text, options).preview
}

/// Import a DXF drawing into a model (M4a): LINE / LWPOLYLINE /
/// POLYLINE (bulge arcs discretised) / ARC / CIRCLE / INSERT (one
/// level) become members per the layer mapping; POINTs become nodes.
/// `materials` / `sections` are the open model's library, used to
/// resolve mapping names; resolved entries are copied into the
/// imported model so a replace-import keeps them and a merge offsets
/// them like any other library entry.
pub fn import_dxf_with(
    text: &str,
    options: &DxfImportOptions,
    materials: &[MaterialProp],
    sections: &[SectionProp],
) -> Result<(EditModel, ImportReport, DxfPreview), String> {
    let Generated { g, preview } = generate(text, options);
    let tol = if options.tol_m > 0.0 && options.tol_m.is_finite() {
        options.tol_m
    } else {
        DEFAULT_MERGE_TOL_MM / 1000.0
    };
    let mut report = ImportReport::default();
    report.warnings.extend(preview.warnings.iter().cloned());
    for (reason, n) in &preview.skipped {
        report.warnings.push(format!("skipped {n} × {reason}"));
    }
    // Node merging with a spatial hash on the tolerance grid (the old
    // linear scan is O(n²) on drawing-size inputs).
    let mut nodes: Vec<EditNode> = Vec::new();
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let cell = |v: f64| (v / tol).floor() as i64;
    let node_at = |nodes: &mut Vec<EditNode>,
                   grid: &mut HashMap<(i64, i64, i64), Vec<usize>>,
                   p: [f64; 3]|
     -> NodeId {
        let (cx, cy, cz) = (cell(p[0]), cell(p[1]), cell(p[2]));
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(ids) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &i in ids {
                            let n = &nodes[i];
                            if (n.x - p[0]).abs() <= tol
                                && (n.y - p[1]).abs() <= tol
                                && (n.z - p[2]).abs() <= tol
                            {
                                return n.id;
                            }
                        }
                    }
                }
            }
        }
        let id = NodeId(nodes.len() as u32);
        grid.entry((cx, cy, cz)).or_default().push(nodes.len());
        nodes.push(EditNode {
            id,
            x: p[0],
            y: p[1],
            z: p[2],
        });
        id
    };
    for (p, layer) in &g.points {
        if layer.eq_ignore_ascii_case("DEFORMED") || options.kind_of(layer) == LayerKind::Ignore {
            continue;
        }
        node_at(&mut nodes, &mut grid, *p);
    }
    // Resolve mapping names against the library once per layer.
    let mut copied_materials: Vec<MaterialProp> = Vec::new();
    let mut copied_sections: Vec<SectionProp> = Vec::new();
    let mut layer_props: HashMap<String, (Option<MaterialId>, Option<SectionId>)> = HashMap::new();
    for m in &options.mappings {
        let mut mat_id = None;
        if let Some(name) = &m.material {
            match materials.iter().find(|x| x.name.eq_ignore_ascii_case(name)) {
                Some(found) => {
                    mat_id = Some(found.id);
                    if !copied_materials.iter().any(|x| x.id == found.id) {
                        copied_materials.push(found.clone());
                    }
                }
                None => report.warnings.push(format!(
                    "layer {}: material '{name}' not in the model library; steel default kept",
                    m.layer
                )),
            }
        }
        let mut sec_id = None;
        if let Some(name) = &m.section {
            match sections.iter().find(|x| x.name.eq_ignore_ascii_case(name)) {
                Some(found) => {
                    sec_id = Some(found.id);
                    if !copied_sections.iter().any(|x| x.id == found.id) {
                        copied_sections.push(found.clone());
                    }
                }
                None => report.warnings.push(format!(
                    "layer {}: section '{name}' not in the model library; steel default kept",
                    m.layer
                )),
            }
        }
        layer_props.insert(m.layer.to_ascii_uppercase(), (mat_id, sec_id));
    }

    let steel = FrameSection3D::new(206.0e9, 79.0e9, 1.0e-3, 2.0e-6, 1.0e-6, 3.0e-6)
        .map_err(|e| format!("{e:?}"))?;
    let mut members: Vec<EditMember> = Vec::new();
    let mut seen: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
    let mut zero_len = 0usize;
    let mut duplicates = 0usize;
    for s in &g.segs {
        if s.face_edge
            || s.layer.eq_ignore_ascii_case("DEFORMED")
            || options.kind_of(&s.layer) == LayerKind::Ignore
        {
            continue;
        }
        let a = node_at(&mut nodes, &mut grid, s.a);
        let b = node_at(&mut nodes, &mut grid, s.b);
        if a == b {
            zero_len += 1;
            continue;
        }
        let key = if a.0 < b.0 { (a.0, b.0) } else { (b.0, a.0) };
        if !seen.insert(key) {
            duplicates += 1;
            continue;
        }
        let kind = options.kind_of(&s.layer);
        let (material, section_id) = layer_props
            .get(&s.layer.to_ascii_uppercase())
            .copied()
            .unwrap_or((None, None));
        // Solver values follow the resolved library entries (the same
        // sync `assign_properties` performs).
        let (mut e, mut g, mut area, mut iy, mut iz, mut j) =
            (206.0e9, 79.0e9, 1.0e-3, 2.0e-6, 1.0e-6, 3.0e-6);
        let mut density = 7850.0;
        if let Some(mid) = material
            && let Some(mat) = copied_materials.iter().find(|x| x.id == mid)
        {
            e = mat.e;
            g = mat.g;
            density = mat.density;
        }
        if let Some(sid) = section_id
            && let Some(sec) = copied_sections.iter().find(|x| x.id == sid)
        {
            area = sec.values.area;
            iy = sec.values.iy;
            iz = sec.values.iz;
            j = sec.values.j;
        }
        let section = FrameSection3D::new(e, g, area, iy, iz, j).unwrap_or(steel);
        members.push(EditMember {
            id: MemberId(members.len() as u32),
            node_i: a,
            node_j: b,
            // Columns are usually vertical: a horizontal reference
            // keeps the local axes defined (beams keep +Z).
            ref_vec: if kind == LayerKind::Column {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            },
            section,
            density,
            releases: if kind == LayerKind::Truss {
                [true; 6]
            } else {
                [false; 6]
            },
            material,
            section_id,
        });
    }
    if zero_len > 0 {
        report.warnings.push(format!(
            "skipped {zero_len} zero-length segment(s) after merging"
        ));
    }
    if duplicates > 0 {
        report
            .warnings
            .push(format!("skipped {duplicates} duplicate segment(s)"));
    }
    if nodes.is_empty() {
        return Err(
            "no importable DXF entities found (LINE/LWPOLYLINE/POLYLINE/ARC/CIRCLE/INSERT/POINT)"
                .into(),
        );
    }
    report.nodes = nodes.len();
    report.members = members.len();
    report.materials = copied_materials.len();
    report.sections = copied_sections.len();
    report.warnings.push(
        "DXF import: supports/loads are not in a drawing; members without a layer mapping get steel defaults"
            .into(),
    );
    let n_nodes = nodes.len() as u32;
    let n_members = members.len() as u32;
    let mut model = EditModel::from_parts(
        nodes,
        members,
        Vec::new(),
        vec![Default::default()],
        Vec::new(),
        crate::edit_model::LoadCaseId(0),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        1,
        0,
        n_nodes,
        n_members,
    );
    model.set_property_parts(copied_materials, copied_sections, Vec::new());
    Ok((model, report, preview))
}

/// Import a wireframe DXF (compatibility wrapper): units from
/// `$INSUNITS` when present, otherwise metres (the historical
/// behaviour — our own export writes `$INSUNITS 6`).  The dialog path
/// uses [`import_dxf_with`] and defaults an absent unit to mm.
pub fn import_dxf(text: &str, tol: f64) -> Result<(EditModel, ImportReport), String> {
    let options = DxfImportOptions {
        tol_m: tol,
        assumed_scale: 1.0,
        ..Default::default()
    };
    let (model, report, _) = import_dxf_with(text, &options, &[], &[])?;
    Ok((model, report))
}

// ── DXF underlay （底图描图， M4a item ③) ─────────────────────────────

/// One underlay reference stored in the project file: **path +
/// transform only** (M4a decision 4 — the drawing content is not
/// embedded; a missing file is shown as invalid, never an error).
/// The underlay is a read-only reference layer: it is not part of the
/// model and never enters the undo stack.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct UnderlayRef {
    pub path: String,
    pub visible: bool,
    /// 0..=1 line opacity (GUI-editable).
    pub opacity: f32,
    /// Offset in metres (GUI-editable).
    pub offset: [f64; 3],
    /// Extra scale on top of the unit conversion (GUI-editable).
    pub scale: f64,
    /// Rotation about +Z, degrees (GUI-editable).
    pub rotation_deg: f64,
    /// Drawing-unit → metre scale resolved at load time (from
    /// `$INSUNITS` or the dialog assumption); stored so a reload does
    /// not silently change size if the assumption changes.
    pub unit_scale: f64,
    /// Arc discretisation used for the reference linework.
    pub arc_segments: u32,
}

impl Default for UnderlayRef {
    fn default() -> Self {
        Self {
            path: String::new(),
            visible: true,
            opacity: Self::DEFAULT_OPACITY,
            offset: [0.0; 3],
            scale: 1.0,
            rotation_deg: 0.0,
            unit_scale: 0.001,
            arc_segments: DEFAULT_ARC_SEGMENTS,
        }
    }
}

impl UnderlayRef {
    pub const DEFAULT_OPACITY: f32 = 0.55;

    pub fn new(path: String, unit_scale: f64, arc_segments: u32) -> Self {
        Self {
            path,
            unit_scale,
            arc_segments,
            ..Default::default()
        }
    }

    /// Clamp hand-edited values; non-finite → defaults.
    pub fn sanitized(mut self) -> Self {
        if !self.opacity.is_finite() {
            self.opacity = Self::DEFAULT_OPACITY;
        }
        self.opacity = self.opacity.clamp(0.0, 1.0);
        for v in &mut self.offset {
            if !v.is_finite() {
                *v = 0.0;
            }
        }
        if !(self.scale.is_finite() && self.scale != 0.0) {
            self.scale = 1.0;
        }
        if !self.rotation_deg.is_finite() {
            self.rotation_deg = 0.0;
        }
        if !(self.unit_scale.is_finite() && self.unit_scale > 0.0) {
            self.unit_scale = 0.001;
        }
        self.arc_segments = self.arc_segments.clamp(4, 720);
        self
    }

    /// Drawing point (already in metres) → model coordinates:
    /// scale, rotate about +Z, offset.
    pub fn transform(&self, p: [f64; 3]) -> [f64; 3] {
        let (sin, cos) = self.rotation_deg.to_radians().sin_cos();
        let x = p[0] * self.scale;
        let y = p[1] * self.scale;
        [
            x * cos - y * sin + self.offset[0],
            x * sin + y * cos + self.offset[1],
            p[2] * self.scale + self.offset[2],
        ]
    }
}

/// Reference linework of an underlay: segments in metres (unit scale
/// applied, transform not yet), plus the preview report.  Linework
/// One underlay linework segment (metres, untransformed).
pub type UnderlaySegment = ([f64; 3], [f64; 3]);

/// only — text/dimensions/hatches are counted as skipped, 3DFACE
/// edges are included.
pub fn underlay_segments(
    text: &str,
    assumed_scale: f64,
    arc_segments: u32,
) -> (Vec<UnderlaySegment>, DxfPreview) {
    let options = DxfImportOptions {
        arc_segments,
        assumed_scale,
        ..Default::default()
    };
    let Generated { g, preview } = generate(text, &options);
    let segs = g
        .segs
        .iter()
        .filter(|s| !s.layer.eq_ignore_ascii_case("DEFORMED"))
        .map(|s| (s.a, s.b))
        .collect();
    (segs, preview)
}

/// What an underlay snap point is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnderlaySnap {
    Endpoint,
    Midpoint,
    Intersection,
}

impl UnderlaySnap {
    pub const fn label(self) -> &'static str {
        match self {
            UnderlaySnap::Endpoint => "Underlay endpoint",
            UnderlaySnap::Midpoint => "Underlay mid-point",
            UnderlaySnap::Intersection => "Underlay intersection",
        }
    }
}

/// Snap points of transformed underlay segments: endpoints, mid-points
/// and segment intersections (plan XY projection; z interpolated).
/// Intersections use a uniform grid over segment bounding boxes so a
/// large drawing does not degenerate to O(n²); the result is capped
/// at `max_intersections` (the cap is reported by the caller when hit
/// — see the returned flag).
pub fn underlay_snap_points(
    segments: &[([f64; 3], [f64; 3])],
    max_intersections: usize,
) -> (Vec<([f64; 3], UnderlaySnap)>, bool) {
    let mut out: Vec<([f64; 3], UnderlaySnap)> = Vec::new();
    for (a, b) in segments {
        out.push((*a, UnderlaySnap::Endpoint));
        out.push((*b, UnderlaySnap::Endpoint));
        out.push((
            [
                (a[0] + b[0]) * 0.5,
                (a[1] + b[1]) * 0.5,
                (a[2] + b[2]) * 0.5,
            ],
            UnderlaySnap::Midpoint,
        ));
    }
    // Grid buckets by bounding box; cell = median segment length-ish
    // (mean of bbox diagonal, clamped away from zero).
    let mut capped = false;
    if segments.len() > 1 && max_intersections > 0 {
        let mean_diag: f64 = segments
            .iter()
            .map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]))
            .sum::<f64>()
            / segments.len() as f64;
        let cell_size = mean_diag.max(1e-9);
        let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (i, (a, b)) in segments.iter().enumerate() {
            let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
            let (y0, y1) = (a[1].min(b[1]), a[1].max(b[1]));
            let (cx0, cx1) = (
                (x0 / cell_size).floor() as i64,
                (x1 / cell_size).floor() as i64,
            );
            let (cy0, cy1) = (
                (y0 / cell_size).floor() as i64,
                (y1 / cell_size).floor() as i64,
            );
            // A very long segment would flood the grid; cap its span
            // (it still intersects via the other segment's buckets
            // only when that one is short — long/long pairs far apart
            // in the grid are the partial case, documented).
            if cx1 - cx0 > 64 || cy1 - cy0 > 64 {
                continue;
            }
            for cx in cx0..=cx1 {
                for cy in cy0..=cy1 {
                    buckets.entry((cx, cy)).or_default().push(i);
                }
            }
        }
        let mut tested: std::collections::HashSet<(usize, usize)> =
            std::collections::HashSet::new();
        let mut found = 0usize;
        'outer: for ids in buckets.values() {
            for (ii, &i) in ids.iter().enumerate() {
                for &j in &ids[ii + 1..] {
                    if !tested.insert((i.min(j), i.max(j))) {
                        continue;
                    }
                    if let Some(p) = segment_intersection(segments[i], segments[j]) {
                        out.push((p, UnderlaySnap::Intersection));
                        found += 1;
                        if found >= max_intersections {
                            capped = true;
                            break 'outer;
                        }
                    }
                }
            }
        }
    }
    (out, capped)
}

/// Proper crossing of two segments in plan projection (shared
/// endpoints are endpoint snaps already, not intersections).
fn segment_intersection(s1: ([f64; 3], [f64; 3]), s2: ([f64; 3], [f64; 3])) -> Option<[f64; 3]> {
    let (a, b) = s1;
    let (c, d) = s2;
    let r = [b[0] - a[0], b[1] - a[1]];
    let s = [d[0] - c[0], d[1] - c[1]];
    let denom = r[0] * s[1] - r[1] * s[0];
    if denom.abs() <= 1e-12 * (r[0].hypot(r[1]) * s[0].hypot(s[1])).max(1e-300) {
        return None; // parallel / collinear
    }
    let qp = [c[0] - a[0], c[1] - a[1]];
    let t = (qp[0] * s[1] - qp[1] * s[0]) / denom;
    let u = (qp[0] * r[1] - qp[1] * r[0]) / denom;
    let eps = 1e-9;
    if t <= eps || t >= 1.0 - eps || u <= eps || u >= 1.0 - eps {
        return None;
    }
    Some([
        a[0] + t * r[0],
        a[1] + t * r[1],
        (a[2] + t * (b[2] - a[2]) + c[2] + u * (d[2] - c[2])) * 0.5,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::PresetModel;

    fn opts() -> DxfImportOptions {
        DxfImportOptions {
            tol_m: 1e-6,
            assumed_scale: 1.0,
            ..Default::default()
        }
    }

    #[test]
    fn portal_dxf_round_trip() {
        let model = PresetModel::Portal.build_edit();
        let dxf = export_dxf(&model, DxfOptions::default(), None);
        assert!(dxf.contains("AC1009"));
        assert_eq!(dxf.matches("\nLINE\n").count(), model.n_members());
        assert_eq!(dxf.matches("\nPOINT\n").count(), model.n_nodes());
        let (_back, report) = import_dxf(&dxf, 1e-6).unwrap();
        assert_eq!(report.nodes, model.n_nodes());
        assert_eq!(report.members, model.n_members());
    }

    #[test]
    fn deformed_layer_written_and_skipped_on_import() {
        let model = PresetModel::Portal.build_edit();
        let disp = vec![0.01; 6 * model.n_nodes()];
        let dxf = export_dxf(
            &model,
            DxfOptions {
                deformed: true,
                deformed_scale: 10.0,
            },
            Some(&disp),
        );
        assert!(dxf.contains("DEFORMED"));
        assert_eq!(dxf.matches("\nLINE\n").count(), model.n_members() * 2);
        let (_, report) = import_dxf(&dxf, 1e-6).unwrap();
        assert_eq!(report.members, model.n_members());
        assert_eq!(report.nodes, model.n_nodes());
        // The skip is explicit in the preview, not silent (M4a).
        let preview = preview_dxf(&dxf, &opts());
        assert!(preview.ignored_segments > 0);
        assert!(
            preview.skipped.iter().any(|(r, _)| r.contains("DEFORMED")),
            "{:?}",
            preview.skipped
        );
    }

    #[test]
    fn import_tolerance_merges_endpoints() {
        let dxf = "  0\nSECTION\n  2\nENTITIES\n  0\nLINE\n  8\nBEAMS\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n4.0\n 21\n0.0\n 31\n0.0\n  0\nLINE\n  8\nBEAMS\n 10\n4.0000001\n 20\n0.0\n 30\n0.0\n 11\n4.0\n 21\n0.0\n 31\n3.0\n  0\nENDSEC\n  0\nEOF\n";
        let (m, report) = import_dxf(dxf, 1e-4).unwrap();
        assert_eq!(report.nodes, 3);
        assert_eq!(report.members, 2);
        assert_eq!(m.n_nodes(), 3);
        assert!(import_dxf("  0\nEOF\n", 1e-6).is_err());
    }

    /// Hand-written fixture: LWPOLYLINE with a bulge semicircle
    /// (bulge 1, CCW → below the chord), closed POLYLINE, ARC,
    /// CIRCLE, TEXT + DIMENSION (skipped, reported).
    const FIXTURE_ENTITIES: &str = "\
  0\nSECTION\n  2\nHEADER\n  9\n$INSUNITS\n 70\n6\n  0\nENDSEC\n\
  0\nSECTION\n  2\nENTITIES\n\
  0\nLWPOLYLINE\n  8\nBEAM\n 90\n2\n 70\n0\n 10\n0.0\n 20\n0.0\n 42\n1.0\n 10\n2.0\n 20\n0.0\n\
  0\nPOLYLINE\n  8\nCOL\n 70\n1\n\
  0\nVERTEX\n  8\nCOL\n 10\n5.0\n 20\n0.0\n 30\n0.0\n\
  0\nVERTEX\n  8\nCOL\n 10\n6.0\n 20\n0.0\n 30\n0.0\n\
  0\nVERTEX\n  8\nCOL\n 10\n6.0\n 20\n1.0\n 30\n0.0\n\
  0\nSEQEND\n  8\nCOL\n\
  0\nARC\n  8\nBEAM\n 10\n10.0\n 20\n0.0\n 30\n0.0\n 40\n1.0\n 50\n0.0\n 51\n90.0\n\
  0\nCIRCLE\n  8\nBEAM\n 10\n14.0\n 20\n0.0\n 30\n0.0\n 40\n0.5\n\
  0\nTEXT\n  8\nNOTE\n 10\n0.0\n 20\n5.0\n  1\nhello\n\
  0\nDIMENSION\n  8\nDIM\n 10\n0.0\n 20\n6.0\n\
  0\nENDSEC\n  0\nEOF\n";

    #[test]
    fn entities_discretised_and_skips_reported() {
        let preview = preview_dxf(FIXTURE_ENTITIES, &opts());
        assert_eq!(preview.insunits, Some(6));
        assert!(preview.unit_from_file);
        assert_eq!(preview.unit_scale, 1.0);
        // Bulge semicircle: 18 of 36; arc 90°: 9; circle: 36.
        assert_eq!(preview.arc_segments_created, 18 + 9 + 36);
        // + closed polyline 3 edges.
        assert_eq!(preview.segments, 18 + 9 + 36 + 3);
        assert!(preview.skipped.contains(&("TEXT".into(), 1)));
        assert!(preview.skipped.contains(&("DIMENSION".into(), 1)));
        assert!(preview.entity_counts.contains(&("LWPOLYLINE".into(), 1)));
        assert!(preview.layer_counts.contains(&("COL".into(), 3)));

        let (model, report, _) = import_dxf_with(FIXTURE_ENTITIES, &opts(), &[], &[]).unwrap();
        assert_eq!(report.members, preview.segments);
        // Bulge CCW from (0,0) to (2,0) dips to y = −1.
        let min_y = model
            .nodes()
            .iter()
            .map(|n| n.y)
            .fold(f64::INFINITY, f64::min);
        assert!((min_y + 1.0).abs() < 1e-9, "min_y {min_y}");
        assert!(
            report
                .warnings
                .iter()
                .any(|w| w.contains("skipped 1 × TEXT"))
        );
    }

    #[test]
    fn arc_segments_gui_value_changes_discretisation() {
        let mut o = opts();
        o.arc_segments = 8;
        let preview = preview_dxf(FIXTURE_ENTITIES, &o);
        // Semicircle 4, quarter arc 2, circle 8, polyline 3.
        assert_eq!(preview.segments, 4 + 2 + 8 + 3);
    }

    /// INSERT one level (scaled/rotated, layer-0 inheritance) plus a
    /// nested INSERT inside the block (partial, reported).
    const FIXTURE_INSERT: &str = "\
  0\nSECTION\n  2\nBLOCKS\n\
  0\nBLOCK\n  8\n0\n  2\nINNER\n 10\n0.0\n 20\n0.0\n 30\n0.0\n\
  0\nLINE\n  8\n0\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n1.0\n 21\n0.0\n 31\n0.0\n\
  0\nENDBLK\n  8\n0\n\
  0\nBLOCK\n  8\n0\n  2\nOUTER\n 10\n1.0\n 20\n1.0\n 30\n0.0\n\
  0\nLINE\n  8\nWALL\n 10\n1.0\n 20\n1.0\n 30\n0.0\n 11\n3.0\n 21\n1.0\n 31\n0.0\n\
  0\nINSERT\n  8\nWALL\n  2\nINNER\n 10\n5.0\n 20\n5.0\n 30\n0.0\n\
  0\nENDBLK\n  8\n0\n\
  0\nENDSEC\n\
  0\nSECTION\n  2\nENTITIES\n\
  0\nINSERT\n  8\nFRAME\n  2\nOUTER\n 10\n10.0\n 20\n0.0\n 30\n0.0\n 41\n2.0\n 42\n2.0\n 50\n90.0\n\
  0\nINSERT\n  8\nFRAME\n  2\nMISSING\n 10\n0.0\n 20\n0.0\n 30\n0.0\n\
  0\nENDSEC\n  0\nEOF\n";

    #[test]
    fn insert_expands_one_level_nested_reported() {
        let (model, report, preview) = import_dxf_with(FIXTURE_INSERT, &opts(), &[], &[]).unwrap();
        assert_eq!(preview.inserts_expanded, 1);
        assert_eq!(preview.nested_inserts_skipped, 1);
        assert!(
            preview
                .skipped
                .iter()
                .any(|(r, n)| r.contains("nested") && *n == 1)
        );
        assert!(
            preview
                .skipped
                .iter()
                .any(|(r, _)| r.contains("not defined"))
        );
        // OUTER line (1,1)-(3,1), base (1,1), scale 2, rot 90°,
        // inserted at (10,0): (10,0) → (10,4).
        assert_eq!(report.members, 1);
        let ys: Vec<f64> = model.nodes().iter().map(|n| n.y).collect();
        assert!(ys.iter().any(|y| (y - 4.0).abs() < 1e-9), "{ys:?}");
        assert!(model.nodes().iter().all(|n| (n.x - 10.0).abs() < 1e-9));
    }

    #[test]
    fn insunits_mm_m_and_absent() {
        let line = |header: &str| {
            format!(
                "{header}  0\nSECTION\n  2\nENTITIES\n  0\nLINE\n  8\nB\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n4000.0\n 21\n0.0\n 31\n0.0\n  0\nENDSEC\n  0\nEOF\n"
            )
        };
        let mm = line("  0\nSECTION\n  2\nHEADER\n  9\n$INSUNITS\n 70\n4\n  0\nENDSEC\n");
        let (m, _, p) = import_dxf_with(&mm, &opts(), &[], &[]).unwrap();
        assert_eq!(p.unit_name, "mm");
        assert!(p.unit_from_file);
        assert!((m.nodes()[1].x - 4.0).abs() < 1e-12);

        // No $INSUNITS: the dialog assumption (default mm) applies and
        // is stated; with an m assumption the same file is 4000 m.
        let none = line("");
        let mut o = opts();
        o.assumed_scale = 0.001;
        let (m, report, p) = import_dxf_with(&none, &o, &[], &[]).unwrap();
        assert!(!p.unit_from_file);
        assert!((m.nodes()[1].x - 4.0).abs() < 1e-12);
        assert!(report.warnings.iter().any(|w| w.contains("$INSUNITS")));
        o.assumed_scale = 1.0;
        let (m, _, _) = import_dxf_with(&none, &o, &[], &[]).unwrap();
        assert!((m.nodes()[1].x - 4000.0).abs() < 1e-9);
        // Unitless code 0 behaves like absent.
        let zero = line("  0\nSECTION\n  2\nHEADER\n  9\n$INSUNITS\n 70\n0\n  0\nENDSEC\n");
        assert!(!preview_dxf(&zero, &o).unit_from_file);
    }

    #[test]
    fn layer_mapping_kind_ignore_and_library_names() {
        let dxf = "\
  0\nSECTION\n  2\nENTITIES\n\
  0\nLINE\n  8\nBEAM-L\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n4.0\n 21\n0.0\n 31\n0.0\n\
  0\nLINE\n  8\nCOL-L\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n0.0\n 21\n0.0\n 31\n3.0\n\
  0\nLINE\n  8\nBRACE\n 10\n4.0\n 20\n0.0\n 30\n0.0\n 11\n0.0\n 21\n0.0\n 31\n3.0\n\
  0\nLINE\n  8\nAXIS\n 10\n-1.0\n 20\n0.0\n 30\n0.0\n 11\n5.0\n 21\n0.0\n 31\n0.0\n\
  0\nENDSEC\n  0\nEOF\n";
        let mat = crate::properties::MaterialProp::user(
            crate::properties::MaterialId(7),
            "Q355",
            206.0e9,
            0.3,
            7850.0,
        );
        let mut o = opts();
        o.mappings = vec![
            LayerMapping {
                layer: "COL-L".into(),
                kind: LayerKind::Column,
                section: None,
                material: Some("Q355".into()),
            },
            LayerMapping {
                layer: "BRACE".into(),
                kind: LayerKind::Truss,
                section: Some("NOPE".into()),
                material: None,
            },
            LayerMapping {
                layer: "AXIS".into(),
                kind: LayerKind::Ignore,
                section: None,
                material: None,
            },
        ];
        let (model, report, preview) =
            import_dxf_with(dxf, &o, std::slice::from_ref(&mat), &[]).unwrap();
        assert_eq!(report.members, 3);
        assert_eq!(preview.ignored_segments, 1);
        let col = model
            .members()
            .iter()
            .find(|m| m.material == Some(crate::properties::MaterialId(7)))
            .expect("column carries the resolved material");
        assert_eq!(col.ref_vec, [1.0, 0.0, 0.0]);
        assert_eq!(model.materials().len(), 1, "library entry copied in");
        let truss = model
            .members()
            .iter()
            .find(|m| m.releases.iter().all(|r| *r))
            .expect("brace is a truss member");
        assert_eq!(truss.section_id, None);
        assert!(
            report
                .warnings
                .iter()
                .any(|w| w.contains("section 'NOPE' not in the model library")),
            "{:?}",
            report.warnings
        );
    }

    #[test]
    fn merge_tolerance_default_is_one_mm() {
        // Two lines whose shared end differs by 0.5 mm merge at the
        // 1 mm default; at 0.1 mm they do not.
        let dxf = "\
  0\nSECTION\n  2\nENTITIES\n\
  0\nLINE\n  8\nB\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n4.0\n 21\n0.0\n 31\n0.0\n\
  0\nLINE\n  8\nB\n 10\n4.0005\n 20\n0.0\n 30\n0.0\n 11\n4.0\n 21\n0.0\n 31\n3.0\n\
  0\nENDSEC\n  0\nEOF\n";
        let mut o = DxfImportOptions {
            assumed_scale: 1.0,
            ..Default::default()
        };
        let (_, report, _) = import_dxf_with(dxf, &o, &[], &[]).unwrap();
        assert_eq!(report.nodes, 3);
        o.tol_m = 0.0001;
        let (_, report, _) = import_dxf_with(dxf, &o, &[], &[]).unwrap();
        assert_eq!(report.nodes, 4);
    }

    #[test]
    fn prefs_serde_round_trip_and_sanitize() {
        let mut prefs = DxfPrefs::default();
        assert!(prefs.is_default());
        prefs.tol_mm = 2.5;
        prefs.arc_segments = 48;
        prefs.upsert(LayerMapping {
            layer: "BEAM".into(),
            kind: LayerKind::Beam,
            section: Some("H300".into()),
            material: Some("Q355".into()),
        });
        let json = serde_json::to_string(&prefs).unwrap();
        let back: DxfPrefs = serde_json::from_str(&json).unwrap();
        assert_eq!(back, prefs);
        // Older settings without the field → defaults (additive).
        let old: DxfPrefs = serde_json::from_str("{}").unwrap();
        assert_eq!(old, DxfPrefs::default());
        let bad = DxfPrefs {
            tol_mm: f64::NAN,
            arc_segments: 1,
            intersection_cap: usize::MAX,
            mappings: vec![
                LayerMapping {
                    layer: "A".into(),
                    ..Default::default()
                },
                LayerMapping {
                    layer: "a".into(),
                    ..Default::default()
                },
            ],
        }
        .sanitized();
        assert_eq!(bad.tol_mm, DEFAULT_MERGE_TOL_MM);
        assert_eq!(bad.arc_segments, 4);
        assert_eq!(bad.mappings.len(), 1);
        assert_eq!(bad.intersection_cap, 1_000_000);
    }

    #[test]
    fn underlay_linework_transform_and_snap_points() {
        // Crossing lines + a 3DFACE (edges included) + TEXT (skipped).
        let dxf = "\
  0\nSECTION\n  2\nENTITIES\n\
  0\nLINE\n  8\nWALL\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n4000.0\n 21\n3000.0\n 31\n0.0\n\
  0\nLINE\n  8\nWALL\n 10\n0.0\n 20\n3000.0\n 30\n0.0\n 11\n4000.0\n 21\n0.0\n 31\n0.0\n\
  0\n3DFACE\n  8\nSLAB\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n1000.0\n 21\n0.0\n 31\n0.0\n 12\n1000.0\n 22\n1000.0\n 32\n0.0\n 13\n0.0\n 23\n1000.0\n 33\n0.0\n\
  0\nTEXT\n  8\nNOTE\n 10\n0.0\n 20\n0.0\n  1\nx\n\
  0\nENDSEC\n  0\nEOF\n";
        let (segs, preview) = underlay_segments(dxf, 0.001, 36);
        assert_eq!(segs.len(), 2 + 4);
        assert!(preview.skipped.iter().any(|(r, _)| r == "TEXT"));
        // mm → m applied.
        assert!((segs[0].1[0] - 4.0).abs() < 1e-12);

        let reference = UnderlayRef {
            offset: [10.0, 20.0, 3.0],
            scale: 2.0,
            rotation_deg: 90.0,
            ..UnderlayRef::new("plan.dxf".into(), 0.001, 36)
        };
        // (1,0,0) → scale (2,0) → rot90 (0,2) → offset (10,22,3).
        let p = reference.transform([1.0, 0.0, 0.0]);
        assert!((p[0] - 10.0).abs() < 1e-12 && (p[1] - 22.0).abs() < 1e-12 && p[2] == 3.0);
        // Serde round-trip (project file additive field).
        let json = serde_json::to_string(&reference).unwrap();
        let back: UnderlayRef = serde_json::from_str(&json).unwrap();
        assert_eq!(back, reference);
        let old: UnderlayRef = serde_json::from_str("{\"path\":\"a.dxf\"}").unwrap();
        assert_eq!(old.opacity, UnderlayRef::DEFAULT_OPACITY);
        assert!(old.visible);

        let transformed: Vec<_> = segs
            .iter()
            .map(|(a, b)| (reference.transform(*a), reference.transform(*b)))
            .collect();
        let (points, capped) = underlay_snap_points(&transformed[..2], 100);
        assert!(!capped);
        let crossing = points
            .iter()
            .find(|(_, k)| *k == UnderlaySnap::Intersection)
            .expect("the two diagonals cross");
        // Crossing at drawing (2, 1.5) → scale (4,3) → rot90 (−3,4)
        // → offset (7, 24, 3).
        assert!((crossing.0[0] - 7.0).abs() < 1e-9, "{:?}", crossing.0);
        assert!((crossing.0[1] - 24.0).abs() < 1e-9);
        assert!(points.iter().any(|(_, k)| *k == UnderlaySnap::Endpoint));
        assert!(points.iter().any(|(_, k)| *k == UnderlaySnap::Midpoint));
        // Cap is honoured and reported.
        let (_, capped) = underlay_snap_points(&transformed[..2], 0);
        assert!(!capped);
    }
}
