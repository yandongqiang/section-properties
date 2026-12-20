//! **CSV / TSV table batch import** (MODELING M4b item ④, decisions
//! 5): paste text or read a file, five templates — nodes, elements,
//! sections, materials, nodal loads — with delimiter auto-detection
//! (comma / tab / semicolon), header detection, column mapping,
//! a GUI-editable length-unit scale and coincident-node merge
//! tolerance, an error-row report (line number + reason) with a
//! skip-vs-abort choice, and a dry-run preview (the same code applied
//! to a clone, so the preview can never promise what the apply would
//! not do).  The caller commits the result as one undo step.
//!
//! Deliberately **no xlsx dependency** (M4 decision 5): Excel saves
//! CSV/TSV directly, and paste from Excel arrives tab-delimited.
//! DWG is not read anywhere (save as DXF — M4a).
//!
//! Semantics (documented in the dialog and the manual):
//! - Node / element numbers in the table are the model's numbers: a
//!   new id creates that entity, an existing id updates it (node
//!   coordinates move; an element row re-points / re-assigns).  A
//!   duplicate id inside one batch is an error row.
//! - A node row without an id merges into an existing node within
//!   the merge tolerance (counted as merged), else creates a node.
//! - Section / material references in the element table resolve by
//!   **name** against the model library (case-insensitive); an
//!   unknown name is an error row, never a silent default.
//! - Section / material rows upsert by name (existing name updates).
//! - Nodal loads are kN / kN·m in global axes (same convention as
//!   the AI `nodal_load` command); the optional case column names a
//!   load case, created when missing and reported.  Without a case
//!   column the active case is used.
//! - Lengths (node coordinates, section dimensions) are multiplied
//!   by the unit scale (1 = metres, 0.001 = millimetres).
//!
//! **Partial**: no real PKPM/YJK/Excel sample has calibrated the
//! header aliases yet; quoted-cell support is the common CSV subset
//! (double quotes, `""` escape, no embedded newlines).

use std::collections::{HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::edit_model::{EditModel, MemberId, NodalLoadSpec, NodeId};
use crate::properties::{
    MaterialId, MaterialProp, SectionId, SectionShape, UserShape, ValueSection,
};

/// Status of the M4b table-import defaults (no Civil NX default is
/// documented for these; they are GUI choices).
pub const TABLE_IMPORT_STATUS: &str = "partial";
/// Default length-unit scale (metres — the model unit).
pub const DEFAULT_UNIT_SCALE: f64 = 1.0;
/// Default coincident-node merge tolerance (mm, GUI-editable; same
/// default as the M4a DXF import).
pub const DEFAULT_TABLE_TOL_MM: f64 = 1.0;

/// What happens when a row is invalid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum OnError {
    /// Skip the bad rows, import the rest, report every skip.
    #[default]
    Skip,
    /// Any error row aborts the whole batch (nothing is applied).
    Abort,
}

/// Persisted table-import preferences (local app settings, key
/// `"table_import"`; additive — absent in older settings files →
/// defaults, written only when non-default).  Every value is
/// GUI-editable in the import dialog with a reset.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TableImportPrefs {
    /// Length-unit scale to metres (1 = m, 0.001 = mm).
    pub unit_scale: f64,
    /// Coincident-node merge tolerance (mm).
    pub tol_mm: f64,
    /// Error-row policy.
    pub on_error: OnError,
}

impl Default for TableImportPrefs {
    fn default() -> Self {
        Self {
            unit_scale: DEFAULT_UNIT_SCALE,
            tol_mm: DEFAULT_TABLE_TOL_MM,
            on_error: OnError::Skip,
        }
    }
}

impl TableImportPrefs {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        if !(self.unit_scale.is_finite() && self.unit_scale > 0.0 && self.unit_scale <= 1.0e6) {
            self.unit_scale = DEFAULT_UNIT_SCALE;
        }
        if !(self.tol_mm.is_finite() && (0.0..=10_000.0).contains(&self.tol_mm)) {
            self.tol_mm = DEFAULT_TABLE_TOL_MM;
        }
        self
    }
}

/// The five import templates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TableTemplate {
    #[default]
    Nodes,
    Elements,
    Sections,
    Materials,
    NodalLoads,
}

impl TableTemplate {
    pub const ALL: [TableTemplate; 5] = [
        TableTemplate::Nodes,
        TableTemplate::Elements,
        TableTemplate::Sections,
        TableTemplate::Materials,
        TableTemplate::NodalLoads,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            TableTemplate::Nodes => "Nodes",
            TableTemplate::Elements => "Elements",
            TableTemplate::Sections => "Sections",
            TableTemplate::Materials => "Materials",
            TableTemplate::NodalLoads => "Nodal loads",
        }
    }

    /// Machine name (AI `import_table` `template` field).
    pub const fn key(self) -> &'static str {
        match self {
            TableTemplate::Nodes => "nodes",
            TableTemplate::Elements => "elements",
            TableTemplate::Sections => "sections",
            TableTemplate::Materials => "materials",
            TableTemplate::NodalLoads => "nodal_loads",
        }
    }

    pub fn from_key(key: &str) -> Option<TableTemplate> {
        TableTemplate::ALL
            .into_iter()
            .find(|t| t.key() == key.trim().to_ascii_lowercase())
    }

    /// The template's fields in template-export order.
    pub fn fields(self) -> &'static [FieldSpec] {
        match self {
            TableTemplate::Nodes => NODE_FIELDS,
            TableTemplate::Elements => ELEMENT_FIELDS,
            TableTemplate::Sections => SECTION_FIELDS,
            TableTemplate::Materials => MATERIAL_FIELDS,
            TableTemplate::NodalLoads => LOAD_FIELDS,
        }
    }

    /// A ready-to-edit CSV template (header + example rows) for the
    /// dialog's *Save template* / *Copy template* actions and the
    /// manual examples.  Lengths in metres in the examples.
    pub fn template_csv(self) -> &'static str {
        match self {
            TableTemplate::Nodes => "id,x,y,z\n1,0,0,0\n2,6,0,0\n3,6,0,3.6\n4,0,0,3.6\n",
            TableTemplate::Elements => {
                "id,i,j,section,material,type\n1,1,2,, ,beam\n2,2,3,,,column\n3,3,4,,,beam\n4,4,1,,,column\n"
            }
            TableTemplate::Sections => {
                "name,kind,b,h,tw,tf,d,t\nRECT300x500,rect,0.3,0.5,,,,\nH400x200,i,0.2,0.4,0.008,0.013,,\nPIPE300x10,pipe,,,,,0.3,0.01\n"
            }
            TableTemplate::Materials => {
                "name,e_gpa,nu,density,strength_mpa\nQ355,206,0.3,7850,355\nC40,32.5,0.2,2500,26.8\n"
            }
            TableTemplate::NodalLoads => {
                "node,case,fx,fy,fz,mx,my,mz\n3,DL,0,0,-50,0,0,0\n4,DL,10,0,-50,0,0,0\n"
            }
        }
    }
}

/// One template field: canonical key, whether a value is required,
/// and the header aliases that auto-map to it (lower-case, English +
/// Chinese spreadsheet habits).
#[derive(Debug, Clone, Copy)]
pub struct FieldSpec {
    pub key: &'static str,
    pub required: bool,
    pub aliases: &'static [&'static str],
}

const fn f(key: &'static str, required: bool, aliases: &'static [&'static str]) -> FieldSpec {
    FieldSpec {
        key,
        required,
        aliases,
    }
}

static NODE_FIELDS: &[FieldSpec] = &[
    f(
        "id",
        false,
        &["id", "node", "node_id", "no", "节点", "节点号", "编号"],
    ),
    f("x", true, &["x", "x_m", "x_mm"]),
    f("y", true, &["y", "y_m", "y_mm"]),
    f("z", false, &["z", "z_m", "z_mm", "标高"]),
];

static ELEMENT_FIELDS: &[FieldSpec] = &[
    f(
        "id",
        false,
        &[
            "id",
            "element",
            "elem",
            "element_id",
            "no",
            "单元",
            "单元号",
            "编号",
        ],
    ),
    f("i", true, &["i", "node_i", "ni", "start", "i端", "起点"]),
    f("j", true, &["j", "node_j", "nj", "end", "j端", "终点"]),
    f("section", false, &["section", "sec", "截面", "截面名"]),
    f("material", false, &["material", "mat", "材料", "材料名"]),
    f("type", false, &["type", "kind", "类型"]),
];

static SECTION_FIELDS: &[FieldSpec] = &[
    f("name", true, &["name", "section", "名称", "截面", "截面名"]),
    f("kind", false, &["kind", "type", "shape", "类型", "形状"]),
    f("b", false, &["b", "width", "宽", "宽度"]),
    f("h", false, &["h", "height", "depth", "高", "高度"]),
    f("tw", false, &["tw", "web", "腹板厚"]),
    f("tf", false, &["tf", "flange", "翼缘厚"]),
    f("d", false, &["d", "diameter", "直径"]),
    f("t", false, &["t", "thickness", "壁厚", "厚"]),
    f("area", false, &["area", "a", "面积"]),
    f("iy", false, &["iy", "惯性矩iy"]),
    f("iz", false, &["iz", "惯性矩iz"]),
    f("j", false, &["j", "扭转常数"]),
];

static MATERIAL_FIELDS: &[FieldSpec] = &[
    f(
        "name",
        true,
        &["name", "material", "名称", "材料", "材料名"],
    ),
    f(
        "e_gpa",
        true,
        &["e_gpa", "e", "elastic_modulus", "弹性模量"],
    ),
    f("nu", false, &["nu", "poisson", "泊松比"]),
    f("density", false, &["density", "rho", "密度"]),
    f(
        "strength_mpa",
        false,
        &["strength_mpa", "strength", "fy", "fck", "强度"],
    ),
];

static LOAD_FIELDS: &[FieldSpec] = &[
    f("node", true, &["node", "node_id", "id", "节点", "节点号"]),
    f("case", false, &["case", "load_case", "工况", "荷载工况"]),
    f("fx", false, &["fx"]),
    f("fy", false, &["fy"]),
    f("fz", false, &["fz"]),
    f("mx", false, &["mx"]),
    f("my", false, &["my"]),
    f("mz", false, &["mz"]),
];

/// Options for one table import.
#[derive(Debug, Clone, PartialEq)]
pub struct TableImportOptions {
    /// Length-unit scale to metres.
    pub unit_scale: f64,
    /// Coincident-node merge tolerance (m).
    pub tol_m: f64,
    pub on_error: OnError,
    /// `None` = auto-detect from the first row.
    pub has_header: Option<bool>,
    /// `None` = auto-detect (comma / tab / semicolon).
    pub delimiter: Option<char>,
    /// Column index per template field (`None` entry = unmapped);
    /// `None` overall = auto-map from the header, else positional.
    pub mapping: Option<Vec<Option<usize>>>,
}

impl Default for TableImportOptions {
    fn default() -> Self {
        Self {
            unit_scale: DEFAULT_UNIT_SCALE,
            tol_m: DEFAULT_TABLE_TOL_MM / 1000.0,
            on_error: OnError::Skip,
            has_header: None,
            delimiter: None,
            mapping: None,
        }
    }
}

impl TableImportOptions {
    pub fn from_prefs(prefs: &TableImportPrefs) -> Self {
        Self {
            unit_scale: prefs.unit_scale,
            tol_m: prefs.tol_mm / 1000.0,
            on_error: prefs.on_error,
            ..Default::default()
        }
    }
}

/// One invalid row: 1-based source line + reason (English; the dialog
/// shows it verbatim like the DXF skipped list).
#[derive(Debug, Clone, PartialEq)]
pub struct RowError {
    pub line: usize,
    pub reason: String,
}

/// Import outcome / dry-run preview (same struct: a preview is the
/// report of applying to a clone).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TableImportReport {
    pub template: TableTemplate,
    /// Delimiter actually used (`,` / `\t` / `;`).
    pub delimiter: char,
    pub has_header: bool,
    /// Header cells as written (empty without a header row).
    pub header: Vec<String>,
    /// Column index per template field actually used.
    pub mapping: Vec<Option<usize>>,
    /// Data rows seen (header / blank / comment lines excluded).
    pub rows_total: usize,
    pub rows_ok: usize,
    pub nodes_created: usize,
    pub nodes_updated: usize,
    pub nodes_merged: usize,
    pub elements_created: usize,
    pub elements_updated: usize,
    pub sections_created: usize,
    pub sections_updated: usize,
    pub materials_created: usize,
    pub materials_updated: usize,
    pub loads_set: usize,
    pub cases_created: Vec<String>,
    pub errors: Vec<RowError>,
    pub warnings: Vec<String>,
    /// False when `OnError::Abort` stopped the batch (model untouched).
    pub applied: bool,
}

impl TableImportReport {
    /// One-line summary for the message window.
    pub fn summary(&self) -> String {
        format!(
            "{} table: {}/{} row(s) ok, {} node(s) created / {} updated / {} merged, {} element(s) created / {} updated, {} section(s), {} material(s), {} load(s), {} error row(s)",
            self.template.label(),
            self.rows_ok,
            self.rows_total,
            self.nodes_created,
            self.nodes_updated,
            self.nodes_merged,
            self.elements_created,
            self.elements_updated,
            self.sections_created + self.sections_updated,
            self.materials_created + self.materials_updated,
            self.loads_set,
            self.errors.len()
        )
    }
}

// ── Text parsing ─────────────────────────────────────────────────────

/// Split one line into cells honouring double-quoted CSV fields
/// (`""` = a literal quote).  No embedded newlines (partial).
fn split_cells(line: &str, delim: char) -> Vec<String> {
    let mut cells = Vec::new();
    let mut cur = String::new();
    let mut chars = line.chars().peekable();
    let mut in_quotes = false;
    let mut quoted = false;
    while let Some(c) = chars.next() {
        if in_quotes {
            if c == '"' {
                if chars.peek() == Some(&'"') {
                    chars.next();
                    cur.push('"');
                } else {
                    in_quotes = false;
                }
            } else {
                cur.push(c);
            }
        } else if c == '"' && cur.trim().is_empty() {
            in_quotes = true;
            quoted = true;
            cur.clear();
        } else if c == delim {
            cells.push(if quoted {
                cur.clone()
            } else {
                cur.trim().to_string()
            });
            cur.clear();
            quoted = false;
        } else {
            cur.push(c);
        }
    }
    cells.push(if quoted { cur } else { cur.trim().to_string() });
    cells
}

/// Auto-detect the delimiter from the first data lines: the
/// candidate producing the most columns (ties → comma, then tab).
pub fn detect_delimiter(text: &str) -> char {
    let mut best = (',', 0usize);
    for delim in [',', '\t', ';'] {
        let cols: usize = text
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty() && !l.starts_with('#'))
            .take(5)
            .map(|l| split_cells(l, delim).len())
            .sum();
        if cols > best.1 {
            best = (delim, cols);
        }
    }
    best.0
}

fn is_number(s: &str) -> bool {
    !s.is_empty() && s.parse::<f64>().is_ok()
}

/// Header detection: the first row is a header when any cell matches
/// a known field alias, or when no cell is numeric while the
/// template expects numbers (a name-only first data row of the
/// sections/materials templates still needs an alias hit, so a lone
/// `Q355,...` row is data — its other cells are numeric anyway).
pub fn detect_header(template: TableTemplate, first_row: &[String]) -> bool {
    let aliases: HashSet<&str> = template
        .fields()
        .iter()
        .flat_map(|f| f.aliases.iter().copied())
        .collect();
    let hits = first_row
        .iter()
        .filter(|c| aliases.contains(c.trim().to_ascii_lowercase().as_str()))
        .count();
    if hits > 0 {
        return true;
    }
    !first_row.is_empty() && first_row.iter().all(|c| !is_number(c.trim()))
}

/// Auto column mapping from header cells (alias match, first claim
/// wins); unmapped fields stay `None`.
pub fn suggest_mapping(template: TableTemplate, header: &[String]) -> Vec<Option<usize>> {
    let mut used = vec![false; header.len()];
    template
        .fields()
        .iter()
        .map(|field| {
            let found = header.iter().enumerate().find(|(i, c)| {
                !used[*i]
                    && field
                        .aliases
                        .contains(&c.trim().to_ascii_lowercase().as_str())
            });
            match found {
                Some((i, _)) => {
                    used[i] = true;
                    Some(i)
                }
                None => None,
            }
        })
        .collect()
}

/// Positional mapping (no header): field k ← column k.
fn positional_mapping(template: TableTemplate) -> Vec<Option<usize>> {
    (0..template.fields().len()).map(Some).collect()
}

struct ParsedTable {
    delimiter: char,
    has_header: bool,
    header: Vec<String>,
    mapping: Vec<Option<usize>>,
    /// (1-based line, cells) for data rows.
    rows: Vec<(usize, Vec<String>)>,
}

fn parse_table(template: TableTemplate, text: &str, options: &TableImportOptions) -> ParsedTable {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let delimiter = options.delimiter.unwrap_or_else(|| detect_delimiter(text));
    let mut lines: Vec<(usize, Vec<String>)> = Vec::new();
    for (i, raw) in text.lines().enumerate() {
        let line = raw.trim_end_matches('\r');
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        lines.push((i + 1, split_cells(line, delimiter)));
    }
    let has_header = options.has_header.unwrap_or_else(|| {
        lines
            .first()
            .is_some_and(|(_, cells)| detect_header(template, cells))
    });
    let (header, rows) = if has_header && !lines.is_empty() {
        let (_, h) = lines.remove(0);
        (h, lines)
    } else {
        (Vec::new(), lines)
    };
    let mapping = match &options.mapping {
        Some(m) => {
            let mut m = m.clone();
            m.resize(template.fields().len(), None);
            m
        }
        None if has_header => suggest_mapping(template, &header),
        None => positional_mapping(template),
    };
    ParsedTable {
        delimiter,
        has_header,
        header,
        mapping,
        rows,
    }
}

/// Preview the parse only (delimiter / header / mapping / row count)
/// without touching a model — the dialog's column-mapping preview.
pub fn preview_table_parse(
    template: TableTemplate,
    text: &str,
    options: &TableImportOptions,
) -> TableImportReport {
    let p = parse_table(template, text, options);
    TableImportReport {
        template,
        delimiter: p.delimiter,
        has_header: p.has_header,
        header: p.header,
        mapping: p.mapping,
        rows_total: p.rows.len(),
        ..Default::default()
    }
}

// ── Row access helpers ───────────────────────────────────────────────

struct Row<'a> {
    line: usize,
    cells: &'a [String],
    mapping: &'a [Option<usize>],
    fields: &'static [FieldSpec],
}

impl Row<'_> {
    fn get(&self, key: &str) -> Option<&str> {
        let idx = self.fields.iter().position(|f| f.key == key)?;
        let col = self.mapping.get(idx).copied().flatten()?;
        self.cells
            .get(col)
            .map(|s| s.trim())
            .filter(|s| !s.is_empty())
    }

    fn num(&self, key: &str) -> Result<Option<f64>, String> {
        match self.get(key) {
            None => Ok(None),
            Some(s) => s
                .parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .map(Some)
                .ok_or_else(|| format!("'{key}' is not a number: \"{s}\"")),
        }
    }

    fn req_num(&self, key: &str) -> Result<f64, String> {
        self.num(key)?
            .ok_or_else(|| format!("missing required '{key}'"))
    }

    fn id(&self, key: &str) -> Result<Option<u32>, String> {
        match self.get(key) {
            None => Ok(None),
            Some(s) => {
                // Accept "12" and Excel's "12.0".
                let v: f64 = s
                    .parse()
                    .map_err(|_| format!("'{key}' is not an id: \"{s}\""))?;
                if v.fract() != 0.0 || v < 0.0 || v > u32::MAX as f64 {
                    return Err(format!("'{key}' is not a valid id: \"{s}\""));
                }
                Ok(Some(v as u32))
            }
        }
    }

    fn req_id(&self, key: &str) -> Result<u32, String> {
        self.id(key)?
            .ok_or_else(|| format!("missing required '{key}'"))
    }
}

// ── Coincident-node merger (shared with the IFC import) ─────────────

/// Spatial-hash coincident-point lookup over a growing point list.
pub(crate) struct NodeMerger {
    tol: f64,
    grid: HashMap<(i64, i64, i64), Vec<usize>>,
    points: Vec<[f64; 3]>,
}

impl NodeMerger {
    pub fn new(tol_m: f64) -> Self {
        Self {
            tol: if tol_m > 0.0 && tol_m.is_finite() {
                tol_m
            } else {
                DEFAULT_TABLE_TOL_MM / 1000.0
            },
            grid: HashMap::new(),
            points: Vec::new(),
        }
    }

    fn cell(&self, v: f64) -> i64 {
        (v / self.tol).floor() as i64
    }

    /// Register a point; returns its index.
    pub fn push(&mut self, p: [f64; 3]) -> usize {
        let idx = self.points.len();
        self.grid
            .entry((self.cell(p[0]), self.cell(p[1]), self.cell(p[2])))
            .or_default()
            .push(idx);
        self.points.push(p);
        idx
    }

    /// Index of an existing point within tolerance of `p`, if any.
    pub fn find(&self, p: [f64; 3]) -> Option<usize> {
        let (cx, cy, cz) = (self.cell(p[0]), self.cell(p[1]), self.cell(p[2]));
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(ids) = self.grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &i in ids {
                            let q = self.points[i];
                            if (q[0] - p[0]).abs() <= self.tol
                                && (q[1] - p[1]).abs() <= self.tol
                                && (q[2] - p[2]).abs() <= self.tol
                            {
                                return Some(i);
                            }
                        }
                    }
                }
            }
        }
        None
    }
}

// ── Apply ────────────────────────────────────────────────────────────

/// Validate + apply one table onto `model`.
///
/// Atomicity is the caller's clone (preview = apply to a clone,
/// confirm = commit that clone as one undo step), except
/// [`OnError::Abort`], which is honoured internally: rows are first
/// validated/applied on a scratch clone and only swapped in when
/// error-free, so an aborted batch leaves `model` untouched even
/// without a caller clone.
pub fn apply_table_import(
    model: &mut EditModel,
    template: TableTemplate,
    text: &str,
    options: &TableImportOptions,
) -> TableImportReport {
    if options.on_error == OnError::Abort {
        let mut scratch = model.clone();
        let mut report = apply_inner(&mut scratch, template, text, options);
        if report.errors.is_empty() {
            *model = scratch;
            report.applied = true;
        } else {
            report.applied = false;
            // Counts describe what *would* have happened; zero the
            // created/updated tallies so nobody reads them as done.
            report.rows_ok = 0;
            report.nodes_created = 0;
            report.nodes_updated = 0;
            report.nodes_merged = 0;
            report.elements_created = 0;
            report.elements_updated = 0;
            report.sections_created = 0;
            report.sections_updated = 0;
            report.materials_created = 0;
            report.materials_updated = 0;
            report.loads_set = 0;
            report.cases_created.clear();
        }
        return report;
    }
    let mut report = apply_inner(model, template, text, options);
    report.applied = true;
    report
}

fn apply_inner(
    model: &mut EditModel,
    template: TableTemplate,
    text: &str,
    options: &TableImportOptions,
) -> TableImportReport {
    let parsed = parse_table(template, text, options);
    let mut report = TableImportReport {
        template,
        delimiter: parsed.delimiter,
        has_header: parsed.has_header,
        header: parsed.header.clone(),
        mapping: parsed.mapping.clone(),
        rows_total: parsed.rows.len(),
        ..Default::default()
    };
    if parsed.rows.is_empty() {
        report
            .warnings
            .push("no data rows found (empty table?)".into());
        return report;
    }
    // Required fields must be mapped before any row can succeed.
    for (field, col) in template.fields().iter().zip(parsed.mapping.iter()) {
        if field.required && col.is_none() {
            report.errors.push(RowError {
                line: 0,
                reason: format!(
                    "required column '{}' is not mapped (header: {})",
                    field.key,
                    if parsed.header.is_empty() {
                        "none".to_string()
                    } else {
                        parsed.header.join(", ")
                    }
                ),
            });
            return report;
        }
    }
    let scale = if options.unit_scale > 0.0 && options.unit_scale.is_finite() {
        options.unit_scale
    } else {
        DEFAULT_UNIT_SCALE
    };
    let mut seen_ids: HashSet<u32> = HashSet::new();
    let mut seen_names: HashSet<String> = HashSet::new();
    // Coincident lookup seeded with the model's current nodes.
    let mut merger = NodeMerger::new(options.tol_m);
    let mut merger_ids: Vec<NodeId> = Vec::new();
    for n in model.nodes() {
        merger.push([n.x, n.y, n.z]);
        merger_ids.push(n.id);
    }

    for (line, cells) in &parsed.rows {
        let row = Row {
            line: *line,
            cells,
            mapping: &parsed.mapping,
            fields: template.fields(),
        };
        let result = match template {
            TableTemplate::Nodes => apply_node_row(
                model,
                &row,
                scale,
                &mut seen_ids,
                &mut merger,
                &mut merger_ids,
                &mut report,
            ),
            TableTemplate::Elements => apply_element_row(model, &row, &mut seen_ids, &mut report),
            TableTemplate::Sections => {
                apply_section_row(model, &row, scale, &mut seen_names, &mut report)
            }
            TableTemplate::Materials => {
                apply_material_row(model, &row, &mut seen_names, &mut report)
            }
            TableTemplate::NodalLoads => apply_load_row(model, &row, &mut report),
        };
        match result {
            Ok(()) => report.rows_ok += 1,
            Err(reason) => report.errors.push(RowError {
                line: row.line,
                reason,
            }),
        }
    }
    report
}

#[allow(clippy::too_many_arguments)]
fn apply_node_row(
    model: &mut EditModel,
    row: &Row,
    scale: f64,
    seen_ids: &mut HashSet<u32>,
    merger: &mut NodeMerger,
    merger_ids: &mut Vec<NodeId>,
    report: &mut TableImportReport,
) -> Result<(), String> {
    let x = row.req_num("x")? * scale;
    let y = row.req_num("y")? * scale;
    let z = row.num("z")?.unwrap_or(0.0) * scale;
    match row.id("id")? {
        Some(id) => {
            if !seen_ids.insert(id) {
                return Err(format!("duplicate node id {id} in this table"));
            }
            if model.node(NodeId(id)).is_some() {
                model
                    .update_node(NodeId(id), x, y, z)
                    .map_err(|e| e.message())?;
                report.nodes_updated += 1;
            } else {
                model
                    .add_node_with_id(NodeId(id), x, y, z)
                    .map_err(|e| e.message())?;
                merger.push([x, y, z]);
                merger_ids.push(NodeId(id));
                report.nodes_created += 1;
            }
        }
        None => {
            if let Some(idx) = merger.find([x, y, z]) {
                let _ = merger_ids[idx];
                report.nodes_merged += 1;
            } else {
                let id = model.add_node(x, y, z).map_err(|e| e.message())?;
                merger.push([x, y, z]);
                merger_ids.push(id);
                report.nodes_created += 1;
            }
        }
    }
    Ok(())
}

fn apply_element_row(
    model: &mut EditModel,
    row: &Row,
    seen_ids: &mut HashSet<u32>,
    report: &mut TableImportReport,
) -> Result<(), String> {
    let ni = row.req_id("i")?;
    let nj = row.req_id("j")?;
    if model.node(NodeId(ni)).is_none() {
        return Err(format!(
            "node {ni} does not exist (import the nodes table first)"
        ));
    }
    if model.node(NodeId(nj)).is_none() {
        return Err(format!(
            "node {nj} does not exist (import the nodes table first)"
        ));
    }
    let section = match row.get("section") {
        None => None,
        Some(name) => Some(
            model
                .sections()
                .iter()
                .find(|s| s.name.eq_ignore_ascii_case(name))
                .map(|s| s.id)
                .ok_or_else(|| {
                    format!("section \"{name}\" not in the model library (import the sections table first)")
                })?,
        ),
    };
    let material = match row.get("material") {
        None => None,
        Some(name) => Some(
            model
                .materials()
                .iter()
                .find(|m| m.name.eq_ignore_ascii_case(name))
                .map(|m| m.id)
                .ok_or_else(|| {
                    format!("material \"{name}\" not in the model library (import the materials table first)")
                })?,
        ),
    };
    let kind = row.get("type").unwrap_or("beam").to_ascii_lowercase();
    let releases = match kind.as_str() {
        "beam" | "column" | "梁" | "柱" => [false; 6],
        "truss" | "桁架" => [true; 6],
        other => {
            return Err(format!(
                "unknown element type \"{other}\" (beam/column/truss)"
            ));
        }
    };
    let id = row.id("id")?;
    if let Some(id) = id
        && !seen_ids.insert(id)
    {
        return Err(format!("duplicate element id {id} in this table"));
    }
    let member_id = match id {
        Some(id) if model.member(MemberId(id)).is_some() => {
            model
                .set_member_nodes(MemberId(id), NodeId(ni), NodeId(nj))
                .map_err(|e| e.message())?;
            report.elements_updated += 1;
            MemberId(id)
        }
        Some(id) => {
            let mid = model
                .add_member_with_id(MemberId(id), NodeId(ni), NodeId(nj))
                .map_err(|e| e.message())?;
            report.elements_created += 1;
            mid
        }
        None => {
            let mid = model
                .add_member(NodeId(ni), NodeId(nj))
                .map_err(|e| e.message())?;
            report.elements_created += 1;
            mid
        }
    };
    if kind == "column" || kind == "柱" {
        // Columns are usually vertical: a horizontal reference keeps
        // the local axes defined (same rule as the DXF layer mapping).
        let _ = model.set_member_ref_vec(member_id, [1.0, 0.0, 0.0]);
    }
    if releases != [false; 6] {
        model
            .set_member_releases(member_id, releases)
            .map_err(|e| e.message())?;
    }
    if section.is_some() || material.is_some() {
        assign(model, member_id, material, section)?;
    }
    Ok(())
}

fn assign(
    model: &mut EditModel,
    member: MemberId,
    material: Option<MaterialId>,
    section: Option<SectionId>,
) -> Result<(), String> {
    model
        .assign_properties(&[member], material, section)
        .map_err(|e| e.message())
}

fn apply_section_row(
    model: &mut EditModel,
    row: &Row,
    scale: f64,
    seen_names: &mut HashSet<String>,
    report: &mut TableImportReport,
) -> Result<(), String> {
    let name = row
        .get("name")
        .ok_or_else(|| "missing required 'name'".to_string())?
        .to_string();
    if !seen_names.insert(name.to_ascii_lowercase()) {
        return Err(format!("duplicate section name \"{name}\" in this table"));
    }
    let kind = row.get("kind").unwrap_or("rect").to_ascii_lowercase();
    let dim = |key: &str| -> Result<f64, String> {
        row.num(key)?
            .map(|v| v * scale)
            .ok_or_else(|| format!("kind \"{kind}\" needs '{key}'"))
    };
    let shape = match kind.as_str() {
        "rect" | "rectangle" | "矩形" => SectionShape::User(UserShape::SolidRect {
            b: dim("b")?,
            h: dim("h")?,
        }),
        "circle" | "round" | "圆形" => {
            SectionShape::User(UserShape::SolidCircle { d: dim("d")? })
        }
        "pipe" | "圆管" => SectionShape::User(UserShape::Pipe {
            d: dim("d")?,
            t: dim("t")?,
        }),
        "box" | "箱形" => SectionShape::User(UserShape::Box {
            b: dim("b")?,
            h: dim("h")?,
            tw: dim("tw")?,
            tf: dim("tf")?,
        }),
        "i" | "h" | "工字形" => SectionShape::User(UserShape::I {
            h: dim("h")?,
            b: dim("b")?,
            tw: dim("tw")?,
            tf: dim("tf")?,
        }),
        "channel" | "槽钢" => SectionShape::User(UserShape::Channel {
            h: dim("h")?,
            b: dim("b")?,
            tw: dim("tw")?,
            tf: dim("tf")?,
        }),
        "angle" | "角钢" => SectionShape::User(UserShape::Angle {
            h: dim("h")?,
            b: dim("b")?,
            t: dim("t")?,
        }),
        "tee" | "t" | "t形" => SectionShape::User(UserShape::Tee {
            h: dim("h")?,
            b: dim("b")?,
            tw: dim("tw")?,
            tf: dim("tf")?,
        }),
        "value" | "数值" => SectionShape::Value(ValueSection {
            area: row.req_num("area")?,
            iy: row.req_num("iy")?,
            iz: row.req_num("iz")?,
            j: row.req_num("j")?,
            depth: row.num("h")?.map_or(0.0, |v| v * scale),
            width: row.num("b")?.map_or(0.0, |v| v * scale),
            asy: 0.0,
            asz: 0.0,
        }),
        other => {
            return Err(format!(
                "unknown section kind \"{other}\" (rect/circle/pipe/box/i/channel/angle/tee/value)"
            ));
        }
    };
    match model
        .sections()
        .iter()
        .find(|s| s.name.eq_ignore_ascii_case(&name))
        .map(|s| s.id)
    {
        Some(id) => {
            model
                .update_section(id, &name, shape)
                .map_err(|e| e.message())?;
            report.sections_updated += 1;
        }
        None => {
            model.add_section(&name, shape).map_err(|e| e.message())?;
            report.sections_created += 1;
        }
    }
    Ok(())
}

fn apply_material_row(
    model: &mut EditModel,
    row: &Row,
    seen_names: &mut HashSet<String>,
    report: &mut TableImportReport,
) -> Result<(), String> {
    let name = row
        .get("name")
        .ok_or_else(|| "missing required 'name'".to_string())?
        .to_string();
    if !seen_names.insert(name.to_ascii_lowercase()) {
        return Err(format!("duplicate material name \"{name}\" in this table"));
    }
    let e = row.req_num("e_gpa")? * 1.0e9;
    let nu = row.num("nu")?.unwrap_or(0.3);
    let density = row.num("density")?.unwrap_or(7850.0);
    let strength = row.num("strength_mpa")?.unwrap_or(0.0) * 1.0e6;
    let existing = model
        .materials()
        .iter()
        .find(|m| m.name.eq_ignore_ascii_case(&name))
        .map(|m| m.id);
    let mut mat = MaterialProp::user(existing.unwrap_or(MaterialId(0)), &name, e, nu, density);
    mat.strength = strength;
    match existing {
        Some(_) => {
            model.update_material(mat).map_err(|e| e.message())?;
            report.materials_updated += 1;
        }
        None => {
            model.add_material(mat).map_err(|e| e.message())?;
            report.materials_created += 1;
        }
    }
    Ok(())
}

fn apply_load_row(
    model: &mut EditModel,
    row: &Row,
    report: &mut TableImportReport,
) -> Result<(), String> {
    let node = row.req_id("node")?;
    if model.node(NodeId(node)).is_none() {
        return Err(format!(
            "node {node} does not exist (import the nodes table first)"
        ));
    }
    let g = |key: &str| -> Result<f64, String> { Ok(row.num(key)?.unwrap_or(0.0) * 1000.0) };
    let spec = NodalLoadSpec::new(g("fx")?, g("fy")?, g("fz")?, g("mx")?, g("my")?, g("mz")?);
    // Case column: resolve by name, creating (and reporting) a
    // missing case; the active case is restored afterwards.
    let previous = model.active_case();
    if let Some(case_name) = row.get("case") {
        let case_id = match model
            .load_cases()
            .iter()
            .find(|c| c.name.eq_ignore_ascii_case(case_name))
            .map(|c| c.id)
        {
            Some(id) => id,
            None => {
                let id = model.add_load_case(case_name).map_err(|e| e.message())?;
                report.cases_created.push(case_name.to_string());
                id
            }
        };
        model.set_active_case(case_id).map_err(|e| e.message())?;
    }
    let result = if spec.is_zero() {
        model.clear_nodal_load(NodeId(node))
    } else {
        model.set_nodal_load(NodeId(node), spec)
    };
    let _ = model.set_active_case(previous);
    result.map_err(|e| e.message())?;
    report.loads_set += 1;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opts() -> TableImportOptions {
        TableImportOptions::default()
    }

    #[test]
    fn nodes_csv_with_header_and_ids() {
        let mut m = EditModel::new();
        let r = apply_table_import(
            &mut m,
            TableTemplate::Nodes,
            "id,x,y,z\n101,0,0,0\n102,6,0,0\n103,6,0,3.6\n",
            &opts(),
        );
        assert!(r.applied && r.errors.is_empty(), "{r:?}");
        assert_eq!(r.delimiter, ',');
        assert!(r.has_header);
        assert_eq!(r.nodes_created, 3);
        // Table numbers are model numbers.
        assert!(m.node(NodeId(101)).is_some());
        assert!((m.node(NodeId(103)).unwrap().z - 3.6).abs() < 1e-12);
        assert_eq!(m.next_node_id(), 104);
    }

    #[test]
    fn nodes_tsv_paste_no_header_mm_scale_and_merge() {
        let mut m = EditModel::new();
        m.add_node(0.0, 0.0, 0.0).unwrap();
        let mut o = opts();
        o.unit_scale = 0.001; // millimetres
        // Tab-delimited, no id column values: positional mapping
        // id,x,y,z — empty id merges by tolerance.
        let r = apply_table_import(
            &mut m,
            TableTemplate::Nodes,
            "\t0\t0\t0\n\t6000\t0\t0\n\t6000\t0\t3600\n",
            &o,
        );
        assert_eq!(r.delimiter, '\t', "{r:?}");
        assert!(!r.has_header);
        assert_eq!(r.nodes_merged, 1, "{r:?}");
        assert_eq!(r.nodes_created, 2);
        assert_eq!(m.n_nodes(), 3);
        assert!((m.nodes()[2].z - 3.6).abs() < 1e-12);
    }

    #[test]
    fn semicolon_and_chinese_headers() {
        let mut m = EditModel::new();
        let r = apply_table_import(
            &mut m,
            TableTemplate::Nodes,
            "节点号;x;y;标高\n1;0;0;0\n2;5;0;3\n",
            &opts(),
        );
        assert_eq!(r.delimiter, ';');
        assert!(r.has_header);
        assert_eq!(r.nodes_created, 2, "{r:?}");
    }

    #[test]
    fn error_rows_skip_vs_abort() {
        let text = "id,x,y,z\n1,0,0,0\n2,abc,0,0\n1,9,9,9\n3,6,0,0\n";
        let mut m = EditModel::new();
        let r = apply_table_import(&mut m, TableTemplate::Nodes, text, &opts());
        assert_eq!(r.rows_ok, 2);
        assert_eq!(r.errors.len(), 2);
        assert_eq!(r.errors[0].line, 3);
        assert!(r.errors[0].reason.contains("'x'"), "{r:?}");
        assert_eq!(r.errors[1].line, 4);
        assert!(r.errors[1].reason.contains("duplicate"));
        assert_eq!(m.n_nodes(), 2);

        let mut m2 = EditModel::new();
        let mut o = opts();
        o.on_error = OnError::Abort;
        let r2 = apply_table_import(&mut m2, TableTemplate::Nodes, text, &o);
        assert!(!r2.applied);
        assert_eq!(r2.errors.len(), 2);
        assert_eq!(m2.n_nodes(), 0, "abort leaves the model untouched");
    }

    #[test]
    fn elements_sections_materials_loads_chain() {
        let mut m = EditModel::new();
        let r = apply_table_import(
            &mut m,
            TableTemplate::Materials,
            "name,e_gpa,nu,density,strength_mpa\nQ355,206,0.3,7850,355\nC40,32.5,0.2,2500,26.8\n",
            &opts(),
        );
        assert_eq!(r.materials_created, 2, "{r:?}");
        assert!((m.materials()[0].e - 206.0e9).abs() < 1.0);
        let r = apply_table_import(
            &mut m,
            TableTemplate::Sections,
            "name,kind,b,h,tw,tf\nCOL,rect,0.4,0.4,,\nBEAM,i,0.2,0.4,0.008,0.013\n",
            &opts(),
        );
        assert_eq!(r.sections_created, 2, "{r:?}");
        // Re-import upserts by name.
        let r = apply_table_import(
            &mut m,
            TableTemplate::Sections,
            "name,kind,b,h\nCOL,rect,0.5,0.5\n",
            &opts(),
        );
        assert_eq!(r.sections_updated, 1);
        assert_eq!(m.sections().len(), 2);

        apply_table_import(
            &mut m,
            TableTemplate::Nodes,
            "id,x,y,z\n1,0,0,0\n2,6,0,0\n3,6,0,3.6\n4,0,0,3.6\n",
            &opts(),
        );
        let r = apply_table_import(
            &mut m,
            TableTemplate::Elements,
            "id,i,j,section,material,type\n1,1,2,BEAM,Q355,beam\n2,2,3,COL,C40,column\n3,3,4,BEAM,Q355,beam\n4,4,1,COL,C40,column\n5,1,99,BEAM,Q355,beam\n6,1,3,NOPE,Q355,truss\n",
            &opts(),
        );
        assert_eq!(r.elements_created, 4, "{r:?}");
        assert_eq!(r.errors.len(), 2);
        assert!(r.errors[0].reason.contains("node 99"));
        assert!(r.errors[1].reason.contains("NOPE"));
        let beam = m.member(MemberId(1)).unwrap();
        assert!(beam.section_id.is_some() && beam.material.is_some());

        let r = apply_table_import(
            &mut m,
            TableTemplate::NodalLoads,
            "node,case,fx,fy,fz\n3,DL,0,0,-50\n4,WIND,10,0,0\n",
            &opts(),
        );
        assert_eq!(r.loads_set, 2, "{r:?}");
        assert_eq!(r.cases_created, vec!["WIND".to_string()]);
        let dl = m.load_cases().iter().find(|c| c.name == "DL").unwrap().id;
        let loads = m.nodal_loads_in(dl);
        assert_eq!(loads.len(), 1);
        assert!((loads[0].1.fz + 50_000.0).abs() < 1e-9);
    }

    #[test]
    fn column_mapping_override_and_quoted_cells() {
        let mut m = EditModel::new();
        // Columns in a foreign order; explicit mapping fixes it.
        let mut o = opts();
        o.has_header = Some(true);
        o.mapping = Some(vec![Some(3), Some(0), Some(1), Some(2)]);
        let r = apply_table_import(
            &mut m,
            TableTemplate::Nodes,
            "X,Y,Z,No\n0,0,0,7\n\"6\",0,3,8\n",
            &o,
        );
        assert_eq!(r.nodes_created, 2, "{r:?}");
        assert!(m.node(NodeId(7)).is_some() && m.node(NodeId(8)).is_some());
    }

    #[test]
    fn templates_parse_clean() {
        // Every shipped template imports into a suitable model
        // (elements/loads need the node template first).
        let mut m = EditModel::new();
        for t in [
            TableTemplate::Materials,
            TableTemplate::Sections,
            TableTemplate::Nodes,
            TableTemplate::Elements,
            TableTemplate::NodalLoads,
        ] {
            let r = apply_table_import(&mut m, t, t.template_csv(), &opts());
            assert!(r.errors.is_empty(), "{t:?}: {r:?}");
            assert_eq!(r.rows_ok, r.rows_total);
        }
        assert_eq!(m.n_nodes(), 4);
        assert_eq!(m.n_members(), 4);
    }

    #[test]
    fn prefs_round_trip_and_sanitize() {
        let p = TableImportPrefs {
            unit_scale: 0.001,
            tol_mm: 2.5,
            on_error: OnError::Abort,
        };
        let json = serde_json::to_string(&p).unwrap();
        let back: TableImportPrefs = serde_json::from_str(&json).unwrap();
        assert_eq!(p, back);
        assert!(TableImportPrefs::default().is_default());
        let bad: TableImportPrefs =
            serde_json::from_str(r#"{"unit_scale":-1,"tol_mm":1e9}"#).unwrap();
        let s = bad.sanitized();
        assert_eq!(s.unit_scale, DEFAULT_UNIT_SCALE);
        assert_eq!(s.tol_mm, DEFAULT_TABLE_TOL_MM);
        // Old settings files have no key at all → default via serde.
        let empty: TableImportPrefs = serde_json::from_str("{}").unwrap();
        assert!(empty.is_default());
    }
}
