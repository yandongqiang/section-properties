//! PP4b: external-result import + comparison (GUI-free).
//!
//! Reads a result table exported by another program (MIDAS / SAP /
//! Excel CSV …) and diffs it against the current model's result by
//! entity id, reusing [`crate::model_compare::DiffRow`] /
//! [`DiffGroup`]. Scope (locked in the PP4 scope check, decisions
//! 7–9, 12): node displacements / reactions + member end forces
//! (Part I/J), plate / solid external comparison deferred.
//!
//! Pipeline: [`decode_text_bytes`] (UTF-8 / UTF-8-BOM / UTF-16-BOM /
//! GBK fallback via `encoding_rs` — Chinese Excel and MIDAS exports
//! are commonly GBK) → [`read_generic_table`] (skip rows, header
//! auto-detect, delimiter auto-detect incl. whitespace, MIDAS-style
//! title + header + unit rows, numeric tolerance) →
//! [`ColumnMapping::auto`] (header-alias mapping, manually editable,
//! persistable as a [`ColumnMappingPreset`] keyed by header *name*)
//! → [`compare_external`] (external units converted to SI per
//! quantity kind; unmatched / missing ids reported, never dropped).
//!
//! Caliber, labelled partial until a real MIDAS/SAP sample is
//! calibrated: external sign conventions and member local axes are
//! taken **as exported** (no axis/sign remapping); the external id
//! is assumed to be the model id plus a GUI-editable
//! [`ExternalCompareSettings::id_offset`] (e.g. `-1` for a +1-shifted
//! export). xlsx is not supported (M4 decision) — export CSV/TSV or
//! paste text.

use std::collections::{HashMap, HashSet};

use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;

use crate::edit_model::EditModel;
use crate::model_compare::{DiffGroup, DiffRow, GroupSummary};
use crate::sanity::SanityReport;
use crate::units::{ForceUnit, LengthUnit};

// ---------------------------------------------------------------------------
// Decoding (decision 7)
// ---------------------------------------------------------------------------

/// Encoding a byte blob was decoded as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextEncoding {
    Utf8,
    Utf8Bom,
    Utf16Le,
    Utf16Be,
    /// GBK (superset of GB2312 / Windows-936 ANSI), the Chinese
    /// Excel / MIDAS export default. Invalid sequences become
    /// U+FFFD and are counted in [`DecodedText::replacements`].
    Gbk,
}

impl TextEncoding {
    pub fn label(self) -> &'static str {
        match self {
            TextEncoding::Utf8 => "UTF-8",
            TextEncoding::Utf8Bom => "UTF-8 (BOM)",
            TextEncoding::Utf16Le => "UTF-16LE (BOM)",
            TextEncoding::Utf16Be => "UTF-16BE (BOM)",
            TextEncoding::Gbk => "GBK",
        }
    }
}

/// Decoded external table text.
#[derive(Debug, Clone, PartialEq)]
pub struct DecodedText {
    pub text: String,
    pub encoding: TextEncoding,
    /// U+FFFD replacement characters introduced while decoding
    /// (0 for clean UTF-8; > 0 flags a lossy GBK/UTF-16 decode).
    pub replacements: usize,
}

/// Decode external file bytes: UTF-8 (with/without BOM) first,
/// UTF-16 by BOM, otherwise GBK. A UTF-8 file is never misread as
/// GBK; a GBK file essentially never validates as UTF-8 once it
/// contains Chinese headers.
pub fn decode_text_bytes(bytes: &[u8]) -> DecodedText {
    if let Some(rest) = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]) {
        let (text, replacements) = lossy_utf8(rest);
        return DecodedText {
            text,
            encoding: TextEncoding::Utf8Bom,
            replacements,
        };
    }
    if bytes.starts_with(&[0xFF, 0xFE]) || bytes.starts_with(&[0xFE, 0xFF]) {
        let (cow, _, had_errors) = encoding_rs::UTF_16LE.decode(bytes);
        // encoding_rs honours the BOM for UTF-16LE/BE selection.
        let encoding = if bytes.starts_with(&[0xFF, 0xFE]) {
            TextEncoding::Utf16Le
        } else {
            TextEncoding::Utf16Be
        };
        let text = cow.into_owned();
        return DecodedText {
            replacements: if had_errors {
                text.matches('\u{FFFD}').count()
            } else {
                0
            },
            text,
            encoding,
        };
    }
    if let Ok(s) = std::str::from_utf8(bytes) {
        return DecodedText {
            text: s.to_string(),
            encoding: TextEncoding::Utf8,
            replacements: 0,
        };
    }
    let (cow, _, had_errors) = encoding_rs::GBK.decode(bytes);
    let text = cow.into_owned();
    DecodedText {
        replacements: if had_errors {
            text.matches('\u{FFFD}').count()
        } else {
            0
        },
        text,
        encoding: TextEncoding::Gbk,
    }
}

fn lossy_utf8(bytes: &[u8]) -> (String, usize) {
    match std::str::from_utf8(bytes) {
        Ok(s) => (s.to_string(), 0),
        Err(_) => {
            let s = String::from_utf8_lossy(bytes).into_owned();
            let n = s.matches('\u{FFFD}').count();
            (s, n)
        }
    }
}

// ---------------------------------------------------------------------------
// Generic table reader (decision 8)
// ---------------------------------------------------------------------------

/// Table delimiter. `Auto` probes the header candidate lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Delimiter {
    #[default]
    Auto,
    Comma,
    Tab,
    Semicolon,
    /// Runs of spaces/tabs (SAP-style aligned text exports).
    Whitespace,
}

impl Delimiter {
    pub const ALL: [Delimiter; 5] = [
        Delimiter::Auto,
        Delimiter::Comma,
        Delimiter::Tab,
        Delimiter::Semicolon,
        Delimiter::Whitespace,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Delimiter::Auto => "Auto",
            Delimiter::Comma => "Comma (,)",
            Delimiter::Tab => "Tab",
            Delimiter::Semicolon => "Semicolon (;)",
            Delimiter::Whitespace => "Whitespace",
        }
    }
    fn ch(self) -> Option<char> {
        match self {
            Delimiter::Comma => Some(','),
            Delimiter::Tab => Some('\t'),
            Delimiter::Semicolon => Some(';'),
            Delimiter::Auto | Delimiter::Whitespace => None,
        }
    }
}

/// Generic-table read options; every value GUI-editable.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TableReadOptions {
    /// Lines skipped before the header search (title rows).
    pub skip_rows: usize,
    /// Header line offset within the remaining non-empty lines;
    /// `None` auto-detects (best alias / non-numeric score).
    pub header_row: Option<usize>,
    pub delimiter: Delimiter,
    /// Skip a unit row directly under the header (`(mm) (rad) …`),
    /// harvesting its cells as per-column unit hints.
    pub skip_unit_row: bool,
}

impl Default for TableReadOptions {
    fn default() -> Self {
        Self {
            skip_rows: 0,
            header_row: None,
            delimiter: Delimiter::Auto,
            skip_unit_row: true,
        }
    }
}

impl TableReadOptions {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn sanitised(mut self) -> Self {
        self.skip_rows = self.skip_rows.min(10_000);
        if let Some(h) = self.header_row {
            self.header_row = Some(h.min(10_000));
        }
        self
    }
}

/// One header column: raw text, name with a trailing bracketed unit
/// stripped (`DX (mm)` → name `DX`, hint `mm`), and the hint.
#[derive(Debug, Clone, PartialEq)]
pub struct ColumnHeader {
    pub index: usize,
    pub raw: String,
    pub name: String,
    pub unit_hint: Option<String>,
}

/// One data row (1-based source line for error reports).
#[derive(Debug, Clone, PartialEq)]
pub struct TableRow {
    pub line: usize,
    pub cells: Vec<String>,
}

impl TableRow {
    pub fn cell(&self, index: usize) -> Option<&str> {
        self.cells.get(index).map(|s| s.trim())
    }
    /// Numeric cell with tolerance (see [`parse_number_cell`]).
    pub fn number(&self, index: usize) -> CellNumber {
        self.cell(index)
            .map_or(CellNumber::Placeholder, parse_number_cell)
    }
}

/// A parsed generic table.
#[derive(Debug, Clone, PartialEq)]
pub struct GenericTable {
    pub headers: Vec<ColumnHeader>,
    pub rows: Vec<TableRow>,
    /// Resolved delimiter (never `Auto`).
    pub delimiter: Delimiter,
    /// 1-based source line of the header row.
    pub header_line: usize,
    /// 1-based source line of a skipped unit row, if any.
    pub unit_row_line: Option<usize>,
    pub warnings: Vec<String>,
}

/// Outcome of parsing one numeric cell.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CellNumber {
    Value(f64),
    /// `-`, `—`, empty, `N/A` …: legitimately absent.
    Placeholder,
    /// Non-empty, non-placeholder, unparseable.
    Invalid,
}

/// Parse a numeric cell tolerantly: thousands separators
/// (`1,234.5` — only reachable quoted or whitespace-delimited),
/// parenthesised negatives (`(123)` → -123), trailing `%` (value
/// kept as printed, i.e. `12%` → 12), `+` sign, scientific notation,
/// full-width digits/punctuation normalised. `-`, `—`, `–`, ``,
/// `N/A`, `null` are placeholders.
pub fn parse_number_cell(raw: &str) -> CellNumber {
    let s: String = raw
        .trim()
        .chars()
        .map(|c| match c {
            '０'..='９' => char::from_u32(c as u32 - '０' as u32 + '0' as u32).unwrap_or(c),
            '．' => '.',
            '，' => ',',
            '－' | '−' => '-',
            '（' => '(',
            '）' => ')',
            _ => c,
        })
        .collect();
    let t = s.trim();
    if t.is_empty()
        || matches!(
            t,
            "-" | "—" | "–" | "--" | "N/A" | "n/a" | "NA" | "null" | "NULL" | "无"
        )
    {
        return CellNumber::Placeholder;
    }
    let mut body = t;
    let mut sign = 1.0;
    if let Some(inner) = body.strip_prefix('(').and_then(|b| b.strip_suffix(')')) {
        sign = -1.0;
        body = inner.trim();
    }
    if let Some(inner) = body.strip_suffix('%') {
        body = inner.trim();
    }
    // Thousands separators: commas between digits, or thin/regular
    // spaces as group separators inside an otherwise numeric token.
    let cleaned: String = body.chars().filter(|&c| c != ',' && c != '\'').collect();
    match cleaned.parse::<f64>() {
        Ok(v) if v.is_finite() => CellNumber::Value(sign * v),
        _ => CellNumber::Invalid,
    }
}

/// Split one line into cells. Quoted fields (`"a,""b"""`) are
/// honoured for comma/semicolon/tab; whitespace splits on runs.
fn split_cells(line: &str, delimiter: Delimiter) -> Vec<String> {
    if delimiter == Delimiter::Whitespace {
        return line.split_whitespace().map(|s| s.to_string()).collect();
    }
    let sep = delimiter.ch().unwrap_or(',');
    let mut cells = Vec::new();
    let mut cur = String::new();
    let mut chars = line.chars().peekable();
    let mut in_quotes = false;
    while let Some(c) = chars.next() {
        if in_quotes {
            if c == '"' {
                if chars.peek() == Some(&'"') {
                    cur.push('"');
                    chars.next();
                } else {
                    in_quotes = false;
                }
            } else {
                cur.push(c);
            }
        } else if c == '"' && cur.trim().is_empty() {
            in_quotes = true;
            cur.clear();
        } else if c == sep {
            cells.push(cur.trim().to_string());
            cur = String::new();
        } else {
            cur.push(c);
        }
    }
    cells.push(cur.trim().to_string());
    cells
}

fn count_outside_quotes(line: &str, sep: char) -> usize {
    let mut n = 0;
    let mut in_quotes = false;
    for c in line.chars() {
        match c {
            '"' => in_quotes = !in_quotes,
            c if c == sep && !in_quotes => n += 1,
            _ => {}
        }
    }
    n
}

fn detect_delimiter(lines: &[(usize, &str)]) -> Delimiter {
    // Score each candidate by the median per-line separator count
    // over the first lines (a title row must not outvote the table).
    let probe: Vec<&str> = lines.iter().take(25).map(|(_, l)| *l).collect();
    let mut best = (Delimiter::Whitespace, 0usize);
    for (delim, sep) in [
        (Delimiter::Comma, ','),
        (Delimiter::Tab, '\t'),
        (Delimiter::Semicolon, ';'),
    ] {
        let mut counts: Vec<usize> = probe.iter().map(|l| count_outside_quotes(l, sep)).collect();
        counts.sort_unstable();
        let med = counts.get(counts.len() / 2).copied().unwrap_or(0);
        if med > best.1 {
            best = (delim, med);
        }
    }
    if best.1 > 0 {
        return best.0;
    }
    // No punctuation separators: whitespace if lines have ≥2 tokens.
    if probe.iter().any(|l| l.split_whitespace().count() >= 2) {
        Delimiter::Whitespace
    } else {
        Delimiter::Comma
    }
}

/// Strip a trailing bracketed unit: `DX (mm)`, `FX [kN]`, `弯矩（kN·m）`.
/// A bracketed `I`/`J` is a member-end marker, not a unit, and is
/// left in the name for the alias matcher.
fn split_header_unit(raw: &str) -> (String, Option<String>) {
    let t = raw.trim().trim_start_matches('\u{FEFF}').trim();
    for (open, close) in [
        ('(', ')'),
        ('[', ']'),
        ('（', '）'),
        ('\u{3010}', '\u{3011}'),
    ] {
        if t.ends_with(close)
            && let Some(pos) = t.rfind(open)
        {
            let inside = t[pos + open.len_utf8()..t.len() - close.len_utf8()].trim();
            let name = t[..pos].trim();
            if !name.is_empty() && !inside.is_empty() && !matches!(inside, "I" | "J" | "i" | "j") {
                return (name.to_string(), Some(inside.to_string()));
            }
        }
    }
    (t.to_string(), None)
}

fn is_unit_cell(cell: &str) -> bool {
    let t = cell
        .trim()
        .trim_matches(|c| matches!(c, '(' | ')' | '[' | ']' | '（' | '）'))
        .trim()
        .to_ascii_lowercase();
    if t.is_empty() {
        return false;
    }
    const UNITS: &[&str] = &[
        "mm", "cm", "m", "km", "in", "ft", "n", "kn", "mn", "kgf", "tonf", "tf", "lbf", "kips",
        "rad", "deg", "°", "kn·m", "kn-m", "kn*m", "knm", "n·m", "n-m", "n*mm", "kn·mm", "mpa",
        "kpa", "pa", "gpa", "-", "—",
    ];
    UNITS.contains(&t.as_str())
}

/// Header-likeness score: alias hits dominate, then non-numeric
/// cells with letters; numeric cells penalise.
fn header_score(cells: &[String]) -> i32 {
    let mut score = 0;
    for cell in cells {
        let (name, _) = split_header_unit(cell);
        if name.is_empty() {
            continue;
        }
        if alias_field(&normalize_header(&name)).is_some() {
            score += 10;
        } else if matches!(parse_number_cell(&name), CellNumber::Value(_)) {
            score -= 5;
        } else if name.chars().any(|c| c.is_alphabetic()) {
            score += 2;
        }
    }
    score
}

/// Read a generic table from decoded text.
///
/// # Errors
/// A message when no header row / no data rows can be found.
pub fn read_generic_table(text: &str, options: &TableReadOptions) -> Result<GenericTable, String> {
    let opts = options.clone().sanitised();
    let mut warnings = Vec::new();
    let lines: Vec<(usize, &str)> = text
        .lines()
        .enumerate()
        .map(|(i, l)| (i + 1, l))
        .filter(|(_, l)| !l.trim().is_empty())
        .skip(opts.skip_rows)
        .collect();
    if lines.is_empty() {
        return Err("table is empty (after skipping rows)".to_string());
    }
    let delimiter = if opts.delimiter == Delimiter::Auto {
        detect_delimiter(&lines)
    } else {
        opts.delimiter
    };
    let split: Vec<(usize, Vec<String>)> = lines
        .iter()
        .map(|(no, l)| (*no, split_cells(l, delimiter)))
        .collect();
    let header_idx = match opts.header_row {
        Some(h) => {
            if h >= split.len() {
                return Err(format!(
                    "header row {h} beyond the {} non-empty lines",
                    split.len()
                ));
            }
            h
        }
        None => {
            // Auto-detect among the first 50 lines; ties keep the
            // earliest (title rows score low: one cell, no aliases).
            let mut best: Option<(usize, i32)> = None;
            for (i, (_, cells)) in split.iter().take(50).enumerate() {
                if cells.len() < 2 {
                    continue;
                }
                let score = header_score(cells);
                if best.is_none_or(|(_, bs)| score > bs) {
                    best = Some((i, score));
                }
            }
            match best {
                Some((i, score)) if score > 0 => i,
                _ => {
                    return Err(
                        "no header row detected; set skip rows / header row manually".to_string(),
                    );
                }
            }
        }
    };
    let (header_line, header_cells) = &split[header_idx];
    let mut headers: Vec<ColumnHeader> = header_cells
        .iter()
        .enumerate()
        .map(|(index, raw)| {
            let (name, unit_hint) = split_header_unit(raw);
            ColumnHeader {
                index,
                raw: raw.clone(),
                name,
                unit_hint,
            }
        })
        .collect();
    // Optional MIDAS unit row under the header.
    let mut data_start = header_idx + 1;
    let mut unit_row_line = None;
    if opts.skip_unit_row
        && let Some((line_no, cells)) = split.get(data_start)
    {
        let non_empty: Vec<&String> = cells.iter().filter(|c| !c.trim().is_empty()).collect();
        let unit_cells = non_empty.iter().filter(|c| is_unit_cell(c)).count();
        let numeric = non_empty
            .iter()
            .filter(|c| matches!(parse_number_cell(c), CellNumber::Value(_)))
            .count();
        if numeric == 0 && !non_empty.is_empty() && unit_cells * 2 >= non_empty.len() {
            unit_row_line = Some(*line_no);
            for (h, cell) in headers.iter_mut().zip(cells.iter()) {
                if h.unit_hint.is_none() && is_unit_cell(cell) {
                    h.unit_hint = Some(
                        cell.trim()
                            .trim_matches(|c| matches!(c, '(' | ')' | '[' | ']' | '（' | '）'))
                            .trim()
                            .to_string(),
                    );
                }
            }
            data_start += 1;
        }
    }
    let mut rows = Vec::new();
    let mut ragged = 0usize;
    for (line_no, cells) in &split[data_start..] {
        if cells.len() != headers.len() {
            ragged += 1;
        }
        rows.push(TableRow {
            line: *line_no,
            cells: cells.clone(),
        });
    }
    if rows.is_empty() {
        return Err("table has a header but no data rows".to_string());
    }
    if ragged > 0 {
        warnings.push(format!(
            "{ragged} data row(s) have a cell count different from the header ({})",
            headers.len()
        ));
    }
    Ok(GenericTable {
        headers,
        rows,
        delimiter,
        header_line: *header_line,
        unit_row_line,
        warnings,
    })
}

// ---------------------------------------------------------------------------
// Fields, aliases, column mapping
// ---------------------------------------------------------------------------

/// Member end (`Part` column values / I-J prefixed columns).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MemberPart {
    I,
    J,
}

impl MemberPart {
    pub fn label(self) -> &'static str {
        match self {
            MemberPart::I => "I",
            MemberPart::J => "J",
        }
    }
    /// Parse a Part cell: `I`/`J`, `I-end`, `Start`/`End`, `始端`/`末端`, `1`/`2`.
    pub fn parse(cell: &str) -> Option<MemberPart> {
        let t = cell.trim().to_ascii_lowercase();
        match t.as_str() {
            "i" | "i-end" | "i end" | "start" | "begin" | "1" | "始端" | "i端" => {
                Some(MemberPart::I)
            }
            "j" | "j-end" | "j end" | "end" | "2" | "末端" | "j端" => Some(MemberPart::J),
            _ => None,
        }
    }
}

/// Physical kind of a field, for SI conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuantityKind {
    Length,
    Angle,
    Force,
    Moment,
    None,
}

/// What one external column means.  Component indices are 0..6
/// (`DX DY DZ RX RY RZ` / `FX FY FZ MX MY MZ` / `Fx Fy Fz Mx My Mz`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ExternalField {
    Id,
    Part,
    NodeDisp(usize),
    NodeReaction(usize),
    /// `part = None`: the end comes from a `Part` column (or, with
    /// no Part column, defaults to I with a warning).
    MemberForce {
        part: Option<MemberPart>,
        comp: usize,
    },
}

const DISP_NAMES: [&str; 6] = ["DX", "DY", "DZ", "RX", "RY", "RZ"];
const REAC_NAMES: [&str; 6] = ["FX", "FY", "FZ", "MX", "MY", "MZ"];
const FORCE_NAMES: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];

impl ExternalField {
    pub fn label(self) -> String {
        match self {
            ExternalField::Id => "ID".to_string(),
            ExternalField::Part => "Part".to_string(),
            ExternalField::NodeDisp(a) => DISP_NAMES[a.min(5)].to_string(),
            ExternalField::NodeReaction(a) => REAC_NAMES[a.min(5)].to_string(),
            ExternalField::MemberForce { part, comp } => match part {
                Some(p) => format!("{} {}", p.label(), FORCE_NAMES[comp.min(5)]),
                None => FORCE_NAMES[comp.min(5)].to_string(),
            },
        }
    }
    /// Stable tag for presets / GUI combo boxes (`id`, `part`,
    /// `dx`..`rz`, `rfx`..`rmz`, `fx`..`mz`, `ifx`, `jmy`, …).
    pub fn tag(self) -> String {
        match self {
            ExternalField::Id => "id".to_string(),
            ExternalField::Part => "part".to_string(),
            ExternalField::NodeDisp(a) => DISP_NAMES[a.min(5)].to_ascii_lowercase(),
            ExternalField::NodeReaction(a) => {
                format!("r{}", REAC_NAMES[a.min(5)].to_ascii_lowercase())
            }
            ExternalField::MemberForce { part, comp } => match part {
                Some(MemberPart::I) => {
                    format!("i{}", FORCE_NAMES[comp.min(5)].to_ascii_lowercase())
                }
                Some(MemberPart::J) => {
                    format!("j{}", FORCE_NAMES[comp.min(5)].to_ascii_lowercase())
                }
                None => FORCE_NAMES[comp.min(5)].to_ascii_lowercase(),
            },
        }
    }
    pub fn from_tag(tag: &str) -> Option<ExternalField> {
        let t = tag.trim().to_ascii_lowercase();
        let comp = |s: &str| match s {
            "x" | "fx" | "dx" => Some(0),
            "y" | "fy" | "dy" => Some(1),
            "z" | "fz" | "dz" => Some(2),
            "rx" | "mx" => Some(3),
            "ry" | "my" => Some(4),
            "rz" | "mz" => Some(5),
            _ => None,
        };
        match t.as_str() {
            "id" => Some(ExternalField::Id),
            "part" => Some(ExternalField::Part),
            _ => {
                if let Some(rest) = t.strip_prefix('r')
                    && let Some(c) = comp(rest)
                    && rest.len() == 2
                {
                    return Some(ExternalField::NodeReaction(c));
                }
                if let Some(rest) = t.strip_prefix('i')
                    && let Some(c) = comp(rest)
                {
                    return Some(ExternalField::MemberForce {
                        part: Some(MemberPart::I),
                        comp: c,
                    });
                }
                if let Some(rest) = t.strip_prefix('j')
                    && let Some(c) = comp(rest)
                {
                    return Some(ExternalField::MemberForce {
                        part: Some(MemberPart::J),
                        comp: c,
                    });
                }
                if matches!(t.as_str(), "dx" | "dy" | "dz" | "rx" | "ry" | "rz") {
                    return comp(&t).map(ExternalField::NodeDisp);
                }
                if matches!(t.as_str(), "fx" | "fy" | "fz" | "mx" | "my" | "mz") {
                    return comp(&t).map(|c| ExternalField::MemberForce {
                        part: None,
                        comp: c,
                    });
                }
                None
            }
        }
    }
    pub fn kind(self) -> QuantityKind {
        match self {
            ExternalField::Id | ExternalField::Part => QuantityKind::None,
            ExternalField::NodeDisp(a) if a < 3 => QuantityKind::Length,
            ExternalField::NodeDisp(_) => QuantityKind::Angle,
            ExternalField::NodeReaction(a) | ExternalField::MemberForce { comp: a, .. }
                if a < 3 =>
            {
                QuantityKind::Force
            }
            ExternalField::NodeReaction(_) | ExternalField::MemberForce { .. } => {
                QuantityKind::Moment
            }
        }
    }
    /// Every field the GUI mapping combo should offer.
    pub fn all() -> Vec<ExternalField> {
        let mut v = vec![ExternalField::Id, ExternalField::Part];
        v.extend((0..6).map(ExternalField::NodeDisp));
        v.extend((0..6).map(ExternalField::NodeReaction));
        v.extend((0..6).map(|comp| ExternalField::MemberForce { part: None, comp }));
        for part in [MemberPart::I, MemberPart::J] {
            v.extend((0..6).map(|comp| ExternalField::MemberForce {
                part: Some(part),
                comp,
            }));
        }
        v
    }
}

/// Normalise a header name for alias matching: lowercase, drop
/// spaces / `_` / `-` / `.` / brackets, fold full-width letters.
fn normalize_header(name: &str) -> String {
    name.chars()
        .filter_map(|c| {
            let c = match c {
                'Ａ'..='Ｚ' => char::from_u32(c as u32 - 'Ａ' as u32 + 'A' as u32).unwrap_or(c),
                'ａ'..='ｚ' => char::from_u32(c as u32 - 'ａ' as u32 + 'a' as u32).unwrap_or(c),
                _ => c,
            };
            if matches!(
                c,
                ' ' | '\t' | '_' | '-' | '.' | '(' | ')' | '[' | ']' | '（' | '）' | '@'
            ) {
                None
            } else {
                Some(c.to_ascii_lowercase())
            }
        })
        .collect()
}

#[derive(Clone, Copy, PartialEq)]
enum TableContext {
    Node,
    Member,
}

/// Alias lookup on a normalised header.  Returns the field plus
/// whether the alias itself implies a member table.  `FX` alone is
/// ambiguous (reaction vs member force) and resolves by context in
/// [`ColumnMapping::auto`]; here it returns the member-force form
/// and the caller reinterprets it in a node table.
fn alias_field(norm: &str) -> Option<ExternalField> {
    use ExternalField as F;
    // I/J prefixed or suffixed member forces: ifx, fxj, jmy, myi…
    for (prefix, part) in [('i', MemberPart::I), ('j', MemberPart::J)] {
        if let Some(rest) = norm.strip_prefix(prefix)
            && let Some(c) = force_comp(rest)
        {
            return Some(F::MemberForce {
                part: Some(part),
                comp: c,
            });
        }
        if let Some(rest) = norm.strip_suffix(prefix)
            && let Some(c) = force_comp(rest)
        {
            return Some(F::MemberForce {
                part: Some(part),
                comp: c,
            });
        }
    }
    let field = match norm {
        "node" | "nodeid" | "nodeno" | "joint" | "jointid" | "point" | "节点" | "节点号"
        | "节点编号" | "elem" | "element" | "elemid" | "elementid" | "elementno" | "member"
        | "memberid" | "bar" | "barid" | "frame" | "单元" | "单元号" | "单元编号" | "构件"
        | "构件号" | "id" | "no" | "编号" | "序号" => F::Id,
        "part" | "end" | "ij" | "端" | "部位" | "位置" | "截面位置" => F::Part,
        "dx" | "ux" | "dispx" | "displacementx" | "x位移" | "位移x" | "x向位移" => {
            F::NodeDisp(0)
        }
        "dy" | "uy" | "dispy" | "displacementy" | "y位移" | "位移y" | "y向位移" => {
            F::NodeDisp(1)
        }
        "dz" | "uz" | "dispz" | "displacementz" | "z位移" | "位移z" | "z向位移" => {
            F::NodeDisp(2)
        }
        "rx" | "rotx" | "rotationx" | "x转角" | "转角x" | "θx" => F::NodeDisp(3),
        "ry" | "roty" | "rotationy" | "y转角" | "转角y" | "θy" => F::NodeDisp(4),
        "rz" | "rotz" | "rotationz" | "z转角" | "转角z" | "θz" => F::NodeDisp(5),
        "rfx" | "reactionx" | "x反力" | "反力x" | "支反力x" => F::NodeReaction(0),
        "rfy" | "reactiony" | "y反力" | "反力y" | "支反力y" => F::NodeReaction(1),
        "rfz" | "reactionz" | "z反力" | "反力z" | "支反力z" => F::NodeReaction(2),
        "rmx" | "reactionmx" | "x反力矩" | "反力矩x" => F::NodeReaction(3),
        "rmy" | "reactionmy" | "y反力矩" | "反力矩y" => F::NodeReaction(4),
        "rmz" | "reactionmz" | "z反力矩" | "反力矩z" => F::NodeReaction(5),
        "axial" | "axialforce" | "轴力" | "n" => F::MemberForce {
            part: None,
            comp: 0,
        },
        "sheary" | "vy" | "剪力y" | "y剪力" => F::MemberForce {
            part: None,
            comp: 1,
        },
        "shearz" | "vz" | "剪力z" | "z剪力" => F::MemberForce {
            part: None,
            comp: 2,
        },
        "torsion" | "torque" | "扭矩" | "t" => F::MemberForce {
            part: None,
            comp: 3,
        },
        "momenty" | "弯矩y" | "y弯矩" => F::MemberForce {
            part: None,
            comp: 4,
        },
        "momentz" | "弯矩z" | "z弯矩" => F::MemberForce {
            part: None,
            comp: 5,
        },
        _ => {
            let c = force_comp(norm)?;
            F::MemberForce {
                part: None,
                comp: c,
            }
        }
    };
    Some(field)
}

fn force_comp(norm: &str) -> Option<usize> {
    match norm {
        "fx" => Some(0),
        "fy" => Some(1),
        "fz" => Some(2),
        "mx" => Some(3),
        "my" => Some(4),
        "mz" => Some(5),
        _ => None,
    }
}

fn id_implies_member(norm: &str) -> bool {
    matches!(
        norm,
        "elem"
            | "element"
            | "elemid"
            | "elementid"
            | "elementno"
            | "member"
            | "memberid"
            | "bar"
            | "barid"
            | "frame"
            | "单元"
            | "单元号"
            | "单元编号"
            | "构件"
            | "构件号"
    )
}

/// Column → field mapping of one table (GUI-editable per column).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ColumnMapping {
    /// One entry per table column; `None` = ignore the column.
    pub columns: Vec<Option<ExternalField>>,
    pub warnings: Vec<String>,
}

impl ColumnMapping {
    /// Auto-map by header aliases.  Table context: a Part column,
    /// I/J force columns, MIDAS force names (Axial/Shear/…) or an
    /// element-id header make it a member table (`FX` = member
    /// force); otherwise it is a node table (`FX` = reaction).
    /// Duplicate fields keep the first column and warn.
    pub fn auto(table: &GenericTable) -> ColumnMapping {
        let norms: Vec<String> = table
            .headers
            .iter()
            .map(|h| normalize_header(&h.name))
            .collect();
        let raw_fields: Vec<Option<ExternalField>> = norms.iter().map(|n| alias_field(n)).collect();
        let member_context = norms.iter().any(|n| id_implies_member(n))
            || raw_fields.iter().any(|f| {
                matches!(
                    f,
                    Some(ExternalField::Part)
                        | Some(ExternalField::MemberForce { part: Some(_), .. })
                )
            })
            || norms.iter().any(|n| {
                matches!(
                    n.as_str(),
                    "axial"
                        | "sheary"
                        | "shearz"
                        | "torsion"
                        | "momenty"
                        | "momentz"
                        | "轴力"
                        | "扭矩"
                )
            });
        let context = if member_context {
            TableContext::Member
        } else {
            TableContext::Node
        };
        let mut mapping = ColumnMapping {
            columns: vec![None; table.headers.len()],
            warnings: Vec::new(),
        };
        for (i, f) in raw_fields.into_iter().enumerate() {
            let Some(mut field) = f else { continue };
            // Ambiguous FX..MZ in a node table = reactions.
            if context == TableContext::Node
                && let ExternalField::MemberForce { part: None, comp } = field
            {
                field = ExternalField::NodeReaction(comp);
            }
            mapping.assign(i, field, &table.headers[i].raw);
        }
        if mapping.column_of(ExternalField::Id).is_none() {
            mapping
                .warnings
                .push("no ID column recognised; map one manually".to_string());
        }
        mapping
    }

    fn assign(&mut self, column: usize, field: ExternalField, header: &str) {
        if let Some(existing) = self.column_of(field) {
            self.warnings.push(format!(
                "column {} ({header}) also maps to {}; keeping column {}",
                column + 1,
                field.label(),
                existing + 1
            ));
            return;
        }
        if column < self.columns.len() {
            self.columns[column] = Some(field);
        }
    }

    /// First column mapped to `field`.
    pub fn column_of(&self, field: ExternalField) -> Option<usize> {
        self.columns.iter().position(|c| *c == Some(field))
    }

    /// GUI edit: set one column's field, clearing any other column
    /// that held the same field.
    pub fn set(&mut self, column: usize, field: Option<ExternalField>) {
        if column >= self.columns.len() {
            self.columns.resize(column + 1, None);
        }
        if let Some(f) = field {
            for (i, c) in self.columns.iter_mut().enumerate() {
                if i != column && *c == Some(f) {
                    *c = None;
                }
            }
        }
        self.columns[column] = field;
    }

    pub fn has_member_forces(&self) -> bool {
        self.columns
            .iter()
            .any(|c| matches!(c, Some(ExternalField::MemberForce { .. })))
    }
    pub fn has_node_values(&self) -> bool {
        self.columns.iter().any(|c| {
            matches!(
                c,
                Some(ExternalField::NodeDisp(_)) | Some(ExternalField::NodeReaction(_))
            )
        })
    }
}

/// Persistable mapping preset, keyed by header *name* (not column
/// index) so it survives the external program reordering columns.
/// Stored by the integrator in local settings (DXF layer-mapping
/// precedent).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ColumnMappingPreset {
    pub name: String,
    /// `(header name, field tag)` pairs; see [`ExternalField::tag`].
    pub entries: Vec<(String, String)>,
}

impl ColumnMappingPreset {
    /// Capture a mapping against its table's headers.
    pub fn from_mapping(name: &str, table: &GenericTable, mapping: &ColumnMapping) -> Self {
        Self {
            name: name.to_string(),
            entries: table
                .headers
                .iter()
                .zip(mapping.columns.iter())
                .filter_map(|(h, f)| f.map(|f| (h.name.clone(), f.tag())))
                .collect(),
        }
    }

    /// Apply to a (possibly reordered) table: match by stripped
    /// header name, case-insensitively; unmatched preset entries and
    /// duplicate fields warn instead of silently dropping.
    pub fn apply(&self, table: &GenericTable) -> ColumnMapping {
        let mut mapping = ColumnMapping {
            columns: vec![None; table.headers.len()],
            warnings: Vec::new(),
        };
        for (header, tag) in &self.entries {
            let Some(field) = ExternalField::from_tag(tag) else {
                mapping
                    .warnings
                    .push(format!("preset field tag {tag:?} not recognised"));
                continue;
            };
            let want = normalize_header(header);
            match table
                .headers
                .iter()
                .position(|h| normalize_header(&h.name) == want)
            {
                Some(i) => mapping.assign(i, field, header),
                None => mapping
                    .warnings
                    .push(format!("preset header {header:?} not in this table")),
            }
        }
        mapping
    }
}

// ---------------------------------------------------------------------------
// External units (decision 9)
// ---------------------------------------------------------------------------

/// Rotation unit of the external table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum AngleUnit {
    #[default]
    Rad,
    Deg,
}

impl AngleUnit {
    pub const ALL: [AngleUnit; 2] = [AngleUnit::Rad, AngleUnit::Deg];
    /// Radians per one unit.
    pub fn factor(self) -> f64 {
        match self {
            AngleUnit::Rad => 1.0,
            AngleUnit::Deg => std::f64::consts::PI / 180.0,
        }
    }
    pub fn symbol(self) -> &'static str {
        match self {
            AngleUnit::Rad => "rad",
            AngleUnit::Deg => "deg",
        }
    }
}

/// Units the external values are expressed in.  Moments are
/// `force × length` of these units unless a column unit hint says
/// otherwise (e.g. `MX (kN·m)` beside `DX (mm)`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ExternalUnits {
    pub force: ForceUnit,
    pub length: LengthUnit,
    pub angle: AngleUnit,
}

impl Default for ExternalUnits {
    fn default() -> Self {
        // SI: no silent conversion until the user (or a unit hint)
        // says the table is in kN / mm / deg.
        Self {
            force: ForceUnit::N,
            length: LengthUnit::M,
            angle: AngleUnit::Rad,
        }
    }
}

impl ExternalUnits {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    /// Multiplier external → SI for one quantity kind.
    pub fn factor(&self, kind: QuantityKind) -> f64 {
        match kind {
            QuantityKind::Length => self.length.factor(),
            QuantityKind::Angle => self.angle.factor(),
            QuantityKind::Force => self.force.factor(),
            QuantityKind::Moment => self.force.factor() * self.length.factor(),
            QuantityKind::None => 1.0,
        }
    }
}

fn length_unit_of(token: &str) -> Option<LengthUnit> {
    match token {
        "mm" => Some(LengthUnit::Mm),
        "cm" => Some(LengthUnit::Cm),
        "m" => Some(LengthUnit::M),
        "in" | "inch" => Some(LengthUnit::In),
        "ft" | "feet" => Some(LengthUnit::Ft),
        _ => None,
    }
}

fn force_unit_of(token: &str) -> Option<ForceUnit> {
    match token {
        "n" => Some(ForceUnit::N),
        "kn" => Some(ForceUnit::KN),
        "kgf" | "kg" => Some(ForceUnit::Kgf),
        "tonf" | "tf" | "t" => Some(ForceUnit::Tonf),
        "lbf" | "lb" => Some(ForceUnit::Lbf),
        "kips" | "kip" => Some(ForceUnit::Kips),
        _ => None,
    }
}

/// SI factor implied by a column unit hint (`mm`, `kN`, `kN·m`,
/// `N·mm`, `deg`, …) for the given kind; `None` when the hint does
/// not parse for that kind.
pub fn unit_hint_factor(hint: &str, kind: QuantityKind) -> Option<f64> {
    let t = hint.trim().to_ascii_lowercase().replace(' ', "");
    match kind {
        QuantityKind::Length => length_unit_of(&t).map(|u| u.factor()),
        QuantityKind::Angle => match t.as_str() {
            "rad" => Some(1.0),
            "deg" | "°" | "degree" => Some(AngleUnit::Deg.factor()),
            _ => None,
        },
        QuantityKind::Force => force_unit_of(&t).map(|u| u.factor()),
        QuantityKind::Moment => {
            // Split force·length on ·, *, -, / or a fused "knm".
            for sep in ['·', '*', '-', '/'] {
                if let Some((a, b)) = t.split_once(sep)
                    && let (Some(f), Some(l)) = (force_unit_of(a), length_unit_of(b))
                {
                    return Some(f.factor() * l.factor());
                }
            }
            for (f_tok, l_tok) in [("kn", "mm"), ("kn", "m"), ("n", "mm"), ("n", "m")] {
                if t == format!("{f_tok}{l_tok}") {
                    return Some(force_unit_of(f_tok)?.factor() * length_unit_of(l_tok)?.factor());
                }
            }
            None
        }
        QuantityKind::None => None,
    }
}

/// Suggest external units from the mapped columns' unit hints
/// (first parseable hint per kind wins); unhinted kinds keep the
/// SI default.  The GUI shows this as a starting point, editable.
pub fn suggest_units(table: &GenericTable, mapping: &ColumnMapping) -> ExternalUnits {
    let mut units = ExternalUnits::default();
    let mut seen = HashSet::new();
    for (h, f) in table.headers.iter().zip(mapping.columns.iter()) {
        let (Some(field), Some(hint)) = (f, &h.unit_hint) else {
            continue;
        };
        let kind = field.kind();
        if !seen.insert(kind as u8) {
            continue;
        }
        let t = hint.trim().to_ascii_lowercase().replace(' ', "");
        match kind {
            QuantityKind::Length => {
                if let Some(u) = length_unit_of(&t) {
                    units.length = u;
                }
            }
            QuantityKind::Angle => {
                if matches!(t.as_str(), "deg" | "°" | "degree") {
                    units.angle = AngleUnit::Deg;
                }
            }
            QuantityKind::Force => {
                if let Some(u) = force_unit_of(&t) {
                    units.force = u;
                }
            }
            QuantityKind::Moment => {
                // A moment hint also pins force (and length when the
                // length kind itself was unhinted).
                for sep in ['·', '*', '-', '/'] {
                    if let Some((a, b)) = t.split_once(sep)
                        && let (Some(fu), Some(lu)) = (force_unit_of(a), length_unit_of(b))
                    {
                        units.force = fu;
                        if !seen.contains(&(QuantityKind::Length as u8)) {
                            units.length = lu;
                        }
                    }
                }
            }
            QuantityKind::None => {}
        }
    }
    units
}

// ---------------------------------------------------------------------------
// Comparison
// ---------------------------------------------------------------------------

/// External-comparison settings; every value GUI-editable.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ExternalCompareSettings {
    /// Relative-difference denominator floor, displacements /
    /// rotations (m / rad) — same meaning as
    /// [`crate::model_compare::CompareSettings::rel_floor_disp`].
    pub rel_floor_disp: f64,
    /// Relative-difference denominator floor, forces / moments
    /// (N / N·m).
    pub rel_floor_force: f64,
    /// Internal id = external id + this offset (e.g. `-1` when the
    /// external export numbers from 1 where the model numbers
    /// from 0).
    pub id_offset: i64,
    /// A parseable column unit hint (`DX (mm)`, `MX (kN·m)`)
    /// overrides [`ExternalUnits`] for that column.
    pub use_unit_hints: bool,
}

impl Default for ExternalCompareSettings {
    fn default() -> Self {
        Self {
            rel_floor_disp: 1e-6,
            rel_floor_force: 1.0,
            id_offset: 0,
            use_unit_hints: true,
        }
    }
}

impl ExternalCompareSettings {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn sanitised(mut self) -> Self {
        let d = Self::default();
        let pos = |v: f64, dv: f64| if v.is_finite() && v >= 0.0 { v } else { dv };
        self.rel_floor_disp = pos(self.rel_floor_disp, d.rel_floor_disp);
        self.rel_floor_force = pos(self.rel_floor_force, d.rel_floor_force);
        self.id_offset = self.id_offset.clamp(-1_000_000, 1_000_000);
        self
    }
}

/// One external row that could not be used.
#[derive(Debug, Clone, PartialEq)]
pub struct ExternalRowSkip {
    pub line: usize,
    pub reason: String,
}

/// Result of comparing one external table against the current
/// result.  Rows reuse [`DiffRow`] with `current` = this model,
/// `reference` = external (converted to SI).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ExternalReport {
    pub rows: Vec<DiffRow>,
    pub matched_nodes: usize,
    pub matched_members: usize,
    /// External node ids with no model node (after `id_offset`).
    pub unmatched_external_nodes: Vec<u32>,
    /// External member ids with no model member.
    pub unmatched_external_members: Vec<u32>,
    /// Model node ids absent from the external table (only when the
    /// table carries node values).
    pub missing_internal_nodes: Vec<u32>,
    /// Model member ids absent from the external table (only when
    /// the table carries member forces).
    pub missing_internal_members: Vec<u32>,
    pub skipped_rows: Vec<ExternalRowSkip>,
    pub warnings: Vec<String>,
}

impl ExternalReport {
    pub fn summary(&self, group: DiffGroup) -> GroupSummary {
        let rows: Vec<&DiffRow> = self.rows.iter().filter(|r| r.group == group).collect();
        let worst = |key: &dyn Fn(&DiffRow) -> f64| {
            rows.iter()
                .max_by(|a, b| key(a).total_cmp(&key(b)))
                .map(|r| (*r).clone())
        };
        GroupSummary {
            group,
            n_rows: rows.len(),
            max_abs: worst(&|r| r.abs_diff.abs()),
            max_rel: worst(&|r| r.rel_pct.abs()),
        }
    }
    /// Rows sorted by |relative %| descending.
    pub fn top_by_rel(&self, n: usize) -> Vec<&DiffRow> {
        let mut rows: Vec<&DiffRow> = self.rows.iter().collect();
        rows.sort_by(|a, b| {
            b.rel_pct
                .abs()
                .total_cmp(&a.rel_pct.abs())
                .then_with(|| b.abs_diff.abs().total_cmp(&a.abs_diff.abs()))
        });
        rows.truncate(n);
        rows
    }
}

fn rel_pct(current: f64, reference: f64, floor: f64) -> f64 {
    100.0 * (current - reference) / reference.abs().max(floor.abs()).max(1e-300)
}

fn parse_id(cell: &str) -> Option<i64> {
    match parse_number_cell(cell) {
        CellNumber::Value(v) if v.fract() == 0.0 && v.abs() < 4.0e9 => Some(v as i64),
        _ => None,
    }
}

/// Compare an external table against the current model + result.
///
/// A table carrying member-force columns is read as member rows
/// (id = member id, Part column or I/J columns give the end);
/// otherwise rows are node rows (displacements and/or reactions).
/// External values convert to SI by quantity kind; placeholders
/// skip that component, unparseable cells warn, duplicate
/// id(+part) rows keep the first and warn.  Nothing is silently
/// dropped: unmatched external ids, missing internal ids and
/// skipped rows are all reported.
pub fn compare_external(
    model: &EditModel,
    result: &FrameAnalysisResult3D,
    table: &GenericTable,
    mapping: &ColumnMapping,
    units: &ExternalUnits,
    settings: &ExternalCompareSettings,
) -> ExternalReport {
    let s = settings.clone().sanitised();
    let mut report = ExternalReport {
        warnings: mapping.warnings.clone(),
        ..Default::default()
    };
    let Some(id_col) = mapping.column_of(ExternalField::Id) else {
        report
            .warnings
            .push("no ID column mapped; nothing compared".to_string());
        return report;
    };
    let member_table = mapping.has_member_forces();
    if member_table && mapping.has_node_values() {
        report.warnings.push(
            "table maps both member forces and node values; rows are read as members only"
                .to_string(),
        );
    }
    let part_col = mapping.column_of(ExternalField::Part);
    let node_index: HashMap<u32, usize> = model
        .nodes()
        .iter()
        .enumerate()
        .map(|(i, n)| (n.id.0, i))
        .collect();
    let member_index: HashMap<u32, usize> = model
        .members()
        .iter()
        .enumerate()
        .map(|(i, m)| (m.id.0, i))
        .collect();
    // Per-column SI factor.
    let factors: Vec<f64> = table
        .headers
        .iter()
        .zip(mapping.columns.iter())
        .map(|(h, f)| {
            let Some(field) = f else { return 1.0 };
            if s.use_unit_hints
                && let Some(hint) = &h.unit_hint
                && let Some(factor) = unit_hint_factor(hint, field.kind())
            {
                return factor;
            }
            units.factor(field.kind())
        })
        .collect();
    let mut seen: HashSet<(bool, u32, Option<MemberPart>)> = HashSet::new();
    let mut seen_nodes: HashSet<u32> = HashSet::new();
    let mut seen_members: HashSet<u32> = HashSet::new();
    let mut warned_default_part = false;
    let mut placeholder_cells = 0usize;
    for row in &table.rows {
        let Some(raw_id) = row.cell(id_col).and_then(parse_id) else {
            report.skipped_rows.push(ExternalRowSkip {
                line: row.line,
                reason: format!(
                    "ID cell {:?} is not an integer",
                    row.cell(id_col).unwrap_or("")
                ),
            });
            continue;
        };
        let id_i64 = raw_id + s.id_offset;
        if id_i64 < 0 || id_i64 > u32::MAX as i64 {
            report.skipped_rows.push(ExternalRowSkip {
                line: row.line,
                reason: format!("ID {raw_id} + offset {} out of range", s.id_offset),
            });
            continue;
        }
        let id = id_i64 as u32;
        // Resolve the member end for this row, if any.
        let row_part: Option<MemberPart> = if member_table {
            match part_col {
                Some(pc) => match row.cell(pc).and_then(MemberPart::parse) {
                    Some(p) => Some(p),
                    None => {
                        report.skipped_rows.push(ExternalRowSkip {
                            line: row.line,
                            reason: format!(
                                "Part cell {:?} is not I/J",
                                row.cell(pc).unwrap_or("")
                            ),
                        });
                        continue;
                    }
                },
                None => None,
            }
        } else {
            None
        };
        if !seen.insert((member_table, id, row_part)) {
            report.warnings.push(format!(
                "line {}: duplicate external {} id {id}{}; keeping the first row",
                row.line,
                if member_table { "member" } else { "node" },
                row_part
                    .map(|p| format!(" part {}", p.label()))
                    .unwrap_or_default()
            ));
            continue;
        }
        if member_table {
            seen_members.insert(id);
            let Some(&mi) = member_index.get(&id) else {
                if !report.unmatched_external_members.contains(&id) {
                    report.unmatched_external_members.push(id);
                }
                continue;
            };
            report.matched_members += 1;
            let Some(forces) = result.member_end_forces.get(mi) else {
                continue;
            };
            for (col, field) in mapping.columns.iter().enumerate() {
                let Some(ExternalField::MemberForce { part, comp }) = field else {
                    continue;
                };
                let end = match (part, row_part) {
                    (Some(p), _) => *p,
                    (None, Some(p)) => p,
                    (None, None) => {
                        if !warned_default_part {
                            warned_default_part = true;
                            report.warnings.push(
                                "member-force columns have no Part column or I/J prefix; \
                                 read as I end"
                                    .to_string(),
                            );
                        }
                        MemberPart::I
                    }
                };
                // A Part-column row only fills its own end (also
                // when I/J columns coexist, avoiding duplicates).
                if row_part.is_some() && row_part != Some(end) {
                    continue;
                }
                let current = forces[(if end == MemberPart::J { 6 } else { 0 }) + comp];
                push_external(
                    &mut report,
                    row,
                    col,
                    DiffGroup::MemberEndForce,
                    id,
                    format!("{} {}", end.label(), FORCE_NAMES[*comp]),
                    current,
                    factors[col],
                    s.rel_floor_force,
                    &mut placeholder_cells,
                );
            }
        } else {
            seen_nodes.insert(id);
            let Some(&ni) = node_index.get(&id) else {
                if !report.unmatched_external_nodes.contains(&id) {
                    report.unmatched_external_nodes.push(id);
                }
                continue;
            };
            report.matched_nodes += 1;
            for (col, field) in mapping.columns.iter().enumerate() {
                let (group, comp, current, floor) = match field {
                    Some(ExternalField::NodeDisp(a)) => (
                        DiffGroup::NodeDisplacement,
                        DISP_NAMES[*a],
                        result.displacements.get(6 * ni + a).copied(),
                        s.rel_floor_disp,
                    ),
                    Some(ExternalField::NodeReaction(a)) => (
                        DiffGroup::NodeReaction,
                        REAC_NAMES[*a],
                        result.reactions.get(6 * ni + a).copied(),
                        s.rel_floor_force,
                    ),
                    _ => continue,
                };
                let Some(current) = current else { continue };
                push_external(
                    &mut report,
                    row,
                    col,
                    group,
                    id,
                    comp.to_string(),
                    current,
                    factors[col],
                    floor,
                    &mut placeholder_cells,
                );
            }
        }
    }
    if placeholder_cells > 0 {
        report.warnings.push(format!(
            "{placeholder_cells} placeholder cell(s) (- / empty) skipped"
        ));
    }
    if !member_table {
        report.missing_internal_nodes = model
            .nodes()
            .iter()
            .map(|n| n.id.0)
            .filter(|id| !seen_nodes.contains(id))
            .collect();
    } else {
        report.missing_internal_members = model
            .members()
            .iter()
            .map(|m| m.id.0)
            .filter(|id| !seen_members.contains(id))
            .collect();
    }
    report.unmatched_external_nodes.sort_unstable();
    report.unmatched_external_members.sort_unstable();
    report
}

#[allow(clippy::too_many_arguments)]
fn push_external(
    report: &mut ExternalReport,
    row: &TableRow,
    col: usize,
    group: DiffGroup,
    id: u32,
    component: String,
    current: f64,
    factor: f64,
    floor: f64,
    placeholder_cells: &mut usize,
) {
    match row.number(col) {
        CellNumber::Value(v) => {
            let reference = v * factor;
            if current.is_finite() && reference.is_finite() {
                report.rows.push(DiffRow {
                    group,
                    id,
                    component,
                    current,
                    reference,
                    abs_diff: current - reference,
                    rel_pct: rel_pct(current, reference, floor),
                });
            }
        }
        CellNumber::Placeholder => *placeholder_cells += 1,
        CellNumber::Invalid => report.warnings.push(format!(
            "line {}: cell {:?} for id {id} {component} is not numeric; skipped",
            row.line,
            row.cell(col).unwrap_or("")
        )),
    }
}

/// CSV of an external comparison (SI, full precision; unmatched /
/// missing / skipped as leading comment lines).
pub fn external_diff_csv(
    report: &ExternalReport,
    current_name: &str,
    external_name: &str,
) -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "# external comparison: current={current_name}, external={external_name} (SI)\n"
    ));
    out.push_str(&format!(
        "# matched_nodes={} matched_members={} unmatched_external_nodes={:?} \
         unmatched_external_members={:?}\n",
        report.matched_nodes,
        report.matched_members,
        report.unmatched_external_nodes,
        report.unmatched_external_members
    ));
    out.push_str(&format!(
        "# missing_internal_nodes={:?} missing_internal_members={:?}\n",
        report.missing_internal_nodes, report.missing_internal_members
    ));
    for skip in &report.skipped_rows {
        out.push_str(&format!("# skipped line {}: {}\n", skip.line, skip.reason));
    }
    for w in &report.warnings {
        out.push_str(&format!("# warning: {w}\n"));
    }
    out.push_str("group,id,component,current,reference,abs_diff,rel_pct\n");
    for r in &report.rows {
        out.push_str(&format!(
            "{},{},{},{:.10e},{:.10e},{:.10e},{:.6}\n",
            r.group.label(),
            r.id,
            r.component,
            r.current,
            r.reference,
            r.abs_diff,
            r.rel_pct
        ));
    }
    out
}

// ---------------------------------------------------------------------------
// Persistable view settings bundle + AI summary (decision 12)
// ---------------------------------------------------------------------------

/// Everything the PP4b dialog persists (project `views` or local
/// settings, integrator's choice): table options, units, compare +
/// sanity thresholds and the mapping preset.  Not written at
/// defaults; older files load with defaults.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ExternalCompareViewSettings {
    pub table: TableReadOptions,
    pub units: ExternalUnits,
    pub compare: ExternalCompareSettings,
    pub sanity: crate::sanity::SanitySettings,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub preset: Option<ColumnMappingPreset>,
}

impl ExternalCompareViewSettings {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn sanitised(mut self) -> Self {
        self.table = self.table.sanitised();
        self.compare = self.compare.sanitised();
        self.sanity = self.sanity.sanitised();
        self
    }
}

/// Plain-text summary for the AI query command (decision 12:
/// read-only, auto-run, no paths).  Pure formatting — the
/// integrator wires it to the AI command registry.  `top_n` caps
/// each worst/hint list.
pub fn external_sanity_summary(
    external: Option<&ExternalReport>,
    sanity: Option<&SanityReport>,
    top_n: usize,
) -> String {
    let mut out = String::new();
    if let Some(ext) = external {
        out.push_str(&format!(
            "External comparison: {} diff rows, matched {} node row(s), {} member row(s).\n",
            ext.rows.len(),
            ext.matched_nodes,
            ext.matched_members
        ));
        for group in DiffGroup::ALL {
            let s = ext.summary(group);
            if s.n_rows > 0 {
                let worst = s
                    .max_rel
                    .map(|r| {
                        format!(
                            "worst {} id {} {}: current {:.6e}, external {:.6e}, {:+.2}%",
                            group.label(),
                            r.id,
                            r.component,
                            r.current,
                            r.reference,
                            r.rel_pct
                        )
                    })
                    .unwrap_or_default();
                out.push_str(&format!(
                    "- {}: {} rows; {worst}\n",
                    group.label(),
                    s.n_rows
                ));
            }
        }
        if !ext.unmatched_external_nodes.is_empty() || !ext.unmatched_external_members.is_empty() {
            out.push_str(&format!(
                "- unmatched external ids: nodes {:?}, members {:?}\n",
                ext.unmatched_external_nodes, ext.unmatched_external_members
            ));
        }
        if !ext.missing_internal_nodes.is_empty() || !ext.missing_internal_members.is_empty() {
            out.push_str(&format!(
                "- model ids missing from external table: nodes {:?}, members {:?}\n",
                ext.missing_internal_nodes, ext.missing_internal_members
            ));
        }
        for r in ext.top_by_rel(top_n) {
            out.push_str(&format!(
                "- top diff: {} id {} {} {:+.2}% (current {:.6e} vs external {:.6e} SI)\n",
                r.group.label(),
                r.id,
                r.component,
                r.rel_pct,
                r.current,
                r.reference
            ));
        }
        out.push_str(
            "External sign / local-axis caliber is taken as exported (partial, \
             uncalibrated against a real MIDAS/SAP sample).\n",
        );
    }
    if let Some(san) = sanity {
        let b = &san.balance;
        match b.passed {
            Some(true) => out.push_str(&format!(
                "Balance: PASS (rel force {:.3e}, rel moment {:.3e}, tol {:.1e}).\n",
                b.rel_force.unwrap_or(0.0),
                b.rel_moment.unwrap_or(0.0),
                b.tol
            )),
            Some(false) => out.push_str(&format!(
                "Balance: FAIL (rel force {:.3e}, rel moment {:.3e}, tol {:.1e}); \
                 residual {:?}. {}\n",
                b.rel_force.unwrap_or(0.0),
                b.rel_moment.unwrap_or(0.0),
                b.tol,
                b.residual.unwrap_or([0.0; 6]),
                b.note
            )),
            None => out.push_str(&format!("Balance: not checked. {}\n", b.note)),
        }
        out.push_str(&format!(
            "Magnitude outliers: {} hint(s); adjacency jumps: {} hint(s) \
             (hints only, legitimate discontinuities exist).\n",
            san.outliers.len(),
            san.jumps.len()
        ));
        for h in san.outliers.iter().take(top_n) {
            out.push_str(&format!(
                "- outlier: {} id {} {} = {:.6e} ({:.1}x median {:.6e})\n",
                h.group.label(),
                h.id,
                h.component,
                h.value,
                h.ratio,
                h.median_abs
            ));
        }
        for h in san.jumps.iter().take(top_n) {
            out.push_str(&format!(
                "- jump: node {} members {}/{} {} {:.6e} vs {:.6e} ({:.1}x)\n",
                h.node_id, h.member_a, h.member_b, h.component, h.value_a, h.value_b, h.ratio
            ));
        }
    }
    if out.is_empty() {
        out.push_str("No external comparison or sanity report available.\n");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sanity::{SanitySettings, sanity_check};

    fn model3() -> EditModel {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(5.0, 0.0, 0.0).unwrap();
        let c = m.add_node(10.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.add_member(b, c).unwrap();
        m
    }

    fn result3() -> FrameAnalysisResult3D {
        let mut r = FrameAnalysisResult3D::default();
        r.displacements = vec![0.0; 18];
        r.displacements[6 + 2] = -0.010; // node 1 DZ -10 mm
        r.displacements[12 + 2] = -0.020; // node 2 DZ -20 mm
        r.reactions = vec![0.0; 18];
        r.reactions[2] = 50_000.0; // node 0 FZ 50 kN
        let mut f0 = [0.0; 12];
        f0[0] = 100_000.0; // member 0 I Fx
        f0[6] = -100_000.0; // member 0 J Fx
        f0[4] = 80_000.0; // member 0 I My
        r.member_end_forces = vec![f0, [0.0; 12]];
        r
    }

    #[test]
    fn decode_gbk_utf8_bom() {
        // 节点号,位移 in GBK bytes (hard-coded, not via encoding_rs).
        let mut bytes = vec![0xBD, 0xDA, 0xB5, 0xE3, 0xBA, 0xC5];
        bytes.extend_from_slice(b",DX\n1,-1.5\n");
        let d = decode_text_bytes(&bytes);
        assert_eq!(d.encoding, TextEncoding::Gbk);
        assert!(d.text.starts_with("节点号,DX"), "{}", d.text);
        let d = decode_text_bytes("节点,DX\n".as_bytes());
        assert_eq!(d.encoding, TextEncoding::Utf8);
        let mut bom = vec![0xEF, 0xBB, 0xBF];
        bom.extend_from_slice(b"Node,DX\n");
        let d = decode_text_bytes(&bom);
        assert_eq!(d.encoding, TextEncoding::Utf8Bom);
        assert!(d.text.starts_with("Node"));
    }

    #[test]
    fn gbk_csv_end_to_end() {
        // 节点号,DX (mm),DZ (mm) + rows, GBK-encoded.
        let text = "节点号,DX (mm),DZ (mm)\n1,0,-8\n2,0,-20\n9,0,-1\n";
        let (bytes, _, _) = encoding_rs::GBK.encode(text);
        let decoded = decode_text_bytes(&bytes);
        assert_eq!(decoded.encoding, TextEncoding::Gbk);
        let table = read_generic_table(&decoded.text, &TableReadOptions::default()).unwrap();
        let mapping = ColumnMapping::auto(&table);
        assert_eq!(mapping.column_of(ExternalField::Id), Some(0));
        assert_eq!(mapping.column_of(ExternalField::NodeDisp(2)), Some(2));
        let units = suggest_units(&table, &mapping);
        assert_eq!(units.length, LengthUnit::Mm);
        let rep = compare_external(
            &model3(),
            &result3(),
            &table,
            &mapping,
            &units,
            &ExternalCompareSettings::default(),
        );
        // Node 1 DZ: current -0.010 vs external -8 mm -> -25 %.
        let row = rep
            .rows
            .iter()
            .find(|r| r.id == 1 && r.component == "DZ")
            .unwrap();
        assert!((row.reference + 0.008).abs() < 1e-15);
        assert!((row.rel_pct + 25.0).abs() < 1e-9);
        assert_eq!(rep.unmatched_external_nodes, vec![9]);
        assert_eq!(rep.missing_internal_nodes, vec![0]);
    }

    #[test]
    fn midas_title_header_unit_rows() {
        let text = "MIDAS/Civil  Node Displacement\n\
                    Load Case: DL\n\
                    Node,DX,DY,DZ,RX,RY,RZ\n\
                    ,(mm),(mm),(mm),(rad),(rad),(rad)\n\
                    1,0,0,-8,0,0,0\n\
                    2,0,0,-20,0,0,0\n";
        let table = read_generic_table(text, &TableReadOptions::default()).unwrap();
        assert_eq!(table.header_line, 3);
        assert_eq!(table.unit_row_line, Some(4));
        assert_eq!(table.rows.len(), 2);
        assert_eq!(table.headers[1].unit_hint.as_deref(), Some("mm"));
        let mapping = ColumnMapping::auto(&table);
        let rep = compare_external(
            &model3(),
            &result3(),
            &table,
            &mapping,
            &ExternalUnits::default(),
            &ExternalCompareSettings::default(),
        );
        // Unit hints convert mm -> m even with SI default units.
        let row = rep
            .rows
            .iter()
            .find(|r| r.id == 1 && r.component == "DZ")
            .unwrap();
        assert!((row.reference + 0.008).abs() < 1e-15, "{row:?}");
        // Explicit skip_rows reaches the same header.
        let opts = TableReadOptions {
            skip_rows: 2,
            ..Default::default()
        };
        let table2 = read_generic_table(text, &opts).unwrap();
        assert_eq!(table2.header_line, 3);
    }

    #[test]
    fn whitespace_table_and_numeric_tolerance() {
        assert_eq!(parse_number_cell("1,234.5"), CellNumber::Value(1234.5));
        assert_eq!(parse_number_cell("(1,234.5)"), CellNumber::Value(-1234.5));
        assert_eq!(parse_number_cell("-"), CellNumber::Placeholder);
        assert_eq!(parse_number_cell("—"), CellNumber::Placeholder);
        assert_eq!(parse_number_cell(""), CellNumber::Placeholder);
        assert_eq!(parse_number_cell("abc"), CellNumber::Invalid);
        assert_eq!(parse_number_cell("-1.25e3"), CellNumber::Value(-1250.0));
        let text = "Node   DX        DZ\n1      0         -8.0\n2      0         (20.0)\n";
        let table = read_generic_table(text, &TableReadOptions::default()).unwrap();
        assert_eq!(table.delimiter, Delimiter::Whitespace);
        let mapping = ColumnMapping::auto(&table);
        let rep = compare_external(
            &model3(),
            &result3(),
            &table,
            &mapping,
            &ExternalUnits {
                length: LengthUnit::Mm,
                ..Default::default()
            },
            &ExternalCompareSettings::default(),
        );
        let row = rep
            .rows
            .iter()
            .find(|r| r.id == 2 && r.component == "DZ")
            .unwrap();
        assert!((row.reference + 0.020).abs() < 1e-15);
        assert!(row.abs_diff.abs() < 1e-15);
    }

    #[test]
    fn member_part_rows_and_kn_units() {
        let text = "Elem,Part,Axial,Shear-y,Shear-z,Torsion,Moment-y,Moment-z\n\
                    1,I,100,0,0,0,80,0\n\
                    1,J,-100,0,0,0,0,0\n\
                    7,I,5,0,0,0,0,0\n";
        // External ids are 1-based here: offset -1 -> member 0.
        let table = read_generic_table(text, &TableReadOptions::default()).unwrap();
        let mapping = ColumnMapping::auto(&table);
        assert!(mapping.has_member_forces(), "{mapping:?}");
        assert_eq!(mapping.column_of(ExternalField::Part), Some(1));
        let settings = ExternalCompareSettings {
            id_offset: -1,
            ..Default::default()
        };
        let rep = compare_external(
            &model3(),
            &result3(),
            &table,
            &mapping,
            &ExternalUnits {
                force: ForceUnit::KN,
                length: LengthUnit::M,
                angle: AngleUnit::Rad,
            },
            &settings,
        );
        // I Fx: 100 kN = current 100 kN; I My: 80 kN·m = current.
        let fx = rep.rows.iter().find(|r| r.component == "I Fx").unwrap();
        assert!((fx.reference - 100_000.0).abs() < 1e-9 && fx.abs_diff.abs() < 1e-9);
        let my = rep.rows.iter().find(|r| r.component == "I My").unwrap();
        assert!((my.reference - 80_000.0).abs() < 1e-9);
        let jfx = rep.rows.iter().find(|r| r.component == "J Fx").unwrap();
        assert!((jfx.reference + 100_000.0).abs() < 1e-9);
        assert_eq!(rep.unmatched_external_members, vec![6]);
        assert_eq!(rep.missing_internal_members, vec![1]);
        let csv = external_diff_csv(&rep, "DL", "midas.csv");
        assert!(csv.contains("unmatched_external_members=[6]"));
        assert!(csv.contains("Element end forces,0,I Fx"));
    }

    #[test]
    fn member_ij_prefixed_columns() {
        let text = "Element,I-Fx,J-Fx,I-My,J-My\n0,100,-90,80,10\n";
        let table = read_generic_table(text, &TableReadOptions::default()).unwrap();
        let mapping = ColumnMapping::auto(&table);
        assert_eq!(
            mapping.column_of(ExternalField::MemberForce {
                part: Some(MemberPart::J),
                comp: 0
            }),
            Some(2)
        );
        let rep = compare_external(
            &model3(),
            &result3(),
            &table,
            &mapping,
            &ExternalUnits {
                force: ForceUnit::KN,
                ..Default::default()
            },
            &ExternalCompareSettings::default(),
        );
        let jfx = rep.rows.iter().find(|r| r.component == "J Fx").unwrap();
        assert!((jfx.current + 100_000.0).abs() < 1e-9);
        assert!((jfx.reference + 90_000.0).abs() < 1e-9);
    }

    #[test]
    fn reaction_table_fx_is_reaction() {
        let text = "Node,FX,FY,FZ,MX,MY,MZ\n0,0,0,50,0,0,0\n";
        let table = read_generic_table(text, &TableReadOptions::default()).unwrap();
        let mapping = ColumnMapping::auto(&table);
        assert_eq!(mapping.column_of(ExternalField::NodeReaction(2)), Some(3));
        let rep = compare_external(
            &model3(),
            &result3(),
            &table,
            &mapping,
            &ExternalUnits {
                force: ForceUnit::KN,
                ..Default::default()
            },
            &ExternalCompareSettings::default(),
        );
        let row = rep.rows.iter().find(|r| r.component == "FZ").unwrap();
        assert!(row.abs_diff.abs() < 1e-9, "{row:?}");
    }

    #[test]
    fn preset_round_trip_and_reorder() {
        let text = "Node,DZ (mm),DX (mm)\n1,-8,0\n";
        let table = read_generic_table(text, &TableReadOptions::default()).unwrap();
        let mapping = ColumnMapping::auto(&table);
        let preset = ColumnMappingPreset::from_mapping("midas-disp", &table, &mapping);
        let json = serde_json::to_string(&preset).unwrap();
        let back: ColumnMappingPreset = serde_json::from_str(&json).unwrap();
        assert_eq!(back, preset);
        // Reordered columns: preset still lands by header name.
        let text2 = "DX (mm),Node,DZ (mm)\n0,1,-8\n";
        let table2 = read_generic_table(text2, &TableReadOptions::default()).unwrap();
        let applied = back.apply(&table2);
        assert_eq!(applied.column_of(ExternalField::Id), Some(1));
        assert_eq!(applied.column_of(ExternalField::NodeDisp(2)), Some(2));
        assert!(applied.warnings.is_empty(), "{:?}", applied.warnings);
    }

    #[test]
    fn field_tag_round_trip() {
        for f in ExternalField::all() {
            assert_eq!(ExternalField::from_tag(&f.tag()), Some(f), "{}", f.tag());
        }
    }

    #[test]
    fn unit_hint_factors() {
        assert_eq!(unit_hint_factor("mm", QuantityKind::Length), Some(0.001));
        assert_eq!(unit_hint_factor("kN", QuantityKind::Force), Some(1000.0));
        assert_eq!(unit_hint_factor("kN·m", QuantityKind::Moment), Some(1000.0));
        assert_eq!(unit_hint_factor("kN-mm", QuantityKind::Moment), Some(1.0));
        assert_eq!(
            unit_hint_factor("deg", QuantityKind::Angle),
            Some(AngleUnit::Deg.factor())
        );
        assert_eq!(unit_hint_factor("mm", QuantityKind::Force), None);
    }

    #[test]
    fn summary_text() {
        let text = "Node,DZ (mm)\n1,-8\n9,-1\n";
        let table = read_generic_table(text, &TableReadOptions::default()).unwrap();
        let mapping = ColumnMapping::auto(&table);
        let rep = compare_external(
            &model3(),
            &result3(),
            &table,
            &mapping,
            &ExternalUnits::default(),
            &ExternalCompareSettings::default(),
        );
        let san = sanity_check(&model3(), &result3(), &SanitySettings::default());
        let s = external_sanity_summary(Some(&rep), Some(&san), 3);
        assert!(s.contains("External comparison"), "{s}");
        assert!(s.contains("unmatched external ids"), "{s}");
        assert!(s.contains("Balance: not checked"), "{s}");
        assert!(external_sanity_summary(None, None, 3).contains("No external"));
    }

    #[test]
    fn view_settings_serde() {
        let v = ExternalCompareViewSettings {
            units: ExternalUnits {
                force: ForceUnit::KN,
                length: LengthUnit::Mm,
                angle: AngleUnit::Deg,
            },
            preset: Some(ColumnMappingPreset {
                name: "p".into(),
                entries: vec![("DZ".into(), "dz".into())],
            }),
            ..Default::default()
        };
        let json = serde_json::to_string(&v).unwrap();
        let back: ExternalCompareViewSettings = serde_json::from_str(&json).unwrap();
        assert_eq!(back, v);
        let old: ExternalCompareViewSettings = serde_json::from_str("{}").unwrap();
        assert!(old.is_default());
    }
}
