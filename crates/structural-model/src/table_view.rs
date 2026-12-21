//! Table-window view state (tail round G, 2026-12): per-table-kind
//! **column filters, sorting, column visibility / order** and the
//! filtered-view CSV/TSV export, GUI-free so the logic is unit-tested
//! without egui.
//!
//! The Table window shows 73 table kinds as plain string tables
//! (header + rows).  This module operates on that shape only:
//!
//! * [`TablePrefs`] is what is persisted per table kind in the project
//!   file (inside the `"views"` block, see [`crate::views::ProjectViews`];
//!   additive, defaults are not written, older files load with none).
//!   Columns are identified by **index** within the kind's header —
//!   headers carry unit suffixes that change with the unit system, the
//!   index does not.  Out-of-range indices (a table that lost a column
//!   in a later version) are ignored when applied, never an error.
//! * [`apply_view`] filters then sorts **row indices**; the caller keeps
//!   drawing only the visible window of the virtualised table, so a
//!   10 000-row table costs one filter/sort pass over indices, not
//!   widgets.  Sorting is stable and numeric-aware.
//! * [`export_text`] renders a chosen subset (filtered view / all rows /
//!   selected rows) through the existing
//!   [`crate::results_export::render_table`] writer (CSV/TSV, optional
//!   UTF-8 BOM), restricted to the visible columns in display order.
//!
//! Quick-wins round: a per-table **raw-values toggle**
//! ([`TablePrefs::raw_values`], default off = the displayed strings, so
//! existing projects behave as before).  When on and the caller supplies
//! the unrounded `f64` behind each cell ([`apply_view_with_raw`], in
//! display units), Range filters and sorting use those values — a bound
//! between two displayed (rounded) values then separates rows the
//! display cannot.  Cells / tables without raw values fall back to the
//! displayed string, and the filter dialog labels that fallback
//! (partial: only the tables whose builders supply raw values benefit;
//! Contains/Equals always match the displayed text).  Civil NX's exact
//! filter dialog layout is not documented in the sources available here,
//! so the dialog shape is a GUI choice.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::results_export::{Delimiter, ResultTable, render_table};

/// How one column filter matches a cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FilterMode {
    /// Case-insensitive substring (text columns).
    #[default]
    Contains,
    /// Case-insensitive exact match (enum-like columns; the GUI offers
    /// the distinct values as a dropdown).
    Equals,
    /// Inclusive numeric range; either bound may be left empty.
    /// Non-numeric cells never match an active range.
    Range,
}

impl FilterMode {
    pub const ALL: [FilterMode; 3] = [FilterMode::Contains, FilterMode::Equals, FilterMode::Range];

    pub const fn label(self) -> &'static str {
        match self {
            FilterMode::Contains => "Contains",
            FilterMode::Equals => "Equals",
            FilterMode::Range => "Range",
        }
    }
}

/// One column's filter.  The editor strings are persisted verbatim so a
/// half-typed bound survives save/load exactly as typed; parsing happens
/// when the filter is applied.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ColumnFilter {
    /// Column index within the table kind's header.
    pub column: usize,
    pub mode: FilterMode,
    /// Contains / Equals needle.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub text: String,
    /// Range lower bound as typed (empty = unbounded).
    #[serde(skip_serializing_if = "String::is_empty")]
    pub min: String,
    /// Range upper bound as typed (empty = unbounded).
    #[serde(skip_serializing_if = "String::is_empty")]
    pub max: String,
}

impl ColumnFilter {
    pub fn new(column: usize) -> Self {
        ColumnFilter {
            column,
            ..Default::default()
        }
    }

    /// Whether this filter actually restricts rows.  A range whose
    /// bounds are both empty (or unparsable) is inactive — the GUI
    /// flags unparsable bounds instead of silently matching nothing.
    pub fn is_active(&self) -> bool {
        match self.mode {
            FilterMode::Contains | FilterMode::Equals => !self.text.trim().is_empty(),
            FilterMode::Range => self.bounds().0.is_some() || self.bounds().1.is_some(),
        }
    }

    /// Parsed `(min, max)`; empty or unparsable text → `None` on that
    /// side.  A reversed range is swapped, so `5 … 1` still means the
    /// interval between them rather than the empty set.
    pub fn bounds(&self) -> (Option<f64>, Option<f64>) {
        let lo = parse_num(&self.min);
        let hi = parse_num(&self.max);
        match (lo, hi) {
            (Some(a), Some(b)) if a > b => (Some(b), Some(a)),
            _ => (lo, hi),
        }
    }

    /// A bound was typed but does not parse as a number.
    pub fn has_invalid_bound(&self) -> bool {
        self.mode == FilterMode::Range
            && ((!self.min.trim().is_empty() && parse_num(&self.min).is_none())
                || (!self.max.trim().is_empty() && parse_num(&self.max).is_none()))
    }

    /// Does `cell` pass this filter?  Inactive filters pass everything.
    pub fn matches(&self, cell: &str) -> bool {
        if !self.is_active() {
            return true;
        }
        match self.mode {
            FilterMode::Contains => cell
                .to_lowercase()
                .contains(&self.text.trim().to_lowercase()),
            FilterMode::Equals => cell.trim().eq_ignore_ascii_case(self.text.trim()),
            FilterMode::Range => {
                let Some(v) = parse_num(cell) else {
                    return false;
                };
                let (lo, hi) = self.bounds();
                lo.is_none_or(|a| v >= a) && hi.is_none_or(|b| v <= b)
            }
        }
    }
}

/// One sort key; keys apply in order (first = primary).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct SortKey {
    pub column: usize,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub descending: bool,
}

/// Grouping key of the group-statistics view (PP2b): either an
/// existing column or a model metadata dimension resolved by the
/// caller (`"section"` / `"storey"` / `"group"`; a row may carry
/// several metadata keys, e.g. multiple structure groups, and is
/// then counted in each — the UI labels that count != row count).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct GroupBy {
    /// Existing column index; `None` = metadata key in `meta`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub column: Option<usize>,
    /// Metadata dimension name; empty when `column` is set.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub meta: String,
}

/// Conditional-formatting comparison (PP2b).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CondOp {
    #[default]
    Gt,
    Gte,
    Lt,
    Lte,
    Eq,
    Ne,
    Contains,
}

impl CondOp {
    pub const ALL: [CondOp; 7] = [
        CondOp::Gt,
        CondOp::Gte,
        CondOp::Lt,
        CondOp::Lte,
        CondOp::Eq,
        CondOp::Ne,
        CondOp::Contains,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            CondOp::Gt => ">",
            CondOp::Gte => ">=",
            CondOp::Lt => "<",
            CondOp::Lte => "<=",
            CondOp::Eq => "=",
            CondOp::Ne => "!=",
            CondOp::Contains => "contains",
        }
    }
}

/// One user conditional-formatting rule (PP2b), persisted per
/// table in [`TablePrefs`].  `style`: 0 red / 1 amber / 2 green /
/// 3 blue (text colour + marker; cell background is partial).
/// The semantic NG style always wins over user rules.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CondRule {
    pub column: usize,
    pub op: CondOp,
    /// Threshold as typed (number, or text for Contains / Eq).
    pub threshold: String,
    pub style: u8,
}

impl Default for CondRule {
    fn default() -> Self {
        Self {
            column: 0,
            op: CondOp::Gt,
            threshold: String::new(),
            style: 0,
        }
    }
}

impl CondRule {
    /// Does this rule match `cell` (numeric value `value` when the
    /// cell / raw value parses)?
    pub fn matches(&self, cell: &str, value: Option<f64>) -> bool {
        match self.op {
            CondOp::Contains => {
                !self.threshold.trim().is_empty()
                    && cell
                        .to_lowercase()
                        .contains(&self.threshold.trim().to_lowercase())
            }
            CondOp::Eq | CondOp::Ne => {
                if let (Some(v), Some(t)) = (value, parse_num(&self.threshold)) {
                    if self.op == CondOp::Eq {
                        v == t
                    } else {
                        v != t
                    }
                } else {
                    let eq = cell.trim().eq_ignore_ascii_case(self.threshold.trim());
                    if self.op == CondOp::Eq { eq } else { !eq }
                }
            }
            _ => {
                let (Some(v), Some(t)) = (value, parse_num(&self.threshold)) else {
                    return false;
                };
                match self.op {
                    CondOp::Gt => v > t,
                    CondOp::Gte => v >= t,
                    CondOp::Lt => v < t,
                    CondOp::Lte => v <= t,
                    _ => unreachable!(),
                }
            }
        }
    }
}

/// Style index for one cell (PP2b): semantic NG (style 0) beats
/// every user rule; otherwise the first matching rule of the
/// column wins.  `None` = plain.
pub fn cond_style(cell: &str, value: Option<f64>, column: usize, rules: &[CondRule]) -> Option<u8> {
    if cell.trim().eq_ignore_ascii_case("NG") {
        return Some(0);
    }
    rules
        .iter()
        .filter(|r| r.column == column)
        .find(|r| r.matches(cell, value))
        .map(|r| r.style.min(3))
}

/// Per-column numeric aggregate inside one group (PP2b).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColStats {
    pub count: usize,
    pub sum: f64,
    pub mean: f64,
    pub min: f64,
    pub max: f64,
}

/// One group of the group-statistics view (PP2b).
#[derive(Debug, Clone, PartialEq)]
pub struct GroupStats {
    pub key: String,
    /// Rows counted in this group (a row with several metadata
    /// keys counts once per key, so group counts may sum above
    /// the row count).
    pub count: usize,
    /// `(column, stats)` for every column with at least one
    /// numeric cell in the group.
    pub numeric: Vec<(usize, ColStats)>,
}

/// Group the `view` rows by `keys` (aligned with `rows`; several
/// keys per row allowed) and aggregate every numeric column.
/// Values use raw numbers when the raw toggle is on and supplied,
/// else the parsed display strings (rounded — partial, labelled
/// in the UI).  Groups keep first-appearance order in the view.
pub fn group_stats(
    rows: &[Vec<String>],
    view: &[usize],
    keys: &[Vec<String>],
    raw: Option<&[Vec<Option<f64>>]>,
    prefs: &TablePrefs,
) -> Vec<GroupStats> {
    let raw = if prefs.raw_values { raw } else { None };
    let value = |r: usize, c: usize| -> Option<f64> {
        raw.and_then(|raw| raw.get(r).and_then(|row| row.get(c)).copied().flatten())
            .filter(|v| v.is_finite())
            .or_else(|| {
                rows.get(r)
                    .and_then(|row| row.get(c))
                    .and_then(|s| parse_num(s))
            })
    };
    let n_cols = rows.iter().map(|r| r.len()).max().unwrap_or(0);
    let mut order: Vec<String> = Vec::new();
    let mut groups: Vec<(usize, Vec<Vec<f64>>)> = Vec::new();
    for &r in view {
        let row_keys: &[String] = keys.get(r).map_or(&[], Vec::as_slice);
        let row_keys: &[String] = if row_keys.is_empty() {
            &["(none)".to_string()]
        } else {
            row_keys
        };
        for key in row_keys {
            let gi = match order.iter().position(|k| k == key) {
                Some(i) => i,
                None => {
                    order.push(key.clone());
                    groups.push((0, vec![Vec::new(); n_cols]));
                    order.len() - 1
                }
            };
            groups[gi].0 += 1;
            for (c, col) in groups[gi].1.iter_mut().enumerate() {
                if let Some(v) = value(r, c) {
                    col.push(v);
                }
            }
        }
    }
    order
        .into_iter()
        .zip(groups)
        .map(|(key, (count, cols))| GroupStats {
            key,
            count,
            numeric: cols
                .into_iter()
                .enumerate()
                .filter(|(_, vals)| !vals.is_empty())
                .map(|(c, vals)| {
                    let sum: f64 = vals.iter().sum();
                    (
                        c,
                        ColStats {
                            count: vals.len(),
                            sum,
                            mean: sum / vals.len() as f64,
                            min: vals.iter().copied().fold(f64::INFINITY, f64::min),
                            max: vals.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                        },
                    )
                })
                .collect(),
        })
        .collect()
}

/// Persisted view preferences of one table kind.  The default (no
/// filter, no sort, all columns visible in natural order) is not
/// written to the project file.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct TablePrefs {
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub filters: Vec<ColumnFilter>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub sort: Vec<SortKey>,
    /// Hidden column indices.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub hidden: Vec<usize>,
    /// Display order of columns (a permutation prefix; columns missing
    /// from the list keep their natural place after the listed ones).
    /// Empty = natural order.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub order: Vec<usize>,
    /// Filter / sort by the unrounded raw `f64` values where the table
    /// supplies them (quick-wins round).  Default `false` = the
    /// displayed strings, the pre-existing behaviour; not written when
    /// off, so older files load with it off.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub raw_values: bool,
    /// PP2b group-statistics key; `None` = grouping off.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group_by: Option<GroupBy>,
    /// PP2b conditional-formatting rules.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cond_rules: Vec<CondRule>,
}

impl TablePrefs {
    pub fn is_default(&self) -> bool {
        self.filters
            .iter()
            .all(|f| !f.is_active() && !f.has_invalid_bound())
            && self.sort.is_empty()
            && self.hidden.is_empty()
            && self.order.is_empty()
            && !self.raw_values
            && self.group_by.is_none()
            && self.cond_rules.is_empty()
    }

    /// Number of filters that actually restrict rows.
    pub fn active_filters(&self) -> usize {
        self.filters.iter().filter(|f| f.is_active()).count()
    }

    /// The filter of `column`, if one was ever edited.
    pub fn filter(&self, column: usize) -> Option<&ColumnFilter> {
        self.filters.iter().find(|f| f.column == column)
    }

    /// Mutable filter of `column`, created (inactive) on first edit.
    pub fn filter_mut(&mut self, column: usize) -> &mut ColumnFilter {
        if let Some(i) = self.filters.iter().position(|f| f.column == column) {
            &mut self.filters[i]
        } else {
            self.filters.push(ColumnFilter::new(column));
            self.filters.last_mut().unwrap()
        }
    }

    /// Drop every filter (sort and columns are kept).
    pub fn clear_filters(&mut self) {
        self.filters.clear();
    }

    /// Header-click sorting: plain click makes `column` the only key
    /// (ascending → descending → off); Shift-click appends / flips /
    /// removes it as a secondary key, keeping the other keys.
    pub fn click_sort(&mut self, column: usize, additive: bool) {
        let existing = self.sort.iter().position(|k| k.column == column);
        if !additive {
            match existing {
                Some(i) if self.sort.len() == 1 && !self.sort[i].descending => {
                    self.sort[i].descending = true;
                }
                Some(_) if self.sort.len() == 1 => self.sort.clear(),
                _ => {
                    self.sort = vec![SortKey {
                        column,
                        descending: false,
                    }]
                }
            }
            return;
        }
        match existing {
            None => self.sort.push(SortKey {
                column,
                descending: false,
            }),
            Some(i) if !self.sort[i].descending => self.sort[i].descending = true,
            Some(i) => {
                self.sort.remove(i);
            }
        }
    }

    /// `(priority, descending)` of `column` in the sort, 1-based.
    pub fn sort_state(&self, column: usize) -> Option<(usize, bool)> {
        self.sort
            .iter()
            .position(|k| k.column == column)
            .map(|i| (i + 1, self.sort[i].descending))
    }

    /// Visible columns of an `n_cols`-column table, in display order.
    /// Never empty for `n_cols > 0`: hiding everything falls back to
    /// showing all columns (the GUI also refuses to hide the last one).
    pub fn visible_columns(&self, n_cols: usize) -> Vec<usize> {
        let mut cols: Vec<usize> = Vec::with_capacity(n_cols);
        for &c in &self.order {
            if c < n_cols && !cols.contains(&c) {
                cols.push(c);
            }
        }
        for c in 0..n_cols {
            if !cols.contains(&c) {
                cols.push(c);
            }
        }
        let visible: Vec<usize> = cols
            .into_iter()
            .filter(|c| !self.hidden.contains(c))
            .collect();
        if visible.is_empty() && n_cols > 0 {
            (0..n_cols).collect()
        } else {
            visible
        }
    }

    pub fn is_hidden(&self, column: usize) -> bool {
        self.hidden.contains(&column)
    }

    pub fn set_hidden(&mut self, column: usize, hidden: bool) {
        if hidden {
            if !self.hidden.contains(&column) {
                self.hidden.push(column);
            }
        } else {
            self.hidden.retain(|&c| c != column);
        }
    }

    /// Move `column` one step in the display order of an `n_cols` table
    /// (`delta` = −1 / +1); materialises the full order first so the
    /// move is relative to what is on screen, hidden columns included.
    pub fn move_column(&mut self, column: usize, delta: isize, n_cols: usize) {
        let mut cols: Vec<usize> = Vec::with_capacity(n_cols);
        for &c in &self.order {
            if c < n_cols && !cols.contains(&c) {
                cols.push(c);
            }
        }
        for c in 0..n_cols {
            if !cols.contains(&c) {
                cols.push(c);
            }
        }
        let Some(i) = cols.iter().position(|&c| c == column) else {
            return;
        };
        let j = i as isize + delta;
        if j < 0 || j as usize >= cols.len() {
            return;
        }
        cols.swap(i, j as usize);
        self.order = if cols.iter().copied().eq(0..n_cols) {
            Vec::new()
        } else {
            cols
        };
    }

    /// Back to natural order with every column visible.
    pub fn reset_columns(&mut self) {
        self.hidden.clear();
        self.order.clear();
    }

    /// Drop nonsense from a hand-edited project file: duplicate /
    /// inactive-but-empty filters, duplicate sort keys, duplicate
    /// hidden/order entries, absurd list lengths.
    pub fn sanitized(mut self) -> Self {
        let mut seen = Vec::new();
        self.filters.retain(|f| {
            let keep = f.column < 512
                && !seen.contains(&f.column)
                && (f.is_active()
                    || f.has_invalid_bound()
                    || f.mode != FilterMode::Contains
                    || !f.text.trim().is_empty());
            if keep {
                seen.push(f.column);
            }
            keep
        });
        let mut seen = Vec::new();
        self.sort.retain(|k| {
            let keep = k.column < 512 && !seen.contains(&k.column);
            if keep {
                seen.push(k.column);
            }
            keep
        });
        self.sort.truncate(8);
        for list in [&mut self.hidden, &mut self.order] {
            let mut seen = Vec::new();
            list.retain(|&c| {
                let keep = c < 512 && !seen.contains(&c);
                if keep {
                    seen.push(c);
                }
                keep
            });
            list.truncate(512);
        }
        if let Some(g) = &self.group_by
            && (g.column.is_some_and(|c| c >= 512)
                || (g.column.is_none() && g.meta.trim().is_empty()))
        {
            self.group_by = None;
        }
        self.cond_rules.retain(|r| r.column < 512 && r.style <= 3);
        self.cond_rules.truncate(64);
        self
    }
}

/// Per-table-kind preferences of a project, keyed by the table kind's
/// stable key (the GUI's `TableKind::key`).  Only non-default entries
/// are kept.
pub type TablePrefsMap = BTreeMap<String, TablePrefs>;

/// Parse a displayed cell / typed bound as a number.  Accepts plain
/// decimals and scientific notation (the table number format), a
/// leading `+`, and thousands separators; rejects anything else
/// (`-`, `OK`, `1.5×DL`, empty).
pub fn parse_num(s: &str) -> Option<f64> {
    let t = s.trim().replace(',', "");
    if t.is_empty() {
        return None;
    }
    let v: f64 = t.parse().ok()?;
    v.is_finite().then_some(v)
}

/// Numeric-aware cell comparison: two numbers compare by value, a
/// number sorts before text, text compares case-insensitively, empty
/// cells sort last in ascending order.
pub fn compare_cells(a: &str, b: &str) -> Ordering {
    let (a, b) = (a.trim(), b.trim());
    match (a.is_empty(), b.is_empty()) {
        (true, true) => return Ordering::Equal,
        (true, false) => return Ordering::Greater,
        (false, true) => return Ordering::Less,
        (false, false) => {}
    }
    match (parse_num(a), parse_num(b)) {
        (Some(x), Some(y)) => x.partial_cmp(&y).unwrap_or(Ordering::Equal),
        (Some(_), None) => Ordering::Less,
        (None, Some(_)) => Ordering::Greater,
        (None, None) => a.to_lowercase().cmp(&b.to_lowercase()),
    }
}

/// Unrounded numeric value behind each displayed cell, row-major like
/// `rows` (`None` = text cell / no raw value).  Values are in the
/// **display units** of the table, so typed Range bounds mean the same
/// thing with the toggle on or off — only the rounding differs.
pub type RawRows = Vec<Vec<Option<f64>>>;

/// Row indices of `rows` after applying `prefs`: every active filter
/// must pass (AND), then a **stable** multi-key sort.  Filters / sort
/// keys pointing past the row width are ignored.  Display-string mode
/// (see [`apply_view_with_raw`] for the raw-values toggle).
pub fn apply_view(rows: &[Vec<String>], prefs: &TablePrefs) -> Vec<usize> {
    apply_view_with_raw(rows, None, prefs)
}

/// [`apply_view`] with the raw-values toggle: when
/// `prefs.raw_values` is on and `raw` supplies a value for a cell,
/// Range filters and sorting compare that unrounded `f64`; cells
/// without a raw value (and whole tables with `raw = None`) fall back
/// to the displayed string.  Contains / Equals always match the
/// displayed text.  With the toggle off this is exactly
/// [`apply_view`], raw values ignored.
pub fn apply_view_with_raw(
    rows: &[Vec<String>],
    raw: Option<&[Vec<Option<f64>>]>,
    prefs: &TablePrefs,
) -> Vec<usize> {
    let raw = if prefs.raw_values { raw } else { None };
    // Effective numeric value of a cell: raw when supplied, else the
    // parsed display string.
    let value = |r: usize, c: usize| -> Option<f64> {
        raw.and_then(|raw| raw.get(r).and_then(|row| row.get(c)).copied().flatten())
            .filter(|v| v.is_finite())
            .or_else(|| {
                rows.get(r)
                    .and_then(|row| row.get(c))
                    .and_then(|s| parse_num(s))
            })
    };
    // Pre-compile the active filters (lower-cased needle, parsed
    // bounds) so the per-row pass does no repeated work.
    struct Compiled<'a> {
        f: &'a ColumnFilter,
        needle: String,
        bounds: (Option<f64>, Option<f64>),
    }
    let active: Vec<Compiled> = prefs
        .filters
        .iter()
        .filter(|f| f.is_active())
        .map(|f| Compiled {
            f,
            needle: f.text.trim().to_lowercase(),
            bounds: f.bounds(),
        })
        .collect();
    let mut idx: Vec<usize> = (0..rows.len())
        .filter(|&r| {
            active.iter().all(|c| {
                let Some(cell) = rows[r].get(c.f.column) else {
                    return false;
                };
                match c.f.mode {
                    FilterMode::Contains => cell.to_lowercase().contains(&c.needle),
                    FilterMode::Equals => cell.trim().eq_ignore_ascii_case(&c.needle),
                    FilterMode::Range => value(r, c.f.column).is_some_and(|v| {
                        c.bounds.0.is_none_or(|a| v >= a) && c.bounds.1.is_none_or(|b| v <= b)
                    }),
                }
            })
        })
        .collect();
    if !prefs.sort.is_empty() {
        // Stable sort: equal keys keep the original row order, which is
        // what makes multi-key-by-repeated-single-sort predictable too.
        idx.sort_by(|&a, &b| {
            for key in &prefs.sort {
                let ord = match (value(a, key.column), value(b, key.column)) {
                    // Both numeric (raw or parsed): by value.  In
                    // display mode this is what compare_cells does; in
                    // raw mode it separates display-equal rows.
                    (Some(x), Some(y)) => x.partial_cmp(&y).unwrap_or(Ordering::Equal),
                    // One numeric, one not: number first, empty last
                    // (compare_cells' rule, raw values included).
                    (Some(_), None) => Ordering::Less,
                    (None, Some(_)) => Ordering::Greater,
                    _ => {
                        let ca = rows[a].get(key.column).map_or("", String::as_str);
                        let cb = rows[b].get(key.column).map_or("", String::as_str);
                        compare_cells(ca, cb)
                    }
                };
                if ord != Ordering::Equal {
                    return if key.descending { ord.reverse() } else { ord };
                }
            }
            Ordering::Equal
        });
    }
    idx
}

/// Whether `raw` actually carries values for this table (the filter
/// dialog labels the display-string fallback when it does not).
pub fn raw_has_values(raw: Option<&[Vec<Option<f64>>]>) -> bool {
    raw.is_some_and(|raw| raw.iter().flatten().any(|v| v.is_some_and(f64::is_finite)))
}

/// Distinct values of a column, sorted numeric-aware, for the Equals
/// dropdown.  Returns `None` when there are more than `limit` distinct
/// non-empty values (not an enum-like column).
pub fn distinct_values(rows: &[Vec<String>], column: usize, limit: usize) -> Option<Vec<String>> {
    let mut vals: Vec<String> = Vec::new();
    for row in rows {
        let Some(cell) = row.get(column) else {
            continue;
        };
        let cell = cell.trim();
        if cell.is_empty() || vals.iter().any(|v| v.eq_ignore_ascii_case(cell)) {
            continue;
        }
        vals.push(cell.to_string());
        if vals.len() > limit {
            return None;
        }
    }
    vals.sort_by(|a, b| compare_cells(a, b));
    Some(vals)
}

/// Whether a column looks numeric (every non-empty cell parses, and at
/// least one does) — the filter dialog defaults such columns to Range.
pub fn column_is_numeric(rows: &[Vec<String>], column: usize) -> bool {
    let mut any = false;
    for row in rows {
        let Some(cell) = row.get(column) else {
            continue;
        };
        if cell.trim().is_empty() {
            continue;
        }
        if parse_num(cell).is_none() {
            return false;
        }
        any = true;
    }
    any
}

/// Which rows an export / copy contains.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ExportScope {
    /// The filtered + sorted view currently on screen.
    #[default]
    Filtered,
    /// Every row, in the table's natural order (filters ignored;
    /// column visibility / order still apply).
    All,
    /// The selected rows (view order first, then selected rows the
    /// filter hides, in original order).
    Selected,
}

impl ExportScope {
    pub const ALL: [ExportScope; 3] = [
        ExportScope::Filtered,
        ExportScope::All,
        ExportScope::Selected,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            ExportScope::Filtered => "Filtered view",
            ExportScope::All => "All rows",
            ExportScope::Selected => "Selected rows",
        }
    }
}

/// Render `header` + the chosen rows of `rows` as CSV/TSV through the
/// existing results writer.  `view` is the [`apply_view`] result,
/// `selected` the selected original row indices.  Only visible columns
/// are written, in display order; the header row is always included
/// (also for clipboard TSV, so a paste into Excel keeps its headings).
#[allow(clippy::too_many_arguments)]
pub fn export_text(
    title: &str,
    header: &[String],
    rows: &[Vec<String>],
    prefs: &TablePrefs,
    view: &[usize],
    selected: &[usize],
    scope: ExportScope,
    delim: Delimiter,
    bom: bool,
) -> String {
    let cols = prefs.visible_columns(header.len());
    let pick: Vec<usize> = match scope {
        ExportScope::Filtered => view.to_vec(),
        ExportScope::All => (0..rows.len()).collect(),
        ExportScope::Selected => {
            // Selected rows in view order first, then any selected rows
            // the filter currently hides (selection survives filtering,
            // so exporting it must not silently drop rows).
            let mut pick: Vec<usize> = view
                .iter()
                .copied()
                .filter(|r| selected.contains(r))
                .collect();
            for &r in selected {
                if r < rows.len() && !pick.contains(&r) {
                    pick.push(r);
                }
            }
            pick
        }
    };
    let table = ResultTable {
        title: title.to_string(),
        header: cols
            .iter()
            .map(|&c| header.get(c).cloned().unwrap_or_default())
            .collect(),
        rows: pick
            .iter()
            .filter_map(|&r| rows.get(r))
            .map(|row| {
                cols.iter()
                    .map(|&c| row.get(c).cloned().unwrap_or_default())
                    .collect()
            })
            .collect(),
    };
    render_table(&table, delim, bom)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn rows(data: &[&[&str]]) -> Vec<Vec<String>> {
        data.iter()
            .map(|r| r.iter().map(|s| s.to_string()).collect())
            .collect()
    }

    fn sample() -> Vec<Vec<String>> {
        rows(&[
            &["1", "BEAM", "0", "10.5", "OK"],
            &["2", "TRUSS", "3", "-2", "NG"],
            &["10", "BEAM", "3", "7.25", "OK"],
            &["3", "beam", "6", "1e2", "ok"],
            &["4", "PLATE", "", "abc", ""],
        ])
    }

    fn filter(column: usize, mode: FilterMode, text: &str) -> ColumnFilter {
        ColumnFilter {
            column,
            mode,
            text: text.into(),
            ..Default::default()
        }
    }

    #[test]
    fn text_contains_and_enum_equals() {
        let r = sample();
        let mut p = TablePrefs::default();
        p.filters.push(filter(1, FilterMode::Contains, "bea"));
        assert_eq!(apply_view(&r, &p), vec![0, 2, 3]);
        p.filters = vec![filter(4, FilterMode::Equals, "OK")];
        assert_eq!(apply_view(&r, &p), vec![0, 2, 3]);
        // Equals is exact, not a substring.
        p.filters = vec![filter(4, FilterMode::Equals, "O")];
        assert!(apply_view(&r, &p).is_empty());
        // Empty needle is inactive.
        p.filters = vec![filter(1, FilterMode::Contains, "  ")];
        assert_eq!(apply_view(&r, &p).len(), 5);
    }

    #[test]
    fn numeric_range_inclusive_and_reversed() {
        let r = sample();
        let mut p = TablePrefs::default();
        let mut f = filter(3, FilterMode::Range, "");
        f.min = "7.25".into();
        f.max = "10.5".into();
        p.filters.push(f);
        assert_eq!(apply_view(&r, &p), vec![0, 2]);
        // Reversed bounds mean the same interval; non-numeric excluded.
        p.filters[0].min = "200".into();
        p.filters[0].max = "-2".into();
        assert_eq!(apply_view(&r, &p), vec![0, 1, 2, 3]);
        // One-sided.
        p.filters[0].min = String::new();
        p.filters[0].max = "0".into();
        assert_eq!(apply_view(&r, &p), vec![1]);
        // Unparsable bound: inactive + flagged, not "match nothing".
        p.filters[0].max = "soon".into();
        assert!(!p.filters[0].is_active() && p.filters[0].has_invalid_bound());
        assert_eq!(apply_view(&r, &p).len(), 5);
    }

    #[test]
    fn combined_filters_are_and() {
        let r = sample();
        let mut p = TablePrefs::default();
        p.filters.push(filter(1, FilterMode::Contains, "beam"));
        let mut f = filter(3, FilterMode::Range, "");
        f.min = "50".into();
        p.filters.push(f);
        p.filters.push(filter(4, FilterMode::Equals, "ok"));
        assert_eq!(apply_view(&r, &p), vec![3]);
        assert_eq!(p.active_filters(), 3);
        p.clear_filters();
        assert_eq!(apply_view(&r, &p).len(), 5);
    }

    #[test]
    fn sort_numeric_aware_stable_multi_key() {
        let r = sample();
        let mut p = TablePrefs::default();
        // IDs 1, 2, 10, 3, 4 sort numerically, not lexicographically.
        p.sort.push(SortKey {
            column: 0,
            descending: false,
        });
        assert_eq!(apply_view(&r, &p), vec![0, 1, 3, 4, 2]);
        // Multi-key: type asc, then value desc; equal keys keep input
        // order (stability): BEAM rows 0 (10.5), 2 (7.25), 3 (100).
        p.sort = vec![
            SortKey {
                column: 1,
                descending: false,
            },
            SortKey {
                column: 3,
                descending: true,
            },
        ];
        assert_eq!(apply_view(&r, &p), vec![3, 0, 2, 4, 1]);
        // Stability alone: sorting by the OK/NG column keeps the
        // original order inside each group.
        p.sort = vec![SortKey {
            column: 4,
            descending: false,
        }];
        let v = apply_view(&r, &p);
        assert_eq!(v, vec![1, 0, 2, 3, 4], "NG < OK, empty last");
    }

    #[test]
    fn header_click_sort_cycles() {
        let mut p = TablePrefs::default();
        p.click_sort(2, false);
        assert_eq!(p.sort_state(2), Some((1, false)));
        p.click_sort(2, false);
        assert_eq!(p.sort_state(2), Some((1, true)));
        p.click_sort(2, false);
        assert!(p.sort.is_empty());
        // Shift-click builds multi-key and cycles only that key.
        p.click_sort(1, false);
        p.click_sort(3, true);
        assert_eq!(p.sort_state(1), Some((1, false)));
        assert_eq!(p.sort_state(3), Some((2, false)));
        p.click_sort(3, true);
        assert_eq!(p.sort_state(3), Some((2, true)));
        p.click_sort(3, true);
        assert_eq!(p.sort_state(3), None);
        assert_eq!(p.sort_state(1), Some((1, false)));
        // Plain click elsewhere replaces the multi-key sort.
        p.click_sort(0, false);
        assert_eq!(p.sort.len(), 1);
    }

    #[test]
    fn columns_visibility_order_reset() {
        let mut p = TablePrefs::default();
        assert_eq!(p.visible_columns(4), vec![0, 1, 2, 3]);
        p.set_hidden(1, true);
        p.move_column(3, -1, 4);
        assert_eq!(p.visible_columns(4), vec![0, 3, 2]);
        assert_eq!(p.order, vec![0, 1, 3, 2]);
        p.move_column(0, -1, 4); // already first: no-op
        assert_eq!(p.order, vec![0, 1, 3, 2]);
        p.reset_columns();
        assert!(p.is_default());
        // Hiding everything falls back to all columns.
        p.hidden = vec![0, 1, 2, 3];
        assert_eq!(p.visible_columns(4), vec![0, 1, 2, 3]);
        // Stale indices from a wider table are ignored.
        p.hidden = vec![9];
        p.order = vec![9, 2];
        assert_eq!(p.visible_columns(4), vec![2, 0, 1, 3]);
    }

    #[test]
    fn distinct_and_numeric_detection() {
        let r = sample();
        assert_eq!(
            distinct_values(&r, 4, 30).unwrap(),
            vec!["NG".to_string(), "OK".to_string()]
        );
        assert!(distinct_values(&r, 0, 3).is_none());
        assert!(column_is_numeric(&r, 0));
        assert!(!column_is_numeric(&r, 3)); // "abc"
        assert!(!column_is_numeric(&r, 1));
    }

    #[test]
    fn export_filtered_all_selected_csv_tsv_bom() {
        let header: Vec<String> = ["ID", "Type", "Note"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        let r = rows(&[
            &["1", "BEAM", "a,b"],
            &["2", "TRUSS", "x"],
            &["3", "BEAM", "y"],
        ]);
        let mut p = TablePrefs::default();
        p.filters.push(filter(1, FilterMode::Equals, "BEAM"));
        p.set_hidden(2, true);
        let view = apply_view(&r, &p);
        let csv = export_text(
            "T",
            &header,
            &r,
            &p,
            &view,
            &[2],
            ExportScope::Filtered,
            Delimiter::Comma,
            true,
        );
        assert_eq!(csv, "\u{feff}ID,Type\n1,BEAM\n3,BEAM\n");
        let all = export_text(
            "T",
            &header,
            &r,
            &p,
            &view,
            &[2],
            ExportScope::All,
            Delimiter::Comma,
            false,
        );
        assert_eq!(all, "ID,Type\n1,BEAM\n2,TRUSS\n3,BEAM\n");
        // Selected rows as TSV (clipboard shape), header included.
        let tsv = export_text(
            "T",
            &header,
            &r,
            &p,
            &view,
            &[2, 0],
            ExportScope::Selected,
            Delimiter::Tab,
            false,
        );
        assert_eq!(tsv, "ID\tType\n1\tBEAM\n3\tBEAM\n");
        // A selected row hidden by the filter is still exported.
        let tsv = export_text(
            "T",
            &header,
            &r,
            &p,
            &view,
            &[1],
            ExportScope::Selected,
            Delimiter::Tab,
            false,
        );
        assert_eq!(tsv, "ID\tType\n2\tTRUSS\n");
        // Quoting survives when the hidden column is shown again.
        p.reset_columns();
        let view = apply_view(&r, &p);
        let csv = export_text(
            "T",
            &header,
            &r,
            &p,
            &view,
            &[],
            ExportScope::Filtered,
            Delimiter::Comma,
            false,
        );
        assert!(csv.contains("\"a,b\""), "{csv}");
    }

    #[test]
    fn prefs_serde_round_trip_and_sanitize() {
        let mut p = TablePrefs::default();
        let mut f = filter(3, FilterMode::Range, "");
        f.min = "-1.5".into();
        p.filters.push(f);
        p.filters.push(filter(1, FilterMode::Equals, "BEAM"));
        p.sort.push(SortKey {
            column: 3,
            descending: true,
        });
        p.hidden = vec![2];
        p.order = vec![0, 3, 1, 2];
        let json = serde_json::to_string(&p).unwrap();
        let back: TablePrefs = serde_json::from_str(&json).unwrap();
        assert_eq!(back, p);
        // Default prefs serialise to an empty object.
        assert_eq!(serde_json::to_string(&TablePrefs::default()).unwrap(), "{}");
        // Hand-edited nonsense is dropped, the rest kept.
        let bad: TablePrefs = serde_json::from_str::<TablePrefs>(
            r#"{"filters":[{"column":1,"mode":"equals","text":"BEAM"},
                            {"column":1,"mode":"contains","text":"x"},
                            {"column":2,"mode":"contains","text":""}],
                "sort":[{"column":1},{"column":1,"descending":true}],
                "hidden":[2,2,9999],"order":[3,3,1]}"#,
        )
        .unwrap()
        .sanitized();
        assert_eq!(bad.filters.len(), 1);
        assert_eq!(bad.sort.len(), 1);
        assert_eq!(bad.hidden, vec![2]);
        assert_eq!(bad.order, vec![3, 1]);
    }

    /// Quick-wins round: raw-values toggle.  Two rows display the same
    /// rounded "1.0000" but their raw values straddle a bound between
    /// them; display mode cannot separate them, raw mode can.  Sorting
    /// likewise orders display-equal rows by raw value.  Default off,
    /// persisted per table, fallback when no raw values are supplied.
    #[test]
    fn raw_values_filter_and_sort() {
        // Display strings rounded to 4 decimals, as the tables format.
        let r = rows(&[&["1", "1.0000"], &["2", "1.0000"], &["3", "2.5000"]]);
        let raw: RawRows = vec![
            vec![Some(1.0), Some(0.999_96)],
            vec![Some(2.0), Some(1.000_04)],
            vec![Some(3.0), Some(2.5)],
        ];
        let mut p = TablePrefs::default();
        let mut f = filter(1, FilterMode::Range, "");
        f.min = "1.0".into();
        p.filters.push(f);
        // Display mode (default): both "1.0000" rows pass min = 1.0.
        assert!(!p.raw_values && !p.is_default());
        assert_eq!(apply_view(&r, &p), vec![0, 1, 2]);
        assert_eq!(apply_view_with_raw(&r, Some(&raw), &p), vec![0, 1, 2]);
        // Raw mode: 0.99996 < 1.0 is filtered out.
        p.raw_values = true;
        assert_eq!(apply_view_with_raw(&r, Some(&raw), &p), vec![1, 2]);
        // No raw values supplied: labelled fallback = display strings.
        assert_eq!(apply_view_with_raw(&r, None, &p), vec![0, 1, 2]);
        assert!(raw_has_values(Some(&raw)));
        assert!(!raw_has_values(None));
        assert!(!raw_has_values(Some(&[vec![None]])));
        // Sort: display-equal rows keep input order in display mode,
        // raw mode orders by the unrounded value (descending here
        // would put row 1 before row 0; ascending keeps 0, 1, 2 but
        // with the rows swapped in the input it must reorder).
        let r2 = rows(&[&["2", "1.0000"], &["1", "1.0000"], &["3", "0.5000"]]);
        let raw2: RawRows = vec![
            vec![Some(2.0), Some(1.000_04)],
            vec![Some(1.0), Some(0.999_96)],
            vec![Some(3.0), Some(0.5)],
        ];
        let mut p2 = TablePrefs::default();
        p2.sort.push(SortKey {
            column: 1,
            descending: false,
        });
        assert_eq!(apply_view(&r2, &p2), vec![2, 0, 1], "stable, display-equal");
        p2.raw_values = true;
        assert_eq!(apply_view_with_raw(&r2, Some(&raw2), &p2), vec![2, 1, 0]);
        // Persistence: on is written, off is not (old files = off).
        let json = serde_json::to_string(&p2).unwrap();
        assert!(json.contains("\"raw_values\":true"), "{json}");
        let back: TablePrefs = serde_json::from_str(&json).unwrap();
        assert_eq!(back, p2);
        let old: TablePrefs = serde_json::from_str("{}").unwrap();
        assert!(!old.raw_values && old.is_default());
        // A prefs with only the toggle on is not default (it persists).
        let only = TablePrefs {
            raw_values: true,
            ..Default::default()
        };
        assert!(!only.is_default());
    }

    /// Perf sanity: 10 000 rows × 8 columns, two filters + two sort
    /// keys.  The bound is deliberately generous (debug build, shared
    /// CI CPU); the measured time is printed for the round report.
    #[test]
    fn perf_10k_rows_filter_sort() {
        let kinds = ["BEAM", "TRUSS", "PLATE", "CABLE"];
        let r: Vec<Vec<String>> = (0..10_000)
            .map(|i| {
                vec![
                    i.to_string(),
                    kinds[i % 4].to_string(),
                    format!("{}", (i * 37 % 1000) as f64 / 10.0),
                    format!("{}", (i * 91 % 500) as f64 - 250.0),
                    if i % 7 == 0 { "NG" } else { "OK" }.to_string(),
                    format!("CS{}", i % 12),
                    format!("{}", i % 97),
                    format!("{:.4e}", i as f64 * 1234.5),
                ]
            })
            .collect();
        let mut p = TablePrefs::default();
        p.filters.push(filter(1, FilterMode::Equals, "BEAM"));
        let mut f = filter(3, FilterMode::Range, "");
        f.min = "-100".into();
        f.max = "100".into();
        p.filters.push(f);
        p.sort = vec![
            SortKey {
                column: 2,
                descending: true,
            },
            SortKey {
                column: 0,
                descending: false,
            },
        ];
        let t0 = Instant::now();
        let view = apply_view(&r, &p);
        let dt = t0.elapsed();
        eprintln!(
            "table_view 10k rows filter+sort: {:?} ({} rows kept)",
            dt,
            view.len()
        );
        assert!(!view.is_empty() && view.len() < 10_000);
        assert!(dt.as_secs() < 5, "10k filter+sort took {dt:?}");
        // Sorted descending by column 2.
        let vals: Vec<f64> = view.iter().map(|&i| parse_num(&r[i][2]).unwrap()).collect();
        assert!(vals.windows(2).all(|w| w[0] >= w[1]));
    }

    #[test]
    fn pp2b_group_stats_and_cond_rules() {
        let r = rows(&[
            &["1", "BEAM", "10", "OK"],
            &["2", "BEAM", "20", "NG"],
            &["3", "TRUSS", "5", "OK"],
            &["4", "TRUSS", "abc", "OK"],
        ]);
        // Group by column 1 keys; row 0 also in a second group
        // (multi-group metadata) so counts sum above the row count.
        let keys: Vec<Vec<String>> = vec![
            vec!["BEAM".into(), "G1".into()],
            vec!["BEAM".into()],
            vec!["TRUSS".into()],
            vec![],
        ];
        let prefs = TablePrefs::default();
        let groups = group_stats(&r, &[0, 1, 2, 3], &keys, None, &prefs);
        assert_eq!(
            groups.iter().map(|g| g.key.as_str()).collect::<Vec<_>>(),
            vec!["BEAM", "G1", "TRUSS", "(none)"]
        );
        let beam = &groups[0];
        assert_eq!(beam.count, 2);
        let col2 = beam.numeric.iter().find(|(c, _)| *c == 2).unwrap().1;
        assert_eq!(
            (col2.count, col2.sum, col2.mean, col2.min, col2.max),
            (2, 30.0, 15.0, 10.0, 20.0)
        );
        assert_eq!(groups.iter().map(|g| g.count).sum::<usize>(), 5);
        // Non-numeric cell excluded from its column aggregate.
        let none = &groups[3];
        assert!(none.numeric.iter().all(|(c, _)| *c != 2));
        // Raw values win when the toggle is on.
        let raw: RawRows = vec![
            vec![None, None, Some(10.4), None],
            vec![None, None, Some(20.6), None],
            vec![None, None, Some(5.0), None],
            vec![None, None, None, None],
        ];
        let mut prefs_raw = TablePrefs::default();
        prefs_raw.raw_values = true;
        let groups = group_stats(&r, &[0, 1], &keys, Some(&raw), &prefs_raw);
        let col2 = groups[0].numeric.iter().find(|(c, _)| *c == 2).unwrap().1;
        assert!((col2.sum - 31.0).abs() < 1e-12);

        // Conditional rules: first match wins, NG beats user rules.
        let rules = vec![
            CondRule {
                column: 2,
                op: CondOp::Gt,
                threshold: "15".into(),
                style: 1,
            },
            CondRule {
                column: 2,
                op: CondOp::Gt,
                threshold: "5".into(),
                style: 2,
            },
            CondRule {
                column: 3,
                op: CondOp::Contains,
                threshold: "ok".into(),
                style: 2,
            },
            CondRule {
                column: 3,
                op: CondOp::Eq,
                threshold: "NG".into(),
                style: 3,
            },
        ];
        assert_eq!(cond_style("20", Some(20.0), 2, &rules), Some(1));
        assert_eq!(cond_style("10", Some(10.0), 2, &rules), Some(2));
        assert_eq!(cond_style("5", Some(5.0), 2, &rules), None);
        assert_eq!(cond_style("OK", None, 3, &rules), Some(2));
        assert_eq!(
            cond_style("NG", None, 3, &rules),
            Some(0),
            "semantic NG wins"
        );
        assert_eq!(cond_style("abc", None, 2, &rules), None);

        // Persistence: group key + rules round-trip; old files off.
        let mut p = TablePrefs::default();
        p.group_by = Some(GroupBy {
            column: None,
            meta: "section".into(),
        });
        p.cond_rules = rules;
        assert!(!p.is_default());
        let json = serde_json::to_string(&p).unwrap();
        let back: TablePrefs = serde_json::from_str(&json).unwrap();
        assert_eq!(back, p);
        let old: TablePrefs = serde_json::from_str("{}").unwrap();
        assert!(old.group_by.is_none() && old.cond_rules.is_empty() && old.is_default());
        // Sanitise drops nonsense.
        let bad: TablePrefs = serde_json::from_str::<TablePrefs>(
            r#"{"group_by":{"meta":""},"cond_rules":[{"column":9999,"op":"gt","threshold":"1","style":0},{"column":1,"op":"gt","threshold":"1","style":9}]}"#,
        )
        .unwrap()
        .sanitized();
        assert!(bad.group_by.is_none() && bad.cond_rules.is_empty());
    }
}
