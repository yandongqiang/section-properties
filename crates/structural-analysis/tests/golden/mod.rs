//! Checked-in golden bit patterns for the captured-bits gates.
//!
//! These files replace hand-transcribed `f64::to_bits()` hex literals.  A
//! literal can be mistyped (a transposed pair, a flipped sign) and a test that
//! compares against the wrong word either fails for the wrong reason or, when
//! the typo happens to match the new build, verifies nothing.  A data file is
//! *mechanically* generated (see the bless path below) and its shape is
//! checked on every load, so truncation and reordering are loud failures
//! rather than a quietly shorter or permuted gate.
//!
//! # File format
//!
//! ```text
//! # comment lines start with '#' and are ignored
//! @field <name> <count> <kind>
//! <16 hex digits>
//! ...
//! ```
//!
//! `@field` starts a block: `<name>` identifies the model and quantity
//! (`cantilever.u`), `<count>` is the **exact** number of words that must
//! follow, and `<kind>` names the result field for failure messages (`U`
//! displacements, `R` reactions, `F` member end forces).  Each following line
//! is one `f64::to_bits()` word written as exactly 16 lower-case hex digits.
//! A file is accepted only when every block holds exactly its declared number
//! of words, so a missing line is a load-time count error — never a shorter
//! gate.
//!
//! # Regeneration (bless)
//!
//! A normal test run never writes a baseline.  Regeneration is a separate,
//! explicitly opted-in action: the bless test is `#[ignore]`d **and** the
//! writer refuses unless `SECTION_PROPS_BLESS_GOLDEN=1` is set in the
//! environment.  For example:
//!
//! ```text
//! SECTION_PROPS_BLESS_GOLDEN=1 cargo test -p structural-analysis \
//!     --test mixed_shell_frame -- --ignored bless
//! ```
//!
//! Without that variable [`bless_write`] returns [`BlessOutcome::Refused`]
//! and leaves the file on disk untouched.
//!
//! This module is shared by several integration-test binaries; each uses a
//! subset of it, so unused-item warnings are suppressed here rather than at
//! every call site.
#![allow(dead_code)]

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

/// The one environment variable that opts into rewriting a golden file.
pub const BLESS_ENV: &str = "SECTION_PROPS_BLESS_GOLDEN";

/// Directory holding the checked-in data files (this `tests/golden/` folder).
pub const GOLDEN_DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/golden");

/// Path of a checked-in golden file by name.
pub fn golden_path(name: &str) -> PathBuf {
    Path::new(GOLDEN_DIR).join(name)
}

/// What went wrong while reading a golden file.
#[derive(Debug, PartialEq, Eq)]
pub enum GoldenError {
    /// The file could not be read.
    Io { path: String, message: String },
    /// An `@...` line is not a well-formed `@field <name> <count> <kind>`.
    MalformedDirective { line: usize, found: String },
    /// A data line is not exactly 16 hex digits.
    MalformedWord { line: usize, found: String },
    /// A block holds a different number of words than it declares.
    CountMismatch {
        field: String,
        declared: usize,
        found: usize,
    },
    /// A data line appears before any `@field` block.
    OrphanWord { line: usize, found: String },
    /// The same field name appears twice.
    DuplicateField { field: String },
    /// The requested field is not in the file.
    UnknownField { field: String, known: Vec<String> },
}

impl fmt::Display for GoldenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GoldenError::Io { path, message } => {
                write!(f, "cannot read golden file `{path}`: {message}")
            }
            GoldenError::MalformedDirective { line, found } => write!(
                f,
                "golden line {line}: expected `@field <name> <count> <kind>`, found `{found}`"
            ),
            GoldenError::MalformedWord { line, found } => write!(
                f,
                "golden line {line}: expected a 16-hex-digit u64 word, found `{found}`"
            ),
            GoldenError::CountMismatch {
                field,
                declared,
                found,
            } => write!(
                f,
                "golden field `{field}` declares {declared} words but the file holds {found}"
            ),
            GoldenError::OrphanWord { line, found } => write!(
                f,
                "golden line {line}: word `{found}` appears before any `@field` block"
            ),
            GoldenError::DuplicateField { field } => {
                write!(f, "golden field `{field}` is declared more than once")
            }
            GoldenError::UnknownField { field, known } => {
                write!(f, "golden file has no field `{field}` (known: {known:?})")
            }
        }
    }
}

/// One `@field` block: a named, ordered run of bit patterns.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GoldenField {
    /// Model/quantity name, e.g. `cantilever.u`.
    pub name: String,
    /// Result field kind (`U`, `R` or `F`), for failure messages.
    pub kind: char,
    /// The count declared in the `@field` header.
    pub declared: usize,
    /// The words that followed, validated to have length `declared`.
    pub words: Vec<u64>,
}

/// A parsed golden file: ordered fields, each with a validated length.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GoldenFile {
    fields: Vec<GoldenField>,
}

impl GoldenFile {
    /// Parse golden text that was already read (used by the loader tests).
    pub fn parse(text: &str) -> Result<Self, GoldenError> {
        let mut fields: Vec<GoldenField> = Vec::new();
        let mut open: Option<GoldenField> = None;

        for (index, raw) in text.lines().enumerate() {
            let line_no = index + 1;
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            if let Some(rest) = line.strip_prefix('@') {
                if let Some(field) = open.take() {
                    finish(field, &mut fields)?;
                }
                let mut parts = rest.split_whitespace();
                let (Some("field"), Some(name), Some(count), Some(kind), None) = (
                    parts.next(),
                    parts.next(),
                    parts.next(),
                    parts.next(),
                    parts.next(),
                ) else {
                    return Err(GoldenError::MalformedDirective {
                        line: line_no,
                        found: line.to_string(),
                    });
                };
                let Ok(declared) = count.parse::<usize>() else {
                    return Err(GoldenError::MalformedDirective {
                        line: line_no,
                        found: line.to_string(),
                    });
                };
                let kind = kind.chars().next().unwrap_or('?');
                open = Some(GoldenField {
                    name: name.to_string(),
                    kind,
                    declared,
                    words: Vec::with_capacity(declared),
                });
                continue;
            }

            if line.len() != 16 || !line.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err(GoldenError::MalformedWord {
                    line: line_no,
                    found: line.to_string(),
                });
            }
            let Some(field) = open.as_mut() else {
                return Err(GoldenError::OrphanWord {
                    line: line_no,
                    found: line.to_string(),
                });
            };
            field
                .words
                .push(u64::from_str_radix(line, 16).expect("16 hex digits fit in u64"));
        }

        if let Some(field) = open.take() {
            finish(field, &mut fields)?;
        }
        Ok(GoldenFile { fields })
    }

    /// Read and parse a checked-in golden file by name.
    pub fn load(name: &str) -> Result<Self, GoldenError> {
        Self::load_from(&golden_path(name))
    }

    /// Read and parse a golden file from an explicit path.
    pub fn load_from(path: &Path) -> Result<Self, GoldenError> {
        let text = fs::read_to_string(path).map_err(|error| GoldenError::Io {
            path: path.display().to_string(),
            message: error.to_string(),
        })?;
        Self::parse(&text)
    }

    /// All fields, in file order.
    pub fn fields(&self) -> &[GoldenField] {
        &self.fields
    }

    /// Look up one field, reporting the known names when it is absent.
    pub fn field(&self, name: &str) -> Result<&GoldenField, GoldenError> {
        self.fields
            .iter()
            .find(|field| field.name == name)
            .ok_or_else(|| GoldenError::UnknownField {
                field: name.to_string(),
                known: self.fields.iter().map(|f| f.name.clone()).collect(),
            })
    }

    /// Assert that `actual` is bit-for-bit the field called `name`.
    ///
    /// The length is checked first (a model whose result shape changed must
    /// fail here, not be silently zipped short), then every word.  A mismatch
    /// names the field, its kind, the word index and both words in hex and as
    /// `f64`, so a failure is diagnosable without reading the test.
    #[track_caller]
    pub fn assert_bits(&self, name: &str, actual: &[u64]) {
        let field = self.field(name).unwrap_or_else(|error| panic!("{error}"));
        assert_eq!(
            actual.len(),
            field.words.len(),
            "golden field `{name}` ({}) expects {} words, but the model produced {}",
            field.kind,
            field.words.len(),
            actual.len()
        );
        for (index, (&expected, &got)) in field.words.iter().zip(actual).enumerate() {
            if got != expected {
                panic!(
                    "golden mismatch: field `{name}` ({}) word {index}: \
                     expected 0x{expected:016x} ({:?}), got 0x{got:016x} ({:?})",
                    field.kind,
                    f64::from_bits(expected),
                    f64::from_bits(got)
                );
            }
        }
    }
}

/// Validate the block length (and uniqueness) and push it.
fn finish(mut field: GoldenField, fields: &mut Vec<GoldenField>) -> Result<(), GoldenError> {
    if field.words.len() != field.declared {
        return Err(GoldenError::CountMismatch {
            field: field.name,
            declared: field.declared,
            found: field.words.len(),
        });
    }
    if fields.iter().any(|seen| seen.name == field.name) {
        return Err(GoldenError::DuplicateField { field: field.name });
    }
    field.words.shrink_to_fit();
    fields.push(field);
    Ok(())
}

/// Outcome of a bless attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlessOutcome {
    /// The environment opted in and the file was rewritten.
    Written,
    /// The environment did not opt in; nothing was touched.
    Refused,
}

/// The whole blessing gate, as a pure predicate: only the exact string `"1"`
/// opts in.  Present-but-empty, `"0"`, `"true"` and anything else refuse.
pub fn bless_enabled_from(value: Option<&str>) -> bool {
    value == Some("1")
}

/// Whether the current process opted into rewriting golden files.
pub fn bless_enabled() -> bool {
    bless_enabled_from(std::env::var(BLESS_ENV).ok().as_deref())
}

/// Write `payload` to `path` only when blessing is opted in.
///
/// This is the single write path used by the bless tests.  When the gate is
/// closed it returns [`BlessOutcome::Refused`] **before** touching the file.
pub fn bless_write(path: &Path, payload: &str) -> Result<BlessOutcome, GoldenError> {
    bless_write_gated(path, payload, bless_enabled())
}

/// [`bless_write`] with the gate supplied explicitly (used to test the gate).
pub fn bless_write_gated(
    path: &Path,
    payload: &str,
    enabled: bool,
) -> Result<BlessOutcome, GoldenError> {
    if !enabled {
        return Ok(BlessOutcome::Refused);
    }
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|error| GoldenError::Io {
            path: parent.display().to_string(),
            message: error.to_string(),
        })?;
    }
    fs::write(path, payload).map_err(|error| GoldenError::Io {
        path: path.display().to_string(),
        message: error.to_string(),
    })?;
    Ok(BlessOutcome::Written)
}

/// Builds the exact text of a golden file, header included.
///
/// The bless tests use the same builder as the checked-in files, so the
/// header (field order, counts and the regeneration command) stays with the
/// data instead of being maintained by hand.
pub struct GoldenDraft {
    model: String,
    target: &'static str,
    fields: Vec<GoldenField>,
}

impl GoldenDraft {
    /// Start a draft for `model`, naming the integration-test target whose
    /// bless test regenerates it.
    pub fn new(model: &str, target: &'static str) -> Self {
        Self {
            model: model.to_string(),
            target,
            fields: Vec::new(),
        }
    }

    /// Append one field; `kind` is `U`, `R` or `F`.
    pub fn field(mut self, name: &str, kind: char, words: &[u64]) -> Self {
        self.fields.push(GoldenField {
            name: name.to_string(),
            kind,
            declared: words.len(),
            words: words.to_vec(),
        });
        self
    }

    /// Render the file text (comments + `@field` headers + words).
    pub fn render(&self) -> String {
        let mut out = String::new();
        out.push_str(
            "# section-properties golden baseline (checked in; read by the captured-bits gates)\n",
        );
        out.push_str(&format!("# model: {}\n", self.model));
        out.push_str("# fields, in order: ");
        for (i, field) in self.fields.iter().enumerate() {
            if i > 0 {
                out.push_str(", ");
            }
            out.push_str(&format!(
                "{} ({} words, {})",
                field.name,
                field.words.len(),
                field.kind
            ));
        }
        out.push('\n');
        out.push_str(
            "# format: `@field <name> <count> <kind>` starts a block, then one 16-hex-digit\n",
        );
        out.push_str("#         f64::to_bits() word per line; '#' lines are comments.\n");
        out.push_str("# kinds: U = displacements, R = reactions, F = member end forces\n");
        out.push_str(&format!(
            "# regenerate: {BLESS_ENV}=1 cargo test -p structural-analysis --test {} -- --ignored bless\n",
            self.target
        ));
        for field in &self.fields {
            out.push_str(&format!(
                "@field {} {} {}\n",
                field.name,
                field.words.len(),
                field.kind
            ));
            for word in &field.words {
                out.push_str(&format!("{word:016x}\n"));
            }
        }
        out
    }

    /// Rewrite `name` in the golden directory (refuses without the env var).
    pub fn write(&self, name: &str) -> Result<BlessOutcome, GoldenError> {
        let path = golden_path(name);
        let outcome = bless_write(&path, &self.render())?;
        if outcome == BlessOutcome::Refused {
            panic!(
                "refusing to rewrite {}: set {BLESS_ENV}=1 to bless",
                path.display()
            );
        }
        Ok(outcome)
    }
}
