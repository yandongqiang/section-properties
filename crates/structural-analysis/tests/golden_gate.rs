//! The golden-file loader's own safety gates.
//!
//! These tests never touch the checked-in baselines: each one derives a
//! damaged copy in its own temporary directory.  They pin down the three ways
//! a hand-maintained constant list used to go wrong — a lost line (truncation),
//! a swapped pair (reordering) and a mistyped word (malformed) — plus the fact
//! that rewriting a baseline needs an explicit opt-in.

mod golden;

use std::any::Any;
use std::fs;
use std::panic::{self, AssertUnwindSafe};
use std::path::PathBuf;

/// A fresh scratch directory for one test.
fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "section-properties-golden-{}-{name}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create scratch dir");
    dir
}

fn checked_in(name: &str) -> String {
    fs::read_to_string(golden::golden_path(name)).expect("read the checked-in baseline")
}

fn panic_message(payload: Box<dyn Any + Send>) -> String {
    payload
        .downcast_ref::<&str>()
        .map(|s| s.to_string())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "<non-string panic>".to_string())
}

/// Dropping one word line must fail at load time with a count error that
/// names the field and the expected length.
#[test]
fn golden_gate_rejects_truncated_file() {
    let text = checked_in("frame_baseline.txt");
    let mut lines: Vec<&str> = text.lines().collect();
    let last = lines.pop().expect("baseline is not empty");
    assert_eq!(last.len(), 16, "last line must be a word");
    let truncated = lines.join("\n") + "\n";

    let path = scratch("truncated").join("frame_baseline.txt");
    fs::write(&path, truncated).expect("write truncated copy");

    let error = golden::GoldenFile::load_from(&path).expect_err("a truncated file must not load");
    let message = error.to_string();
    assert!(
        matches!(&error, golden::GoldenError::CountMismatch { field, declared: 36, found: 35 } if field == "portal.f"),
        "expected a count mismatch on portal.f, got: {message}"
    );
    assert!(message.contains("portal.f"), "{message}");
    assert!(
        message.contains("36"),
        "must name the expected length: {message}"
    );
    assert!(
        message.contains("35"),
        "must name what was found: {message}"
    );
}

/// Swapping two words must fail at the first mismatching index, naming the
/// field (U/R/F) and the index.
#[test]
fn golden_gate_rejects_reordered_file() {
    let text = checked_in("frame_baseline.txt");

    // Pick a field and a pair of *different* adjacent words, so the swap is
    // observable even when a leading run of words is zero.
    let original = golden::GoldenFile::load("frame_baseline.txt").expect("baseline parses");
    let field = original.field("portal.u").expect("portal.u exists");
    let index = field
        .words
        .windows(2)
        .position(|pair| pair[0] != pair[1])
        .expect("portal.u has two different adjacent words");
    let (first, second) = (field.words[index], field.words[index + 1]);

    // Swap the corresponding two lines of the file on disk.
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let header = lines
        .iter()
        .position(|line| line == "@field portal.u 24 U")
        .expect("portal.u header");
    let a = header + 1 + index;
    let b = a + 1;
    assert_eq!(lines[a], format!("{first:016x}"));
    assert_eq!(lines[b], format!("{second:016x}"));
    lines.swap(a, b);

    let path = scratch("reordered").join("frame_baseline.txt");
    fs::write(&path, lines.join("\n") + "\n").expect("write reordered copy");
    let reordered = golden::GoldenFile::load_from(&path).expect("a reordered file still parses");

    let panic = panic::catch_unwind(AssertUnwindSafe(|| {
        reordered.assert_bits("portal.u", &field.words);
    }))
    .expect_err("the reordered field must fail");
    let message = panic_message(panic);

    assert!(
        message.contains("portal.u"),
        "must name the field: {message}"
    );
    assert!(
        message.contains("(U)"),
        "must name the field kind: {message}"
    );
    assert!(
        message.contains(&format!("word {index}")),
        "must name the mismatching index {index}: {message}"
    );
    assert!(
        message.contains(&format!("expected 0x{second:016x}")),
        "must print the expected word: {message}"
    );
    assert!(
        message.contains(&format!("got 0x{first:016x}")),
        "must print the actual word: {message}"
    );
}

/// A non-hex line is a clear error, not a panic and not a silently skipped
/// line.
#[test]
fn golden_loader_rejects_malformed_word() {
    let text = "# demo\n@field demo.u 2 U\n0000000000000000\nnot-a-word\n";
    let error = golden::GoldenFile::parse(text).expect_err("non-hex must be rejected");
    assert!(
        matches!(&error, golden::GoldenError::MalformedWord { line: 4, .. }),
        "expected a malformed-word error on line 4, got: {error}"
    );
    let message = error.to_string();
    assert!(message.contains("line 4"), "{message}");
    assert!(
        message.contains("not-a-word"),
        "must quote the offending text: {message}"
    );
}

/// The bless path is inert without the explicit environment variable.
#[test]
fn bless_requires_explicit_env() {
    // Only the exact string "1" opts in; "true", "yes", "0" and empty do not.
    assert!(!golden::bless_enabled_from(None));
    assert!(!golden::bless_enabled_from(Some("")));
    assert!(!golden::bless_enabled_from(Some("0")));
    assert!(!golden::bless_enabled_from(Some("true")));
    assert!(!golden::bless_enabled_from(Some("yes")));
    assert!(golden::bless_enabled_from(Some("1")));

    let dir = scratch("bless");
    let path = dir.join("baseline.txt");
    fs::write(&path, "sentinel\n").expect("write sentinel");

    // With the gate closed, the writer refuses *before* touching the file.
    let outcome =
        golden::bless_write_gated(&path, "rewritten\n", false).expect("refusal is not an error");
    assert_eq!(outcome, golden::BlessOutcome::Refused);
    assert_eq!(
        fs::read_to_string(&path).expect("read back"),
        "sentinel\n",
        "a refused bless must leave the file untouched"
    );

    // The environment-driven entry point agrees when nothing is set.
    if std::env::var_os(golden::BLESS_ENV).is_none() {
        let outcome = golden::bless_write(&path, "from-env\n").expect("refusal is not an error");
        assert_eq!(outcome, golden::BlessOutcome::Refused);
        assert_eq!(fs::read_to_string(&path).expect("read back"), "sentinel\n");
    }

    // With the gate open (and only then) it writes.
    let outcome = golden::bless_write_gated(&path, "rewritten\n", true).expect("write");
    assert_eq!(outcome, golden::BlessOutcome::Written);
    assert_eq!(fs::read_to_string(&path).expect("read back"), "rewritten\n");

    let _ = fs::remove_dir_all(dir);
}
