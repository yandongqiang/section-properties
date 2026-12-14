//! Build script.
//!
//! * Give the GUI executable an 8 MiB main-thread stack on Windows.
//!   Linux/macOS main threads already get 8 MiB, but the Windows default
//!   is 1 MiB, and egui frames with large dialogs (especially in debug
//!   builds) can come close to that.  Tests are unaffected: they run on
//!   spawned threads sized by `RUST_MIN_STACK`.
//! * Embed build provenance for the About dialog (quick-wins round):
//!   `NX_GIT_HASH` (short HEAD hash, `-dirty` suffix when the working
//!   tree has uncommitted changes, `"unknown"` when git / `.git` is
//!   unavailable — source tarball, shallow CI checkout without git) and
//!   `NX_BUILD_DATE` (UTC `YYYY-MM-DD`; `SOURCE_DATE_EPOCH` is honoured
//!   for reproducible builds).

use std::process::Command;

fn git(args: &[&str]) -> Option<String> {
    let dir = std::env::var("CARGO_MANIFEST_DIR").ok()?;
    let out = Command::new("git")
        .arg("-C")
        .arg(dir)
        .args(args)
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let s = String::from_utf8(out.stdout).ok()?;
    let s = s.trim().to_string();
    (!s.is_empty()).then_some(s)
}

fn git_hash() -> String {
    let Some(hash) = git(&["rev-parse", "--short=12", "HEAD"]) else {
        return "unknown".to_string();
    };
    // Re-run when HEAD moves or the index changes (dirty marker), so the
    // embedded hash does not go stale after a commit that touches no
    // file of this package.  `--git-path` resolves worktrees correctly.
    for what in ["HEAD", "index"] {
        if let Some(p) = git(&["rev-parse", "--git-path", what]) {
            println!("cargo:rerun-if-changed={p}");
        }
    }
    let dirty = git(&["status", "--porcelain"])
        .map(|s| !s.is_empty())
        .unwrap_or(false);
    if dirty { format!("{hash}-dirty") } else { hash }
}

/// UTC calendar date of a Unix timestamp (civil-from-days, same
/// conversion as `structural_model::capture::date_string_from_unix`;
/// duplicated because build scripts cannot depend on workspace crates
/// without a build-dependency cycle risk).
fn date_string(secs: i64) -> String {
    let days = secs.div_euclid(86_400);
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!("{y:04}-{m:02}-{d:02}")
}

fn build_date() -> String {
    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
    let secs = std::env::var("SOURCE_DATE_EPOCH")
        .ok()
        .and_then(|v| v.trim().parse::<i64>().ok())
        .unwrap_or_else(|| {
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs() as i64)
                .unwrap_or(0)
        });
    date_string(secs)
}

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rustc-env=NX_GIT_HASH={}", git_hash());
    println!("cargo:rustc-env=NX_BUILD_DATE={}", build_date());
    let target = std::env::var("TARGET").unwrap_or_default();
    if target.contains("windows") {
        if target.contains("msvc") {
            println!("cargo:rustc-link-arg-bins=/STACK:8388608");
        } else if target.contains("gnu") {
            println!("cargo:rustc-link-arg-bins=-Wl,--stack,8388608");
        }
    }
}
