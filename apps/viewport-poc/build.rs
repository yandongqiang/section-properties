//! Build script.
//!
//! * Give the GUI executable an 8 MiB main-thread stack on Windows.
//!   Linux/macOS main threads already get 8 MiB, but the Windows default
//!   is 1 MiB, and egui frames with large dialogs (especially in debug
//!   builds) can come close to that.  Tests are unaffected: they run on
//!   spawned threads sized by `RUST_MIN_STACK`.
//! * Embed the 雨燕 Apus icon + version info into `apus.exe` on
//!   Windows (release D1 round): the multi-size `.ico` is generated
//!   here from `src/app_icon.rs` (the same drawing the window icon
//!   uses) and handed to `winresource`.  Host-gated to Windows —
//!   the CI Windows job is host == target; a Linux cross-build
//!   simply skips the resource step.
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

/// The procedural icon drawing, shared with the window icon.
#[cfg(windows)]
#[path = "src/app_icon.rs"]
mod app_icon;

/// Pack the icon into a multi-size `.ico` (uncompressed BGRA DIB
/// entries; sizes 16–256) under `OUT_DIR` and return its path.
#[cfg(windows)]
fn write_ico() -> std::path::PathBuf {
    let sizes: [u32; 7] = [16, 24, 32, 48, 64, 128, 256];
    let mut images: Vec<Vec<u8>> = Vec::new();
    for &size in &sizes {
        let rgba = app_icon::render_rgba(size);
        let mut dib = Vec::new();
        // BITMAPINFOHEADER: height counts XOR + AND masks.
        dib.extend_from_slice(&40u32.to_le_bytes());
        dib.extend_from_slice(&(size as i32).to_le_bytes());
        dib.extend_from_slice(&((size * 2) as i32).to_le_bytes());
        dib.extend_from_slice(&1u16.to_le_bytes()); // planes
        dib.extend_from_slice(&32u16.to_le_bytes()); // bpp
        dib.extend_from_slice(&[0u8; 24]); // compression..colours
        // XOR mask: BGRA, bottom row first.
        for row in (0..size).rev() {
            for col in 0..size {
                let i = ((row * size + col) * 4) as usize;
                dib.extend_from_slice(&[rgba[i + 2], rgba[i + 1], rgba[i], rgba[i + 3]]);
            }
        }
        // AND mask: all zero (alpha channel carries transparency),
        // rows padded to 32 bits.
        let mask_row = ((size + 31) / 32) * 4;
        dib.resize(dib.len() + (mask_row * size) as usize, 0);
        images.push(dib);
    }
    let mut ico = Vec::new();
    ico.extend_from_slice(&0u16.to_le_bytes()); // reserved
    ico.extend_from_slice(&1u16.to_le_bytes()); // type: icon
    ico.extend_from_slice(&(sizes.len() as u16).to_le_bytes());
    let mut offset = 6 + 16 * sizes.len() as u32;
    for (i, &size) in sizes.iter().enumerate() {
        let dim = if size >= 256 { 0u8 } else { size as u8 };
        ico.push(dim);
        ico.push(dim);
        ico.push(0); // palette colours
        ico.push(0); // reserved
        ico.extend_from_slice(&1u16.to_le_bytes()); // planes
        ico.extend_from_slice(&32u16.to_le_bytes()); // bpp
        ico.extend_from_slice(&(images[i].len() as u32).to_le_bytes());
        ico.extend_from_slice(&offset.to_le_bytes());
        offset += images[i].len() as u32;
    }
    for img in &images {
        ico.extend_from_slice(img);
    }
    let out = std::path::PathBuf::from(std::env::var("OUT_DIR").expect("OUT_DIR")).join("apus.ico");
    std::fs::write(&out, ico).expect("write apus.ico");
    out
}

/// Windows resource: icon + version strings for `apus.exe`.
#[cfg(windows)]
fn embed_windows_resource() {
    println!("cargo:rerun-if-changed=src/app_icon.rs");
    let ico = write_ico();
    let mut res = winresource::WindowsResource::new();
    res.set_icon(ico.to_str().expect("ico path utf8"));
    res.set("ProductName", "雨燕 Apus");
    res.set(
        "FileDescription",
        "雨燕 Apus — structural analysis and design",
    );
    res.set("CompanyName", "yandongqiang");
    res.set("LegalCopyright", "Copyright (c) 2026 yandongqiang (MIT)");
    res.set("OriginalFilename", "apus.exe");
    if let Err(e) = res.compile() {
        // A missing resource compiler must not break the build; the
        // exe simply ships without an embedded icon.
        println!("cargo:warning=winresource failed ({e}); apus.exe will have no icon");
    }
}

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    #[cfg(windows)]
    embed_windows_resource();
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
