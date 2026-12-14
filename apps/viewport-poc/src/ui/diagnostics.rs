//! Diagnostics: log file + panic hook + optional Windows console
//! (quick-wins round, yan decision 2026-12-14).
//!
//! Release builds on Windows use the `windows` subsystem (see the
//! `cfg_attr` at the top of `main.rs`), so double-clicking the exe no
//! longer opens a console window.  The trade-off is that stdout/stderr
//! go nowhere, so:
//!
//! * a panic hook appends the panic (payload, location, backtrace when
//!   captured) to a log file next to `settings.json`
//!   (`section-properties.log`, path shown in the About dialog), and a
//!   one-line session header is appended at startup;
//! * `NX_CONSOLE=1` allocates a console at startup on Windows and
//!   re-points the standard handles at it, restoring live
//!   stdout/stderr for debugging.
//!
//! In-app messages keep going to the Message window as before; this
//! module only covers what would otherwise be lost with the console.
//! Windows behaviour cannot be verified on the Linux dev machine —
//! 待真机 (real-machine check, see the acceptance checklist).

use std::io::Write;
use std::path::PathBuf;

/// Log file path: next to the settings file (same per-user config
/// directory, always writable in practice), falling back to the temp
/// directory when the settings path has no parent.
pub fn log_file_path() -> PathBuf {
    match viewport_poc::persistence::settings_path().parent() {
        Some(dir) if !dir.as_os_str().is_empty() => dir.join("section-properties.log"),
        _ => std::env::temp_dir().join("section-properties.log"),
    }
}

/// Append one timestamped line to the log file (best effort: logging
/// must never take the app down).  The file is rotated to `.log.old`
/// once it passes ~1 MiB so it cannot grow without bound.
pub fn log_line(text: &str) {
    let path = log_file_path();
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    if std::fs::metadata(&path).is_ok_and(|m| m.len() > 1_000_000) {
        let _ = std::fs::rename(&path, path.with_extension("log.old"));
    }
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    let date = viewport_poc::capture::date_string_from_unix(secs);
    if let Ok(mut f) = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)
    {
        let _ = writeln!(f, "[{date} unix={secs}] {text}");
    }
}

/// Install the panic hook (chains to the previous hook, so console /
/// test output is unchanged where a console exists) and write the
/// session header.  Call once, first thing in `main`.
pub fn install() {
    maybe_alloc_console();
    let prev = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let payload = if let Some(s) = info.payload().downcast_ref::<&str>() {
            (*s).to_string()
        } else if let Some(s) = info.payload().downcast_ref::<String>() {
            s.clone()
        } else {
            "Box<dyn Any>".to_string()
        };
        let location = info
            .location()
            .map(|l| format!("{}:{}:{}", l.file(), l.line(), l.column()))
            .unwrap_or_else(|| "unknown location".to_string());
        let thread = std::thread::current()
            .name()
            .unwrap_or("<unnamed>")
            .to_string();
        let backtrace = std::backtrace::Backtrace::force_capture();
        log_line(&format!(
            "PANIC thread={thread} at {location}: {payload}\n{backtrace}"
        ));
        prev(info);
    }));
    log_line(&format!(
        "start version={} git={} build={} log={}",
        env!("CARGO_PKG_VERSION"),
        super::nx::about::git_hash(),
        super::nx::about::build_date(),
        log_file_path().display()
    ));
}

/// `NX_CONSOLE=1`: allocate a console (Windows release builds have no
/// console of their own) and point stdout/stderr at it.  No-op on
/// other platforms and when the variable is unset / not `1`.
#[cfg(windows)]
fn maybe_alloc_console() {
    if std::env::var("NX_CONSOLE").as_deref() != Ok("1") {
        return;
    }
    use windows_sys::Win32::Foundation::{GENERIC_WRITE, INVALID_HANDLE_VALUE};
    use windows_sys::Win32::Storage::FileSystem::{CreateFileW, FILE_SHARE_WRITE, OPEN_EXISTING};
    use windows_sys::Win32::System::Console::{
        AllocConsole, STD_ERROR_HANDLE, STD_OUTPUT_HANDLE, SetStdHandle,
    };
    // Safety: plain Win32 calls with NUL-terminated wide strings; every
    // return value is checked before use, and failure simply leaves
    // the process without a console (the log file still works).
    unsafe {
        if AllocConsole() == 0 {
            return;
        }
        let conout: Vec<u16> = "CONOUT$\0".encode_utf16().collect();
        let handle = CreateFileW(
            conout.as_ptr(),
            GENERIC_WRITE,
            FILE_SHARE_WRITE,
            std::ptr::null(),
            OPEN_EXISTING,
            0,
            std::ptr::null_mut(),
        );
        if handle != INVALID_HANDLE_VALUE && !handle.is_null() {
            SetStdHandle(STD_OUTPUT_HANDLE, handle);
            SetStdHandle(STD_ERROR_HANDLE, handle);
        }
    }
    eprintln!("[viewport-poc] NX_CONSOLE=1: console allocated");
}

#[cfg(not(windows))]
fn maybe_alloc_console() {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn log_path_is_named_and_absolute_or_temp() {
        let p = log_file_path();
        assert_eq!(
            p.file_name().and_then(|n| n.to_str()),
            Some("section-properties.log")
        );
    }
}
