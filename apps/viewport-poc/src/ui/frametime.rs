//! UI frame-time probe (GUI optimisation round): with `SP_FRAMETIME=1` the
//! app logs, every ~2 s, how long `App::ui` took (CPU time of the UI thread
//! per frame) and the interval between frames.  Used to verify that long
//! analyses no longer block the UI thread.

use std::sync::Mutex;
use std::time::{Duration, Instant};

struct Stats {
    window_start: Instant,
    last_frame: Option<Instant>,
    frames: u32,
    ui_total: Duration,
    ui_max: Duration,
    gap_max: Duration,
    /// Named sub-timings (`record`), summed over the window.
    sections: Vec<(&'static str, Duration)>,
}

static STATS: Mutex<Option<Stats>> = Mutex::new(None);

/// Whether the `SP_FRAMETIME=1` probe is on (cached).
pub fn enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SP_FRAMETIME").as_deref() == Ok("1"))
}

/// Measures one `App::ui` call (drop = end of frame).
pub struct FrameTimer(Option<Instant>);

impl FrameTimer {
    pub fn start() -> Self {
        Self(enabled().then(Instant::now))
    }
}

impl Drop for FrameTimer {
    fn drop(&mut self) {
        let Some(t0) = self.0 else { return };
        let now = Instant::now();
        let ui = now - t0;
        let mut g = STATS.lock().unwrap_or_else(|e| e.into_inner());
        let s = g.get_or_insert_with(|| Stats {
            window_start: now,
            last_frame: None,
            frames: 0,
            ui_total: Duration::ZERO,
            ui_max: Duration::ZERO,
            gap_max: Duration::ZERO,
            sections: Vec::new(),
        });
        if let Some(prev) = s.last_frame {
            s.gap_max = s.gap_max.max(t0 - prev);
        }
        s.last_frame = Some(now);
        s.frames += 1;
        s.ui_total += ui;
        s.ui_max = s.ui_max.max(ui);
        if now - s.window_start >= Duration::from_secs(2) {
            eprintln!(
                "[frametime] {} frames / {:.1} s: ui avg {:.2} ms, ui max {:.2} ms, max gap between frames {:.1} ms",
                s.frames,
                (now - s.window_start).as_secs_f64(),
                s.ui_total.as_secs_f64() * 1e3 / s.frames as f64,
                s.ui_max.as_secs_f64() * 1e3,
                s.gap_max.as_secs_f64() * 1e3,
            );
            if !s.sections.is_empty() {
                let parts: Vec<String> = s
                    .sections
                    .iter()
                    .map(|(n, d)| {
                        format!(
                            "{n} {:.2} ms",
                            d.as_secs_f64() * 1e3 / s.frames.max(1) as f64
                        )
                    })
                    .collect();
                eprintln!("[frametime]   per frame: {}", parts.join(", "));
            }
            *s = Stats {
                window_start: now,
                last_frame: Some(now),
                frames: 0,
                ui_total: Duration::ZERO,
                ui_max: Duration::ZERO,
                gap_max: Duration::ZERO,
                sections: Vec::new(),
            };
        }
    }
}

/// Add a named sub-timing to the current window (no-op unless
/// `SP_FRAMETIME=1`).  Printed as a per-frame average next to the UI time.
pub fn record(name: &'static str, d: Duration) {
    if !enabled() {
        return;
    }
    let mut g = STATS.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(s) = g.as_mut() {
        match s.sections.iter_mut().find(|(n, _)| *n == name) {
            Some((_, t)) => *t += d,
            None => s.sections.push((name, d)),
        }
    }
}

/// Time a closure into [`record`] (zero overhead when the probe is off).
pub fn timed<T>(name: &'static str, f: impl FnOnce() -> T) -> T {
    if !enabled() {
        return f();
    }
    let t0 = Instant::now();
    let r = f();
    record(name, t0.elapsed());
    r
}

/// `SP_CONTINUOUS=1`: repaint every frame (frame-time benchmarks).
pub fn continuous() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SP_CONTINUOUS").as_deref() == Ok("1"))
}

/// `SP_SPIN=1` (with `SP_CONTINUOUS=1`): orbit the camera every frame.
pub fn spin() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SP_SPIN").as_deref() == Ok("1"))
}
