//! Cancel-latency measurement for the backward CS job (polish round,
//! 2026-12-11).  `#[ignore]`d: run explicitly in release, e.g.
//! `cargo test -p viewport-poc --release backward::cancel_latency -- --ignored --nocapture`.
//!
//! Runs the same work as the GUI's background *Backward* job (analysis +
//! `run_backward`) under `progress::run_job`, cancels after a series of
//! delays and reports how long the worker takes to return after the flag
//! is set.

use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::app_state::{SolverBackend, compute_analysis};
use crate::cable::{CableStayedInput, cable_stayed_wizard};
use crate::progress::{self, JobShared};

fn run_once(cancel_after: Option<Duration>) -> (Duration, Option<Duration>, bool) {
    let input = CableStayedInput {
        stages: true,
        deck_pylon_fixed: true,
        ..Default::default()
    };
    let model = Arc::new(cable_stayed_wizard(&input).unwrap());
    let shared = Arc::new(JobShared::default());
    let worker = shared.clone();
    let m = model.clone();
    let (tx, rx) = std::sync::mpsc::channel();
    let t0 = Instant::now();
    std::thread::spawn(move || {
        let r: Result<(), String> = progress::run_job(worker, || {
            let an = compute_analysis(&m, SolverBackend::default())?;
            progress::phase(0.0, 1.0, "Backward CS analysis")?;
            m.run_backward(&an.cases)?;
            Ok(())
        });
        let _ = tx.send((r.is_err(), Instant::now()));
    });
    let mut cancelled_at = None;
    let (err, end) = match cancel_after {
        Some(d) => match rx.recv_timeout(d) {
            Ok(v) => v,
            Err(_) => {
                cancelled_at = Some(Instant::now());
                shared.cancel();
                rx.recv().unwrap()
            }
        },
        None => rx.recv().unwrap(),
    };
    (
        end - t0,
        cancelled_at.map(|c| end.saturating_duration_since(c)),
        err,
    )
}

#[test]
#[ignore]
fn cancel_latency() {
    let (full, _, err) = run_once(None);
    assert!(!err, "uncancelled run must succeed");
    eprintln!("[cancel_latency] full run {:.2} s", full.as_secs_f64());
    let total = full.as_secs_f64();
    let n = 12;
    let mut lat = Vec::new();
    for k in 0..n {
        // Spread the cancel points over the run (avoid the very end).
        let at = total * (0.03 + 0.92 * k as f64 / (n - 1) as f64);
        let (_, l, err) = run_once(Some(Duration::from_secs_f64(at)));
        if let Some(l) = l {
            assert!(err, "cancelled run must return the cancel error");
            eprintln!(
                "[cancel_latency] cancel at {at:7.2} s -> stopped after {:7.1} ms",
                l.as_secs_f64() * 1e3
            );
            lat.push(l.as_secs_f64() * 1e3);
        }
    }
    lat.sort_by(f64::total_cmp);
    let mean = lat.iter().sum::<f64>() / lat.len().max(1) as f64;
    eprintln!(
        "[cancel_latency] samples {} mean {:.1} ms median {:.1} ms max {:.1} ms",
        lat.len(),
        mean,
        lat.get(lat.len() / 2).copied().unwrap_or(0.0),
        lat.last().copied().unwrap_or(0.0)
    );
}
