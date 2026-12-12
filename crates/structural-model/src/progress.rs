//! Progress / cancellation for background jobs (GUI optimisation round,
//! item 4).
//!
//! Long computations (analysis incl. construction stages / eigen / moving
//! load / cable, backward CS, PSC design, ULF) call [`step`] at their phase
//! boundaries and inner loops.  On the UI thread — synchronous calls, tests,
//! demos — no job is installed and `step` is a no-op that never fails.  In a
//! worker thread started under [`run_job`] it publishes the fraction / label
//! for the progress bar and returns `Err` once the user pressed *Cancel*, so
//! the computation unwinds through its normal `?` error path without
//! touching any shared state (the model is never mutated by a worker).

use std::cell::RefCell;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// Text of the error a cancelled computation returns.
pub const CANCELLED: &str = "cancelled";

/// Published progress: overall fraction, phase label (English source,
/// translated at display time) and the optional inner solver loop
/// `(label, percent)`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Progress {
    pub fraction: f32,
    pub phase: String,
    pub inner: Option<(String, u32)>,
}

/// State shared between a worker thread and the UI.
#[derive(Default)]
pub struct JobShared {
    cancel: AtomicBool,
    state: Mutex<Progress>,
    /// Window `[lo, hi]` that inner solver loops (reported through
    /// `structural_analysis::progress`) are mapped into.
    window: Mutex<(f32, f32, String)>,
}

impl JobShared {
    /// Ask the worker to stop at its next checkpoint.
    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    pub fn is_cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }

    /// Last published progress.
    pub fn progress(&self) -> Progress {
        self.state.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

thread_local! {
    static CURRENT: RefCell<Option<Arc<JobShared>>> = const { RefCell::new(None) };
}

/// Run `f` with `shared` installed as this thread's job context.  Inner
/// solver loops (`structural_analysis::progress::report`) are forwarded
/// into the current [`phase`] window and honour cancellation as well.
pub fn run_job<R>(shared: Arc<JobShared>, f: impl FnOnce() -> R) -> R {
    CURRENT.with(|c| *c.borrow_mut() = Some(shared.clone()));
    let hook_job = shared;
    let r = structural_analysis::progress::with_hook(
        move |frac, inner| {
            let (lo, hi, label) = hook_job
                .window
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .clone();
            *hook_job.state.lock().unwrap_or_else(|e| e.into_inner()) = Progress {
                fraction: sub(lo, hi, frac),
                phase: label,
                inner: Some((inner.to_string(), (frac * 100.0).round() as u32)),
            };
            !hook_job.is_cancelled()
        },
        f,
    );
    CURRENT.with(|c| *c.borrow_mut() = None);
    r
}

/// Start a phase spanning `[lo, hi]` of the job (inner solver loops are
/// mapped into it).  Honours cancellation like [`step`].
pub fn phase(lo: f32, hi: f32, label: &str) -> Result<(), String> {
    CURRENT.with(|c| {
        if let Some(job) = c.borrow().as_ref() {
            *job.window.lock().unwrap_or_else(|e| e.into_inner()) = (lo, hi, label.to_string());
        }
    });
    step(lo, label)
}

/// Publish progress and honour cancellation (no-op outside a job).
pub fn step(fraction: f32, label: &str) -> Result<(), String> {
    CURRENT.with(|c| {
        let Some(job) = c.borrow().as_ref().cloned() else {
            return Ok(());
        };
        *job.state.lock().unwrap_or_else(|e| e.into_inner()) = Progress {
            fraction: fraction.clamp(0.0, 1.0),
            phase: label.to_string(),
            inner: None,
        };
        if job.is_cancelled() {
            Err(CANCELLED.to_string())
        } else {
            Ok(())
        }
    })
}

/// Map an inner phase's local fraction into `[lo, hi]` of the whole job.
pub fn sub(lo: f32, hi: f32, local: f32) -> f32 {
    lo + (hi - lo) * local.clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn step_is_a_noop_outside_a_job() {
        assert!(step(0.5, "x").is_ok());
    }

    #[test]
    fn step_publishes_and_cancels_inside_a_job() {
        let shared = Arc::new(JobShared::default());
        let s2 = shared.clone();
        let r = std::thread::spawn(move || {
            run_job(s2.clone(), || {
                step(0.25, "phase a")?;
                s2.cancel();
                step(0.5, "phase b")?;
                Ok::<(), String>(())
            })
        })
        .join()
        .unwrap();
        assert_eq!(r, Err(CANCELLED.to_string()));
        let p = shared.progress();
        assert_eq!(
            (p.fraction, p.phase.as_str(), p.inner),
            (0.5, "phase b", None)
        );
        // The context does not leak to the next use of the thread-local.
        assert!(step(0.9, "after").is_ok());
    }
}
