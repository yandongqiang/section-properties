//! Optional progress / cancellation hook for long analyses.
//!
//! A caller running an analysis on a worker thread may install a
//! thread-local hook with [`with_hook`]; long loops (construction stages,
//! backward stages) call [`report`], which forwards `(fraction, label)` and
//! aborts with [`FemError::InvalidInput`]`("cancelled")` when the hook
//! returns `false`.  Without a hook (the default, and every existing caller)
//! `report` is a no-op.

use std::cell::RefCell;

use crate::beam_fem::FemError;

type Hook = Box<dyn Fn(f32, &str) -> bool>;

thread_local! {
    static HOOK: RefCell<Option<Hook>> = const { RefCell::new(None) };
    /// Last reported `(fraction, label)` — re-sent by [`check`].
    static LAST: RefCell<(f32, &'static str)> = const { RefCell::new((0.0, "")) };
}

/// Message carried by the cancellation error.
pub const CANCELLED: &str = "cancelled";

/// Run `f` with `hook` installed on this thread.
pub fn with_hook<R>(hook: impl Fn(f32, &str) -> bool + 'static, f: impl FnOnce() -> R) -> R {
    HOOK.with(|h| *h.borrow_mut() = Some(Box::new(hook)));
    LAST.with(|l| *l.borrow_mut() = (0.0, ""));
    let r = f();
    HOOK.with(|h| *h.borrow_mut() = None);
    r
}

/// Report progress of the current loop (`fraction` in 0..=1).
pub fn report(fraction: f32, label: &'static str) -> Result<(), FemError> {
    LAST.with(|l| *l.borrow_mut() = (fraction, label));
    HOOK.with(|h| match h.borrow().as_ref() {
        Some(hook) if !hook(fraction.clamp(0.0, 1.0), label) => {
            Err(FemError::InvalidInput(CANCELLED.to_string()))
        }
        _ => Ok(()),
    })
}

/// Cancellation checkpoint for inner loops that have no meaningful
/// fraction of their own (polish round, item 7): re-sends the last
/// [`report`]ed progress and fails with the cancel error when the hook asks
/// to stop.  A no-op without a hook.
pub fn check() -> Result<(), FemError> {
    let has = HOOK.with(|h| h.borrow().is_some());
    if !has {
        return Ok(());
    }
    let (f, l) = LAST.with(|l| *l.borrow());
    report(f, l)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_hook_is_a_noop_and_hook_can_cancel() {
        assert!(report(0.5, "x").is_ok());
        let r = with_hook(|f, _| f < 0.5, || (report(0.2, "a"), report(0.7, "b")));
        assert!(r.0.is_ok());
        assert!(matches!(r.1, Err(FemError::InvalidInput(ref m)) if m == CANCELLED));
        assert!(report(0.9, "after").is_ok());
    }
}
