//! Model check report: pre-analysis validation diagnostics gathered into a
//! single checklist (P25b).

/// Severity of a single check result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckStatus {
    /// The check passed — no issues found.
    Pass,
    /// A potential issue that does not prevent analysis but may indicate a
    /// modelling mistake.
    Warning,
    /// A definite issue that should be fixed before running analysis.
    Fail,
}

/// One row in the model-check report.
#[derive(Debug, Clone)]
pub struct CheckResult {
    /// Human-readable check name (e.g. "Duplicate nodes").
    pub name: String,
    /// Outcome of the check.
    pub status: CheckStatus,
    /// Detail message (empty when the check passes cleanly).
    pub detail: String,
}

impl CheckResult {
    pub fn pass(name: &str) -> Self {
        Self {
            name: name.to_string(),
            status: CheckStatus::Pass,
            detail: String::new(),
        }
    }

    pub fn warning(name: &str, detail: impl Into<String>) -> Self {
        Self {
            name: name.to_string(),
            status: CheckStatus::Warning,
            detail: detail.into(),
        }
    }

    pub fn fail(name: &str, detail: impl Into<String>) -> Self {
        Self {
            name: name.to_string(),
            status: CheckStatus::Fail,
            detail: detail.into(),
        }
    }
}

/// A complete model-check report.
#[derive(Debug, Clone, Default)]
pub struct ModelCheckReport {
    /// One entry per check, in execution order.
    pub results: Vec<CheckResult>,
}

impl ModelCheckReport {
    /// `true` when every check passed.
    pub fn all_pass(&self) -> bool {
        self.results.iter().all(|r| r.status == CheckStatus::Pass)
    }

    /// Number of warnings (excluding failures).
    pub fn warning_count(&self) -> usize {
        self.results
            .iter()
            .filter(|r| r.status == CheckStatus::Warning)
            .count()
    }

    /// Number of failures.
    pub fn fail_count(&self   ) -> usize {
        self.results
            .iter()
            .filter(|r| r.status == CheckStatus::Fail)
            .count()
    }
}

// ── Stability report ────────────────────────────────────────────────

/// Outcome of a dry-run stability check (P12).
///
/// Produced by [`ViewportApp::check_stability`] without storing analysis
/// results.  The classification lets the UI use colour coding and distinct
/// icons instead of parsing a free-form string.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StabilityStatus {
    /// The stiffness matrix has full rank — the structure is stable.
    Stable,
    /// The stiffness matrix is singular: the structure has a mechanism
    /// (insufficient constraints or an internal hinge chain).
    Mechanism,
    /// The matrix is near-singular: not a mechanism, but ill-conditioned
    /// enough that results may be unreliable.
    IllConditioned,
    /// Solver setup failed before factorisation (e.g. unsupported element,
    /// mismatched DOF).
    SetupFailed,
    /// No model loaded.
    NoModel,
}

/// A structured stability-check report.
#[derive(Debug, Clone)]
pub struct StabilityReport {
    /// Classified outcome.
    pub status: StabilityStatus,
    /// Node count at check time.
    pub n_nodes: usize,
    /// Member count at check time.
    pub n_members: usize,
    /// Human-readable detail (error message from the solver, or empty when
    /// stable).
    pub detail: String,
}

impl StabilityReport {
    pub fn stable(n_nodes: usize, n_members: usize) -> Self {
        Self {
            status: StabilityStatus::Stable,
            n_nodes,
            n_members,
            detail: String::new(),
        }
    }

    pub fn failed(
        status: StabilityStatus,
        n_nodes: usize,
        n_members: usize,
        detail: impl Into<String>,
    ) -> Self {
        Self {
            status,
            n_nodes,
            n_members,
            detail: detail.into(),
        }
    }

    /// One-line summary suitable for a status label.
    pub fn summary(&self) -> String {
        let kind = match self.status {
            StabilityStatus::Stable => "Stable",
            StabilityStatus::Mechanism => "Mechanism (unstable)",
            StabilityStatus::IllConditioned => "Ill-conditioned",
            StabilityStatus::SetupFailed => "Setup failed",
            StabilityStatus::NoModel => "No model",
        };
        if self.n_nodes == 0 {
            kind.to_string()
        } else {
            format!(
                "{kind} \u{2014} {} nodes, {} members",
                self.n_nodes, self.n_members
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_report_all_pass() {
        let r = ModelCheckReport::default();
        assert!(r.all_pass());
        assert_eq!(r.warning_count(), 0);
        assert_eq!(r.fail_count(), 0);
    }

    #[test]
    fn counts_are_correct() {
        let r = ModelCheckReport {
            results: vec![
                CheckResult::pass("a"),
                CheckResult::warning("b", "w"),
                CheckResult::fail("c", "f"),
                CheckResult::warning("d", "w2"),
            ],
        };
        assert!(!r.all_pass());
        assert_eq!(r.warning_count(), 2);
        assert_eq!(r.fail_count(), 1);
    }

    #[test]
    fn check_result_constructors() {
        let p = CheckResult::pass("test");
        assert_eq!(p.status, CheckStatus::Pass);
        assert!(p.detail.is_empty());

        let w = CheckResult::warning("test", "detail");
        assert_eq!(w.status, CheckStatus::Warning);
        assert_eq!(w.detail, "detail");

        let f = CheckResult::fail("test", "err");
        assert_eq!(f.status, CheckStatus::Fail);
        assert_eq!(f.detail, "err");
    }

    #[test]
    fn stability_report_stable_summary() {
        let r = StabilityReport::stable(10, 15);
        assert_eq!(r.status, StabilityStatus::Stable);
        assert!(r.detail.is_empty());
        assert_eq!(r.summary(), "Stable \u{2014} 10 nodes, 15 members");
    }

    #[test]
    fn stability_report_mechanism_summary() {
        let r = StabilityReport::failed(
            StabilityStatus::Mechanism,
            5,
            4,
            "Singular matrix: DOF 3 (rotation about Z) at node 2",
        );
        assert_eq!(r.status, StabilityStatus::Mechanism);
        assert!(r.summary().starts_with("Mechanism (unstable)"));
    }

    #[test]
    fn stability_report_no_model_summary() {
        let r = StabilityReport::failed(StabilityStatus::NoModel, 0, 0, "");
        assert_eq!(r.summary(), "No model");
    }

    #[test]
    fn stability_status_distinct() {
        assert_ne!(StabilityStatus::Stable, StabilityStatus::Mechanism);
        assert_ne!(StabilityStatus::IllConditioned, StabilityStatus::SetupFailed);
        assert_ne!(StabilityStatus::NoModel, StabilityStatus::Stable);
    }
}
