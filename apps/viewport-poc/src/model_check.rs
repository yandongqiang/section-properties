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
    pub fn fail_count(&self) -> usize {
        self.results
            .iter()
            .filter(|r| r.status == CheckStatus::Fail)
            .count()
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
}
