//! Plain-text result and design reports.
//!
//! [`Report`] is a small line-oriented text builder.  Convenience functions
//! summarise a solved 3-D frame, a steel or RC design report, and a
//! [`ContourField`].  The output is deterministic ASCII (no colour), suitable
//! for saving to a file or displaying in a text pane.
//!
//! # Example
//!
//! ```
//! # use structural_analysis::{Report};
//! let mut r = Report::new();
//! r.title("Example");
//! r.key_value("Nodes", 4);
//! assert!(r.render().contains("Nodes"));
//! ```

use std::fmt::Write as _;

use crate::beam_fem::FemError;
use crate::contour::ContourField;
use crate::frame3d::{Dof3D, FrameAnalysisResult3D, FrameModel3D};
use crate::load::LoadSource;
use crate::rc_design::RcDesignReport;
use crate::steel_design::SteelDesignReport;

// ---------------------------------------------------------------------------
// Report builder
// ---------------------------------------------------------------------------

/// A line-oriented plain-text report builder.
#[derive(Debug, Default, Clone)]
pub struct Report {
    text: String,
}

impl Report {
    /// Create an empty report.
    pub fn new() -> Self {
        Self {
            text: String::new(),
        }
    }

    /// Append a title line, underlined with `=`.
    pub fn title(&mut self, title: &str) -> &mut Self {
        let _ = writeln!(self.text, "{title}");
        let _ = writeln!(self.text, "{}", "=".repeat(title.len()));
        self
    }

    /// Append a section heading, underlined with `-`.
    pub fn heading(&mut self, heading: &str) -> &mut Self {
        let _ = writeln!(self.text, "{heading}");
        let _ = writeln!(self.text, "{}", "-".repeat(heading.len()));
        self
    }

    /// Append a raw line.
    pub fn line(&mut self, text: &str) -> &mut Self {
        let _ = writeln!(self.text, "{text}");
        self
    }

    /// Append an indented `key: value` line.
    pub fn key_value(&mut self, key: &str, value: impl std::fmt::Display) -> &mut Self {
        let _ = writeln!(self.text, "  {key}: {value}");
        self
    }

    /// Append a blank line.
    pub fn blank(&mut self) -> &mut Self {
        self.text.push('\n');
        self
    }

    /// The accumulated text.
    pub fn render(&self) -> &str {
        &self.text
    }

    /// Consume the report and return the text.
    pub fn into_string(self) -> String {
        self.text
    }

    /// Write the report to `path` (creating or truncating it).
    ///
    /// # Errors
    ///
    /// Propagates any [`std::io::Error`] from opening or writing the file.
    pub fn write_to(&self, path: impl AsRef<std::path::Path>) -> std::io::Result<()> {
        std::fs::write(path, &self.text)
    }
}

// ---------------------------------------------------------------------------
// Frame summary
// ---------------------------------------------------------------------------

/// Summarise a solved 3-D frame: size, displacement/reaction extrema.
///
/// # Errors
///
/// [`FemError`] if a node lookup fails while scanning results.
pub fn frame3d_summary_report(
    model: &FrameModel3D,
    result: &FrameAnalysisResult3D,
    source: &LoadSource,
) -> Result<String, FemError> {
    let mut r = Report::new();
    r.title("Structural Analysis Report");
    r.key_value("Load source", source);
    r.key_value("Nodes", model.n_nodes());
    r.key_value("Members", model.n_members());
    r.blank();

    r.heading("Displacements");
    let mut max_u = [0.0_f64; 3];
    let mut max_translation = 0.0_f64;
    for node in 0..model.n_nodes() {
        let mut u = [0.0; 3];
        for (k, dof) in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz].into_iter().enumerate() {
            let v = result.displacement(node, dof)?;
            u[k] = v;
            if v.abs() > max_u[k].abs() {
                max_u[k] = v;
            }
        }
        let t = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
        if t > max_translation {
            max_translation = t;
        }
    }
    r.key_value("Max |Ux|", fmt(max_u[0].abs()));
    r.key_value("Max |Uy|", fmt(max_u[1].abs()));
    r.key_value("Max |Uz|", fmt(max_u[2].abs()));
    r.key_value("Max translation", fmt(max_translation));
    r.blank();

    r.heading("Reactions");
    let mut total = [0.0_f64; 3];
    let mut max_r = [0.0_f64; 3];
    for node in 0..model.n_nodes() {
        for (k, dof) in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz].into_iter().enumerate() {
            let v = result.reaction(node, dof)?;
            total[k] += v;
            if v.abs() > max_r[k].abs() {
                max_r[k] = v;
            }
        }
    }
    r.key_value("Max |Rx|", fmt(max_r[0].abs()));
    r.key_value("Max |Ry|", fmt(max_r[1].abs()));
    r.key_value("Max |Rz|", fmt(max_r[2].abs()));
    r.key_value(
        "Total reaction",
        format!("({}, {}, {})", fmt(total[0]), fmt(total[1]), fmt(total[2])),
    );
    Ok(r.into_string())
}

// ---------------------------------------------------------------------------
// Design reports
// ---------------------------------------------------------------------------

/// Render a steel design report.
pub fn steel_design_report_text(report: &SteelDesignReport) -> String {
    let mut r = Report::new();
    r.title("Steel Member Design Report");
    r.key_value("Members checked", report.checks.len());
    r.key_value("Max ratio", fmt(report.max_ratio()));
    r.key_value("Overall", if report.passed() { "PASS" } else { "FAIL" });
    r.blank();
    for c in &report.checks {
        let _ = writeln!(
            r.text,
            "  Member {:>3}  {:?}  ratio {:.3}  {}",
            c.member_idx,
            c.code,
            c.governing_ratio,
            if c.passed { "PASS" } else { "FAIL" }
        );
    }
    r.into_string()
}

/// Render an RC design report.
pub fn rc_design_report_text(report: &RcDesignReport) -> String {
    let mut r = Report::new();
    r.title("Reinforced-Concrete Member Design Report");
    r.key_value("Members checked", report.checks.len());
    r.key_value("Max ratio", fmt(report.max_ratio()));
    r.key_value("Overall", if report.passed() { "PASS" } else { "FAIL" });
    r.blank();
    for c in &report.checks {
        let _ = writeln!(
            r.text,
            "  Member {:>3}  ratio {:.3}  (flex {:.3}, shear {:.3}, axial {:.3})  {}",
            c.member_idx,
            c.governing_ratio,
            c.flexure_ratio,
            c.shear_ratio,
            c.axial_ratio,
            if c.passed { "PASS" } else { "FAIL" }
        );
    }
    r.into_string()
}

/// Render a contour-field summary.
pub fn contour_report_text(label: &str, field: &ContourField) -> String {
    let mut r = Report::new();
    r.title("Contour Field");
    r.key_value("Quantity", label);
    r.key_value("Nodes", field.n_nodes());
    match field.range() {
        Some((lo, hi)) => {
            r.key_value("Min", fmt(lo));
            r.key_value("Max", fmt(hi));
            let levels = field.levels(4);
            let joined = levels
                .iter()
                .map(|v| fmt(*v))
                .collect::<Vec<_>>()
                .join(", ");
            r.key_value("Levels", joined);
        }
        None => {
            r.line("  (no populated nodes)");
        }
    }
    r.into_string()
}

/// Compact fixed-point formatting for report values.
fn fmt(v: f64) -> String {
    format!("{v:.6e}")
}

/// Write arbitrary report text to `path` (creating or truncating it).
///
/// # Errors
///
/// Propagates any [`std::io::Error`] from opening or writing the file.
pub fn write_text_report(path: impl AsRef<std::path::Path>, text: &str) -> std::io::Result<()> {
    std::fs::write(path, text)
}
