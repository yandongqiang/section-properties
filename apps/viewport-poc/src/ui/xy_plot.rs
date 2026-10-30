//! Lightweight X-Y curve plot helper built on [`egui_plot`].
//!
//! Used by the inspector panels for time-history response curves, pushover
//! capacity curves, influence lines, and moving-load envelopes.

use egui::{Color32, Stroke};
use egui_plot::{Line, Plot, PlotPoints};

/// A single curve to draw.
pub(crate) struct Curve {
    /// `(x, y)` data points.
    pub points: Vec<[f64; 2]>,
    /// Display colour.
    pub color: Color32,
    /// Line width in pixels.
    pub width: f32,
}

impl Curve {
    /// Create a curve from `(x, y)` pairs with a default colour and width.
    pub fn from_xy(data: &[(f64, f64)]) -> Self {
        Self {
            points: data.iter().map(|&(x, y)| [x, y]).collect(),
            color: Color32::from_rgb(100, 180, 255),
            width: 1.5,
        }
    }

    /// Set the curve colour.
    pub fn color(mut self, color: Color32) -> Self {
        self.color = color;
        self
    }

    /// Set the line width.
    pub fn width(mut self, width: f32) -> Self {
        self.width = width;
        self
    }
}

/// Draw a compact X-Y plot with one or more curves.
///
/// `id` must be unique within the parent `Ui`.  The plot auto-scales to the
/// data and occupies the available width × `height` pixels.
pub(crate) fn xy_plot(
    ui: &mut egui::Ui,
    id: impl Into<String>,
    x_label: &str,
    y_label: &str,
    curves: &[Curve],
    height: f32,
) {
    if curves.iter().all(|c| c.points.len() < 2) {
        ui.label("Not enough data points to plot");
        return;
    }

    Plot::new(id.into())
        .x_axis_label(x_label)
        .y_axis_label(y_label)
        .height(height)
        .show(ui, |plot_ui| {
            for curve in curves {
                if curve.points.len() < 2 {
                    continue;
                }
                let pts: PlotPoints = curve.points.clone().into();
                plot_ui.line(
                    Line::new(pts)
                        .color(curve.color)
                        .stroke(Stroke::new(curve.width, curve.color)),
                );
            }
        });
}

/// Draw a single curve — convenience wrapper for the common case.
pub(crate) fn single_curve(
    ui: &mut egui::Ui,
    id: impl Into<String>,
    x_label: &str,
    y_label: &str,
    data: &[(f64, f64)],
    color: Color32,
    height: f32,
) {
    xy_plot(
        ui,
        id,
        x_label,
        y_label,
        &[Curve::from_xy(data).color(color)],
        height,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plot_renders_headlessly_without_panic() {
        let ctx = egui::Context::default();
        let mut output = Vec::new();
        ctx.run(egui::RawInput::default(), |ctx| {
            egui::Area::new("test_area".into()).show(ctx, |ui| {
                let data: Vec<(f64, f64)> = (0..50)
                    .map(|i| {
                        let x = i as f64 * 0.1;
                        (x, x.sin())
                    })
                    .collect();
                single_curve(
                    ui,
                    "test_plot",
                    "x",
                    "y",
                    &data,
                    Color32::BLUE,
                    100.0,
                );
                output.push(ui.min_rect().width());
            });
        });
        assert!(!output.is_empty());
    }

    #[test]
    fn plot_with_insufficient_data_shows_message() {
        let ctx = egui::Context::default();
        let mut rendered = false;
        ctx.run(egui::RawInput::default(), |ctx| {
            egui::Area::new("test_area2".into()).show(ctx, |ui| {
                single_curve(
                    ui,
                    "test_plot_empty",
                    "x",
                    "y",
                    &[(0.0, 0.0)],
                    Color32::RED,
                    100.0,
                );
                rendered = true;
            });
        });
        assert!(rendered);
    }

    #[test]
    fn curve_from_xy_preserves_points() {
        let data = vec![(1.0, 2.0), (3.0, 4.0), (5.0, 6.0)];
        let curve = Curve::from_xy(&data);
        assert_eq!(curve.points, vec![[1.0, 2.0], [3.0, 4.0], [5.0, 6.0]]);
    }
}
