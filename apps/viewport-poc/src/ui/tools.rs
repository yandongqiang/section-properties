//! Tools module: the section property calculator and honest placeholders.
//!
//! The Tools module is the entry point for the **Custom section property
//! calculator** window — a floating [`egui::Window`] built from user-entered
//! nodes or an imported DXF (see [`super::calculator`]).  It also keeps the
//! original parametric **shape** scratch calculator: pick a standard shape,
//! type its dimensions in mm, and read the geometric properties — the "run
//! the numbers on a section I am sketching" tool, without binding it to a
//! member.
//!
//! The remaining tool surfaces that are not implemented yet (import/export
//! helpers, unit converters, …) render as clearly-labelled placeholders
//! rather than silently doing nothing.

use egui;

use super::theme::{self, TextPalette};
use crate::ViewportApp;
use viewport_poc::i18n::t;

/// Editor state for the section property calculator.
#[derive(Debug, Clone, Copy, PartialEq)]
enum CalcShape {
    Rectangle,
    Circle,
    Tube,
    IBeam,
}

impl CalcShape {
    const ALL: [CalcShape; 4] = [
        CalcShape::Rectangle,
        CalcShape::Circle,
        CalcShape::Tube,
        CalcShape::IBeam,
    ];

    const fn label(self) -> &'static str {
        match self {
            CalcShape::Rectangle => "Rectangle",
            CalcShape::Circle => "Circle",
            CalcShape::Tube => "Tube (CHS)",
            CalcShape::IBeam => "I-beam",
        }
    }

    /// The dimension fields this shape edits (label, value) in mm.
    fn fields(self) -> Vec<(&'static str, f64)> {
        match self {
            CalcShape::Rectangle => vec![("width b", 100.0), ("height h", 200.0)],
            CalcShape::Circle => vec![("diameter d", 100.0)],
            CalcShape::Tube => vec![("diameter d", 100.0), ("thickness t", 5.0)],
            CalcShape::IBeam => vec![
                ("height h", 200.0),
                ("flange width b", 100.0),
                ("web t_w", 6.0),
                ("flange t_f", 10.0),
            ],
        }
    }
}

/// Live state of the Tools module.
#[derive(Debug, Clone, PartialEq)]
pub struct ToolsState {
    /// Shape being computed.
    shape: CalcShape,
    /// Dimension values in mm, in the order of `CalcShape::fields`.
    dims: Vec<f64>,
    /// Serialized material density for the mass summary (kg/m³).
    density: f64,
}

impl Default for ToolsState {
    fn default() -> Self {
        let shape = CalcShape::Rectangle;
        Self {
            shape,
            dims: shape.fields().iter().map(|(_, v)| *v).collect(),
            density: 7850.0,
        }
    }
}

impl ToolsState {
    /// Swap the shape, resetting the dimension buffer to its defaults.
    fn set_shape(&mut self, shape: CalcShape) {
        if self.shape == shape {
            return;
        }
        self.shape = shape;
        self.dims = shape.fields().into_iter().map(|(_, v)| v).collect();
    }

    /// Area (mm²) and second moments (mm⁴) of the current shape.
    fn properties(&self) -> (f64, f64, f64, f64) {
        let get = |i: usize| self.dims.get(i).copied().unwrap_or(0.0);
        match self.shape {
            CalcShape::Rectangle => {
                let (b, h) = (get(0), get(1));
                (b * h, b * h.powi(3) / 12.0, h * b.powi(3) / 12.0, b * h)
            }
            CalcShape::Circle => {
                let r = get(0) / 2.0;
                let a = std::f64::consts::PI * r * r;
                let i = std::f64::consts::PI * r.powi(4) / 4.0;
                (a, i, i, a)
            }
            CalcShape::Tube => {
                let (di, t) = (get(0), get(1));
                let (ro, ri) = (di / 2.0, (di / 2.0 - t).max(0.0));
                let a = std::f64::consts::PI * (ro * ro - ri * ri);
                let i = std::f64::consts::PI * (ro.powi(4) - ri.powi(4)) / 4.0;
                (a, i, i, a)
            }
            CalcShape::IBeam => {
                let (h, bf, tw, tf) = (get(0), get(1), get(2), get(3));
                let hw = (h - 2.0 * tf).max(0.0);
                let a = 2.0 * bf * tf + hw * tw;
                let ix = (bf * h.powi(3) - (bf - tw) * hw.powi(3)) / 12.0;
                let iy = (2.0 * tf * bf.powi(3) + hw * tw.powi(3)) / 12.0;
                (a, ix, iy, a)
            }
        }
    }

    /// Extreme-fibre distance (mm) from the neutral axis for `Wx` — half the
    /// relevant overall dimension.
    fn extreme_fibre_mm(&self) -> f64 {
        let get = |i: usize| self.dims.get(i).copied().unwrap_or(0.0);
        let d = match self.shape {
            // Rectangle fields are (width b, height h): Wx uses h/2.
            CalcShape::Rectangle => get(1),
            // Circle/Tube are (diameter d, …) and I-beam is (height h, …).
            CalcShape::Circle | CalcShape::Tube | CalcShape::IBeam => get(0),
        };
        (d / 2.0).max(1e-9)
    }
}

/// Draw the Tools module (the inspector's Tools body).
pub fn show_property_calculator(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let lang = app.lang;

    // ── Entry point: the custom-section calculator window ───────────────
    // The 工具 module body is the one place that opens the floating window;
    // the command palette opens the same window through
    // `Command::ShowCalculator` (one window, one state, either route).
    ui.label(theme::header(t(lang, "tools.calculator")));
    if ui
        .button(theme::body(t(lang, "tools.open_calculator")))
        .on_hover_text(t(lang, "tools.open_calculator.hint"))
        .clicked()
    {
        super::calculator::open_calculator(ui.ctx());
    }
    ui.separator();

    // ── Parametric shape scratch calculator ─────────────────────────────
    // A local editor state lives in egui memory for the session (the module
    // is a scratch calculator — nothing it shows is part of the model).
    let mut state = ui
        .ctx()
        .data_mut(|d| d.get_temp::<ToolsState>(egui::Id::new("tools_calc")))
        .unwrap_or_default();

    ui.label(theme::body(t(lang, "tools.shape")));
    ui.horizontal_wrapped(|ui| {
        for shape in CalcShape::ALL {
            if ui
                .selectable_label(state.shape == shape, shape.label())
                .clicked()
            {
                state.set_shape(shape);
            }
        }
    });

    ui.separator();
    ui.label(theme::body(t(lang, "tools.dims_mm")));
    let fields = state.shape.fields();
    for (i, (label, _)) in fields.iter().enumerate() {
        ui.horizontal(|ui| {
            ui.label(*label);
            let dims_len = state.dims.len();
            if i < dims_len {
                ui.add(
                    egui::DragValue::new(&mut state.dims[i])
                        .speed(1.0)
                        .range(0.1..=5000.0),
                );
            }
        });
    }
    ui.horizontal(|ui| {
        ui.label(t(lang, "tools.density"));
        ui.add(
            egui::DragValue::new(&mut state.density)
                .speed(50.0)
                .range(1.0..=20000.0),
        );
    });

    ui.separator();
    ui.label(theme::body(t(lang, "tools.results")).strong());
    // Unified display convention (identical to the Section module): every
    // section-property readout is shown **SI and mm side by side**, each
    // number carrying its own unit.  `properties()` already works in mm²/mm⁴.
    let (a_mm2, ix_mm4, iy_mm4, _) = state.properties();
    let area_si = a_mm2 * 1e-6; // mm² → m²
    let ix_si = ix_mm4 * 1e-12; // mm⁴ → m⁴
    let iy_si = iy_mm4 * 1e-12;
    let wx_mm3 = ix_mm4 / state.extreme_fibre_mm();
    let rgyr_mm = (ix_mm4 / a_mm2.max(1e-12)).sqrt();
    let mass_kg_m = area_si * state.density;
    egui::Grid::new("tools_calc_results")
        .num_columns(3)
        .spacing([10.0, 3.0])
        .striped(true)
        .show(ui, |ui| {
            ui.strong("Property");
            ui.strong("SI");
            ui.strong("mm");
            ui.end_row();
            row(
                ui,
                "A",
                format!("{area_si:.6e} m²"),
                format!("{a_mm2:.1} mm²"),
            );
            row(
                ui,
                "Ix",
                format!("{ix_si:.6e} m⁴"),
                format!("{ix_mm4:.1} mm⁴"),
            );
            row(
                ui,
                "Iy",
                format!("{iy_si:.6e} m⁴"),
                format!("{iy_mm4:.1} mm⁴"),
            );
            row(
                ui,
                "Wx",
                format!("{:.6e} m³", wx_mm3 * 1e-9),
                format!("{wx_mm3:.1} mm³"),
            );
            row(
                ui,
                "ix",
                format!("{:.6e} m", rgyr_mm * 1e-3),
                format!("{rgyr_mm:.3} mm"),
            );
            row(ui, "mass", format!("{mass_kg_m:.3} kg/m"), String::new());
        });

    ui.ctx()
        .data_mut(|d| d.insert_temp(egui::Id::new("tools_calc"), state));
}

/// One three-column grid row: property name, value in SI, value in mm.
fn row(ui: &mut egui::Ui, name: &str, si: String, mm: String) {
    ui.label(name);
    ui.monospace(si);
    ui.monospace(mm);
    ui.end_row();
}

/// Honest placeholder body for modules that are not implemented yet.
///
/// Kept separate from the *real* bodies so nothing pretends to work.  Not
/// currently routed (every module now has a real body) but retained for future
/// partially-built modules.
#[allow(dead_code)]
pub fn show_placeholder_module(app: &ViewportApp, ui: &mut egui::Ui) {
    let text = TextPalette::for_theme(app.dark_mode);
    let lang = app.lang;
    ui.label(theme::header(app.module.localized(lang)));
    ui.label(
        egui::RichText::new(match lang {
            viewport_poc::i18n::Lang::Zh => "尚未实现",
            viewport_poc::i18n::Lang::En => "Not implemented yet",
        })
        .color(text.stale),
    );
    ui.label(theme::small(app.module.describe_local(lang)).color(text.help));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rectangle_properties_match_closed_form() {
        let mut s = ToolsState::default();
        s.set_shape(CalcShape::Rectangle);
        s.dims = vec![100.0, 200.0];
        let (a, ix, iy, _) = s.properties();
        assert!((a - 100.0 * 200.0).abs() < 1e-9);
        assert!((ix - 100.0 * 200.0f64.powi(3) / 12.0).abs() < 1e-6);
        assert!((iy - 200.0 * 100.0f64.powi(3) / 12.0).abs() < 1e-6);
    }

    #[test]
    fn circle_properties_match_closed_form() {
        let mut s = ToolsState::default();
        s.set_shape(CalcShape::Circle);
        s.dims = vec![100.0];
        let (a, i, _, _) = s.properties();
        let r = 50.0;
        assert!((a - std::f64::consts::PI * r * r).abs() < 1e-9);
        assert!((i - std::f64::consts::PI * r.powi(4) / 4.0).abs() < 1e-6);
    }

    #[test]
    fn tube_is_circle_minus_hole() {
        let mut s = ToolsState::default();
        s.set_shape(CalcShape::Circle);
        s.dims = vec![100.0];
        let (a_solid, i_solid, _, _) = s.properties();
        s.set_shape(CalcShape::Tube);
        s.dims = vec![100.0, 5.0];
        let (a, i, _, _) = s.properties();
        assert!(a < a_solid && i < i_solid);
        // A thin tube carries an area close to π·d·t.
        // Thin-wall approximation is ~3.5% low here (t/d = 5%), so the bound
        // is loose enough to be a real check without being flaky.
        let thin = std::f64::consts::PI * 100.0 * 5.0;
        assert!(
            (a - thin).abs() / thin < 0.08,
            "tube area {a} vs thin-wall {thin}"
        );
    }

    #[test]
    fn i_beam_is_symmetric_and_flanged() {
        let mut s = ToolsState::default();
        s.set_shape(CalcShape::IBeam);
        s.dims = vec![200.0, 100.0, 6.0, 10.0];
        let (a, ix, iy, _) = s.properties();
        let expected_a = 2.0 * 100.0 * 10.0 + 180.0 * 6.0;
        assert!((a - expected_a).abs() < 1e-9);
        assert!(ix > iy, "an I-beam is strong about its major axis");
    }

    #[test]
    fn shape_switch_resets_the_dimension_buffer() {
        let mut s = ToolsState::default();
        s.set_shape(CalcShape::Circle);
        assert_eq!(s.dims.len(), 1, "circle takes a diameter only");
        s.set_shape(CalcShape::IBeam);
        assert_eq!(s.dims.len(), 4, "an I-beam takes four dimensions");
    }

    /// The readout is mm-based: `properties()` and the grid's "mm" column are
    /// in mm² / mm⁴, and the "SI" column is the same value in m² / m⁴.
    #[test]
    fn displayed_units_are_mm_based() {
        let mut s = ToolsState::default();
        s.set_shape(CalcShape::Rectangle);
        s.dims = vec![100.0, 200.0];
        let (a_mm2, ix_mm4, iy_mm4, _) = s.properties();
        // A = 100 × 200 mm² = 20000 mm²  =  0.02 m²
        assert!((a_mm2 - 20_000.0).abs() < 1e-9, "A in mm², got {a_mm2}");
        assert!((a_mm2 * 1e-6 - 0.02).abs() < 1e-15, "A in m²");
        // Ix = b·h³/12 mm⁴ = 100·200³/12 = 6.6667e7 mm⁴
        assert!((ix_mm4 - 6.666_666_666_666_667e7).abs() < 1.0);
        assert!((ix_mm4 * 1e-12 - 6.666_666_666_666_667e-5).abs() < 1e-15);
        assert!(iy_mm4 > 0.0);
        // Wx uses the height (h/2 = 100 mm), not the width.
        assert!((s.extreme_fibre_mm() - 100.0).abs() < 1e-9);
    }
}
