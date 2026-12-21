//! egui application shell.
//!
//! All rendering lives here, split into focused modules (menu bar, module
//! strip, model tree, viewport, inspector, bottom dock, dialogs, theme).
//! `main.rs` keeps the [`ViewportApp`](crate::ViewportApp) state and its
//! command logic, and orchestrates these panels.

use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;
/// Tests that flip or depend on the process-global UI language hold this
/// lock (the palette test asserts English labels while the ribbon / geometry
/// cache tests switch to Chinese briefly).
#[cfg(test)]
pub(crate) static LANG_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

pub mod actions;
pub mod ai;
pub mod brand;
pub mod commands;
pub mod diagnostics;
pub mod diagrams;
pub mod dialogs;
pub mod dock;
pub mod draw;
pub mod fonts;
pub mod frametime;
pub mod gl_renderer;
pub mod icons;
pub mod inspector;
pub mod jobs;
pub mod labels;
pub mod layout;
pub mod menu;
pub mod module;
pub mod nx;
pub mod palette;
pub mod quality;
pub mod screenshot;
pub mod section;
pub mod shortcuts;
pub mod startpage;
pub mod status;
#[cfg(debug_assertions)]
pub mod sweep;
pub mod theme;
pub mod titlebar;
pub mod tree;
pub mod update;
pub mod view_options;
pub mod viewport;
pub mod vtable;
pub mod wgpu_renderer;
pub mod workspace;

pub use module::WorkModule;

/// Format an engineering value with adaptive precision.
///
/// * Non-finite → `"NaN"`
/// * `|v| < 1e-12` → `"0"`
/// * Otherwise → 4 significant figures in scientific notation
pub(crate) fn fmt(v: f64) -> String {
    if !v.is_finite() {
        return "NaN".into();
    }
    if v.abs() < 1e-12 {
        return "0".into();
    }
    format!("{:.4e}", v)
}

/// Render a 12-DOF member end-force table (forces and moments at ends i/j).
pub(crate) fn forces_grid(
    ui: &mut egui::Ui,
    id: &str,
    f: &[f64; 12],
    units: viewport_poc::units::UnitSystem,
) {
    use viewport_poc::units::Quantity;
    let force = |v: f64| fmt(units.to_display(Quantity::Force, v));
    let moment = |v: f64| fmt(units.to_display(Quantity::Moment, v));
    egui::Grid::new(format!("forces_{id}"))
        .num_columns(4)
        .spacing([8.0, 3.0])
        .show(ui, |ui| {
            ui.strong(trf!("End ({})", "端（{}）", units.label(Quantity::Force)));
            ui.strong(tr("Fx"));
            ui.strong(tr("Fy"));
            ui.strong(tr("Fz"));
            ui.end_row();
            ui.label("i");
            ui.label(trs(force(f[0])));
            ui.label(trs(force(f[1])));
            ui.label(trs(force(f[2])));
            ui.end_row();
            ui.label("j");
            ui.label(trs(force(f[6])));
            ui.label(trs(force(f[7])));
            ui.label(trs(force(f[8])));
            ui.end_row();
            ui.strong(trf!("End ({})", "端（{}）", units.label(Quantity::Moment)));
            ui.strong(tr("Mx"));
            ui.strong(tr("My"));
            ui.strong(tr("Mz"));
            ui.end_row();
            ui.label("i");
            ui.label(trs(moment(f[3])));
            ui.label(trs(moment(f[4])));
            ui.label(trs(moment(f[5])));
            ui.end_row();
            ui.label("j");
            ui.label(trs(moment(f[9])));
            ui.label(trs(moment(f[10])));
            ui.label(trs(moment(f[11])));
            ui.end_row();
        });
}

/// Drop a headless test frame's output (egui 0.38 asserts that texture deltas
/// are handled before a `TexturesDelta` is dropped).
#[cfg(test)]
pub(crate) fn discard_output(mut out: egui::FullOutput) {
    out.textures_delta.clear();
}
