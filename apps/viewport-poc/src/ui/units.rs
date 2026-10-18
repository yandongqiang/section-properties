//! MIDAS Gen style **Unit System** dialog, plus the bottom-right quick
//! switcher that mirrors it.
//!
//! The dialog is modal in spirit: it edits a *staged* copy of the unit system
//! and only commits on **确定** (OK) or **适用** (Apply); **取消** (Cancel)
//! discards.  "Set as default" marks the choice for persistence in the app
//! settings.
//!
//! The bottom-right of the status line carries the compact switcher: the
//! active length / force units are two labels that open the same dialog (and
//! a right-click quick menu picks a unit in one click).

use egui;

use viewport_poc::units::{EnergyUnit, ForceUnit, LengthUnit, TempUnit, UnitSystem};

use super::theme::{self, TextPalette};
use crate::ViewportApp;
use viewport_poc::i18n::t;

/// Live state of the Unit System dialog.
///
/// `staged` is what the radio buttons edit; the app's live [`UnitSystem`] is
/// only touched by **确定** / **适用**, so a Cancel really is a no-op.
#[derive(Debug, Clone)]
pub struct UnitsDialogState {
    /// Copy being edited.
    pub staged: UnitSystem,
    /// "Set as the default unit system" checkbox.
    pub set_as_default: bool,
}

impl UnitsDialogState {
    /// Open the dialog on a copy of the current system.
    pub fn open(current: UnitSystem, default_persisted: bool) -> Self {
        Self {
            staged: current,
            set_as_default: default_persisted,
        }
    }

    /// Commit the staged system to the app (OK / Apply).
    pub fn apply_to(&self, app: &mut ViewportApp) {
        app.set_unit_system(self.staged);
        if self.set_as_default {
            app.set_default_units_persisted(true);
            app.persist_settings();
        }
    }
}

/// Draw the Unit System dialog (when open).
///
/// Layout mirrors the screenshot: three quantity columns (length / force /
/// energy), a temperature row, the "set as default" checkbox and the
/// OK / Cancel / Apply buttons.
pub fn show_units_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut state) = app.units_dialog.clone() else {
        return;
    };

    let mut open = true;
    let mut apply_now = false;
    let mut close_now = false;
    egui::Window::new(format!(
        "{} {}",
        t(app.lang, "dlg.units.title"),
        app.lang.label()
    ))
    .open(&mut open)
    .collapsible(false)
    .resizable(false)
    .default_width(460.0)
    .show(ctx, |ui| {
        ui.columns(3, |cols| {
            {
                let lang = app.lang;
                length_column(&mut state, &mut cols[0], lang);
            }
            {
                let lang = app.lang;
                force_column(&mut state, &mut cols[1], lang);
            }
            {
                let lang = app.lang;
                energy_column(&mut state, &mut cols[2], lang);
            }
        });

        ui.separator();
        ui.label(theme::header(t(app.lang, "dlg.units.temperature")));
        ui.horizontal(|ui| {
            for unit in TempUnit::ALL {
                let selected = state.staged.temperature == unit;
                if ui.selectable_label(selected, unit.label()).clicked() {
                    state.staged.temperature = unit;
                }
            }
        });

        ui.separator();
        let colors = TextPalette::for_theme(app.dark_mode);
        ui.label(
            theme::small("注意：选择的单位将显示到相对应对话框中。数值和单位不能更改。")
                .color(colors.help),
        );
        ui.checkbox(
            &mut state.set_as_default,
            "设定为默认单位体系 (Set as default unit system)",
        );

        ui.separator();
        ui.horizontal(|ui| {
            if ui.button(t(app.lang, "btn.ok")).clicked() {
                apply_now = true;
                close_now = true;
            }
            if ui.button(t(app.lang, "btn.cancel")).clicked() {
                close_now = true;
            }
            if ui.button(t(app.lang, "btn.apply")).clicked() {
                apply_now = true;
            }
        });
    });

    if apply_now {
        state.apply_to(app);
    }
    if !open || close_now {
        // Cancel / the window's ✕: discard the staged copy.
        app.close_units_dialog();
    } else {
        app.units_dialog = Some(state);
    }
}

/// Length column (radio list).
fn length_column(state: &mut UnitsDialogState, ui: &mut egui::Ui, lang: viewport_poc::i18n::Lang) {
    ui.label(theme::header(t(lang, "dlg.units.length")));
    for unit in LengthUnit::ALL {
        let selected = state.staged.length == unit;
        if ui.selectable_label(selected, unit.label()).clicked() {
            state.staged.length = unit;
        }
    }
}

/// Force (mass) column: the force label with its mass unit in parentheses.
fn force_column(state: &mut UnitsDialogState, ui: &mut egui::Ui, lang: viewport_poc::i18n::Lang) {
    ui.label(theme::header(t(lang, "dlg.units.force")));
    for unit in ForceUnit::ALL {
        let selected = state.staged.force == unit;
        let label = format!("{} ({})", unit.label(), unit.mass_label());
        if ui.selectable_label(selected, label).clicked() {
            state.staged.force = unit;
        }
    }
}

/// Heat / energy column.
fn energy_column(state: &mut UnitsDialogState, ui: &mut egui::Ui, lang: viewport_poc::i18n::Lang) {
    ui.label(theme::header(t(lang, "dlg.units.heat")));
    for unit in EnergyUnit::ALL {
        let selected = state.staged.energy == unit;
        if ui.selectable_label(selected, unit.label()).clicked() {
            state.staged.energy = unit;
        }
    }
}

/// The bottom-right quick switcher: two labels (length | force) that open the
/// Unit System dialog, plus a right-click menu to pick a unit in one click.
pub fn show_unit_switcher(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let units = app.units;
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        // Right-to-left: draw force first (right-most), then length.
        let force = ui.add(egui::Button::new(theme::body(units.force_label()).strong()));
        if force.clicked() {
            app.open_units_dialog();
        }
        force
            .on_hover_text(t(app.lang, "status.unit_system"))
            .context_menu(|ui| {
                for unit in ForceUnit::ALL {
                    if unit_selectable(ui, units.force == unit, unit.label()) {
                        app.set_force_unit(unit);
                    }
                }
            });
        ui.label(theme::small("\u{2502}"));
        let length = ui.add(egui::Button::new(
            theme::body(units.length_label()).strong(),
        ));
        if length.clicked() {
            app.open_units_dialog();
        }
        length.context_menu(|ui| {
            for unit in LengthUnit::ALL {
                if unit_selectable(ui, units.length == unit, unit.label()) {
                    app.set_length_unit(unit);
                }
            }
        });
    });
}

/// One radio row of the quick-switch menu.
fn unit_selectable(ui: &mut egui::Ui, selected: bool, label: &str) -> bool {
    ui.selectable_label(selected, label).clicked()
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;

    fn app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    #[test]
    fn dialog_stages_a_copy_and_applies_only_on_ok() {
        let mut app = app();
        app.project.load_model("test".to_string(), EditModel::new());
        app.rebuild_scene();
        assert!(app.units.is_si());

        // Opening the dialog stages a copy; the live system is untouched.
        app.open_units_dialog();
        let staged = app.units_dialog.as_ref().unwrap().staged;
        assert_eq!(staged, app.units);

        // Editing the staged copy alone must not change the app.
        let edited = staged;
        app.units_dialog.as_mut().unwrap().staged.force = viewport_poc::units::ForceUnit::Kn;
        assert_eq!(app.units.force, viewport_poc::units::ForceUnit::N);

        // Apply commits the staged system.
        app.units_dialog.as_mut().unwrap().staged = edited;
        app.units_dialog.as_mut().unwrap().staged.length = viewport_poc::units::LengthUnit::Mm;
        let state = app.units_dialog.clone().unwrap();
        state.apply_to(&mut app);
        assert_eq!(app.units.length, viewport_poc::units::LengthUnit::Mm);
        assert_eq!(app.units.force, viewport_poc::units::ForceUnit::N);
    }

    #[test]
    fn cancelling_keeps_the_previous_units() {
        let mut app = app();
        app.open_units_dialog();
        app.units_dialog.as_mut().unwrap().staged.length = viewport_poc::units::LengthUnit::Ft;
        // Cancel = drop the dialog without applying.
        app.close_units_dialog();
        assert!(app.units_dialog.is_none());
        assert!(app.units.is_si(), "a cancelled dialog must not apply");
    }

    /// Drawing the dialog headlessly exercises the radio groups and the three
    /// buttons without panicking.
    #[test]
    fn units_dialog_draws_headlessly() {
        let mut app = app();
        app.open_units_dialog();
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(600.0, 700.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            show_units_dialog(&mut app, ctx);
        });
        // Nothing clicked → the staged copy is unchanged and still open.
        assert!(app.units_dialog.is_some());
        assert!(app.units.is_si());
    }

    #[test]
    fn quick_switcher_changes_one_group_at_a_time() {
        let mut app = app();
        app.set_length_unit(viewport_poc::units::LengthUnit::Mm);
        assert_eq!(app.units.length, viewport_poc::units::LengthUnit::Mm);
        assert_eq!(
            app.units.force,
            viewport_poc::units::ForceUnit::N,
            "the other groups stay SI"
        );
    }
}
