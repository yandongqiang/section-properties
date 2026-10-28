//! Modal dialogs and the Properties (特性) property dialogs.
//!
//! * [`show_unsaved_dialog`] — the unsaved-changes confirmation.
//! * [`show_material_property_dialog`] — *Add material property…*: define a
//!   material (name, E, ν, ρ and an optional explicit G) and assign it to the
//!   selected member.
//! * [`show_section_property_dialog`] — *Add section property…*: embeds the
//!   profile-database picker directly in the window (the same browser the
//!   Properties module shows) plus the custom numeric route (the calculator
//!   window).
//!
//! The two property dialogs keep their editor state in egui's **data map**
//! (the same workaround the calculator uses for the frozen `ViewportApp` field
//! list), so nothing is added to the app struct and no model-format change is
//! needed.  Every user-visible action still goes through the single command
//! layer ([`ViewportApp::execute_command`]).

use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::i18n::{Lang, t};

use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// Draw the unsaved-changes dialog when it is pending.
pub fn show_unsaved_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.show_unsaved_dialog {
        return;
    }
    let lang = app.lang;
    egui::Window::new(t(lang, "dlg.unsaved.title"))
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            ui.label(t(lang, "dlg.unsaved.body"));
            ui.label(t(lang, "dlg.unsaved.question"));
            ui.horizontal(|ui| {
                if ui.button(t(lang, "btn.save")).clicked() {
                    let has_path = app.project_path.is_some();
                    if has_path {
                        if app.do_save() {
                            app.execute_pending();
                        }
                    } else {
                        let p = std::path::PathBuf::from(app.file_path_input.trim());
                        if p.as_os_str().is_empty() {
                            app.messages
                                .push(AppMessage::error(t(lang, "dlg.unsaved.no_path")));
                        } else if app.save_to_path(&p) {
                            app.execute_pending();
                        }
                    }
                }
                if ui.button(t(lang, "btn.dont_save")).clicked() {
                    app.execute_pending();
                }
                if ui.button(t(lang, "btn.cancel")).clicked() {
                    app.show_unsaved_dialog = false;
                    app.pending_action = crate::PendingAction::None;
                }
            });
        });
}

// ── Add material property… ──────────────────────────────────────────────

/// Data-map key holding the material dialog's whole state.
const MATERIAL_ID: &str = "props_material_dialog";

/// A user-defined material, in SI base units.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct SavedMaterial {
    /// Display name (non-empty).
    pub name: String,
    /// Young's modulus `E` (Pa).
    pub e: f64,
    /// Poisson's ratio `ν`.
    pub nu: f64,
    /// Shear modulus `G` (Pa) — explicit, or derived as `E / 2(1+ν)`.
    pub g: f64,
    /// Mass density `ρ` (kg/m³).
    pub density: f64,
    /// Whether `G` was specified explicitly (vs derived from `E`, `ν`).
    pub g_explicit: bool,
    /// Thermal expansion coefficient `α` (1/K).
    pub alpha: f64,
}

/// Session state for the *Add material property* dialog.
///
/// The material library is **session-only** (egui data map): persisting a
/// named library would need a `.saproject` model-format change, which this
/// change deliberately does not make.  Assigning a material to a member,
/// however, writes only existing fields (E, G, ρ), so it needs no new state.
#[derive(Clone)]
struct MaterialDialog {
    /// Whether the window is open.
    open: bool,
    /// Staged name.
    name: String,
    /// Staged Young's modulus (Pa).
    e: f64,
    /// Staged Poisson's ratio.
    nu: f64,
    /// Staged mass density (kg/m³).
    density: f64,
    /// Whether the user wants to type `G` rather than derive it.
    g_explicit: bool,
    /// Staged shear modulus (Pa); used when `g_explicit`.
    g: f64,
    /// Staged thermal expansion coefficient α (1/K).
    alpha: f64,
    /// One-line validation error for the staged fields, if any.
    error: Option<String>,
    /// Materials defined so far this session.
    library: Vec<SavedMaterial>,
}

impl Default for MaterialDialog {
    fn default() -> Self {
        Self {
            open: true,
            name: String::new(),
            e: 200e9,
            nu: 0.3,
            density: 7850.0,
            g_explicit: false,
            g: 76.923e9,
            alpha: 0.0,
            error: None,
            library: Vec::new(),
        }
    }
}

/// Derive the isotropic shear modulus `G = E / (2(1+ν))`.
pub(crate) fn derive_shear(e: f64, nu: f64) -> f64 {
    e / (2.0 * (1.0 + nu))
}

/// Validate the staged material fields, returning a [`SavedMaterial`] or a
/// clear, localized error message (never a silent acceptance of nonsense).
pub(crate) fn validate_material(
    lang: Lang,
    name: &str,
    e: f64,
    nu: f64,
    density: f64,
    g_explicit: bool,
    g: f64,
    alpha: f64,
) -> Result<SavedMaterial, String> {
    let name = name.trim();
    if name.is_empty() {
        return Err(t(lang, "props.material.err_name").to_string());
    }
    if !e.is_finite() || e <= 0.0 {
        return Err(t(lang, "props.material.err_e").to_string());
    }
    if !nu.is_finite() || nu <= -1.0 || nu >= 0.5 {
        return Err(t(lang, "props.material.err_nu").to_string());
    }
    if !density.is_finite() || density <= 0.0 {
        return Err(t(lang, "props.material.err_density").to_string());
    }
    let g = if g_explicit {
        if !g.is_finite() || g <= 0.0 {
            return Err(t(lang, "props.material.err_g").to_string());
        }
        g
    } else {
        derive_shear(e, nu)
    };
    Ok(SavedMaterial {
        name: name.to_string(),
        e,
        nu,
        g,
        density,
        g_explicit,
        alpha,
    })
}

/// Open (or re-focus) the *Add material property* dialog.
pub fn open_material_property_dialog(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        let id = egui::Id::new(MATERIAL_ID);
        let mut state = d.get_temp::<MaterialDialog>(id).unwrap_or_default();
        state.open = true;
        d.insert_temp(id, state);
    });
    ctx.request_repaint();
}

/// Close the dialog, keeping its state (it reopens where it was left).
pub fn close_material_property_dialog(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        let id = egui::Id::new(MATERIAL_ID);
        if let Some(mut state) = d.get_temp::<MaterialDialog>(id) {
            state.open = false;
            d.insert_temp(id, state);
        }
    });
}

/// Whether the material dialog is currently open (used by tests).
#[cfg(test)]
pub(crate) fn material_property_dialog_open(ctx: &egui::Context) -> bool {
    ctx.data(|d| d.get_temp::<MaterialDialog>(egui::Id::new(MATERIAL_ID)))
        .map(|s| s.open)
        .unwrap_or(false)
}

/// Draw the *Add material property* dialog for one frame.
pub fn show_material_property_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(MATERIAL_ID);
    let Some(mut dlg) = ctx.data(|d| d.get_temp::<MaterialDialog>(id)) else {
        return;
    };
    if !dlg.open {
        return;
    }

    let lang = app.lang;
    let text = TextPalette::for_theme(app.dark_mode);

    let mut open = dlg.open;
    let mut close_requested = false;
    egui::Window::new(t(lang, "props.material.title"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label(theme::small(t(lang, "props.material.hint")).color(text.help));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button(t(lang, "props.close")).clicked() {
                        close_requested = true;
                    }
                });
            });
            ui.separator();

            egui::Grid::new("props_material_grid")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label(t(lang, "props.material.name"));
                    ui.add(
                        egui::TextEdit::singleline(&mut dlg.name).desired_width(200.0),
                    );
                    ui.end_row();

                    ui.label(t(lang, "props.material.e"));
                    ui.add(
                        egui::DragValue::new(&mut dlg.e)
                            .speed(1e8)
                            .range(1.0..=1e13),
                    );
                    ui.end_row();

                    ui.label(t(lang, "props.material.nu"));
                    ui.add(
                        egui::DragValue::new(&mut dlg.nu)
                            .speed(0.01)
                            .range(-0.99..=0.49)
                            .fixed_decimals(3),
                    );
                    ui.end_row();

                    ui.label(t(lang, "props.material.density"));
                    ui.add(
                        egui::DragValue::new(&mut dlg.density)
                            .speed(50.0)
                            .range(1.0..=25000.0),
                    );
                    ui.end_row();

                    ui.label(t(lang, "props.material.g"));
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut dlg.g_explicit, t(lang, "props.material.custom_g"));
                        if dlg.g_explicit {
                            ui.add(
                                egui::DragValue::new(&mut dlg.g)
                                    .speed(1e8)
                                    .range(1.0..=1e13),
                            );
                        } else {
                            ui.label(
                                theme::small(format!(
                                    "{:.3} GPa",
                                    derive_shear(dlg.e, dlg.nu) * 1e-9
                                ))
                                .color(text.help),
                            );
                        }
                    });
                    ui.end_row();
                });

            egui::Grid::new("props_material_grid2")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("\u{03b1} (1/K):");
                    ui.add(
                        egui::DragValue::new(&mut dlg.alpha)
                            .speed(1e-7)
                            .range(-1e-3..=1e-3)
                            .fixed_decimals(8),
                    );
                    ui.end_row();
                });

            if let Some(err) = dlg.error.clone() {
                ui.label(theme::small(format!("\u{2717} {err}")).color(text.error));
            }

            ui.separator();
            if ui.button(t(lang, "props.material.add")).clicked() {
                match validate_material(
                    lang,
                    &dlg.name,
                    dlg.e,
                    dlg.nu,
                    dlg.density,
                    dlg.g_explicit,
                    dlg.g,
                    dlg.alpha,
                ) {
                    Ok(m) => {
                        let (name, e, density) = (m.name.clone(), m.e, m.density);
                        match dlg
                            .library
                            .iter_mut()
                            .find(|x| x.name.eq_ignore_ascii_case(&name))
                        {
                            Some(slot) => *slot = m,
                            None => dlg.library.push(m),
                        }
                        dlg.error = None;
                        app.messages.push(AppMessage::info(format!(
                            "Material '{name}' defined (E = {:.3} GPa, \u{03c1} = {:.0} kg/m\u{00b3}).",
                            e * 1e-9,
                            density
                        )));
                    }
                    Err(err) => dlg.error = Some(err),
                }
            }

            ui.separator();
            ui.label(theme::header(t(lang, "props.material.library")));
            if dlg.library.is_empty() {
                ui.label(theme::small(t(lang, "props.material.empty")).color(text.help));
            }

            let member = app.selection.member_id();
            let mut assign: Option<usize> = None;
            for (i, m) in dlg.library.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!(
                        "{}  (E = {:.3} GPa, \u{03bd} = {:.3}, \u{03c1} = {:.0} kg/m\u{00b3})",
                        m.name,
                        m.e * 1e-9,
                        m.nu,
                        m.density
                    ));
                    let resp = ui.add_enabled(
                        member.is_some(),
                        egui::Button::new(t(lang, "props.material.assign")),
                    );
                    if member.is_none() {
                        resp.clone()
                            .on_disabled_hover_text(t(lang, "props.material.no_member"));
                    }
                    if resp.clicked() {
                        assign = Some(i);
                    }
                });
            }
            if member.is_none() {
                ui.label(theme::small(t(lang, "props.material.no_member")).color(text.stale));
            }
            if let Some(i) = assign {
                let m = dlg.library[i].clone();
                if let Some(mid) = member {
                    if let Err(e) = app.apply_material_to_member(mid, m.e, m.g, m.density) {
                        dlg.error = Some(e);
                    }
                }
            }
        });

    dlg.open = open && !close_requested;
    ctx.data_mut(|d| d.insert_temp(id, dlg));
    if close_requested {
        close_material_property_dialog(ctx);
    }
}

// ── Add section property… ───────────────────────────────────────────────

/// Data-map key holding the section dialog's whole state.
const SECTION_ID: &str = "props_section_dialog";

/// Session state for the *Add section property* dialog.
#[derive(Clone, Default)]
struct SectionDialog {
    /// Whether the window is open.
    open: bool,
}

/// Open (or re-focus) the *Add section property* dialog.
pub fn open_section_property_dialog(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        let id = egui::Id::new(SECTION_ID);
        let mut state = d
            .get_temp::<SectionDialog>(id)
            .unwrap_or(SectionDialog { open: true });
        state.open = true;
        d.insert_temp(id, state);
    });
    ctx.request_repaint();
}

/// Close the dialog.
pub fn close_section_property_dialog(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        let id = egui::Id::new(SECTION_ID);
        if let Some(mut state) = d.get_temp::<SectionDialog>(id) {
            state.open = false;
            d.insert_temp(id, state);
        }
    });
}

/// Whether the section dialog is currently open (used by tests).
#[cfg(test)]
pub(crate) fn section_property_dialog_open(ctx: &egui::Context) -> bool {
    ctx.data(|d| d.get_temp::<SectionDialog>(egui::Id::new(SECTION_ID)))
        .map(|s| s.open)
        .unwrap_or(false)
}

/// Draw the *Add section property* dialog for one frame.
///
/// Two routes, both reusing existing surfaces and neither duplicating them:
///
/// * **Database section** → the profile picker for the resolved section
///   database folder (`SECTION_DB_DIR`, else next to the executable, else the
///   repository root) is embedded **directly in this window** (the same
///   `show_profile_database` browser the Properties module shows — no
///   navigation, no module switch).
/// * **Custom numeric section** → opens the existing calculator window
///   (`ui/calculator.rs::open_calculator`).
///
/// The model is untouched by both routes until the user binds / applies.
pub fn show_section_property_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(SECTION_ID);
    let Some(mut dlg) = ctx.data(|d| d.get_temp::<SectionDialog>(id)) else {
        return;
    };
    if !dlg.open {
        return;
    }

    let lang = app.lang;
    let text = TextPalette::for_theme(app.dark_mode);

    let mut open = dlg.open;
    let mut close_requested = false;
    egui::Window::new(t(lang, "props.section.title"))
        .open(&mut open)
        .collapsible(false)
        .resizable(true)
        .default_width(460.0)
        .show(ctx, |ui| {
            ui.label(theme::small(t(lang, "props.section.note")).color(text.help));

            ui.separator();
            ui.label(theme::header(t(lang, "props.section.database")));
            ui.label(theme::small(t(lang, "props.section.database_hint")).color(text.help));
            // The picker itself, embedded in the dialog.
            super::section::show_profile_database(app, ui, text);

            ui.separator();
            ui.label(theme::header(t(lang, "props.section.custom")));
            ui.label(theme::small(t(lang, "props.section.custom_hint")).color(text.help));
            if ui.button(t(lang, "props.section.open_calc")).clicked() {
                super::calculator::open_calculator(ui.ctx());
            }

            ui.separator();
            if ui.button(t(lang, "props.close")).clicked() {
                close_requested = true;
            }
        });

    dlg.open = open && !close_requested;
    ctx.data_mut(|d| d.insert_temp(id, dlg));
    if close_requested {
        close_section_property_dialog(ctx);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Isotropic shear modulus is `E / 2(1+ν)`.
    #[test]
    fn derive_shear_matches_the_isotropic_relation() {
        assert!((derive_shear(200e9, 0.3) - 76.923_076_923_076_93e9).abs() < 1.0);
        assert!((derive_shear(70e9, 0.0) - 35e9).abs() < 1e-6);
    }

    /// A well-formed material validates and keeps the derived G.
    #[test]
    fn validate_accepts_a_sensible_material() {
        let m = validate_material(Lang::En, "  Alu  ", 70e9, 0.33, 2700.0, false, 0.0, 0.0)
            .expect("valid material");
        assert_eq!(m.name, "Alu", "the name is trimmed");
        assert!((m.g - derive_shear(70e9, 0.33)).abs() < 1e-6);
        assert!(!m.g_explicit);
        assert_eq!(m.density, 2700.0);

        // An explicit G is honoured verbatim.
        let m = validate_material(Lang::En, "Glulam", 11.6e9, 0.35, 420.0, true, 0.725e9, 0.0)
            .expect("valid");
        assert_eq!(m.g, 0.725e9);
        assert!(m.g_explicit);
    }

    /// Every nonsense field is rejected with a clear message — never silently
    /// accepted.
    #[test]
    fn validate_rejects_nonsense_fields() {
        // Empty name.
        assert!(validate_material(Lang::En, "   ", 200e9, 0.3, 7850.0, false, 0.0, 0.0).is_err());
        // Non-positive / non-finite E.
        assert!(validate_material(Lang::En, "x", 0.0, 0.3, 7850.0, false, 0.0, 0.0).is_err());
        assert!(validate_material(Lang::En, "x", f64::NAN, 0.3, 7850.0, false, 0.0, 0.0).is_err());
        // ν outside (-1, 0.5).
        assert!(validate_material(Lang::En, "x", 200e9, 0.5, 7850.0, false, 0.0, 0.0).is_err());
        assert!(validate_material(Lang::En, "x", 200e9, -1.0, 7850.0, false, 0.0, 0.0).is_err());
        // Non-positive ρ.
        assert!(validate_material(Lang::En, "x", 200e9, 0.3, 0.0, false, 0.0, 0.0).is_err());
        // Explicit G that is not positive.
        assert!(validate_material(Lang::En, "x", 200e9, 0.3, 7850.0, true, -1.0, 0.0).is_err());
    }

    /// Errors are localized (ZH differs from EN) and never the `??` marker.
    #[test]
    fn validation_errors_are_localized() {
        let en = validate_material(Lang::En, "", 200e9, 0.3, 7850.0, false, 0.0, 0.0).unwrap_err();
        let zh = validate_material(Lang::Zh, "", 200e9, 0.3, 7850.0, false, 0.0, 0.0).unwrap_err();
        assert_ne!(en, "??");
        assert_ne!(zh, "??");
        assert_ne!(en, zh);
        assert_eq!(en, t(Lang::En, "props.material.err_name"));
    }

    /// Opening and drawing the dialogs headlessly must not panic, and the
    /// section dialog's "database" route (a module switch) must not touch the
    /// model.
    #[test]
    fn dialogs_open_draw_and_do_not_touch_the_model() {
        use viewport_poc::edit_model::EditModel;
        use viewport_poc::persistence;

        let ctx = egui::Context::default();
        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        );
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        open_material_property_dialog(&ctx);
        open_section_property_dialog(&ctx);
        assert!(material_property_dialog_open(&ctx));
        assert!(section_property_dialog_open(&ctx));

        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(900.0, 700.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            show_material_property_dialog(&mut app, ctx);
            show_section_property_dialog(&mut app, ctx);
        });

        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint,
            "drawing the dialogs must not mutate the model"
        );

        // A material round-trips through the same assignment path the dialog
        // uses: E/G into the section, ρ into the member density.
        app.apply_material_to_member(mid, 70e9, 26.3e9, 2700.0)
            .unwrap();
        let mm = app.project.model.as_ref().unwrap();
        assert!((mm.member(mid).unwrap().section.E() - 70e9).abs() < 1.0);
        assert_eq!(mm.member_density(mid), Some(2700.0));

        close_material_property_dialog(&ctx);
        assert!(!material_property_dialog_open(&ctx));
    }
}
