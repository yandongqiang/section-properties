//! View ▸ View Options (view-options round): dialog for the viewport view
//! options — corner triad, origin axes, view cube, tab strip, perspective
//! projection + perspective FOV.  Changes apply immediately and are persisted
//! in the settings file under `"view"`.

use viewport_poc::i18n::{tr, trf};

use super::dock::DockableWindow;
use crate::ViewportApp;

/// Draw the settings; returns `true` when something changed (already
/// applied + persisted).
pub fn settings_ui(app: &mut ViewportApp, ui: &mut egui::Ui) -> bool {
    let mut v = app.view_prefs;
    let before = v;
    ui.checkbox(&mut v.corner_triad, tr("Global axes (corner)"))
        .on_hover_text(tr(
            "Screen-corner global-axes triad (bottom-left): X red, Y green, Z blue",
        ));
    ui.checkbox(&mut v.origin_axes, tr("Global axes (origin)"))
        .on_hover_text(tr(
            "Axes at the model origin (length scales with the model)",
        ));
    ui.checkbox(&mut v.view_cube, tr("View cube"));
    ui.checkbox(&mut v.view_tabs, tr("View tabs"))
        .on_hover_text(tr(
            "Standard-view tabs next to the view cube; clicking a tab fits the model",
        ));
    ui.separator();
    ui.checkbox(&mut v.perspective, tr("Perspective projection"))
        .on_hover_text(trf!(
            "Perspective on/off (Civil NX Display Option \u{201c}Perspective\u{201d}, Alt+P). \
             Default is off: Civil NX treats Perspective as an opt-in mode ({})",
            "透视开/关（Civil NX 显示选项 \u{201c}透视\u{201d}，Alt+P）。默认关闭：Civil NX 将透视作为可选模式（{}）",
            "verified-secondary",
        ));
    ui.horizontal(|ui| {
        ui.add_enabled_ui(v.perspective, |ui| {
            ui.label(tr("Perspective FOV (\u{b0})"));
            ui.add(
                egui::Slider::new(
                    &mut v.fov_degrees,
                    viewport_poc::display::ViewPrefs::FOV_RANGE,
                )
                .fixed_decimals(0),
            );
            if ui
                .add_enabled(
                    v.fov_degrees != viewport_poc::display::ViewPrefs::DEFAULT_FOV_DEGREES,
                    egui::Button::new(tr("Reset")).small(),
                )
                .clicked()
            {
                v.fov_degrees = viewport_poc::display::ViewPrefs::DEFAULT_FOV_DEGREES;
            }
        });
    });
    ui.label(super::theme::small(tr(
        "Axis views stay in the chosen projection: the toggle is not forced by the view.",
    )));
    ui.separator();
    // Snap & views round: crossing box select by drag direction.
    ui.horizontal(|ui| {
        ui.checkbox(&mut v.crossing_by_direction, tr("Crossing select by drag direction"))
            .on_hover_text(tr(
                "Right-to-left drag = crossing (also elements that intersect the box), left-to-right = window (only elements completely inside), as in midas Civil (verified). Off: every box is a window.",
            ));
        if ui
            .add_enabled(
                v.crossing_by_direction != viewport_poc::display::ViewPrefs::DEFAULT_CROSSING,
                egui::Button::new(tr("Reset")).small(),
            )
            .clicked()
        {
            v.crossing_by_direction = viewport_poc::display::ViewPrefs::DEFAULT_CROSSING;
        }
    });
    ui.separator();
    // Results round: hover values + stage slider (both default on).
    ui.checkbox(&mut v.hover_values, tr("Hover values"))
        .on_hover_text(tr(
            "Value tooltip under the cursor for the current result display",
        ));
    ui.checkbox(&mut v.stage_slider, tr("Stage Slider"))
        .on_hover_text(tr(
            "Construction-stage slider at the viewport bottom (only with construction stages)",
        ));
    if ui
        .add_enabled(!v.is_default(), egui::Button::new(tr("Defaults")))
        .clicked()
    {
        v = viewport_poc::display::ViewPrefs::default();
    }
    ui.separator();
    // GUI round G2: interface font size (whole-window zoom steps,
    // persisted in the settings file; applies immediately).
    ui.label(super::theme::header(tr("Interface")));
    ui.horizontal(|ui| {
        ui.label(tr("Font size"))
            .on_hover_text(tr(
                "Interface font size: scales the whole window (menus, dialogs and viewport labels), saved in the settings file",
            ));
        for scale in super::theme::FONT_SCALES {
            let label = format!("{}%", (scale * 100.0).round() as i32);
            if ui
                .selectable_label(app.font_scale == scale, label)
                .clicked()
                && app.font_scale != scale
            {
                app.font_scale = scale;
                app.persist_settings();
            }
        }
    });
    if v != before {
        app.view_prefs = v;
        app.apply_view_prefs();
        app.persist_settings();
        true
    } else {
        false
    }
}

/// Dialog wrapper.
pub fn show_window(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.view_options_open {
        return;
    }
    let mut open = true;
    let id = egui::Id::unique("view_options_dialog");
    egui::Window::new(tr("View Options"))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(900.0, 140.0))
        .dockable(ctx, id, tr("View Options"))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            settings_ui(app, ui);
        });
    app.view_options_open = open;
}
