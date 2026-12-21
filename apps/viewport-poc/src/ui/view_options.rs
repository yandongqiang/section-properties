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
    // GUI round G3: modeling-mode hover pre-selection + one-line entity
    // tooltip (result hover values take priority, never both).
    ui.checkbox(&mut v.hover_info, tr("Hover entity info"))
        .on_hover_text(tr(
            "Pre-selection highlight and one-line entity tooltip (type / ID / section / material / thickness) while modeling; result hover values take priority",
        ));
    ui.horizontal(|ui| {
        ui.label(tr("Pick radius (px)")).on_hover_text(tr(
            "Click / hover pick radius; node > member > plate > solid priority is unchanged",
        ));
        ui.add(
            egui::Slider::new(
                &mut v.pick_radius_px,
                viewport_poc::display::ViewPrefs::PICK_RADIUS_RANGE,
            )
            .fixed_decimals(0),
        );
        if ui
            .add_enabled(
                v.pick_radius_px != viewport_poc::display::ViewPrefs::DEFAULT_PICK_RADIUS_PX,
                egui::Button::new(tr("Reset")).small(),
            )
            .clicked()
        {
            v.pick_radius_px = viewport_poc::display::ViewPrefs::DEFAULT_PICK_RADIUS_PX;
        }
    });
    ui.horizontal(|ui| {
        ui.label(tr("Live box count limit"))
            .on_hover_text(tr(
                "Live box-select count while dragging up to this many entities; above it only the window/crossing label shows",
            ));
        ui.add(
            egui::DragValue::new(&mut v.box_live_limit)
                .range(viewport_poc::display::ViewPrefs::BOX_LIVE_LIMIT_RANGE),
        );
    });
    ui.checkbox(&mut v.stage_slider, tr("Stage Slider"))
        .on_hover_text(tr(
            "Construction-stage slider at the viewport bottom (only with construction stages)",
        ));
    ui.separator();
    // GUI round G3: selection type filter (session-only, not persisted;
    // applies to click + box/polygon, not select-all / by-property).
    ui.label(super::theme::header(tr("Selection filter")));
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut app.sel_filter.nodes, tr("Nodes"));
        ui.checkbox(&mut app.sel_filter.members, tr("Members"));
        ui.checkbox(&mut app.sel_filter.plates, tr("Plates"));
        ui.checkbox(&mut app.sel_filter.solids, tr("Solids"));
    });
    ui.label(super::theme::small(tr(
        "Applies to click and box/polygon selection only. Not saved: all types are on again after restart. An indicator shows in the viewport while any type is off.",
    )));
    ui.horizontal(|ui| {
        if ui
            .add_enabled(
                !app.sel_filter.is_default(),
                egui::Button::new(tr("All types")),
            )
            .clicked()
        {
            app.sel_filter = Default::default();
        }
        if ui
            .add_enabled(
                !app.selected.is_empty(),
                egui::Button::new(tr("Clear selection")),
            )
            .clicked()
        {
            app.clear_selection();
        }
        if ui.button(tr("Invert selection")).clicked() {
            app.invert_selection();
        }
    });
    ui.separator();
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
    // G4: effective scale readout (system HiDPI x interface zoom), so
    // a blurry/oversized UI on a real machine can be diagnosed at a glance.
    {
        let native = ui
            .ctx()
            .input(|i| i.viewport().native_pixels_per_point)
            .unwrap_or(1.0);
        ui.horizontal(|ui| {
            ui.label(tr("Display scale"))
                .on_hover_text(tr(
                    "System display scale x interface font size = effective scale; window size and position are remembered between sessions",
                ));
            ui.label(format!(
                "{}% x {}% = {}%",
                (native * 100.0).round() as i32,
                (app.font_scale * 100.0).round() as i32,
                (native * app.font_scale * 100.0).round() as i32
            ));
        });
    }
    ui.separator();
    // L1 autosave + crash recovery (persisted in settings).
    ui.label(super::theme::header(tr("Autosave")));
    {
        let mut a = app.autosave_prefs;
        let before_a = a;
        ui.checkbox(&mut a.enabled, tr("Autosave (crash recovery)"))
            .on_hover_text(tr(
                "Periodically write a dirty project to <name>.autosave.saproject beside the project file (config folder when untitled). On startup a newer autosave prompts for recovery; it never overwrites the project file by itself.",
            ));
        ui.horizontal(|ui| {
            ui.add_enabled_ui(a.enabled, |ui| {
                ui.label(tr("Autosave interval (min)"));
                ui.add(
                    egui::DragValue::new(&mut a.interval_min)
                        .speed(0.5)
                        .range(crate::persistence::AutosavePrefs::INTERVAL_RANGE),
                );
                if ui
                    .add_enabled(
                        a.interval_min != crate::persistence::AutosavePrefs::DEFAULT_INTERVAL_MIN,
                        egui::Button::new(tr("Reset")).small(),
                    )
                    .clicked()
                {
                    a.interval_min = crate::persistence::AutosavePrefs::DEFAULT_INTERVAL_MIN;
                }
            });
        });
        if a != before_a {
            app.autosave_prefs = a.sanitized();
            app.autosave_last = None;
            app.persist_settings();
        }
    }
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
