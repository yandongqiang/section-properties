//! View ▸ Render quality (GUI optimisation round): settings UI for
//! [`viewport_poc::display::RenderQuality`], shown in the classic View menu
//! and as a dialog from the ribbon (View ▸ Render Quality…).  Changes apply
//! immediately and are persisted in the settings file.

use viewport_poc::display::{ColorMap, RenderQuality};
use viewport_poc::i18n::{tr, trs};

use super::dock::DockableWindow;
use crate::ViewportApp;

/// Draw the settings; returns `true` when something changed (already
/// applied + persisted).
pub fn settings_ui(app: &mut ViewportApp, ui: &mut egui::Ui) -> bool {
    let mut q = viewport_poc::display::quality();
    let before = q;
    let wgpu = super::gl_renderer::backend() == Some(super::gl_renderer::GpuBackend::Wgpu);
    let wgpu_only = tr("wgpu renderer only (skipped by the OpenGL fallback)");
    ui.checkbox(&mut q.thick_lines, tr("Thick lines (round caps / joins)"))
        .on_hover_text(wgpu_only);
    ui.horizontal(|ui| {
        ui.label(tr("Line width (px)"));
        ui.add_enabled(
            q.thick_lines,
            egui::DragValue::new(&mut q.line_width)
                .range(0.5..=8.0)
                .speed(0.05)
                .max_decimals(1),
        );
        if ui
            .add_enabled(q.line_width != 2.0, egui::Button::new(tr("Reset")).small())
            .clicked()
        {
            q.line_width = 2.0;
        }
    });
    ui.checkbox(
        &mut q.enhanced_lighting,
        tr("Enhanced lighting (smooth normals, hemisphere + key light)"),
    );
    ui.checkbox(
        &mut q.section_solids,
        tr("Real section shapes (PSC box, I, tube…)"),
    );
    ui.checkbox(&mut q.edges, tr("Solid + feature edges"))
        .on_hover_text(wgpu_only);
    ui.checkbox(&mut q.ssao, tr("Ambient occlusion (SSAO)"))
        .on_hover_text(wgpu_only);
    ui.checkbox(&mut q.label_plates, tr("Label plates + overlap avoidance"));
    ui.horizontal(|ui| {
        ui.label(tr("MSAA"));
        for n in RenderQuality::MSAA_CHOICES {
            let text = if n == 1 {
                tr("off").to_string()
            } else {
                format!("{n}\u{d7}")
            };
            ui.selectable_value(&mut q.msaa, n, text);
        }
    });
    ui.horizontal(|ui| {
        ui.checkbox(&mut q.show_nodes, tr("Show nodes"));
        ui.label(tr("Node marker size (px)"));
        ui.add_enabled(
            q.show_nodes,
            egui::Slider::new(&mut q.node_px, RenderQuality::NODE_PX_RANGE).fixed_decimals(0),
        )
        .on_hover_text(tr("Screen-space size; selected nodes are always drawn"));
        if ui
            .add_enabled(
                q.node_px != RenderQuality::DEFAULT_NODE_PX || !q.show_nodes,
                egui::Button::new(tr("Reset")).small(),
            )
            .clicked()
        {
            q.node_px = RenderQuality::DEFAULT_NODE_PX;
            q.show_nodes = true;
        }
    });
    ui.horizontal(|ui| {
        ui.label(tr("Symbol size (supports / loads)"));
        ui.add(
            egui::Slider::new(&mut q.symbol_scale, RenderQuality::SYMBOL_SCALE_RANGE)
                .fixed_decimals(1),
        );
        if ui
            .add_enabled(
                q.symbol_scale != 1.0,
                egui::Button::new(tr("Reset")).small(),
            )
            .clicked()
        {
            q.symbol_scale = 1.0;
        }
    });
    ui.horizontal(|ui| {
        ui.label(tr("Colour map"));
        egui::ComboBox::from_id_salt("rq_colormap")
            .selected_text(trs(q.colormap.label()))
            .show_ui(ui, |ui| {
                for c in ColorMap::ALL {
                    ui.selectable_value(&mut q.colormap, c, trs(c.label()));
                }
            });
    });
    ui.horizontal(|ui| {
        if ui
            .add_enabled(!q.is_default(), egui::Button::new(tr("Defaults")))
            .clicked()
        {
            q = RenderQuality::default();
        }
        if ui
            .button(tr("Classic look"))
            .on_hover_text(tr("The look before the render-quality step"))
            .clicked()
        {
            q = RenderQuality::legacy();
        }
    });
    if !wgpu {
        ui.label(super::theme::small(tr(
            "OpenGL fallback active: thick lines, edges and SSAO are not drawn.",
        )));
    }
    if q != before {
        viewport_poc::display::set_quality(q);
        app.persist_settings();
        true
    } else {
        false
    }
}

/// Ribbon dialog wrapper.
pub fn show_window(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.render_quality_open {
        return;
    }
    let mut open = true;
    let id = egui::Id::unique("render_quality_dialog");
    egui::Window::new(tr("Render Quality"))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(900.0, 140.0))
        .dockable(ctx, id, tr("Render Quality"))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            settings_ui(app, ui);
        });
    app.render_quality_open = open;
}
