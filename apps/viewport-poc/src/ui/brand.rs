//! Brand logo display (2026-12-21): the horizontal APUS 雨燕 lockup
//! embedded in `crate::app_icon`, shown on the start page and in the
//! About dialog.  The texture is uploaded once and cached in egui
//! temp memory; if the embedded PNG ever fails to decode the callers
//! fall back to their text title.

use egui;

/// Cached logo texture, uploaded on first use.
fn logo_texture(ctx: &egui::Context) -> Option<egui::TextureHandle> {
    let id = egui::Id::unique("apus_brand_logo");
    if let Some(tex) = ctx.data(|d| d.get_temp::<egui::TextureHandle>(id)) {
        return Some(tex);
    }
    let (w, h, rgba) = crate::app_icon::logo_rgba()?;
    let pixels: Vec<egui::Color32> = rgba
        .chunks_exact(4)
        .map(|c| egui::Color32::from_rgba_unmultiplied(c[0], c[1], c[2], c[3]))
        .collect();
    let tex = ctx.load_texture(
        "apus_brand_logo",
        egui::ColorImage::new([*w as usize, *h as usize], pixels),
        egui::TextureOptions::LINEAR,
    );
    ctx.data_mut(|d| d.insert_temp(id, tex.clone()));
    Some(tex)
}

/// Draw the logo lockup scaled to `height` points (aspect kept),
/// with slightly rounded corners — it is a navy banner, so it reads
/// as a brand plate on both light and dark themes.  Returns false
/// when the artwork is unavailable (caller draws its text title).
pub fn logo(ui: &mut egui::Ui, height: f32) -> bool {
    let Some(tex) = logo_texture(ui.ctx()) else {
        return false;
    };
    let aspect = tex.aspect_ratio();
    let size = egui::vec2(height * aspect, height);
    ui.add(
        egui::Image::new((tex.id(), size))
            .corner_radius(egui::CornerRadius::same(6))
            .sense(egui::Sense::hover()),
    )
    .on_hover_text("APUS 雨燕");
    true
}
