//! Bundled CJK fallback font.
//!
//! egui's default fonts carry no CJK glyphs, so Chinese labels (and the
//! existing 工字钢 / 工20a / 槽20a designations) rendered as tofu boxes.  A
//! subset of **Noto Sans SC Regular** (SIL Open Font License 1.1, see
//! `assets/fonts/OFL.txt`) is registered as a *fallback* after egui's own
//! fonts in both the proportional and monospace families: Latin text and
//! numbers keep their current look; only glyphs missing from the egui fonts
//! (CJK, some math symbols) come from Noto.
//!
//! Subset coverage: ASCII, Latin-1, Greek, general punctuation, super/sub-
//! scripts, letter-like symbols, arrows, mathematical operators, box/shape
//! symbols, CJK punctuation, full-width forms, all GB 2312 characters and
//! every character used in the sources / string table
//! (`docs/i18n/make_font.py`).

use egui::{FontData, FontDefinitions, FontFamily};

/// Name of the font entry in egui's font definitions.
pub const CJK_FONT: &str = "noto-sans-sc-subset";

/// The subset font bytes.
pub static CJK_FONT_BYTES: &[u8] = include_bytes!("../../assets/fonts/NotoSansSC-Subset.otf");

/// egui's default fonts with the CJK fallback appended.
pub fn definitions() -> FontDefinitions {
    let mut fonts = FontDefinitions::default();
    fonts
        .font_data
        .insert(CJK_FONT.to_owned(), FontData::from_static(CJK_FONT_BYTES));
    for family in [FontFamily::Proportional, FontFamily::Monospace] {
        fonts
            .families
            .entry(family)
            .or_default()
            .push(CJK_FONT.to_owned());
    }
    fonts
}

/// Install the font definitions into `ctx`.
pub fn install(ctx: &egui::Context) {
    ctx.set_fonts(definitions());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cjk_font_is_a_fallback_in_both_families() {
        let defs = definitions();
        for family in [FontFamily::Proportional, FontFamily::Monospace] {
            let list = &defs.families[&family];
            assert_eq!(list.last().map(String::as_str), Some(CJK_FONT));
            assert!(list.len() > 1, "egui defaults must stay first");
        }
    }

    /// Lay out CJK and symbol text with the real font and check every glyph
    /// resolves (no replacement character), i.e. no tofu boxes.
    #[test]
    fn cjk_and_engineering_symbols_have_glyphs() {
        let ctx = egui::Context::default();
        install(&ctx);
        let _ = ctx.run(Default::default(), |_| {});
        let text = "工字钢 工20a 槽20a ∠100×10 σcon ≤ 0.75fpk ≥ φ ξ μ ° ² ³ · — … 施工阶段 倒拆分析 索力调整 荷载组合 徐变收缩 钢束特性值";
        ctx.fonts(|f| {
            for ch in text.chars() {
                if ch == ' ' {
                    continue;
                }
                for family in [FontFamily::Proportional, FontFamily::Monospace] {
                    let id = egui::FontId::new(14.0, family.clone());
                    assert!(f.has_glyph(&id, ch), "no glyph for {ch:?} in {family:?}");
                }
            }
        });
    }
}
