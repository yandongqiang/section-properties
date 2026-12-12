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
//! A second tiny fallback, **DejaVu Sans Symbols** (2.8 kB, DejaVu licence —
//! see `assets/fonts/DejaVu-LICENSE.txt`), covers the handful of glyphs
//! that neither egui's fonts nor Noto Sans SC carry: ✓ ✗ ✕ ✖ ▸ ∘ ↷ ⁶ ᵀ ₁₂₃₄ ₒ.
//! Without it, "Current ✓" in the Analysis panel rendered as a tofu box
//! (screenshot ZH-06, 2026-12-10).
//!
//! Subset coverage: ASCII, Latin-1, Greek, general punctuation, super/sub-
//! scripts, letter-like symbols, arrows, mathematical operators, box/shape
//! symbols, CJK punctuation, full-width forms, all GB 2312 characters and
//! every character used in the sources / string table
//! (`docs/i18n/make_font.py`).

use egui::{FontData, FontDefinitions, FontFamily};

/// Name of the font entry in egui's font definitions.
pub const CJK_FONT: &str = "noto-sans-sc-subset";

/// Name of the symbol font entry in egui's font definitions.
pub const SYMBOL_FONT: &str = "dejavu-sans-symbols";

/// The subset font bytes.
pub static CJK_FONT_BYTES: &[u8] = include_bytes!("../../assets/fonts/NotoSansSC-Subset.otf");

/// The symbol font bytes (DejaVu Sans subset: ✓ ✗ ✕ ✖ ▸ ∘ ↷ ⁶ ᵀ ₁₂₃₄ ₒ).
pub static SYMBOL_FONT_BYTES: &[u8] = include_bytes!("../../assets/fonts/DejaVuSans-Symbols.ttf");

/// egui's default fonts with the CJK and symbol fallbacks appended.
pub fn definitions() -> FontDefinitions {
    let mut fonts = FontDefinitions::default();
    fonts.font_data.insert(
        CJK_FONT.to_owned(),
        std::sync::Arc::new(FontData::from_static(CJK_FONT_BYTES)),
    );
    fonts.font_data.insert(
        SYMBOL_FONT.to_owned(),
        std::sync::Arc::new(FontData::from_static(SYMBOL_FONT_BYTES)),
    );
    for family in [FontFamily::Proportional, FontFamily::Monospace] {
        let list = fonts.families.entry(family).or_default();
        list.push(CJK_FONT.to_owned());
        list.push(SYMBOL_FONT.to_owned());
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

    /// Source trees / files (relative to the workspace root) that lived in
    /// the app before the crate-restructure round — the same set of strings
    /// this test covered before the split.
    const SCANNED_CRATE_DIRS: &[&str] = &[
        "crates/nx-i18n/src",
        "crates/section-properties/src/civil",
        "crates/design-codes/src",
        "crates/structural-model/src",
    ];

    #[test]
    fn cjk_font_is_a_fallback_in_both_families() {
        let defs = definitions();
        for family in [FontFamily::Proportional, FontFamily::Monospace] {
            let list = &defs.families[&family];
            assert_eq!(list.last().map(String::as_str), Some(SYMBOL_FONT));
            assert!(list.len() > 2, "egui defaults + CJK must stay first");
        }
    }

    /// Lay out CJK and symbol text with the real font and check every glyph
    /// resolves (no replacement character), i.e. no tofu boxes.
    #[test]
    fn cjk_and_engineering_symbols_have_glyphs() {
        let ctx = egui::Context::default();
        install(&ctx);
        crate::ui::discard_output(ctx.run_ui(Default::default(), |_| {}));
        let text = "工字钢 工20a 槽20a ∠100×10 σcon ≤ 0.75fpk ≥ φ ξ μ ° ² ³ · — … 施工阶段 倒拆分析 索力调整 荷载组合 徐变收缩 钢束特性值 ✓ ✗ ✕ ✖ ⁶ m⁶ LDLᵀ";
        ctx.fonts_mut(|f| {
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

    /// Every non-ASCII character in any string literal of the app (UI
    /// text, translation table, `\u{…}` escapes) has a glyph in the
    /// installed fonts — the dialog sweep found ✖ and ᵀ drawn as tofu boxes
    /// (polish round, item 8).  Naive literal scan: good enough for this
    /// code base (no raw strings with non-ASCII text).
    #[test]
    fn every_string_literal_character_has_a_glyph() {
        fn rs_files(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
            for e in std::fs::read_dir(dir).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() {
                    rs_files(&p, out);
                } else if p.extension().is_some_and(|x| x == "rs") {
                    out.push(p);
                }
            }
        }
        fn literal_chars(line: &str, out: &mut Vec<char>) {
            let mut it = line.chars().peekable();
            let mut inside = false;
            while let Some(c) = it.next() {
                if !inside {
                    if c == '"' {
                        inside = true;
                    } else if c == '\'' {
                        // Skip char literals ('"', '\'' …).
                        let mut k = 0;
                        while let Some(&n) = it.peek() {
                            it.next();
                            k += 1;
                            if (n == '\'' && k > 1) || k > 12 {
                                break;
                            }
                        }
                    }
                    continue;
                }
                match c {
                    '"' => inside = false,
                    '\\' => {
                        if it.peek() == Some(&'u') {
                            it.next();
                            let hex: String =
                                it.by_ref().skip(1).take_while(|&h| h != '}').collect();
                            if let Some(ch) =
                                u32::from_str_radix(&hex, 16).ok().and_then(char::from_u32)
                            {
                                out.push(ch);
                            }
                        } else {
                            it.next();
                        }
                    }
                    _ => out.push(c),
                }
            }
        }
        let mut files = Vec::new();
        // The GUI's own sources plus the GUI-free crates whose strings it
        // displays (crate-restructure round: model / codes / i18n / the
        // section layer moved out of the app).
        let app = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        rs_files(&app.join("src"), &mut files);
        for dir in SCANNED_CRATE_DIRS {
            let d = app.join("../..").join(dir);
            if d.is_dir() {
                rs_files(&d, &mut files);
            } else if d.is_file() {
                files.push(d);
            }
        }
        let mut chars = std::collections::BTreeMap::<char, String>::new();
        for f in &files {
            for (n, line) in std::fs::read_to_string(f).unwrap().lines().enumerate() {
                if line.trim_start().starts_with("//") {
                    continue;
                }
                let mut cs = Vec::new();
                literal_chars(line, &mut cs);
                for c in cs {
                    if !c.is_ascii() && !matches!(c, '\u{200b}' | '\u{fe0f}') {
                        chars
                            .entry(c)
                            .or_insert_with(|| format!("{}:{}", f.display(), n + 1));
                    }
                }
            }
        }
        assert!(chars.len() > 500, "scan found {} characters", chars.len());
        let ctx = egui::Context::default();
        install(&ctx);
        crate::ui::discard_output(ctx.run_ui(Default::default(), |_| {}));
        let missing: Vec<String> = ctx.fonts_mut(|f| {
            let id = egui::FontId::proportional(14.0);
            chars
                .iter()
                .filter(|(c, _)| !f.has_glyph(&id, **c))
                .map(|(c, at)| format!("{c:?} U+{:04X} ({at})", *c as u32))
                .collect()
        });
        assert!(missing.is_empty(), "no glyph (tofu) for: {missing:#?}");
    }
}
