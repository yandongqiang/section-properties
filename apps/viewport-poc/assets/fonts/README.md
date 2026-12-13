# Bundled fonts

`NotoSansSC-Subset.otf` — subset of **Noto Sans SC Regular** (Noto Sans CJK,
`notofonts/noto-cjk`, `Sans/SubsetOTF/SC/NotoSansSC-Regular.otf`), © 2014-2021
Adobe (http://www.adobe.com/), licensed under the **SIL Open Font License 1.1**
(full text: `OFL.txt`).  The licence's Reserved Font Name is "Source"; the
subset keeps the original "Noto Sans SC" names (no RFN involved).

Subset: GB 2312 + Latin/Greek/math/arrow/box symbols + CJK punctuation +
full-width forms + every character used by the UI string table, no hinting,
no OpenType layout tables (egui does no shaping).  Rebuild with
`docs/i18n/make_font.py`.  Used by `apps/viewport-poc/src/ui/fonts.rs` as a
fallback after egui's default fonts.

`DejaVuSans-Symbols.ttf` — 14-glyph subset of **DejaVu Sans** (dejavu-fonts,
Bitstream Vera licence + public-domain additions; full licence text:
`DejaVu-LICENSE.txt`), covering the glyphs neither egui's fonts nor Noto
Sans SC carry: ✓ ✗ ✕ ✖ ▸ ∘ ↷ ⁶ ᵀ ₁ ₂ ₃ ₄ ₒ (✖, ↷ and ᵀ added in the 2026-12-11
polish round — they rendered as tofu boxes).  Subset with
`python3 -m fontTools.subset /usr/share/fonts/truetype/dejavu/DejaVuSans.ttf
--unicodes="U+2076,U+2081,U+2082,U+2083,U+2084,U+2092,U+2218,U+25B8,U+2713,U+2715,U+2717,U+1D40,U+2716,U+21B7"
--output-file=DejaVuSans-Symbols.ttf --no-hinting --desubroutinize`.
Registered as the last fallback in both families.
