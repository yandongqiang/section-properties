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
