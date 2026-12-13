//! UI language (中文 / English) and the string table.
//!
//! The UI is written in English; Chinese comes from a lookup table keyed by
//! the exact English text (`zh_table.rs`, generated from the sources by
//! `docs/i18n/` tooling and hand-reviewed).  Two entry points:
//!
//! * [`tr`] — a plain UI string.  Unknown keys fall back to the English
//!   text, so a missing translation never hides a label.
//! * [`trf!`] — a `format!` template with its Chinese twin
//!   written inline: `trf!("Mode {} T = {:.4} s", "振型 {} T = {:.4} s", m, t)`.
//!   Both templates are checked by the compiler against the same arguments.
//!
//! The language is a process-wide setting (one UI per process): it is set
//! once from the app settings at start-up and changed live by the
//! *Language* command; nothing in a project file depends on it.  The model
//! layer and the tests run in English unless they switch it explicitly.

use std::collections::HashMap;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU8, Ordering};

mod zh_table;

/// UI language.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Lang {
    #[default]
    En,
    Zh,
}

impl Lang {
    /// Settings-file code (`"en"` / `"zh"`).
    pub const fn code(self) -> &'static str {
        match self {
            Lang::En => "en",
            Lang::Zh => "zh",
        }
    }

    /// Parse a settings-file code; anything unknown → `None`.
    pub fn from_code(code: &str) -> Option<Self> {
        match code {
            "en" | "en-US" | "en_US" => Some(Lang::En),
            "zh" | "zh-CN" | "zh_CN" | "zh-Hans" => Some(Lang::Zh),
            _ => None,
        }
    }

    /// Name of the language in itself (shown in the language switch).
    pub const fn native_name(self) -> &'static str {
        match self {
            Lang::En => "English",
            Lang::Zh => "中文",
        }
    }

    pub const fn other(self) -> Self {
        match self {
            Lang::En => Lang::Zh,
            Lang::Zh => Lang::En,
        }
    }
}

static LANG: AtomicU8 = AtomicU8::new(0);

/// Current UI language.
pub fn lang() -> Lang {
    match LANG.load(Ordering::Relaxed) {
        1 => Lang::Zh,
        _ => Lang::En,
    }
}

/// `true` when the UI is Chinese.
#[inline]
pub fn is_zh() -> bool {
    LANG.load(Ordering::Relaxed) == 1
}

/// Switch the UI language (takes effect on the next frame).
pub fn set_lang(lang: Lang) {
    LANG.store(
        match lang {
            Lang::En => 0,
            Lang::Zh => 1,
        },
        Ordering::Relaxed,
    );
}

fn table() -> &'static HashMap<&'static str, &'static str> {
    static MAP: OnceLock<HashMap<&'static str, &'static str>> = OnceLock::new();
    MAP.get_or_init(|| zh_table::ZH.iter().copied().collect())
}

/// Translate a UI string into the current language (English passes
/// through; unknown keys fall back to English).
#[inline]
pub fn tr(en: &str) -> &str {
    if is_zh() { zh(en).unwrap_or(en) } else { en }
}

/// Translation of a **table cell**: value tokens such as `linear`, `taut`,
/// `yes`, enum labels or `BEAM` are translated; cells containing an ASCII
/// digit (numbers, IDs, "CS1 …", user names with numbers) pass through.
pub fn tr_cell(cell: &str) -> &str {
    if cell.bytes().any(|b| b.is_ascii_digit()) {
        cell
    } else {
        tr(cell)
    }
}

/// Owned variant of [`tr`] for `String` labels.
pub fn tr_string(en: impl AsRef<str>) -> String {
    tr(en.as_ref()).to_string()
}

/// Translation for any string-ish label value (`&str`, `&&str`, `String`,
/// `&String`) — used where a label arrives in a variable rather than as a
/// literal.  Non-matching text (numbers, user names) passes through.
pub trait Tr {
    type Out;
    fn translated(self) -> Self::Out;
}

impl<'a> Tr for &'a str {
    type Out = &'a str;
    fn translated(self) -> &'a str {
        tr(self)
    }
}

impl<'b> Tr for &'_ &'b str {
    type Out = &'b str;
    fn translated(self) -> &'b str {
        tr(self)
    }
}

impl<'a> Tr for &'a String {
    type Out = &'a str;
    fn translated(self) -> &'a str {
        tr(self.as_str())
    }
}

impl Tr for String {
    type Out = String;
    fn translated(self) -> String {
        match is_zh().then(|| zh(&self)).flatten() {
            Some(z) => z.to_string(),
            None => self,
        }
    }
}

/// Already-styled text passes through unchanged (its string was translated
/// where it was built, e.g. by `theme::small`).
#[cfg(feature = "egui")]
impl Tr for egui::RichText {
    type Out = egui::RichText;
    fn translated(self) -> egui::RichText {
        self
    }
}

#[cfg(feature = "egui")]
impl Tr for egui::WidgetText {
    type Out = egui::WidgetText;
    fn translated(self) -> egui::WidgetText {
        self
    }
}

/// [`Tr::translated`] as a function: `ui.label(trs(item.label))`.
#[inline]
pub fn trs<T: Tr>(text: T) -> T::Out {
    text.translated()
}

/// The Chinese entry for `en`, if the table has one.
pub fn zh(en: &str) -> Option<&'static str> {
    table().get(en).copied()
}

/// Number of entries in the Chinese table.
pub fn table_len() -> usize {
    zh_table::ZH.len()
}

/// `format!` with an inline Chinese template; see the module docs.
#[macro_export]
macro_rules! trf {
    ($en:literal, $zh:literal $(,)?) => {
        if $crate::is_zh() { format!($zh) } else { format!($en) }
    };
    ($en:literal, $zh:literal, $($arg:tt)+) => {
        if $crate::is_zh() { format!($zh, $($arg)+) } else { format!($en, $($arg)+) }
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The language is process-global; tests that flip it hold this lock.
    pub(crate) static LANG_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    #[test]
    fn codes_round_trip() {
        for l in [Lang::En, Lang::Zh] {
            assert_eq!(Lang::from_code(l.code()), Some(l));
        }
        assert_eq!(Lang::from_code("fr"), None);
    }

    #[test]
    fn table_has_no_duplicate_or_empty_keys() {
        let mut seen = std::collections::HashSet::new();
        for (en, zh) in zh_table::ZH {
            assert!(!en.is_empty() && !zh.is_empty(), "empty entry {en:?}");
            assert!(seen.insert(*en), "duplicate key {en:?}");
        }
    }

    /// GUI optimisation round (item 5): raw model values shown in tables /
    /// widgets have Chinese entries, and `tr_cell` leaves numeric cells alone.
    #[test]
    fn value_tokens_are_translated_and_numbers_pass_through() {
        let _g = LANG_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_lang(Lang::Zh);
        for v in [
            "linear",
            "estimate",
            "exact",
            "Both",
            "Forward",
            "Backward",
            "Del",
            "BEAM",
            "taut",
            "slack",
            "yes",
            "no",
            "auto",
            "OK",
            "sym.",
            "converged",
            "not converged",
        ] {
            assert_ne!(tr(v), v, "{v} has no Chinese entry");
            assert_eq!(tr_cell(v), tr(v));
        }
        assert_eq!(tr_cell("CS1 segment"), "CS1 segment");
        assert_eq!(tr_cell("3.4417e6"), "3.4417e6");
        set_lang(Lang::En);
        assert_eq!(tr_cell("linear"), "linear");
    }

    #[test]
    fn tr_falls_back_to_english() {
        let _g = LANG_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_lang(Lang::Zh);
        assert_eq!(tr("__no such key__"), "__no such key__");
        if let Some((en, zh)) = zh_table::ZH.first() {
            assert_eq!(tr(en), *zh);
        }
        let s = trf!("{} item(s)", "{} 项", 3);
        assert_eq!(s, "3 项");
        set_lang(Lang::En);
        assert_eq!(trf!("{} item(s)", "{} 项", 3), "3 item(s)");
        if let Some((en, _)) = zh_table::ZH.first() {
            assert_eq!(tr(en), *en);
        }
    }

    /// Placeholders of every table entry must match (the table also feeds
    /// labels that callers later pass through `format!`-like helpers).
    #[test]
    fn table_entries_keep_placeholders() {
        fn ph(s: &str) -> Vec<String> {
            let mut out = Vec::new();
            let b: Vec<char> = s.chars().collect();
            let mut i = 0;
            while i < b.len() {
                if b[i] == '{'
                    && let Some(j) = b[i..].iter().position(|&c| c == '}')
                {
                    out.push(b[i..=i + j].iter().collect());
                    i += j + 1;
                    continue;
                }
                i += 1;
            }
            out
        }
        for (en, zh) in zh_table::ZH {
            assert_eq!(ph(en), ph(zh), "placeholder mismatch for {en:?}");
        }
    }
}
