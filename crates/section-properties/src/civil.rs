//! Civil NX section layer (moved from the `viewport-poc` app in the
//! crate-restructure round, 2026-12).
//!
//! * [`shapes`] — Civil NX *Section* definitions: DB / User / Value / PSC /
//!   tapered shapes, their crate geometry, torsion estimates and computed
//!   member-axis values.
//! * [`section_def`] — the *Section* work module's standard shapes (mm input)
//!   and their property / warping computation.
//! * [`solid`] — extrusion outline (outer + holes) of a shape for 3-D
//!   rendering of real section solids.
//!
//! Everything here is GUI-free and language-free: user-facing validation
//! failures are returned as [`CivilError`] (an English message template key
//! plus pre-formatted parameters), and the application layer translates
//! them.  Numbers never depend on the UI language.

pub mod section_def;
pub mod shapes;
pub mod solid;

/// A validation / computation failure from the civil section layer.
///
/// This crate carries no UI-language dependency (repo-split decouple,
/// 2026-12): instead of a pre-translated string, an error carries
///
/// * `key` — the English message template, with `{}` placeholders in
///   parameter order (empty for plain, untranslatable messages),
/// * `params` — the substitution values, pre-formatted exactly as they
///   appear in the English rendering (units and precision included), and
/// * `message` — the rendered English text ([`Display`](std::fmt::Display)).
///
/// The application layer looks `key` up in its own translation table and
/// substitutes `params` into the translated template; unknown or empty
/// keys fall back to `message`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CivilError {
    key: &'static str,
    params: Vec<String>,
    message: String,
}

impl CivilError {
    /// A translatable error: English template `key` with `{}` placeholders
    /// filled, in order, by the pre-formatted `params`.
    pub fn keyed(key: &'static str, params: Vec<String>) -> Self {
        let message = render_template(key, &params);
        CivilError {
            key,
            params,
            message,
        }
    }

    /// A plain English message with no translation key (the message was
    /// English-only before the decouple and stays so).
    pub fn plain(message: impl Into<String>) -> Self {
        CivilError {
            key: "",
            params: Vec::new(),
            message: message.into(),
        }
    }

    /// English message template with `{}` placeholders; empty when this
    /// error is not translatable.
    pub fn key(&self) -> &'static str {
        self.key
    }

    /// Pre-formatted substitution values, in placeholder order.
    pub fn params(&self) -> &[String] {
        &self.params
    }

    /// The rendered English message.
    pub fn message(&self) -> &str {
        &self.message
    }
}

/// Substitute `params` into the `{}` placeholders of `template`, in order.
/// Extra placeholders / parameters are left / ignored respectively; the
/// constructors in this crate always pass matching counts.
fn render_template(template: &str, params: &[String]) -> String {
    let mut out = String::with_capacity(template.len());
    let mut rest = template;
    for p in params {
        match rest.find("{}") {
            Some(i) => {
                out.push_str(&rest[..i]);
                out.push_str(p);
                rest = &rest[i + 2..];
            }
            None => break,
        }
    }
    out.push_str(rest);
    out
}

impl std::fmt::Display for CivilError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for CivilError {}

impl From<&str> for CivilError {
    fn from(message: &str) -> Self {
        CivilError::plain(message)
    }
}

impl From<String> for CivilError {
    fn from(message: String) -> Self {
        CivilError::plain(message)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keyed_error_renders_english_and_keeps_params() {
        let e = CivilError::keyed(
            "wall thickness ({} mm) must be less than the radius ({} mm)",
            vec!["30.000".into(), "25.000".into()],
        );
        assert_eq!(
            e.message(),
            "wall thickness (30.000 mm) must be less than the radius (25.000 mm)"
        );
        assert_eq!(e.to_string(), e.message());
        assert_eq!(e.params(), ["30.000", "25.000"]);
        assert!(!e.key().is_empty());
    }

    #[test]
    fn plain_error_has_no_key() {
        let e: CivilError = "no geometry".into();
        assert_eq!(e.key(), "");
        assert!(e.params().is_empty());
        assert_eq!(e.message(), "no geometry");
    }
}
