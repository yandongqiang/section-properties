//! Minimal single-font PDF generator for analysis reports (P34).
//!
//! Produces a multi-page A4 document using the built-in Helvetica font
//! (no embedding needed).  The builder tracks the vertical cursor and
//! emits a new page when the content would overflow the bottom margin.

/// A4 page dimensions in PDF points (1 pt = 1/72 inch).
const PAGE_W: f64 = 595.0;
const PAGE_H: f64 = 842.0;
/// Margins in points.
const MARGIN: f64 = 50.0;
/// Default body font size.
const BODY_SIZE: f64 = 10.0;
/// Title font size.
const TITLE_SIZE: f64 = 16.0;
/// Heading font size.
const HEADING_SIZE: f64 = 12.0;
/// Line leading (vertical spacing) in points.
const LEADING: f64 = 14.0;

/// A simple multi-page PDF document builder.
pub(crate) struct PdfBuilder {
    /// Completed page content streams (each is a content-stream body).
    pages: Vec<String>,
    /// Current page content being built.
    current: String,
    /// Current Y position (top of next line), measured from top of page.
    y: f64,
}

impl PdfBuilder {
    pub(crate) fn new() -> Self {
        Self {
            pages: Vec::new(),
            current: String::new(),
            y: MARGIN,
        }
    }

    /// Add a line of text at the current position with the given font size.
    fn add_line_raw(&mut self, text: &str, size: f64) {
        if self.y + size > PAGE_H - MARGIN {
            self.new_page();
        }
        let y_from_bottom = PAGE_H - self.y - size;
        self.current
            .push_str(&format!("BT /F1 {size:.1} Tf {MARGIN:.1} {y_from_bottom:.1} Td ({}) Tj ET\n", escape(text)));
        self.y += LEADING;
    }

    /// Add a title line.
    pub(crate) fn title(&mut self, text: &str) {
        self.add_line_raw(text, TITLE_SIZE);
        self.y += 4.0;
    }

    /// Add a heading line.
    pub(crate) fn heading(&mut self, text: &str) {
        self.y += 4.0;
        self.add_line_raw(text, HEADING_SIZE);
        self.y += 2.0;
    }

    /// Add a body text line.
    pub(crate) fn text(&mut self, text: &str) {
        self.add_line_raw(text, BODY_SIZE);
    }

    /// Add a blank line (small vertical gap).
    pub(crate) fn gap(&mut self) {
        self.y += 6.0;
    }

    /// Add a horizontal rule (approximated with underscores).
    pub(crate) fn rule(&mut self) {
        self.text(&"_".repeat(70));
    }

    /// Finalise the current page and start a new one.
    fn new_page(&mut self) {
        if !self.current.is_empty() {
            let page = std::mem::take(&mut self.current);
            self.pages.push(page);
        }
        self.y = MARGIN;
    }

    /// Build the PDF document as a byte vector.
    pub(crate) fn build(mut self) -> Vec<u8> {
        if !self.current.is_empty() {
            let page = std::mem::take(&mut self.current);
            self.pages.push(page);
        }
        if self.pages.is_empty() {
            self.pages.push(String::new());
        }

        let n_pages = self.pages.len();
        // Object numbering:
        //   1 = Catalog
        //   2 = Pages
        //   3 = Font
        //   4..4+n_pages = Page objects
        //   4+n_pages..4+2*n_pages = Content stream objects
        let first_content = 4 + n_pages;
        let total_objects = 3 + 2 * n_pages;

        let mut buf = String::new();
        buf.push_str("%PDF-1.4\n%\u{e2}\u{e3}\u{cf}\u{d3}\n");

        let mut offsets: Vec<usize> = Vec::with_capacity(total_objects + 1);

        // Object 1: Catalog
        offsets.push(buf.len());
        buf.push_str("1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj\n");

        // Object 2: Pages
        offsets.push(buf.len());
        let kids: String = (0..n_pages)
            .map(|i| format!("{} 0 R ", 4 + i))
            .collect();
        buf.push_str(&format!(
            "2 0 obj\n<< /Type /Pages /Kids [{kids}] /Count {n_pages} >>\nendobj\n"
        ));

        // Object 3: Font (Helvetica)
        offsets.push(buf.len());
        buf.push_str(
            "3 0 obj\n<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>\nendobj\n"
        );

        // Page objects
        for i in 0..n_pages {
            offsets.push(buf.len());
            let content_obj = first_content + i;
            buf.push_str(&format!(
                "{} 0 obj\n<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {PAGE_W:.1} {PAGE_H:.1}] /Contents {content_obj} 0 R /Resources << /Font << /F1 3 0 R >> >> >>\nendobj\n",
                4 + i
            ));
        }

        // Content stream objects
        for (i, content) in self.pages.iter().enumerate() {
            offsets.push(buf.len());
            let obj_num = first_content + i;
            buf.push_str(&format!(
                "{obj_num} 0 obj\n<< /Length {} >>\nstream\n{content}endstream\nendobj\n",
                content.len()
            ));
        }

        // Cross-reference table
        let xref_offset = buf.len();
        buf.push_str(&format!("xref\n0 {}\n", total_objects + 1));
        buf.push_str("0000000000 65535 f \n");
        for &off in &offsets {
            buf.push_str(&format!("{off:010} 00000 n \n"));
        }

        // Trailer
        buf.push_str(&format!(
            "trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{xref_offset}\n%%EOF\n",
            total_objects + 1
        ));

        buf.into_bytes()
    }
}

/// Escape a text string for use inside a PDF literal string `(…)`.
///
/// Characters in the WinAnsiEncoding range 0x80–0xFF are emitted as PDF
/// octal escapes so they survive the literal-string encoding intact.
fn escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '(' | ')' | '\\' => {
                out.push('\\');
                out.push(ch);
            }
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 32 => {}
            c if (c as u32) <= 0xFF => {
                let b = c as u32;
                if b <= 126 {
                    out.push(c);
                } else {
                    out.push_str(&format!("\\{:03o}", b));
                }
            }
            _ => {}
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pdf_starts_with_header() {
        let mut b = PdfBuilder::new();
        b.title("Test");
        let pdf = b.build();
        let s = std::str::from_utf8(&pdf).unwrap();
        assert!(s.starts_with("%PDF-1.4"));
    }

    #[test]
    fn pdf_ends_with_eof() {
        let mut b = PdfBuilder::new();
        b.title("Test");
        let pdf = b.build();
        let s = std::str::from_utf8(&pdf).unwrap();
        assert!(s.ends_with("%%EOF\n"));
    }

    #[test]
    fn pdf_has_xref_table() {
        let mut b = PdfBuilder::new();
        b.title("Test");
        let pdf = b.build();
        let s = std::str::from_utf8(&pdf).unwrap();
        assert!(s.contains("xref"));
        assert!(s.contains("trailer"));
        assert!(s.contains("startxref"));
    }

    #[test]
    fn pdf_has_font_object() {
        let mut b = PdfBuilder::new();
        b.title("Test");
        let pdf = b.build();
        let s = std::str::from_utf8(&pdf).unwrap();
        assert!(s.contains("/BaseFont /Helvetica"));
    }

    #[test]
    fn pdf_has_at_least_one_page() {
        let mut b = PdfBuilder::new();
        b.title("Test");
        let pdf = b.build();
        let s = std::str::from_utf8(&pdf).unwrap();
        assert!(s.contains("/Type /Page"));
        assert!(s.contains("/Count 1"));
    }

    #[test]
    fn escape_handles_special_chars() {
        assert_eq!(escape("hello"), "hello");
        assert_eq!(escape("a(b)c"), "a\\(b\\)c");
        assert_eq!(escape("a\\b"), "a\\\\b");
    }

    #[test]
    fn escape_skips_non_ascii() {
        // Characters > 0xFF are skipped (not in WinAnsiEncoding).
        assert_eq!(escape("\u{03b8}"), "");
    }

    #[test]
    fn escape_winansi_octal() {
        // Characters 0x80-0xFF are emitted as octal escapes.
        let s = escape("caf\u{e9}");
        assert!(s.starts_with("caf"));
        assert!(s.contains("\\351"), "e9 should be \\351: got {s}");
    }

    #[test]
    fn multi_page_document() {
        let mut b = PdfBuilder::new();
        b.title("Title");
        for _ in 0..100 {
            b.text("Line of content that fills the page");
        }
        let pdf = b.build();
        let s = std::str::from_utf8(&pdf).unwrap();
        // 100 lines at 14pt leading > 742pt usable height => multiple pages.
        assert!(s.contains("/Count 2") || s.contains("/Count 3") || s.contains("/Count 4"));
    }
}
