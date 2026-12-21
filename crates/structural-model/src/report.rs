//! Report / drawing output core (PP3a, 2026-12), GUI-free:
//!
//! * **Calculation report** （计算书）: one unified template — cover,
//!   model summary, loads, analysis results, design-check summary —
//!   rendered as Markdown and as a self-contained HTML page (print to
//!   PDF from the browser; no .docx and no new dependency, scope
//!   decision 5).  Captured viewport PNGs are embedded as base64
//!   `data:` URIs in the HTML; the Markdown references relative image
//!   files written next to it (`<stem>_images/figN.png`), because a
//!   base64 blob would make the .md unreadable in an editor — the GUI
//!   writes both forms in one go and says so.  Per-code design detail
//!   reuses each design module's existing `report_markdown` text
//!   verbatim (demoted one heading level in Markdown, converted by a
//!   small line-based Markdown→HTML pass for the HTML form).
//! * **Drawing atlas** （批量出图图集）: the plan (multi-case ×
//!   multi-view file naming) and the album page.  Per scope decision
//!   5 the frame / title block live only in the HTML album (CSS
//!   border + title-block table + contents, print-friendly); the PNGs
//!   themselves stay clean.  Reinforcement section DXF is PP3b.
//!
//! Settings persist per project in
//! [`crate::views::ProjectViews::report`] (not written at defaults);
//! every numeric field is GUI-editable with a code default here.

use serde::{Deserialize, Serialize};

use crate::capture::sanitize_filename;

// ── Settings (persisted) ─────────────────────────────────────────────

/// Which report sections are generated.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ReportSections {
    pub cover: bool,
    pub toc: bool,
    pub model: bool,
    pub loads: bool,
    pub analysis: bool,
    pub design: bool,
    pub images: bool,
}

impl Default for ReportSections {
    fn default() -> Self {
        Self {
            cover: true,
            toc: true,
            model: true,
            loads: true,
            analysis: true,
            design: true,
            images: true,
        }
    }
}

/// Drawing-atlas options.  View order is front / top / side / iso
/// (the capture preset order).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AtlasSettings {
    /// Title-block project name; empty = the project name.
    pub project: String,
    /// Title-block scale text (free text, e.g. `1:100` / `NTS`).
    pub scale_text: String,
    pub drawn_by: String,
    pub checked_by: String,
    pub views: [bool; 4],
    /// Include every solved load case.
    pub include_cases: bool,
    /// Include every solved load combination.
    pub include_combos: bool,
    /// Frame （图框） around each drawing in the HTML album.
    pub frame: bool,
    /// Title block （标题栏） under each drawing in the HTML album.
    pub title_block: bool,
    /// Safety cap on the number of drawings in one batch.
    pub max_drawings: u32,
}

impl Default for AtlasSettings {
    fn default() -> Self {
        Self {
            project: String::new(),
            scale_text: "NTS".into(),
            drawn_by: String::new(),
            checked_by: String::new(),
            views: [false, false, false, true],
            include_cases: true,
            include_combos: true,
            frame: true,
            title_block: true,
            max_drawings: 48,
        }
    }
}

/// Report / atlas settings, persisted per project.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ReportSettings {
    /// Report title; empty = `<project> 计算书`.
    pub title: String,
    pub author: String,
    /// Project name on the cover; empty = the project name.
    pub project: String,
    pub sections: ReportSections,
    /// Embed each design module's full `report_markdown` detail
    /// (off = summary table only).
    pub design_detail: bool,
    /// Capture viewport views into the report (front/top/side/iso).
    pub image_views: [bool; 4],
    pub atlas: AtlasSettings,
    /// Auto-capture viewport views into the report (async capture job;
    /// failure never blocks the text report).  Off = text only, or
    /// embed an existing PNG folder from the dialog.
    pub auto_capture_images: bool,
    /// HTML print paper.
    pub paper: PaperSize,
    /// HTML print margin (mm).
    pub margin_mm: f64,
    /// Reinforcement section DXF settings (PP3b).
    #[serde(
        default,
        skip_serializing_if = "crate::rebar_drawing::RebarDrawingSettings::is_default"
    )]
    pub rebar: crate::rebar_drawing::RebarDrawingSettings,
}

/// HTML print paper size (scope decision 4: A4 default).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PaperSize {
    #[default]
    A4,
    A3,
    Letter,
}

impl PaperSize {
    pub const ALL: [PaperSize; 3] = [PaperSize::A4, PaperSize::A3, PaperSize::Letter];
    pub const fn label(self) -> &'static str {
        match self {
            PaperSize::A4 => "A4",
            PaperSize::A3 => "A3",
            PaperSize::Letter => "Letter",
        }
    }
    pub const fn css(self) -> &'static str {
        match self {
            PaperSize::A4 => "A4",
            PaperSize::A3 => "A3",
            PaperSize::Letter => "letter",
        }
    }
}

impl Default for ReportSettings {
    fn default() -> Self {
        Self {
            title: String::new(),
            author: String::new(),
            project: String::new(),
            sections: ReportSections::default(),
            design_detail: true,
            image_views: [false, false, false, true],
            atlas: AtlasSettings::default(),
            auto_capture_images: true,
            paper: PaperSize::A4,
            margin_mm: 18.0,
            rebar: crate::rebar_drawing::RebarDrawingSettings::default(),
        }
    }
}

impl ReportSettings {
    pub fn is_default(&self) -> bool {
        self == &Self::default()
    }

    /// Clamp hand-edited values: atlas cap 1–512, print margin
    /// 5–50 mm (non-finite falls back to the default).
    pub fn sanitized(mut self) -> Self {
        self.atlas.max_drawings = self.atlas.max_drawings.clamp(1, 512);
        if !self.margin_mm.is_finite() {
            self.margin_mm = Self::default().margin_mm;
        }
        self.margin_mm = self.margin_mm.clamp(5.0, 50.0);
        self.rebar = self.rebar.clone().sanitized();
        self
    }
}

// ── Calculation report ───────────────────────────────────────────────

/// Model counts for the summary section (GUI gathers them).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ModelSummary {
    pub nodes: usize,
    pub members: usize,
    pub plates: usize,
    pub solids: usize,
    pub sections: usize,
    pub materials: usize,
    pub load_cases: usize,
    pub combinations: usize,
}

/// One load case / combination line.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadLine {
    pub name: String,
    /// `Case` / `Combination` (already localised by the caller).
    pub kind: String,
    pub detail: String,
}

/// One solved-result summary line.
#[derive(Debug, Clone, PartialEq)]
pub struct AnalysisLine {
    pub name: String,
    /// Max |translation| over all nodes, mm.
    pub max_disp_mm: f64,
    /// Node id of the maximum (0 = unknown).
    pub max_disp_node: u32,
    /// Max |reaction force| component, kN.
    pub max_reaction_kn: f64,
}

/// One design module's outcome for the summary table (+ detail).
#[derive(Debug, Clone, PartialEq)]
pub struct DesignLine {
    /// Module label, e.g. `RC design (GB 50010)`.
    pub name: String,
    pub checked: usize,
    pub ng: usize,
    pub skipped: usize,
    /// Wall time of the recompute at generation (ms), reported so a
    /// slow module is visible instead of a silent hang.
    pub elapsed_ms: u64,
    /// The module's own `report_markdown` (when detail is on).
    pub detail_md: Option<String>,
}

/// A captured viewport image for the report.
#[derive(Debug, Clone, PartialEq)]
pub struct ReportImage {
    pub caption: String,
    /// File name written next to the Markdown (`fig1-iso.png`).
    pub file_name: String,
    pub png: Vec<u8>,
}

/// Everything the report generator needs (GUI gathers it; the date is
/// passed in so this module needs no clock).
#[derive(Debug, Clone, PartialEq)]
pub struct ReportInput {
    pub settings: ReportSettings,
    pub project_name: String,
    pub date: String,
    pub model: ModelSummary,
    pub loads: Vec<LoadLine>,
    pub analysis: Vec<AnalysisLine>,
    pub design: Vec<DesignLine>,
    /// Design modules not included, with the reason （未配置 / 无结果 /
    /// 重算失败） — listed in the report, never silently dropped.
    pub skipped_modules: Vec<(String, String)>,
    pub images: Vec<ReportImage>,
}

impl ReportInput {
    pub fn title(&self) -> String {
        let t = self.settings.title.trim();
        if t.is_empty() {
            format!("{} 计算书 / Calculation Report", self.project_name)
        } else {
            t.to_string()
        }
    }
    pub fn project_label(&self) -> String {
        let p = self.settings.project.trim();
        if p.is_empty() {
            self.project_name.clone()
        } else {
            p.to_string()
        }
    }
    /// Total NG members across every design module in the report.
    pub fn total_ng(&self) -> usize {
        self.design.iter().map(|d| d.ng).sum()
    }
    pub fn total_checked(&self) -> usize {
        self.design.iter().map(|d| d.checked).sum()
    }
}

/// Table-of-contents entries in section order (mirrors the toggles).
fn toc_entries(input: &ReportInput) -> Vec<String> {
    let sec = input.settings.sections;
    let mut v = Vec::new();
    if sec.model {
        v.push("模型概要 Model summary".into());
    }
    if sec.loads {
        v.push("荷载与组合 Loads and combinations".into());
    }
    if sec.analysis {
        v.push("分析概要 Analysis summary".into());
    }
    if sec.design {
        v.push("设计验算汇总 Design check summary".into());
        if input.settings.design_detail {
            for d in &input.design {
                if d.detail_md.is_some() {
                    v.push(format!("　{} — 明细 Detail", d.name));
                }
            }
        }
    }
    if sec.images && !input.images.is_empty() {
        v.push("模型与结果图 Figures".into());
    }
    v
}

fn md_cell(s: &str) -> String {
    s.replace('|', "\\|").replace('\n', " ")
}

/// Demote every ATX heading in `md` by two levels (for embedding a
/// design module's report under the report's design section: the
/// module title `#` lands below the `### <module> — 明细` heading).
fn demote_headings(md: &str) -> String {
    let mut out = String::with_capacity(md.len() + 64);
    for line in md.lines() {
        if line.starts_with('#') {
            out.push_str("##");
        }
        out.push_str(line);
        out.push('\n');
    }
    out
}

/// The unified calculation report as Markdown.  `image_dir` is the
/// relative folder the GUI writes the PNGs into (`<stem>_images`).
pub fn report_markdown(input: &ReportInput, image_dir: &str) -> String {
    let s = &input.settings;
    let sec = s.sections;
    let mut out = String::new();
    let mut n = 0usize;
    let mut heading = |out: &mut String, zh_en: &str| {
        n += 1;
        out.push_str(&format!("\n## {n} {zh_en}\n\n"));
    };
    if sec.cover {
        out.push_str(&format!("# {}\n\n", input.title()));
        out.push_str(&format!(
            "| 项目 Project | {} |\n|---|---|\n",
            md_cell(&input.project_label())
        ));
        if !s.author.trim().is_empty() {
            out.push_str(&format!("| 编制 Author | {} |\n", md_cell(s.author.trim())));
        }
        out.push_str(&format!("| 日期 Date | {} |\n", md_cell(&input.date)));
        out.push_str("| 软件 Software | 雨燕 Apus |\n\n");
        out.push_str(
            "> 本计算书由雨燕 Apus 自动生成；设计验算中标注 partial 的系数\
             需对照规范原文复核。Generated by Apus; coefficients marked \
             partial must be re-checked against the printed standard.\n",
        );
    } else {
        out.push_str(&format!("# {}\n", input.title()));
    }
    if sec.toc {
        out.push_str("\n## 目录 Contents\n\n");
        for (i, e) in toc_entries(input).iter().enumerate() {
            out.push_str(&format!("{}. {}\n", i + 1, e.trim()));
        }
    }
    if sec.model {
        heading(&mut out, "模型概要 Model summary");
        let m = &input.model;
        out.push_str("| 项目 Item | 数量 Count |\n|---|---:|\n");
        for (label, v) in [
            ("节点 Nodes", m.nodes),
            ("杆件 Members", m.members),
            ("板 Plates", m.plates),
            ("实体 Solids", m.solids),
            ("截面 Sections", m.sections),
            ("材料 Materials", m.materials),
            ("荷载工况 Load cases", m.load_cases),
            ("荷载组合 Load combinations", m.combinations),
        ] {
            out.push_str(&format!("| {label} | {v} |\n"));
        }
    }
    if sec.loads {
        heading(&mut out, "荷载与组合 Loads and combinations");
        if input.loads.is_empty() {
            out.push_str("（无荷载工况 / no load cases）\n");
        } else {
            out.push_str("| 名称 Name | 类型 Kind | 说明 Detail |\n|---|---|---|\n");
            for l in &input.loads {
                out.push_str(&format!(
                    "| {} | {} | {} |\n",
                    md_cell(&l.name),
                    md_cell(&l.kind),
                    md_cell(&l.detail)
                ));
            }
        }
    }
    if sec.analysis {
        heading(&mut out, "分析概要 Analysis summary");
        if input.analysis.is_empty() {
            out.push_str("（尚未运行分析 / analysis not run yet）\n");
        } else {
            out.push_str(
                "| 工况/组合 Case/Combination | 最大位移 Max disp. (mm) | 节点 Node | \
                 最大反力分量 Max reaction (kN) |\n|---|---:|---:|---:|\n",
            );
            for a in &input.analysis {
                out.push_str(&format!(
                    "| {} | {:.3} | {} | {:.2} |\n",
                    md_cell(&a.name),
                    a.max_disp_mm,
                    if a.max_disp_node == 0 {
                        "—".to_string()
                    } else {
                        a.max_disp_node.to_string()
                    },
                    a.max_reaction_kn
                ));
            }
        }
    }
    if sec.design {
        heading(&mut out, "设计验算汇总 Design check summary");
        if input.design.is_empty() {
            out.push_str(
                "（无已配置的设计验算模块纳入本计算书 / no configured \
                 design module was included）\n",
            );
        } else {
            out.push_str(
                "| 验算模块 Module | 验算构件 Checked | NG | 跳过 Skipped | \
                 重算耗时 Recompute (ms) | 结论 Result |\n\
                 |---|---:|---:|---:|---:|---|\n",
            );
            for d in &input.design {
                out.push_str(&format!(
                    "| {} | {} | {} | {} | {} | {} |\n",
                    md_cell(&d.name),
                    d.checked,
                    d.ng,
                    d.skipped,
                    d.elapsed_ms,
                    if d.ng == 0 { "OK" } else { "**NG**" }
                ));
            }
            out.push_str(&format!(
                "\n**汇总 Summary: 验算 {} 个构件，其中 NG {} 个。\
                 {} members checked, {} NG.**\n",
                input.total_checked(),
                input.total_ng(),
                input.total_checked(),
                input.total_ng()
            ));
            if s.design_detail {
                for d in &input.design {
                    if let Some(md) = &d.detail_md {
                        out.push_str(&format!("\n### {} — 明细 Detail\n\n", d.name));
                        out.push_str(&demote_headings(md.trim()));
                        out.push('\n');
                    }
                }
            }
        }
    }
    if sec.design && !input.skipped_modules.is_empty() {
        out.push_str("\n未纳入的验算模块 Skipped modules:\n\n");
        for (name, reason) in &input.skipped_modules {
            out.push_str(&format!("- {} — {}\n", name, reason));
        }
    }
    if sec.images && !input.images.is_empty() {
        heading(&mut out, "模型与结果图 Figures");
        for (i, img) in input.images.iter().enumerate() {
            out.push_str(&format!(
                "![{}]({}/{})\n\n*图 {} {}*\n\n",
                md_cell(&img.caption),
                image_dir,
                img.file_name,
                i + 1,
                img.caption
            ));
        }
    }
    out
}

/// Standard base64 (RFC 4648, padded) — hand-rolled, no dependency.
pub fn base64_encode(data: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    for chunk in data.chunks(3) {
        let b = [
            chunk[0] as u32,
            *chunk.get(1).unwrap_or(&0) as u32,
            *chunk.get(2).unwrap_or(&0) as u32,
        ];
        let n = (b[0] << 16) | (b[1] << 8) | b[2];
        out.push(T[(n >> 18) as usize & 63] as char);
        out.push(T[(n >> 12) as usize & 63] as char);
        out.push(if chunk.len() > 1 {
            T[(n >> 6) as usize & 63] as char
        } else {
            '='
        });
        out.push(if chunk.len() > 2 {
            T[n as usize & 63] as char
        } else {
            '='
        });
    }
    out
}

fn html_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Inline Markdown → HTML for the small subset the design reports use:
/// `**bold**`, `` `code` ``.  Everything else is escaped text.
fn inline_html(s: &str) -> String {
    let mut out = String::new();
    let mut rest = s;
    loop {
        let bold = rest.find("**");
        let code = rest.find('`');
        let (pos, kind) = match (bold, code) {
            (Some(b), Some(c)) if c < b => (c, '`'),
            (Some(b), _) => (b, '*'),
            (None, Some(c)) => (c, '`'),
            (None, None) => break,
        };
        out.push_str(&html_escape(&rest[..pos]));
        let after = &rest[pos + if kind == '*' { 2 } else { 1 }..];
        let close = if kind == '*' {
            after.find("**")
        } else {
            after.find('`')
        };
        match close {
            Some(end) => {
                let tag = if kind == '*' { "strong" } else { "code" };
                out.push_str(&format!("<{tag}>{}</{tag}>", html_escape(&after[..end])));
                rest = &after[end + if kind == '*' { 2 } else { 1 }..];
            }
            None => {
                out.push_str(&html_escape(&rest[pos..]));
                rest = "";
                break;
            }
        }
    }
    out.push_str(&html_escape(rest));
    out
}

/// Minimal line-based Markdown → HTML (headings, tables, lists,
/// blockquotes, paragraphs, images already resolved by the caller
/// through `image_src`).  Enough for the design `report_markdown`
/// texts; not a general Markdown engine (partial, documented).
fn markdown_to_html(md: &str, image_src: &dyn Fn(&str) -> String) -> String {
    let mut out = String::new();
    let lines: Vec<&str> = md.lines().collect();
    let mut i = 0usize;
    while i < lines.len() {
        let line = lines[i].trim_end();
        let t = line.trim();
        if t.is_empty() {
            i += 1;
            continue;
        }
        if let Some(h) = t.strip_prefix('#') {
            let level = 1 + h.chars().take_while(|c| *c == '#').count();
            let text = t[level..].trim();
            out.push_str(&format!("<h{level}>{}</h{level}>\n", inline_html(text)));
            i += 1;
            continue;
        }
        if t.starts_with('|') {
            // Table: header row, separator row, body rows.
            let cells = |row: &str| -> Vec<String> {
                row.trim()
                    .trim_matches('|')
                    .split('|')
                    .map(|c| c.trim().replace("\\|", "|"))
                    .collect()
            };
            let header = cells(t);
            i += 1;
            if i < lines.len() && lines[i].trim().starts_with('|') {
                i += 1; // separator
            }
            out.push_str("<table>\n<thead><tr>");
            for c in &header {
                out.push_str(&format!("<th>{}</th>", inline_html(c)));
            }
            out.push_str("</tr></thead>\n<tbody>\n");
            while i < lines.len() && lines[i].trim().starts_with('|') {
                out.push_str("<tr>");
                for c in cells(lines[i]) {
                    let cls = if c.contains("**NG**") || c == "NG" {
                        " class=\"ng\""
                    } else {
                        ""
                    };
                    out.push_str(&format!("<td{cls}>{}</td>", inline_html(&c)));
                }
                out.push_str("</tr>\n");
                i += 1;
            }
            out.push_str("</tbody></table>\n");
            continue;
        }
        if let Some(img) = t.strip_prefix("![") {
            if let Some(mid) = img.find("](")
                && let Some(end) = img[mid + 2..].find(')')
            {
                let alt = &img[..mid];
                let src = &img[mid + 2..mid + 2 + end];
                out.push_str(&format!(
                    "<figure><img alt=\"{}\" src=\"{}\"><figcaption>{}</figcaption></figure>\n",
                    html_escape(alt),
                    html_escape(&image_src(src)),
                    inline_html(alt)
                ));
                i += 1;
                continue;
            }
        }
        if let Some(item) = t.strip_prefix("- ").or_else(|| t.strip_prefix("* ")) {
            out.push_str("<ul>\n");
            let mut item = item;
            loop {
                out.push_str(&format!("<li>{}</li>\n", inline_html(item)));
                i += 1;
                match lines.get(i).map(|l| l.trim()) {
                    Some(next) => {
                        if let Some(n) = next.strip_prefix("- ").or_else(|| next.strip_prefix("* "))
                        {
                            item = n;
                        } else {
                            break;
                        }
                    }
                    None => break,
                }
            }
            out.push_str("</ul>\n");
            continue;
        }
        if let Some(q) = t.strip_prefix("> ") {
            out.push_str(&format!("<blockquote>{}</blockquote>\n", inline_html(q)));
            i += 1;
            continue;
        }
        out.push_str(&format!("<p>{}</p>\n", inline_html(t)));
        i += 1;
    }
    out
}

fn report_css(paper: PaperSize, margin_mm: f64) -> String {
    format!("@page{{size:{};margin:{:.0}mm}}", paper.css(), margin_mm) + REPORT_CSS_BODY
}

const REPORT_CSS_BODY: &str = "\
body{font-family:'Segoe UI','Microsoft YaHei','Noto Sans CJK SC',sans-serif;\
max-width:900px;margin:2em auto;padding:0 1.2em;color:#1c2430;line-height:1.55}\
h1{text-align:center;margin-top:1.6em}h2{border-bottom:2px solid #2e6da4;padding-bottom:.2em}\
table{border-collapse:collapse;margin:.8em 0;width:100%}\
th,td{border:1px solid #b9c4d0;padding:.3em .6em;text-align:left;font-size:.92em}\
th{background:#e8eff6}td.ng{color:#b00020;font-weight:bold}\
blockquote{background:#f4f7fa;border-left:4px solid #2e6da4;margin:.8em 0;padding:.5em 1em}\
figure{text-align:center}figure img{max-width:100%;border:1px solid #b9c4d0}\
code{background:#eef2f6;padding:0 .25em}\
thead{display:table-header-group}tr{page-break-inside:avoid}figcaption{text-align:center;color:#445;font-size:.9em;margin-top:.3em}@media print{body{margin:0;max-width:none}h2{page-break-before:always}h2:first-of-type{page-break-before:auto}}\
";

/// The unified calculation report as one self-contained HTML file
/// (images embedded as base64; print to PDF from the browser).
/// Built from the Markdown form so the two never drift apart.
pub fn report_html(input: &ReportInput) -> String {
    let md = report_markdown(input, "");
    let by_name: std::collections::HashMap<&str, &ReportImage> = input
        .images
        .iter()
        .map(|im| (im.file_name.as_str(), im))
        .collect();
    let body = markdown_to_html(&md, &|src| {
        // Markdown src is `/<file_name>` (empty image dir above).
        let name = src.trim_start_matches('/');
        match by_name.get(name) {
            Some(im) => format!("data:image/png;base64,{}", base64_encode(&im.png)),
            None => src.to_string(),
        }
    });
    format!(
        "<!DOCTYPE html>\n<html lang=\"zh-CN\">\n<head>\n<meta charset=\"utf-8\">\n\
         <title>{}</title>\n<style>{}</style>\n</head>\n<body>\n{body}</body>\n</html>\n",
        html_escape(&input.title()),
        report_css(input.settings.paper, input.settings.margin_mm)
    )
}

// ── Drawing atlas ────────────────────────────────────────────────────

/// Title-block （标题栏） fields drawn into each atlas image.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TitleBlock {
    pub project: String,
    pub drawing_title: String,
    pub case_label: String,
    pub scale: String,
    pub date: String,
    pub drawn_by: String,
    pub checked_by: String,
}

impl TitleBlock {
    /// `(label, value)` rows for the GUI painter; empty optional
    /// fields are omitted, project/title/case/date always show.
    pub fn rows(&self) -> Vec<(String, String)> {
        let mut rows = vec![
            ("项目 Project".to_string(), self.project.clone()),
            ("图名 Drawing".to_string(), self.drawing_title.clone()),
            ("工况 Case".to_string(), self.case_label.clone()),
        ];
        if !self.scale.trim().is_empty() {
            rows.push(("比例 Scale".into(), self.scale.clone()));
        }
        if !self.drawn_by.trim().is_empty() {
            rows.push(("绘制 Drawn".into(), self.drawn_by.clone()));
        }
        if !self.checked_by.trim().is_empty() {
            rows.push(("校核 Checked".into(), self.checked_by.clone()));
        }
        rows.push(("日期 Date".into(), self.date.clone()));
        rows
    }
}

/// One planned atlas drawing.
#[derive(Debug, Clone, PartialEq)]
pub struct AtlasEntry {
    /// 1-based drawing number.
    pub index: usize,
    pub file_name: String,
    pub view_label: String,
    pub case_label: String,
    /// Drawing title for the title block / index.
    pub title: String,
}

/// Plan a multi-view × multi-case atlas.  File names are
/// `<stem>-<nn>-<view>-<case>.png` (sanitised, unique by number).
/// The plan is truncated at `max_drawings`; the caller reports the
/// truncation (never silent).
pub fn atlas_plan(
    stem: &str,
    views: &[&str],
    cases: &[String],
    max_drawings: u32,
) -> Vec<AtlasEntry> {
    let stem = sanitize_filename(stem);
    let mut out = Vec::new();
    for case in cases {
        for view in views {
            if out.len() >= max_drawings.max(1) as usize {
                return out;
            }
            let index = out.len() + 1;
            let file_name = format!(
                "{}-{:02}-{}-{}.png",
                stem,
                index,
                sanitize_filename(view),
                sanitize_filename(case)
            );
            out.push(AtlasEntry {
                index,
                file_name,
                view_label: (*view).to_string(),
                case_label: case.clone(),
                title: format!("{case} — {view}"),
            });
        }
    }
    out
}

/// Atlas index page (Markdown): a table linking every drawing.
pub fn atlas_index_markdown(title: &str, date: &str, entries: &[AtlasEntry]) -> String {
    let mut out = format!(
        "# {title}\n\n日期 Date: {date} · 共 {} 张图 / {} drawings\n\n",
        entries.len(),
        entries.len()
    );
    out.push_str(
        "| 图号 No. | 图名 Drawing | 工况 Case | 视图 View | 文件 File |\n|---:|---|---|---|---|\n",
    );
    for e in entries {
        out.push_str(&format!(
            "| {} | {} | {} | {} | [{}]({}) |\n",
            e.index,
            md_cell(&e.title),
            md_cell(&e.case_label),
            md_cell(&e.view_label),
            e.file_name,
            e.file_name
        ));
    }
    out.push('\n');
    for e in entries {
        out.push_str(&format!(
            "## {} {}\n\n![{}]({})\n\n",
            e.index, e.title, e.title, e.file_name
        ));
    }
    out
}

/// Album presentation options for [`atlas_index_html`] (scope
/// decision 5: frame / title block in the HTML album only).
#[derive(Debug, Clone, PartialEq)]
pub struct AtlasAlbum {
    pub project: String,
    pub scale: String,
    pub drawn_by: String,
    pub checked_by: String,
    pub frame: bool,
    pub title_block: bool,
    pub paper: PaperSize,
    pub margin_mm: f64,
}

impl Default for AtlasAlbum {
    fn default() -> Self {
        Self {
            project: String::new(),
            scale: "NTS".into(),
            drawn_by: String::new(),
            checked_by: String::new(),
            frame: true,
            title_block: true,
            paper: PaperSize::A4,
            margin_mm: 18.0,
        }
    }
}

/// Atlas album page (HTML): contents table with anchors, then one
/// framed sheet per drawing with its title block.  Images are
/// referenced relatively — the atlas folder stays self-contained
/// without duplicating PNG bytes.  Print = drawing album PDF.
pub fn atlas_index_html(
    title: &str,
    date: &str,
    entries: &[AtlasEntry],
    album: &AtlasAlbum,
) -> String {
    let mut body = format!(
        "<h1>{}</h1>\n<p>日期 Date: {} · 共 {} 张图 / {} drawings</p>\n",
        html_escape(title),
        html_escape(date),
        entries.len(),
        entries.len()
    );
    body.push_str("<h2>目录 Contents</h2>\n<table>\n<thead><tr><th>图号 No.</th><th>图名 Drawing</th><th>工况 Case</th><th>视图 View</th><th>文件 File</th></tr></thead>\n<tbody>\n");
    for e in entries {
        body.push_str(&format!(
            "<tr><td>{}</td><td><a href=\"#d{}\">{}</a></td><td>{}</td><td>{}</td><td>{}</td></tr>\n",
            e.index,
            e.index,
            html_escape(&e.title),
            html_escape(&e.case_label),
            html_escape(&e.view_label),
            html_escape(&e.file_name)
        ));
    }
    body.push_str("</tbody></table>\n");
    for e in entries {
        let sheet_cls = if album.frame { "sheet framed" } else { "sheet" };
        body.push_str(&format!(
            "<section class=\"{sheet_cls}\" id=\"d{}\">\n",
            e.index
        ));
        body.push_str(&format!(
            "<figure><img alt=\"{}\" src=\"{}\"><figcaption>图 {} {}</figcaption></figure>\n",
            html_escape(&e.title),
            html_escape(&e.file_name),
            e.index,
            html_escape(&e.title)
        ));
        if album.title_block {
            let tb = TitleBlock {
                project: album.project.clone(),
                drawing_title: e.title.clone(),
                case_label: e.case_label.clone(),
                scale: album.scale.clone(),
                date: date.to_string(),
                drawn_by: album.drawn_by.clone(),
                checked_by: album.checked_by.clone(),
            };
            body.push_str("<table class=\"titleblock\">\n");
            for (k, v) in tb.rows() {
                body.push_str(&format!(
                    "<tr><th>{}</th><td>{}</td></tr>\n",
                    html_escape(&k),
                    html_escape(&v)
                ));
            }
            body.push_str("</table>\n");
        }
        body.push_str("</section>\n");
    }
    let css = report_css(album.paper, album.margin_mm)
        + ".sheet{margin:1.2em 0;page-break-inside:avoid}           .framed{border:2px solid #1c2430;padding:.8em}           table.titleblock{width:auto;margin-left:auto}           table.titleblock th{text-align:left;white-space:nowrap}";
    format!(
        "<!DOCTYPE html>\n<html lang=\"zh-CN\">\n<head>\n<meta charset=\"utf-8\">\n\
         <title>{}</title>\n<style>{css}</style>\n</head>\n<body>\n{body}</body>\n</html>\n",
        html_escape(title)
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_input() -> ReportInput {
        ReportInput {
            settings: ReportSettings {
                author: "yan".into(),
                ..Default::default()
            },
            project_name: "Demo".into(),
            date: "2026-12-21".into(),
            model: ModelSummary {
                nodes: 12,
                members: 10,
                plates: 2,
                solids: 0,
                sections: 3,
                materials: 2,
                load_cases: 2,
                combinations: 1,
            },
            loads: vec![LoadLine {
                name: "DL".into(),
                kind: "Case".into(),
                detail: "self weight".into(),
            }],
            analysis: vec![AnalysisLine {
                name: "Case DL".into(),
                max_disp_mm: 3.21,
                max_disp_node: 7,
                max_reaction_kn: 120.5,
            }],
            design: vec![
                DesignLine {
                    name: "RC design (GB 50010)".into(),
                    checked: 10,
                    ng: 2,
                    skipped: 1,
                    elapsed_ms: 12,
                    detail_md: Some(
                        "# RC report\n\n| Member | Result |\n|---|---|\n| 3 | NG |\n".into(),
                    ),
                },
                DesignLine {
                    name: "Steel design (GB 50017)".into(),
                    checked: 4,
                    ng: 0,
                    skipped: 0,
                    elapsed_ms: 3,
                    detail_md: None,
                },
            ],
            skipped_modules: vec![(
                "Timber design (GB 50005)".into(),
                "未配置 not configured".into(),
            )],
            images: vec![ReportImage {
                caption: "Iso view".into(),
                file_name: "fig1-iso.png".into(),
                png: vec![0x89, b'P', b'N', b'G'],
            }],
        }
    }

    #[test]
    fn report_markdown_has_all_sections_and_ng_summary() {
        let md = report_markdown(&sample_input(), "demo_images");
        for needle in [
            "Demo 计算书",
            "模型概要",
            "目录 Contents",
            "荷载与组合",
            "分析概要",
            "未纳入的验算模块",
            "Timber design (GB 50005) — 未配置",
            "设计验算汇总",
            "NG 2 个",
            "14 members checked, 2 NG",
            "![Iso view](demo_images/fig1-iso.png)",
            "### RC report", // detail heading demoted two levels
        ] {
            assert!(md.contains(needle), "missing {needle} in:\n{md}");
        }
    }

    #[test]
    fn report_sections_toggle_off() {
        let mut input = sample_input();
        input.settings.sections.design = false;
        input.settings.sections.images = false;
        let md = report_markdown(&input, "x");
        assert!(!md.contains("设计验算汇总"));
        assert!(!md.contains("fig1-iso"));
        assert!(md.contains("模型概要"));
    }

    #[test]
    fn report_html_embeds_base64_image_and_table() {
        let html = report_html(&sample_input());
        assert!(html.contains("data:image/png;base64,iVBORw=="));
        assert!(html.contains("<table>"));
        assert!(html.contains("class=\"ng\""));
        assert!(html.contains("@media print"));
        assert!(html.contains("@page{size:A4;margin:18mm}"));
        assert!(html.contains("table-header-group"));
        assert!(html.contains("<figcaption>Iso view</figcaption>"));
        assert!(!html.contains("demo_images"));
    }

    #[test]
    fn base64_vectors() {
        assert_eq!(base64_encode(b""), "");
        assert_eq!(base64_encode(b"f"), "Zg==");
        assert_eq!(base64_encode(b"fo"), "Zm8=");
        assert_eq!(base64_encode(b"foo"), "Zm9v");
        assert_eq!(base64_encode(b"foobar"), "Zm9vYmFy");
    }

    #[test]
    fn atlas_plan_names_and_cap() {
        let plan = atlas_plan(
            "proj",
            &["iso", "front"],
            &["DL".into(), "1.35DL+1.4LL".into()],
            64,
        );
        assert_eq!(plan.len(), 4);
        assert_eq!(plan[0].file_name, "proj-01-iso-DL.png");
        assert_eq!(plan[3].file_name, "proj-04-front-1.35DL+1.4LL.png");
        let capped = atlas_plan("p", &["iso", "top"], &["A".into(), "B".into()], 3);
        assert_eq!(capped.len(), 3);
        let md = atlas_index_markdown("图集 Atlas", "2026-12-21", &plan);
        assert!(md.contains("proj-01-iso-DL.png"));
        assert!(md.contains("4 张图"));
        let album = AtlasAlbum {
            project: "Demo".into(),
            checked_by: "yan".into(),
            ..Default::default()
        };
        let html = atlas_index_html("图集 Atlas", "2026-12-21", &plan, &album);
        assert!(html.contains("<img"));
        assert!(html.contains("sheet framed"));
        assert!(html.contains("titleblock"));
        assert!(html.contains("href=\"#d1\""));
        assert!(html.contains("校核 Checked"));
    }

    #[test]
    fn title_block_rows_skip_empty_optionals() {
        let tb = TitleBlock {
            project: "P".into(),
            drawing_title: "DL — iso".into(),
            case_label: "DL".into(),
            scale: "NTS".into(),
            date: "2026-12-21".into(),
            drawn_by: String::new(),
            checked_by: "yan".into(),
        };
        let rows = tb.rows();
        assert_eq!(rows.len(), 6);
        assert!(rows.iter().any(|(k, v)| k.contains("校核") && v == "yan"));
        assert!(!rows.iter().any(|(k, _)| k.contains("绘制")));
    }

    #[test]
    fn settings_roundtrip_and_sanitize() {
        let s = ReportSettings::default();
        assert!(s.is_default());
        let json = serde_json::to_string(&s).unwrap();
        let back: ReportSettings = serde_json::from_str(&json).unwrap();
        assert_eq!(s, back);
        // Older files without the new fields load with defaults.
        let old: ReportSettings = serde_json::from_str("{}").unwrap();
        assert_eq!(old, s);
        let bad = ReportSettings {
            atlas: AtlasSettings {
                max_drawings: 0,
                ..Default::default()
            },
            margin_mm: f64::NAN,
            ..Default::default()
        }
        .sanitized();
        assert_eq!(bad.atlas.max_drawings, 1);
        assert_eq!(bad.margin_mm, 18.0);
        assert_eq!(AtlasSettings::default().max_drawings, 48);
    }
}
