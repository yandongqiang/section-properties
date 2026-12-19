//! Centralized UI palette, egui visuals, and light/dark theme toggle.
//!
//! Three layers of colour live here:
//!
//! * the **panel / semantic** constants below are the dark-tuned historical
//!   values.  They remain the single source of truth for the *dark* theme:
//!   [`ViewportPalette::dark`] and [`TextPalette::dark`] reproduce them
//!   byte-for-byte.
//! * [`ViewportPalette`] is the theme-dependent palette for the 3-D canvas
//!   (and the 2-D section preview).  It is chosen by
//!   [`ViewportPalette::for_theme`] and consumed by **both** renderers — the
//!   painter path ([`super::viewport`]) and the GPU path
//!   ([`super::gl_renderer`]) — so the viewport follows the light/dark toggle
//!   instead of staying dark-tuned.
//! * [`TextPalette`] is the theme-dependent counterpart of the semantic
//!   constants for **chrome text** (panel labels, status badges, message
//!   levels): the dark values are the historical constants, the light values
//!   are darkened so they stay legible on the light egui panels.
//!
//! [`apply_theme`] installs a compact, CAD-like [`egui::Visuals`] /
//! [`egui::Style`] for the application chrome.

use egui;

use design_codes::time_dependent::{ParamInfo, VerificationStatus};

use super::icons;
use viewport_poc::i18n::{tr, trs};

// ── Panel / semantic palette (dark-tuned historical values) ─────────────
// Used as the *dark* half of [`ViewportPalette`] / [`TextPalette`]; the light
// halves are tuned separately in those palettes.
pub const BG: egui::Color32 = egui::Color32::from_rgb(25, 25, 30);
pub const GRID_C: egui::Color32 = egui::Color32::from_rgb(50, 50, 55);
pub const AXIS_X: egui::Color32 = egui::Color32::from_rgb(255, 80, 80);
pub const AXIS_Y: egui::Color32 = egui::Color32::from_rgb(80, 255, 80);
pub const AXIS_Z: egui::Color32 = egui::Color32::from_rgb(80, 120, 255);
pub const NODE_C: egui::Color32 = egui::Color32::from_rgb(255, 220, 0);
/// Node markers in the dark viewport: a muted sand yellow (the saturated
/// `NODE_C` dominated dense models; it stays for the view-cube face).
pub const NODE_MARKER_C: egui::Color32 = egui::Color32::from_rgb(228, 208, 128);
pub const MEMBER_C: egui::Color32 = egui::Color32::from_rgb(180, 210, 255);
pub const SELECTED_C: egui::Color32 = egui::Color32::from_rgb(255, 165, 0);
pub const DEF_NODE: egui::Color32 = egui::Color32::from_rgb(255, 100, 255);
pub const DEF_MEMBER: egui::Color32 = egui::Color32::from_rgb(180, 100, 255);
pub const LABEL_C: egui::Color32 = egui::Color32::from_rgb(180, 180, 180);
pub const HELP_C: egui::Color32 = egui::Color32::from_rgb(130, 130, 130);
pub const STALE_C: egui::Color32 = egui::Color32::from_rgb(255, 200, 0);
pub const ERROR_C: egui::Color32 = egui::Color32::from_rgb(255, 80, 80);
pub const SUPPORT_C: egui::Color32 = egui::Color32::from_rgb(100, 255, 200);
pub const LOAD_F_C: egui::Color32 = egui::Color32::from_rgb(255, 180, 80);
pub const LOAD_M_C: egui::Color32 = egui::Color32::from_rgb(200, 130, 255);
pub const MEMBER_LOAD_C: egui::Color32 = egui::Color32::from_rgb(100, 255, 100);

// ── Viewport palette (theme-dependent) ───────────────────────────────────

/// Every colour the 3-D viewport (and the 2-D section preview) draws,
/// resolved for one theme.
///
/// The dark values are exactly the historical hardcoded constants, so the
/// dark theme is pixel-identical to before.  The light values form a CAD
/// light theme: a near-white canvas, dark steel geometry, and saturated but
/// darkened axes / glyph colours so they stay legible on a bright
/// background.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ViewportPalette {
    /// Viewport background (also the GPU clear colour).
    pub bg: egui::Color32,
    /// Ground-grid lines.
    pub grid: egui::Color32,
    /// Global-axis lines / letters (x / y / z).
    pub axis_x: egui::Color32,
    pub axis_y: egui::Color32,
    pub axis_z: egui::Color32,
    /// Member / solid base colour.
    pub member: egui::Color32,
    /// Node markers.
    pub node: egui::Color32,
    /// Selection highlight (members, nodes, end-force arrows, band border).
    pub selected: egui::Color32,
    /// Hover pre-selection highlight (GUI round G3): same family as
    /// `selected`, paler — outline only, drawn as a lightweight overlay.
    pub pre_selected: egui::Color32,
    /// Deformed-shape members / nodes.
    pub def_member: egui::Color32,
    pub def_node: egui::Color32,
    /// Support / reaction glyphs.
    pub support: egui::Color32,
    /// Nodal force arrows / moment arcs.
    pub load_f: egui::Color32,
    pub load_m: egui::Color32,
    /// Member distributed / point load arrows.
    pub member_load: egui::Color32,
    /// Overlay / annotation text drawn on the canvas (labels, legend, help).
    pub label: egui::Color32,
    pub help: egui::Color32,
    /// Box-select rubber band (fill + stroke).
    pub band_fill: egui::Color32,
    pub band_stroke: egui::Color32,
    /// Section-cut plane indicator (translucent quad + border).
    pub plane_fill: egui::Color32,
    pub plane_stroke: egui::Color32,
    /// View-cube gizmo: backdrop, border, lit face base, face text, and the
    /// mid-edge highlight stroke (P7-2).
    pub cube_panel: egui::Color32,
    pub cube_border: egui::Color32,
    pub cube_face: egui::Color32,
    pub cube_text: egui::Color32,
    pub cube_edge: egui::Color32,
    /// Force-diagram legend box (fill + border) floating on the canvas
    /// (Phase P7-3).
    pub legend_bg: egui::Color32,
    pub legend_border: egui::Color32,
}

impl ViewportPalette {
    /// The dark CAD theme (the historical viewport colours).
    pub fn dark() -> Self {
        Self {
            bg: BG,
            grid: GRID_C,
            axis_x: AXIS_X,
            axis_y: AXIS_Y,
            axis_z: AXIS_Z,
            member: MEMBER_C,
            node: NODE_MARKER_C,
            selected: SELECTED_C,
            pre_selected: egui::Color32::from_rgba_unmultiplied(255, 190, 90, 200),
            def_member: DEF_MEMBER,
            def_node: DEF_NODE,
            support: SUPPORT_C,
            load_f: LOAD_F_C,
            load_m: LOAD_M_C,
            member_load: MEMBER_LOAD_C,
            label: LABEL_C,
            help: HELP_C,
            band_fill: egui::Color32::from_rgba_unmultiplied(120, 190, 255, 40),
            band_stroke: egui::Color32::from_rgba_unmultiplied(120, 190, 255, 130),
            plane_fill: egui::Color32::from_rgba_unmultiplied(120, 190, 255, 28),
            plane_stroke: egui::Color32::from_rgba_unmultiplied(120, 190, 255, 130),
            cube_panel: egui::Color32::from_rgba_premultiplied(18, 18, 24, 175),
            cube_border: GRID_C,
            cube_face: NODE_C,
            cube_text: egui::Color32::from_rgb(30, 30, 36),
            cube_edge: egui::Color32::from_rgba_unmultiplied(255, 235, 150, 90),
            legend_bg: egui::Color32::from_rgba_premultiplied(20, 20, 26, 200),
            legend_border: GRID_C,
        }
    }

    /// The light CAD theme: near-white canvas, dark steel geometry.
    pub fn light() -> Self {
        Self {
            bg: egui::Color32::from_rgb(243, 244, 247),
            grid: egui::Color32::from_rgb(198, 202, 210),
            axis_x: egui::Color32::from_rgb(200, 45, 45),
            axis_y: egui::Color32::from_rgb(35, 150, 60),
            axis_z: egui::Color32::from_rgb(45, 85, 210),
            member: egui::Color32::from_rgb(60, 90, 140),
            node: egui::Color32::from_rgb(150, 124, 48),
            selected: egui::Color32::from_rgb(235, 125, 0),
            pre_selected: egui::Color32::from_rgba_unmultiplied(235, 150, 60, 210),
            def_member: egui::Color32::from_rgb(130, 60, 200),
            def_node: egui::Color32::from_rgb(200, 50, 200),
            support: egui::Color32::from_rgb(0, 135, 105),
            load_f: egui::Color32::from_rgb(200, 105, 15),
            load_m: egui::Color32::from_rgb(135, 60, 195),
            member_load: egui::Color32::from_rgb(25, 135, 60),
            label: egui::Color32::from_rgb(55, 60, 66),
            help: egui::Color32::from_rgb(105, 110, 116),
            band_fill: egui::Color32::from_rgba_unmultiplied(30, 100, 200, 45),
            band_stroke: egui::Color32::from_rgba_unmultiplied(30, 100, 200, 160),
            plane_fill: egui::Color32::from_rgba_unmultiplied(30, 100, 200, 50),
            plane_stroke: egui::Color32::from_rgba_unmultiplied(30, 100, 200, 150),
            cube_panel: egui::Color32::from_rgba_premultiplied(238, 239, 243, 215),
            cube_border: egui::Color32::from_rgb(150, 155, 162),
            cube_face: egui::Color32::from_rgb(75, 115, 170),
            cube_text: egui::Color32::from_rgb(255, 255, 255),
            cube_edge: egui::Color32::from_rgba_unmultiplied(30, 50, 80, 110),
            legend_bg: egui::Color32::from_rgba_premultiplied(231, 232, 234, 235),
            legend_border: egui::Color32::from_rgb(168, 174, 182),
        }
    }

    /// The palette for the current chrome theme (`dark == true` → dark).
    pub fn for_theme(dark: bool) -> Self {
        if dark { Self::dark() } else { Self::light() }
    }
}

// ── Chrome text palette (theme-dependent) ───────────────────────────────

/// Semantic **text** colours for the egui chrome (panels, dock, ribbon),
/// resolved for one theme.
///
/// These are the theme-aware replacements for the dark-tuned semantic
/// constants: the dark values are byte-identical to the historical
/// constants, while the light values are darkened so status badges, hints
/// and message levels stay legible on the light panels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TextPalette {
    /// Neutral informational text (message level Info).
    pub label: egui::Color32,
    /// De-emphasised hints / secondary text.
    pub help: egui::Color32,
    /// Warning / stale-analysis amber.
    pub stale: egui::Color32,
    /// Error red.
    pub error: egui::Color32,
    /// Success / "current" green.
    pub ok: egui::Color32,
}

impl TextPalette {
    /// The dark chrome text colours (the historical constants).
    pub fn dark() -> Self {
        Self {
            label: LABEL_C,
            help: HELP_C,
            stale: STALE_C,
            error: ERROR_C,
            ok: SUPPORT_C,
        }
    }

    /// The light chrome text colours: the same hues, darkened for a light
    /// background.
    pub fn light() -> Self {
        Self {
            label: egui::Color32::from_rgb(64, 69, 75),
            help: egui::Color32::from_rgb(105, 110, 116),
            stale: egui::Color32::from_rgb(140, 95, 0),
            error: egui::Color32::from_rgb(190, 30, 30),
            ok: egui::Color32::from_rgb(0, 120, 80),
        }
    }

    /// The text palette for the current chrome theme (`dark == true` → dark).
    pub fn for_theme(dark: bool) -> Self {
        if dark { Self::dark() } else { Self::light() }
    }
}

// ── Typography scale + chrome metrics (Phase 159-D) ─────────────────────
//
// One small, consistent scale used by *every* piece of chrome.  The sizes are
// in points; the `*_font` helper returns a [`egui::FontId`] for painter-drawn
// text, while the `*_text` helpers return a styled [`egui::RichText`] for
// label / button text.  Centralising the scale here is what keeps the title
// bar, menu bar, module strip, panel headers, dock tabs and status bar
// reading as one surface — rather than a scatter of ad-hoc
// `RichText::new(..).size(..)` sprinkles.

/// Panel / section header, tab-bar and title-bar text size (points).
pub const TEXT_HEADER: f32 = 13.0;
/// Body / control text size (points).
pub const TEXT_BODY: f32 = 12.5;
/// De-emphasised hint / metadata / badge text size (points).
pub const TEXT_SMALL: f32 = 11.0;
/// Monospace size for numeric / code-like readouts (points).
pub const TEXT_MONO: f32 = 12.0;

/// Height of a compact chrome row: panel headers, tab strips, dock tabs.
pub const ROW_HEIGHT: f32 = 24.0;
/// Square size of an inline chrome glyph.
pub const ICON_SIZE: f32 = 14.0;

/// Body font (proportional).
pub fn body_font() -> egui::FontId {
    egui::FontId::proportional(TEXT_BODY)
}

/// Header [`egui::RichText`] (strong, sized to the scale).
pub fn header(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(trs(text.into()))
        .size(TEXT_HEADER)
        .strong()
}
/// Body [`egui::RichText`] (sized to the scale).
pub fn body(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(trs(text.into())).size(TEXT_BODY)
}
/// Small / de-emphasised [`egui::RichText`].
pub fn small(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(trs(text.into())).size(TEXT_SMALL)
}
/// Monospace [`egui::RichText`] for numeric / code-like readouts.
pub fn mono(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(text).monospace().size(TEXT_MONO)
}

/// Label-column width for [`form_row`]: a share of the dialog width.
pub fn form_label_width(ui: &egui::Ui) -> f32 {
    (ui.available_width() * 0.3).clamp(110.0, 180.0)
}

/// One "label | controls" row of a dialog form (polish round, item 1/8).
///
/// Replaces `egui::Grid` for rows whose right-hand cell wraps: a grid sizes
/// its columns from the previous frame, so a wrapping cell could run past
/// the window edge (clipped) or grow taller than the row it was given and
/// overlap the next one.  Here the label wraps inside a fixed column and the
/// controls wrap inside exactly the remaining width, so the row is as tall
/// as its content.
pub fn form_row<R>(
    ui: &mut egui::Ui,
    label_w: f32,
    label: impl Into<egui::WidgetText>,
    add_contents: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    ui.horizontal_top(|ui| {
        let h = ui.spacing().interact_size.y;
        ui.allocate_ui_with_layout(
            egui::vec2(label_w, h),
            egui::Layout::top_down(egui::Align::Min),
            |ui| {
                ui.set_width(label_w);
                // Vertically centre a one-line label on the first control row.
                ui.add_space(((h - ui.text_style_height(&egui::TextStyle::Body)) * 0.5).max(0.0));
                ui.add(egui::Label::new(label).wrap());
            },
        );
        ui.vertical(|ui| {
            ui.set_max_width(ui.available_width());
            ui.horizontal_wrapped(add_contents).inner
        })
        .inner
    })
    .inner
}

/// The single, restrained chrome accent for the current theme: selection,
/// focus and the segmented-control highlight.  Kept deliberately muted so the
/// viewport stays the visual priority.
pub fn accent(dark: bool) -> egui::Color32 {
    if dark {
        egui::Color32::from_rgb(64, 112, 190)
    } else {
        egui::Color32::from_rgb(0, 102, 204)
    }
}

/// Text / glyph colour that stays legible on top of [`accent`].
pub fn on_accent(dark: bool) -> egui::Color32 {
    if dark {
        egui::Color32::from_rgb(238, 242, 250)
    } else {
        egui::Color32::WHITE
    }
}

/// Modal backdrop scrim for the current theme: a heavier dark scrim dims the
/// dark chrome, a lighter one dims the light chrome without turning it muddy.
pub fn scrim(dark: bool) -> egui::Color32 {
    if dark {
        egui::Color32::from_black_alpha(130)
    } else {
        egui::Color32::from_black_alpha(70)
    }
}

/// The chrome [`accent`] at a given alpha — used for subtle hover surfaces so
/// they stay within the theme's single accent instead of inventing a colour.
///
/// The custom (undecorated) window's resize grips use this for their hover
/// highlight: a barely-there accent edge, not a chrome colour of its own.
pub fn accent_alpha(dark: bool, alpha: u8) -> egui::Color32 {
    let a = accent(dark);
    egui::Color32::from_rgba_unmultiplied(a.r(), a.g(), a.b(), alpha)
}

/// Hover fill for the window **Close** control: a warning red, per theme.
///
/// Kept here (rather than ad-hoc in the title bar) so the one "destructive"
/// chrome surface is theme-tuned like every other colour the app uses.
pub fn close_hover(dark: bool) -> egui::Color32 {
    if dark {
        egui::Color32::from_rgba_unmultiplied(200, 60, 60, 130)
    } else {
        egui::Color32::from_rgba_unmultiplied(205, 50, 50, 110)
    }
}

/// Glyph colour for the window Close control while [`close_hover`] is shown.
pub fn close_hover_fg(dark: bool) -> egui::Color32 {
    if dark {
        egui::Color32::from_rgb(255, 240, 240)
    } else {
        egui::Color32::WHITE
    }
}

/// Draw a compact panel-header row: a small leading glyph, a header-weight
/// label, then the caller's trailing controls, all on one [`ROW_HEIGHT`] row.
///
/// Every panel (Project, right panel, Output dock, workspace) uses this so
/// their headers share the same height, typography and spacing.  The caller
/// adds the `separator()` afterwards (tab strips may omit it).
pub fn panel_header(
    ui: &mut egui::Ui,
    icon: icons::IconFn,
    label: &str,
    trailing: impl FnOnce(&mut egui::Ui),
) {
    let width = ui.available_width();
    ui.allocate_ui_with_layout(
        egui::vec2(width, ROW_HEIGHT),
        egui::Layout::left_to_right(egui::Align::Center),
        |ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            let (rect, _) =
                ui.allocate_exact_size(egui::vec2(ICON_SIZE, ICON_SIZE), egui::Sense::hover());
            if ui.is_rect_visible(rect) {
                let fg = ui.visuals().text_color();
                icon(ui.painter(), rect, fg);
            }
            ui.label(header(label));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                trailing(ui);
            });
        },
    );
}

// ── Design language (GUI round G2) ──────────────────────────────────────
//
// One home for the components every dialog shares, so a design dialog, a
// modeling dialog and the ribbon read as one surface:
//
// * **verification badges** — small text badge + semantic colour
//   (partial amber / unverified red / verified muted), hover = source.
//   The ribbon's partial dot uses the same [`partial_color`] token.
// * **dialog footer** — left-aligned, `Apply → Close` or
//   `OK → Apply → Cancel`, the primary button accent-filled, Escape
//   dismisses (injected here; Enter is deliberately not handled — it
//   belongs to the G3 shortcut round).
// * **reset buttons, numeric rows, coefficient grids** — the helpers the
//   design dialogs used to copy per file.
// * **dialog widths** — three constants; content-specific inner caps
//   (a 320 pt legend box and the like) stay local.
// * **grid default** — striped with [`GRID_SPACING`]; new grids go
//   through [`grid`], existing specialised grids keep their spacing.

/// Narrow dialog body width (points).
pub const DIALOG_WIDTH_NARROW: f32 = 460.0;
/// Standard dialog body width (points) — the design-dialog default.
pub const DIALOG_WIDTH_STANDARD: f32 = 620.0;
/// Wide dialog cap (points): no floating tool dialog grows past this
/// (enforced by the dockable template, see `ui::dock`).
pub const DIALOG_WIDTH_WIDE: f32 = 680.0;

/// Default [`egui::Grid`] spacing (points): the design-language rule is
/// striped rows with this spacing unless a table needs denser cells.
pub const GRID_SPACING: [f32; 2] = [8.0, 4.0];

/// A grid with the design-language defaults (striped, [`GRID_SPACING`]).
pub fn grid(id: impl egui::AsIdSalt, columns: usize) -> egui::Grid {
    egui::Grid::new(id)
        .num_columns(columns)
        .striped(true)
        .spacing(GRID_SPACING)
}

/// Interface font-size steps (whole-window zoom factors), persisted in
/// the settings file; see `viewport_poc::persistence::FONT_SCALES`.
pub use viewport_poc::persistence::FONT_SCALES;

/// NG / over-ratio red.  The dark value is the historical hardcoded
/// `from_rgb(230, 80, 60)` (17 sites before G2); the light value is the
/// same hue darkened for light panels.  Deliberately not
/// `error_fg_color`: this red is the design-check verdict signal.
pub fn ng_color(dark: bool) -> egui::Color32 {
    if dark {
        egui::Color32::from_rgb(230, 80, 60)
    } else {
        egui::Color32::from_rgb(185, 35, 20)
    }
}

/// Partial-implementation amber — the one token behind the verification
/// badge, the ribbon dot / marker and the ⚠ warning rows.
pub fn partial_color(dark: bool) -> egui::Color32 {
    TextPalette::for_theme(dark).stale
}

/// Unverified red (badge only; NG verdicts use [`ng_color`]).
pub fn unverified_color(dark: bool) -> egui::Color32 {
    TextPalette::for_theme(dark).error
}

/// Verified muted tone (badge only — verified is the quiet state).
pub fn verified_color(dark: bool) -> egui::Color32 {
    TextPalette::for_theme(dark).help
}

/// English source label of a verification status (translated at display
/// time: 部分 / 未核实 / 已核实 / 已核实（次级）).
pub fn status_label(status: VerificationStatus) -> &'static str {
    match status {
        VerificationStatus::Verified => "verified",
        VerificationStatus::VerifiedSecondary => "verified (secondary)",
        VerificationStatus::Partial => "partial",
        VerificationStatus::Unverified => "unverified",
    }
}

/// Semantic colour of a verification status for the current theme.
pub fn status_color(status: VerificationStatus, dark: bool) -> egui::Color32 {
    match status {
        VerificationStatus::Verified | VerificationStatus::VerifiedSecondary => {
            verified_color(dark)
        }
        VerificationStatus::Partial => partial_color(dark),
        VerificationStatus::Unverified => unverified_color(dark),
    }
}

/// The verification badge: small text in a tinted, outlined pill.
/// `hover` carries the source (code clause / table) when known.
pub fn status_badge(ui: &mut egui::Ui, status: VerificationStatus, hover: Option<&str>) {
    let dark = ui.visuals().dark_mode;
    let color = status_color(status, dark);
    let frame = egui::Frame::new()
        .fill(egui::Color32::from_rgba_unmultiplied(
            color.r(),
            color.g(),
            color.b(),
            if dark { 30 } else { 24 },
        ))
        .stroke(egui::Stroke::new(
            1.0_f32,
            egui::Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 110),
        ))
        .corner_radius(3.0)
        .inner_margin(egui::Margin::symmetric(4, 1));
    let resp = frame
        .show(ui, |ui| {
            ui.label(small(tr(status_label(status))).color(color));
        })
        .response;
    if let Some(hover) = hover {
        resp.on_hover_text(tr(hover));
    }
}

/// Badge for a status given as its English label (`"partial"` and
/// friends); any other note (e.g. "wizard default") stays a small label.
pub fn status_badge_label(ui: &mut egui::Ui, label: &str) {
    let status = match label {
        "verified" => Some(VerificationStatus::Verified),
        "verified (secondary)" => Some(VerificationStatus::VerifiedSecondary),
        "partial" => Some(VerificationStatus::Partial),
        "unverified" => Some(VerificationStatus::Unverified),
        _ => None,
    };
    match status {
        Some(status) => status_badge(ui, status, None),
        None => {
            ui.label(small(trs(label)));
        }
    }
}

/// Provenance badge for one editable parameter (hover = label + source);
/// a missing record shows the historical em dash.
pub fn provenance_badge(ui: &mut egui::Ui, r: Option<&ParamInfo>) {
    match r {
        Some(r) => {
            let hover = format!("{} — {}", r.label, r.source);
            status_badge(ui, r.status, Some(&hover));
        }
        None => {
            ui.label(small("—"));
        }
    }
}

/// Bare partial badge (storey rows and the like, where no per-parameter
/// provenance record exists).
pub fn partial_badge(ui: &mut egui::Ui) {
    status_badge(ui, VerificationStatus::Partial, None);
}

/// One ⚠ warning row under a design result table: small amber text.
/// `text` is already translated.
pub fn warning_row(ui: &mut egui::Ui, text: &str) {
    let color = partial_color(ui.visuals().dark_mode);
    ui.label(small(format!("⚠ {text}")).color(color));
}

/// Small Reset button with a caller-chosen hover (English source, translated here) (enabled only when the
/// value differs from its default).
pub fn reset_button_hover(ui: &mut egui::Ui, differs: bool, hover: &str) -> bool {
    ui.add_enabled(differs, egui::Button::new(tr("Reset")).small())
        .on_hover_text(tr(hover))
        .clicked()
}

/// Reset to the (GUI / wizard) default.
pub fn reset_button(ui: &mut egui::Ui, differs: bool) -> bool {
    reset_button_hover(ui, differs, "Reset to the default")
}

/// Reset to the code value (design-parameter rows).
pub fn reset_code_button(ui: &mut egui::Ui, differs: bool) -> bool {
    reset_button_hover(ui, differs, "Reset to the code value")
}

/// One labeled numeric form row: `label | DragValue` (design dialogs).
pub fn num_row(ui: &mut egui::Ui, label_w: f32, label: &str, v: &mut f64, speed: f64) {
    form_row(ui, label_w, tr(label), |ui| {
        ui.add(egui::DragValue::new(v).speed(speed).max_decimals(6));
    });
}

/// One labeled numeric form row with an enforced range (analysis
/// settings; drag speed fixed at 0.01 as before).
pub fn num_range_row(
    ui: &mut egui::Ui,
    label_w: f32,
    label: &str,
    v: &mut f64,
    range: std::ops::RangeInclusive<f64>,
) {
    form_row(ui, label_w, tr(label), |ui| {
        ui.add(egui::DragValue::new(v).range(range).speed(0.01));
    });
}

/// One labeled integer form row with an enforced range.
pub fn int_range_row(
    ui: &mut egui::Ui,
    label_w: f32,
    label: &str,
    v: &mut u32,
    range: std::ops::RangeInclusive<u32>,
) {
    form_row(ui, label_w, tr(label), |ui| {
        ui.add(egui::DragValue::new(v).range(range));
    });
}

/// One editable coefficient row inside a grid: label, value,
/// provenance badge, Reset (ends the grid row).
pub fn coeff_row(ui: &mut egui::Ui, label: &str, v: &mut f64, def: f64, info: Option<&ParamInfo>) {
    ui.label(trs(label));
    ui.add(
        egui::DragValue::new(v)
            .speed((def.abs() * 0.01).max(1e-6))
            .max_decimals(6),
    );
    provenance_badge(ui, info);
    if reset_code_button(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

/// Editable coefficient grid: one row per `(key, &mut value)` with the
/// code default, provenance badge and Reset button.  `en_label` maps a
/// field key to its English row label (the provenance label is Chinese
/// and shows on the badge hover).
pub fn coeff_grid(
    ui: &mut egui::Ui,
    rows: &[ParamInfo],
    fields: Vec<(&'static str, &mut f64)>,
    id: &str,
    en_label: fn(&str) -> &str,
) {
    grid(id, 4).show(ui, |ui| {
        for (k, v) in fields {
            let info = rows.iter().find(|r| r.key == k);
            let def = info.map_or(*v, |r| r.default);
            coeff_row(ui, en_label(k), v, def, info);
        }
    });
}

// ── Dialog footer ────────────────────────────────────────────────────────

/// What a dialog footer asked for this frame (at most one is set, except
/// that a custom footer may set its own flags alongside `close`).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FooterOutcome {
    pub ok: bool,
    pub apply: bool,
    pub close: bool,
    pub cancel: bool,
}

/// Escape dismisses the dialog — unless a text field owns the keyboard
/// (Escape then belongs to the edit, e.g. cancelling a DragValue edit).
fn escape_pressed(ui: &egui::Ui) -> bool {
    !ui.ctx().egui_wants_keyboard_input()
        && !ime_active(ui.ctx())
        && ui.ctx().input(|i| i.key_pressed(egui::Key::Escape))
}

/// Whether an IME composition is in progress this frame (G4): a
/// non-empty preedit, or a commit landing this frame.  Enter/Escape
/// that confirm/cancel a Chinese composition must not also trigger
/// dialog/palette actions — on Windows the key event can arrive in
/// the same frame as the IME event, so actions check this explicitly
/// instead of relying on keyboard-focus state alone.
pub fn ime_active(ctx: &egui::Context) -> bool {
    ctx.input(|i| {
        i.events.iter().any(|e| match e {
            egui::Event::Ime(egui::ImeEvent::Preedit { text, .. }) => !text.is_empty(),
            egui::Event::Ime(egui::ImeEvent::Commit(_)) => true,
            _ => false,
        })
    })
}

/// One footer button; the primary one is accent-filled with on-accent
/// text.  Returns `true` when clicked — or, for the primary button
/// only, when Enter is pressed with no text-edit focus (GUI round G3
/// Enter-confirm closure; viewport Enter keeps its polygon-close
/// semantics because no footer is drawn then).  IME composition keeps
/// Enter: egui reports keyboard input as wanted while composing.
pub fn footer_button(ui: &mut egui::Ui, label: &str, primary: bool, enabled: bool) -> bool {
    let dark = ui.visuals().dark_mode;
    let button = if primary {
        egui::Button::new(egui::RichText::new(trs(label)).color(on_accent(dark))).fill(accent(dark))
    } else {
        egui::Button::new(trs(label))
    };
    let clicked = ui.add_enabled(enabled, button).clicked();
    clicked || (primary && enabled && enter_confirm(ui))
}

/// Enter pressed with no widget wanting keyboard input (text edit /
/// DragValue / IME composition all count as wanting it).
fn enter_confirm(ui: &egui::Ui) -> bool {
    !ui.ctx().egui_wants_keyboard_input()
        && !ime_active(ui.ctx())
        && ui
            .ctx()
            .input(|i| i.key_pressed(egui::Key::Enter) && !i.modifiers.any())
}

/// Left-aligned footer row for dialogs with custom actions (wizard
/// steps, Run / Export verbs…): wraps like the old hand-written rows and
/// reports Escape so the caller can close.  The caller marks its main
/// action with [`footer_button`]`(.., true, ..)`.
pub fn footer_row<R>(ui: &mut egui::Ui, add: impl FnOnce(&mut egui::Ui) -> R) -> (R, bool) {
    let escape = escape_pressed(ui);
    let out = ui.horizontal_wrapped(add).inner;
    (out, escape)
}

/// The design-dialog footer: `Apply → Close` (Apply primary, hidden for
/// read-only Perform tools), Escape = Close.
pub fn apply_close_footer(ui: &mut egui::Ui, show_apply: bool) -> FooterOutcome {
    let (mut out, escape) = footer_row(ui, |ui| {
        let mut out = FooterOutcome::default();
        if show_apply && footer_button(ui, tr("Apply"), true, true) {
            out.apply = true;
        }
        if footer_button(ui, tr("Close"), false, true) {
            out.close = true;
        }
        out
    });
    out.close |= escape;
    out
}

/// The modal-style footer: `OK → Apply → Cancel` (OK primary; OK/Apply
/// hidden for read-only result views), Escape = Cancel.
pub fn ok_apply_cancel_footer(ui: &mut egui::Ui, show_ok_apply: bool) -> FooterOutcome {
    let (mut out, escape) = footer_row(ui, |ui| {
        let mut out = FooterOutcome::default();
        if show_ok_apply && footer_button(ui, tr("OK"), true, true) {
            out.ok = true;
        }
        if show_ok_apply && footer_button(ui, tr("Apply"), false, true) {
            out.apply = true;
        }
        if footer_button(ui, tr("Cancel"), false, true) {
            out.cancel = true;
        }
        out
    });
    out.cancel |= escape;
    out
}

// ── Theme ───────────────────────────────────────────────────────────────

/// Opacity of disabled widgets per theme (egui's default is 0.5, which on
/// the dark theme left locked buttons looking almost enabled).
pub fn disabled_alpha(dark: bool) -> f32 {
    if dark { 0.32 } else { 0.38 }
}

/// Install the application theme on `ctx`.
///
/// `dark == true` selects the dark chrome; otherwise the light chrome is
/// used.  A small amount of spacing tightening gives the dense, tool-like
/// feel expected of a structural-analysis package.
///
/// The egui light visuals already provide light panels, dark text, visible
/// widget borders and the accent (`Visuals::selection`, read by the ribbon),
/// so both themes are symmetric here; the *viewport* colours follow the
/// theme separately via [`ViewportPalette`] and the semantic *text* colours
/// via [`TextPalette`].
pub fn apply_theme(ctx: &egui::Context, dark: bool) {
    let mut visuals = if dark {
        egui::Visuals::dark()
    } else {
        egui::Visuals::light()
    };
    visuals.window_corner_radius = 4.into();
    visuals.menu_corner_radius = 4.into();
    // Disabled widgets (e.g. editing locked while a computation runs) fade
    // further than egui's default 0.5 so greyed buttons read as clearly
    // inactive next to enabled ones, in both themes.
    visuals.disabled_alpha = disabled_alpha(dark);

    // ── Hover / focus / selection states (Phase 159-D) ──────────────────
    // One restrained accent drives every interactive surface (segmented tabs,
    // panel toggles, tree rows, menu highlights, palette rows) in BOTH themes;
    // the hover tint is a translucent version of the same accent so "hover"
    // and "selected" read as clearly different strengths.  Sourcing these from
    // `Visuals` (rather than per-widget colours) keeps the states consistent
    // wherever egui draws a widget.
    let accent = accent(dark);
    let on_accent = on_accent(dark);
    visuals.selection.bg_fill = accent;
    visuals.selection.stroke = egui::Stroke::new(1.0_f32, on_accent);
    visuals.hyperlink_color = accent;
    let hover_alpha = if dark { 52 } else { 40 };
    let active_alpha = if dark { 90 } else { 70 };
    let hover =
        egui::Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), hover_alpha);
    let active =
        egui::Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), active_alpha);
    visuals.widgets.hovered.weak_bg_fill = hover;
    visuals.widgets.hovered.bg_fill = hover;
    visuals.widgets.hovered.bg_stroke = egui::Stroke::new(1.0_f32, accent);
    visuals.widgets.active.weak_bg_fill = active;
    visuals.widgets.active.bg_fill = active;
    // Minimal borders, subtle separators: fade the non-interactive stroke a
    // little so panel / section dividers stay quiet.
    let sep = visuals
        .widgets
        .noninteractive
        .bg_stroke
        .color
        .gamma_multiply(0.7);
    visuals.widgets.noninteractive.bg_stroke = egui::Stroke::new(1.0_f32, sep);

    ctx.set_visuals(visuals);
    ctx.global_style_mut(|style| {
        style.spacing.item_spacing = egui::vec2(6.0, 4.0);
        style.spacing.button_padding = egui::vec2(6.0, 3.0);
        // G2: install the typography ladder into the Style so native
        // controls (buttons, DragValues, small buttons, headings) share
        // the chrome scale instead of egui's defaults (Small 9 / Heading
        // 18).  Body/Button were already 12.5 and Monospace 12.
        use egui::{FontFamily, FontId, TextStyle};
        style.text_styles.insert(
            TextStyle::Heading,
            FontId::new(TEXT_HEADER, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Body,
            FontId::new(TEXT_BODY, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Button,
            FontId::new(TEXT_BODY, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Small,
            FontId::new(TEXT_SMALL, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Monospace,
            FontId::new(TEXT_MONO, FontFamily::Monospace),
        );
    });
}

/// Menu label for the *next* theme (the one a click would switch to).
pub fn toggle_label(dark: bool) -> &'static str {
    if dark {
        "Switch to light theme"
    } else {
        "Switch to dark theme"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disabled_widgets_fade_more_than_egui_default_in_both_themes() {
        for dark in [true, false] {
            let ctx = egui::Context::default();
            apply_theme(&ctx, dark);
            let a = ctx.global_style().visuals.disabled_alpha;
            assert_eq!(a, disabled_alpha(dark));
            assert!(
                a < 0.45,
                "dark={dark}: disabled alpha {a} too close to enabled"
            );
            assert!(a > 0.2, "dark={dark}: disabled text must stay readable");
        }
    }

    /// Rec. 709 relative luminance of a colour, in `0.0..=1.0`.
    ///
    /// Used by the palette tests to assert that every theme colour stays
    /// legible against its own background (dark colours on light, light
    /// colours on dark).
    fn luminance(c: egui::Color32) -> f32 {
        fn channel(v: u8) -> f32 {
            let s = v as f32 / 255.0;
            if s <= 0.03928 {
                s / 12.92
            } else {
                ((s + 0.055) / 1.055).powf(2.4)
            }
        }
        0.2126 * channel(c.r()) + 0.7152 * channel(c.g()) + 0.0722 * channel(c.b())
    }

    /// The dark palette must reproduce the historical hardcoded viewport
    /// colours exactly, so switching renderers / themes changes nothing in
    /// dark mode.
    #[test]
    fn dark_palette_matches_legacy_constants() {
        let p = ViewportPalette::dark();
        assert_eq!(p.bg, BG);
        assert_eq!(p.grid, GRID_C);
        assert_eq!(p.axis_x, AXIS_X);
        assert_eq!(p.axis_y, AXIS_Y);
        assert_eq!(p.axis_z, AXIS_Z);
        assert_eq!(p.member, MEMBER_C);
        assert_eq!(p.node, NODE_MARKER_C);
        assert_eq!(p.selected, SELECTED_C);
        assert_eq!(p.def_member, DEF_MEMBER);
        assert_eq!(p.def_node, DEF_NODE);
        assert_eq!(p.support, SUPPORT_C);
        assert_eq!(p.load_f, LOAD_F_C);
        assert_eq!(p.load_m, LOAD_M_C);
        assert_eq!(p.member_load, MEMBER_LOAD_C);
        assert_eq!(p.label, LABEL_C);
        assert_eq!(p.help, HELP_C);
        // The diagram legend box keeps its historical dark fill.
        assert_eq!(
            p.legend_bg,
            egui::Color32::from_rgba_premultiplied(20, 20, 26, 200)
        );
        assert_eq!(p.legend_border, GRID_C);
    }

    /// The light theme must actually differ from the dark one on the canvas
    /// colours (a near-white background with dark geometry), and every
    /// glyph colour must stay distinguishable from the light background.
    #[test]
    fn light_palette_is_a_real_light_theme() {
        let d = ViewportPalette::dark();
        let l = ViewportPalette::light();
        assert_ne!(l.bg, d.bg);
        // Light background is bright; dark geometry is dark.
        assert!(l.bg.r() > 200 && l.bg.g() > 200 && l.bg.b() > 200);
        assert!(l.member.r() < 120 && l.member.g() < 120 && l.member.b() < 160);
        // Annotation text is dark on the light canvas.
        assert!(l.label.r() < 100 && l.help.r() < 130);
        // Axis colours stay legible: none of them is near-white.
        for c in [
            l.axis_x,
            l.axis_y,
            l.axis_z,
            l.support,
            l.load_f,
            l.load_m,
            l.member_load,
            l.node,
            l.def_node,
            l.def_member,
        ] {
            assert!(
                c.r() < 240 || c.g() < 240 || c.b() < 240,
                "{c:?} too close to white"
            );
        }
        // The light legend box is a light fill with a visible border.
        assert_ne!(l.legend_bg, d.legend_bg);
        assert_ne!(l.legend_border, d.legend_border);
    }

    #[test]
    fn for_theme_selects_the_matching_palette() {
        assert_eq!(ViewportPalette::for_theme(true), ViewportPalette::dark());
        assert_eq!(ViewportPalette::for_theme(false), ViewportPalette::light());
    }

    /// The dark text palette reproduces the historical semantic constants
    /// exactly.
    #[test]
    fn dark_text_palette_matches_legacy_constants() {
        let t = TextPalette::dark();
        assert_eq!(t.label, LABEL_C);
        assert_eq!(t.help, HELP_C);
        assert_eq!(t.stale, STALE_C);
        assert_eq!(t.error, ERROR_C);
        assert_eq!(t.ok, SUPPORT_C);
    }

    /// The light text palette must actually differ from the dark one, and
    /// every colour must be dark enough to read on the light egui panels
    /// (relative luminance well below mid-grey).
    #[test]
    fn light_text_palette_is_legible_on_light_chrome() {
        let d = TextPalette::dark();
        let l = TextPalette::light();
        assert_ne!(l, d);
        for c in [l.label, l.help, l.stale, l.error, l.ok] {
            assert!(
                luminance(c) < 0.30,
                "{c:?} too bright for light chrome (luminance {})",
                luminance(c)
            );
        }
        // The dark text colours stay bright on the dark chrome.
        for c in [d.label, d.help, d.stale, d.error, d.ok] {
            assert!(
                luminance(c) > 0.20,
                "{c:?} too dim for dark chrome (luminance {})",
                luminance(c)
            );
        }
    }

    #[test]
    fn text_for_theme_selects_the_matching_palette() {
        assert_eq!(TextPalette::for_theme(true), TextPalette::dark());
        assert_eq!(TextPalette::for_theme(false), TextPalette::light());
    }

    // ── Typography scale + chrome metrics (Phase 159-D) ─────────────────

    /// The scale is strictly ordered and the font helpers carry the matching
    /// size / family, so a module cannot silently drift to an ad-hoc size.
    #[test]
    fn typography_scale_is_ordered_and_centralised() {
        assert!(TEXT_HEADER > TEXT_BODY);
        assert!(TEXT_BODY > TEXT_SMALL);
        assert!(TEXT_MONO > 0.0);

        assert_eq!(body_font().size, TEXT_BODY);
        assert_eq!(body_font().family, egui::FontFamily::Proportional);
        assert_eq!(
            egui::FontId::monospace(TEXT_MONO).family,
            egui::FontFamily::Monospace
        );

        assert!(ROW_HEIGHT >= TEXT_HEADER, "a header row must fit its text");
        assert!(ICON_SIZE > 0.0 && ICON_SIZE <= ROW_HEIGHT);

        // The RichText helpers must not panic and must carry body-sized text.
        let _ = header("h");
        let _ = body("b");
        let _ = small("s");
        let _ = mono("m");
    }

    /// The accent must be theme-specific, and its on-accent text must stay
    /// legible on top of it (a real WCAG-style contrast check).
    #[test]
    fn accent_is_theme_specific_with_legible_foreground() {
        let d = accent(true);
        let l = accent(false);
        assert_ne!(d, l, "the accent differs between themes");
        for (a, on) in [(d, on_accent(true)), (l, on_accent(false))] {
            let (hi, lo) = {
                let (la, lon) = (luminance(a), luminance(on));
                if la >= lon { (la, lon) } else { (lon, la) }
            };
            let ratio = (hi + 0.05) / (lo + 0.05);
            assert!(ratio > 4.0, "accent/on-accent contrast too low: {ratio}");
        }
    }

    /// The custom-chrome helpers must be theme-specific and stay within the
    /// theme's accent / warning-red family (no ad-hoc window colours).
    #[test]
    fn chrome_window_helpers_are_theme_specific() {
        // The resize-grip hover is the accent at the requested alpha.
        assert_eq!(accent_alpha(true, 70).a(), 70);
        assert_ne!(accent_alpha(true, 70), accent_alpha(false, 70));

        // The close-button hover is translucent and red-dominant, and differs
        // between themes.
        for c in [close_hover(true), close_hover(false)] {
            assert!(c.a() > 0, "close hover must be visible: {c:?}");
            assert!(c.r() > c.g() && c.r() > c.b(), "not red: {c:?}");
        }
        assert_ne!(close_hover(true), close_hover(false));
        // Its glyph stays bright on the hover fill.
        for c in [close_hover_fg(true), close_hover_fg(false)] {
            assert!(c.r() > 200 && c.g() > 200 && c.b() > 200, "{c:?}");
        }
    }

    /// `apply_theme` must install the accent for selection and a *distinct*,
    /// translucent hover tint — in BOTH the dark and the light theme.
    #[test]
    fn apply_theme_installs_accent_hover_and_selection_in_both_themes() {
        for dark in [true, false] {
            egui::__run_test_ctx(|ctx| {
                apply_theme(ctx, dark);
                let v = ctx.global_style().visuals.clone();
                assert_eq!(v.selection.bg_fill, accent(dark));
                assert_eq!(v.selection.stroke.color, on_accent(dark));
                assert_eq!(v.hyperlink_color, accent(dark));
                // Hover is translucent and distinct from both the resting
                // widget fill and the solid selection fill.
                assert!(v.widgets.hovered.weak_bg_fill.a() > 0);
                assert_ne!(v.widgets.hovered.weak_bg_fill, v.widgets.inactive.bg_fill);
                assert_ne!(v.widgets.hovered.weak_bg_fill, v.selection.bg_fill);
                assert_ne!(
                    v.widgets.active.weak_bg_fill,
                    v.widgets.hovered.weak_bg_fill
                );
            });
        }
    }

    /// The shared panel-header helper must paint headlessly (with trailing
    /// controls) and must not fire a click on its own.
    #[test]
    fn panel_header_paints_headlessly() {
        egui::__run_test_ctx(|ctx| {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::pos2(0.0, 0.0),
                    egui::vec2(400.0, 200.0),
                )),
                ..Default::default()
            };
            let mut clicked = false;
            crate::ui::discard_output(ctx.run_ui(input, |root| {
                egui::CentralPanel::default().show(root, |ui| {
                    panel_header(ui, super::icons::panel_left, "Project", |ui| {
                        if ui.button("\u{25c0} Hide").clicked() {
                            clicked = true;
                        }
                    });
                });
            }));
            assert!(!clicked, "a freshly drawn header is not clicked");
        });
    }

    // ── Design language (G2) ────────────────────────────────────────────

    /// Badge labels are the registry word family; colours are semantic
    /// and theme-specific, and the ribbon dot shares the partial token.
    #[test]
    fn status_badge_labels_and_colours() {
        use VerificationStatus::*;
        assert_eq!(status_label(Verified), "verified");
        assert_eq!(status_label(VerifiedSecondary), "verified (secondary)");
        assert_eq!(status_label(Partial), "partial");
        assert_eq!(status_label(Unverified), "unverified");
        for dark in [true, false] {
            assert_eq!(status_color(Partial, dark), partial_color(dark));
            assert_eq!(status_color(Unverified, dark), unverified_color(dark));
            assert_eq!(status_color(Verified, dark), verified_color(dark));
            assert_eq!(status_color(VerifiedSecondary, dark), verified_color(dark));
            assert_ne!(partial_color(dark), unverified_color(dark));
            assert_ne!(partial_color(dark), verified_color(dark));
        }
        // Dark partial amber is the historical ribbon-dot colour.
        assert_eq!(partial_color(true), STALE_C);
        assert_ne!(partial_color(false), partial_color(true));
    }

    /// NG red keeps the historical dark value and darkens for light.
    #[test]
    fn ng_color_keeps_legacy_dark_value() {
        assert_eq!(ng_color(true), egui::Color32::from_rgb(230, 80, 60));
        assert_ne!(ng_color(false), ng_color(true));
        assert!(luminance(ng_color(false)) < luminance(ng_color(true)));
    }

    /// The width ladder is ordered and the standard step is the former
    /// 620 (the 640 dialogs joined it in G2).
    #[test]
    fn dialog_width_ladder_is_ordered() {
        const _: () = assert!(DIALOG_WIDTH_NARROW < DIALOG_WIDTH_STANDARD);
        const _: () = assert!(DIALOG_WIDTH_STANDARD < DIALOG_WIDTH_WIDE);
        assert_eq!(DIALOG_WIDTH_STANDARD, 620.0);
        assert_eq!(super::super::dock::DIALOG_MAX_WIDTH, DIALOG_WIDTH_WIDE);
    }

    /// `apply_theme` installs the typography ladder into the Style.
    #[test]
    fn apply_theme_installs_text_style_ladder() {
        for dark in [true, false] {
            let ctx = egui::Context::default();
            apply_theme(&ctx, dark);
            let style = ctx.global_style();
            let size = |t: egui::TextStyle| style.text_styles[&t].size;
            assert_eq!(size(egui::TextStyle::Heading), TEXT_HEADER);
            assert_eq!(size(egui::TextStyle::Body), TEXT_BODY);
            assert_eq!(size(egui::TextStyle::Button), TEXT_BODY);
            assert_eq!(size(egui::TextStyle::Small), TEXT_SMALL);
            assert_eq!(size(egui::TextStyle::Monospace), TEXT_MONO);
        }
    }

    /// Footer: Escape dismisses (Close / Cancel), no click means no
    /// outcome, and Enter confirms the primary button (G3 closure;
    /// no text-edit focus in this harness).
    #[test]
    fn footer_escape_dismisses_enter_confirms_primary() {
        let run = |key: Option<egui::Key>| {
            let mut outcomes = (FooterOutcome::default(), FooterOutcome::default());
            egui::__run_test_ctx(|ctx| {
                let mut input = egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::pos2(0.0, 0.0),
                        egui::vec2(400.0, 200.0),
                    )),
                    ..Default::default()
                };
                if let Some(key) = key {
                    input.events.push(egui::Event::Key {
                        key,
                        physical_key: None,
                        pressed: true,
                        repeat: false,
                        modifiers: egui::Modifiers::NONE,
                    });
                }
                crate::ui::discard_output(ctx.run_ui(input, |root| {
                    egui::CentralPanel::default().show(root, |ui| {
                        outcomes.0 = apply_close_footer(ui, true);
                        outcomes.1 = ok_apply_cancel_footer(ui, true);
                    });
                }));
            });
            outcomes
        };
        let (a, b) = run(None);
        assert_eq!(a, FooterOutcome::default());
        assert_eq!(b, FooterOutcome::default());
        let (a, b) = run(Some(egui::Key::Escape));
        assert!(a.close && !a.apply, "Escape = Close: {a:?}");
        assert!(b.cancel && !b.ok && !b.apply, "Escape = Cancel: {b:?}");
        let (a, b) = run(Some(egui::Key::Enter));
        assert!(a.apply && !a.close, "Enter = Apply (primary): {a:?}");
        assert!(b.ok && !b.apply && !b.cancel, "Enter = OK (primary): {b:?}");
    }

    /// G4: Enter/Escape landing in the same frame as an IME preedit /
    /// commit belong to the composition, not to the dialog footer.
    #[test]
    fn footer_ignores_enter_escape_during_ime() {
        let run = |key: egui::Key, ime: egui::ImeEvent| {
            let mut outcome = FooterOutcome::default();
            egui::__run_test_ctx(|ctx| {
                let input = egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::pos2(0.0, 0.0),
                        egui::vec2(400.0, 200.0),
                    )),
                    events: vec![
                        egui::Event::Ime(ime.clone()),
                        egui::Event::Key {
                            key,
                            physical_key: None,
                            pressed: true,
                            repeat: false,
                            modifiers: egui::Modifiers::NONE,
                        },
                    ],
                    ..Default::default()
                };
                crate::ui::discard_output(ctx.run_ui(input, |root| {
                    egui::CentralPanel::default().show(root, |ui| {
                        outcome = ok_apply_cancel_footer(ui, true);
                    });
                }));
            });
            outcome
        };
        let preedit = || egui::ImeEvent::Preedit {
            text: "yun".to_string(),
            active_range_chars: None,
        };
        assert_eq!(
            run(egui::Key::Enter, preedit()),
            FooterOutcome::default(),
            "IME Enter must not confirm"
        );
        assert_eq!(
            run(egui::Key::Escape, preedit()),
            FooterOutcome::default(),
            "IME Escape must not cancel"
        );
        assert_eq!(
            run(egui::Key::Enter, egui::ImeEvent::Commit("运行".to_string())),
            FooterOutcome::default(),
            "commit-frame Enter must not confirm"
        );
    }

    /// Badges, warning rows, reset and numeric helpers paint headlessly
    /// in both themes without firing.
    #[test]
    fn design_language_widgets_paint_headlessly() {
        for dark in [true, false] {
            egui::__run_test_ctx(|ctx| {
                apply_theme(ctx, dark);
                let input = egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::pos2(0.0, 0.0),
                        egui::vec2(620.0, 400.0),
                    )),
                    ..Default::default()
                };
                let mut v = 1.5f64;
                let mut clicked = false;
                crate::ui::discard_output(ctx.run_ui(input, |root| {
                    egui::CentralPanel::default().show(root, |ui| {
                        for status in [
                            VerificationStatus::Verified,
                            VerificationStatus::VerifiedSecondary,
                            VerificationStatus::Partial,
                            VerificationStatus::Unverified,
                        ] {
                            status_badge(ui, status, Some("GB 50017-2017 Table 4.4.1"));
                        }
                        partial_badge(ui);
                        provenance_badge(ui, None);
                        warning_row(ui, "check the printed standard");
                        clicked |= reset_button(ui, true);
                        clicked |= reset_code_button(ui, false);
                        num_row(ui, 140.0, "Kx", &mut v, 0.01);
                        coeff_grid(ui, &[], vec![("k", &mut v)], "g2_test_grid", |_| "k factor");
                    });
                }));
                assert!(!clicked);
                assert_eq!(v, 1.5);
            });
        }
    }
}
