//! Persistence as seen by the GUI: the project file format (crate
//! `structural-model`, re-exported unchanged) plus the GUI's own settings
//! and layout file (window geometry, theme, language, dock layout, render
//! quality), which stays in the app because it describes the GUI.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use nx_i18n::trf;

pub use structural_model::persistence::*;

// ── App settings ─────────────────────────────────────────────────────

/// Window geometry persisted between sessions, in **native points**
/// (OS logical points, i.e. before the G2 interface zoom factor is
/// applied — see `main.rs`, which divides/multiplies by the zoom when
/// capturing/restoring so a 125% interface does not shrink the window
/// a little more on every launch).
///
/// `x` / `y` / `maximized` are additive (GUI round G4): absent in older
/// settings files → the window opens wherever the OS puts it, not
/// maximized; written only when known / true, so older files stay
/// byte-for-byte unchanged until the window is moved.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WindowPrefs {
    pub width: f32,
    pub height: f32,
    /// Outer-window position (native points, monitor space; negative
    /// values are legitimate on multi-monitor desktops).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub x: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y: Option<f32>,
    /// Whether the window was maximized at exit.  `width`/`height`/`x`/`y`
    /// always hold the last *restored* (non-maximized) geometry.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub maximized: bool,
}

impl WindowPrefs {
    /// Smallest / largest restored size accepted from a settings file
    /// (code defaults; the live window enforces its own minimum).
    pub const MIN_SIZE: [f32; 2] = [700.0, 450.0];
    pub const MAX_SIZE: [f32; 2] = [16384.0, 16384.0];
    /// Positions further out than this are treated as corrupt, not as a
    /// far-away monitor (no real desktop is 30 000 points wide).
    pub const MAX_POSITION: f32 = 30_000.0;

    /// Clamp / drop implausible values from a hand-edited or stale
    /// settings file.  `None` when the size itself is unusable.
    pub fn sanitized(self) -> Option<Self> {
        if !self.width.is_finite() || !self.height.is_finite() {
            return None;
        }
        let pos = |v: Option<f32>| v.filter(|v| v.is_finite() && v.abs() <= Self::MAX_POSITION);
        let (x, y) = match (pos(self.x), pos(self.y)) {
            (Some(x), Some(y)) => (Some(x), Some(y)),
            _ => (None, None),
        };
        Some(Self {
            width: self.width.clamp(Self::MIN_SIZE[0], Self::MAX_SIZE[0]),
            height: self.height.clamp(Self::MIN_SIZE[1], Self::MAX_SIZE[1]),
            x,
            y,
            maximized: self.maximized,
        })
    }

    /// The position to restore to, if any.  A saved position is dropped
    /// only when the window would be *clearly* unreachable (entirely
    /// left of / above the desktop origin, or more than two monitor
    /// widths/heights out — e.g. a since-unplugged third display).
    /// An adjacent second monitor cannot be told apart from an
    /// unplugged one without a monitor list (egui exposes only the
    /// current monitor's size), so those positions are kept — partial,
    /// see the G4 real-machine checklist for the rescue shortcut.
    pub fn restore_position(&self, monitor: Option<[f32; 2]>) -> Option<[f32; 2]> {
        let (x, y) = (self.x?, self.y?);
        // One monitor of slack in the negative directions too: a
        // display left of / above the primary has negative coordinates.
        let (mw, mh) = match monitor {
            Some([mw, mh]) if mw > 0.0 && mh > 0.0 => (mw, mh),
            _ => (1920.0, 1080.0),
        };
        if x + self.width < -mw + 80.0
            || y + self.height < -mh + 40.0
            || x >= 2.0 * mw
            || y >= 2.0 * mh
        {
            return None;
        }
        Some([x, y])
    }
}

/// Interface font-size steps (GUI round G2): whole-window zoom factors
/// offered in View Options, persisted as [`AppSettings::font_scale`].
/// Code defaults, GUI-editable; a hand-edited settings value snaps to
/// the nearest step.
pub const FONT_SCALES: [f32; 4] = [0.9, 1.0, 1.1, 1.25];

/// Default interface font scale (no zoom).
pub const DEFAULT_FONT_SCALE: f32 = 1.0;

/// Snap an arbitrary (hand-edited / stale) font scale to the nearest
/// offered step; non-finite values fall back to the default.
pub fn snap_font_scale(v: f32) -> f32 {
    if !v.is_finite() {
        return DEFAULT_FONT_SCALE;
    }
    FONT_SCALES
        .into_iter()
        .min_by(|a, b| (a - v).abs().total_cmp(&(b - v).abs()))
        .unwrap_or(DEFAULT_FONT_SCALE)
}

/// Navigation preferences (GUI round G1): the start page, the recent-file
/// list it shows, and the command palette's recent / favourite commands.
///
/// Additive `AppSettings` field: absent in older settings files → defaults
/// (start page on, empty lists); written only when it differs from the
/// defaults, so older files stay byte-for-byte unchanged until the user
/// opens a project or runs a command.  Every code-derived cap here is
/// GUI-editable on the start page （最近文件上限） with the defaults below.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NavPrefs {
    /// Show the start page on launch (skipped when a project file is
    /// given on the command line).  Default on; the start page itself and
    /// the Ribbon 首页 button can turn it off / reopen it any time.
    #[serde(default = "default_true")]
    pub show_start_page: bool,
    /// Most recently opened / saved project paths, newest first.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub recent_files: Vec<String>,
    /// Maximum entries kept in [`recent_files`](Self::recent_files)
    /// (GUI-editable on the start page, clamped to `1..=50`).
    #[serde(default = "default_recent_limit")]
    pub recent_limit: usize,
    /// Most recently executed command ids (`Command::id`), newest first.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub recent_commands: Vec<String>,
    /// Favourite command ids, in the order they were starred.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub favorite_commands: Vec<String>,
}

/// `true` default for serde bool fields that default on.
fn default_true() -> bool {
    true
}

/// Default recent-file cap (GUI-editable, see [`NavPrefs::recent_limit`]).
fn default_recent_limit() -> usize {
    NavPrefs::DEFAULT_RECENT_LIMIT
}

impl Default for NavPrefs {
    fn default() -> Self {
        Self {
            show_start_page: true,
            recent_files: Vec::new(),
            recent_limit: Self::DEFAULT_RECENT_LIMIT,
            recent_commands: Vec::new(),
            favorite_commands: Vec::new(),
        }
    }
}

impl NavPrefs {
    /// Default cap for the recent-file list.
    pub const DEFAULT_RECENT_LIMIT: usize = 10;
    /// Cap for the recent-command list (palette section).
    pub const RECENT_COMMAND_LIMIT: usize = 12;
    /// Cap for the favourite-command list (palette section).
    pub const FAVORITE_LIMIT: usize = 32;

    /// Whether these are exactly the defaults (then nothing is written).
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Clamp / de-duplicate values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        self.recent_limit = self.recent_limit.clamp(1, 50);
        dedupe_keep_first(&mut self.recent_files);
        self.recent_files.truncate(self.recent_limit);
        dedupe_keep_first(&mut self.recent_commands);
        self.recent_commands.truncate(Self::RECENT_COMMAND_LIMIT);
        dedupe_keep_first(&mut self.favorite_commands);
        self.favorite_commands.truncate(Self::FAVORITE_LIMIT);
        self
    }

    /// Record `path` as the most recent project file (moved to the front
    /// when already listed, capped at [`recent_limit`](Self::recent_limit)).
    /// Returns whether the list changed.
    pub fn push_recent_file(&mut self, path: &str) -> bool {
        push_front_capped(&mut self.recent_files, path, self.recent_limit.max(1))
    }

    /// Drop `path` from the recent-file list.  Returns whether it was there.
    pub fn remove_recent_file(&mut self, path: &str) -> bool {
        let before = self.recent_files.len();
        self.recent_files.retain(|p| p != path);
        self.recent_files.len() != before
    }

    /// Record a command id as most recently used.  Returns whether the
    /// list changed (re-running the newest command changes nothing).
    pub fn push_recent_command(&mut self, id: &str) -> bool {
        push_front_capped(&mut self.recent_commands, id, Self::RECENT_COMMAND_LIMIT)
    }

    /// Whether command `id` is a favourite.
    pub fn is_favorite(&self, id: &str) -> bool {
        self.favorite_commands.iter().any(|f| f == id)
    }

    /// Star / unstar command `id`; returns the new favourite state.
    pub fn toggle_favorite(&mut self, id: &str) -> bool {
        if let Some(i) = self.favorite_commands.iter().position(|f| f == id) {
            self.favorite_commands.remove(i);
            false
        } else {
            self.favorite_commands.push(id.to_string());
            self.favorite_commands.truncate(Self::FAVORITE_LIMIT);
            true
        }
    }
}

/// Move-or-insert `value` at the front of `list`, capped at `limit`.
/// Empty values are ignored.  Returns whether the list changed.
fn push_front_capped(list: &mut Vec<String>, value: &str, limit: usize) -> bool {
    if value.trim().is_empty() {
        return false;
    }
    if list.first().is_some_and(|v| v == value) && list.len() <= limit {
        return false;
    }
    list.retain(|v| v != value);
    list.insert(0, value.to_string());
    list.truncate(limit);
    true
}

/// Remove duplicates and blank entries, keeping the first occurrence.
fn dedupe_keep_first(list: &mut Vec<String>) {
    let mut seen = std::collections::HashSet::new();
    list.retain(|v| !v.trim().is_empty() && seen.insert(v.clone()));
}

/// Autosave preferences (L1): periodic autosave + crash-recovery
/// prompt.  Additive `AppSettings` field: absent → defaults (on,
/// every 5 minutes, both GUI-editable with reset in View Options);
/// written only when non-default.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AutosavePrefs {
    #[serde(default = "default_true")]
    pub enabled: bool,
    /// Interval in minutes (GUI-editable, clamped 0.5..=120).
    #[serde(default = "default_autosave_interval")]
    pub interval_min: f64,
}

fn default_autosave_interval() -> f64 {
    AutosavePrefs::DEFAULT_INTERVAL_MIN
}

impl Default for AutosavePrefs {
    fn default() -> Self {
        Self {
            enabled: true,
            interval_min: Self::DEFAULT_INTERVAL_MIN,
        }
    }
}

impl AutosavePrefs {
    pub const DEFAULT_ENABLED: bool = true;
    pub const DEFAULT_INTERVAL_MIN: f64 = 5.0;
    pub const INTERVAL_RANGE: std::ops::RangeInclusive<f64> = 0.5..=120.0;
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn sanitized(mut self) -> Self {
        if !self.interval_min.is_finite() {
            self.interval_min = Self::DEFAULT_INTERVAL_MIN;
        }
        self.interval_min = self
            .interval_min
            .clamp(*Self::INTERVAL_RANGE.start(), *Self::INTERVAL_RANGE.end());
        self
    }
    pub fn interval(&self) -> std::time::Duration {
        std::time::Duration::from_secs_f64(self.sanitized().interval_min * 60.0)
    }
}

/// Autosave file next to a project file: `<stem>.autosave.saproject`
/// in the same directory (L1).  For an untitled project the caller
/// passes the config-dir fallback from [`untitled_autosave_path`].
pub fn autosave_path_for(project: &Path) -> PathBuf {
    let stem = project
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "project".to_string());
    project.with_file_name(format!("{stem}.autosave.saproject"))
}

/// Autosave location for a project with no file yet: beside the
/// settings file (config directory).
pub fn untitled_autosave_path(settings: &Path) -> PathBuf {
    settings.with_file_name("untitled.autosave.saproject")
}

/// L1 crash-recovery check: the autosave file to offer for recovery,
/// when it exists and is newer than the project file (or the project
/// file is missing).  Never overwrites anything by itself.
pub fn recovery_candidate(project: &Path) -> Option<PathBuf> {
    let auto = autosave_path_for(project);
    let auto_time = std::fs::metadata(&auto).ok()?.modified().ok()?;
    match std::fs::metadata(project).and_then(|m| m.modified()) {
        Ok(proj_time) if auto_time <= proj_time => None,
        _ => Some(auto),
    }
}

/// Application settings persisted outside of any project.
///
/// Kept deliberately small: the chrome theme plus the cheaply captured window
/// size.  The **layout preset** (panel widths / dock height / collapsed
/// flags) is stored alongside these fields in the same file under the
/// `"layout"` key — see [`LayoutPrefs`], [`save_layout`] and
/// [`load_layout_or_default`].  It is kept as a separate top-level key (not a
/// field of this struct) so that both writers cooperate without either
/// clobbering the other's keys.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AppSettings {
    /// egui chrome theme (`true` = dark).
    #[serde(default = "default_dark_mode")]
    pub dark_mode: bool,
    /// Last window size, if known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub window: Option<WindowPrefs>,
    /// Path of the most recently opened / saved project, if any.
    ///
    /// Additive, optional field: skipped when `None` (so settings files
    /// written before this field existed stay byte-for-byte unchanged) and
    /// defaulting to `None` when absent (so old files still load).  It lets
    /// **Open** / **Save** work immediately on the next launch — and prefills
    /// the "Project file" path field — instead of dead-ending with "no file
    /// path".
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_project_path: Option<String>,
    /// UI language code (`"zh"` / `"en"`).
    ///
    /// Additive, optional field: absent (older settings files, or a fresh
    /// install) means the default language, Chinese; it is written only once
    /// the user picks a language, so older files stay byte-for-byte
    /// unchanged until then.  Unknown codes also fall back to Chinese.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub language: Option<String>,
    /// GPU backend for the 3-D viewport (`"wgpu"` / `"glow"`), applied at
    /// the next launch.
    ///
    /// Additive, optional field (GUI optimisation round): absent means the
    /// default, wgpu (DX12 on Windows); `"glow"` selects the OpenGL fallback.
    /// Written only once the user picks a backend.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gpu_backend: Option<String>,
    /// 3-D render-quality settings (View ▸ Render quality).  Additive: absent
    /// → defaults; written only when they differ from the defaults.
    #[serde(
        default,
        skip_serializing_if = "crate::display::RenderQuality::is_default"
    )]
    pub render: crate::display::RenderQuality,
    /// Viewport view options (corner axes, origin axes, view cube / tabs,
    /// perspective).  Additive (view-options round): absent → defaults;
    /// written only when they differ from the defaults.
    #[serde(default, skip_serializing_if = "crate::display::ViewPrefs::is_default")]
    pub view: crate::display::ViewPrefs,
    /// Snap settings (snap & views round).  Additive: absent → defaults;
    /// written only when they differ from the defaults.
    #[serde(
        default,
        skip_serializing_if = "structural_model::snap::SnapPrefs::is_default"
    )]
    pub snap: structural_model::snap::SnapPrefs,
    /// Direct-modeling preferences (M1: work plane / offset, default
    /// section / material, plate thickness, coincident tolerance).
    /// Additive: absent → defaults; written only when they differ.
    #[serde(
        default,
        skip_serializing_if = "structural_model::modeling::DrawPrefs::is_default"
    )]
    pub draw: structural_model::modeling::DrawPrefs,
    /// Parametric-drive preferences (MODELING M3: grid / storey drive
    /// tolerance, move-nodes checkbox, storey drive mode).  Additive:
    /// absent → defaults; written only when they differ.
    #[serde(
        default,
        skip_serializing_if = "structural_model::storey::ParamPrefs::is_default"
    )]
    pub param: structural_model::storey::ParamPrefs,
    /// Last capture / animation export directory (tail round H).
    /// Additive, optional field: skipped when `None`, so older settings
    /// files stay byte-for-byte unchanged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub capture_dir: Option<String>,
    /// Update-check preferences (release D3): automatic-check toggle,
    /// last-check time, skipped version.  Additive: absent → defaults
    /// (check enabled); written only when they differ from the defaults.
    #[serde(
        default,
        skip_serializing_if = "crate::update::UpdatePrefs::is_default"
    )]
    pub update: crate::update::UpdatePrefs,
    /// AI assistant preferences (AI round 1): provider preset, base URL,
    /// model, temperature, timeout — and the API key, which lives **only**
    /// here (local settings file, plaintext at rest; never in a project,
    /// log, report or prompt).  Additive: absent → defaults; written only
    /// when they differ from the defaults.
    #[serde(default, skip_serializing_if = "crate::ai::AiPrefs::is_default")]
    pub ai: crate::ai::AiPrefs,
    /// Navigation preferences (GUI round G1): start page toggle, recent
    /// files, palette recent / favourite commands.  Additive: absent →
    /// defaults (start page on); written only when non-default.
    #[serde(default, skip_serializing_if = "NavPrefs::is_default")]
    pub nav: NavPrefs,
    /// Interface font scale (GUI round G2): one of [`FONT_SCALES`],
    /// applied as the egui zoom factor.  Additive, optional field:
    /// absent (older settings files) means 1.0; written only once the
    /// user picks a step, so older files stay byte-for-byte unchanged
    /// until then.  Hand-edited values snap to the nearest step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub font_scale: Option<f32>,
    /// DXF import preferences (MODELING M4a): merge tolerance, arc
    /// discretisation and the layer mapping table (cross-project
    /// reuse, deliberately not in the project file).  Additive:
    /// absent → defaults; written only when they differ.
    #[serde(
        default,
        skip_serializing_if = "structural_model::dxf_model::DxfPrefs::is_default"
    )]
    pub dxf: structural_model::dxf_model::DxfPrefs,
    /// Table-import preferences (MODELING M4b): length-unit scale,
    /// coincident-node tolerance, error-row policy.  Additive:
    /// absent → defaults; written only when they differ.
    #[serde(
        default,
        skip_serializing_if = "structural_model::table_import::TableImportPrefs::is_default"
    )]
    pub table_import: structural_model::table_import::TableImportPrefs,
    /// IFC-import preferences (MODELING M4b): merge tolerance and
    /// extra scale on top of the file unit.  Additive: absent →
    /// defaults; written only when they differ.
    #[serde(
        default,
        skip_serializing_if = "structural_model::ifc_import::IfcImportPrefs::is_default"
    )]
    pub ifc_import: structural_model::ifc_import::IfcImportPrefs,
    /// Typical beam-load template library (L1): cross-project reuse,
    /// deliberately not in the project file (DXF layer-map precedent).
    /// Additive: absent → empty; written only when non-empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub beam_load_templates: Vec<structural_model::loads::BeamLoadTemplate>,
    /// Autosave / crash-recovery preferences (L1).  Additive: absent
    /// → defaults (on, 5 min); written only when non-default.
    #[serde(default, skip_serializing_if = "AutosavePrefs::is_default")]
    pub autosave: AutosavePrefs,
}

impl AppSettings {
    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        self.window = self.window.and_then(WindowPrefs::sanitized);
        self.font_scale = self.font_scale.map(snap_font_scale);
        self.view = self.view.sanitized();
        self.snap = self.snap.sanitized();
        self.draw = self.draw.sanitized();
        self.param = self.param.sanitized();
        self.ai = self.ai.sanitized();
        self.nav = self.nav.sanitized();
        self.dxf = self.dxf.sanitized();
        self.table_import = self.table_import.sanitized();
        self.ifc_import = self.ifc_import.sanitized();
        self.autosave = self.autosave.sanitized();
        // Drop invalid / duplicate-named templates from a hand-edited file.
        let mut seen = std::collections::HashSet::new();
        self.beam_load_templates
            .retain(|t| t.validate().is_ok() && seen.insert(t.name.trim().to_ascii_lowercase()));
        self
    }

    /// The interface font scale these settings select (absent → 1.0,
    /// hand-edited values snapped to the nearest offered step).
    pub fn ui_font_scale(&self) -> f32 {
        self.font_scale.map_or(DEFAULT_FONT_SCALE, snap_font_scale)
    }

    /// The UI language these settings select (absent / unknown → 中文).
    pub fn ui_language(&self) -> crate::i18n::Lang {
        self.language
            .as_deref()
            .and_then(crate::i18n::Lang::from_code)
            .unwrap_or(crate::i18n::Lang::Zh)
    }
}

/// Dark chrome is the historical default.
fn default_dark_mode() -> bool {
    true
}

impl Default for AppSettings {
    fn default() -> Self {
        Self {
            dark_mode: default_dark_mode(),
            window: None,
            last_project_path: None,
            language: None,
            gpu_backend: None,
            render: Default::default(),
            view: Default::default(),
            snap: Default::default(),
            draw: Default::default(),
            param: Default::default(),
            capture_dir: None,
            update: Default::default(),
            ai: Default::default(),
            nav: Default::default(),
            font_scale: None,
            dxf: Default::default(),
            table_import: Default::default(),
            ifc_import: Default::default(),
            beam_load_templates: Vec::new(),
            autosave: Default::default(),
        }
    }
}

/// Persisted panel layout preset (additive extension of the settings file).
///
/// Stored under the `"layout"` key of the settings file, next to
/// [`AppSettings`].  Every field is `#[serde(default)]`, so an older settings
/// file without the key (or without individual fields) loads cleanly with
/// defaults.  Widths / heights are `Option`: `None` means "never captured",
/// and the panels fall back to their window-fraction defaults.
///
/// The **theme** is deliberately *not* duplicated here — it already lives in
/// [`AppSettings::dark_mode`], which stays the single source of truth (the
/// theme is written by the settings save path on every toggle).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct LayoutPrefs {
    /// Width of the left Project panel (points).
    #[serde(default)]
    pub tree_width: Option<f32>,
    /// Width of the right inspector panel (points).
    #[serde(default)]
    pub inspector_width: Option<f32>,
    /// Height of the bottom Output dock (points).
    #[serde(default)]
    pub dock_height: Option<f32>,
    /// Whether the left Project panel is collapsed (Phase 159-B).
    ///
    /// Additive, `#[serde(default)]` field: a settings file written before
    /// this field existed still loads (defaulting to `false`, i.e. visible).
    #[serde(default)]
    pub tree_collapsed: bool,
    /// Whether the right inspector panel is collapsed.
    #[serde(default)]
    pub inspector_collapsed: bool,
    /// Whether the bottom dock is collapsed.
    #[serde(default)]
    pub dock_collapsed: bool,
    /// Active right-panel mode (Phase 159-D), stored as an index into the UI's
    /// `RightPanelMode::ALL` list.
    ///
    /// Additive, `#[serde(default)]`, `Option`: settings files written before
    /// this field load with `None`, and an out-of-range value is tolerated by
    /// the reader (which falls back to the default mode).
    ///
    /// A legacy settings file may still carry the retired `workspace_tab` key
    /// (the centre is now driven by the work module, so that view state is no
    /// longer persisted): this struct does **not** use `deny_unknown_fields`,
    /// so such a key is simply ignored on load.
    #[serde(default)]
    pub right_panel_mode: Option<u8>,
}

impl LayoutPrefs {
    /// Clamp panel sizes from a hand-edited settings file; non-finite
    /// values fall back to "never captured" (window-fraction defaults).
    pub fn sanitized(mut self) -> Self {
        let clamp =
            |v: Option<f32>, lo: f32, hi: f32| v.filter(|v| v.is_finite()).map(|v| v.clamp(lo, hi));
        self.tree_width = clamp(self.tree_width, 120.0, 1200.0);
        self.inspector_width = clamp(self.inspector_width, 160.0, 1400.0);
        self.dock_height = clamp(self.dock_height, 60.0, 900.0);
        self
    }
}

/// The per-user settings file path.
///
/// Resolved without any extra dependency:
///
/// * Windows: `%APPDATA%\section-properties\settings.json`
/// * otherwise: `$XDG_CONFIG_HOME/section-properties/settings.json`, or
///   `$HOME/.config/section-properties/settings.json`
/// * fallback (neither env var set): `section-properties-settings.json` in the
///   current working directory.
pub fn settings_path() -> PathBuf {
    let base = if cfg!(windows) {
        std::env::var_os("APPDATA").map(PathBuf::from)
    } else {
        std::env::var_os("XDG_CONFIG_HOME")
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))
    };
    match base {
        Some(dir) => dir.join("section-properties").join("settings.json"),
        None => PathBuf::from("section-properties-settings.json"),
    }
}

/// Load settings from `path`, falling back to [`AppSettings::default`].
///
/// A *missing* file is not an error (first run) and produces no warning.  A
/// file that exists but cannot be read or parsed also yields defaults, but the
/// problem is returned as the second tuple element so the caller can surface
/// it (e.g. in the message dock) rather than silently swallowing it.
pub fn load_settings_or_default(path: &Path) -> (AppSettings, Option<String>) {
    match std::fs::read_to_string(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => (AppSettings::default(), None),
        Err(e) => (
            AppSettings::default(),
            Some(trf!(
                "could not read {} ({e})",
                "无法读取 {}（{e}）",
                path.display()
            )),
        ),
        Ok(text) => match serde_json::from_str::<AppSettings>(&text) {
            Ok(settings) => (settings.sanitized(), None),
            Err(e) => {
                // G4: a `.bak` copy (kept by the writers before they
                // overwrite an unparsable file) still beats defaults —
                // it may hold the AI key / recent files.
                if let Some(settings) = load_backup_settings(path) {
                    return (
                        settings,
                        Some(trf!(
                            "settings file {} is corrupt ({e}); restored the backup copy",
                            "设置文件 {} 已损坏（{e}）；已恢复备份副本",
                            path.display()
                        )),
                    );
                }
                (
                    AppSettings::default(),
                    Some(trf!(
                        "settings file {} is corrupt ({e})",
                        "设置文件 {} 已损坏（{e}）",
                        path.display()
                    )),
                )
            }
        },
    }
}

/// Backup copy kept next to an unparsable settings file.
fn backup_path(path: &Path) -> PathBuf {
    let mut bak = path.to_path_buf();
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "settings.json".to_string());
    bak.set_file_name(format!("{name}.bak"));
    bak
}

/// Before overwriting `path`, preserve a copy when the existing file
/// does not parse as JSON — otherwise the first save after a corrupt
/// file appears (layout capture runs every session) would silently
/// destroy whatever was recoverable in it, AI key included.  An
/// existing backup is kept (it is the older, likelier-good copy).
fn backup_if_corrupt(path: &Path) {
    let Ok(text) = std::fs::read_to_string(path) else {
        return;
    };
    if serde_json::from_str::<serde_json::Value>(&text).is_ok() {
        return;
    }
    let bak = backup_path(path);
    if !bak.exists() {
        let _ = std::fs::copy(path, &bak);
    }
}

/// Settings from the `.bak` copy, if it exists and parses.
fn load_backup_settings(path: &Path) -> Option<AppSettings> {
    let text = std::fs::read_to_string(backup_path(path)).ok()?;
    serde_json::from_str::<AppSettings>(&text)
        .ok()
        .map(AppSettings::sanitized)
}

/// Save settings to `path` (creating the parent directory if needed).
///
/// The additive `"layout"` key written by [`save_layout`] is preserved: this
/// function serializes the [`AppSettings`] fields and re-attaches any
/// existing `"layout"` value, so the two writers never clobber each other.
pub fn save_settings(path: &Path, settings: &AppSettings) -> Result<(), PersistenceError> {
    let mut json =
        serde_json::to_value(settings).map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    if let Some(layout) = read_layout_value(path)
        && let Some(obj) = json.as_object_mut()
    {
        obj.insert("layout".to_string(), layout);
    }
    // The dock layout (GUI optimisation round) is preserved the same way.
    if let Some(dock) = read_settings_key(path, "dock")
        && let Some(obj) = json.as_object_mut()
    {
        obj.insert("dock".to_string(), dock);
    }
    let text = serde_json::to_string_pretty(&json)
        .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    backup_if_corrupt(path);
    write_atomic(path, &text)
}

/// Load the persisted layout preset from the settings file at `path`.
///
/// A **missing** `"layout"` key (every settings file written before layout
/// presets existed) is not an error and yields [`LayoutPrefs::default`].  A
/// key that is present but malformed also yields defaults, with the problem
/// returned as the second tuple element so the caller can surface it rather
/// than silently swallow it.
pub fn load_layout_or_default(path: &Path) -> (LayoutPrefs, Option<String>) {
    match read_layout_value(path) {
        None => (LayoutPrefs::default(), None),
        Some(value) => match serde_json::from_value::<LayoutPrefs>(value) {
            Ok(layout) => (layout.sanitized(), None),
            Err(e) => (
                LayoutPrefs::default(),
                Some(trf!(
                    "settings file {} has an invalid layout ({e})",
                    "设置文件 {} 的布局无效（{e}）",
                    path.display()
                )),
            ),
        },
    }
}

/// Merge `layout` into the settings file at `path` (read-modify-write,
/// atomic).
///
/// The existing `dark_mode` / `window` keys are preserved; a file that is
/// missing or does not parse as a JSON object starts fresh with just the
/// layout key.
pub fn save_layout(path: &Path, layout: &LayoutPrefs) -> Result<(), PersistenceError> {
    let mut root = match std::fs::read_to_string(path) {
        Ok(text) => match serde_json::from_str::<serde_json::Value>(&text) {
            Ok(serde_json::Value::Object(map)) => serde_json::Value::Object(map),
            _ => serde_json::Value::Object(serde_json::Map::new()),
        },
        Err(_) => serde_json::Value::Object(serde_json::Map::new()),
    };
    let value =
        serde_json::to_value(layout).map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    if let Some(obj) = root.as_object_mut() {
        obj.insert("layout".to_string(), value);
    }
    let text = serde_json::to_string_pretty(&root)
        .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    backup_if_corrupt(path);
    write_atomic(path, &text)
}

/// Merge one additive top-level `key` into the settings file at `path`
/// (read-modify-write, atomic), preserving every other key.  Used for the
/// egui_dock layout (`"dock"`).
pub fn save_settings_key(
    path: &Path,
    key: &str,
    value: serde_json::Value,
) -> Result<(), PersistenceError> {
    let mut root = match std::fs::read_to_string(path) {
        Ok(text) => match serde_json::from_str::<serde_json::Value>(&text) {
            Ok(serde_json::Value::Object(map)) => serde_json::Value::Object(map),
            _ => serde_json::Value::Object(serde_json::Map::new()),
        },
        Err(_) => serde_json::Value::Object(serde_json::Map::new()),
    };
    if let Some(obj) = root.as_object_mut() {
        obj.insert(key.to_string(), value);
    }
    let text = serde_json::to_string_pretty(&root)
        .map_err(|e| PersistenceError::JsonError(e.to_string()))?;
    backup_if_corrupt(path);
    write_atomic(path, &text)
}

/// Read one raw top-level JSON value out of the settings file (absent file,
/// unparsable file or missing key → `None`).
pub fn read_settings_key(path: &Path, key: &str) -> Option<serde_json::Value> {
    let text = std::fs::read_to_string(path).ok()?;
    let value: serde_json::Value = serde_json::from_str(&text).ok()?;
    value.as_object()?.get(key).cloned()
}

/// Read the raw `"layout"` JSON value out of the settings file, if the file
/// exists, parses as an object and carries the key.
fn read_layout_value(path: &Path) -> Option<serde_json::Value> {
    let text = std::fs::read_to_string(path).ok()?;
    let value: serde_json::Value = serde_json::from_str(&text).ok()?;
    value.as_object()?.get("layout").cloned()
}

// ── Tests ────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_round_trip() {
        let path = std::env::temp_dir().join("test_settings_round_trip.json");
        let _ = std::fs::remove_file(&path);
        let settings = AppSettings {
            dark_mode: false,
            window: Some(WindowPrefs {
                width: 1280.0,
                height: 720.0,
                x: Some(120.0),
                y: Some(80.0),
                maximized: true,
            }),
            last_project_path: None,
            language: None,
            gpu_backend: None,
            render: Default::default(),
            view: Default::default(),
            snap: Default::default(),
            draw: Default::default(),
            param: Default::default(),
            capture_dir: None,
            update: Default::default(),
            ai: Default::default(),
            nav: Default::default(),
            font_scale: Some(1.25),
            dxf: Default::default(),
            table_import: Default::default(),
            ifc_import: Default::default(),
            beam_load_templates: Vec::new(),
            autosave: Default::default(),
        };
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, settings);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn dxf_prefs_settings_round_trip_and_additive() {
        use structural_model::dxf_model::{DxfPrefs, LayerKind, LayerMapping};
        let path = std::env::temp_dir().join("test_settings_dxf.json");
        let _ = std::fs::remove_file(&path);
        // Defaults are not written (older files stay byte-identical).
        save_settings(&path, &AppSettings::default()).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(!text.contains("\"dxf\""), "{text}");
        let mut settings = AppSettings::default();
        settings.dxf = DxfPrefs {
            tol_mm: 2.0,
            arc_segments: 48,
            mappings: vec![LayerMapping {
                layer: "BEAM".into(),
                kind: LayerKind::Beam,
                section: Some("H300".into()),
                material: Some("Q355".into()),
            }],
            intersection_cap: 5000,
        };
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded.dxf, settings.dxf);
        // A settings file written before M4a loads with defaults.
        std::fs::write(&path, "{\"dark_mode\": true}").unwrap();
        let (loaded, _) = load_settings_or_default(&path);
        assert_eq!(loaded.dxf, DxfPrefs::default());
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn table_ifc_prefs_settings_round_trip_and_additive() {
        use structural_model::ifc_import::IfcImportPrefs;
        use structural_model::table_import::{OnError, TableImportPrefs};
        let path = std::env::temp_dir().join("test_settings_table_ifc.json");
        let _ = std::fs::remove_file(&path);
        // Defaults are not written (older files stay byte-identical).
        save_settings(&path, &AppSettings::default()).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(!text.contains("\"table_import\""), "{text}");
        assert!(!text.contains("\"ifc_import\""), "{text}");
        let mut settings = AppSettings::default();
        settings.table_import = TableImportPrefs {
            unit_scale: 0.001,
            tol_mm: 2.5,
            on_error: OnError::Abort,
        };
        settings.ifc_import = IfcImportPrefs {
            tol_mm: 3.0,
            extra_scale: 0.001,
        };
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded.table_import, settings.table_import);
        assert_eq!(loaded.ifc_import, settings.ifc_import);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn settings_default_when_missing() {
        let path = std::env::temp_dir().join("test_settings_missing_xyz.json");
        let _ = std::fs::remove_file(&path);
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none(), "missing file must not warn");
        assert_eq!(loaded, AppSettings::default());
        assert!(loaded.dark_mode, "default theme is dark");
        assert!(loaded.window.is_none());
    }

    #[test]
    fn settings_corrupt_file_falls_back_with_warning() {
        let path = std::env::temp_dir().join("test_settings_corrupt.json");
        std::fs::write(&path, b"{ this is not json").unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert_eq!(loaded, AppSettings::default());
        assert!(
            warning.is_some(),
            "corrupt file must be reported, not masked"
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn settings_partial_json_uses_field_defaults() {
        // Only `window` present → `dark_mode` falls back to the dark default.
        let path = std::env::temp_dir().join("test_settings_partial.json");
        std::fs::write(&path, br#"{"window":{"width":800.0,"height":600.0}}"#).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert!(loaded.dark_mode);
        assert_eq!(
            loaded.window,
            Some(WindowPrefs {
                width: 800.0,
                height: 600.0,
                x: None,
                y: None,
                maximized: false,
            })
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn settings_remember_the_last_project_path() {
        let path = std::env::temp_dir().join("test_settings_last_path.json");
        let _ = std::fs::remove_file(&path);
        let settings = AppSettings {
            dark_mode: true,
            window: None,
            last_project_path: Some("D:/models/portal_frame.saproject".to_string()),
            language: Some("en".to_string()),
            gpu_backend: None,
            render: Default::default(),
            view: Default::default(),
            snap: Default::default(),
            draw: Default::default(),
            param: Default::default(),
            capture_dir: None,
            update: Default::default(),
            ai: Default::default(),
            nav: Default::default(),
            font_scale: None,
            dxf: Default::default(),
            table_import: Default::default(),
            ifc_import: Default::default(),
            beam_load_templates: Vec::new(),
            autosave: Default::default(),
        };
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(
            loaded.last_project_path.as_deref(),
            Some("D:/models/portal_frame.saproject")
        );

        // A settings file written before this field existed still loads, with
        // the path defaulting to `None`.
        std::fs::write(&path, br#"{"dark_mode":false}"#).unwrap();
        let (legacy, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(legacy.last_project_path, None);
        // Language: absent → 中文 (default), stored code round-trips, unknown → 中文.
        assert_eq!(legacy.language, None);
        assert_eq!(legacy.ui_language(), crate::i18n::Lang::Zh);
        assert_eq!(loaded.language.as_deref(), Some("en"));
        assert_eq!(loaded.ui_language(), crate::i18n::Lang::En);
        let odd = AppSettings {
            language: Some("xx".into()),
            gpu_backend: None,
            render: Default::default(),
            view: Default::default(),
            ..AppSettings::default()
        };
        assert_eq!(odd.ui_language(), crate::i18n::Lang::Zh);

        let _ = std::fs::remove_file(&path);
    }

    /// View options (view-options round): old files load with defaults,
    /// partial objects fill the rest with defaults, changes round-trip and
    /// default values are not written.
    #[test]
    fn view_prefs_load_with_defaults_and_round_trip() {
        use crate::display::ViewPrefs;
        let path = std::env::temp_dir().join("test_view_prefs_round_trip.json");
        std::fs::write(&path, br#"{"dark_mode":true}"#).unwrap();
        let (old, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(old.view, ViewPrefs::default());
        assert!(!old.view.perspective, "Civil NX default: parallel view");
        assert!(
            old.view.corner_triad
                && old.view.origin_axes
                && old.view.view_cube
                && old.view.view_tabs
        );

        std::fs::write(&path, br#"{"dark_mode":true,"view":{"perspective":true}}"#).unwrap();
        let (partial, _) = load_settings_or_default(&path);
        assert!(partial.view.perspective && partial.view.corner_triad && partial.view.view_tabs);

        // Out-of-range perspective FOV from a hand-edited file clamps back.
        std::fs::write(&path, br#"{"view":{"fov_degrees":999.0}}"#).unwrap();
        let (clamped, _) = load_settings_or_default(&path);
        assert_eq!(clamped.view.fov_degrees, ViewPrefs::DEFAULT_FOV_DEGREES);

        save_settings(&path, &AppSettings::default()).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(
            !text.contains("\"view\""),
            "default view prefs are not written: {text}"
        );
        let changed = AppSettings {
            view: ViewPrefs {
                corner_triad: false,
                view_tabs: false,
                perspective: true,
                ..ViewPrefs::default()
            },
            ..AppSettings::default()
        };
        save_settings(&path, &changed).unwrap();
        let (loaded, _) = load_settings_or_default(&path);
        assert_eq!(loaded.view, changed.view);
        let _ = std::fs::remove_file(&path);
    }

    fn sample_layout() -> LayoutPrefs {
        LayoutPrefs {
            tree_width: Some(240.0),
            inspector_width: Some(320.0),
            dock_height: Some(140.0),
            tree_collapsed: true,
            inspector_collapsed: true,
            dock_collapsed: false,
            right_panel_mode: Some(1),
        }
    }

    #[test]
    fn layout_round_trip_through_the_settings_file() {
        let path = std::env::temp_dir().join("test_layout_round_trip.json");
        let _ = std::fs::remove_file(&path);

        save_layout(&path, &sample_layout()).unwrap();
        let (loaded, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, sample_layout());

        // The layout shares the settings file: the settings loader still
        // works and ignores the extra key.
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("\"layout\""), "{text}");
        let (settings, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(settings, AppSettings::default());

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn settings_key_round_trips_and_survives_other_writers() {
        let path = std::env::temp_dir().join("test_dock_key_preserved.json");
        let _ = std::fs::remove_file(&path);
        save_settings_key(&path, "dock", serde_json::json!({"a": 1})).unwrap();
        save_layout(&path, &sample_layout()).unwrap();
        save_settings(&path, &AppSettings::default()).unwrap();
        assert_eq!(
            read_settings_key(&path, "dock"),
            Some(serde_json::json!({"a": 1}))
        );
        assert_eq!(load_layout_or_default(&path).0, sample_layout());
        assert_eq!(read_settings_key(&path, "missing"), None);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn save_settings_preserves_the_layout_key() {
        let path = std::env::temp_dir().join("test_layout_preserved_by_settings.json");
        let _ = std::fs::remove_file(&path);

        save_layout(&path, &sample_layout()).unwrap();
        // The theme/window writer must not clobber the layout preset.
        save_settings(
            &path,
            &AppSettings {
                dark_mode: false,
                window: Some(WindowPrefs {
                    width: 1000.0,
                    height: 700.0,
                    x: None,
                    y: None,
                    maximized: false,
                }),
                last_project_path: None,
                language: None,
                gpu_backend: None,
                render: Default::default(),
                view: Default::default(),
                snap: Default::default(),
                draw: Default::default(),
                param: Default::default(),
                capture_dir: None,
                update: Default::default(),
                ai: Default::default(),
                nav: Default::default(),
                font_scale: None,
                dxf: Default::default(),
                table_import: Default::default(),
                ifc_import: Default::default(),
                beam_load_templates: Vec::new(),
                autosave: Default::default(),
            },
        )
        .unwrap();

        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout, sample_layout());
        let (settings, _) = load_settings_or_default(&path);
        assert!(!settings.dark_mode);
        assert_eq!(
            settings.window,
            Some(WindowPrefs {
                width: 1000.0,
                height: 700.0,
                x: None,
                y: None,
                maximized: false,
            })
        );

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn legacy_settings_without_layout_yield_defaults() {
        // A settings file written before layout presets existed.
        let path = std::env::temp_dir().join("test_layout_legacy.json");
        std::fs::write(
            &path,
            br#"{"dark_mode":false,"window":{"width":900.0,"height":600.0}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout, LayoutPrefs::default());

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn missing_settings_file_yields_default_layout_without_warning() {
        let path = std::env::temp_dir().join("test_layout_missing_xyz.json");
        let _ = std::fs::remove_file(&path);
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none(), "missing file must not warn");
        assert_eq!(layout, LayoutPrefs::default());
    }

    #[test]
    fn layout_partial_json_uses_field_defaults() {
        let path = std::env::temp_dir().join("test_layout_partial.json");
        let _ = std::fs::remove_file(&path);
        std::fs::write(&path, br#"{"layout":{"tree_width":250.0}}"#).unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout.tree_width, Some(250.0));
        assert_eq!(layout.inspector_width, None);
        assert_eq!(layout.dock_height, None);
        assert!(!layout.tree_collapsed);
        assert!(!layout.inspector_collapsed);
        assert!(!layout.dock_collapsed);

        let _ = std::fs::remove_file(&path);
    }

    /// A layout payload written before the Phase 159-B `tree_collapsed` field
    /// existed must still load, defaulting the panel to visible.
    #[test]
    fn legacy_layout_without_tree_collapsed_loads() {
        let path = std::env::temp_dir().join("test_layout_legacy159.json");
        std::fs::write(
            &path,
            br#"{"layout":{"tree_width":210.0,"inspector_collapsed":true,"dock_collapsed":true}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout.tree_width, Some(210.0));
        assert!(!layout.tree_collapsed, "missing field defaults to visible");
        assert!(layout.inspector_collapsed);
        assert!(layout.dock_collapsed);

        let _ = std::fs::remove_file(&path);
    }

    /// A layout payload written before the Phase 159-D mode field existed must
    /// still load, defaulting it to "unset".
    #[test]
    fn legacy_layout_without_mode_loads() {
        let path = std::env::temp_dir().join("test_layout_legacy159d.json");
        std::fs::write(
            &path,
            br#"{"layout":{"tree_width":210.0,"tree_collapsed":true,"dock_collapsed":true}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout.tree_width, Some(210.0));
        assert_eq!(layout.right_panel_mode, None);

        let _ = std::fs::remove_file(&path);
    }

    /// The right-panel-mode field round-trips, and an out-of-range index still
    /// parses (the enum reader is what clamps it, not the deserializer).
    #[test]
    fn layout_mode_round_trips_and_tolerates_out_of_range() {
        let path = std::env::temp_dir().join("test_layout_mode.json");
        let _ = std::fs::remove_file(&path);

        let prefs = LayoutPrefs {
            right_panel_mode: Some(1),
            ..LayoutPrefs::default()
        };
        save_layout(&path, &prefs).unwrap();
        let (loaded, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded.right_panel_mode, Some(1));

        std::fs::write(&path, br#"{"layout":{"right_panel_mode":9}}"#).unwrap();
        let (loaded, warning) = load_layout_or_default(&path);
        assert!(
            warning.is_none(),
            "out-of-range indices are still valid JSON"
        );
        assert_eq!(loaded.right_panel_mode, Some(9));

        let _ = std::fs::remove_file(&path);
    }

    /// The centre is now driven by the work module, so the `workspace_tab`
    /// field was retired.  A legacy settings file that still carries the key
    /// must load without error (the struct does not use
    /// `deny_unknown_fields`), with `right_panel_mode` still honoured.
    #[test]
    fn legacy_layout_with_retired_workspace_tab_key_still_loads() {
        let path = std::env::temp_dir().join("test_layout_retired_tab_key.json");
        std::fs::write(
            &path,
            br#"{"layout":{"tree_width":200.0,"workspace_tab":2,"right_panel_mode":1}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(
            warning.is_none(),
            "the retired key must be ignored, not rejected"
        );
        assert_eq!(layout.tree_width, Some(200.0));
        assert_eq!(layout.right_panel_mode, Some(1));

        // A whole settings file carrying the legacy layout key loads too.
        save_settings(
            &path,
            &AppSettings {
                dark_mode: false,
                window: None,
                last_project_path: None,
                language: None,
                gpu_backend: None,
                render: Default::default(),
                view: Default::default(),
                snap: Default::default(),
                draw: Default::default(),
                param: Default::default(),
                capture_dir: None,
                update: Default::default(),
                ai: Default::default(),
                nav: Default::default(),
                font_scale: None,
                dxf: Default::default(),
                table_import: Default::default(),
                ifc_import: Default::default(),
                beam_load_templates: Vec::new(),
                autosave: Default::default(),
            },
        )
        .unwrap();
        let (settings, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert!(!settings.dark_mode);

        let _ = std::fs::remove_file(&path);
    }

    /// AI round 1: prefs round-trip through the settings file, defaults
    /// are not written, and an older file without the field loads.
    #[test]
    fn ai_prefs_round_trip_and_old_file_compat() {
        let path = std::env::temp_dir().join("test_ai_prefs_round_trip.json");
        let _ = std::fs::remove_file(&path);
        save_settings(&path, &AppSettings::default()).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(
            !text.contains("\"ai\""),
            "default ai prefs not written: {text}"
        );
        let mut changed = AppSettings::default();
        changed.ai.preset = "deepseek".into();
        changed.ai.base_url = "https://api.deepseek.com/v1".into();
        changed.ai.model = "deepseek-chat".into();
        changed.ai.api_key = "sk-local-only".into();
        save_settings(&path, &changed).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded.ai, changed.ai);
        // Older settings file (no ai field) loads with defaults.
        std::fs::write(&path, br#"{"dark_mode":true}"#).unwrap();
        let (old, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(old.ai, crate::ai::AiPrefs::default());
        let _ = std::fs::remove_file(&path);
    }

    /// The new visibility fields must survive a save → load round-trip.
    #[test]
    fn layout_visibility_fields_round_trip() {
        let path = std::env::temp_dir().join("test_layout_visibility_round_trip.json");
        let _ = std::fs::remove_file(&path);
        let prefs = LayoutPrefs {
            tree_width: Some(230.0),
            inspector_width: None,
            dock_height: Some(120.0),
            tree_collapsed: true,
            inspector_collapsed: false,
            dock_collapsed: true,
            ..LayoutPrefs::default()
        };
        save_layout(&path, &prefs).unwrap();
        let (loaded, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, prefs);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn corrupt_layout_falls_back_with_warning() {
        // A failed computation is always surfaced, never a silent zero.
        let path = std::env::temp_dir().join("test_layout_corrupt.json");
        std::fs::write(&path, br#"{"layout":42}"#).unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert_eq!(layout, LayoutPrefs::default());
        assert!(warning.is_some(), "corrupt layout must be reported");

        let _ = std::fs::remove_file(&path);
    }

    /// GUI round G1: nav prefs (start page / recent files / recent +
    /// favourite commands) round-trip, defaults are not written, and an
    /// older settings file without the field loads with the start page on.
    #[test]
    fn nav_prefs_round_trip_and_old_file_compat() {
        let path = std::env::temp_dir().join("test_nav_prefs_round_trip.json");
        let _ = std::fs::remove_file(&path);
        save_settings(&path, &AppSettings::default()).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(
            !text.contains("\"nav\""),
            "default nav prefs not written: {text}"
        );
        let mut changed = AppSettings::default();
        changed.nav.show_start_page = false;
        changed.nav.recent_limit = 5;
        changed.nav.push_recent_file("D:/models/a.saproject");
        changed.nav.push_recent_file("D:/models/b.saproject");
        changed.nav.push_recent_command("analysis.run");
        changed.nav.toggle_favorite("tools.palette");
        save_settings(&path, &changed).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded.nav, changed.nav);
        assert_eq!(
            loaded.nav.recent_files,
            ["D:/models/b.saproject", "D:/models/a.saproject"],
            "newest first"
        );
        // Older settings file (no nav field) → start page on, empty lists.
        std::fs::write(&path, br#"{"dark_mode":true}"#).unwrap();
        let (old, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(old.nav, NavPrefs::default());
        assert!(old.nav.show_start_page);
        let _ = std::fs::remove_file(&path);
    }

    /// Recent lists de-duplicate, move-to-front, cap, and survive a
    /// hand-edited file with duplicates / blanks / an out-of-range limit.
    #[test]
    fn nav_recent_lists_dedupe_cap_and_sanitize() {
        let mut nav = NavPrefs {
            recent_limit: 3,
            ..NavPrefs::default()
        };
        assert!(nav.push_recent_file("a"));
        assert!(nav.push_recent_file("b"));
        assert!(!nav.push_recent_file("b"), "already newest: no change");
        assert!(nav.push_recent_file("a"), "re-open moves to front");
        assert_eq!(nav.recent_files, ["a", "b"]);
        nav.push_recent_file("c");
        nav.push_recent_file("d");
        assert_eq!(nav.recent_files, ["d", "c", "a"], "capped at the limit");
        assert!(nav.remove_recent_file("c"));
        assert!(!nav.remove_recent_file("c"));
        assert!(!nav.push_recent_file("  "), "blank paths are ignored");

        assert!(nav.push_recent_command("analysis.run"));
        assert!(!nav.push_recent_command("analysis.run"));
        assert!(nav.toggle_favorite("analysis.run"));
        assert!(nav.is_favorite("analysis.run"));
        assert!(!nav.toggle_favorite("analysis.run"));
        assert!(!nav.is_favorite("analysis.run"));

        let messy = NavPrefs {
            show_start_page: true,
            recent_files: vec!["x".into(), "x".into(), "".into(), "y".into()],
            recent_limit: 999,
            recent_commands: vec!["a".into(), "a".into()],
            favorite_commands: vec!["f".into(), "f".into()],
        }
        .sanitized();
        assert_eq!(messy.recent_limit, 50, "limit clamps to 1..=50");
        assert_eq!(messy.recent_files, ["x", "y"]);
        assert_eq!(messy.recent_commands, ["a"]);
        assert_eq!(messy.favorite_commands, ["f"]);
    }

    /// G4: window position/maximized round-trip, old files without the
    /// fields load, implausible geometry is sanitized, and clearly
    /// unreachable positions are dropped while second-monitor ones stay.
    #[test]
    fn window_prefs_position_maximized_and_sanitize() {
        let old: AppSettings =
            serde_json::from_str(r#"{"window":{"width":900.0,"height":600.0}}"#).unwrap();
        let w = old.window.unwrap();
        assert_eq!((w.x, w.y, w.maximized), (None, None, false));
        let json = serde_json::to_string(&old).unwrap();
        assert!(!json.contains("\"x\""), "absent stays absent: {json}");

        let bad = WindowPrefs {
            width: f32::NAN,
            height: 600.0,
            x: Some(1.0),
            y: Some(2.0),
            maximized: false,
        };
        assert_eq!(bad.sanitized(), None);
        let clamped = WindowPrefs {
            width: 10.0,
            height: 99999.0,
            x: Some(1.0e9),
            y: Some(50.0),
            maximized: true,
        }
        .sanitized()
        .unwrap();
        assert_eq!(
            (clamped.width, clamped.height),
            (WindowPrefs::MIN_SIZE[0], WindowPrefs::MAX_SIZE[1])
        );
        assert_eq!(
            (clamped.x, clamped.y),
            (None, None),
            "half a position drops"
        );
        assert!(clamped.maximized);

        let at = |x: f32, y: f32| WindowPrefs {
            width: 1200.0,
            height: 800.0,
            x: Some(x),
            y: Some(y),
            maximized: false,
        };
        let mon = Some([1920.0, 1080.0]);
        assert_eq!(at(100.0, 60.0).restore_position(mon), Some([100.0, 60.0]));
        // Adjacent second monitor (right or left): kept (partial — see doc).
        assert_eq!(at(2000.0, 60.0).restore_position(mon), Some([2000.0, 60.0]));
        assert_eq!(
            at(-1900.0, 60.0).restore_position(mon),
            Some([-1900.0, 60.0])
        );
        // Clearly unreachable: far right / below, or entirely off-origin.
        assert_eq!(at(5000.0, 60.0).restore_position(mon), None);
        assert_eq!(at(100.0, 3000.0).restore_position(mon), None);
        assert_eq!(at(-5000.0, 60.0).restore_position(mon), None);
        assert_eq!(at(100.0, -5000.0).restore_position(mon), None);
        // No monitor known yet: a nominal 1920x1080 monitor is assumed.
        assert_eq!(at(5000.0, 60.0).restore_position(None), None);
        assert_eq!(
            at(2000.0, 60.0).restore_position(None),
            Some([2000.0, 60.0])
        );
    }

    /// G4: layout panel sizes clamp, non-finite falls back to defaults.
    #[test]
    fn layout_prefs_sanitize() {
        let path = std::env::temp_dir().join("test_layout_sanitize_g4.json");
        std::fs::write(
            &path,
            br#"{"layout":{"tree_width":99999.0,"inspector_width":1.0,"dock_height":null}}"#,
        )
        .unwrap();
        let (layout, warning) = load_layout_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(layout.tree_width, Some(1200.0));
        assert_eq!(layout.inspector_width, Some(160.0));
        assert_eq!(layout.dock_height, None);
        let _ = std::fs::remove_file(&path);
    }

    /// G4: overwriting a corrupt settings file keeps a `.bak` copy, and
    /// a corrupt main file falls back to a parseable backup.
    #[test]
    fn corrupt_settings_backup_and_restore() {
        let dir = std::env::temp_dir().join("test_settings_backup_g4");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("settings.json");
        std::fs::write(&path, b"{ corrupt").unwrap();
        // Layout save runs every session; it must not destroy the file.
        save_layout(&path, &sample_layout()).unwrap();
        let bak = dir.join("settings.json.bak");
        assert_eq!(std::fs::read(&bak).unwrap(), b"{ corrupt");
        // A parseable backup is restored when the main file is corrupt.
        let mut good = AppSettings::default();
        good.nav.push_recent_file("D:/模型/桥.saproject");
        std::fs::write(&bak, serde_json::to_string(&good).unwrap()).unwrap();
        std::fs::write(&path, b"not json at all").unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_some());
        assert_eq!(loaded.nav.recent_files, ["D:/模型/桥.saproject"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// G4: Chinese and very long paths survive the settings round-trip.
    #[test]
    fn chinese_and_long_paths_round_trip() {
        let dir = std::env::temp_dir().join("test_settings_zh_path_g4");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("设置.json");
        let long = format!("D:/工程/{}", "很长的目录名/".repeat(30));
        let mut settings = AppSettings {
            last_project_path: Some(format!("{long}连续梁桥.saproject")),
            ..AppSettings::default()
        };
        settings
            .nav
            .push_recent_file(&format!("{long}连续梁桥.saproject"));
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, settings);
        assert!(loaded.last_project_path.unwrap().chars().count() > 200);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// G2: font scale steps snap, absent means 1.0, and a default
    /// settings file does not grow the new key.
    #[test]
    fn font_scale_snaps_to_offered_steps() {
        assert_eq!(FONT_SCALES, [0.9, 1.0, 1.1, 1.25]);
        for step in FONT_SCALES {
            assert_eq!(snap_font_scale(step), step);
        }
        assert_eq!(snap_font_scale(1.17), 1.1);
        assert_eq!(snap_font_scale(1.18), 1.25);
        assert_eq!(snap_font_scale(0.5), 0.9);
        assert_eq!(snap_font_scale(3.0), 1.25);
        assert_eq!(snap_font_scale(f32::NAN), DEFAULT_FONT_SCALE);
        assert_eq!(AppSettings::default().ui_font_scale(), 1.0);
        let json = serde_json::to_string(&AppSettings::default()).unwrap();
        assert!(
            !json.contains("font_scale"),
            "default file unchanged: {json}"
        );
        let odd = AppSettings {
            font_scale: Some(1.17),
            ..AppSettings::default()
        }
        .sanitized();
        assert_eq!(odd.font_scale, Some(1.1));
    }
    /// L1: autosave prefs + beam-load templates are additive
    /// (defaults write nothing, old files load as defaults) and
    /// round-trip; recovery candidate needs a newer autosave.
    #[test]
    fn l1_autosave_and_templates_additive() {
        let json = serde_json::to_string(&AppSettings::default()).unwrap();
        assert!(!json.contains("autosave"), "{json}");
        assert!(!json.contains("beam_load_templates"), "{json}");
        let old: AppSettings = serde_json::from_str("{}").unwrap();
        assert!(old.autosave.enabled);
        assert_eq!(old.autosave.interval_min, 5.0);
        assert!(old.beam_load_templates.is_empty());

        let dir = std::env::temp_dir().join("test_settings_l1");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("settings.json");
        let mut settings = AppSettings::default();
        settings.autosave = AutosavePrefs {
            enabled: false,
            interval_min: 2.5,
        };
        settings
            .beam_load_templates
            .push(structural_model::loads::BeamLoadTemplate {
                name: "T1".into(),
                items: vec![structural_model::loads::TemplateLoad::default()],
            });
        save_settings(&path, &settings).unwrap();
        let (loaded, warning) = load_settings_or_default(&path);
        assert!(warning.is_none());
        assert_eq!(loaded, settings);
        // Interval clamp.
        assert_eq!(
            AutosavePrefs {
                enabled: true,
                interval_min: 999.0
            }
            .sanitized()
            .interval_min,
            120.0
        );

        // Recovery: no autosave -> None; autosave newer -> Some;
        // project newer -> None.
        let proj = dir.join("桥.saproject");
        assert_eq!(recovery_candidate(&proj), None);
        std::fs::write(&proj, "old").unwrap();
        std::thread::sleep(std::time::Duration::from_millis(20));
        let auto = autosave_path_for(&proj);
        assert_eq!(auto.file_name().unwrap(), "桥.autosave.saproject");
        std::fs::write(&auto, "new").unwrap();
        assert_eq!(recovery_candidate(&proj), Some(auto.clone()));
        std::thread::sleep(std::time::Duration::from_millis(20));
        std::fs::write(&proj, "newer").unwrap();
        assert_eq!(recovery_candidate(&proj), None);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
