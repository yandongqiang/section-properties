//! Capture & deformation animation (tail round H, 2026-12):
//!
//! * **Graphic Files / Capture**: the viewport (not the whole window) is
//!   captured to PNG through the existing composited-window readback,
//!   cropped to the viewport rectangle.  1× is the native framebuffer
//!   resolution; 2× / 4× are nearest-neighbour upscales of that capture —
//!   there is no offscreen re-render at a higher resolution (the software
//!   path paints through egui and the GPU path through a paint callback
//!   into the composited window), so the scale is labelled honestly in
//!   the dialog and the registry (partial).  White / transparent
//!   backgrounds render with the light palette on a white / key-colour
//!   background (the key colour is replaced by alpha afterwards, so
//!   antialiased edges against it can fringe — partial).  Legend and a
//!   title block (project, result, deformation scale, date) can be
//!   included or excluded; the view cube / tabs, help text and stage
//!   strip are always suppressed in the image.  Preset views
//!   (front / top / side / iso) can be captured as a batch.
//! * **Deformation animation**: displacement snapshots from the static
//!   result (ramp 0 → max → 0, triangle / sine / once), the construction
//!   stages, a time-history run, a pushover run or a moving load
//!   traversing its lanes are interpolated in the viewport (display only,
//!   nothing is re-solved) with play / pause / step / speed / loop
//!   controls and a frame counter.  Export writes an animated GIF
//!   (hand-rolled LZW, 3-3-2 palette — colours are quantised, partial)
//!   or a PNG frame sequence, capturing one viewport frame per step.
//!
//! Settings persist per project (`views.capture`, not written at
//! defaults); the export folder is remembered in the app settings.
//! The encoders and the timeline interpolation are GUI-free in
//! `structural_model::capture`.

use std::path::{Path, PathBuf};

use structural_analysis::FrameAnalysisResult3D;
use viewport_poc::analysis_round::AnalysisRoundOutput;
use viewport_poc::app_state::{ActiveResult, AnalysisStatus, AppMessage};
use viewport_poc::camera::StandardView;
use viewport_poc::capture::{
    AnimationSource, CaptureBackground, CaptureSettings, MovingFrame, RampKind, RgbaImage,
    Snapshot, Timeline,
};
use viewport_poc::display::ResultViewMode;
use viewport_poc::edit_model::LoadCaseId;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::report::{AtlasAlbum, AtlasEntry, ReportImage, ReportInput};
use viewport_poc::trf;
use viewport_poc::views::ViewState;

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use crate::ui::theme::{self, ViewportPalette};

/// Commands of this round (ribbon, menus, palette).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CaptureTool {
    /// Graphic Files / Capture / Capture Option dialog.
    Capture,
    /// Deformation animation dialog.
    Animation,
    /// Influence-line linkage: animation dialog preset to the moving
    /// load with case/lane/component selectors + 2D influence plot
    /// (PP2a; ribbon + palette only).
    InfluenceLinkage,
}

impl CaptureTool {
    #[allow(dead_code)]
    pub const ALL: [CaptureTool; 3] = [
        CaptureTool::Capture,
        CaptureTool::Animation,
        CaptureTool::InfluenceLinkage,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            CaptureTool::Capture => "Capture PNG",
            CaptureTool::Animation => "Deformation Animation",
            CaptureTool::InfluenceLinkage => "Influence Line Linkage",
        }
    }

    pub const fn slug(self) -> &'static str {
        match self {
            CaptureTool::Capture => "capture.png",
            CaptureTool::Animation => "capture.animation",
            CaptureTool::InfluenceLinkage => "capture.influence_linkage",
        }
    }
}

/// Key colour rendered behind the model for a transparent background;
/// replaced by alpha 0 after capture.
const KEY: [u8; 3] = [255, 0, 255];
/// Frames waited after applying a capture step before requesting the
/// screenshot, so the step is actually painted.
const SETTLE_FRAMES: u32 = 2;
/// Export frame cap (memory: every frame is held until encoded).
const MAX_EXPORT_FRAMES: u32 = 240;
/// GIF frames are downscaled to at most this many pixels on a side.
const GIF_MAX_DIM: u32 = 960;

/// A loaded animation: timeline + the result template its displacements
/// are written into for display.
pub struct AnimState {
    timeline: Timeline,
    template: FrameAnalysisResult3D,
    /// Cycle position in `[0, 1]`.
    u: f64,
    playing: bool,
    last_time: Option<f64>,
    /// Source label for the title block (case / combination / run).
    label: String,
    scene_gen: u64,
    result_gen: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum JobKind {
    SinglePng,
    PresetPngs,
    Gif,
    PngSequence,
    /// PP3a drawing atlas: case/combination × view matrix into a
    /// folder + HTML/Markdown album index.
    Atlas,
    /// PP3a report figures: capture views, then write the report
    /// (Markdown + HTML + image folder) from the pending input.
    ReportImages,
}

/// One atlas step input: (label, view, result, display mode).
pub(crate) type AtlasStep = (
    String,
    StandardView,
    Option<(ActiveResult, u32)>,
    Option<ResultViewMode>,
);

/// A calculation report waiting for its captured figures (PP3a).
pub(crate) struct PendingReport {
    pub input: ReportInput,
    /// Output path without extension (`<stem>.md` / `.html` /
    /// `<stem>_images/`).
    pub stem_path: PathBuf,
}

/// One capture step: apply, settle, screenshot.
#[derive(Debug, Clone)]
struct Step {
    /// File-name suffix / frame label.
    name: String,
    view: Option<StandardView>,
    /// Animation cycle position to show (`None` = leave as is).
    u: Option<f64>,
    /// PP3a: result to select before the shot (case / combination,
    /// incl. envelope combinations); `None` = leave as is.  A step
    /// whose result no longer exists is skipped and reported, the
    /// batch continues.
    result: Option<(ActiveResult, u32)>,
    /// PP3a: display mode to show (`None` = leave as is).
    mode: Option<ResultViewMode>,
    /// PP3a: exact output file name (atlas); `None` = stem-derived.
    file_name: Option<String>,
}

impl Step {
    fn simple(name: String, view: Option<StandardView>, u: Option<f64>) -> Self {
        Self {
            name,
            view,
            u,
            result: None,
            mode: None,
            file_name: None,
        }
    }
}

/// A running capture / export sequence.
struct CaptureJob {
    kind: JobKind,
    steps: Vec<Step>,
    idx: usize,
    wait: u32,
    awaiting: bool,
    /// Collected frames (GIF / PNG sequence; PNGs are written at the end
    /// so a failure mid-way leaves no partial sequence behind — preset
    /// PNGs are written as they arrive).
    frames: Vec<RgbaImage>,
    /// Target file (single PNG / GIF) or folder (presets / sequence).
    target: PathBuf,
    stem: String,
    settings: CaptureSettings,
    restore_camera: ViewState,
    written: Vec<PathBuf>,
    /// PP3a atlas plan (parallel to `steps`) + album options.
    atlas_entries: Vec<AtlasEntry>,
    atlas_album: Option<AtlasAlbum>,
    atlas_title: String,
    /// PP3a pending report (ReportImages jobs).
    report: Option<PendingReport>,
    /// Steps skipped because their result vanished (reported, the
    /// batch does not fail).
    skipped: Vec<String>,
    /// Result selection + display mode to restore after the job.
    restore_result: Option<(ActiveResult, u32, ResultViewMode)>,
}

/// State of this round.
pub struct CaptureUi {
    pub capture_dialog: bool,
    pub animation_dialog: bool,
    /// Remembered export folder (app settings).
    pub folder: String,
    /// Last viewport rectangle (points) + pixels per point, recorded by
    /// the viewport every frame; the crop source for captures.
    pub viewport: Option<(egui::Rect, f32)>,
    anim: Option<AnimState>,
    /// PP2a influence-line linkage selection: moving case id, lane id
    /// and response component (shared with the p7 influence view).
    pub link_case: Option<u32>,
    pub link_lane: Option<u32>,
    pub link_comp: super::p7::CompSel,
    /// Display override result while an animation is loaded.
    pub override_result: Option<FrameAnalysisResult3D>,
    /// Bumped on every animation frame change (geometry-cache key).
    pub frame_gen: u64,
    /// Display state saved when the animation took over.
    saved_display: Option<(ResultViewMode, bool, bool)>,
    job: Option<CaptureJob>,
    /// Title-block lines drawn into the image while a job runs.
    title_lines: Vec<String>,
    /// Background the running job renders with.
    job_background: CaptureBackground,
}

impl Default for CaptureUi {
    fn default() -> Self {
        Self {
            capture_dialog: false,
            animation_dialog: false,
            folder: String::new(),
            viewport: None,
            anim: None,
            link_case: None,
            link_lane: None,
            link_comp: super::p7::CompSel::default(),
            override_result: None,
            frame_gen: 0,
            saved_display: None,
            job: None,
            title_lines: Vec::new(),
            job_background: CaptureBackground::Current,
        }
    }
}

impl CaptureUi {
    pub fn any_dialog_open(&self) -> bool {
        self.capture_dialog || self.animation_dialog
    }

    pub fn close_dialogs(&mut self) {
        self.capture_dialog = false;
        self.animation_dialog = false;
    }

    /// A capture job is running: the viewport draws clean (no gizmos,
    /// help text or stage strip) and dialogs are hidden.
    pub fn capturing(&self) -> bool {
        self.job.is_some()
    }

    pub fn anim_active(&self) -> bool {
        self.anim.is_some()
    }

    /// Current moving-load animation position (PP2a linkage), when a
    /// moving-load animation is loaded.
    pub fn moving_frame(&self) -> Option<MovingFrame> {
        self.anim.as_ref().and_then(|a| a.timeline.moving_at(a.u))
    }

    /// Palette for this frame: white / transparent captures render with
    /// the light palette (dark labels stay readable) on a white /
    /// key-colour background.
    pub fn palette(&self, dark_mode: bool) -> ViewportPalette {
        if self.job.is_some() {
            match self.job_background {
                CaptureBackground::White => {
                    let mut pal = ViewportPalette::for_theme(false);
                    pal.bg = egui::Color32::WHITE;
                    return pal;
                }
                CaptureBackground::Transparent => {
                    let mut pal = ViewportPalette::for_theme(false);
                    pal.bg = egui::Color32::from_rgb(KEY[0], KEY[1], KEY[2]);
                    return pal;
                }
                CaptureBackground::Current => {}
            }
        }
        ViewportPalette::for_theme(dark_mode)
    }

    /// Whether legends are suppressed this frame (capture without them).
    pub fn suppress_legend(&self, settings: &CaptureSettings) -> bool {
        self.job.is_some() && !settings.include_legend
    }
}

/// Today's date in the machine's local timezone (quick-wins round;
/// was UTC).  No timezone database / new dependency: the OS converts —
/// `GetLocalTime` on Windows, `localtime_r` (libc, already in the
/// tree) on Unix — and any failure falls back to the UTC date.
pub(crate) fn today() -> String {
    #[cfg(windows)]
    {
        use windows_sys::Win32::Foundation::SYSTEMTIME;
        use windows_sys::Win32::System::SystemInformation::GetLocalTime;
        // SYSTEMTIME has no Default impl in windows-sys; all-zero is
        // a valid initial value for GetLocalTime to overwrite.
        let mut st: SYSTEMTIME = unsafe { std::mem::zeroed() };
        // Safety: `st` is a valid, writable SYSTEMTIME.
        unsafe { GetLocalTime(&mut st) };
        if st.wYear > 0 {
            return format!("{:04}-{:02}-{:02}", st.wYear, st.wMonth, st.wDay);
        }
    }
    #[cfg(unix)]
    {
        let secs = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs() as i64)
            .unwrap_or(0);
        let mut tm: libc::tm = unsafe { std::mem::zeroed() };
        // Safety: `tm` is a valid, writable libc::tm; localtime_r is
        // the thread-safe form and returns null on failure.
        let ok = unsafe { libc::localtime_r(&secs, &mut tm) };
        if !ok.is_null() {
            return format!(
                "{:04}-{:02}-{:02}",
                tm.tm_year + 1900,
                tm.tm_mon + 1,
                tm.tm_mday
            );
        }
    }
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    viewport_poc::capture::date_string_from_unix(secs)
}

fn unique_path(path: PathBuf) -> PathBuf {
    if !path.exists() {
        return path;
    }
    let stem = path
        .file_stem()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_else(|| "capture".into());
    let ext = path
        .extension()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_default();
    for n in 2..1000 {
        let cand = path.with_file_name(format!("{stem}-{n}.{ext}"));
        if !cand.exists() {
            return cand;
        }
    }
    path
}

impl ViewportApp {
    pub(crate) fn capture_settings(&self) -> CaptureSettings {
        self.snapview.named.capture.sanitized()
    }

    fn set_capture_settings(&mut self, s: CaptureSettings) {
        self.snapview.named.capture = s.sanitized();
    }

    pub(crate) fn open_capture_tool(&mut self, tool: CaptureTool) {
        match tool {
            CaptureTool::Capture => self.capture.capture_dialog = true,
            CaptureTool::Animation => self.capture.animation_dialog = true,
            CaptureTool::InfluenceLinkage => {
                // Preset the animation to the moving load and load it
                // (the linkage panel lives in the animation dialog).
                let mut s = self.capture_settings();
                s.source = AnimationSource::Moving;
                self.set_capture_settings(s);
                self.capture.animation_dialog = true;
                if let Err(e) = self.load_animation() {
                    self.messages.push(AppMessage::warning(trs(&e).to_string()));
                }
            }
        }
    }

    /// Result template for animation sources without their own result:
    /// the displayed result, else the first case.
    fn anim_template(&self) -> Option<FrameAnalysisResult3D> {
        if let Some(r) = self.project.analysis_result() {
            return Some(r.clone());
        }
        self.project
            .analysis
            .as_ref()
            .and_then(|a| a.cases.first())
            .map(|c| c.result.clone())
    }

    /// Build the timeline for `source` from the current results.
    /// `Err` carries the (English) reason shown to the user.
    fn build_timeline(
        &self,
        source: AnimationSource,
        ramp: RampKind,
    ) -> Result<(Timeline, FrameAnalysisResult3D, String), String> {
        match source {
            AnimationSource::Static => {
                let template = self
                    .project
                    .analysis_result()
                    .cloned()
                    .ok_or("Run the analysis and select a result first")?;
                let label = self
                    .project
                    .active_result_label()
                    .unwrap_or_else(|| "Static result".into());
                let tl = Timeline::static_result(template.displacements.clone(), ramp);
                Ok((tl, template, label))
            }
            AnimationSource::Stage => {
                if self.project.analysis_status() != AnalysisStatus::Current {
                    return Err("Run the analysis first".into());
                }
                let stages = self
                    .project
                    .analysis
                    .as_ref()
                    .and_then(|a| a.stages.as_ref())
                    .filter(|s| s.n_steps() > 0)
                    .ok_or("No construction-stage results (define stages and analyse)")?;
                let mut snaps = Vec::with_capacity(stages.n_steps());
                for i in 0..stages.n_steps() {
                    let r = stages.step_result(i).ok_or("Stage step missing")?;
                    let stage = stages.result.steps[i].stage;
                    snaps.push(Snapshot::with_stage(
                        stages.step_label(i).unwrap_or_default(),
                        r.displacements,
                        stage,
                    ));
                }
                let template = stages
                    .step_result(stages.n_steps() - 1)
                    .ok_or("Stage step missing")?;
                Ok((
                    Timeline::new(source, ramp, snaps),
                    template,
                    "Construction stages".into(),
                ))
            }
            AnimationSource::TimeHistory => {
                let Some((_, AnalysisRoundOutput::TimeHistory { result, .. })) =
                    &self.analysis_round.output
                else {
                    return Err("Run a time-history analysis first (Analysis tab)".into());
                };
                if result.disp.len() < 2 {
                    return Err("Time-history result has too few steps".into());
                }
                let template = self.anim_template().ok_or("Run the analysis first")?;
                let snaps = result
                    .times
                    .iter()
                    .zip(&result.disp)
                    .map(|(t, d)| Snapshot::new(format!("t = {t:.2} s"), d.clone()))
                    .collect();
                Ok((
                    Timeline::new(source, ramp, snaps),
                    template,
                    "Time history".into(),
                ))
            }
            AnimationSource::Pushover => {
                let Some((_, AnalysisRoundOutput::Pushover { result, .. })) =
                    &self.analysis_round.output
                else {
                    return Err("Run a pushover analysis first (Analysis tab)".into());
                };
                if result.displacements.len() < 2 {
                    return Err("Pushover result has too few steps".into());
                }
                let template = self.anim_template().ok_or("Run the analysis first")?;
                let snaps = result
                    .curve
                    .iter()
                    .zip(&result.displacements)
                    .enumerate()
                    .map(|(i, (c, d))| {
                        Snapshot::new(
                            format!("Step {i}: u = {:.3} m, V = {:.1} kN", c[0], c[1] / 1000.0),
                            d.clone(),
                        )
                    })
                    .collect();
                Ok((
                    Timeline::new(source, ramp, snaps),
                    template,
                    "Pushover".into(),
                ))
            }
            AnimationSource::Moving => {
                if self.project.analysis_status() != AnalysisStatus::Current {
                    return Err("Run the analysis first".into());
                }
                let moving = self
                    .project
                    .analysis
                    .as_ref()
                    .and_then(|a| a.moving.as_ref())
                    .filter(|m| !m.cases.is_empty())
                    .ok_or("No moving-load results (define a moving load case and analyse)")?;
                let case = self
                    .capture
                    .link_case
                    .and_then(|id| moving.case(id))
                    .unwrap_or(&moving.cases[0]);
                let frames = moving.animation_frames(case.id, 49);
                if frames.len() < 2 {
                    return Err("Moving-load animation has too few positions".into());
                }
                let snaps = frames
                    .into_iter()
                    .map(|(label, d, frame)| Snapshot::with_moving(label, d, frame))
                    .collect();
                Ok((
                    Timeline::new(source, ramp, snaps),
                    case.max.clone(),
                    case.name.clone(),
                ))
            }
        }
    }

    /// Load (or reload) the animation for the current settings and show
    /// its first frame.  Display only.
    fn load_animation(&mut self) -> Result<(), String> {
        let s = self.capture_settings();
        let (timeline, template, label) = self.build_timeline(s.source, s.ramp)?;
        if self.capture.saved_display.is_none() {
            self.capture.saved_display = Some((
                self.display.mode,
                self.display.show_diagrams,
                self.display.animate_modes,
            ));
        }
        self.display.mode = ResultViewMode::Deformed;
        self.display.show_diagrams = false;
        self.display.animate_modes = false;
        self.display.mode_phase = 1.0;
        self.capture.anim = Some(AnimState {
            timeline,
            template,
            u: 0.0,
            playing: false,
            last_time: None,
            label,
            scene_gen: self.scene_gen,
            result_gen: self.project.result_gen(),
        });
        self.apply_anim_frame();
        Ok(())
    }

    /// Stop the animation and restore the previous display state.
    fn stop_animation(&mut self) {
        self.capture.anim = None;
        self.capture.override_result = None;
        if let Some((mode, diagrams, animate)) = self.capture.saved_display.take() {
            self.display.mode = mode;
            self.display.show_diagrams = diagrams;
            self.display.animate_modes = animate;
        }
        self.capture.frame_gen = self.capture.frame_gen.wrapping_add(1);
    }

    /// Write the current animation frame into the display override.
    fn apply_anim_frame(&mut self) {
        let Some(anim) = &self.capture.anim else {
            return;
        };
        let Some(disp) = anim.timeline.interpolate(anim.u) else {
            return;
        };
        // Construction stages: keep the stage display sets (inactive
        // members) in step with the nearest snapshot's stage.
        let stage = if anim.timeline.source == AnimationSource::Stage {
            let n = anim.timeline.snapshots.len();
            let i = ((anim.u * (n - 1) as f64).round() as usize).min(n - 1);
            anim.timeline.snapshots[i].stage
        } else {
            None
        };
        let mut result = anim.template.clone();
        if let Some(stage) = stage {
            self.p8.show_stage = Some(stage);
            self.sync_stage_display();
        }
        result.displacements = disp;
        self.capture.override_result = Some(result);
        self.capture.frame_gen = self.capture.frame_gen.wrapping_add(1);
    }

    fn set_anim_u(&mut self, u: f64) {
        if let Some(anim) = &mut self.capture.anim {
            anim.u = u.clamp(0.0, 1.0);
        }
        self.apply_anim_frame();
    }

    /// Per-frame animation / capture-job driver, called at the top of
    /// the frame (before anything is drawn).
    pub(crate) fn capture_tick(&mut self, ctx: &egui::Context) {
        // Model edited / re-analysed under a loaded animation: drop it
        // rather than show stale displacements.
        if let Some(anim) = &self.capture.anim
            && self.capture.job.is_none()
            && (anim.scene_gen != self.scene_gen
                || (anim.timeline.source != AnimationSource::Stage
                    && anim.result_gen != self.project.result_gen()))
        {
            self.stop_animation();
            self.messages.push(AppMessage::warning(tr(
                "Animation stopped: the model or results changed",
            )));
        }
        // Playback.
        let settings = self.capture_settings();
        let mut advance: Option<f64> = None;
        if let Some(anim) = &mut self.capture.anim
            && anim.playing
            && self.capture.job.is_none()
        {
            let now = ctx.input(|i| i.time);
            if let Some(last) = anim.last_time {
                let dt = (now - last).max(0.0);
                let mut u = anim.u + dt * settings.speed / settings.duration_s;
                if u >= 1.0 {
                    if settings.loop_playback {
                        u %= 1.0;
                    } else {
                        u = 1.0;
                        anim.playing = false;
                    }
                }
                advance = Some(u);
            }
            anim.last_time = Some(now);
            ctx.request_repaint();
        }
        if let Some(u) = advance {
            self.set_anim_u(u);
        }
        if self.capture.job.is_some() && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.cancel_capture_job();
            return;
        }
        // Capture job: settle, then request the screenshot.  The reply
        // is routed back in `capture_on_screenshot` after the frame.
        if let Some(job) = &mut self.capture.job {
            ctx.request_repaint();
            if job.awaiting {
                // Reply outstanding; the screenshot callback repaints.
            } else if job.wait > 0 {
                job.wait -= 1;
            } else {
                job.awaiting = true;
                super::super::screenshot::request(ctx);
            }
        }
    }

    /// Title-block lines for the running job's current step.
    fn refresh_title_lines(&mut self) {
        let Some(job) = &self.capture.job else {
            return;
        };
        let step = job.steps.get(job.idx).cloned();
        let settings = job.settings;
        let mut lines = Vec::new();
        // PP3a: atlas / report-figure PNGs stay clean — frame and
        // title block live in the HTML album / report caption.
        if settings.include_title && !matches!(job.kind, JobKind::Atlas | JobKind::ReportImages) {
            lines.push(self.project.name.clone());
            let result = match (&self.capture.anim, step.as_ref().and_then(|s| s.u)) {
                (Some(anim), Some(u)) => {
                    format!("{} — {}", trs(&anim.label), anim.timeline.frame_label(u))
                }
                _ => self
                    .project
                    .active_result_label()
                    .map(|l| trs(&l).to_string())
                    .unwrap_or_else(|| tr("Model").to_string()),
            };
            lines.push(result);
            let scale = self.display.deformation_scale;
            lines.push(trf!(
                "Deformation scale {}x — {}",
                "变形比例 {}x — {}",
                format!("{scale:.0}"),
                today()
            ));
            if let Some(step) = &step
                && job.kind == JobKind::PresetPngs
            {
                lines.push(trs(&step.name).to_string());
            }
        }
        self.capture.title_lines = lines;
    }

    /// Draw the title block into the viewport (capture frames only).
    pub(crate) fn draw_capture_title(&self, rect: egui::Rect, painter: &egui::Painter) {
        if self.capture.job.is_none() || self.capture.title_lines.is_empty() {
            return;
        }
        let font = egui::FontId::proportional(13.0);
        let pad = 8.0;
        let line_h = 17.0;
        let w = self
            .capture
            .title_lines
            .iter()
            .map(|l| {
                painter
                    .layout_no_wrap(l.clone(), font.clone(), egui::Color32::WHITE)
                    .size()
                    .x
            })
            .fold(0.0f32, f32::max);
        let h = line_h * self.capture.title_lines.len() as f32 + pad * 2.0;
        let box_rect = egui::Rect::from_min_size(
            egui::pos2(rect.min.x + 10.0, rect.max.y - h - 10.0),
            egui::vec2(w + pad * 2.0, h),
        );
        let dark = self.capture.job_background == CaptureBackground::Current && self.dark_mode;
        let (bg, fg) = if dark {
            (
                egui::Color32::from_rgba_unmultiplied(20, 24, 32, 210),
                egui::Color32::from_rgb(235, 240, 248),
            )
        } else {
            (
                egui::Color32::from_rgba_unmultiplied(255, 255, 255, 225),
                egui::Color32::from_rgb(25, 30, 40),
            )
        };
        painter.rect_filled(box_rect, 4.0, bg);
        painter.rect_stroke(
            box_rect,
            4.0,
            egui::Stroke::new(1.0_f32, fg),
            egui::StrokeKind::Inside,
        );
        for (i, line) in self.capture.title_lines.iter().enumerate() {
            painter.text(
                egui::pos2(
                    box_rect.min.x + pad,
                    box_rect.min.y + pad + line_h * i as f32,
                ),
                egui::Align2::LEFT_TOP,
                line,
                font.clone(),
                fg,
            );
        }
    }

    fn start_capture_job(
        &mut self,
        kind: JobKind,
        steps: Vec<Step>,
        target: PathBuf,
        stem: String,
    ) {
        let settings = self.capture_settings();
        self.capture.job_background = settings.background;
        self.capture.job = Some(CaptureJob {
            kind,
            steps,
            idx: 0,
            wait: SETTLE_FRAMES,
            awaiting: false,
            frames: Vec::new(),
            target,
            stem,
            settings,
            restore_camera: self.camera.state(),
            written: Vec::new(),
            atlas_entries: Vec::new(),
            atlas_album: None,
            atlas_title: String::new(),
            report: None,
            skipped: Vec::new(),
            restore_result: Some((
                self.project.active_result_kind(),
                self.project.active_result_id().0,
                self.display.mode,
            )),
        });
        self.apply_job_step();
    }

    /// PP3a: start a drawing-atlas batch (steps carry the result
    /// selection; entries/album describe the index page).
    pub(crate) fn start_atlas_job(
        &mut self,
        steps: Vec<AtlasStep>,
        entries: Vec<AtlasEntry>,
        album: AtlasAlbum,
        title: String,
        folder: PathBuf,
    ) {
        let steps = steps
            .into_iter()
            .zip(&entries)
            .map(|((name, view, result, mode), e)| Step {
                name,
                view: Some(view),
                u: None,
                result,
                mode,
                file_name: Some(e.file_name.clone()),
            })
            .collect();
        self.start_capture_job(JobKind::Atlas, steps, folder, String::new());
        if let Some(job) = &mut self.capture.job {
            job.atlas_entries = entries;
            job.atlas_album = Some(album);
            job.atlas_title = title;
        }
    }

    /// PP3a: capture the report figures, then write the report.
    pub(crate) fn start_report_job(
        &mut self,
        pending: PendingReport,
        views: Vec<(String, StandardView)>,
    ) {
        let steps = views
            .into_iter()
            .map(|(name, view)| Step::simple(name, Some(view), None))
            .collect();
        let target = pending.stem_path.clone();
        self.start_capture_job(JobKind::ReportImages, steps, target, String::new());
        if let Some(job) = &mut self.capture.job {
            job.report = Some(pending);
        }
    }

    /// Apply the job's current step (camera / animation position /
    /// PP3a result selection + display mode).  Steps whose result no
    /// longer exists are skipped (recorded in `job.skipped`) and the
    /// next step is applied instead — one bad drawing never fails
    /// the batch.  When every remaining step is skipped the job
    /// finishes immediately.
    fn apply_job_step(&mut self) {
        loop {
            let Some(job) = &self.capture.job else { return };
            let Some(step) = job.steps.get(job.idx).cloned() else {
                return;
            };
            if let Some((kind, id)) = step.result {
                match kind {
                    ActiveResult::Case => self.project.set_active_case(LoadCaseId(id)),
                    ActiveResult::Combination => {
                        self.project.set_active_combination(LoadCaseId(id))
                    }
                    other => self.project.set_active_dynamic(other, id),
                }
                let ok = self.project.active_result_kind() == kind
                    && self.project.active_result_id().0 == id;
                if !ok {
                    let job = self.capture.job.as_mut().unwrap();
                    job.skipped.push(step.name.clone());
                    job.idx += 1;
                    if job.idx >= job.steps.len() {
                        self.finish_job(true);
                        return;
                    }
                    continue;
                }
            }
            if let Some(view) = step.view {
                self.set_standard_view(view);
            }
            if let Some(mode) = step.mode {
                self.display.mode = mode;
            }
            if let Some(u) = step.u {
                self.set_anim_u(u);
            }
            self.refresh_title_lines();
            return;
        }
    }

    /// A screenshot reply arrived while a capture job runs: crop,
    /// post-process, store/write, advance.  Returns `false` when no job
    /// is waiting (the legacy BMP path handles the image).
    pub(crate) fn capture_on_screenshot(&mut self, image: &egui::ColorImage) -> bool {
        let Some(job) = &self.capture.job else {
            return false;
        };
        if !job.awaiting {
            return false;
        }
        let settings = job.settings;
        let kind = job.kind;
        let step = job.steps[job.idx].clone();
        let processed = self.process_capture(image, &settings, kind);
        match processed {
            Ok(img) => {
                let job = self.capture.job.as_mut().unwrap();
                job.awaiting = false;
                match kind {
                    JobKind::SinglePng => {
                        let path = unique_path(job.target.clone());
                        match write_png(&path, &img) {
                            Ok(()) => job.written.push(path),
                            Err(e) => self.messages.push(AppMessage::error(e)),
                        }
                    }
                    JobKind::PresetPngs => {
                        let path =
                            unique_path(job.target.join(format!("{}-{}.png", job.stem, step.name)));
                        match write_png(&path, &img) {
                            Ok(()) => job.written.push(path),
                            Err(e) => self.messages.push(AppMessage::error(e)),
                        }
                    }
                    JobKind::Gif | JobKind::PngSequence | JobKind::ReportImages => {
                        job.frames.push(img)
                    }
                    JobKind::Atlas => {
                        let name = step
                            .file_name
                            .clone()
                            .unwrap_or_else(|| format!("{}.png", step.name));
                        let path = job.target.join(name);
                        match write_png(&path, &img) {
                            Ok(()) => job.written.push(path),
                            Err(e) => self.messages.push(AppMessage::error(e)),
                        }
                    }
                }
            }
            Err(e) => {
                self.messages.push(AppMessage::error(e));
                self.finish_job(false);
                return true;
            }
        }
        // Advance or finish.
        let done = {
            let job = self.capture.job.as_mut().unwrap();
            job.idx += 1;
            if job.idx >= job.steps.len() {
                true
            } else {
                job.wait = SETTLE_FRAMES;
                false
            }
        };
        if done {
            self.finish_job(true);
        } else {
            self.apply_job_step();
        }
        true
    }

    /// Crop the window readback to the viewport and apply background /
    /// scale post-processing.
    fn process_capture(
        &self,
        image: &egui::ColorImage,
        settings: &CaptureSettings,
        kind: JobKind,
    ) -> Result<RgbaImage, String> {
        let [iw, ih] = image.resolution();
        let pixels: Vec<[u8; 4]> = image
            .pixels()
            .iter()
            .map(|c| [c.r(), c.g(), c.b(), 255])
            .collect();
        let full = RgbaImage::new(iw as u32, ih as u32, pixels)?;
        let mut img = match self.capture.viewport {
            Some((rect, ppp)) => {
                let x = (rect.min.x * ppp).round().clamp(0.0, iw as f32) as u32;
                let y = (rect.min.y * ppp).round().clamp(0.0, ih as f32) as u32;
                let w = ((rect.width() * ppp).round() as u32).min(iw as u32 - x);
                let h = ((rect.height() * ppp).round() as u32).min(ih as u32 - y);
                if w == 0 || h == 0 {
                    return Err(tr("Viewport is not visible").into());
                }
                full.crop(x, y, w, h)?
            }
            None => full,
        };
        if settings.background == CaptureBackground::Transparent {
            img.replace_background(KEY, 8, [0, 0, 0, 0]);
        }
        if kind == JobKind::Gif {
            let m = img.width.max(img.height);
            if m > GIF_MAX_DIM {
                let f = GIF_MAX_DIM as f64 / m as f64;
                img = img.resize_nearest(
                    ((img.width as f64 * f).round() as u32).max(1),
                    ((img.height as f64 * f).round() as u32).max(1),
                )?;
            }
        } else if settings.scale > 1 {
            img = img.upscale_nearest(settings.scale as u32)?;
        }
        Ok(img)
    }

    fn finish_job(&mut self, ok: bool) {
        let Some(job) = self.capture.job.take() else {
            return;
        };
        self.camera.apply_state(&job.restore_camera);
        self.capture.title_lines.clear();
        // PP3a: restore the user's result selection + display mode.
        if let Some((kind, id, mode)) = job.restore_result {
            match kind {
                ActiveResult::Case => self.project.set_active_case(LoadCaseId(id)),
                ActiveResult::Combination => self.project.set_active_combination(LoadCaseId(id)),
                other => self.project.set_active_dynamic(other, id),
            }
            self.display.mode = mode;
        }
        if !ok {
            return;
        }
        for name in &job.skipped {
            self.messages.push(AppMessage::warning(trf!(
                "Skipped drawing {} (result no longer available)",
                "已跳过图纸 {}（结果已不存在）",
                name
            )));
        }
        match job.kind {
            JobKind::SinglePng | JobKind::PresetPngs => {
                for path in &job.written {
                    self.messages.push(AppMessage::info(trf!(
                        "Capture saved to {}",
                        "图形已保存到 {}",
                        path.display()
                    )));
                }
            }
            JobKind::Gif => {
                let path = unique_path(job.target.clone());
                let delay = job.settings.gif_delay_cs();
                match viewport_poc::capture::encode_gif(
                    &job.frames,
                    delay,
                    job.settings.loop_playback,
                )
                .and_then(|bytes| {
                    std::fs::write(&path, bytes)
                        .map_err(|e| format!("could not write {} ({e})", path.display()))
                }) {
                    Ok(()) => self.messages.push(AppMessage::info(trf!(
                        "Animation GIF saved to {} ({} frames)",
                        "动画 GIF 已保存到 {}（{} 帧）",
                        path.display(),
                        job.frames.len()
                    ))),
                    Err(e) => self.messages.push(AppMessage::error(trf!(
                        "GIF export failed: {e}",
                        "GIF 导出失败：{e}"
                    ))),
                }
            }
            JobKind::PngSequence => {
                let mut written = 0usize;
                let mut error: Option<String> = None;
                for (i, frame) in job.frames.iter().enumerate() {
                    let path = job.target.join(format!("{}-{:04}.png", job.stem, i + 1));
                    match write_png(&path, frame) {
                        Ok(()) => written += 1,
                        Err(e) => {
                            error = Some(e);
                            break;
                        }
                    }
                }
                match error {
                    None => self.messages.push(AppMessage::info(trf!(
                        "Frame sequence saved to {} ({} frames)",
                        "帧序列已保存到 {}（{} 帧）",
                        job.target.display(),
                        written
                    ))),
                    Some(e) => self.messages.push(AppMessage::error(e)),
                }
            }
            JobKind::Atlas => {
                // Index lists only the drawings actually written;
                // skipped ones were reported above and are noted in
                // the index file too (never silent).
                let written_names: std::collections::HashSet<String> = job
                    .written
                    .iter()
                    .filter_map(|p| p.file_name().map(|n| n.to_string_lossy().to_string()))
                    .collect();
                let entries: Vec<AtlasEntry> = job
                    .atlas_entries
                    .iter()
                    .filter(|e| written_names.contains(&e.file_name))
                    .cloned()
                    .collect();
                let album = job.atlas_album.clone().unwrap_or_default();
                let mut md = viewport_poc::report::atlas_index_markdown(
                    &job.atlas_title,
                    &today(),
                    &entries,
                );
                if !job.skipped.is_empty() {
                    md.push_str(&format!(
                        "跳过 Skipped ({}): {}\n",
                        job.skipped.len(),
                        job.skipped.join(", ")
                    ));
                }
                let html = viewport_poc::report::atlas_index_html(
                    &job.atlas_title,
                    &today(),
                    &entries,
                    &album,
                );
                let md_path = job.target.join("index.md");
                let html_path = job.target.join("index.html");
                match std::fs::write(&md_path, md).and_then(|()| std::fs::write(&html_path, html)) {
                    Ok(()) => self.messages.push(AppMessage::info(trf!(
                        "Drawing atlas saved to {} ({} drawings, index.html / index.md)",
                        "图纸图集已保存到 {}（{} 张图，index.html / index.md）",
                        job.target.display(),
                        entries.len()
                    ))),
                    Err(e) => self.messages.push(AppMessage::error(trf!(
                        "Atlas index failed: {e}",
                        "图集索引写入失败：{e}"
                    ))),
                }
            }
            JobKind::ReportImages => {
                if let Some(mut pending) = job.report {
                    // Frames pair with the steps that produced them
                    // (skipped steps have no frame).
                    let mut images = Vec::new();
                    for (i, (step, frame)) in job
                        .steps
                        .iter()
                        .filter(|st| !job.skipped.contains(&st.name))
                        .zip(&job.frames)
                        .enumerate()
                    {
                        match viewport_poc::capture::encode_png(frame) {
                            Ok(png) => images.push(ReportImage {
                                caption: step.name.clone(),
                                file_name: format!("fig{}-{}.png", i + 1, step.name),
                                png,
                            }),
                            Err(e) => self.messages.push(AppMessage::warning(trf!(
                                "Report figure {} failed ({e}); text report continues",
                                "计算书插图 {} 失败（{e}）；文本报告继续生成",
                                step.name
                            ))),
                        }
                    }
                    pending.input.images = images;
                    super::report::write_report_files(self, &pending);
                }
            }
        }
        self.bottom_tab = crate::ui::status::BottomTab::SolverLog;
    }

    fn cancel_capture_job(&mut self) {
        if self.capture.job.is_some() {
            self.finish_job(false);
            self.messages
                .push(AppMessage::warning(tr("Capture cancelled")));
        }
    }

    pub(crate) fn remember_folder(&mut self, dir: &Path) {
        self.capture.folder = dir.to_string_lossy().to_string();
        self.persist_settings();
    }

    pub(crate) fn export_dir(&self) -> PathBuf {
        if self.capture.folder.trim().is_empty() {
            super::super::screenshot::capture_dir()
        } else {
            // G4: a remembered folder that no longer exists falls back
            // to its nearest existing ancestor for the native dialog.
            let wanted = PathBuf::from(self.capture.folder.trim());
            super::super::actions::existing_dir(&wanted)
                .unwrap_or_else(super::super::screenshot::capture_dir)
        }
    }

    fn capture_stem(&self) -> String {
        format!(
            "{}-{}",
            viewport_poc::capture::sanitize_filename(&self.project.name),
            today()
        )
    }

    /// Capture the current view to a PNG chosen in a save dialog.
    fn capture_current_png(&mut self) {
        let dir = self.export_dir();
        let stem = self.capture_stem();
        let picked = rfd::FileDialog::new()
            .set_title(tr("Save capture PNG"))
            .set_directory(&dir)
            .set_file_name(format!("{stem}.png"))
            .add_filter("PNG", &["png"])
            .save_file();
        let Some(path) = picked else { return };
        if let Some(parent) = path.parent() {
            self.remember_folder(parent);
        }
        self.start_capture_job(
            JobKind::SinglePng,
            vec![Step::simple("current".into(), None, None)],
            path,
            stem,
        );
    }

    /// Capture front / top / side / iso into a chosen folder.
    fn capture_presets(&mut self) {
        let dir = self.export_dir();
        let picked = rfd::FileDialog::new()
            .set_title(tr("Capture folder (front / top / side / iso)"))
            .set_directory(&dir)
            .pick_folder();
        let Some(folder) = picked else { return };
        self.remember_folder(&folder);
        let stem = self.capture_stem();
        let steps = [
            ("front", StandardView::Front),
            ("top", StandardView::Top),
            ("side", StandardView::Right),
            ("iso", StandardView::Iso),
        ]
        .into_iter()
        .map(|(name, view)| Step::simple(name.into(), Some(view), None))
        .collect();
        self.start_capture_job(JobKind::PresetPngs, steps, folder, stem);
    }

    /// Export the loaded animation as GIF or a PNG frame sequence.
    fn export_animation(&mut self, gif: bool) {
        if self.capture.anim.is_none()
            && let Err(e) = self.load_animation()
        {
            self.messages.push(AppMessage::error(trs(&e).to_string()));
            return;
        }
        let settings = self.capture_settings();
        let n = settings.export_frames.clamp(2, MAX_EXPORT_FRAMES);
        let steps: Vec<Step> = (0..n)
            .map(|i| {
                Step::simple(
                    format!("frame-{:04}", i + 1),
                    None,
                    Some(i as f64 / (n - 1) as f64),
                )
            })
            .collect();
        let dir = self.export_dir();
        let stem = format!("{}-animation", self.capture_stem());
        if gif {
            let picked = rfd::FileDialog::new()
                .set_title(tr("Save animation GIF"))
                .set_directory(&dir)
                .set_file_name(format!("{stem}.gif"))
                .add_filter("GIF", &["gif"])
                .save_file();
            let Some(path) = picked else { return };
            if let Some(parent) = path.parent() {
                self.remember_folder(parent);
            }
            self.start_capture_job(JobKind::Gif, steps, path, stem);
        } else {
            let picked = rfd::FileDialog::new()
                .set_title(tr("Frame sequence folder"))
                .set_directory(&dir)
                .pick_folder();
            let Some(folder) = picked else { return };
            self.remember_folder(&folder);
            self.start_capture_job(JobKind::PngSequence, steps, folder, stem);
        }
    }
}

fn write_png(path: &Path, img: &RgbaImage) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("could not create {} ({e})", parent.display()))?;
    }
    let bytes = viewport_poc::capture::encode_png(img)?;
    std::fs::write(path, bytes).map_err(|e| format!("could not write {} ({e})", path.display()))
}

// ── Dialogs ──────────────────────────────────────────────────────────────

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    if app.capture.capturing() {
        return;
    }
    capture_dialog(app, ctx);
    animation_dialog(app, ctx);
}

fn settings_grid(app: &mut ViewportApp, ui: &mut egui::Ui, animation: bool) {
    let mut s = app.capture_settings();
    let before = s;
    egui::Grid::new(if animation {
        "nx_anim_settings"
    } else {
        "nx_capture_settings"
    })
    .num_columns(2)
    .spacing([10.0, 5.0])
    .show(ui, |ui| {
        if !animation {
            ui.label(tr("Scale"));
            ui.horizontal_wrapped(|ui| {
                for scale in [1u8, 2, 4] {
                    ui.radio_value(&mut s.scale, scale, format!("{scale}x"));
                }
            });
            ui.end_row();
            ui.label(tr("Background"));
            ui.horizontal_wrapped(|ui| {
                for bg in CaptureBackground::ALL {
                    ui.radio_value(&mut s.background, bg, trs(bg.label()));
                }
            });
            ui.end_row();
            ui.label(tr("Include"));
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut s.include_legend, tr("Legend"));
                ui.checkbox(&mut s.include_title, tr("Title block"));
            });
            ui.end_row();
        } else {
            ui.label(tr("Source"));
            ui.horizontal_wrapped(|ui| {
                for src in AnimationSource::ALL {
                    ui.radio_value(&mut s.source, src, trs(src.label()));
                }
            });
            ui.end_row();
            if s.source == AnimationSource::Static {
                ui.label(tr("Ramp"));
                ui.horizontal_wrapped(|ui| {
                    for ramp in RampKind::ALL {
                        ui.radio_value(&mut s.ramp, ramp, trs(ramp.label()));
                    }
                });
                ui.end_row();
            }
            ui.label(tr("Duration (s)"));
            ui.add(
                egui::DragValue::new(&mut s.duration_s)
                    .range(0.5..=60.0)
                    .speed(0.1),
            );
            ui.end_row();
            ui.label(tr("Speed"));
            ui.add(
                egui::DragValue::new(&mut s.speed)
                    .range(0.1..=4.0)
                    .speed(0.05),
            );
            ui.end_row();
            ui.label(tr("Export frames"));
            ui.add(egui::DragValue::new(&mut s.export_frames).range(2..=MAX_EXPORT_FRAMES));
            ui.end_row();
            ui.label(tr("Frame rate (fps)"));
            ui.add(egui::DragValue::new(&mut s.fps).range(1..=60));
            ui.end_row();
            ui.label("");
            ui.checkbox(&mut s.loop_playback, tr("Loop"));
            ui.end_row();
            ui.label(tr("Background"));
            ui.horizontal_wrapped(|ui| {
                for bg in CaptureBackground::ALL {
                    ui.radio_value(&mut s.background, bg, trs(bg.label()));
                }
            });
            ui.end_row();
            ui.label(tr("Include"));
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut s.include_legend, tr("Legend"));
                ui.checkbox(&mut s.include_title, tr("Title block"));
            });
            ui.end_row();
        }
    });
    if s != before {
        app.set_capture_settings(s);
    }
}

fn folder_row(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Folder"));
        let mut folder = app.capture.folder.clone();
        if ui
            .add(egui::TextEdit::singleline(&mut folder).desired_width(300.0))
            .changed()
        {
            app.capture.folder = folder;
        }
        if ui.button(tr("Browse…")).clicked()
            && let Some(dir) = rfd::FileDialog::new()
                .set_title(tr("Capture folder"))
                .set_directory(app.export_dir())
                .pick_folder()
        {
            app.remember_folder(&dir);
        }
    });
}

fn capture_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.capture.capture_dialog {
        return;
    }
    let mut open = true;
    let id = egui::Id::unique("nx_capture_dialog");
    let mut action: Option<&'static str> = None;
    egui::Window::new(trs(CaptureTool::Capture.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(860.0, 150.0))
        .dockable(ctx, id, trs(CaptureTool::Capture.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_NARROW);
            settings_grid(app, ui, false);
            folder_row(app, ui);
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Capture current view…")).clicked() {
                    action = Some("current");
                }
                if ui.button(tr("Capture front / top / side / iso…")).clicked() {
                    action = Some("presets");
                }
            });
            ui.label(theme::small(tr(
                "PNG of the viewport only (view cube, help text and stage strip are excluded). 1x is the native framebuffer size; 2x / 4x upscale it (nearest neighbour) — there is no higher-resolution offscreen re-render (partial). White / transparent render with the light palette; transparent edges can fringe. Settings are saved in the project file, the folder in the app settings.",
            )));
        });
    app.capture.capture_dialog = open;
    match action {
        Some("current") => app.capture_current_png(),
        Some("presets") => app.capture_presets(),
        _ => {}
    }
}

fn animation_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.capture.animation_dialog {
        return;
    }
    let mut open = true;
    let id = egui::Id::unique("nx_animation_dialog");
    let mut action: Option<&'static str> = None;
    let settings = app.capture_settings();
    let (u, playing, frame, frames, label) = match &app.capture.anim {
        Some(anim) => {
            let frames = settings.export_frames.clamp(2, MAX_EXPORT_FRAMES) as usize;
            (
                anim.u,
                anim.playing,
                (anim.u * (frames - 1) as f64).round() as usize + 1,
                frames,
                format!(
                    "{} — {}",
                    trs(&anim.label),
                    anim.timeline.frame_label(anim.u)
                ),
            )
        }
        None => (0.0, false, 0, 0, String::new()),
    };
    let mut slider_u = u;
    // PP2a influence-line linkage panel data (moving source only).
    let mut link_case = app.capture.link_case;
    let mut link_lane = app.capture.link_lane;
    let mut link_comp = app.capture.link_comp;
    let link_cases: Vec<(u32, String)> = app
        .project
        .model
        .as_ref()
        .map(|m| {
            m.moving()
                .cases
                .iter()
                .map(|c| (c.id, c.name.clone()))
                .collect()
        })
        .unwrap_or_default();
    if link_case.is_none() {
        link_case = app
            .capture
            .moving_frame()
            .map(|f| f.case)
            .or_else(|| link_cases.first().map(|c| c.0));
    }
    let link_lanes: Vec<(u32, String)> = app
        .project
        .model
        .as_ref()
        .map(|m| {
            m.moving()
                .lanes
                .iter()
                .map(|l| (l.id, l.name.clone()))
                .collect()
        })
        .unwrap_or_default();
    if link_lane.is_none() {
        link_lane = app
            .p7
            .il
            .map(|v| v.lane)
            .or_else(|| link_lanes.first().map(|l| l.0));
    }
    // Influence series + current value for the linked lane/component.
    #[allow(clippy::type_complexity)]
    let link_view: Option<(Vec<f64>, Vec<f64>, Vec<(f64, f64)>, Option<String>)> = (|| {
        if settings.source != AnimationSource::Moving {
            return None;
        }
        let model = app.project.model.as_ref()?;
        let mv = app.project.analysis.as_ref()?.moving.as_ref()?;
        let lane_id = link_lane?;
        let li = mv.lanes.iter().position(|l| l.id == lane_id)?;
        let rc = link_comp.resolve(model)?;
        let lane = &mv.lanes[li];
        let ci = rc.index(lane.table.n_nodes);
        if ci >= lane.table.n_components() {
            return None;
        }
        let frame = app.capture.moving_frame();
        let markers = frame
            .as_ref()
            .map(|f| f.axles.iter().map(|a| (a.s, a.load)).collect())
            .unwrap_or_default();
        let note = frame.and_then(|f| {
            let v = mv.frame_response(&f, li, rc)?;
            let integral = mv.lane_integral(li, rc).unwrap_or(0.0);
            Some(if f.lane_q != 0.0 {
                trf!(
                    "Front s = {:.2} m · current value = {:.4e} (q\u{b7}\u{222b}\u{3b7}ds = {:.4e}, \u{222b}\u{3b7}ds = {:.4e} m, this lane)",
                    "车头 s = {:.2} m · 当前量值 = {:.4e}（q·∫ηds = {:.4e}，∫ηds = {:.4e} m，本车道）",
                    f.front_s,
                    v,
                    f.lane_q * integral,
                    integral
                )
            } else {
                trf!(
                    "Front s = {:.2} m · current value = {:.4e} (\u{3a3}p\u{b7}\u{3b7}(s), this lane)",
                    "车头 s = {:.2} m · 当前量值 = {:.4e}（Σp·η(s)，本车道）",
                    f.front_s,
                    v
                )
            })
        });
        Some((lane.table.s(), lane.table.line(ci), markers, note))
    })();
    egui::Window::new(trs(CaptureTool::Animation.label()))
        .id(id)
        .resizable(false)
        .default_pos(egui::pos2(860.0, 190.0))
        .dockable(ctx, id, trs(CaptureTool::Animation.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(480.0);
            settings_grid(app, ui, true);
            folder_row(app, ui);
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Load animation")).clicked() {
                    action = Some("load");
                }
                let play_label = if playing { tr("Pause") } else { tr("Play") };
                if ui
                    .add_enabled(app.capture.anim_active(), egui::Button::new(play_label))
                    .clicked()
                {
                    action = Some("play");
                }
                if ui
                    .add_enabled(app.capture.anim_active(), egui::Button::new(tr("Step -")))
                    .clicked()
                {
                    action = Some("step-");
                }
                if ui
                    .add_enabled(app.capture.anim_active(), egui::Button::new(tr("Step +")))
                    .clicked()
                {
                    action = Some("step+");
                }
                if ui
                    .add_enabled(app.capture.anim_active(), egui::Button::new(tr("Stop")))
                    .clicked()
                {
                    action = Some("stop");
                }
            });
            if app.capture.anim_active() {
                ui.horizontal_wrapped(|ui| {
                    ui.label(trf!("Frame {}/{}", "帧 {}/{}", frame, frames));
                    if ui
                        .add(egui::Slider::new(&mut slider_u, 0.0..=1.0).show_value(false))
                        .changed()
                    {
                        action = Some("seek");
                    }
                });
                ui.label(theme::small(&label));
            }
            if settings.source == AnimationSource::Moving {
                ui.separator();
                ui.strong(tr("Influence line linkage"));
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Moving load case"));
                    let cur = link_case
                        .and_then(|id| link_cases.iter().find(|c| c.0 == id))
                        .map(|c| c.1.clone())
                        .unwrap_or_else(|| "(none)".into());
                    egui::ComboBox::from_id_salt("link_case")
                        .selected_text(trs(cur))
                        .show_ui(ui, |ui| {
                            for c in &link_cases {
                                if ui
                                    .selectable_value(&mut link_case, Some(c.0), trs(&c.1))
                                    .changed()
                                {
                                    action = Some("link_load");
                                }
                            }
                        });
                    ui.label(tr("Lane"));
                    let cur = link_lane
                        .and_then(|id| link_lanes.iter().find(|l| l.0 == id))
                        .map(|l| l.1.clone())
                        .unwrap_or_else(|| "(none)".into());
                    egui::ComboBox::from_id_salt("link_lane")
                        .selected_text(trs(cur))
                        .show_ui(ui, |ui| {
                            for l in &link_lanes {
                                ui.selectable_value(&mut link_lane, Some(l.0), trs(&l.1));
                            }
                        });
                });
                super::p7::comp_editor(ui, "link_comp", &mut link_comp);
                match &link_view {
                    Some((s_axis, eta, markers, note)) => {
                        super::p7::il_plot(ui, s_axis, eta, markers);
                        if let Some(note) = note {
                            ui.label(theme::small(note));
                        } else {
                            ui.label(theme::small(tr(
                                "Load the animation to link the axle positions to the influence line.",
                            )));
                        }
                    }
                    None => {
                        ui.label(theme::small(tr(
                            "No moving-load result for the selected lane / component: define moving load cases and run the analysis.",
                        )));
                    }
                }
                ui.label(theme::small(tr(
                    "Axle markers and the current value follow the animation frame; ordinates at a shear jump take the travel-direction single-sided limit. The value counts the selected lane only (all lanes of the case are loaded in the viewport). Lane-load q covers the full lane in the animation (partial convention).",
                )));
            }
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Export GIF…")).clicked() {
                    action = Some("gif");
                }
                if ui.button(tr("Export PNG frames…")).clicked() {
                    action = Some("frames");
                }
            });
            ui.label(theme::small(tr(
                "Display only: snapshots are interpolated, nothing is re-solved. Static ramps the selected result; stages / time history / pushover / moving load need their results first. GIF colours are quantised to a 256-colour palette and frames are downscaled to 960 px (partial); PNG frames keep the capture scale. Settings are saved in the project file, the folder in the app settings.",
            )));
        });
    app.capture.animation_dialog = open;
    app.capture.link_case = link_case;
    app.capture.link_lane = link_lane;
    app.capture.link_comp = link_comp;
    if let Some(lane) = link_lane {
        app.p7.il = Some(super::p7::IlView {
            lane,
            comp: link_comp,
        });
    }
    match action {
        Some("load") | Some("link_load") => {
            if let Err(e) = app.load_animation() {
                app.messages.push(AppMessage::error(trs(&e).to_string()));
            }
        }
        Some("play") => {
            if let Some(anim) = &mut app.capture.anim {
                anim.playing = !anim.playing;
                anim.last_time = None;
                if anim.playing && anim.u >= 1.0 {
                    anim.u = 0.0;
                }
            }
            app.apply_anim_frame();
        }
        Some("step-") | Some("step+") => {
            let n = settings.export_frames.clamp(2, MAX_EXPORT_FRAMES) as f64;
            let d = if action == Some("step+") {
                1.0 / (n - 1.0)
            } else {
                -1.0 / (n - 1.0)
            };
            if let Some(anim) = &mut app.capture.anim {
                anim.playing = false;
            }
            app.set_anim_u(u + d);
        }
        Some("seek") => {
            if let Some(anim) = &mut app.capture.anim {
                anim.playing = false;
            }
            app.set_anim_u(slider_u);
        }
        Some("stop") => app.stop_animation(),
        Some("gif") => app.export_animation(true),
        Some("frames") => app.export_animation(false),
        _ => {}
    }
}

/// Floating transport overlay while an animation is loaded (the dialog
/// may be closed); suppressed during capture jobs.
pub(crate) fn anim_overlay(app: &mut ViewportApp, ui: &mut egui::Ui, rect: egui::Rect) {
    if app.capture.capturing() || !app.capture.anim_active() {
        return;
    }
    let settings = app.capture_settings();
    let (u, playing, label) = {
        let anim = app.capture.anim.as_ref().unwrap();
        (
            anim.u,
            anim.playing,
            format!(
                "{} — {}",
                trs(&anim.label),
                anim.timeline.frame_label(anim.u)
            ),
        )
    };
    let frames = settings.export_frames.clamp(2, MAX_EXPORT_FRAMES) as usize;
    let frame = (u * (frames - 1) as f64).round() as usize + 1;
    let mut action: Option<&'static str> = None;
    egui::Area::new(egui::Id::unique("nx_anim_overlay"))
        .fixed_pos(egui::pos2(rect.min.x + 10.0, rect.min.y + 10.0))
        .show(ui.ctx(), |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .button(if playing { tr("Pause") } else { tr("Play") })
                        .clicked()
                    {
                        action = Some("play");
                    }
                    if ui.button(tr("Step -")).clicked() {
                        action = Some("step-");
                    }
                    if ui.button(tr("Step +")).clicked() {
                        action = Some("step+");
                    }
                    ui.label(trf!("Frame {}/{}", "帧 {}/{}", frame, frames));
                    ui.label(theme::small(&label));
                    if ui.button(tr("Stop")).clicked() {
                        action = Some("stop");
                    }
                });
            });
        });
    match action {
        Some("play") => {
            if let Some(anim) = &mut app.capture.anim {
                anim.playing = !anim.playing;
                anim.last_time = None;
                if anim.playing && anim.u >= 1.0 {
                    anim.u = 0.0;
                }
            }
            app.apply_anim_frame();
        }
        Some("step-") | Some("step+") => {
            let d = 1.0 / (frames - 1) as f64;
            if let Some(anim) = &mut app.capture.anim {
                anim.playing = false;
            }
            app.set_anim_u(if action == Some("step+") {
                u + d
            } else {
                u - d
            });
        }
        Some("stop") => app.stop_animation(),
        _ => {}
    }
}

/// Debug screenshot hook: `NX_CAPTURE_DEMO=dialog|anim|export:<dir>`
/// (debug builds only) — portal frame, solved, deformed.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    let Ok(scenario) = std::env::var("NX_CAPTURE_DEMO") else {
        return;
    };
    if scenario == "pp2a_il" {
        // PP2a screenshot: P7 bridge, moving-load animation mid-way,
        // influence-line linkage panel + viewport axle markers.
        app.project.load_model(
            "PP2a influence linkage demo".into(),
            viewport_poc::moving::p7_demo_bridge(),
        );
        app.history.clear();
        app.rebuild_scene();
        app.run_solve();
        app.display.show_node_labels = false;
        app.left_panel_collapsed = true;
        app.inspector_collapsed = true;
        app.bottom_dock_collapsed = true;
        if let Some(t) = super::registry::tab_named("Results") {
            app.nx_tab = t;
        }
        let mid = app
            .project
            .model
            .as_ref()
            .and_then(|m| m.members().get(9).map(|x| x.id.0))
            .unwrap_or(1);
        let lane = app
            .project
            .model
            .as_ref()
            .and_then(|m| m.moving().lanes.first().map(|l| l.id));
        app.capture.link_lane = lane;
        app.capture.link_comp = super::p7::CompSel {
            kind: 2,
            id: mid,
            dof: 4,
            end_j: false,
        };
        app.open_capture_tool(CaptureTool::InfluenceLinkage);
        app.set_anim_u(0.45);
        app.fit_view_tight(1.6);
        return;
    }
    app.project.load_model(
        "Capture demo portal".into(),
        viewport_poc::model::PresetModel::Portal.build_edit(),
    );
    app.history.clear();
    app.rebuild_scene();
    app.run_solve();
    app.display.mode = ResultViewMode::Deformed;
    app.display.deformation_scale = 10.0;
    app.display.show_node_labels = false;
    app.fit_view_tight(1.98);
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.bottom_dock_collapsed = true;
    if let Some(t) = super::registry::tab_named("Results") {
        app.nx_tab = t;
    }
    match scenario.as_str() {
        "dialog" => {
            app.capture.capture_dialog = true;
            app.capture.animation_dialog = true;
        }
        "anim" => {
            if app.load_animation().is_ok() {
                app.set_anim_u(0.5);
            }
        }
        s if s.starts_with("export:") => {
            let dir = PathBuf::from(&s["export:".len()..]);
            let _ = std::fs::create_dir_all(&dir);
            app.capture.folder = dir.to_string_lossy().to_string();
            if app.load_animation().is_ok() {
                let mut settings = app.capture_settings();
                settings.export_frames = 12;
                settings.background = CaptureBackground::White;
                app.set_capture_settings(settings);
                let steps: Vec<Step> = (0..12)
                    .map(|i| {
                        Step::simple(format!("frame-{:04}", i + 1), None, Some(i as f64 / 11.0))
                    })
                    .collect();
                app.start_capture_job(
                    JobKind::PngSequence,
                    steps,
                    dir.clone(),
                    "demo-animation".into(),
                );
            }
        }
        s if s.starts_with("gif:") => {
            let dir = PathBuf::from(&s["gif:".len()..]);
            let _ = std::fs::create_dir_all(&dir);
            app.capture.folder = dir.to_string_lossy().into_owned();
            if app.load_animation().is_ok() {
                let mut settings = app.capture_settings();
                settings.export_frames = 12;
                app.set_capture_settings(settings);
                let steps: Vec<Step> = (0..12)
                    .map(|i| {
                        Step::simple(format!("frame-{:04}", i + 1), None, Some(i as f64 / 11.0))
                    })
                    .collect();
                app.start_capture_job(
                    JobKind::Gif,
                    steps,
                    dir.join("demo-animation.gif"),
                    "demo".into(),
                );
            }
        }
        s if s.starts_with("capture:") => {
            let dir = PathBuf::from(&s["capture:".len()..]);
            let _ = std::fs::create_dir_all(&dir);
            app.capture.folder = dir.to_string_lossy().to_string();
            let mut settings = app.capture_settings();
            settings.scale = 2;
            settings.background = CaptureBackground::White;
            app.set_capture_settings(settings);
            app.start_capture_job(
                JobKind::SinglePng,
                vec![Step::simple("current".into(), None, None)],
                dir.join("demo-capture.png"),
                "demo".into(),
            );
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::i18n;

    #[test]
    fn zh_coverage() {
        // Every English UI string of this module has a Chinese entry.
        let strings = [
            CaptureTool::Capture.label(),
            CaptureTool::Animation.label(),
            "Current",
            "White",
            "Transparent",
            "Static result",
            "Construction stages",
            "Time history",
            "Pushover",
            "Moving load",
            "Triangle",
            "Sine",
            "Once",
            "Scale",
            "Background",
            "Include",
            "Legend",
            "Title block",
            "Source",
            "Ramp",
            "Duration (s)",
            "Speed",
            "Export frames",
            "Frame rate (fps)",
            "Loop",
            "Folder",
            "Browse…",
            "Capture current view…",
            "Capture front / top / side / iso…",
            "Load animation",
            "Play",
            "Pause",
            "Step -",
            "Step +",
            "Stop",
            "Export GIF…",
            "Export PNG frames…",
            "Save capture PNG",
            "Capture folder (front / top / side / iso)",
            "Save animation GIF",
            "Frame sequence folder",
            "Capture folder",
            "Model",
            "Viewport is not visible",
            "Capture cancelled",
            "Animation stopped: the model or results changed",
            "Run the analysis and select a result first",
            "Run the analysis first",
            "No construction-stage results (define stages and analyse)",
            "Stage step missing",
            "Run a time-history analysis first (Analysis tab)",
            "Time-history result has too few steps",
            "Run a pushover analysis first (Analysis tab)",
            "Pushover result has too few steps",
            "No moving-load results (define a moving load case and analyse)",
            "Moving-load animation has too few positions",
            "PNG of the viewport only (view cube, help text and stage strip are excluded). 1x is the native framebuffer size; 2x / 4x upscale it (nearest neighbour) — there is no higher-resolution offscreen re-render (partial). White / transparent render with the light palette; transparent edges can fringe. Settings are saved in the project file, the folder in the app settings.",
            "Display only: snapshots are interpolated, nothing is re-solved. Static ramps the selected result; stages / time history / pushover / moving load need their results first. GIF colours are quantised to a 256-colour palette and frames are downscaled to 960 px (partial); PNG frames keep the capture scale. Settings are saved in the project file, the folder in the app settings.",
        ];
        let missing: Vec<&&str> = strings.iter().filter(|s| i18n::zh(s).is_none()).collect();
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }

    #[test]
    fn unique_path_avoids_overwrite() {
        let dir = std::env::temp_dir().join("sp-capture-unique-test");
        let _ = std::fs::create_dir_all(&dir);
        let p = dir.join("x.png");
        let _ = std::fs::remove_file(&p);
        assert_eq!(unique_path(p.clone()), p);
        std::fs::write(&p, b"x").unwrap();
        assert_eq!(unique_path(p.clone()), dir.join("x-2.png"));
        let _ = std::fs::remove_file(&p);
    }
}
