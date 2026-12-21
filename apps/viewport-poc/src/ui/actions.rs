//! Application command logic on [`ViewportApp`](crate::ViewportApp).
//!
//! These are the non-rendering operations (load/save, undo/redo, solve,
//! selection validation, the member-edit buffer, dirty-guarded requests)
//! shared by the menu bar, tree, inspector and dialogs.  They live in a
//! child module of the crate root so they can reach the private state
//! fields declared in `main.rs`.

use egui;

use structural_analysis::FrameAnalysisResult3D;
use viewport_poc::app_state::{AppMessage, Project};
use viewport_poc::camera::{Camera3D, StandardView};
use viewport_poc::display::{CutAxis, ResultDisplayState, ResultViewMode};
use viewport_poc::edit_history::EditHistory;
use viewport_poc::edit_model::{
    EditModel, MemberId, MemberPointLoad3D, MemberUniformLoad3D, NodalLoadSpec, NodeId, SupportSpec,
};
use viewport_poc::scene::ViewportScene;
use viewport_poc::selection::{
    CombineMode, PlateId, ScreenRegion, SelectionSet, SelectionState, SolidId,
};
use viewport_poc::{model, persistence, project};

use super::inspector::RightPanelMode;
use super::module::WorkModule;
use super::status::BottomTab;
use crate::{BoundaryPopup, MemberEditBuffer, PendingAction, QuickEdit, ViewportApp};
use viewport_poc::i18n::tr;
use viewport_poc::trf;

impl ViewportApp {
    /// Build the application, threading in settings loaded from disk (and an
    /// optional warning if that file was present but unreadable/corrupt).
    /// Apply the persisted view preferences to the camera and the
    /// in-session display state (view-options round).  Orthographic is the
    /// default: Civil NX treats *Perspective* as an opt-in toggle
    /// (verified-secondary — see `ViewPrefs::DEFAULT_PERSPECTIVE`).
    pub(crate) fn apply_view_prefs(&mut self) {
        let v = self.view_prefs;
        self.camera.ortho = !v.perspective;
        self.camera.fov = (v.fov_degrees as f64).to_radians();
        self.display.show_global_axes = v.origin_axes;
    }

    pub(crate) fn new(
        settings: persistence::AppSettings,
        settings_path: std::path::PathBuf,
        settings_warning: Option<String>,
    ) -> Self {
        let mut messages = vec![AppMessage::info(tr(
            "Application started. Select a model from the browser.",
        ))];
        if let Some(warning) = settings_warning {
            messages.push(AppMessage::warning(trf!(
                "Settings: {warning}",
                "设置：{warning}"
            )));
        }
        Self {
            project: Project::empty(),
            scene: None,
            plate_scene: Default::default(),
            plate_display: Default::default(),
            solid_scene: Default::default(),
            solid_display: Default::default(),
            scene_gen: 0,
            geom_cache: Default::default(),
            camera: Camera3D {
                ortho: !settings.view.perspective,
                fov: (settings.view.fov_degrees as f64).to_radians(),
                ..Camera3D::default()
            },
            view_prefs: settings.view,
            selected: SelectionSet::default(),
            selection: SelectionState::None,
            display: ResultDisplayState {
                show_global_axes: settings.view.origin_axes,
                ..ResultDisplayState::default()
            },
            messages,
            new_node_x: String::new(),
            new_node_y: String::new(),
            new_node_z: String::new(),
            new_member_i: String::new(),
            new_member_j: String::new(),
            member_edit: MemberEditBuffer::default(),
            project_path: None,
            last_project_path: settings
                .last_project_path
                .as_deref()
                .map(std::path::PathBuf::from),
            saved_fingerprint: None,
            file_path_input: settings.last_project_path.clone().unwrap_or_default(),
            focus_project_path: false,
            show_unsaved_dialog: false,
            pending_action: PendingAction::None,
            history: EditHistory::default(),
            module: WorkModule::Model,
            bottom_tab: BottomTab::Problems,
            bottom_dock_collapsed: false,
            inspector_collapsed: false,
            left_panel_collapsed: false,
            right_panel_mode: RightPanelMode::default(),
            section_editor: super::section::SectionEditorState::default(),
            dark_mode: settings.dark_mode,
            settings_path,
            last_persisted_dark_mode: settings.dark_mode,
            font_scale: settings.ui_font_scale(),
            last_persisted_font_scale: settings.ui_font_scale(),
            language_setting: {
                // Unit tests build many apps and assert English strings: the
                // process-wide language is only taken from settings in the
                // real binary.
                #[cfg(not(test))]
                viewport_poc::i18n::set_lang(settings.ui_language());
                settings.language.clone()
            },
            gpu_backend_setting: settings.gpu_backend.clone(),
            dock: super::dock::DockUi::default(),
            job: None,
            job_followup: None,
            job_error: None,
            exit_job_dialog: false,
            exit_confirmed: false,
            render_quality_open: false,
            view_options_open: false,
            window_prefs: settings.window,
            window_rescue_done: false,
            ctx_menu_target: SelectionState::None,
            quick_edit: None,
            boundary_popup: None,
            box_select_start: None,
            sel_filter: Default::default(),
            hover_target: SelectionState::None,
            box_live: std::cell::Cell::new(None),
            demo_box_band: None,
            palette: super::palette::PaletteState::default(),
            new_case_name: String::new(),
            new_combo_name: String::new(),
            editing_combination: None,
            combo_terms_buffer: Vec::new(),
            nx_tab: super::nx::registry::tab_for_module(WorkModule::Model).unwrap_or(0),
            nx_mode: 0,
            nx_placeholder: None,
            tree_tab: super::nx::panes::TreeTab::default(),
            table_kind: super::nx::panes::TableKind::default(),
            table_ui: Default::default(),
            classic_chrome: false,
            p2: Default::default(),
            p3: Default::default(),
            p4: Default::default(),
            p5: Default::default(),
            p6: Default::default(),
            p7: Default::default(),
            p8: Default::default(),
            p9: Default::default(),
            steel: Default::default(),
            concrete: Default::default(),
            steel_intl: Default::default(),
            timber: Default::default(),
            seismic: Default::default(),
            composite: Default::default(),
            building: Default::default(),
            bridge_design: Default::default(),
            connections: Default::default(),
            io: Default::default(),
            analysis_round: Default::default(),
            p10: Default::default(),
            p10b: Default::default(),
            general: Default::default(),
            plates_ui: Default::default(),
            solids_ui: Default::default(),
            select_ui: Default::default(),
            batch: Default::default(),
            checker_ui: Default::default(),
            about_open: false,
            update: super::update::UpdateUi::new(settings.update.clone()),
            snapview: Default::default(),
            results_view: Default::default(),
            snap_prefs: settings.snap.sanitized(),
            param_prefs: settings.param.sanitized(),
            dxf_prefs: settings.dxf.sanitized(),
            table_prefs: settings.table_import.sanitized(),
            ifc_prefs: settings.ifc_import.sanitized(),
            draw: super::draw::DrawUi::new(settings.draw.sanitized()),
            capture: {
                let mut c = super::nx::capture::CaptureUi::default();
                c.folder = settings.capture_dir.clone().unwrap_or_default();
                c
            },
            report_ui: Default::default(),
            bridge: Default::default(),
            storey: Default::default(),
            ai: super::ai::AiUi::new(settings.ai.clone()),
            nav: {
                // Seed the recent list from the pre-G1 last-project path
                // so the start page is useful on the first G1 launch.
                let mut nav = settings.nav.clone().sanitized();
                if nav.recent_files.is_empty()
                    && let Some(last) = &settings.last_project_path
                {
                    nav.push_recent_file(last);
                }
                nav
            },
            start_open: false,
            start_notice: None,
            beam_load_templates: settings.beam_load_templates.clone(),
            autosave_prefs: settings.autosave.sanitized(),
            autosave_last: None,
            autosave_fingerprint: None,
            recovery_offer: None,
            recovery_checked: false,
        }
    }

    /// Persist the current app settings (theme + window size) to disk.
    ///
    /// Called when the theme toggles and when the window is closing.  A failed
    /// write is surfaced in the message dock rather than silently swallowed.
    pub(crate) fn persist_settings(&mut self) {
        let settings = persistence::AppSettings {
            dark_mode: self.dark_mode,
            window: self.window_prefs,
            last_project_path: self
                .last_project_path
                .as_ref()
                .map(|p| p.to_string_lossy().to_string()),
            language: self.language_setting.clone(),
            gpu_backend: self.gpu_backend_setting.clone(),
            render: viewport_poc::display::quality(),
            view: self.view_prefs,
            snap: self.snap_prefs,
            param: self.param_prefs,
            dxf: self.dxf_prefs.clone(),
            table_import: self.table_prefs.clone(),
            ifc_import: self.ifc_prefs.clone(),
            draw: self.draw.prefs,
            capture_dir: (!self.capture.folder.trim().is_empty())
                .then(|| self.capture.folder.clone()),
            update: self.update.prefs.clone(),
            ai: self.ai.prefs.clone(),
            nav: self.nav.clone(),
            font_scale: (self.font_scale != persistence::DEFAULT_FONT_SCALE)
                .then_some(self.font_scale),
            beam_load_templates: self.beam_load_templates.clone(),
            autosave: self.autosave_prefs,
        };
        if let Err(e) = persistence::save_settings(&self.settings_path, &settings) {
            self.messages.push(AppMessage::warning(trf!(
                "Could not save settings: {e}",
                "无法保存设置：{e}"
            )));
        }
        // Record the attempted value either way so a permanently failing save
        // does not retry on every subsequent frame.
        self.last_persisted_dark_mode = self.dark_mode;
        self.last_persisted_font_scale = self.font_scale;
    }

    /// Borrow the current analysis result, or `None` if stale/failed/none.
    ///
    /// Delegates to [`Project::analysis_result`] (Policy A).
    pub(crate) fn analysis_result(&self) -> Option<&FrameAnalysisResult3D> {
        // Deformation animation (tail round H): the interpolated frame
        // replaces the displayed result (display only).
        if let Some(r) = &self.capture.override_result {
            return Some(r);
        }
        self.project.analysis_result()
    }

    /// Whether the analysis may be run.
    ///
    /// Single source of truth for the enabled state of every run control —
    /// the inspector's "Run Analysis" button, the Analysis menu's "Solve"
    /// entry and the quick-action "Solve" button.  A model must be loaded
    /// *and* contain at least one node: an empty model has nothing to solve,
    /// and [`Project::solve`] on it would only fail.
    pub(crate) fn can_run_analysis(&self) -> bool {
        self.project.model.as_ref().is_some_and(|m| m.n_nodes() > 0)
    }

    /// Commit a model transition as the result of an engineering edit.
    ///
    /// Records the previous model in the undo history — tagged with a short
    /// `label` describing the edit (e.g. `"Add node N5"`) so the bottom
    /// History dock can list it — replaces the current model, clears the redo
    /// stack, invalidates analysis, and rebuilds the viewport scene.  The
    /// caller must ensure the new model differs from the old one (no-op edits
    /// should not call this).
    ///
    /// Uses [`Project::replace_model_after_edit`] so a model that *was*
    /// solved is reported as `Stale` after the edit (its result is kept but
    /// hidden by Policy A), rather than falling back to `NeverSolved`.
    /// Undo/redo use the wholesale [`Project::replace_model`], which discards
    /// the result.
    ///
    /// Returns `false` (and changes nothing) while a background job runs:
    /// model editing is locked during a run (see `ui::jobs`).
    pub(crate) fn commit_edit(&mut self, new_model: EditModel, label: impl Into<String>) -> bool {
        self.commit_edit_inner(new_model, label, true)
    }

    /// [`commit_edit`](Self::commit_edit) without re-framing the camera
    /// (M1 direct modeling: each drawn entity is one undo step, and the
    /// view must not jump between chain clicks).
    pub(crate) fn commit_edit_keep_camera(
        &mut self,
        new_model: EditModel,
        label: impl Into<String>,
    ) -> bool {
        self.commit_edit_inner(new_model, label, false)
    }

    fn commit_edit_inner(
        &mut self,
        new_model: EditModel,
        label: impl Into<String>,
        refit: bool,
    ) -> bool {
        let label = label.into();
        if self.refuse_if_locked(&label) {
            return false;
        }
        if let Some(old_model) = self.project.model.take() {
            self.history.record_labeled(old_model, label);
        }
        self.project.replace_model_after_edit(new_model);
        if refit {
            self.rebuild_scene();
        } else {
            self.rebuild_scene_keep_camera();
        }
        true
    }

    /// Current project display settings (SI / GCS when no model).
    pub(crate) fn display_settings(&self) -> viewport_poc::ucs::ProjectSettings {
        self.project
            .model
            .as_ref()
            .map(|m| *m.settings())
            .unwrap_or_default()
    }

    /// Current display unit system.
    pub(crate) fn display_units(&self) -> viewport_poc::units::UnitSystem {
        self.display_settings().units
    }

    /// Undo the most recent edit.
    pub(crate) fn do_undo(&mut self) {
        if self.refuse_if_locked("Undo") {
            return;
        }
        let Some(current) = self.project.model.clone() else {
            return;
        };
        let Some(mut restored) = self.history.undo(current.clone()) else {
            return;
        };
        let current_rev = current.revision();
        restored.ensure_revision_at_least(current_rev + 1);
        self.project.replace_model(restored);
        if self.draw.modeling {
            self.rebuild_scene_keep_camera();
        } else {
            self.rebuild_scene();
        }
        self.validate_selection();
        self.messages.push(AppMessage::info(tr("Undo")));
    }

    /// Redo the most recently undone edit.
    pub(crate) fn do_redo(&mut self) {
        if self.refuse_if_locked("Redo") {
            return;
        }
        let Some(current) = self.project.model.clone() else {
            return;
        };
        let Some(mut restored) = self.history.redo(current.clone()) else {
            return;
        };
        let current_rev = current.revision();
        restored.ensure_revision_at_least(current_rev + 1);
        self.project.replace_model(restored);
        if self.draw.modeling {
            self.rebuild_scene_keep_camera();
        } else {
            self.rebuild_scene();
        }
        self.validate_selection();
        self.messages.push(AppMessage::info(tr("Redo")));
    }

    /// Load a preset model and immediately solve it.
    pub(crate) fn load_preset(&mut self, preset: model::PresetModel) {
        if self.refuse_if_locked("Load preset") {
            return;
        }
        let name = preset.name().to_string();
        let m = preset.build_edit();
        self.project.load_model(name, m);
        self.messages.push(AppMessage::info(trf!(
            "Loaded '{}'",
            "已加载 '{}'",
            viewport_poc::i18n::trs(preset.name())
        )));
        self.project_path = None;
        self.saved_fingerprint = None;
        self.history.clear();
        self.snapview.reset_project(Default::default());
        self.draw.points.clear();
        self.rebuild_scene();
        self.run_solve();
    }

    /// Rebuild the viewport scene from the current edit model.
    pub(crate) fn rebuild_scene(&mut self) {
        self.rebuild_scene_inner(true);
    }

    /// [`rebuild_scene`](Self::rebuild_scene) keeping target / distance
    /// (M1 direct modeling commits and undo while drawing).
    pub(crate) fn rebuild_scene_keep_camera(&mut self) {
        self.rebuild_scene_inner(false);
    }

    fn rebuild_scene_inner(&mut self, refit: bool) {
        self.scene_gen = self.scene_gen.wrapping_add(1);
        if let Some(ref model) = self.project.model {
            self.scene = Some(ViewportScene::from_edit_model(model));
            self.plate_scene =
                std::sync::Arc::new(viewport_poc::scene::PlateScene::from_edit_model(model));
            self.solid_scene =
                std::sync::Arc::new(viewport_poc::scene::SolidScene::from_edit_model(model));
            if refit && let Some(ref s) = self.scene {
                let (min, max) = s.bounding_box();
                // Refit, keeping the user's projection (ortho/perspective)
                // and orientation: a plain `Camera3D::fit` would reset
                // both to the defaults.
                self.camera.refit(min, max);
            }
            // Keep the section-cut offset valid for the new model bounds.
            self.sync_section_cut();
        } else {
            self.scene = None;
            self.plate_scene = Default::default();
            self.solid_scene = Default::default();
        }
    }

    // ── Phase P5: section cut ───────────────────────────────────────────

    /// The projection range `[min, max]` the section-cut plane can sweep, or
    /// `None` when there is no scene / a degenerate normal.
    pub(crate) fn cut_range(&self) -> Option<(f64, f64)> {
        let scene = self.scene.as_ref()?;
        let n = self.display.section_cut.unit_normal()?;
        Some(scene.projection_range(n))
    }

    /// Re-centre (first time) or clamp the section-cut offset against the
    /// current scene bounds so it works at any model scale.  A no-op with no
    /// scene.
    pub(crate) fn sync_section_cut(&mut self) {
        if let Some((lo, hi)) = self.cut_range() {
            self.display.section_cut.sync_bounds(lo, hi);
        }
    }

    /// Switch the section-cut axis (re-centres the offset on the scene).
    pub(crate) fn set_cut_axis(&mut self, axis: CutAxis) {
        let cut = &mut self.display.section_cut;
        cut.axis = axis;
        cut.normal = None;
        cut.recenter();
        self.sync_section_cut();
    }

    /// Enable / disable the section cut, positioning it on first enable.
    pub(crate) fn set_cut_enabled(&mut self, on: bool) {
        self.display.section_cut.enabled = on;
        if on {
            self.sync_section_cut();
        }
    }

    /// Re-centre the section-cut offset on the scene (`Center on model`).
    pub(crate) fn recenter_section_cut(&mut self) {
        self.display.section_cut.recenter();
        self.sync_section_cut();
    }

    /// Fit / zoom-extents: aim the camera at the scene bounding box.
    ///
    /// No-op when no model is loaded.
    pub(crate) fn fit_view(&mut self) {
        if let Some(ref scene) = self.scene {
            let (min, max) = scene.bounding_box();
            self.camera.frame(min, max);
        }
    }

    /// Zoom to selection (GUI round G3, Shift+F): frame the bounding
    /// box of every selected node / member end / plate / solid node.
    /// No-op (and the command disabled) with an empty selection.  A
    /// single point is expanded to 5 % of the model diagonal so the
    /// camera does not dive onto it.
    pub(crate) fn zoom_to_selection(&mut self) {
        let Some(scene) = &self.scene else { return };
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let mut any = false;
        let mut push = |p: [f64; 3]| {
            any = true;
            for a in 0..3 {
                min[a] = min[a].min(p[a]);
                max[a] = max[a].max(p[a]);
            }
        };
        for id in self.selected.nodes() {
            if let Some(i) = scene.node_ids.iter().position(|n| n == id)
                && let Some(&p) = scene.node_positions.get(i)
            {
                push(p);
            }
        }
        for id in self.selected.members() {
            if let Some(i) = scene.member_index(*id)
                && let Some(&(ni, nj)) = scene.member_nodes.get(i)
            {
                for n in [ni, nj] {
                    if let Some(&p) = scene.node_positions.get(n) {
                        push(p);
                    }
                }
            }
        }
        for id in self.selected.plates() {
            if let Some(k) = self.plate_scene.ids.iter().position(|x| *x == id.0) {
                for &n in &self.plate_scene.plates[k] {
                    if let Some(&p) = scene.node_positions.get(n) {
                        push(p);
                    }
                }
            }
        }
        for id in self.selected.solids() {
            if let Some(k) = self.solid_scene.ids.iter().position(|x| *x == id.0) {
                for &n in &self.solid_scene.nodes[k] {
                    if let Some(&p) = scene.node_positions.get(n) {
                        push(p);
                    }
                }
            }
        }
        if !any {
            return;
        }
        let (smin, smax) = scene.bounding_box();
        let diag = (smax[0] - smin[0])
            .hypot(smax[1] - smin[1])
            .hypot(smax[2] - smin[2]);
        let pad = (0.05 * diag).max(1e-6);
        for a in 0..3 {
            if max[a] - min[a] < pad {
                let c = 0.5 * (min[a] + max[a]);
                min[a] = c - pad * 0.5;
                max[a] = c + pad * 0.5;
            }
        }
        self.camera.frame(min, max);
    }

    /// Orientation-aware tight fit (same as a view-tab click): the model
    /// fills the viewport at the given aspect ratio. No-op without a scene.
    #[cfg(debug_assertions)]
    pub(crate) fn fit_view_tight(&mut self, aspect: f64) {
        if let Some(ref scene) = self.scene {
            let (min, max) = scene.bounding_box();
            self.camera.frame_tight(min, max, aspect);
        }
    }

    /// Debug screenshot framing: fit, zoom in and shift the model into the
    /// left part of the viewport (dialogs open on the right).
    #[cfg(debug_assertions)]
    pub(crate) fn demo_frame_left(&mut self) {
        self.display.show_node_labels = false;
        self.fit_view();
        let d = self.scene_diag();
        self.camera.zoom(0.62);
        self.camera.pan(-0.42 * d, 0.0);
    }

    /// Apply a standard preset camera orientation (keeps target / distance).
    pub(crate) fn set_standard_view(&mut self, view: StandardView) {
        self.camera.set_view(view);
    }

    // ── Phase P4: viewport interaction commands ────────────────────────

    /// Zoom the camera onto a node (keep orientation, move the target).
    pub(crate) fn zoom_to_node(&mut self, id: NodeId) {
        let Some(scene) = &self.scene else {
            return;
        };
        let Some(idx) = scene.node_index(id) else {
            return;
        };
        let p = scene.node_positions[idx];
        self.camera.target = p;
        self.camera.distance = (self.scene_diag() * 0.35).clamp(0.2, 1e5);
    }

    /// Zoom the camera onto a member (frame its two ends).
    pub(crate) fn zoom_to_member(&mut self, id: MemberId) {
        let Some(scene) = &self.scene else {
            return;
        };
        let Some(idx) = scene.member_index(id) else {
            return;
        };
        let Some(mid) = scene.member_midpoint(idx) else {
            return;
        };
        let len = scene.member_length(idx).unwrap_or(1.0);
        self.camera.target = mid;
        self.camera.distance = (len * 2.0).clamp(0.2, 1e5);
    }

    /// Bounding-box diagonal of the scene (≥ 1.0), for framing zooms.
    fn scene_diag(&self) -> f64 {
        let Some(scene) = &self.scene else {
            return 1.0;
        };
        let (min, max) = scene.bounding_box();
        (max[0] - min[0])
            .hypot(max[1] - min[1])
            .hypot(max[2] - min[2])
            .max(1.0)
    }

    // ── Phase P6: multi-selection ──────────────────────────────────────

    /// Replace the whole selection with `set`, keeping the single-entity
    /// projection ([`selection`](crate::ViewportApp::selection)) in lock-step.
    ///
    /// This is the **only** place the two representations are written, so the
    /// authoritative [`selected`](crate::ViewportApp::selected) set and its
    /// primary projection can never drift apart.
    pub(crate) fn set_selection(&mut self, set: SelectionSet) {
        // Select Previous (snap & views round): remember the set being
        // replaced when the selection actually changes.
        if set != self.selected && !self.selected.is_empty() {
            self.snapview.prev_selection = Some(self.selected.clone());
        }
        self.selected = set;
        self.selection = self.selected.primary();
    }

    /// Replace the selection with a single entity (plain click / tree click).
    pub(crate) fn select_only(&mut self, state: SelectionState) {
        self.set_selection(SelectionSet::from_single(state));
    }

    /// Toggle one entity in/out of the selection (Shift+click).  `None` is a
    /// no-op.
    pub(crate) fn select_toggle(&mut self, state: SelectionState) {
        if state == SelectionState::None {
            return;
        }
        let mut set = self.selected.clone();
        set.toggle_state(state);
        self.set_selection(set);
    }

    /// Add one entity to the selection (Ctrl+click).  `None` is a no-op.
    pub(crate) fn select_add(&mut self, state: SelectionState) {
        if state == SelectionState::None {
            return;
        }
        let mut set = self.selected.clone();
        set.add_state(state);
        self.set_selection(set);
    }

    /// Clear the selection.
    pub(crate) fn clear_selection(&mut self) {
        self.set_selection(SelectionSet::default());
    }

    /// Every currently **visible** node, member and plate, in scene order.
    /// Hidden entities are skipped, matching the box-select rule.
    pub(crate) fn visible_entities(&self) -> Vec<SelectionState> {
        let Some(scene) = self.scene.as_ref() else {
            return Vec::new();
        };
        let mut out: Vec<SelectionState> = scene
            .node_ids
            .iter()
            .copied()
            .filter(|&id| !self.display.is_node_hidden(id))
            .map(SelectionState::Node)
            .collect();
        out.extend(
            scene
                .member_ids
                .iter()
                .copied()
                .filter(|&id| !self.display.is_member_hidden(id))
                .map(SelectionState::Member),
        );
        out.extend(
            self.plate_scene
                .ids
                .iter()
                .copied()
                .filter(|&id| !self.display.is_plate_hidden(id))
                .map(|id| SelectionState::Plate(PlateId(id))),
        );
        out.extend(
            self.solid_scene
                .ids
                .iter()
                .copied()
                .filter(|&id| !self.display.is_solid_hidden(id))
                .map(|id| SelectionState::Solid(SolidId(id))),
        );
        out
    }

    /// Select every currently **visible** node, member and plate (Ctrl+A).
    pub(crate) fn select_all_visible(&mut self) {
        let mut set = SelectionSet::default();
        set.extend_states(self.visible_entities());
        self.set_selection(set);
    }

    /// Invert the selection among the visible entities (Ctrl+I): every
    /// visible node / member / plate that is not selected becomes selected
    /// and vice versa.  Hidden selected entities are dropped.
    pub(crate) fn invert_selection(&mut self) {
        let mut set = SelectionSet::default();
        let cur = &self.selected;
        set.extend_states(
            self.visible_entities()
                .into_iter()
                .filter(|s| !cur.contains_state(*s)),
        );
        self.set_selection(set);
    }

    /// Combine `hits` into the selection by `mode` (dialogs, regions).
    pub(crate) fn apply_selection_hits(&mut self, mode: CombineMode, hits: Vec<SelectionState>) {
        let mut set = self.selected.clone();
        set.combine(mode, hits);
        self.set_selection(set);
    }

    /// Entities a screen region selects (window rule, see
    /// [`RegionRule`](structural_model::select::RegionRule)).
    ///
    /// `region` is in **viewport-local points** (origin at the viewport's
    /// top-left, matching [`Camera3D::project`]); `screen` is `[w, h]`.  Every
    /// visible node whose projection falls inside is hit, every visible
    /// member whose **both** projected (section-cut clipped) endpoints fall
    /// inside, and every visible plate whose **all** projected corners fall
    /// inside.  Nodes are projected once and reused for members and plates.
    pub(crate) fn region_hits(
        &self,
        region: &ScreenRegion,
        screen: [f64; 2],
    ) -> Vec<SelectionState> {
        self.region_hits_rule(region, screen, structural_model::select::RegionRule::Window)
    }

    /// [`region_hits`](Self::region_hits) with an explicit rule.  Crossing
    /// (snap & views round; Civil NX right-to-left drag) also selects
    /// members / plates that **intersect the region border** or contain
    /// it, not only those with a corner inside.  Elements with an
    /// unprojectable corner fall back to the corner test.
    pub(crate) fn region_hits_rule(
        &self,
        region: &ScreenRegion,
        screen: [f64; 2],
        rule: structural_model::select::RegionRule,
    ) -> Vec<SelectionState> {
        use structural_model::select::{self as sel, RegionRule};
        let crossing = rule == RegionRule::Crossing;
        type Corners = Option<([f64; 2], [f64; 2])>;
        let (rect, poly): (Corners, &[[f64; 2]]) = match region {
            ScreenRegion::Rect(r) => (Some((r.min, r.max)), &[]),
            ScreenRegion::Polygon { pts, .. } => (None, pts.as_slice()),
        };
        let contains = |p: [f64; 2]| region.contains(p);
        let (w, h) = (screen[0], screen[1]);
        let mut hits = Vec::new();
        let Some(scene) = self.scene.as_ref() else {
            return hits;
        };
        let pr = self.camera.projector(w, h);
        // Per node: Some(inside) when projectable, None otherwise.
        let proj: Vec<Option<[f64; 2]>> = scene
            .node_positions
            .iter()
            .map(|&pos| pr.project(pos).map(|p| [p.x, p.y]))
            .collect();
        let inside: Vec<Option<bool>> = proj.iter().map(|p| p.map(contains)).collect();
        for (i, &pos) in scene.node_positions.iter().enumerate() {
            let Some(&id) = scene.node_ids.get(i) else {
                continue;
            };
            if self.display.is_node_hidden(id) || !self.display.section_cut.keeps(pos) {
                continue;
            }
            if inside[i] == Some(true) {
                hits.push(SelectionState::Node(id));
            }
        }
        let cut_active = self.display.section_cut.enabled;
        for mi in 0..scene.n_members() {
            let Some(&id) = scene.member_ids.get(mi) else {
                continue;
            };
            if self.display.is_member_hidden(id) {
                continue;
            }
            let Some(&(ni, nj)) = scene.member_nodes.get(mi) else {
                continue;
            };
            let hit = if !cut_active {
                match (
                    crossing,
                    proj.get(ni).copied().flatten(),
                    proj.get(nj).copied().flatten(),
                ) {
                    (true, Some(a), Some(b)) => {
                        sel::segment_hits_region(a, b, rect, poly, contains)
                    }
                    _ => rule.matches([
                        inside.get(ni).copied().flatten(),
                        inside.get(nj).copied().flatten(),
                    ]),
                }
            } else {
                let (Some(&pi), Some(&pj)) =
                    (scene.node_positions.get(ni), scene.node_positions.get(nj))
                else {
                    continue;
                };
                let Some((ca, cb)) = self.display.section_cut.clip_segment(pi, pj) else {
                    continue;
                };
                match (crossing, pr.project(ca), pr.project(cb)) {
                    (true, Some(a), Some(b)) => {
                        sel::segment_hits_region([a.x, a.y], [b.x, b.y], rect, poly, contains)
                    }
                    (_, a, b) => rule.matches([
                        a.map(|p| contains([p.x, p.y])),
                        b.map(|p| contains([p.x, p.y])),
                    ]),
                }
            };
            if hit {
                hits.push(SelectionState::Member(id));
            }
        }
        let plates = &self.plate_scene;
        for (k, corners) in plates.plates.iter().enumerate() {
            let id = plates.ids[k];
            if self.display.is_plate_hidden(id) {
                continue;
            }
            if cut_active
                && !corners.iter().all(|&n| {
                    scene
                        .node_positions
                        .get(n)
                        .is_some_and(|&p| self.display.section_cut.keeps(p))
                })
            {
                continue;
            }
            let screen_corners: Option<Vec<[f64; 2]>> = if crossing {
                corners
                    .iter()
                    .map(|&n| proj.get(n).copied().flatten())
                    .collect()
            } else {
                None
            };
            let hit = match screen_corners {
                Some(c) => sel::polygon_hits_region(&c, rect, poly, contains),
                None => rule.matches(corners.iter().map(|&n| inside.get(n).copied().flatten())),
            };
            if hit {
                hits.push(SelectionState::Plate(PlateId(id)));
            }
        }
        // Solids: any node in the region hits (a solid is mostly
        // interior; requiring every node would make box-select useless
        // on a mesh).  Crossing uses the same any-node rule.
        let solids = &self.solid_scene;
        for (k, nodes) in solids.nodes.iter().enumerate() {
            let id = solids.ids[k];
            if self.display.is_solid_hidden(id) {
                continue;
            }
            if cut_active
                && !nodes.iter().all(|&n| {
                    scene
                        .node_positions
                        .get(n)
                        .is_some_and(|&p| self.display.section_cut.keeps(p))
                })
            {
                continue;
            }
            if nodes
                .iter()
                .any(|&n| inside.get(n).copied().flatten() == Some(true))
            {
                hits.push(SelectionState::Solid(SolidId(id)));
            }
        }
        if !self.sel_filter.is_default() {
            hits.retain(|h| self.filter_allows(*h));
        }
        hits
    }

    /// Does the G3 selection type filter allow `state`?
    pub(crate) fn filter_allows(&self, state: SelectionState) -> bool {
        state != SelectionState::None && self.sel_filter.allows_type(state)
    }

    /// Box / polygon selection combined by `mode`.
    pub(crate) fn region_select(
        &mut self,
        region: &ScreenRegion,
        screen: [f64; 2],
        mode: CombineMode,
    ) {
        let hits = self.region_hits(region, screen);
        self.apply_selection_hits(mode, hits);
    }

    /// Box / polygon selection with an explicit window / crossing rule.
    pub(crate) fn region_select_rule(
        &mut self,
        region: &ScreenRegion,
        screen: [f64; 2],
        mode: CombineMode,
        rule: structural_model::select::RegionRule,
    ) {
        let hits = self.region_hits_rule(region, screen, rule);
        self.apply_selection_hits(mode, hits);
    }

    /// Select an entity and switch to the module whose inspector edits it.
    ///
    /// Reuses the inspector's existing edit paths — this never duplicates the
    /// support / load / section mechanics, it only routes the user there.
    pub(crate) fn select_and_open(&mut self, sel: SelectionState, module: WorkModule) {
        self.select_only(sel);
        self.module = module;
    }

    /// Select a member and switch the result view to its end forces.
    pub(crate) fn show_member_end_forces(&mut self, id: MemberId) {
        self.select_only(SelectionState::Member(id));
        self.display.mode = ResultViewMode::MemberEndForces;
    }

    /// Hide one node (view-only; never touches the model).
    pub(crate) fn hide_node(&mut self, id: NodeId) {
        self.display.hide_node(id);
    }

    /// Hide one member (view-only).
    pub(crate) fn hide_member(&mut self, id: MemberId) {
        self.display.hide_member(id);
    }

    /// Hide the whole current selection (view-only; never touches the model).
    pub(crate) fn hide_selected(&mut self) {
        let nodes: Vec<NodeId> = self.selected.nodes().to_vec();
        let members: Vec<MemberId> = self.selected.members().to_vec();
        let plates: Vec<PlateId> = self.selected.plates().to_vec();
        let solids: Vec<SolidId> = self.selected.solids().to_vec();
        for id in nodes {
            self.hide_node(id);
        }
        for id in members {
            self.hide_member(id);
        }
        for id in plates {
            self.display.hide_plate(id.0);
        }
        for id in solids {
            self.display.hide_solid(id.0);
        }
    }

    /// Context-menu helper: hide the clicked `target`.  When `target` is part
    /// of a multi-selection the whole selection is hidden, otherwise the single
    /// target is selected and hidden.
    pub(crate) fn hide_target_or_selection(&mut self, target: SelectionState) {
        if !self.selected.contains_state(target) {
            self.select_only(target);
        }
        self.hide_selected();
    }

    /// `Hide others` for the current selection.
    ///
    /// A single node / member keeps its attached members / end nodes (the
    /// legacy behaviour).  A plate, or any multi-selection, keeps exactly
    /// the selected entities plus the nodes of selected members and plates.
    pub(crate) fn hide_others_for_selection(&mut self) {
        match (self.selected.single(), self.selection) {
            (Some(SelectionState::Node(id)), _) => self.hide_others_node(id),
            (Some(SelectionState::Member(id)), _) => self.hide_others_member(id),
            (_, SelectionState::None) => {}
            _ => self.hide_others_set(),
        }
    }

    fn hide_others_set(&mut self) {
        let Some(scene) = &self.scene else {
            return;
        };
        let mut keep_nodes: std::collections::HashSet<NodeId> =
            self.selected.nodes().iter().copied().collect();
        let keep_members: std::collections::HashSet<MemberId> =
            self.selected.members().iter().copied().collect();
        let keep_plates: std::collections::HashSet<u32> =
            self.selected.plates().iter().map(|p| p.0).collect();
        let keep_solids: std::collections::HashSet<u32> =
            self.selected.solids().iter().map(|p| p.0).collect();
        for &m in &keep_members {
            if let Some(mi) = scene.member_index(m) {
                let (a, b) = scene.member_nodes[mi];
                keep_nodes.extend(
                    [
                        scene.node_ids.get(a).copied(),
                        scene.node_ids.get(b).copied(),
                    ]
                    .into_iter()
                    .flatten(),
                );
            }
        }
        for (k, corners) in self.plate_scene.plates.iter().enumerate() {
            if keep_plates.contains(&self.plate_scene.ids[k]) {
                keep_nodes.extend(
                    corners
                        .iter()
                        .filter_map(|&n| scene.node_ids.get(n).copied()),
                );
            }
        }
        for (k, nodes) in self.solid_scene.nodes.iter().enumerate() {
            if keep_solids.contains(&self.solid_scene.ids[k]) {
                keep_nodes.extend(nodes.iter().filter_map(|&n| scene.node_ids.get(n).copied()));
            }
        }
        let all = (
            scene.node_ids.as_slice(),
            scene.member_ids.as_slice(),
            self.plate_scene.ids.as_slice(),
            self.solid_scene.ids.as_slice(),
        );
        self.display
            .isolate_set(all, &keep_nodes, &keep_members, &keep_plates, &keep_solids);
    }

    fn hide_others_node(&mut self, keep: NodeId) {
        let Some(scene) = &self.scene else {
            return;
        };
        let all_nodes: Vec<NodeId> = scene.node_ids.clone();
        let all_members: Vec<MemberId> = scene.member_ids.clone();
        // Members attached to the kept node.
        let keep_members: Vec<MemberId> = (0..scene.n_members())
            .filter(|&mi| {
                let (a, b) = scene.member_nodes[mi];
                scene.node_ids.get(a) == Some(&keep) || scene.node_ids.get(b) == Some(&keep)
            })
            .map(|mi| scene.member_ids[mi])
            .collect();
        self.display
            .isolate_node(&all_nodes, &all_members, keep, &keep_members);
    }

    fn hide_others_member(&mut self, keep: MemberId) {
        let Some(scene) = &self.scene else {
            return;
        };
        let all_nodes: Vec<NodeId> = scene.node_ids.clone();
        let all_members: Vec<MemberId> = scene.member_ids.clone();
        let Some(mi) = scene.member_index(keep) else {
            return;
        };
        let (a, b) = scene.member_nodes[mi];
        let keep_nodes: Vec<NodeId> = [
            scene.node_ids.get(a).copied(),
            scene.node_ids.get(b).copied(),
        ]
        .into_iter()
        .flatten()
        .collect();
        self.display
            .isolate_member(&all_nodes, &all_members, keep, &keep_nodes);
    }

    /// Unhide everything (`Show all`).
    pub(crate) fn show_all_hidden(&mut self) {
        self.display.show_all();
    }

    /// Update a node's coordinates (undoable; reuses the inspector's rule).
    pub(crate) fn apply_node_edit(&mut self, id: NodeId, x: f64, y: f64, z: f64) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let mut candidate = model.clone();
        match candidate.update_node(id, x, y, z) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    self.commit_edit(candidate, trf!("Move node N{}", "移动节点 N{}", id.0));
                    self.messages.push(AppMessage::info(trf!(
                        "Updated node N{}",
                        "已更新节点 N{}",
                        id.0
                    )));
                }
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }

    /// Delete the current selection (undoable) in **one atomic step**.
    ///
    /// Members are removed explicitly first, then nodes are cascade-deleted
    /// (taking any still-attached members with them).  Because the whole
    /// mutation runs on a single cloned model committed once via
    /// [`commit_edit`](Self::commit_edit), it produces exactly one undo entry.
    /// Returns `true` when something was selected and deleted.
    pub(crate) fn delete_selection(&mut self) -> bool {
        if self.selected.is_empty() {
            return false;
        }
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        let member_ids: Vec<MemberId> = self.selected.members().to_vec();
        let plate_ids: Vec<u32> = self.selected.plates().iter().map(|p| p.0).collect();
        let solid_ids: Vec<u32> = self.selected.solids().iter().map(|p| p.0).collect();
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return false;
        };
        let mut candidate = model.clone();
        let mut n_nodes = 0usize;
        let mut n_members = 0usize;
        // Plates first (with their pressure loads — `remove_plates` drops
        // both); node cascades below remove any further attached plates.
        let plates_before = candidate.plates().plates.len();
        if !plate_ids.is_empty() {
            let _ = candidate.edit_plates(|d| d.remove_plates(&plate_ids));
        }
        // Solids likewise (with their face pressures).
        let solids_before = candidate.solids().solids.len();
        if !solid_ids.is_empty() {
            let _ = candidate.edit_solids(|d| d.remove_solids(&solid_ids));
        }
        // Explicit member deletions first; then cascade node deletions (which
        // may remove further attached members).
        for mid in member_ids {
            if candidate.member(mid).is_some() && candidate.delete_member(mid).is_ok() {
                n_members += 1;
            }
        }
        for nid in node_ids {
            if candidate.node(nid).is_some()
                && let Ok(removed) = candidate.delete_node_cascade(nid)
            {
                n_nodes += 1;
                n_members += removed.len();
            }
        }
        let n_plates = plates_before - candidate.plates().plates.len();
        let n_solids = solids_before - candidate.solids().solids.len();
        if n_nodes == 0 && n_members == 0 && n_plates == 0 && n_solids == 0 {
            return false;
        }
        let (label, msg) = if n_solids > 0 {
            (
                trf!(
                    "Delete {n_nodes} node(s), {n_members} member(s), {n_plates} plate(s), {n_solids} solid(s)",
                    "删除 {n_nodes} 个节点、{n_members} 个构件、{n_plates} 个板单元、{n_solids} 个实体单元"
                ),
                trf!(
                    "Deleted {n_nodes} node(s), {n_members} member(s), {n_plates} plate(s) and {n_solids} solid(s) (with their pressure loads)",
                    "已删除 {n_nodes} 个节点、{n_members} 个构件、{n_plates} 个板单元和 {n_solids} 个实体单元（含其压力荷载）"
                ),
            )
        } else if n_plates == 0 {
            (
                trf!(
                    "Delete {n_nodes} node(s), {n_members} member(s)",
                    "删除 {n_nodes} 个节点、{n_members} 个构件"
                ),
                trf!(
                    "Deleted {n_nodes} node(s) and {n_members} member(s)",
                    "已删除 {n_nodes} 个节点和 {n_members} 个构件"
                ),
            )
        } else {
            (
                trf!(
                    "Delete {n_nodes} node(s), {n_members} member(s), {n_plates} plate(s)",
                    "删除 {n_nodes} 个节点、{n_members} 个构件、{n_plates} 个板单元"
                ),
                trf!(
                    "Deleted {n_nodes} node(s), {n_members} member(s) and {n_plates} plate(s) (with their pressure loads)",
                    "已删除 {n_nodes} 个节点、{n_members} 个构件和 {n_plates} 个板单元（含其压力荷载）"
                ),
            )
        };
        self.commit_edit(candidate, label);
        self.clear_selection();
        self.messages.push(AppMessage::info(msg));
        true
    }

    /// Context-menu helper: delete the clicked `target`.  When `target` is part
    /// of a multi-selection the whole selection is deleted atomically,
    /// otherwise the single target is selected and deleted.
    pub(crate) fn delete_target_or_selection(&mut self, target: SelectionState) {
        if !self.selected.contains_state(target) {
            self.select_only(target);
        }
        self.delete_selection();
    }

    // ── Phase P4: double-click quick edit ──────────────────────────────

    /// Open the double-click quick-edit popup for the entity under the cursor.
    pub(crate) fn open_quick_edit(&mut self, hit: SelectionState, anchor: egui::Pos2) {
        match hit {
            SelectionState::Node(id) => {
                let Some((x, y, z)) = self
                    .project
                    .model
                    .as_ref()
                    .and_then(|m| {
                        m.node(id)
                            .map(|n| m.settings().coord_to_display([n.x, n.y, n.z]))
                    })
                    .map(|d| (d[0], d[1], d[2]))
                else {
                    return;
                };
                self.quick_edit = Some(QuickEdit {
                    target: hit,
                    anchor,
                    x,
                    y,
                    z,
                    node_i: String::new(),
                    node_j: String::new(),
                });
            }
            SelectionState::Member(id) => {
                self.sync_member_edit_buffer(id);
                let Some((ni, nj)) = self
                    .project
                    .model
                    .as_ref()
                    .and_then(|m| m.member(id))
                    .map(|m| (m.node_i.0, m.node_j.0))
                else {
                    return;
                };
                self.quick_edit = Some(QuickEdit {
                    target: hit,
                    anchor,
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    node_i: ni.to_string(),
                    node_j: nj.to_string(),
                });
            }
            // Plates: double-click opens Plate Thickness / Type for the plate
            // (or the plate selection it belongs to).
            SelectionState::Plate(id) => {
                let ids = self.plate_targets_of(id);
                self.open_plate_props_for(&ids);
            }
            // Solids: no quick-edit popup yet (dialogs round).
            SelectionState::Solid(_) | SelectionState::None => {}
        }
    }

    /// Apply the quick-edit popup and close it.  Nodes reuse the coordinate
    /// update rule; members reuse the inspector's member-edit apply path (with
    /// an optional connectivity change first).
    pub(crate) fn apply_quick_edit(&mut self) {
        let Some(qe) = self.quick_edit.take() else {
            return;
        };
        match qe.target {
            SelectionState::Node(id) => {
                let g = self
                    .display_settings()
                    .coord_from_display([qe.x, qe.y, qe.z]);
                self.apply_node_edit(id, g[0], g[1], g[2])
            }
            SelectionState::Member(id) => {
                self.apply_member_connectivity_from_strings(id, &qe.node_i, &qe.node_j);
                self.apply_member_edit(id);
            }
            SelectionState::Plate(_) | SelectionState::Solid(_) | SelectionState::None => {}
        }
    }

    // ── Phase B1: Boundary quick-add popups ─────────────────────────────

    /// Screen anchor for a menu / palette-opened popup: the pointer position
    /// when the cursor is available, else the centre of the screen.
    fn popup_anchor(ctx: &egui::Context) -> egui::Pos2 {
        ctx.input(|i| i.pointer.interact_pos())
            .unwrap_or_else(|| ctx.content_rect().center())
    }

    /// Open the Support popup for the primary selected node.
    ///
    /// No-op (and no popup) when the primary selection is not a node — the
    /// menu entry / command is disabled in that case, so this is a guard.
    pub(crate) fn open_support_popup(&mut self, ctx: &egui::Context) {
        let Some(id) = self.selected.primary().node_id() else {
            return;
        };
        let spec = self
            .project
            .model
            .as_ref()
            .and_then(|m| m.support(id))
            .copied()
            .unwrap_or_else(SupportSpec::free);
        self.boundary_popup = Some(BoundaryPopup::Support {
            node: id,
            anchor: Self::popup_anchor(ctx),
            spec,
            error: None,
        });
    }

    /// Open the Node Load popup for the primary selected node, prefilled
    /// with the node's existing load when it has one.
    pub(crate) fn open_nodal_load_popup(&mut self, ctx: &egui::Context) {
        let Some(id) = self.selected.primary().node_id() else {
            return;
        };
        let load = self
            .project
            .model
            .as_ref()
            .and_then(|m| m.nodal_load(id))
            .copied()
            .unwrap_or_default();
        self.boundary_popup = Some(BoundaryPopup::NodeLoad {
            node: id,
            anchor: Self::popup_anchor(ctx),
            load,
            error: None,
        });
    }

    /// Open the Mem Load popup for the primary selected member, prefilled
    /// with the member's existing uniform load when it has one.
    pub(crate) fn open_member_load_popup(&mut self, ctx: &egui::Context) {
        let Some(id) = self.selected.primary().member_id() else {
            return;
        };
        let (qx, qy, qz) = self
            .project
            .model
            .as_ref()
            .and_then(|m| m.member_uniform_load(id))
            .map(|l| (l.qx, l.qy, l.qz))
            .unwrap_or((0.0, 0.0, 0.0));
        self.boundary_popup = Some(BoundaryPopup::MemLoad {
            member: id,
            anchor: Self::popup_anchor(ctx),
            qx,
            qy,
            qz,
            add_point: false,
            xi: 0.5,
            fx: 0.0,
            fy: 0.0,
            fz: 0.0,
            error: None,
        });
    }

    /// Apply the Support popup: write `spec` through the model's support
    /// setter and the shared edit/undo path ([`commit_edit`](Self::commit_edit)).
    /// An all-free spec clears the support instead of storing a free one.
    ///
    /// Returns `Err(message)` when the edit is rejected (e.g. the node no
    /// longer exists) so the popup can surface it; the same message is pushed
    /// to the Messages dock.  A no-op apply (unchanged support) reports
    /// "No changes to apply." and does not touch the undo history.
    pub(crate) fn apply_support_quick(
        &mut self,
        id: NodeId,
        spec: SupportSpec,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let mut candidate = model.clone();
        let result = if spec.is_free() {
            candidate.clear_support(id)
        } else {
            candidate.set_support(id, spec)
        };
        match result {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    let label = if spec.is_free() {
                        trf!("Clear support N{}", "清除支承 N{}", id.0)
                    } else {
                        trf!("Support N{}", "支承 N{}", id.0)
                    };
                    self.commit_edit(candidate, label);
                    let msg = if spec.is_free() {
                        trf!("Cleared support at node N{}", "已清除节点 N{} 的支承", id.0)
                    } else {
                        trf!(
                            "Applied {} support at node N{}",
                            "已施加{}支承于节点 N{}",
                            viewport_poc::i18n::trs(spec.label()),
                            id.0
                        )
                    };
                    self.messages.push(AppMessage::info(msg));
                } else {
                    self.messages
                        .push(AppMessage::info(tr("No changes to apply.")));
                }
                Ok(())
            }
            Err(e) => {
                let msg = e.message();
                self.messages.push(AppMessage::error(msg.clone()));
                Err(msg)
            }
        }
    }

    /// Apply the Node Load popup: set the six-component nodal load through
    /// the model's setter and the shared edit/undo path.  An all-zero load
    /// clears the node's load instead of storing a zero one.
    ///
    /// Error / no-op reporting matches [`apply_support_quick`](Self::apply_support_quick).
    pub(crate) fn apply_nodal_load_quick(
        &mut self,
        id: NodeId,
        load: NodalLoadSpec,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let mut candidate = model.clone();
        let result = if load.is_zero() {
            candidate.clear_nodal_load(id)
        } else {
            candidate.set_nodal_load(id, load)
        };
        match result {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    let label = if load.is_zero() {
                        trf!("Clear load N{}", "清除荷载 N{}", id.0)
                    } else {
                        trf!("Load N{}", "荷载 N{}", id.0)
                    };
                    self.commit_edit(candidate, label);
                    let msg = if load.is_zero() {
                        trf!("Cleared load at node N{}", "已清除节点 N{} 的荷载", id.0)
                    } else {
                        trf!(
                            "Applied nodal load at node N{}",
                            "已在节点 N{} 施加节点荷载",
                            id.0
                        )
                    };
                    self.messages.push(AppMessage::info(msg));
                } else {
                    self.messages
                        .push(AppMessage::info(tr("No changes to apply.")));
                }
                Ok(())
            }
            Err(e) => {
                let msg = e.message();
                self.messages.push(AppMessage::error(msg.clone()));
                Err(msg)
            }
        }
    }

    /// Apply the Mem Load popup: uniform local `qx/qy/qz` plus an optional
    /// point load, **all on one cloned model** so the whole popup is a single
    /// undo step.  An all-zero uniform load clears the member's uniform load;
    /// the optional point load is appended (multiple point loads per member
    /// are allowed by the model).
    ///
    /// Every mutation runs on the candidate clone, so a rejected point load
    /// (e.g. `xi` outside `[0, 1]`) leaves the real model untouched and
    /// nothing is committed — the failure is surfaced, never silent.
    pub(crate) fn apply_member_load_quick(
        &mut self,
        id: MemberId,
        qx: f64,
        qy: f64,
        qz: f64,
        point: Option<MemberPointLoad3D>,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let uniform = MemberUniformLoad3D::new(qx, qy, qz);
        let mut candidate = model.clone();
        let uniform_result = if uniform.is_zero() {
            candidate.clear_member_uniform_load(id)
        } else {
            candidate.set_member_uniform_load(id, uniform)
        };
        if let Err(e) = uniform_result {
            let msg = e.message();
            self.messages.push(AppMessage::error(msg.clone()));
            return Err(msg);
        }
        if let Some(pl) = point
            && let Err(e) = candidate.add_member_point_load(id, pl)
        {
            let msg = e.message();
            self.messages.push(AppMessage::error(msg.clone()));
            return Err(msg);
        }
        if candidate.revision() != model.revision() {
            self.commit_edit(candidate, trf!("Member load M{}", "构件荷载 M{}", id.0));
            self.messages.push(AppMessage::info(trf!(
                "Applied member load to M{}",
                "已对 M{} 施加构件荷载",
                id.0
            )));
        } else {
            self.messages
                .push(AppMessage::info(tr("No changes to apply.")));
        }
        Ok(())
    }

    /// Change a member's `i` / `j` nodes from text fields, if they parse and
    /// differ from the current values.
    fn apply_member_connectivity_from_strings(&mut self, id: MemberId, i: &str, j: &str) {
        let (Ok(ni), Ok(nj)) = (i.trim().parse::<u32>(), j.trim().parse::<u32>()) else {
            return;
        };
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        let Some(m) = model.member(id) else {
            return;
        };
        if m.node_i == NodeId(ni) && m.node_j == NodeId(nj) {
            return;
        }
        let mut candidate = model.clone();
        match candidate.set_member_nodes(id, NodeId(ni), NodeId(nj)) {
            Ok(()) => {
                let changed = candidate.revision() != model.revision();
                if changed {
                    self.commit_edit(
                        candidate,
                        trf!("Reconnect member M{}", "重新连接构件 M{}", id.0),
                    );
                }
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }

    /// Sync the member edit buffer when the selected member changes.
    pub(crate) fn sync_member_edit_buffer(&mut self, id: MemberId) {
        if self.member_edit.member_id == Some(id) {
            return;
        }
        self.reset_member_edit(id);
    }

    /// Reset the edit buffer to the current model values for a member.
    pub(crate) fn reset_member_edit(&mut self, id: MemberId) {
        if let Some(model) = &self.project.model
            && let Some(member) = model.members().iter().find(|m| m.id == id)
        {
            let sec = &member.section;
            let load = model.member_uniform_load(id).copied().unwrap_or_default();
            let point_loads = model.member_point_loads_for(id);
            self.member_edit = MemberEditBuffer {
                member_id: Some(id),
                e: sec.E(),
                g: sec.G(),
                area: sec.area(),
                iy: sec.iy(),
                iz: sec.iz(),
                j: sec.j(),
                ref_x: member.ref_vec[0],
                ref_y: member.ref_vec[1],
                ref_z: member.ref_vec[2],
                load_qx: load.qx,
                load_qy: load.qy,
                load_qz: load.qz,
                point_loads,
            };
        }
    }

    /// Apply the edit buffer to the model for a member.
    pub(crate) fn apply_member_edit(&mut self, id: MemberId) {
        let buf = &self.member_edit;
        let (e, g, area, iy, iz, j, rv, load, point_loads) = (
            buf.e,
            buf.g,
            buf.area,
            buf.iy,
            buf.iz,
            buf.j,
            [buf.ref_x, buf.ref_y, buf.ref_z],
            MemberUniformLoad3D::new(buf.load_qx, buf.load_qy, buf.load_qz),
            buf.point_loads.clone(),
        );
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        let mut candidate = model.clone();
        match candidate.set_member_section(id, e, g, area, iy, iz, j) {
            Ok(()) => {}
            Err(e) => {
                self.messages.push(AppMessage::error(e.message()));
                return;
            }
        }
        match candidate.set_member_ref_vec(id, rv) {
            Ok(()) => {}
            Err(e) => {
                self.messages.push(AppMessage::error(e.message()));
                self.reset_member_edit(id);
                return;
            }
        }
        let load_result = if load.is_zero() {
            candidate.clear_member_uniform_load(id)
        } else {
            candidate.set_member_uniform_load(id, load)
        };
        match load_result {
            Ok(()) => {}
            Err(e) => {
                self.messages.push(AppMessage::error(e.message()));
                self.reset_member_edit(id);
                return;
            }
        }

        let existing_point_loads = candidate.member_point_loads_for(id);
        if existing_point_loads != point_loads {
            candidate.clear_member_point_loads(id).ok();
            for pl in &point_loads {
                if let Err(e) = candidate.add_member_point_load(id, *pl) {
                    self.messages.push(AppMessage::error(e.message()));
                    self.reset_member_edit(id);
                    return;
                }
            }
        }

        if candidate.revision() != model.revision() {
            self.commit_edit(candidate, trf!("Edit member M{}", "编辑构件 M{}", id.0));
            self.messages.push(AppMessage::info(trf!(
                "Applied changes to M{}",
                "已将修改应用到 M{}",
                id.0
            )));
        } else {
            self.messages
                .push(AppMessage::info(tr("No changes to apply.")));
        }
    }

    /// Run the FEM analysis and rebuild the viewport scene.
    ///
    /// This is the **only** place the scene is rebuilt from analysis data.
    /// Camera, selection, and display-option changes never call this.
    pub(crate) fn run_solve(&mut self) {
        match self.project.solve() {
            Ok(()) => {
                self.messages
                    .push(AppMessage::info(tr("Analysis complete.")));
                self.report_analysis_messages();
            }
            Err(e) => {
                self.messages.push(AppMessage::error(trf!(
                    "Analysis failed: {e}",
                    "分析失败：{e}"
                )));
            }
        }
    }

    /// Solver-log messages of the current analysis (eigen Sturm check,
    /// moving loads, linear cable report) — after a sync or background solve.
    pub(crate) fn report_analysis_messages(&mut self) {
        if let Some(a) = self.project.analysis.as_ref() {
            // P10: compressed cables in linear analysis / tension-only log.
            for (warn, msg) in a.cable_linear.messages() {
                self.messages.push(if warn {
                    AppMessage::warning(msg)
                } else {
                    AppMessage::info(msg)
                });
            }
            // B1b: soil-spring (m-method) report.
            for (warn, msg) in a.soil_springs.messages() {
                self.messages.push(if warn {
                    AppMessage::warning(msg)
                } else {
                    AppMessage::info(msg)
                });
            }
            // B1a: surface-spring lift-off report (per load case).
            for (warn, msg) in a.surface_springs.messages() {
                self.messages.push(if warn {
                    AppMessage::warning(msg)
                } else {
                    AppMessage::info(msg)
                });
            }
            if let Some(st) = a.dynamics.modal.as_ref().and_then(|m| m.sturm) {
                let msg = trf!(
                    "Sturm sequence check: {} eigenvalue(s) below {:.4e} rad\u{b2}/s\u{b2}, {} mode(s) found \u{2014} {}",
                    "Sturm序列检查：{} 个特征值低于 {:.4e} rad²/s²，已求得 {} 阶振型 — {}",
                    st.count,
                    st.shift,
                    st.found,
                    if st.passed() {
                        if st.retries > 0 {
                            trf!(
                                "no mode missed after {} re-run(s) ({:?})",
                                "经 {} 次重算后无遗漏振型 ({:?})",
                                st.retries,
                                st.method
                            )
                        } else {
                            "no mode missed".to_string()
                        }
                    } else {
                        trf!("{} mode(s) MISSED", "遗漏 {} 阶振型", st.missing())
                    }
                );
                self.messages.push(if st.passed() {
                    AppMessage::info(msg)
                } else {
                    AppMessage::error(msg)
                });
            }
            if let Some(mv) = &a.moving {
                for c in &mv.cases {
                    self.messages.push(AppMessage::info(trf!(
                        "Moving load '{}': L0 = {:.2} m, \u{3bc} = {:.4}{}",
                        "移动荷载 '{}'：L0 = {:.2} m, μ = {:.4}{}",
                        c.name,
                        c.l0,
                        c.mu,
                        c.frequency
                            .map(|f| format!(" (f = {f:.4} Hz)"))
                            .unwrap_or_default()
                    )));
                }
            }
        }
    }

    /// Clear the project to the empty state.
    pub(crate) fn clear_project(&mut self) {
        if self.refuse_if_locked("Clear Project") {
            return;
        }
        self.project.clear();
        self.scene = None;
        self.scene_gen = self.scene_gen.wrapping_add(1);
        self.clear_selection();
        self.project_path = None;
        self.saved_fingerprint = None;
        self.history.clear();
        self.snapview.reset_project(Default::default());
        self.draw.points.clear();
        self.messages.push(AppMessage::info(tr("Project cleared.")));
    }

    /// `true` if the current model has unsaved changes.
    ///
    /// Dirty state is based on a canonical fingerprint of the engineering
    /// data (nodes, members, supports, loads, ID allocation), NOT on the
    /// runtime revision counter.  This ensures that undoing back to the
    /// saved state correctly reports `dirty = false`.
    pub(crate) fn is_dirty(&self) -> bool {
        self.project.model.as_ref().map_or(false, |m| {
            self.saved_fingerprint != Some(m.fingerprint()) || self.snapview.views_dirty()
        })
    }

    /// L1 autosave + crash-recovery tick (called every frame):
    /// - once per launch, if the last project's autosave is newer
    ///   than the project file, offer recovery (never auto-overwrite);
    /// - every interval (default 5 min, GUI-editable, default on),
    ///   write a dirty model to `<stem>.autosave.saproject` beside
    ///   the project (config dir when untitled), skipping unchanged
    ///   fingerprints.  Autosaving does not clear the dirty flag.
    pub(crate) fn autosave_tick(&mut self, ctx: &egui::Context) {
        if !self.recovery_checked {
            self.recovery_checked = true;
            if self.autosave_prefs.enabled
                && let Some(proj) = self.last_project_path.clone()
                && let Some(auto) = persistence::recovery_candidate(&proj)
            {
                self.recovery_offer = Some((proj, auto));
            }
        }
        if !self.autosave_prefs.enabled || self.recovery_offer.is_some() {
            return;
        }
        let now = std::time::Instant::now();
        let due = match self.autosave_last {
            None => {
                self.autosave_last = Some(now);
                false
            }
            Some(t) => now.duration_since(t) >= self.autosave_prefs.interval(),
        };
        // Wake up when the next autosave is due even if idle.
        ctx.request_repaint_after(self.autosave_prefs.interval());
        if !due {
            return;
        }
        self.autosave_last = Some(now);
        if !self.is_dirty() {
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        let fp = model.fingerprint();
        if self.autosave_fingerprint == Some(fp) {
            return;
        }
        let path = match &self.project_path {
            Some(p) => persistence::autosave_path_for(p),
            None => persistence::untitled_autosave_path(&self.settings_path),
        };
        let section = self.section_editor.def.clone();
        match persistence::save_project_full(&path, model, Some(&section), &self.snapview.named) {
            Ok(()) => {
                self.autosave_fingerprint = Some(fp);
                self.messages.push(AppMessage::info(trf!(
                    "Autosaved to {}",
                    "已自动保存到 {}",
                    path.display()
                )));
            }
            Err(e) => {
                self.messages.push(AppMessage::warning(trf!(
                    "Autosave failed: {e}",
                    "自动保存失败：{e}"
                )));
            }
        }
    }

    /// Create a new empty model.
    pub(crate) fn do_new(&mut self) {
        if self.refuse_if_locked("New") {
            return;
        }
        self.project.load_model("Untitled".into(), EditModel::new());
        self.rebuild_scene();
        self.clear_selection();
        self.project_path = None;
        self.saved_fingerprint = None;
        self.history.clear();
        self.snapview.reset_project(Default::default());
        self.draw.points.clear();
        self.messages
            .push(AppMessage::info(tr("Created empty model.")));
    }

    /// The most recently known project path: the current one if set, else the
    /// path remembered from a previous session (`None` if neither).
    pub(crate) fn known_project_path(&self) -> Option<std::path::PathBuf> {
        self.project_path
            .clone()
            .or_else(|| self.last_project_path.clone())
    }

    /// Ask the left panel's "Project file" section to expand and focus its path
    /// field on the next frame.  Raised when **Open** / **Save** has no usable
    /// path, so the command guides the user instead of dead-ending.
    pub(crate) fn reveal_project_path(&mut self) {
        self.focus_project_path = true;
    }

    /// Remember `path` as the last opened / saved project and persist it, so
    /// the next Open / Save works immediately (even after a restart).  A no-op
    /// when the path is already remembered, to avoid redundant writes.
    fn remember_last_path(&mut self, path: &std::path::Path) {
        // GUI round G1: the start page's recent-file list shares this
        // single recording point (open + save both land here).
        let recent_changed = self.nav.push_recent_file(&path.to_string_lossy());
        if self.last_project_path.as_deref() == Some(path) && !recent_changed {
            return;
        }
        self.last_project_path = Some(path.to_path_buf());
        self.persist_settings();
    }

    /// The message shown when Open / Save has no path to work with.  It names
    /// the action so the guidance matches the command the user picked.
    fn no_path_message(action: &str) -> String {
        trf!(
            "No file path set \u{2014} enter a project file path in the \
             \u{201c}Project file\u{201d} section of the left panel, then choose {action}.",
            "未设置文件路径 — 请在左侧面板“项目文件”区输入项目文件路径，然后选择{action}。"
        )
    }

    /// Open a project chosen in the native **Open** dialog.
    ///
    /// The dialog is shown on the UI thread inside the update loop and no
    /// borrow of `self` is held across the call (the start directory is copied
    /// out first).  Cancelling it is a no-op; when no dialog is available at
    /// all (headless / CI / test builds) the app falls back to the typed-path
    /// field, so Open never dead-ends.
    pub(crate) fn do_open(&mut self) {
        if self.refuse_if_locked("Open") {
            return;
        }
        let start_dir = self.dialog_start_dir();
        match pick_open_file(start_dir.as_deref()) {
            DialogOutcome::Picked(path) => self.open_from_path(&path),
            DialogOutcome::Cancelled => {}
            DialogOutcome::Unavailable => self.open_from_field(),
        }
    }

    /// Load a project from an explicit `path` — the shared load path used by
    /// both the native dialog and the typed-path fallback.
    ///
    /// On failure the current model/path/dirty state are preserved and the
    /// "Project file" field is revealed with the error surfaced.
    pub(crate) fn open_from_path(&mut self, path_in: &std::path::Path) {
        if self.refuse_if_locked("Open") {
            return;
        }
        let path = path_in.to_path_buf();
        // Mirror the chosen path into the field so the user sees what was used.
        self.file_path_input = path.to_string_lossy().to_string();
        match persistence::load_project_with_section(&path) {
            Ok(loaded) => {
                let name = path
                    .file_stem()
                    .map(|s| s.to_string_lossy().to_string())
                    .unwrap_or_else(|| "Untitled".to_string());
                let fp = loaded.model.fingerprint();
                let axis_note = loaded.model.axis_convention_note();
                let converted = loaded.converted_from_y_up;
                self.project.load_model(name, loaded.model);
                // Restore the Section module's definition, if the file has one
                // (files written before this feature simply won't).
                if let Some(section) = loaded.section {
                    self.section_editor.set_def(section);
                }
                self.rebuild_scene();
                self.clear_selection();
                self.project_path = Some(path.clone());
                // A Y-up file converted to Z-up shows as modified so the
                // next save writes the new format.
                self.saved_fingerprint = (!converted).then_some(fp);
                self.history.clear();
                // Named views of the file (snap & views round; absent in
                // older files → none); the view history starts afresh.
                self.snapview.reset_project(loaded.views.clone());
                self.draw.points.clear();
                self.remember_last_path(&path);
                self.messages.push(AppMessage::info(trf!(
                    "Project loaded from {}",
                    "已从 {} 加载项目",
                    path.display()
                )));
                if converted {
                    self.messages
                        .push(AppMessage::info(viewport_poc::zup::notice()));
                }
                if let Some(note) = axis_note {
                    self.messages.push(AppMessage::warning(note));
                }
            }
            Err(e) => {
                // Guide the user back to the field so a bad/stale path can be
                // corrected rather than dead-ending.
                self.reveal_project_path();
                self.messages
                    .push(AppMessage::error(trf!("Load failed: {e}", "加载失败：{e}")));
            }
        }
    }

    /// Save the project.
    ///
    /// With a current file path this writes straight to it (no dialog —
    /// today's behaviour).  Otherwise it behaves exactly like **Save As**
    /// (native dialog, or the typed-path fallback when no dialog is
    /// available).  On failure `saved_fingerprint` is not updated.  Returns
    /// `true` on success.
    pub(crate) fn do_save(&mut self) -> bool {
        if let Some(path) = self.project_path.clone() {
            return self.save_to_path(&path);
        }
        self.do_save_as()
    }

    /// Save the project to a path chosen in the native **Save As** dialog.
    ///
    /// The dialog runs on the UI thread inside the update loop, with no borrow
    /// held across it.  Cancelling it is a no-op; when no dialog is available
    /// (headless / CI / test builds) it falls back to the typed-path field, so
    /// Save As never dead-ends.  Returns `true` on success.
    pub(crate) fn do_save_as(&mut self) -> bool {
        let start_dir = self.dialog_start_dir();
        let default_name = self.default_save_name();
        match pick_save_file(start_dir.as_deref(), default_name.as_deref()) {
            DialogOutcome::Picked(path) => self.save_to_path(&path),
            DialogOutcome::Cancelled => false,
            DialogOutcome::Unavailable => self.save_as_from_field(),
        }
    }

    /// Directory a file dialog should open in: the parent of the most recently
    /// known project path, when there is one.
    fn dialog_start_dir(&self) -> Option<std::path::PathBuf> {
        self.known_project_path()
            .and_then(|p| p.parent().map(std::path::Path::to_path_buf))
            .filter(|dir| !dir.as_os_str().is_empty())
    }

    /// Dependency-free Open fallback: resolve the path from the typed field /
    /// last known path, else reveal and focus the field with a guiding warning.
    fn open_from_field(&mut self) {
        if self.refuse_if_locked("Open") {
            return;
        }
        let known = self.known_project_path();
        let Some(path) = persistence::choose_project_path(&self.file_path_input, known.as_deref())
        else {
            self.reveal_project_path();
            self.messages
                .push(AppMessage::warning(Self::no_path_message("Open")));
            return;
        };
        self.open_from_path(&path);
    }

    /// Default file name offered by the Save As dialog: the last known file
    /// name, else `<project name>.saproject`.
    fn default_save_name(&self) -> Option<String> {
        if let Some(name) = self
            .known_project_path()
            .and_then(|p| p.file_name().map(|n| n.to_string_lossy().into_owned()))
        {
            return Some(name);
        }
        let name = self.project.name.trim();
        if name.is_empty() {
            Some(format!("project.{PROJECT_EXTENSION}"))
        } else {
            Some(format!("{name}.{PROJECT_EXTENSION}"))
        }
    }

    /// Dependency-free Save As fallback: resolve the path from the typed field /
    /// last known path, else reveal and focus the field with a guiding warning.
    fn save_as_from_field(&mut self) -> bool {
        let known = self.known_project_path();
        let Some(path) = persistence::choose_project_path(&self.file_path_input, known.as_deref())
        else {
            self.reveal_project_path();
            self.messages
                .push(AppMessage::warning(Self::no_path_message("Save As")));
            return false;
        };
        self.file_path_input = path.to_string_lossy().to_string();
        self.save_to_path(&path)
    }

    /// Internal: save the model to `path` and update state on success.
    /// Returns `true` on success.
    pub(crate) fn save_to_path(&mut self, path: &std::path::Path) -> bool {
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error(tr("No model to save.")));
            return false;
        };
        let fp = model.fingerprint();
        // Capture the Section module's current definition alongside the model.
        let section = self.section_editor.def.clone();
        let result =
            persistence::save_project_full(path, model, Some(&section), &self.snapview.named);
        match result {
            Ok(()) => {
                self.snapview.mark_views_saved();
                self.project_path = Some(path.to_path_buf());
                self.saved_fingerprint = Some(fp);
                self.file_path_input = path.to_string_lossy().to_string();
                self.remember_last_path(path);
                self.messages.push(AppMessage::info(trf!(
                    "Saved to {}",
                    "已保存到 {}",
                    path.display()
                )));
                true
            }
            Err(e) => {
                self.messages
                    .push(AppMessage::error(trf!("Save failed: {e}", "保存失败：{e}")));
                false
            }
        }
    }

    /// Execute the pending action after the unsaved-changes dialog.
    pub(crate) fn execute_pending(&mut self) {
        match std::mem::replace(&mut self.pending_action, PendingAction::None) {
            PendingAction::None => {}
            PendingAction::New => self.do_new(),
            PendingAction::Open => self.do_open(),
            PendingAction::OpenPath(path) => self.open_from_path(&path),
            PendingAction::Clear => self.clear_project(),
            PendingAction::LoadPreset(preset) => self.load_preset(preset),
        }
        self.show_unsaved_dialog = false;
    }

    /// Drop selected IDs that no longer exist in the model (after an edit /
    /// delete / undo), keeping the rest of the selection valid.
    pub(crate) fn validate_selection(&mut self) {
        let plate_ids: std::collections::HashSet<u32> =
            self.plate_scene.ids.iter().copied().collect();
        let solid_ids: std::collections::HashSet<u32> =
            self.solid_scene.ids.iter().copied().collect();
        let retained: Option<SelectionSet> = self.scene.as_ref().map(|scene| {
            let mut set = self.selected.clone();
            set.retain(
                |n| scene.node_index(n).is_some(),
                |m| scene.member_index(m).is_some(),
                |p| plate_ids.contains(&p.0),
                |p| solid_ids.contains(&p.0),
            );
            set
        });
        match retained {
            Some(set) => self.set_selection(set),
            None => self.clear_selection(),
        }
    }

    /// Hit-test the mouse position against nodes, members and plates.
    pub(crate) fn pick(&self, mouse: [f64; 2], screen: [f64; 2]) -> SelectionState {
        // G3: GUI-editable pick radius (default 12 px, persisted in the
        // view options).
        let thresh = self.view_prefs.pick_radius_px as f64;
        let Some(scene) = &self.scene else {
            return SelectionState::None;
        };
        let w = screen[0];
        let h = screen[1];

        let mut best_node: Option<(usize, f64)> = None;
        for (i, &pos) in scene.node_positions.iter().enumerate() {
            if self.display.is_node_hidden(scene.node_ids[i]) {
                continue;
            }
            // Ignore nodes the section cut has removed from the view.
            if !self.display.section_cut.keeps(pos) {
                continue;
            }
            if let Some(p) = self.camera.project(pos, w, h) {
                let d = (p.x - mouse[0]).hypot(p.y - mouse[1]);
                if d < thresh && best_node.map_or(true, |(_, bd)| d < bd) {
                    best_node = Some((i, d));
                }
            }
        }
        let mut best_mem: Option<(usize, f64)> = None;
        for (i, &(ni, nj)) in scene.member_nodes.iter().enumerate() {
            if self.display.is_member_hidden(scene.member_ids[i]) {
                continue;
            }
            let Some(pi) = scene.node_positions.get(ni) else {
                continue;
            };
            let Some(pj) = scene.node_positions.get(nj) else {
                continue;
            };
            // Hit-test only the part of the centreline that survives the cut.
            let Some((ca, cb)) = self.display.section_cut.clip_segment(*pi, *pj) else {
                continue;
            };
            let Some(ps_i) = self.camera.project(ca, w, h) else {
                continue;
            };
            let Some(ps_j) = self.camera.project(cb, w, h) else {
                continue;
            };
            let d = project::point_to_segment_dist_2d(mouse, [ps_i.x, ps_i.y], [ps_j.x, ps_j.y]);
            if d < thresh && best_mem.map_or(true, |(_, bd)| d < bd) {
                best_mem = Some((i, d));
            }
        }
        // Absolute priority node > member > plate > solid (interaction &
        // selection round; G3 kept it and made only the radius editable):
        // a node within the pick radius wins over a member, and a face is
        // only considered when neither is within the radius.
        match (best_node, best_mem) {
            (Some((ni, _)), _) => SelectionState::Node(scene.node_ids[ni]),
            (None, Some((mi, _))) => SelectionState::Member(scene.member_ids[mi]),
            (None, None) => self
                .pick_face(mouse, screen)
                .unwrap_or(SelectionState::None),
        }
    }

    /// Plate face under the cursor, else solid face (a plate wins over
    /// the solid behind it).
    pub(crate) fn pick_face(&self, mouse: [f64; 2], screen: [f64; 2]) -> Option<SelectionState> {
        match self.pick_plate(mouse, screen) {
            Some(id) => Some(SelectionState::Plate(PlateId(id))),
            None => self
                .pick_solid(mouse, screen)
                .map(|id| SelectionState::Solid(SolidId(id))),
        }
    }

    /// Nearest visible plate under the cursor (ray–triangle test), or
    /// `None`.  Each plate is first rejected by its projected screen bounds,
    /// so only the few plates under the cursor are intersected in 3-D.
    pub(crate) fn pick_plate(&self, mouse: [f64; 2], screen: [f64; 2]) -> Option<u32> {
        let scene = self.scene.as_ref()?;
        let plates = &self.plate_scene;
        if plates.is_empty() {
            return None;
        }
        let (w, h) = (screen[0], screen[1]);
        let pr = self.camera.projector(w, h);
        let (origin, dir) = self.camera.screen_ray(mouse[0], mouse[1], w, h);
        let cut = &self.display.section_cut;
        let mut best: Option<(u32, f64)> = None;
        let mut corners: Vec<[f64; 3]> = Vec::with_capacity(4);
        'plates: for (k, idx) in plates.plates.iter().enumerate() {
            let id = plates.ids[k];
            if self.display.is_plate_hidden(id) {
                continue;
            }
            corners.clear();
            let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for &n in idx {
                let Some(&p) = scene.node_positions.get(n) else {
                    continue 'plates;
                };
                if cut.enabled && !cut.keeps(p) {
                    continue 'plates;
                }
                let Some(sp) = pr.project(p) else {
                    continue 'plates;
                };
                lo = [lo[0].min(sp.x), lo[1].min(sp.y)];
                hi = [hi[0].max(sp.x), hi[1].max(sp.y)];
                corners.push(p);
            }
            if mouse[0] < lo[0] || mouse[0] > hi[0] || mouse[1] < lo[1] || mouse[1] > hi[1] {
                continue;
            }
            if let Some(t) = structural_model::select::ray_plate(origin, dir, &corners)
                && best.is_none_or(|(_, bt)| t < bt)
            {
                best = Some((id, t));
            }
        }
        best.map(|(id, _)| id)
    }

    /// Nearest visible solid under the cursor (ray–triangle test over the
    /// exterior faces), or `None`.  Mirrors
    /// [`pick_plate`](Self::pick_plate): each face is first rejected by
    /// its projected screen bounds.
    pub(crate) fn pick_solid(&self, mouse: [f64; 2], screen: [f64; 2]) -> Option<u32> {
        let scene = self.scene.as_ref()?;
        let solids = &self.solid_scene;
        if solids.is_empty() || !self.solid_display.show {
            return None;
        }
        let (w, h) = (screen[0], screen[1]);
        let pr = self.camera.projector(w, h);
        let (origin, dir) = self.camera.screen_ray(mouse[0], mouse[1], w, h);
        let cut = &self.display.section_cut;
        let mut best: Option<(u32, f64)> = None;
        let mut corners: Vec<[f64; 3]> = Vec::with_capacity(4);
        'faces: for (k, idx) in solids.faces.iter().enumerate() {
            let id = solids.face_solid[k];
            if self.display.is_solid_hidden(id) {
                continue;
            }
            corners.clear();
            let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for &n in idx {
                let Some(&p) = scene.node_positions.get(n) else {
                    continue 'faces;
                };
                if cut.enabled && !cut.keeps(p) {
                    continue 'faces;
                }
                let Some(sp) = pr.project(p) else {
                    continue 'faces;
                };
                lo = [lo[0].min(sp.x), lo[1].min(sp.y)];
                hi = [hi[0].max(sp.x), hi[1].max(sp.y)];
                corners.push(p);
            }
            if mouse[0] < lo[0] || mouse[0] > hi[0] || mouse[1] < lo[1] || mouse[1] > hi[1] {
                continue;
            }
            if let Some(t) = structural_model::select::ray_plate(origin, dir, &corners)
                && best.is_none_or(|(_, bt)| t < bt)
            {
                best = Some((id, t));
            }
        }
        best.map(|(id, _)| id)
    }

    /// Add a node from the text inputs, with validation and feedback.
    pub(crate) fn add_node_from_input(&mut self) {
        let x: f64 = match self.new_node_x.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages
                    .push(AppMessage::error(tr("Invalid x coordinate")));
                return;
            }
        };
        let y: f64 = match self.new_node_y.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages
                    .push(AppMessage::error(tr("Invalid y coordinate")));
                return;
            }
        };
        let z: f64 = match self.new_node_z.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages
                    .push(AppMessage::error(tr("Invalid z coordinate")));
                return;
            }
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let g = model.settings().coord_from_display([x, y, z]);
        let mut candidate = model.clone();
        match candidate.add_node(g[0], g[1], g[2]) {
            Ok(id) => {
                self.commit_edit(candidate, trf!("Add node N{}", "添加节点 N{}", id.0));
                self.messages.push(AppMessage::info(trf!(
                    "Added node N{} at ({}, {}, {})",
                    "已添加节点 N{}，位于 ({}, {}, {})",
                    id.0,
                    x,
                    y,
                    z
                )));
                self.new_node_x.clear();
                self.new_node_y.clear();
                self.new_node_z.clear();
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }

    /// Add a member from the text inputs, with validation and feedback.
    pub(crate) fn add_member_from_input(&mut self) {
        let ni: u32 = match self.new_member_i.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages
                    .push(AppMessage::error(tr("Invalid node i ID")));
                return;
            }
        };
        let nj: u32 = match self.new_member_j.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages
                    .push(AppMessage::error(tr("Invalid node j ID")));
                return;
            }
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        let mut candidate = model.clone();
        match candidate.add_member(NodeId(ni), NodeId(nj)) {
            Ok(id) => {
                self.commit_edit(candidate, trf!("Add member M{}", "添加构件 M{}", id.0));
                self.messages.push(AppMessage::info(trf!(
                    "Added member M{} (N{} \u{2192} N{})",
                    "已添加构件 M{} (N{} → N{})",
                    id.0,
                    ni,
                    nj
                )));
                self.new_member_i.clear();
                self.new_member_j.clear();
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }

    // ── Dirty-guarded requests (shared by the File menu) ────────────────

    /// Request a new model, guarding unsaved changes.
    pub(crate) fn request_new(&mut self) {
        if self.is_dirty() {
            self.show_unsaved_dialog = true;
            self.pending_action = PendingAction::New;
        } else {
            self.do_new();
        }
    }

    /// Request opening a project, guarding unsaved changes.
    pub(crate) fn request_open(&mut self) {
        if self.is_dirty() {
            self.show_unsaved_dialog = true;
            self.pending_action = PendingAction::Open;
        } else {
            self.do_open();
        }
    }

    /// Request opening a specific file (start-page recent list, GUI
    /// round G1), guarding unsaved changes like [`request_open`].
    pub(crate) fn request_open_path(&mut self, path: std::path::PathBuf) {
        if self.is_dirty() {
            self.show_unsaved_dialog = true;
            self.pending_action = PendingAction::OpenPath(path);
        } else {
            self.open_from_path(&path);
        }
    }

    /// Request clearing the project, guarding unsaved changes.
    pub(crate) fn request_clear(&mut self) {
        if self.is_dirty() {
            self.show_unsaved_dialog = true;
            self.pending_action = PendingAction::Clear;
        } else {
            self.clear_project();
        }
    }

    /// Request loading a preset, guarding unsaved changes.
    pub(crate) fn request_load_preset(&mut self, preset: model::PresetModel) {
        if self.is_dirty() {
            self.show_unsaved_dialog = true;
            self.pending_action = PendingAction::LoadPreset(preset);
        } else {
            self.load_preset(preset);
        }
    }

    /// Process keyboard shortcuts (undo/redo).
    pub(crate) fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        // Only process when no widget has focus, to avoid interfering
        // with DragValue / TextEdit keyboard handling (e.g. Ctrl+Z in
        // a text field should do text undo, not model undo).
        let no_text_focus = ctx.memory(|m| m.focused().is_none());
        if no_text_focus {
            if ctx.input(|i| i.key_pressed(egui::Key::Z) && i.modifiers.ctrl && !i.modifiers.shift)
            {
                self.do_undo();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Y) && i.modifiers.ctrl) {
                self.do_redo();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Z) && i.modifiers.ctrl && i.modifiers.shift) {
                self.do_redo();
            }
            // Ctrl+M toggles the bottom messages / results dock.
            if ctx.input(|i| i.key_pressed(egui::Key::M) && i.modifiers.ctrl) {
                self.bottom_dock_collapsed = !self.bottom_dock_collapsed;
            }
            // Ctrl+I toggles the right-hand inspector panel.
            if ctx.input(|i| i.key_pressed(egui::Key::I) && i.modifiers.ctrl) {
                self.inspector_collapsed = !self.inspector_collapsed;
            }
            // Phase P6: Ctrl+A selects every visible node/member; Delete
            // removes the whole selection as one undoable step.
            if ctx.input(|i| i.key_pressed(egui::Key::A) && i.modifiers.ctrl) {
                self.select_all_visible();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Delete)) {
                self.delete_selection();
            }
            // View shortcuts: F = fit, Shift+F = zoom to selection
            // (G3), 1..7 = standard views.
            if ctx
                .input(|i| i.key_pressed(egui::Key::F) && i.modifiers.shift && !i.modifiers.command)
            {
                self.zoom_to_selection();
            } else if ctx.input(|i| {
                i.key_pressed(egui::Key::F) && !i.modifiers.shift && !i.modifiers.command
            }) {
                self.fit_view();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num1)) {
                self.set_standard_view(StandardView::Iso);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num2)) {
                self.set_standard_view(StandardView::Front);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num3)) {
                self.set_standard_view(StandardView::Top);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num4)) {
                self.set_standard_view(StandardView::Right);
            }
            // View-options round: remaining tab views (7 = Bottom).
            if ctx.input(|i| i.key_pressed(egui::Key::Num5)) {
                self.set_standard_view(StandardView::Back);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num6)) {
                self.set_standard_view(StandardView::Left);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num7)) {
                self.set_standard_view(StandardView::Bottom);
            }
            // MODELING M1: M = modeling/selection mode, N/B/P = draw
            // node / beam / plate (plain letters, no modifiers).
            if ctx.input(|i| i.key_pressed(egui::Key::M) && !i.modifiers.any()) {
                self.toggle_modeling();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::N) && !i.modifiers.any()) {
                self.start_draw(super::draw::DrawTool::Node);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::B) && !i.modifiers.any()) {
                self.start_draw(super::draw::DrawTool::Beam);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::P) && !i.modifiers.any()) {
                self.start_draw(super::draw::DrawTool::Plate);
            }
            // MODELING M2: Ctrl+D = Linear Array, Shift+M = Mirror
            // Selection (open the operation window on the selection).
            if ctx.input(|i| i.key_pressed(egui::Key::D) && i.modifiers.ctrl) {
                self.open_model_op(super::nx::p2::ModelOp::LinearArray);
            }
            if ctx
                .input(|i| i.key_pressed(egui::Key::M) && i.modifiers.shift && !i.modifiers.command)
            {
                self.open_model_op(super::nx::p2::ModelOp::MirrorSelection);
            }
            // Snap & views round: Z = Zoom Window, Shift+Z = Previous View
            // (F9 = snap is handled with the snap dialogs).
            if ctx
                .input(|i| i.key_pressed(egui::Key::Z) && !i.modifiers.command && !i.modifiers.alt)
            {
                if ctx.input(|i| i.modifiers.shift) {
                    self.previous_view();
                } else if self.scene.is_some() {
                    self.execute_sv(super::nx::snapview::SvCmd::ZoomWindow);
                }
            }
        }
    }
}

// ── Native file dialogs (rfd) ────────────────────────────────────────

/// Extension of a project file (no leading dot).
const PROJECT_EXTENSION: &str = "saproject";

/// Outcome of a native file dialog request.
///
/// `Unavailable` is what keeps the dependency-free fallback working: on a
/// headless / CI / test build no dialog is shown, so `do_open` / `do_save_as`
/// fall back to the "Project file" path field instead of blocking on a modal.
pub(crate) enum DialogOutcome {
    /// The user chose a path.
    Picked(std::path::PathBuf),
    /// The dialog was shown and dismissed: leave the app state untouched.
    Cancelled,
    /// No native dialog is available in this build / context.
    Unavailable,
}

/// Whether a native dialog may be shown.
///
/// Test builds never pop a modal (it would block the harness and hang CI), so
/// they deterministically take the fallback path.  The check is a compile-time
/// constant, so the rfd calls below still compile — and are therefore
/// type-checked by `cargo check` — while being skipped at run time.
fn native_dialogs_available() -> bool {
    !cfg!(test)
}

/// Nearest existing ancestor directory of `path` (itself when it is a
/// directory, its parent chain otherwise).  G4: a remembered folder
/// that was deleted / renamed / lives on an unplugged drive must not
/// be handed to the native dialog — on Windows `set_directory` with a
/// missing path can open the dialog in an unexpected place or fail.
pub(crate) fn existing_dir(path: &std::path::Path) -> Option<std::path::PathBuf> {
    let mut cur = if path.is_dir() {
        Some(path)
    } else {
        path.parent()
    };
    while let Some(dir) = cur {
        if dir.is_dir() {
            return Some(dir.to_path_buf());
        }
        cur = dir.parent();
    }
    None
}

/// Build the shared Open / Save dialog: the `.saproject` filter plus
/// "All files", opening in `start_dir` when one is known and exists.
fn project_dialog(start_dir: Option<&std::path::Path>) -> rfd::FileDialog {
    let mut dialog = rfd::FileDialog::new()
        .add_filter("雨燕 Apus project", &[PROJECT_EXTENSION])
        .add_filter("All files", &["*"]);
    if let Some(dir) = start_dir.and_then(existing_dir) {
        dialog = dialog.set_directory(dir);
    }
    dialog
}

/// Show the native **Open** dialog.  The caller copies the start directory out
/// first, so no borrow of the app is alive while the dialog runs.
fn pick_open_file(start_dir: Option<&std::path::Path>) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    match project_dialog(start_dir).pick_file() {
        Some(path) => DialogOutcome::Picked(path),
        None => DialogOutcome::Cancelled,
    }
}

/// Show the native **Save As** dialog, defaulting to `default_name`.  A chosen
/// path without an extension gets `.saproject` appended.
fn pick_save_file(
    start_dir: Option<&std::path::Path>,
    default_name: Option<&str>,
) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    let mut dialog = project_dialog(start_dir);
    if let Some(name) = default_name {
        dialog = dialog.set_file_name(name);
    }
    match dialog.save_file() {
        Some(mut path) => {
            if path.extension().is_none() {
                path.set_extension(PROJECT_EXTENSION);
            }
            DialogOutcome::Picked(path)
        }
        None => DialogOutcome::Cancelled,
    }
}

/// Generic native file picker for the import/export dialogs
/// (import/export round): `save` chooses Save vs Open, `ext` is the
/// filter extension without a dot.  `Unavailable` in test/headless
/// builds — callers keep their typed-path field.
pub(crate) fn pick_io_file(save: bool, ext: &str, default_name: &str) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    let mut dialog = rfd::FileDialog::new()
        .add_filter(ext.to_ascii_uppercase(), &[ext])
        .add_filter("All files", &["*"])
        .set_file_name(default_name);
    // G4: when the suggested name carries a directory (last-used
    // export path), start there if it still exists.
    if let Some(dir) = existing_dir(std::path::Path::new(default_name)) {
        dialog = dialog.set_directory(dir);
    }
    let picked = if save {
        dialog.save_file()
    } else {
        dialog.pick_file()
    };
    match picked {
        Some(mut path) => {
            if save && path.extension().is_none() {
                path.set_extension(ext);
            }
            DialogOutcome::Picked(path)
        }
        None => DialogOutcome::Cancelled,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::EditModel;

    /// G4: dialog start directories fall back to an existing ancestor.
    #[test]
    fn existing_dir_walks_up_to_a_real_folder() {
        let base = std::env::temp_dir().join("apus_g4_existing_dir");
        let _ = std::fs::remove_dir_all(&base);
        std::fs::create_dir_all(base.join("模型")).unwrap();
        assert_eq!(existing_dir(&base), Some(base.clone()));
        assert_eq!(
            existing_dir(&base.join("模型").join("桥.saproject")),
            Some(base.join("模型"))
        );
        assert_eq!(
            existing_dir(&base.join("已删除").join("子目录").join("x.saproject")),
            Some(base.clone())
        );
        assert_eq!(existing_dir(std::path::Path::new("")), None);
        let _ = std::fs::remove_dir_all(&base);
    }

    /// An app with no model, for the guard paths.
    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        )
    }

    /// An app holding one 4 m beam (nodes N0/N1, member M0).
    fn beam_app() -> (ViewportApp, NodeId, MemberId) {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        app.project.load_model("test".to_string(), m);
        (app, a, mid)
    }

    fn last_message(app: &ViewportApp) -> &str {
        &app.messages.last().expect("no message").text
    }

    // ── Phase B1: Boundary quick-add popups ─────────────────────────────

    #[test]
    fn support_quick_fixed_commits_and_is_undoable() {
        let (mut app, a, _mid) = beam_app();
        app.select_only(SelectionState::Node(a));
        app.apply_support_quick(a, SupportSpec::fixed()).unwrap();
        let model = app.project.model.as_ref().unwrap();
        assert!(model.support(a).unwrap().is_fixed());
        assert!(app.history.can_undo(), "edit must be undoable");
        assert!(last_message(&app).contains("Fixed support"));
        // One undo restores the support-free model.
        app.do_undo();
        assert!(app.project.model.as_ref().unwrap().support(a).is_none());
    }

    #[test]
    fn support_quick_custom_spec_is_stored() {
        let (mut app, a, _mid) = beam_app();
        let mut spec = SupportSpec::free();
        spec.set_dof(structural_analysis::Dof3D::Ux, Some(0.0));
        app.apply_support_quick(a, spec).unwrap();
        let model = app.project.model.as_ref().unwrap();
        let stored = model.support(a).unwrap();
        assert_eq!(stored.n_constrained(), 1);
        assert_eq!(stored.label(), "Custom");
    }

    #[test]
    fn support_quick_free_spec_clears_existing_support() {
        let (mut app, a, _mid) = beam_app();
        app.apply_support_quick(a, SupportSpec::fixed()).unwrap();
        app.apply_support_quick(a, SupportSpec::free()).unwrap();
        assert!(app.project.model.as_ref().unwrap().support(a).is_none());
        assert!(last_message(&app).contains("Cleared support"));
    }

    #[test]
    fn support_quick_unchanged_reports_no_change_without_history() {
        let (mut app, a, _mid) = beam_app();
        app.apply_support_quick(a, SupportSpec::fixed()).unwrap();
        let rev = app.project.model.as_ref().unwrap().revision();
        app.apply_support_quick(a, SupportSpec::fixed()).unwrap();
        assert_eq!(app.project.model.as_ref().unwrap().revision(), rev);
        assert_eq!(last_message(&app), "No changes to apply.");
    }

    #[test]
    fn support_quick_requires_a_model() {
        let mut app = empty_app();
        let err = app
            .apply_support_quick(NodeId(0), SupportSpec::fixed())
            .unwrap_err();
        assert_eq!(err, "No model loaded");
    }

    #[test]
    fn nodal_load_quick_sets_and_clears() {
        let (mut app, a, _mid) = beam_app();
        app.apply_nodal_load_quick(a, NodalLoadSpec::new(1e3, 0.0, -2e3, 0.0, 0.0, 0.0))
            .unwrap();
        {
            let model = app.project.model.as_ref().unwrap();
            let load = model.nodal_load(a).unwrap();
            assert_eq!(load.fx, 1e3);
            assert_eq!(load.fz, -2e3);
        }
        assert!(app.history.can_undo());
        // An all-zero load clears instead of storing a zero record.
        app.apply_nodal_load_quick(a, NodalLoadSpec::zero())
            .unwrap();
        assert!(app.project.model.as_ref().unwrap().nodal_load(a).is_none());
        assert!(last_message(&app).contains("Cleared load"));
    }

    #[test]
    fn member_load_quick_applies_uniform_and_point_in_one_undo_step() {
        let (mut app, _a, mid) = beam_app();
        let point = MemberPointLoad3D::new(0.25, 0.0, 0.0, -500.0);
        app.apply_member_load_quick(mid, 0.0, -1e3, 0.0, Some(point))
            .unwrap();
        {
            let model = app.project.model.as_ref().unwrap();
            let q = model.member_uniform_load(mid).unwrap();
            assert_eq!(q.qy, -1e3);
            let pls = model.member_point_loads_for(mid);
            assert_eq!(pls.len(), 1);
            assert_eq!(pls[0].xi, 0.25);
        }
        // The whole popup is one undo entry.
        app.do_undo();
        let model = app.project.model.as_ref().unwrap();
        assert!(model.member_uniform_load(mid).is_none());
        assert!(model.member_point_loads_for(mid).is_empty());
    }

    #[test]
    fn member_load_quick_zero_uniform_without_point_clears() {
        let (mut app, _a, mid) = beam_app();
        app.apply_member_load_quick(mid, 0.0, -1e3, 0.0, None)
            .unwrap();
        app.apply_member_load_quick(mid, 0.0, 0.0, 0.0, None)
            .unwrap();
        let model = app.project.model.as_ref().unwrap();
        assert!(model.member_uniform_load(mid).is_none());
    }

    #[test]
    fn member_load_quick_rejects_out_of_range_xi_atomically() {
        let (mut app, _a, mid) = beam_app();
        let bad = MemberPointLoad3D::new(1.5, 0.0, 0.0, -100.0);
        let err = app.apply_member_load_quick(mid, 0.0, -1e3, 0.0, Some(bad));
        assert!(err.is_err(), "xi = 1.5 must be rejected");
        let err = err.unwrap_err();
        assert!(err.contains("xi"), "error should name the position: {err}");
        // Nothing was committed: not the point load, not even the uniform.
        let model = app.project.model.as_ref().unwrap();
        assert!(model.member_uniform_load(mid).is_none());
        assert!(model.member_point_loads_for(mid).is_empty());
        assert!(!app.history.can_undo());
    }

    #[test]
    fn member_load_quick_requires_a_model() {
        let mut app = empty_app();
        let err = app.apply_member_load_quick(MemberId(0), 0.0, 0.0, 0.0, None);
        assert_eq!(err.unwrap_err(), "No model loaded");
    }

    #[test]
    fn open_support_popup_requires_a_node_selection() {
        let (mut app, a, _mid) = beam_app();
        let ctx = egui::Context::default();
        // No selection → no popup.
        app.open_support_popup(&ctx);
        assert!(app.boundary_popup.is_none());
        // A member primary → still no support popup.
        app.select_only(SelectionState::Member(_mid));
        app.open_support_popup(&ctx);
        assert!(app.boundary_popup.is_none());
        // A node primary → popup targeting that node.
        app.select_only(SelectionState::Node(a));
        app.open_support_popup(&ctx);
        match &app.boundary_popup {
            Some(BoundaryPopup::Support { node, spec, .. }) => {
                assert_eq!(*node, a);
                assert!(spec.is_free(), "no existing support ⇒ free spec");
            }
            _ => panic!("expected a Support popup"),
        }
    }

    #[test]
    fn open_nodal_load_popup_prefills_existing_load() {
        let (mut app, a, _mid) = beam_app();
        app.apply_nodal_load_quick(a, NodalLoadSpec::new(7.0, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        app.select_only(SelectionState::Node(a));
        let ctx = egui::Context::default();
        app.open_nodal_load_popup(&ctx);
        match &app.boundary_popup {
            Some(BoundaryPopup::NodeLoad { node, load, .. }) => {
                assert_eq!(*node, a);
                assert_eq!(load.fx, 7.0);
            }
            _ => panic!("expected a NodeLoad popup"),
        }
    }

    #[test]
    fn open_member_load_popup_prefills_existing_uniform_load() {
        let (mut app, _a, mid) = beam_app();
        app.apply_member_load_quick(mid, 1.0, 2.0, 3.0, None)
            .unwrap();
        app.select_only(SelectionState::Member(mid));
        let ctx = egui::Context::default();
        app.open_member_load_popup(&ctx);
        match &app.boundary_popup {
            Some(BoundaryPopup::MemLoad {
                member,
                qx,
                qy,
                qz,
                add_point,
                ..
            }) => {
                assert_eq!(*member, mid);
                assert_eq!((*qx, *qy, *qz), (1.0, 2.0, 3.0));
                assert!(!add_point);
            }
            _ => panic!("expected a MemLoad popup"),
        }
    }

    // ── Native-dialog wiring: fallback + direct-save rules ──────────────

    #[test]
    fn do_save_with_a_current_path_writes_without_a_dialog() {
        let path = std::env::temp_dir().join("viewport_poc_save_direct.saproject");
        let _ = std::fs::remove_file(&path);
        let (mut app, _a, _mid) = beam_app();
        // A live current path makes Save write straight to it — no dialog.
        app.project_path = Some(path.clone());
        assert!(app.do_save(), "{}", last_message(&app));
        assert!(path.exists());
        assert_eq!(
            app.saved_fingerprint,
            app.project.model.as_ref().map(|m| m.fingerprint())
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn do_save_as_without_a_dialog_falls_back_to_the_path_field() {
        // Test builds report no native dialog, so Save As uses the typed path.
        let path = std::env::temp_dir().join("viewport_poc_save_as_field.saproject");
        let _ = std::fs::remove_file(&path);
        let (mut app, _a, _mid) = beam_app();
        app.file_path_input = path.to_string_lossy().to_string();
        assert!(app.do_save_as(), "{}", last_message(&app));
        assert!(path.exists());
        assert_eq!(app.project_path.as_deref(), Some(path.as_path()));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn do_open_without_a_dialog_uses_the_typed_path_field() {
        let path = std::env::temp_dir().join("viewport_poc_open_field.saproject");
        let _ = std::fs::remove_file(&path);
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(2.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();
        persistence::save_project(&path, &model).unwrap();

        let mut app = empty_app();
        app.file_path_input = path.to_string_lossy().to_string();
        app.do_open();
        assert!(app.project.model.is_some(), "{}", last_message(&app));
        assert_eq!(app.project_path.as_deref(), Some(path.as_path()));
        let _ = std::fs::remove_file(&path);
    }

    /// Phase 159-D sweep: the core editing workflow (add node → add member →
    /// apply section) still works through the shared handlers and is fully
    /// undoable / redoable as one labelled edit sequence.
    #[test]
    fn editing_workflow_add_member_apply_section_is_undoable() {
        let mut app = empty_app();
        app.project.load_model("edit".to_string(), EditModel::new());
        app.rebuild_scene();

        // Two nodes from the text inputs.
        for (x, y, z) in [("0", "0", "0"), ("2", "0", "0")] {
            app.new_node_x = x.into();
            app.new_node_y = y.into();
            app.new_node_z = z.into();
            app.add_node_from_input();
        }
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 2);

        // One member from the text inputs.
        app.new_member_i = "0".into();
        app.new_member_j = "1".into();
        app.add_member_from_input();
        let mid = app.project.model.as_ref().unwrap().members()[0].id;
        assert_eq!(app.project.model.as_ref().unwrap().n_members(), 1);

        // Apply a new section through the member-edit buffer.
        app.member_edit.e = 210e9;
        app.member_edit.area = 5e-3;
        app.apply_member_edit(mid);
        let area = app
            .project
            .model
            .as_ref()
            .unwrap()
            .member(mid)
            .unwrap()
            .section
            .area();
        assert!((area - 5e-3).abs() < 1e-12, "section apply took: {area}");

        // Four labelled edits → four undos return to the empty model.
        assert_eq!(app.history.undo_depth(), 4);
        for _ in 0..4 {
            app.do_undo();
        }
        let m = app.project.model.as_ref().unwrap();
        assert_eq!(m.n_nodes(), 0);
        assert_eq!(m.n_members(), 0);

        // Redo restores the whole sequence.
        for _ in 0..4 {
            app.do_redo();
        }
        let m = app.project.model.as_ref().unwrap();
        assert_eq!(m.n_nodes(), 2);
        assert_eq!(m.n_members(), 1);
        assert!((m.member(mid).unwrap().section.area() - 5e-3).abs() < 1e-12);
    }
}
