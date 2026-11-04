//! Application command logic on [`ViewportApp`](crate::ViewportApp).
//!
//! These are the non-rendering operations (load/save, undo/redo, solve,
//! selection validation, the member-edit buffer, dirty-guarded requests)
//! shared by the menu bar, tree, inspector and dialogs.  They live in a
//! child module of the crate root so they can reach the private state
//! fields declared in `main.rs`.

use egui;

use structural_analysis::{
    FrameAnalysisResult3D, SpringStiffness, frame3d_summary_report, write_text_report,
};
use structural_model::{MaterialId, SectionId};
use viewport_poc::app_state::{AppMessage, Project};
use viewport_poc::camera::{Camera3D, StandardView};
use viewport_poc::display::{CutAxis, ResultDisplayState, ResultViewMode};
use viewport_poc::edit_history::EditHistory;
use viewport_poc::edit_model::{
    EditModel, MemberId, MemberPointLoad3D, MemberUniformLoad3D, NodalLoadSpec, NodeId, SupportSpec,
};
use viewport_poc::scene::ViewportScene;
use viewport_poc::selection::{ScreenRect, SelectionSet, SelectionState};
use viewport_poc::{model, persistence, project};

use super::inspector::RightPanelMode;
use super::module::WorkModule;
use super::status::BottomTab;
use crate::{
    AnimationMode, BoundaryPopup, MemberEditBuffer, MeasureMode, PendingAction, QuickEdit,
    SnapSettings, ViewportApp,
};

impl ViewportApp {
    /// Build the application, threading in settings loaded from disk (and an
    /// optional warning if that file was present but unreadable/corrupt).
    pub(crate) fn new(
        settings: persistence::AppSettings,
        settings_path: std::path::PathBuf,
        settings_warning: Option<String>,
    ) -> Self {
        let mut messages = vec![AppMessage::info(
            "Application started. Select a model from the browser.",
        )];
        if let Some(warning) = settings_warning {
            messages.push(AppMessage::warning(format!("Settings: {warning}")));
        }
        let (materials, materials_warning) = persistence::load_materials_or_default(&settings_path);
        if let Some(warning) = materials_warning {
            messages.push(AppMessage::warning(format!("Settings: {warning}")));
        }
        Self {
            project: Project::empty(),
            scene: None,
            camera: Camera3D::default(),
            selected: SelectionSet::default(),
            selection: SelectionState::None,
            display: ResultDisplayState::default(),
            cached_stress_field: None,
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
            left_tree_tab: super::tree_menu::TreeTab::default(),
            section_editor: super::section::SectionEditorState::default(),
            dark_mode: settings.dark_mode,
            units: settings
                .units
                .as_ref()
                .map(persistence::UnitSystemFileV1::decode)
                .unwrap_or_default(),
            default_units_persisted: settings.units.is_some(),
            units_dialog: None,
            lang: settings
                .lang
                .as_deref()
                .and_then(viewport_poc::i18n::Lang::from_key)
                .unwrap_or_default(),
            settings_path,
            last_persisted_dark_mode: settings.dark_mode,
            window_size: settings.window.map(|w| [w.width, w.height]),
            ctx_menu_target: SelectionState::None,
            quick_edit: None,
            boundary_popup: None,
            box_select_start: None,
            drag_move: None,
            clipboard: None,
            named_selections: Vec::new(),
            transform_dialog: None,
            palette: super::palette::PaletteState::default(),
            new_case_name: String::new(),
            new_combo_name: String::new(),
            editing_combination: None,
            combo_terms_buffer: Vec::new(),
            last_saved_materials: Some(materials.clone()),
            materials,
            auto_combo_standard: viewport_poc::auto_combo::CombinationStandard::Gb50068,
            moving_load: Default::default(),
            animation: Default::default(),
            stress_xi: 0.5,
            stability_check: None,
            lateral_load: Default::default(),
            steel_design_code: None,
            four_view: false,
            active_viewport: 0,
            viewport_cameras: {
                let mut cam0 = Camera3D::default();
                cam0.set_view(StandardView::Iso);
                let mut cam1 = Camera3D::default();
                cam1.set_view(StandardView::Front);
                let mut cam2 = Camera3D::default();
                cam2.set_view(StandardView::Top);
                let mut cam3 = Camera3D::default();
                cam3.set_view(StandardView::Right);
                [cam0, cam1, cam2, cam3]
            },
            saved_views: Vec::new(),
            model_check_report: None,
            hovered_entity: SelectionState::None,
            measure_mode: MeasureMode::None,
            insert_node_mode: false,
            measure_staging: Vec::new(),
            measure_annotations: Vec::new(),
            snap_settings: SnapSettings {
                grid: true,
                node: true,
                midpoint: true,
            },
            active_snap: None,
        }
    }

    /// Persist the current app settings (theme + window size) to disk.
    ///
    /// Called when the theme toggles and when the window is closing.  A failed
    /// write is surfaced in the message dock rather than silently swallowed.
    pub(crate) fn persist_settings(&mut self) {
        let settings = persistence::AppSettings {
            dark_mode: self.dark_mode,
            window: self
                .window_size
                .map(|[width, height]| persistence::WindowPrefs { width, height }),
            last_project_path: self
                .last_project_path
                .as_ref()
                .map(|p| p.to_string_lossy().to_string()),
            lang: Some(self.lang.key().to_string()),
            units: self
                .default_units_persisted
                .then(|| persistence::UnitSystemFileV1::encode(self.units)),
        };
        if let Err(e) = persistence::save_settings(&self.settings_path, &settings) {
            self.messages
                .push(AppMessage::warning(format!("Could not save settings: {e}")));
        }
        // Record the attempted value either way so a permanently failing save
        // does not retry on every subsequent frame.
        self.last_persisted_dark_mode = self.dark_mode;
    }

    /// Persist the user material library to disk (the additive `"materials"`
    /// key of the settings file).
    ///
    /// Called when the library changes and when the window is closing.  A
    /// failed write is surfaced in the message dock rather than swallowed.
    pub(crate) fn persist_materials(&mut self) {
        if let Err(e) = persistence::save_materials(&self.settings_path, &self.materials) {
            self.messages.push(AppMessage::warning(format!(
                "Could not save material library: {e}"
            )));
        }
        self.last_saved_materials = Some(self.materials.clone());
    }

    /// Borrow the current analysis result, or `None` if stale/failed/none.
    ///
    /// Delegates to [`Project::analysis_result`] (Policy A).
    pub(crate) fn analysis_result(&self) -> Option<&FrameAnalysisResult3D> {
        self.project.analysis_result()
    }

    /// The tension-only cable result, or `None` when not a cable analysis or
    /// results are stale.
    pub(crate) fn cable_result(&self) -> Option<&structural_analysis::CableAnalysisResult> {
        self.project.cable_result()
    }

    /// The time-history result, or `None` when not a time-history analysis or
    /// results are stale.
    pub(crate) fn time_history_result(
        &self,
    ) -> Option<&structural_analysis::TimeHistoryResult> {
        self.project.time_history_result()
    }

    /// The pushover result, or `None` when not a pushover analysis or
    /// results are stale.
    pub(crate) fn pushover_result(&self) -> Option<&structural_analysis::PushoverResult> {
        self.project.pushover_result()
    }

    /// The harmonic-response result, or `None` when not a harmonic analysis
    /// or results are stale.
    pub(crate) fn harmonic_result(
        &self,
    ) -> Option<&structural_analysis::HarmonicResponseResult3D> {
        self.project.harmonic_result()
    }

    /// Per-case nonlinear (iterative P-Delta) summaries, or empty when not a
    /// nonlinear static analysis or results are stale.
    pub(crate) fn nonlinear_summary(
        &self,
    ) -> &[viewport_poc::app_state::NonlinearCaseSummary] {
        self.project.nonlinear_summary()
    }

    /// A flat 6-DOF-per-node displacement field suitable for viewport
    /// rendering, from either the frame result or the cable result.
    ///
    /// For cable analysis the 3-DOF translational displacements are padded
    /// with zero rotations to match the 6-DOF layout the viewport expects.
    pub(crate) fn displacement_field(&self) -> Option<Vec<f64>> {
        // Time-history animation: return the current step's nodal
        // displacements (3-DOF translational, padded with zero rotations
        // to match the 6-DOF layout the viewport expects).
        if self.animation.mode == AnimationMode::TimeHistory {
            let th = self.time_history_result()?;
            let step = self.animation.th_step(th.n_steps)?;
            let n_nodes = self.project.model.as_ref()?.n_nodes();
            let step_disp = th.nodal_displacements.get(step)?;
            let mut flat = vec![0.0; n_nodes * 6];
            for node in 0..n_nodes.min(step_disp.len()) {
                let d = &step_disp[node];
                flat[node * 6] = d[0];
                flat[node * 6 + 1] = d[1];
                flat[node * 6 + 2] = d[2];
            }
            return Some(flat);
        }
        if let Some(result) = self.analysis_result() {
            return Some(result.displacements.clone());
        }
        let cable = self.cable_result()?;
        let mut flat = Vec::with_capacity(cable.displacements.len() * 6);
        for d in &cable.displacements {
            flat.extend_from_slice(&[d[0], d[1], d[2], 0.0, 0.0, 0.0]);
        }
        Some(flat)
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
    pub(crate) fn commit_edit(&mut self, new_model: EditModel, label: impl Into<String>) {
        if let Some(old_model) = self.project.model.take() {
            self.history.record_labeled(old_model, label);
        }
        self.project.replace_model_after_edit(new_model);
        self.rebuild_scene();
    }

    /// Undo the most recent edit.
    pub(crate) fn do_undo(&mut self) {
        let Some(current) = self.project.model.clone() else {
            return;
        };
        let Some(mut restored) = self.history.undo(current.clone()) else {
            return;
        };
        let current_rev = current.revision();
        restored.ensure_revision_at_least(current_rev + 1);
        self.project.replace_model_after_edit(restored);
        self.rebuild_scene();
        self.validate_selection();
        self.messages.push(AppMessage::info("Undo"));
    }

    /// Redo the most recently undone edit.
    pub(crate) fn do_redo(&mut self) {
        let Some(current) = self.project.model.clone() else {
            return;
        };
        let Some(mut restored) = self.history.redo(current.clone()) else {
            return;
        };
        let current_rev = current.revision();
        restored.ensure_revision_at_least(current_rev + 1);
        self.project.replace_model_after_edit(restored);
        self.rebuild_scene();
        self.validate_selection();
        self.messages.push(AppMessage::info("Redo"));
    }

    /// Load a preset model and immediately solve it.
    pub(crate) fn load_preset(&mut self, preset: model::PresetModel) {
        let name = preset.name().to_string();
        let m = preset.build_edit();
        self.project.load_model(name, m);
        self.messages
            .push(AppMessage::info(format!("Loaded '{}'", preset.name())));
        self.project_path = None;
        self.saved_fingerprint = None;
        self.history.clear();
        self.rebuild_scene();
        self.run_solve();
    }

    /// Rebuild the viewport scene from the current edit model.
    pub(crate) fn rebuild_scene(&mut self) {
        if let Some(ref model) = self.project.model {
            self.scene = Some(ViewportScene::from_edit_model(model));
            if let Some(ref s) = self.scene {
                let (min, max) = s.bounding_box();
                self.camera = Camera3D::fit(min, max);
            }
            // Keep the section-cut offset valid for the new model bounds.
            self.sync_section_cut();
        } else {
            self.scene = None;
        }
    }

    /// Rebuild the scene without refitting the camera.
    ///
    /// Used after a drag-to-move node commit so the viewport does not jump.
    pub(crate) fn rebuild_scene_keep_camera(&mut self) {
        if let Some(ref model) = self.project.model {
            self.scene = Some(ViewportScene::from_edit_model(model));
            self.sync_section_cut();
        } else {
            self.scene = None;
        }
    }

    /// Commit a node move **without** refitting the camera (drag-to-move).
    pub(crate) fn apply_node_edit_keep_camera(&mut self, id: NodeId, x: f64, y: f64, z: f64) {
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        let mut candidate = model.clone();
        match candidate.update_node(id, x, y, z) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    if let Some(old_model) = self.project.model.take() {
                        self.history
                            .record_labeled(old_model, format!("Move node N{}", id.0));
                    }
                    self.project.replace_model_after_edit(candidate);
                    self.rebuild_scene_keep_camera();
                }
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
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

    /// Apply a standard preset camera orientation (keeps target / distance).
    pub(crate) fn set_standard_view(&mut self, view: StandardView) {
        self.camera.set_view(view);
    }

    /// Run all model checks and store the report for the dialog.
    pub(crate) fn run_model_check(&mut self) {
        use viewport_poc::model_check::{CheckResult, CheckStatus, ModelCheckReport};

        let mut report = ModelCheckReport::default();
        let Some(model) = self.project.model.as_ref() else {
            report.results.push(CheckResult::fail(
                "Model loaded",
                "No model is loaded",
            ));
            self.model_check_report = Some(report);
            return;
        };
        report.results.push(CheckResult::pass("Model loaded"));

        let nodes = model.nodes();
        let members = model.members();

        // 1. Duplicate nodes (within tolerance).
        let tol = 1e-6;
        let mut dup_count = 0;
        for i in 0..nodes.len() {
            for j in (i + 1)..nodes.len() {
                let dx = (nodes[i].x - nodes[j].x).abs();
                let dy = (nodes[i].y - nodes[j].y).abs();
                let dz = (nodes[i].z - nodes[j].z).abs();
                if dx < tol && dy < tol && dz < tol {
                    dup_count += 1;
                }
            }
        }
        if dup_count > 0 {
            report.results.push(CheckResult::fail(
                "Duplicate nodes",
                format!("{dup_count} pair(s) of coincident nodes found (tolerance {tol} m)"),
            ));
        } else {
            report.results.push(CheckResult::pass("Duplicate nodes"));
        }

        // 2. Zero-length members.
        let zero_len: Vec<_> = members
            .iter()
            .filter(|m| m.node_i == m.node_j)
            .map(|m| m.id)
            .collect();
        if !zero_len.is_empty() {
            report.results.push(CheckResult::fail(
                "Zero-length members",
                format!("{} member(s) have identical end nodes: {:?}", zero_len.len(), zero_len),
            ));
        } else {
            report.results.push(CheckResult::pass("Zero-length members"));
        }

        // 3. Free nodes (not connected to any member).
        let connected: std::collections::HashSet<_> = members
            .iter()
            .flat_map(|m| [m.node_i, m.node_j])
            .collect();
        let free: Vec<_> = nodes
            .iter()
            .filter(|n| !connected.contains(&n.id))
            .map(|n| n.id)
            .collect();
        if !free.is_empty() {
            report.results.push(CheckResult::warning(
                "Free nodes",
                format!("{} node(s) not connected to any member: {:?}", free.len(), free),
            ));
        } else {
            report.results.push(CheckResult::pass("Free nodes"));
        }

        // 4. Members without section or material.
        let no_section: Vec<_> = members
            .iter()
            .filter(|m| m.section_id.is_none())
            .map(|m| m.id)
            .collect();
        if !no_section.is_empty() {
            report.results.push(CheckResult::warning(
                "Members without section link",
                format!("{} member(s) have no section table entry: {:?}", no_section.len(), no_section),
            ));
        } else {
            report.results.push(CheckResult::pass("Members without section link"));
        }

        let no_material: Vec<_> = members
            .iter()
            .filter(|m| m.material_id.is_none())
            .map(|m| m.id)
            .collect();
        if !no_material.is_empty() {
            report.results.push(CheckResult::warning(
                "Members without material link",
                format!("{} member(s) have no material table entry: {:?}", no_material.len(), no_material),
            ));
        } else {
            report.results.push(CheckResult::pass("Members without material link"));
        }

        // 5. Unsupported nodes (warning).
        let supported: std::collections::HashSet<_> =
            model.supports().iter().map(|(id, _)| *id).collect();
        let unsupported: Vec<_> = nodes
            .iter()
            .filter(|n| !supported.contains(&n.id))
            .map(|n| n.id)
            .collect();
        if !unsupported.is_empty() {
            report.results.push(CheckResult::warning(
                "Unsupported nodes",
                format!("{} node(s) have no support constraint", unsupported.len()),
            ));
        } else if nodes.is_empty() {
            report.results.push(CheckResult::pass("Unsupported nodes"));
        } else {
            report.results.push(CheckResult::pass("Unsupported nodes"));
        }

        // 6. Loads defined (warning if none).
        let has_loads = !model.nodal_loads_all().is_empty()
            || !model.member_uniform_loads_all().is_empty()
            || !model.member_point_loads_all().is_empty();
        if has_loads {
            report.results.push(CheckResult::pass("Loads defined"));
        } else {
            report.results.push(CheckResult::warning(
                "Loads defined",
                "No loads have been applied to any load case",
            ));
        }

        self.model_check_report = Some(report);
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

    /// Remove one entity from the selection (tree / context-menu
    /// "Unselect").  A no-op for an entity that is not selected.
    pub(crate) fn select_remove(&mut self, state: SelectionState) {
        if state == SelectionState::None {
            return;
        }
        if !self.selected.contains_state(state) {
            return;
        }
        let mut set = self.selected.clone();
        set.remove_state(state);
        self.set_selection(set);
    }

    /// Show (activate) one hidden entity — the tree's "Activate".
    pub(crate) fn activate_target(&mut self, target: SelectionState) {
        match target {
            SelectionState::Node(id) => self.display.hidden_nodes.remove(&id),
            SelectionState::Member(id) => self.display.hidden_members.remove(&id),
            SelectionState::None => false,
        };
    }

    /// Show (activate) an entity **together with everything attached to it**
    /// — the tree's "Activate +": a node brings back its members, a member
    /// its two end nodes.  View-only; never touches the model.
    pub(crate) fn activate_related(&mut self, target: SelectionState) {
        self.activate_target(target);
        let Some(scene) = &self.scene else {
            return;
        };
        match target {
            SelectionState::Node(id) => {
                let Some(ni) = scene.node_index(id) else {
                    return;
                };
                let members: Vec<MemberId> = (0..scene.n_members())
                    .filter(|&mi| {
                        let (a, b) = scene.member_nodes[mi];
                        a == ni || b == ni
                    })
                    .filter_map(|mi| scene.member_ids.get(mi).copied())
                    .collect();
                for mid in members {
                    self.display.hidden_members.remove(&mid);
                }
            }
            SelectionState::Member(id) => {
                let Some(mi) = scene.member_index(id) else {
                    return;
                };
                let (a, b) = scene.member_nodes[mi];
                for ni in [a, b] {
                    if let Some(&nid) = scene.node_ids.get(ni) {
                        self.display.hidden_nodes.remove(&nid);
                    }
                }
            }
            SelectionState::None => {}
        }
    }

    /// Select every currently **visible** node and member (Ctrl+A).  Hidden
    /// entities (and, implicitly, ones removed by the section cut's markers)
    /// are skipped, matching the box-select rule.
    pub(crate) fn select_all_visible(&mut self) {
        let (nodes, members) = {
            let Some(scene) = self.scene.as_ref() else {
                self.clear_selection();
                return;
            };
            let nodes: Vec<NodeId> = scene
                .node_ids
                .iter()
                .copied()
                .filter(|&id| !self.display.is_node_hidden(id))
                .collect();
            let members: Vec<MemberId> = scene
                .member_ids
                .iter()
                .copied()
                .filter(|&id| !self.display.is_member_hidden(id))
                .collect();
            (nodes, members)
        };
        let mut set = SelectionSet::default();
        for id in nodes {
            set.add_node(id);
        }
        for id in members {
            set.add_member(id);
        }
        self.set_selection(set);
    }

    /// Invert the selection: every visible entity not currently selected
    /// becomes selected, and every currently selected entity is deselected.
    pub(crate) fn invert_selection(&mut self) {
        let (all_nodes, all_members) = {
            let Some(scene) = self.scene.as_ref() else {
                self.clear_selection();
                return;
            };
            let nodes: Vec<NodeId> = scene
                .node_ids
                .iter()
                .copied()
                .filter(|&id| !self.display.is_node_hidden(id))
                .collect();
            let members: Vec<MemberId> = scene
                .member_ids
                .iter()
                .copied()
                .filter(|&id| !self.display.is_member_hidden(id))
                .collect();
            (nodes, members)
        };
        let mut set = SelectionSet::default();
        for id in all_nodes {
            if !self.selected.contains_node(id) {
                set.add_node(id);
            }
        }
        for id in all_members {
            if !self.selected.contains_member(id) {
                set.add_member(id);
            }
        }
        self.set_selection(set);
    }

    /// Keep only the selected nodes, drop all selected members.
    pub(crate) fn select_nodes_only(&mut self) {
        let mut set = self.selected.clone();
        set.clear_members();
        self.set_selection(set);
    }

    /// Keep only the selected members, drop all selected nodes.
    pub(crate) fn select_members_only(&mut self) {
        let mut set = self.selected.clone();
        set.clear_nodes();
        self.set_selection(set);
    }

    /// Cycle the primary (last-clicked) entity through the selection.
    ///
    /// Tab rotates the primary so the inspector / diagrams jump to the next
    /// entity in the set — matching Midas Gen NX's Tab behaviour.
    pub(crate) fn cycle_primary_selection(&mut self) {
        if self.selected.len() < 2 {
            return;
        }
        let current = self.selected.primary();
        let nodes = self.selected.nodes();
        let members = self.selected.members();
        // Build the ordered list of selected entities.
        let mut all: Vec<SelectionState> = Vec::with_capacity(nodes.len() + members.len());
        for &n in nodes {
            all.push(SelectionState::Node(n));
        }
        for &m in members {
            all.push(SelectionState::Member(m));
        }
        // Find the current primary and advance to the next.
        let next = if let Some(idx) = all.iter().position(|&s| s == current) {
            all[(idx + 1) % all.len()]
        } else {
            all[0]
        };
        // Rebuild the selection set with the new primary.
        let mut set = self.selected.clone();
        set.set_primary(next);
        self.set_selection(set);
    }

    /// Rubber-band box select (a plain primary drag in the viewport; Alt is the
    /// section-cut slide instead).
    ///
    /// `box` is in **viewport-local points** (origin at the viewport's top-left,
    /// matching [`Camera3D::project`]); `screen` is `[w, h]`.  Every visible
    /// node whose projection falls inside the box is selected, and every
    /// visible member whose **both** projected endpoints fall inside it.  When
    /// `add` is `true` (Shift or Ctrl/Cmd held) the hits are added to the
    /// current selection, otherwise they replace it.
    pub(crate) fn box_select(&mut self, box_: ScreenRect, screen: [f64; 2], add: bool) {
        self.box_select_impl(box_, screen, add, false);
    }

    /// Crossing-window box select: any member whose segment **intersects**
    /// the rectangle is selected (vs. fully contained in [`box_select`]).
    pub(crate) fn box_select_crossing(&mut self, box_: ScreenRect, screen: [f64; 2], add: bool) {
        self.box_select_impl(box_, screen, add, true);
    }

    fn box_select_impl(&mut self, box_: ScreenRect, screen: [f64; 2], add: bool, crossing: bool) {
        let (w, h) = (screen[0], screen[1]);
        let mut set = if add {
            self.selected.clone()
        } else {
            SelectionSet::default()
        };
        {
            let Some(scene) = self.scene.as_ref() else {
                self.set_selection(set);
                return;
            };
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                let Some(&id) = scene.node_ids.get(i) else {
                    continue;
                };
                if self.display.is_node_hidden(id) || !self.display.section_cut.keeps(pos) {
                    continue;
                }
                if let Some(p) = self.camera.project(pos, w, h)
                    && box_.hits_point([p.x, p.y])
                {
                    set.add_node(id);
                }
            }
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
                let (Some(&pi), Some(&pj)) =
                    (scene.node_positions.get(ni), scene.node_positions.get(nj))
                else {
                    continue;
                };
                let Some((ca, cb)) = self.display.section_cut.clip_segment(pi, pj) else {
                    continue;
                };
                if let (Some(pa), Some(pb)) =
                    (self.camera.project(ca, w, h), self.camera.project(cb, w, h))
                    && (if crossing {
                        box_.hits_segment_crossing([pa.x, pa.y], [pb.x, pb.y])
                    } else {
                        box_.hits_segment([pa.x, pa.y], [pb.x, pb.y])
                    })
                {
                    set.add_member(id);
                }
            }
        }
        self.set_selection(set);
    }

    /// Select an entity and switch to the module whose inspector edits it.
    ///
    /// Reuses the inspector's existing edit paths — this never duplicates the
    /// support / load / section mechanics, it only routes the user there.
    pub(crate) fn select_and_open(&mut self, sel: SelectionState, module: WorkModule) {
        self.select_only(sel);
        self.select_module(module);
    }

    /// Switch the active work module (pure view state).
    /// The centre keeps the 3-D viewport for **every** module — a module's
    /// panels live in the inspector — so switching also picks the dock tab
    /// that belongs with it:
    ///
    /// * `Results` → the numeric **result tables**;
    /// * `Analysis` → the **solver log** (the analysis run's output);
    /// * any other module leaves the dock alone.
    pub(crate) fn select_module(&mut self, module: WorkModule) {
        self.module = module;
        match module {
            WorkModule::Results => self.bottom_tab = BottomTab::Results,
            WorkModule::Analysis => self.bottom_tab = BottomTab::SolverLog,
            _ => {}
        }
    }

    /// Switch the UI language (display only; persisted on the next save).
    pub(crate) fn set_language(&mut self, lang: viewport_poc::i18n::Lang) {
        if self.lang == lang {
            return;
        }
        self.lang = lang;
        // Persist right away so the choice survives a restart, mirroring the
        // theme toggle.
        self.persist_settings();
    }

    /// Open the Unit System dialog, staged on the current system.
    pub(crate) fn open_units_dialog(&mut self) {
        self.units_dialog = Some(super::units::UnitsDialogState::open(
            self.units,
            self.default_units_persisted,
        ));
    }

    /// Close the Unit System dialog without applying.
    pub(crate) fn close_units_dialog(&mut self) {
        self.units_dialog = None;
    }

    /// Replace the active unit system (display only — the model stays SI).
    pub(crate) fn set_unit_system(&mut self, units: viewport_poc::units::UnitSystem) {
        self.units = units;
    }

    /// Quick-switch one length unit (the status-bar switcher).
    pub(crate) fn set_length_unit(&mut self, unit: viewport_poc::units::LengthUnit) {
        self.units.length = unit;
    }

    /// Quick-switch one force unit (the status-bar switcher).
    pub(crate) fn set_force_unit(&mut self, unit: viewport_poc::units::ForceUnit) {
        self.units.force = unit;
    }

    /// Record / clear "set as the default unit system" (persisted on save).
    pub(crate) fn set_default_units_persisted(&mut self, on: bool) {
        self.default_units_persisted = on;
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
        for id in nodes {
            self.hide_node(id);
        }
        for id in members {
            self.hide_member(id);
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
    pub(crate) fn hide_others_for_selection(&mut self) {
        match self.selection {
            SelectionState::Node(id) => self.hide_others_node(id),
            SelectionState::Member(id) => self.hide_others_member(id),
            SelectionState::None => {}
        }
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
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        match candidate.update_node(id, x, y, z) {
            Ok(()) => {
                if candidate.revision() != model.revision() {
                    self.commit_edit(candidate, format!("Move node N{}", id.0));
                    self.messages
                        .push(AppMessage::info(format!("Updated node N{}", id.0)));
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
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return false;
        };
        let mut candidate = model.clone();
        let mut n_nodes = 0usize;
        let mut n_members = 0usize;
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
        if n_nodes == 0 && n_members == 0 {
            return false;
        }
        self.commit_edit(
            candidate,
            format!("Delete {n_nodes} node(s), {n_members} member(s)"),
        );
        self.clear_selection();
        self.messages.push(AppMessage::info(format!(
            "Deleted {n_nodes} node(s) and {n_members} member(s)"
        )));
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

    // ── Batch 1: copy / paste / transform ───────────────────────────────

    /// Copy the current selection (nodes + their members) to the clipboard.
    ///
    /// Members whose both endpoints are selected are copied with full
    /// property data (section, ref_vec, density, releases, table links).
    pub(crate) fn copy_selection(&mut self) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select at least one node to copy"));
            return;
        }
        // Gather node positions and compute centroid.
        let mut nodes: Vec<([f64; 3], NodeId)> = Vec::new();
        let mut cx = 0.0;
        let mut cy = 0.0;
        let mut cz = 0.0;
        for &nid in &node_ids {
            if let Some(n) = model.node(nid) {
                nodes.push(([n.x, n.y, n.z], nid));
                cx += n.x;
                cy += n.y;
                cz += n.z;
            }
        }
        if nodes.is_empty() {
            return;
        }
        let n = nodes.len() as f64;
        let centroid = [cx / n, cy / n, cz / n];
        // Gather members whose both endpoints are in the selected set.
        let node_set: std::collections::HashSet<NodeId> = node_ids.iter().copied().collect();
        let mut members: Vec<crate::CopiedMember> = Vec::new();
        for m in model.members() {
            if node_set.contains(&m.node_i) && node_set.contains(&m.node_j) {
                members.push(crate::CopiedMember {
                    node_i: m.node_i,
                    node_j: m.node_j,
                    ref_vec: m.ref_vec,
                    section: m.section,
                    density: m.density,
                    releases: m.releases,
                    section_id: m.section_id,
                    material_id: m.material_id,
                });
            }
        }
        self.clipboard = Some(crate::ClipboardData {
            nodes,
            members,
            centroid,
        });
        self.messages.push(AppMessage::info(format!(
            "Copied {} node(s), {} member(s)",
            node_ids.len(),
            self.clipboard.as_ref().unwrap().members.len(),
        )));
    }

    /// Paste the clipboard contents at `offset` from the original centroid.
    ///
    /// New nodes are created at `original_pos - centroid + offset`.  New
    /// members reconnect the corresponding new node IDs.  The pasted entities
    /// become the new selection.
    pub(crate) fn paste_clipboard(&mut self, offset: [f64; 3]) {
        let Some(clip) = self.clipboard.clone() else {
            self.messages
                .push(AppMessage::warning("Clipboard is empty"));
            return;
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        // Map old node IDs → new node IDs.
        let mut id_map: std::collections::HashMap<NodeId, NodeId> =
            std::collections::HashMap::new();
        let mut new_node_ids: Vec<NodeId> = Vec::new();
        for (pos, old_id) in &clip.nodes {
            let nx = pos[0] - clip.centroid[0] + offset[0];
            let ny = pos[1] - clip.centroid[1] + offset[1];
            let nz = pos[2] - clip.centroid[2] + offset[2];
            match candidate.add_node(nx, ny, nz) {
                Ok(new_id) => {
                    id_map.insert(*old_id, new_id);
                    new_node_ids.push(new_id);
                }
                Err(e) => {
                    self.messages.push(AppMessage::error(e.message()));
                    return;
                }
            }
        }
        let mut new_member_ids: Vec<MemberId> = Vec::new();
        for cm in &clip.members {
            let (Some(&ni), Some(&nj)) = (id_map.get(&cm.node_i), id_map.get(&cm.node_j)) else {
                continue;
            };
            match candidate.add_member(ni, nj) {
                Ok(new_mid) => {
                    new_member_ids.push(new_mid);
                    let _ = candidate.set_member_ref_vec(new_mid, cm.ref_vec);
                    let _ = candidate.set_member_density(new_mid, cm.density);
                    let _ = candidate.set_member_releases(new_mid, cm.releases);
                    let _ = candidate.set_member_section(
                        new_mid,
                        cm.section.E(),
                        cm.section.G(),
                        cm.section.area(),
                        cm.section.iy(),
                        cm.section.iz(),
                        cm.section.j(),
                    );
                    if let Some(sid) = cm.section_id {
                        let _ = candidate.assign_section(new_mid, sid);
                    }
                    if let Some(mid) = cm.material_id {
                        let _ = candidate.assign_material(new_mid, mid);
                    }
                }
                Err(_) => { /* skip duplicate / zero-length */ }
            }
        }
        let n_nodes = new_node_ids.len();
        let n_members = new_member_ids.len();
        self.commit_edit(
            candidate,
            format!("Paste {n_nodes} node(s), {n_members} member(s)"),
        );
        // Select the pasted entities.
        self.selected = SelectionSet::default();
        for nid in new_node_ids {
            self.selected.add_node(nid);
        }
        for mid in new_member_ids {
            self.selected.add_member(mid);
        }
        self.messages.push(AppMessage::info(format!(
            "Pasted {n_nodes} node(s) and {n_members} member(s)"
        )));
    }

    /// Translate (move) all selected nodes by `(dx, dy, dz)`.  Undoable.
    pub(crate) fn translate_selection(&mut self, dx: f64, dy: f64, dz: f64) {
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select nodes to translate"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let mut moved = 0usize;
        for nid in &node_ids {
            if let Some(n) = candidate.node(*nid) {
                let nx = n.x + dx;
                let ny = n.y + dy;
                let nz = n.z + dz;
                if candidate.update_node(*nid, nx, ny, nz).is_ok() {
                    moved += 1;
                }
            }
        }
        if moved > 0 {
            self.commit_edit(candidate, format!("Translate {moved} node(s)"));
            self.messages
                .push(AppMessage::info(format!("Translated {moved} node(s)")));
        }
    }

    /// Mirror selected nodes about a plane through `point` with unit `normal`.
    ///
    /// `mode == MirrorMode::Copy` creates mirrored duplicates; `InPlace`
    /// moves the originals to their mirrored positions.  Undoable.
    pub(crate) fn mirror_selection(
        &mut self,
        point: [f64; 3],
        normal: [f64; 3],
        mode: crate::MirrorMode,
    ) {
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select nodes to mirror"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let nlen = normal[0].hypot(normal[1]).hypot(normal[2]);
        if nlen < 1e-12 {
            self.messages
                .push(AppMessage::error("Mirror plane normal is degenerate"));
            return;
        }
        let n = [normal[0] / nlen, normal[1] / nlen, normal[2] / nlen];
        let mut candidate = model.clone();
        let mirror = |p: [f64; 3]| -> [f64; 3] {
            let d = (p[0] - point[0]) * n[0] + (p[1] - point[1]) * n[1] + (p[2] - point[2]) * n[2];
            [
                p[0] - 2.0 * d * n[0],
                p[1] - 2.0 * d * n[1],
                p[2] - 2.0 * d * n[2],
            ]
        };
        match mode {
            crate::MirrorMode::InPlace => {
                let mut moved = 0usize;
                for nid in &node_ids {
                    if let Some(node) = candidate.node(*nid) {
                        let mp = mirror([node.x, node.y, node.z]);
                        if candidate.update_node(*nid, mp[0], mp[1], mp[2]).is_ok() {
                            moved += 1;
                        }
                    }
                }
                if moved > 0 {
                    self.commit_edit(candidate, format!("Mirror {moved} node(s)"));
                    self.messages
                        .push(AppMessage::info(format!("Mirrored {moved} node(s)")));
                }
            }
            crate::MirrorMode::Copy => {
                // Gather original positions, then create mirrored copies.
                let mut orig_positions: Vec<(NodeId, [f64; 3])> = Vec::new();
                for nid in &node_ids {
                    if let Some(node) = candidate.node(*nid) {
                        orig_positions.push((*nid, [node.x, node.y, node.z]));
                    }
                }
                let node_set: std::collections::HashSet<NodeId> =
                    node_ids.iter().copied().collect();
                // Gather members to copy (both endpoints selected).
                let members_to_copy: Vec<crate::CopiedMember> = candidate
                    .members()
                    .iter()
                    .filter(|m| node_set.contains(&m.node_i) && node_set.contains(&m.node_j))
                    .map(|m| crate::CopiedMember {
                        node_i: m.node_i,
                        node_j: m.node_j,
                        ref_vec: m.ref_vec,
                        section: m.section,
                        density: m.density,
                        releases: m.releases,
                        section_id: m.section_id,
                        material_id: m.material_id,
                    })
                    .collect();
                let mut id_map: std::collections::HashMap<NodeId, NodeId> =
                    std::collections::HashMap::new();
                let mut new_node_ids: Vec<NodeId> = Vec::new();
                for (old_id, pos) in &orig_positions {
                    let mp = mirror(*pos);
                    if let Ok(new_id) = candidate.add_node(mp[0], mp[1], mp[2]) {
                        id_map.insert(*old_id, new_id);
                        new_node_ids.push(new_id);
                    }
                }
                let mut new_member_ids: Vec<MemberId> = Vec::new();
                for cm in &members_to_copy {
                    let (Some(&ni), Some(&nj)) = (id_map.get(&cm.node_i), id_map.get(&cm.node_j))
                    else {
                        continue;
                    };
                    if let Ok(new_mid) = candidate.add_member(ni, nj) {
                        new_member_ids.push(new_mid);
                        let _ = candidate.set_member_ref_vec(new_mid, cm.ref_vec);
                        let _ = candidate.set_member_density(new_mid, cm.density);
                        let _ = candidate.set_member_releases(new_mid, cm.releases);
                        let _ = candidate.set_member_section(
                            new_mid,
                            cm.section.E(),
                            cm.section.G(),
                            cm.section.area(),
                            cm.section.iy(),
                            cm.section.iz(),
                            cm.section.j(),
                        );
                        if let Some(sid) = cm.section_id {
                            let _ = candidate.assign_section(new_mid, sid);
                        }
                        if let Some(mid) = cm.material_id {
                            let _ = candidate.assign_material(new_mid, mid);
                        }
                    }
                }
                let n_nodes = new_node_ids.len();
                let n_members = new_member_ids.len();
                self.commit_edit(
                    candidate,
                    format!("Mirror-copy {n_nodes} node(s), {n_members} member(s)"),
                );
                self.selected = SelectionSet::default();
                for nid in new_node_ids {
                    self.selected.add_node(nid);
                }
                for mid in new_member_ids {
                    self.selected.add_member(mid);
                }
                self.messages.push(AppMessage::info(format!(
                    "Mirror-copied {n_nodes} node(s) and {n_members} member(s)"
                )));
            }
        }
    }

    /// Linear array: create `count` copies of the selection at successive
    /// offsets `(dx, dy, dz)`.  The originals remain; the last copy becomes
    /// the new selection.  Undoable as a single edit.
    pub(crate) fn array_linear(&mut self, count: usize, dx: f64, dy: f64, dz: f64) {
        if count == 0 {
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select nodes to array"));
            return;
        }
        let mut candidate = model.clone();
        let node_set: std::collections::HashSet<NodeId> = node_ids.iter().copied().collect();
        // Gather source node positions and members.
        let src_nodes: Vec<(NodeId, [f64; 3])> = node_ids
            .iter()
            .filter_map(|&nid| candidate.node(nid).map(|n| (nid, [n.x, n.y, n.z])))
            .collect();
        let src_members: Vec<crate::CopiedMember> = candidate
            .members()
            .iter()
            .filter(|m| node_set.contains(&m.node_i) && node_set.contains(&m.node_j))
            .map(|m| crate::CopiedMember {
                node_i: m.node_i,
                node_j: m.node_j,
                ref_vec: m.ref_vec,
                section: m.section,
                density: m.density,
                releases: m.releases,
                section_id: m.section_id,
                material_id: m.material_id,
            })
            .collect();
        let mut last_node_ids: Vec<NodeId> = Vec::new();
        let mut last_member_ids: Vec<MemberId> = Vec::new();
        let mut total_nodes = 0usize;
        let mut total_members = 0usize;
        for step in 1..=count {
            let ox = dx * step as f64;
            let oy = dy * step as f64;
            let oz = dz * step as f64;
            let mut id_map: std::collections::HashMap<NodeId, NodeId> =
                std::collections::HashMap::new();
            let mut step_node_ids: Vec<NodeId> = Vec::new();
            for (old_id, pos) in &src_nodes {
                if let Ok(new_id) = candidate.add_node(pos[0] + ox, pos[1] + oy, pos[2] + oz) {
                    id_map.insert(*old_id, new_id);
                    step_node_ids.push(new_id);
                    total_nodes += 1;
                }
            }
            let mut step_member_ids: Vec<MemberId> = Vec::new();
            for cm in &src_members {
                let (Some(&ni), Some(&nj)) = (id_map.get(&cm.node_i), id_map.get(&cm.node_j))
                else {
                    continue;
                };
                if let Ok(new_mid) = candidate.add_member(ni, nj) {
                    step_member_ids.push(new_mid);
                    total_members += 1;
                    let _ = candidate.set_member_ref_vec(new_mid, cm.ref_vec);
                    let _ = candidate.set_member_density(new_mid, cm.density);
                    let _ = candidate.set_member_releases(new_mid, cm.releases);
                    let _ = candidate.set_member_section(
                        new_mid,
                        cm.section.E(),
                        cm.section.G(),
                        cm.section.area(),
                        cm.section.iy(),
                        cm.section.iz(),
                        cm.section.j(),
                    );
                    if let Some(sid) = cm.section_id {
                        let _ = candidate.assign_section(new_mid, sid);
                    }
                    if let Some(mid) = cm.material_id {
                        let _ = candidate.assign_material(new_mid, mid);
                    }
                }
            }
            if step == count {
                last_node_ids = step_node_ids;
                last_member_ids = step_member_ids;
            }
        }
        self.commit_edit(
            candidate,
            format!("Linear array ×{count}: +{total_nodes} node(s), +{total_members} member(s)"),
        );
        self.selected = SelectionSet::default();
        for nid in last_node_ids {
            self.selected.add_node(nid);
        }
        for mid in last_member_ids {
            self.selected.add_member(mid);
        }
        self.messages.push(AppMessage::info(format!(
            "Array: created {total_nodes} node(s) and {total_members} member(s) in {count} copie(s)"
        )));
    }

    /// Generate a line of nodes and members between two points.
    ///
    /// Creates `n` segments (`n + 1` nodes and `n` members) evenly spaced
    /// along the line from `(x0, y0, z0)` to `(x1, y1, z1)`.  The new nodes
    /// become the selection.  Undoable as a single edit.
    pub(crate) fn apply_line_mesh(
        &mut self,
        x0: f64,
        y0: f64,
        z0: f64,
        x1: f64,
        y1: f64,
        z1: f64,
        n: usize,
    ) {
        if n == 0 {
            self.messages
                .push(AppMessage::warning("Need at least 1 segment"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let mut node_ids: Vec<NodeId> = Vec::with_capacity(n + 1);
        let mut member_ids: Vec<MemberId> = Vec::new();
        for i in 0..=n {
            let t = i as f64 / n as f64;
            let x = x0 + t * (x1 - x0);
            let y = y0 + t * (y1 - y0);
            let z = z0 + t * (z1 - z0);
            match candidate.add_node(x, y, z) {
                Ok(id) => node_ids.push(id),
                Err(e) => {
                    self.messages
                        .push(AppMessage::error(format!("Failed to add node: {e:?}")));
                    return;
                }
            }
        }
        for window in node_ids.windows(2) {
            if let Ok(mid) = candidate.add_member(window[0], window[1]) {
                member_ids.push(mid);
            }
        }
        let nn = node_ids.len();
        let nm = member_ids.len();
        self.commit_edit(
            candidate,
            format!("Line mesh: +{nn} node(s), +{nm} member(s)"),
        );
        self.selected = SelectionSet::default();
        for nid in node_ids {
            self.selected.add_node(nid);
        }
        for mid in member_ids {
            self.selected.add_member(mid);
        }
        self.messages.push(AppMessage::info(format!(
            "Line mesh: created {nn} node(s) and {nm} member(s)"
        )));
    }

    /// Generate a rectangular grid of nodes and members in the XY plane.
    ///
    /// Creates `(nx + 1) * (ny + 1)` nodes and `nx * (ny + 1) + ny * (nx + 1)`
    /// members spanning from `(x0, y0, z0)` to `(x0 + dx, y0 + dy, z0)`.
    /// Undoable as a single edit.
    pub(crate) fn apply_grid_mesh(
        &mut self,
        x0: f64,
        y0: f64,
        z0: f64,
        dx: f64,
        dy: f64,
        nx: usize,
        ny: usize,
    ) {
        if nx == 0 || ny == 0 {
            self.messages
                .push(AppMessage::warning("Need at least 1 division in each direction"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let mut grid: Vec<Vec<NodeId>> = Vec::with_capacity(nx + 1);
        for i in 0..=nx {
            let mut row: Vec<NodeId> = Vec::with_capacity(ny + 1);
            let x = x0 + (i as f64 / nx as f64) * dx;
            for j in 0..=ny {
                let y = y0 + (j as f64 / ny as f64) * dy;
                match candidate.add_node(x, y, z0) {
                    Ok(id) => row.push(id),
                    Err(e) => {
                        self.messages
                            .push(AppMessage::error(format!("Failed to add node: {e:?}")));
                        return;
                    }
                }
            }
            grid.push(row);
        }
        let mut member_ids: Vec<MemberId> = Vec::new();
        for i in 0..=nx {
            for j in 0..ny {
                if let Ok(mid) = candidate.add_member(grid[i][j], grid[i][j + 1]) {
                    member_ids.push(mid);
                }
            }
        }
        for j in 0..=ny {
            for i in 0..nx {
                if let Ok(mid) = candidate.add_member(grid[i][j], grid[i + 1][j]) {
                    member_ids.push(mid);
                }
            }
        }
        let nn = (nx + 1) * (ny + 1);
        let nm = member_ids.len();
        self.commit_edit(
            candidate,
            format!("Grid mesh: +{nn} node(s), +{nm} member(s)"),
        );
        self.selected = SelectionSet::default();
        for row in &grid {
            for &nid in row {
                self.selected.add_node(nid);
            }
        }
        for mid in member_ids {
            self.selected.add_member(mid);
        }
        self.messages.push(AppMessage::info(format!(
            "Grid mesh: created {nn} node(s) and {nm} member(s)"
        )));
    }

    /// Generate nodes and members along a circular arc in the XY plane.
    ///
    /// Creates `n` segments (`n + 1` nodes and `n` members) evenly spaced
    /// along the arc centred at `(cx, cy, cz)` with the given `radius`,
    /// sweeping from `start_deg` to `end_deg` (counter-clockwise in XY).
    /// Undoable as a single edit.
    pub(crate) fn apply_arc_mesh(
        &mut self,
        cx: f64,
        cy: f64,
        cz: f64,
        radius: f64,
        start_deg: f64,
        end_deg: f64,
        n: usize,
    ) {
        if n == 0 {
            self.messages
                .push(AppMessage::warning("Need at least 1 segment"));
            return;
        }
        if radius <= 0.0 {
            self.messages
                .push(AppMessage::warning("Radius must be positive"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let start_rad = start_deg.to_radians();
        let end_rad = end_deg.to_radians();
        let mut node_ids: Vec<NodeId> = Vec::with_capacity(n + 1);
        let mut member_ids: Vec<MemberId> = Vec::new();
        for i in 0..=n {
            let t = i as f64 / n as f64;
            let ang = start_rad + t * (end_rad - start_rad);
            let x = cx + radius * ang.cos();
            let y = cy + radius * ang.sin();
            match candidate.add_node(x, y, cz) {
                Ok(id) => node_ids.push(id),
                Err(e) => {
                    self.messages
                        .push(AppMessage::error(format!("Failed to add node: {e:?}")));
                    return;
                }
            }
        }
        for window in node_ids.windows(2) {
            if let Ok(mid) = candidate.add_member(window[0], window[1]) {
                member_ids.push(mid);
            }
        }
        let nn = node_ids.len();
        let nm = member_ids.len();
        self.commit_edit(
            candidate,
            format!("Arc mesh: +{nn} node(s), +{nm} member(s)"),
        );
        self.selected = SelectionSet::default();
        for nid in node_ids {
            self.selected.add_node(nid);
        }
        for mid in member_ids {
            self.selected.add_member(mid);
        }
        self.messages.push(AppMessage::info(format!(
            "Arc mesh: created {nn} node(s) and {nm} member(s)"
        )));
    }

    /// Cut: copy selection to clipboard, then delete it.
    pub(crate) fn cut_selection(&mut self) {
        self.copy_selection();
        self.delete_selection();
        self.messages
            .push(AppMessage::info("Cut selection to clipboard"));
    }

    /// Duplicate: copy + paste at a default offset of (1, 0, 0).
    pub(crate) fn duplicate_selection(&mut self) {
        self.copy_selection();
        self.paste_clipboard([1.0, 0.0, 0.0]);
    }

    /// Rotate selected nodes about a global axis through the origin.
    ///
    /// `axis` is 0=X, 1=Y, 2=Z.  `angle_deg` is in degrees.  When
    /// `copy == true`, rotated duplicates are created (originals kept);
    /// otherwise the originals are moved.  Undoable.
    pub(crate) fn rotate_selection(&mut self, axis: usize, angle_deg: f64, copy: bool) {
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select nodes to rotate"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let theta = angle_deg.to_radians();
        let (c, s) = (theta.cos(), theta.sin());
        let rot = |p: [f64; 3]| -> [f64; 3] {
            match axis {
                0 => [p[0], p[1] * c - p[2] * s, p[1] * s + p[2] * c],
                1 => [p[0] * c + p[2] * s, p[1], -p[0] * s + p[2] * c],
                _ => [p[0] * c - p[1] * s, p[0] * s + p[1] * c, p[2]],
            }
        };
        let mut candidate = model.clone();
        if !copy {
            let mut moved = 0usize;
            for nid in &node_ids {
                if let Some(node) = candidate.node(*nid) {
                    let rp = rot([node.x, node.y, node.z]);
                    if candidate.update_node(*nid, rp[0], rp[1], rp[2]).is_ok() {
                        moved += 1;
                    }
                }
            }
            if moved > 0 {
                self.commit_edit(candidate, format!("Rotate {moved} node(s)"));
                self.messages
                    .push(AppMessage::info(format!("Rotated {moved} node(s)")));
            }
        } else {
            let node_set: std::collections::HashSet<NodeId> = node_ids.iter().copied().collect();
            let src_nodes: Vec<(NodeId, [f64; 3])> = node_ids
                .iter()
                .filter_map(|&nid| candidate.node(nid).map(|n| (nid, [n.x, n.y, n.z])))
                .collect();
            let src_members: Vec<crate::CopiedMember> = candidate
                .members()
                .iter()
                .filter(|m| node_set.contains(&m.node_i) && node_set.contains(&m.node_j))
                .map(|m| crate::CopiedMember {
                    node_i: m.node_i,
                    node_j: m.node_j,
                    ref_vec: m.ref_vec,
                    section: m.section,
                    density: m.density,
                    releases: m.releases,
                    section_id: m.section_id,
                    material_id: m.material_id,
                })
                .collect();
            let mut id_map: std::collections::HashMap<NodeId, NodeId> =
                std::collections::HashMap::new();
            let mut new_node_ids: Vec<NodeId> = Vec::new();
            for (old_id, pos) in &src_nodes {
                let rp = rot(*pos);
                if let Ok(new_id) = candidate.add_node(rp[0], rp[1], rp[2]) {
                    id_map.insert(*old_id, new_id);
                    new_node_ids.push(new_id);
                }
            }
            let mut new_member_ids: Vec<MemberId> = Vec::new();
            for cm in &src_members {
                let (Some(&ni), Some(&nj)) = (id_map.get(&cm.node_i), id_map.get(&cm.node_j))
                else {
                    continue;
                };
                if let Ok(new_mid) = candidate.add_member(ni, nj) {
                    new_member_ids.push(new_mid);
                    let _ = candidate.set_member_ref_vec(new_mid, cm.ref_vec);
                    let _ = candidate.set_member_density(new_mid, cm.density);
                    let _ = candidate.set_member_releases(new_mid, cm.releases);
                    let _ = candidate.set_member_section(
                        new_mid,
                        cm.section.E(),
                        cm.section.G(),
                        cm.section.area(),
                        cm.section.iy(),
                        cm.section.iz(),
                        cm.section.j(),
                    );
                    if let Some(sid) = cm.section_id {
                        let _ = candidate.assign_section(new_mid, sid);
                    }
                    if let Some(mid) = cm.material_id {
                        let _ = candidate.assign_material(new_mid, mid);
                    }
                }
            }
            let nn = new_node_ids.len();
            let nm = new_member_ids.len();
            self.commit_edit(
                candidate,
                format!("Rotate-copy {nn} node(s), {nm} member(s)"),
            );
            self.selected = SelectionSet::default();
            for nid in new_node_ids {
                self.selected.add_node(nid);
            }
            for mid in new_member_ids {
                self.selected.add_member(mid);
            }
            self.messages.push(AppMessage::info(format!(
                "Rotate-copied {nn} node(s) and {nm} member(s)"
            )));
        }
    }

    /// Scale selected nodes by (sx, sy, sz) about the origin.  Undoable.
    pub(crate) fn scale_selection(&mut self, sx: f64, sy: f64, sz: f64) {
        self.scale_selection_about([0.0, 0.0, 0.0], sx, sy, sz);
    }

    /// Scale selected nodes by (sx, sy, sz) about `center`.  Undoable.
    pub(crate) fn scale_selection_about(&mut self, center: [f64; 3], sx: f64, sy: f64, sz: f64) {
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select nodes to scale"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let mut moved = 0usize;
        for nid in &node_ids {
            if let Some(node) = candidate.node(*nid) {
                let nx = center[0] + (node.x - center[0]) * sx;
                let ny = center[1] + (node.y - center[1]) * sy;
                let nz = center[2] + (node.z - center[2]) * sz;
                if candidate.update_node(*nid, nx, ny, nz).is_ok() {
                    moved += 1;
                }
            }
        }
        if moved > 0 {
            self.commit_edit(candidate, format!("Scale {moved} node(s)"));
            self.messages
                .push(AppMessage::info(format!("Scaled {moved} node(s)")));
        }
    }

    /// Rotate selected nodes by `angle_deg` about an arbitrary axis through
    /// `pivot`.  `axis` is a direction vector (need not be unit).  When `copy`
    /// is true, rotated copies are created and selected.  Undoable.
    pub(crate) fn rotate_selection_about(
        &mut self,
        axis: [f64; 3],
        pivot: [f64; 3],
        angle_deg: f64,
        copy: bool,
    ) {
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select nodes to rotate"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let alen = axis[0].hypot(axis[1]).hypot(axis[2]);
        if alen < 1e-12 {
            self.messages
                .push(AppMessage::error("Rotation axis is degenerate"));
            return;
        }
        let u = [axis[0] / alen, axis[1] / alen, axis[2] / alen];
        let theta = angle_deg.to_radians();
        let (c, s) = (theta.cos(), theta.sin());
        let omc = 1.0 - c;
        // Rodrigues' rotation formula: p' = pivot + R*(p - pivot)
        let rot = |p: [f64; 3]| -> [f64; 3] {
            let d = [p[0] - pivot[0], p[1] - pivot[1], p[2] - pivot[2]];
            [
                pivot[0]
                    + (c + u[0] * u[0] * omc) * d[0]
                    + (u[0] * u[1] * omc - u[2] * s) * d[1]
                    + (u[0] * u[2] * omc + u[1] * s) * d[2],
                pivot[1]
                    + (u[1] * u[0] * omc + u[2] * s) * d[0]
                    + (c + u[1] * u[1] * omc) * d[1]
                    + (u[1] * u[2] * omc - u[0] * s) * d[2],
                pivot[2]
                    + (u[2] * u[0] * omc - u[1] * s) * d[0]
                    + (u[2] * u[1] * omc + u[0] * s) * d[1]
                    + (c + u[2] * u[2] * omc) * d[2],
            ]
        };
        let mut candidate = model.clone();
        if !copy {
            let mut moved = 0usize;
            for nid in &node_ids {
                if let Some(node) = candidate.node(*nid) {
                    let rp = rot([node.x, node.y, node.z]);
                    if candidate.update_node(*nid, rp[0], rp[1], rp[2]).is_ok() {
                        moved += 1;
                    }
                }
            }
            if moved > 0 {
                self.commit_edit(candidate, format!("Rotate {moved} node(s)"));
                self.messages
                    .push(AppMessage::info(format!("Rotated {moved} node(s)")));
            }
        } else {
            let node_set: std::collections::HashSet<NodeId> = node_ids.iter().copied().collect();
            let src_nodes: Vec<(NodeId, [f64; 3])> = node_ids
                .iter()
                .filter_map(|&nid| candidate.node(nid).map(|n| (nid, [n.x, n.y, n.z])))
                .collect();
            let src_members: Vec<crate::CopiedMember> = candidate
                .members()
                .iter()
                .filter(|m| node_set.contains(&m.node_i) && node_set.contains(&m.node_j))
                .map(|m| crate::CopiedMember {
                    node_i: m.node_i,
                    node_j: m.node_j,
                    ref_vec: m.ref_vec,
                    section: m.section,
                    density: m.density,
                    releases: m.releases,
                    section_id: m.section_id,
                    material_id: m.material_id,
                })
                .collect();
            let mut id_map: std::collections::HashMap<NodeId, NodeId> =
                std::collections::HashMap::new();
            let mut new_node_ids: Vec<NodeId> = Vec::new();
            let mut new_member_ids: Vec<MemberId> = Vec::new();
            for (old_id, pos) in &src_nodes {
                let rp = rot(*pos);
                if let Ok(new_id) = candidate.add_node(rp[0], rp[1], rp[2]) {
                    id_map.insert(*old_id, new_id);
                    new_node_ids.push(new_id);
                }
            }
            for cm in &src_members {
                let (Some(&ni), Some(&nj)) = (id_map.get(&cm.node_i), id_map.get(&cm.node_j))
                else {
                    continue;
                };
                if let Ok(new_mid) = candidate.add_member(ni, nj) {
                    new_member_ids.push(new_mid);
                    let _ = candidate.set_member_ref_vec(new_mid, cm.ref_vec);
                    let _ = candidate.set_member_density(new_mid, cm.density);
                    let _ = candidate.set_member_releases(new_mid, cm.releases);
                    let _ = candidate.set_member_section(
                        new_mid,
                        cm.section.E(),
                        cm.section.G(),
                        cm.section.area(),
                        cm.section.iy(),
                        cm.section.iz(),
                        cm.section.j(),
                    );
                    if let Some(sid) = cm.section_id {
                        let _ = candidate.assign_section(new_mid, sid);
                    }
                    if let Some(mid_mat) = cm.material_id {
                        let _ = candidate.assign_material(new_mid, mid_mat);
                    }
                }
            }
            let nn = new_node_ids.len();
            let nm = new_member_ids.len();
            self.commit_edit(
                candidate,
                format!("Rotate-copy {nn} node(s), {nm} member(s)"),
            );
            self.selected = SelectionSet::default();
            for nid in new_node_ids {
                self.selected.add_node(nid);
            }
            for mid in new_member_ids {
                self.selected.add_member(mid);
            }
            self.messages.push(AppMessage::info(format!(
                "Rotated-copy {nn} node(s), {nm} member(s)"
            )));
        }
    }

    /// Polar array: create `count` copies of the selection, each rotated
    /// about `axis` (0=X, 1=Y, 2=Z) through `total_deg / count`.  Undoable.
    pub(crate) fn polar_array(&mut self, count: usize, axis: usize, total_deg: f64) {
        if count == 0 {
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select nodes to array"));
            return;
        }
        let mut candidate = model.clone();
        let node_set: std::collections::HashSet<NodeId> = node_ids.iter().copied().collect();
        let src_nodes: Vec<(NodeId, [f64; 3])> = node_ids
            .iter()
            .filter_map(|&nid| candidate.node(nid).map(|n| (nid, [n.x, n.y, n.z])))
            .collect();
        let src_members: Vec<crate::CopiedMember> = candidate
            .members()
            .iter()
            .filter(|m| node_set.contains(&m.node_i) && node_set.contains(&m.node_j))
            .map(|m| crate::CopiedMember {
                node_i: m.node_i,
                node_j: m.node_j,
                ref_vec: m.ref_vec,
                section: m.section,
                density: m.density,
                releases: m.releases,
                section_id: m.section_id,
                material_id: m.material_id,
            })
            .collect();
        let step_deg = total_deg / count as f64;
        let mut last_node_ids: Vec<NodeId> = Vec::new();
        let mut last_member_ids: Vec<MemberId> = Vec::new();
        let mut total_nodes = 0usize;
        let mut total_members = 0usize;
        for step in 1..=count {
            let theta = (step_deg * step as f64).to_radians();
            let (c, s) = (theta.cos(), theta.sin());
            let rot = |p: [f64; 3]| -> [f64; 3] {
                match axis {
                    0 => [p[0], p[1] * c - p[2] * s, p[1] * s + p[2] * c],
                    1 => [p[0] * c + p[2] * s, p[1], -p[0] * s + p[2] * c],
                    _ => [p[0] * c - p[1] * s, p[0] * s + p[1] * c, p[2]],
                }
            };
            let mut id_map: std::collections::HashMap<NodeId, NodeId> =
                std::collections::HashMap::new();
            let mut step_node_ids: Vec<NodeId> = Vec::new();
            for (old_id, pos) in &src_nodes {
                let rp = rot(*pos);
                if let Ok(new_id) = candidate.add_node(rp[0], rp[1], rp[2]) {
                    id_map.insert(*old_id, new_id);
                    step_node_ids.push(new_id);
                    total_nodes += 1;
                }
            }
            let mut step_member_ids: Vec<MemberId> = Vec::new();
            for cm in &src_members {
                let (Some(&ni), Some(&nj)) = (id_map.get(&cm.node_i), id_map.get(&cm.node_j))
                else {
                    continue;
                };
                if let Ok(new_mid) = candidate.add_member(ni, nj) {
                    step_member_ids.push(new_mid);
                    total_members += 1;
                    let _ = candidate.set_member_ref_vec(new_mid, cm.ref_vec);
                    let _ = candidate.set_member_density(new_mid, cm.density);
                    let _ = candidate.set_member_releases(new_mid, cm.releases);
                    let _ = candidate.set_member_section(
                        new_mid,
                        cm.section.E(),
                        cm.section.G(),
                        cm.section.area(),
                        cm.section.iy(),
                        cm.section.iz(),
                        cm.section.j(),
                    );
                    if let Some(sid) = cm.section_id {
                        let _ = candidate.assign_section(new_mid, sid);
                    }
                    if let Some(mid) = cm.material_id {
                        let _ = candidate.assign_material(new_mid, mid);
                    }
                }
            }
            if step == count {
                last_node_ids = step_node_ids;
                last_member_ids = step_member_ids;
            }
        }
        self.commit_edit(
            candidate,
            format!("Polar array ×{count}: +{total_nodes} node(s), +{total_members} member(s)"),
        );
        self.selected = SelectionSet::default();
        for nid in last_node_ids {
            self.selected.add_node(nid);
        }
        for mid in last_member_ids {
            self.selected.add_member(mid);
        }
        self.messages.push(AppMessage::info(format!(
            "Polar array: created {total_nodes} node(s) and {total_members} member(s) in {count} copie(s)"
        )));
    }

    /// Divide each selected member into `n` equal segments by inserting
    /// `n-1` intermediate nodes.  Undoable.
    pub(crate) fn divide_member(&mut self, n: usize) {
        if n < 2 {
            self.messages
                .push(AppMessage::warning("Divide count must be >= 2"));
            return;
        }
        let member_ids: Vec<MemberId> = self.selected.members().to_vec();
        if member_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select members to divide"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let mut total_created = 0usize;
        for mid in &member_ids {
            let Some(member) = candidate.member(*mid) else {
                continue;
            };
            let (ni, nj) = (member.node_i, member.node_j);
            let (Some(pi), Some(pj)) = (candidate.node(ni), candidate.node(nj)) else {
                continue;
            };
            let (xi, yi, zi) = (pi.x, pi.y, pi.z);
            let (xj, yj, zj) = (pj.x, pj.y, pj.z);
            let ref_vec = member.ref_vec;
            let section = member.section;
            let density = member.density;
            let releases = member.releases;
            let section_id = member.section_id;
            let material_id = member.material_id;
            // Delete the original member.
            let _ = candidate.delete_member(*mid);
            // Create intermediate nodes and sub-members.
            let mut prev = ni;
            for k in 1..n {
                let t = k as f64 / n as f64;
                let x = xi + t * (xj - xi);
                let y = yi + t * (yj - yi);
                let z = zi + t * (zj - zi);
                let next = if k == n - 1 {
                    nj
                } else {
                    match candidate.add_node(x, y, z) {
                        Ok(id) => id,
                        Err(_) => continue,
                    }
                };
                if let Ok(new_mid) = candidate.add_member(prev, next) {
                    total_created += 1;
                    let _ = candidate.set_member_ref_vec(new_mid, ref_vec);
                    let _ = candidate.set_member_density(new_mid, density);
                    let _ = candidate.set_member_releases(new_mid, releases);
                    let _ = candidate.set_member_section(
                        new_mid,
                        section.E(),
                        section.G(),
                        section.area(),
                        section.iy(),
                        section.iz(),
                        section.j(),
                    );
                    if let Some(sid) = section_id {
                        let _ = candidate.assign_section(new_mid, sid);
                    }
                    if let Some(mid) = material_id {
                        let _ = candidate.assign_material(new_mid, mid);
                    }
                }
                prev = next;
            }
        }
        if total_created > 0 {
            self.commit_edit(
                candidate,
                format!("Divide {total_created} member(s)"),
            );
            self.messages.push(AppMessage::info(format!(
                "Divided into {total_created} segment(s)"
            )));
        }
    }

    /// Merge (weld) coincident nodes within `tolerance` distance.
    ///
    /// For each pair of nodes closer than `tolerance`, the higher-index node
    /// is remapped to the lower-index one in all referencing members, then
    /// deleted.  Undoable.
    pub(crate) fn merge_coincident_nodes(&mut self, tolerance: f64) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let n = candidate.nodes().len();
        // Build merge map: for each node, the canonical (lowest-index) node
        // it should be merged into.
        let mut merge_to: Vec<usize> = (0..n).collect();
        let positions: Vec<[f64; 3]> = (0..n)
            .filter_map(|i| candidate.node(NodeId(i as u32)).map(|nd| [nd.x, nd.y, nd.z]))
            .collect();
        for i in 0..n {
            for j in (i + 1)..n {
                if merge_to[j] != j {
                    continue;
                }
                let dx = positions[i][0] - positions[j][0];
                let dy = positions[i][1] - positions[j][1];
                let dz = positions[i][2] - positions[j][2];
                if dx.hypot(dy).hypot(dz) <= tolerance {
                    merge_to[j] = i;
                }
            }
        }
        let mut merged = 0usize;
        // Re-point members to canonical nodes.
        let member_updates: Vec<(MemberId, NodeId, NodeId)> = candidate
            .members()
            .iter()
            .map(|m| {
                let ni = m.node_i.0 as usize;
                let nj = m.node_j.0 as usize;
                (
                    m.id,
                    NodeId(merge_to[ni] as u32),
                    NodeId(merge_to[nj] as u32),
                )
            })
            .collect();
        for (mid, new_ni, new_nj) in member_updates {
            let _ = candidate.set_member_nodes(mid, new_ni, new_nj);
        }
        // Delete merged nodes (highest index first to preserve IDs).
        for j in (0..n).rev() {
            if merge_to[j] != j {
                let _ = candidate.delete_node_cascade(NodeId(j as u32));
                merged += 1;
            }
        }
        if merged > 0 {
            self.commit_edit(candidate, format!("Merge {merged} node(s)"));
            self.messages
                .push(AppMessage::info(format!("Merged {merged} coincident node(s)")));
        } else {
            self.messages
                .push(AppMessage::info("No coincident nodes found"));
        }
    }

    // ── Batch P16: advanced GUI operations ──────────────────────────────

    /// Save the current selection as a named group.
    pub(crate) fn save_named_selection(&mut self, name: String) {
        if self.selected.is_empty() {
            self.messages
                .push(AppMessage::warning("Nothing is selected"));
            return;
        }
        let name = name.trim().to_string();
        if name.is_empty() {
            self.messages
                .push(AppMessage::warning("Group name is empty"));
            return;
        }
        self.named_selections
            .push((name.clone(), self.selected.clone()));
        self.messages
            .push(AppMessage::info(format!("Saved selection as \"{name}\"")));
    }

    /// Restore (apply) a named selection by index.
    pub(crate) fn restore_named_selection(&mut self, index: usize) {
        if let Some((name, set)) = self.named_selections.get(index) {
            let set = set.clone();
            let name = name.clone();
            self.set_selection(set);
            self.messages
                .push(AppMessage::info(format!("Restored selection \"{name}\"")));
        }
    }

    /// Delete a named selection by index.
    pub(crate) fn delete_named_selection(&mut self, index: usize) {
        if index < self.named_selections.len() {
            let (name, _) = self.named_selections.remove(index);
            self.messages
                .push(AppMessage::info(format!("Deleted group \"{name}\"")));
        }
    }

    /// Renumber nodes by sorting along a coordinate axis (0=X, 1=Y, 2=Z).
    ///
    /// Rebuilds the model so node IDs follow the sorted order.  Undoable.
    pub(crate) fn renumber_nodes(&mut self, axis: usize) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let nodes: Vec<(NodeId, [f64; 3])> = model
            .nodes()
            .iter()
            .map(|n| (n.id, [n.x, n.y, n.z]))
            .collect();
        if nodes.len() < 2 {
            self.messages
                .push(AppMessage::warning("Need at least two nodes"));
            return;
        }
        let mut sorted = nodes.clone();
        sorted.sort_by(|a, b| {
            a.1[axis]
                .partial_cmp(&b.1[axis])
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| {
                    a.1[(axis + 1) % 3]
                        .partial_cmp(&b.1[(axis + 1) % 3])
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .then_with(|| {
                    a.1[(axis + 2) % 3]
                        .partial_cmp(&b.1[(axis + 2) % 3])
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
        });
        // Build old→new ID mapping.
        let mut id_map = std::collections::HashMap::new();
        for (new_idx, (old_id, _)) in sorted.iter().enumerate() {
            id_map.insert(*old_id, NodeId(new_idx as u32));
        }
        // Rebuild the model with renumbered nodes.
        let mut candidate = EditModel::new();
        for (_, pos) in &sorted {
            let _ = candidate.add_node(pos[0], pos[1], pos[2]);
        }
        // Copy members with remapped node IDs.
        for m in model.members() {
            let new_ni = id_map[&m.node_i];
            let new_nj = id_map[&m.node_j];
            if new_ni == new_nj {
                continue;
            }
            if let Ok(new_mid) = candidate.add_member(new_ni, new_nj) {
                let _ = candidate.set_member_ref_vec(new_mid, m.ref_vec);
                let _ = candidate.set_member_density(new_mid, m.density);
                let _ = candidate.set_member_releases(new_mid, m.releases);
                let _ = candidate.set_member_section(
                    new_mid,
                    m.section.E(),
                    m.section.G(),
                    m.section.area(),
                    m.section.iy(),
                    m.section.iz(),
                    m.section.j(),
                );
                if let Some(sid) = m.section_id {
                    let _ = candidate.assign_section(new_mid, sid);
                }
                if let Some(mid) = m.material_id {
                    let _ = candidate.assign_material(new_mid, mid);
                }
            }
        }
        // Copy supports.
        for (node_id, support) in model.supports() {
            if let Some(&new_id) = id_map.get(node_id) {
                let _ = candidate.set_support(new_id, support.clone());
            }
        }
        let axis_name = ["X", "Y", "Z"][axis.min(2)];
        self.commit_edit(candidate, format!("Renumber nodes by {axis_name}"));
        self.messages
            .push(AppMessage::info(format!("Renumbered {} nodes by {axis_name}", sorted.len())));
    }

    /// Align selected nodes to a plane perpendicular to `axis` at `value`.
    ///
    /// Sets the selected nodes' coordinate along `axis` to `value`.  Undoable.
    pub(crate) fn align_nodes(&mut self, axis: usize, value: f64) {
        let node_ids: Vec<NodeId> = self.selected.nodes().to_vec();
        if node_ids.len() < 2 {
            self.messages
                .push(AppMessage::warning("Select at least two nodes"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        for nid in &node_ids {
            let Some(node) = candidate.node(*nid) else {
                continue;
            };
            let (x, y, z) = match axis {
                0 => (value, node.y, node.z),
                1 => (node.x, value, node.z),
                _ => (node.x, node.y, value),
            };
            let _ = candidate.update_node(*nid, x, y, z);
        }
        let axis_name = ["X", "Y", "Z"][axis.min(2)];
        self.commit_edit(candidate, format!("Align {axis_name}={value}"));
        self.messages
            .push(AppMessage::info(format!("Aligned {} nodes to {axis_name}={value}", node_ids.len())));
    }

    /// Convert selected members to a structural type by setting end releases.
    pub(crate) fn convert_element_type(&mut self, releases: [bool; 12], kind_label: &str) {
        let member_ids: Vec<MemberId> = self.selected.members().to_vec();
        if member_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select members to convert"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        for mid in &member_ids {
            let _ = candidate.set_member_releases(*mid, releases);
        }
        self.commit_edit(
            candidate,
            format!("Convert {} member(s) to {kind_label}", member_ids.len()),
        );
        self.messages.push(AppMessage::info(format!(
            "Converted {} member(s) to {kind_label}",
            member_ids.len()
        )));
    }

    /// Import nodes from a CSV file (x,y,z per line).  Opens a file dialog.
    pub(crate) fn import_nodes_csv(&mut self, _ctx: &egui::Context) {
        let Some(path) = open_csv_dialog() else {
            self.messages.push(AppMessage::warning(
                "No file selected or dialog unavailable",
            ));
            return;
        };
        let Ok(text) = std::fs::read_to_string(&path) else {
            self.messages
                .push(AppMessage::error("Could not read the CSV file"));
            return;
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let mut imported = 0usize;
        let mut skipped = 0usize;
        for (line_no, line) in text.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let parts: Vec<&str> = line.split(',').collect();
            if parts.len() < 3 {
                skipped += 1;
                continue;
            }
            let parse = || -> Option<(f64, f64, f64)> {
                let x = parts[0].trim().parse().ok()?;
                let y = parts[1].trim().parse().ok()?;
                let z = parts[2].trim().parse().ok()?;
                Some((x, y, z))
            };
            match parse() {
                Some((x, y, z)) => {
                    if candidate.add_node(x, y, z).is_ok() {
                        imported += 1;
                    } else {
                        skipped += 1;
                    }
                }
                None => {
                    skipped += 1;
                }
            }
            let _ = line_no;
        }
        if imported > 0 {
            self.commit_edit(candidate, format!("Import {imported} nodes from CSV"));
            self.messages.push(AppMessage::info(format!(
                "Imported {imported} nodes from CSV ({skipped} skipped)"
            )));
        } else {
            self.messages
                .push(AppMessage::warning("No valid nodes found in CSV"));
        }
    }

    /// Break selected members at their mutual intersection points.
    ///
    /// For each pair of coplanar members that intersect at an interior point,
    /// a node is inserted at the intersection and both members are divided.
    /// Undoable.
    pub(crate) fn break_at_intersection(&mut self) {
        let member_ids: Vec<MemberId> = self.selected.members().to_vec();
        if member_ids.len() < 2 {
            self.messages
                .push(AppMessage::warning("Select at least two members"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let mut breaks = 0usize;
        // Collect member endpoint positions.
        let segments: Vec<(MemberId, [f64; 3], [f64; 3])> = member_ids
            .iter()
            .filter_map(|&mid| {
                let m = candidate.member(mid)?;
                let pi = candidate.node(m.node_i)?;
                let pj = candidate.node(m.node_j)?;
                Some((mid, [pi.x, pi.y, pi.z], [pj.x, pj.y, pj.z]))
            })
            .collect();
        // Test each pair for intersection.
        let mut intersections: Vec<([f64; 3], MemberId, MemberId)> = Vec::new();
        for i in 0..segments.len() {
            for j in (i + 1)..segments.len() {
                let (mid_a, pa0, pa1) = segments[i];
                let (mid_b, pb0, pb1) = segments[j];
                if let Some(pt) = segment_intersection_3d(pa0, pa1, pb0, pb1) {
                    intersections.push((pt, mid_a, mid_b));
                }
            }
        }
        for (pt, mid_a, mid_b) in &intersections {
            let new_node = match candidate.add_node(pt[0], pt[1], pt[2]) {
                Ok(id) => id,
                Err(_) => continue,
            };
            for &mid in &[*mid_a, *mid_b] {
                let Some(m) = candidate.member(mid) else {
                    continue;
                };
                let (ni, nj) = (m.node_i, m.node_j);
                let ref_vec = m.ref_vec;
                let section = m.section;
                let density = m.density;
                let releases = m.releases;
                let section_id = m.section_id;
                let material_id = m.material_id;
                let _ = candidate.delete_member(mid);
                for (a, b) in [(ni, new_node), (new_node, nj)] {
                    if a == b {
                        continue;
                    }
                    if let Ok(new_mid) = candidate.add_member(a, b) {
                        breaks += 1;
                        let _ = candidate.set_member_ref_vec(new_mid, ref_vec);
                        let _ = candidate.set_member_density(new_mid, density);
                        let _ = candidate.set_member_releases(new_mid, releases);
                        let _ = candidate.set_member_section(
                            new_mid,
                            section.E(),
                            section.G(),
                            section.area(),
                            section.iy(),
                            section.iz(),
                            section.j(),
                        );
                        if let Some(sid) = section_id {
                            let _ = candidate.assign_section(new_mid, sid);
                        }
                        if let Some(mid) = material_id {
                            let _ = candidate.assign_material(new_mid, mid);
                        }
                    }
                }
            }
        }
        if breaks > 0 {
            self.commit_edit(candidate, format!("Break at {breaks} intersection(s)"));
            self.messages
                .push(AppMessage::info(format!("Broke {breaks} member(s) at intersections")));
        } else {
            self.messages
                .push(AppMessage::info("No intersections found among selected members"));
        }
    }

    /// Merge collinear members that share a common intermediate node.
    ///
    /// Two members are merged when they share an end node, are collinear
    /// (within a small angle tolerance), and have matching section properties.
    /// The shared node is removed and a single member spans the combined length.
    /// Undoable.
    pub(crate) fn merge_collinear_members(&mut self) {
        let member_ids: Vec<MemberId> = self.selected.members().to_vec();
        if member_ids.is_empty() {
            self.messages
                .push(AppMessage::warning("Select members to merge"));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        let mut merged = 0usize;
        // Build a list of (mid, ni, nj) to process.
        let mut work_list: Vec<(MemberId, NodeId, NodeId)> = member_ids
            .iter()
            .filter_map(|&mid| {
                let m = candidate.member(mid)?;
                Some((mid, m.node_i, m.node_j))
            })
            .collect();
        // Sort by member ID descending so deletion doesn't shift lower IDs.
        work_list.sort_by(|a, b| b.0 .0.cmp(&a.0 .0));
        for i in 0..work_list.len() {
            for j in (i + 1)..work_list.len() {
                let (mid_a, ai, aj) = work_list[i];
                let (mid_b, bi, bj) = work_list[j];
                // Find the shared node and the two outer nodes.
                let (shared, outer_a, outer_b) = if ai == bi {
                    (ai, aj, bj)
                } else if ai == bj {
                    (ai, aj, bi)
                } else if aj == bi {
                    (aj, ai, bj)
                } else if aj == bj {
                    (aj, ai, bi)
                } else {
                    continue;
                };
                // Check collinearity: the shared node should lie between
                // the two outer nodes on a straight line.
                let Some(p_shared) = candidate.node(shared) else {
                    continue;
                };
                let Some(p_a) = candidate.node(outer_a) else {
                    continue;
                };
                let Some(p_b) = candidate.node(outer_b) else {
                    continue;
                };
                let d1 = [
                    p_shared.x - p_a.x,
                    p_shared.y - p_a.y,
                    p_shared.z - p_a.z,
                ];
                let d2 = [
                    p_b.x - p_shared.x,
                    p_b.y - p_shared.y,
                    p_b.z - p_shared.z,
                ];
                let len1 = d1[0].hypot(d1[1]).hypot(d1[2]);
                let len2 = d2[0].hypot(d2[1]).hypot(d2[2]);
                if len1 < 1e-12 || len2 < 1e-12 {
                    continue;
                }
                let dot = d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2];
                let cos_angle = dot / (len1 * len2);
                if (cos_angle - 1.0).abs() > 1e-6 {
                    continue;
                }
                // Check matching section properties.
                let (Some(ma), Some(mb)) = (candidate.member(mid_a), candidate.member(mid_b))
                else {
                    continue;
                };
                if (ma.section.E() - mb.section.E()).abs() > 1e-6
                    || (ma.section.G() - mb.section.G()).abs() > 1e-6
                    || (ma.section.area() - mb.section.area()).abs() > 1e-12
                    || (ma.section.iy() - mb.section.iy()).abs() > 1e-12
                    || (ma.section.iz() - mb.section.iz()).abs() > 1e-12
                    || (ma.section.j() - mb.section.j()).abs() > 1e-12
                    || (ma.density - mb.density).abs() > 1e-12
                    || ma.releases != mb.releases
                {
                    continue;
                }
                let ref_vec = ma.ref_vec;
                let section = ma.section;
                let density = ma.density;
                let releases = ma.releases;
                let section_id = ma.section_id;
                let material_id = ma.material_id;
                // Delete both original members and the shared node.
                let _ = candidate.delete_member(mid_a);
                let _ = candidate.delete_member(mid_b);
                let _ = candidate.delete_node(shared);
                // Create the merged member.
                if let Ok(new_mid) = candidate.add_member(outer_a, outer_b) {
                    merged += 1;
                    let _ = candidate.set_member_ref_vec(new_mid, ref_vec);
                    let _ = candidate.set_member_density(new_mid, density);
                    let _ = candidate.set_member_releases(new_mid, releases);
                    let _ = candidate.set_member_section(
                        new_mid,
                        section.E(),
                        section.G(),
                        section.area(),
                        section.iy(),
                        section.iz(),
                        section.j(),
                    );
                    if let Some(sid) = section_id {
                        let _ = candidate.assign_section(new_mid, sid);
                    }
                    if let Some(mid) = material_id {
                        let _ = candidate.assign_material(new_mid, mid);
                    }
                }
                break;
            }
        }
        if merged > 0 {
            self.commit_edit(candidate, format!("Merge {merged} member(s)"));
            self.messages
                .push(AppMessage::info(format!("Merged {merged} collinear member(s)")));
        } else {
            self.messages
                .push(AppMessage::info("No collinear members found to merge"));
        }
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
                    .and_then(|m| m.node(id))
                    .map(|n| (n.x, n.y, n.z))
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
            SelectionState::None => {}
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
            SelectionState::Node(id) => self.apply_node_edit(id, qe.x, qe.y, qe.z),
            SelectionState::Member(id) => {
                self.apply_member_connectivity_from_strings(id, &qe.node_i, &qe.node_j);
                self.apply_member_edit(id);
            }
            SelectionState::None => {}
        }
    }

    // ── Phase B1: Boundary quick-add popups ─────────────────────────────

    /// Screen anchor for a menu / palette-opened popup: the pointer position
    /// when the cursor is available, else the centre of the screen.
    fn popup_anchor(ctx: &egui::Context) -> egui::Pos2 {
        ctx.input(|i| i.pointer.interact_pos())
            .unwrap_or_else(|| ctx.screen_rect().center())
    }

    /// Open the Support popup for the primary selected node.
    /// Open the Support popup for the selected node.
    ///
    /// When nothing suitable is selected the **first node** is selected and
    /// used, so the Boundary menu always works — the greyed-out entry is
    /// gone.  A model with no nodes at all pushes an explanatory message.
    pub(crate) fn open_support_popup(&mut self, ctx: &egui::Context) {
        let Some(id) = self.primary_or_first_node() else {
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

    /// Open the Node Load popup for the selected node (or the first node when
    /// nothing is selected), prefilled with the node's existing load.
    pub(crate) fn open_nodal_load_popup(&mut self, ctx: &egui::Context) {
        let Some(id) = self.primary_or_first_node() else {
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

    /// Open the Mem Load popup for the selected member (or the first member
    /// when nothing is selected), prefilled with the existing uniform load.
    pub(crate) fn open_member_load_popup(&mut self, ctx: &egui::Context) {
        let Some(id) = self.primary_or_first_member() else {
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

    /// Open the elastic-link (spring) popup between two selected nodes.
    ///
    /// The first two selected nodes become the link's endpoints; when fewer
    /// than two nodes are selected the model's first two are used.  Needs at
    /// least two nodes.
    pub(crate) fn open_elastic_link_popup(&mut self, ctx: &egui::Context) {
        let selected: Vec<NodeId> = self.selected.nodes().to_vec();
        let endpoints = if selected.len() >= 2 {
            Some((selected[0], selected[1]))
        } else {
            self.project.model.as_ref().and_then(|m| {
                let ids: Vec<NodeId> = m.nodes().iter().map(|n| n.id).take(2).collect();
                (ids.len() == 2).then_some((ids[0], ids[1]))
            })
        };
        let Some((node_i, node_j)) = endpoints else {
            self.messages.push(AppMessage::error(
                "Need at least two nodes to add an elastic link",
            ));
            return;
        };
        self.boundary_popup = Some(BoundaryPopup::ElasticLink {
            node_i,
            node_j,
            anchor: Self::popup_anchor(ctx),
            stiffness: SpringStiffness::axial(1.0e6),
            ref_vec: [0.0, 0.0, 1.0],
            error: None,
        });
    }

    /// Open the rigid-link (master–slave) popup between two selected nodes.
    ///
    /// The first two selected nodes become the link's endpoints (first =
    /// master, second = slave); when fewer than two nodes are selected the
    /// model's first two are used.  Needs at least two nodes.
    pub(crate) fn open_rigid_link_popup(&mut self, ctx: &egui::Context) {
        let selected: Vec<NodeId> = self.selected.nodes().to_vec();
        let endpoints = if selected.len() >= 2 {
            Some((selected[0], selected[1]))
        } else {
            self.project.model.as_ref().and_then(|m| {
                let ids: Vec<NodeId> = m.nodes().iter().map(|n| n.id).take(2).collect();
                (ids.len() == 2).then_some((ids[0], ids[1]))
            })
        };
        let Some((master, slave)) = endpoints else {
            self.messages.push(AppMessage::error(
                "Need at least two nodes to add a rigid link",
            ));
            return;
        };
        self.boundary_popup = Some(BoundaryPopup::RigidLink {
            master,
            slave,
            anchor: Self::popup_anchor(ctx),
            error: None,
        });
    }

    /// selected on the way, so the popup, the inspector and the viewport all
    /// agree on the target).  `None` when the model has no nodes at all.
    fn primary_or_first_node(&mut self) -> Option<NodeId> {
        if let Some(id) = self.selected.primary().node_id() {
            return Some(id);
        }
        let id = self.project.model.as_ref()?.nodes().first()?.id;
        self.select_only(SelectionState::Node(id));
        Some(id)
    }

    /// The primary selection's member, else the model's first member (ditto).
    fn primary_or_first_member(&mut self) -> Option<MemberId> {
        if let Some(id) = self.selected.primary().member_id() {
            return Some(id);
        }
        let id = self.project.model.as_ref()?.members().first()?.id;
        self.select_only(SelectionState::Member(id));
        Some(id)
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
                        format!("Clear support N{}", id.0)
                    } else {
                        format!("Support N{}", id.0)
                    };
                    self.commit_edit(candidate, label);
                    let msg = if spec.is_free() {
                        format!("Cleared support at node N{}", id.0)
                    } else {
                        format!("Applied {} support at node N{}", spec.label(), id.0)
                    };
                    self.messages.push(AppMessage::info(msg));
                } else {
                    self.messages.push(AppMessage::info("No changes to apply."));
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
                        format!("Clear load N{}", id.0)
                    } else {
                        format!("Load N{}", id.0)
                    };
                    self.commit_edit(candidate, label);
                    let msg = if load.is_zero() {
                        format!("Cleared load at node N{}", id.0)
                    } else {
                        format!("Applied nodal load at node N{}", id.0)
                    };
                    self.messages.push(AppMessage::info(msg));
                } else {
                    self.messages.push(AppMessage::info("No changes to apply."));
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
            self.commit_edit(candidate, format!("Member load M{}", id.0));
            self.messages.push(AppMessage::info(format!(
                "Applied member load to M{}",
                id.0
            )));
        } else {
            self.messages.push(AppMessage::info("No changes to apply."));
        }
        Ok(())
    }

    /// Apply the elastic-link popup: add the spring through the model's
    /// `add_spring` setter and the shared edit/undo path.
    ///
    /// Returns `Err(message)` when the edit is rejected (missing node, bad
    /// stiffness, …) so the popup can surface it.
    pub(crate) fn apply_elastic_link_quick(
        &mut self,
        node_i: NodeId,
        node_j: NodeId,
        stiffness: SpringStiffness,
        ref_vec: [f64; 3],
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let mut candidate = model.clone();
        match candidate.add_spring(node_i, node_j, stiffness, ref_vec) {
            Ok(id) => {
                self.commit_edit(
                    candidate,
                    format!("Elastic link N{}\u{2013}N{}", node_i.0, node_j.0),
                );
                self.messages.push(AppMessage::info(format!(
                    "Added elastic link L{} between N{} and N{}",
                    id.0, node_i.0, node_j.0
                )));
                Ok(())
            }
            Err(e) => {
                let msg = e.message();
                self.messages.push(AppMessage::error(msg.clone()));
                Err(msg)
            }
        }
    }

    /// Apply the Rigid Link popup: write a rigid master–slave link through the
    /// model's `add_rigid_link` setter and the shared edit/undo path.
    ///
    /// Returns `Err(message)` when the edit is rejected (missing node,
    /// master == slave, …) so the popup can surface it.
    pub(crate) fn apply_rigid_link_quick(
        &mut self,
        master: NodeId,
        slave: NodeId,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let mut candidate = model.clone();
        match candidate.add_rigid_link(master, slave) {
            Ok(id) => {
                self.commit_edit(
                    candidate,
                    format!("Rigid link N{}\u{2192}N{}", master.0, slave.0),
                );
                self.messages.push(AppMessage::info(format!(
                    "Added rigid link R{}: N{}\u{2192}N{}",
                    id.0, master.0, slave.0
                )));
                Ok(())
            }
            Err(e) => {
                let msg = e.message();
                self.messages.push(AppMessage::error(msg.clone()));
                Err(msg)
            }
        }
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
                    self.commit_edit(candidate, format!("Reconnect member M{}", id.0));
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
        // Auto-commit pending edits before switching to a different member,
        // so unsaved changes are not silently discarded.  If the buffer
        // matches the model this is a no-op (revision unchanged).
        if let Some(prev_id) = self.member_edit.member_id
            && prev_id != id
        {
            self.apply_member_edit(prev_id);
        }
        self.reset_member_edit(id);
    }

    /// Reset the edit buffer to the current model values for a member.
    ///
    /// Load values are stored **SI** in the model; the buffer holds them in
    /// the **active display units**, so the fields show what the unit system
    /// promises and the write path converts back.
    pub(crate) fn reset_member_edit(&mut self, id: MemberId) {
        if let Some(model) = &self.project.model
            && let Some(member) = model.members().iter().find(|m| m.id == id)
        {
            let sec = &member.section;
            let load = model.member_uniform_load(id).copied().unwrap_or_default();
            let point_loads = model.member_point_loads_for(id);
            let units = self.units;
            let point_loads: Vec<MemberPointLoad3D> = point_loads
                .into_iter()
                .map(|pl| {
                    MemberPointLoad3D::new(
                        pl.xi,
                        units.force(pl.fx),
                        units.force(pl.fy),
                        units.force(pl.fz),
                    )
                })
                .collect();
            let temp = model.member_temperature(id).copied().unwrap_or_default();
            let trap = model.member_trapezoidal(id).copied().unwrap_or_default();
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
                load_qx: units.force_per_length(load.qx),
                load_qy: units.force_per_length(load.qy),
                load_qz: units.force_per_length(load.qz),
                point_loads,
                temp_delta_t: temp.delta_t,
                temp_grad_y: temp.grad_y,
                temp_grad_z: temp.grad_z,
                trap_qy_i: units.force_per_length(trap.qy_i),
                trap_qy_j: units.force_per_length(trap.qy_j),
                trap_qz_i: units.force_per_length(trap.qz_i),
                trap_qz_j: units.force_per_length(trap.qz_j),
            };
        }
    }

    /// Apply the edit buffer to the model for a member.
    ///
    /// The buffer's load values are in the active display units; they are
    /// converted back to SI before they reach the model.
    pub(crate) fn apply_member_edit(&mut self, id: MemberId) {
        let buf = &self.member_edit;
        let units = self.units;
        let point_loads: Vec<MemberPointLoad3D> = buf
            .point_loads
            .iter()
            .map(|pl| {
                MemberPointLoad3D::new(
                    pl.xi,
                    units.newtons(pl.fx),
                    units.newtons(pl.fy),
                    units.newtons(pl.fz),
                )
            })
            .collect();
        let (e, g, area, iy, iz, j, rv, load, point_loads) = (
            buf.e,
            buf.g,
            buf.area,
            buf.iy,
            buf.iz,
            buf.j,
            [buf.ref_x, buf.ref_y, buf.ref_z],
            MemberUniformLoad3D::new(
                units.newtons_per_metre(buf.load_qx),
                units.newtons_per_metre(buf.load_qy),
                units.newtons_per_metre(buf.load_qz),
            ),
            point_loads,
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

        let temp_load = viewport_poc::edit_model::MemberTemperatureLoad3D::new(
            buf.temp_delta_t,
            buf.temp_grad_y,
            buf.temp_grad_z,
        );
        let temp_result = if temp_load.is_zero() {
            candidate.clear_member_temperature(id)
        } else {
            candidate.set_member_temperature(id, temp_load)
        };
        match temp_result {
            Ok(()) => {}
            Err(e) => {
                self.messages.push(AppMessage::error(e.message()));
                self.reset_member_edit(id);
                return;
            }
        }

        let trap_load = viewport_poc::edit_model::MemberTrapezoidalLoad3D::new(
            units.newtons_per_metre(buf.trap_qy_i),
            units.newtons_per_metre(buf.trap_qy_j),
            units.newtons_per_metre(buf.trap_qz_i),
            units.newtons_per_metre(buf.trap_qz_j),
        );
        let trap_result = if trap_load.is_zero() {
            candidate.clear_member_trapezoidal(id)
        } else {
            candidate.set_member_trapezoidal(id, trap_load)
        };
        match trap_result {
            Ok(()) => {}
            Err(e) => {
                self.messages.push(AppMessage::error(e.message()));
                self.reset_member_edit(id);
                return;
            }
        }

        if candidate.revision() != model.revision() {
            self.commit_edit(candidate, format!("Edit member M{}", id.0));
            self.messages
                .push(AppMessage::info(format!("Applied changes to M{}", id.0)));
        } else {
            self.messages.push(AppMessage::info("No changes to apply."));
        }
    }

    /// Assign a material (E, G and mass density) to a member in **one**
    /// undoable step, leaving the member's section geometry (A, Iy, Iz, J),
    /// reference vector, loads and releases untouched.
    ///
    /// This is the assignment path behind the *Add material property* dialog.
    /// It needs **no new model field**: it reuses the existing public
    /// [`EditModel`] setters — [`set_member_section`](EditModel::set_member_section)
    /// for E/G and [`set_member_density`](EditModel::set_member_density) for ρ —
    /// on a single cloned model committed once, so the whole assignment is
    /// exactly one undo entry.
    pub(crate) fn apply_material_to_member(
        &mut self,
        id: MemberId,
        e: f64,
        g: f64,
        density: f64,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let Some(section) = model.member(id).map(|m| m.section) else {
            return Err(format!("Member M{} not found", id.0));
        };
        let mut candidate = model.clone();
        candidate
            .set_member_section(
                id,
                e,
                g,
                section.area(),
                section.iy(),
                section.iz(),
                section.j(),
            )
            .map_err(|err| err.message())?;
        candidate
            .set_member_density(id, density)
            .map_err(|err| err.message())?;
        if candidate.revision() == model.revision() {
            self.messages.push(AppMessage::info("No changes to apply."));
            return Ok(());
        }
        self.commit_edit(candidate, format!("Material M{}", id.0));
        self.messages.push(AppMessage::info(format!(
            "Material assigned to M{} (E = {:.3} GPa, \u{03c1} = {:.0} kg/m\u{00b3})",
            id.0,
            e * 1e-9,
            density
        )));
        Ok(())
    }

    /// Assign an existing section table entry to one or more members in a
    /// **single undoable commit**.
    ///
    /// Sharing is automatic: every member stores the same [`SectionId`], and a
    /// later [`edit_section_properties`](Self::edit_section_properties) refresh
    /// updates them all in one model mutation.
    pub(crate) fn assign_section_to_members(
        &mut self,
        members: &[MemberId],
        section: SectionId,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let Some(entry) = model.section(section) else {
            return Err(format!("Section S{} not found", section.0));
        };
        let label = format!("Section S{} ({})", section.0, entry.name);
        let mut candidate = model.clone();
        let mut changed = false;
        for &member in members {
            let before = candidate.member(member).and_then(|m| m.section_id);
            candidate
                .assign_section(member, section)
                .map_err(|e| e.message())?;
            if before != Some(section) {
                changed = true;
            }
        }
        if !changed {
            self.messages.push(AppMessage::info("No changes to apply."));
            return Ok(());
        }
        self.commit_edit(candidate, label.clone());
        self.messages.push(AppMessage::info(format!(
            "{label} assigned to {} member(s)",
            members.len()
        )));
        Ok(())
    }

    /// Assign an existing material table entry to one or more members in a
    /// **single undoable commit** (see
    /// [`assign_section_to_members`](Self::assign_section_to_members)).
    pub(crate) fn assign_material_to_members(
        &mut self,
        members: &[MemberId],
        material: MaterialId,
    ) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let Some(entry) = model.material(material) else {
            return Err(format!("Material Mat{} not found", material.0));
        };
        let label = format!("Material Mat{} ({})", material.0, entry.name);
        let mut candidate = model.clone();
        let mut changed = false;
        for &member in members {
            let before = candidate.member(member).and_then(|m| m.material_id);
            candidate
                .assign_material(member, material)
                .map_err(|e| e.message())?;
            if before != Some(material) {
                changed = true;
            }
        }
        if !changed {
            self.messages.push(AppMessage::info("No changes to apply."));
            return Ok(());
        }
        self.commit_edit(candidate, label.clone());
        self.messages.push(AppMessage::info(format!(
            "{label} assigned to {} member(s)",
            members.len()
        )));
        Ok(())
    }

    /// Create a section table entry as **one undoable commit**.
    ///
    /// This is the write path behind the Properties module's **New**
    /// (and, with copied fields, **Duplicate**) action.  The name is trimmed
    /// and must not be empty; the numeric fields are validated by the model
    /// (`add_section`), so there is exactly one validation rule.
    pub(crate) fn create_section_entry(
        &mut self,
        name: &str,
        area: f64,
        iy: f64,
        iz: f64,
        j: f64,
    ) -> Result<SectionId, String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("Section name must not be empty".to_string());
        }
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let mut candidate = model.clone();
        let id = candidate
            .add_section(name, area, iy, iz, j)
            .map_err(|e| e.message())?;
        self.commit_edit(candidate, format!("Add section S{} ({name})", id.0));
        Ok(id)
    }

    /// Create a material table entry as **one undoable commit**.
    pub(crate) fn create_material_entry(
        &mut self,
        name: &str,
        e: f64,
        g: f64,
        rho: f64,
        alpha: f64,
    ) -> Result<MaterialId, String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("Material name must not be empty".to_string());
        }
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let mut candidate = model.clone();
        let id = candidate
            .add_material(name, e, g, rho)
            .map_err(|e| e.message())?;
        if alpha != 0.0 {
            candidate
                .set_material_alpha(id, alpha)
                .map_err(|e| e.message())?;
        }
        self.commit_edit(candidate, format!("Add material Mat{} ({name})", id.0));
        Ok(id)
    }

    /// Edit a section table entry (name and/or properties) so that **every**
    /// referencing member refreshes in the same model clone — exactly one
    /// undo step.  Returns the number of referencing members.
    ///
    /// The UI path uses this and never writes a table field directly.
    pub(crate) fn edit_section_properties(
        &mut self,
        section: SectionId,
        name: &str,
        area: f64,
        iy: f64,
        iz: f64,
        j: f64,
    ) -> Result<usize, String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("Section name must not be empty".to_string());
        }
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let affected = model
            .members()
            .iter()
            .filter(|member| member.section_id == Some(section))
            .count();
        let mut candidate = model.clone();
        candidate
            .rename_section(section, name)
            .map_err(|e| e.message())?;
        candidate
            .set_section_properties(section, area, iy, iz, j)
            .map_err(|e| e.message())?;
        if candidate.revision() == model.revision() {
            self.messages.push(AppMessage::info("No changes to apply."));
            return Ok(affected);
        }
        self.commit_edit(candidate, format!("Edit section S{}", section.0));
        Ok(affected)
    }

    /// Edit a material table entry (name and/or properties): all referencing
    /// members refresh in the same model clone, so this is exactly one undo
    /// step.  Returns the number of referencing members.
    pub(crate) fn edit_material_properties(
        &mut self,
        material: MaterialId,
        name: &str,
        e: f64,
        g: f64,
        rho: f64,
        alpha: f64,
    ) -> Result<usize, String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("Material name must not be empty".to_string());
        }
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let affected = model
            .members()
            .iter()
            .filter(|member| member.material_id == Some(material))
            .count();
        let mut candidate = model.clone();
        candidate
            .rename_material(material, name)
            .map_err(|e| e.message())?;
        candidate
            .set_material_properties(material, e, g, rho)
            .map_err(|e| e.message())?;
        candidate
            .set_material_alpha(material, alpha)
            .map_err(|e| e.message())?;
        if candidate.revision() == model.revision() {
            self.messages.push(AppMessage::info("No changes to apply."));
            return Ok(affected);
        }
        self.commit_edit(candidate, format!("Edit material Mat{}", material.0));
        Ok(affected)
    }

    /// Delete an unreferenced section table entry.
    ///
    /// A referenced entry is refused by the model; the error is returned
    /// **before** any commit, so no undo entry is created and nothing changes.
    pub(crate) fn delete_section_entry(&mut self, section: SectionId) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let mut candidate = model.clone();
        candidate.delete_section(section).map_err(|e| e.message())?;
        self.commit_edit(candidate, format!("Delete section S{}", section.0));
        Ok(())
    }

    /// Delete an unreferenced material table entry (see
    /// [`delete_section_entry`](Self::delete_section_entry)).
    pub(crate) fn delete_material_entry(&mut self, material: MaterialId) -> Result<(), String> {
        let Some(model) = self.project.model.as_ref() else {
            return Err("No model loaded".to_string());
        };
        let mut candidate = model.clone();
        candidate
            .delete_material(material)
            .map_err(|e| e.message())?;
        self.commit_edit(candidate, format!("Delete material Mat{}", material.0));
        Ok(())
    }

    /// Run the FEM analysis and rebuild the viewport scene.
    ///
    /// This is the **only** place the scene is rebuilt from analysis data.
    /// Camera, selection, and display-option changes never call this.
    pub(crate) fn run_solve(&mut self) {
        match self.project.solve() {
            Ok(()) => {
                self.messages.push(AppMessage::info("Analysis complete."));
            }
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Analysis failed: {e}")));
            }
        }
    }

    /// Run a dry-run stability check without storing results.
    ///
    /// Produces a structured [`StabilityReport`] (P12) that classifies the
    /// outcome as Stable / Mechanism / IllConditioned / SetupFailed, so the
    /// UI can use colour coding instead of parsing a free-form string.
    pub(crate) fn check_stability(&mut self) {
        use viewport_poc::model_check::{StabilityReport, StabilityStatus};

        let Some(model) = self.project.model.as_ref() else {
            self.stability_check = Some(StabilityReport::failed(
                StabilityStatus::NoModel,
                0,
                0,
                "",
            ));
            return;
        };
        let fm = match model.to_frame_model() {
            Ok(m) => m,
            Err(e) => {
                self.stability_check = Some(StabilityReport::failed(
                    StabilityStatus::SetupFailed,
                    model.nodes().len(),
                    model.members().len(),
                    e.message(),
                ));
                return;
            }
        };
        let n_nodes = fm.n_nodes();
        let n_members = fm.n_members();
        match structural_analysis::FrameSolver3D::from_model(&fm) {
            Ok(solver) => match solver.solve() {
                Ok(_) => {
                    self.stability_check = Some(StabilityReport::stable(n_nodes, n_members));
                }
                Err(e) => {
                    let (status, detail) = classify_fem_error(&e);
                    self.stability_check = Some(StabilityReport::failed(
                        status,
                        n_nodes,
                        n_members,
                        detail,
                    ));
                }
            },
            Err(e) => {
                self.stability_check = Some(StabilityReport::failed(
                    StabilityStatus::SetupFailed,
                    n_nodes,
                    n_members,
                    format!("{e}"),
                ));
            }
        }
    }

    /// Generate auto lateral loads (seismic or wind) and apply them as nodal
    /// loads to the active load case.
    ///
    /// Story forces are computed from the [`LateralLoadState`] parameters and
    /// distributed equally among all nodes whose z-coordinate matches the story
    /// height (within 0.01 m tolerance).  The forces are **added** to any
    /// existing nodal loads on those nodes.
    pub(crate) fn apply_lateral_loads(&mut self) {
        let Some(model) = self.project.model.clone() else {
            self.messages
                .push(AppMessage::warning("No model loaded.".to_string()));
            return;
        };
        let state = self.lateral_load.clone();
        let state = &state;
        if state.stories.is_empty() {
            self.messages
                .push(AppMessage::warning("No stories defined.".to_string()));
            return;
        }

        // Compute story forces.
        let forces: Vec<f64> = if state.seismic {
            let stories: Vec<structural_analysis::Story> = state
                .stories
                .iter()
                .filter_map(|(h, w)| structural_analysis::Story::new(*h, *w).ok())
                .collect();
            if stories.is_empty() {
                self.messages
                    .push(AppMessage::warning("Invalid story parameters.".to_string()));
                return;
            }
            let code = if state.use_gb_code {
                structural_analysis::SeismicCode::Gb50011 {
                    alpha1: state.alpha1,
                }
            } else {
                structural_analysis::SeismicCode::Asce7 {
                    sds: state.sds,
                    sd1: if state.sd1 > 0.0 {
                        Some(state.sd1)
                    } else {
                        None
                    },
                }
            };
            let seismic = structural_analysis::SeismicLoad::new(
                stories,
                state.period,
                state.importance_factor,
                state.response_modification,
                code,
            );
            if let Err(e) = seismic.validate() {
                self.messages
                    .push(AppMessage::warning(format!("Seismic parameter error: {e}")));
                return;
            }
            seismic.story_forces()
        } else {
            let wind_stories: Vec<structural_analysis::WindStory> = state
                .stories
                .iter()
                .filter_map(|(h, w)| structural_analysis::WindStory::new(*h, *w).ok())
                .collect();
            if wind_stories.is_empty() {
                self.messages.push(AppMessage::warning(
                    "Invalid wind story parameters.".to_string(),
                ));
                return;
            }
            let wind = structural_analysis::WindLoad::new(
                wind_stories,
                state.basic_speed,
                state.air_density,
                state.shape_coefficient,
            );
            if let Err(e) = wind.validate() {
                self.messages
                    .push(AppMessage::warning(format!("Wind parameter error: {e}")));
                return;
            }
            wind.story_forces()
        };

        // Auto-detect story nodes by z-coordinate and apply forces.
        let axis = if state.dir_x {
            structural_analysis::GlobalAxis::X
        } else {
            structural_analysis::GlobalAxis::Y
        };
        let tol = 0.01;
        let mut total_applied = 0.0_f64;
        let mut n_loaded = 0_usize;

        let mut new_model = model;
        if state.create_new_case {
            let kind_label = if state.seismic { "Seismic" } else { "Wind" };
            let dir_label = if state.dir_x { "X" } else { "Y" };
            let case_name = format!("{kind_label} {dir_label}");
            if let Err(e) = new_model.add_load_case(&case_name) {
                self.messages
                    .push(AppMessage::warning(format!("Failed to create load case: {}", e.message())));
                return;
            }
        }
        for ((story_h, _), force) in state.stories.iter().zip(forces.iter()) {
            if force.abs() < 1e-12 {
                continue;
            }
            // Find nodes at this story height.
            let node_ids: Vec<_> = new_model
                .nodes()
                .iter()
                .filter(|n| (n.z - story_h).abs() < tol)
                .map(|n| n.id)
                .collect();
            if node_ids.is_empty() {
                continue;
            }
            let per_node = force / node_ids.len() as f64;
            let (fx, fy, fz) = axis.components(per_node);
            for nid in node_ids {
                let existing = new_model.nodal_load(nid).cloned().unwrap_or_default();
                let combined = NodalLoadSpec::new(
                    existing.fx + fx,
                    existing.fy + fy,
                    existing.fz + fz,
                    existing.mx,
                    existing.my,
                    existing.mz,
                );
                if let Err(e) = new_model.set_nodal_load(nid, combined) {
                    self.messages.push(AppMessage::warning(format!(
                        "Failed to set load: {}",
                        e.message()
                    )));
                    return;
                }
                n_loaded += 1;
            }
            total_applied += force;
        }

        let label = if state.seismic { "seismic" } else { "wind" };
        let action = if state.create_new_case {
            format!("Apply {label} lateral loads (new case)")
        } else {
            format!("Apply {label} lateral loads")
        };
        self.commit_edit(new_model, action);
        self.messages.push(AppMessage::info(format!(
            "Applied {total_applied:.0} N lateral load to {n_loaded} nodes \
             ({} stories, {label} mode).",
            state.stories.len()
        )));
    }

    /// Clear the project to the empty state.
    pub(crate) fn clear_project(&mut self) {
        self.project.clear();
        self.scene = None;
        self.clear_selection();
        self.project_path = None;
        self.saved_fingerprint = None;
        self.history.clear();
        self.messages.push(AppMessage::info("Project cleared."));
    }

    /// `true` if the current model has unsaved changes.
    ///
    /// Dirty state is based on a canonical fingerprint of the engineering
    /// data (nodes, members, supports, loads, ID allocation), NOT on the
    /// runtime revision counter.  This ensures that undoing back to the
    /// saved state correctly reports `dirty = false`.
    pub(crate) fn is_dirty(&self) -> bool {
        self.project
            .model
            .as_ref()
            .is_some_and(|m| self.saved_fingerprint != Some(m.fingerprint()))
    }

    /// Create a new empty model.
    pub(crate) fn do_new(&mut self) {
        self.project.load_model("Untitled".into(), EditModel::new());
        self.rebuild_scene();
        self.clear_selection();
        self.project_path = None;
        self.saved_fingerprint = None;
        self.history.clear();
        self.messages.push(AppMessage::info("Created empty model."));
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
        if self.last_project_path.as_deref() == Some(path) {
            return;
        }
        self.last_project_path = Some(path.to_path_buf());
        self.persist_settings();
    }

    /// The message shown when Open / Save has no path to work with.  It names
    /// the action so the guidance matches the command the user picked.
    fn no_path_message(action: &str) -> String {
        format!(
            "No file path set \u{2014} enter a project file path in the \
             \u{201c}Project file\u{201d} section of the left panel, then choose {action}."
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
                self.project.load_model(name, loaded.model);
                // Restore the Section module's definition, if the file has one
                // (files written before this feature simply won't).
                if let Some(section) = loaded.section {
                    self.section_editor.set_def(section);
                }
                self.rebuild_scene();
                self.clear_selection();
                // Restore the view state *after* the scene exists, so the
                // saved camera wins over the fit-on-load camera.  Missing
                // fields are silence; malformed ones degrade with a warning
                // (the project still opens).
                let apply_warnings = self.apply_project_app(&loaded.app);
                self.project_path = Some(path.clone());
                self.saved_fingerprint = Some(fp);
                self.history.clear();
                self.remember_last_path(&path);
                self.messages.push(AppMessage::info(format!(
                    "Project loaded from {}",
                    path.display()
                )));
                // Surface view-state degradation without aborting the open.
                for warning in loaded.app_warnings.iter().chain(apply_warnings.iter()) {
                    self.messages.push(AppMessage::warning(format!(
                        "Project view state: {warning}"
                    )));
                }
            }
            Err(e) => {
                // Guide the user back to the field so a bad/stale path can be
                // corrected rather than dead-ending.
                self.reveal_project_path();
                self.messages
                    .push(AppMessage::error(format!("Load failed: {e}")));
            }
        }
    }

    /// Apply a loaded v5 `app` payload to the live view state.
    ///
    /// Must run **after** [`rebuild_scene`](Self::rebuild_scene): the scene
    /// rebuild fits the camera, and a saved camera must win over that fit.
    ///
    /// Every field is optional, so a missing payload (v1–v4 and older v5
    /// files) is a silent no-op.  A malformed value is skipped and returned as
    /// a warning; it never aborts the project load.
    ///
    /// `app.dock.height` is intentionally **not** applied: the live panel
    /// height is owned by egui's panel state for the session and is only
    /// seeded at startup, so a mid-session load cannot resize it without a
    /// `Context`.  The value is still written on save for the layout path.
    pub(crate) fn apply_project_app(&mut self, app: &persistence::ProjectAppFileV1) -> Vec<String> {
        let mut warnings = Vec::new();

        if let Some(camera) = &app.camera {
            if camera.is_finite() {
                self.camera = camera.to_camera();
            } else {
                warnings
                    .push("camera contains a non-finite value; kept the fitted view".to_string());
            }
        }

        if let Some(display) = &app.display {
            match display.to_display() {
                Ok(display) => self.display = display,
                Err(detail) => warnings.push(format!(
                    "display settings could not be applied ({detail}); kept the current display"
                )),
            }
        }

        if let Some(name) = &app.module {
            match WorkModule::from_name(name) {
                Some(module) => self.select_module(module),
                None => warnings.push(format!(
                    "unknown work module {name:?}; kept the current module"
                )),
            }
        }

        if let Some(dock) = &app.dock {
            if let Some(collapsed) = dock.collapsed {
                self.bottom_dock_collapsed = collapsed;
            }
            if let Some(tab_idx) = dock.active_tab {
                self.bottom_tab = BottomTab::from_index(tab_idx);
            }
        }

        if !app.saved_views.is_empty() {
            self.saved_views = app
                .saved_views
                .iter()
                .map(persistence::NamedViewFileV1::to_view)
                .collect();
        }

        if let Some(kind) = app.analysis_kind {
            self.project.set_analysis_kind(kind);
        }

        if let Some(backend) = app.solver_backend {
            self.project.set_solver_backend(backend);
        }

        if let Some(four_view) = app.four_view {
            self.four_view = four_view;
        }

        if let Some(lateral) = &app.lateral_load {
            self.lateral_load.seismic = lateral.seismic;
            self.lateral_load.stories = lateral.stories.clone();
            self.lateral_load.period = lateral.period;
            self.lateral_load.importance_factor = lateral.importance_factor;
            self.lateral_load.response_modification = lateral.response_modification;
            self.lateral_load.sds = lateral.sds;
            self.lateral_load.sd1 = lateral.sd1;
            self.lateral_load.alpha1 = lateral.alpha1;
            self.lateral_load.use_gb_code = lateral.use_gb_code;
            self.lateral_load.basic_speed = lateral.basic_speed;
            self.lateral_load.air_density = lateral.air_density;
            self.lateral_load.shape_coefficient = lateral.shape_coefficient;
            self.lateral_load.dir_x = lateral.dir_x;
            self.lateral_load.create_new_case = lateral.create_new_case;
        }

        warnings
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
            self.messages.push(AppMessage::error("No model to save."));
            return false;
        };
        let fp = model.fingerprint();
        // Capture the Section module's current definition alongside the model.
        let section = self.section_editor.def.clone();
        // Build the complete v5 `app` payload from live view state.  The dock
        // tab index is deliberately `None`: the UI has no stable tab index to
        // publish (the `BottomTab` enum owns its order), and inventing one
        // here would couple the file to an implementation detail.
        let app = persistence::ProjectAppFileV1::from_section(Some(&section))
            .with_camera(&self.camera)
            .with_display(&self.display)
            .with_module(self.module.as_name())
            .with_dock(persistence::DockFileV1 {
                active_tab: Some(self.bottom_tab.as_index()),
                height: super::layout::published_dock_height(),
                collapsed: Some(self.bottom_dock_collapsed),
            })
            .with_active_case(model.active_case())
            .with_saved_views(&self.saved_views)
            .with_analysis_kind(self.project.analysis_kind())
            .with_solver_backend(self.project.solver_backend())
            .with_four_view(self.four_view)
            .with_lateral_load(persistence::LateralLoadFileV1 {
                seismic: self.lateral_load.seismic,
                stories: self.lateral_load.stories.clone(),
                period: self.lateral_load.period,
                importance_factor: self.lateral_load.importance_factor,
                response_modification: self.lateral_load.response_modification,
                sds: self.lateral_load.sds,
                sd1: self.lateral_load.sd1,
                alpha1: self.lateral_load.alpha1,
                use_gb_code: self.lateral_load.use_gb_code,
                basic_speed: self.lateral_load.basic_speed,
                air_density: self.lateral_load.air_density,
                shape_coefficient: self.lateral_load.shape_coefficient,
                dir_x: self.lateral_load.dir_x,
                create_new_case: self.lateral_load.create_new_case,
            });
        let result = persistence::save_project_with_app(path, model, &app);
        match result {
            Ok(()) => {
                self.project_path = Some(path.to_path_buf());
                self.saved_fingerprint = Some(fp);
                self.file_path_input = path.to_string_lossy().to_string();
                self.remember_last_path(path);
                self.messages
                    .push(AppMessage::info(format!("Saved to {}", path.display())));
                true
            }
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Save failed: {e}")));
                false
            }
        }
    }

    /// Export a plain-text results report for the currently displayed result.
    ///
    /// The report is generated with
    /// [`frame3d_summary_report`](structural_analysis::frame3d_summary_report)
    /// from the active case / combination result and written to a `.txt` file
    /// chosen in the native **Save** dialog (the typed project path directory
    /// is used as the fallback start directory in headless builds).  A missing
    /// or stale result is reported, never silently ignored.
    pub(crate) fn export_results_report(&mut self) {
        let text = match self.build_results_report() {
            Ok(text) => text,
            Err(msg) => {
                self.messages.push(AppMessage::warning(msg));
                return;
            }
        };

        let start_dir = self.dialog_start_dir();
        let default_name = self.default_report_name();
        let path = match pick_report_file(start_dir.as_deref(), default_name.as_deref()) {
            DialogOutcome::Picked(path) => Some(path),
            DialogOutcome::Cancelled => return,
            DialogOutcome::Unavailable => self.default_report_path(),
        };
        let Some(path) = path else {
            self.reveal_project_path();
            self.messages
                .push(AppMessage::warning(Self::no_path_message(
                    "Export Results Report",
                )));
            return;
        };
        self.write_report_to_path(&path, &text);
    }

    /// Build the plain-text results report for the displayed result.
    ///
    /// Returns the report text, or a user-facing reason why it cannot be
    /// produced (no current result / model).
    pub(crate) fn build_results_report(&self) -> Result<String, String> {
        let result = self
            .project
            .analysis_result()
            .ok_or("No current analysis result to export \u{2014} run the analysis first.")?;
        let edit = self
            .project
            .model
            .as_ref()
            .ok_or("No model loaded to report on.")?;
        let frame_model = edit.to_frame_model().map_err(|e| e.message())?;
        let source = self
            .project
            .active_result_source()
            .unwrap_or(structural_analysis::LoadSource::ModelLoads);
        let text = frame3d_summary_report(&frame_model, result, &source)
            .map_err(|e| format!("Report generation failed: {e}"))?;
        Ok(text)
    }

    /// Write a report `text` to `path` and report the outcome in Messages.
    pub(crate) fn write_report_to_path(&mut self, path: &std::path::Path, text: &str) {
        match write_text_report(path, text) {
            Ok(()) => self.messages.push(AppMessage::info(format!(
                "Saved report to {}",
                path.display()
            ))),
            Err(e) => self
                .messages
                .push(AppMessage::error(format!("Report export failed: {e}"))),
        }
    }

    /// Export a self-contained HTML results report for the currently displayed
    /// result.  The report includes model summary, displacement/reaction
    /// extrema and a per-node displacement table, styled with inline CSS.
    pub(crate) fn export_html_report(&mut self) {
        let html = match self.build_html_report() {
            Ok(html) => html,
            Err(msg) => {
                self.messages.push(AppMessage::warning(msg));
                return;
            }
        };

        let start_dir = self.dialog_start_dir();
        let default_name = self.default_html_report_name();
        let path = match pick_html_report_file(start_dir.as_deref(), default_name.as_deref()) {
            DialogOutcome::Picked(path) => Some(path),
            DialogOutcome::Cancelled => return,
            DialogOutcome::Unavailable => self.default_html_report_path(),
        };
        let Some(path) = path else {
            self.reveal_project_path();
            self.messages
                .push(AppMessage::warning(Self::no_path_message(
                    "Export HTML Report",
                )));
            return;
        };
        self.write_report_to_path(&path, &html);
    }

    /// Build the HTML results report for the displayed result.
    pub(crate) fn build_html_report(&self) -> Result<String, String> {
        let result = self
            .project
            .analysis_result()
            .ok_or("No current analysis result to export \u{2014} run the analysis first.")?;
        let edit = self
            .project
            .model
            .as_ref()
            .ok_or("No model loaded to report on.")?;
        let source = self
            .project
            .active_result_source()
            .unwrap_or(structural_analysis::LoadSource::ModelLoads);
        let project_name = &self.project.name;

        let n_nodes = edit.nodes().len();
        let n_members = edit.members().len();
        let n_cases = edit.load_cases().len();
        let n_combos = edit.combinations().len();

        // Displacement / reaction extrema.
        let mut max_u = 0.0_f64;
        let mut max_r = 0.0_f64;
        for node in 0..n_nodes {
            for dof in structural_analysis::Dof3D::ALL {
                let u = result.displacement(node, dof).unwrap_or(0.0);
                let r = result.reaction(node, dof).unwrap_or(0.0);
                if u.abs() > max_u {
                    max_u = u.abs();
                }
                if r.abs() > max_r {
                    max_r = r.abs();
                }
            }
        }

        // Per-node displacement rows.
        let mut node_rows = String::new();
        for (i, n) in edit.nodes().iter().enumerate() {
            let ux = result
                .displacement(i, structural_analysis::Dof3D::Ux)
                .unwrap_or(0.0);
            let uy = result
                .displacement(i, structural_analysis::Dof3D::Uy)
                .unwrap_or(0.0);
            let uz = result
                .displacement(i, structural_analysis::Dof3D::Uz)
                .unwrap_or(0.0);
            let rx = result
                .displacement(i, structural_analysis::Dof3D::Rx)
                .unwrap_or(0.0);
            let ry = result
                .displacement(i, structural_analysis::Dof3D::Ry)
                .unwrap_or(0.0);
            let rz = result
                .displacement(i, structural_analysis::Dof3D::Rz)
                .unwrap_or(0.0);
            node_rows.push_str(&format!(
                "<tr><td>{}</td><td>{:.3}</td><td>{:.3}</td><td>{:.3}</td>\
                 <td>{:.4e}</td><td>{:.4e}</td><td>{:.4e}</td></tr>\n",
                i + 1,
                n.x,
                n.y,
                n.z,
                ux,
                uy,
                uz
            ));
            let _ = (rx, ry, rz);
        }

        // Per-member end-force rows (local: [N, Vy, Vz, T, My, Mz] at each end).
        let mut member_rows = String::new();
        for mi in 0..n_members {
            let ef = result.member_end_forces(mi).unwrap_or(&[0.0; 12]);
            member_rows.push_str(&format!(
                "<tr><td>{}</td>\
                 <td>{:.3e}</td><td>{:.3e}</td><td>{:.3e}</td>\
                 <td>{:.3e}</td><td>{:.3e}</td><td>{:.3e}</td></tr>\n",
                mi + 1,
                ef[0],
                ef[1],
                ef[2],
                ef[3],
                ef[4],
                ef[5]
            ));
        }

        let html = format!(
            "<!DOCTYPE html>\n\
             <html lang=\"en\">\n\
             <head>\n\
             <meta charset=\"utf-8\">\n\
             <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n\
             <title>{project_name} — Analysis Report</title>\n\
             <style>\n\
             body {{ font-family: system-ui, sans-serif; margin: 2rem; color: #222; }}\n\
             h1 {{ border-bottom: 2px solid #333; padding-bottom: .3rem; }}\n\
             h2 {{ color: #444; margin-top: 1.5rem; }}\n\
             table {{ border-collapse: collapse; width: 100%; margin: .5rem 0; }}\n\
             th, td {{ border: 1px solid #ddd; padding: .3rem .5rem; text-align: right; }}\n\
             th {{ background: #f5f5f5; }}\n\
             tr:nth-child(even) {{ background: #fafafa; }}\n\
             .summary {{ display: grid; grid-template-columns: auto auto; gap: .3rem 1rem; }}\n\
             .summary dt {{ font-weight: bold; }}\n\
             </style>\n\
             </head>\n\
             <body>\n\
             <h1>Structural Analysis Report</h1>\n\
             <dl class=\"summary\">\n\
             <dt>Project</dt><dd>{project_name}</dd>\n\
             <dt>Load source</dt><dd>{source}</dd>\n\
             <dt>Nodes</dt><dd>{n_nodes}</dd>\n\
             <dt>Members</dt><dd>{n_members}</dd>\n\
             <dt>Load cases</dt><dd>{n_cases}</dd>\n\
             <dt>Combinations</dt><dd>{n_combos}</dd>\n\
             <dt>Max |displacement|</dt><dd>{max_u:.4e} m</dd>\n\
             <dt>Max |reaction|</dt><dd>{max_r:.4e} N</dd>\n\
             </dl>\n\
             <h2>Nodal Displacements</h2>\n\
             <table>\n\
             <thead><tr><th>#</th><th>x (m)</th><th>y (m)</th><th>z (m)</th>\
             <th>ux (m)</th><th>uy (m)</th><th>uz (m)</th></tr></thead>\n\
             <tbody>\n\
             {node_rows}\n\
             </tbody>\n\
             </table>\n\
             <h2>Member End Forces (start node)</h2>\n\
             <table>\n\
             <thead><tr><th>#</th><th>N (N)</th><th>Vy (N)</th><th>Vz (N)</th>\
             <th>T (N·m)</th><th>My (N·m)</th><th>Mz (N·m)</th></tr></thead>\n\
             <tbody>\n\
             {member_rows}\n\
             </tbody>\n\
             </table>\n\
             </body>\n\
             </html>\n"
        );
        Ok(html)
    }

    /// Default file name for the HTML report: `<project>.report.html`.
    fn default_html_report_name(&self) -> Option<String> {
        let stem = self
            .project_path
            .as_ref()
            .and_then(|p| p.file_stem().map(|s| s.to_string_lossy().into_owned()))
            .unwrap_or_else(|| {
                let name = self.project.name.trim();
                if name.is_empty() {
                    "project".to_string()
                } else {
                    name.to_string()
                }
            });
        Some(format!("{stem}.report.html"))
    }

    /// Headless fallback destination for the HTML report.
    fn default_html_report_path(&self) -> Option<std::path::PathBuf> {
        self.known_project_path().map(|p| {
            let name = p
                .file_stem()
                .map(|s| format!("{}.report.html", s.to_string_lossy()))
                .unwrap_or_else(|| "report.html".to_string());
            p.with_file_name(name)
        })
    }

    /// Export the displayed analysis result as a PDF file (P34).
    pub(crate) fn export_pdf_report(&mut self) {
        let pdf_bytes = match self.build_pdf_report() {
            Ok(bytes) => bytes,
            Err(msg) => {
                self.messages.push(AppMessage::warning(msg));
                return;
            }
        };
        let start_dir = self.dialog_start_dir();
        let default_name = self.default_pdf_report_name();
        let path = match pick_pdf_file(start_dir.as_deref(), default_name.as_deref()) {
            DialogOutcome::Picked(path) => Some(path),
            DialogOutcome::Cancelled => return,
            DialogOutcome::Unavailable => self.default_pdf_report_path(),
        };
        let Some(path) = path else {
            self.reveal_project_path();
            self.messages
                .push(AppMessage::warning(Self::no_path_message(
                    "Export PDF Report",
                )));
            return;
        };
        match std::fs::write(&path, &pdf_bytes) {
            Ok(()) => self.messages.push(AppMessage::info(format!(
                "Saved PDF report to {}",
                path.display()
            ))),
            Err(e) => self
                .messages
                .push(AppMessage::error(format!("PDF export failed: {e}"))),
        }
    }

    /// Import an IFC STEP file into the model (P35).
    pub(crate) fn import_ifc_file(&mut self) {
        let start_dir = self.dialog_start_dir();
        let path = match pick_ifc_open(start_dir.as_deref()) {
            DialogOutcome::Picked(path) => path,
            DialogOutcome::Cancelled => return,
            DialogOutcome::Unavailable => return,
        };
        let text = match std::fs::read_to_string(&path) {
            Ok(s) => s,
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Failed to read IFC file: {e}")));
                return;
            }
        };
        match super::ifc::import_ifc(&text) {
            Ok(model) => {
                let name = path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("IFC import")
                    .to_string();
                self.project.load_model(name, model);
                self.messages
                    .push(AppMessage::info(format!("Imported IFC from {}", path.display())));
                self.project_path = None;
                self.saved_fingerprint = None;
                self.history.clear();
                self.rebuild_scene();
                self.run_solve();
            }
            Err(e) => self
                .messages
                .push(AppMessage::error(format!("IFC import failed: {e}"))),
        }
    }

    /// Export the current model to an IFC STEP file (P35).
    pub(crate) fn export_ifc_file(&mut self) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::warning("No model loaded to export"));
            return;
        };
        let ifc_text = super::ifc::export_ifc(model);
        let start_dir = self.dialog_start_dir();
        let default_name = self.default_ifc_name();
        let path = match pick_ifc_save(start_dir.as_deref(), default_name.as_deref()) {
            DialogOutcome::Picked(path) => Some(path),
            DialogOutcome::Cancelled => return,
            DialogOutcome::Unavailable => self.default_ifc_path(),
        };
        let Some(path) = path else {
            self.reveal_project_path();
            self.messages
                .push(AppMessage::warning(Self::no_path_message("Export IFC")));
            return;
        };
        match std::fs::write(&path, ifc_text.as_bytes()) {
            Ok(()) => self.messages.push(AppMessage::info(format!(
                "Saved IFC file to {}",
                path.display()
            ))),
            Err(e) => self
                .messages
                .push(AppMessage::error(format!("IFC export failed: {e}"))),
        }
    }

    /// Default IFC export file name.
    fn default_ifc_name(&self) -> Option<String> {
        Some(format!("{}.ifc", self.project.name))
    }

    /// Fallback IFC export path when native dialogs are unavailable.
    fn default_ifc_path(&self) -> Option<std::path::PathBuf> {
        self.known_project_path().map(|p| {
            let name = p
                .file_stem()
                .map(|s| format!("{}.ifc", s.to_string_lossy()))
                .unwrap_or_else(|| "export.ifc".to_string());
            p.with_file_name(name)
        })
    }

    /// Build the PDF results report for the displayed result (P34).
    pub(crate) fn build_pdf_report(&self) -> Result<Vec<u8>, String> {
        let result = self
            .project
            .analysis_result()
            .ok_or("No current analysis result to export \u{2014} run the analysis first.")?;
        let edit = self
            .project
            .model
            .as_ref()
            .ok_or("No model loaded to report on.")?;
        let source = self
            .project
            .active_result_source()
            .unwrap_or(structural_analysis::LoadSource::ModelLoads);
        let project_name = &self.project.name;

        let n_nodes = edit.nodes().len();
        let n_members = edit.members().len();
        let n_cases = edit.load_cases().len();
        let n_combos = edit.combinations().len();

        let mut max_u = 0.0_f64;
        let mut max_r = 0.0_f64;
        for node in 0..n_nodes {
            for dof in structural_analysis::Dof3D::ALL {
                let u = result.displacement(node, dof).unwrap_or(0.0);
                let r = result.reaction(node, dof).unwrap_or(0.0);
                if u.abs() > max_u {
                    max_u = u.abs();
                }
                if r.abs() > max_r {
                    max_r = r.abs();
                }
            }
        }

        let mut b = super::pdf::PdfBuilder::new();
        b.title("Structural Analysis Report");
        b.rule();
        b.gap();
        b.text(&format!("Project:       {}", project_name));
        b.text(&format!("Load source:   {}", source));
        b.text(&format!("Nodes:         {}", n_nodes));
        b.text(&format!("Members:       {}", n_members));
        b.text(&format!("Load cases:    {}", n_cases));
        b.text(&format!("Combinations:  {}", n_combos));
        b.text(&format!("Max |disp|:    {:.4e} m", max_u));
        b.text(&format!("Max |react|:   {:.4e} N", max_r));
        b.gap();

        b.heading("Nodal Displacements");
        b.text("  #    x(m)      y(m)      z(m)      ux(m)       uy(m)       uz(m)");
        for (i, n) in edit.nodes().iter().enumerate() {
            let ux = result
                .displacement(i, structural_analysis::Dof3D::Ux)
                .unwrap_or(0.0);
            let uy = result
                .displacement(i, structural_analysis::Dof3D::Uy)
                .unwrap_or(0.0);
            let uz = result
                .displacement(i, structural_analysis::Dof3D::Uz)
                .unwrap_or(0.0);
            b.text(&format!(
                "  {:<4} {:>8.3}  {:>8.3}  {:>8.3}  {:>10.4e}  {:>10.4e}  {:>10.4e}",
                i + 1,
                n.x,
                n.y,
                n.z,
                ux,
                uy,
                uz,
            ));
        }
        b.gap();

        b.heading("Member End Forces (start node)");
        b.text("  #    N(N)       Vy(N)      Vz(N)      T(N.m)     My(N.m)    Mz(N.m)");
        for mi in 0..n_members {
            let ef = result.member_end_forces(mi).unwrap_or(&[0.0; 12]);
            b.text(&format!(
                "  {:<4} {:>10.3e}  {:>10.3e}  {:>10.3e}  {:>10.3e}  {:>10.3e}  {:>10.3e}",
                mi + 1, ef[0], ef[1], ef[2], ef[3], ef[4], ef[5],
            ));
        }

        Ok(b.build())
    }

    /// Default file name for the PDF report: `<project>.report.pdf`.
    fn default_pdf_report_name(&self) -> Option<String> {
        let stem = self
            .project_path
            .as_ref()
            .and_then(|p| p.file_stem().map(|s| s.to_string_lossy().into_owned()))
            .unwrap_or_else(|| {
                let name = self.project.name.trim();
                if name.is_empty() {
                    "project".to_string()
                } else {
                    name.to_string()
                }
            });
        Some(format!("{stem}.report.pdf"))
    }

    /// Headless fallback destination for the PDF report.
    fn default_pdf_report_path(&self) -> Option<std::path::PathBuf> {
        self.known_project_path().map(|p| {
            let name = p
                .file_stem()
                .map(|s| format!("{}.report.pdf", s.to_string_lossy()))
                .unwrap_or_else(|| "report.pdf".to_string());
            p.with_file_name(name)
        })
    }

    /// Export the displayed analysis result as a CSV file.
    pub(crate) fn export_results_csv(&mut self) {
        let csv = match self.build_results_csv() {
            Ok(text) => text,
            Err(msg) => {
                self.messages.push(AppMessage::warning(msg));
                return;
            }
        };
        let start_dir = self.dialog_start_dir();
        let default_name = self.default_csv_name();
        let path = match pick_csv_file(start_dir.as_deref(), default_name.as_deref()) {
            DialogOutcome::Picked(path) => Some(path),
            DialogOutcome::Cancelled => return,
            DialogOutcome::Unavailable => self.default_csv_path(),
        };
        let Some(path) = path else {
            self.reveal_project_path();
            self.messages
                .push(AppMessage::warning(Self::no_path_message("Export CSV")));
            return;
        };
        match write_text_report(&path, &csv) {
            Ok(()) => self
                .messages
                .push(AppMessage::info(format!("Saved CSV to {}", path.display()))),
            Err(e) => self
                .messages
                .push(AppMessage::error(format!("CSV export failed: {e}"))),
        }
    }

    /// Build the CSV content for the displayed analysis result.
    pub(crate) fn build_results_csv(&self) -> Result<String, String> {
        use structural_analysis::Dof3D;

        let result = self
            .project
            .analysis_result()
            .ok_or("No current analysis result to export \u{2014} run the analysis first.")?;
        let edit = self
            .project
            .model
            .as_ref()
            .ok_or("No model loaded to export.")?;

        let mut csv = String::new();

        csv.push_str("# Node displacements\n");
        csv.push_str("Node,X,Y,Z,UX,Uy,UZ,RX,RY,RZ\n");
        for (idx, node) in edit.nodes().iter().enumerate() {
            if idx >= result.n_nodes {
                break;
            }
            let disp = |dof: Dof3D| result.displacement(idx, dof).unwrap_or(0.0);
            csv.push_str(&format!(
                "N{},{:.6},{:.6},{:.6},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e}\n",
                node.id.0,
                node.x,
                node.y,
                node.z,
                disp(Dof3D::Ux),
                disp(Dof3D::Uy),
                disp(Dof3D::Uz),
                disp(Dof3D::Rx),
                disp(Dof3D::Ry),
                disp(Dof3D::Rz),
            ));
        }

        csv.push('\n');
        csv.push_str("# Support reactions\n");
        csv.push_str("Node,RX,RY,RZ,MX,MY,MZ\n");
        for (node_id, _support) in edit.supports() {
            let idx = edit.node_index(*node_id);
            let Some(idx) = idx else { continue };
            let react = |dof: Dof3D| result.reaction(idx, dof).unwrap_or(0.0);
            csv.push_str(&format!(
                "N{},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e}\n",
                node_id.0,
                react(Dof3D::Ux),
                react(Dof3D::Uy),
                react(Dof3D::Uz),
                react(Dof3D::Rx),
                react(Dof3D::Ry),
                react(Dof3D::Rz),
            ));
        }

        csv.push('\n');
        csv.push_str("# Member end forces (local: Fx,Fy,Fz,Mx,My,Mz at i-end then j-end)\n");
        csv.push_str("Member,Fxi,Fyi,Fzi,Mxi,Myi,Mzi,Fxj,Fyj,Fzj,Mxj,Myj,Mzj\n");
        for (idx, member) in edit.members().iter().enumerate() {
            if idx >= result.n_members {
                break;
            }
            let forces = match result.member_end_forces(idx) {
                Ok(f) => f,
                Err(_) => continue,
            };
            csv.push_str(&format!(
                "M{},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e}\n",
                member.id.0,
                forces[0], forces[1], forces[2], forces[3], forces[4], forces[5],
                forces[6], forces[7], forces[8], forces[9], forces[10], forces[11],
            ));
        }

        Ok(csv)
    }

    /// Default file name for the CSV export: `<project>.csv`.
    fn default_csv_name(&self) -> Option<String> {
        let stem = self
            .project_path
            .as_ref()
            .and_then(|p| p.file_stem().map(|s| s.to_string_lossy().into_owned()))
            .unwrap_or_else(|| {
                let name = self.project.name.trim();
                if name.is_empty() {
                    "project".to_string()
                } else {
                    name.to_string()
                }
            });
        Some(format!("{stem}.csv"))
    }

    /// Headless fallback destination for the CSV: next to the known project path.
    fn default_csv_path(&self) -> Option<std::path::PathBuf> {
        self.known_project_path().map(|p| {
            let name = p
                .file_stem()
                .map(|s| format!("{}.csv", s.to_string_lossy()))
                .unwrap_or_else(|| "results.csv".to_string());
            p.with_file_name(name)
        })
    }

    /// Run the moving-load envelope analysis and store the result.
    ///
    /// The response is the max nodal displacement magnitude over all nodes.
    pub(crate) fn run_moving_load(&mut self) {
        use structural_analysis::{Axle, Lane, MovingLoad, Vehicle};

        let Some(edit) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::warning("No model loaded"));
            return;
        };
        let mut frame_model = match edit.to_frame_model() {
            Ok(m) => m,
            Err(e) => {
                self.messages.push(AppMessage::error(format!(
                    "Model build failed: {}",
                    e.message()
                )));
                return;
            }
        };
        let lane_members: Vec<usize> = self.moving_load.lane_members.clone();
        if lane_members.is_empty() {
            self.messages
                .push(AppMessage::warning("Select members for the lane first"));
            return;
        }
        let lane = match Lane::from_members(&frame_model, &lane_members) {
            Ok(l) => l,
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Lane build failed: {e}")));
                return;
            }
        };

        // Apply the preset's accompanying uniform load to lane members so it
        // is present in every envelope sample (the model is cloned per sample).
        if let Some(q) = self.moving_load.uniform_load
            && q.abs() > 1e-12
        {
            let dir = self.moving_load.direction;
            for &mi in lane.members() {
                let Some(el) = frame_model.member(mi) else {
                    continue;
                };
                let ni = el.node_i();
                let nj = el.node_j();
                let pi = frame_model.node(ni).map(|n| (n.x(), n.y(), n.z()));
                let pj = frame_model.node(nj).map(|n| (n.x(), n.y(), n.z()));
                let (Some(pi), Some(pj)) = (pi, pj) else {
                    continue;
                };
                let Ok((xh, yh, zh)) = el.local_axes(pi, pj) else {
                    continue;
                };
                let g = [dir[0] * q, dir[1] * q, dir[2] * q];
                let qx = xh[0] * g[0] + xh[1] * g[1] + xh[2] * g[2];
                let qy = yh[0] * g[0] + yh[1] * g[1] + yh[2] * g[2];
                let qz = zh[0] * g[0] + zh[1] * g[1] + zh[2] * g[2];
                if qx.abs() > 1e-15 {
                    let _ = frame_model.add_uniform_axial(mi, qx);
                }
                if qy.abs() > 1e-15 {
                    let _ = frame_model.add_uniform_y(mi, qy);
                }
                if qz.abs() > 1e-15 {
                    let _ = frame_model.add_uniform_z(mi, qz);
                }
            }
        }

        let axles: Vec<Axle> = match self
            .moving_load
            .axles
            .iter()
            .map(|(off, mag)| Axle::new(*off, *mag))
            .collect::<Result<Vec<_>, _>>()
        {
            Ok(a) => a,
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Axle build failed: {e}")));
                return;
            }
        };
        let vehicle = match Vehicle::new(axles) {
            Ok(v) => v,
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Vehicle build failed: {e}")));
                return;
            }
        };
        let moving = match MovingLoad::new(lane, vehicle, self.moving_load.direction) {
            Ok(m) => m,
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Moving load build failed: {e}")));
                return;
            }
        };
        let step = self.moving_load.step;
        let rf = self.moving_load.response_function;
        let response = build_response_closure(rf, lane_members.first().copied());
        let envelope = match moving.envelope(&frame_model, step, response) {
            Ok(e) => e,
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Moving-load solve failed: {e}")));
                return;
            }
        };
        let samples: Vec<(f64, f64)> = envelope
            .samples()
            .iter()
            .map(|s| (s.position, s.value))
            .collect();
        let min_max = envelope.min().and_then(|mn| {
            envelope
                .max()
                .map(|mx| (mn.position, mn.value, mx.position, mx.value))
        });
        self.moving_load.envelope = samples;
        self.moving_load.min_max = min_max;
        if let Some((min_pos, min_val, max_pos, max_val)) = min_max {
            self.messages.push(AppMessage::info(format!(
                "Moving load: max {:.4e} at s = {:.2} m, min {:.4e} at s = {:.2} m ({})",
                max_val, max_pos, min_val, min_pos, rf.label()
            )));
        }
    }

    /// Run an influence line analysis: unit load moving along the lane.
    pub(crate) fn run_influence_line(&mut self) {
        use structural_analysis::{influence_line, Lane};

        let Some(edit) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::warning("No model loaded"));
            return;
        };
        let frame_model = match edit.to_frame_model() {
            Ok(m) => m,
            Err(e) => {
                self.messages.push(AppMessage::error(format!(
                    "Model build failed: {}",
                    e.message()
                )));
                return;
            }
        };
        let lane_members: Vec<usize> = self.moving_load.lane_members.clone();
        if lane_members.is_empty() {
            self.messages
                .push(AppMessage::warning("Select members for the lane first"));
            return;
        }
        let lane = match Lane::from_members(&frame_model, &lane_members) {
            Ok(l) => l,
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Lane build failed: {e}")));
                return;
            }
        };
        let step = self.moving_load.step;
        let direction = self.moving_load.direction;
        let rf = self.moving_load.response_function;
        let response = build_response_closure(rf, lane_members.first().copied());
        let samples = match influence_line(&frame_model, lane, direction, step, response) {
            Ok(s) => s,
            Err(e) => {
                self.messages
                    .push(AppMessage::error(format!("Influence line failed: {e}")));
                return;
            }
        };
        let pts: Vec<(f64, f64)> = samples.iter().map(|s| (s.position, s.value)).collect();
        let min_val = pts.iter().map(|&(_, v)| v).fold(f64::INFINITY, f64::min);
        let max_val = pts.iter().map(|&(_, v)| v).fold(f64::NEG_INFINITY, f64::max);
        let min_pos = pts
            .iter()
            .find(|&&(_, v)| v == min_val)
            .map(|&(p, _)| p)
            .unwrap_or(0.0);
        let max_pos = pts
            .iter()
            .find(|&&(_, v)| v == max_val)
            .map(|&(p, _)| p)
            .unwrap_or(0.0);
        self.moving_load.influence_line = pts;
        self.moving_load.influence_min_max = Some((min_pos, min_val, max_pos, max_val));
        self.messages.push(AppMessage::info(format!(
            "Influence line: max {:.4e} at s = {:.2} m, min {:.4e} at s = {:.2} m ({})",
            max_val, max_pos, min_val, min_pos, rf.label()
        )));
    }

    /// Default file name for the results report: `<project>.report.txt`.
    fn default_report_name(&self) -> Option<String> {
        let stem = self
            .project_path
            .as_ref()
            .and_then(|p| p.file_stem().map(|s| s.to_string_lossy().into_owned()))
            .unwrap_or_else(|| {
                let name = self.project.name.trim();
                if name.is_empty() {
                    "project".to_string()
                } else {
                    name.to_string()
                }
            });
        Some(format!("{stem}.report.txt"))
    }

    /// Headless fallback destination for the report: next to the known project
    /// path, else `None` (the caller then guides the user to set a path).
    fn default_report_path(&self) -> Option<std::path::PathBuf> {
        self.known_project_path().map(|p| {
            let name = p
                .file_stem()
                .map(|s| format!("{}.report.txt", s.to_string_lossy()))
                .unwrap_or_else(|| "report.txt".to_string());
            p.with_file_name(name)
        })
    }

    /// Execute the pending action after the unsaved-changes dialog.
    pub(crate) fn execute_pending(&mut self) {
        match self.pending_action {
            PendingAction::None => {}
            PendingAction::New => self.do_new(),
            PendingAction::Open => self.do_open(),
            PendingAction::Clear => self.clear_project(),
            PendingAction::LoadPreset(preset) => self.load_preset(preset),
        }
        self.pending_action = PendingAction::None;
        self.show_unsaved_dialog = false;
    }

    /// Drop selected IDs that no longer exist in the model (after an edit /
    /// delete / undo), keeping the rest of the selection valid.
    pub(crate) fn validate_selection(&mut self) {
        let retained: Option<SelectionSet> = self.scene.as_ref().map(|scene| {
            let mut set = self.selected.clone();
            set.retain(
                |n| scene.node_index(n).is_some(),
                |m| scene.member_index(m).is_some(),
            );
            set
        });
        match retained {
            Some(set) => self.set_selection(set),
            None => self.clear_selection(),
        }
        // Same for the (view-only) shell selection: a shell that no longer
        // exists in the rebuilt scene is dropped, so the highlight and the
        // property panel can never point at a deleted shell.
        if let Some(scene) = self.scene.as_mut() {
            if let Some(shell) = scene.selected_shell
                && scene.shell_index(shell).is_none()
            {
                scene.set_selected_shell(None);
            }
            if let Some(solid) = scene.selected_solid
                && scene.solid_index(solid).is_none()
            {
                scene.set_selected_solid(None);
            }
        }
    }

    /// Hit-test the mouse position against nodes and members.
    pub(crate) fn pick(&self, mouse: [f64; 2], screen: [f64; 2]) -> SelectionState {
        const THRESH: f64 = 12.0;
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
                if d < THRESH && best_node.is_none_or(|(_, bd)| d < bd) {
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
            if d < THRESH && best_mem.is_none_or(|(_, bd)| d < bd) {
                best_mem = Some((i, d));
            }
        }
        match (best_node, best_mem) {
            (Some((ni, nd)), Some((mi, md))) => {
                if nd < md {
                    SelectionState::Node(scene.node_ids[ni])
                } else {
                    SelectionState::Member(scene.member_ids[mi])
                }
            }
            (Some((ni, _)), None) => SelectionState::Node(scene.node_ids[ni]),
            (None, Some((mi, _))) => SelectionState::Member(scene.member_ids[mi]),
            (None, None) => SelectionState::None,
        }
    }

    /// Add a node from the text inputs, with validation and feedback.
    pub(crate) fn add_node_from_input(&mut self) {
        let x: f64 = match self.new_node_x.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages
                    .push(AppMessage::error("Invalid x coordinate"));
                return;
            }
        };
        let y: f64 = match self.new_node_y.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages
                    .push(AppMessage::error("Invalid y coordinate"));
                return;
            }
        };
        let z: f64 = match self.new_node_z.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages
                    .push(AppMessage::error("Invalid z coordinate"));
                return;
            }
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        // Display units → metres before the model write.
        let (mx, my, mz) = (
            self.units.metres(x),
            self.units.metres(y),
            self.units.metres(z),
        );
        let mut candidate = model.clone();
        match candidate.add_node(mx, my, mz) {
            Ok(id) => {
                self.commit_edit(candidate, format!("Add node N{}", id.0));
                self.messages.push(AppMessage::info(format!(
                    "Added node N{} at ({}, {}, {})",
                    id.0, x, y, z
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
                self.messages.push(AppMessage::error("Invalid node i ID"));
                return;
            }
        };
        let nj: u32 = match self.new_member_j.trim().parse() {
            Ok(v) => v,
            Err(_) => {
                self.messages.push(AppMessage::error("Invalid node j ID"));
                return;
            }
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error("No model loaded"));
            return;
        };
        let mut candidate = model.clone();
        match candidate.add_member(NodeId(ni), NodeId(nj)) {
            Ok(id) => {
                self.commit_edit(candidate, format!("Add member M{}", id.0));
                self.messages.push(AppMessage::info(format!(
                    "Added member M{} (N{} \u{2192} N{})",
                    id.0, ni, nj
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
            // Batch 1: Ctrl+C / Ctrl+V copy / paste.
            if ctx.input(|i| i.key_pressed(egui::Key::C) && i.modifiers.ctrl && !i.modifiers.shift)
            {
                self.copy_selection();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::V) && i.modifiers.ctrl && !i.modifiers.shift)
            {
                self.paste_clipboard([1.0, 0.0, 0.0]);
            }
            // P15: Ctrl+X cut, Ctrl+D duplicate.
            if ctx.input(|i| i.key_pressed(egui::Key::X) && i.modifiers.ctrl && !i.modifiers.shift)
            {
                self.cut_selection();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::D) && i.modifiers.ctrl && !i.modifiers.shift)
            {
                self.duplicate_selection();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Delete)) {
                self.delete_selection();
            }
            // View shortcuts: F = fit, 1..4 = standard views.
            if ctx.input(|i| i.key_pressed(egui::Key::F)) {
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
            // P16: Num5/6/7 for Back/Left/Bottom standard views.
            if ctx.input(|i| i.key_pressed(egui::Key::Num5)) {
                self.set_standard_view(StandardView::Back);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num6)) {
                self.set_standard_view(StandardView::Left);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num7)) {
                self.set_standard_view(StandardView::Bottom);
            }
            // P16: Tab cycles the primary selection through the selected set.
            if ctx.input(|i| i.key_pressed(egui::Key::Tab) && !i.modifiers.ctrl) {
                self.cycle_primary_selection();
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
enum DialogOutcome {
    /// The user chose a path.
    Picked(std::path::PathBuf),
    /// The dialog was shown and dismissed: leave the app state untouched.
    Cancelled,
    /// No native dialog is available in this build / context.
    Unavailable,
}

/// Whether a native dialog may be shown.
///
/// Classify a [`FemError`] from a dry-run solve into a stability status
/// and a human-readable detail string (P12).
///
/// - `SolverError(SingularMatrix)` or `InvalidModel` containing "mechanism"
///   → `Mechanism`
/// - `SolverError(NearSingularMatrix)` → `IllConditioned`
/// - everything else → `SetupFailed`
fn classify_fem_error(
    e: &structural_analysis::FemError,
) -> (viewport_poc::model_check::StabilityStatus, String) {
    use viewport_poc::model_check::StabilityStatus;
    let detail = format!("{e}");
    let lower = detail.to_lowercase();
    if let Some(se) = e.solver_error() {
        match se {
            section_properties::fea::solver::SolverError::SingularMatrix(_) => {
                return (StabilityStatus::Mechanism, detail);
            }
            section_properties::fea::solver::SolverError::NearSingularMatrix(_) => {
                return (StabilityStatus::IllConditioned, detail);
            }
            _ => {}
        }
    }
    if lower.contains("mechanism") || lower.contains("singular") {
        (StabilityStatus::Mechanism, detail)
    } else {
        (StabilityStatus::SetupFailed, detail)
    }
}

/// Test builds never pop a modal (it would block the harness and hang CI), so
/// they deterministically take the fallback path.  The check is a compile-time
/// constant, so the rfd calls below still compile — and are therefore
/// type-checked by `cargo check` — while being skipped at run time.
fn native_dialogs_available() -> bool {
    !cfg!(test)
}

/// Build the shared Open / Save dialog: the `.saproject` filter plus
/// "All files", opening in `start_dir` when one is known.
fn project_dialog(start_dir: Option<&std::path::Path>) -> rfd::FileDialog {
    let mut dialog = rfd::FileDialog::new()
        .add_filter("Section Properties project", &[PROJECT_EXTENSION])
        .add_filter("All files", &["*"]);
    if let Some(dir) = start_dir {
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

/// Show the native **Save** dialog for a results report (a `.txt` file),
/// defaulting to `default_name`.  A chosen path without an extension gets
/// `.txt` appended.
fn pick_report_file(
    start_dir: Option<&std::path::Path>,
    default_name: Option<&str>,
) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    let mut dialog = rfd::FileDialog::new()
        .add_filter("Text report", &["txt"])
        .add_filter("All files", &["*"]);
    if let Some(dir) = start_dir {
        dialog = dialog.set_directory(dir);
    }
    if let Some(name) = default_name {
        dialog = dialog.set_file_name(name);
    }
    match dialog.save_file() {
        Some(mut path) => {
            if path.extension().is_none() {
                path.set_extension("txt");
            }
            DialogOutcome::Picked(path)
        }
        None => DialogOutcome::Cancelled,
    }
}

/// Show the native **Save** dialog for an HTML report (a `.html` file).
fn pick_html_report_file(
    start_dir: Option<&std::path::Path>,
    default_name: Option<&str>,
) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    let mut dialog = rfd::FileDialog::new()
        .add_filter("HTML report", &["html"])
        .add_filter("All files", &["*"]);
    if let Some(dir) = start_dir {
        dialog = dialog.set_directory(dir);
    }
    if let Some(name) = default_name {
        dialog = dialog.set_file_name(name);
    }
    match dialog.save_file() {
        Some(mut path) => {
            if path.extension().is_none() {
                path.set_extension("html");
            }
            DialogOutcome::Picked(path)
        }
        None => DialogOutcome::Cancelled,
    }
}

fn pick_csv_file(start_dir: Option<&std::path::Path>, default_name: Option<&str>) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    let mut dialog = rfd::FileDialog::new()
        .add_filter("CSV", &["csv"])
        .add_filter("All files", &["*"]);
    if let Some(dir) = start_dir {
        dialog = dialog.set_directory(dir);
    }
    if let Some(name) = default_name {
        dialog = dialog.set_file_name(name);
    }
    match dialog.save_file() {
        Some(mut path) => {
            if path.extension().is_none() {
                path.set_extension("csv");
            }
            DialogOutcome::Picked(path)
        }
        None => DialogOutcome::Cancelled,
    }
}

fn pick_pdf_file(start_dir: Option<&std::path::Path>, default_name: Option<&str>) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    let mut dialog = rfd::FileDialog::new()
        .add_filter("PDF report", &["pdf"])
        .add_filter("All files", &["*"]);
    if let Some(dir) = start_dir {
        dialog = dialog.set_directory(dir);
    }
    if let Some(name) = default_name {
        dialog = dialog.set_file_name(name);
    }
    match dialog.save_file() {
        Some(mut path) => {
            if path.extension().is_none() {
                path.set_extension("pdf");
            }
            DialogOutcome::Picked(path)
        }
        None => DialogOutcome::Cancelled,
    }
}

/// Show a native file dialog to pick an IFC file for import (P35).
fn pick_ifc_open(start_dir: Option<&std::path::Path>) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    let mut dialog = rfd::FileDialog::new()
        .add_filter("IFC files", &["ifc"])
        .add_filter("All files", &["*"]);
    if let Some(dir) = start_dir {
        dialog = dialog.set_directory(dir);
    }
    match dialog.pick_file() {
        Some(path) => DialogOutcome::Picked(path),
        None => DialogOutcome::Cancelled,
    }
}

/// Show a native file dialog to pick a save location for an IFC file (P35).
fn pick_ifc_save(start_dir: Option<&std::path::Path>, default_name: Option<&str>) -> DialogOutcome {
    if !native_dialogs_available() {
        return DialogOutcome::Unavailable;
    }
    let mut dialog = rfd::FileDialog::new()
        .add_filter("IFC files", &["ifc"])
        .add_filter("All files", &["*"]);
    if let Some(dir) = start_dir {
        dialog = dialog.set_directory(dir);
    }
    if let Some(name) = default_name {
        dialog = dialog.set_file_name(name);
    }
    match dialog.save_file() {
        Some(mut path) => {
            if path.extension().is_none() {
                path.set_extension("ifc");
            }
            DialogOutcome::Picked(path)
        }
        None => DialogOutcome::Cancelled,
    }
}

/// Show a native file dialog to pick a CSV file for node import.
fn open_csv_dialog() -> Option<std::path::PathBuf> {
    if !native_dialogs_available() {
        return None;
    }
    rfd::FileDialog::new()
        .add_filter("CSV files", &["csv"])
        .add_filter("All files", &["*"])
        .pick_file()
}

/// Build a response-measuring closure for the moving-load envelope / influence line.
///
/// `lane_member_idx` is the 0-based member index used for member-level responses
/// (moment, axial force); it is ignored for nodal responses.
fn build_response_closure(
    rf: crate::ResponseFunction,
    lane_member_idx: Option<usize>,
) -> impl Fn(&structural_analysis::FrameAnalysisResult3D) -> f64 {
    move |result| match rf {
        crate::ResponseFunction::MaxDisplacement => {
            let mut max_disp = 0.0_f64;
            for idx in 0..result.n_nodes {
                let ux = result
                    .displacement(idx, structural_analysis::Dof3D::Ux)
                    .unwrap_or(0.0);
                let uy = result
                    .displacement(idx, structural_analysis::Dof3D::Uy)
                    .unwrap_or(0.0);
                let uz = result
                    .displacement(idx, structural_analysis::Dof3D::Uz)
                    .unwrap_or(0.0);
                let mag = (ux * ux + uy * uy + uz * uz).sqrt();
                if mag > max_disp {
                    max_disp = mag;
                }
            }
            max_disp
        }
        crate::ResponseFunction::MaxDispX => {
            let mut max_val = 0.0_f64;
            for idx in 0..result.n_nodes {
                let v = result
                    .displacement(idx, structural_analysis::Dof3D::Ux)
                    .unwrap_or(0.0)
                    .abs();
                if v > max_val {
                    max_val = v;
                }
            }
            max_val
        }
        crate::ResponseFunction::MaxDispY => {
            let mut max_val = 0.0_f64;
            for idx in 0..result.n_nodes {
                let v = result
                    .displacement(idx, structural_analysis::Dof3D::Uy)
                    .unwrap_or(0.0)
                    .abs();
                if v > max_val {
                    max_val = v;
                }
            }
            max_val
        }
        crate::ResponseFunction::MaxDispZ => {
            let mut max_val = 0.0_f64;
            for idx in 0..result.n_nodes {
                let v = result
                    .displacement(idx, structural_analysis::Dof3D::Uz)
                    .unwrap_or(0.0)
                    .abs();
                if v > max_val {
                    max_val = v;
                }
            }
            max_val
        }
        crate::ResponseFunction::MaxMomentY => {
            lane_member_idx
                .and_then(|mi| result.member_end_forces(mi).ok())
                .map(|f| (f[4] + f[10]) / 2.0)
                .unwrap_or(0.0)
        }
        crate::ResponseFunction::MaxMomentZ => {
            lane_member_idx
                .and_then(|mi| result.member_end_forces(mi).ok())
                .map(|f| (f[5] + f[11]) / 2.0)
                .unwrap_or(0.0)
        }
        crate::ResponseFunction::MaxAxialForce => {
            lane_member_idx
                .and_then(|mi| result.member_end_forces(mi).ok())
                .map(|f| (f[0] + f[6]) / 2.0)
                .unwrap_or(0.0)
        }
    }
}

/// Compute the intersection point of two 3-D segments, if it lies in the
/// interior of both (not at an endpoint).  The segments must be coplanar.
fn segment_intersection_3d(
    a0: [f64; 3],
    a1: [f64; 3],
    b0: [f64; 3],
    b1: [f64; 3],
) -> Option<[f64; 3]> {
    let da = [a1[0] - a0[0], a1[1] - a0[1], a1[2] - a0[2]];
    let db = [b1[0] - b0[0], b1[1] - b0[1], b1[2] - b0[2]];
    let dc = [b0[0] - a0[0], b0[1] - a0[1], b0[2] - a0[2]];
    // Cross product da × db.
    let cross = [
        da[1] * db[2] - da[2] * db[1],
        da[2] * db[0] - da[0] * db[2],
        da[0] * db[1] - da[1] * db[0],
    ];
    let cross_len = cross[0].hypot(cross[1]).hypot(cross[2]);
    if cross_len < 1e-12 {
        return None;
    }
    // Coplanarity check: dc · (da × db) ≈ 0.
    if (dc[0] * cross[0] + dc[1] * cross[1] + dc[2] * cross[2]).abs() > 1e-9 * cross_len {
        return None;
    }
    // Solve a0 + s*da = b0 + t*db  →  s*da - t*db = dc.
    // Use the normal of the plane containing both segments.
    let s = if cross[0].abs() >= cross[1].abs() && cross[0].abs() >= cross[2].abs() {
        (dc[1] * db[2] - dc[2] * db[1]) / cross[0]
    } else if cross[1].abs() >= cross[2].abs() {
        (dc[2] * db[0] - dc[0] * db[2]) / cross[1]
    } else {
        (dc[0] * db[1] - dc[1] * db[0]) / cross[2]
    };
    let t = if da[0].abs() >= da[1].abs() && da[0].abs() >= da[2].abs() {
        (da[0] * s - dc[0]) / db[0]
    } else if da[1].abs() >= da[2].abs() {
        (da[1] * s - dc[1]) / db[1]
    } else if db[2].abs() > 1e-12 {
        (da[2] * s - dc[2]) / db[2]
    } else {
        return None;
    };
    // Must be in the interior of both segments (not at endpoints).
    if s <= 1e-9 || s >= 1.0 - 1e-9 || t <= 1e-9 || t >= 1.0 - 1e-9 {
        return None;
    }
    Some([
        a0[0] + s * da[0],
        a0[1] + s * da[1],
        a0[2] + s * da[2],
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::EditModel;

    /// An app with no model, for the guard paths.
    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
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

    // ── Material assignment (Add material property) ─────────────────────

    /// Assigning a material writes E, G and the mass density in **one**
    /// undoable step, and leaves the member's section geometry untouched.
    #[test]
    fn apply_material_keeps_section_and_sets_e_g_density_in_one_undo() {
        let (mut app, _a, mid) = beam_app();
        let before = app
            .project
            .model
            .as_ref()
            .unwrap()
            .member(mid)
            .unwrap()
            .section;
        let (area, iy, iz) = (before.area(), before.iy(), before.iz());

        app.apply_material_to_member(mid, 68.9e9, 26.0e9, 2700.0)
            .unwrap();
        {
            let m = app.project.model.as_ref().unwrap();
            let sec = m.member(mid).unwrap().section;
            assert!((sec.E() - 68.9e9).abs() < 1.0, "E updated");
            assert!((sec.G() - 26.0e9).abs() < 1.0, "G updated");
            assert_eq!(sec.area(), area, "section area preserved");
            assert_eq!(sec.iy(), iy, "Iy preserved");
            assert_eq!(sec.iz(), iz, "Iz preserved");
            assert_eq!(
                m.member_density(mid),
                Some(2700.0),
                "self-weight density follows the material"
            );
        }
        assert!(app.history.can_undo(), "assignment must be undoable");
        app.do_undo();
        {
            let m = app.project.model.as_ref().unwrap();
            assert!((m.member(mid).unwrap().section.E() - before.E()).abs() < 1e-3);
            assert_eq!(
                m.member_density(mid),
                Some(viewport_poc::edit_model::DEFAULT_DENSITY)
            );
        }
    }

    #[test]
    fn apply_material_requires_a_model() {
        let mut app = empty_app();
        assert!(
            app.apply_material_to_member(MemberId(0), 200e9, 80e9, 7850.0)
                .is_err()
        );
    }

    /// A non-positive density is rejected before anything is committed — the
    /// member keeps its existing material and no undo entry is created.
    #[test]
    fn apply_material_rejects_nonpositive_density_atomically() {
        let (mut app, _a, mid) = beam_app();
        let before_e = app
            .project
            .model
            .as_ref()
            .unwrap()
            .member(mid)
            .unwrap()
            .section
            .E();
        assert!(app.apply_material_to_member(mid, 70e9, 26e9, 0.0).is_err());
        let m = app.project.model.as_ref().unwrap();
        assert!((m.member(mid).unwrap().section.E() - before_e).abs() < 1e-3);
        assert_eq!(
            m.member_density(mid),
            Some(viewport_poc::edit_model::DEFAULT_DENSITY)
        );
        assert!(!app.history.can_undo());
    }

    #[test]
    /// With nothing selected the popup falls back to the model's first node
    /// (and selects it), so the Boundary menu is never greyed out.
    #[test]
    fn open_support_popup_falls_back_to_the_first_node() {
        let ctx = egui::Context::default();
        let (mut app, a, _) = beam_app();
        let b = app.project.model.as_ref().unwrap().nodes()[1].id;
        app.select_only(SelectionState::Node(b));

        app.open_support_popup(&ctx);
        match app.boundary_popup {
            Some(BoundaryPopup::Support { node, .. }) => assert_eq!(node, b),
            _ => panic!("expected a Support popup for the selected node"),
        }

        // Nothing selected → the first node is used (and becomes the selection).
        app.clear_selection();
        app.open_support_popup(&ctx);
        match app.boundary_popup {
            Some(BoundaryPopup::Support { node, .. }) => assert_eq!(node, a),
            _ => panic!("expected a Support popup for the first node"),
        }
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
    }

    /// An empty model pushes a message instead of opening a popup.
    #[test]
    fn open_support_popup_on_an_empty_model_is_a_noop() {
        let ctx = egui::Context::default();
        let mut app = empty_app();
        app.open_support_popup(&ctx);
        assert!(app.boundary_popup.is_none());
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

    // ── P36: Rigid link popup + apply ──────────────────────────────────

    #[test]
    fn open_rigid_link_popup_uses_two_selected_nodes() {
        let ctx = egui::Context::default();
        let (mut app, a, _) = beam_app();
        let b = app.project.model.as_ref().unwrap().nodes()[1].id;
        app.select_only(SelectionState::Node(a));
        app.select_add(SelectionState::Node(b));
        app.open_rigid_link_popup(&ctx);
        match &app.boundary_popup {
            Some(BoundaryPopup::RigidLink { master, slave, .. }) => {
                assert_eq!(*master, a);
                assert_eq!(*slave, b);
            }
            _ => panic!("expected a RigidLink popup"),
        }
    }

    #[test]
    fn open_rigid_link_popup_falls_back_to_first_two_nodes() {
        let ctx = egui::Context::default();
        let (mut app, a, _) = beam_app();
        let b = app.project.model.as_ref().unwrap().nodes()[1].id;
        app.clear_selection();
        app.open_rigid_link_popup(&ctx);
        match &app.boundary_popup {
            Some(BoundaryPopup::RigidLink { master, slave, .. }) => {
                assert_eq!(*master, a);
                assert_eq!(*slave, b);
            }
            _ => panic!("expected a RigidLink popup"),
        }
    }

    #[test]
    fn open_rigid_link_popup_on_empty_model_is_a_noop() {
        let ctx = egui::Context::default();
        let mut app = empty_app();
        app.open_rigid_link_popup(&ctx);
        assert!(app.boundary_popup.is_none());
    }

    #[test]
    fn rigid_link_quick_commits_and_is_undoable() {
        let (mut app, a, _) = beam_app();
        let b = app.project.model.as_ref().unwrap().nodes()[1].id;
        app.apply_rigid_link_quick(a, b).unwrap();
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.rigid_links().len(), 1);
        assert_eq!(model.rigid_links()[0].master, a);
        assert_eq!(model.rigid_links()[0].slave, b);
        assert!(app.history.can_undo(), "edit must be undoable");
        app.do_undo();
        assert!(app.project.model.as_ref().unwrap().rigid_links().is_empty());
    }

    #[test]
    fn rigid_link_quick_rejects_master_equals_slave() {
        let (mut app, a, _) = beam_app();
        let result = app.apply_rigid_link_quick(a, a);
        assert!(result.is_err());
        assert!(app.project.model.as_ref().unwrap().rigid_links().is_empty());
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

    /// A material edit refreshes every linked member and is **one** undo
    /// step for both the table entry and the member caches.
    #[test]
    fn material_edit_is_shared_and_undoes_in_one_step() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let c = model.add_node(2.0, 0.0, 0.0).unwrap();
        let d = model.add_node(3.0, 0.0, 0.0).unwrap();
        let m0 = model.add_member(a, b).unwrap();
        let m1 = model.add_member(b, c).unwrap();
        let m2 = model.add_member(c, d).unwrap();
        let section = model
            .add_section("Shared S", 1.2e-3, 5e-6, 2e-6, 7e-6)
            .unwrap();
        let material = model.add_material("Shared M", 70e9, 27e9, 2700.0).unwrap();
        for member in [m0, m1] {
            model.assign_section(member, section).unwrap();
            model.assign_material(member, material).unwrap();
        }
        let unrelated_e = model.member(m2).unwrap().section.E();

        let mut app = empty_app();
        app.project.load_model("shared".to_string(), model);
        app.rebuild_scene();
        app.history.clear();

        assert_eq!(
            app.edit_material_properties(material, "Shared M", 71e9, 28e9, 2800.0, 0.0)
                .unwrap(),
            2,
            "both linked members are reported"
        );
        {
            let model = app.project.model.as_ref().unwrap();
            assert_eq!(model.material(material).unwrap().e, 71e9);
            for member in [m0, m1] {
                let member = model.member(member).unwrap();
                assert_eq!(member.section.E(), 71e9);
                assert_eq!(member.section.G(), 28e9);
                assert_eq!(member.density, 2800.0);
            }
            assert_eq!(model.member(m2).unwrap().section.E(), unrelated_e);
            assert!(model.members_with_stale_properties().is_empty());
        }
        assert_eq!(app.history.undo_depth(), 1, "one undoable edit");

        app.do_undo();
        {
            let model = app.project.model.as_ref().unwrap();
            assert_eq!(model.material(material).unwrap().e, 70e9);
            for member in [m0, m1] {
                assert_eq!(model.member(member).unwrap().section.E(), 70e9);
            }
            assert_eq!(model.member(m2).unwrap().section.E(), unrelated_e);
            assert!(model.members_with_stale_properties().is_empty());
        }
    }

    /// A section edit refreshes all linked members and undoes in one step.
    #[test]
    fn section_edit_is_shared_and_undoes_in_one_step() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let c = model.add_node(2.0, 0.0, 0.0).unwrap();
        let d = model.add_node(3.0, 0.0, 0.0).unwrap();
        let m0 = model.add_member(a, b).unwrap();
        let m1 = model.add_member(b, c).unwrap();
        let m2 = model.add_member(c, d).unwrap();
        let section = model
            .add_section("Shared S", 1.2e-3, 5e-6, 2e-6, 7e-6)
            .unwrap();
        for member in [m0, m1] {
            model.assign_section(member, section).unwrap();
        }
        let unrelated_area = model.member(m2).unwrap().section.area();

        let mut app = empty_app();
        app.project.load_model("shared".to_string(), model);
        app.rebuild_scene();
        app.history.clear();

        assert_eq!(
            app.edit_section_properties(section, "Shared S", 2.2e-3, 8e-6, 3e-6, 1e-5)
                .unwrap(),
            2
        );
        {
            let model = app.project.model.as_ref().unwrap();
            for member in [m0, m1] {
                let member = model.member(member).unwrap();
                assert_eq!(member.section.area(), 2.2e-3);
                assert_eq!(member.section.j(), 1e-5);
            }
            assert_eq!(model.member(m2).unwrap().section.area(), unrelated_area);
            assert!(model.members_with_stale_properties().is_empty());
        }
        assert_eq!(app.history.undo_depth(), 1);

        app.do_undo();
        {
            let model = app.project.model.as_ref().unwrap();
            assert_eq!(model.section(section).unwrap().area, 1.2e-3);
            for member in [m0, m1] {
                assert_eq!(model.member(member).unwrap().section.area(), 1.2e-3);
            }
            assert!(model.members_with_stale_properties().is_empty());
        }
    }

    /// A refused deletion creates no undo entry and changes nothing.
    #[test]
    fn deleting_a_referenced_table_entry_is_refused_without_an_undo_entry() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let member = model.add_member(a, b).unwrap();
        let section = model
            .add_section("In use", 1.2e-3, 5e-6, 2e-6, 7e-6)
            .unwrap();
        let material = model.add_material("In use", 70e9, 27e9, 2700.0).unwrap();
        model.assign_section(member, section).unwrap();
        model.assign_material(member, material).unwrap();

        let mut app = empty_app();
        app.project.load_model("in-use".to_string(), model);
        app.rebuild_scene();
        app.history.clear();
        let before = app.project.model.as_ref().unwrap().fingerprint();

        let section_error = app.delete_section_entry(section).unwrap_err();
        assert!(section_error.contains("still assigned"), "{section_error}");
        let material_error = app.delete_material_entry(material).unwrap_err();
        assert!(
            material_error.contains("still assigned"),
            "{material_error}"
        );
        assert_eq!(app.history.undo_depth(), 0, "no undo entry");
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(
            model.fingerprint(),
            before,
            "a refused delete changes nothing"
        );
        assert!(model.section(section).is_some());
        assert!(model.material(material).is_some());
    }

    /// Assigning one table entry to a multi-selection changes **every**
    /// selected member in a single undo step.
    #[test]
    fn assigning_to_a_multi_selection_is_one_undo_step() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let c = model.add_node(2.0, 0.0, 0.0).unwrap();
        let m0 = model.add_member(a, b).unwrap();
        let m1 = model.add_member(b, c).unwrap();
        let section = model
            .add_section("Multi S", 2.5e-3, 9e-6, 4e-6, 1.1e-5)
            .unwrap();
        let material = model.add_material("Multi M", 210e9, 81e9, 7850.0).unwrap();

        let mut app = empty_app();
        app.project.load_model("multi".to_string(), model);
        app.rebuild_scene();
        app.history.clear();
        let (default_section, default_material) = {
            let model = app.project.model.as_ref().unwrap();
            let member = model.member(m0).unwrap();
            (member.section_id, member.material_id)
        };
        let mut set = SelectionSet::default();
        set.add_member(m0);
        set.add_member(m1);
        app.set_selection(set);
        assert_eq!(app.selected.members(), &[m0, m1]);

        app.assign_section_to_members(&[m0, m1], section).unwrap();
        app.assign_material_to_members(&[m0, m1], material).unwrap();
        {
            let model = app.project.model.as_ref().unwrap();
            for member in [m0, m1] {
                let member = model.member(member).unwrap();
                assert_eq!(member.section_id, Some(section));
                assert_eq!(member.material_id, Some(material));
                assert_eq!(member.section.area(), 2.5e-3);
                assert_eq!(member.section.E(), 210e9);
            }
            assert!(model.members_with_stale_properties().is_empty());
        }
        assert_eq!(
            app.history.undo_depth(),
            2,
            "one commit per assignment kind"
        );

        // A single undo reverts the material assignment for both members.
        app.do_undo();
        {
            let model = app.project.model.as_ref().unwrap();
            for member in [m0, m1] {
                let member = model.member(member).unwrap();
                assert_eq!(member.section_id, Some(section));
                assert_eq!(member.material_id, default_material);
            }
        }
        app.do_undo();
        {
            let model = app.project.model.as_ref().unwrap();
            for member in [m0, m1] {
                let member = model.member(member).unwrap();
                assert_eq!(member.section_id, default_section);
            }
        }
    }

    // ── P1d-1: v5 app payload wiring (save → load) ─────────────────────

    /// The save call site must write the **live** camera, display, module and
    /// dock state, not just the Section definition.
    #[test]
    fn save_writes_camera_display_module_and_dock() {
        use viewport_poc::display::{ContourQuantity, ResultViewMode};

        let path = std::env::temp_dir().join("viewport_poc_app_payload_save.saproject");
        let _ = std::fs::remove_file(&path);
        let (mut app, _a, _mid) = beam_app();

        app.camera.target = [1.5, -2.0, 3.25];
        app.camera.azimuth = 0.7;
        app.camera.elevation = -0.2;
        app.camera.distance = 18.0;
        app.camera.fov = 0.9;
        app.camera.near = 0.05;
        app.camera.far = 500.0;
        app.display.mode = ResultViewMode::Contour;
        app.display.deformation_scale = 250.0;
        app.display.contour_bands = 12;
        app.display.contour_quantity = ContourQuantity::Uz;
        app.display.show_grid = false;
        app.module = WorkModule::Load;
        app.bottom_dock_collapsed = true;
        // The dock publishes its live height on the UI thread; save must pick
        // that up rather than inventing a number.
        crate::ui::layout::publish_dock_height(&egui::Context::default(), 137.0);

        app.project_path = Some(path.clone());
        assert!(app.do_save(), "{}", last_message(&app));

        let loaded = persistence::load_project_with_section(&path).unwrap();
        assert_eq!(
            loaded.app.camera,
            Some(persistence::CameraFileV1::from_camera(&app.camera)),
            "camera must round-trip exactly"
        );
        let display = loaded.app.display().unwrap().expect("display payload");
        assert_eq!(display.mode, ResultViewMode::Contour);
        assert_eq!(display.deformation_scale, 250.0);
        assert_eq!(display.contour_bands, 12);
        assert_eq!(display.contour_quantity, ContourQuantity::Uz);
        assert!(!display.show_grid);
        assert_eq!(loaded.app.module.as_deref(), Some("Load"));
        assert_eq!(
            loaded.app.dock,
            Some(persistence::DockFileV1 {
                active_tab: Some(0),
                height: Some(137.0),
                collapsed: Some(true),
            }),
            "dock collapsed flag, active tab and published height must be written"
        );
        assert!(loaded.app_warnings.is_empty(), "{:?}", loaded.app_warnings);

        let _ = std::fs::remove_file(&path);
    }

    /// Opening a project must apply the saved camera / display / module /
    /// dock-collapsed state after the model loads.
    #[test]
    fn open_applies_camera_display_module_and_dock() {
        use viewport_poc::display::{ContourQuantity, ResultViewMode};

        let path = std::env::temp_dir().join("viewport_poc_app_payload_open.saproject");
        let _ = std::fs::remove_file(&path);

        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(2.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();

        let mut camera = Camera3D::default();
        camera.target = [2.0, -1.0, 1.5];
        camera.azimuth = 1.1;
        camera.elevation = 0.3;
        camera.distance = 9.5;

        let mut display = ResultDisplayState::default();
        display.mode = ResultViewMode::Contour;
        display.contour_quantity = ContourQuantity::Uy;
        display.deformation_scale = 33.0;

        let saved = persistence::ProjectAppFileV1::default()
            .with_camera(&camera)
            .with_display(&display)
            .with_module("Results")
            .with_dock(persistence::DockFileV1 {
                active_tab: None,
                height: Some(150.0),
                collapsed: Some(true),
            });
        persistence::save_project_with_app(&path, &model, &saved).unwrap();

        let mut app = empty_app();
        app.open_from_path(&path);
        assert!(app.project.model.is_some(), "{}", last_message(&app));

        assert_eq!(app.camera.target, camera.target);
        assert_eq!(app.camera.azimuth, camera.azimuth);
        assert_eq!(app.camera.elevation, camera.elevation);
        assert_eq!(app.camera.distance, camera.distance);
        assert_eq!(app.display.mode, ResultViewMode::Contour);
        assert_eq!(app.display.contour_quantity, ContourQuantity::Uy);
        assert_eq!(app.display.deformation_scale, 33.0);
        assert_eq!(app.module, WorkModule::Results);
        assert!(app.bottom_dock_collapsed);

        let _ = std::fs::remove_file(&path);
    }

    /// The auto lateral load generator state must round-trip through save/open.
    #[test]
    fn save_load_round_trips_lateral_load_state() {
        let path = std::env::temp_dir().join("viewport_poc_lateral_load_round_trip.saproject");
        let _ = std::fs::remove_file(&path);

        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(2.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();

        let saved = persistence::ProjectAppFileV1::default().with_lateral_load(
            persistence::LateralLoadFileV1 {
                seismic: false,
                stories: vec![(5.0, 2.0e6), (10.0, 1.5e6)],
                period: 0.6,
                importance_factor: 1.2,
                response_modification: 6.0,
                sds: 0.8,
                sd1: 0.3,
                alpha1: 0.12,
                use_gb_code: true,
                basic_speed: 35.0,
                air_density: 1.3,
                shape_coefficient: 0.9,
                dir_x: false,
                create_new_case: false,
            },
        );
        persistence::save_project_with_app(&path, &model, &saved).unwrap();

        let mut app = empty_app();
        app.open_from_path(&path);
        assert!(app.project.model.is_some(), "{}", last_message(&app));

        assert!(!app.lateral_load.seismic, "seismic must round-trip");
        assert_eq!(app.lateral_load.stories, vec![(5.0, 2.0e6), (10.0, 1.5e6)]);
        assert_eq!(app.lateral_load.period, 0.6);
        assert_eq!(app.lateral_load.importance_factor, 1.2);
        assert_eq!(app.lateral_load.response_modification, 6.0);
        assert_eq!(app.lateral_load.sds, 0.8);
        assert_eq!(app.lateral_load.sd1, 0.3);
        assert_eq!(app.lateral_load.alpha1, 0.12);
        assert!(app.lateral_load.use_gb_code, "use_gb_code must round-trip");
        assert_eq!(app.lateral_load.basic_speed, 35.0);
        assert_eq!(app.lateral_load.air_density, 1.3);
        assert_eq!(app.lateral_load.shape_coefficient, 0.9);
        assert!(!app.lateral_load.dir_x, "dir_x must round-trip");
        assert!(!app.lateral_load.create_new_case, "create_new_case must round-trip");

        let _ = std::fs::remove_file(&path);
    }

    /// An unknown module name must warn and leave the current module alone;
    /// the project still opens.
    #[test]
    fn open_unknown_module_name_warns_and_keeps_the_current_module() {
        let path = std::env::temp_dir().join("viewport_poc_app_unknown_module.saproject");
        let _ = std::fs::remove_file(&path);

        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(2.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();
        let saved = persistence::ProjectAppFileV1::default().with_module("RetiredModule");
        persistence::save_project_with_app(&path, &model, &saved).unwrap();

        let mut app = empty_app();
        app.module = WorkModule::Boundary;
        app.open_from_path(&path);

        assert!(app.project.model.is_some(), "the project must still open");
        assert_eq!(
            app.module,
            WorkModule::Boundary,
            "an unknown name must not switch the module"
        );
        assert!(
            app.messages
                .iter()
                .any(|m| m.text.contains("unknown work module")),
            "the fallback must warn: {:?}",
            app.messages.iter().map(|m| &m.text).collect::<Vec<_>>()
        );

        let _ = std::fs::remove_file(&path);
    }

    /// A malformed field inside `app` must degrade that field (with a warning)
    /// and still open the project; the other fields are salvaged.
    #[test]
    fn open_bad_app_field_degrades_and_still_opens() {
        let path = std::env::temp_dir().join("viewport_poc_app_bad_field.saproject");
        let _ = std::fs::remove_file(&path);

        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(2.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();
        let saved = persistence::ProjectAppFileV1::default().with_module("Load");
        let json = persistence::serialize_project_with_app(&model, &saved).unwrap();
        let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
        // Valid JSON, wrong type for a nested field: only the camera is lost.
        value["app"]["camera"] = serde_json::json!({ "target": "not-a-vector" });
        std::fs::write(&path, serde_json::to_string_pretty(&value).unwrap()).unwrap();

        let mut app = empty_app();
        app.open_from_path(&path);

        assert_eq!(
            app.project.model.as_ref().map(|m| m.n_nodes()),
            Some(2),
            "a bad app field must not abort the open"
        );
        assert_eq!(app.module, WorkModule::Load, "the module is salvaged");
        assert!(
            app.messages.iter().any(|m| m.text.contains("app.camera")),
            "the skipped field must be reported: {:?}",
            app.messages.iter().map(|m| &m.text).collect::<Vec<_>>()
        );

        let _ = std::fs::remove_file(&path);
    }

    // ── Batch 1: geometry editing tools ────────────────────────────────

    #[test]
    fn copy_then_paste_creates_new_nodes_and_members() {
        let (mut app, a, _mid) = beam_app();
        // Select both nodes of the beam.
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        app.copy_selection();
        assert!(app.clipboard.is_some(), "clipboard populated");
        // Paste at offset (2, 0, 0).
        app.paste_clipboard([2.0, 0.0, 0.0]);
        let model = app.project.model.as_ref().unwrap();
        // Original 2 nodes + 2 pasted = 4.
        assert_eq!(model.n_nodes(), 4);
        // Original 1 member + 1 pasted = 2.
        assert_eq!(model.n_members(), 2);
        // Pasted nodes: centroid is at offset (2,0,0), so nodes are at
        // (0,0,0) and (4,0,0) — same shape, shifted so centroid = offset.
        let pasted_positions: Vec<[f64; 3]> = model
            .nodes()
            .iter()
            .filter(|n| n.id.0 >= 2)
            .map(|n| [n.x, n.y, n.z])
            .collect();
        assert_eq!(pasted_positions.len(), 2);
        let pasted_centroid_x = (pasted_positions[0][0] + pasted_positions[1][0]) / 2.0;
        assert!(
            (pasted_centroid_x - 2.0).abs() < 1e-12,
            "centroid at offset"
        );
    }

    #[test]
    fn copy_with_no_selection_warns() {
        let (mut app, _a, _mid) = beam_app();
        app.copy_selection();
        assert!(app.clipboard.is_none(), "no clipboard on empty selection");
        assert!(last_message(&app).contains("Select"));
    }

    #[test]
    fn paste_with_empty_clipboard_warns() {
        let (mut app, _a, _mid) = beam_app();
        app.paste_clipboard([1.0, 0.0, 0.0]);
        assert!(last_message(&app).contains("Clipboard"));
    }

    #[test]
    fn translate_selection_moves_nodes() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        app.translate_selection(1.0, 2.0, 3.0);
        let model = app.project.model.as_ref().unwrap();
        let n0 = model.node(a).unwrap();
        assert!((n0.x - 1.0).abs() < 1e-12);
        assert!((n0.y - 2.0).abs() < 1e-12);
        assert!((n0.z - 3.0).abs() < 1e-12);
        let n1 = model.node(NodeId(1)).unwrap();
        assert!((n1.x - 5.0).abs() < 1e-12);
        assert!((n1.y - 2.0).abs() < 1e-12);
        assert!((n1.z - 3.0).abs() < 1e-12);
        assert!(app.history.can_undo(), "translate must be undoable");
    }

    #[test]
    fn translate_is_undoable() {
        let (mut app, a, _mid) = beam_app();
        let original = app.project.model.as_ref().unwrap().node(a).unwrap().x;
        app.selected.add_node(a);
        app.translate_selection(5.0, 0.0, 0.0);
        app.do_undo();
        let restored = app.project.model.as_ref().unwrap().node(a).unwrap().x;
        assert!((restored - original).abs() < 1e-12);
    }

    #[test]
    fn mirror_in_place_flips_x() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        // Mirror about YZ plane through origin (flip X).
        app.mirror_selection([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], crate::MirrorMode::InPlace);
        let model = app.project.model.as_ref().unwrap();
        let n0 = model.node(a).unwrap();
        assert!((n0.x - 0.0).abs() < 1e-12, "node at origin stays");
        let n1 = model.node(NodeId(1)).unwrap();
        assert!((n1.x - (-4.0)).abs() < 1e-12, "x=4 flips to x=-4");
    }

    #[test]
    fn mirror_copy_creates_duplicates() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        // Mirror-copy about XY plane (flip Z).
        app.mirror_selection([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], crate::MirrorMode::Copy);
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_nodes(), 4, "2 original + 2 mirrored");
        assert_eq!(model.n_members(), 2, "1 original + 1 mirrored");
    }

    #[test]
    fn linear_array_creates_n_copies() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        // 3 copies at 5m spacing in X.
        app.array_linear(3, 5.0, 0.0, 0.0);
        let model = app.project.model.as_ref().unwrap();
        // 2 original + 3×2 = 8 nodes.
        assert_eq!(model.n_nodes(), 8);
        // 1 original + 3×1 = 4 members.
        assert_eq!(model.n_members(), 4);
        assert!(app.history.can_undo(), "array must be undoable");
    }

    #[test]
    fn apply_node_edit_keep_camera_does_not_refit() {
        let (mut app, a, _mid) = beam_app();
        app.rebuild_scene();
        let cam_before = app.camera.clone();
        app.apply_node_edit_keep_camera(a, 1.0, 0.0, 0.0);
        // Camera should be unchanged (no refit).
        assert_eq!(app.camera.distance, cam_before.distance);
        // But the node should be moved.
        let model = app.project.model.as_ref().unwrap();
        let n = model.node(a).unwrap();
        assert!((n.x - 1.0).abs() < 1e-12);
        assert!(app.history.can_undo(), "keep-camera edit must be undoable");
    }

    #[test]
    fn screen_to_plane_round_trips_through_project() {
        use viewport_poc::camera::Camera3D;
        let cam = Camera3D::fit([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]);
        let w = 800.0;
        let h = 600.0;
        // Project a world point, then unproject back onto the plane
        // that contains it (perpendicular to camera forward).
        let world = [2.0, 1.0, 3.0];
        let p = cam.project(world, w, h).expect("point visible");
        let (_, _, forward) = cam.basis();
        let recovered = cam
            .screen_to_plane(p.x as f64, p.y as f64, w, h, world, forward)
            .expect("unprojection succeeds");
        assert!((recovered[0] - world[0]).abs() < 1e-6, "x round-trip");
        assert!((recovered[1] - world[1]).abs() < 1e-6, "y round-trip");
        assert!((recovered[2] - world[2]).abs() < 1e-6, "z round-trip");
    }

    // ── P16 tests ─────────────────────────────────────────────────────

    #[test]
    fn segment_intersection_3d_finds_crossing() {
        // Two segments crossing at (1, 1, 0) in the XY plane.
        let a0 = [0.0, 0.0, 0.0];
        let a1 = [2.0, 2.0, 0.0];
        let b0 = [0.0, 2.0, 0.0];
        let b1 = [2.0, 0.0, 0.0];
        let pt = segment_intersection_3d(a0, a1, b0, b1).expect("segments cross");
        assert!((pt[0] - 1.0).abs() < 1e-9);
        assert!((pt[1] - 1.0).abs() < 1e-9);
        assert!((pt[2] - 0.0).abs() < 1e-9);
    }

    #[test]
    fn segment_intersection_3d_rejects_parallel() {
        let a0 = [0.0, 0.0, 0.0];
        let a1 = [2.0, 0.0, 0.0];
        let b0 = [0.0, 1.0, 0.0];
        let b1 = [2.0, 1.0, 0.0];
        assert!(segment_intersection_3d(a0, a1, b0, b1).is_none());
    }

    #[test]
    fn segment_intersection_3d_rejects_endpoint() {
        // Segments sharing an endpoint — not an interior intersection.
        let a0 = [0.0, 0.0, 0.0];
        let a1 = [1.0, 0.0, 0.0];
        let b0 = [1.0, 0.0, 0.0];
        let b1 = [2.0, 0.0, 0.0];
        assert!(segment_intersection_3d(a0, a1, b0, b1).is_none());
    }

    #[test]
    fn segment_intersection_3d_rejects_skew() {
        // Skew lines in 3-D (not coplanar).
        let a0 = [0.0, 0.0, 0.0];
        let a1 = [1.0, 0.0, 0.0];
        let b0 = [0.5, 1.0, 1.0];
        let b1 = [0.5, 1.0, -1.0];
        assert!(segment_intersection_3d(a0, a1, b0, b1).is_none());
    }

    #[test]
    fn save_and_restore_named_selection() {
        let (mut app, a, mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_member(mid);
        app.save_named_selection("test-group".into());
        assert_eq!(app.named_selections.len(), 1);
        assert_eq!(app.named_selections[0].0, "test-group");
        // Clear and restore.
        app.clear_selection();
        assert!(app.selected.is_empty());
        app.restore_named_selection(0);
        assert!(app.selected.contains_node(a));
        assert!(app.selected.contains_member(mid));
    }

    #[test]
    fn delete_named_selection() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.save_named_selection("to-delete".into());
        assert_eq!(app.named_selections.len(), 1);
        app.delete_named_selection(0);
        assert!(app.named_selections.is_empty());
    }

    #[test]
    fn renumber_nodes_sorts_by_x() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let _ = m.add_node(3.0, 0.0, 0.0); // N0 at x=3
        let _ = m.add_node(1.0, 0.0, 0.0); // N1 at x=1
        let _ = m.add_node(2.0, 0.0, 0.0); // N2 at x=2
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        app.renumber_nodes(0); // sort by X
        let model = app.project.model.as_ref().unwrap();
        // After renumbering, N0 should be at x=1, N1 at x=2, N2 at x=3.
        assert!((model.node(NodeId(0)).unwrap().x - 1.0).abs() < 1e-12);
        assert!((model.node(NodeId(1)).unwrap().x - 2.0).abs() < 1e-12);
        assert!((model.node(NodeId(2)).unwrap().x - 3.0).abs() < 1e-12);
        assert!(app.history.can_undo(), "renumber must be undoable");
    }

    #[test]
    fn align_nodes_sets_coordinate() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 1.0).unwrap();
        let b = m.add_node(4.0, 0.0, 3.0).unwrap();
        let _ = m.add_member(a, b).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        app.selected.add_node(a);
        app.selected.add_node(b);
        app.align_nodes(2, 0.0); // align Z=0
        let model = app.project.model.as_ref().unwrap();
        assert!((model.node(a).unwrap().z - 0.0).abs() < 1e-12);
        assert!((model.node(b).unwrap().z - 0.0).abs() < 1e-12);
        assert!(app.history.can_undo(), "align must be undoable");
    }

    #[test]
    fn convert_element_type_sets_releases() {
        let (mut app, _a, mid) = beam_app();
        app.selected.add_member(mid);
        // Convert to truss: release all rotations at both ends.
        let truss_releases = [
            false, false, false, true, true, true, false, false, false, true, true, true,
        ];
        app.convert_element_type(truss_releases, "Truss");
        let model = app.project.model.as_ref().unwrap();
        let releases = model.member_releases(mid).unwrap();
        assert_eq!(releases, truss_releases);
        assert!(app.history.can_undo(), "convert must be undoable");
    }

    #[test]
    fn cycle_primary_selection_advances() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0, 0.0).unwrap();
        let _ = m.add_member(a, b).unwrap();
        let _ = m.add_member(b, c).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        app.selected.add_node(a);
        app.selected.add_node(b);
        app.selected.add_node(c);
        // Primary should be c (last added).
        assert_eq!(app.selected.primary(), SelectionState::Node(c));
        // Cycle: c → a.
        app.cycle_primary_selection();
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
        // Cycle: a → b.
        app.cycle_primary_selection();
        assert_eq!(app.selected.primary(), SelectionState::Node(b));
    }

    #[test]
    fn merge_collinear_members_combines_two() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(2.0, 0.0, 0.0).unwrap();
        let c = m.add_node(4.0, 0.0, 0.0).unwrap();
        let m1 = m.add_member(a, b).unwrap();
        let m2 = m.add_member(b, c).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        app.selected.add_member(m1);
        app.selected.add_member(m2);
        app.merge_collinear_members();
        let model = app.project.model.as_ref().unwrap();
        // The shared node b should be gone, and there should be one member
        // spanning a→c.
        assert_eq!(model.n_nodes(), 2, "shared node removed");
        assert_eq!(model.n_members(), 1, "two members merged into one");
        assert!(app.history.can_undo(), "merge must be undoable");
    }

    #[test]
    fn break_at_intersection_divides_both() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        // Two members crossing at (1, 1, 0).
        let a = m.add_node(0.0, 1.0, 0.0).unwrap();
        let b = m.add_node(2.0, 1.0, 0.0).unwrap();
        let c = m.add_node(1.0, 0.0, 0.0).unwrap();
        let d = m.add_node(1.0, 2.0, 0.0).unwrap();
        let m1 = m.add_member(a, b).unwrap();
        let m2 = m.add_member(c, d).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        app.selected.add_member(m1);
        app.selected.add_member(m2);
        app.break_at_intersection();
        let model = app.project.model.as_ref().unwrap();
        // 4 original + 1 intersection node = 5 nodes.
        assert_eq!(model.n_nodes(), 5, "intersection node added");
        // 2 original members each split into 2 = 4 members.
        assert_eq!(model.n_members(), 4, "both members divided at intersection");
        assert!(app.history.can_undo(), "break must be undoable");
    }

    #[test]
    fn scale_about_center_moves_relative_to_center() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        // Scale by 2 about center (2, 0, 0).
        // Node 0 at (0,0,0) → (2 + (0-2)*2, 0, 0) = (-2, 0, 0)
        // Node 1 at (4,0,0) → (2 + (4-2)*2, 0, 0) = (6, 0, 0)
        app.scale_selection_about([2.0, 0.0, 0.0], 2.0, 2.0, 2.0);
        let model = app.project.model.as_ref().unwrap();
        let n0 = model.node(a).unwrap();
        assert!((n0.x - (-2.0)).abs() < 1e-12, "x=0 scaled about x=2 by 2 → x=-2");
        let n1 = model.node(NodeId(1)).unwrap();
        assert!((n1.x - 6.0).abs() < 1e-12, "x=4 scaled about x=2 by 2 → x=6");
        assert!(app.history.can_undo(), "scale-about must be undoable");
    }

    #[test]
    fn rotate_about_arbitrary_axis_90_deg() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        // Rotate 90° about the Y axis through the origin.
        // Node 0 at (0,0,0) → (0,0,0)
        // Node 1 at (4,0,0) → (0,0,-4)  [X axis rotates into -Z]
        app.rotate_selection_about([0.0, 1.0, 0.0], [0.0, 0.0, 0.0], 90.0, false);
        let model = app.project.model.as_ref().unwrap();
        let n0 = model.node(a).unwrap();
        assert!(n0.x.abs() < 1e-12 && n0.z.abs() < 1e-12, "origin stays");
        let n1 = model.node(NodeId(1)).unwrap();
        assert!(n1.x.abs() < 1e-12, "x→0 after 90° Y rotation");
        assert!((n1.z - (-4.0)).abs() < 1e-12, "x=4 → z=-4 after 90° Y rotation");
        assert!(app.history.can_undo(), "rotate-about must be undoable");
    }

    #[test]
    fn rotate_about_pivot_point() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        // Rotate 180° about Z axis through pivot (2, 0, 0).
        // Node 0 at (0,0,0) → (2 + (0-2)*cos180, 0 + (0-0)*cos180, 0) = (4, 0, 0)
        // Node 1 at (4,0,0) → (2 + (4-2)*cos180, 0, 0) = (0, 0, 0)
        app.rotate_selection_about([0.0, 0.0, 1.0], [2.0, 0.0, 0.0], 180.0, false);
        let model = app.project.model.as_ref().unwrap();
        let n0 = model.node(a).unwrap();
        assert!((n0.x - 4.0).abs() < 1e-10, "x=0 rotated 180° about z through x=2 → x=4");
        let n1 = model.node(NodeId(1)).unwrap();
        assert!((n1.x - 0.0).abs() < 1e-10, "x=4 rotated 180° about z through x=2 → x=0");
    }

    #[test]
    fn rotate_about_arbitrary_axis_copy_mode() {
        let (mut app, a, _mid) = beam_app();
        app.selected.add_node(a);
        app.selected.add_node(NodeId(1));
        // Rotate-copy 90° about Z through origin.
        app.rotate_selection_about([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 90.0, true);
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_nodes(), 4, "2 original + 2 rotated");
        assert_eq!(model.n_members(), 2, "1 original + 1 rotated");
    }

    // ── P39: batch node/member generation ──────────────────────────────

    #[test]
    fn line_mesh_creates_correct_nodes_and_members() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        m.add_node(0.0, 0.0, 0.0).unwrap();
        app.project.load_model("test".to_string(), m);
        app.apply_line_mesh(0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 5);
        let model = app.project.model.as_ref().unwrap();
        // 1 pre-existing + 6 new nodes, 5 new members.
        assert_eq!(model.n_nodes(), 7);
        assert_eq!(model.n_members(), 5);
        assert!(app.history.can_undo(), "line mesh must be undoable");
        assert!(last_message(&app).contains("Line mesh"));
    }

    #[test]
    fn line_mesh_zero_segments_is_rejected() {
        let mut app = empty_app();
        let mut m = EditModel::new();
        m.add_node(0.0, 0.0, 0.0).unwrap();
        app.project.load_model("test".to_string(), m);
        app.apply_line_mesh(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0);
        assert!(last_message(&app).contains("at least 1 segment"));
    }

    #[test]
    fn line_mesh_endpoints_are_exact() {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), EditModel::new());
        app.apply_line_mesh(1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 3);
        let model = app.project.model.as_ref().unwrap();
        let first = model.node(NodeId(0)).unwrap();
        let last = model.node(NodeId(3)).unwrap();
        assert!((first.x - 1.0).abs() < 1e-12);
        assert!((first.y - 2.0).abs() < 1e-12);
        assert!((first.z - 3.0).abs() < 1e-12);
        assert!((last.x - 4.0).abs() < 1e-12);
        assert!((last.y - 6.0).abs() < 1e-12);
        assert!((last.z - 8.0).abs() < 1e-12);
    }

    #[test]
    fn grid_mesh_creates_correct_counts() {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), EditModel::new());
        // 4×3 grid → (4+1)*(3+1) = 20 nodes.
        // X-dir members: 4*(3+1) = 16, Y-dir members: 3*(4+1) = 15, total 31.
        app.apply_grid_mesh(0.0, 0.0, 0.0, 4.0, 3.0, 4, 3);
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_nodes(), 20);
        assert_eq!(model.n_members(), 31);
        assert!(app.history.can_undo(), "grid mesh must be undoable");
        assert!(last_message(&app).contains("Grid mesh"));
    }

    #[test]
    fn grid_mesh_zero_division_is_rejected() {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), EditModel::new());
        app.apply_grid_mesh(0.0, 0.0, 0.0, 4.0, 3.0, 0, 3);
        assert!(last_message(&app).contains("at least 1 division"));
    }

    #[test]
    fn grid_mesh_corner_positions_are_exact() {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), EditModel::new());
        app.apply_grid_mesh(1.0, 1.0, 0.0, 4.0, 3.0, 2, 2);
        let model = app.project.model.as_ref().unwrap();
        // Grid iterates i (x) outer, j (y) inner, so:
        // NodeId(0) = (1,1,0), NodeId(8) = (5,4,0) (last node = far corner).
        let n0 = model.node(NodeId(0)).unwrap();
        let n8 = model.node(NodeId(8)).unwrap();
        assert!((n0.x - 1.0).abs() < 1e-12 && (n0.y - 1.0).abs() < 1e-12);
        assert!((n8.x - 5.0).abs() < 1e-12 && (n8.y - 4.0).abs() < 1e-12);
    }

    #[test]
    fn arc_mesh_creates_correct_counts() {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), EditModel::new());
        // 10 segments → 11 nodes, 10 members.
        app.apply_arc_mesh(0.0, 0.0, 0.0, 5.0, 0.0, 180.0, 10);
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_nodes(), 11);
        assert_eq!(model.n_members(), 10);
        assert!(app.history.can_undo(), "arc mesh must be undoable");
        assert!(last_message(&app).contains("Arc mesh"));
    }

    #[test]
    fn arc_mesh_endpoints_are_exact() {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), EditModel::new());
        // Arc from 0° to 90°, radius 5, centre origin.
        // Start: (5, 0, 0), End: (0, 5, 0).
        app.apply_arc_mesh(0.0, 0.0, 0.0, 5.0, 0.0, 90.0, 4);
        let model = app.project.model.as_ref().unwrap();
        let first = model.node(NodeId(0)).unwrap();
        let last = model.node(NodeId(4)).unwrap();
        assert!((first.x - 5.0).abs() < 1e-12);
        assert!((first.y - 0.0).abs() < 1e-12);
        assert!((last.x - 0.0).abs() < 1e-12);
        assert!((last.y - 5.0).abs() < 1e-12);
    }

    #[test]
    fn arc_mesh_zero_segments_is_rejected() {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), EditModel::new());
        app.apply_arc_mesh(0.0, 0.0, 0.0, 5.0, 0.0, 180.0, 0);
        assert!(last_message(&app).contains("at least 1 segment"));
    }

    #[test]
    fn arc_mesh_negative_radius_is_rejected() {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), EditModel::new());
        app.apply_arc_mesh(0.0, 0.0, 0.0, -5.0, 0.0, 180.0, 10);
        assert!(last_message(&app).contains("Radius must be positive"));
    }

    #[test]
    fn line_mesh_no_model_is_error() {
        let mut app = empty_app();
        app.apply_line_mesh(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 5);
        assert!(last_message(&app).contains("No model loaded"));
    }

    #[test]
    fn grid_mesh_no_model_is_error() {
        let mut app = empty_app();
        app.apply_grid_mesh(0.0, 0.0, 0.0, 1.0, 1.0, 2, 2);
        assert!(last_message(&app).contains("No model loaded"));
    }

    #[test]
    fn arc_mesh_no_model_is_error() {
        let mut app = empty_app();
        app.apply_arc_mesh(0.0, 0.0, 0.0, 5.0, 0.0, 180.0, 10);
        assert!(last_message(&app).contains("No model loaded"));
    }
}
