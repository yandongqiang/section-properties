//! AI assistant panel (AI round 1): dockable side pane, chat history
//! (session only), context preview, proposed-operations preview with
//! confirm/cancel, execution log, and the provider settings section
//! (also shown in the About dialog).
//!
//! Flow (yan-approved): model changes are **preview-confirm** — a
//! mutating batch is dry-run on a clone and listed here; confirming
//! applies it atomically as one undo step ([`ViewportApp::commit_edit`]).
//! Query-only batches and `run_analysis` auto-run.  The model summary
//! context is sent by default, shown verbatim before sending, and can
//! be switched off.  The API key is masked, stored only in the local
//! settings file (plaintext — stated in the panel), and never enters a
//! project, log, report or prompt.
//!
//! `NX_AI_DEMO=1` returns a canned, clearly labelled response with no
//! network traffic (screenshots / tests).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, channel};

use viewport_poc::ai::{self, AiBatch, AiError, AiPrefs, AiReply, ChatMessage, DesignRatioRow};
use viewport_poc::app_state::AppMessage;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::trf;

use super::theme;
use crate::ViewportApp;

/// One chat-history entry (session only, never persisted).
#[derive(Debug, Clone)]
pub struct AiChatEntry {
    /// `user` / `assistant` / `system` (local notices, query results).
    pub role: &'static str,
    pub text: String,
}

/// A mutating batch waiting for the user's confirmation.
#[derive(Debug, Clone)]
pub struct AiPending {
    pub batch: AiBatch,
    /// Preview lines from the dry-run (what confirming will do).
    pub lines: Vec<String>,
    /// Model fingerprint the preview was computed against; if the
    /// model changed meanwhile, confirming re-previews instead of
    /// applying stale lines.
    pub base_fingerprint: Option<u64>,
}

/// AI panel state carried by the app.
pub struct AiUi {
    /// Pane visible (dock sync + Ribbon/palette toggle).
    pub open: bool,
    /// Persisted provider settings (incl. the masked key).
    pub prefs: AiPrefs,
    show_key: bool,
    /// Settings section expanded.
    pub show_settings: bool,
    /// Send the model summary as context (default on).
    pub include_context: bool,
    show_context: bool,
    input: String,
    history: Vec<AiChatEntry>,
    pending: Option<AiPending>,
    log: Vec<String>,
    /// In-flight chat request.
    rx: Option<Receiver<Result<AiReply, AiError>>>,
    cancel: Arc<AtomicBool>,
    /// In-flight connection test.
    test_rx: Option<Receiver<Result<String, AiError>>>,
    test_status: Option<String>,
    /// True only while a confirmed batch is being applied (the edit
    /// lock window; application itself is synchronous and fast).
    executing: bool,
}

impl AiUi {
    pub fn new(prefs: AiPrefs) -> Self {
        Self {
            open: false,
            prefs,
            show_key: false,
            show_settings: false,
            include_context: true,
            show_context: false,
            input: String::new(),
            history: Vec::new(),
            pending: None,
            log: Vec::new(),
            rx: None,
            cancel: Arc::new(AtomicBool::new(false)),
            test_rx: None,
            test_status: None,
            executing: false,
        }
    }

    pub fn busy(&self) -> bool {
        self.rx.is_some()
    }

    fn push(&mut self, role: &'static str, text: String) {
        self.history.push(AiChatEntry { role, text });
    }

    fn log_line(&mut self, line: String) {
        self.log.push(line);
        if self.log.len() > 200 {
            self.log.remove(0);
        }
    }
}

impl Default for AiUi {
    fn default() -> Self {
        Self::new(AiPrefs::default())
    }
}

impl ViewportApp {
    /// Toggle the AI pane (Ribbon Apps › AI Assistant / palette).
    pub(crate) fn toggle_ai_panel(&mut self) {
        self.ai.open = !self.ai.open;
    }

    /// Open the AI pane with the settings section expanded
    /// (Ribbon Apps › AI Settings / palette).
    pub(crate) fn open_ai_settings(&mut self) {
        self.ai.open = true;
        self.ai.show_settings = true;
    }

    fn ai_model_fingerprint(&self) -> Option<u64> {
        self.project.model.as_ref().map(|m| m.fingerprint())
    }

    /// Design ratios from every design check with current results.
    fn ai_design_ratios(&self) -> Vec<DesignRatioRow> {
        let Some(model) = self.project.model.as_ref() else {
            return Vec::new();
        };
        let rev = model.revision();
        let mut rows: Vec<DesignRatioRow> = Vec::new();
        let mut add = |name: &str, map: std::collections::HashMap<u32, f64>| {
            for (id, ratio) in map {
                rows.push((name.to_string(), id, ratio));
            }
        };
        if let Some((r, res)) = &self.steel.results
            && *r == rev
        {
            add(tr("Steel design"), res.member_ratios_for(None));
        }
        if let Some((r, res)) = &self.concrete.results
            && *r == rev
        {
            add(tr("Concrete design"), res.member_ratios_for(None));
        }
        if let Some((r, res)) = &self.steel_intl.results
            && *r == rev
        {
            add(tr("Steel design (AISC/EC3)"), res.member_ratios_for(None));
        }
        if let Some((r, res)) = &self.timber.results
            && *r == rev
        {
            add(tr("Timber design"), res.member_ratios_for(None));
        }
        if let Some((r, res)) = &self.seismic.results
            && *r == rev
        {
            add(tr("Seismic design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.composite.results
            && *r == rev
        {
            add(tr("Composite design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.building.results
            && *r == rev
        {
            add(tr("Building design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.bridge_design.results
            && *r == rev
        {
            add(tr("Bridge design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.connections.results
            && *r == rev
        {
            add(tr("Connection design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.p9.results
            && *r == rev
        {
            add(tr("PSC design"), res.member_ratios());
        }
        rows
    }

    /// Send the current input (background thread; demo mode is local).
    fn ai_send(&mut self, ctx: &egui::Context) {
        let question = self.ai.input.trim().to_string();
        if question.is_empty() || self.ai.busy() {
            return;
        }
        self.ai.input.clear();
        self.ai.push("user", question.clone());
        if ai::demo_mode() {
            let reply = ai::demo_reply();
            self.ai_handle_reply(reply);
            return;
        }
        if let Err(e) = self.ai.prefs.validate() {
            self.ai.push("system", e.message());
            self.ai.show_settings = true;
            return;
        }
        // Messages: system prompt, recent history (text only, capped),
        // then the exact user message shown in the context preview.
        let mut messages = vec![ChatMessage::system(ai::system_prompt())];
        let history = &self.ai.history;
        let start = history.len().saturating_sub(11);
        for entry in &history[start..history.len().saturating_sub(1)] {
            let text: String = entry.text.chars().take(2000).collect();
            match entry.role {
                "user" => messages.push(ChatMessage::user(text)),
                "assistant" => messages.push(ChatMessage::assistant(text)),
                _ => {}
            }
        }
        messages.push(ChatMessage::user(ai::user_message(
            self.project.model.as_ref(),
            self.ai.include_context,
            &question,
        )));
        self.ai.cancel = Arc::new(AtomicBool::new(false));
        let cancel = self.ai.cancel.clone();
        let prefs = self.ai.prefs.clone();
        let (tx, rx) = channel();
        self.ai.rx = Some(rx);
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let result = ai::chat(&prefs, &messages, &cancel);
            let _ = tx.send(result);
            ctx.request_repaint();
        });
    }

    fn ai_cancel(&mut self) {
        self.ai.cancel.store(true, Ordering::Relaxed);
        // Stop waiting now; the request itself may still complete at
        // the provider (round-1 partial, noted in the panel).
        self.ai.rx = None;
        self.ai.push("system", tr("Cancelled.").to_string());
    }

    /// Per-frame: collect a finished chat request / connection test.
    pub(crate) fn ai_tick(&mut self, _ctx: &egui::Context) {
        if let Some(rx) = &self.ai.rx
            && let Ok(result) = rx.try_recv()
        {
            self.ai.rx = None;
            match result {
                Ok(reply) => self.ai_handle_reply(reply),
                Err(e) => {
                    let msg = e.message();
                    self.ai.log_line(msg.clone());
                    self.ai.push("system", msg);
                }
            }
        }
        if let Some(rx) = &self.ai.test_rx
            && let Ok(result) = rx.try_recv()
        {
            self.ai.test_rx = None;
            self.ai.test_status = Some(match result {
                Ok(line) => line,
                Err(e) => e.message(),
            });
        }
    }

    /// A provider reply arrived: show the text; validate the batch.
    /// Mutating batches become a pending preview; query-only batches
    /// auto-run.  An invalid batch is rejected wholly with reasons.
    fn ai_handle_reply(&mut self, reply: AiReply) {
        if !reply.text.trim().is_empty() {
            self.ai.push("assistant", reply.text.clone());
        }
        let Some(batch) = reply.batch else {
            return;
        };
        if batch.commands.is_empty() {
            return;
        }
        let Some(model) = self.project.model.clone().or_else(|| {
            // No model yet: commands may create one from scratch.
            Some(viewport_poc::edit_model::EditModel::new())
        }) else {
            return;
        };
        match ai::apply_batch(&model, &batch) {
            Err(reason) => {
                let msg = trf!(
                    "Proposed commands rejected (nothing applied): {reason}",
                    "提议的命令已被拒绝（未应用任何修改）：{reason}"
                );
                self.ai.log_line(msg.clone());
                self.ai.push("system", msg);
            }
            Ok((_dry, outcome)) => {
                if batch.has_mutations() {
                    self.ai.pending = Some(AiPending {
                        batch,
                        lines: outcome.lines,
                        base_fingerprint: self.ai_model_fingerprint(),
                    });
                } else {
                    self.ai_run_queries(&outcome.queries, outcome.run_analysis);
                }
            }
        }
    }

    /// Auto-run query commands (and start the analysis job if asked).
    fn ai_run_queries(&mut self, queries: &[ai::AiCommand], run_analysis: bool) {
        if run_analysis {
            if self.can_run_analysis() {
                self.start_job(super::jobs::JobKind::Analysis);
                self.ai.push(
                    "system",
                    tr("Analysis started in the background.").to_string(),
                );
            } else {
                self.ai.push(
                    "system",
                    tr("Cannot run analysis: no model with nodes.").to_string(),
                );
            }
        }
        if queries.is_empty() {
            return;
        }
        let model = self.project.model.clone().unwrap_or_default();
        let ratios = self.ai_design_ratios();
        for q in queries {
            // After starting an analysis the result is not ready yet;
            // model_summary still answers, result queries say so.
            let result = if run_analysis {
                None
            } else {
                self.analysis_result()
            };
            let text = ai::run_query(&model, result, &ratios, q);
            self.ai.log_line(text.clone());
            self.ai.push("system", text);
        }
    }

    /// Confirm the pending preview: re-validate against the current
    /// model, apply atomically, one undo step, then queries / analysis.
    fn ai_confirm_pending(&mut self) {
        let Some(pending) = self.ai.pending.take() else {
            return;
        };
        if self.edit_locked() {
            self.ai.pending = Some(pending);
            self.ai.push(
                "system",
                tr("Model editing is locked while a background job runs.").to_string(),
            );
            return;
        }
        let model = self.project.model.clone().unwrap_or_default();
        // Model changed since the preview: re-preview, do not apply
        // stale lines.
        if pending.base_fingerprint != self.ai_model_fingerprint() && self.project.model.is_some() {
            match ai::apply_batch(&model, &pending.batch) {
                Ok((_dry, outcome)) => {
                    self.ai.pending = Some(AiPending {
                        lines: outcome.lines,
                        base_fingerprint: self.ai_model_fingerprint(),
                        batch: pending.batch,
                    });
                    self.ai.push(
                        "system",
                        tr("The model changed since this preview; the preview was refreshed — please confirm again.")
                            .to_string(),
                    );
                }
                Err(reason) => {
                    self.ai.push(
                        "system",
                        trf!(
                            "Proposed commands rejected (nothing applied): {reason}",
                            "提议的命令已被拒绝（未应用任何修改）：{reason}"
                        ),
                    );
                }
            }
            return;
        }
        self.ai.executing = true;
        let applied = ai::apply_batch(&model, &pending.batch);
        self.ai.executing = false;
        match applied {
            Err(reason) => {
                self.ai.push(
                    "system",
                    trf!(
                        "Proposed commands rejected (nothing applied): {reason}",
                        "提议的命令已被拒绝（未应用任何修改）：{reason}"
                    ),
                );
            }
            Ok((new_model, outcome)) => {
                if outcome.changed {
                    // From no model: seed an empty one so the batch is
                    // still exactly one undo step back to empty.
                    if self.project.model.is_none() {
                        self.project
                            .replace_model(viewport_poc::edit_model::EditModel::new());
                    }
                    let label = trf!(
                        "AI assistant ({} commands)",
                        "AI 助手（{} 条命令）",
                        pending.batch.commands.len()
                    );
                    if !self.commit_edit(new_model, label) {
                        self.ai.push(
                            "system",
                            tr("Model editing is locked while a background job runs.").to_string(),
                        );
                        return;
                    }
                }
                for line in &outcome.lines {
                    self.ai.log_line(line.clone());
                }
                self.messages.push(AppMessage::info(trf!(
                    "AI assistant applied {} command(s) as one undo step.",
                    "AI 助手已应用 {} 条命令（一步撤销）。",
                    pending.batch.commands.len()
                )));
                self.ai_run_queries(&outcome.queries, outcome.run_analysis);
            }
        }
    }

    fn ai_test_connection(&mut self, ctx: &egui::Context) {
        if self.ai.test_rx.is_some() {
            return;
        }
        if ai::demo_mode() {
            self.ai.test_status =
                Some(tr("DEMO mode (NX_AI_DEMO=1): no network request was sent.").to_string());
            return;
        }
        let prefs = self.ai.prefs.clone();
        let cancel = Arc::new(AtomicBool::new(false));
        let (tx, rx) = channel();
        self.ai.test_rx = Some(rx);
        self.ai.test_status = Some(tr("Testing connection…").to_string());
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let result = ai::test_connection(&prefs, &cancel);
            let _ = tx.send(result);
            ctx.request_repaint();
        });
    }
}

/// Provider settings section (panel + About dialog share this).
/// Changes persist immediately through the app settings.
pub fn show_settings_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Wrap);
    ui.label(theme::header(tr("AI assistant settings")));
    ui.label(theme::small(tr(
        "OpenAI-compatible API only. Data is sent only to the endpoint below, and only when you press Send.",
    )));
    let before = app.ai.prefs.clone();
    // Field width follows the pane (the dock leaf can be narrow).
    let field_w = (ui.available_width() - 110.0).clamp(120.0, 320.0);
    // Preset picker.
    ui.horizontal(|ui| {
        ui.label(tr("Provider preset"));
        let current = ai::preset_by_id(&app.ai.prefs.preset)
            .map(|p| p.name)
            .unwrap_or("Custom");
        egui::ComboBox::from_id_salt("ai_preset")
            .selected_text(trs(current))
            .show_ui(ui, |ui| {
                for preset in ai::AI_PRESETS {
                    if ui
                        .selectable_label(app.ai.prefs.preset == preset.id, trs(preset.name))
                        .clicked()
                    {
                        app.ai.prefs.apply_preset(preset);
                    }
                }
            });
    });
    ui.horizontal(|ui| {
        ui.label(tr("Base URL"));
        ui.add(
            egui::TextEdit::singleline(&mut app.ai.prefs.base_url)
                .desired_width(field_w)
                .hint_text("https://api.openai.com/v1"),
        );
    });
    ui.horizontal(|ui| {
        ui.label(tr("Model"));
        ui.add(
            egui::TextEdit::singleline(&mut app.ai.prefs.model)
                .desired_width(field_w)
                .hint_text(tr("model name")),
        );
    });
    ui.horizontal(|ui| {
        ui.label(tr("API key"));
        let show = app.ai.show_key;
        let key_hint = if app.ai.prefs.needs_key() {
            tr("paste your key")
        } else {
            tr("not needed for a local endpoint")
        };
        ui.add(
            egui::TextEdit::singleline(&mut app.ai.prefs.api_key)
                .desired_width((field_w - 60.0).max(100.0))
                .password(!show)
                .hint_text(key_hint),
        );
        ui.checkbox(&mut app.ai.show_key, tr("Show"));
    });
    ui.label(theme::small(tr(
        "The key is stored only in this machine's settings file (plaintext — round-1 limitation), never in a project file, log, report or prompt.",
    )));
    ui.horizontal(|ui| {
        ui.label(tr("Temperature"));
        ui.add(
            egui::DragValue::new(&mut app.ai.prefs.temperature)
                .range(0.0..=2.0)
                .speed(0.05)
                .max_decimals(2),
        );
        ui.label(tr("Timeout (s)"));
        ui.add(
            egui::DragValue::new(&mut app.ai.prefs.timeout_secs)
                .range(5..=600)
                .speed(1.0),
        );
    });
    ui.horizontal_wrapped(|ui| {
        let testing = app.ai.test_rx.is_some();
        if ui
            .add_enabled(!testing, egui::Button::new(tr("Test connection")))
            .clicked()
        {
            let ctx = ui.ctx().clone();
            app.ai_test_connection(&ctx);
        }
        if testing {
            ui.spinner();
        }
        if let Some(status) = &app.ai.test_status {
            ui.label(theme::small(status.clone()));
        }
    });
    if app.ai.prefs != before {
        // Editing endpoint/model by hand means "custom" unless it still
        // matches the chosen preset exactly.
        if let Some(preset) = ai::preset_by_id(&app.ai.prefs.preset)
            && preset.id != "custom"
            && (app.ai.prefs.base_url != preset.base_url || app.ai.prefs.model != preset.model)
        {
            app.ai.prefs.preset = "custom".to_string();
        }
        app.persist_settings();
    }
}

/// The AI pane body (dock tab content).  The whole pane scrolls, so
/// settings + preview + input stay reachable in a short pane.
pub fn show_panel(app: &mut ViewportApp, ui: &mut egui::Ui) {
    egui::ScrollArea::vertical()
        .id_salt("ai_panel_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| show_panel_body(app, ui));
}

fn show_panel_body(app: &mut ViewportApp, ui: &mut egui::Ui) {
    // Long chat / preview lines must wrap inside the (narrow) pane.
    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Wrap);
    ui.horizontal(|ui| {
        ui.label(theme::header(tr("AI Assistant")));
        if ai::demo_mode() {
            ui.label(theme::small(tr("DEMO mode (NX_AI_DEMO=1, no network)")));
        }
    });
    ui.label(theme::small(tr(
        "Model changes are previewed for your confirmation; queries run automatically. One reply proposes at most one batch (no streaming, no multi-step planning yet — partial).",
    )));
    ui.checkbox(&mut app.ai.show_settings, tr("AI assistant settings"));
    if app.ai.show_settings {
        show_settings_section(app, ui);
        ui.separator();
    }
    // Context toggle + exact preview of what will be sent.
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(
            &mut app.ai.include_context,
            tr("Send model summary as context"),
        );
        ui.checkbox(&mut app.ai.show_context, tr("Preview context"));
    });
    if app.ai.show_context {
        let preview = ai::user_message(
            app.project.model.as_ref(),
            app.ai.include_context,
            if app.ai.input.trim().is_empty() {
                tr("<your question>")
            } else {
                app.ai.input.trim()
            },
        );
        egui::ScrollArea::vertical()
            .id_salt("ai_context_preview")
            .max_height(160.0)
            .show(ui, |ui| {
                ui.label(theme::small(tr(
                    "Exact user message that will be sent (system prompt not shown):",
                )));
                ui.label(theme::mono(preview));
            });
    }
    ui.separator();
    // Chat history.
    // Leave room for the pending preview + input below the history.
    let history_height = if app.ai.pending.is_some() {
        (ui.available_height() * 0.32).clamp(90.0, 220.0)
    } else {
        (ui.available_height() - 190.0).max(120.0)
    };
    egui::ScrollArea::vertical()
        .id_salt("ai_history")
        .max_height(history_height)
        .stick_to_bottom(true)
        .show(ui, |ui| {
            if app.ai.history.is_empty() {
                ui.label(theme::small(tr(
                    "Ask a question, or describe a model change — for example: add a 6 m cantilever beam with a 50 kN tip load, then run analysis and show the largest displacements.",
                )));
            }
            for entry in &app.ai.history {
                let who = match entry.role {
                    "user" => tr("You"),
                    "assistant" => tr("AI"),
                    _ => tr("Result"),
                };
                ui.label(theme::small(who));
                ui.label(theme::body(entry.text.clone()));
                ui.add_space(4.0);
            }
            if app.ai.busy() {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(tr("Waiting for the provider…"));
                });
            }
        });
    // Pending preview-confirm.
    if let Some(pending) = &app.ai.pending {
        ui.separator();
        ui.label(theme::header(tr("Proposed changes (not applied yet)")));
        for line in &pending.lines {
            ui.label(theme::body(format!("• {line}")));
        }
        ui.horizontal(|ui| {
            if ui.button(tr("Confirm and apply")).clicked() {
                app.ai_confirm_pending();
            }
            if ui.button(tr("Discard")).clicked() {
                app.ai.pending = None;
                app.ai
                    .push("system", tr("Proposed changes discarded.").to_string());
            }
        });
    }
    ui.separator();
    // Input + send/cancel.
    let busy = app.ai.busy();
    ui.add_enabled(
        !busy && !app.ai.executing,
        egui::TextEdit::multiline(&mut app.ai.input)
            .desired_rows(3)
            .desired_width(f32::INFINITY)
            .hint_text(tr("Describe a change or ask a question…")),
    );
    ui.horizontal(|ui| {
        if ui
            .add_enabled(!busy, egui::Button::new(tr("Send")))
            .clicked()
        {
            let ctx = ui.ctx().clone();
            app.ai_send(&ctx);
        }
        if busy && ui.button(tr("Cancel")).clicked() {
            app.ai_cancel();
        }
        if ui.button(tr("Clear chat")).clicked() {
            app.ai.history.clear();
            app.ai.pending = None;
        }
    });
    if !app.ai.log.is_empty() {
        egui::CollapsingHeader::new(tr("Execution log"))
            .id_salt("ai_log")
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("ai_log_scroll")
                    .max_height(140.0)
                    .show(ui, |ui| {
                        for line in &app.ai.log {
                            ui.label(theme::mono(line.clone()));
                        }
                    });
            });
    }
}

/// Debug/demo hook: `NX_AI_DEMO=1` opens the pane with the canned
/// proposal already previewed (screenshot harness).  The demo reply
/// goes through the same validation/preview path as a real one.
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    if ai::demo_mode() {
        app.ai.open = true;
        if std::env::var("NX_AI_DEMO_SETTINGS").is_ok() {
            app.ai.show_settings = true;
        }
        app.ai
            .push("user", tr("Add a cantilever beam demo").to_string());
        let reply = ai::demo_reply();
        app.ai_handle_reply(reply);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::persistence;

    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-ai-test-settings.json"),
            None,
        )
    }

    #[test]
    fn demo_reply_previews_then_confirms_as_one_undo() {
        let mut app = empty_app();
        app.ai_handle_reply(ai::demo_reply());
        assert!(app.ai.pending.is_some(), "mutating batch must preview");
        assert!(
            app.project.model.is_none(),
            "nothing applied before confirm"
        );
        app.ai_confirm_pending();
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_nodes(), 2);
        assert_eq!(model.n_members(), 1);
        assert_eq!(app.history.undo_depth(), 1, "one undo step for the batch");
        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 0);
    }

    #[test]
    fn query_only_batch_auto_runs() {
        let mut app = empty_app();
        let batch =
            ai::parse_batch_json(r#"{"commands":[{"op":"model_summary"}],"reply":""}"#).unwrap();
        app.ai_handle_reply(AiReply {
            text: String::new(),
            batch: Some(batch),
        });
        assert!(app.ai.pending.is_none());
        assert!(
            app.ai.history.iter().any(|e| e.text.contains("nodes: 0")),
            "{:?}",
            app.ai.history.iter().map(|e| &e.text).collect::<Vec<_>>()
        );
    }

    #[test]
    fn invalid_batch_rejected_wholly_in_ui() {
        let mut app = empty_app();
        let batch =
            ai::parse_batch_json(r#"{"commands":[{"op":"create_beam","node_i":0,"node_j":9}]}"#)
                .unwrap();
        app.ai_handle_reply(AiReply {
            text: String::new(),
            batch: Some(batch),
        });
        assert!(app.ai.pending.is_none());
        assert!(app.project.model.is_none());
        assert!(
            app.ai
                .history
                .iter()
                .any(|e| e.text.contains("rejected") || e.text.contains("拒绝"))
        );
    }

    /// Every literal passed to `tr` here has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("ai.rs");
        let mut missing = Vec::new();
        for (i, _) in src.match_indices("tr(\"") {
            // Word boundary: skip `push_str("…")` and friends.
            if i > 0
                && (src.as_bytes()[i - 1].is_ascii_alphanumeric() || src.as_bytes()[i - 1] == b'_')
            {
                continue;
            }
            let rest = &src[i + 4..];
            // First unescaped closing quote.
            let mut end = None;
            let bytes = rest.as_bytes();
            let mut j = 0;
            while j < bytes.len() {
                if bytes[j] == b'\\' {
                    j += 2;
                    continue;
                }
                if bytes[j] == b'"' {
                    end = Some(j);
                    break;
                }
                j += 1;
            }
            let Some(end) = end else { continue };
            let lit_owned = rest[..end].replace("\\n", "\n").replace("\\\"", "\"");
            let lit = lit_owned.as_str();
            if lit.chars().any(|c| c.is_ascii_alphabetic()) && viewport_poc::i18n::zh(lit).is_none()
            {
                missing.push(lit_owned.clone());
            }
        }
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }
}
