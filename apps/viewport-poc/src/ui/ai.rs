//! AI assistant panel (AI rounds 1–3): dockable side pane, chat
//! history (session only), context preview, proposed-operations
//! preview with confirm/cancel, execution log, and the provider
//! settings section (also shown in the About dialog).
//!
//! Round 2 adds: streaming reply display (SSE, whole-reply fallback),
//! result interpretation (structured digest previewed verbatim before
//! sending; proposed fixes still preview-confirm), and multi-step
//! plans (approve the plan, then each step preview-confirms or
//! auto-runs; pause / stop / skip / undo-last-step).  Round 3 adds:
//! the plan feedback loop (step digest back to the model, revised
//! remaining steps re-validated and re-approved, revision log),
//! viewport-screenshot attachment for multimodal models (thumbnail
//! preview + disclosure before sending), and the parametric
//! template picker （框架 / 连续梁桥 / 桁架 / 排架） feeding the same
//! preview-confirm path as AI-proposed templates.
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

use viewport_poc::ai::{
    self, AiBatch, AiError, AiPrefs, AiReply, ChatImage, ChatMessage, DesignRatioRow,
};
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
    /// Plan step this preview belongs to (round 2), if any.
    pub step_index: Option<usize>,
}

/// Which canned reply demo mode returns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DemoKind {
    Chat,
    Interpret,
}

/// What an in-flight request is for (round 3 feedback loop).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RxPurpose {
    Chat,
    /// Plan-step feedback: the reply may revise remaining steps.
    Feedback,
}

/// A viewport screenshot prepared for attachment (round 3): PNG
/// within the GUI-editable caps, thumbnail previewed in the panel,
/// sent only when the user presses Send.
pub struct AiAttachment {
    pub image: ChatImage,
    thumb_width: u32,
    thumb_height: u32,
    thumb_rgba: Vec<u8>,
    texture: Option<egui::TextureHandle>,
}

/// Events from the background chat thread (round 2 streaming).
enum AiEvent {
    Delta(String),
    Done(Result<AiReply, AiError>),
}

/// One plan step's execution state (round 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AiStepStatus {
    Pending,
    AwaitingConfirm,
    Done,
    Skipped,
    Failed,
    RolledBack,
}

#[derive(Debug, Clone)]
struct AiPlanStepUi {
    title: String,
    commands: Vec<ai::AiCommand>,
    status: AiStepStatus,
    /// Undo-stack depth right after this step applied (rollback is
    /// offered only while it still equals the current depth, i.e.
    /// nothing else was edited since).
    undo_depth_after: Option<usize>,
    /// Execution lines / query output of this step (round 3: fed
    /// back to the model and shown in the step log).
    result_log: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AiPlanState {
    AwaitingApproval,
    Running,
    Paused,
    /// Step digest sent; waiting for a possible revision (round 3).
    AwaitingFeedback,
    /// Revision received; waiting for user re-approval (round 3).
    AwaitingReapproval,
    Done,
    Stopped,
}

/// A multi-step plan being executed under user control (round 2;
/// feedback loop round 3).
#[derive(Debug, Clone)]
struct AiPlanUi {
    title: String,
    steps: Vec<AiPlanStepUi>,
    current: usize,
    state: AiPlanState,
    /// Feedback rounds used vs the GUI-editable cap (round 3).
    feedback: ai::FeedbackState,
    /// Proposed revised remaining steps awaiting re-approval.
    pending_revision: Option<Vec<AiPlanStepUi>>,
    /// Human-readable revision history (step log, round 3).
    revision_log: Vec<String>,
    /// Step whose feedback is deferred while paused.
    deferred_feedback_step: Option<usize>,
    /// The round-cap stop was already logged (avoid spam).
    feedback_stop_logged: bool,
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
    /// Multi-step plan under execution (round 2).
    plan: Option<AiPlanUi>,
    /// Show the result-digest preview for interpretation (round 2).
    show_digest: bool,
    /// Live streamed reply text (round 2; cleared when done).
    streaming_text: String,
    log: Vec<String>,
    /// In-flight chat request (streaming deltas + final reply).
    rx: Option<Receiver<AiEvent>>,
    rx_purpose: RxPurpose,
    /// Prepared screenshot attachment (round 3).
    attachment: Option<AiAttachment>,
    /// Template picker expanded (round 3).
    show_templates: bool,
    template_kind: String,
    template_replace: bool,
    frame_bays_text: String,
    frame_storeys_text: String,
    frame_y_bays_text: String,
    bridge_spans_text: String,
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
        let fmt_list = |v: &[f64]| {
            v.iter()
                .map(|x| format!("{x}"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        let frame_bays_text = fmt_list(&prefs.templates.frame_x_bays_m);
        let frame_storeys_text = fmt_list(&prefs.templates.frame_storeys_m);
        let frame_y_bays_text = fmt_list(&prefs.templates.frame_y_bays_m);
        let bridge_spans_text = fmt_list(&prefs.templates.bridge_spans_m);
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
            plan: None,
            show_digest: false,
            streaming_text: String::new(),
            log: Vec::new(),
            rx: None,
            rx_purpose: RxPurpose::Chat,
            attachment: None,
            show_templates: false,
            template_kind: "frame".into(),
            template_replace: false,
            frame_bays_text,
            frame_storeys_text,
            frame_y_bays_text,
            bridge_spans_text,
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
        let mut add = |kind: &str, name: &str, map: std::collections::HashMap<u32, f64>| {
            for (id, ratio) in map {
                rows.push((kind.to_string(), name.to_string(), id, ratio));
            }
        };
        if let Some((r, res)) = &self.steel.results
            && *r == rev
        {
            add("steel", tr("Steel design"), res.member_ratios_for(None));
        }
        if let Some((r, res)) = &self.concrete.results
            && *r == rev
        {
            add(
                "concrete",
                tr("Concrete design"),
                res.member_ratios_for(None),
            );
        }
        if let Some((r, res)) = &self.steel_intl.results
            && *r == rev
        {
            add(
                "steel_intl",
                tr("Steel design (AISC/EC3)"),
                res.member_ratios_for(None),
            );
        }
        if let Some((r, res)) = &self.timber.results
            && *r == rev
        {
            add("timber", tr("Timber design"), res.member_ratios_for(None));
        }
        if let Some((r, res)) = &self.seismic.results
            && *r == rev
        {
            add("seismic", tr("Seismic design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.composite.results
            && *r == rev
        {
            add("composite", tr("Composite design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.building.results
            && *r == rev
        {
            add("building", tr("Building design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.bridge_design.results
            && *r == rev
        {
            add("bridge", tr("Bridge design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.connections.results
            && *r == rev
        {
            add("connections", tr("Connection design"), res.member_ratios());
        }
        if let Some((r, res)) = &self.p9.results
            && *r == rev
        {
            add("psc", tr("PSC design"), res.member_ratios());
        }
        rows
    }

    /// Send the current input (background thread; demo mode is local).
    /// A prepared screenshot attachment (round 3) rides along and is
    /// consumed by the send.
    fn ai_send(&mut self, ctx: &egui::Context) {
        let question = self.ai.input.trim().to_string();
        if (question.is_empty() && self.ai.attachment.is_none()) || self.ai.busy() {
            return;
        }
        self.ai.input.clear();
        let question = if question.is_empty() {
            tr("Describe this viewport screenshot and comment on the model.").to_string()
        } else {
            question
        };
        let mut message = ai::user_message(
            self.project.model.as_ref(),
            self.ai.include_context,
            &question,
        );
        let image = self.ai.attachment.take().map(|a| a.image);
        if let Some(img) = &image {
            message.push_str(&format!(
                "\n[Attached: viewport screenshot {}×{} px, {} KiB PNG. It leaves this machine to the configured endpoint only.]",
                img.width,
                img.height,
                img.bytes.div_ceil(1024)
            ));
        }
        let display = if image.is_some() {
            format!("{question} {}", tr("[screenshot attached]"))
        } else {
            question
        };
        self.ai_send_inner(ctx, display, message, DemoKind::Chat, image);
    }

    /// Attach a captured window image (round 3): downscale + PNG
    /// within the GUI-editable caps; errors are shown, never sent.
    pub(crate) fn ai_attach_screenshot(&mut self, image: &egui::ColorImage) {
        let [w, h] = image.resolution();
        let rgba: Vec<u8> = image
            .pixels()
            .iter()
            .flat_map(|c| [c.r(), c.g(), c.b(), c.a()])
            .collect();
        match ai::prepare_screenshot(
            w as u32,
            h as u32,
            &rgba,
            self.ai.prefs.screenshot_max_dim,
            self.ai.prefs.screenshot_max_kb,
        ) {
            Ok(prepared) => {
                self.ai.open = true;
                self.ai.push(
                    "system",
                    trf!(
                        "Screenshot attached ({}×{} px, {} KiB PNG). Preview it below; it is sent only when you press Send, and only to the configured endpoint.",
                        "截图已附加（{}×{} px，{} KiB PNG）。请在下方预览；仅当您点击发送时才发出，且只发往所配置的端点。",
                        prepared.image.width,
                        prepared.image.height,
                        prepared.image.bytes.div_ceil(1024)
                    ),
                );
                self.ai.attachment = Some(AiAttachment {
                    image: prepared.image,
                    thumb_width: prepared.thumb_width,
                    thumb_height: prepared.thumb_height,
                    thumb_rgba: prepared.thumb_rgba,
                    texture: None,
                });
            }
            Err(e) => self.ai.push("system", e),
        }
    }

    /// Round 2: send the structured result digest for interpretation.
    /// The digest text is previewable verbatim before sending
    /// (`show_digest`); proposed fixes in the reply still go through
    /// preview-confirm.
    fn ai_interpret(&mut self, ctx: &egui::Context) {
        if self.ai.busy() {
            return;
        }
        let question = self.ai.input.trim().to_string();
        self.ai.input.clear();
        let digest = self.ai_digest_text();
        let message = ai::interpretation_message(&digest, &question);
        let display = if question.is_empty() {
            tr("Interpret the current results").to_string()
        } else {
            question
        };
        self.ai_send_inner(ctx, display, message, DemoKind::Interpret, None);
    }

    /// The exact digest text that interpretation would send.
    fn ai_digest_text(&self) -> String {
        let model = self.project.model.clone().unwrap_or_default();
        let ratios = self.ai_design_ratios();
        ai::result_digest(&model, self.analysis_result(), &ratios, 10)
    }

    fn ai_send_inner(
        &mut self,
        ctx: &egui::Context,
        display_question: String,
        message_text: String,
        demo: DemoKind,
        image: Option<ChatImage>,
    ) {
        self.ai.push("user", display_question);
        if ai::demo_mode() {
            let reply = match demo {
                DemoKind::Interpret => ai::demo_interpret_reply(),
                DemoKind::Chat if std::env::var("NX_AI_DEMO_PLAN").as_deref() == Ok("1") => {
                    ai::demo_plan_reply()
                }
                DemoKind::Chat if std::env::var("NX_AI_DEMO_TEMPLATE").as_deref() == Ok("1") => {
                    ai::demo_template_reply()
                }
                DemoKind::Chat => ai::demo_reply(),
            };
            self.ai_handle_reply(reply);
            return;
        }
        if let Err(e) = self.ai.prefs.validate() {
            self.ai.push("system", e.message());
            self.ai.show_settings = true;
            return;
        }
        // Messages: system prompt, recent history (text only, capped),
        // then the exact user message shown in the preview.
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
        messages.push(match image {
            Some(img) => ChatMessage::user_with_image(message_text, img),
            None => ChatMessage::user(message_text),
        });
        self.ai.rx_purpose = RxPurpose::Chat;
        self.ai.cancel = Arc::new(AtomicBool::new(false));
        let cancel = self.ai.cancel.clone();
        let prefs = self.ai.prefs.clone();
        let (tx, rx) = channel();
        self.ai.rx = Some(rx);
        self.ai.streaming_text.clear();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let result = if prefs.streaming {
                let tx_delta = tx.clone();
                let ctx_delta = ctx.clone();
                let mut on_delta = move |delta: &str| {
                    let _ = tx_delta.send(AiEvent::Delta(delta.to_string()));
                    ctx_delta.request_repaint();
                };
                ai::chat_streaming(&prefs, &messages, &cancel, &mut on_delta)
            } else {
                ai::chat(&prefs, &messages, &cancel)
            };
            let _ = tx.send(AiEvent::Done(result));
            ctx.request_repaint();
        });
    }

    fn ai_cancel(&mut self) {
        self.ai.cancel.store(true, Ordering::Relaxed);
        // Stop waiting now.  A streaming request aborts when its body
        // is dropped; a non-streaming one may still complete at the
        // provider (partial, noted in the panel).
        let was_feedback = self.ai.rx_purpose == RxPurpose::Feedback;
        self.ai.rx = None;
        self.ai.rx_purpose = RxPurpose::Chat;
        self.ai.streaming_text.clear();
        self.ai.push("system", tr("Cancelled.").to_string());
        if was_feedback {
            // Cancelling feedback keeps the original remaining steps.
            if let Some(plan) = &mut self.ai.plan
                && plan.state == AiPlanState::AwaitingFeedback
            {
                plan.state = AiPlanState::Running;
                plan.revision_log
                    .push(tr("Feedback cancelled by user; original steps kept.").to_string());
            }
            self.ai_advance_plan();
        }
    }

    /// Per-frame: collect streaming deltas / a finished chat request /
    /// connection test.
    pub(crate) fn ai_tick(&mut self, _ctx: &egui::Context) {
        // Screenshot replies requested for AI attachment (round 3).
        for image in super::screenshot::take_pending_ai() {
            self.ai_attach_screenshot(&image);
        }
        if let Some(rx) = &self.ai.rx {
            loop {
                match rx.try_recv() {
                    Ok(AiEvent::Delta(delta)) => {
                        self.ai.streaming_text.push_str(&delta);
                    }
                    Ok(AiEvent::Done(result)) => {
                        self.ai.rx = None;
                        self.ai.streaming_text.clear();
                        let purpose = self.ai.rx_purpose;
                        self.ai.rx_purpose = RxPurpose::Chat;
                        match (purpose, result) {
                            (RxPurpose::Chat, Ok(reply)) => self.ai_handle_reply(reply),
                            (RxPurpose::Feedback, Ok(reply)) => {
                                self.ai_handle_feedback_reply(reply)
                            }
                            (RxPurpose::Feedback, Err(e)) => {
                                // Feedback failure never blocks the
                                // original plan.
                                let msg = trf!(
                                    "Plan feedback request failed ({}); continuing with the original steps.",
                                    "计划反馈请求失败（{}）；按原步骤继续。",
                                    e.message()
                                );
                                self.ai.log_line(msg.clone());
                                self.ai.push("system", msg);
                                if let Some(plan) = &mut self.ai.plan
                                    && plan.state == AiPlanState::AwaitingFeedback
                                {
                                    plan.state = AiPlanState::Running;
                                }
                                self.ai_advance_plan();
                            }
                            (RxPurpose::Chat, Err(e)) => {
                                let msg = e.message();
                                self.ai.log_line(msg.clone());
                                self.ai.push("system", msg);
                            }
                        }
                        break;
                    }
                    Err(_) => break,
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
        if let Some(plan) = batch.plan.clone() {
            self.ai_handle_plan(plan);
            return;
        }
        if batch.commands.is_empty() {
            return;
        }
        let Some(model) = self.project.model.clone().or_else(|| {
            // No model yet: commands may create one from scratch.
            Some(viewport_poc::edit_model::EditModel::new())
        }) else {
            return;
        };
        match ai::apply_batch_with_mesh(&model, &batch, self.snapview.named.free_mesh) {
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
                        step_index: None,
                    });
                } else {
                    self.ai_run_queries(
                        &outcome.queries,
                        outcome.run_analysis.as_deref(),
                        outcome.run_design.as_deref(),
                    );
                }
            }
        }
    }

    /// Auto-run query commands (and start the analysis / design job
    /// if asked).  Returns the log lines produced (round 3: plan
    /// step feedback).
    fn ai_run_queries(
        &mut self,
        queries: &[ai::AiCommand],
        run_analysis: Option<&str>,
        run_design: Option<&str>,
    ) -> Vec<String> {
        let mut produced = Vec::new();
        if let Some(kind) = run_analysis {
            if self.can_run_analysis() {
                if kind == "nonlinear" {
                    self.analysis_round.request =
                        Some(super::nx::analysis::AnalysisRequest::Nonlinear);
                    self.start_job(super::jobs::JobKind::AnalysisRound);
                } else {
                    self.start_job(super::jobs::JobKind::Analysis);
                }
                let line = tr("Analysis started in the background.").to_string();
                produced.push(line.clone());
                self.ai.push("system", line);
            } else {
                let line = tr("Cannot run analysis: no model with nodes.").to_string();
                produced.push(line.clone());
                self.ai.push("system", line);
            }
        }
        if let Some(kind) = run_design {
            use super::jobs::JobKind;
            let job = match kind {
                "steel" => Some(JobKind::SteelDesign),
                "concrete" => Some(JobKind::ConcreteDesign),
                "steel_intl" => Some(JobKind::SteelIntlDesign),
                "timber" => Some(JobKind::TimberDesign),
                "seismic" => Some(JobKind::SeismicDesign),
                "composite" => Some(JobKind::CompositeDesign),
                "building" => Some(JobKind::BuildingDesign),
                "bridge" => Some(JobKind::BridgeDesign),
                "connections" => Some(JobKind::ConnectionDesign),
                "psc" => Some(JobKind::PscDesign),
                _ => None,
            };
            let line = match job {
                Some(job) if self.can_run_analysis() && self.start_job(job) => trf!(
                    "{} started in the background.",
                    "{}已在后台启动。",
                    tr(ai::design_kind_label(kind))
                ),
                _ => trf!(
                    "Cannot run {} now (no model with nodes, or a job is already running).",
                    "现在无法运行{}（无带节点的模型，或已有任务在运行）。",
                    tr(ai::design_kind_label(kind))
                ),
            };
            produced.push(line.clone());
            self.ai.push("system", line);
        }
        if queries.is_empty() {
            return produced;
        }
        let model = self.project.model.clone().unwrap_or_default();
        let ratios = self.ai_design_ratios();
        for q in queries {
            // After starting an analysis the result is not ready yet;
            // model_summary still answers, result queries say so.
            let result = if run_analysis.is_some() {
                None
            } else {
                self.analysis_result()
            };
            let text = ai::run_query(&model, result, &ratios, q);
            self.ai.log_line(text.clone());
            produced.push(text.clone());
            self.ai.push("system", text);
        }
        produced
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
            match ai::apply_batch_with_mesh(&model, &pending.batch, self.snapview.named.free_mesh) {
                Ok((_dry, outcome)) => {
                    self.ai.pending = Some(AiPending {
                        lines: outcome.lines,
                        base_fingerprint: self.ai_model_fingerprint(),
                        batch: pending.batch,
                        step_index: pending.step_index,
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
        let applied =
            ai::apply_batch_with_mesh(&model, &pending.batch, self.snapview.named.free_mesh);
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
                if let Some(step) = pending.step_index {
                    self.ai_plan_step_finished(step, AiStepStatus::Failed);
                }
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
                if let Some(settings) = outcome.mesh_settings {
                    // Same storage as the Auto-Mesh dialog (project
                    // views; not in the undo stack — partial).
                    self.snapview.named.free_mesh = settings;
                }
                self.messages.push(AppMessage::info(trf!(
                    "AI assistant applied {} command(s) as one undo step.",
                    "AI 助手已应用 {} 条命令（一步撤销）。",
                    pending.batch.commands.len()
                )));
                let mut step_log = outcome.lines.clone();
                step_log.extend(self.ai_run_queries(
                    &outcome.queries,
                    outcome.run_analysis.as_deref(),
                    outcome.run_design.as_deref(),
                ));
                if let Some(step) = pending.step_index {
                    if let Some(plan) = &mut self.ai.plan
                        && let Some(s) = plan.steps.get_mut(step)
                    {
                        s.result_log = step_log;
                    }
                    self.ai_plan_step_finished(step, AiStepStatus::Done);
                }
            }
        }
    }

    /// Discard the pending preview; a plan step is skipped and the
    /// plan advances (round 2).
    fn ai_discard_pending(&mut self) {
        let Some(pending) = self.ai.pending.take() else {
            return;
        };
        match pending.step_index {
            Some(step) => {
                self.ai.push(
                    "system",
                    trf!("Plan step {} skipped.", "已跳过计划第 {} 步。", step + 1),
                );
                self.ai_plan_step_finished(step, AiStepStatus::Skipped);
            }
            None => {
                self.ai
                    .push("system", tr("Proposed changes discarded.").to_string());
            }
        }
    }

    // ── Multi-step plans (round 2) ─────────────────────────────────

    fn ai_handle_plan(&mut self, plan: ai::AiPlan) {
        let max = self
            .ai
            .prefs
            .max_plan_steps
            .clamp(1, ai::MAX_PLAN_STEPS as u32) as usize;
        if plan.steps.len() > max {
            let msg = trf!(
                "Proposed plan rejected: {} steps exceeds your maximum of {} (AI settings). Nothing was applied.",
                "提议的计划已被拒绝：{} 步超过您设置的最大步数 {}（AI 设置）。未应用任何修改。",
                plan.steps.len(),
                max
            );
            self.ai.log_line(msg.clone());
            self.ai.push("system", msg);
            return;
        }
        let title = if plan.title.trim().is_empty() {
            tr("Multi-step plan").to_string()
        } else {
            plan.title.clone()
        };
        self.ai.push(
            "system",
            trf!(
                "Proposed plan \"{}\" with {} step(s). Review the steps, then approve to start; each mutating step still needs its own confirmation.{}",
                "提议计划“{}”共 {} 步。请查看各步后批准开始；每个修改步仍需单独确认。{}",
                title,
                plan.steps.len(),
                if self.ai.prefs.max_feedback_rounds > 0 {
                    trf!(
                        " After each step the result digest goes back to the model (max {} feedback round(s)); any revised remaining steps need your re-approval.",
                        "每步完成后结果摘要将回传模型（最多 {} 轮反馈）；修订后的剩余步骤需您重新批准。",
                        self.ai.prefs.max_feedback_rounds
                    )
                } else {
                    String::new()
                }
            ),
        );
        self.ai.plan = Some(AiPlanUi {
            title,
            steps: plan
                .steps
                .into_iter()
                .map(|s| AiPlanStepUi {
                    title: s.title,
                    commands: s.commands,
                    status: AiStepStatus::Pending,
                    undo_depth_after: None,
                    result_log: Vec::new(),
                })
                .collect(),
            current: 0,
            state: AiPlanState::AwaitingApproval,
            feedback: ai::FeedbackState::new(self.ai.prefs.max_feedback_rounds),
            pending_revision: None,
            revision_log: Vec::new(),
            deferred_feedback_step: None,
            feedback_stop_logged: false,
        });
    }

    fn ai_approve_plan(&mut self) {
        if let Some(plan) = &mut self.ai.plan
            && plan.state == AiPlanState::AwaitingApproval
        {
            plan.state = AiPlanState::Running;
            self.ai_advance_plan();
        }
    }

    /// Drive the plan: query-only steps auto-run, mutating steps stop
    /// at a preview-confirm.  Paused/stopped plans do nothing.
    fn ai_advance_plan(&mut self) {
        loop {
            let Some(plan) = &self.ai.plan else { return };
            if plan.state != AiPlanState::Running {
                return;
            }
            if plan.current >= plan.steps.len() {
                if let Some(plan) = &mut self.ai.plan {
                    plan.state = AiPlanState::Done;
                }
                self.ai.push("system", tr("Plan finished.").to_string());
                return;
            }
            let idx = plan.current;
            if plan.steps[idx].status == AiStepStatus::AwaitingConfirm {
                return; // preview already shown; wait for confirm/discard
            }
            let step = plan.steps[idx].clone();
            let batch = AiBatch {
                commands: step.commands.clone(),
                reply: String::new(),
                plan: None,
            };
            let model = self.project.model.clone().unwrap_or_default();
            match ai::apply_batch_with_mesh(&model, &batch, self.snapview.named.free_mesh) {
                Err(reason) => {
                    self.ai.push(
                        "system",
                        trf!(
                            "Plan step {} rejected (nothing applied): {reason}. Plan stopped.",
                            "计划第 {} 步已被拒绝（未应用任何修改）：{reason}。计划已停止。",
                            idx + 1
                        ),
                    );
                    self.ai_plan_step_finished(idx, AiStepStatus::Failed);
                    return;
                }
                Ok((_dry, outcome)) => {
                    if batch.has_mutations() {
                        if let Some(plan) = &mut self.ai.plan {
                            plan.steps[idx].status = AiStepStatus::AwaitingConfirm;
                        }
                        self.ai.pending = Some(AiPending {
                            batch,
                            lines: outcome.lines,
                            base_fingerprint: self.ai_model_fingerprint(),
                            step_index: Some(idx),
                        });
                        return;
                    }
                    for line in &outcome.lines {
                        self.ai.log_line(line.clone());
                    }
                    if let Some(settings) = outcome.mesh_settings {
                        self.snapview.named.free_mesh = settings;
                    }
                    let mut step_log = outcome.lines.clone();
                    step_log.extend(self.ai_run_queries(
                        &outcome.queries,
                        outcome.run_analysis.as_deref(),
                        outcome.run_design.as_deref(),
                    ));
                    if let Some(plan) = &mut self.ai.plan
                        && let Some(s) = plan.steps.get_mut(idx)
                    {
                        s.result_log = step_log;
                    }
                    self.ai_plan_step_finished(idx, AiStepStatus::Done);
                    // Loop: next step (or finish) in the same call.
                }
            }
        }
    }

    fn ai_plan_step_finished(&mut self, idx: usize, status: AiStepStatus) {
        let undo_depth = self.history.undo_depth();
        let mut feedback_step: Option<usize> = None;
        let mut stop_note: Option<String> = None;
        if let Some(plan) = &mut self.ai.plan {
            if let Some(step) = plan.steps.get_mut(idx) {
                step.status = status;
                // Only mutating steps own an undo entry; a query-only
                // step must never become the rollback target.
                if status == AiStepStatus::Done && step.commands.iter().any(|c| c.is_mutating()) {
                    step.undo_depth_after = Some(undo_depth);
                }
            }
            if status == AiStepStatus::Failed {
                // Stop condition: a failed step stops the plan and
                // is never fed back to the model.
                plan.state = AiPlanState::Stopped;
                plan.revision_log.push(trf!(
                    "Feedback stopped: {}.",
                    "反馈已停止：{}。",
                    tr(ai::FeedbackStop::StepFailed.label())
                ));
                return;
            }
            if plan.current == idx {
                plan.current = idx + 1;
            }
            let remaining = plan.steps.len().saturating_sub(plan.current);
            if remaining > 0 && plan.state == AiPlanState::Running {
                match plan.feedback.may_ask(remaining) {
                    Ok(()) => feedback_step = Some(idx),
                    Err(ai::FeedbackStop::MaxRounds) if !plan.feedback_stop_logged => {
                        plan.feedback_stop_logged = true;
                        if plan.feedback.max_rounds > 0 {
                            stop_note = Some(trf!(
                                "Feedback stopped: {} ({} round(s) used); continuing with the planned steps.",
                                "反馈已停止：{}（已用 {} 轮）；按原计划步骤继续。",
                                tr(ai::FeedbackStop::MaxRounds.label()),
                                plan.feedback.rounds_used
                            ));
                        }
                    }
                    Err(_) => {}
                }
            } else if remaining > 0 && plan.state == AiPlanState::Paused {
                plan.deferred_feedback_step = Some(idx);
            }
        }
        if let Some(note) = stop_note {
            self.ai.log_line(note.clone());
            if let Some(plan) = &mut self.ai.plan {
                plan.revision_log.push(note);
            }
        }
        if let Some(step) = feedback_step {
            self.ai_start_feedback(step);
            return;
        }
        self.ai_advance_plan();
    }

    /// Send the finished step's digest back to the model (round 3).
    /// The plan pauses in `AwaitingFeedback`; nothing else runs
    /// until the reply (revision or NO_REVISION) is handled.
    fn ai_start_feedback(&mut self, idx: usize) {
        let Some(plan) = &self.ai.plan else { return };
        let (title, step_title, status, step_log, remaining_titles, round, max_rounds) = {
            let step = &plan.steps[idx];
            (
                plan.title.clone(),
                if step.title.trim().is_empty() {
                    trf!("Step {}", "第 {} 步", idx + 1)
                } else {
                    step.title.clone()
                },
                match step.status {
                    AiStepStatus::Skipped => "skipped by user",
                    _ => "done",
                },
                step.result_log.clone(),
                plan.steps[plan.current..]
                    .iter()
                    .enumerate()
                    .map(|(i, s)| {
                        if s.title.trim().is_empty() {
                            trf!("Step {}", "第 {} 步", plan.current + i + 1)
                        } else {
                            s.title.clone()
                        }
                    })
                    .collect::<Vec<_>>(),
                plan.feedback.rounds_used + 1,
                plan.feedback.max_rounds,
            )
        };
        let total = self.ai.plan.as_ref().map_or(0, |p| p.steps.len());
        let digest = self.ai_digest_text();
        let message = ai::step_feedback_message(
            &title,
            idx,
            total,
            &step_title,
            status,
            &step_log,
            &digest,
            &remaining_titles,
        );
        if let Some(plan) = &mut self.ai.plan {
            plan.feedback.rounds_used += 1;
            plan.state = AiPlanState::AwaitingFeedback;
            plan.deferred_feedback_step = None;
        }
        let note = trf!(
            "Sending step {} result to the model for possible revision of the remaining steps (feedback round {}/{}). The step digest is in the execution log.",
            "正在将第 {} 步结果回传模型，以决定是否修订剩余步骤（反馈第 {}/{} 轮）。步骤摘要见执行日志。",
            idx + 1,
            round,
            max_rounds
        );
        self.ai.log_line(message.clone());
        self.ai.push("system", note);
        if ai::demo_mode() {
            // First feedback revises; later rounds answer NO_REVISION.
            let reply = if round == 1 {
                ai::demo_feedback_reply()
            } else {
                AiReply {
                    text: "[DEMO] NO_REVISION — remaining steps still right.".into(),
                    batch: None,
                }
            };
            self.ai_handle_feedback_reply(reply);
            return;
        }
        if let Err(e) = self.ai.prefs.validate() {
            let msg = trf!(
                "Plan feedback request failed ({}); continuing with the original steps.",
                "计划反馈请求失败（{}）；按原步骤继续。",
                e.message()
            );
            self.ai.push("system", msg);
            if let Some(plan) = &mut self.ai.plan {
                plan.state = AiPlanState::Running;
            }
            self.ai_advance_plan();
            return;
        }
        let messages = vec![
            ChatMessage::system(ai::system_prompt()),
            ChatMessage::user(message),
        ];
        self.ai.cancel = Arc::new(AtomicBool::new(false));
        let cancel = self.ai.cancel.clone();
        let prefs = self.ai.prefs.clone();
        let (tx, rx) = channel();
        self.ai.rx = Some(rx);
        self.ai.rx_purpose = RxPurpose::Feedback;
        self.ai.streaming_text.clear();
        std::thread::spawn(move || {
            let result = if prefs.streaming {
                let tx_delta = tx.clone();
                let mut on_delta = move |delta: &str| {
                    let _ = tx_delta.send(AiEvent::Delta(delta.to_string()));
                };
                ai::chat_streaming(&prefs, &messages, &cancel, &mut on_delta)
            } else {
                ai::chat(&prefs, &messages, &cancel)
            };
            let _ = tx.send(AiEvent::Done(result));
        });
    }

    /// Handle a feedback reply (round 3): a revised remaining-steps
    /// plan is strictly re-validated and waits for user re-approval;
    /// NO_REVISION / invalid revisions keep the original steps.
    fn ai_handle_feedback_reply(&mut self, reply: AiReply) {
        if !reply.text.trim().is_empty() {
            self.ai.push("assistant", reply.text.clone());
        }
        let max_steps = self
            .ai
            .prefs
            .max_plan_steps
            .clamp(1, ai::MAX_PLAN_STEPS as u32) as usize;
        match ai::parse_plan_revision(&reply, max_steps) {
            Ok(Some(revised)) => {
                let titles: Vec<String> = revised
                    .steps
                    .iter()
                    .enumerate()
                    .map(|(i, s)| {
                        if s.title.trim().is_empty() {
                            trf!("Step {}", "第 {} 步", i + 1)
                        } else {
                            s.title.clone()
                        }
                    })
                    .collect();
                let note = trf!(
                    "Model revised the remaining steps ({} step(s): {}). Review below and re-approve before anything runs; or keep the original steps.",
                    "模型修订了剩余步骤（{} 步：{}）。请在下方查看并重新批准后才运行；也可保留原步骤。",
                    revised.steps.len(),
                    titles.join("; ")
                );
                self.ai.log_line(note.clone());
                self.ai.push("system", note.clone());
                if let Some(plan) = &mut self.ai.plan {
                    plan.pending_revision = Some(
                        revised
                            .steps
                            .into_iter()
                            .map(|s| AiPlanStepUi {
                                title: s.title,
                                commands: s.commands,
                                status: AiStepStatus::Pending,
                                undo_depth_after: None,
                                result_log: Vec::new(),
                            })
                            .collect(),
                    );
                    plan.state = AiPlanState::AwaitingReapproval;
                    plan.revision_log.push(note);
                }
            }
            Ok(None) => {
                let note = trf!(
                    "Feedback stopped: {}; continuing with the planned steps.",
                    "反馈已停止：{}；按原计划步骤继续。",
                    tr(ai::FeedbackStop::NoRevision.label())
                );
                self.ai.log_line(note.clone());
                if let Some(plan) = &mut self.ai.plan {
                    plan.state = AiPlanState::Running;
                    plan.revision_log.push(note);
                }
                self.ai_advance_plan();
            }
            Err(reason) => {
                let note = trf!(
                    "Proposed plan revision rejected ({}); continuing with the original steps.",
                    "提议的计划修订已被拒绝（{}）；按原步骤继续。",
                    reason
                );
                self.ai.log_line(note.clone());
                self.ai.push("system", note.clone());
                if let Some(plan) = &mut self.ai.plan {
                    plan.state = AiPlanState::Running;
                    plan.revision_log.push(note);
                }
                self.ai_advance_plan();
            }
        }
    }

    /// Re-approve a revised remaining-steps plan (round 3).
    fn ai_approve_revision(&mut self) {
        let Some(plan) = &mut self.ai.plan else {
            return;
        };
        if plan.state != AiPlanState::AwaitingReapproval {
            return;
        }
        if let Some(revised) = plan.pending_revision.take() {
            let n = revised.len();
            plan.steps.truncate(plan.current);
            plan.steps.extend(revised);
            plan.state = AiPlanState::Running;
            let note = trf!(
                "Revised remaining steps approved ({} step(s)); continuing.",
                "修订后的剩余步骤已批准（{} 步）；继续执行。",
                n
            );
            plan.revision_log.push(note.clone());
            self.ai.push("system", note);
        }
        self.ai_advance_plan();
    }

    /// Keep the original remaining steps instead of the revision.
    fn ai_discard_revision(&mut self) {
        let Some(plan) = &mut self.ai.plan else {
            return;
        };
        if plan.state != AiPlanState::AwaitingReapproval {
            return;
        }
        plan.pending_revision = None;
        plan.state = AiPlanState::Running;
        let note = tr("Revision discarded; original remaining steps kept.").to_string();
        plan.revision_log.push(note.clone());
        self.ai.push("system", note);
        self.ai_advance_plan();
    }

    fn ai_pause_plan(&mut self) {
        if let Some(plan) = &mut self.ai.plan
            && plan.state == AiPlanState::Running
        {
            plan.state = AiPlanState::Paused;
        }
    }

    fn ai_resume_plan(&mut self) {
        let deferred = match &mut self.ai.plan {
            Some(plan) if plan.state == AiPlanState::Paused => {
                plan.state = AiPlanState::Running;
                plan.deferred_feedback_step.take()
            }
            _ => return,
        };
        // A step already previewed keeps its pending preview.
        if self.ai.pending.is_some() {
            return;
        }
        if let Some(idx) = deferred {
            let remaining = self
                .ai
                .plan
                .as_ref()
                .map_or(0, |p| p.steps.len().saturating_sub(p.current));
            let may = self
                .ai
                .plan
                .as_ref()
                .is_some_and(|p| p.feedback.may_ask(remaining).is_ok());
            if may {
                self.ai_start_feedback(idx);
                return;
            }
        }
        self.ai_advance_plan();
    }

    fn ai_stop_plan(&mut self) {
        if let Some(plan) = &mut self.ai.plan {
            plan.state = AiPlanState::Stopped;
            plan.pending_revision = None;
            plan.revision_log.push(trf!(
                "Feedback stopped: {}.",
                "反馈已停止：{}。",
                tr(ai::FeedbackStop::UserStop.label())
            ));
        }
        if self
            .ai
            .pending
            .as_ref()
            .is_some_and(|p| p.step_index.is_some())
        {
            self.ai.pending = None;
        }
        self.ai.push("system", tr("Plan stopped.").to_string());
    }

    /// Roll back the most recent completed mutating plan step (only
    /// while nothing else was edited since — undo-stack depth match).
    fn ai_rollback_plan_step(&mut self) {
        let Some(plan) = &self.ai.plan else { return };
        let depth = self.history.undo_depth();
        let target = plan
            .steps
            .iter()
            .rposition(|s| s.status == AiStepStatus::Done && s.undo_depth_after == Some(depth));
        let Some(idx) = target else {
            return;
        };
        if self.edit_locked() {
            self.ai.push(
                "system",
                tr("Model editing is locked while a background job runs.").to_string(),
            );
            return;
        }
        self.do_undo();
        if let Some(plan) = &mut self.ai.plan {
            plan.steps[idx].status = AiStepStatus::RolledBack;
            plan.steps[idx].undo_depth_after = None;
            plan.state = AiPlanState::Paused;
            plan.current = idx;
        }
        self.ai.push(
            "system",
            trf!(
                "Plan step {} rolled back (one undo). Plan paused.",
                "计划第 {} 步已回滚（一步撤销）。计划已暂停。",
                idx + 1
            ),
        );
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

impl ViewportApp {
    /// Open the AI pane on the template library (Ribbon / palette).
    pub(crate) fn open_ai_templates(&mut self) {
        self.ai.open = true;
        self.ai.show_templates = true;
    }

    /// Request a viewport screenshot for AI attachment (Ribbon /
    /// palette); the reply is drained in `ai_tick`.
    pub(crate) fn ai_request_screenshot(&mut self, ctx: &egui::Context) {
        self.ai.open = true;
        super::screenshot::request_ai(ctx);
    }

    /// Preview the picker template through the same dry-run /
    /// preview-confirm path as an AI proposal (round 3).
    fn ai_preview_template(&mut self) {
        // Parse the length-list buffers first; a bad list is shown,
        // never silently replaced.
        let parse = |text: &str| -> Result<Vec<f64>, String> {
            if text.trim().is_empty() {
                return Ok(Vec::new());
            }
            viewport_poc::wizards::parse_lengths(text)
        };
        let parsed = (|| -> Result<(), String> {
            match self.ai.template_kind.as_str() {
                "frame" => {
                    self.ai.prefs.templates.frame_x_bays_m = parse(&self.ai.frame_bays_text)?;
                    self.ai.prefs.templates.frame_storeys_m = parse(&self.ai.frame_storeys_text)?;
                    self.ai.prefs.templates.frame_y_bays_m = parse(&self.ai.frame_y_bays_text)?;
                }
                "continuous_bridge" => {
                    self.ai.prefs.templates.bridge_spans_m = parse(&self.ai.bridge_spans_text)?;
                }
                _ => {}
            }
            Ok(())
        })();
        if let Err(e) = parsed {
            self.ai.push(
                "system",
                trf!("Template parameters invalid: {e}", "模板参数无效：{e}"),
            );
            return;
        }
        self.persist_settings();
        let cmd = ai::template_command_from_prefs(
            &self.ai.template_kind.clone(),
            &self.ai.prefs.templates.clone(),
            self.ai.template_replace,
        );
        let batch = AiBatch {
            commands: vec![cmd],
            reply: String::new(),
            plan: None,
        };
        self.ai_handle_reply(AiReply {
            text: String::new(),
            batch: Some(batch),
        });
    }
}

/// Template library picker (round 3): parameters are GUI-editable,
/// persisted in AI settings, range-validated by the same command
/// validation, and preview-confirmed as one undo step.
fn show_template_picker(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let before = app.ai.prefs.templates.clone();
    ui.horizontal_wrapped(|ui| {
        for (kind, label) in [
            ("frame", "Frame template"),
            ("continuous_bridge", "Continuous-beam bridge template"),
            ("truss", "Truss template"),
            ("bent", "Bent template"),
        ] {
            if ui
                .selectable_label(app.ai.template_kind == kind, tr(label))
                .clicked()
            {
                app.ai.template_kind = kind.to_string();
            }
        }
    });
    let t = &mut app.ai.prefs.templates;
    match app.ai.template_kind.as_str() {
        "frame" => {
            ui.horizontal(|ui| {
                ui.label(tr("X bays (m, comma list)"));
                ui.text_edit_singleline(&mut app.ai.frame_bays_text);
            });
            ui.horizontal(|ui| {
                ui.label(tr("Storeys (m, comma list)"));
                ui.text_edit_singleline(&mut app.ai.frame_storeys_text);
            });
            ui.horizontal(|ui| {
                ui.label(tr("Y bays (m, empty = plane frame)"));
                ui.text_edit_singleline(&mut app.ai.frame_y_bays_text);
            });
        }
        "continuous_bridge" => {
            ui.horizontal(|ui| {
                ui.label(tr("Spans (m, comma list)"));
                ui.text_edit_singleline(&mut app.ai.bridge_spans_text);
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Pier height (m)"));
                ui.add(
                    egui::DragValue::new(&mut t.bridge_pier_height_m)
                        .range(0.0..=500.0)
                        .speed(0.5),
                );
                ui.label(tr("Divisions per span"));
                ui.add(
                    egui::DragValue::new(&mut t.bridge_divisions)
                        .range(1..=100)
                        .speed(1.0),
                );
            });
            ui.label(theme::small(tr(
                "Single girder line with pier columns (partial: no deck width, bearings or prestress).",
            )));
        }
        "truss" => {
            ui.horizontal_wrapped(|ui| {
                for kind in ["pratt", "howe", "warren", "k"] {
                    if ui.selectable_label(t.truss_kind == kind, kind).clicked() {
                        t.truss_kind = kind.to_string();
                    }
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Span (m)"));
                ui.add(
                    egui::DragValue::new(&mut t.truss_span_m)
                        .range(0.1..=1000.0)
                        .speed(0.5),
                );
                ui.label(tr("Height (m)"));
                ui.add(
                    egui::DragValue::new(&mut t.truss_height_m)
                        .range(0.1..=1000.0)
                        .speed(0.1),
                );
                ui.label(tr("Panels"));
                ui.add(
                    egui::DragValue::new(&mut t.truss_panels)
                        .range(2..=200)
                        .speed(1.0),
                );
            });
        }
        _ => {
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Span (m)"));
                ui.add(
                    egui::DragValue::new(&mut t.bent_span_m)
                        .range(0.1..=1000.0)
                        .speed(0.5),
                );
                ui.label(tr("Height (m)"));
                ui.add(
                    egui::DragValue::new(&mut t.bent_height_m)
                        .range(0.1..=1000.0)
                        .speed(0.1),
                );
                ui.label(tr("Frame spacing (m)"));
                ui.add(
                    egui::DragValue::new(&mut t.bent_spacing_m)
                        .range(0.1..=1000.0)
                        .speed(0.5),
                );
                ui.label(tr("Frames"));
                ui.add(
                    egui::DragValue::new(&mut t.bent_frames)
                        .range(1..=100)
                        .speed(1.0),
                );
            });
            ui.label(theme::small(tr(
                "Fixed-base columns, hinged roof beam, longitudinal eave beams (partial).",
            )));
        }
    }
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(
            &mut app.ai.template_replace,
            tr("Replace existing geometry"),
        );
        if ui.button(tr("Preview template")).clicked() {
            app.ai_preview_template();
        }
    });
    ui.label(theme::small(tr(
        "Templates are previewed for confirmation and applied as one undo step, exactly like AI-proposed commands. Parameters persist in AI settings.",
    )));
    if app.ai.prefs.templates != before {
        app.persist_settings();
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
        ui.checkbox(&mut app.ai.prefs.streaming, tr("Stream replies (SSE)"));
        ui.label(tr("Max plan steps"));
        ui.add(
            egui::DragValue::new(&mut app.ai.prefs.max_plan_steps)
                .range(1..=20)
                .speed(1.0),
        );
        ui.label(tr("Max feedback rounds (0 = off)"));
        ui.add(
            egui::DragValue::new(&mut app.ai.prefs.max_feedback_rounds)
                .range(0..=10)
                .speed(1.0),
        );
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Screenshot max size (KiB)"));
        ui.add(
            egui::DragValue::new(&mut app.ai.prefs.screenshot_max_kb)
                .range(64..=8192)
                .speed(16.0),
        );
        ui.label(tr("Screenshot max side (px)"));
        ui.add(
            egui::DragValue::new(&mut app.ai.prefs.screenshot_max_dim)
                .range(320..=4096)
                .speed(10.0),
        );
    });
    ui.label(theme::small(tr(
        "Plan feedback: after each step the result digest goes back to the model, which may revise the remaining steps; revisions need your re-approval. Screenshot: the whole window is captured as PNG, downscaled to the caps above, previewed in the panel, and sent only to the configured endpoint when you press Send (needs a multimodal model).",
    )));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Reset AI numeric settings")).clicked() {
            let d = AiPrefs::default();
            app.ai.prefs.temperature = d.temperature;
            app.ai.prefs.timeout_secs = d.timeout_secs;
            app.ai.prefs.streaming = d.streaming;
            app.ai.prefs.max_plan_steps = d.max_plan_steps;
            app.ai.prefs.max_feedback_rounds = d.max_feedback_rounds;
            app.ai.prefs.screenshot_max_kb = d.screenshot_max_kb;
            app.ai.prefs.screenshot_max_dim = d.screenshot_max_dim;
        }
        if ui.button(tr("Reset template parameters")).clicked() {
            app.ai.prefs.templates = ai::TemplatePrefs::default();
            let t = &app.ai.prefs.templates;
            let fmt_list = |v: &[f64]| {
                v.iter()
                    .map(|x| format!("{x}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            };
            app.ai.frame_bays_text = fmt_list(&t.frame_x_bays_m);
            app.ai.frame_storeys_text = fmt_list(&t.frame_storeys_m);
            app.ai.frame_y_bays_text = fmt_list(&t.frame_y_bays_m);
            app.ai.bridge_spans_text = fmt_list(&t.bridge_spans_m);
        }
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
        "Model changes are previewed for your confirmation; queries run automatically. Multi-step plans are approved first, then confirmed step by step; after each step the result digest goes back to the model, which may revise the remaining steps for your re-approval (feedback rounds in AI settings, 0 = off).",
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
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut app.ai.show_digest, tr("Preview result digest"));
        if ui
            .add_enabled(!app.ai.busy(), egui::Button::new(tr("Interpret results")))
            .clicked()
        {
            let ctx = ui.ctx().clone();
            app.ai_interpret(&ctx);
        }
    });
    if app.ai.show_digest {
        let digest = app.ai_digest_text();
        let preview = ai::interpretation_message(
            &digest,
            if app.ai.input.trim().is_empty() {
                ""
            } else {
                app.ai.input.trim()
            },
        );
        egui::ScrollArea::vertical()
            .id_salt("ai_digest_preview")
            .max_height(160.0)
            .show(ui, |ui| {
                ui.label(theme::small(tr(
                    "Exact interpretation message that will be sent (system prompt not shown):",
                )));
                ui.label(theme::mono(preview));
            });
    }
    // Template library picker (round 3): same preview-confirm path
    // as an AI-proposed create_template command.
    ui.checkbox(&mut app.ai.show_templates, tr("Template library"));
    if app.ai.show_templates {
        show_template_picker(app, ui);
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
                if !app.ai.streaming_text.is_empty() {
                    ui.label(theme::small(tr("AI")));
                    ui.label(theme::body(app.ai.streaming_text.clone()));
                }
            }
        });
    // Multi-step plan (round 2).  Snapshot for display so the
    // buttons below can mutate the app.
    if let Some(plan) = app.ai.plan.clone() {
        ui.separator();
        ui.label(theme::header(trf!(
            "Plan: {}",
            "计划：{}",
            plan.title.clone()
        )));
        for (i, step) in plan.steps.iter().enumerate() {
            let mark = match step.status {
                AiStepStatus::Pending => "○",
                AiStepStatus::AwaitingConfirm => "◐",
                AiStepStatus::Done => "●",
                AiStepStatus::Skipped => "↷",
                AiStepStatus::Failed => "✗",
                AiStepStatus::RolledBack => "R",
            };
            let title = if step.title.trim().is_empty() {
                trf!("Step {}", "第 {} 步", i + 1)
            } else {
                step.title.clone()
            };
            ui.label(theme::body(format!(
                "{mark} {}. {title} ({} {})",
                i + 1,
                step.commands.len(),
                tr("commands")
            )));
        }
        if !plan.revision_log.is_empty() {
            ui.label(theme::small(tr("Plan revision log")));
            for line in &plan.revision_log {
                ui.label(theme::small(line.clone()));
            }
        }
        if let Some(revised) = &plan.pending_revision {
            ui.label(theme::header(tr(
                "Revised remaining steps (not approved yet)",
            )));
            for (i, step) in revised.iter().enumerate() {
                let title = if step.title.trim().is_empty() {
                    trf!("Step {}", "第 {} 步", i + 1)
                } else {
                    step.title.clone()
                };
                ui.label(theme::body(format!(
                    "→ {}. {title} ({} {})",
                    i + 1,
                    step.commands.len(),
                    tr("commands")
                )));
            }
        }
        ui.horizontal_wrapped(|ui| {
            match plan.state {
                AiPlanState::AwaitingApproval => {
                    if ui.button(tr("Approve plan and start")).clicked() {
                        app.ai_approve_plan();
                    }
                    if ui.button(tr("Discard plan")).clicked() {
                        app.ai.plan = None;
                    }
                }
                AiPlanState::Running => {
                    if ui.button(tr("Pause plan")).clicked() {
                        app.ai_pause_plan();
                    }
                    if ui.button(tr("Stop plan")).clicked() {
                        app.ai_stop_plan();
                    }
                }
                AiPlanState::Paused => {
                    if ui.button(tr("Resume plan")).clicked() {
                        app.ai_resume_plan();
                    }
                    if ui.button(tr("Stop plan")).clicked() {
                        app.ai_stop_plan();
                    }
                }
                AiPlanState::AwaitingFeedback => {
                    ui.spinner();
                    ui.label(tr("Waiting for plan feedback…"));
                    if ui.button(tr("Stop plan")).clicked() {
                        app.ai_stop_plan();
                    }
                }
                AiPlanState::AwaitingReapproval => {
                    if ui
                        .button(tr("Approve revised steps and continue"))
                        .clicked()
                    {
                        app.ai_approve_revision();
                    }
                    if ui.button(tr("Keep original steps")).clicked() {
                        app.ai_discard_revision();
                    }
                    if ui.button(tr("Stop plan")).clicked() {
                        app.ai_stop_plan();
                    }
                }
                AiPlanState::Done | AiPlanState::Stopped => {
                    if ui.button(tr("Clear plan")).clicked() {
                        app.ai.plan = None;
                    }
                }
            }
            let depth = app.history.undo_depth();
            let can_rollback = app.ai.plan.as_ref().is_some_and(|plan| {
                plan.steps
                    .iter()
                    .any(|s| s.status == AiStepStatus::Done && s.undo_depth_after == Some(depth))
            });
            if ui
                .add_enabled(can_rollback, egui::Button::new(tr("Undo last plan step")))
                .clicked()
            {
                app.ai_rollback_plan_step();
            }
        });
    }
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
                app.ai_discard_pending();
            }
        });
    }
    ui.separator();
    // Screenshot attachment (round 3): thumbnail preview +
    // disclosure before anything is sent.
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                !app.ai.busy(),
                egui::Button::new(tr("Attach viewport screenshot")),
            )
            .clicked()
        {
            let ctx = ui.ctx().clone();
            super::screenshot::request_ai(&ctx);
        }
        if app.ai.attachment.is_some() && ui.button(tr("Remove screenshot")).clicked() {
            app.ai.attachment = None;
        }
    });
    if let Some(att) = &mut app.ai.attachment {
        let texture = att.texture.get_or_insert_with(|| {
            let pixels: Vec<egui::Color32> = att
                .thumb_rgba
                .chunks_exact(4)
                .map(|c| egui::Color32::from_rgba_unmultiplied(c[0], c[1], c[2], c[3]))
                .collect();
            ui.ctx().load_texture(
                "ai_screenshot_thumb",
                egui::ColorImage::new(
                    [att.thumb_width as usize, att.thumb_height as usize],
                    pixels,
                ),
                egui::TextureOptions::LINEAR,
            )
        });
        let max_w = (ui.available_width() - 8.0).clamp(120.0, 360.0);
        let scale = (max_w / att.thumb_width.max(1) as f32).min(1.0);
        let size = egui::vec2(
            att.thumb_width as f32 * scale,
            att.thumb_height as f32 * scale,
        );
        ui.image((texture.id(), size));
        ui.label(theme::small(trf!(
            "Screenshot ready: {}×{} px, {} KiB PNG. It will leave this machine to the configured endpoint ({}) when you press Send. Needs a multimodal model; a text-only model will reject it.",
            "截图就绪：{}×{} px，{} KiB PNG。点击发送后它将离开本机、发往所配置的端点（{}）。需要多模态模型；纯文本模型会拒绝。",
            att.image.width,
            att.image.height,
            att.image.bytes.div_ceil(1024),
            app.ai.prefs.normalized_base()
        )));
    }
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
            app.ai.plan = None;
            app.ai.attachment = None;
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
        if std::env::var("NX_AI_DEMO_PLAN").as_deref() == Ok("1") {
            app.ai.push("user", tr("Plan demo").to_string());
            app.ai_handle_reply(ai::demo_plan_reply());
            if std::env::var("NX_AI_DEMO_PLAN_APPROVED").as_deref() == Ok("1") {
                app.ai_approve_plan();
            }
            if std::env::var("NX_AI_DEMO_FEEDBACK").as_deref() == Ok("1") {
                // Confirm step 1: feedback fires synchronously in
                // demo mode and lands on the re-approval state.
                app.ai_confirm_pending();
            }
        } else if std::env::var("NX_AI_DEMO_TEMPLATE").as_deref() == Ok("1") {
            app.ai.show_templates = true;
            app.ai.push("user", tr("Template demo").to_string());
            app.ai_handle_reply(ai::demo_template_reply());
        } else if std::env::var("NX_AI_DEMO_SCREENSHOT").as_deref() == Ok("1") {
            // Synthetic gradient capture (mock, documented): the
            // attachment preview path without a real screenshot.
            let (w, h) = (320u32, 200u32);
            let mut rgba = Vec::with_capacity((w * h * 4) as usize);
            for y in 0..h {
                for x in 0..w {
                    rgba.extend_from_slice(&[(x * 255 / w) as u8, (y * 255 / h) as u8, 180, 255]);
                }
            }
            if let Ok(prepared) = ai::prepare_screenshot(
                w,
                h,
                &rgba,
                app.ai.prefs.screenshot_max_dim,
                app.ai.prefs.screenshot_max_kb,
            ) {
                app.ai.attachment = Some(AiAttachment {
                    image: prepared.image,
                    thumb_width: prepared.thumb_width,
                    thumb_height: prepared.thumb_height,
                    thumb_rgba: prepared.thumb_rgba,
                    texture: None,
                });
            }
            app.ai.push(
                "system",
                tr("[DEMO] Synthetic screenshot attached (mock gradient, no capture).").to_string(),
            );
        } else if std::env::var("NX_AI_DEMO_INTERPRET").as_deref() == Ok("1") {
            app.ai.show_digest = true;
            app.ai
                .push("user", tr("Interpret the current results").to_string());
            app.ai_handle_reply(ai::demo_interpret_reply());
        } else {
            app.ai
                .push("user", tr("Add a cantilever beam demo").to_string());
            let reply = ai::demo_reply();
            app.ai_handle_reply(reply);
        }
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

    #[test]
    fn plan_approve_step_confirm_skip_and_rollback() {
        let mut app = empty_app();
        // Seed a model so step 1 (modal config) and step 2
        // (combination) apply; step 3 is query-only.
        app.ai_handle_reply(ai::demo_reply());
        app.ai_confirm_pending();
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 2);
        app.ai_handle_reply(ai::demo_plan_reply());
        let plan = app.ai.plan.as_ref().unwrap();
        assert_eq!(plan.state, AiPlanState::AwaitingApproval);
        assert_eq!(plan.steps.len(), 3);
        assert!(app.ai.pending.is_none(), "nothing runs before approval");
        app.ai_approve_plan();
        // Step 1 is mutating → preview-confirm.
        let pending = app.ai.pending.as_ref().unwrap();
        assert_eq!(pending.step_index, Some(0));
        app.ai_confirm_pending();
        assert!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .loads()
                .analysis
                .eigen
                .is_some()
        );
        // Step 2 preview: discard = skip, plan advances to step 3
        // (run + digest auto-run; analysis job starts in background).
        assert_eq!(app.ai.pending.as_ref().unwrap().step_index, Some(1));
        app.ai_discard_pending();
        let plan = app.ai.plan.as_ref().unwrap();
        assert_eq!(plan.steps[0].status, AiStepStatus::Done);
        assert_eq!(plan.steps[1].status, AiStepStatus::Skipped);
        assert_eq!(plan.steps[2].status, AiStepStatus::Done);
        assert_eq!(plan.state, AiPlanState::Done);
        assert!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .combinations()
                .is_empty(),
            "skipped step applied nothing"
        );
        // Rollback of step 1 (nothing edited since): one undo.
        // Step 3 started an analysis job; cancel it first (editing
        // is locked while a job runs).
        app.cancel_job();
        app.ai_rollback_plan_step();
        let plan = app.ai.plan.as_ref().unwrap();
        assert_eq!(plan.steps[0].status, AiStepStatus::RolledBack);
        assert_eq!(plan.state, AiPlanState::Paused);
        assert!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .loads()
                .analysis
                .eigen
                .is_none()
        );
    }

    #[test]
    fn plan_over_max_steps_rejected_and_interpret_demo_previews() {
        let mut app = empty_app();
        app.ai.prefs.max_plan_steps = 2;
        app.ai_handle_reply(ai::demo_plan_reply());
        assert!(app.ai.plan.is_none(), "3 steps > max 2 rejected whole");
        assert!(
            app.ai
                .history
                .iter()
                .any(|e| e.text.contains("rejected") || e.text.contains("拒绝"))
        );
        // Interpretation fix proposals still preview-confirm.
        app.ai_handle_reply(ai::demo_interpret_reply());
        assert!(app.ai.pending.is_some());
        assert!(app.project.model.is_none(), "nothing applied yet");
    }

    #[test]
    fn plan_feedback_revision_reapprove_and_discard() {
        // Seed + plan; step 1 confirmed.  No API key configured, so
        // the automatic feedback request fails validation and the
        // original steps continue (feedback never blocks the plan).
        let mut app = empty_app();
        app.ai_handle_reply(ai::demo_reply());
        app.ai_confirm_pending();
        app.ai_handle_reply(ai::demo_plan_reply());
        app.ai_approve_plan();
        app.ai_confirm_pending(); // step 1 done → feedback attempt
        let plan = app.ai.plan.as_ref().unwrap();
        assert_eq!(plan.feedback.rounds_used, 1);
        assert_eq!(plan.state, AiPlanState::Running);
        assert_eq!(app.ai.pending.as_ref().unwrap().step_index, Some(1));
        // Simulate the model replying with a revision (mock fixture):
        // it must wait for re-approval, nothing runs yet.
        app.ai.pending = None;
        if let Some(plan) = &mut app.ai.plan {
            plan.state = AiPlanState::AwaitingFeedback;
        }
        app.ai_handle_feedback_reply(ai::demo_feedback_reply());
        let plan = app.ai.plan.as_ref().unwrap();
        assert_eq!(plan.state, AiPlanState::AwaitingReapproval);
        assert_eq!(plan.pending_revision.as_ref().unwrap().len(), 2);
        assert!(!plan.revision_log.is_empty());
        assert!(app.ai.pending.is_none(), "revision not running yet");
        // Re-approve: remaining steps replaced, revised step 1
        // (combination) previews for confirmation.
        app.ai_approve_revision();
        let plan = app.ai.plan.as_ref().unwrap();
        assert_eq!(plan.steps.len(), 3, "1 done + 2 revised");
        assert!(plan.steps[1].title.contains("revised"));
        assert_eq!(app.ai.pending.as_ref().unwrap().step_index, Some(1));
        app.ai_confirm_pending();
        assert_eq!(
            app.project.model.as_ref().unwrap().combinations().len(),
            1,
            "revised combination applied after confirm"
        );
        app.cancel_job();
    }

    #[test]
    fn plan_feedback_disabled_and_revision_discarded() {
        let mut app = empty_app();
        app.ai.prefs.max_feedback_rounds = 0;
        app.ai_handle_reply(ai::demo_reply());
        app.ai_confirm_pending();
        app.ai_handle_reply(ai::demo_plan_reply());
        app.ai_approve_plan();
        app.ai_confirm_pending();
        let plan = app.ai.plan.as_ref().unwrap();
        assert_eq!(plan.feedback.rounds_used, 0, "0 = feedback off");
        // Discard path keeps original remaining steps.
        app.ai.pending = None;
        if let Some(plan) = &mut app.ai.plan {
            plan.state = AiPlanState::AwaitingFeedback;
            // Feedback precedes the next step's preview in the real
            // flow, so the step is still Pending there.
            plan.steps[1].status = AiStepStatus::Pending;
        }
        let original: Vec<String> = app
            .ai
            .plan
            .as_ref()
            .unwrap()
            .steps
            .iter()
            .map(|s| s.title.clone())
            .collect();
        app.ai_handle_feedback_reply(ai::demo_feedback_reply());
        app.ai_discard_revision();
        let plan = app.ai.plan.as_ref().unwrap();
        assert_eq!(plan.state, AiPlanState::Running);
        assert_eq!(
            plan.steps
                .iter()
                .map(|s| s.title.clone())
                .collect::<Vec<_>>(),
            original
        );
        assert_eq!(app.ai.pending.as_ref().unwrap().step_index, Some(1));
    }

    #[test]
    fn template_picker_previews_and_screenshot_attaches() {
        let mut app = empty_app();
        app.open_ai_templates();
        assert!(app.ai.open && app.ai.show_templates);
        app.ai_preview_template(); // default frame template
        assert!(app.ai.pending.is_some(), "template previews first");
        assert!(app.project.model.is_none(), "nothing applied yet");
        app.ai_confirm_pending();
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 16);
        assert_eq!(app.history.undo_depth(), 1, "one undo step");
        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 0);
        // Screenshot attachment: synthetic image → preview state,
        // nothing sent (no busy request, attachment held).
        let img = egui::ColorImage::filled([64, 48], egui::Color32::from_rgb(10, 20, 30));
        app.ai_attach_screenshot(&img);
        let att = app.ai.attachment.as_ref().expect("attachment held");
        assert_eq!(att.image.media_type, "image/png");
        assert!(att.thumb_width > 0);
        assert!(!app.ai.busy(), "attach does not send");
    }

    #[test]
    fn run_design_auto_runs_and_query_design_answers() {
        let mut app = empty_app();
        let batch =
            ai::parse_batch_json(r#"{"commands":[{"op":"query_design","kind":"steel"}]}"#).unwrap();
        app.ai_handle_reply(AiReply {
            text: String::new(),
            batch: Some(batch),
        });
        assert!(app.ai.pending.is_none(), "query auto-runs");
        assert!(
            app.ai
                .history
                .iter()
                .any(|e| e.text.contains("run_design") || e.text.contains("Steel")),
            "{:?}",
            app.ai.history.iter().map(|e| &e.text).collect::<Vec<_>>()
        );
        // run_design with no model: explicit note, no panic, no job.
        let batch =
            ai::parse_batch_json(r#"{"commands":[{"op":"run_design","kind":"steel"}]}"#).unwrap();
        app.ai_handle_reply(AiReply {
            text: String::new(),
            batch: Some(batch),
        });
        assert!(app.ai.pending.is_none());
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
