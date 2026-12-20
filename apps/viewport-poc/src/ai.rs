//! AI assistant (AI rounds 1–2): OpenAI-compatible chat client, typed
//! command schema and atomic application to the editable model.
//!
//! Round 2 adds: analysis-configuration commands (`set_analysis`,
//! load-combination CRUD, `run_analysis` kinds), a structured result
//! digest for interpretation (`query_results` kind `digest`, NG list
//! with locations), multi-step plans (the model proposes steps, the
//! user approves the plan, then each step is preview-confirmed /
//! auto-run exactly like a round-1 batch), and SSE streaming output
//! with a non-streaming fallback.  Round-1 safety rules are unchanged:
//! key local-only, preview-confirm model changes, queries auto-run,
//! context previewable before sending.
//!
//! Design decisions (yan-approved plan, 2026-12-18):
//!
//! * **OpenAI-compatible API only** — `POST {base_url}/chat/completions`
//!   with presets for OpenAI / DeepSeek / 通义千问 (DashScope compatible
//!   mode) / Kimi (Moonshot) / Ollama; every field stays editable, so any
//!   other compatible endpoint works too.
//! * **Preview-confirm before model changes, queries auto-run.**  A batch
//!   containing a mutating command is dry-run on a clone and shown as
//!   human-readable lines; nothing touches the real model until the user
//!   confirms, and then the whole batch applies atomically as **one**
//!   undo step.  A batch with only queries / `run_analysis` runs at once.
//! * **Model summary context is sent by default**, is viewable verbatim
//!   before sending, and can be switched off.  Data goes only to the
//!   user-configured endpoint; there is no other network traffic.
//! * **The API key lives only in the local app settings**
//!   ([`AiPrefs::api_key`], an additive `AppSettings` field).  It is never
//!   written into a project file, a log, a report or a prompt, and the UI
//!   masks it.  Limitation, stated in the UI and the manual: the settings
//!   file stores it as **plaintext** on this machine (no OS keychain in
//!   round 1).
//!
//! Units at the AI boundary: coordinates / thickness in **metres**,
//! forces in **kN**, moments in **kN·m**, distributed loads in **kN/m**,
//! Z up.  The model itself stores SI base units (m, N, Pa — see
//! `structural_model::units`), so loads are scaled by 1000 on the way in
//! and results are scaled back on the way out.
//!
//! Honest partials (round 2): streaming is best-effort (SSE when the
//! provider honours `stream: true`, otherwise the whole reply arrives
//! at once; streamed `tool_calls` fragments are accumulated but some
//! providers only stream text — the JSON-block format always works),
//! multi-step plans are proposed in one reply and executed step by
//! step under user control (the model is not re-asked between steps,
//! so a plan cannot react to intermediate results — partial),
//! tool-calling is best-effort (a `tools` definition is sent and
//! `tool_calls` are parsed when the provider returns them, with a
//! no-tools retry on HTTP 400), and cancelling a non-streaming request
//! stops the UI from waiting but cannot abort it at the provider (a
//! streaming request is aborted by dropping the response body; the
//! configured timeout bounds both).

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use serde::{Deserialize, Serialize};

use structural_analysis::FrameAnalysisResult3D;
use structural_model::dynamics::{BucklingControl, BucklingTerm};
use structural_model::edit_model::{
    ComboTerm, CopyOptions, EditModel, EditSelection, LoadCaseId, MemberId, MemberPointLoad3D,
    MemberUniformLoad3D, NodalLoadSpec, NodeId, SupportSpec, TransformMode, TransformSpec,
};
use structural_model::properties::{MaterialId, SectionId};

use crate::i18n::tr;
use crate::trf;

/// Maximum commands accepted in one batch.
pub const MAX_COMMANDS: usize = 200;
/// Hard cap on multi-step plan length (the GUI-editable
/// [`AiPrefs::max_plan_steps`] can only lower it).
pub const MAX_PLAN_STEPS: usize = 20;
/// Maximum ids accepted in one id list.
pub const MAX_IDS: usize = 500;
/// Coordinate bound (m) — generous, only catches nonsense / unit slips.
const MAX_COORD: f64 = 1.0e6;
/// Load bound at the AI boundary (kN, kN·m or kN/m).
const MAX_LOAD: f64 = 1.0e7;

// ── Settings ───────────────────────────────────────────────────────────

/// One provider preset: fills `base_url` / `model` (both stay editable).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AiPreset {
    pub id: &'static str,
    /// Display name (proper noun; shown as-is in both languages).
    pub name: &'static str,
    pub base_url: &'static str,
    pub model: &'static str,
    /// Whether this preset normally needs an API key (Ollama does not).
    pub needs_key: bool,
}

/// Built-in presets.  Base URLs are the providers' documented
/// OpenAI-compatible endpoints; model names are editable defaults (the
/// user picks whatever their account / local install actually serves).
pub const AI_PRESETS: &[AiPreset] = &[
    AiPreset {
        id: "openai",
        name: "OpenAI",
        base_url: "https://api.openai.com/v1",
        model: "gpt-4o-mini",
        needs_key: true,
    },
    AiPreset {
        id: "deepseek",
        name: "DeepSeek",
        base_url: "https://api.deepseek.com/v1",
        model: "deepseek-chat",
        needs_key: true,
    },
    AiPreset {
        id: "qwen",
        name: "通义千问 (DashScope)",
        base_url: "https://dashscope.aliyuncs.com/compatible-mode/v1",
        model: "qwen-plus",
        needs_key: true,
    },
    AiPreset {
        id: "kimi",
        name: "Kimi (Moonshot)",
        base_url: "https://api.moonshot.cn/v1",
        model: "moonshot-v1-8k",
        needs_key: true,
    },
    AiPreset {
        id: "ollama",
        name: "Ollama (local)",
        base_url: "http://localhost:11434/v1",
        model: "llama3.1",
        needs_key: false,
    },
    AiPreset {
        id: "custom",
        name: "Custom",
        base_url: "",
        model: "",
        needs_key: true,
    },
];

pub fn preset_by_id(id: &str) -> Option<&'static AiPreset> {
    AI_PRESETS.iter().find(|p| p.id == id)
}

/// Persisted AI preferences (additive `AppSettings` field; absent in
/// older settings files → defaults; written only when non-default).
#[derive(Clone, PartialEq, Serialize, Deserialize)]
pub struct AiPrefs {
    /// Preset id (`openai` / `deepseek` / `qwen` / `kimi` / `ollama` /
    /// `custom`); informational once the fields below are edited.
    #[serde(default = "default_preset")]
    pub preset: String,
    /// OpenAI-compatible base URL, e.g. `https://api.openai.com/v1`.
    #[serde(default = "default_base_url")]
    pub base_url: String,
    /// API key.  Local settings file only — never in a project, log,
    /// report or prompt.  Plaintext at rest (round-1 limitation).
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub api_key: String,
    /// Model name as the provider knows it.
    #[serde(default = "default_model")]
    pub model: String,
    /// Sampling temperature (0–2; low = steadier command JSON).
    #[serde(default = "default_temperature")]
    pub temperature: f64,
    /// Whole-request timeout in seconds (5–600).
    #[serde(default = "default_timeout_secs")]
    pub timeout_secs: u64,
    /// Stream the reply token-by-token (SSE) when the provider
    /// supports it; falls back to a whole-reply request (round 2).
    #[serde(default = "default_streaming")]
    pub streaming: bool,
    /// Maximum multi-step plan length the user will be asked to
    /// approve (1–20; round 2).  Longer plans are rejected whole.
    #[serde(default = "default_max_plan_steps")]
    pub max_plan_steps: u32,
}

fn default_preset() -> String {
    "openai".into()
}
fn default_base_url() -> String {
    "https://api.openai.com/v1".into()
}
fn default_model() -> String {
    "gpt-4o-mini".into()
}
fn default_temperature() -> f64 {
    0.2
}
fn default_timeout_secs() -> u64 {
    120
}
fn default_streaming() -> bool {
    true
}
fn default_max_plan_steps() -> u32 {
    8
}

/// Manual `Debug`: the key must never reach a log line.
impl std::fmt::Debug for AiPrefs {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AiPrefs")
            .field("preset", &self.preset)
            .field("base_url", &self.base_url)
            .field(
                "api_key",
                &if self.api_key.is_empty() {
                    "<empty>"
                } else {
                    "<set, hidden>"
                },
            )
            .field("model", &self.model)
            .field("temperature", &self.temperature)
            .field("timeout_secs", &self.timeout_secs)
            .field("streaming", &self.streaming)
            .field("max_plan_steps", &self.max_plan_steps)
            .finish()
    }
}

impl Default for AiPrefs {
    fn default() -> Self {
        Self {
            preset: default_preset(),
            base_url: default_base_url(),
            api_key: String::new(),
            model: default_model(),
            temperature: default_temperature(),
            timeout_secs: default_timeout_secs(),
            streaming: default_streaming(),
            max_plan_steps: default_max_plan_steps(),
        }
    }
}

impl AiPrefs {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        if !self.temperature.is_finite() {
            self.temperature = default_temperature();
        }
        self.temperature = self.temperature.clamp(0.0, 2.0);
        self.timeout_secs = self.timeout_secs.clamp(5, 600);
        self.max_plan_steps = self.max_plan_steps.clamp(1, MAX_PLAN_STEPS as u32);
        self.base_url = self.base_url.trim().to_string();
        self.model = self.model.trim().to_string();
        self
    }

    /// Apply a preset's endpoint + model (the key is left alone).
    pub fn apply_preset(&mut self, preset: &AiPreset) {
        self.preset = preset.id.to_string();
        if preset.id != "custom" {
            self.base_url = preset.base_url.to_string();
            self.model = preset.model.to_string();
        }
    }

    /// Base URL without trailing slashes (`{base}/chat/completions`).
    pub fn normalized_base(&self) -> &str {
        self.base_url.trim().trim_end_matches('/')
    }

    /// Whether a key is expected: the Ollama preset and any localhost
    /// endpoint work without one.
    pub fn needs_key(&self) -> bool {
        if self.preset == "ollama" {
            return false;
        }
        let base = self.normalized_base();
        !(base.contains("://localhost") || base.contains("://127.0.0.1"))
    }

    /// Validate before any network traffic.  The error text is
    /// user-facing (current UI language) and never contains the key.
    pub fn validate(&self) -> Result<(), AiError> {
        let base = self.normalized_base();
        if !(base.starts_with("https://") || base.starts_with("http://")) || base.len() < 10 {
            return Err(AiError::InvalidConfig(
                tr("Base URL must start with https:// (or http:// for a local endpoint).")
                    .to_string(),
            ));
        }
        if self.model.trim().is_empty() {
            return Err(AiError::InvalidConfig(
                tr("Model name is empty.").to_string(),
            ));
        }
        if self.needs_key() && self.api_key.trim().is_empty() {
            return Err(AiError::InvalidConfig(
                tr("API key is empty. Enter a key, or pick the Ollama (local) preset.").to_string(),
            ));
        }
        Ok(())
    }
}

// ── Errors ─────────────────────────────────────────────────────────────

/// Everything that can go wrong talking to the provider, mapped to a
/// user-facing message in the current UI language.
#[derive(Debug, Clone, PartialEq)]
pub enum AiError {
    /// Bad local configuration (no request was sent).
    InvalidConfig(String),
    /// HTTP 401 — key missing / wrong.
    Unauthorized,
    /// HTTP 403 — key valid but not allowed (model / quota / region).
    Forbidden,
    /// HTTP 429 — rate limited.
    RateLimited,
    /// HTTP 5xx — provider-side failure.
    Server(u16),
    /// Any other HTTP status, with a short provider message if given.
    Http(u16, String),
    /// The configured timeout elapsed.
    Timeout,
    /// DNS / TCP / TLS / protocol failure.
    Network(String),
    /// The reply was not the expected JSON shape.
    Parse(String),
    /// The user cancelled (the request itself may still complete).
    Cancelled,
}

impl AiError {
    pub fn message(&self) -> String {
        match self {
            AiError::InvalidConfig(s) => s.clone(),
            AiError::Unauthorized => {
                tr("Authentication failed (HTTP 401): check the API key.").to_string()
            }
            AiError::Forbidden => tr(
                "Access forbidden (HTTP 403): the key may not use this model, or the account has no quota.",
            )
            .to_string(),
            AiError::RateLimited => {
                tr("Rate limited (HTTP 429): wait a moment and try again.").to_string()
            }
            AiError::Server(code) => trf!(
                "Provider server error (HTTP {code}). Try again later.",
                "服务商服务器错误（HTTP {code}），请稍后重试。"
            ),
            AiError::Http(code, detail) => {
                if detail.is_empty() {
                    trf!("Request failed (HTTP {code}).", "请求失败（HTTP {code}）。")
                } else {
                    trf!(
                        "Request failed (HTTP {code}): {detail}",
                        "请求失败（HTTP {code}）：{detail}"
                    )
                }
            }
            AiError::Timeout => tr(
                "Request timed out. Increase the timeout in AI settings, or check the network.",
            )
            .to_string(),
            AiError::Network(detail) => trf!(
                "Network error: {detail}",
                "网络错误：{detail}"
            ),
            AiError::Parse(detail) => trf!(
                "Could not parse the provider reply: {detail}",
                "无法解析服务商回复：{detail}"
            ),
            AiError::Cancelled => tr("Cancelled.").to_string(),
        }
    }
}

impl std::fmt::Display for AiError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message())
    }
}

/// Map an HTTP status (+ body) to an [`AiError`].  The provider's own
/// `error.message` is surfaced (truncated) for statuses without a
/// dedicated message; it cannot contain our key (we never send it in
/// the body).
pub fn map_http_status(status: u16, body: &str) -> AiError {
    match status {
        401 => AiError::Unauthorized,
        403 => AiError::Forbidden,
        429 => AiError::RateLimited,
        500..=599 => AiError::Server(status),
        _ => {
            let detail = serde_json::from_str::<serde_json::Value>(body)
                .ok()
                .and_then(|v| {
                    v.pointer("/error/message")
                        .and_then(|m| m.as_str())
                        .map(str::to_string)
                })
                .unwrap_or_else(|| {
                    body.chars()
                        .take(200)
                        .collect::<String>()
                        .trim()
                        .to_string()
                });
            AiError::Http(status, detail)
        }
    }
}

fn map_ureq_error(e: ureq::Error) -> AiError {
    match e {
        ureq::Error::StatusCode(code) => map_http_status(code, ""),
        ureq::Error::Timeout(_) => AiError::Timeout,
        ureq::Error::HostNotFound => AiError::Network(tr("host not found (DNS)").to_string()),
        other => AiError::Network(other.to_string()),
    }
}

// ── Chat client ────────────────────────────────────────────────────────

/// One chat message (`system` / `user` / `assistant`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChatMessage {
    pub role: String,
    pub content: String,
}

impl ChatMessage {
    pub fn system(content: impl Into<String>) -> Self {
        Self {
            role: "system".into(),
            content: content.into(),
        }
    }
    pub fn user(content: impl Into<String>) -> Self {
        Self {
            role: "user".into(),
            content: content.into(),
        }
    }
    pub fn assistant(content: impl Into<String>) -> Self {
        Self {
            role: "assistant".into(),
            content: content.into(),
        }
    }
}

/// A parsed provider reply: free text plus, when the model proposed
/// commands (JSON block or `tool_calls`), the validated batch.
#[derive(Debug, Clone, PartialEq)]
pub struct AiReply {
    /// Human-readable reply text (the batch's `reply`, else the raw
    /// message text with any JSON block removed).
    pub text: String,
    pub batch: Option<AiBatch>,
}

fn agent(prefs: &AiPrefs) -> ureq::Agent {
    ureq::Agent::config_builder()
        .timeout_global(Some(Duration::from_secs(prefs.timeout_secs.clamp(5, 600))))
        // Status codes are mapped by hand so the provider's error body
        // can be read.
        .http_status_as_error(false)
        .build()
        .into()
}

fn auth_header(prefs: &AiPrefs) -> Option<String> {
    let key = prefs.api_key.trim();
    (!key.is_empty()).then(|| format!("Bearer {key}"))
}

/// The `tools` definition sent with each request (best-effort: providers
/// that reject it get one retry without tools; see [`chat`]).
fn tools_definition() -> serde_json::Value {
    serde_json::json!([{
        "type": "function",
        "function": {
            "name": "apply_commands",
            "description": "Propose structural-model commands for the user to preview and confirm. Units: m, kN, kN·m, kN/m, Z up.",
            "parameters": {
                "type": "object",
                "properties": {
                    "commands": { "type": "array", "items": { "type": "object" } },
                    "plan": { "type": "object" },
                    "reply": { "type": "string" }
                }
            }
        }
    }])
}

/// Build the request body (split out for tests; never contains the key).
pub fn chat_request_body(
    prefs: &AiPrefs,
    messages: &[ChatMessage],
    with_tools: bool,
    stream: bool,
) -> serde_json::Value {
    let mut body = serde_json::json!({
        "model": prefs.model.trim(),
        "messages": messages,
        "temperature": prefs.temperature.clamp(0.0, 2.0),
        "stream": stream,
    });
    if with_tools {
        body["tools"] = tools_definition();
        body["tool_choice"] = serde_json::json!("auto");
    }
    body
}

/// Send one chat request (blocking — call on a background thread).
///
/// `cancel` is checked before sending and after the reply arrives; a
/// request already in flight cannot be aborted (round-1 partial), so a
/// cancelled call may still complete at the provider, but its result is
/// discarded here.
pub fn chat(
    prefs: &AiPrefs,
    messages: &[ChatMessage],
    cancel: &Arc<AtomicBool>,
) -> Result<AiReply, AiError> {
    prefs.validate()?;
    if cancel.load(Ordering::Relaxed) {
        return Err(AiError::Cancelled);
    }
    // First try with tools; some compatible endpoints reject the
    // `tools` field outright (HTTP 400) — retry once without it, the
    // documented JSON-block format still works.
    match chat_once(prefs, messages, true) {
        Err(AiError::Http(400, _)) => chat_once(prefs, messages, false),
        other => other,
    }
    .and_then(|reply| {
        if cancel.load(Ordering::Relaxed) {
            Err(AiError::Cancelled)
        } else {
            Ok(reply)
        }
    })
}

fn chat_once(
    prefs: &AiPrefs,
    messages: &[ChatMessage],
    with_tools: bool,
) -> Result<AiReply, AiError> {
    let url = format!("{}/chat/completions", prefs.normalized_base());
    let body = chat_request_body(prefs, messages, with_tools, false).to_string();
    let mut req = agent(prefs)
        .post(&url)
        .header("Content-Type", "application/json")
        .header(
            "User-Agent",
            &format!("Apus/{} (AI assistant)", env!("CARGO_PKG_VERSION")),
        );
    if let Some(auth) = auth_header(prefs) {
        req = req.header("Authorization", &auth);
    }
    let mut response = req.send(body.as_str()).map_err(map_ureq_error)?;
    let status = response.status().as_u16();
    let text = response
        .body_mut()
        .read_to_string()
        .map_err(map_ureq_error)?;
    if !(200..300).contains(&status) {
        return Err(map_http_status(status, &text));
    }
    parse_chat_response(&text)
}

/// Accumulates an OpenAI-style SSE stream (`data: {…}` lines, ended by
/// `data: [DONE]`): content deltas are returned for live display,
/// `tool_calls` argument fragments are stitched together.  Pure and
/// unit-tested with fixture lines; malformed lines are ignored (some
/// providers interleave keep-alive comments).
#[derive(Debug, Default)]
pub struct SseAccumulator {
    content: String,
    tool_args: String,
    saw_tool_call: bool,
    pub done: bool,
}

impl SseAccumulator {
    /// Feed one line; returns the new content delta, if any.
    pub fn feed_line(&mut self, line: &str) -> Option<String> {
        let line = line.trim();
        let data = line.strip_prefix("data:")?.trim();
        if data == "[DONE]" {
            self.done = true;
            return None;
        }
        let value: serde_json::Value = serde_json::from_str(data).ok()?;
        let delta = value.pointer("/choices/0/delta")?;
        if let Some(calls) = delta.get("tool_calls").and_then(|c| c.as_array()) {
            for call in calls {
                if let Some(args) = call.pointer("/function/arguments").and_then(|a| a.as_str()) {
                    self.saw_tool_call = true;
                    self.tool_args.push_str(args);
                }
            }
        }
        let text = delta.get("content").and_then(|c| c.as_str())?;
        if text.is_empty() {
            return None;
        }
        self.content.push_str(text);
        Some(text.to_string())
    }

    /// The finished reply, through the same strict batch validation
    /// as a non-streaming response.
    pub fn finish(self) -> Result<AiReply, AiError> {
        if self.saw_tool_call && !self.tool_args.trim().is_empty() {
            let batch_value: serde_json::Value =
                serde_json::from_str(&self.tool_args).map_err(|e| {
                    AiError::Parse(trf!(
                        "tool_calls arguments are not valid JSON: {e}",
                        "tool_calls 参数不是有效 JSON：{e}"
                    ))
                })?;
            let batch = parse_batch_value(&batch_value).map_err(AiError::Parse)?;
            let text = if !batch.reply.trim().is_empty() {
                batch.reply.clone()
            } else {
                self.content.trim().to_string()
            };
            return Ok(AiReply {
                text,
                batch: Some(batch),
            });
        }
        // Reuse the non-streaming content path (JSON block extraction).
        let body = serde_json::json!({
            "choices": [{"message": {"content": self.content}}]
        })
        .to_string();
        parse_chat_response(&body)
    }
}

/// Streaming chat (round 2): `stream: true`, SSE deltas passed to
/// `on_delta` as they arrive.  Falls back to the whole-reply path when
/// the provider answers with plain JSON instead of an event stream.
/// Cancelling drops the response body, which aborts the transfer.
pub fn chat_streaming(
    prefs: &AiPrefs,
    messages: &[ChatMessage],
    cancel: &Arc<AtomicBool>,
    on_delta: &mut dyn FnMut(&str),
) -> Result<AiReply, AiError> {
    prefs.validate()?;
    if cancel.load(Ordering::Relaxed) {
        return Err(AiError::Cancelled);
    }
    match chat_stream_once(prefs, messages, cancel, true, on_delta) {
        Err(AiError::Http(400, _)) => chat_stream_once(prefs, messages, cancel, false, on_delta),
        other => other,
    }
}

fn chat_stream_once(
    prefs: &AiPrefs,
    messages: &[ChatMessage],
    cancel: &Arc<AtomicBool>,
    with_tools: bool,
    on_delta: &mut dyn FnMut(&str),
) -> Result<AiReply, AiError> {
    use std::io::BufRead;
    let url = format!("{}/chat/completions", prefs.normalized_base());
    let body = chat_request_body(prefs, messages, with_tools, true).to_string();
    let mut req = agent(prefs)
        .post(&url)
        .header("Content-Type", "application/json")
        .header("Accept", "text/event-stream")
        .header(
            "User-Agent",
            &format!("Apus/{} (AI assistant)", env!("CARGO_PKG_VERSION")),
        );
    if let Some(auth) = auth_header(prefs) {
        req = req.header("Authorization", &auth);
    }
    let mut response = req.send(body.as_str()).map_err(map_ureq_error)?;
    let status = response.status().as_u16();
    if !(200..300).contains(&status) {
        let text = response
            .body_mut()
            .read_to_string()
            .map_err(map_ureq_error)?;
        return Err(map_http_status(status, &text));
    }
    let is_sse = response
        .headers()
        .get("content-type")
        .and_then(|v| v.to_str().ok())
        .is_some_and(|ct| ct.contains("text/event-stream"));
    if !is_sse {
        // Provider ignored stream:true — whole-reply fallback.
        let text = response
            .body_mut()
            .read_to_string()
            .map_err(map_ureq_error)?;
        if cancel.load(Ordering::Relaxed) {
            return Err(AiError::Cancelled);
        }
        return parse_chat_response(&text);
    }
    let mut acc = SseAccumulator::default();
    let reader = std::io::BufReader::new(response.body_mut().as_reader());
    for line in reader.lines() {
        if cancel.load(Ordering::Relaxed) {
            return Err(AiError::Cancelled);
        }
        let line = line.map_err(|e| AiError::Network(e.to_string()))?;
        if let Some(delta) = acc.feed_line(&line) {
            on_delta(&delta);
        }
        if acc.done {
            break;
        }
    }
    if cancel.load(Ordering::Relaxed) {
        return Err(AiError::Cancelled);
    }
    acc.finish()
}

/// Test the connection: `GET {base}/models` (works for Ollama without a
/// key too).  On 404/405 (endpoint without a models route) falls back
/// to a minimal chat ping.  Returns a user-facing success line.
pub fn test_connection(prefs: &AiPrefs, cancel: &Arc<AtomicBool>) -> Result<String, AiError> {
    prefs.validate()?;
    if cancel.load(Ordering::Relaxed) {
        return Err(AiError::Cancelled);
    }
    let url = format!("{}/models", prefs.normalized_base());
    let mut req = agent(prefs).get(&url).header(
        "User-Agent",
        &format!("Apus/{} (AI assistant)", env!("CARGO_PKG_VERSION")),
    );
    if let Some(auth) = auth_header(prefs) {
        req = req.header("Authorization", &auth);
    }
    let mut response = req.call().map_err(map_ureq_error)?;
    let status = response.status().as_u16();
    let text = response
        .body_mut()
        .read_to_string()
        .map_err(map_ureq_error)?;
    if cancel.load(Ordering::Relaxed) {
        return Err(AiError::Cancelled);
    }
    if status == 404 || status == 405 {
        // No /models route: a one-word chat ping proves key + model.
        let ping = [ChatMessage::user("ping")];
        chat_once(prefs, &ping, false)?;
        return Ok(trf!(
            "Connected. Model {} answered a test message.",
            "连接成功，模型 {} 已回复测试消息。",
            prefs.model.trim()
        ));
    }
    if !(200..300).contains(&status) {
        return Err(map_http_status(status, &text));
    }
    let ids = parse_model_ids(&text)?;
    if ids.iter().any(|id| id == prefs.model.trim()) {
        Ok(trf!(
            "Connected. Model {} is available ({} models listed).",
            "连接成功，模型 {} 可用（共列出 {} 个模型）。",
            prefs.model.trim(),
            ids.len()
        ))
    } else if ids.is_empty() {
        Ok(tr(
            "Connected, but the provider listed no models. Check the model name before sending.",
        )
        .to_string())
    } else {
        Ok(trf!(
            "Connected ({} models listed), but {} is not among them — check the model name.",
            "连接成功（共列出 {} 个模型），但其中没有 {}——请核对模型名。",
            ids.len(),
            prefs.model.trim()
        ))
    }
}

/// Model ids from a `GET /models` payload (`{"data":[{"id":…}]}`).
pub fn parse_model_ids(body: &str) -> Result<Vec<String>, AiError> {
    let value: serde_json::Value =
        serde_json::from_str(body).map_err(|e| AiError::Parse(e.to_string()))?;
    let data = value
        .get("data")
        .and_then(|d| d.as_array())
        .ok_or_else(|| AiError::Parse(tr("no data array in /models reply").to_string()))?;
    Ok(data
        .iter()
        .filter_map(|m| m.get("id").and_then(|id| id.as_str()).map(str::to_string))
        .collect())
}

/// Parse a chat-completions payload: `choices[0].message.content` and
/// `tool_calls` (best-effort) into text + an optional command batch.
/// A batch that fails strict validation is a parse error naming the
/// problem — it is never partially applied.
pub fn parse_chat_response(body: &str) -> Result<AiReply, AiError> {
    let value: serde_json::Value =
        serde_json::from_str(body).map_err(|e| AiError::Parse(e.to_string()))?;
    if let Some(err) = value.pointer("/error/message").and_then(|m| m.as_str()) {
        return Err(AiError::Parse(err.to_string()));
    }
    let message = value
        .pointer("/choices/0/message")
        .ok_or_else(|| AiError::Parse(tr("no choices[0].message in reply").to_string()))?;
    // Content is normally a string; some providers return part arrays.
    let content = match message.get("content") {
        Some(serde_json::Value::String(s)) => s.clone(),
        Some(serde_json::Value::Array(parts)) => parts
            .iter()
            .filter_map(|p| p.get("text").and_then(|t| t.as_str()))
            .collect::<Vec<_>>()
            .join(""),
        _ => String::new(),
    };
    // tool_calls: arguments is a JSON string (or, rarely, an object).
    if let Some(calls) = message.get("tool_calls").and_then(|c| c.as_array())
        && let Some(first) = calls.first()
    {
        let args = first
            .pointer("/function/arguments")
            .cloned()
            .unwrap_or(serde_json::Value::Null);
        let batch_value = match &args {
            serde_json::Value::String(s) => {
                serde_json::from_str::<serde_json::Value>(s).map_err(|e| {
                    AiError::Parse(trf!(
                        "tool_calls arguments are not valid JSON: {e}",
                        "tool_calls 参数不是有效 JSON：{e}"
                    ))
                })?
            }
            other => other.clone(),
        };
        let batch = parse_batch_value(&batch_value).map_err(AiError::Parse)?;
        let text = if !batch.reply.trim().is_empty() {
            batch.reply.clone()
        } else {
            content.trim().to_string()
        };
        return Ok(AiReply {
            text,
            batch: Some(batch),
        });
    }
    // Plain content: a ```json block or a bare JSON object carries the
    // batch; anything else is a plain-text answer.
    match extract_batch_json(&content) {
        Some(json_text) => {
            let batch_value: serde_json::Value = serde_json::from_str(&json_text).map_err(|e| {
                AiError::Parse(trf!("command JSON is invalid: {e}", "命令 JSON 无效：{e}"))
            })?;
            let batch = parse_batch_value(&batch_value).map_err(AiError::Parse)?;
            let text = if !batch.reply.trim().is_empty() {
                batch.reply.clone()
            } else {
                strip_json_block(&content)
            };
            Ok(AiReply {
                text,
                batch: Some(batch),
            })
        }
        None => Ok(AiReply {
            text: content.trim().to_string(),
            batch: None,
        }),
    }
}

/// Find the batch JSON inside message text: a fenced ```json block
/// first, else the outermost `{…}` span when it mentions `"commands"`.
fn extract_batch_json(content: &str) -> Option<String> {
    if let Some(start) = content.find("```json") {
        let rest = &content[start + 7..];
        if let Some(end) = rest.find("```") {
            return Some(rest[..end].trim().to_string());
        }
    }
    if let Some(start) = content.find("```") {
        let rest = &content[start + 3..];
        if let Some(end) = rest.find("```") {
            let inner = rest[..end].trim();
            if inner.starts_with('{') {
                return Some(inner.to_string());
            }
        }
    }
    let start = content.find('{')?;
    let end = content.rfind('}')?;
    if end > start
        && (content[start..=end].contains("\"commands\"")
            || content[start..=end].contains("\"plan\""))
    {
        Some(content[start..=end].to_string())
    } else {
        None
    }
}

fn strip_json_block(content: &str) -> String {
    if let Some(start) = content.find("```") {
        let rest = &content[start + 3..];
        if let Some(end) = rest.find("```") {
            let mut out = content[..start].trim().to_string();
            let tail = rest[end + 3..].trim();
            if !tail.is_empty() {
                if !out.is_empty() {
                    out.push('\n');
                }
                out.push_str(tail);
            }
            return out;
        }
    }
    content.trim().to_string()
}

// ── Command schema v1 ──────────────────────────────────────────────────

/// A node reference: an existing node id, or a `ref` name given to a
/// `create_node` earlier in the same batch.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum NodeRef {
    Id(u32),
    Ref(String),
}

/// An element (beam) reference: existing id or a batch `ref`.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum ElemRef {
    Id(u32),
    Ref(String),
}

fn default_zero() -> f64 {
    0.0
}

/// One `(load case, factor)` term at the AI boundary (combinations,
/// buckling / P-Δ reference loads).  `constant` is buckling-only
/// (Civil NX load type: constant terms are not scaled by λ).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ComboTermIn {
    pub case_id: u32,
    pub factor: f64,
    #[serde(default)]
    pub constant: bool,
}

/// One typed AI command (schema v1).  Unknown fields are rejected by
/// [`parse_batch_value`] before deserialisation, so a hallucinated
/// field can never be silently ignored.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum AiCommand {
    CreateNode {
        x: f64,
        y: f64,
        z: f64,
        #[serde(default)]
        r#ref: Option<String>,
    },
    CreateBeam {
        node_i: NodeRef,
        node_j: NodeRef,
        #[serde(default)]
        r#ref: Option<String>,
        #[serde(default)]
        section_id: Option<u32>,
        #[serde(default)]
        material_id: Option<u32>,
    },
    CreatePlate {
        nodes: Vec<NodeRef>,
        #[serde(default)]
        thickness_m: Option<f64>,
        #[serde(default)]
        material_id: Option<u32>,
        #[serde(default)]
        r#ref: Option<String>,
    },
    AssignSection {
        elements: Vec<ElemRef>,
        section_id: u32,
    },
    AssignMaterial {
        elements: Vec<ElemRef>,
        material_id: u32,
    },
    ModifyElements {
        elements: Vec<ElemRef>,
        #[serde(default)]
        section_id: Option<u32>,
        #[serde(default)]
        material_id: Option<u32>,
    },
    SetBoundary {
        node: NodeRef,
        /// `fixed` / `pinned` / `free` / `custom`.
        kind: String,
        /// For `custom`: constrained flags `[ux, uy, uz, rx, ry, rz]`.
        #[serde(default)]
        dofs: Option<[bool; 6]>,
    },
    /// Nodal load in the active load case (kN, kN·m, global axes).
    /// All-zero clears the load.
    NodalLoad {
        node: NodeRef,
        #[serde(default = "default_zero")]
        fx: f64,
        #[serde(default = "default_zero")]
        fy: f64,
        #[serde(default = "default_zero")]
        fz: f64,
        #[serde(default = "default_zero")]
        mx: f64,
        #[serde(default = "default_zero")]
        my: f64,
        #[serde(default = "default_zero")]
        mz: f64,
    },
    /// Uniform distributed load on a beam (kN/m, element local axes).
    /// All-zero clears the load.
    ElementLoad {
        element: ElemRef,
        #[serde(default = "default_zero")]
        qx: f64,
        #[serde(default = "default_zero")]
        qy: f64,
        #[serde(default = "default_zero")]
        qz: f64,
    },
    DeleteElements {
        #[serde(default)]
        elements: Vec<ElemRef>,
        /// Plate ids to delete as well.
        #[serde(default)]
        plates: Vec<u32>,
    },
    /// Scale every load of a case (default: the active case).
    ScaleLoads {
        factor: f64,
        #[serde(default)]
        case_id: Option<u32>,
    },
    /// Configure one analysis type (round 2).  `kind`: `linear` /
    /// `p_delta` / `buckling` / `modal` / `nonlinear` /
    /// `construction_stages`.  Only the fields relevant to the kind
    /// are applied; irrelevant fields are rejected, never ignored.
    /// Enabling modal/buckling/P-Δ writes the corresponding
    /// `AnalysisControl` entry (the main analysis run then includes
    /// it); disabling clears it.  Nonlinear fields edit
    /// `NonlinearSettings`; construction-stage fields edit the
    /// `CsControl` switches (stages themselves are defined in the GUI
    /// — partial).
    SetAnalysis {
        kind: String,
        #[serde(default)]
        enabled: Option<bool>,
        #[serde(default)]
        n_modes: Option<u32>,
        #[serde(default)]
        max_iterations: Option<u32>,
        #[serde(default)]
        tolerance: Option<f64>,
        /// Reference-load terms (buckling / P-Δ).
        #[serde(default)]
        terms: Option<Vec<ComboTermIn>>,
        /// Nonlinear control: `load` / `displacement` / `arc_length`.
        #[serde(default)]
        control: Option<String>,
        #[serde(default)]
        steps: Option<u32>,
        #[serde(default)]
        target_lambda: Option<f64>,
        #[serde(default)]
        target_disp_m: Option<f64>,
        #[serde(default)]
        pattern_case_id: Option<u32>,
        #[serde(default)]
        gravity_case_id: Option<u32>,
        #[serde(default)]
        control_node: Option<u32>,
        /// Nonlinear control direction: `x` / `y` / `z`.
        #[serde(default)]
        control_dir: Option<String>,
        /// Nonlinear stage carry-over mode.
        #[serde(default)]
        stage_mode: Option<bool>,
        /// Construction-stage time effects.
        #[serde(default)]
        creep: Option<bool>,
        #[serde(default)]
        shrinkage: Option<bool>,
        #[serde(default)]
        auto_steps: Option<u32>,
    },
    /// Create a load combination (round 2).
    CreateCombination {
        name: String,
        terms: Vec<ComboTermIn>,
        #[serde(default)]
        r#ref: Option<String>,
    },
    /// Rename and/or replace the terms of a combination, addressed by
    /// `combination_id` or exact `name` (round 2).
    ModifyCombination {
        #[serde(default)]
        combination_id: Option<u32>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        new_name: Option<String>,
        #[serde(default)]
        terms: Option<Vec<ComboTermIn>>,
    },
    /// Delete a combination by id or exact name (round 2).
    DeleteCombination {
        #[serde(default)]
        combination_id: Option<u32>,
        #[serde(default)]
        name: Option<String>,
    },
    /// Linear array of elements / plates / nodes (MODELING M2):
    /// `count` copies at k·(dx, dy, dz) metres.
    LinearArray {
        #[serde(default)]
        elements: Vec<ElemRef>,
        #[serde(default)]
        plates: Vec<u32>,
        #[serde(default)]
        nodes: Vec<NodeRef>,
        dx: f64,
        dy: f64,
        dz: f64,
        count: u32,
        #[serde(default)]
        copy_boundary: Option<bool>,
        #[serde(default)]
        copy_loads: Option<bool>,
    },
    /// Polar array about an axis (MODELING M2): `count` copies at
    /// k·`angle_deg` (step angle).
    PolarArray {
        #[serde(default)]
        elements: Vec<ElemRef>,
        #[serde(default)]
        plates: Vec<u32>,
        #[serde(default)]
        nodes: Vec<NodeRef>,
        /// Axis point [x, y, z] m (default origin).
        #[serde(default)]
        center: Option<[f64; 3]>,
        /// Axis direction [x, y, z] (default +Z).
        #[serde(default)]
        axis: Option<[f64; 3]>,
        angle_deg: f64,
        count: u32,
        #[serde(default)]
        copy_boundary: Option<bool>,
        #[serde(default)]
        copy_loads: Option<bool>,
    },
    /// Mirror elements / plates / nodes in an XY / XZ / YZ plane at
    /// `offset` m along its normal (MODELING M2).  `keep_original`
    /// defaults to true (copy); false moves.
    MirrorSelection {
        #[serde(default)]
        elements: Vec<ElemRef>,
        #[serde(default)]
        plates: Vec<u32>,
        #[serde(default)]
        nodes: Vec<NodeRef>,
        plane: String,
        #[serde(default)]
        offset: Option<f64>,
        #[serde(default)]
        keep_original: Option<bool>,
        #[serde(default)]
        copy_boundary: Option<bool>,
        #[serde(default)]
        copy_loads: Option<bool>,
    },
    /// Move a grid line (MODELING M3 parametric drive): nodes within
    /// `tolerance_m` (default 0.001) of the old position translate by
    /// the same Δ unless `move_nodes` is false.  Addressed by
    /// `grid_id` or exact `label`.  Radial grids are not driven.
    MoveGrid {
        #[serde(default)]
        grid_id: Option<u32>,
        #[serde(default)]
        label: Option<String>,
        position_m: f64,
        #[serde(default)]
        move_nodes: Option<bool>,
        #[serde(default)]
        tolerance_m: Option<f64>,
    },
    /// Set a storey height (MODELING M3): `mode` is `this_and_above`
    /// (default; floor + everything above translates) or `floor_only`.
    /// Addressed by `storey_id` or exact `name`.
    SetStoreyHeight {
        #[serde(default)]
        storey_id: Option<u32>,
        #[serde(default)]
        name: Option<String>,
        height_m: f64,
        #[serde(default)]
        mode: Option<String>,
    },
    /// Batch-copy a storey upward (MODELING M3): one new storey per
    /// entry of `heights_m`, chained.  Addressed by `storey_id` or
    /// exact `name`.
    CopyStoreys {
        #[serde(default)]
        storey_id: Option<u32>,
        #[serde(default)]
        name: Option<String>,
        heights_m: Vec<f64>,
    },
    /// Batch-import a nodes/elements table (MODELING M4b item ⑥):
    /// CSV/TSV text through the same validation as the table-import
    /// dialog.  DXF/IFC file import is deliberately NOT exposed to
    /// the AI (paths and units need a human confirmation).
    ImportTable {
        /// `nodes` or `elements`.
        template: String,
        /// CSV/TSV text (header row optional, delimiter auto).
        text: String,
        /// Length-unit scale to metres (default 1; 0.001 = mm).
        #[serde(default)]
        unit_scale: Option<f64>,
        /// `abort` (default: any error row rejects the batch) or
        /// `skip` (import valid rows, report the rest).
        #[serde(default)]
        on_error: Option<String>,
    },
    RunAnalysis {
        /// `static` (default, full main analysis) / `nonlinear`
        /// (material/contact nonlinear job).  Construction stages run
        /// inside the main analysis when stages are defined.
        #[serde(default)]
        kind: Option<String>,
    },
    QueryResults {
        /// `displacements` / `reactions` / `forces` / `design_ratios`.
        kind: String,
        #[serde(default)]
        ids: Option<Vec<u32>>,
        #[serde(default)]
        top_n: Option<usize>,
    },
    ModelSummary {},
}

impl AiCommand {
    /// Whether the command changes the model (needs preview-confirm).
    pub fn is_mutating(&self) -> bool {
        !matches!(
            self,
            AiCommand::RunAnalysis { .. }
                | AiCommand::QueryResults { .. }
                | AiCommand::ModelSummary {}
        )
    }
    pub fn op_name(&self) -> &'static str {
        match self {
            AiCommand::CreateNode { .. } => "create_node",
            AiCommand::CreateBeam { .. } => "create_beam",
            AiCommand::CreatePlate { .. } => "create_plate",
            AiCommand::AssignSection { .. } => "assign_section",
            AiCommand::AssignMaterial { .. } => "assign_material",
            AiCommand::ModifyElements { .. } => "modify_elements",
            AiCommand::SetBoundary { .. } => "set_boundary",
            AiCommand::NodalLoad { .. } => "nodal_load",
            AiCommand::ElementLoad { .. } => "element_load",
            AiCommand::DeleteElements { .. } => "delete_elements",
            AiCommand::ScaleLoads { .. } => "scale_loads",
            AiCommand::SetAnalysis { .. } => "set_analysis",
            AiCommand::CreateCombination { .. } => "create_combination",
            AiCommand::ModifyCombination { .. } => "modify_combination",
            AiCommand::DeleteCombination { .. } => "delete_combination",
            AiCommand::LinearArray { .. } => "linear_array",
            AiCommand::PolarArray { .. } => "polar_array",
            AiCommand::MirrorSelection { .. } => "mirror_selection",
            AiCommand::MoveGrid { .. } => "move_grid",
            AiCommand::SetStoreyHeight { .. } => "set_storey_height",
            AiCommand::CopyStoreys { .. } => "copy_storeys",
            AiCommand::ImportTable { .. } => "import_table",
            AiCommand::RunAnalysis { .. } => "run_analysis",
            AiCommand::QueryResults { .. } => "query_results",
            AiCommand::ModelSummary {} => "model_summary",
        }
    }
}

/// One step of a multi-step plan (round 2): a titled command batch.
#[derive(Debug, Clone, PartialEq)]
pub struct AiPlanStep {
    pub title: String,
    pub commands: Vec<AiCommand>,
}

impl AiPlanStep {
    pub fn has_mutations(&self) -> bool {
        self.commands.iter().any(|c| c.is_mutating())
    }
}

/// A multi-step plan proposed in one reply (round 2).  The user
/// approves the plan first; each step then goes through the same
/// preview-confirm / auto-query path as a round-1 batch.  The model
/// is not re-asked between steps (partial: no reaction to
/// intermediate results).
#[derive(Debug, Clone, PartialEq)]
pub struct AiPlan {
    pub title: String,
    pub steps: Vec<AiPlanStep>,
}

/// One validated batch: commands plus the model's reply text.
/// Exactly one of `commands` / `plan` carries the proposal.
#[derive(Debug, Clone, PartialEq)]
pub struct AiBatch {
    pub commands: Vec<AiCommand>,
    pub reply: String,
    pub plan: Option<AiPlan>,
}

impl AiBatch {
    pub fn has_mutations(&self) -> bool {
        self.commands.iter().any(|c| c.is_mutating())
    }
}

/// Allowed fields per op (strict validation; `op` itself included).
fn allowed_fields(op: &str) -> Option<&'static [&'static str]> {
    Some(match op {
        "create_node" => &["op", "x", "y", "z", "ref"],
        "create_beam" => &["op", "node_i", "node_j", "ref", "section_id", "material_id"],
        "create_plate" => &["op", "nodes", "thickness_m", "material_id", "ref"],
        "assign_section" => &["op", "elements", "section_id"],
        "assign_material" => &["op", "elements", "material_id"],
        "modify_elements" => &["op", "elements", "section_id", "material_id"],
        "set_boundary" => &["op", "node", "kind", "dofs"],
        "nodal_load" => &["op", "node", "fx", "fy", "fz", "mx", "my", "mz"],
        "element_load" => &["op", "element", "qx", "qy", "qz"],
        "delete_elements" => &["op", "elements", "plates"],
        "scale_loads" => &["op", "factor", "case_id"],
        "set_analysis" => &[
            "op",
            "kind",
            "enabled",
            "n_modes",
            "max_iterations",
            "tolerance",
            "terms",
            "control",
            "steps",
            "target_lambda",
            "target_disp_m",
            "pattern_case_id",
            "gravity_case_id",
            "control_node",
            "control_dir",
            "stage_mode",
            "creep",
            "shrinkage",
            "auto_steps",
        ],
        "create_combination" => &["op", "name", "terms", "ref"],
        "modify_combination" => &["op", "combination_id", "name", "new_name", "terms"],
        "delete_combination" => &["op", "combination_id", "name"],
        "linear_array" => &[
            "op",
            "elements",
            "plates",
            "nodes",
            "dx",
            "dy",
            "dz",
            "count",
            "copy_boundary",
            "copy_loads",
        ],
        "polar_array" => &[
            "op",
            "elements",
            "plates",
            "nodes",
            "center",
            "axis",
            "angle_deg",
            "count",
            "copy_boundary",
            "copy_loads",
        ],
        "mirror_selection" => &[
            "op",
            "elements",
            "plates",
            "nodes",
            "plane",
            "offset",
            "keep_original",
            "copy_boundary",
            "copy_loads",
        ],
        "move_grid" => &[
            "op",
            "grid_id",
            "label",
            "position_m",
            "move_nodes",
            "tolerance_m",
        ],
        "set_storey_height" => &["op", "storey_id", "name", "height_m", "mode"],
        "copy_storeys" => &["op", "storey_id", "name", "heights_m"],
        "import_table" => &["op", "template", "text", "unit_scale", "on_error"],
        "run_analysis" => &["op", "kind"],
        "query_results" => &["op", "kind", "ids", "top_n"],
        "model_summary" => &["op"],
        _ => return None,
    })
}

/// Strictly validate + parse a batch JSON value
/// (`{"commands":[…],"reply":"…"}`; a bare command array is also
/// accepted, as some tool-calling providers emit only that).
/// Errors are user-facing and name the offending command index.
pub fn parse_batch_value(value: &serde_json::Value) -> Result<AiBatch, String> {
    match value {
        serde_json::Value::Array(_) => Ok(AiBatch {
            commands: parse_commands(value)?,
            reply: String::new(),
            plan: None,
        }),
        serde_json::Value::Object(map) => {
            for key in map.keys() {
                if key != "commands" && key != "reply" && key != "plan" {
                    return Err(trf!(
                        "unknown field \"{key}\" in command batch",
                        "命令批次中有未知字段“{key}”"
                    ));
                }
            }
            let reply = match map.get("reply") {
                None => String::new(),
                Some(serde_json::Value::String(s)) => s.clone(),
                Some(_) => {
                    return Err(tr("\"reply\" must be a string").to_string());
                }
            };
            match (map.get("commands"), map.get("plan")) {
                (Some(_), Some(_)) => {
                    Err(tr("a reply carries either \"commands\" or \"plan\", not both").to_string())
                }
                (Some(commands), None) => Ok(AiBatch {
                    commands: parse_commands(commands)?,
                    reply,
                    plan: None,
                }),
                (None, Some(plan)) => Ok(AiBatch {
                    commands: Vec::new(),
                    reply,
                    plan: Some(parse_plan(plan)?),
                }),
                (None, None) => {
                    Err(tr("command batch has no \"commands\" array or \"plan\"").to_string())
                }
            }
        }
        _ => Err(tr("command batch must be a JSON object").to_string()),
    }
}

/// Strictly validate + parse one command array (shared by batches and
/// plan steps).
fn parse_commands(commands_value: &serde_json::Value) -> Result<Vec<AiCommand>, String> {
    let items = commands_value
        .as_array()
        .ok_or_else(|| tr("\"commands\" must be an array").to_string())?;
    if items.len() > MAX_COMMANDS {
        return Err(trf!(
            "too many commands ({}, max {})",
            "命令过多（{} 条，上限 {} 条）",
            items.len(),
            MAX_COMMANDS
        ));
    }
    let mut commands = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        let obj = item.as_object().ok_or_else(|| {
            trf!(
                "command {} is not a JSON object",
                "第 {} 条命令不是 JSON 对象",
                i + 1
            )
        })?;
        let op = obj.get("op").and_then(|v| v.as_str()).ok_or_else(|| {
            trf!(
                "command {} has no \"op\" string",
                "第 {} 条命令缺少 \"op\" 字符串",
                i + 1
            )
        })?;
        let allowed = allowed_fields(op).ok_or_else(|| {
            trf!(
                "command {}: unknown op \"{op}\"",
                "第 {} 条命令：未知 op“{op}”",
                i + 1
            )
        })?;
        for key in obj.keys() {
            if !allowed.contains(&key.as_str()) {
                return Err(trf!(
                    "command {} ({op}): unknown field \"{key}\"",
                    "第 {} 条命令（{op}）：未知字段“{key}”",
                    i + 1
                ));
            }
        }
        let cmd: AiCommand = serde_json::from_value(item.clone()).map_err(|e| {
            trf!(
                "command {} ({op}) is invalid: {e}",
                "第 {} 条命令（{op}）无效：{e}",
                i + 1
            )
        })?;
        validate_command_shape(&cmd)
            .map_err(|e| trf!("command {} ({op}): {e}", "第 {} 条命令（{op}）：{e}", i + 1))?;
        commands.push(cmd);
    }
    Ok(commands)
}

/// Strictly validate + parse a multi-step plan
/// (`{"title": "…", "steps": [{"title": "…", "commands": […]}, …]}`).
fn parse_plan(value: &serde_json::Value) -> Result<AiPlan, String> {
    let map = value
        .as_object()
        .ok_or_else(|| tr("\"plan\" must be a JSON object").to_string())?;
    for key in map.keys() {
        if key != "title" && key != "steps" {
            return Err(trf!(
                "unknown field \"{key}\" in plan",
                "计划中有未知字段“{key}”"
            ));
        }
    }
    let title = match map.get("title") {
        None => String::new(),
        Some(serde_json::Value::String(s)) if s.chars().count() <= 200 => s.clone(),
        Some(_) => {
            return Err(tr("plan title must be a string of at most 200 characters").to_string());
        }
    };
    let steps_value = map
        .get("steps")
        .ok_or_else(|| tr("plan has no \"steps\" array").to_string())?;
    let items = steps_value
        .as_array()
        .ok_or_else(|| tr("\"steps\" must be an array").to_string())?;
    if items.is_empty() {
        return Err(tr("plan has no steps").to_string());
    }
    if items.len() > MAX_PLAN_STEPS {
        return Err(trf!(
            "plan has too many steps ({}, max {})",
            "计划步数过多（{} 步，上限 {} 步）",
            items.len(),
            MAX_PLAN_STEPS
        ));
    }
    let mut steps = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        let step_map = item.as_object().ok_or_else(|| {
            trf!(
                "plan step {} is not a JSON object",
                "计划第 {} 步不是 JSON 对象",
                i + 1
            )
        })?;
        for key in step_map.keys() {
            if key != "title" && key != "commands" {
                return Err(trf!(
                    "plan step {}: unknown field \"{key}\"",
                    "计划第 {} 步：未知字段“{key}”",
                    i + 1
                ));
            }
        }
        let step_title = match step_map.get("title") {
            None => String::new(),
            Some(serde_json::Value::String(s)) if s.chars().count() <= 200 => s.clone(),
            Some(_) => {
                return Err(trf!(
                    "plan step {}: title must be a string of at most 200 characters",
                    "计划第 {} 步：标题须为不超过 200 字的字符串",
                    i + 1
                ));
            }
        };
        let commands_value = step_map.get("commands").ok_or_else(|| {
            trf!(
                "plan step {} has no \"commands\" array",
                "计划第 {} 步缺少 \"commands\" 数组",
                i + 1
            )
        })?;
        let commands = parse_commands(commands_value)
            .map_err(|e| trf!("plan step {}: {e}", "计划第 {} 步：{e}", i + 1))?;
        if commands.is_empty() {
            return Err(trf!(
                "plan step {} has no commands",
                "计划第 {} 步没有命令",
                i + 1
            ));
        }
        steps.push(AiPlanStep {
            title: step_title,
            commands,
        });
    }
    Ok(AiPlan { title, steps })
}

/// Parse a batch from raw JSON text (tests / demo).
pub fn parse_batch_json(text: &str) -> Result<AiBatch, String> {
    let value: serde_json::Value =
        serde_json::from_str(text).map_err(|e| trf!("invalid JSON: {e}", "JSON 无效：{e}"))?;
    parse_batch_value(&value)
}

fn finite(v: f64, what: &str, bound: f64) -> Result<(), String> {
    if !v.is_finite() || v.abs() > bound {
        return Err(trf!(
            "{what} must be a finite number within ±{bound}",
            "{what} 必须是 ±{bound} 内的有限数"
        ));
    }
    Ok(())
}

fn check_ref_name(name: &Option<String>) -> Result<(), String> {
    if let Some(n) = name
        && (n.is_empty() || n.len() > 64)
    {
        return Err(tr("ref name must be 1–64 characters").to_string());
    }
    Ok(())
}

/// Range / shape checks that do not need the model.
fn validate_command_shape(cmd: &AiCommand) -> Result<(), String> {
    match cmd {
        AiCommand::CreateNode { x, y, z, r#ref } => {
            finite(*x, "x", MAX_COORD)?;
            finite(*y, "y", MAX_COORD)?;
            finite(*z, "z", MAX_COORD)?;
            check_ref_name(r#ref)
        }
        AiCommand::CreateBeam { r#ref, .. } => check_ref_name(r#ref),
        AiCommand::CreatePlate {
            nodes,
            thickness_m,
            r#ref,
            ..
        } => {
            if !(3..=4).contains(&nodes.len()) {
                return Err(tr("a plate needs 3 or 4 nodes").to_string());
            }
            if let Some(t) = thickness_m
                && (!t.is_finite() || *t <= 0.0 || *t > 10.0)
            {
                return Err(tr("thickness_m must be within (0, 10]").to_string());
            }
            check_ref_name(r#ref)
        }
        AiCommand::AssignSection { elements, .. } | AiCommand::AssignMaterial { elements, .. } => {
            check_id_list(elements.len())
        }
        AiCommand::ModifyElements {
            elements,
            section_id,
            material_id,
        } => {
            check_id_list(elements.len())?;
            if section_id.is_none() && material_id.is_none() {
                return Err(tr("modify_elements needs section_id and/or material_id").to_string());
            }
            Ok(())
        }
        AiCommand::SetBoundary { kind, dofs, .. } => match kind.as_str() {
            "fixed" | "pinned" | "free" => Ok(()),
            "custom" => {
                if dofs.is_none() {
                    Err(tr("custom boundary needs dofs [ux,uy,uz,rx,ry,rz]").to_string())
                } else {
                    Ok(())
                }
            }
            other => Err(trf!(
                "unknown boundary kind \"{other}\" (fixed/pinned/free/custom)",
                "未知边界类型“{other}”（fixed/pinned/free/custom）"
            )),
        },
        AiCommand::NodalLoad {
            fx,
            fy,
            fz,
            mx,
            my,
            mz,
            ..
        } => {
            for (v, n) in [
                (fx, "fx"),
                (fy, "fy"),
                (fz, "fz"),
                (mx, "mx"),
                (my, "my"),
                (mz, "mz"),
            ] {
                finite(*v, n, MAX_LOAD)?;
            }
            Ok(())
        }
        AiCommand::ElementLoad { qx, qy, qz, .. } => {
            for (v, n) in [(qx, "qx"), (qy, "qy"), (qz, "qz")] {
                finite(*v, n, MAX_LOAD)?;
            }
            Ok(())
        }
        AiCommand::DeleteElements { elements, plates } => {
            if elements.is_empty() && plates.is_empty() {
                return Err(tr("delete_elements needs elements and/or plates").to_string());
            }
            check_id_list(elements.len() + plates.len())
        }
        AiCommand::ScaleLoads { factor, .. } => {
            if !factor.is_finite() || factor.abs() > 100.0 {
                return Err(tr("factor must be finite within ±100").to_string());
            }
            Ok(())
        }
        AiCommand::QueryResults { kind, ids, top_n } => {
            match kind.as_str() {
                "displacements" | "reactions" | "forces" | "design_ratios" | "digest" => {}
                other => {
                    return Err(trf!(
                        "unknown query kind \"{other}\"",
                        "未知查询类型“{other}”"
                    ));
                }
            }
            if let Some(ids) = ids {
                check_id_list(ids.len())?;
            }
            if let Some(n) = top_n
                && (*n == 0 || *n > 200)
            {
                return Err(tr("top_n must be within 1–200").to_string());
            }
            Ok(())
        }
        AiCommand::SetAnalysis { .. } => validate_set_analysis(cmd),
        AiCommand::CreateCombination { name, terms, r#ref } => {
            check_combo_name(name)?;
            check_terms(terms)?;
            check_ref_name(r#ref)
        }
        AiCommand::ModifyCombination {
            combination_id,
            name,
            new_name,
            terms,
        } => {
            if combination_id.is_none() && name.is_none() {
                return Err(tr("modify_combination needs combination_id or name").to_string());
            }
            if new_name.is_none() && terms.is_none() {
                return Err(tr("modify_combination needs new_name and/or terms").to_string());
            }
            if let Some(n) = new_name {
                check_combo_name(n)?;
            }
            if let Some(t) = terms {
                check_terms(t)?;
            }
            Ok(())
        }
        AiCommand::DeleteCombination {
            combination_id,
            name,
        } => {
            if combination_id.is_none() && name.is_none() {
                return Err(tr("delete_combination needs combination_id or name").to_string());
            }
            Ok(())
        }
        AiCommand::LinearArray {
            elements,
            plates,
            nodes,
            dx,
            dy,
            dz,
            count,
            ..
        } => {
            check_array_selection(elements.len(), plates.len(), nodes.len())?;
            for (v, n) in [(dx, "dx"), (dy, "dy"), (dz, "dz")] {
                finite(*v, n, MAX_COORD)?;
            }
            if *dx == 0.0 && *dy == 0.0 && *dz == 0.0 {
                return Err(tr("linear_array spacing must be non-zero").to_string());
            }
            check_array_count(*count)
        }
        AiCommand::PolarArray {
            elements,
            plates,
            nodes,
            center,
            axis,
            angle_deg,
            count,
            ..
        } => {
            check_array_selection(elements.len(), plates.len(), nodes.len())?;
            if !angle_deg.is_finite() || *angle_deg == 0.0 || angle_deg.abs() > 3600.0 {
                return Err(tr("angle_deg must be non-zero within ±3600").to_string());
            }
            for v in center.iter().flatten().chain(axis.iter().flatten()) {
                finite(*v, "center/axis", MAX_COORD)?;
            }
            if let Some(a) = axis
                && a.iter().all(|c| *c == 0.0)
            {
                return Err(tr("axis must be non-zero").to_string());
            }
            check_array_count(*count)
        }
        AiCommand::MirrorSelection {
            elements,
            plates,
            nodes,
            plane,
            offset,
            ..
        } => {
            check_array_selection(elements.len(), plates.len(), nodes.len())?;
            match plane.as_str() {
                "xy" | "xz" | "yz" => {}
                other => {
                    return Err(trf!(
                        "unknown mirror plane \"{other}\" (xy/xz/yz)",
                        "未知镜像平面“{other}”（xy/xz/yz）"
                    ));
                }
            }
            if let Some(o) = offset {
                finite(*o, "offset", MAX_COORD)?;
            }
            Ok(())
        }
        AiCommand::MoveGrid {
            grid_id,
            label,
            position_m,
            tolerance_m,
            ..
        } => {
            if grid_id.is_none() && label.is_none() {
                return Err(tr("move_grid needs grid_id or label").to_string());
            }
            finite(*position_m, "position_m", MAX_COORD)?;
            if let Some(t) = tolerance_m
                && !(t.is_finite() && (0.0..=1.0).contains(t))
            {
                return Err(tr("tolerance_m must be within 0–1 m").to_string());
            }
            Ok(())
        }
        AiCommand::SetStoreyHeight {
            storey_id,
            name,
            height_m,
            mode,
        } => {
            if storey_id.is_none() && name.is_none() {
                return Err(tr("set_storey_height needs storey_id or name").to_string());
            }
            if !(height_m.is_finite() && *height_m > 0.0 && *height_m <= 1000.0) {
                return Err(tr("height_m must be within (0, 1000]").to_string());
            }
            match mode.as_deref() {
                None | Some("this_and_above") | Some("floor_only") => Ok(()),
                Some(other) => Err(trf!(
                    "unknown set_storey_height mode \"{other}\" (this_and_above/floor_only)",
                    "未知 set_storey_height 模式“{other}”（this_and_above/floor_only）"
                )),
            }
        }
        AiCommand::CopyStoreys {
            storey_id,
            name,
            heights_m,
        } => {
            if storey_id.is_none() && name.is_none() {
                return Err(tr("copy_storeys needs storey_id or name").to_string());
            }
            if heights_m.is_empty() || heights_m.len() > 200 {
                return Err(tr("heights_m must list 1–200 storey heights").to_string());
            }
            if heights_m
                .iter()
                .any(|h| !(h.is_finite() && *h > 0.0 && *h <= 1000.0))
            {
                return Err(tr("every heights_m entry must be within (0, 1000]").to_string());
            }
            Ok(())
        }
        AiCommand::ImportTable {
            template,
            text,
            unit_scale,
            on_error,
        } => {
            match template.as_str() {
                "nodes" | "elements" => {}
                other => {
                    return Err(trf!(
                        "unknown import_table template \"{other}\" (nodes/elements; sections/materials/loads tables and DXF/IFC files are GUI-only)",
                        "未知 import_table 模板“{other}”（nodes/elements；截面/材料/荷载表与 DXF/IFC 文件仅 GUI 可导入）"
                    ));
                }
            }
            if text.trim().is_empty() || text.len() > 200_000 {
                return Err(tr("import_table text must be 1–200000 characters").to_string());
            }
            if let Some(u) = unit_scale
                && !(u.is_finite() && *u > 0.0 && *u <= 1.0e6)
            {
                return Err(tr("unit_scale must be within (0, 1e6]").to_string());
            }
            match on_error.as_deref() {
                None | Some("abort") | Some("skip") => Ok(()),
                Some(other) => Err(trf!(
                    "unknown import_table on_error \"{other}\" (abort/skip)",
                    "未知 import_table on_error“{other}”（abort/skip）"
                )),
            }
        }
        AiCommand::RunAnalysis { kind } => match kind.as_deref() {
            None | Some("static") | Some("nonlinear") => Ok(()),
            Some(other) => Err(trf!(
                "unknown run_analysis kind \"{other}\" (static/nonlinear)",
                "未知 run_analysis 类型“{other}”（static/nonlinear）"
            )),
        },
        AiCommand::ModelSummary {} => Ok(()),
    }
}

fn check_array_selection(elements: usize, plates: usize, nodes: usize) -> Result<(), String> {
    if elements + plates + nodes == 0 {
        return Err(tr("array / mirror needs elements, plates and/or nodes").to_string());
    }
    check_id_list(elements + plates + nodes)
}

fn check_array_count(count: u32) -> Result<(), String> {
    if count == 0 || count > 100 {
        return Err(tr("count must be within 1–100").to_string());
    }
    Ok(())
}

fn check_combo_name(name: &str) -> Result<(), String> {
    let name = name.trim();
    if name.is_empty() || name.chars().count() > 100 {
        return Err(tr("combination name must be 1–100 characters").to_string());
    }
    Ok(())
}

fn check_terms(terms: &[ComboTermIn]) -> Result<(), String> {
    if terms.is_empty() {
        return Err(tr("terms must not be empty").to_string());
    }
    if terms.len() > 50 {
        return Err(tr("too many terms (max 50)").to_string());
    }
    for t in terms {
        if !t.factor.is_finite() || t.factor.abs() > 100.0 {
            return Err(tr("term factor must be finite within ±100").to_string());
        }
    }
    Ok(())
}

/// `set_analysis` shape: kind known, numeric ranges sane, and fields
/// irrelevant to the kind rejected (a hallucinated field must never
/// be silently ignored).
fn validate_set_analysis(cmd: &AiCommand) -> Result<(), String> {
    let AiCommand::SetAnalysis {
        kind,
        enabled,
        n_modes,
        max_iterations,
        tolerance,
        terms,
        control,
        steps,
        target_lambda,
        target_disp_m,
        pattern_case_id,
        gravity_case_id,
        control_node,
        control_dir,
        stage_mode,
        creep,
        shrinkage,
        auto_steps,
    } = cmd
    else {
        unreachable!()
    };
    let relevant: &[&str] = match kind.as_str() {
        "linear" => &["enabled"],
        "modal" => &["enabled", "n_modes", "max_iterations", "tolerance"],
        "buckling" => &["enabled", "n_modes", "terms"],
        "p_delta" => &["enabled", "max_iterations", "tolerance", "terms"],
        "nonlinear" => &[
            "control",
            "steps",
            "max_iterations",
            "tolerance",
            "target_lambda",
            "target_disp_m",
            "pattern_case_id",
            "gravity_case_id",
            "control_node",
            "control_dir",
            "stage_mode",
        ],
        "construction_stages" => &["enabled", "creep", "shrinkage", "auto_steps"],
        other => {
            return Err(trf!(
                "unknown analysis kind \"{other}\" (linear/p_delta/buckling/modal/nonlinear/construction_stages)",
                "未知分析类型“{other}”（linear/p_delta/buckling/modal/nonlinear/construction_stages）"
            ));
        }
    };
    let present: [(&str, bool); 17] = [
        ("enabled", enabled.is_some()),
        ("n_modes", n_modes.is_some()),
        ("max_iterations", max_iterations.is_some()),
        ("tolerance", tolerance.is_some()),
        ("terms", terms.is_some()),
        ("control", control.is_some()),
        ("steps", steps.is_some()),
        ("target_lambda", target_lambda.is_some()),
        ("target_disp_m", target_disp_m.is_some()),
        ("pattern_case_id", pattern_case_id.is_some()),
        ("gravity_case_id", gravity_case_id.is_some()),
        ("control_node", control_node.is_some()),
        ("control_dir", control_dir.is_some()),
        ("stage_mode", stage_mode.is_some()),
        ("creep", creep.is_some()),
        ("shrinkage", shrinkage.is_some()),
        ("auto_steps", auto_steps.is_some()),
    ];
    for (field, is_present) in present {
        if is_present && !relevant.contains(&field) {
            return Err(trf!(
                "field \"{field}\" does not apply to analysis kind \"{kind}\"",
                "字段“{field}”不适用于分析类型“{kind}”"
            ));
        }
    }
    if kind == "linear" && *enabled == Some(false) {
        return Err(
            tr("linear static analysis is the baseline and cannot be disabled").to_string(),
        );
    }
    if let Some(n) = n_modes
        && (*n == 0 || *n > 500)
    {
        return Err(tr("n_modes must be within 1–500").to_string());
    }
    if let Some(n) = max_iterations
        && (*n == 0 || *n > 100_000)
    {
        return Err(tr("max_iterations must be within 1–100000").to_string());
    }
    if let Some(t) = tolerance
        && (!t.is_finite() || *t <= 0.0 || *t >= 1.0)
    {
        return Err(tr("tolerance must be within (0, 1)").to_string());
    }
    if let Some(t) = terms {
        check_terms(t)?;
    }
    if let Some(c) = control
        && !matches!(c.as_str(), "load" | "displacement" | "arc_length")
    {
        return Err(trf!(
            "unknown nonlinear control \"{c}\" (load/displacement/arc_length)",
            "未知非线性控制“{c}”（load/displacement/arc_length）"
        ));
    }
    if let Some(n) = steps
        && (*n == 0 || *n > 10_000)
    {
        return Err(tr("steps must be within 1–10000").to_string());
    }
    if let Some(v) = target_lambda {
        finite(*v, "target_lambda", 1.0e4)?;
    }
    if let Some(v) = target_disp_m {
        finite(*v, "target_disp_m", 1.0e4)?;
    }
    if let Some(d) = control_dir
        && !matches!(d.as_str(), "x" | "y" | "z")
    {
        return Err(tr("control_dir must be x, y or z").to_string());
    }
    if let Some(n) = auto_steps
        && (*n == 0 || *n > 1000)
    {
        return Err(tr("auto_steps must be within 1–1000").to_string());
    }
    Ok(())
}

fn check_id_list(len: usize) -> Result<(), String> {
    if len == 0 {
        return Err(tr("id list is empty").to_string());
    }
    if len > MAX_IDS {
        return Err(trf!(
            "id list too long ({}, max {})",
            "编号列表过长（{}，上限 {}）",
            len,
            MAX_IDS
        ));
    }
    Ok(())
}

// ── Atomic application ─────────────────────────────────────────────────

/// Outcome of applying a batch to a (cloned) model.
#[derive(Debug, Clone, PartialEq)]
pub struct ApplyOutcome {
    /// One human-readable line per command (preview / execution log).
    pub lines: Vec<String>,
    /// The batch asked to run an analysis: `static` / `nonlinear`.
    pub run_analysis: Option<String>,
    /// Query commands to execute after application (auto-run path).
    pub queries: Vec<AiCommand>,
    /// Whether the model actually changed.
    pub changed: bool,
}

/// Validate + apply `batch` on a clone of `model`.  Atomic: on any
/// error the clone is dropped and the caller keeps the original —
/// an invalid batch changes nothing, and the error names the command.
///
/// The same function produces the preview (dry-run on a clone, lines
/// shown to the user) and the confirmed application, so the preview
/// can never promise something the apply would not do.
pub fn apply_batch(
    model: &EditModel,
    batch: &AiBatch,
) -> Result<(EditModel, ApplyOutcome), String> {
    let mut m = model.clone();
    let before = m.fingerprint();
    let mut node_refs: HashMap<String, NodeId> = HashMap::new();
    let mut elem_refs: HashMap<String, MemberId> = HashMap::new();
    let mut plate_refs: HashMap<String, u32> = HashMap::new();
    let mut combo_refs: HashMap<String, LoadCaseId> = HashMap::new();
    let mut lines = Vec::new();
    let mut run_analysis: Option<String> = None;
    let mut queries = Vec::new();

    let resolve_node =
        |m: &EditModel, refs: &HashMap<String, NodeId>, r: &NodeRef| -> Result<NodeId, String> {
            match r {
                NodeRef::Id(id) => {
                    if m.node(NodeId(*id)).is_some() {
                        Ok(NodeId(*id))
                    } else {
                        Err(trf!("node {} does not exist", "节点 {} 不存在", id))
                    }
                }
                NodeRef::Ref(name) => refs.get(name).copied().ok_or_else(|| {
                    trf!(
                        "unknown node ref \"{name}\" (define it with create_node ref first)",
                        "未知节点引用“{name}”（请先用 create_node 的 ref 定义）"
                    )
                }),
            }
        };
    let resolve_elem = |m: &EditModel,
                        refs: &HashMap<String, MemberId>,
                        r: &ElemRef|
     -> Result<MemberId, String> {
        match r {
            ElemRef::Id(id) => {
                if m.member(MemberId(*id)).is_some() {
                    Ok(MemberId(*id))
                } else {
                    Err(trf!("element {} does not exist", "单元 {} 不存在", id))
                }
            }
            ElemRef::Ref(name) => refs.get(name).copied().ok_or_else(|| {
                trf!(
                    "unknown element ref \"{name}\" (define it with create_beam ref first)",
                    "未知单元引用“{name}”（请先用 create_beam 的 ref 定义）"
                )
            }),
        }
    };

    for (i, cmd) in batch.commands.iter().enumerate() {
        let step = |e: String| {
            trf!(
                "command {} ({}): {e}",
                "第 {} 条命令（{}）：{e}",
                i + 1,
                cmd.op_name()
            )
        };
        match cmd {
            AiCommand::CreateNode { x, y, z, r#ref } => {
                if let Some(name) = r#ref
                    && node_refs.contains_key(name)
                {
                    return Err(step(trf!(
                        "duplicate node ref \"{name}\"",
                        "节点引用“{name}”重复"
                    )));
                }
                let id = m.add_node(*x, *y, *z).map_err(|e| step(e.message()))?;
                if let Some(name) = r#ref {
                    node_refs.insert(name.clone(), id);
                }
                lines.push(trf!(
                    "Create node {} at ({x:.3}, {y:.3}, {z:.3}) m",
                    "创建节点 {}，坐标 ({x:.3}, {y:.3}, {z:.3}) m",
                    id.0
                ));
            }
            AiCommand::CreateBeam {
                node_i,
                node_j,
                r#ref,
                section_id,
                material_id,
            } => {
                let ni = resolve_node(&m, &node_refs, node_i).map_err(step)?;
                let nj = resolve_node(&m, &node_refs, node_j).map_err(step)?;
                if let Some(name) = r#ref
                    && elem_refs.contains_key(name)
                {
                    return Err(step(trf!(
                        "duplicate element ref \"{name}\"",
                        "单元引用“{name}”重复"
                    )));
                }
                let id = m.add_member(ni, nj).map_err(|e| step(e.message()))?;
                if section_id.is_some() || material_id.is_some() {
                    m.assign_properties(
                        &[id],
                        material_id.map(MaterialId),
                        section_id.map(SectionId),
                    )
                    .map_err(|e| step(e.message()))?;
                }
                if let Some(name) = r#ref {
                    elem_refs.insert(name.clone(), id);
                }
                lines.push(trf!(
                    "Create beam element {} (node {} → {})",
                    "创建梁单元 {}（节点 {} → {}）",
                    id.0,
                    ni.0,
                    nj.0
                ));
            }
            AiCommand::CreatePlate {
                nodes,
                thickness_m,
                material_id,
                r#ref,
            } => {
                let mut ids = Vec::with_capacity(nodes.len());
                for n in nodes {
                    ids.push(resolve_node(&m, &node_refs, n).map_err(step)?);
                }
                if let Some(mid) = material_id
                    && m.material(MaterialId(*mid)).is_none()
                {
                    return Err(step(trf!(
                        "material {mid} does not exist",
                        "材料 {mid} 不存在"
                    )));
                }
                let plate_id = m.add_plate(&ids).map_err(|e| step(e.message()))?;
                if thickness_m.is_some() || material_id.is_some() {
                    let t = *thickness_m;
                    let mat = *material_id;
                    m.edit_plates(|d| {
                        if let Some(p) = d.plates.iter_mut().find(|p| p.id == plate_id) {
                            if let Some(t) = t {
                                p.thickness = t;
                            }
                            if mat.is_some() {
                                p.material = mat;
                            }
                        }
                    })
                    .map_err(|e| step(e.message()))?;
                }
                if let Some(name) = r#ref {
                    plate_refs.insert(name.clone(), plate_id);
                }
                let node_list = ids
                    .iter()
                    .map(|n| n.0.to_string())
                    .collect::<Vec<_>>()
                    .join(", ");
                lines.push(trf!(
                    "Create plate element {} (nodes {})",
                    "创建板单元 {}（节点 {}）",
                    plate_id,
                    node_list
                ));
            }
            AiCommand::AssignSection {
                elements,
                section_id,
            } => {
                let ids = resolve_elems(&m, &elem_refs, elements, &resolve_elem).map_err(step)?;
                m.assign_properties(&ids, None, Some(SectionId(*section_id)))
                    .map_err(|e| step(e.message()))?;
                lines.push(trf!(
                    "Assign section {} to {} element(s)",
                    "将截面 {} 赋给 {} 个单元",
                    section_id,
                    ids.len()
                ));
            }
            AiCommand::AssignMaterial {
                elements,
                material_id,
            } => {
                let ids = resolve_elems(&m, &elem_refs, elements, &resolve_elem).map_err(step)?;
                m.assign_properties(&ids, Some(MaterialId(*material_id)), None)
                    .map_err(|e| step(e.message()))?;
                lines.push(trf!(
                    "Assign material {} to {} element(s)",
                    "将材料 {} 赋给 {} 个单元",
                    material_id,
                    ids.len()
                ));
            }
            AiCommand::ModifyElements {
                elements,
                section_id,
                material_id,
            } => {
                let ids = resolve_elems(&m, &elem_refs, elements, &resolve_elem).map_err(step)?;
                m.assign_properties(&ids, material_id.map(MaterialId), section_id.map(SectionId))
                    .map_err(|e| step(e.message()))?;
                lines.push(trf!(
                    "Modify {} element(s) (section {}, material {})",
                    "修改 {} 个单元（截面 {}，材料 {}）",
                    ids.len(),
                    section_id.map_or_else(|| "—".to_string(), |v| v.to_string()),
                    material_id.map_or_else(|| "—".to_string(), |v| v.to_string())
                ));
            }
            AiCommand::SetBoundary { node, kind, dofs } => {
                let id = resolve_node(&m, &node_refs, node).map_err(step)?;
                let spec = match kind.as_str() {
                    "fixed" => SupportSpec::fixed(),
                    "pinned" => SupportSpec::pinned(),
                    "free" => SupportSpec::free(),
                    _ => {
                        let flags = dofs.unwrap_or([false; 6]);
                        SupportSpec::custom(flags.map(|c| c.then_some(0.0)))
                    }
                };
                if spec.is_free() {
                    m.clear_support(id).map_err(|e| step(e.message()))?;
                } else {
                    m.set_support(id, spec).map_err(|e| step(e.message()))?;
                }
                lines.push(trf!(
                    "Set boundary of node {} to {}",
                    "将节点 {} 的边界设为 {}",
                    id.0,
                    tr(match kind.as_str() {
                        "fixed" => "fixed",
                        "pinned" => "pinned",
                        "free" => "free (no support)",
                        _ => "custom",
                    })
                ));
            }
            AiCommand::NodalLoad {
                node,
                fx,
                fy,
                fz,
                mx,
                my,
                mz,
            } => {
                let id = resolve_node(&m, &node_refs, node).map_err(step)?;
                let spec = NodalLoadSpec::new(
                    fx * 1000.0,
                    fy * 1000.0,
                    fz * 1000.0,
                    mx * 1000.0,
                    my * 1000.0,
                    mz * 1000.0,
                );
                if spec.is_zero() {
                    m.clear_nodal_load(id).map_err(|e| step(e.message()))?;
                    lines.push(trf!(
                        "Clear nodal load at node {}",
                        "清除节点 {} 的节点荷载",
                        id.0
                    ));
                } else {
                    m.set_nodal_load(id, spec).map_err(|e| step(e.message()))?;
                    lines.push(trf!(
                        "Nodal load at node {}: Fx={fx} Fy={fy} Fz={fz} kN, Mx={mx} My={my} Mz={mz} kN·m",
                        "节点 {} 荷载：Fx={fx} Fy={fy} Fz={fz} kN，Mx={mx} My={my} Mz={mz} kN·m",
                        id.0
                    ));
                }
            }
            AiCommand::ElementLoad {
                element,
                qx,
                qy,
                qz,
            } => {
                let id = resolve_elem(&m, &elem_refs, element).map_err(step)?;
                let load = MemberUniformLoad3D::new(qx * 1000.0, qy * 1000.0, qz * 1000.0);
                if load.is_zero() {
                    m.clear_member_uniform_load(id)
                        .map_err(|e| step(e.message()))?;
                    lines.push(trf!(
                        "Clear distributed load on element {}",
                        "清除单元 {} 的均布荷载",
                        id.0
                    ));
                } else {
                    m.set_member_uniform_load(id, load)
                        .map_err(|e| step(e.message()))?;
                    lines.push(trf!(
                        "Distributed load on element {}: qx={qx} qy={qy} qz={qz} kN/m (local)",
                        "单元 {} 均布荷载：qx={qx} qy={qy} qz={qz} kN/m（局部坐标）",
                        id.0
                    ));
                }
            }
            AiCommand::DeleteElements { elements, plates } => {
                let ids = if elements.is_empty() {
                    Vec::new()
                } else {
                    resolve_elems(&m, &elem_refs, elements, &resolve_elem).map_err(step)?
                };
                for p in plates {
                    if m.plates().plate(*p).is_none() {
                        return Err(step(trf!("plate {p} does not exist", "板单元 {p} 不存在")));
                    }
                }
                for id in &ids {
                    m.delete_member(*id).map_err(|e| step(e.message()))?;
                }
                if !plates.is_empty() {
                    let gone = plates.clone();
                    m.edit_plates(|d| d.remove_plates(&gone))
                        .map_err(|e| step(e.message()))?;
                }
                lines.push(trf!(
                    "Delete {} beam element(s) and {} plate(s)",
                    "删除 {} 个梁单元和 {} 个板单元",
                    ids.len(),
                    plates.len()
                ));
            }
            AiCommand::ScaleLoads { factor, case_id } => {
                let case = case_id.map(LoadCaseId).unwrap_or_else(|| m.active_case());
                if m.load_case(case).is_none() {
                    return Err(step(trf!(
                        "load case {} does not exist",
                        "荷载工况 {} 不存在",
                        case.0
                    )));
                }
                let n = scale_case_loads(&mut m, case, *factor).map_err(step)?;
                lines.push(trf!(
                    "Scale {} load(s) in case {} by {factor}",
                    "将 {} 条荷载（工况 {}）乘以 {factor}",
                    n,
                    case.0
                ));
            }
            AiCommand::SetAnalysis { .. } => {
                let line = apply_set_analysis(&mut m, cmd).map_err(step)?;
                lines.push(line);
            }
            AiCommand::CreateCombination { name, terms, r#ref } => {
                if let Some(n) = r#ref
                    && combo_refs.contains_key(n)
                {
                    return Err(step(trf!(
                        "duplicate combination ref \"{n}\"",
                        "组合引用“{n}”重复"
                    )));
                }
                if m.combinations().iter().any(|c| c.name == name.trim()) {
                    return Err(step(trf!(
                        "a combination named \"{}\" already exists",
                        "已存在名为“{}”的组合",
                        name.trim()
                    )));
                }
                let combo_terms = resolve_terms(&m, terms).map_err(step)?;
                let id = m
                    .add_load_combination(name)
                    .map_err(|e| step(e.message()))?;
                m.set_combination_terms(id, combo_terms)
                    .map_err(|e| step(e.message()))?;
                if let Some(n) = r#ref {
                    combo_refs.insert(n.clone(), id);
                }
                lines.push(trf!(
                    "Create load combination {} \"{}\" ({})",
                    "创建荷载组合 {}“{}”({})",
                    id.0,
                    name.trim(),
                    terms_label(terms)
                ));
            }
            AiCommand::ModifyCombination {
                combination_id,
                name,
                new_name,
                terms,
            } => {
                let id = resolve_combination(&m, *combination_id, name.as_deref()).map_err(step)?;
                if let Some(t) = terms {
                    let combo_terms = resolve_terms(&m, t).map_err(step)?;
                    m.set_combination_terms(id, combo_terms)
                        .map_err(|e| step(e.message()))?;
                }
                if let Some(n) = new_name {
                    m.rename_load_combination(id, n)
                        .map_err(|e| step(e.message()))?;
                }
                let label = m
                    .combination(id)
                    .map(|c| c.name.clone())
                    .unwrap_or_default();
                lines.push(trf!(
                    "Modify load combination {} \"{}\"",
                    "修改荷载组合 {}“{}”",
                    id.0,
                    label
                ));
            }
            AiCommand::DeleteCombination {
                combination_id,
                name,
            } => {
                let id = resolve_combination(&m, *combination_id, name.as_deref()).map_err(step)?;
                let label = m
                    .combination(id)
                    .map(|c| c.name.clone())
                    .unwrap_or_default();
                m.delete_load_combination(id)
                    .map_err(|e| step(e.message()))?;
                lines.push(trf!(
                    "Delete load combination {} \"{}\"",
                    "删除荷载组合 {}“{}”",
                    id.0,
                    label
                ));
            }
            AiCommand::LinearArray {
                elements,
                plates,
                nodes,
                dx,
                dy,
                dz,
                count,
                copy_boundary,
                copy_loads,
            } => {
                let sel =
                    resolve_array_selection(&m, &elem_refs, &node_refs, elements, plates, nodes)
                        .map_err(step)?;
                let out = m
                    .transform_selection(
                        &sel,
                        &TransformSpec::Translate {
                            delta: [*dx, *dy, *dz],
                        },
                        TransformMode::Copy { times: *count },
                        array_copy_options(*copy_boundary, *copy_loads),
                    )
                    .map_err(|e| step(e.message()))?;
                lines.push(array_line("Linear array", "线性阵列", &out));
            }
            AiCommand::PolarArray {
                elements,
                plates,
                nodes,
                center,
                axis,
                angle_deg,
                count,
                copy_boundary,
                copy_loads,
            } => {
                let sel =
                    resolve_array_selection(&m, &elem_refs, &node_refs, elements, plates, nodes)
                        .map_err(step)?;
                let out = m
                    .transform_selection(
                        &sel,
                        &TransformSpec::Rotate {
                            center: center.unwrap_or([0.0; 3]),
                            axis: axis.unwrap_or([0.0, 0.0, 1.0]),
                            angle_deg: *angle_deg,
                        },
                        TransformMode::Copy { times: *count },
                        array_copy_options(*copy_boundary, *copy_loads),
                    )
                    .map_err(|e| step(e.message()))?;
                lines.push(array_line("Polar array", "极坐标阵列", &out));
            }
            AiCommand::MirrorSelection {
                elements,
                plates,
                nodes,
                plane,
                offset,
                keep_original,
                copy_boundary,
                copy_loads,
            } => {
                let sel =
                    resolve_array_selection(&m, &elem_refs, &node_refs, elements, plates, nodes)
                        .map_err(step)?;
                let o = offset.unwrap_or(0.0);
                let (point, normal) = match plane.as_str() {
                    "xz" => ([0.0, o, 0.0], [0.0, 1.0, 0.0]),
                    "yz" => ([o, 0.0, 0.0], [1.0, 0.0, 0.0]),
                    _ => ([0.0, 0.0, o], [0.0, 0.0, 1.0]),
                };
                let keep = keep_original.unwrap_or(true);
                let out = m
                    .transform_selection(
                        &sel,
                        &TransformSpec::Mirror { point, normal },
                        if keep {
                            TransformMode::Copy { times: 1 }
                        } else {
                            TransformMode::Move
                        },
                        array_copy_options(*copy_boundary, *copy_loads),
                    )
                    .map_err(|e| step(e.message()))?;
                lines.push(if keep {
                    array_line("Mirror selection", "镜像选择集", &out)
                } else {
                    trf!(
                        "Mirror selection (original moved): {} entit(ies)",
                        "镜像选择集（原实体已移动）：{} 个实体",
                        sel.total()
                    )
                });
            }
            AiCommand::MoveGrid {
                grid_id,
                label,
                position_m,
                move_nodes,
                tolerance_m,
            } => {
                let gid = resolve_grid(&m, *grid_id, label.as_deref()).map_err(step)?;
                let tol = tolerance_m.unwrap_or(crate::storey::DEFAULT_DRIVE_TOL);
                let drive = move_nodes.unwrap_or(true);
                let p = crate::storey::apply_grid_move(&mut m, gid, *position_m, tol, drive)
                    .map_err(step)?;
                lines.push(if p.kind == crate::storey::GridKind::Radial {
                    trf!(
                        "Move radial grid {} to {} degrees (nodes do not move, partial)",
                        "移动放射轴线 {} 至 {}°（节点不移动，partial）",
                        p.label,
                        p.new_position
                    )
                } else if drive {
                    trf!(
                        "Move grid {} from {} to {} m: {} node(s) within {} m translate",
                        "移动轴线 {}：{} → {} m，容差 {} m 内 {} 个节点平移",
                        p.label,
                        p.old_position,
                        p.new_position,
                        p.nodes.len(),
                        tol
                    )
                } else {
                    trf!(
                        "Move grid {} from {} to {} m (axis only, nodes stay)",
                        "移动轴线 {}：{} → {} m（仅轴线，节点不动）",
                        p.label,
                        p.old_position,
                        p.new_position
                    )
                });
            }
            AiCommand::SetStoreyHeight {
                storey_id,
                name,
                height_m,
                mode,
            } => {
                let sid = resolve_storey(&m, *storey_id, name.as_deref()).map_err(step)?;
                let mode = mode
                    .as_deref()
                    .and_then(crate::storey::StoreyDriveMode::parse)
                    .unwrap_or_default();
                let p = crate::storey::apply_storey_height(
                    &mut m,
                    sid,
                    *height_m,
                    mode,
                    crate::storey::DEFAULT_DRIVE_TOL,
                )
                .map_err(step)?;
                lines.push(trf!(
                    "Set storey {} height to {} m ({}): {} node(s) move, {} storey definition(s) shift",
                    "设置楼层 {} 层高为 {} m（{}）：{} 个节点移动，{} 个楼层定义调整",
                    p.name,
                    height_m,
                    crate::i18n::trs(mode.label()),
                    p.nodes.len(),
                    p.shifted_storeys.len()
                ));
            }
            AiCommand::CopyStoreys {
                storey_id,
                name,
                heights_m,
            } => {
                let sid = resolve_storey(&m, *storey_id, name.as_deref()).map_err(step)?;
                let rep = crate::storey::copy_storeys(&mut m, sid, heights_m).map_err(step)?;
                lines.push(trf!(
                    "Copy storeys: {} new storey(s) ({}), {} nodes, {} elements",
                    "复制楼层：新建 {} 层（{}），{} 个节点，{} 个单元",
                    rep.storeys.len(),
                    rep.storeys
                        .iter()
                        .map(|c| format!("{} {} m", c.name, c.height))
                        .collect::<Vec<_>>()
                        .join(", "),
                    rep.total_nodes,
                    rep.total_members
                ));
            }
            AiCommand::ImportTable {
                template,
                text,
                unit_scale,
                on_error,
            } => {
                // Same validation/preview path as the table-import
                // dialog (M4b): apply on the batch clone, so the
                // preview lines are the real outcome and a rejected
                // batch changes nothing.
                let tpl = crate::table_import::TableTemplate::from_key(template)
                    .ok_or_else(|| step(tr("unknown import_table template").to_string()))?;
                let options = crate::table_import::TableImportOptions {
                    unit_scale: unit_scale.unwrap_or(1.0),
                    on_error: match on_error.as_deref() {
                        Some("skip") => crate::table_import::OnError::Skip,
                        _ => crate::table_import::OnError::Abort,
                    },
                    ..Default::default()
                };
                let report = crate::table_import::apply_table_import(&mut m, tpl, text, &options);
                if !report.applied {
                    let first: Vec<String> = report
                        .errors
                        .iter()
                        .take(5)
                        .map(|e| format!("line {}: {}", e.line, e.reason))
                        .collect();
                    return Err(step(trf!(
                        "import_table rejected ({} error row(s), nothing applied): {}",
                        "import_table 被拒绝（{} 行错误，未应用任何更改）：{}",
                        report.errors.len(),
                        first.join("; ")
                    )));
                }
                lines.push(trf!(
                    "Import {} table: {}",
                    "导入{}表：{}",
                    tr(tpl.label()),
                    report.summary()
                ));
                for e in report.errors.iter().take(10) {
                    lines.push(trf!(
                        "  skipped line {}: {}",
                        "  跳过第 {} 行：{}",
                        e.line,
                        e.reason
                    ));
                }
                if report.errors.len() > 10 {
                    lines.push(trf!(
                        "  … and {} more skipped row(s)",
                        "  ……另有 {} 行被跳过",
                        report.errors.len() - 10
                    ));
                }
            }
            AiCommand::RunAnalysis { kind } => {
                let kind = kind.as_deref().unwrap_or("static");
                run_analysis = Some(kind.to_string());
                lines.push(if kind == "nonlinear" {
                    tr("Run nonlinear analysis").to_string()
                } else {
                    tr("Run analysis").to_string()
                });
            }
            AiCommand::QueryResults { .. } | AiCommand::ModelSummary {} => {
                validate_query_ids(&m, cmd).map_err(step)?;
                queries.push(cmd.clone());
                lines.push(match cmd {
                    AiCommand::ModelSummary {} => tr("Query: model summary").to_string(),
                    AiCommand::QueryResults { kind, .. } => trf!(
                        "Query results: {}",
                        "查询结果：{}",
                        tr(match kind.as_str() {
                            "displacements" => "displacements",
                            "reactions" => "reactions",
                            "forces" => "element forces",
                            "digest" => "result digest",
                            _ => "design ratios",
                        })
                    ),
                    _ => unreachable!(),
                });
            }
        }
    }
    let _ = plate_refs; // plate refs are recorded for symmetry; v1 has no plate-ref consumer
    let changed = m.fingerprint() != before;
    Ok((
        m,
        ApplyOutcome {
            lines,
            run_analysis,
            queries,
            changed,
        },
    ))
}

fn array_copy_options(boundary: Option<bool>, loads: Option<bool>) -> CopyOptions {
    CopyOptions {
        boundary: boundary.unwrap_or(true),
        loads: loads.unwrap_or(true),
        ..Default::default()
    }
}

fn array_line(en: &str, zh: &str, out: &structural_model::edit_model::TransformOutcome) -> String {
    let label = if crate::i18n::is_zh() { zh } else { en };
    trf!(
        "{label}: created {a} node(s), {b} element(s), {c} plate(s); {d} duplicate(s) skipped",
        "{label}：新建 {a} 个节点、{b} 个单元、{c} 个板；跳过 {d} 个重复",
        label = label,
        a = out.nodes.len(),
        b = out.members.len(),
        c = out.plates.len(),
        d = out.skipped_duplicates
    )
}

#[allow(clippy::too_many_arguments)]
fn resolve_array_selection(
    m: &EditModel,
    elem_refs: &HashMap<String, MemberId>,
    node_refs: &HashMap<String, NodeId>,
    elements: &[ElemRef],
    plates: &[u32],
    nodes: &[NodeRef],
) -> Result<EditSelection, String> {
    let mut sel = EditSelection::default();
    for e in elements {
        sel.members.push(match e {
            ElemRef::Id(id) => {
                if m.member(MemberId(*id)).is_some() {
                    MemberId(*id)
                } else {
                    return Err(trf!("element {} does not exist", "单元 {} 不存在", id));
                }
            }
            ElemRef::Ref(name) => elem_refs.get(name).copied().ok_or_else(|| {
                trf!(
                    "unknown element ref \"{name}\" (define it with create_beam ref first)",
                    "未知单元引用“{name}”（请先用 create_beam 的 ref 定义）"
                )
            })?,
        });
    }
    for &id in plates {
        if m.plates().plate(id).is_none() {
            return Err(trf!("plate {} does not exist", "板单元 {} 不存在", id));
        }
        sel.plates.push(id);
    }
    for n in nodes {
        sel.nodes.push(match n {
            NodeRef::Id(id) => {
                if m.node(NodeId(*id)).is_some() {
                    NodeId(*id)
                } else {
                    return Err(trf!("node {} does not exist", "节点 {} 不存在", id));
                }
            }
            NodeRef::Ref(name) => node_refs.get(name).copied().ok_or_else(|| {
                trf!(
                    "unknown node ref \"{name}\" (define it with create_node ref first)",
                    "未知节点引用“{name}”（请先用 create_node 的 ref 定义）"
                )
            })?,
        });
    }
    Ok(sel)
}

fn resolve_terms(m: &EditModel, terms: &[ComboTermIn]) -> Result<Vec<ComboTerm>, String> {
    let mut out = Vec::with_capacity(terms.len());
    for t in terms {
        if m.load_case(LoadCaseId(t.case_id)).is_none() {
            return Err(trf!(
                "load case {} does not exist",
                "荷载工况 {} 不存在",
                t.case_id
            ));
        }
        out.push(ComboTerm {
            case: LoadCaseId(t.case_id),
            factor: t.factor,
        });
    }
    Ok(out)
}

fn terms_label(terms: &[ComboTermIn]) -> String {
    terms
        .iter()
        .map(|t| format!("{}×case{}", t.factor, t.case_id))
        .collect::<Vec<_>>()
        .join(" + ")
}

fn resolve_combination(
    m: &EditModel,
    id: Option<u32>,
    name: Option<&str>,
) -> Result<LoadCaseId, String> {
    if let Some(id) = id {
        return if m.combination(LoadCaseId(id)).is_some() {
            Ok(LoadCaseId(id))
        } else {
            Err(trf!(
                "load combination {id} does not exist",
                "荷载组合 {id} 不存在"
            ))
        };
    }
    let name = name.unwrap_or_default().trim();
    m.combinations()
        .iter()
        .find(|c| c.name == name)
        .map(|c| c.id)
        .ok_or_else(|| {
            trf!(
                "no load combination named \"{name}\"",
                "没有名为“{name}”的荷载组合"
            )
        })
}

/// Resolve a grid line by id or exact label (MODELING M3).
fn resolve_grid(m: &EditModel, id: Option<u32>, label: Option<&str>) -> Result<u32, String> {
    let grids = &m.loads().storey.grids;
    if let Some(id) = id {
        return if grids.iter().any(|g| g.id == id) {
            Ok(id)
        } else {
            Err(trf!("grid line {id} does not exist", "轴线 {id} 不存在"))
        };
    }
    let label = label.unwrap_or_default().trim();
    let hits: Vec<u32> = grids
        .iter()
        .filter(|g| g.label == label)
        .map(|g| g.id)
        .collect();
    match hits.as_slice() {
        [one] => Ok(*one),
        [] => Err(trf!(
            "no grid line labelled \"{label}\"",
            "没有名为“{label}”的轴线"
        )),
        _ => Err(trf!(
            "grid label \"{label}\" is ambiguous ({} lines); use grid_id",
            "轴线名“{label}”不唯一（{} 条），请用 grid_id",
            hits.len()
        )),
    }
}

/// Resolve a storey by id or exact name (MODELING M3).
fn resolve_storey(m: &EditModel, id: Option<u32>, name: Option<&str>) -> Result<u32, String> {
    let storeys = &m.loads().storey.storeys;
    if let Some(id) = id {
        return if storeys.iter().any(|s| s.id == id) {
            Ok(id)
        } else {
            Err(trf!("storey {id} does not exist", "楼层 {id} 不存在"))
        };
    }
    let name = name.unwrap_or_default().trim();
    let hits: Vec<u32> = storeys
        .iter()
        .filter(|s| s.name == name)
        .map(|s| s.id)
        .collect();
    match hits.as_slice() {
        [one] => Ok(*one),
        [] => Err(trf!("no storey named \"{name}\"", "没有名为“{name}”的楼层")),
        _ => Err(trf!(
            "storey name \"{name}\" is ambiguous ({} storeys); use storey_id",
            "楼层名“{name}”不唯一（{} 个），请用 storey_id",
            hits.len()
        )),
    }
}

/// Apply one `set_analysis` command; returns the preview line.
/// All writes go through `edit_loads` (validated, rolled back on
/// error), so an invalid configuration changes nothing.
fn apply_set_analysis(m: &mut EditModel, cmd: &AiCommand) -> Result<String, String> {
    let AiCommand::SetAnalysis {
        kind,
        enabled,
        n_modes,
        max_iterations,
        tolerance,
        terms,
        control,
        steps,
        target_lambda,
        target_disp_m,
        pattern_case_id,
        gravity_case_id,
        control_node,
        control_dir,
        stage_mode,
        creep,
        shrinkage,
        auto_steps,
    } = cmd
    else {
        unreachable!()
    };
    // Reference-load cases must exist before touching anything.
    if let Some(t) = terms {
        resolve_terms(m, t)?;
    }
    for case in [pattern_case_id, gravity_case_id].into_iter().flatten() {
        if m.load_case(LoadCaseId(*case)).is_none() {
            return Err(trf!(
                "load case {case} does not exist",
                "荷载工况 {case} 不存在"
            ));
        }
    }
    if let Some(node) = control_node
        && *node != 0
        && m.node(NodeId(*node)).is_none()
    {
        return Err(trf!("node {node} does not exist", "节点 {node} 不存在"));
    }
    let on = enabled.unwrap_or(true);
    let line = match kind.as_str() {
        "linear" => {
            // Baseline: enabling linear clears the P-Δ modifier.
            let had = m.loads().analysis.p_delta.is_some();
            m.edit_loads(|d| d.analysis.p_delta = None)
                .map_err(|e| e.message())?;
            if had {
                tr("Linear static analysis (P-Delta cleared)").to_string()
            } else {
                tr("Linear static analysis (baseline, unchanged)").to_string()
            }
        }
        "modal" => {
            if on {
                let mut eigen = m.loads().analysis.eigen.unwrap_or_default();
                if let Some(n) = n_modes {
                    eigen.n_modes = *n;
                }
                if let Some(n) = max_iterations {
                    eigen.max_iterations = *n;
                }
                if let Some(t) = tolerance {
                    eigen.tolerance = *t;
                }
                let n = eigen.n_modes;
                m.edit_loads(|d| d.analysis.eigen = Some(eigen))
                    .map_err(|e| e.message())?;
                trf!(
                    "Modal (eigenvalue) analysis on: {n} modes",
                    "启用模态（特征值）分析：{n} 阶"
                )
            } else {
                m.edit_loads(|d| d.analysis.eigen = None)
                    .map_err(|e| e.message())?;
                tr("Modal (eigenvalue) analysis off").to_string()
            }
        }
        "buckling" => {
            if on {
                let mut control = m
                    .loads()
                    .analysis
                    .buckling
                    .clone()
                    .unwrap_or(BucklingControl {
                        n_modes: 5,
                        positive_only: true,
                        terms: Vec::new(),
                    });
                if let Some(n) = n_modes {
                    control.n_modes = *n;
                }
                if let Some(t) = terms {
                    control.terms = t
                        .iter()
                        .map(|t| BucklingTerm {
                            case: t.case_id,
                            factor: t.factor,
                            constant: t.constant,
                        })
                        .collect();
                }
                if control.terms.is_empty() {
                    return Err(
                        tr("buckling analysis needs reference-load terms (terms)").to_string()
                    );
                }
                let n = control.n_modes;
                m.edit_loads(|d| d.analysis.buckling = Some(control))
                    .map_err(|e| e.message())?;
                trf!("Buckling analysis on: {n} modes", "启用屈曲分析：{n} 阶")
            } else {
                m.edit_loads(|d| d.analysis.buckling = None)
                    .map_err(|e| e.message())?;
                tr("Buckling analysis off").to_string()
            }
        }
        "p_delta" => {
            if on {
                let mut control = m.loads().analysis.p_delta.clone().unwrap_or_default();
                if control.terms.is_empty() {
                    control.terms = vec![(m.active_case().0, 1.0)];
                }
                if let Some(n) = max_iterations {
                    control.max_iterations = *n;
                }
                if let Some(t) = tolerance {
                    control.tolerance = *t;
                }
                if let Some(t) = terms {
                    control.terms = t.iter().map(|t| (t.case_id, t.factor)).collect();
                }
                let (iters, tol) = (control.max_iterations, control.tolerance);
                m.edit_loads(|d| d.analysis.p_delta = Some(control))
                    .map_err(|e| e.message())?;
                trf!(
                    "P-Delta analysis on: max {iters} iterations, tolerance {tol}",
                    "启用 P-Δ 分析：最多 {iters} 次迭代，容差 {tol}"
                )
            } else {
                m.edit_loads(|d| d.analysis.p_delta = None)
                    .map_err(|e| e.message())?;
                tr("P-Delta analysis off").to_string()
            }
        }
        "nonlinear" => {
            let mut nl = m.loads().nonlinear.clone();
            if let Some(c) = control {
                nl.control = match c.as_str() {
                    "load" => 0,
                    "arc_length" => 2,
                    _ => 1,
                };
            }
            if let Some(n) = steps {
                nl.steps = *n;
            }
            if let Some(n) = max_iterations {
                nl.max_iterations = *n;
            }
            if let Some(t) = tolerance {
                nl.tolerance = *t;
            }
            if let Some(v) = target_lambda {
                nl.target_lambda = *v;
            }
            if let Some(v) = target_disp_m {
                nl.target_disp = *v;
            }
            if let Some(c) = pattern_case_id {
                nl.pattern_case = *c;
            }
            if let Some(c) = gravity_case_id {
                nl.gravity_case = *c;
            }
            if let Some(n) = control_node {
                nl.control_node = *n;
            }
            if let Some(d) = control_dir {
                nl.control_dir = match d.as_str() {
                    "x" => 0,
                    "y" => 1,
                    _ => 2,
                };
            }
            if let Some(b) = stage_mode {
                nl.stage_mode = *b;
            }
            let (ctrl, steps_n) = (nl.control, nl.steps);
            m.edit_loads(|d| d.nonlinear = nl)
                .map_err(|e| e.message())?;
            trf!(
                "Nonlinear analysis configured: control {}, {steps_n} steps (run with run_analysis kind nonlinear)",
                "非线性分析已配置：控制方式 {}，{steps_n} 步（用 run_analysis kind nonlinear 运行）",
                tr(match ctrl {
                    0 => "load",
                    2 => "arc-length",
                    _ => "displacement",
                })
            )
        }
        "construction_stages" => {
            if on && m.loads().stage.stages.is_empty() {
                return Err(tr(
                    "no construction stages are defined yet — define stages in the GUI first (the AI cannot create stages yet, partial)",
                )
                .to_string());
            }
            let n_stages = m.loads().stage.stages.len();
            let (creep_v, shrink_v, auto_v) = (*creep, *shrinkage, *auto_steps);
            m.edit_loads(|d| {
                if !on {
                    d.stage.control.creep = false;
                    d.stage.control.shrinkage = false;
                }
                if let Some(b) = creep_v {
                    d.stage.control.creep = b;
                }
                if let Some(b) = shrink_v {
                    d.stage.control.shrinkage = b;
                }
                if let Some(n) = auto_v {
                    d.stage.control.auto_steps = n as usize;
                }
            })
            .map_err(|e| e.message())?;
            if on {
                trf!(
                    "Construction-stage analysis on: {n_stages} stages (runs inside the main analysis)",
                    "启用施工阶段分析：{n_stages} 个阶段（随主分析运行）"
                )
            } else {
                tr("Construction-stage time effects off (creep/shrinkage)").to_string()
            }
        }
        _ => unreachable!("kind validated in validate_set_analysis"),
    };
    Ok(line)
}

type ElemResolver<'a> =
    &'a dyn Fn(&EditModel, &HashMap<String, MemberId>, &ElemRef) -> Result<MemberId, String>;

fn resolve_elems(
    m: &EditModel,
    refs: &HashMap<String, MemberId>,
    elements: &[ElemRef],
    resolve: ElemResolver<'_>,
) -> Result<Vec<MemberId>, String> {
    let mut ids = Vec::with_capacity(elements.len());
    for e in elements {
        let id = resolve(m, refs, e)?;
        if !ids.contains(&id) {
            ids.push(id);
        }
    }
    Ok(ids)
}

/// Scale every load record of `case` (nodal / uniform / point).
/// The active case is restored afterwards.
fn scale_case_loads(m: &mut EditModel, case: LoadCaseId, factor: f64) -> Result<usize, String> {
    let active = m.active_case();
    m.set_active_case(case).map_err(|e| e.message())?;
    let nodal = m.nodal_loads_in(case);
    let uniform = m.member_uniform_loads_in(case);
    let point = m.member_point_loads_in(case);
    let n = nodal.len() + uniform.len() + point.len();
    let mut result = Ok(());
    for (id, spec) in nodal {
        let scaled = NodalLoadSpec::new(
            spec.fx * factor,
            spec.fy * factor,
            spec.fz * factor,
            spec.mx * factor,
            spec.my * factor,
            spec.mz * factor,
        );
        result = if scaled.is_zero() {
            m.clear_nodal_load(id)
        } else {
            m.set_nodal_load(id, scaled)
        }
        .map_err(|e| e.message());
        if result.is_err() {
            break;
        }
    }
    if result.is_ok() {
        for (id, load) in uniform {
            let scaled =
                MemberUniformLoad3D::new(load.qx * factor, load.qy * factor, load.qz * factor);
            result = if scaled.is_zero() {
                m.clear_member_uniform_load(id)
            } else {
                m.set_member_uniform_load(id, scaled)
            }
            .map_err(|e| e.message());
            if result.is_err() {
                break;
            }
        }
    }
    if result.is_ok() && !point.is_empty() {
        // Point loads have no in-place update by identity; rewrite the
        // case's records member by member.
        let mut by_member: HashMap<MemberId, Vec<MemberPointLoad3D>> = HashMap::new();
        for (id, load) in point {
            by_member
                .entry(id)
                .or_default()
                .push(MemberPointLoad3D::new(
                    load.xi,
                    load.fx * factor,
                    load.fy * factor,
                    load.fz * factor,
                ));
        }
        for (id, loads) in by_member {
            result = m.clear_member_point_loads(id).map_err(|e| e.message());
            if result.is_err() {
                break;
            }
            for load in loads {
                if load.is_zero() {
                    continue;
                }
                result = m.add_member_point_load(id, load).map_err(|e| e.message());
                if result.is_err() {
                    break;
                }
            }
            if result.is_err() {
                break;
            }
        }
    }
    let _ = m.set_active_case(active);
    result.map(|()| n)
}

fn validate_query_ids(m: &EditModel, cmd: &AiCommand) -> Result<(), String> {
    if let AiCommand::QueryResults { kind, ids, .. } = cmd
        && let Some(ids) = ids
    {
        for id in ids {
            let exists = match kind.as_str() {
                "displacements" | "reactions" => m.node(NodeId(*id)).is_some(),
                _ => m.member(MemberId(*id)).is_some(),
            };
            if !exists {
                return Err(trf!("query id {id} does not exist", "查询编号 {id} 不存在"));
            }
        }
    }
    Ok(())
}

// ── Model summary (context) ────────────────────────────────────────────

/// The exact model-summary text sent as context (when enabled) and
/// returned by `model_summary`.  Plain text, language-neutral labels
/// with units, capped: full node/member lists only for small models.
pub fn model_summary(model: &EditModel) -> String {
    let mut out = String::new();
    let nodes = model.nodes();
    let members = model.members();
    out.push_str(&format!(
        "Model summary (Z up; coordinates m; loads kN / kN·m / kN/m):\n\
         nodes: {}, beam elements: {}, plate elements: {}, supports: {}\n",
        nodes.len(),
        members.len(),
        model.plates().plates.len(),
        model.supports().len()
    ));
    if !nodes.is_empty() {
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for n in nodes {
            for (i, v) in [n.x, n.y, n.z].into_iter().enumerate() {
                lo[i] = lo[i].min(v);
                hi[i] = hi[i].max(v);
            }
        }
        out.push_str(&format!(
            "bounding box: x [{:.3}, {:.3}], y [{:.3}, {:.3}], z [{:.3}, {:.3}] m\n",
            lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]
        ));
        out.push_str(&format!(
            "node ids: {}..{} (next {}), element ids: {}..{} (next {})\n",
            nodes.iter().map(|n| n.id.0).min().unwrap_or(0),
            nodes.iter().map(|n| n.id.0).max().unwrap_or(0),
            model.next_node_id(),
            members.iter().map(|m| m.id.0).min().unwrap_or(0),
            members.iter().map(|m| m.id.0).max().unwrap_or(0),
            model.next_member_id()
        ));
    }
    if model.materials().is_empty() {
        out.push_str("materials: none defined\n");
    } else {
        out.push_str("materials (id: name):\n");
        for m in model.materials().iter().take(50) {
            out.push_str(&format!("  {}: {}\n", m.id.0, m.name));
        }
    }
    if model.sections().is_empty() {
        out.push_str("sections: none defined\n");
    } else {
        out.push_str("sections (id: name):\n");
        for s in model.sections().iter().take(50) {
            out.push_str(&format!("  {}: {}\n", s.id.0, s.name));
        }
    }
    out.push_str("load cases (id: name, * = active):\n");
    for c in model.load_cases() {
        out.push_str(&format!(
            "  {}: {}{}\n",
            c.id.0,
            c.name,
            if c.id == model.active_case() {
                " *"
            } else {
                ""
            }
        ));
    }
    if model.combinations().is_empty() {
        out.push_str("load combinations: none defined\n");
    } else {
        out.push_str("load combinations (id: name = terms):\n");
        for c in model.combinations().iter().take(50) {
            let terms = c
                .terms
                .iter()
                .map(|t| format!("{}×case{}", t.factor, t.case.0))
                .collect::<Vec<_>>()
                .join(" + ");
            out.push_str(&format!("  {}: {} = {}\n", c.id.0, c.name, terms));
        }
    }
    {
        let a = &model.loads().analysis;
        let nl = &model.loads().nonlinear;
        out.push_str(&format!(
            "analysis config: modal {}, buckling {}, p_delta {}, nonlinear control {} steps {}, construction stages {}\n",
            a.eigen
                .map_or_else(|| "off".to_string(), |e| format!("on ({} modes)", e.n_modes)),
            a.buckling
                .as_ref()
                .map_or_else(|| "off".to_string(), |b| format!("on ({} modes)", b.n_modes)),
            if a.p_delta.is_some() { "on" } else { "off" },
            match nl.control {
                0 => "load",
                2 => "arc_length",
                _ => "displacement",
            },
            nl.steps,
            model.loads().stage.stages.len()
        ));
    }
    {
        let d = &model.loads().storey;
        if d.grids.is_empty() {
            out.push_str("grid lines: none defined\n");
        } else {
            out.push_str("grid lines (id: label kind position):\n");
            for g in d.grids.iter().take(100) {
                out.push_str(&format!(
                    "  {}: {} {:?} {:.3}\n",
                    g.id, g.label, g.kind, g.position
                ));
            }
        }
        if d.storeys.is_empty() {
            out.push_str("storeys: none defined\n");
        } else {
            out.push_str("storeys (id: name, base elevation m, height m):\n");
            for st in d.sorted_storeys().into_iter().take(100) {
                out.push_str(&format!(
                    "  {}: {}, {:.3}, {:.3}\n",
                    st.id, st.name, st.elevation, st.height
                ));
            }
        }
    }
    out.push_str(&format!(
        "loads in active case: {} nodal, {} distributed, {} point\n",
        model.n_nodal_loads(),
        model.n_member_uniform_loads(),
        model.member_point_loads().len()
    ));
    if !model.supports().is_empty() {
        let list: Vec<String> = model
            .supports()
            .iter()
            .take(50)
            .map(|(id, spec)| format!("{}:{}", id.0, spec.label()))
            .collect();
        out.push_str(&format!("supports (node:kind): {}\n", list.join(", ")));
    }
    if nodes.len() <= 60 {
        out.push_str("nodes (id: x, y, z):\n");
        for n in nodes {
            out.push_str(&format!(
                "  {}: {:.3}, {:.3}, {:.3}\n",
                n.id.0, n.x, n.y, n.z
            ));
        }
    } else {
        out.push_str("node list omitted (large model); ask the user for specific ids.\n");
    }
    if members.len() <= 80 {
        out.push_str("beam elements (id: node_i -> node_j, section, material):\n");
        for m in members {
            out.push_str(&format!(
                "  {}: {} -> {}, section {}, material {}\n",
                m.id.0,
                m.node_i.0,
                m.node_j.0,
                m.section_id.map_or_else(|| "-".into(), |s| s.0.to_string()),
                m.material.map_or_else(|| "-".into(), |s| s.0.to_string())
            ));
        }
    } else {
        out.push_str("element list omitted (large model); ask the user for specific ids.\n");
    }
    out
}

// ── Result queries ─────────────────────────────────────────────────────

/// One design-ratio row collected by the UI from whichever design
/// checks have current results: `(check name, element id, ratio)`.
pub type DesignRatioRow = (String, u32, f64);

/// Execute one query command against the current result (if any).
/// Returns a plain-text table for the chat / log.  `result` must be
/// the *current* analysis result (the caller passes `None` when it is
/// stale or absent — queries then say so instead of inventing data).
pub fn run_query(
    model: &EditModel,
    result: Option<&FrameAnalysisResult3D>,
    ratios: &[DesignRatioRow],
    cmd: &AiCommand,
) -> String {
    match cmd {
        AiCommand::ModelSummary {} => model_summary(model),
        AiCommand::QueryResults { kind, ids, top_n } => {
            let top = top_n.unwrap_or(20).clamp(1, 200);
            match kind.as_str() {
                "digest" => result_digest(model, result, ratios, top),
                "design_ratios" => query_ratios(ratios, ids.as_deref(), top),
                _ => {
                    let Some(result) = result else {
                        return tr(
                            "No current analysis result. Run the analysis first (stale results are not queried).",
                        )
                        .to_string();
                    };
                    match kind.as_str() {
                        "displacements" => query_nodes(model, result, ids.as_deref(), top, false),
                        "reactions" => query_nodes(model, result, ids.as_deref(), top, true),
                        _ => query_forces(model, result, ids.as_deref(), top),
                    }
                }
            }
        }
        _ => tr("Not a query command.").to_string(),
    }
}

fn query_nodes(
    model: &EditModel,
    result: &FrameAnalysisResult3D,
    ids: Option<&[u32]>,
    top: usize,
    reactions: bool,
) -> String {
    // Result rows are in model node order.
    let mut rows: Vec<(u32, [f64; 6], f64)> = Vec::new();
    for (idx, node) in model.nodes().iter().enumerate() {
        if let Some(ids) = ids
            && !ids.contains(&node.id.0)
        {
            continue;
        }
        let src = if reactions {
            &result.reactions
        } else {
            &result.displacements
        };
        if src.len() < (idx + 1) * 6 {
            continue;
        }
        let mut v = [0.0; 6];
        v.copy_from_slice(&src[idx * 6..idx * 6 + 6]);
        let mag = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if reactions && mag == 0.0 && v[3..].iter().all(|x| *x == 0.0) && ids.is_none() {
            continue; // only supported nodes carry reactions
        }
        rows.push((node.id.0, v, mag));
    }
    if ids.is_none() {
        rows.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap_or(std::cmp::Ordering::Equal));
        rows.truncate(top);
    }
    if rows.is_empty() {
        return tr("No rows (empty model or no reactions).").to_string();
    }
    let mut out = if reactions {
        tr("Reactions (kN, kN·m): node Rx Ry Rz Mx My Mz\n").to_string()
    } else {
        tr("Displacements (mm, rad×1000): node ux uy uz rx ry rz\n").to_string()
    };
    for (id, v, _) in rows {
        if reactions {
            out.push_str(&format!(
                "{}: {:.3} {:.3} {:.3} {:.3} {:.3} {:.3}\n",
                id,
                v[0] / 1000.0,
                v[1] / 1000.0,
                v[2] / 1000.0,
                v[3] / 1000.0,
                v[4] / 1000.0,
                v[5] / 1000.0
            ));
        } else {
            out.push_str(&format!(
                "{}: {:.3} {:.3} {:.3} {:.4} {:.4} {:.4}\n",
                id,
                v[0] * 1000.0,
                v[1] * 1000.0,
                v[2] * 1000.0,
                v[3] * 1000.0,
                v[4] * 1000.0,
                v[5] * 1000.0
            ));
        }
    }
    out
}

fn query_forces(
    model: &EditModel,
    result: &FrameAnalysisResult3D,
    ids: Option<&[u32]>,
    top: usize,
) -> String {
    let mut rows: Vec<(u32, [f64; 12], f64)> = Vec::new();
    for (idx, member) in model.members().iter().enumerate() {
        if let Some(ids) = ids
            && !ids.contains(&member.id.0)
        {
            continue;
        }
        let Some(f) = result.member_end_forces.get(idx) else {
            continue;
        };
        let mag = f.iter().fold(0.0f64, |a, v| a.max(v.abs()));
        rows.push((member.id.0, *f, mag));
    }
    if ids.is_none() {
        rows.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap_or(std::cmp::Ordering::Equal));
        rows.truncate(top);
    }
    if rows.is_empty() {
        return tr("No element forces (no beam elements).").to_string();
    }
    let mut out = tr(
        "Element end forces, local axes (kN, kN·m): element | i: Fx Fy Fz Mx My Mz | j: Fx Fy Fz Mx My Mz\n",
    )
    .to_string();
    for (id, f, _) in rows {
        let vals: Vec<String> = f.iter().map(|v| format!("{:.2}", v / 1000.0)).collect();
        out.push_str(&format!(
            "{} | {} | {}\n",
            id,
            vals[..6].join(" "),
            vals[6..].join(" ")
        ));
    }
    out
}

fn query_ratios(ratios: &[DesignRatioRow], ids: Option<&[u32]>, top: usize) -> String {
    let mut rows: Vec<&DesignRatioRow> = ratios
        .iter()
        .filter(|(_, id, _)| ids.is_none_or(|ids| ids.contains(id)))
        .collect();
    if rows.is_empty() {
        return tr(
            "No current design results. Run a design check first; ratios marked partial in the app stay partial here.",
        )
        .to_string();
    }
    rows.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap_or(std::cmp::Ordering::Equal));
    rows.truncate(top);
    let mut out = tr("Design ratios (highest first): check, element, ratio\n").to_string();
    for (check, id, ratio) in rows {
        out.push_str(&format!("{check}, {id}, {ratio:.3}\n"));
    }
    out
}

/// Structured result digest for AI interpretation (round 2): maximum
/// displacements (with node), storey drift when storeys are defined,
/// reaction sums, element-force envelope, and the design NG list
/// (ratio > 1) with element location.  Plain text with units, capped
/// at `top` rows per section.  This exact text is what the panel
/// previews before sending it for interpretation; partial labelling
/// of the underlying checks is preserved, never upgraded.
pub fn result_digest(
    model: &EditModel,
    result: Option<&FrameAnalysisResult3D>,
    ratios: &[DesignRatioRow],
    top: usize,
) -> String {
    let top = top.clamp(1, 200);
    let mut out = String::from(
        "Result digest (displacements mm, rotations mrad, forces kN, moments kN·m; Z up):\n",
    );
    match result {
        None => {
            out.push_str(
                "analysis result: none current (run the analysis first; stale results are not summarised)\n",
            );
        }
        Some(result) => {
            // Maximum |displacement| per component, with node id.
            let labels = ["ux", "uy", "uz", "rx", "ry", "rz"];
            out.push_str("maximum displacements:\n");
            for (comp, label) in labels.iter().enumerate() {
                let mut best: Option<(u32, f64)> = None;
                for (idx, node) in model.nodes().iter().enumerate() {
                    let Some(v) = result.displacements.get(idx * 6 + comp) else {
                        continue;
                    };
                    if best.is_none_or(|(_, b)| v.abs() > b.abs()) {
                        best = Some((node.id.0, *v));
                    }
                }
                if let Some((id, v)) = best {
                    let shown = v * 1000.0;
                    out.push_str(&format!("  {label} = {shown:.3} at node {id}\n"));
                }
            }
            // Storey drift from defined storeys: max horizontal
            // displacement of nodes at each floor level (within
            // 1 cm), differenced between consecutive levels.
            let storeys = &model.loads().storey.storeys;
            if !storeys.is_empty() {
                let mut levels: Vec<(String, f64, f64, f64)> = Vec::new(); // name, floor z, max |ux|, max |uy| (m)
                let mut sorted: Vec<_> = storeys.iter().collect();
                sorted.sort_by(|a, b| a.floor_z().partial_cmp(&b.floor_z()).unwrap());
                for s in sorted {
                    let (mut mx, mut my) = (0.0f64, 0.0f64);
                    for (idx, node) in model.nodes().iter().enumerate() {
                        if (node.z - s.floor_z()).abs() > 0.01 {
                            continue;
                        }
                        if let Some(ux) = result.displacements.get(idx * 6) {
                            mx = mx.max(ux.abs());
                        }
                        if let Some(uy) = result.displacements.get(idx * 6 + 1) {
                            my = my.max(uy.abs());
                        }
                    }
                    levels.push((s.name.clone(), s.floor_z(), mx, my));
                }
                out.push_str(
                    "storey drift (max |u| at floor level, differenced; partial: envelope, not same-node drift):\n",
                );
                let mut prev: Option<(f64, f64, f64)> = None;
                for (name, z, mx, my) in &levels {
                    match prev {
                        Some((pz, pmx, pmy)) if z > &pz => {
                            let h = z - pz;
                            let dx = (mx - pmx).abs();
                            let dy = (my - pmy).abs();
                            let ratio = |d: f64| {
                                if d > 0.0 {
                                    format!("1/{:.0}", h / d)
                                } else {
                                    "—".to_string()
                                }
                            };
                            out.push_str(&format!(
                                "  {name} (z={z:.2} m): drift x {:.2} mm ({}) y {:.2} mm ({})\n",
                                dx * 1000.0,
                                ratio(dx),
                                dy * 1000.0,
                                ratio(dy)
                            ));
                        }
                        _ => out.push_str(&format!(
                            "  {name} (z={z:.2} m): max |ux| {:.2} mm, max |uy| {:.2} mm\n",
                            mx * 1000.0,
                            my * 1000.0
                        )),
                    }
                    prev = Some((*z, *mx, *my));
                }
            }
            // Reaction sums (equilibrium sanity).
            let mut sums = [0.0f64; 6];
            for (idx, _) in model.nodes().iter().enumerate() {
                for (comp, sum) in sums.iter_mut().enumerate() {
                    if let Some(v) = result.reactions.get(idx * 6 + comp) {
                        *sum += v;
                    }
                }
            }
            out.push_str(&format!(
                "reaction sums: Rx={:.2} Ry={:.2} Rz={:.2} kN, Mx={:.2} My={:.2} Mz={:.2} kN·m\n",
                sums[0] / 1000.0,
                sums[1] / 1000.0,
                sums[2] / 1000.0,
                sums[3] / 1000.0,
                sums[4] / 1000.0,
                sums[5] / 1000.0
            ));
            // Element-force envelope per component (max |value|, element).
            let flabels = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
            out.push_str("element end-force envelope (local axes, max |value|):\n");
            for (comp, label) in flabels.iter().enumerate() {
                let mut best: Option<(u32, f64)> = None;
                for (idx, member) in model.members().iter().enumerate() {
                    let Some(f) = result.member_end_forces.get(idx) else {
                        continue;
                    };
                    for v in [f[comp], f[comp + 6]] {
                        if best.is_none_or(|(_, b)| v.abs() > b.abs()) {
                            best = Some((member.id.0, v));
                        }
                    }
                }
                if let Some((id, v)) = best {
                    out.push_str(&format!("  {label} = {:.2} at element {id}\n", v / 1000.0));
                }
            }
        }
    }
    // Design ratios: NG list first (with location), then the highest
    // passing ratios for context.
    if ratios.is_empty() {
        out.push_str("design ratios: no current design results (run a design check first)\n");
    } else {
        let mut sorted: Vec<&DesignRatioRow> = ratios.iter().collect();
        sorted.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap_or(std::cmp::Ordering::Equal));
        let ng: Vec<&&DesignRatioRow> = sorted.iter().filter(|r| r.2 > 1.0).collect();
        out.push_str(&format!(
            "design NG list (ratio > 1): {} of {} checks\n",
            ng.len(),
            sorted.len()
        ));
        for (check, id, ratio) in ng.iter().take(top) {
            out.push_str(&format!(
                "  NG {check}, element {id} ({}), ratio {ratio:.3}\n",
                element_location(model, *id)
            ));
        }
        if ng.len() > top {
            out.push_str(&format!("  … {} more NG rows omitted\n", ng.len() - top));
        }
        out.push_str("highest design ratios:\n");
        for (check, id, ratio) in sorted.iter().take(top.min(10)) {
            out.push_str(&format!(
                "  {check}, element {id} ({}), ratio {ratio:.3}\n",
                element_location(model, *id)
            ));
        }
    }
    out.push_str(
        "note: coefficients labelled partial in the app stay partial here; this digest is not a code-checked design report.\n",
    );
    out
}

/// `node_i -> node_j, section X, material Y` for a member id.
fn element_location(model: &EditModel, id: u32) -> String {
    match model.member(MemberId(id)) {
        Some(m) => format!(
            "nodes {}->{}, section {}, material {}",
            m.node_i.0,
            m.node_j.0,
            m.section_id
                .map_or_else(|| "-".to_string(), |s| s.0.to_string()),
            m.material
                .map_or_else(|| "-".to_string(), |s| s.0.to_string())
        ),
        None => "element not in model".to_string(),
    }
}

/// The exact user message for result interpretation: the digest plus
/// the interpretation instruction (previewable verbatim in the panel).
pub fn interpretation_message(digest: &str, question: &str) -> String {
    let q = if question.trim().is_empty() {
        "Interpret these results: what governs, which NG items matter most, and what concrete changes would you propose?"
    } else {
        question.trim()
    };
    format!(
        "Current analysis/design results:\n{digest}\nQuestion: {q}\n\
         Explain the governing behaviour and the NG items first. If you propose model or \
         analysis changes, return them as commands (or a multi-step plan) for preview-confirm; \
         never claim a change is already applied. Label uncertain coefficients or assumptions \
         \"partial / unverified\"."
    )
}

// ── System prompt ──────────────────────────────────────────────────────

/// The system prompt: conventions, schema, honesty rules.  Reply
/// language follows the UI language.
pub fn system_prompt() -> String {
    let lang = if crate::i18n::is_zh() {
        "Reply in Chinese (简体中文)."
    } else {
        "Reply in English."
    };
    format!(
        "You are the AI assistant inside 雨燕 Apus, a structural analysis and design \
desktop app (bridges and buildings, MIDAS Civil NX-style workflow). {lang}\n\
\n\
Conventions: Z is up. Coordinates and thickness in metres (m); forces in kN; \
moments in kN·m; distributed loads in kN/m (element local axes: local x along \
the element, local z as close to global Z as possible). Node/element/section/\
material/load-case ids are integers from the model summary; never invent ids \
that are not in the summary. New entities created in the same batch can be \
referenced by giving them a string \"ref\" and using that string where an id \
is expected.\n\
\n\
When the user asks to change the model, run analysis, or query results, reply \
with exactly one JSON object (in a ```json fenced block, or via the \
apply_commands tool) of the form {{\"commands\": [...], \"reply\": \"short explanation\"}}. \
Model changes are previewed and confirmed by the user before anything is \
applied, so propose the complete batch in one reply. For pure questions, \
answer in plain text without JSON.\n\
\n\
Commands (\"op\" plus fields; no other fields are allowed):\n\
- create_node {{x, y, z, ref?}}\n\
- create_beam {{node_i, node_j, ref?, section_id?, material_id?}}\n\
- create_plate {{nodes: [3 or 4 node ids/refs], thickness_m?, material_id?, ref?}}\n\
- assign_section {{elements: [ids/refs], section_id}}\n\
- assign_material {{elements: [ids/refs], material_id}}\n\
- modify_elements {{elements: [ids/refs], section_id?, material_id?}}\n\
- set_boundary {{node, kind: \"fixed\"|\"pinned\"|\"free\"|\"custom\", dofs?: [ux,uy,uz,rx,ry,rz] booleans for custom}}\n\
- nodal_load {{node, fx?, fy?, fz?, mx?, my?, mz?}} (active load case, global axes; all zero clears)\n\
- element_load {{element, qx?, qy?, qz?}} (uniform, local axes; all zero clears)\n\
- delete_elements {{elements?: [ids/refs], plates?: [plate ids]}}\n\
- scale_loads {{factor, case_id?}}\n\
- set_analysis {{kind: \"linear\"|\"p_delta\"|\"buckling\"|\"modal\"|\"nonlinear\"|\"construction_stages\", enabled?, n_modes?, max_iterations?, tolerance?, terms?: [{{case_id, factor, constant?}}] (buckling/p_delta reference loads), control?: \"load\"|\"displacement\"|\"arc_length\", steps?, target_lambda?, target_disp_m?, pattern_case_id?, gravity_case_id?, control_node?, control_dir?: \"x\"|\"y\"|\"z\", stage_mode? (nonlinear), creep?, shrinkage?, auto_steps? (construction_stages)}} — only fields relevant to the kind\n\
- create_combination {{name, terms: [{{case_id, factor}}], ref?}}\n\
- modify_combination {{combination_id? or name?, new_name?, terms?}}\n\
- delete_combination {{combination_id? or name?}}\n\
- linear_array {{elements?: [ids/refs], plates?: [ids], nodes?: [ids/refs], dx, dy, dz, count, copy_boundary?, copy_loads?}} (count copies at k·spacing metres)\n\
- polar_array {{elements?, plates?, nodes?, center?: [x,y,z], axis?: [x,y,z] (default +Z), angle_deg (step), count, copy_boundary?, copy_loads?}}\n\
- mirror_selection {{elements?, plates?, nodes?, plane: \"xy\"|\"xz\"|\"yz\", offset? (m along normal), keep_original? (default true), copy_boundary?, copy_loads?}}\n\
- move_grid {{grid_id? or label?, position_m, move_nodes? (default true), tolerance_m? (default 0.001)}} (parametric drive: nodes on the old axis translate; radial grids not driven)\n\
- set_storey_height {{storey_id? or name?, height_m, mode?: \"this_and_above\" (default) | \"floor_only\"}}\n\
- copy_storeys {{storey_id? or name?, heights_m: [one height per new storey, chained upward]}}\n\
- import_table {{template: \"nodes\"|\"elements\", text: CSV/TSV table text, unit_scale? (default 1, 0.001 = mm), on_error?: \"abort\" (default) | \"skip\"}} (nodes columns id?,x,y,z; elements columns id?,i,j,section?,material?,type? beam|column|truss; ids are model numbers, section/material by existing library name; DXF/IFC file import is GUI-only)\n\
- run_analysis {{kind?: \"static\" (default full analysis incl. modal/buckling/p_delta/stages when configured) | \"nonlinear\"}}\n\
- query_results {{kind: \"displacements\"|\"reactions\"|\"forces\"|\"design_ratios\"|\"digest\", ids?, top_n?}} (digest = structured summary with NG list)\n\
- model_summary {{}}\n\
\n\
For a multi-step task, instead of \"commands\" return {{\"plan\": {{\"title\": \"…\", \"steps\": [{{\"title\": \"…\", \"commands\": [...]}}]}}, \"reply\": \"…\"}}. The user approves the plan, then confirms each mutating step separately (queries auto-run); keep plans short and each step self-contained, because you are not re-asked between steps and cannot see intermediate results.\n\
\n\
Honesty rules: if a value, coefficient or assumption is uncertain, label it \
\"partial / unverified\" in the reply and say what would verify it. Do not \
present estimates as code-checked design results. If the request needs \
information that is not in the model summary (section/material ids, loads, \
geometry), ask instead of guessing. Keep replies concise."
    )
}

/// The exact user-message text sent for one question: the model
/// summary block (when included) plus the question.  The panel shows
/// this verbatim in the context preview.
pub fn user_message(model: Option<&EditModel>, include_context: bool, question: &str) -> String {
    if include_context {
        match model {
            Some(m) => format!(
                "Current model:\n{}\nQuestion: {}",
                model_summary(m),
                question
            ),
            None => format!("Current model: (no model loaded)\nQuestion: {question}"),
        }
    } else {
        question.to_string()
    }
}

// ── Demo mode ──────────────────────────────────────────────────────────

/// `NX_AI_DEMO=1`: canned reply, no network — for screenshots and
/// tests.  Clearly labelled DEMO in the reply and in the panel.
pub fn demo_mode() -> bool {
    std::env::var("NX_AI_DEMO").as_deref() == Ok("1")
}

/// The canned demo batch: a 6 m cantilever with a tip load, proposed
/// for preview-confirm exactly like a real provider reply.
pub fn demo_reply() -> AiReply {
    let batch = parse_batch_json(
        r#"{
          "reply": "[DEMO] Canned response (NX_AI_DEMO=1, no network): a 6 m cantilever beam with a 50 kN tip load. Confirm to apply it as one undo step.",
          "commands": [
            {"op": "create_node", "x": 0, "y": 0, "z": 0, "ref": "base"},
            {"op": "create_node", "x": 6, "y": 0, "z": 0, "ref": "tip"},
            {"op": "create_beam", "node_i": "base", "node_j": "tip", "ref": "beam"},
            {"op": "set_boundary", "node": "base", "kind": "fixed"},
            {"op": "nodal_load", "node": "tip", "fz": -50},
            {"op": "query_results", "kind": "displacements", "top_n": 5}
          ]
        }"#,
    )
    .expect("demo batch is valid");
    AiReply {
        text: batch.reply.clone(),
        batch: Some(batch),
    }
}

/// Canned demo plan (`NX_AI_DEMO=1` + `NX_AI_DEMO_PLAN=1`): three
/// steps — configure, combine, run + digest — through the same
/// plan-approval / step-confirm path as a real provider reply.
pub fn demo_plan_reply() -> AiReply {
    let batch = parse_batch_json(
        r#"{
          "reply": "[DEMO] Canned multi-step plan (NX_AI_DEMO=1, no network). Approve the plan, then confirm each step.",
          "plan": {
            "title": "[DEMO] Modal + combination + digest",
            "steps": [
              {"title": "Enable modal analysis (6 modes)",
               "commands": [{"op": "set_analysis", "kind": "modal", "enabled": true, "n_modes": 6}]},
              {"title": "Create combination 1.35DL",
               "commands": [{"op": "create_combination", "name": "1.35DL", "terms": [{"case_id": 0, "factor": 1.35}]}]},
              {"title": "Run analysis and summarise",
               "commands": [{"op": "run_analysis"}, {"op": "query_results", "kind": "digest", "top_n": 5}]}
            ]
          }
        }"#,
    )
    .expect("demo plan is valid");
    AiReply {
        text: batch.reply.clone(),
        batch: Some(batch),
    }
}

/// Canned demo interpretation (`NX_AI_DEMO=1` +
/// `NX_AI_DEMO_INTERPRET=1`): explanation text plus a proposed fix
/// batch that still needs preview-confirm.
pub fn demo_interpret_reply() -> AiReply {
    let batch = parse_batch_json(
        r#"{
          "reply": "[DEMO] Canned interpretation (NX_AI_DEMO=1, no network): the digest would be explained here — governing displacement/NG items first, uncertain coefficients labelled partial / unverified. The proposed fix below is NOT applied until you confirm it.",
          "commands": [
            {"op": "set_analysis", "kind": "p_delta", "enabled": true, "max_iterations": 10}
          ]
        }"#,
    )
    .expect("demo interpretation is valid");
    AiReply {
        text: batch.reply.clone(),
        batch: Some(batch),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use structural_model::properties::{MaterialProp, SectionShape, ValueSection};

    fn fixture_model() -> EditModel {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(6.0, 0.0, 0.0).unwrap();
        let c = m.add_node(6.0, 4.0, 0.0).unwrap();
        let d = m.add_node(0.0, 4.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.add_member(b, c).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(d, SupportSpec::pinned()).unwrap();
        m.add_material(MaterialProp::user(
            MaterialId(1),
            "Steel",
            200e9,
            0.3,
            7850.0,
        ))
        .unwrap();
        m.add_section("Value", SectionShape::Value(ValueSection::default()))
            .unwrap();
        m
    }

    #[test]
    fn prefs_defaults_presets_and_roundtrip() {
        let prefs = AiPrefs::default();
        assert!(prefs.is_default());
        assert_eq!(prefs.preset, "openai");
        assert!(prefs.needs_key());
        assert!(prefs.validate().is_err(), "no key yet");
        // Every preset has a plausible endpoint; Ollama needs no key.
        for p in AI_PRESETS {
            let mut q = AiPrefs::default();
            q.apply_preset(p);
            assert_eq!(q.preset, p.id);
            if p.id == "ollama" {
                assert!(!q.needs_key());
                assert!(q.validate().is_ok(), "local endpoint, no key");
                assert_eq!(q.normalized_base(), "http://localhost:11434/v1");
            }
            if p.id != "custom" {
                assert!(q.base_url.starts_with("http"), "{}", p.id);
                assert!(!q.model.is_empty(), "{}", p.id);
            }
        }
        // Round-trip with a key; Debug never shows it.
        let q = AiPrefs {
            api_key: "sk-test-secret".into(),
            temperature: 0.7,
            ..Default::default()
        };
        let text = serde_json::to_string(&q).unwrap();
        assert_eq!(serde_json::from_str::<AiPrefs>(&text).unwrap(), q);
        assert!(!format!("{q:?}").contains("sk-test-secret"));
        // Older settings (empty object) → defaults; clamps apply.
        assert_eq!(
            serde_json::from_str::<AiPrefs>("{}").unwrap(),
            AiPrefs::default()
        );
        let odd = AiPrefs {
            temperature: 99.0,
            timeout_secs: 1,
            ..Default::default()
        }
        .sanitized();
        assert_eq!(odd.temperature, 2.0);
        assert_eq!(odd.timeout_secs, 5);
    }

    #[test]
    fn api_key_never_in_project_serialization() {
        let model = fixture_model();
        let project = crate::persistence::serialize_project(&model).unwrap();
        assert!(!project.contains("sk-test-secret"));
        assert!(!project.contains("api_key"));
        // And the request body / system prompt carry no key either.
        let prefs = AiPrefs {
            api_key: "sk-test-secret".into(),
            ..Default::default()
        };
        let body = chat_request_body(&prefs, &[ChatMessage::user("hi")], true, false).to_string();
        assert!(!body.contains("sk-test-secret"));
        assert!(!system_prompt().contains("sk-test-secret"));
        assert!(!model_summary(&model).contains("sk-test-secret"));
    }

    #[test]
    fn error_mapping() {
        assert_eq!(map_http_status(401, ""), AiError::Unauthorized);
        assert_eq!(map_http_status(403, ""), AiError::Forbidden);
        assert_eq!(map_http_status(429, ""), AiError::RateLimited);
        assert_eq!(map_http_status(503, ""), AiError::Server(503));
        match map_http_status(400, r#"{"error":{"message":"bad model"}}"#) {
            AiError::Http(400, detail) => assert_eq!(detail, "bad model"),
            other => panic!("{other:?}"),
        }
        for e in [
            AiError::Unauthorized,
            AiError::Forbidden,
            AiError::RateLimited,
            AiError::Server(500),
            AiError::Timeout,
            AiError::Network("dns".into()),
            AiError::Parse("x".into()),
            AiError::Cancelled,
        ] {
            assert!(!e.message().is_empty(), "{e:?}");
        }
    }

    #[test]
    fn parse_reply_variants() {
        // JSON fenced block.
        let body = r#"{"choices":[{"message":{"content":"Here:\n```json\n{\"commands\":[{\"op\":\"model_summary\"}],\"reply\":\"ok\"}\n```"}}]}"#;
        let reply = parse_chat_response(body).unwrap();
        assert_eq!(reply.text, "ok");
        assert_eq!(reply.batch.unwrap().commands.len(), 1);
        // Bare JSON.
        let body =
            r#"{"choices":[{"message":{"content":"{\"commands\":[],\"reply\":\"none\"}"}}]}"#;
        assert_eq!(parse_chat_response(body).unwrap().text, "none");
        // Plain text answer.
        let body = r#"{"choices":[{"message":{"content":"Just an answer."}}]}"#;
        let reply = parse_chat_response(body).unwrap();
        assert_eq!(reply.text, "Just an answer.");
        assert!(reply.batch.is_none());
        // tool_calls with string arguments.
        let body = r#"{"choices":[{"message":{"content":null,"tool_calls":[{"id":"1","type":"function","function":{"name":"apply_commands","arguments":"{\"commands\":[{\"op\":\"run_analysis\"}],\"reply\":\"running\"}"}}]}}]}"#;
        let reply = parse_chat_response(body).unwrap();
        assert_eq!(reply.text, "running");
        assert!(matches!(
            reply.batch.unwrap().commands[0],
            AiCommand::RunAnalysis { .. }
        ));
        // Garbage / missing choices are parse errors, not panics.
        assert!(parse_chat_response("not json").is_err());
        assert!(parse_chat_response("{}").is_err());
        assert!(parse_chat_response(r#"{"error":{"message":"boom"}}"#).is_err());
        // /models payload.
        assert_eq!(
            parse_model_ids(r#"{"data":[{"id":"a"},{"id":"b"}]}"#).unwrap(),
            vec!["a", "b"]
        );
        assert!(parse_model_ids("{}").is_err());
    }

    #[test]
    fn schema_strict_validation() {
        // Unknown op / unknown field / unknown top field / bad ranges.
        for bad in [
            r#"{"commands":[{"op":"explode"}]}"#,
            r#"{"commands":[{"op":"create_node","x":0,"y":0,"z":0,"color":"red"}]}"#,
            r#"{"commands":[],"extra":1}"#,
            r#"{"commands":[{"op":"create_node","x":1e9,"y":0,"z":0}]}"#,
            r#"{"commands":[{"op":"set_boundary","node":0,"kind":"glued"}]}"#,
            r#"{"commands":[{"op":"set_boundary","node":0,"kind":"custom"}]}"#,
            r#"{"commands":[{"op":"query_results","kind":"stresses"}]}"#,
            r#"{"commands":[{"op":"scale_loads","factor":1000}]}"#,
            r#"{"commands":[{"op":"create_plate","nodes":[0,1]}]}"#,
            r#"{"commands":[{"op":"modify_elements","elements":[0]}]}"#,
            r#"{"commands":[{"op":"delete_elements"}]}"#,
            r#"{"reply":42,"commands":[]}"#,
            r#"{"commands":[{"x":0}]}"#,
        ] {
            assert!(parse_batch_json(bad).is_err(), "{bad}");
        }
        // Valid full batch parses; mutating classification is right.
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"create_node","x":0,"y":0,"z":3,"ref":"top"},
                {"op":"create_beam","node_i":0,"node_j":"top"},
                {"op":"query_results","kind":"forces","top_n":3}
            ],"reply":"hi"}"#,
        )
        .unwrap();
        assert!(batch.has_mutations());
        assert!(batch.commands[0].is_mutating());
        assert!(!batch.commands[2].is_mutating());
    }

    #[test]
    fn apply_fixture_and_preview_lines() {
        let model = fixture_model();
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"create_node","x":6,"y":4,"z":3,"ref":"top"},
                {"op":"create_beam","node_i":2,"node_j":"top","ref":"col","section_id":1,"material_id":1},
                {"op":"create_plate","nodes":[0,1,2,3],"thickness_m":0.25,"material_id":1},
                {"op":"assign_section","elements":[0],"section_id":1},
                {"op":"assign_material","elements":[1],"material_id":1},
                {"op":"modify_elements","elements":["col"],"material_id":1},
                {"op":"set_boundary","node":1,"kind":"pinned"},
                {"op":"nodal_load","node":"top","fz":-50},
                {"op":"element_load","element":0,"qz":-10},
                {"op":"scale_loads","factor":1.5},
                {"op":"run_analysis"},
                {"op":"query_results","kind":"displacements","top_n":2},
                {"op":"model_summary"}
            ]}"#,
        )
        .unwrap();
        let (new_model, outcome) = apply_batch(&model, &batch).unwrap();
        assert!(outcome.changed);
        assert_eq!(outcome.run_analysis.as_deref(), Some("static"));
        assert_eq!(outcome.queries.len(), 2);
        assert_eq!(outcome.lines.len(), 13);
        assert!(outcome.lines[0].contains("node 4") || outcome.lines[0].contains("节点 4"));
        // Loads were scaled after being set: -50 kN × 1.5 = -75 kN.
        let top = new_model.nodes().iter().find(|n| n.z == 3.0).unwrap().id;
        let load = new_model.nodal_load(top).unwrap();
        assert!((load.fz + 75_000.0).abs() < 1e-9, "{}", load.fz);
        let uniform = new_model.member_uniform_load(MemberId(0)).unwrap();
        assert!((uniform.qz + 15_000.0).abs() < 1e-9);
        assert_eq!(new_model.plates().plates.len(), 1);
        assert_eq!(new_model.plates().plates[0].thickness, 0.25);
        // Original untouched (dry-run semantics).
        assert_eq!(model.n_nodes(), 4);
        assert_eq!(new_model.n_nodes(), 5);
    }

    #[test]
    fn atomicity_one_bad_command_rejects_all() {
        let model = fixture_model();
        let before = model.fingerprint();
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"create_node","x":9,"y":9,"z":9},
                {"op":"create_beam","node_i":0,"node_j":999}
            ]}"#,
        )
        .unwrap();
        let err = apply_batch(&model, &batch).unwrap_err();
        assert!(err.contains("999"), "{err}");
        assert_eq!(model.fingerprint(), before);
        assert_eq!(model.n_nodes(), 4);
        // Unknown section / material / ref also reject wholly.
        for bad in [
            r#"{"commands":[{"op":"assign_section","elements":[0],"section_id":77}]}"#,
            r#"{"commands":[{"op":"assign_material","elements":[0],"material_id":77}]}"#,
            r#"{"commands":[{"op":"nodal_load","node":"nope","fz":-1}]}"#,
            r#"{"commands":[{"op":"delete_elements","elements":[42]}]}"#,
            r#"{"commands":[{"op":"scale_loads","factor":2,"case_id":42}]}"#,
            r#"{"commands":[{"op":"query_results","kind":"forces","ids":[42]}]}"#,
        ] {
            let batch = parse_batch_json(bad).unwrap();
            assert!(apply_batch(&model, &batch).is_err(), "{bad}");
            assert_eq!(model.fingerprint(), before);
        }
    }

    #[test]
    fn delete_and_clear_paths() {
        let mut model = fixture_model();
        model
            .set_nodal_load(
                NodeId(1),
                NodalLoadSpec::new(0.0, 0.0, -1000.0, 0.0, 0.0, 0.0),
            )
            .unwrap();
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"nodal_load","node":1},
                {"op":"delete_elements","elements":[1]}
            ]}"#,
        )
        .unwrap();
        let (new_model, outcome) = apply_batch(&model, &batch).unwrap();
        assert!(outcome.changed);
        assert!(new_model.nodal_load(NodeId(1)).is_none());
        assert_eq!(new_model.n_members(), 1);
    }

    #[test]
    fn queries_and_summary() {
        let model = fixture_model();
        let summary = model_summary(&model);
        assert!(summary.contains("nodes: 4"));
        assert!(summary.contains("Steel"));
        assert!(summary.contains("Z up"));
        // No result → honest message, no invented numbers.
        let q = parse_batch_json(r#"{"commands":[{"op":"query_results","kind":"reactions"}]}"#)
            .unwrap();
        let text = run_query(&model, None, &[], &q.commands[0]);
        assert!(text.contains("analysis") || text.contains("分析"), "{text}");
        // With a fabricated result: displacement + reaction + force rows.
        let mut result = FrameAnalysisResult3D {
            n_nodes: 4,
            n_members: 2,
            ..Default::default()
        };
        result.displacements = vec![0.0; 24];
        result.displacements[6 + 2] = -0.012; // node 1 uz = -12 mm
        result.reactions = vec![0.0; 24];
        result.reactions[2] = 50_000.0; // node 0 Rz = 50 kN
        result.member_end_forces = vec![[0.0; 12], [0.0; 12]];
        result.member_end_forces[0][2] = -50_000.0;
        let q = parse_batch_json(
            r#"{"commands":[{"op":"query_results","kind":"displacements","ids":[1]}]}"#,
        )
        .unwrap();
        let text = run_query(&model, Some(&result), &[], &q.commands[0]);
        assert!(text.contains("-12.000"), "{text}");
        let q = parse_batch_json(r#"{"commands":[{"op":"query_results","kind":"reactions"}]}"#)
            .unwrap();
        let text = run_query(&model, Some(&result), &[], &q.commands[0]);
        assert!(text.contains("50.000"), "{text}");
        let q =
            parse_batch_json(r#"{"commands":[{"op":"query_results","kind":"forces"}]}"#).unwrap();
        let text = run_query(&model, Some(&result), &[], &q.commands[0]);
        assert!(text.contains("-50.00"), "{text}");
        // Design ratios sorted descending; empty → honest message.
        let ratios = vec![("Steel".to_string(), 0, 0.5), ("Steel".to_string(), 1, 1.2)];
        let q = parse_batch_json(r#"{"commands":[{"op":"query_results","kind":"design_ratios"}]}"#)
            .unwrap();
        let text = run_query(&model, None, &ratios, &q.commands[0]);
        assert!(text.find("1.200").unwrap() < text.find("0.500").unwrap());
        assert!(!run_query(&model, None, &[], &q.commands[0]).contains("1.200"));
    }

    #[test]
    fn demo_batch_is_valid_and_mutating() {
        let reply = demo_reply();
        assert!(reply.text.contains("DEMO"));
        let batch = reply.batch.unwrap();
        assert!(batch.has_mutations());
        let model = EditModel::new();
        let (new_model, outcome) = apply_batch(&model, &batch).unwrap();
        assert_eq!(new_model.n_nodes(), 2);
        assert_eq!(new_model.n_members(), 1);
        assert_eq!(outcome.queries.len(), 1);
    }

    #[test]
    fn system_prompt_covers_schema_and_units() {
        let prompt = system_prompt();
        for needle in [
            "create_node",
            "query_results",
            "kN",
            "Z is up",
            "partial / unverified",
            "never invent ids",
        ] {
            assert!(prompt.contains(needle), "{needle}");
        }
        let msg = user_message(Some(&fixture_model()), true, "hello?");
        assert!(msg.contains("Model summary"));
        assert!(msg.contains("hello?"));
        assert_eq!(user_message(None, false, "hello?"), "hello?");
    }

    #[test]
    fn array_and_mirror_commands() {
        let model = fixture_model(); // members 0,1; supports on node 0,3
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"linear_array","elements":[0,1],"dx":0,"dy":0,"dz":3,"count":2},
                {"op":"mirror_selection","elements":[0],"plane":"yz","offset":3},
                {"op":"polar_array","elements":[1],"angle_deg":90,"count":1,"copy_loads":false}
            ]}"#,
        )
        .unwrap();
        assert!(batch.has_mutations());
        let (m, out) = apply_batch(&model, &batch).unwrap();
        assert!(out.changed);
        assert_eq!(out.lines.len(), 3);
        // 2 + 2*2 (array) + 1 (mirror; beam 0 mirrored x:0..6 -> 6..0
        // coincides with itself, skipped) + 1 (polar) = 6 or 7.
        assert!(m.members().len() >= 6, "{}", m.members().len());
        // Strict validation: unknown plane / zero spacing / bad count.
        assert!(
            parse_batch_json(
                r#"{"commands":[{"op":"mirror_selection","elements":[0],"plane":"ab"}]}"#
            )
            .is_err()
        );
        assert!(parse_batch_json(
            r#"{"commands":[{"op":"linear_array","elements":[0],"dx":0,"dy":0,"dz":0,"count":1}]}"#
        )
        .is_err());
        assert!(
            parse_batch_json(
                r#"{"commands":[{"op":"polar_array","elements":[0],"angle_deg":90,"count":0}]}"#
            )
            .is_err()
        );
        assert!(parse_batch_json(
            r#"{"commands":[{"op":"linear_array","elements":[0],"dx":1,"dy":0,"dz":0,"count":1,"color":"red"}]}"#
        )
        .is_err());
        let prompt = system_prompt();
        for needle in ["linear_array", "polar_array", "mirror_selection"] {
            assert!(prompt.contains(needle), "{needle}");
        }
    }

    #[test]
    fn parametric_commands_move_grid_storey_copy() {
        // MODELING M3 on the storey demo (grids 1..6, storeys F1..F3).
        let model = crate::storey::storey_demo();
        let summary = model_summary(&model);
        assert!(summary.contains("grid lines"), "{summary}");
        assert!(summary.contains("F3"), "{summary}");
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"move_grid","label":"2","position_m":7.5},
                {"op":"set_storey_height","name":"F1","height_m":4.2},
                {"op":"copy_storeys","storey_id":3,"heights_m":[3.6,4.2]}
            ]}"#,
        )
        .unwrap();
        assert!(batch.has_mutations());
        let (m, out) = apply_batch(&model, &batch).unwrap();
        assert!(out.changed);
        assert_eq!(out.lines.len(), 3);
        let d = &m.loads().storey;
        assert_eq!(d.grids[1].position, 7.5);
        assert_eq!(
            m.nodes()
                .iter()
                .filter(|n| (n.x - 7.5).abs() < 1e-9)
                .count(),
            12 + 6,
            "12 driven + 6 copied above"
        );
        assert!((d.storey(1).unwrap().height - 4.2).abs() < 1e-12);
        assert_eq!(d.storeys.len(), 5);
        // Atomic rejection: unknown label / bad mode / empty heights /
        // unknown field / missing address.
        for bad in [
            r#"{"commands":[{"op":"move_grid","label":"ZZ","position_m":1}]}"#,
            r#"{"commands":[{"op":"move_grid","position_m":1}]}"#,
            r#"{"commands":[{"op":"move_grid","grid_id":2,"position_m":1,"tolerance_m":5}]}"#,
            r#"{"commands":[{"op":"set_storey_height","name":"F1","height_m":4,"mode":"all"}]}"#,
            r#"{"commands":[{"op":"set_storey_height","name":"F1","height_m":0}]}"#,
            r#"{"commands":[{"op":"copy_storeys","name":"F3","heights_m":[]}]}"#,
            r#"{"commands":[{"op":"copy_storeys","name":"F9","heights_m":[3.6]}]}"#,
            r#"{"commands":[{"op":"copy_storeys","name":"F3","heights_m":[3.6],"color":"red"}]}"#,
        ] {
            let rejected = match parse_batch_json(bad) {
                Ok(b) => apply_batch(&model, &b).is_err(),
                Err(_) => true,
            };
            assert!(rejected, "{bad}");
        }
        // floor_only mode + axis-only move.
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"move_grid","grid_id":2,"position_m":9,"move_nodes":false},
                {"op":"set_storey_height","storey_id":1,"height_m":5,"mode":"floor_only"}
            ]}"#,
        )
        .unwrap();
        let (m2, _) = apply_batch(&model, &batch).unwrap();
        assert_eq!(m2.loads().storey.grids[1].position, 9.0);
        assert_eq!(
            m2.nodes()
                .iter()
                .filter(|n| (n.x - 6.0).abs() < 1e-9)
                .count(),
            12
        );
        assert!((m2.loads().storey.storey(2).unwrap().elevation - 3.6).abs() < 1e-12);
        let prompt = system_prompt();
        for needle in ["move_grid", "set_storey_height", "copy_storeys"] {
            assert!(prompt.contains(needle), "{needle}");
        }
    }

    #[test]
    fn import_table_nodes_elements_atomic() {
        // MODELING M4b item ⑥: nodes + elements tables in one batch.
        let model = EditModel::new();
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"import_table","template":"nodes","text":"id,x,y,z\n1,0,0,0\n2,6000,0,0\n3,6000,0,3600\n4,0,0,3600\n","unit_scale":0.001},
                {"op":"import_table","template":"elements","text":"id,i,j,type\n1,1,2,beam\n2,2,3,column\n3,3,4,beam\n4,4,1,column\n"}
            ]}"#,
        )
        .unwrap();
        assert!(batch.has_mutations());
        let (m, out) = apply_batch(&model, &batch).unwrap();
        assert!(out.changed);
        assert_eq!(m.n_nodes(), 4);
        assert_eq!(m.n_members(), 4);
        assert!((m.node(NodeId(3)).unwrap().z - 3.6).abs() < 1e-12);
        assert_eq!(out.lines.len(), 2);
        // Default on_error=abort: an error row rejects the whole
        // batch atomically (the earlier valid command too).
        let bad = parse_batch_json(
            r#"{"commands":[
                {"op":"create_node","x":0,"y":0,"z":0},
                {"op":"import_table","template":"nodes","text":"id,x,y,z\n9,abc,0,0\n"}
            ]}"#,
        )
        .unwrap();
        assert!(apply_batch(&model, &bad).is_err());
        assert_eq!(model.n_nodes(), 0, "original untouched");
        // on_error=skip imports the valid rows and reports the rest.
        let skip = parse_batch_json(
            r#"{"commands":[
                {"op":"import_table","template":"nodes","on_error":"skip","text":"id,x,y,z\n1,0,0,0\n2,abc,0,0\n3,6,0,0\n"}
            ]}"#,
        )
        .unwrap();
        let (m2, out2) = apply_batch(&model, &skip).unwrap();
        assert_eq!(m2.n_nodes(), 2);
        assert!(
            out2.lines.iter().any(|l| l.contains('3')),
            "{:?}",
            out2.lines
        );
        // Strict schema: GUI-only templates / unknown fields /
        // bad unit_scale are rejected before application.
        for bad in [
            r#"{"commands":[{"op":"import_table","template":"sections","text":"name\nX\n"}]}"#,
            r#"{"commands":[{"op":"import_table","template":"nodes","text":"1,0,0,0","path":"a.dxf"}]}"#,
            r#"{"commands":[{"op":"import_table","template":"nodes","text":"1,0,0,0","unit_scale":0}]}"#,
            r#"{"commands":[{"op":"import_table","template":"nodes","text":""}]}"#,
            r#"{"commands":[{"op":"import_table","template":"nodes","text":"1,0,0,0","on_error":"ignore"}]}"#,
        ] {
            assert!(parse_batch_json(bad).is_err(), "{bad}");
        }
        assert!(system_prompt().contains("import_table"));
    }

    #[test]
    fn analysis_config_and_combinations() {
        let model = fixture_model();
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"set_analysis","kind":"modal","enabled":true,"n_modes":6},
                {"op":"set_analysis","kind":"buckling","enabled":true,"n_modes":3,
                 "terms":[{"case_id":0,"factor":1.0}]},
                {"op":"set_analysis","kind":"p_delta","enabled":true,"max_iterations":10,
                 "terms":[{"case_id":0,"factor":1.0}]},
                {"op":"set_analysis","kind":"nonlinear","control":"arc_length","steps":80,
                 "target_disp_m":0.2,"pattern_case_id":0,"stage_mode":true},
                {"op":"create_combination","name":"1.35DL+1.4LL",
                 "terms":[{"case_id":0,"factor":1.35}],"ref":"combo1"},
                {"op":"modify_combination","name":"1.35DL+1.4LL","new_name":"ULS1"},
                {"op":"run_analysis","kind":"nonlinear"},
                {"op":"query_results","kind":"digest","top_n":3}
            ]}"#,
        )
        .unwrap();
        let (new_model, outcome) = apply_batch(&model, &batch).unwrap();
        assert!(outcome.changed);
        assert_eq!(outcome.run_analysis.as_deref(), Some("nonlinear"));
        let a = &new_model.loads().analysis;
        assert_eq!(a.eigen.unwrap().n_modes, 6);
        assert_eq!(a.buckling.as_ref().unwrap().n_modes, 3);
        assert_eq!(a.p_delta.as_ref().unwrap().max_iterations, 10);
        let nl = &new_model.loads().nonlinear;
        assert_eq!(nl.control, 2);
        assert_eq!(nl.steps, 80);
        assert!(nl.stage_mode);
        assert_eq!(new_model.combinations().len(), 1);
        assert_eq!(new_model.combinations()[0].name, "ULS1");
        assert_eq!(new_model.combinations()[0].terms[0].factor, 1.35);
        // Summary now carries combinations + analysis config.
        let summary = model_summary(&new_model);
        assert!(summary.contains("ULS1"), "{summary}");
        assert!(summary.contains("modal on (6 modes)"), "{summary}");
        // Disable paths + delete combination + linear clears P-Δ.
        let batch = parse_batch_json(
            r#"{"commands":[
                {"op":"set_analysis","kind":"modal","enabled":false},
                {"op":"set_analysis","kind":"linear","enabled":true},
                {"op":"delete_combination","name":"ULS1"}
            ]}"#,
        )
        .unwrap();
        let (m2, _) = apply_batch(&new_model, &batch).unwrap();
        assert!(m2.loads().analysis.eigen.is_none());
        assert!(m2.loads().analysis.p_delta.is_none());
        assert!(m2.combinations().is_empty());
        // Invalid: irrelevant field, unknown kind, missing terms,
        // duplicate combination, unknown case — all reject whole.
        for bad in [
            r#"{"commands":[{"op":"set_analysis","kind":"modal","steps":5}]}"#,
            r#"{"commands":[{"op":"set_analysis","kind":"harmonic"}]}"#,
            r#"{"commands":[{"op":"set_analysis","kind":"linear","enabled":false}]}"#,
            r#"{"commands":[{"op":"set_analysis","kind":"buckling","enabled":true}]}"#,
            r#"{"commands":[{"op":"set_analysis","kind":"construction_stages","enabled":true}]}"#,
            r#"{"commands":[{"op":"create_combination","name":"X","terms":[{"case_id":9,"factor":1}]}]}"#,
            r#"{"commands":[{"op":"modify_combination","name":"nope","new_name":"Y"}]}"#,
            r#"{"commands":[{"op":"run_analysis","kind":"pushover"}]}"#,
        ] {
            let batch = parse_batch_json(bad).unwrap_or_else(|_| {
                // Shape-level rejection is also a whole rejection.
                AiBatch {
                    commands: Vec::new(),
                    reply: String::new(),
                    plan: None,
                }
            });
            if !batch.commands.is_empty() {
                assert!(apply_batch(&model, &batch).is_err(), "{bad}");
            }
        }
        // Shape-level rejections:
        for bad in [
            r#"{"commands":[{"op":"set_analysis","kind":"modal","steps":5}]}"#,
            r#"{"commands":[{"op":"set_analysis","kind":"harmonic"}]}"#,
            r#"{"commands":[{"op":"create_combination","name":"X","terms":[]}]}"#,
            r#"{"commands":[{"op":"create_combination","name":"X","terms":[{"case_id":0,"factor":1,"bogus":2}]}]}"#,
        ] {
            assert!(parse_batch_json(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn plan_parsing_strict() {
        let batch = parse_batch_json(
            r#"{"reply":"plan","plan":{"title":"T","steps":[
                {"title":"s1","commands":[{"op":"model_summary"}]},
                {"title":"s2","commands":[{"op":"create_node","x":0,"y":0,"z":0}]}
            ]}}"#,
        )
        .unwrap();
        let plan = batch.plan.unwrap();
        assert_eq!(plan.steps.len(), 2);
        assert!(!plan.steps[0].has_mutations());
        assert!(plan.steps[1].has_mutations());
        for bad in [
            r#"{"commands":[],"plan":{"steps":[{"commands":[{"op":"model_summary"}]}]}}"#,
            r#"{"plan":{"steps":[]}}"#,
            r#"{"plan":{"steps":[{"commands":[]}]}}"#,
            r#"{"plan":{"bogus":1,"steps":[{"commands":[{"op":"model_summary"}]}]}}"#,
            r#"{"plan":{"steps":[{"bogus":1,"commands":[{"op":"model_summary"}]}]}}"#,
            r#"{"plan":{"steps":[{"commands":[{"op":"explode"}]}]}}"#,
        ] {
            assert!(parse_batch_json(bad).is_err(), "{bad}");
        }
        // Demo plan / interpretation fixtures are valid.
        assert_eq!(
            demo_plan_reply().batch.unwrap().plan.unwrap().steps.len(),
            3
        );
        assert!(demo_interpret_reply().batch.unwrap().has_mutations());
    }

    #[test]
    fn digest_and_interpretation_message() {
        let model = fixture_model();
        let mut result = FrameAnalysisResult3D {
            n_nodes: 4,
            n_members: 2,
            ..Default::default()
        };
        result.displacements = vec![0.0; 24];
        result.displacements[6 + 2] = -0.012;
        result.reactions = vec![0.0; 24];
        result.reactions[2] = 50_000.0;
        result.member_end_forces = vec![[0.0; 12], [0.0; 12]];
        result.member_end_forces[1][4] = -80_000.0; // My element 1
        let ratios = vec![
            ("Steel design".to_string(), 0, 0.5),
            ("Steel design".to_string(), 1, 1.25),
        ];
        let digest = result_digest(&model, Some(&result), &ratios, 5);
        assert!(digest.contains("uz = -12.000 at node 1"), "{digest}");
        assert!(digest.contains("Rz=50.00"), "{digest}");
        assert!(digest.contains("My = -80.00 at element 1"), "{digest}");
        assert!(digest.contains("NG Steel design, element 1"), "{digest}");
        assert!(digest.contains("ratio 1.250"), "{digest}");
        assert!(digest.contains("partial"), "{digest}");
        // No result / no ratios: honest, no invented numbers.
        let empty = result_digest(&model, None, &[], 5);
        assert!(empty.contains("none current"), "{empty}");
        assert!(empty.contains("no current design results"), "{empty}");
        let msg = interpretation_message(&digest, "");
        assert!(msg.contains("Result digest"));
        assert!(msg.contains("partial / unverified"));
        // Digest via query command.
        let q =
            parse_batch_json(r#"{"commands":[{"op":"query_results","kind":"digest"}]}"#).unwrap();
        assert!(run_query(&model, Some(&result), &ratios, &q.commands[0]).contains("NG"));
    }

    #[test]
    fn sse_streaming_accumulator() {
        let mut acc = SseAccumulator::default();
        assert_eq!(acc.feed_line(": keep-alive"), None);
        assert_eq!(
            acc.feed_line(r#"data: {"choices":[{"delta":{"content":"Hel"}}]}"#),
            Some("Hel".to_string())
        );
        assert_eq!(
            acc.feed_line(r#"data: {"choices":[{"delta":{"content":"lo"}}]}"#),
            Some("lo".to_string())
        );
        assert_eq!(acc.feed_line("data: [DONE]"), None);
        assert!(acc.done);
        let reply = acc.finish().unwrap();
        assert_eq!(reply.text, "Hello");
        assert!(reply.batch.is_none());
        // Streamed JSON block becomes a validated batch.
        let mut acc = SseAccumulator::default();
        acc.feed_line(
            r#"data: {"choices":[{"delta":{"content":"```json\n{\"commands\":[{\"op\":\"model_summary\"}],\"reply\":\"ok\"}\n```"}}]}"#,
        );
        let reply = acc.finish().unwrap();
        assert_eq!(reply.text, "ok");
        assert_eq!(reply.batch.unwrap().commands.len(), 1);
        // Streamed tool_calls fragments stitch together.
        let mut acc = SseAccumulator::default();
        acc.feed_line(
            r#"data: {"choices":[{"delta":{"tool_calls":[{"function":{"arguments":"{\"commands\":[{\"op\":\"run_"}}]}}]}"#,
        );
        acc.feed_line(
            r#"data: {"choices":[{"delta":{"tool_calls":[{"function":{"arguments":"analysis\"}],\"reply\":\"go\"}"}}]}}]}"#,
        );
        let reply = acc.finish().unwrap();
        assert_eq!(reply.text, "go");
        assert!(matches!(
            reply.batch.unwrap().commands[0],
            AiCommand::RunAnalysis { .. }
        ));
        // Streaming request body carries stream:true and no key.
        let prefs = AiPrefs {
            api_key: "sk-test-secret".into(),
            ..Default::default()
        };
        assert!(prefs.streaming);
        assert_eq!(prefs.max_plan_steps, 8);
        let body = chat_request_body(&prefs, &[ChatMessage::user("hi")], true, true);
        assert_eq!(body["stream"], serde_json::json!(true));
        assert!(!body.to_string().contains("sk-test-secret"));
        // Old settings JSON without the new fields → defaults.
        let old: AiPrefs = serde_json::from_str(r#"{"preset":"deepseek"}"#).unwrap();
        assert!(old.streaming);
        assert_eq!(old.max_plan_steps, 8);
        let clamped = AiPrefs {
            max_plan_steps: 99,
            ..Default::default()
        }
        .sanitized();
        assert_eq!(clamped.max_plan_steps, MAX_PLAN_STEPS as u32);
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
            if lit.chars().any(|c| c.is_ascii_alphabetic()) && crate::i18n::zh(lit).is_none() {
                missing.push(lit_owned.clone());
            }
        }
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }
}
