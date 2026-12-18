//! AI assistant (AI round 1): OpenAI-compatible chat client, typed
//! command schema and atomic application to the editable model.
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
//! Honest partials (round 1): no streaming (the whole reply arrives at
//! once), no multi-step planning loop (one reply = at most one batch;
//! the user asks again for the next step), tool-calling is best-effort
//! (a `tools` definition is sent and `tool_calls` are parsed when the
//! provider returns them, with a no-tools retry on HTTP 400; the
//! documented JSON-block format always works), and cancelling stops the
//! UI from waiting but cannot abort a request already sent (the
//! configured timeout bounds it).

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use serde::{Deserialize, Serialize};

use structural_analysis::FrameAnalysisResult3D;
use structural_model::edit_model::{
    EditModel, LoadCaseId, MemberId, MemberPointLoad3D, MemberUniformLoad3D, NodalLoadSpec, NodeId,
    SupportSpec,
};
use structural_model::properties::{MaterialId, SectionId};

use crate::i18n::tr;
use crate::trf;

/// Maximum commands accepted in one batch.
pub const MAX_COMMANDS: usize = 200;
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
                    "reply": { "type": "string" }
                },
                "required": ["commands"]
            }
        }
    }])
}

/// Build the request body (split out for tests; never contains the key).
pub fn chat_request_body(
    prefs: &AiPrefs,
    messages: &[ChatMessage],
    with_tools: bool,
) -> serde_json::Value {
    let mut body = serde_json::json!({
        "model": prefs.model.trim(),
        "messages": messages,
        "temperature": prefs.temperature.clamp(0.0, 2.0),
        "stream": false,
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
    let body = chat_request_body(prefs, messages, with_tools).to_string();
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
    if end > start && content[start..=end].contains("\"commands\"") {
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
    RunAnalysis {},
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
            AiCommand::RunAnalysis {} | AiCommand::QueryResults { .. } | AiCommand::ModelSummary {}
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
            AiCommand::RunAnalysis {} => "run_analysis",
            AiCommand::QueryResults { .. } => "query_results",
            AiCommand::ModelSummary {} => "model_summary",
        }
    }
}

/// One validated batch: commands plus the model's reply text.
#[derive(Debug, Clone, PartialEq)]
pub struct AiBatch {
    pub commands: Vec<AiCommand>,
    pub reply: String,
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
        "run_analysis" => &["op"],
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
    let (commands_value, reply) = match value {
        serde_json::Value::Array(_) => (value.clone(), String::new()),
        serde_json::Value::Object(map) => {
            for key in map.keys() {
                if key != "commands" && key != "reply" {
                    return Err(trf!(
                        "unknown field \"{key}\" in command batch",
                        "命令批次中有未知字段“{key}”"
                    ));
                }
            }
            let commands = map
                .get("commands")
                .cloned()
                .ok_or_else(|| tr("command batch has no \"commands\" array").to_string())?;
            let reply = match map.get("reply") {
                None => String::new(),
                Some(serde_json::Value::String(s)) => s.clone(),
                Some(_) => {
                    return Err(tr("\"reply\" must be a string").to_string());
                }
            };
            (commands, reply)
        }
        _ => return Err(tr("command batch must be a JSON object").to_string()),
    };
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
    Ok(AiBatch { commands, reply })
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
                "displacements" | "reactions" | "forces" | "design_ratios" => {}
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
        AiCommand::RunAnalysis {} | AiCommand::ModelSummary {} => Ok(()),
    }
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
    /// The batch asked to run the analysis.
    pub run_analysis: bool,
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
    let mut lines = Vec::new();
    let mut run_analysis = false;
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
            AiCommand::RunAnalysis {} => {
                run_analysis = true;
                lines.push(tr("Run analysis").to_string());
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
- run_analysis {{}}\n\
- query_results {{kind: \"displacements\"|\"reactions\"|\"forces\"|\"design_ratios\", ids?, top_n?}}\n\
- model_summary {{}}\n\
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
        let body = chat_request_body(&prefs, &[ChatMessage::user("hi")], true).to_string();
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
            AiCommand::RunAnalysis {}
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
        assert!(outcome.run_analysis);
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
