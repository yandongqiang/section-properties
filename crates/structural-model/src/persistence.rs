//! Schema-v5 persistence.
//!
//! The on-disk/JSON envelope is [`ModelFile`]:
//!
//! ```json
//! {
//!   "version": 5,
//!   "model": { "...": "..." },
//!   "app": null
//! }
//! ```
//!
//! `app` is an opaque, UI-owned payload. This crate never inspects it; it
//! exists so the application can keep viewport/settings data beside the model
//! without teaching the engineering model about the UI.
//!
//! `from_json` verifies the schema version but does **not** call
//! [`crate::Model::validate`]. Import flows may need to load a temporarily
//! invalid model (for example while repairing references), so validation is an
//! explicit boundary.
//!
//! # Schema evolution within v5
//!
//! v5 is additive: a field may appear without a version bump when its absence
//! is meaningful. [`crate::LoadCombination::envelope_sources`] is such a
//! field — missing on pre-change documents (empty list), omitted when empty
//! (linear combinations keep their exact old JSON).
//!
//! One shape needs more than a default: before envelope sources existed, an
//! envelope combination stored its unweighted case list as factor-1 `terms`.
//! `from_json` upgrades that legacy shape to
//! [`crate::EnvelopeSource::Case`]s via
//! `Model::upgrade_legacy_envelope_sources`, so old files load into the
//! current invariant (envelope ⇒ no `terms`). Linear combinations are never
//! rewritten.

use crate::SCHEMA_VERSION;
use crate::model::Model;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::fmt;

/// The schema-v5 JSON envelope.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModelFile {
    /// Schema version; must be [`SCHEMA_VERSION`] for this crate to read it.
    pub version: u32,
    pub model: Model,
    /// Opaque application payload, round-tripped untouched.
    #[serde(default)]
    pub app: Option<Value>,
}

impl ModelFile {
    /// Wraps a model in a v5 envelope with no app payload.
    pub fn new(model: Model) -> Self {
        Self {
            version: SCHEMA_VERSION,
            model,
            app: None,
        }
    }

    /// Attaches an opaque app payload.
    pub fn with_app(mut self, app: Value) -> Self {
        self.app = Some(app);
        self
    }

    /// Serialises the envelope to compact JSON.
    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string(self)
    }

    /// Serialises the envelope to pretty JSON.
    pub fn to_json_pretty(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string_pretty(self)
    }

    /// Parses a JSON envelope and checks its schema version.
    ///
    /// Older/newer documents fail with
    /// [`ModelFileError::UnsupportedSchemaVersion`] before the model shape is
    /// interpreted. Migration is intentionally out of scope for this stage; see
    /// [`crate::migrate`].
    pub fn from_json(json: &str) -> Result<Self, ModelFileError> {
        let value: Value = serde_json::from_str(json).map_err(ModelFileError::Json)?;
        let version = value
            .get("version")
            .and_then(Value::as_u64)
            .ok_or(ModelFileError::MissingSchemaVersion)?;
        if version != u64::from(SCHEMA_VERSION) {
            return Err(ModelFileError::UnsupportedSchemaVersion {
                found: version,
                supported: SCHEMA_VERSION,
            });
        }
        let mut file: Self = serde_json::from_value(value).map_err(ModelFileError::Json)?;
        file.model.upgrade_legacy_envelope_sources();
        Ok(file)
    }
}

impl Model {
    /// Serialises this model as a v5 [`ModelFile`] with no app payload.
    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        ModelFile::new(self.clone()).to_json()
    }

    /// Serialises this model as a v5 [`ModelFile`] with an app payload.
    pub fn to_json_with_app(&self, app: Value) -> Result<String, serde_json::Error> {
        ModelFile::new(self.clone()).with_app(app).to_json()
    }

    /// Parses a v5 [`ModelFile`] and returns its model.
    ///
    /// The model is not validated; call [`Model::validate`] explicitly.
    pub fn from_json(json: &str) -> Result<Self, ModelFileError> {
        ModelFile::from_json(json).map(|file| file.model)
    }
}

/// Errors while reading or writing schema-v5 files.
#[derive(Debug)]
pub enum ModelFileError {
    /// The document is not valid JSON or does not match the v5 shape.
    Json(serde_json::Error),
    /// The document has no numeric `version` field.
    MissingSchemaVersion,
    /// The document declares a version this crate cannot read.
    UnsupportedSchemaVersion { found: u64, supported: u32 },
}

impl fmt::Display for ModelFileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ModelFileError::Json(error) => write!(f, "invalid model JSON: {error}"),
            ModelFileError::MissingSchemaVersion => {
                f.write_str("model file is missing a numeric `version` field")
            }
            ModelFileError::UnsupportedSchemaVersion { found, supported } => write!(
                f,
                "unsupported schema version {found}; this build supports v{supported}"
            ),
        }
    }
}

impl std::error::Error for ModelFileError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            ModelFileError::Json(error) => Some(error),
            ModelFileError::MissingSchemaVersion
            | ModelFileError::UnsupportedSchemaVersion { .. } => None,
        }
    }
}

impl From<serde_json::Error> for ModelFileError {
    fn from(error: serde_json::Error) -> Self {
        ModelFileError::Json(error)
    }
}
