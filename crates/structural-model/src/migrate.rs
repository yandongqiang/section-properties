//! Schema migration — **stub for the next stage**.
//!
//! This stage defines schema v5 and deliberately does not implement v1–v4
//! migrations. The intended next-stage entry point is:
//!
//! ```rust,ignore
//! pub fn migrate_to_current(value: serde_json::Value) -> Result<ModelFile, MigrationError>
//! ```
//!
//! It should:
//!
//! 1. read the incoming `version`;
//! 2. apply one conversion per version step (`v1 -> v2 -> ... -> v5`), each
//!    producing a JSON `Value` in the next shape;
//! 3. deserialize the final value as [`ModelFile`];
//! 4. optionally run [`crate::Model::validate`] before returning.
//!
//! The current implementation only accepts v5 and returns
//! [`MigrationError::UnsupportedSchemaVersion`] for everything else, so callers
//! get a structured error rather than a panic.
//!
//! Within v5, one **additive** change needs a read-time upgrade: envelope
//! combinations used to carry their case list as factor-1 `terms` and now use
//! [`crate::LoadCombination::envelope_sources`]. `migrate_to_current` applies
//! the same upgrade as [`crate::ModelFile::from_json`]; a current document
//! with `envelope_sources` passes through untouched.
//!
//! TODO(next stage): implement v1–v4 converted migrations here.

use crate::ModelFile;
use crate::SCHEMA_VERSION;
use serde_json::Value;
use std::fmt;

/// Errors raised while migrating a document to the current schema.
#[derive(Debug)]
pub enum MigrationError {
    /// The document has no numeric `version` field.
    MissingSchemaVersion,
    /// The document declares a version for which no migration exists yet.
    UnsupportedSchemaVersion { found: u64, supported: u32 },
    /// A migrated/current document failed to deserialize.
    InvalidDocument(serde_json::Error),
}

impl fmt::Display for MigrationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MigrationError::MissingSchemaVersion => {
                f.write_str("model file is missing a numeric `version` field")
            }
            MigrationError::UnsupportedSchemaVersion { found, supported } => write!(
                f,
                "no migration from schema version {found} to v{supported} is implemented yet"
            ),
            MigrationError::InvalidDocument(error) => {
                write!(f, "migrated document is invalid: {error}")
            }
        }
    }
}

impl std::error::Error for MigrationError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            MigrationError::InvalidDocument(error) => Some(error),
            MigrationError::MissingSchemaVersion
            | MigrationError::UnsupportedSchemaVersion { .. } => None,
        }
    }
}

/// Migrates a raw JSON document of any historical version to the current
/// [`ModelFile`].
///
/// Only v5 is accepted today; v1–v4 conversion is the next stage's work.
pub fn migrate_to_current(value: Value) -> Result<ModelFile, MigrationError> {
    let found = value
        .get("version")
        .and_then(Value::as_u64)
        .ok_or(MigrationError::MissingSchemaVersion)?;

    if found != u64::from(SCHEMA_VERSION) {
        // TODO(next stage): pattern-match v1..=v4 here, converting each step to
        // a v5-shaped Value before falling through to deserialization.
        return Err(MigrationError::UnsupportedSchemaVersion {
            found,
            supported: SCHEMA_VERSION,
        });
    }

    let mut file: ModelFile =
        serde_json::from_value(value).map_err(MigrationError::InvalidDocument)?;
    // The same in-version upgrade as `ModelFile::from_json`: a pre-change
    // envelope stored its unweighted case list as factor-1 `terms`.
    file.model.upgrade_legacy_envelope_sources();
    Ok(file)
}
