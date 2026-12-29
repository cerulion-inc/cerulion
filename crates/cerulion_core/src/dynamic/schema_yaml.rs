// SPDX-License-Identifier: AGPL-3.0-only
//! The ONE workspace schema-YAML parser: `schemas/*.yaml` -> [`MessageSchema`].
//!
//! Delegates to `cerulion_codegen::schema_yaml` and maps its
//! `SchemaLoadError` into [`DynamicError`] so the CLI, build scripts, and
//! [`SchemaSet`](super::SchemaSet) share one implementation.

use super::DynamicError;
use crate::codegen::{FieldType, MessageSchema};

pub use cerulion_codegen::MAX_FIXED_ARRAY_LEN;

/// Parse a workspace schema-YAML document into package-less schemas, in
/// declaration order, with each schema's `description` populated.
pub fn parse_yaml_schemas(yaml: &str) -> Result<Vec<MessageSchema>, DynamicError> {
    cerulion_codegen::parse_yaml_schemas(yaml).map_err(DynamicError::from)
}

/// Parse one schema-YAML field key of the form `<type> <name>` (e.g.
/// `uint32 height`, `float64[] scores`, `Header[3] hdrs`).
pub fn parse_field_key(schema: &str, key: &str) -> Result<(FieldType, String), DynamicError> {
    cerulion_codegen::parse_field_key(schema, key).map_err(DynamicError::from)
}

/// Recursively reject inline fixed lengths above [`MAX_FIXED_ARRAY_LEN`].
pub fn validate_fixed_lengths(
    schema: &str,
    key: &str,
    field_type: &FieldType,
) -> Result<(), DynamicError> {
    cerulion_codegen::validate_fixed_lengths(schema, key, field_type).map_err(DynamicError::from)
}
