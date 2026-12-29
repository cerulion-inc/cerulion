// SPDX-License-Identifier: AGPL-3.0-only
//! The ONE workspace schema-YAML parser: `schemas/*.yaml` -> [`MessageSchema`].
//!
//! Both `cerulion_core::dynamic::SchemaSet`, the `cerulion` CLI, and
//! `native_ros2_messages/build.rs` route through [`parse_yaml_schemas`] so a
//! binding, the CLI, and generated Rust message types can never disagree on
//! which files parse or on a schema's hash.

use crate::schema::{FieldDef, FieldType, MessageSchema};

/// Largest inline fixed length accepted for `T[n]` and `string_fixed[n]`
/// declarations (`2^20`). Keeps every parse-time fixed-section size far below
/// `usize` overflow, so the panicking size recipe never sees a hostile
/// length.
pub const MAX_FIXED_ARRAY_LEN: usize = 1_048_576;

/// Errors returned while loading workspace `.yaml` or `.msg` schemas.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[non_exhaustive]
pub enum SchemaLoadError {
    /// A YAML document failed to parse (the underlying `serde_yaml` message).
    #[error("schema YAML is not valid YAML: {0}")]
    Yaml(String),

    /// A YAML document has no top-level `schemas:` mapping.
    #[error("invalid schema format: missing 'schemas' key")]
    MissingSchemasKey,

    /// A `schemas:` entry key is not a non-empty string.
    #[error(
        "schema name key {0:?} is not a string or is empty; schema names must be non-empty \
         strings (e.g. 'Image')"
    )]
    InvalidSchemaName(String),

    /// A schema definition is not a mapping.
    #[error("schema '{schema}': definition must be a mapping (`description:` / `fields:`), got a non-mapping YAML value")]
    SchemaNotMapping {
        /// The schema whose definition was rejected.
        schema: String,
    },

    /// A schema's `fields:` value is not a mapping.
    #[error("schema '{schema}': `fields:` must be a mapping of '<type> <name>' keys")]
    FieldsNotMapping {
        /// The schema whose fields value was rejected.
        schema: String,
    },

    /// A `fields:` key of `schema` is not of the form `<type> <name>`.
    #[error("schema '{schema}': invalid field key {key:?}: {reason}")]
    InvalidFieldKey {
        /// The schema whose field key was rejected.
        schema: String,
        /// The offending key verbatim.
        key: String,
        /// Why it was rejected.
        reason: String,
    },

    /// An inline fixed length (`T[n]` / `string_fixed[n]`) exceeds
    /// [`MAX_FIXED_ARRAY_LEN`].
    #[error(
        "schema '{schema}': field key {key:?} declares a {variant} of length {length}: \
         the maximum supported length is {max}"
    )]
    FixedLengthTooLarge {
        /// The schema whose field was rejected.
        schema: String,
        /// The offending key verbatim.
        key: String,
        /// `"FixedArray"` or `"StringFixed"`.
        variant: &'static str,
        /// The declared length.
        length: usize,
        /// The cap.
        max: usize,
    },

    /// A ROS 2 `.msg` text failed to parse (the parser's own message).
    #[error("rosmsg '{name}' failed to parse: {detail}")]
    Rosmsg {
        /// The message name the caller supplied.
        name: String,
        /// The parser's error rendering.
        detail: String,
    },

    /// A file under the workspace `schemas/` directory could not be read.
    #[error("could not read '{path}': {detail}")]
    Io {
        /// The path that failed.
        path: String,
        /// The I/O error rendering.
        detail: String,
    },

    /// A schema's fixed section cannot be sized (a hostile `FixedArray` /
    /// `string_fixed` length overflows `usize`), so it has no wire hash.
    #[error("schema '{schema}' is not wire-representable: {detail}")]
    SchemaNotWireRepresentable {
        /// The rejected schema's qualified name.
        schema: String,
        /// The sizing error.
        detail: String,
    },
}

/// Parse a workspace schema-YAML document into package-less schemas, in
/// declaration order, with each schema's `description` populated.
///
/// Strict and loud:
/// - the document must have a top-level `schemas:` mapping;
/// - every entry key is a non-empty string, kept in its DECLARED spelling;
/// - a schema definition must be a mapping; absent or explicit-null `fields:`
///   means zero fields, while a present non-null `fields:` must be a mapping;
/// - a non-string `description:` is ignored for CLI compatibility, and field
///   VALUES are ignored because each field key carries the declaration;
/// - every `fields:` key is exactly `<type> <name>`, the type accepted by
///   [`FieldType::parse`], inline lengths at most [`MAX_FIXED_ARRAY_LEN`].
///
/// Nested references are left unresolved (that is
/// [`LayoutResolver`](crate::layout::LayoutResolver)'s job over the FULL set),
/// so the returned schemas are hash-stable only once resolved.
pub fn parse_yaml_schemas(yaml: &str) -> Result<Vec<MessageSchema>, SchemaLoadError> {
    let doc: serde_yaml::Value =
        serde_yaml::from_str(yaml).map_err(|e| SchemaLoadError::Yaml(e.to_string()))?;
    let schemas = doc
        .get("schemas")
        .and_then(|s| s.as_mapping())
        .ok_or(SchemaLoadError::MissingSchemasKey)?;

    let mut out = Vec::with_capacity(schemas.len());
    for (key, def) in schemas {
        let name = key
            .as_str()
            .filter(|n| !n.trim().is_empty())
            .ok_or_else(|| SchemaLoadError::InvalidSchemaName(format!("{key:?}")))?;
        let def = def
            .as_mapping()
            .ok_or_else(|| SchemaLoadError::SchemaNotMapping {
                schema: name.to_string(),
            })?;
        let mut schema = MessageSchema::new(name);
        schema.description = def
            .get(serde_yaml::Value::from("description"))
            .and_then(|d| d.as_str())
            .map(str::to_string);
        let fields = def.get(serde_yaml::Value::from("fields"));
        if let Some(fields) = fields.filter(|f| !f.is_null()) {
            let fields = fields
                .as_mapping()
                .ok_or_else(|| SchemaLoadError::FieldsNotMapping {
                    schema: name.to_string(),
                })?;
            for (field_key, _value) in fields {
                let key_str =
                    field_key
                        .as_str()
                        .ok_or_else(|| SchemaLoadError::InvalidFieldKey {
                            schema: name.to_string(),
                            key: format!("{field_key:?}"),
                            reason: "field key is not a string; expected '<type> <name>'"
                                .to_string(),
                        })?;
                let (field_type, field_name) = parse_field_key(name, key_str)?;
                if schema.fields.iter().any(|f| f.name == field_name) {
                    return Err(SchemaLoadError::InvalidFieldKey {
                        schema: name.to_string(),
                        key: key_str.to_string(),
                        reason: format!("duplicate field name '{field_name}'"),
                    });
                }
                schema.add_field(FieldDef::new(field_name, field_type));
            }
        }
        out.push(schema);
    }
    Ok(out)
}

/// Parse one schema-YAML field key of the form `<type> <name>` (for example
/// `uint32 height`, `float64[] scores`, `Header[3] hdrs`).
///
/// Rejects keys without exactly two whitespace tokens, types
/// [`FieldType::parse`] refuses, and inline lengths above
/// [`MAX_FIXED_ARRAY_LEN`] (see [`validate_fixed_lengths`]).
pub fn parse_field_key(schema: &str, key: &str) -> Result<(FieldType, String), SchemaLoadError> {
    let mut tokens = key.split_whitespace();
    let (Some(type_token), Some(name_token), None) = (tokens.next(), tokens.next(), tokens.next())
    else {
        return Err(SchemaLoadError::InvalidFieldKey {
            schema: schema.to_string(),
            key: key.to_string(),
            reason: format!(
                "expected exactly '<type> <name>' (e.g. 'uint32 height'), got {} token(s)",
                key.split_whitespace().count()
            ),
        });
    };
    let field_type =
        FieldType::parse(type_token).map_err(|reason| SchemaLoadError::InvalidFieldKey {
            schema: schema.to_string(),
            key: key.to_string(),
            reason,
        })?;
    validate_fixed_lengths(schema, key, &field_type)?;
    Ok((field_type, name_token.to_string()))
}

/// Recursively reject inline fixed lengths above [`MAX_FIXED_ARRAY_LEN`]:
/// `FixedArray { length }` (element count, through nested arrays) and
/// `StringFixed(n)` (inline byte capacity). Both feed the fixed-section
/// size, whose unchecked recipe panics on overflow.
pub fn validate_fixed_lengths(
    schema: &str,
    key: &str,
    field_type: &FieldType,
) -> Result<(), SchemaLoadError> {
    let too_large = |variant: &'static str, length: usize| SchemaLoadError::FixedLengthTooLarge {
        schema: schema.to_string(),
        key: key.to_string(),
        variant,
        length,
        max: MAX_FIXED_ARRAY_LEN,
    };
    match field_type {
        FieldType::FixedArray {
            element_type,
            length,
        } => {
            if *length > MAX_FIXED_ARRAY_LEN {
                return Err(too_large("FixedArray", *length));
            }
            validate_fixed_lengths(schema, key, element_type)
        }
        FieldType::StringFixed(length) if *length > MAX_FIXED_ARRAY_LEN => {
            Err(too_large("StringFixed", *length))
        }
        FieldType::DynamicArray { element_type } => {
            validate_fixed_lengths(schema, key, element_type)
        }
        _ => Ok(()),
    }
}
