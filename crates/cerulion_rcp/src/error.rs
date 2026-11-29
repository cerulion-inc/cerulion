// SPDX-License-Identifier: AGPL-3.0-only
//! Error type returned when parsing, validating, or serializing RCP driver frames.

/// Failure while parsing, validating, or serializing an RCP driver frame.
///
/// Every variant names the offending field, tool, or value so a driver or
/// endpoint can report or log structured refusals without matching error text.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum FrameError {
    /// Input was not valid JSON, contained trailing tokens, or failed serialization.
    #[error("invalid JSON: {message}")]
    InvalidJson {
        /// Diagnostic detail from the JSON codec.
        message: String,
    },

    /// A JSON object repeated the same key more than once.
    #[error("duplicate JSON key `{key}`")]
    DuplicateKey {
        /// The repeated object key.
        key: String,
    },

    /// A command frame named a tool this protocol does not recognize.
    #[error("unknown command tool `{tool}`")]
    UnknownTool {
        /// The unrecognized `"tool"` string.
        tool: String,
    },

    /// An object carried a key that is not part of the frame schema.
    #[error("unknown field `{field}` in {context}")]
    UnknownField {
        /// Schema path of the object where the extra key appeared.
        context: String,
        /// The unexpected key name.
        field: String,
    },

    /// A required key was absent from an object.
    #[error("missing required field `{field}` in {context}")]
    MissingField {
        /// Schema path of the object missing the key.
        context: String,
        /// The absent key name.
        field: String,
    },

    /// A field carried a value of the wrong JSON type or an out-of-range integer.
    #[error("invalid type for `{field}` in {context}: expected {expected}, found {found}")]
    InvalidType {
        /// Schema path of the enclosing object.
        context: String,
        /// The field name (or `"root"` for the top-level value).
        field: String,
        /// The expected JSON type description.
        expected: &'static str,
        /// The actual JSON value kind encountered.
        found: &'static str,
    },

    /// An enum string field carried an unrecognized variant name.
    #[error("invalid {context} value `{value}`")]
    InvalidVariant {
        /// Name of the enum field (for example `"outcome"`, `"stop.motion"`, or `"motion"`).
        context: &'static str,
        /// The unrecognized variant string.
        value: String,
    },

    /// A floating-point field was NaN, +infinity, or -infinity.
    #[error("non-finite number in `{field}`")]
    NonFinite {
        /// Path of the field carrying the non-finite number.
        field: String,
    },

    /// A `move_joints` command carried an empty `targets` map.
    #[error("move_joints targets must name at least one joint")]
    EmptyTargets,

    /// A `move_joints` joint target specified a zero or negative speed.
    #[error("joint `{joint}` speed must be positive, got {speed}")]
    NonPositiveSpeed {
        /// Joint name whose target speed was not strictly positive.
        joint: String,
        /// The rejected speed value.
        speed: f64,
    },
}
