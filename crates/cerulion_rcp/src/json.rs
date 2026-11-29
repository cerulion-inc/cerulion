// SPDX-License-Identifier: AGPL-3.0-only
//! Order-preserving JSON AST and schema-validation helpers.
//!
//! `serde_json::Value` stores object entries in a `BTreeMap` by default, which
//! sorts keys alphabetically and loses wire insertion order. Deserializing into
//! [`OrderedValue`] directly through a `serde::de::Visitor` keeps exact
//! insertion order in an [`IndexMap`], rejects duplicate object keys cleanly,
//! and lets every frame parser emit typed [`FrameError`] variants without
//! matching `serde_json` error strings.

use std::fmt;

use indexmap::IndexMap;
use serde::de::{self, DeserializeSeed, Deserializer, MapAccess, SeqAccess, Visitor};
use serde::Serialize;

use crate::FrameError;

/// A decoded JSON value whose objects preserve key insertion order.
#[derive(Debug, Clone)]
pub(crate) enum OrderedValue {
    Null,
    Bool(bool),
    Int(i64),
    UInt(u64),
    Float(f64),
    String(String),
    Array,
    Object(IndexMap<String, OrderedValue>),
}

impl OrderedValue {
    /// Human-readable JSON kind name for [`FrameError::InvalidType`].
    pub(crate) fn kind(&self) -> &'static str {
        match self {
            Self::Null => "null",
            Self::Bool(_) => "boolean",
            Self::Int(n) if *n < 0 => "negative integer",
            Self::Int(_) | Self::UInt(_) => "integer",
            Self::Float(_) => "number",
            Self::String(_) => "string",
            Self::Array => "array",
            Self::Object(_) => "object",
        }
    }
}

struct OrderedSeed<'a> {
    duplicate_key: &'a mut Option<String>,
}

impl<'de> DeserializeSeed<'de> for OrderedSeed<'_> {
    type Value = OrderedValue;

    fn deserialize<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: Deserializer<'de>,
    {
        deserializer.deserialize_any(OrderedVisitor {
            duplicate_key: self.duplicate_key,
        })
    }
}

struct OrderedVisitor<'a> {
    duplicate_key: &'a mut Option<String>,
}

impl<'de> Visitor<'de> for OrderedVisitor<'_> {
    type Value = OrderedValue;

    fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str("any valid JSON value")
    }

    fn visit_bool<E>(self, v: bool) -> Result<Self::Value, E> {
        Ok(OrderedValue::Bool(v))
    }

    fn visit_i64<E>(self, v: i64) -> Result<Self::Value, E> {
        Ok(OrderedValue::Int(v))
    }

    fn visit_u64<E>(self, v: u64) -> Result<Self::Value, E> {
        Ok(OrderedValue::UInt(v))
    }

    fn visit_f64<E>(self, v: f64) -> Result<Self::Value, E> {
        Ok(OrderedValue::Float(v))
    }

    fn visit_str<E>(self, v: &str) -> Result<Self::Value, E>
    where
        E: de::Error,
    {
        Ok(OrderedValue::String(v.to_owned()))
    }

    fn visit_string<E>(self, v: String) -> Result<Self::Value, E> {
        Ok(OrderedValue::String(v))
    }

    fn visit_none<E>(self) -> Result<Self::Value, E> {
        Ok(OrderedValue::Null)
    }

    fn visit_some<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: Deserializer<'de>,
    {
        deserializer.deserialize_any(self)
    }

    fn visit_unit<E>(self) -> Result<Self::Value, E> {
        Ok(OrderedValue::Null)
    }

    fn visit_seq<A>(self, mut seq: A) -> Result<Self::Value, A::Error>
    where
        A: SeqAccess<'de>,
    {
        while seq
            .next_element_seed(OrderedSeed {
                duplicate_key: self.duplicate_key,
            })?
            .is_some()
        {}
        Ok(OrderedValue::Array)
    }

    fn visit_map<A>(self, mut access: A) -> Result<Self::Value, A::Error>
    where
        A: MapAccess<'de>,
    {
        let mut map = IndexMap::new();
        while let Some(key) = access.next_key::<String>()? {
            if map.contains_key(&key) {
                *self.duplicate_key = Some(key);
                return Err(de::Error::custom("duplicate JSON key"));
            }
            let value = access.next_value_seed(OrderedSeed {
                duplicate_key: self.duplicate_key,
            })?;
            map.insert(key, value);
        }
        Ok(OrderedValue::Object(map))
    }
}

/// Parse a JSON string into an [`OrderedValue`], refusing syntax errors,
/// trailing tokens, and duplicate object keys.
pub(crate) fn parse_ordered_json(input: &str) -> Result<OrderedValue, FrameError> {
    let mut duplicate_key = None;
    let mut de = serde_json::Deserializer::from_str(input);
    let seed = OrderedSeed {
        duplicate_key: &mut duplicate_key,
    };
    let value = match seed.deserialize(&mut de) {
        Ok(v) => v,
        Err(err) => {
            if let Some(key) = duplicate_key {
                return Err(FrameError::DuplicateKey { key });
            }
            return Err(FrameError::InvalidJson {
                message: err.to_string(),
            });
        }
    };
    if let Err(err) = de.end() {
        return Err(FrameError::InvalidJson {
            message: err.to_string(),
        });
    }
    Ok(value)
}

/// Deserialize an [`OrderedValue`] from any `serde::Deserializer`, rejecting
/// duplicate object keys.
pub(crate) fn deserialize_ordered<'de, D>(deserializer: D) -> Result<OrderedValue, D::Error>
where
    D: Deserializer<'de>,
{
    let mut duplicate_key = None;
    let seed = OrderedSeed {
        duplicate_key: &mut duplicate_key,
    };
    match seed.deserialize(deserializer) {
        Ok(v) => Ok(v),
        Err(err) => {
            if let Some(key) = duplicate_key {
                return Err(de::Error::custom(FrameError::DuplicateKey { key }));
            }
            Err(err)
        }
    }
}

/// Require `value` to be a JSON object.
pub(crate) fn expect_object(
    value: OrderedValue,
    context: &str,
    field: &str,
) -> Result<IndexMap<String, OrderedValue>, FrameError> {
    match value {
        OrderedValue::Object(map) => Ok(map),
        other => Err(FrameError::InvalidType {
            context: context.to_owned(),
            field: field.to_owned(),
            expected: "object",
            found: other.kind(),
        }),
    }
}

/// Refuse any key in `map` that is not listed in `allowed`.
pub(crate) fn reject_unknown_fields(
    map: &IndexMap<String, OrderedValue>,
    allowed: &[&str],
    context: &str,
) -> Result<(), FrameError> {
    for key in map.keys() {
        if !allowed.contains(&key.as_str()) {
            return Err(FrameError::UnknownField {
                context: context.to_owned(),
                field: key.clone(),
            });
        }
    }
    Ok(())
}

/// Remove a required field from `map`, or return [`FrameError::MissingField`].
pub(crate) fn take_required(
    map: &mut IndexMap<String, OrderedValue>,
    field: &str,
    context: &str,
) -> Result<OrderedValue, FrameError> {
    map.shift_remove(field)
        .ok_or_else(|| FrameError::MissingField {
            context: context.to_owned(),
            field: field.to_owned(),
        })
}

/// Remove an optional field from `map`.
pub(crate) fn take_optional(
    map: &mut IndexMap<String, OrderedValue>,
    field: &str,
) -> Option<OrderedValue> {
    map.shift_remove(field)
}

/// Require `value` to be an unsigned 64-bit integer.
pub(crate) fn expect_u64(
    value: OrderedValue,
    context: &str,
    field: &str,
) -> Result<u64, FrameError> {
    match value {
        OrderedValue::UInt(n) => Ok(n),
        OrderedValue::Int(n) if n >= 0 => Ok(n as u64),
        other => Err(FrameError::InvalidType {
            context: context.to_owned(),
            field: field.to_owned(),
            expected: "u64",
            found: other.kind(),
        }),
    }
}

/// Require `value` to be either `null` or an unsigned 64-bit integer.
pub(crate) fn expect_optional_u64(
    value: OrderedValue,
    context: &str,
    field: &str,
) -> Result<Option<u64>, FrameError> {
    match value {
        OrderedValue::Null => Ok(None),
        OrderedValue::UInt(n) => Ok(Some(n)),
        OrderedValue::Int(n) if n >= 0 => Ok(Some(n as u64)),
        other => Err(FrameError::InvalidType {
            context: context.to_owned(),
            field: field.to_owned(),
            expected: "u64 or null",
            found: other.kind(),
        }),
    }
}

/// Require `value` to be a boolean.
pub(crate) fn expect_bool(
    value: OrderedValue,
    context: &str,
    field: &str,
) -> Result<bool, FrameError> {
    match value {
        OrderedValue::Bool(b) => Ok(b),
        other => Err(FrameError::InvalidType {
            context: context.to_owned(),
            field: field.to_owned(),
            expected: "boolean",
            found: other.kind(),
        }),
    }
}

/// Require `value` to be a JSON string.
pub(crate) fn expect_string(
    value: OrderedValue,
    context: &str,
    field: &str,
) -> Result<String, FrameError> {
    match value {
        OrderedValue::String(s) => Ok(s),
        other => Err(FrameError::InvalidType {
            context: context.to_owned(),
            field: field.to_owned(),
            expected: "string",
            found: other.kind(),
        }),
    }
}

/// Require `value` to be a finite JSON number (integer or float).
pub(crate) fn expect_finite_f64(
    value: OrderedValue,
    context: &str,
    field: &str,
    full_path: &str,
) -> Result<f64, FrameError> {
    let number = match value {
        OrderedValue::UInt(n) => n as f64,
        OrderedValue::Int(n) => n as f64,
        OrderedValue::Float(f) => f,
        other => {
            return Err(FrameError::InvalidType {
                context: context.to_owned(),
                field: field.to_owned(),
                expected: "number",
                found: other.kind(),
            });
        }
    };
    check_finite(number, full_path)?;
    Ok(number)
}

/// Refuse NaN, +infinity, and -infinity.
pub(crate) fn check_finite(value: f64, field: impl Into<String>) -> Result<(), FrameError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(FrameError::NonFinite {
            field: field.into(),
        })
    }
}

/// Serialize a pre-validated wire struct to compact JSON.
pub(crate) fn to_json_string<T: Serialize>(value: &T) -> Result<String, FrameError> {
    serde_json::to_string(value).map_err(|err| FrameError::InvalidJson {
        message: err.to_string(),
    })
}
