// SPDX-License-Identifier: AGPL-3.0-only
//! Runtime canonical state schema and codec matching [`crate::state::CerulionState`].
//!
//! Used by dynamic node hosts (such as `cerulion_pynode`) to compute the same
//! [`StateShape`] hashes and little-endian canonical byte layouts as Rust's
//! `#[derive(CerulionState)]` without compile-time Rust field types.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};

use super::{CerulionState, StateCursor, StateError, StateShape, StateSink};

const ELEMENT_PREALLOC_CAP: usize = 256;

/// Numeric element dtype for dense contiguous arrays (`ndarray`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScalarDtype {
    /// Boolean element (`0` or `1`, 1 byte).
    Bool,
    /// Signed 8-bit integer.
    I8,
    /// Signed 16-bit little-endian integer.
    I16,
    /// Signed 32-bit little-endian integer.
    I32,
    /// Signed 64-bit little-endian integer.
    I64,
    /// Unsigned 8-bit integer.
    U8,
    /// Unsigned 16-bit little-endian integer.
    U16,
    /// Unsigned 32-bit little-endian integer.
    U32,
    /// Unsigned 64-bit little-endian integer.
    U64,
    /// IEEE 754 32-bit little-endian float.
    F32,
    /// IEEE 754 64-bit little-endian float.
    F64,
}

impl ScalarDtype {
    /// Width of one element in bytes on the canonical wire.
    pub const fn byte_width(self) -> usize {
        match self {
            Self::Bool | Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::I64 | Self::U64 | Self::F64 => 8,
        }
    }

    /// Canonical [`StateShape`] of this element dtype.
    pub const fn state_shape(self) -> u64 {
        match self {
            Self::Bool => <bool as CerulionState>::STATE_SHAPE,
            Self::I8 => <i8 as CerulionState>::STATE_SHAPE,
            Self::I16 => <i16 as CerulionState>::STATE_SHAPE,
            Self::I32 => <i32 as CerulionState>::STATE_SHAPE,
            Self::I64 => <i64 as CerulionState>::STATE_SHAPE,
            Self::U8 => <u8 as CerulionState>::STATE_SHAPE,
            Self::U16 => <u16 as CerulionState>::STATE_SHAPE,
            Self::U32 => <u32 as CerulionState>::STATE_SHAPE,
            Self::U64 => <u64 as CerulionState>::STATE_SHAPE,
            Self::F32 => <f32 as CerulionState>::STATE_SHAPE,
            Self::F64 => <f64 as CerulionState>::STATE_SHAPE,
        }
    }
}

/// Runtime descriptor of one capturable state type.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum DynamicType {
    /// Boolean value (`bool`).
    Bool,
    /// Signed 8-bit integer (`i8`).
    I8,
    /// Signed 16-bit integer (`i16`).
    I16,
    /// Signed 32-bit integer (`i32`).
    I32,
    /// Signed 64-bit integer (`i64`).
    I64,
    /// Unsigned 8-bit integer (`u8`).
    U8,
    /// Unsigned 16-bit integer (`u16`).
    U16,
    /// Unsigned 32-bit integer (`u32`).
    U32,
    /// Unsigned 64-bit integer (`u64`).
    U64,
    /// 32-bit float (`f32`).
    F32,
    /// 64-bit float (`f64`).
    F64,
    /// UTF-8 string (`String`).
    String,
    /// Variable-length byte sequence, matching Rust `Vec<u8>` in shape and bytes.
    Bytes,
    /// Variable-length sequence (`Vec<T>`).
    List {
        /// Element type.
        element: Box<DynamicType>,
    },
    /// Fixed-length sequence (`[T; N]`).
    Array {
        /// Element type.
        element: Box<DynamicType>,
        /// Fixed element count.
        len: usize,
    },
    /// Fixed-arity heterogeneous tuple.
    Tuple {
        /// Element types in positional order.
        elements: Vec<DynamicType>,
    },
    /// Key-sorted associative map (`BTreeMap<K, V>`).
    Map {
        /// Key type (must have a canonical total order).
        key: Box<DynamicType>,
        /// Value type.
        value: Box<DynamicType>,
    },
    /// Element-sorted unique set (`BTreeSet<T>`).
    Set {
        /// Element type (must have a canonical total order).
        element: Box<DynamicType>,
    },
    /// Optional value (`Option<T>`).
    Option {
        /// Inner value type when present.
        inner: Box<DynamicType>,
    },
    /// Fixed-shape dense little-endian numeric array.
    NdArray {
        /// Numeric element dtype.
        dtype: ScalarDtype,
        /// Fixed array dimensions.
        shape: Vec<usize>,
    },
    /// Resource or handle skipped during capture and left untouched on restore.
    Reconstruct,
    /// Custom length-prefixed opaque byte blob from user capture/restore hooks.
    CustomBytes,
}

impl DynamicType {
    /// Fold this type's canonical [`StateShape`], matching `CerulionState::STATE_SHAPE`.
    pub fn state_shape(&self) -> u64 {
        match self {
            Self::Bool => <bool as CerulionState>::STATE_SHAPE,
            Self::I8 => <i8 as CerulionState>::STATE_SHAPE,
            Self::I16 => <i16 as CerulionState>::STATE_SHAPE,
            Self::I32 => <i32 as CerulionState>::STATE_SHAPE,
            Self::I64 => <i64 as CerulionState>::STATE_SHAPE,
            Self::U8 => <u8 as CerulionState>::STATE_SHAPE,
            Self::U16 => <u16 as CerulionState>::STATE_SHAPE,
            Self::U32 => <u32 as CerulionState>::STATE_SHAPE,
            Self::U64 => <u64 as CerulionState>::STATE_SHAPE,
            Self::F32 => <f32 as CerulionState>::STATE_SHAPE,
            Self::F64 => <f64 as CerulionState>::STATE_SHAPE,
            Self::String => <String as CerulionState>::STATE_SHAPE,
            Self::Bytes => <Vec<u8> as CerulionState>::STATE_SHAPE,
            Self::List { element } => StateShape::of("Vec")
                .element(element.state_shape())
                .finish(),
            Self::Array { element, len } => StateShape::of("[T; N]")
                .count(*len)
                .element(element.state_shape())
                .finish(),
            Self::Tuple { elements } => {
                if elements.is_empty() {
                    return <() as CerulionState>::STATE_SHAPE;
                }
                let mut shape = StateShape::of("tuple").count(elements.len());
                for element in elements {
                    shape = shape.element(element.state_shape());
                }
                shape.finish()
            }
            Self::Map { key, value } => StateShape::of("BTreeMap")
                .element(key.state_shape())
                .element(value.state_shape())
                .finish(),
            Self::Set { element } => StateShape::of("BTreeSet")
                .element(element.state_shape())
                .finish(),
            Self::Option { inner } => StateShape::of("Option")
                .element(inner.state_shape())
                .finish(),
            Self::NdArray { dtype, shape } => {
                let mut hash = StateShape::of("cerulion::ndarray")
                    .element(dtype.state_shape())
                    .count(shape.len());
                for &dim in shape {
                    hash = hash.count(dim);
                }
                hash.finish()
            }
            Self::Reconstruct => StateShape::of("cerulion::reconstruct").finish(),
            Self::CustomBytes => StateShape::of("cerulion::py_custom").finish(),
        }
    }

    /// Whether this type has a deterministic total order suitable for map/set keys.
    pub fn is_canonical_key(&self) -> bool {
        match self {
            Self::Bool
            | Self::I8
            | Self::I16
            | Self::I32
            | Self::I64
            | Self::U8
            | Self::U16
            | Self::U32
            | Self::U64
            | Self::String
            | Self::Bytes => true,
            Self::Tuple { elements } => elements.iter().all(Self::is_canonical_key),
            _ => false,
        }
    }

    /// Minimum wire length in bytes required to encode a value of this type.
    pub fn min_wire_len(&self) -> usize {
        match self {
            Self::Bool | Self::I8 | Self::U8 | Self::Option { .. } => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32
            | Self::U32
            | Self::F32
            | Self::String
            | Self::Bytes
            | Self::List { .. }
            | Self::Map { .. }
            | Self::Set { .. }
            | Self::CustomBytes => 4,
            Self::I64 | Self::U64 | Self::F64 => 8,
            Self::Reconstruct => 0,
            Self::NdArray { dtype, shape } => ndarray_byte_len(*dtype, shape).unwrap_or(0),
            Self::Array { element, len } => element.min_wire_len().saturating_mul(*len),
            Self::Tuple { elements } => elements
                .iter()
                .fold(0usize, |acc, elem| acc.saturating_add(elem.min_wire_len())),
        }
    }

    /// Validate structural invariants (canonical map/set keys, bounded ndarray byte size).
    pub fn validate(&self) -> Result<(), String> {
        match self {
            Self::List { element } => element.validate(),
            Self::Array { element, .. } => element.validate(),
            Self::Tuple { elements } => {
                for element in elements {
                    element.validate()?;
                }
                Ok(())
            }
            Self::Map { key, value } => {
                if !key.is_canonical_key() {
                    return Err("map key type has no canonical total order".into());
                }
                key.validate()?;
                value.validate()
            }
            Self::Set { element } => {
                if !element.is_canonical_key() {
                    return Err("set element type has no canonical total order".into());
                }
                element.validate()
            }
            Self::Option { inner } => inner.validate(),
            Self::NdArray { dtype, shape } => {
                ndarray_byte_len(*dtype, shape)?;
                Ok(())
            }
            _ => Ok(()),
        }
    }
}

/// One named field in a dynamic node state declaration.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DynamicField {
    /// Declared field name, folded into [`StateShape`].
    pub name: String,
    /// Declared field type.
    pub ty: DynamicType,
}

/// Structural schema for a dynamic node's declared state.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DynamicSchema {
    /// Declared node or state struct name, folded into [`StateShape`].
    pub name: String,
    /// Declared fields in capture order.
    #[serde(default)]
    pub fields: Vec<DynamicField>,
}

impl DynamicSchema {
    /// Fold the node's [`StateShape`], matching `#[derive(CerulionState)]`.
    pub fn state_shape(&self) -> u64 {
        let mut shape = StateShape::of(&self.name);
        for field in &self.fields {
            shape = shape.field(&field.name, field.ty.state_shape());
        }
        shape.finish()
    }

    /// Validate field names and nested type invariants.
    // hot-path-alloc-ok-fn: schema validation runs cold at metadata load or node init.
    pub fn validate(&self) -> Result<(), String> {
        let mut seen = BTreeSet::new();
        for field in &self.fields {
            if !seen.insert(field.name.as_str()) {
                return Err(format!("duplicate state field '{}'", field.name));
            }
            field.ty.validate()?;
        }
        Ok(())
    }

    /// Number of fields that participate in capture and restore (excluding `Reconstruct`).
    pub fn captured_field_count(&self) -> usize {
        self.fields
            .iter()
            .filter(|field| !matches!(field.ty, DynamicType::Reconstruct))
            .count()
    }
}

/// Runtime value corresponding to a [`DynamicType`].
#[derive(Debug, Clone, PartialEq)]
pub enum DynamicValue {
    /// Boolean value.
    Bool(bool),
    /// Signed 8-bit integer value.
    I8(i8),
    /// Signed 16-bit integer value.
    I16(i16),
    /// Signed 32-bit integer value.
    I32(i32),
    /// Signed 64-bit integer value.
    I64(i64),
    /// Unsigned 8-bit integer value.
    U8(u8),
    /// Unsigned 16-bit integer value.
    U16(u16),
    /// Unsigned 32-bit integer value.
    U32(u32),
    /// Unsigned 64-bit integer value.
    U64(u64),
    /// 32-bit float value.
    F32(f32),
    /// 64-bit float value.
    F64(f64),
    /// UTF-8 string value.
    String(String),
    /// Variable-length byte sequence.
    Bytes(Vec<u8>),
    /// Variable-length element list.
    List(Vec<DynamicValue>),
    /// Fixed-length element array.
    Array(Vec<DynamicValue>),
    /// Positional tuple values.
    Tuple(Vec<DynamicValue>),
    /// Unordered or ordered map key/value entries (sorted canonically on encode).
    Map(Vec<(DynamicValue, DynamicValue)>),
    /// Unordered or ordered set entries (sorted canonically on encode).
    Set(Vec<DynamicValue>),
    /// Optional inner value.
    Option(Option<Box<DynamicValue>>),
    /// Raw little-endian contiguous element bytes for an `NdArray`.
    NdArray(Vec<u8>),
    /// Placeholder for a `Reconstruct` field (no bytes encoded or decoded).
    Reconstruct,
    /// Opaque byte payload from user capture/restore hooks.
    CustomBytes(Vec<u8>),
}

/// Exact byte length of an `NdArray` with `dtype` and `shape`.
pub fn ndarray_byte_len(dtype: ScalarDtype, shape: &[usize]) -> Result<usize, String> {
    let mut elements = 1usize;
    for &dim in shape {
        elements = elements
            .checked_mul(dim)
            .ok_or_else(|| "ndarray element count overflows usize".to_owned())?;
    }
    elements
        .checked_mul(dtype.byte_width())
        .ok_or_else(|| "ndarray byte size overflows usize".to_owned())
}

fn write_len(out: &mut dyn StateSink, n: usize) -> Result<(), StateError> {
    let n32 = u32::try_from(n).map_err(|_| StateError::LengthOverflow { len: n })?;
    out.write(&n32.to_le_bytes())?;
    Ok(())
}

fn compare_canonical(left: &DynamicValue, right: &DynamicValue) -> Result<Ordering, StateError> {
    match (left, right) {
        (DynamicValue::Bool(a), DynamicValue::Bool(b)) => Ok(a.cmp(b)),
        (DynamicValue::I8(a), DynamicValue::I8(b)) => Ok(a.cmp(b)),
        (DynamicValue::I16(a), DynamicValue::I16(b)) => Ok(a.cmp(b)),
        (DynamicValue::I32(a), DynamicValue::I32(b)) => Ok(a.cmp(b)),
        (DynamicValue::I64(a), DynamicValue::I64(b)) => Ok(a.cmp(b)),
        (DynamicValue::U8(a), DynamicValue::U8(b)) => Ok(a.cmp(b)),
        (DynamicValue::U16(a), DynamicValue::U16(b)) => Ok(a.cmp(b)),
        (DynamicValue::U32(a), DynamicValue::U32(b)) => Ok(a.cmp(b)),
        (DynamicValue::U64(a), DynamicValue::U64(b)) => Ok(a.cmp(b)),
        (DynamicValue::String(a), DynamicValue::String(b)) => Ok(a.cmp(b)),
        (DynamicValue::Bytes(a), DynamicValue::Bytes(b)) => Ok(a.cmp(b)),
        (DynamicValue::Tuple(a), DynamicValue::Tuple(b)) if a.len() == b.len() => {
            for (x, y) in a.iter().zip(b.iter()) {
                let ord = compare_canonical(x, y)?;
                if ord != Ordering::Equal {
                    return Ok(ord);
                }
            }
            Ok(Ordering::Equal)
        }
        _ => Err(StateError::SerdeEncode {
            field: "dynamic_key",
            cause: "map or set key does not match canonical key type".into(),
        }),
    }
}

fn sort_indices_unique(
    values: &[&DynamicValue],
    type_name: &'static str,
) -> Result<Vec<usize>, StateError> {
    let mut indices: Vec<usize> = (0..values.len()).collect();
    let mut failure: Option<StateError> = None;
    indices.sort_by(|&a, &b| {
        if failure.is_some() {
            return Ordering::Equal;
        }
        match compare_canonical(values[a], values[b]) {
            Ok(ord) => ord,
            Err(err) => {
                failure = Some(err);
                Ordering::Equal
            }
        }
    });
    if let Some(err) = failure {
        return Err(err);
    }
    for pair in indices.windows(2) {
        if compare_canonical(values[pair[0]], values[pair[1]])? == Ordering::Equal {
            return Err(StateError::DuplicateEntry { type_name });
        }
    }
    Ok(indices)
}

/// Maximum total elements allowed across zero-width containers in one state
/// checkpoint, shared between encoder and decoder so every captured value
/// restores cleanly while bounding zero-byte amplification.
const ZERO_WIDTH_ELEMENT_LIMIT: usize = 1024;

fn consume_zero_width_budget(count: usize, budget: &mut usize) -> Result<(), StateError> {
    if count > *budget {
        return Err(StateError::CountUnjustified {
            declared: count,
            budget: *budget,
        });
    }
    *budget -= count;
    Ok(())
}

/// Encode a single runtime value according to `ty` into `out`.
pub fn encode_value(
    ty: &DynamicType,
    value: &DynamicValue,
    out: &mut dyn StateSink,
) -> Result<(), StateError> {
    let mut zero_width_budget = ZERO_WIDTH_ELEMENT_LIMIT;
    encode_value_bounded(ty, value, out, &mut zero_width_budget)
}

// hot-path-alloc-ok-fn: sorting dynamic map/set keys allocates an index vector on checkpoint update.
fn encode_value_bounded(
    ty: &DynamicType,
    value: &DynamicValue,
    out: &mut dyn StateSink,
    zero_width_budget: &mut usize,
) -> Result<(), StateError> {
    match (ty, value) {
        (DynamicType::Bool, DynamicValue::Bool(v)) => v.cer_capture(out),
        (DynamicType::I8, DynamicValue::I8(v)) => v.cer_capture(out),
        (DynamicType::I16, DynamicValue::I16(v)) => v.cer_capture(out),
        (DynamicType::I32, DynamicValue::I32(v)) => v.cer_capture(out),
        (DynamicType::I64, DynamicValue::I64(v)) => v.cer_capture(out),
        (DynamicType::U8, DynamicValue::U8(v)) => v.cer_capture(out),
        (DynamicType::U16, DynamicValue::U16(v)) => v.cer_capture(out),
        (DynamicType::U32, DynamicValue::U32(v)) => v.cer_capture(out),
        (DynamicType::U64, DynamicValue::U64(v)) => v.cer_capture(out),
        (DynamicType::F32, DynamicValue::F32(v)) => v.cer_capture(out),
        (DynamicType::F64, DynamicValue::F64(v)) => v.cer_capture(out),
        (DynamicType::String, DynamicValue::String(v)) => v.cer_capture(out),
        (DynamicType::Bytes, DynamicValue::Bytes(v)) => {
            write_len(out, v.len())?;
            out.write(v)?;
            Ok(())
        }
        (DynamicType::List { element }, DynamicValue::List(items)) => {
            if element.min_wire_len() == 0 {
                consume_zero_width_budget(items.len(), zero_width_budget)?;
            }
            write_len(out, items.len())?;
            for item in items {
                encode_value_bounded(element, item, out, zero_width_budget)?;
            }
            Ok(())
        }
        (DynamicType::Array { element, len }, DynamicValue::Array(items)) => {
            if items.len() != *len {
                return Err(StateError::SerdeEncode {
                    field: "array",
                    cause: format!("expected {len} element(s), got {}", items.len()),
                });
            }
            if *len > 0 && element.min_wire_len() == 0 {
                consume_zero_width_budget(*len, zero_width_budget)?;
            }
            for item in items {
                encode_value_bounded(element, item, out, zero_width_budget)?;
            }
            Ok(())
        }
        (DynamicType::Tuple { elements }, DynamicValue::Tuple(items)) => {
            if items.len() != elements.len() {
                return Err(StateError::SerdeEncode {
                    field: "tuple",
                    cause: format!(
                        "expected {} element(s), got {}",
                        elements.len(),
                        items.len()
                    ),
                });
            }
            if !elements.is_empty() && ty.min_wire_len() == 0 {
                consume_zero_width_budget(elements.len(), zero_width_budget)?;
            }
            for (elem_ty, item) in elements.iter().zip(items.iter()) {
                encode_value_bounded(elem_ty, item, out, zero_width_budget)?;
            }
            Ok(())
        }
        (DynamicType::Map { key, value: val_ty }, DynamicValue::Map(entries)) => {
            if !key.is_canonical_key() {
                return Err(StateError::SerdeEncode {
                    field: "map",
                    cause: "map key type has no canonical total order".into(),
                });
            }
            let keys: Vec<&DynamicValue> = entries.iter().map(|(k, _)| k).collect();
            let order = sort_indices_unique(&keys, "BTreeMap")?;
            write_len(out, order.len())?;
            for idx in order {
                let (k, v) = &entries[idx];
                encode_value_bounded(key, k, out, zero_width_budget)?;
                encode_value_bounded(val_ty, v, out, zero_width_budget)?;
            }
            Ok(())
        }
        (DynamicType::Set { element }, DynamicValue::Set(items)) => {
            if !element.is_canonical_key() {
                return Err(StateError::SerdeEncode {
                    field: "set",
                    cause: "set element type has no canonical total order".into(),
                });
            }
            let refs: Vec<&DynamicValue> = items.iter().collect();
            let order = sort_indices_unique(&refs, "BTreeSet")?;
            write_len(out, order.len())?;
            for idx in order {
                encode_value_bounded(element, &items[idx], out, zero_width_budget)?;
            }
            Ok(())
        }
        (DynamicType::Option { inner }, DynamicValue::Option(opt)) => match opt {
            None => {
                out.write(&[0])?;
                Ok(())
            }
            Some(v) => {
                out.write(&[1])?;
                encode_value_bounded(inner, v, out, zero_width_budget)
            }
        },
        (DynamicType::NdArray { dtype, shape }, DynamicValue::NdArray(bytes)) => {
            let expected =
                ndarray_byte_len(*dtype, shape).map_err(|cause| StateError::SerdeEncode {
                    field: "ndarray",
                    cause,
                })?;
            if bytes.len() != expected {
                return Err(StateError::SerdeEncode {
                    field: "ndarray",
                    cause: format!("expected {expected} byte(s), got {}", bytes.len()),
                });
            }
            if *dtype == ScalarDtype::Bool {
                for &b in bytes {
                    if b > 1 {
                        return Err(StateError::InvalidBool { value: b });
                    }
                }
            }
            out.write(bytes)?;
            Ok(())
        }
        (DynamicType::Reconstruct, DynamicValue::Reconstruct) => Ok(()),
        (DynamicType::CustomBytes, DynamicValue::CustomBytes(bytes)) => {
            write_len(out, bytes.len())?;
            out.write(bytes)?;
            Ok(())
        }
        _ => Err(StateError::SerdeEncode {
            field: "dynamic_state",
            cause: "runtime value does not match declared state field type".into(),
        }),
    }
}

/// Decode a single runtime value according to `ty` from `src`.
// hot-path-alloc-ok-fn: state restore is a cold lifecycle operation.
pub fn decode_value(
    ty: &DynamicType,
    src: &mut StateCursor<'_>,
) -> Result<DynamicValue, StateError> {
    let mut zero_width_budget = ZERO_WIDTH_ELEMENT_LIMIT;
    decode_value_bounded(ty, src, &mut zero_width_budget)
}

// hot-path-alloc-ok-fn: state restore is a cold lifecycle operation.
fn decode_value_bounded(
    ty: &DynamicType,
    src: &mut StateCursor<'_>,
    zero_width_budget: &mut usize,
) -> Result<DynamicValue, StateError> {
    match ty {
        DynamicType::Bool => Ok(DynamicValue::Bool(bool::cer_read(src)?)),
        DynamicType::I8 => Ok(DynamicValue::I8(i8::cer_read(src)?)),
        DynamicType::I16 => Ok(DynamicValue::I16(i16::cer_read(src)?)),
        DynamicType::I32 => Ok(DynamicValue::I32(i32::cer_read(src)?)),
        DynamicType::I64 => Ok(DynamicValue::I64(i64::cer_read(src)?)),
        DynamicType::U8 => Ok(DynamicValue::U8(u8::cer_read(src)?)),
        DynamicType::U16 => Ok(DynamicValue::U16(u16::cer_read(src)?)),
        DynamicType::U32 => Ok(DynamicValue::U32(u32::cer_read(src)?)),
        DynamicType::U64 => Ok(DynamicValue::U64(u64::cer_read(src)?)),
        DynamicType::F32 => Ok(DynamicValue::F32(f32::cer_read(src)?)),
        DynamicType::F64 => Ok(DynamicValue::F64(f64::cer_read(src)?)),
        DynamicType::String => Ok(DynamicValue::String(String::cer_read(src)?)),
        DynamicType::Bytes => {
            let len = src.read_element_count()?;
            Ok(DynamicValue::Bytes(src.take(len)?.to_vec()))
        }
        DynamicType::List { element } => {
            let len = if element.min_wire_len() == 0 {
                let raw = u32::cer_read(src)? as usize;
                consume_zero_width_budget(raw, zero_width_budget)?;
                raw
            } else {
                src.read_element_count()?
            };
            let mut items = Vec::with_capacity(len.min(ELEMENT_PREALLOC_CAP));
            for _ in 0..len {
                items.push(decode_value_bounded(element, src, zero_width_budget)?);
            }
            Ok(DynamicValue::List(items))
        }
        DynamicType::Array { element, len } => {
            let elem_min = element.min_wire_len();
            if elem_min > 0 {
                let min_total = elem_min.saturating_mul(*len);
                let remaining = src.remaining();
                if min_total > remaining {
                    return Err(StateError::Truncated {
                        needed: min_total,
                        remaining,
                    });
                }
            } else if *len > 0 {
                consume_zero_width_budget(*len, zero_width_budget)?;
            }
            let mut items = Vec::with_capacity((*len).min(ELEMENT_PREALLOC_CAP));
            for _ in 0..*len {
                items.push(decode_value_bounded(element, src, zero_width_budget)?);
            }
            Ok(DynamicValue::Array(items))
        }
        DynamicType::Tuple { elements } => {
            if !elements.is_empty() && ty.min_wire_len() == 0 {
                consume_zero_width_budget(elements.len(), zero_width_budget)?;
            }
            let mut items = Vec::with_capacity(elements.len());
            for element in elements {
                items.push(decode_value_bounded(element, src, zero_width_budget)?);
            }
            Ok(DynamicValue::Tuple(items))
        }
        DynamicType::Map { key, value } => {
            if !key.is_canonical_key() {
                return Err(StateError::SerdeDecode {
                    field: "map",
                    cause: "map key type has no canonical total order".into(),
                });
            }
            let len = src.read_element_count()?;
            let mut entries = Vec::with_capacity(len.min(ELEMENT_PREALLOC_CAP));
            for _ in 0..len {
                let k = decode_value_bounded(key, src, zero_width_budget)?;
                let v = decode_value_bounded(value, src, zero_width_budget)?;
                entries.push((k, v));
            }
            let keys: Vec<&DynamicValue> = entries.iter().map(|(k, _)| k).collect();
            let order = sort_indices_unique(&keys, "BTreeMap")?;
            let mut slots: Vec<Option<(DynamicValue, DynamicValue)>> =
                entries.into_iter().map(Some).collect();
            let ordered = order
                .into_iter()
                .map(|idx| slots[idx].take().expect("unique sort index"))
                .collect();
            Ok(DynamicValue::Map(ordered))
        }
        DynamicType::Set { element } => {
            if !element.is_canonical_key() {
                return Err(StateError::SerdeDecode {
                    field: "set",
                    cause: "set element type has no canonical total order".into(),
                });
            }
            let len = src.read_element_count()?;
            let mut items = Vec::with_capacity(len.min(ELEMENT_PREALLOC_CAP));
            for _ in 0..len {
                items.push(decode_value_bounded(element, src, zero_width_budget)?);
            }
            let refs: Vec<&DynamicValue> = items.iter().collect();
            let order = sort_indices_unique(&refs, "BTreeSet")?;
            let mut slots: Vec<Option<DynamicValue>> = items.into_iter().map(Some).collect();
            let ordered = order
                .into_iter()
                .map(|idx| slots[idx].take().expect("unique sort index"))
                .collect();
            Ok(DynamicValue::Set(ordered))
        }
        DynamicType::Option { inner } => match src.take_array::<1>()?[0] {
            0 => Ok(DynamicValue::Option(None)),
            1 => Ok(DynamicValue::Option(Some(Box::new(decode_value_bounded(
                inner,
                src,
                zero_width_budget,
            )?)))),
            tag => Err(StateError::InvalidTag {
                type_name: "Option",
                tag,
            }),
        },
        DynamicType::NdArray { dtype, shape } => {
            let expected =
                ndarray_byte_len(*dtype, shape).map_err(|cause| StateError::SerdeDecode {
                    field: "ndarray",
                    cause,
                })?;
            let bytes = src.take(expected)?;
            if *dtype == ScalarDtype::Bool {
                for &b in bytes {
                    if b > 1 {
                        return Err(StateError::InvalidBool { value: b });
                    }
                }
            }
            Ok(DynamicValue::NdArray(bytes.to_vec()))
        }
        DynamicType::Reconstruct => Ok(DynamicValue::Reconstruct),
        DynamicType::CustomBytes => {
            let len = src.read_payload_len()?;
            Ok(DynamicValue::CustomBytes(src.take(len)?.to_vec()))
        }
    }
}

/// Encode every declared field of `schema` in declaration order.
pub fn encode_schema(
    schema: &DynamicSchema,
    values: &[DynamicValue],
    out: &mut dyn StateSink,
) -> Result<(), StateError> {
    if schema.fields.len() != values.len() {
        return Err(StateError::SerdeEncode {
            field: "dynamic_schema",
            cause: format!(
                "expected {} field value(s), got {}",
                schema.fields.len(),
                values.len()
            ),
        });
    }
    let mut zero_width_budget = ZERO_WIDTH_ELEMENT_LIMIT;
    for (field, value) in schema.fields.iter().zip(values.iter()) {
        encode_value_bounded(&field.ty, value, out, &mut zero_width_budget)?;
    }
    Ok(())
}

/// Decode every declared field of `schema` in declaration order.
// hot-path-alloc-ok-fn: state restore is a cold lifecycle operation.
pub fn decode_schema(
    schema: &DynamicSchema,
    src: &mut StateCursor<'_>,
) -> Result<Vec<DynamicValue>, StateError> {
    let mut zero_width_budget = ZERO_WIDTH_ELEMENT_LIMIT;
    let mut values = Vec::with_capacity(schema.fields.len());
    for field in &schema.fields {
        values.push(decode_value_bounded(
            &field.ty,
            src,
            &mut zero_width_budget,
        )?);
    }
    Ok(values)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::VecSink;
    use ::cerulion_core::state::{
        CerulionState as DerivedCerulionState, VecSink as DerivedVecSink,
    };
    use std::collections::{BTreeMap, BTreeSet};

    #[derive(Debug, PartialEq, CerulionState)]
    struct ParityNode {
        flag: bool,
        count: i64,
        label: String,
        samples: Vec<f64>,
        fixed: [u16; 3],
        pair: (u32, String),
        tags: BTreeMap<u32, u8>,
        ids: BTreeSet<String>,
        maybe: Option<f32>,
        raw: Vec<u8>,
        #[cerulion(reconstruct)]
        handle: u64,
    }

    #[derive(CerulionState)]
    struct EmptyNode {}

    fn parity_schema() -> DynamicSchema {
        DynamicSchema {
            name: "ParityNode".into(),
            fields: vec![
                DynamicField {
                    name: "flag".into(),
                    ty: DynamicType::Bool,
                },
                DynamicField {
                    name: "count".into(),
                    ty: DynamicType::I64,
                },
                DynamicField {
                    name: "label".into(),
                    ty: DynamicType::String,
                },
                DynamicField {
                    name: "samples".into(),
                    ty: DynamicType::List {
                        element: Box::new(DynamicType::F64),
                    },
                },
                DynamicField {
                    name: "fixed".into(),
                    ty: DynamicType::Array {
                        element: Box::new(DynamicType::U16),
                        len: 3,
                    },
                },
                DynamicField {
                    name: "pair".into(),
                    ty: DynamicType::Tuple {
                        elements: vec![DynamicType::U32, DynamicType::String],
                    },
                },
                DynamicField {
                    name: "tags".into(),
                    ty: DynamicType::Map {
                        key: Box::new(DynamicType::U32),
                        value: Box::new(DynamicType::U8),
                    },
                },
                DynamicField {
                    name: "ids".into(),
                    ty: DynamicType::Set {
                        element: Box::new(DynamicType::String),
                    },
                },
                DynamicField {
                    name: "maybe".into(),
                    ty: DynamicType::Option {
                        inner: Box::new(DynamicType::F32),
                    },
                },
                DynamicField {
                    name: "raw".into(),
                    ty: DynamicType::Bytes,
                },
                DynamicField {
                    name: "handle".into(),
                    ty: DynamicType::Reconstruct,
                },
            ],
        }
    }

    #[test]
    fn dynamic_schema_matches_derived_rust_shape_and_bytes_exactly() {
        let schema = parity_schema();
        schema.validate().unwrap();
        assert_eq!(
            schema.state_shape(),
            <ParityNode as DerivedCerulionState>::STATE_SHAPE
        );

        let empty = DynamicSchema {
            name: "EmptyNode".into(),
            fields: vec![],
        };
        assert_eq!(
            empty.state_shape(),
            <EmptyNode as DerivedCerulionState>::STATE_SHAPE
        );

        let rust_value = ParityNode {
            flag: true,
            count: -42,
            label: "lidar".into(),
            samples: vec![1.5, -2.25],
            fixed: [10, 20, 30],
            pair: (7, "ok".into()),
            tags: BTreeMap::from([(1, 10), (5, 50), (9, 90)]),
            ids: BTreeSet::from(["alpha".into(), "beta".into()]),
            maybe: Some(3.25),
            raw: vec![0xDE, 0xAD, 0xBE, 0xEF],
            handle: 999,
        };
        let mut rust_sink = DerivedVecSink::new();
        DerivedCerulionState::cer_capture(&rust_value, &mut rust_sink).unwrap();

        // Pass map and set entries intentionally out of order to prove canonical sorting.
        let dyn_values = vec![
            DynamicValue::Bool(true),
            DynamicValue::I64(-42),
            DynamicValue::String("lidar".into()),
            DynamicValue::List(vec![DynamicValue::F64(1.5), DynamicValue::F64(-2.25)]),
            DynamicValue::Array(vec![
                DynamicValue::U16(10),
                DynamicValue::U16(20),
                DynamicValue::U16(30),
            ]),
            DynamicValue::Tuple(vec![
                DynamicValue::U32(7),
                DynamicValue::String("ok".into()),
            ]),
            DynamicValue::Map(vec![
                (DynamicValue::U32(9), DynamicValue::U8(90)),
                (DynamicValue::U32(1), DynamicValue::U8(10)),
                (DynamicValue::U32(5), DynamicValue::U8(50)),
            ]),
            DynamicValue::Set(vec![
                DynamicValue::String("beta".into()),
                DynamicValue::String("alpha".into()),
            ]),
            DynamicValue::Option(Some(Box::new(DynamicValue::F32(3.25)))),
            DynamicValue::Bytes(vec![0xDE, 0xAD, 0xBE, 0xEF]),
            DynamicValue::Reconstruct,
        ];
        let mut dyn_sink = VecSink::new();
        encode_schema(&schema, &dyn_values, &mut dyn_sink).unwrap();

        let rust_bytes = rust_sink.into_inner();
        let dyn_bytes = dyn_sink.into_inner();
        assert_eq!(dyn_bytes, rust_bytes);

        let mut cursor = StateCursor::new(&dyn_bytes);
        let decoded = decode_schema(&schema, &mut cursor).unwrap();
        cursor.finish().unwrap();
        assert_eq!(decoded[0], DynamicValue::Bool(true));
        assert_eq!(decoded[1], DynamicValue::I64(-42));
        assert_eq!(decoded[10], DynamicValue::Reconstruct);
        assert_eq!(
            decoded[6],
            DynamicValue::Map(vec![
                (DynamicValue::U32(1), DynamicValue::U8(10)),
                (DynamicValue::U32(5), DynamicValue::U8(50)),
                (DynamicValue::U32(9), DynamicValue::U8(90)),
            ])
        );
    }

    #[test]
    fn dynamic_decoder_refuses_corruption_duplicates_and_noncanonical_keys() {
        let bool_ty = DynamicType::Bool;
        assert_eq!(
            decode_value(&bool_ty, &mut StateCursor::new(&[2])),
            Err(StateError::InvalidBool { value: 2 })
        );

        let map_ty = DynamicType::Map {
            key: Box::new(DynamicType::U32),
            value: Box::new(DynamicType::U8),
        };
        let mut dup_blob = Vec::new();
        dup_blob.extend_from_slice(&2u32.to_le_bytes());
        dup_blob.extend_from_slice(&5u32.to_le_bytes());
        dup_blob.push(1);
        dup_blob.extend_from_slice(&5u32.to_le_bytes());
        dup_blob.push(2);
        assert_eq!(
            decode_value(&map_ty, &mut StateCursor::new(&dup_blob)),
            Err(StateError::DuplicateEntry {
                type_name: "BTreeMap"
            })
        );

        let bad_map = DynamicType::Map {
            key: Box::new(DynamicType::F64),
            value: Box::new(DynamicType::U8),
        };
        assert!(bad_map.validate().is_err());

        let nd_ty = DynamicType::NdArray {
            dtype: ScalarDtype::F32,
            shape: vec![2, 2],
        };
        let mut bytes = Vec::new();
        for f in [1.0f32, 2.0, 3.0, 4.0] {
            bytes.extend_from_slice(&f.to_le_bytes());
        }
        let mut sink = VecSink::new();
        encode_value(&nd_ty, &DynamicValue::NdArray(bytes.clone()), &mut sink).unwrap();
        let encoded = sink.into_inner();
        assert_eq!(encoded, bytes);
        let mut cursor = StateCursor::new(&encoded);
        assert_eq!(
            decode_value(&nd_ty, &mut cursor).unwrap(),
            DynamicValue::NdArray(bytes)
        );
        cursor.finish().unwrap();
    }

    #[test]
    fn decode_bounds_zero_width_fixed_arrays_and_sorts_maps_and_sets() {
        let zero_amp = DynamicType::List {
            element: Box::new(DynamicType::Array {
                element: Box::new(DynamicType::Tuple { elements: vec![] }),
                len: 10_000,
            }),
        };
        let blob = 1u32.to_le_bytes();
        let mut cursor = StateCursor::new(&blob);
        assert!(matches!(
            decode_value(&zero_amp, &mut cursor),
            Err(StateError::CountUnjustified { .. })
        ));

        let fixed_bytes = DynamicType::List {
            element: Box::new(DynamicType::Array {
                element: Box::new(DynamicType::U8),
                len: 3,
            }),
        };
        let items: Vec<DynamicValue> = (0u8..100)
            .map(|i| {
                DynamicValue::Array(vec![
                    DynamicValue::U8(i),
                    DynamicValue::U8(i.wrapping_add(1)),
                    DynamicValue::U8(i.wrapping_add(2)),
                ])
            })
            .collect();
        let mut sink = VecSink::new();
        encode_value(&fixed_bytes, &DynamicValue::List(items.clone()), &mut sink).unwrap();
        let encoded = sink.into_inner();
        let mut cursor = StateCursor::new(&encoded);
        assert_eq!(
            decode_value(&fixed_bytes, &mut cursor).unwrap(),
            DynamicValue::List(items)
        );

        let map_ty = DynamicType::Map {
            key: Box::new(DynamicType::String),
            value: Box::new(DynamicType::U8),
        };
        let mut unsorted_map = Vec::new();
        unsorted_map.extend_from_slice(&2u32.to_le_bytes());
        unsorted_map.extend_from_slice(&1u32.to_le_bytes());
        unsorted_map.extend_from_slice(b"z");
        unsorted_map.push(1);
        unsorted_map.extend_from_slice(&1u32.to_le_bytes());
        unsorted_map.extend_from_slice(b"a");
        unsorted_map.push(2);
        let mut cursor = StateCursor::new(&unsorted_map);
        assert_eq!(
            decode_value(&map_ty, &mut cursor).unwrap(),
            DynamicValue::Map(vec![
                (DynamicValue::String("a".into()), DynamicValue::U8(2)),
                (DynamicValue::String("z".into()), DynamicValue::U8(1)),
            ])
        );

        let set_ty = DynamicType::Set {
            element: Box::new(DynamicType::String),
        };
        let mut unsorted_set = Vec::new();
        unsorted_set.extend_from_slice(&2u32.to_le_bytes());
        unsorted_set.extend_from_slice(&1u32.to_le_bytes());
        unsorted_set.extend_from_slice(b"z");
        unsorted_set.extend_from_slice(&1u32.to_le_bytes());
        unsorted_set.extend_from_slice(b"a");
        let mut cursor = StateCursor::new(&unsorted_set);
        assert_eq!(
            decode_value(&set_ty, &mut cursor).unwrap(),
            DynamicValue::Set(vec![
                DynamicValue::String("a".into()),
                DynamicValue::String("z".into()),
            ])
        );

        let list_of_empty = DynamicType::List {
            element: Box::new(DynamicType::Array {
                element: Box::new(DynamicType::I64),
                len: 0,
            }),
        };
        let five_empty = DynamicValue::List(vec![DynamicValue::Array(vec![]); 5]);
        let mut sink = VecSink::new();
        encode_value(&list_of_empty, &five_empty, &mut sink).unwrap();
        let encoded = sink.into_inner();
        assert_eq!(encoded.len(), 4);
        let mut cursor = StateCursor::new(&encoded);
        assert_eq!(
            decode_value(&list_of_empty, &mut cursor).unwrap(),
            five_empty
        );

        let too_many_empty = DynamicValue::List(vec![
            DynamicValue::Array(vec![]);
            ZERO_WIDTH_ELEMENT_LIMIT + 1
        ]);
        let mut sink = VecSink::new();
        assert!(matches!(
            encode_value(&list_of_empty, &too_many_empty, &mut sink),
            Err(StateError::CountUnjustified { .. })
        ));
        let forged = ((ZERO_WIDTH_ELEMENT_LIMIT + 1) as u32).to_le_bytes();
        let mut cursor = StateCursor::new(&forged);
        assert!(matches!(
            decode_value(&list_of_empty, &mut cursor),
            Err(StateError::CountUnjustified { .. })
        ));
    }
}
