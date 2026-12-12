//! Declared Python node state: the baked host spec, the Rust-owned checkpoint
//! image and the strict conversion between Python plain values and the
//! canonical [`DynamicValue`] codec in `cerulion_core::state::dynamic`.
//!
//! The image is refreshed under the GIL when a callback returns, so a
//! Flashback capture copies it without entering CPython.
use cerulion_core::state::dynamic::{
    decode_schema, encode_schema, encode_value, DynamicField, DynamicSchema, DynamicType,
    DynamicValue,
};
use cerulion_core::state::{SinkFull, StateCursor, StateError, StateSink};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyFrozenSet, PyList, PySet, PyTuple};

/// The synthetic schema field the `capture_state` / `restore_state` hooks own.
const CUSTOM_FIELD: &str = "capture_state";

/// What the node library was built with: the state schema the cold
/// `state_shape` folds and the accumulate caps the stable metadata carries.
/// A library built without one (the three-argument `export_node!`) declares a
/// stateless node with no accumulate input.
#[doc(hidden)]
#[derive(Debug, Clone, PartialEq)]
pub struct HostSpec {
    class_name: Option<String>,
    fields: Vec<DynamicField>,
    custom_state: bool,
    accumulate_caps: Vec<Option<usize>>,
    external: bool,
    schema: DynamicSchema,
}

impl HostSpec {
    /// Parse the baked `HOST_SPEC` bytes (or a Python `__cerulion_host_spec__()`
    /// document). Empty bytes are the stateless spec of a library built without
    /// one; `module` names its state shape then.
    // hot-path-alloc-ok-fn: the host spec is parsed once per library and once per init.
    pub fn parse(bytes: &[u8], module: &str) -> Result<Self, String> {
        let bytes = bytes.strip_suffix(&[0]).unwrap_or(bytes);
        if bytes.is_empty() {
            return Self::build(None, Vec::new(), false, Vec::new(), false, module);
        }
        let document: serde_json::Value =
            serde_json::from_slice(bytes).map_err(|error| format!("invalid host spec: {error}"))?;
        let object = document
            .as_object()
            .ok_or("invalid host spec: not a JSON object")?;
        if let Some(key) = object.keys().find(|key| {
            !matches!(
                key.as_str(),
                "class_name" | "state_fields" | "custom_state" | "accumulate_caps" | "external"
            )
        }) {
            return Err(format!("invalid host spec: unknown key {key:?}"));
        }
        let class_name = match object.get("class_name") {
            None => None,
            Some(value) => Some(
                value
                    .as_str()
                    .ok_or("invalid host spec: class_name is not a string")?
                    .to_owned(),
            ),
        };
        let mut fields = Vec::new();
        if let Some(value) = object.get("state_fields") {
            for field in value
                .as_array()
                .ok_or("invalid host spec: state_fields is not an array")?
            {
                let entry = field
                    .as_object()
                    .ok_or("invalid host spec: a state field is not an object")?;
                if entry.len() != 2 {
                    return Err(
                        "invalid host spec: a state field takes exactly `name` and `type`".into(),
                    );
                }
                let name = entry
                    .get("name")
                    .and_then(serde_json::Value::as_str)
                    .ok_or("invalid host spec: a state field has no name")?;
                let ty: DynamicType =
                    serde_json::from_value(entry.get("type").cloned().ok_or_else(|| {
                        format!("invalid host spec: state field {name:?} has no type")
                    })?)
                    .map_err(|error| format!("invalid host spec: state field {name:?}: {error}"))?;
                if matches!(ty, DynamicType::CustomBytes) {
                    return Err(format!(
                        "invalid host spec: state field {name:?} declares the custom hook type"
                    ));
                }
                fields.push(DynamicField {
                    name: name.to_owned(),
                    ty,
                });
            }
        }
        let flag = |key: &str| -> Result<bool, String> {
            match object.get(key) {
                None => Ok(false),
                Some(value) => value
                    .as_bool()
                    .ok_or_else(|| format!("invalid host spec: {key} is not a bool")),
            }
        };
        let custom_state = flag("custom_state")?;
        let external = flag("external")?;
        let mut accumulate_caps = Vec::new();
        if let Some(value) = object.get("accumulate_caps") {
            for cap in value
                .as_array()
                .ok_or("invalid host spec: accumulate_caps is not an array")?
            {
                accumulate_caps.push(match cap {
                    serde_json::Value::Null => None,
                    cap => Some(
                        cap.as_u64()
                            .and_then(|cap| usize::try_from(cap).ok())
                            .ok_or("invalid host spec: an accumulate cap is not an integer")?,
                    ),
                });
            }
        }
        if class_name.is_none()
            && (!fields.is_empty()
                || custom_state
                || external
                || accumulate_caps.iter().any(Option::is_some))
        {
            return Err("invalid host spec: a stateful declaration has no class_name".into());
        }
        Self::build(
            class_name,
            fields,
            custom_state,
            accumulate_caps,
            external,
            module,
        )
    }

    // hot-path-alloc-ok-fn: the schema is built once per parsed host spec.
    fn build(
        class_name: Option<String>,
        fields: Vec<DynamicField>,
        custom_state: bool,
        accumulate_caps: Vec<Option<usize>>,
        external: bool,
        module: &str,
    ) -> Result<Self, String> {
        let mut schema_fields = fields.clone();
        if custom_state {
            if fields
                .iter()
                .any(|field| !matches!(field.ty, DynamicType::Reconstruct))
            {
                return Err(
                    "invalid host spec: custom state hooks cannot sit beside captured state fields"
                        .into(),
                );
            }
            schema_fields.push(DynamicField {
                name: CUSTOM_FIELD.into(),
                ty: DynamicType::CustomBytes,
            });
        }
        let schema = DynamicSchema {
            name: if schema_fields.is_empty() {
                module.to_owned()
            } else {
                class_name.clone().unwrap_or_else(|| module.to_owned())
            },
            fields: schema_fields,
        };
        schema
            .validate()
            .map_err(|error| format!("invalid host spec: {error}"))?;
        Ok(Self {
            class_name,
            fields,
            custom_state,
            accumulate_caps,
            external,
            schema,
        })
    }

    /// The canonical state shape a recorded anchor must match.
    pub fn state_shape(&self) -> u64 {
        self.schema.state_shape()
    }

    /// The declared schema, captured fields first to last.
    pub(crate) fn schema(&self) -> &DynamicSchema {
        &self.schema
    }

    /// Whether the node declares an external source.
    pub(crate) fn external(&self) -> bool {
        self.external
    }

    /// One accumulate cap per input, `None` for a plain input. A spec built
    /// without caps, or with a stale count, carries none: `create` refuses
    /// the stale count with its own diagnostic.
    // hot-path-alloc-ok-fn: stable metadata and init resolve caps once.
    pub fn accumulate_caps(&self, inputs: usize) -> Vec<Option<usize>> {
        if self.accumulate_caps.len() == inputs {
            self.accumulate_caps.clone()
        } else {
            vec![None; inputs]
        }
    }

    /// Host capabilities a library with this spec needs at create.
    pub fn required_capabilities(&self) -> u64 {
        if self.accumulate_caps.iter().any(Option::is_some) {
            cerulion_core::node_abi::capability::ACCUMULATE
        } else {
            0
        }
    }

    /// Refuse a Python declaration this library was not built from.
    // hot-path-alloc-ok-fn: init compares the declaration once.
    pub(crate) fn check_declaration(&self, declared: &Self, inputs: usize) -> Result<(), String> {
        let stateless = declared.fields.is_empty()
            && !declared.custom_state
            && !declared.external
            && declared.accumulate_caps.iter().all(Option::is_none);
        if self.class_name.is_none() {
            if stateless {
                return Ok(());
            }
            return Err(
                "node metadata is stale: the Python declaration has state fields, custom state \
                 hooks or accumulate inputs, and this library was built without a host spec \
                 (`export_node!` takes `host_spec:` from `__cerulion_host_spec__()`); run \
                 `cerulion node build`"
                    .into(),
            );
        }
        if self.accumulate_caps.len() != inputs {
            return Err(format!(
                "node metadata is stale: the host spec names {} accumulate cap(s) for {inputs} \
                 input(s); run `cerulion node build`",
                self.accumulate_caps.len()
            ));
        }
        let differs = |what: &str, compiled: String, current: String| {
            Err(format!(
                "node metadata is stale: compiled {what} {compiled}, declaration {current}; run \
                 `cerulion node build`"
            ))
        };
        if self.class_name != declared.class_name {
            return differs(
                "class_name",
                format!("{:?}", self.class_name),
                format!("{:?}", declared.class_name),
            );
        }
        if self.fields != declared.fields {
            return differs(
                "state_fields",
                format!("{:?}", self.fields),
                format!("{:?}", declared.fields),
            );
        }
        if self.custom_state != declared.custom_state {
            return differs(
                "custom_state",
                self.custom_state.to_string(),
                declared.custom_state.to_string(),
            );
        }
        if self.accumulate_caps != declared.accumulate_caps {
            return differs(
                "accumulate_caps",
                format!("{:?}", self.accumulate_caps),
                format!("{:?}", declared.accumulate_caps),
            );
        }
        if self.external != declared.external {
            return differs(
                "external",
                self.external.to_string(),
                declared.external.to_string(),
            );
        }
        Ok(())
    }
}

pub(crate) struct BufferSink<'a>(pub(crate) &'a mut Vec<u8>);

impl StateSink for BufferSink<'_> {
    fn write(&mut self, bytes: &[u8]) -> Result<(), SinkFull> {
        // hot-path-alloc-ok: the checkpoint buffer keeps its capacity across callbacks.
        self.0.extend_from_slice(bytes);
        Ok(())
    }
}

/// The node's captured user-state bytes as of its last callback, and why a
/// capture must be refused when the live state no longer matches them.
#[derive(Default)]
pub(crate) struct CheckpointImage {
    bytes: Vec<u8>,
    scratch: Vec<u8>,
    refusal: Option<String>,
    /// The Python runtime's own refusal: a changed param, or an attribute
    /// outside the declared state that changed after init.
    declared_refusal: Option<String>,
}

impl CheckpointImage {
    /// The canonical user-state bytes a capture streams.
    pub(crate) fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// Why a capture is refused now, if it is.
    pub(crate) fn refusal(&self) -> Option<&str> {
        self.declared_refusal.as_deref().or(self.refusal.as_deref())
    }

    /// Encode `values` (the captured fields in order) and `custom` (the hook
    /// bytes) into the image, and adopt the runtime's `declared_refusal`. On
    /// failure the image keeps its previous bytes and refuses every capture
    /// until a later refresh succeeds.
    // hot-path-alloc-ok-fn: Python state values cross as heap values by nature.
    pub(crate) fn refresh(
        &mut self,
        schema: &DynamicSchema,
        values: &Bound<'_, PyList>,
        custom: Option<&Bound<'_, PyAny>>,
        declared_refusal: Option<String>,
    ) -> Result<(), String> {
        self.declared_refusal = declared_refusal;
        self.scratch.clear();
        let result = encode_into(schema, values, custom, &mut self.scratch);
        match &result {
            Ok(()) => {
                std::mem::swap(&mut self.bytes, &mut self.scratch);
                self.refusal = None;
            }
            Err(error) => {
                self.refusal = Some(format!(
                    "the node's last state checkpoint failed, so its live state has no capture: \
                     {error}"
                ));
            }
        }
        result
    }

    /// Mark the image stale after a callback whose state could not be read.
    pub(crate) fn invalidate(&mut self, reason: &str) {
        self.refusal = Some(format!(
            "the node's last state checkpoint failed, so its live state has no capture: {reason}"
        ));
    }

    /// Refuse every capture for `reason`, verbatim; a restore does not lift it.
    pub(crate) fn refuse(&mut self, reason: &str) {
        if self.declared_refusal.as_deref() != Some(reason) {
            self.declared_refusal = Some(reason.to_owned());
        }
    }

    /// Adopt restored canonical user-state bytes as the image.
    // hot-path-alloc-ok-fn: restore is a cold lifecycle operation.
    pub(crate) fn adopt(&mut self, bytes: &[u8]) {
        self.bytes.clear();
        self.bytes.extend_from_slice(bytes);
        self.refusal = None;
    }
}

// hot-path-alloc-ok-fn: Python state values cross as heap values by nature.
fn encode_into(
    schema: &DynamicSchema,
    values: &Bound<'_, PyList>,
    custom: Option<&Bound<'_, PyAny>>,
    out: &mut Vec<u8>,
) -> Result<(), String> {
    let captured = schema
        .fields
        .iter()
        .filter(|field| {
            !matches!(
                field.ty,
                DynamicType::Reconstruct | DynamicType::CustomBytes
            )
        })
        .count();
    if values.len() != captured {
        return Err(format!(
            "the Python runtime returned {} state value(s) for {captured} captured field(s)",
            values.len()
        ));
    }
    let mut sink = BufferSink(out);
    let mut next = 0;
    for field in &schema.fields {
        let value = match field.ty {
            DynamicType::Reconstruct => continue,
            DynamicType::CustomBytes => {
                let custom = custom.ok_or_else(|| {
                    format!(
                        "state field '{}': capture_state() returned nothing",
                        field.name
                    )
                })?;
                to_dynamic(&field.ty, custom)
                    .map_err(|error| format!("state field '{}': {error}", field.name))?
            }
            _ => {
                let item = values
                    .get_item(next)
                    .map_err(|error| format!("state field '{}': {error}", field.name))?;
                next += 1;
                to_dynamic(&field.ty, &item)
                    .map_err(|error| format!("state field '{}': {error}", field.name))?
            }
        };
        encode_value(&field.ty, &value, &mut sink)
            .map_err(|error| format!("state field '{}': {error}", field.name))?;
    }
    Ok(())
}

pub(crate) struct StagedRestore {
    values: Vec<DynamicValue>,
}

impl StagedRestore {
    // hot-path-alloc-ok-fn: restore is a cold lifecycle operation.
    pub(crate) fn decode(
        schema: &DynamicSchema,
        cursor: &mut StateCursor<'_>,
    ) -> Result<Self, StateError> {
        let values = decode_schema(schema, cursor)?;
        Ok(Self { values })
    }

    // hot-path-alloc-ok-fn: restore is a cold lifecycle operation.
    pub(crate) fn encode_canonical(&self, schema: &DynamicSchema) -> Result<Vec<u8>, StateError> {
        let mut out = Vec::new();
        let mut sink = BufferSink(&mut out);
        encode_schema(schema, &self.values, &mut sink)?;
        Ok(out)
    }

    /// The Python plain values of the captured fields (in order) and the
    /// custom hook bytes, for `_Runtime.restore(values, custom)`.
    // hot-path-alloc-ok-fn: restore is a cold lifecycle operation.
    pub(crate) fn to_python<'py>(
        &self,
        py: Python<'py>,
        schema: &DynamicSchema,
    ) -> PyResult<(Bound<'py, PyList>, Option<Bound<'py, PyAny>>)> {
        let values = PyList::empty(py);
        let mut custom = None;
        for (field, value) in schema.fields.iter().zip(&self.values) {
            match field.ty {
                DynamicType::Reconstruct => {}
                DynamicType::CustomBytes => custom = Some(to_python(py, &field.ty, value)?),
                _ => values.append(to_python(py, &field.ty, value)?)?,
            }
        }
        Ok((values, custom))
    }
}

fn mismatch(ty: &DynamicType, value: &Bound<'_, PyAny>) -> PyErr {
    let kind = value
        .get_type()
        .name()
        .map(|name| name.to_string())
        .unwrap_or_else(|_| "<unknown>".into());
    pyo3::exceptions::PyTypeError::new_err(format!(
        "a {} value cannot hold a Python {kind}",
        type_label(ty)
    ))
}

fn type_label(ty: &DynamicType) -> &'static str {
    match ty {
        DynamicType::Bool => "bool",
        DynamicType::I8 => "i8",
        DynamicType::I16 => "i16",
        DynamicType::I32 => "i32",
        DynamicType::I64 => "i64",
        DynamicType::U8 => "u8",
        DynamicType::U16 => "u16",
        DynamicType::U32 => "u32",
        DynamicType::U64 => "u64",
        DynamicType::F32 => "f32",
        DynamicType::F64 => "f64",
        DynamicType::String => "str",
        DynamicType::Bytes => "bytes",
        DynamicType::List { .. } => "list",
        DynamicType::Array { .. } => "array",
        DynamicType::Tuple { .. } => "tuple",
        DynamicType::Map { .. } => "dict",
        DynamicType::Set { .. } => "set",
        DynamicType::Option { .. } => "optional",
        DynamicType::NdArray { .. } => "ndarray",
        DynamicType::Reconstruct => "reconstruct",
        DynamicType::CustomBytes => "capture_state",
    }
}

fn bytes_of(ty: &DynamicType, value: &Bound<'_, PyAny>) -> PyResult<Vec<u8>> {
    value
        .cast::<PyBytes>()
        .map(|bytes| bytes.as_bytes().to_vec())
        .map_err(|_| mismatch(ty, value))
}

/// Convert one Python plain value strictly by its declared type.
// hot-path-alloc-ok-fn: Python state values cross as heap values by nature.
fn to_dynamic(ty: &DynamicType, value: &Bound<'_, PyAny>) -> PyResult<DynamicValue> {
    let int = |value: &Bound<'_, PyAny>| -> PyResult<()> {
        if value.is_instance_of::<pyo3::types::PyBool>()
            || !value.is_instance_of::<pyo3::types::PyInt>()
        {
            return Err(mismatch(ty, value));
        }
        Ok(())
    };
    Ok(match ty {
        DynamicType::Bool => {
            if !value.is_instance_of::<pyo3::types::PyBool>() {
                return Err(mismatch(ty, value));
            }
            DynamicValue::Bool(value.extract()?)
        }
        DynamicType::I8 => {
            int(value)?;
            DynamicValue::I8(value.extract()?)
        }
        DynamicType::I16 => {
            int(value)?;
            DynamicValue::I16(value.extract()?)
        }
        DynamicType::I32 => {
            int(value)?;
            DynamicValue::I32(value.extract()?)
        }
        DynamicType::I64 => {
            int(value)?;
            DynamicValue::I64(value.extract()?)
        }
        DynamicType::U8 => {
            int(value)?;
            DynamicValue::U8(value.extract()?)
        }
        DynamicType::U16 => {
            int(value)?;
            DynamicValue::U16(value.extract()?)
        }
        DynamicType::U32 => {
            int(value)?;
            DynamicValue::U32(value.extract()?)
        }
        DynamicType::U64 => {
            int(value)?;
            DynamicValue::U64(value.extract()?)
        }
        DynamicType::F32 => {
            if !value.is_instance_of::<pyo3::types::PyFloat>() {
                return Err(mismatch(ty, value));
            }
            let wide: f64 = value.extract()?;
            let narrow = wide as f32;
            if f64::from(narrow).to_bits() != wide.to_bits() && !wide.is_nan() {
                return Err(pyo3::exceptions::PyValueError::new_err(format!(
                    "{wide:?} is not exactly representable as f32"
                )));
            }
            DynamicValue::F32(narrow)
        }
        DynamicType::F64 => {
            if !value.is_instance_of::<pyo3::types::PyFloat>() {
                return Err(mismatch(ty, value));
            }
            DynamicValue::F64(value.extract()?)
        }
        DynamicType::String => {
            if !value.is_instance_of::<pyo3::types::PyString>() {
                return Err(mismatch(ty, value));
            }
            DynamicValue::String(value.extract()?)
        }
        DynamicType::Bytes => DynamicValue::Bytes(bytes_of(ty, value)?),
        DynamicType::List { element } => {
            let list = value.cast::<PyList>().map_err(|_| mismatch(ty, value))?;
            let mut items = Vec::with_capacity(list.len());
            for item in list.iter() {
                items.push(to_dynamic(element, &item)?);
            }
            DynamicValue::List(items)
        }
        DynamicType::Array { element, len } => {
            let list = value.cast::<PyList>().map_err(|_| mismatch(ty, value))?;
            if list.len() != *len {
                return Err(pyo3::exceptions::PyValueError::new_err(format!(
                    "an array of {len} element(s) cannot hold {} element(s)",
                    list.len()
                )));
            }
            let mut items = Vec::with_capacity(*len);
            for item in list.iter() {
                items.push(to_dynamic(element, &item)?);
            }
            DynamicValue::Array(items)
        }
        DynamicType::Tuple { elements } => {
            let tuple = value.cast::<PyTuple>().map_err(|_| mismatch(ty, value))?;
            if tuple.len() != elements.len() {
                return Err(pyo3::exceptions::PyValueError::new_err(format!(
                    "a tuple of {} element(s) cannot hold {} element(s)",
                    elements.len(),
                    tuple.len()
                )));
            }
            let mut items = Vec::with_capacity(elements.len());
            for (element, item) in elements.iter().zip(tuple.iter()) {
                items.push(to_dynamic(element, &item)?);
            }
            DynamicValue::Tuple(items)
        }
        DynamicType::Map { key, value: inner } => {
            let dict = value.cast::<PyDict>().map_err(|_| mismatch(ty, value))?;
            let mut entries = Vec::with_capacity(dict.len());
            for (k, v) in dict.iter() {
                entries.push((to_dynamic(key, &k)?, to_dynamic(inner, &v)?));
            }
            DynamicValue::Map(entries)
        }
        DynamicType::Set { element } => {
            let mut items = Vec::new();
            if let Ok(set) = value.cast::<PySet>() {
                for item in set.iter() {
                    items.push(to_dynamic(element, &item)?);
                }
            } else if let Ok(set) = value.cast::<PyFrozenSet>() {
                for item in set.iter() {
                    items.push(to_dynamic(element, &item)?);
                }
            } else {
                return Err(mismatch(ty, value));
            }
            DynamicValue::Set(items)
        }
        DynamicType::Option { inner } => {
            if value.is_none() {
                DynamicValue::Option(None)
            } else {
                DynamicValue::Option(Some(Box::new(to_dynamic(inner, value)?)))
            }
        }
        DynamicType::NdArray { .. } => DynamicValue::NdArray(bytes_of(ty, value)?),
        DynamicType::CustomBytes => DynamicValue::CustomBytes(bytes_of(ty, value)?),
        DynamicType::Reconstruct => DynamicValue::Reconstruct,
    })
}

// hot-path-alloc-ok-fn: restore is a cold lifecycle operation.
fn to_python<'py>(
    py: Python<'py>,
    ty: &DynamicType,
    value: &DynamicValue,
) -> PyResult<Bound<'py, PyAny>> {
    Ok(match (ty, value) {
        (_, DynamicValue::Bool(v)) => v.into_pyobject(py)?.to_owned().into_any(),
        (_, DynamicValue::I8(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::I16(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::I32(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::I64(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::U8(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::U16(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::U32(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::U64(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::F32(v)) => f64::from(*v).into_pyobject(py)?.into_any(),
        (_, DynamicValue::F64(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::String(v)) => v.into_pyobject(py)?.into_any(),
        (_, DynamicValue::Bytes(v))
        | (_, DynamicValue::NdArray(v))
        | (_, DynamicValue::CustomBytes(v)) => PyBytes::new(py, v).into_any(),
        (DynamicType::List { element }, DynamicValue::List(items))
        | (DynamicType::Array { element, .. }, DynamicValue::Array(items)) => {
            let list = PyList::empty(py);
            for item in items {
                list.append(to_python(py, element, item)?)?;
            }
            list.into_any()
        }
        (DynamicType::Tuple { elements }, DynamicValue::Tuple(items)) => {
            let mut converted = Vec::with_capacity(items.len());
            for (element, item) in elements.iter().zip(items) {
                converted.push(to_python(py, element, item)?);
            }
            PyTuple::new(py, converted)?.into_any()
        }
        (DynamicType::Map { key, value: inner }, DynamicValue::Map(entries)) => {
            let dict = PyDict::new(py);
            for (k, v) in entries {
                dict.set_item(to_python(py, key, k)?, to_python(py, inner, v)?)?;
            }
            dict.into_any()
        }
        (DynamicType::Set { element }, DynamicValue::Set(items)) => {
            let list = PyList::empty(py);
            for item in items {
                list.append(to_python(py, element, item)?)?;
            }
            PySet::new(py, list.iter())?.into_any()
        }
        (DynamicType::Option { inner }, DynamicValue::Option(option)) => match option {
            None => py.None().into_bound(py),
            Some(item) => to_python(py, inner, item)?,
        },
        _ => {
            return Err(pyo3::exceptions::PyRuntimeError::new_err(
                "decoded state value does not match its declared type",
            ))
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const SPEC: &str = r#"{"class_name":"Stateful","state_fields":[{"name":"count","type":{"kind":"u32"}},{"name":"handle","type":{"kind":"reconstruct"}}],"custom_state":false,"accumulate_caps":[null,8],"external":false}"#;

    fn derived_shape() -> u64 {
        cerulion_core::state::StateShape::of("Stateful")
            .field(
                "count",
                <u32 as cerulion_core::state::CerulionState>::STATE_SHAPE,
            )
            .field(
                "handle",
                cerulion_core::state::StateShape::of("cerulion::reconstruct").finish(),
            )
            .finish()
    }

    #[test]
    fn a_baked_spec_folds_the_derived_shape_and_requires_accumulate() {
        let spec = HostSpec::parse(SPEC.as_bytes(), "node").unwrap();
        assert_eq!(spec.state_shape(), derived_shape());
        assert_eq!(spec.accumulate_caps(2), vec![None, Some(8)]);
        assert_eq!(spec.accumulate_caps(3), vec![None; 3]);
        assert_eq!(
            spec.required_capabilities(),
            cerulion_core::node_abi::capability::ACCUMULATE
        );
        let nul = [SPEC.as_bytes(), b"\0"].concat();
        assert_eq!(HostSpec::parse(&nul, "node").unwrap(), spec);
    }

    #[test]
    fn a_library_without_a_spec_is_stateless_and_shaped_by_its_module() {
        let legacy = HostSpec::parse(b"", "node").unwrap();
        assert_eq!(
            legacy.state_shape(),
            cerulion_core::state::StateShape::of("node").finish()
        );
        assert_ne!(legacy.state_shape(), 0);
        assert_eq!(legacy.required_capabilities(), 0);
        assert_eq!(legacy.accumulate_caps(2), vec![None, None]);
        let stateless = HostSpec::parse(
            br#"{"class_name":"Counter","state_fields":[],"custom_state":false,"accumulate_caps":[null],"external":false}"#,
            "node",
        )
        .unwrap();
        assert_eq!(stateless.state_shape(), legacy.state_shape());
        assert_eq!(legacy.check_declaration(&stateless, 1), Ok(()));
        let stateful = HostSpec::parse(SPEC.as_bytes(), "node").unwrap();
        assert!(legacy
            .check_declaration(&stateful, 2)
            .unwrap_err()
            .starts_with("node metadata is stale: the Python declaration has state fields"));
    }

    #[test]
    fn a_custom_hook_folds_one_py_custom_field_into_the_shape() {
        let spec = HostSpec::parse(
            br#"{"class_name":"Custom","state_fields":[{"name":"socket","type":{"kind":"reconstruct"}}],"custom_state":true,"accumulate_caps":[],"external":false}"#,
            "node",
        )
        .unwrap();
        let expected = cerulion_core::state::StateShape::of("Custom")
            .field(
                "socket",
                cerulion_core::state::StateShape::of("cerulion::reconstruct").finish(),
            )
            .field(
                "capture_state",
                cerulion_core::state::StateShape::of("cerulion::py_custom").finish(),
            )
            .finish();
        assert_eq!(spec.state_shape(), expected);
    }

    #[test]
    fn a_stale_declaration_names_the_first_differing_key() {
        let compiled = HostSpec::parse(SPEC.as_bytes(), "node").unwrap();
        let renamed = HostSpec::parse(SPEC.replace("count", "total").as_bytes(), "node").unwrap();
        assert!(compiled
            .check_declaration(&renamed, 2)
            .unwrap_err()
            .starts_with("node metadata is stale: compiled state_fields "));
        let recapped =
            HostSpec::parse(SPEC.replace("[null,8]", "[null,9]").as_bytes(), "node").unwrap();
        assert!(compiled
            .check_declaration(&recapped, 2)
            .unwrap_err()
            .starts_with("node metadata is stale: compiled accumulate_caps [None, Some(8)]"));
        assert!(compiled
            .check_declaration(&compiled, 3)
            .unwrap_err()
            .contains("names 2 accumulate cap(s) for 3 input(s)"));
        assert_eq!(compiled.check_declaration(&compiled, 2), Ok(()));
    }

    #[test]
    fn malformed_specs_are_refused_with_their_key() {
        for (bytes, message) in [
            (&b"{"[..], "invalid host spec: "),
            (b"[]", "invalid host spec: not a JSON object"),
            (br#"{"class_name":"A","bogus":1}"#, "unknown key \"bogus\""),
            (
                br#"{"class_name":"A","state_fields":[{"name":"x","type":{"kind":"float"}}]}"#,
                "state field \"x\"",
            ),
            (
                br#"{"class_name":"A","state_fields":[{"name":"x","type":{"kind":"u8"},"reconstruct":true}]}"#,
                "exactly `name` and `type`",
            ),
            (
                br#"{"class_name":"A","state_fields":[{"name":"x","type":{"kind":"map","key":{"kind":"f64"},"value":{"kind":"u8"}}}]}"#,
                "map key type has no canonical total order",
            ),
            (
                br#"{"class_name":"A","state_fields":[{"name":"x","type":{"kind":"u8"}},{"name":"x","type":{"kind":"u8"}}]}"#,
                "duplicate state field 'x'",
            ),
            (
                br#"{"class_name":"A","state_fields":[{"name":"x","type":{"kind":"u8"}}],"custom_state":true}"#,
                "custom state hooks cannot sit beside captured state fields",
            ),
            (
                br#"{"state_fields":[{"name":"x","type":{"kind":"u8"}}]}"#,
                "a stateful declaration has no class_name",
            ),
            (
                br#"{"class_name":"A","accumulate_caps":["8"]}"#,
                "an accumulate cap is not an integer",
            ),
        ] {
            let error = HostSpec::parse(bytes, "node").unwrap_err();
            assert!(error.contains(message), "{error}");
        }
    }

    #[test]
    fn a_failed_refresh_keeps_the_last_image_and_refuses_capture_until_the_next() {
        let mut image = CheckpointImage::default();
        image.adopt(&[1, 2, 3]);
        assert_eq!(image.refusal(), None);
        image.invalidate("ValueError: bad");
        assert_eq!(image.bytes(), &[1, 2, 3]);
        assert_eq!(
            image.refusal(),
            Some(
                "the node's last state checkpoint failed, so its live state has no capture: \
                 ValueError: bad"
            )
        );
        image.adopt(&[4]);
        assert_eq!((image.bytes(), image.refusal()), (&[4u8][..], None));
        image.refuse("no runtime checkpoint");
        image.adopt(&[5]);
        assert_eq!(image.refusal(), Some("no runtime checkpoint"));
    }
}
