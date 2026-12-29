// SPDX-License-Identifier: AGPL-3.0-only
//! Runtime wire-layout computation.
//!
//! The generated `<Name>Shm` / `<Name>FixedSection` structs get their
//! layout from rustc's `#[repr(C)]` algorithm at compile time. The rmw
//! bridge (`rmw_cerulion`) has no generated structs — it discovers
//! message types at RUNTIME through rosidl's introspection typesupport
//! and must flatten C messages into the EXACT same byte layout, or
//! native Cerulion nodes and ROS 2 nodes on the same topic would
//! misread each other under a matching schema hash.
//!
//! [`LayoutResolver`] re-implements the `#[repr(C)]` layout algorithm
//! over the schema IR:
//!
//! - field offset = `align_up(cursor, align_of(field))`
//! - struct align = max field align (min 1)
//! - struct size  = `align_up(end_of_last_field, struct_align)`
//! - `bool` is stored as `u8` (size 1, align 1) — the SHM storage type
//! - `StringFixed(n)` is `[u8; n]` (align 1)
//! - `FixedArray<T, N>` is `N * size(T)` with `align(T)`
//! - resolved-fixed `Nested` fields embed the target's computed layout
//!   (size INCLUDES the target's own trailing padding, exactly like a
//!   `#[repr(C)]` struct field of that type)
//!
//! The equivalence `computed == rustc` is pinned by tests in
//! `crates/native_ros2_messages/tests/layout_equivalence_test.rs` using
//! `mem::offset_of!` / `size_of` against the real generated structs.
//!
//! # Determinism
//!
//! Pure function of the schema set — same input, same layout, every
//! run, both sides of the FFI boundary (Principle #7).

use super::nested_index::NestedIndex;
use super::resolve::resolve_fixed_nested;
use super::schema::{FieldType, MessageSchema};
use std::collections::BTreeMap;

/// Why a schema's wire layout could not be computed.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum LayoutError {
    /// No schema in the set has this qualified name.
    #[error("unknown schema '{0}'")]
    UnknownSchema(String),
    /// A field marked as an inlined fixed nested message names a target that
    /// does not bind in the set (a schema set whose stamps do not match
    /// its definitions).
    #[error("schema '{schema}': field '{field}' references '{target}', which does not resolve to one schema in the set")]
    UnresolvedNested {
        /// Qualified name of the schema holding the reference.
        schema: String,
        /// The referencing field.
        field: String,
        /// The reference as written (`pkg/Name` or a bare name).
        target: String,
    },
    /// The schema's fixed section (fixed nested targets inlined) does not
    /// fit in `usize`, so it has no layout.
    #[error("schema '{schema}': fixed section (after fixed-nested inlining) overflows usize at field '{field}'")]
    FixedSectionOverflow {
        /// Qualified name of the schema whose fixed section overflows.
        schema: String,
        /// The field at which the arithmetic overflowed.
        field: String,
    },
}

/// Layout of one fixed-section field.
///
/// Serializes (serde) as a plain struct so a language binding can read the
/// descriptor as JSON, see [`WireLayout::to_json`].
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FieldLayout {
    /// Field name (schema order is preserved in [`WireLayout::fixed_fields`]).
    pub name: String,
    /// Byte offset from the start of the fixed section.
    pub offset: usize,
    /// Size in bytes (for nested: the target's full padded size).
    pub size: usize,
    /// Alignment requirement.
    pub align: usize,
    /// The schema field type (resolution flags included).
    pub field_type: FieldType,
}

/// Complete wire layout for one schema:
///
/// ```text
/// [WireHeader (40 B)]
/// [fixed section  (fixed_size bytes, fields at fixed_fields[i].offset)]
/// [offset table   (8 × variable_fields.len() bytes)]
/// [variable payload …]
/// ```
///
/// Serializes (serde) as a plain struct; [`WireLayout::to_json`] is the
/// deterministic JSON descriptor a language binding consumes
/// (`cerulion_core::dynamic`).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WireLayout {
    /// Qualified schema name (`"pkg/Name"` or bare).
    pub qualified_name: String,
    /// The wire `schema_hash`: the layout-sensitive hash from
    /// [`MessageSchema::schema_hash`](crate::MessageSchema::schema_hash)
    /// (FNV-1a over qualified name + `wire_fixed_size` + each field's
    /// name/canonical type + recursively-folded nested target hashes).
    /// NOT a name-only hash — the layout delegates the canonical method so
    /// this value matches the generated type's `SCHEMA_HASH`.
    pub schema_hash: u64,
    /// Size of the fixed section in bytes (== `WIRE_FIXED_SIZE` of the
    /// generated type), including trailing padding. 0 for schemas whose
    /// fields are all variable.
    pub fixed_size: usize,
    /// Alignment of the fixed section (≤ 8 — the post-WireHeader payload
    /// pointer guarantee; see the static assert in codegen).
    pub fixed_align: usize,
    /// Fixed-section fields in declaration order with computed offsets.
    pub fixed_fields: Vec<FieldLayout>,
    /// Variable fields in declaration order — index i is offset table
    /// entry i. Carries the `FieldType` because the variable-payload
    /// ENCODING is element-type-dependent (cursor aligned to the
    /// element's ALIGNMENT before reserving, byte length = count ×
    /// element size) — names alone could not drive the rmw bridge's
    /// flattening.
    pub variable_fields: Vec<VariableFieldLayout>,
}

/// Layout info for one variable (offset-table) field.
///
/// Serializes (serde) as a plain struct, see [`WireLayout::to_json`].
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct VariableFieldLayout {
    /// Field name (matches the rosidl introspection member name).
    pub name: String,
    /// The schema field type — drives the payload encoding (element
    /// size/alignment for typed arrays, UTF-8 for strings, embedded
    /// encoding for unresolved nested).
    pub field_type: FieldType,
}

impl WireLayout {
    /// True when every field lives in the fixed section — the schema is
    /// a fixed (loanable, fully zero-copy) schema.
    pub fn is_fixed(&self) -> bool {
        self.variable_fields.is_empty()
    }

    /// Byte offset of the offset table from the start of the payload
    /// region (== fixed_size).
    pub fn offset_table_offset(&self) -> usize {
        self.fixed_size
    }

    /// Byte length of the offset table: one offset-table entry
    /// (`OFFSET_ENTRY_SIZE` = 8 bytes) per variable field.
    pub fn offset_table_bytes(&self) -> usize {
        crate::wire_primitives::OFFSET_ENTRY_SIZE * self.variable_fields.len()
    }

    /// True when no frame of this layout fits the wire: its prefix — the
    /// 40-byte header, the fixed section and the offset table, i.e.
    /// `WireHeader::SIZE + data_floor()` — exceeds the `u32` `total_size`
    /// ([`crate::wire_primitives::frame_prefix_exceeds_wire`], read off this
    /// layout's own fixed size and offset-table length so the two cannot be
    /// paired wrongly).
    pub fn frame_prefix_exceeds_wire(&self) -> bool {
        crate::wire_primitives::frame_prefix_exceeds_wire(
            self.fixed_size,
            self.variable_fields.len(),
        )
    }

    /// The DATA FLOOR: the payload-relative offset where variable-field
    /// bytes may begin — the first byte past the offset table. A variable
    /// entry whose offset lies below it aliases the fixed section or the
    /// table itself, so `off >= data_floor()` is the placement rule EVERY
    /// reader of the offset table enforces before trusting an entry: the
    /// `FrameWalker`'s frame audit and `rmw_cerulion`'s forged loaned take
    /// (which would otherwise hand a C++ `std::vector` header/table bytes as
    /// its elements). ONE definition, so the two gates cannot drift.
    /// This arithmetic is unchecked; dynamic entry points validate the layout
    /// before calling it.
    pub fn data_floor(&self) -> usize {
        self.offset_table_offset() + self.offset_table_bytes()
    }

    /// The layout as a compact JSON descriptor (`serde_json::to_string`).
    ///
    /// Deterministic: struct fields serialize in declaration order and the
    /// field vectors keep schema declaration order, so the same layout
    /// always renders the same string (pinned against a hand-written
    /// oracle in `dynamic::tests`). This is the descriptor a language
    /// binding reads to drive `cerulion_core::dynamic::FrameEncoder` /
    /// `cerulion_core::dynamic::FrameView` field access by name.
    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string(self)
    }
}

/// Computes [`WireLayout`]s for a resolved schema set.
pub struct LayoutResolver {
    schemas: Vec<MessageSchema>,
    /// Qualified name → index into `schemas` (the later definition of a
    /// qualified name wins this text lookup).
    by_qualified: BTreeMap<String, usize>,
    /// Identity `(package, name)` registry nested references bind through,
    /// the same one [`resolve_fixed_nested`] binds through.
    index: NestedIndex,
    /// Memoized per-schema `(size, align)` of the fixed REPRESENTATION
    /// (for fixed schemas: the whole struct; only valid when the schema
    /// is recursively fixed).
    size_align_memo: BTreeMap<usize, (usize, usize)>,
}

impl LayoutResolver {
    /// Build a resolver over `schemas`. Runs [`resolve_fixed_nested`]
    /// internally (idempotent if the caller already resolved) and
    /// returns its warnings alongside the resolver — callers must
    /// surface them loudly.
    pub fn new(mut schemas: Vec<MessageSchema>) -> (Self, Vec<String>) {
        let warnings = resolve_fixed_nested(&mut schemas);
        // Loudness is structural, not caller-discipline: emit every
        // warning here so dropping the returned Vec cannot silence the
        // inference (the loud-inference rule: a caller that drops
        // the Vec must not be able to silence it).
        for warning in &warnings {
            tracing::warn!(target: "cerulion_core::codegen::layout", warning = %warning, "schema layout resolution warning");
        }
        let mut by_qualified = BTreeMap::new();
        for (idx, schema) in schemas.iter().enumerate() {
            by_qualified.insert(schema.qualified_name(), idx);
        }
        let index = NestedIndex::from_schemas(&schemas);
        (
            Self {
                schemas,
                by_qualified,
                index,
                size_align_memo: BTreeMap::new(),
            },
            warnings,
        )
    }

    /// Compute the wire layout for the schema with this qualified name.
    /// Returns `None` for an unknown schema and for one whose layout cannot
    /// be computed (logged; [`Self::try_layout_of`] names the reason).
    pub fn layout_of(&mut self, qualified_name: &str) -> Option<WireLayout> {
        match self.try_layout_of(qualified_name) {
            Ok(layout) => Some(layout),
            Err(LayoutError::UnknownSchema(_)) => None,
            Err(error) => {
                tracing::warn!(target: "cerulion_core::codegen::layout", schema = %qualified_name, error = %error, "schema has no wire layout");
                None
            }
        }
    }

    /// Compute the wire layout for the schema with this qualified name, or
    /// say why it has none.
    pub fn try_layout_of(&mut self, qualified_name: &str) -> Result<WireLayout, LayoutError> {
        let idx = *self
            .by_qualified
            .get(qualified_name)
            .ok_or_else(|| LayoutError::UnknownSchema(qualified_name.to_string()))?;
        self.layout_of_idx(idx)
    }

    /// The schemas this resolver lays out, in input order (after its own
    /// resolution pass): index `i` here is index `i` of
    /// [`Self::layout_at`].
    #[doc(hidden)]
    pub fn schemas(&self) -> &[MessageSchema] {
        &self.schemas
    }

    /// The wire layout of the `idx`-th schema, by identity rather than by
    /// qualified text (two schemas can share the text, see [`NestedIndex`]).
    #[doc(hidden)]
    pub fn layout_at(&mut self, idx: usize) -> Result<WireLayout, LayoutError> {
        self.layout_of_idx(idx)
    }

    fn layout_of_idx(&mut self, idx: usize) -> Result<WireLayout, LayoutError> {
        let schema = self.schemas[idx].clone();
        let mut cursor = 0usize;
        let mut struct_align = 1usize;
        let mut fixed_fields = Vec::new();
        let mut variable_fields = Vec::new();

        for field in &schema.fields {
            if field.field_type.is_variable() {
                variable_fields.push(VariableFieldLayout {
                    name: field.name.clone(),
                    field_type: field.field_type.clone(),
                });
                continue;
            }
            let (size, align) = self.size_align_of(&field.field_type, &field.name, idx)?;
            let overflow = || LayoutError::FixedSectionOverflow {
                schema: schema.qualified_name(),
                field: field.name.clone(),
            };
            let offset = checked_align_up(cursor, align).ok_or_else(overflow)?;
            cursor = offset.checked_add(size).ok_or_else(overflow)?;
            struct_align = struct_align.max(align);
            fixed_fields.push(FieldLayout {
                name: field.name.clone(),
                offset,
                size,
                align,
                field_type: field.field_type.clone(),
            });
        }

        let fixed_size = if fixed_fields.is_empty() {
            // Matches the generated `_marker: [u8; 0]` ZST FixedSection.
            0
        } else {
            checked_align_up(cursor, struct_align).ok_or_else(|| {
                LayoutError::FixedSectionOverflow {
                    schema: schema.qualified_name(),
                    field: "<trailing padding>".to_string(),
                }
            })?
        };
        let fixed_align = if fixed_fields.is_empty() {
            1
        } else {
            struct_align
        };

        Ok(WireLayout {
            qualified_name: schema.qualified_name(),
            schema_hash: schema.schema_hash(),
            fixed_size,
            fixed_align,
            fixed_fields,
            variable_fields,
        })
    }

    /// `(size, align)` of one FIXED field type, mirroring the SHM storage
    /// types the generator emits.
    ///
    /// `parent_idx` provides the package context for resolving
    /// unqualified nested references (the resolver's own binding, so a
    /// `fixed: Some(_)` reference the resolver stamped binds the same
    /// target here). `field` names the field for the error.
    fn size_align_of(
        &mut self,
        ft: &FieldType,
        field: &str,
        parent_idx: usize,
    ) -> Result<(usize, usize), LayoutError> {
        Ok(match ft {
            FieldType::Bool | FieldType::I8 | FieldType::U8 => (1, 1),
            FieldType::I16 | FieldType::U16 => (2, 2),
            FieldType::I32 | FieldType::U32 | FieldType::F32 => (4, 4),
            FieldType::I64 | FieldType::U64 | FieldType::F64 => (8, 8),
            FieldType::StringFixed(n) => (*n, 1),
            FieldType::FixedArray {
                element_type,
                length,
            } => {
                let (elem_size, elem_align) =
                    self.size_align_of(element_type, field, parent_idx)?;
                // Element size includes the element's trailing padding, so
                // N × size matches Rust's array stride exactly. Checked:
                // a pathological length is a typed error, never a wrap into
                // a silently wrong layout and never a panic (a shadowed or
                // untrusted schema reaches here unvetted).
                let size = elem_size.checked_mul(*length).ok_or_else(|| {
                    LayoutError::FixedSectionOverflow {
                        schema: self.schemas[parent_idx].qualified_name(),
                        field: field.to_string(),
                    }
                })?;
                (size, elem_align)
            }
            FieldType::Nested {
                schema_name,
                package,
                fixed,
                ..
            } => {
                debug_assert!(
                    fixed.is_some(),
                    "size_align_of called on an unresolved nested reference — \
                     fixed-section emission gates on resolution"
                );
                let target_idx =
                    self.resolve_nested_idx(schema_name, package, field, parent_idx)?;
                self.fixed_struct_size_align(target_idx)?
            }
            // Variable types never reach here: layout_of_idx routes them
            // to the offset table before calling size_align_of.
            FieldType::String | FieldType::Bytes | FieldType::DynamicArray { .. } => {
                unreachable!("variable field types have no fixed-section layout")
            }
        })
    }

    /// `(size, align)` of a recursively-fixed schema's full `#[repr(C)]`
    /// struct, INCLUDING trailing padding — memoized.
    fn fixed_struct_size_align(&mut self, idx: usize) -> Result<(usize, usize), LayoutError> {
        if let Some(&cached) = self.size_align_memo.get(&idx) {
            return Ok(cached);
        }
        let layout = self.layout_of_idx(idx)?;
        let result = (layout.fixed_size, layout.fixed_align);
        self.size_align_memo.insert(idx, result);
        Ok(result)
    }

    /// Bind a fixed nested reference to its schema index. A `fixed: Some(_)`
    /// reference is minted (or CLEARED, on a lookup miss or a variable
    /// target) by the `resolve_fixed_nested` run inside
    /// [`LayoutResolver::new`], which binds through this same
    /// [`NestedIndex`] over this same owned set, so a miss here means the
    /// set's stamps disagree with its definitions: a typed error, never a
    /// panic.
    fn resolve_nested_idx(
        &self,
        schema_name: &str,
        package: &Option<String>,
        field: &str,
        parent_idx: usize,
    ) -> Result<usize, LayoutError> {
        self.nested_target_idx(schema_name, package, parent_idx)
            .ok_or_else(|| LayoutError::UnresolvedNested {
                schema: self.schemas[parent_idx].qualified_name(),
                field: field.to_string(),
                target: match package {
                    Some(pkg) => format!("{pkg}/{schema_name}"),
                    None => schema_name.to_string(),
                },
            })
    }

    /// The index of the schema the qualified-name text `qualified_name`
    /// names (the later definition of the text wins, as in
    /// [`Self::layout_of`]). The entry point for a reader that then walks
    /// nested references by identity with [`Self::nested_target_idx`].
    #[doc(hidden)]
    pub fn index_of(&self, qualified_name: &str) -> Option<usize> {
        self.by_qualified.get(qualified_name).copied()
    }

    /// The index of the schema a nested reference in the `parent_idx`-th
    /// schema binds to, by the binding the layouts use (see
    /// [`NestedIndex`]). `None` when the reference resolves to nothing.
    ///
    /// For a reader that walks a nested path by name (the capture-time
    /// `header.stamp` locator): it keeps the index and lays it out with
    /// [`Self::layout_at`], never going back through qualified text, so the
    /// type it reads is the type the writer embedded even when a second
    /// schema shares that text.
    #[doc(hidden)]
    pub fn nested_target_idx(
        &self,
        schema_name: &str,
        package: &Option<String>,
        parent_idx: usize,
    ) -> Option<usize> {
        let parent_package = self.schemas[parent_idx].package.as_deref();
        self.index
            .bind(package.as_deref(), schema_name, parent_package)
            .ok()
            .map(|bound| bound.idx)
    }
}

/// Round `value` up to the power-of-two `align`, `None` on overflow.
#[inline]
fn checked_align_up(value: usize, align: usize) -> Option<usize> {
    debug_assert!(align.is_power_of_two(), "alignment must be a power of two");
    Some(value.checked_add(align - 1)? & !(align - 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::FieldDef;

    fn f64_field(name: &str) -> FieldDef {
        FieldDef::new(name, FieldType::F64)
    }

    /// Wire hash of the schema named `qname` after resolving
    /// `schemas` (mirrors `LayoutResolver::new`'s internal
    /// [`resolve_fixed_nested`] run). A [`WireLayout`] delegates this
    /// hash, so the layout's `schema_hash` equals it. Pinned
    /// recipe-agnostically: the hash is layout + qualified name + nested
    /// fold, NOT a name-only `fnv1a` literal.
    fn resolved_hash(mut schemas: Vec<MessageSchema>, qname: &str) -> u64 {
        crate::resolve_fixed_nested(&mut schemas);
        schemas
            .iter()
            .find(|m| m.qualified_name() == qname)
            .expect("schema present in set")
            .schema_hash()
    }

    fn schema_set() -> Vec<MessageSchema> {
        let mut point = MessageSchema::new_in_package("Point", "geometry_msgs");
        for f in ["x", "y", "z"] {
            point.add_field(f64_field(f));
        }
        let mut quat = MessageSchema::new_in_package("Quaternion", "geometry_msgs");
        for f in ["x", "y", "z", "w"] {
            quat.add_field(f64_field(f));
        }
        let mut pose = MessageSchema::new_in_package("Pose", "geometry_msgs");
        pose.add_field(FieldDef::new(
            "position",
            FieldType::Nested {
                schema_name: "Point".into(),
                package: None,
                fixed: None,
                target_hash: None,
            },
        ));
        pose.add_field(FieldDef::new(
            "orientation",
            FieldType::Nested {
                schema_name: "Quaternion".into(),
                package: None,
                fixed: None,
                target_hash: None,
            },
        ));
        vec![point, quat, pose]
    }

    #[test]
    fn pose_layout_matches_repr_c() {
        let (mut resolver, warnings) = LayoutResolver::new(schema_set());
        assert!(warnings.is_empty(), "{warnings:?}");

        let layout = resolver.layout_of("geometry_msgs/Pose").expect("pose");
        assert!(layout.is_fixed());
        assert_eq!(layout.fixed_size, 56); // 24 (Point) + 32 (Quaternion)
        assert_eq!(layout.fixed_align, 8);
        assert_eq!(layout.fixed_fields.len(), 2);
        assert_eq!(layout.fixed_fields[0].offset, 0);
        assert_eq!(layout.fixed_fields[0].size, 24);
        assert_eq!(layout.fixed_fields[1].offset, 24);
        assert_eq!(layout.fixed_fields[1].size, 32);
        assert_eq!(
            layout.schema_hash,
            resolved_hash(schema_set(), "geometry_msgs/Pose")
        );
    }

    #[test]
    fn padding_between_mixed_alignment_fields() {
        // { u8 a; u32 b; u8 c; } → a@0, pad 3, b@4, c@8, size 12 (align 4).
        let mut s = MessageSchema::new_in_package("Mixed", "test_msgs");
        s.add_field(FieldDef::new("a", FieldType::U8));
        s.add_field(FieldDef::new("b", FieldType::U32));
        s.add_field(FieldDef::new("c", FieldType::U8));

        let (mut resolver, _) = LayoutResolver::new(vec![s]);
        let layout = resolver.layout_of("test_msgs/Mixed").expect("mixed");
        assert_eq!(
            layout
                .fixed_fields
                .iter()
                .map(|f| f.offset)
                .collect::<Vec<_>>(),
            vec![0, 4, 8]
        );
        assert_eq!(layout.fixed_size, 12);
        assert_eq!(layout.fixed_align, 4);
    }

    #[test]
    fn variable_fields_skip_fixed_section_in_declaration_order() {
        // Image-like: { u32 height; u32 width; string encoding; u8
        // is_bigendian; u32 step; bytes data } → fixed {height@0,
        // width@4, is_bigendian@8, step@12} size 16; variable
        // [encoding, data].
        let mut s = MessageSchema::new_in_package("Img", "test_msgs");
        s.add_field(FieldDef::new("height", FieldType::U32));
        s.add_field(FieldDef::new("width", FieldType::U32));
        s.add_field(FieldDef::new("encoding", FieldType::String));
        s.add_field(FieldDef::new("is_bigendian", FieldType::U8));
        s.add_field(FieldDef::new("step", FieldType::U32));
        s.add_field(FieldDef::new("data", FieldType::Bytes));

        let (mut resolver, _) = LayoutResolver::new(vec![s]);
        let layout = resolver.layout_of("test_msgs/Img").expect("img");
        assert!(!layout.is_fixed());
        assert_eq!(
            layout
                .variable_fields
                .iter()
                .map(|f| f.name.as_str())
                .collect::<Vec<_>>(),
            vec!["encoding", "data"]
        );
        // The element type rides along — the rmw bridge needs it to
        // encode the variable payload.
        assert_eq!(layout.variable_fields[1].field_type, FieldType::Bytes);
        assert_eq!(
            layout
                .fixed_fields
                .iter()
                .map(|f| (f.name.as_str(), f.offset))
                .collect::<Vec<_>>(),
            vec![
                ("height", 0),
                ("width", 4),
                ("is_bigendian", 8),
                ("step", 12)
            ]
        );
        assert_eq!(layout.fixed_size, 16);
        assert_eq!(layout.offset_table_offset(), 16);
        assert_eq!(layout.offset_table_bytes(), 16);
    }

    #[test]
    fn all_variable_schema_has_zst_fixed_section() {
        let mut s = MessageSchema::new_in_package("AllVar", "test_msgs");
        s.add_field(FieldDef::new("a", FieldType::String));
        s.add_field(FieldDef::new("b", FieldType::Bytes));

        let (mut resolver, _) = LayoutResolver::new(vec![s]);
        let layout = resolver.layout_of("test_msgs/AllVar").expect("allvar");
        assert_eq!(layout.fixed_size, 0);
        assert_eq!(layout.fixed_align, 1);
        assert!(layout.fixed_fields.is_empty());
    }

    #[test]
    fn bool_and_fixed_arrays_use_shm_storage_sizes() {
        // { bool flag; u8[16] id; f64[4] vals } → flag@0 (u8), id@1,
        // pad to 24? id ends at 17; vals align 8 → @24; size 56.
        let mut s = MessageSchema::new_in_package("Arr", "test_msgs");
        s.add_field(FieldDef::new("flag", FieldType::Bool));
        s.add_field(FieldDef::new(
            "id",
            FieldType::FixedArray {
                element_type: Box::new(FieldType::U8),
                length: 16,
            },
        ));
        s.add_field(FieldDef::new(
            "vals",
            FieldType::FixedArray {
                element_type: Box::new(FieldType::F64),
                length: 4,
            },
        ));

        let (mut resolver, _) = LayoutResolver::new(vec![s]);
        let layout = resolver.layout_of("test_msgs/Arr").expect("arr");
        assert_eq!(layout.fixed_fields[0].offset, 0);
        assert_eq!(layout.fixed_fields[0].size, 1); // bool as u8
        assert_eq!(layout.fixed_fields[1].offset, 1);
        assert_eq!(layout.fixed_fields[1].size, 16);
        assert_eq!(layout.fixed_fields[2].offset, 24); // aligned to 8
        assert_eq!(layout.fixed_fields[2].size, 32);
        assert_eq!(layout.fixed_size, 56);
    }

    /// Array-of-fixed-nested stride: `[Point; 4]` = 4 × 24 (the element
    /// size INCLUDES its trailing padding, matching Rust array stride).
    #[test]
    fn fixed_array_of_nested_uses_padded_stride() {
        let mut s = MessageSchema::new_in_package("Corners", "test_msgs");
        s.add_field(FieldDef::new(
            "corners",
            FieldType::FixedArray {
                element_type: Box::new(FieldType::Nested {
                    schema_name: "Point".into(),
                    package: Some("geometry_msgs".into()),
                    fixed: None,
                    target_hash: None,
                }),
                length: 4,
            },
        ));
        s.add_field(FieldDef::new("tag", FieldType::U8));

        let mut set = schema_set();
        set.push(s);
        let (mut resolver, warnings) = LayoutResolver::new(set);
        assert!(warnings.is_empty(), "{warnings:?}");

        let layout = resolver.layout_of("test_msgs/Corners").expect("corners");
        assert!(layout.is_fixed());
        assert_eq!(layout.fixed_fields[0].offset, 0);
        assert_eq!(layout.fixed_fields[0].size, 96); // 4 × 24
        assert_eq!(layout.fixed_fields[0].align, 8);
        assert_eq!(layout.fixed_fields[1].offset, 96); // tag right after
        assert_eq!(layout.fixed_size, 104); // padded to align 8
    }

    /// Package-less (workspace YAML) schemas: bare qualified names, bare
    /// nested resolution, bare-name hashing.
    #[test]
    fn bare_schemas_lay_out_with_bare_names() {
        let mut inner = MessageSchema::new("Inner");
        inner.add_field(FieldDef::new("v", FieldType::F64));
        let mut outer = MessageSchema::new("Outer");
        outer.add_field(FieldDef::new(
            "inner",
            FieldType::Nested {
                schema_name: "Inner".into(),
                package: None,
                fixed: None,
                target_hash: None,
            },
        ));
        outer.add_field(FieldDef::new("flag", FieldType::Bool));

        let schemas = vec![inner, outer];
        let (mut resolver, warnings) = LayoutResolver::new(schemas.clone());
        assert!(warnings.is_empty(), "{warnings:?}");

        let layout = resolver.layout_of("Outer").expect("outer");
        assert_eq!(layout.qualified_name, "Outer");
        assert_eq!(layout.schema_hash, resolved_hash(schemas, "Outer"));
        assert!(layout.is_fixed());
        assert_eq!(layout.fixed_fields[0].offset, 0);
        assert_eq!(layout.fixed_fields[0].size, 8);
        assert_eq!(layout.fixed_fields[1].offset, 8); // bool-as-u8
        assert_eq!(layout.fixed_size, 16); // padded to align 8
    }

    #[test]
    fn unknown_schema_returns_none() {
        let (mut resolver, _) = LayoutResolver::new(schema_set());
        assert!(resolver.layout_of("nope/Nope").is_none());
        assert_eq!(
            resolver.try_layout_of("nope/Nope"),
            Err(LayoutError::UnknownSchema("nope/Nope".to_string()))
        );
    }

    /// A schema set whose fixed stamp names a target that does not bind
    /// (here injected after resolution, the only way the owned set can
    /// disagree with its stamps) is a typed error and no layout, never a
    /// panic.
    #[test]
    fn an_unbindable_fixed_stamp_is_a_typed_error_not_a_panic() {
        let (mut resolver, _) = LayoutResolver::new(schema_set());
        let pose = resolver
            .schemas
            .iter_mut()
            .find(|s| s.name == "Pose")
            .expect("pose");
        let FieldType::Nested { fixed, .. } = &pose.fields[0].field_type else {
            panic!("position is nested");
        };
        let stamp = *fixed;
        assert!(stamp.is_some(), "Point was stamped fixed");
        pose.fields[0].field_type = FieldType::Nested {
            schema_name: "Ghost".into(),
            package: Some("nope".into()),
            fixed: stamp,
            target_hash: None,
        };
        assert_eq!(
            resolver.try_layout_of("geometry_msgs/Pose"),
            Err(LayoutError::UnresolvedNested {
                schema: "geometry_msgs/Pose".to_string(),
                field: "position".to_string(),
                target: "nope/Ghost".to_string(),
            })
        );
        assert!(resolver.layout_of("geometry_msgs/Pose").is_none());
        // The rest of the set still lays out.
        assert_eq!(
            resolver
                .layout_of("geometry_msgs/Point")
                .expect("point")
                .fixed_size,
            24
        );
    }

    /// Enables every callsite and records nothing.
    ///
    /// See the comment in `moved_codegen_diagnostics_keep_the_core_tracing_targets`.
    fn arm_tracing_capture() {
        struct GlobalFloor;
        impl tracing::Subscriber for GlobalFloor {
            fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
                true
            }
            fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
                tracing::span::Id::from_u64(1)
            }
            fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
            fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
            fn event(&self, _: &tracing::Event<'_>) {}
            fn enter(&self, _: &tracing::span::Id) {}
            fn exit(&self, _: &tracing::span::Id) {}
        }
        static ARMED: std::sync::Once = std::sync::Once::new();
        ARMED.call_once(|| {
            let _ = tracing::subscriber::set_global_default(GlobalFloor);
        });
        tracing::callsite::rebuild_interest_cache();
    }

    #[test]
    fn moved_codegen_diagnostics_keep_the_core_tracing_targets() {
        #[derive(Clone, Default)]
        struct Capture(std::sync::Arc<std::sync::Mutex<Vec<(String, tracing::Level, String)>>>);
        struct Message(String);
        impl tracing::field::Visit for Message {
            fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
                if field.name() == "message" {
                    self.0 = format!("{value:?}");
                }
            }
        }
        impl tracing::Subscriber for Capture {
            fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
                true
            }
            fn register_callsite(
                &self,
                _: &'static tracing::Metadata<'static>,
            ) -> tracing::subscriber::Interest {
                tracing::subscriber::Interest::always()
            }
            fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
                tracing::span::Id::from_u64(1)
            }
            fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
            fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
            fn event(&self, event: &tracing::Event<'_>) {
                let mut message = Message(String::new());
                event.record(&mut message);
                let meta = event.metadata();
                self.0
                    .lock()
                    .unwrap()
                    .push((meta.target().to_string(), *meta.level(), message.0));
            }
            fn enter(&self, _: &tracing::span::Id) {}
            fn exit(&self, _: &tracing::span::Id) {}
        }

        // A sibling test can hit the same warn callsite on a thread with no
        // subscriber. With one registered dispatcher, tracing-core caches that
        // thread's Interest::never, and this capture then misses the event.
        // A process-wide subscriber that enables events keeps the cache from
        // recording never. The rebuild repairs a callsite poisoned before this
        // subscriber was installed. The thread-local capture still records.
        arm_tracing_capture();

        let capture = Capture::default();
        tracing::subscriber::with_default(capture.clone(), || {
            let mut set = schema_set();
            set.push(set[0].clone());
            let (mut resolver, warnings) = LayoutResolver::new(set);
            assert!(!warnings.is_empty());

            let pose = resolver
                .schemas
                .iter_mut()
                .find(|s| s.name == "Pose")
                .expect("pose");
            let FieldType::Nested { fixed, .. } = &pose.fields[0].field_type else {
                panic!("position is nested");
            };
            pose.fields[0].field_type = FieldType::Nested {
                schema_name: "Ghost".into(),
                package: Some("nope".into()),
                fixed: *fixed,
                target_hash: None,
            };
            assert!(resolver.layout_of("geometry_msgs/Pose").is_none());

            let missing = std::env::temp_dir().join(format!(
                "cerulion-codegen-missing-schemas-{}",
                std::process::id()
            ));
            crate::workspace_schemas::load_workspace_dir(&missing)
                .expect("missing schemas directory");
        });

        let events = capture.0.lock().unwrap();
        let actual: Vec<(&str, &str, &str)> = events
            .iter()
            .map(|(target, level, message)| (target.as_str(), level.as_str(), message.as_str()))
            .collect();
        let mut expected = vec![
            (
                "cerulion_core::codegen::layout",
                "WARN",
                "schema layout resolution warning",
            ),
            (
                "cerulion_core::codegen::layout",
                "WARN",
                "schema has no wire layout",
            ),
        ];
        if tracing::Level::DEBUG <= tracing::level_filters::STATIC_MAX_LEVEL {
            expected.push((
                "cerulion_core::dynamic::schema_set",
                "DEBUG",
                "no schemas/ directory",
            ));
        }
        assert_eq!(actual, expected);
    }
}
