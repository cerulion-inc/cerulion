// SPDX-License-Identifier: AGPL-3.0-only
//! [`SchemaSet`]: an owned, resolvable collection of message schemas.

use std::path::Path;

use super::schema_yaml::parse_yaml_schemas;
use super::DynamicError;
use crate::codegen::layout::WireLayout;
use crate::codegen::{composed_overflow_indices, FrameWalker, MessageSchema};

#[cfg(test)]
pub(super) use cerulion_codegen::workspace_schemas::drop_dependents;

/// An owned set of [`MessageSchema`]s plus the [`FrameWalker`] resolved over
/// them.
///
/// Every mutation (`add_*`) re-resolves the WHOLE set (nested references bind
/// across schemas, so a later addition can flip an earlier schema from
/// "variable" to "fixed" and change its hash) and returns the resolver's
/// warnings. Each warning is also logged at `warn` - an unresolved nested
/// reference silently degrades a schema to opaque bytes, which a binding
/// author must see.
///
/// Building is a cold path (allocates freely). Lookups (`layout`,
/// `layout_for_hash`, `schema_hash`) are `O(log n)` map lookups with no
/// allocation.
#[derive(Clone)]
pub struct SchemaSet {
    schemas: Vec<MessageSchema>,
    walker: FrameWalker,
}

impl std::fmt::Debug for SchemaSet {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SchemaSet")
            .field("schemas", &self.schemas.len())
            .finish_non_exhaustive()
    }
}

impl SchemaSet {
    /// Build a set from already-parsed schemas (e.g. the caller's own IR or
    /// `native_ros2_messages::BUILTIN_MSGS` parsed with [`parse_rosmsg`]).
    ///
    /// Returns the set and the resolution warnings (also logged). The IR is
    /// preflighted the same way the parse paths are: declared fixed sizes,
    /// composed fixed-nested sizes, and the resolved frame prefix must all fit
    /// the wire.
    pub fn from_schemas(schemas: Vec<MessageSchema>) -> Result<(Self, Vec<String>), DynamicError> {
        let (walker, warnings) = Self::build(&schemas)?;
        log_warnings(&warnings);
        Ok((Self { schemas, walker }, warnings))
    }

    /// Load a workspace the way the `cerulion` CLI does: every top-level
    /// `<workspace>/schemas/*.yaml` (sorted by path) as package-less YAML
    /// schemas, plus every `<workspace>/schemas/<pkg>/msg/*.msg` store
    /// file as a `pkg/Type` ROS 2 schema.
    ///
    /// A missing `schemas/` directory yields an empty set. An unreadable or
    /// unparseable FILE is skipped with a warning (returned and logged) so
    /// one bad file never sinks the rest - the CLI's contract. Returns
    /// `Err` when `<workspace>/schemas` exists but cannot be stat'ed or
    /// listed, or when a package `msg/` directory's metadata cannot be
    /// read (an `msg` path that is missing or a plain file is simply
    /// skipped).
    pub fn from_workspace_dir(workspace: &Path) -> Result<(Self, Vec<String>), DynamicError> {
        let (schemas, mut file_warnings, _res_warnings) =
            cerulion_codegen::load_workspace_dir(workspace).map_err(DynamicError::from)?;
        let (walker, warnings) = FrameWalker::new(schemas.clone());
        log_warnings(&file_warnings);
        log_warnings(&warnings);
        file_warnings.extend(warnings);
        Ok((Self { schemas, walker }, file_warnings))
    }

    /// Load a workspace on top of `builtins` (the vendored ROS 2 messages, as
    /// every front end resolves a node's ports): a workspace schema whose
    /// qualified name is a built-in's shadows that built-in.
    ///
    /// The same rule [`Self::from_workspace_dir`] applies when workspace YAML
    /// shadows a `.msg` store definition, for the same reason: the YAML twin is
    /// package-less (its name carries the slash), so the resolver's
    /// `(package, name)` key never binds to it, and a built-in parent would
    /// re-resolve the field as opaque bytes with a changed layout and hash.
    /// Every built-in that bound a shadowed definition goes with it,
    /// transitively, and the returned warnings (also logged) name each one.
    ///
    /// The workspace is parsed, never resolved on its own: the one resolution
    /// pass runs over built-ins and workspace together, so a workspace field
    /// of a built-in type binds to it and raises no `unknown schema` warning.
    pub fn from_workspace_with_builtins(
        workspace: &Path,
        builtins: Vec<MessageSchema>,
    ) -> Result<(Self, Vec<String>), DynamicError> {
        let (schemas, mut file_warnings, _res_warnings) =
            cerulion_codegen::load_workspace_with_builtins(workspace, builtins)
                .map_err(DynamicError::from)?;
        let (walker, warnings) = FrameWalker::new(schemas.clone());
        log_warnings(&file_warnings);
        log_warnings(&warnings);
        file_warnings.extend(warnings);
        Ok((Self { schemas, walker }, file_warnings))
    }

    /// Parse one workspace schema-YAML document (a `schemas:` mapping of
    /// `<Name>: { description: ..., fields: { "<type> <name>": ... } }`)
    /// and add every schema in it, re-resolving the set.
    ///
    /// Returns the resolution warnings (also logged). On `Err` the set is
    /// unchanged.
    pub fn add_yaml_str(&mut self, yaml: &str) -> Result<Vec<String>, DynamicError> {
        let parsed = parse_yaml_checked(yaml)?;
        let mut candidate = self.schemas.clone();
        candidate.extend(parsed);
        let (walker, warnings) = Self::build(&candidate)?;
        self.schemas = candidate;
        self.walker = walker;
        log_warnings(&warnings);
        Ok(warnings)
    }

    /// Parse one ROS 2 `.msg` text as `package/name` (or bare `name` when
    /// `package` is `None`) and add it, re-resolving the set.
    ///
    /// Returns the resolution warnings (also logged). On `Err` the set is
    /// unchanged.
    pub fn add_rosmsg_str(
        &mut self,
        text: &str,
        name: &str,
        package: Option<&str>,
    ) -> Result<Vec<String>, DynamicError> {
        let schema = parse_rosmsg(text, name, package)?;
        let mut candidate = self.schemas.clone();
        candidate.push(schema);
        let (walker, warnings) = Self::build(&candidate)?;
        self.schemas = candidate;
        self.walker = walker;
        log_warnings(&warnings);
        Ok(warnings)
    }

    /// The schemas in insertion order (unresolved IR, exactly as added).
    pub fn schemas(&self) -> &[MessageSchema] {
        &self.schemas
    }

    /// The walker resolved over the current set.
    pub fn walker(&self) -> &FrameWalker {
        &self.walker
    }

    /// The layout of the schema with this qualified name (`pkg/Type` or
    /// bare `Type`), if present.
    pub fn layout(&self, qualified_name: &str) -> Option<&WireLayout> {
        self.walker.layout_for_name(qualified_name)
    }

    /// The layout of the schema whose wire `schema_hash` is `hash`, if any.
    pub fn layout_for_hash(&self, hash: u64) -> Option<&WireLayout> {
        self.walker.layout_for_hash(hash)
    }

    /// The wire `schema_hash` of the schema with this qualified name, if
    /// present.
    pub fn schema_hash(&self, qualified_name: &str) -> Option<u64> {
        self.walker.schema_hash_for(qualified_name)
    }

    /// Return the metadata emitted for this schema by generated wire types.
    ///
    /// The final value is the wire-header-plus-fixed-body size for fixed
    /// schemas, and otherwise carries the same slice ceiling selected by
    /// codegen for the qualified name.
    pub fn output_meta(&self, qualified_name: &str) -> Option<(u64, usize, Option<u32>)> {
        let layout = self.layout(qualified_name)?;
        let max_slice_len_default = if layout.variable_fields.is_empty() {
            Some((crate::wire::WireHeader::SIZE + layout.fixed_size) as u32)
        } else {
            Some(crate::codegen::slice_ceiling_for_type(qualified_name).get())
        };
        Some((layout.schema_hash, layout.fixed_size, max_slice_len_default))
    }

    /// The qualified name the walker decodes `hash` as, if any.
    pub fn schema_name_for_hash(&self, hash: u64) -> Option<&str> {
        self.walker.schema_name_for_hash(hash)
    }

    fn build(schemas: &[MessageSchema]) -> Result<(FrameWalker, Vec<String>), DynamicError> {
        for schema in schemas {
            if let Err(detail) = schema.checked_wire_fixed_size() {
                return Err(DynamicError::SchemaNotWireRepresentable {
                    schema: schema.qualified_name(),
                    detail,
                });
            }
        }
        let bad = composed_overflow_indices(schemas);
        if let Some(&i) = bad.first() {
            return Err(DynamicError::SchemaNotWireRepresentable {
                schema: schemas[i].qualified_name(),
                detail: "composed fixed section (after fixed-nested inlining) overflows usize"
                    .into(),
            });
        }
        let (walker, warnings) = FrameWalker::new(schemas.to_vec());
        // Every hash-reachable identity, not only the name owners: a twin
        // hidden from name lookups still decodes by its hash.
        if let Some(&(i, layout)) = walker.wire_oversized().first() {
            return Err(DynamicError::SchemaNotWireRepresentable {
                schema: schemas[i].qualified_name(),
                detail: format!(
                    "frame prefix (40-byte header + {}-byte fixed section + {}-entry offset table) exceeds the u32 wire total_size",
                    layout.fixed_size,
                    layout.variable_fields.len()
                ),
            });
        }
        Ok((walker, warnings))
    }
}

fn log_warnings(warnings: &[String]) {
    for w in warnings {
        tracing::warn!(warning = %w, "dynamic schema set: resolution warning");
    }
}

fn parse_yaml_checked(yaml: &str) -> Result<Vec<MessageSchema>, DynamicError> {
    parse_yaml_schemas(yaml)?
        .into_iter()
        .map(check_representable)
        .collect()
}

/// Parse one ROS 2 `.msg` using the same grammar as
/// [`crate::codegen::parse_rosmsg`], plus `validate_fixed_lengths` and the
/// declared-size gate. Composed overflow across a set is caught by
/// [`SchemaSet`] construction, not here.
pub fn parse_rosmsg(
    text: &str,
    name: &str,
    package: Option<&str>,
) -> Result<MessageSchema, DynamicError> {
    cerulion_codegen::parse_rosmsg_checked(text, name, package).map_err(DynamicError::from)
}

/// Refuse a schema whose fixed section cannot be sized - it has no wire
/// hash, and the panicking size recipe must never see it.
fn check_representable(schema: MessageSchema) -> Result<MessageSchema, DynamicError> {
    match schema.checked_wire_fixed_size() {
        Ok(_) => Ok(schema),
        Err(detail) => Err(DynamicError::SchemaNotWireRepresentable {
            schema: schema.qualified_name(),
            detail,
        }),
    }
}
