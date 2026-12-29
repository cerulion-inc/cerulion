// SPDX-License-Identifier: AGPL-3.0-only
//! Build a [`FrameWalker`] over every built-in ROS 2 schema, plus
//! the bridge config's workspace `.msg` store.
//!
//! `native_ros2_messages::BUILTIN_MSGS` is the exact `.msg` text the
//! generated types compiled against, so a walker built from it
//! decodes any built-in topic byte-identically to the generated readers.
//! This is the generic-path substrate: a schema-driven sink resolves an
//! incoming frame's `WireHeader.schema_hash` → schema → typed fields with
//! zero per-message code.
//!
//! The BUILTINS-ONLY walker cannot decode the acquired / store-only types the
//! `ros2 attach` viz node wires (their `schema_hash` is unknown → the sink's
//! warn-once unknown-hash drop — precisely the acquisition headline
//! rendering NOTHING). [`walker_from_bridge_config_env`] closes that gap: it
//! reads the SAME bridge config the `dds_bridge` loads (via
//! `$DDS_BRIDGE_CONFIG`, absolute at the attach auto-run handoff), extracts
//! its `msg_dirs` (relative entries resolved against the CONFIG FILE's
//! directory — the bridge's own contract), and seeds the walker with the
//! store schemas, so the two halves of the pipeline agree on the schema
//! universe.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use cerulion_core::codegen::{
    parse_rosmsg, resolve_fixed_nested, DefaultLiteral, FieldType, FrameValue, FrameWalker,
    MessageSchema, ScalarLiteral, WalkError,
};
use cerulion_core::wire::WireHeader;
use cerulion_core::{SchemaDoc, SchemaEncoding};

/// Schema hash recipes accepted by the live viewer.
pub const SUPPORTED_SCHEMA_HASH_RECIPES: &[u32] = &[3, 4];

/// The env var naming the bridge's mapping-config file. A LITERAL mirror of
/// `dds_bridge`'s `config::CONFIG_ENV` (this support lib cannot depend on the
/// node crate); the two must stay in sync.
pub const BRIDGE_CONFIG_ENV: &str = "DDS_BRIDGE_CONFIG";

/// Parse every `BUILTIN_MSGS` entry into a [`MessageSchema`] — the shared base
/// every viz walker starts from. Any `.msg` that fails to parse is skipped with a
/// loud warning (a corrupt built-in is a codegen bug, not a runtime condition) so
/// the base still covers the rest. Pure — no I/O beyond the embedded corpus.
fn builtin_schemas() -> Vec<MessageSchema> {
    let mut schemas: Vec<MessageSchema> = Vec::new();
    for (package, name, text) in native_ros2_messages::BUILTIN_MSGS {
        match parse_rosmsg(text, name, Some(package)) {
            Ok(schema) => schemas.push(schema),
            Err(e) => {
                tracing::warn!(
                    package,
                    name,
                    error = ?e,
                    "cerulion_viz: failed to parse a built-in .msg; skipping it in the walker",
                );
            }
        }
    }
    schemas
}

/// Finish a walker over `schemas`, surfacing any resolution warnings. The single
/// `FrameWalker::new` seam every constructor in this module funnels through.
fn finish_walker(schemas: Vec<MessageSchema>) -> FrameWalker {
    let (walker, warnings) = FrameWalker::new(schemas);
    for w in &warnings {
        tracing::warn!(warning = %w, "cerulion_viz: frame-walker schema resolution warning");
    }
    walker
}

/// Build a [`FrameWalker`] over every built-in ROS 2 schema. Resolution warnings
/// from the walker are surfaced.
pub fn builtin_walker() -> FrameWalker {
    finish_walker(builtin_schemas())
}

/// Whether `qualified` (`pkg/Type`) names a BUILT-IN ROS 2 type — one every
/// Cerulion binary already compiles in.
///
/// The daemon's `schemas` side-load verb refuses a definition for one.
/// Docs are folded into the walker LAST and the layout resolver is
/// last-insert-wins (see [`walker_with_store_and_docs`]), so accepting a
/// caller-supplied `sensor_msgs/Image` would redefine that type DAEMON-WIDE,
/// including for live robot taps the caller knows nothing about. The refusal is
/// unconditional because the BLAST RADIUS is unconditional: one caller's doc
/// changing every consumer's decoding is never an acceptable trade, whatever the
/// caller's intent.
///
/// **Such a doc CAN legitimately arrive, and the refusal is still right.**
/// The claim that "the bag recorder never ships built-in text" is FALSE, and
/// is enforced by no code path. A workspace that SHADOWS a built-in
/// (`schemas/sensor_msgs/msg/Image.msg`) is a
/// first-class, documented configuration whose store copy WINS at resolution, so
/// a robot recording under that workspace publishes frames stamped with the
/// SHADOW's hash and `cerulion bag record` ships the shadow's text — correctly,
/// since it is the only definition that explains the recorded hash. That doc is
/// still refused here, and the actual consequence (the topic decodes for
/// `topic echo` / `bag info` but renders nothing in Studio) is reported to the
/// operator by `cerulion bag info` / `bag play` rather than promised away — see
/// `cerulion_cli_engine::bag_cmd::bag_doc_is_viewable`, which mirrors this
/// predicate for exactly that reason.
///
/// A NAME lookup over the embedded registry, not a walker build — cheap enough
/// to run per offered doc.
pub fn is_builtin_schema_name(qualified: &str) -> bool {
    let Some((pkg, ty)) = qualified.split_once('/') else {
        return false;
    };
    native_ros2_messages::BUILTIN_MSGS
        .iter()
        .any(|(p, t, _)| *p == pkg && *t == ty)
}

/// Every built-in schema (as [`builtin_walker`]) PLUS the workspace `.msg`
/// store schemas under `msg_dirs`. Store schemas are
/// parsed with the SAME parser and appended LAST, so a store definition wins
/// over a colliding built-in (the layout resolver's by-qualified map is
/// last-insert-wins — matching the bridge codec's shadow semantics).
/// An empty slice is byte-identical to [`builtin_walker`].
pub fn walker_with_store(msg_dirs: &[PathBuf]) -> FrameWalker {
    walker_with_store_and_docs(msg_dirs, &[])
}

/// Viewer-local lookup table mapping recipe-3 schema hashes to qualified schema
/// names (computed once when schemas load, never per frame).
///
/// Ambiguous recipe-3 hashes (two distinct qualified names hashing to the same
/// value) are recorded in `ambiguous` and refused rather than picked arbitrarily.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Recipe3Table {
    by_hash: BTreeMap<u64, String>,
    ambiguous: BTreeSet<u64>,
    by_name: BTreeMap<String, u64>,
    /// Recipe-3 hashes of schemas excluded due to conflicting definitions,
    /// retained so remote attach can refuse a conflicted recipe-3 topic
    /// before demanding it and the poll loop can report why a topic stopped.
    excluded_by_hash: BTreeMap<u64, String>,
    excluded_by_name: BTreeMap<String, u64>,
}

impl Recipe3Table {
    /// Build a recipe-3 lookup table from already-resolved schemas.
    pub fn from_resolved(resolved: &BTreeMap<String, MessageSchema>) -> Self {
        Self::from_resolved_excluding(resolved, &BTreeSet::new())
    }

    /// Build a recipe-3 lookup table from already-resolved schemas, excluding
    /// any schema name in `excluded` (e.g. types for which the viewer has seen
    /// two differing parsed definitions, or any type containing one).
    pub fn from_resolved_excluding(
        resolved: &BTreeMap<String, MessageSchema>,
        excluded: &BTreeSet<String>,
    ) -> Self {
        if !SUPPORTED_SCHEMA_HASH_RECIPES.contains(&3) {
            return Self::default();
        }
        let mut entries = Vec::with_capacity(resolved.len());
        let mut excluded_entries = Vec::new();
        for (qname, schema) in resolved {
            let Ok(r3) = schema.checked_schema_hash_recipe3() else {
                continue;
            };
            if excluded.contains(qname) {
                excluded_entries.push((r3, qname.clone()));
            } else {
                entries.push((r3, qname.clone()));
            }
        }
        let mut table = Self::from_entries(entries);
        for (r3, qname) in excluded_entries {
            table.excluded_by_name.insert(qname.clone(), r3);
            table.excluded_by_hash.entry(r3).or_insert(qname);
        }
        table
    }

    /// Build a recipe-3 lookup table from `(recipe3_hash, qualified_name)` pairs.
    /// Any hash claimed by two distinct qualified names is marked ambiguous and
    /// refused by both [`name_for_hash`](Self::name_for_hash) and
    /// [`hash_for_name`](Self::hash_for_name).
    pub fn from_entries(entries: impl IntoIterator<Item = (u64, String)>) -> Self {
        let mut table = Self::default();
        for (hash, qname) in entries {
            table.by_name.insert(qname.clone(), hash);
            if table.ambiguous.contains(&hash) {
                continue;
            }
            match table.by_hash.get(&hash) {
                None => {
                    table.by_hash.insert(hash, qname);
                }
                Some(existing) if existing == &qname => {}
                Some(_) => {
                    table.by_hash.remove(&hash);
                    table.ambiguous.insert(hash);
                }
            }
        }
        table
    }

    /// Resolve a recipe-3 hash to its unique qualified schema name, or `None` if
    /// unknown or ambiguous.
    pub fn name_for_hash(&self, hash: u64) -> Option<&str> {
        self.by_hash.get(&hash).map(String::as_str)
    }

    /// Return the unambiguous recipe-3 hash for `qualified_name`, or `None` if
    /// unknown or ambiguous.
    pub fn hash_for_name(&self, qualified_name: &str) -> Option<u64> {
        let hash = *self.by_name.get(qualified_name)?;
        if self.ambiguous.contains(&hash) {
            return None;
        }
        Some(hash)
    }

    /// Whether `hash` was claimed by two or more distinct schemas.
    pub fn is_ambiguous(&self, hash: u64) -> bool {
        self.ambiguous.contains(&hash)
    }

    /// Return the recipe-3 hash of a type excluded due to conflicting definitions.
    pub fn excluded_hash_for_name(&self, qualified_name: &str) -> Option<u64> {
        self.excluded_by_name.get(qualified_name).copied()
    }

    /// Return the qualified name of a type whose recipe-3 `hash` was excluded
    /// due to conflicting definitions.
    pub fn excluded_name_for_hash(&self, hash: u64) -> Option<&str> {
        self.excluded_by_hash.get(&hash).map(String::as_str)
    }
}

/// Viewer-side schema walker combining the shared recipe-4 [`FrameWalker`] with
/// a viewer-local [`Recipe3Table`].
///
/// Current-recipe (recipe 4) frames hit [`FrameWalker::walk_by_hash`] first with
/// zero extra map lookups; recipe-3 hashes fall back to [`Recipe3Table`] and
/// decode by qualified schema name via [`FrameWalker::walk`].
#[derive(Clone)]
pub struct VizWalker {
    walker: FrameWalker,
    recipe3: Recipe3Table,
    builtin_only_closure: BTreeSet<String>,
}

impl VizWalker {
    /// Build a [`VizWalker`] from a raw schema list (last-insert-wins on name
    /// collision, matching [`FrameWalker::new`]).
    pub fn from_schemas(schemas: Vec<MessageSchema>) -> Self {
        Self::from_schemas_with_overridden(schemas, &[], &BTreeSet::new())
    }

    fn from_schemas_with_overridden(
        schemas: Vec<MessageSchema>,
        historical_schemas: &[MessageSchema],
        overridden: &BTreeSet<String>,
    ) -> Self {
        let resolved = resolved_winners(&schemas);
        let conflicted = compute_conflicted_closure(&schemas, historical_schemas, &resolved);
        let recipe3 = Recipe3Table::from_resolved_excluding(&resolved, &conflicted);
        let builtin_only_closure = compute_builtin_only_closure(&resolved, overridden);
        let walker = finish_walker(schemas);
        Self {
            walker,
            recipe3,
            builtin_only_closure,
        }
    }

    /// Construct a [`VizWalker`] from an existing [`FrameWalker`] and an explicit
    /// [`Recipe3Table`].
    pub fn with_recipe3_table(walker: FrameWalker, recipe3: Recipe3Table) -> Self {
        Self {
            walker,
            recipe3,
            builtin_only_closure: BTreeSet::new(),
        }
    }

    /// Build a [`VizWalker`] over every built-in ROS 2 schema.
    pub fn builtin() -> Self {
        Self::from_schemas(builtin_schemas())
    }

    /// Build a [`VizWalker`] over built-ins plus workspace `.msg` store dirs.
    pub fn with_store(msg_dirs: &[PathBuf]) -> Self {
        Self::with_store_and_docs(msg_dirs, &[])
    }

    /// Build a [`VizWalker`] over built-ins plus store dirs plus robot-served docs.
    pub fn with_store_and_docs(msg_dirs: &[PathBuf], docs: &[SchemaDoc]) -> Self {
        Self::with_store_docs_and_history(msg_dirs, docs, &[])
    }

    /// Build a [`VizWalker`] over built-ins plus store dirs plus active `docs`,
    /// also accounting for `historical_docs` (previously replaced or refused
    /// built-in-shadowing definitions) when invalidating conflicting recipe-3 types.
    pub fn with_store_docs_and_history(
        msg_dirs: &[PathBuf],
        docs: &[SchemaDoc],
        historical_docs: &[SchemaDoc],
    ) -> Self {
        let (schemas, overridden) = collect_schemas_with_store_and_docs(msg_dirs, docs);
        let historical_schemas = parse_msg_docs(historical_docs);
        Self::from_schemas_with_overridden(schemas, &historical_schemas, &overridden)
    }

    /// Build a [`VizWalker`] from [`BRIDGE_CONFIG_ENV`].
    pub fn from_bridge_config_env() -> Self {
        Self::from_bridge_config_env_with_docs(&[])
    }

    /// Build a [`VizWalker`] from [`BRIDGE_CONFIG_ENV`] plus robot-served docs.
    pub fn from_bridge_config_env_with_docs(docs: &[SchemaDoc]) -> Self {
        Self::from_bridge_config_env_with_docs_and_history(docs, &[])
    }

    /// Build a [`VizWalker`] from [`BRIDGE_CONFIG_ENV`] plus active `docs` and
    /// `historical_docs` (previously replaced or built-in-shadowing definitions).
    pub fn from_bridge_config_env_with_docs_and_history(
        docs: &[SchemaDoc],
        historical_docs: &[SchemaDoc],
    ) -> Self {
        let dirs = match std::env::var(BRIDGE_CONFIG_ENV) {
            Ok(path) => bridge_config_msg_dirs(Path::new(&path)),
            Err(_) => Vec::new(),
        };
        Self::with_store_docs_and_history(&dirs, docs, historical_docs)
    }

    /// Borrow the underlying recipe-4 [`FrameWalker`].
    pub fn frame_walker(&self) -> &FrameWalker {
        &self.walker
    }

    /// Borrow the viewer-local [`Recipe3Table`].
    pub fn recipe3_table(&self) -> &Recipe3Table {
        &self.recipe3
    }

    /// Decode `frame` using [`SUPPORTED_SCHEMA_HASH_RECIPES`]: tries recipe 4
    /// first, falling back to [`Recipe3Table`] name-based decoding only when
    /// recipe 4 reports `UnknownSchemaHash`.
    pub fn walk_by_hash<'a>(&self, frame: &'a [u8]) -> Result<FrameValue<'a>, WalkError> {
        walk_with_recipe3(&self.walker, Some(&self.recipe3), frame)
    }

    /// Resolve a wire hash to its qualified schema name, checking recipe 4 first
    /// and falling back to the unambiguous recipe-3 table.
    pub fn schema_name_for_hash(&self, hash: u64) -> Option<&str> {
        let r4 = if SUPPORTED_SCHEMA_HASH_RECIPES.contains(&4) {
            self.walker.schema_name_for_hash(hash)
        } else {
            None
        };
        r4.or_else(|| {
            if SUPPORTED_SCHEMA_HASH_RECIPES.contains(&3) {
                self.recipe3.name_for_hash(hash)
            } else {
                None
            }
        })
    }

    /// Current (recipe 4) hash for `qualified_name`.
    pub fn schema_hash_for(&self, qualified_name: &str) -> Option<u64> {
        self.walker.schema_hash_for(qualified_name)
    }

    /// Unambiguous recipe-3 hash for `qualified_name`.
    pub fn recipe3_hash_for(&self, qualified_name: &str) -> Option<u64> {
        if !SUPPORTED_SCHEMA_HASH_RECIPES.contains(&3) {
            return None;
        }
        self.recipe3.hash_for_name(qualified_name)
    }

    /// Recipe-3 hash for `qualified_name` when it was excluded due to
    /// conflicting definitions.
    pub fn excluded_recipe3_hash_for(&self, qualified_name: &str) -> Option<u64> {
        if !SUPPORTED_SCHEMA_HASH_RECIPES.contains(&3) {
            return None;
        }
        self.recipe3.excluded_hash_for_name(qualified_name)
    }

    /// Qualified name for a recipe-3 `hash` that was excluded due to
    /// conflicting definitions.
    pub fn excluded_recipe3_name_for_hash(&self, hash: u64) -> Option<&str> {
        if !SUPPORTED_SCHEMA_HASH_RECIPES.contains(&3) {
            return None;
        }
        self.recipe3.excluded_name_for_hash(hash)
    }

    /// Whether the walker knows `qualified_name`.
    pub fn knows(&self, qualified_name: &str) -> bool {
        self.walker.knows(qualified_name)
    }

    /// Whether `qualified_name` and every transitive nested dependency are
    /// built-in ROS 2 schemas that no store file or robot-served doc redefines.
    /// An unchanged copy of a built-in (comments and spacing aside) does not
    /// redefine it.
    pub fn has_builtin_only_closure(&self, qualified_name: &str) -> bool {
        self.builtin_only_closure.contains(qualified_name)
    }

    /// Compare a robot-served `.msg` closure for `qualified_name` against this
    /// viewer's definition, including all nested types (variable-size and
    /// variable-length array elements). Returns `true` only when the robot's
    /// closure parses cleanly and yields the exact same recipe-4 hash.
    pub fn verify_remote_recipe3_docs(&self, qualified_name: &str, docs: &[SchemaDoc]) -> bool {
        let Some(local_r4) = self.schema_hash_for(qualified_name) else {
            return false;
        };
        let mut schemas = builtin_schemas();
        let mut saw_any = false;
        for doc in docs {
            match doc.encoding {
                SchemaEncoding::Msg => {
                    let (pkg, ty) = match doc.qualified.split_once('/') {
                        Some((p, t)) => (Some(p), t),
                        None => (None, doc.qualified.as_str()),
                    };
                    match parse_rosmsg(&doc.text, ty, pkg) {
                        Ok(schema) => {
                            saw_any = true;
                            schemas.push(schema);
                        }
                        Err(_) => return false,
                    }
                }
                SchemaEncoding::Yaml => return false,
            }
        }
        if !saw_any {
            return false;
        }
        let resolved = resolved_winners(&schemas);
        let Some(robot_schema) = resolved.get(qualified_name) else {
            return false;
        };
        robot_schema.checked_schema_hash().ok() == Some(local_r4)
    }
}

/// Shared decode helper: decodes `frame` accepting only the hash recipes listed
/// in [`SUPPORTED_SCHEMA_HASH_RECIPES`]. Tries recipe 4 via
/// [`FrameWalker::walk_by_hash`] first (zero extra work on current-recipe
/// frames), and falls back to `recipe3` name-based decoding via
/// [`FrameWalker::walk`] only on `UnknownSchemaHash`.
pub fn walk_with_recipe3<'a>(
    walker: &FrameWalker,
    recipe3: Option<&Recipe3Table>,
    frame: &'a [u8],
) -> Result<FrameValue<'a>, WalkError> {
    walk_with_recipes(walker, recipe3, SUPPORTED_SCHEMA_HASH_RECIPES, frame)
}

/// Decode `frame` accepting only the hash recipes listed in `recipes`.
pub fn walk_with_recipes<'a>(
    walker: &FrameWalker,
    recipe3: Option<&Recipe3Table>,
    recipes: &[u32],
    frame: &'a [u8],
) -> Result<FrameValue<'a>, WalkError> {
    let unknown_hash = if recipes.contains(&4) {
        match walker.walk_by_hash(frame) {
            Ok(fv) => return Ok(fv),
            Err(WalkError::UnknownSchemaHash(hash)) => hash,
            Err(e) => return Err(e),
        }
    } else {
        let Some(header) = WireHeader::read_from_buf(frame) else {
            return Err(WalkError::FrameTooShort {
                need: WireHeader::SIZE,
                have: frame.len(),
            });
        };
        header.schema_hash
    };
    if recipes.contains(&3) {
        if let Some(qname) = recipe3.and_then(|t| t.name_for_hash(unknown_hash)) {
            return walker.walk(qname, frame);
        }
    }
    Err(WalkError::UnknownSchemaHash(unknown_hash))
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum CanonicalFieldType {
    Bool,
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    I64,
    U64,
    F32,
    F64,
    String,
    Bytes,
    StringFixed(usize),
    FixedArray(Box<CanonicalFieldType>, usize),
    DynamicArray(Box<CanonicalFieldType>),
    Nested(String),
}

/// Mirror of `cerulion_core::codegen::nested_index::NestedIndex` binding order
/// so bare references (such as `Header` -> `std_msgs/Header`) canonicalize
/// identically to `resolve_fixed_nested`.
struct BareBindIndex {
    packaged: BTreeSet<(String, String)>,
    loose: BTreeSet<String>,
    by_bare: BTreeMap<String, BTreeSet<(Option<String>, String)>>,
}

impl BareBindIndex {
    fn from_schemas<'a>(schemas: impl IntoIterator<Item = &'a MessageSchema>) -> Self {
        let mut idx = Self {
            packaged: BTreeSet::new(),
            loose: BTreeSet::new(),
            by_bare: BTreeMap::new(),
        };
        for schema in schemas {
            match &schema.package {
                Some(pkg) => {
                    idx.packaged.insert((pkg.clone(), schema.name.clone()));
                }
                None => {
                    idx.loose.insert(schema.name.clone());
                }
            }
            idx.by_bare
                .entry(schema.name.clone())
                .or_default()
                .insert((schema.package.clone(), schema.name.clone()));
        }
        idx
    }

    fn contains(&self, package: Option<&str>, name: &str) -> bool {
        match package {
            Some(pkg) => self.packaged.contains(&(pkg.to_string(), name.to_string())),
            None => self.loose.contains(name),
        }
    }

    fn bind_qualified(
        &self,
        reference_pkg: Option<&str>,
        name: &str,
        owner_pkg: Option<&str>,
    ) -> String {
        if let Some(pkg) = reference_pkg {
            return format!("{pkg}/{name}");
        }
        if self.contains(owner_pkg, name) {
            return match owner_pkg {
                Some(pkg) => format!("{pkg}/{name}"),
                None => name.to_string(),
            };
        }
        if name == "Header" && self.contains(Some("std_msgs"), "Header") {
            return "std_msgs/Header".to_string();
        }
        if let Some(candidates) = self.by_bare.get(name) {
            if candidates.len() == 1 {
                if let Some((pkg, bare)) = candidates.iter().next() {
                    return match pkg {
                        Some(p) => format!("{p}/{bare}"),
                        None => bare.clone(),
                    };
                }
            }
        }
        match owner_pkg {
            Some(pkg) => format!("{pkg}/{name}"),
            None => name.to_string(),
        }
    }
}

fn canonical_field_type(
    ft: &FieldType,
    owner_pkg: Option<&str>,
    index: &BareBindIndex,
) -> CanonicalFieldType {
    match ft {
        FieldType::Bool => CanonicalFieldType::Bool,
        FieldType::I8 => CanonicalFieldType::I8,
        FieldType::U8 => CanonicalFieldType::U8,
        FieldType::I16 => CanonicalFieldType::I16,
        FieldType::U16 => CanonicalFieldType::U16,
        FieldType::I32 => CanonicalFieldType::I32,
        FieldType::U32 => CanonicalFieldType::U32,
        FieldType::I64 => CanonicalFieldType::I64,
        FieldType::U64 => CanonicalFieldType::U64,
        FieldType::F32 => CanonicalFieldType::F32,
        FieldType::F64 => CanonicalFieldType::F64,
        FieldType::String => CanonicalFieldType::String,
        FieldType::Bytes => CanonicalFieldType::Bytes,
        FieldType::StringFixed(n) => CanonicalFieldType::StringFixed(*n),
        FieldType::FixedArray {
            element_type,
            length,
        } => CanonicalFieldType::FixedArray(
            Box::new(canonical_field_type(element_type, owner_pkg, index)),
            *length,
        ),
        FieldType::DynamicArray { element_type } => CanonicalFieldType::DynamicArray(Box::new(
            canonical_field_type(element_type, owner_pkg, index),
        )),
        FieldType::Nested {
            schema_name,
            package,
            ..
        } => CanonicalFieldType::Nested(index.bind_qualified(
            package.as_deref(),
            schema_name,
            owner_pkg,
        )),
    }
}

fn canonical_schema_signature(
    schema: &MessageSchema,
    index: &BareBindIndex,
) -> Vec<(String, CanonicalFieldType)> {
    let owner_pkg = schema.package.as_deref();
    schema
        .fields
        .iter()
        .map(|f| {
            (
                f.name.clone(),
                canonical_field_type(&f.field_type, owner_pkg, index),
            )
        })
        .collect()
}

fn nested_deps_of(schema: &MessageSchema, index: &BareBindIndex) -> Vec<String> {
    let owner_pkg = schema.package.as_deref();
    let mut deps = Vec::new();
    for field in &schema.fields {
        let mut ft = &field.field_type;
        while let FieldType::FixedArray { element_type, .. }
        | FieldType::DynamicArray { element_type } = ft
        {
            ft = element_type;
        }
        if let FieldType::Nested {
            schema_name,
            package,
            ..
        } = ft
        {
            deps.push(index.bind_qualified(package.as_deref(), schema_name, owner_pkg));
        }
    }
    deps
}

/// Find every schema name for which the viewer has seen two differing parsed
/// definitions (across built-ins, store, active docs, and historical/replaced or
/// refused built-in-shadowing docs), plus every type that contains any of them
/// directly or transitively.
fn compute_conflicted_closure(
    active_schemas: &[MessageSchema],
    historical_schemas: &[MessageSchema],
    resolved: &BTreeMap<String, MessageSchema>,
) -> BTreeSet<String> {
    let index = BareBindIndex::from_schemas(
        active_schemas
            .iter()
            .chain(historical_schemas.iter())
            .chain(resolved.values()),
    );
    let mut first_sig: BTreeMap<String, Vec<(String, CanonicalFieldType)>> = BTreeMap::new();
    let mut conflicted: BTreeSet<String> = BTreeSet::new();
    let mut contained_by: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();

    for schema in active_schemas.iter().chain(historical_schemas.iter()) {
        let qname = schema.qualified_name();
        let sig = canonical_schema_signature(schema, &index);
        match first_sig.get(&qname) {
            None => {
                first_sig.insert(qname.clone(), sig);
            }
            Some(prev) if prev != &sig => {
                conflicted.insert(qname.clone());
            }
            Some(_) => {}
        }
        for dep in nested_deps_of(schema, &index) {
            contained_by.entry(dep).or_default().insert(qname.clone());
        }
    }
    for (qname, schema) in resolved {
        for dep in nested_deps_of(schema, &index) {
            contained_by.entry(dep).or_default().insert(qname.clone());
        }
    }

    let mut queue: Vec<String> = conflicted.iter().cloned().collect();
    while let Some(name) = queue.pop() {
        if let Some(parents) = contained_by.get(&name) {
            for parent in parents {
                if conflicted.insert(parent.clone()) {
                    queue.push(parent.clone());
                }
            }
        }
    }
    conflicted
}

fn parse_msg_docs(docs: &[SchemaDoc]) -> Vec<MessageSchema> {
    let mut out = Vec::new();
    for doc in docs {
        if doc.encoding != SchemaEncoding::Msg {
            continue;
        }
        let (pkg, ty) = match doc.qualified.split_once('/') {
            Some((p, t)) => (Some(p), t),
            None => (None, doc.qualified.as_str()),
        };
        if let Ok(schema) = parse_rosmsg(&doc.text, ty, pkg) {
            out.push(schema);
        }
    }
    out
}

fn resolved_winners(schemas: &[MessageSchema]) -> BTreeMap<String, MessageSchema> {
    let mut winners: BTreeMap<String, MessageSchema> = BTreeMap::new();
    for schema in schemas {
        winners.insert(schema.qualified_name(), schema.clone());
    }
    let mut resolved: Vec<MessageSchema> = winners.into_values().collect();
    let _ = resolve_fixed_nested(&mut resolved);
    resolved
        .into_iter()
        .map(|s| (s.qualified_name(), s))
        .collect()
}

fn compute_builtin_only_closure(
    resolved: &BTreeMap<String, MessageSchema>,
    overridden: &BTreeSet<String>,
) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    for (qname, root) in resolved {
        if !is_builtin_schema_name(qname) || overridden.contains(qname) {
            continue;
        }
        let mut ok = true;
        let mut seen = BTreeSet::new();
        seen.insert(qname.clone());
        let mut queue = vec![root];
        while let Some(schema) = queue.pop() {
            for field in &schema.fields {
                let mut ft = &field.field_type;
                while let FieldType::FixedArray { element_type, .. }
                | FieldType::DynamicArray { element_type } = ft
                {
                    ft = element_type;
                }
                let FieldType::Nested {
                    schema_name,
                    package,
                    ..
                } = ft
                else {
                    continue;
                };
                let nested_q = match package {
                    Some(p) => format!("{p}/{schema_name}"),
                    None => schema_name.clone(),
                };
                if !is_builtin_schema_name(&nested_q) || overridden.contains(&nested_q) {
                    ok = false;
                    break;
                }
                if seen.insert(nested_q.clone()) {
                    match resolved.get(&nested_q) {
                        Some(dep) => queue.push(dep),
                        None => {
                            ok = false;
                            break;
                        }
                    }
                }
            }
            if !ok {
                break;
            }
        }
        if ok {
            out.insert(qname.clone());
        }
    }
    out
}

fn collect_schemas_with_store_and_docs(
    msg_dirs: &[PathBuf],
    docs: &[SchemaDoc],
) -> (Vec<MessageSchema>, BTreeSet<String>) {
    let mut schemas: Vec<MessageSchema> = builtin_schemas();
    let builtin_count = schemas.len();
    let mut store_count = 0usize;
    for dir in msg_dirs {
        for schema in read_store_schemas(dir) {
            store_count += 1;
            schemas.push(schema);
        }
    }
    if store_count > 0 {
        tracing::info!(
            count = store_count,
            dirs = ?msg_dirs,
            "cerulion_viz: workspace .msg store schemas joined the frame walker (bridge \
             msg_dirs) — store-only topics are decodable"
        );
    }
    let mut doc_count = 0usize;
    for doc in docs {
        match doc.encoding {
            SchemaEncoding::Msg => {
                let (pkg, ty) = match doc.qualified.split_once('/') {
                    Some((p, t)) => (Some(p), t),
                    None => (None, doc.qualified.as_str()),
                };
                match parse_rosmsg(&doc.text, ty, pkg) {
                    Ok(schema) => {
                        doc_count += 1;
                        schemas.push(schema);
                    }
                    Err(e) => tracing::warn!(
                        qualified = %doc.qualified, error = ?e,
                        "cerulion_viz: could not parse a robot-served .msg doc — skipped (the \
                         type stays undecodable, the rest still seed)"
                    ),
                }
            }
            SchemaEncoding::Yaml => tracing::warn!(
                qualified = %doc.qualified,
                "cerulion_viz: a robot-served YAML schema doc cannot be seeded by the viz \
                 daemon (no workspace-YAML parser) — skipped; the type stays undecodable"
            ),
        }
    }
    if doc_count > 0 {
        tracing::info!(
            count = doc_count,
            "cerulion_viz: robot-served schema-closure docs joined the frame walker \
             — custom remote types are decodable"
        );
    }
    let (builtins, added) = schemas.split_at(builtin_count);
    let overridden = redefined_builtins(builtins, added, &schemas);
    (schemas, overridden)
}

/// The built-in names that an entry of `added` (a store file or a robot-served
/// doc) actually redefines: its parsed definition differs from the built-in of
/// the same name ([`same_parsed_definition`]). An unchanged copy of a built-in
/// leaves it unshadowed, and an entry that names no built-in changes nothing
/// here. Nested references bind over `all`, the walker's whole schema set.
fn redefined_builtins(
    builtins: &[MessageSchema],
    added: &[MessageSchema],
    all: &[MessageSchema],
) -> BTreeSet<String> {
    let index = BareBindIndex::from_schemas(all);
    let by_name: BTreeMap<String, &MessageSchema> =
        builtins.iter().map(|s| (s.qualified_name(), s)).collect();
    let mut out = BTreeSet::new();
    for schema in added {
        let qname = schema.qualified_name();
        match by_name.get(&qname) {
            Some(builtin) if same_parsed_definition(builtin, schema, &index) => {}
            Some(_) => {
                out.insert(qname);
            }
            // A built-in whose embedded text did not parse has nothing to compare
            // against, so the entry counts as a redefinition.
            None if is_builtin_schema_name(&qname) => {
                out.insert(qname);
            }
            None => {}
        }
    }
    out
}

/// Whether `a` and `b` are the same parsed definition of one type. Compared:
/// field names and canonical field types in declaration order (nested
/// references bound as resolution binds them, so a bare `Header` equals
/// `std_msgs/Header`; array shapes and fixed string sizes are part of the
/// type), each field's bounds and default, and the constants in declaration
/// order. Comments and descriptions are ignored. Bounds, defaults and constants
/// leave the wire layout alone, but a definition that changes them is still a
/// different definition, so it counts as one.
fn same_parsed_definition(a: &MessageSchema, b: &MessageSchema, index: &BareBindIndex) -> bool {
    if canonical_schema_signature(a, index) != canonical_schema_signature(b, index) {
        return false;
    }
    let fields_match = a.fields.iter().zip(&b.fields).all(|(fa, fb)| {
        fa.bounds == fb.bounds
            && match (&fa.default_literal, &fb.default_literal) {
                (None, None) => true,
                (Some(da), Some(db)) => default_literals_equal(da, db),
                _ => false,
            }
    });
    let (a_pkg, b_pkg) = (a.package.as_deref(), b.package.as_deref());
    fields_match
        && a.constants.len() == b.constants.len()
        && a.constants.iter().zip(&b.constants).all(|(ca, cb)| {
            ca.name == cb.name
                && canonical_field_type(&ca.field_type, a_pkg, index)
                    == canonical_field_type(&cb.field_type, b_pkg, index)
                && scalar_literals_equal(&ca.value, &cb.value)
        })
}

/// [`DefaultLiteral`] equality with floats compared by bit pattern.
fn default_literals_equal(a: &DefaultLiteral, b: &DefaultLiteral) -> bool {
    match (a, b) {
        (DefaultLiteral::Scalar(x), DefaultLiteral::Scalar(y)) => scalar_literals_equal(x, y),
        (DefaultLiteral::Array(xs), DefaultLiteral::Array(ys)) => {
            xs.len() == ys.len() && xs.iter().zip(ys).all(|(x, y)| scalar_literals_equal(x, y))
        }
        _ => false,
    }
}

/// [`ScalarLiteral`] equality with floats compared by bit pattern, so a NaN
/// equals itself and `-0.0` differs from `0.0`.
fn scalar_literals_equal(a: &ScalarLiteral, b: &ScalarLiteral) -> bool {
    match (a, b) {
        (ScalarLiteral::Bool(x), ScalarLiteral::Bool(y)) => x == y,
        (ScalarLiteral::Int(x), ScalarLiteral::Int(y)) => x == y,
        (ScalarLiteral::Float(x), ScalarLiteral::Float(y)) => x.to_bits() == y.to_bits(),
        (ScalarLiteral::Str(x), ScalarLiteral::Str(y)) => x == y,
        _ => false,
    }
}

/// [`walker_with_store`] PLUS robot-served schema-closure docs (the remote
/// arm): builtins ∪ store(`msg_dirs`) ∪ `docs`, so a CUSTOM type a robot serves
/// over the network (fetched via the `schema` verb) becomes decodable and
/// renderable by the daemon's walker. Docs are appended LAST, so a robot-served
/// definition wins a rare qualified-name collision with a store/built-in entry
/// (the by-qualified layout resolver is last-insert-wins, matching the bridge
/// codec's shadow ladder). `docs.is_empty()` is byte-identical to [`walker_with_store`].
///
/// Each `msg`-encoded doc is parsed via `parse_rosmsg`; a `yaml`-encoded doc is
/// warn-SKIPPED: the daemon carries no workspace-YAML schema parser (that lives
/// in the CLI engine, which the daemon must not depend on), and robot-served ROS
/// types are `.msg`. A doc that fails to parse is skipped with a `warn!` (the rest
/// still seed), so one bad doc never takes down the walker.
pub fn walker_with_store_and_docs(msg_dirs: &[PathBuf], docs: &[SchemaDoc]) -> FrameWalker {
    let (schemas, _) = collect_schemas_with_store_and_docs(msg_dirs, docs);
    finish_walker(schemas)
}

/// Read every `<store_dir>/<pkg>/msg/<Type>.msg` into a parsed
/// [`MessageSchema`] — the viz-side mirror of the bridge's store reader (this
/// lib cannot depend on the `dds_bridge` node crate). Same robustness
/// contract: every degraded shape is a `warn!` + skip, never a hard failure
/// (one bad file must not take down the rest of the walker's schema set).
fn read_store_schemas(store_dir: &Path) -> Vec<MessageSchema> {
    let mut out: Vec<MessageSchema> = Vec::new();
    let entries = match std::fs::read_dir(store_dir) {
        Ok(e) => e,
        Err(e) => {
            tracing::warn!(
                dir = %store_dir.display(),
                error = %e,
                "cerulion_viz store: msg_dirs entry unreadable — skipped"
            );
            return out;
        }
    };
    let mut pkg_dirs: Vec<(String, PathBuf)> = Vec::new();
    for dirent in entries {
        let entry = match dirent {
            Ok(e) => e,
            Err(e) => {
                tracing::warn!(
                    dir = %store_dir.display(),
                    error = %e,
                    "cerulion_viz store: unreadable directory entry — skipped"
                );
                continue;
            }
        };
        let path = entry.path();
        if !path.is_dir() {
            continue;
        }
        let msg_dir = path.join("msg");
        if !msg_dir.is_dir() {
            continue;
        }
        let Some(pkg) = path.file_name().and_then(|n| n.to_str()) else {
            tracing::warn!(
                path = %path.display(),
                "cerulion_viz store: non-UTF-8 package directory name — skipped"
            );
            continue;
        };
        pkg_dirs.push((pkg.to_string(), msg_dir));
    }
    pkg_dirs.sort();
    for (pkg, msg_dir) in pkg_dirs {
        let mut files: Vec<PathBuf> = Vec::new();
        match std::fs::read_dir(&msg_dir) {
            Ok(entries) => {
                for dirent in entries {
                    match dirent {
                        Ok(d) => {
                            let p = d.path();
                            if p.extension().and_then(|x| x.to_str()) == Some("msg") {
                                files.push(p);
                            }
                        }
                        Err(e) => tracing::warn!(
                            dir = %msg_dir.display(),
                            error = %e,
                            "cerulion_viz store: unreadable directory entry — skipped"
                        ),
                    }
                }
            }
            Err(e) => {
                tracing::warn!(
                    dir = %msg_dir.display(),
                    error = %e,
                    "cerulion_viz store: msg/ directory unreadable — skipped"
                );
                continue;
            }
        }
        files.sort();
        for f in files {
            let Some(stem) = f.file_stem().and_then(|s| s.to_str()) else {
                tracing::warn!(
                    file = %f.display(),
                    "cerulion_viz store: .msg file has a non-UTF-8 name — skipped"
                );
                continue;
            };
            let text = match std::fs::read_to_string(&f) {
                Ok(t) => t,
                Err(e) => {
                    tracing::warn!(
                        file = %f.display(),
                        error = %e,
                        "cerulion_viz store: could not read .msg — skipped"
                    );
                    continue;
                }
            };
            match parse_rosmsg(&text, stem, Some(pkg.as_str())) {
                Ok(s) => out.push(s),
                Err(e) => tracing::warn!(
                    file = %f.display(),
                    error = ?e,
                    "cerulion_viz store: failed to parse .msg — skipped"
                ),
            }
        }
    }
    out
}

/// Extract a bridge config's `msg_dirs` list, RELATIVE entries resolved
/// against the CONFIG FILE's directory — the exact resolution contract the
/// bridge itself applies at load. Any failure (file
/// unreadable, YAML malformed, `msg_dirs` not a string list) is a loud `warn!`
/// + empty result — the walker then degrades to builtins-only, never a crash.
fn bridge_config_msg_dirs(config_path: &Path) -> Vec<PathBuf> {
    let text = match std::fs::read_to_string(config_path) {
        Ok(t) => t,
        Err(e) => {
            tracing::warn!(
                path = %config_path.display(),
                error = %e,
                "cerulion_viz: could not read the bridge config — walker stays builtins-only"
            );
            return Vec::new();
        }
    };
    let value: serde_yaml::Value = match serde_yaml::from_str(&text) {
        Ok(v) => v,
        Err(e) => {
            tracing::warn!(
                path = %config_path.display(),
                error = %e,
                "cerulion_viz: bridge config is not valid YAML — walker stays builtins-only"
            );
            return Vec::new();
        }
    };
    let Some(dirs) = value.get("msg_dirs") else {
        return Vec::new(); // no store — today's builtins-only behavior.
    };
    let Some(seq) = dirs.as_sequence() else {
        tracing::warn!(
            path = %config_path.display(),
            "cerulion_viz: bridge config msg_dirs is not a list — walker stays builtins-only"
        );
        return Vec::new();
    };
    let base = config_path.parent().unwrap_or(Path::new(""));
    let mut out = Vec::new();
    for d in seq {
        let Some(s) = d.as_str() else {
            tracing::warn!(
                path = %config_path.display(),
                "cerulion_viz: bridge config msg_dirs entry is not a string — skipped"
            );
            continue;
        };
        let p = PathBuf::from(s);
        if p.is_relative() && !base.as_os_str().is_empty() {
            out.push(base.join(p));
        } else {
            out.push(p);
        }
    }
    out
}

/// [`walker_with_store`] seeded from the bridge config named by `config_path`
/// (the path half of [`walker_from_bridge_config_env`], split out so tests
/// need no process-global env mutation).
pub fn walker_from_bridge_config_path(config_path: &Path) -> FrameWalker {
    walker_with_store(&bridge_config_msg_dirs(config_path))
}

/// The sink's production walker constructor: when
/// [`BRIDGE_CONFIG_ENV`] is set (the attach auto-run exports it, absolute),
/// seed the walker from that config's `msg_dirs` store so the viz node can
/// decode the SAME store-only types the bridge transcodes; unset = the
/// builtins-only walker (today's behavior — a graph run without the bridge
/// config env has no store to point at).
pub fn walker_from_bridge_config_env() -> FrameWalker {
    walker_from_bridge_config_env_with_docs(&[])
}

/// [`walker_from_bridge_config_env`] PLUS robot-served schema-closure `docs`
/// (the remote arm): the daemon rebuilds its walker through THIS the moment a
/// schema-less remote attach fetches a custom type's `.msg` closure over the
/// network, so the fetched type becomes decodable/renderable. The base is
/// re-derived from [`BRIDGE_CONFIG_ENV`] EXACTLY as [`walker_from_bridge_config_env`]
/// derives it (the env is fixed for a process lifetime, so the rebuilt base is
/// byte-identical to the daemon's initial walker), then `docs` are folded in.
/// `docs.is_empty()` is byte-identical to [`walker_from_bridge_config_env`].
pub fn walker_from_bridge_config_env_with_docs(docs: &[SchemaDoc]) -> FrameWalker {
    let dirs = match std::env::var(BRIDGE_CONFIG_ENV) {
        Ok(path) => bridge_config_msg_dirs(Path::new(&path)),
        Err(_) => Vec::new(),
    };
    walker_with_store_and_docs(&dirs, docs)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_walker_knows_the_go2_demo_schemas() {
        let walker = builtin_walker();
        assert!(walker.knows("sensor_msgs/PointCloud2"));
        assert!(walker.knows("sensor_msgs/CompressedImage"));
        assert!(walker.knows("geometry_msgs/Twist"));
        assert!(walker.knows("std_msgs/Header"));
    }

    /// The predicate the daemon's side-load refusal is built on had
    /// no test of its own — it existed as a definition plus exactly one call
    /// site, and the e2e arm that named it could not see it (see
    /// `vizd_e2e_test::accepted_counts_what_the_walker_took_and_builtins_are_refused`).
    ///
    /// Hand oracle over the embedded registry, and the NEGATIVE arms carry the
    /// weight: neutering the predicate to `|_| true` would refuse every custom
    /// type a bag ships (the whole feature), and to `|_| false` would re-open the
    /// daemon-wide redefinition it exists to stop. Both are killed here.
    #[test]
    fn is_builtin_schema_name_matches_the_embedded_registry_and_nothing_else() {
        // Built-ins from three different packages, incl. the one the daemon's
        // doc comment names and the one the e2e impostor names.
        for q in [
            "sensor_msgs/Image",
            "geometry_msgs/Vector3",
            "std_msgs/Header",
            "nav_msgs/Path",
        ] {
            assert!(is_builtin_schema_name(q), "{q} IS a vendored built-in");
        }
        // A CUSTOM type — the class a bag legitimately ships — must pass through.
        for q in [
            "go/LowState",
            "acme/Widget",
            "offer_probe/Good",
            // A custom type in a package that ALSO holds built-ins: the match is
            // per `(pkg, Type)`, never per package, or one vendored `sensor_msgs`
            // type would blanket-refuse a robot's whole `sensor_msgs` namespace.
            "sensor_msgs/NotAVendoredType",
        ] {
            assert!(!is_builtin_schema_name(q), "{q} is NOT a built-in");
        }
        // Malformed names answer `false` rather than panicking or half-matching:
        // the input is caller-supplied over the control socket.
        for q in ["", "Image", "/Image", "sensor_msgs/", "a/b/c"] {
            assert!(
                !is_builtin_schema_name(q),
                "{q:?} is not a resolvable `pkg/Type`"
            );
        }
    }

    /// A probe definition with a constant of each kind, fixed and dynamic arrays,
    /// a bound, scalar and array defaults and a nested built-in.
    const PROBE: &str = "uint8 KIND=1\nfloat64 SCALE=1.5\nint32[3] ids [1, 2, 3]\nfloat64 x -0.0\n\
                         string<=8 label\nfloat64[] rest\nstd_msgs/Header header\n";

    /// Parse `text` as `acme/Probe`, the shape a store file or served doc takes.
    fn probe(text: &str) -> MessageSchema {
        parse_rosmsg(text, "Probe", Some("acme")).expect("test .msg parses")
    }

    /// Each parsed part of a definition decides `same_parsed_definition` on its
    /// own, while comments, spacing and a bare `Header` do not.
    #[test]
    fn same_parsed_definition_compares_each_parsed_part() {
        let base = probe(PROBE);
        let builtins = builtin_schemas();
        let index = BareBindIndex::from_schemas(builtins.iter().chain(std::iter::once(&base)));
        let same = |text: &str| same_parsed_definition(&base, &probe(text), &index);
        assert!(same(PROBE), "a definition equals itself");
        assert!(
            same(
                "# leading comment\nuint8 KIND=1  # kind\n\nfloat64 SCALE=1.5\n  int32[3] ids \
                 [1, 2, 3]\nfloat64 x -0.0\nstring<=8 label\nfloat64[] rest\nHeader header # bare\n"
            ),
            "comments, spacing and a bare Header are not differences"
        );
        for (what, from, to) in [
            ("a constant value", "KIND=1", "KIND=2"),
            ("a constant type", "uint8 KIND=1", "uint16 KIND=1"),
            ("a constant name", "KIND=1", "SORT=1"),
            ("a float constant", "SCALE=1.5", "SCALE=1.25"),
            ("a removed constant", "uint8 KIND=1\n", ""),
            (
                "a fixed array length",
                "int32[3] ids [1, 2, 3]",
                "int32[4] ids [1, 2, 3, 4]",
            ),
            ("a fixed array made dynamic", "int32[3] ids", "int32[] ids"),
            ("an array default", "[1, 2, 3]", "[1, 2, 4]"),
            (
                "a removed array default",
                "int32[3] ids [1, 2, 3]",
                "int32[3] ids",
            ),
            (
                "the sign of a zero default",
                "float64 x -0.0",
                "float64 x 0.0",
            ),
            ("a removed scalar default", "float64 x -0.0", "float64 x"),
            ("a string bound", "string<=8", "string<=9"),
            ("a removed string bound", "string<=8 label", "string label"),
            ("an array bound", "float64[] rest", "float64[<=4] rest"),
            ("an element type", "float64[] rest", "float32[] rest"),
            (
                "a field order",
                "string<=8 label\nfloat64[] rest\n",
                "float64[] rest\nstring<=8 label\n",
            ),
            (
                "a nested target",
                "std_msgs/Header header",
                "acme/Header header",
            ),
        ] {
            let changed = PROBE.replacen(from, to, 1);
            assert_ne!(changed, PROBE, "{what}: the edit applies");
            assert!(!same(&changed), "{what} is a different definition");
        }
    }

    /// Only an added entry that names a built-in and differs from it counts; a
    /// built-in name with no parsed built-in to compare against counts too.
    #[test]
    fn redefined_builtins_counts_only_differing_builtin_entries() {
        let builtins = builtin_schemas();
        let header = builtins
            .iter()
            .find(|s| s.qualified_name() == "std_msgs/Header")
            .expect("std_msgs/Header is built in")
            .clone();
        let changed = parse_rosmsg(
            "builtin_interfaces/Time stamp\nstring frame\n",
            "Header",
            Some("std_msgs"),
        )
        .expect("changed Header parses");
        let widget = probe("int32 id\n");
        let header_only = BTreeSet::from(["std_msgs/Header".to_string()]);
        let all = |added: &[MessageSchema]| -> Vec<MessageSchema> {
            builtins.iter().chain(added).cloned().collect()
        };

        let added = vec![header.clone(), widget.clone()];
        assert!(
            redefined_builtins(&builtins, &added, &all(&added)).is_empty(),
            "an unchanged copy and a custom type redefine nothing"
        );
        let added = vec![header.clone(), changed, header.clone()];
        assert_eq!(
            redefined_builtins(&builtins, &added, &all(&added)),
            header_only,
            "one differing copy among unchanged ones counts"
        );
        let added = vec![header, widget];
        assert_eq!(
            redefined_builtins(&[], &added, &all(&added)),
            header_only,
            "a built-in name with no parsed built-in counts; a custom name does not"
        );
    }

    /// Literal equality compares floats by bit pattern and never across kinds.
    #[test]
    fn literal_equality_compares_floats_by_bits() {
        let float = ScalarLiteral::Float;
        assert!(scalar_literals_equal(&float(f64::NAN), &float(f64::NAN)));
        assert!(!scalar_literals_equal(&float(-0.0), &float(0.0)));
        assert!(!scalar_literals_equal(&ScalarLiteral::Int(1), &float(1.0)));
        assert!(!scalar_literals_equal(
            &ScalarLiteral::Bool(true),
            &ScalarLiteral::Bool(false)
        ));
        assert!(!scalar_literals_equal(
            &ScalarLiteral::Str("a".to_string()),
            &ScalarLiteral::Str("b".to_string())
        ));
        assert!(default_literals_equal(
            &DefaultLiteral::Array(vec![float(f64::NAN)]),
            &DefaultLiteral::Array(vec![float(f64::NAN)])
        ));
        assert!(!default_literals_equal(
            &DefaultLiteral::Array(vec![ScalarLiteral::Int(1)]),
            &DefaultLiteral::Scalar(ScalarLiteral::Int(1))
        ));
        assert!(!default_literals_equal(
            &DefaultLiteral::Array(vec![ScalarLiteral::Int(1)]),
            &DefaultLiteral::Array(vec![ScalarLiteral::Int(1), ScalarLiteral::Int(1)])
        ));
    }

    /// Write `<store_dir>/<pkg>/msg/<Type>.msg` = `text` — a fake `.msg` store.
    fn write_store_msg(store_dir: &Path, pkg: &str, ty: &str, text: &str) {
        let dir = store_dir.join(pkg).join("msg");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join(format!("{ty}.msg")), text).unwrap();
    }

    #[test]
    fn store_only_type_becomes_walkable() {
        // Supplement B: the store-seeded walker knows a type NEITHER built-in
        // nor UNITREE — the exact acquired-type class the builtins-only walker
        // silently dropped (unknown schema_hash → warn-once → nothing renders).
        let store = tempfile::tempdir().unwrap();
        write_store_msg(store.path(), "acme", "Widget", "int32 id\nfloat64 value\n");
        let dirs = vec![store.path().to_path_buf()];

        let walker = walker_with_store(&dirs);
        assert!(walker.knows("acme/Widget"), "store type must be walkable");
        // The builtins-only walker does NOT (proves the store is load-bearing).
        assert!(!builtin_walker().knows("acme/Widget"));
        // Builtins still covered (the store ADDS, never replaces).
        assert!(walker.knows("sensor_msgs/PointCloud2"));
    }

    #[test]
    fn walker_seeds_from_bridge_config_with_config_relative_msg_dirs() {
        // Supplement B end-to-end at the path seam: a bridge config in
        // <ws>/graphs/ naming `../schemas` (the attach-emitted value) seeds the
        // walker with the <ws>/schemas store — resolved against the CONFIG
        // FILE's directory exactly as the bridge does (supplement A), so it
        // works from any CWD.
        let ws = tempfile::tempdir().unwrap();
        write_store_msg(&ws.path().join("schemas"), "acme", "Widget", "int32 id\n");
        let graphs = ws.path().join("graphs");
        std::fs::create_dir_all(&graphs).unwrap();
        let config_path = graphs.join("attach.bridge.yaml");
        std::fs::write(
            &config_path,
            "domain_id: 0\nonly_networks: []\nmsg_dirs:\n  - ../schemas\nmappings:\n  - \
             dds_topic: /widget\n    ros_type: acme/Widget\n    cerulion_topic: /go2/widget\n    \
             qos: best_effort\n",
        )
        .unwrap();

        let walker = walker_from_bridge_config_path(&config_path);
        assert!(
            walker.knows("acme/Widget"),
            "the config's ../schemas store must seed the walker"
        );

        // No-msg_dirs config = builtins-only (today's behavior, no store).
        let plain = graphs.join("plain.bridge.yaml");
        std::fs::write(&plain, "domain_id: 0\nmappings: []\n").unwrap();
        assert!(!walker_from_bridge_config_path(&plain).knows("acme/Widget"));

        // A missing/unreadable config degrades to builtins-only (loud warn),
        // never a crash.
        let gone = graphs.join("nope.bridge.yaml");
        let degraded = walker_from_bridge_config_path(&gone);
        assert!(degraded.knows("sensor_msgs/PointCloud2"));
        assert!(!degraded.knows("acme/Widget"));
    }

    /// Remote arm: a robot-served `.msg` closure doc seeds the walker so a
    /// CUSTOM type (nesting a built-in) becomes walkable AND resolvable to its wire
    /// `schema_hash` (the value the daemon feeds `register_ingress_topic`). The
    /// builtins-only walker does NOT know it (proves the doc is load-bearing).
    #[test]
    fn served_msg_doc_becomes_walkable_and_hash_resolvable() {
        let doc = SchemaDoc {
            qualified: "acme/RemoteWidget".to_string(),
            encoding: SchemaEncoding::Msg,
            // Nests a built-in (std_msgs/Header) — the base must resolve it during
            // layout computation for the custom type to become walkable.
            text: "std_msgs/Header header\nint32 id\nfloat64 value\n".to_string(),
            deps: vec![],
        };
        let walker = walker_with_store_and_docs(&[], std::slice::from_ref(&doc));
        assert!(
            walker.knows("acme/RemoteWidget"),
            "a served .msg doc makes the custom type walkable"
        );
        assert!(
            walker.schema_hash_for("acme/RemoteWidget").is_some(),
            "the seeded type resolves to the wire hash register_ingress_topic needs"
        );
        // Builtins still covered (docs ADD, never replace).
        assert!(walker.knows("sensor_msgs/PointCloud2"));
        assert!(walker.knows("std_msgs/Header"));
        // The builtins-only walker does NOT know it (the doc is load-bearing).
        assert!(!builtin_walker().knows("acme/RemoteWidget"));
        // Empty docs == the plain store walker (byte-identical behavior).
        assert!(!walker_with_store_and_docs(&[], &[]).knows("acme/RemoteWidget"));
    }

    /// A YAML-encoded served doc is warn-SKIPPED (the daemon has no workspace-YAML
    /// parser): the type stays undecodable, never a silent mis-seed.
    #[test]
    fn served_yaml_doc_is_warn_skipped() {
        let doc = SchemaDoc {
            qualified: "acme/YamlType".to_string(),
            encoding: SchemaEncoding::Yaml,
            text: "name: YamlType\nfields: []\n".to_string(),
            deps: vec![],
        };
        let walker = walker_with_store_and_docs(&[], &[doc]);
        assert!(
            !walker.knows("acme/YamlType"),
            "a YAML doc is not seeded by the viz daemon (no YAML parser)"
        );
        // Builtins unaffected.
        assert!(walker.knows("sensor_msgs/PointCloud2"));
    }

    /// The env-based rebuild path folds docs over the builtins base when no bridge
    /// config env is set (the daemon's schema-less-remote-attach rebuild seam).
    #[test]
    fn env_with_docs_folds_docs_over_builtins() {
        // No DDS_BRIDGE_CONFIG in this test's env → base is builtins-only.
        std::env::remove_var(BRIDGE_CONFIG_ENV);
        let doc = SchemaDoc {
            qualified: "acme/EnvWidget".to_string(),
            encoding: SchemaEncoding::Msg,
            text: "int32 id\n".to_string(),
            deps: vec![],
        };
        let walker = walker_from_bridge_config_env_with_docs(&[doc]);
        assert!(walker.knows("acme/EnvWidget"), "env rebuild folds the doc");
        assert!(walker.knows("geometry_msgs/Twist"), "builtins base intact");
        // Empty docs == the plain env walker.
        assert!(!walker_from_bridge_config_env_with_docs(&[]).knows("acme/EnvWidget"));
    }
}
