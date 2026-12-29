// SPDX-License-Identifier: AGPL-3.0-only
//! Pure workspace schema loading and settling over `schemas/*.yaml` and
//! `schemas/<pkg>/msg/*.msg`, shared by `cerulion_core::dynamic::SchemaSet`
//! and `native_ros2_messages/build.rs`.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use crate::layout::LayoutResolver;
use crate::nested_index::NestedIndex;
use crate::resolve::{composed_overflow_indices, resolve_fixed_nested};
use crate::rosmsg_parser::parse_rosmsg as parse_rosmsg_raw;
use crate::schema::{FieldType, MessageSchema};
use crate::schema_yaml::{parse_yaml_schemas, validate_fixed_lengths, SchemaLoadError};

/// Settled schemas, file/shadow warnings, and resolution warnings returned by
/// workspace schema loaders.
pub type WorkspaceLoadOutput = (Vec<MessageSchema>, Vec<String>, Vec<String>);

/// Load and settle a workspace's schemas (`<workspace>/schemas/*.yaml` plus
/// `<workspace>/schemas/<pkg>/msg/*.msg`) without built-in overlays.
///
/// Returns `(settled_unresolved_schemas, file_and_shadow_warnings, resolution_warnings)`.
/// The returned schemas preserve insertion order and unresolved IR so a caller
/// can either build a `FrameWalker` over them or feed them straight into
/// `resolve_fixed_nested` and `generate_schema`.
pub fn load_workspace_dir(workspace: &Path) -> Result<WorkspaceLoadOutput, SchemaLoadError> {
    let (schemas, file_warnings) = read_workspace_schemas(workspace)?;
    Ok(settle_workspace_schemas(schemas, file_warnings))
}

/// Load and settle a workspace's schemas layered on top of `builtins`
/// (typically the vendored ROS 2 `.msg` corpus).
///
/// A workspace schema whose qualified name matches a built-in shadows that
/// built-in; when a package-less YAML twin shadows a packaged built-in,
/// dependents bound to the shadowed definition are dropped transitively with
/// warnings, matching `SchemaSet::from_workspace_with_builtins`.
///
/// Returns `(settled_unresolved_schemas, file_and_shadow_warnings, resolution_warnings)`.
pub fn load_workspace_with_builtins(
    workspace: &Path,
    builtins: Vec<MessageSchema>,
) -> Result<WorkspaceLoadOutput, SchemaLoadError> {
    let (workspace_schemas, mut warnings) = read_workspace_schemas(workspace)?;
    let workspace_names: BTreeSet<String> = workspace_schemas
        .iter()
        .map(MessageSchema::qualified_name)
        .collect();
    let (shadowed, mut schemas): (Vec<MessageSchema>, Vec<MessageSchema>) = builtins
        .into_iter()
        .partition(|builtin| workspace_names.contains(&builtin.qualified_name()));
    let mut shadow_warnings = Vec::new();
    for schema in &shadowed {
        shadow_warnings.push(format!(
            "workspace schema '{}' shadows the built-in definition of the same name",
            schema.qualified_name()
        ));
    }
    schemas.extend(workspace_schemas);
    let shadowed = fully_removed(&schemas, shadowed);
    if !shadowed.is_empty() {
        let kind_of = |schema: &MessageSchema| {
            if workspace_names.contains(&schema.qualified_name()) {
                "workspace"
            } else {
                "built-in"
            }
        };
        drop_dependents(
            &mut schemas,
            shadowed,
            &kind_of,
            "shadowed",
            &mut shadow_warnings,
        );
    }
    warnings.extend(shadow_warnings);
    Ok(settle_workspace_schemas(schemas, warnings))
}

/// Parse one ROS 2 `.msg` using [`crate::parse_rosmsg`], plus
/// [`validate_fixed_lengths`] and the declared-size gate.
pub fn parse_rosmsg_checked(
    text: &str,
    name: &str,
    package: Option<&str>,
) -> Result<MessageSchema, SchemaLoadError> {
    let schema = parse_rosmsg_raw(text, name, package).map_err(|e| SchemaLoadError::Rosmsg {
        name: name.to_string(),
        detail: e.to_string(),
    })?;
    for field in &schema.fields {
        validate_fixed_lengths(name, &field.name, &field.field_type)?;
    }
    check_representable(schema)
}

fn read_workspace_schemas(
    workspace: &Path,
) -> Result<(Vec<MessageSchema>, Vec<String>), SchemaLoadError> {
    let mut yaml = Vec::new();
    let mut store = Vec::new();
    let mut file_warnings = Vec::new();
    let schemas_dir = workspace.join("schemas");
    match std::fs::metadata(&schemas_dir) {
        Ok(_) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            tracing::debug!(target: "cerulion_core::dynamic::schema_set", dir = %schemas_dir.display(), "no schemas/ directory");
            return Ok((yaml, file_warnings));
        }
        Err(e) => return Err(io_err(&schemas_dir, &e)),
    }

    for path in sorted_entries(&schemas_dir)? {
        if path.extension().and_then(|e| e.to_str()) == Some("yaml") && path.is_file() {
            match std::fs::read_to_string(&path).map_err(|e| io_err(&path, &e)) {
                Ok(text) => match parse_yaml_checked(&text) {
                    Ok(parsed) => yaml.extend(parsed),
                    Err(e) => file_warnings.push(skip_warning(&path, &e)),
                },
                Err(e) => file_warnings.push(skip_warning(&path, &e)),
            }
        } else if path.is_dir() {
            let Some(pkg) = path.file_name().and_then(|s| s.to_str()) else {
                continue;
            };
            let msg_dir = path.join("msg");
            match std::fs::metadata(&msg_dir) {
                Ok(meta) if meta.is_dir() => {}
                Ok(_) => continue,
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => continue,
                Err(e) => return Err(io_err(&msg_dir, &e)),
            }
            for msg_path in sorted_entries(&msg_dir)? {
                if msg_path.extension().and_then(|e| e.to_str()) != Some("msg") {
                    continue;
                }
                let Some(stem) = msg_path.file_stem().and_then(|s| s.to_str()) else {
                    continue;
                };
                match std::fs::read_to_string(&msg_path).map_err(|e| io_err(&msg_path, &e)) {
                    Ok(text) => match parse_rosmsg_checked(&text, stem, Some(pkg)) {
                        Ok(schema) => store.push(schema),
                        Err(e) => file_warnings.push(skip_warning(&msg_path, &e)),
                    },
                    Err(e) => file_warnings.push(skip_warning(&msg_path, &e)),
                }
            }
        }
    }

    let yaml_names: BTreeSet<String> = yaml.iter().map(MessageSchema::qualified_name).collect();
    let (shadowed, store): (Vec<MessageSchema>, Vec<MessageSchema>) = store
        .into_iter()
        .partition(|s| yaml_names.contains(&s.qualified_name()));
    for schema in &shadowed {
        file_warnings.push(format!(
            "workspace YAML schema '{}' shadows the .msg store definition of the same name",
            schema.qualified_name()
        ));
    }
    let mut schemas = yaml;
    schemas.extend(store);
    if !shadowed.is_empty() {
        drop_dependents(
            &mut schemas,
            shadowed,
            &|_| "workspace",
            "shadowed",
            &mut file_warnings,
        );
    }
    Ok((schemas, file_warnings))
}

/// Settle `schemas` by repeatedly dropping composed fixed-section overflows
/// and wire-oversized reachable layouts along with their transitive dependents.
fn settle_workspace_schemas(
    mut schemas: Vec<MessageSchema>,
    mut file_warnings: Vec<String>,
) -> (Vec<MessageSchema>, Vec<String>, Vec<String>) {
    loop {
        let bad = composed_overflow_indices(&schemas);
        if !bad.is_empty() {
            let mut removed = Vec::new();
            for &i in bad.iter().rev() {
                let schema = schemas.remove(i);
                file_warnings.push(format!(
                    "skipped workspace schema '{}': composed fixed section (after fixed-nested inlining) overflows usize (the rest still load)",
                    schema.qualified_name()
                ));
                removed.push(schema);
            }
            let rejected = fully_removed(&schemas, removed);
            drop_dependents(
                &mut schemas,
                rejected,
                &|_| "workspace",
                "skipped",
                &mut file_warnings,
            );
            continue;
        }
        let (over, warnings) = reachable_wire_oversized_indices(&schemas);
        if over.is_empty() {
            return (schemas, file_warnings, warnings);
        }
        let mut removed = Vec::new();
        for &i in over.iter().rev() {
            let schema = schemas.remove(i);
            file_warnings.push(format!(
                "skipped workspace schema '{}': frame prefix exceeds the u32 wire total_size (the rest still load)",
                schema.qualified_name()
            ));
            removed.push(schema);
        }
        let rejected = fully_removed(&schemas, removed);
        drop_dependents(
            &mut schemas,
            rejected,
            &|_| "workspace",
            "skipped",
            &mut file_warnings,
        );
    }
}

/// Compute the ascending indices of schemas in `schemas` whose layout is
/// reachable by name or by hash and whose frame prefix exceeds `u32::MAX`,
/// mirroring `FrameWalker::wire_oversized` without constructing a walker.
fn reachable_wire_oversized_indices(schemas: &[MessageSchema]) -> (Vec<usize>, Vec<String>) {
    let mut resolved = schemas.to_vec();
    let warnings = resolve_fixed_nested(&mut resolved);
    let (mut resolver, _) = LayoutResolver::new(resolved);
    let index = NestedIndex::from_schemas(resolver.schemas());

    let mut slot_of: Vec<Option<usize>> = Vec::with_capacity(resolver.schemas().len());
    let mut slot_layouts = Vec::new();
    let mut by_name: BTreeMap<String, usize> = BTreeMap::new();
    let mut active = Vec::new();

    for idx in 0..resolver.schemas().len() {
        let Ok(layout) = resolver.layout_at(idx) else {
            slot_of.push(None);
            continue;
        };
        let schema = &resolver.schemas()[idx];
        let slot = slot_layouts.len();
        slot_of.push(Some(slot));
        if index.is_active(schema, idx) {
            active.push(slot);
        }
        if resolver.index_of(&layout.qualified_name) == Some(idx) {
            by_name.insert(layout.qualified_name.clone(), slot);
        }
        slot_layouts.push(layout);
    }

    active.sort_by_key(|&slot| {
        let qname = slot_layouts[slot].qualified_name.as_str();
        (qname, by_name.get(qname) != Some(&slot), slot)
    });
    let mut by_hash: BTreeMap<u64, usize> = BTreeMap::new();
    for slot in active {
        by_hash
            .entry(slot_layouts[slot].schema_hash)
            .or_insert(slot);
    }

    let reachable: BTreeSet<usize> = by_name.values().chain(by_hash.values()).copied().collect();
    let over = slot_of
        .iter()
        .enumerate()
        .filter_map(|(idx, slot)| {
            let slot = (*slot)?;
            let layout = &slot_layouts[slot];
            (reachable.contains(&slot) && layout.frame_prefix_exceeds_wire()).then_some(idx)
        })
        .collect();
    (over, warnings)
}

fn io_err(path: &Path, e: &std::io::Error) -> SchemaLoadError {
    SchemaLoadError::Io {
        path: path.display().to_string(),
        detail: e.to_string(),
    }
}

fn skip_warning(path: &Path, e: &SchemaLoadError) -> String {
    format!(
        "skipped workspace schema file '{}': {e} (the rest still load)",
        path.display()
    )
}

fn sorted_entries(dir: &Path) -> Result<Vec<std::path::PathBuf>, SchemaLoadError> {
    let mut paths: Vec<std::path::PathBuf> = std::fs::read_dir(dir)
        .map_err(|e| io_err(dir, &e))?
        .map(|entry| entry.map(|d| d.path()).map_err(|e| io_err(dir, &e)))
        .collect::<Result<_, _>>()?;
    paths.sort();
    Ok(paths)
}

fn parse_yaml_checked(yaml: &str) -> Result<Vec<MessageSchema>, SchemaLoadError> {
    parse_yaml_schemas(yaml)?
        .into_iter()
        .map(check_representable)
        .collect()
}

fn check_representable(schema: MessageSchema) -> Result<MessageSchema, SchemaLoadError> {
    match schema.checked_wire_fixed_size() {
        Ok(_) => Ok(schema),
        Err(detail) => Err(SchemaLoadError::SchemaNotWireRepresentable {
            schema: schema.qualified_name(),
            detail,
        }),
    }
}

type SchemaKey = (Option<String>, String);

fn key_of(schema: &MessageSchema) -> SchemaKey {
    (schema.package.clone(), schema.name.clone())
}

fn qualified(key: &SchemaKey) -> String {
    match &key.0 {
        Some(pkg) => format!("{pkg}/{}", key.1),
        None => key.1.clone(),
    }
}

fn fully_removed(schemas: &[MessageSchema], removed: Vec<MessageSchema>) -> Vec<MessageSchema> {
    let surviving: BTreeSet<SchemaKey> = schemas.iter().map(key_of).collect();
    removed
        .into_iter()
        .filter(|r| !surviving.contains(&key_of(r)))
        .collect()
}

/// Remove every schema in `schemas` that references a `rejected` one,
/// transitively, pushing one warning per removal.
#[doc(hidden)]
pub fn drop_dependents(
    schemas: &mut Vec<MessageSchema>,
    rejected: Vec<MessageSchema>,
    kind_of: &dyn Fn(&MessageSchema) -> &'static str,
    mut cause: &str,
    warnings: &mut Vec<String>,
) {
    let mut rejected: BTreeSet<SchemaKey> = rejected.iter().map(key_of).collect();
    let known: BTreeSet<SchemaKey> = schemas
        .iter()
        .map(key_of)
        .chain(rejected.iter().cloned())
        .collect();
    loop {
        let before = schemas.len();
        let mut newly = BTreeSet::new();
        schemas.retain(|schema| {
            let Some(target) = schema
                .fields
                .iter()
                .find_map(|f| rejected_reference(&f.field_type, schema, &known, &rejected))
            else {
                return true;
            };
            let q = schema.qualified_name();
            let kind = kind_of(schema);
            let target = qualified(&target);
            warnings.push(format!(
                "skipped {kind} schema '{q}': it references {cause} schema '{target}' (the rest still load)"
            ));
            newly.insert(key_of(schema));
            false
        });
        if schemas.len() == before {
            return;
        }
        rejected.extend(newly);
        cause = "skipped";
    }
}

fn rejected_reference(
    ty: &FieldType,
    owner: &MessageSchema,
    known: &BTreeSet<SchemaKey>,
    rejected: &BTreeSet<SchemaKey>,
) -> Option<SchemaKey> {
    match ty {
        FieldType::Nested {
            schema_name,
            package,
            ..
        } => bind_reference(
            schema_name,
            package.as_deref(),
            owner.package.as_deref(),
            known,
        )
        .filter(|target| rejected.contains(target)),
        FieldType::FixedArray { element_type, .. } | FieldType::DynamicArray { element_type } => {
            rejected_reference(element_type, owner, known, rejected)
        }
        _ => None,
    }
}

fn bind_reference(
    name: &str,
    package: Option<&str>,
    parent_package: Option<&str>,
    known: &BTreeSet<SchemaKey>,
) -> Option<SchemaKey> {
    let keyed = |pkg: Option<&str>| (pkg.map(str::to_string), name.to_string());
    if package.is_some() {
        let exact = keyed(package);
        return known.contains(&exact).then_some(exact);
    }
    let local = keyed(parent_package);
    if known.contains(&local) {
        return Some(local);
    }
    if name == "Header" {
        let header = (Some("std_msgs".to_string()), "Header".to_string());
        if known.contains(&header) {
            return Some(header);
        }
    }
    let mut matches = known.iter().filter(|k| k.1 == name);
    match (matches.next(), matches.next()) {
        (Some(only), None) => Some(only.clone()),
        _ => None,
    }
}
