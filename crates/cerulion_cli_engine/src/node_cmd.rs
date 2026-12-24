// SPDX-License-Identifier: AGPL-3.0-only
//! Node commands: create, delete, modify, build, stage, run, list, info.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use cerulion_core::graph::node::{BackpressurePolicy, MacroPolicy};

use crate::error::{CliError, CliResult};
use crate::node_metadata::{parse_node_metadata, NodeMetadata, PortDef, PORT_SCHEMAS_MARKER};
pub use crate::py_modify::{PythonNodeEdit, PythonPolicyEdit};
use crate::system_deps;
use crate::templates;
use crate::utils;
use crate::workspace_lock::WorkspaceLock;
use crate::{py_modify, schema_cmd};

fn acquire_workspace_lock(dir: &Path) -> CliResult<(WorkspaceLock, std::path::PathBuf)> {
    let root = dir.parent().ok_or_else(|| {
        CliError::Validation(format!(
            "workspace directory has no parent: {}",
            dir.display()
        ))
    })?;
    let lock = WorkspaceLock::acquire_and_track_gitignore(root)?;
    let canonical_dir = match dir.canonicalize() {
        Ok(path) => path,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
            let parent = dir.parent().ok_or_else(|| {
                CliError::Validation(format!(
                    "workspace directory has no parent: {}",
                    dir.display()
                ))
            })?;
            let file_name = dir.file_name().ok_or_else(|| {
                CliError::Validation(format!(
                    "workspace directory has no name: {}",
                    dir.display()
                ))
            })?;
            parent.canonicalize()?.join(file_name)
        }
        Err(error) => return Err(error.into()),
    };
    Ok((lock, canonical_dir))
}

/// Inputs the scaffold marks `trigger=True`: the data-trigger input, or every
/// input of a sync node (the aligned set).
fn python_trigger_inputs(policy: Option<&MacroPolicy>, inputs: &[(String, String)]) -> Vec<String> {
    match policy {
        Some(MacroPolicy::DataTrigger { input_name }) => vec![input_name.clone()],
        Some(MacroPolicy::Sync { .. } | MacroPolicy::UnboundedSync) => {
            inputs.iter().map(|(name, _)| name.clone()).collect()
        }
        _ => Vec::new(),
    }
}

/// Options for `node_create` controlling port declarations and template style.
#[derive(Debug, Default)]
pub struct NodeCreateOptions {
    /// Output ports: `(schema, name)` pairs (e.g. `("sensor_msgs::Image", "image")`).
    /// Schemas may be qualified (`pkg/Type` or `pkg::Type`) or BARE
    /// (`Vector3`) — bare names are resolved at create time via
    /// [`schema_cmd::resolve_port_schema`]: workspace
    /// schemas win, a unique built-in short name qualifies, and
    /// ambiguous/unknown names error before anything is created.
    pub outputs: Vec<(String, String)>,
    /// Input ports: `(schema, name)` pairs (same schema resolution
    /// as `outputs`).
    pub inputs: Vec<(String, String)>,
    /// Trigger port name (must match one of the input port names).
    pub trigger: Option<String>,
    /// Use the legacy raw FFI template instead of `#[cerulion_node]` macro.
    pub raw_ffi: bool,
    /// Authoring language for the generated node.
    pub language: NodeLanguage,
}

/// Supported node authoring languages.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NodeLanguage {
    /// Rust macro node.
    #[default]
    Rust,
    /// Embedded-CPython node.
    Python,
}

/// Create a new node type in the workspace — convenience wrapper.
///
/// This convenience function exists so callers that just want a
/// node *skeleton* (typically tests, programmatic scaffolding, or
/// the TUI's "new node" affordance) can create one without having
/// to construct a [`NodeCreateOptions`] or pick a starter policy.
///
/// **Bootstrap default**: when `policy` is `None`, this function
/// supplies `Some(MacroPolicy::Period { period_ms: 100 })` before
/// dispatching to [`node_create_with_options`]. The default is
/// emitted explicitly here (rather than buried as a fallback inside
/// the template generator) so the convenience is documented at the
/// API boundary, not hidden. Callers who want strict
/// "0 inputs → error" semantics (matching the CLI's
/// `resolve_create_policy`) should use [`node_create_with_options`]
/// directly and pass `policy = None` themselves.
pub fn node_create(
    nodes_dir: &Path,
    workspace_cargo_toml: &Path,
    node_type: &str,
    policy: Option<cerulion_core::MacroPolicy>,
) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    let bootstrap_policy = policy.or(Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }));
    node_create_with_options(
        &nodes_dir,
        workspace_cargo_toml,
        node_type,
        bootstrap_policy,
        &NodeCreateOptions::default(),
    )
}

/// Create a new node type with full port and template options —
/// strict variant.
///
/// Unlike [`node_create`], this function rejects the shape
/// `policy = None && options.inputs.is_empty() && options.trigger.is_none()`
/// at the API boundary: such a node would have no firing rule
/// (the macro would expand to `#[cerulion_node]` with no inputs
/// and no policy attribute, failing
/// `validate_trigger_inference`). The CLI's `resolve_create_policy`
/// already errors on this shape at the user surface; mirroring the
/// check here keeps the engine API and CLI contracts aligned so
/// future direct-engine callers (other tooling, plugins) cannot
/// accidentally create an unfirable node.
///
/// Port schemas in `options` may be bare (`Vector3`) — they are
/// resolved via [`schema_cmd::resolve_port_schema`] BEFORE any
/// filesystem mutation, so an ambiguous/unknown name
/// errors with no node directory created. See
/// [`NodeCreateOptions::outputs`] for the resolution rules.
pub fn node_create_with_options(
    nodes_dir: &Path,
    workspace_cargo_toml: &Path,
    node_type: &str,
    policy: Option<cerulion_core::MacroPolicy>,
    options: &NodeCreateOptions,
) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    let canonical_workspace_cargo_toml = workspace_cargo_toml.canonicalize()?;
    utils::validate_node_type(node_type)?;
    if options.language == NodeLanguage::Python && options.raw_ffi {
        return Err(CliError::Validation(
            "--raw-ffi applies to Rust nodes only; Python nodes always use the embedded-CPython template"
                .to_string(),
        ));
    }
    let policy = if options.language == NodeLanguage::Python && policy.is_none() {
        match options.trigger.as_deref() {
            Some(input_name) => Some(cerulion_core::MacroPolicy::DataTrigger {
                input_name: input_name.to_string(),
            }),
            None => {
                return Err(CliError::Validation(
                    "Python nodes need a trigger policy: pass -T SCHEMA NAME or --policy SPEC"
                        .to_string(),
                ));
            }
        }
    } else {
        policy
    };

    if policy.is_none() && options.inputs.is_empty() && options.trigger.is_none() {
        return Err(CliError::Validation(
            "node_create_with_options requires a trigger policy when no inputs are \
             declared: pass Some(MacroPolicy::Period { period_ms: N }), \
             Some(MacroPolicy::External), or declare at least one input via \
             `NodeCreateOptions::inputs`. For a quick skeleton, use `node_create` \
             which supplies a 100ms period default."
                .to_string(),
        ));
    }

    // Reject duplicate input port names. Two entries in
    // `options.inputs` with the same name would generate a `lib.rs`
    // declaring the field twice, which fails `cargo build` with an
    // opaque "duplicate field" error. Catch it here for a clear
    // diagnostic. The CLI's `NodeAction::Create` handler also
    // guards against `-T` and `-i` colliding on the same name —
    // mirror that gate at the engine API boundary per the
    // CLI-vs-engine contract alignment rule, so future direct
    // engine callers don't bypass it.
    //
    // Outputs are fields of the same generated struct, so the same holds for
    // two outputs of one name and, in the macro template, for an output named
    // like an input. The raw-FFI template declares no fields: it keeps inputs
    // and outputs in separate metadata lists, so a shared name is legal there.
    {
        let mut seen: std::collections::HashSet<&str> = std::collections::HashSet::new();
        for (_, name) in &options.inputs {
            if !seen.insert(name.as_str()) {
                return Err(CliError::Validation(format!(
                    "duplicate input port name '{name}' in NodeCreateOptions::inputs. \
                     Each input port name must be unique."
                )));
            }
        }
        let mut outputs: std::collections::HashSet<&str> = std::collections::HashSet::new();
        for (_, name) in &options.outputs {
            if !outputs.insert(name.as_str()) {
                return Err(CliError::Validation(format!(
                    "duplicate output port name '{name}' in NodeCreateOptions::outputs. \
                     Each output port name must be unique."
                )));
            }
            if !options.raw_ffi && seen.contains(name.as_str()) {
                return Err(CliError::Validation(format!(
                    "port name '{name}' is declared as both an input and an output. \
                     Every port of a node needs its own name."
                )));
            }
        }
    }
    if options.language == NodeLanguage::Python {
        let sync_policy = match policy {
            Some(MacroPolicy::Sync { .. }) => Some("sync_window_ms"),
            Some(MacroPolicy::UnboundedSync) => Some("unbounded_sync"),
            _ => None,
        };
        if let Some(key) = sync_policy.filter(|_| options.inputs.len() < 2) {
            return Err(CliError::Validation(format!(
                "a {key} Python node aligns two or more inputs: repeat `-i SCHEMA NAME` for each"
            )));
        }
        for (_, name) in options.inputs.iter().chain(options.outputs.iter()) {
            utils::validate_python_identifier(name)?;
        }
        if let Some(name) = &options.trigger {
            utils::validate_python_identifier(name)?;
            if !options.inputs.iter().any(|(_, input)| input == name) {
                return Err(CliError::Validation(format!(
                    "trigger '{name}' does not name an input port"
                )));
            }
        }
        if options.trigger.is_some() && !matches!(policy, Some(MacroPolicy::DataTrigger { .. })) {
            return Err(CliError::Validation(
                "-T declares a data-trigger input and conflicts with this Python node policy"
                    .to_string(),
            ));
        }
        if let Some(MacroPolicy::DataTrigger { input_name }) = policy.as_ref() {
            if !options.inputs.iter().any(|(_, input)| input == input_name) {
                return Err(CliError::Validation(format!(
                    "data_trigger policy input '{input_name}' does not name an input port"
                )));
            }
            if let Some(name) = options.trigger.as_ref().filter(|name| *name != input_name) {
                return Err(CliError::Validation(format!(
                    "trigger '{name}' conflicts with data_trigger policy input '{input_name}'"
                )));
            }
        }
    }

    let node_dir = nodes_dir.join(node_type);
    if node_dir.exists() {
        return Err(CliError::NodeExists {
            node_type: node_type.to_string(),
        });
    }

    let inputs = options.inputs.clone();
    let outputs = options.outputs.clone();

    // Resolve every port schema BEFORE any filesystem
    // mutation, so a bare built-in name (`Vector3`) scaffolds a
    // resolvable import (`geometry_msgs/Vector3`) instead of the
    // E0432 `use Vector3;`, and an ambiguous/unknown name errors
    // with NO node directory created. Workspace schemas win (bare
    // workspace names pass through unchanged) and the resolver is
    // idempotent, so callers already passing qualified names see
    // byte-identical output. The CLI resolves the same args
    // pre-call for its user-facing breadcrumbs; this is the
    // engine-boundary enforcement backstop (per the CLI-vs-engine
    // contract alignment rule), so direct engine callers get the
    // same contract.
    let schemas_dir = workspace_schemas_dir(&nodes_dir);
    let mut metadata = NodeMetadata::new(node_type, policy.clone());
    for (schema, name) in &outputs {
        let resolved = schema_cmd::resolve_port_schema(&schemas_dir, schema)?;
        // A `.msg` store type types a Rust port only where the workspace
        // generates its messages: refuse otherwise BEFORE any filesystem
        // mutation (see `refuse_store_port_scaffold`). A Python port reads
        // the store through `cerulion.msgs`.
        if options.language != NodeLanguage::Python {
            schema_cmd::refuse_store_port_scaffold(&resolved, schema, &schemas_dir)?;
        }
        metadata.outputs.push(PortDef {
            name: name.clone(),
            schema: Some(resolved.schema),
            schema_alternatives: Vec::new(),
            trigger: false,
            backpressure: BackpressurePolicy::DropOldest,
        });
    }
    for (schema, name) in &inputs {
        let resolved = schema_cmd::resolve_port_schema(&schemas_dir, schema)?;
        if options.language != NodeLanguage::Python {
            schema_cmd::refuse_store_port_scaffold(&resolved, schema, &schemas_dir)?;
        }
        // `node create` scaffolds plain (non-trigger) inputs. A
        // trigger input is ADDED later via `node modify -T/--trigger-input
        // SCHEMA NAME` (a new `#[input(trigger)]` field); promoting an
        // EXISTING plain input is a source edit (or `--policy
        // data_trigger=NAME`).
        metadata.inputs.push(PortDef {
            name: name.clone(),
            schema: Some(resolved.schema),
            schema_alternatives: Vec::new(),
            trigger: false,
            backpressure: BackpressurePolicy::DropOldest,
        });
    }

    let python = options.language == NodeLanguage::Python;
    let python_inputs = metadata
        .inputs
        .iter()
        .map(|port| {
            let schema = port.schema.clone().ok_or_else(|| {
                CliError::Validation(format!(
                    "Python nodes require a schema for port '{}'",
                    port.name
                ))
            })?;
            Ok((port.name.clone(), schema))
        })
        .collect::<CliResult<Vec<(String, String)>>>()?;
    let python_outputs = metadata
        .outputs
        .iter()
        .map(|port| {
            let schema = port.schema.clone().ok_or_else(|| {
                CliError::Validation(format!(
                    "Python nodes require a schema for port '{}'",
                    port.name
                ))
            })?;
            Ok((port.name.clone(), schema))
        })
        .collect::<CliResult<Vec<(String, String)>>>()?;
    let python_pynode_path = python
        .then(crate::workspace::find_pynode_crate)
        .transpose()?;
    let python_paths = python
        .then(|| python_paths_for_new_node(&node_dir, node_type))
        .transpose()?;

    let src_dir = node_dir.join("src");
    std::fs::create_dir_all(&src_dir)?;

    // Generate Cargo.toml
    let python_node_dir = node_dir
        .canonicalize()
        .unwrap_or_else(|_| node_dir.clone())
        .display()
        .to_string();
    std::fs::write(
        node_dir.join("Cargo.toml"),
        if python {
            templates::generate_python_cargo_toml(
                node_type,
                &python_pynode_path
                    .as_ref()
                    .expect("python path validated above")
                    .display()
                    .to_string(),
            )
        } else {
            templates::generate_cargo_toml(node_type)
        },
    )?;

    // Generate lib.rs — macro template by default, raw FFI with --raw-ffi
    let lib_source = if python {
        let policy = policy.as_ref().expect("Python policy validated above");
        let python_policy_json =
            serde_json::json!(cerulion_core::graph::node::PolicyJson::from(policy));
        templates::generate_python_lib_rs(
            &python_node_dir,
            &python_inputs,
            &python_outputs,
            &python_policy_json,
            &python_paths
                .as_ref()
                .expect("Python paths prepared above")
                .site_paths,
        )
        .map_err(|error| {
            CliError::Validation(format!("failed to serialize Python metadata: {error}"))
        })?
    } else if options.raw_ffi {
        templates::generate_lib_rs(&metadata)
    } else {
        templates::generate_macro_lib_rs(&metadata, options.trigger.as_deref())
    };
    std::fs::write(src_dir.join("lib.rs"), lib_source)?;
    if python {
        std::fs::write(
            node_dir.join("build.rs"),
            templates::generate_python_build_rs(
                &python_paths
                    .as_ref()
                    .expect("Python paths prepared above")
                    .libdir,
            ),
        )?;
        std::fs::write(
            node_dir.join("node.py"),
            templates::generate_python_node_py(
                &python_inputs,
                &python_outputs,
                policy.as_ref().expect("Python policy validated above"),
                &python_trigger_inputs(policy.as_ref(), &python_inputs),
            ),
        )?;
    }

    // Update workspace Cargo.toml members
    add_workspace_member(&canonical_workspace_cargo_toml, node_type)?;

    tracing::info!(node_type = %node_type, "node created");
    Ok(())
}

/// Resolve the trigger policy for `cerulion node create` (and `cerulion-wsd`'s `node.create`) from the
/// `--policy` flag, the `-T` flag, and the regular `-i` inputs.
///
/// Defaulting rules (when `--policy` is absent):
/// - `-T` set: `DataTrigger { input_name: <T's name> }`
///   (an explicit `-T` declares the trigger, so the policy is
///   threaded through as `data_trigger=NAME`).
/// - 0 inputs (no `-i` and no `-T`): error, a source-only node
///   must declare a non-data policy explicitly
///   (`--policy period_ms=N` or `--policy external`).
/// - 1+ inputs via `-i` only: `None` (the source emits no
///   node-level policy attribute; the runtime fires on any input
///   arrival and emits a warning at graph-build time so the
///   user notices). The warning is intentional: a user might want
///   a different policy (Sync, data_trigger on a
///   specific input), and silence would let unintended firing
///   behavior ship.
///
/// When `--policy` is present:
/// - `--policy data_trigger=NAME` and `-T NAME'` must agree on the
///   trigger input.
/// - `--policy data_trigger=NAME` requires NAME to match exactly
///   one of the `-i` or `-T` inputs.
/// - Non-data policies (Period/Sync/External) ignore the
///   `-T` / `-i` set and use the explicit policy as-is. `-T` is
///   incompatible with non-data policies, so the caller errors.
pub fn resolve_create_policy(
    explicit: Option<&cerulion_core::MacroPolicy>,
    trigger_input: Option<&(String, String)>,
    regular_inputs: &[(String, String)],
) -> CliResult<Option<cerulion_core::MacroPolicy>> {
    use cerulion_core::MacroPolicy;
    match (explicit, trigger_input) {
        (Some(MacroPolicy::DataTrigger { input_name }), Some((_, t_name))) => {
            if input_name != t_name {
                return Err(CliError::Validation(format!(
                    "`--policy data_trigger={input_name}` and `-T <SCHEMA> {t_name}` disagree \
                     on the trigger input"
                )));
            }
            Ok(Some(MacroPolicy::DataTrigger {
                input_name: input_name.clone(),
            }))
        }
        (Some(_non_data), Some(_)) => Err(CliError::Validation(
            "`-T` declares a data-trigger input, which conflicts with a non-data `--policy`. \
             Drop `-T` or change the policy."
                .to_string(),
        )),
        (Some(MacroPolicy::DataTrigger { input_name }), None) => {
            let matches_input = regular_inputs.iter().any(|(_, n)| n == input_name);
            if !matches_input {
                return Err(CliError::Validation(format!(
                    "`--policy data_trigger={input_name}` requires `-i SCHEMA {input_name}` \
                     (or `-T SCHEMA {input_name}`) to declare the trigger input"
                )));
            }
            Ok(Some(MacroPolicy::DataTrigger {
                input_name: input_name.clone(),
            }))
        }
        (Some(p), None) => Ok(Some(p.clone())),
        (None, Some((_, name))) => Ok(Some(MacroPolicy::DataTrigger {
            input_name: name.clone(),
        })),
        (None, None) => {
            if regular_inputs.is_empty() {
                Err(CliError::Validation(
                    "source-only nodes (no `-i` or `-T`) must declare a non-data trigger policy. \
                     Pass `--policy period_ms=N` or `--policy external`."
                        .to_string(),
                ))
            } else {
                // 1+ inputs with no explicit `--policy` or `-T`:
                // emit no node-level policy attribute. The runtime
                // fires on any input arrival and emits a warning
                // at graph-build time so the user notices and can
                // pick a more specific policy if desired.
                Ok(None)
            }
        }
    }
}

/// Delete a node type from the workspace.
pub fn node_delete(
    nodes_dir: &Path,
    workspace_cargo_toml: &Path,
    node_type: &str,
) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    let workspace_cargo_toml = workspace_cargo_toml.canonicalize()?;
    let node_dir = nodes_dir.join(node_type);
    if !node_dir.exists() {
        return Err(CliError::NodeNotFound {
            node_type: node_type.to_string(),
        });
    }

    std::fs::remove_dir_all(&node_dir)?;
    remove_workspace_member(&workspace_cargo_toml, node_type)?;

    tracing::info!(node_type = %node_type, "node deleted");
    Ok(())
}

/// Apply one Python transaction. Returns `None` for Rust nodes, or whether
/// the Python source changed.
pub fn node_modify_python(
    nodes_dir: &Path,
    node_type: &str,
    edit: PythonNodeEdit<'_>,
) -> CliResult<Option<bool>> {
    utils::validate_node_type(node_type)?;
    if !nodes_dir.join(node_type).join("node.py").is_file() {
        return Ok(None);
    }
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    let node_dir = nodes_dir.join(node_type);
    if !node_dir.join("node.py").is_file() {
        return Ok(None);
    }
    modify_python_node(&nodes_dir, &node_dir, edit).map(Some)
}

fn modify_python_node(
    nodes_dir: &Path,
    node_dir: &Path,
    edit: PythonNodeEdit<'_>,
) -> CliResult<bool> {
    py_modify::edit_file(
        &resolve_python(node_dir),
        &node_dir.join("node.py"),
        &workspace_schemas_dir(nodes_dir),
        edit,
    )
}

/// Add input or output port to a node.
///
/// For Python nodes (`nodes/<type>/node.py`), edits `node.py` in place
/// without disturbing unrelated lines or comments. For Rust macro nodes
/// (`nodes/<type>/src/lib.rs`), splices a new `#[input]`/`#[output]`
/// field into the struct via `templates::inject_macro_field`; for
/// raw-FFI nodes regenerates the `INFO_BYTES` JSON. The user's
/// hand-edited tick body, comments, and other fields are preserved.
///
/// `is_trigger` (when adding an input) designates the new field
/// as the data trigger (`#[input(trigger)]`) AND clears any
/// conflicting node-level policy args (`period_ms`,
/// `sync_window_ms`, `external`) from the
/// `#[cerulion_node(...)]` line. Ignored for output ports
/// (`is_trigger=true && is_output=true` returns an error).
///
/// `schema` may be qualified (`pkg/Type` or `pkg::Type`) or BARE
/// (`Vector3`) — bare names are resolved before any source edit
/// via [`schema_cmd::resolve_port_schema`]: workspace
/// schemas win, a unique built-in short name qualifies, and
/// ambiguous/unknown names error with the source untouched.
pub fn node_modify_add_port(
    nodes_dir: &Path,
    node_type: &str,
    port_name: &str,
    schema: Option<&str>,
    is_output: bool,
    is_trigger: bool,
) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    if is_trigger && is_output {
        return Err(CliError::Validation(
            "-T/--trigger-input applies to input ports only; output ports cannot be triggers"
                .to_string(),
        ));
    }
    let node_dir = nodes_dir.join(node_type);
    if !node_dir.exists() {
        return Err(CliError::NodeNotFound {
            node_type: node_type.to_string(),
        });
    }
    if node_dir.join("node.py").is_file() {
        let schema = schema.ok_or_else(|| {
            CliError::Validation(format!(
                "Python nodes require a schema for port '{port_name}'"
            ))
        })?;
        let port = [(schema.to_string(), port_name.to_string())];
        let policy = MacroPolicy::DataTrigger {
            input_name: port_name.to_string(),
        };
        return modify_python_node(
            &nodes_dir,
            &node_dir,
            PythonNodeEdit {
                inputs: if is_output { &[] } else { &port },
                outputs: if is_output { &port } else { &[] },
                policy: if is_trigger {
                    PythonPolicyEdit::Set(&policy)
                } else {
                    PythonPolicyEdit::Keep
                },
            },
        )
        .map(|_| ());
    }

    // Resolve the schema argument BEFORE reading or writing
    // any source, so a bare built-in name (`Vector3`) splices a
    // resolvable import instead of `use Vector3;` (E0432), and an
    // ambiguous/unknown name errors with lib.rs byte-untouched.
    // Workspace schemas win (bare workspace names pass through
    // unchanged); the resolver is idempotent, so already-qualified
    // callers are byte-identical no-ops. Shadowing the parameter
    // routes the resolved value through every downstream use
    // (`schema_to_ident`, `add_import_if_needed`, the raw-FFI
    // PortDef) with no site left behind. The engine-boundary
    // backstop for the CLI's own pre-call resolution.
    let resolved_schema = schema
        .map(|raw| {
            let schemas_dir = workspace_schemas_dir(&nodes_dir);
            let resolved = schema_cmd::resolve_port_schema(&schemas_dir, raw)?;
            // A `.msg` store type types a Rust port only where the workspace
            // generates its messages: refuse otherwise with lib.rs
            // byte-untouched (see `refuse_store_port_scaffold`).
            schema_cmd::refuse_store_port_scaffold(&resolved, raw, &schemas_dir)?;
            Ok::<String, crate::error::CliError>(resolved.schema)
        })
        .transpose()?;
    let schema = resolved_schema.as_deref();

    // Read current metadata from source to detect duplicate ports
    // before we edit anything.
    let metadata = parse_node_metadata(&node_dir)?;
    if is_output && metadata.has_output(port_name) {
        return Err(CliError::Validation(format!(
            "output port '{}' already exists on node '{}'",
            port_name, node_type
        )));
    }
    if !is_output && metadata.has_input(port_name) {
        return Err(CliError::Validation(format!(
            "input port '{}' already exists on node '{}'",
            port_name, node_type
        )));
    }

    // Warn when adding a regular (non-trigger) input to a node
    // whose existing source already declares a data-trigger
    // (`#[input(trigger)] foo: T`). The newly added input will
    // NOT participate in firing — only the existing trigger
    // input fires the node. This silent semantic gap was the
    // motivating bug for this warn: a user adding a
    // second input naturally expects it to fan in or replace the
    // trigger, but the runtime keeps firing on the original
    // trigger only and the new input is read-side only.
    //
    // Skip the warn when:
    //   - adding an output (no firing-rule interaction)
    //   - the new input IS being marked as trigger (`-T`) — that
    //     replaces the existing trigger and the engine clears the
    //     conflicting macro args
    //   - the node has no existing data_trigger declaration
    if !is_output && !is_trigger {
        if let Some(cerulion_core::MacroPolicy::DataTrigger { ref input_name }) = metadata.policy {
            tracing::warn!(
                node_type = %node_type,
                added_input = %port_name,
                existing_trigger = %input_name,
                "adding non-trigger input to a data-triggered node: the new input \
                 '{port_name}' will NOT fire the node (only '{input_name}' fires it). \
                 If you want fan-in firing, use `--policy sync_window_ms=N` to switch \
                 to a sync trigger. To make '{port_name}' the new trigger instead, \
                 re-add it with `-T <schema> {port_name}` (replaces the existing \
                 trigger). If the new input is intentionally read-only, ignore this \
                 warning."
            );
        }
    }

    let lib_path = node_dir.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib_path)?;

    let updated = if templates::is_macro_based(&source) {
        // Macro path: splice the new field into the struct body.
        // Field type is the bare ident derived from the schema
        // (canonicalised slash form by `parse_port_args`); for
        // unqualified or no-schema ports, default to `()` (the
        // same placeholder `generate_macro_lib_rs` uses).
        let field_type = schema
            .map(|s| templates::schema_to_ident(s).to_string())
            .unwrap_or_else(|| "()".to_string());
        // Clear any existing trigger-policy macro args BEFORE
        // injecting the new trigger field — otherwise
        // `period_ms = 100` (or `external` etc.) would compete
        // with the new `#[input(trigger)]` and the macro would
        // reject the conflicting hints.
        let policy_cleared = if is_trigger {
            templates::clear_macro_policy_args(&source).map_err(CliError::Validation)?
        } else {
            source.clone()
        };
        let injected = templates::inject_macro_field(
            &policy_cleared,
            port_name,
            &field_type,
            is_output,
            is_trigger,
        )
        .map_err(CliError::Validation)?;
        if let Some(schema_ref) = schema {
            add_import_if_needed(&injected, schema_ref)
        } else {
            injected
        }
    } else if is_trigger {
        return Err(CliError::Validation(format!(
            "node '{}' is a raw-FFI node; `-T/--trigger-input` is only supported for \
             `#[cerulion_node]` macro nodes",
            node_type
        )));
    } else {
        // Raw-FFI path: append the new port to the in-memory
        // metadata and regenerate the INFO_BYTES JSON.
        let mut updated_metadata = metadata.clone();
        // The raw-FFI branch is only reached when `is_trigger` is
        // false (the `else if is_trigger` arm above rejects `-T/--trigger-input`
        // on a raw-FFI node), so a newly-added raw-FFI port is never a trigger.
        let new_port = PortDef {
            name: port_name.to_string(),
            schema: schema.map(|s| s.to_string()),
            schema_alternatives: Vec::new(),
            trigger: false,
            backpressure: BackpressurePolicy::DropOldest,
        };
        if is_output {
            updated_metadata.outputs.push(new_port);
        } else {
            updated_metadata.inputs.push(new_port);
        }
        let updated = update_info_fn(&source, &updated_metadata)?;
        if let Some(schema_ref) = schema {
            add_import_if_needed(&updated, schema_ref)
        } else {
            updated
        }
    };

    std::fs::write(&lib_path, updated)?;

    tracing::info!(
        node_type = %node_type,
        port_name = %port_name,
        direction = if is_output { "output" } else { "input" },
        "port added"
    );
    Ok(())
}

/// Clear the data trigger on a Rust macro or Python node.
///
/// Removes `#[input(trigger)]` (or `trigger=True` in `node.py`) and falls
/// back to `period_ms = 100` so the node keeps a valid policy. Raw-FFI
/// nodes do not have a trigger attribute and return a descriptive error.
pub fn node_modify_clear_trigger(nodes_dir: &Path, node_type: &str) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    let node_dir = nodes_dir.join(node_type);
    if !node_dir.exists() {
        return Err(CliError::NodeNotFound {
            node_type: node_type.to_string(),
        });
    }
    if node_dir.join("node.py").is_file() {
        return modify_python_node(
            &nodes_dir,
            &node_dir,
            PythonNodeEdit {
                policy: PythonPolicyEdit::ClearTrigger,
                ..PythonNodeEdit::default()
            },
        )
        .map(|_| ());
    }
    let lib_path = node_dir.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib_path)?;
    if !templates::is_macro_based(&source) {
        return Err(CliError::Validation(format!(
            "node '{}' is a raw-FFI node; `--no-trigger` is only supported for `#[cerulion_node]` macro nodes",
            node_type
        )));
    }
    let updated = templates::clear_input_trigger_attr(&source).map_err(CliError::Validation)?;
    let updated = templates::ensure_macro_policy_hint(&updated).map_err(CliError::Validation)?;
    std::fs::write(&lib_path, updated)?;
    tracing::info!(node_type = %node_type, "trigger cleared; falling back to period_ms = 100");
    Ok(())
}

/// Enable/disable the `external` (self-triggering ingress/driver)
/// policy on a Rust macro or Python node.
///
/// For Rust macro nodes this toggles `external` in `#[cerulion_node(...)]`;
/// for Python nodes it updates `@cerulion.node(...)` in `node.py`. Raw-FFI
/// nodes have no equivalent attribute and return an error.
///
/// Enabling `external` here flips only the policy marker and does not
/// inject `external_source()`, so the author chooses the real source.
pub fn node_modify_ext_trigger(nodes_dir: &Path, node_type: &str, ext: bool) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    let node_dir = nodes_dir.join(node_type);
    if !node_dir.exists() {
        return Err(CliError::NodeNotFound {
            node_type: node_type.to_string(),
        });
    }
    if node_dir.join("node.py").is_file() {
        return modify_python_node(
            &nodes_dir,
            &node_dir,
            PythonNodeEdit {
                policy: if ext {
                    PythonPolicyEdit::Set(&MacroPolicy::External)
                } else {
                    PythonPolicyEdit::DisableExternal
                },
                ..PythonNodeEdit::default()
            },
        )
        .map(|_| ());
    }

    let lib_path = node_dir.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib_path)?;

    if !templates::is_macro_based(&source) {
        return Err(CliError::Validation(format!(
            "node '{}' is a raw-FFI node; the `external` policy (`--policy external`) is only supported for `#[cerulion_node]` macro nodes. Migrate to the macro form (drop `--raw-ffi` from `node create`) to use the external ingress policy, or set the trigger by hand at the FFI surface.",
            node_type
        )));
    }

    let updated =
        templates::toggle_macro_external_flag(&source, ext).map_err(CliError::Validation)?;
    std::fs::write(&lib_path, updated)?;

    tracing::info!(node_type = %node_type, ext_trigger = ext, "ext-trigger updated");
    Ok(())
}

/// Set the trigger policy on a Rust macro or Python node.
///
/// - `Period { period_ms }` → `period_ms = N`
/// - `Sync { window_ms }` → `sync_window_ms = N`
/// - `UnboundedSync` → `unbounded_sync`
/// - `External` → `external`
/// - `DataTrigger { input_name }` is applied directly for Python nodes;
///   for Rust macro nodes it is rejected here because `#[input(trigger)]`
///   lives on the field (handled via `node_modify_add_port` or
///   `node_modify_promote_input_to_trigger`).
///
/// Raw-FFI nodes return a descriptive error.
pub fn node_modify_set_policy(
    nodes_dir: &Path,
    node_type: &str,
    policy: &cerulion_core::MacroPolicy,
) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    use cerulion_core::MacroPolicy;
    let node_dir = nodes_dir.join(node_type);
    if !node_dir.exists() {
        return Err(CliError::NodeNotFound {
            node_type: node_type.to_string(),
        });
    }
    if node_dir.join("node.py").is_file() {
        return modify_python_node(
            &nodes_dir,
            &node_dir,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(policy),
                ..PythonNodeEdit::default()
            },
        )
        .map(|_| ());
    }
    let lib_path = node_dir.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib_path)?;
    if !templates::is_macro_based(&source) {
        return Err(CliError::Validation(format!(
            "node '{}' is a raw-FFI node; `--policy` is only supported for `#[cerulion_node]` \
             macro nodes. Migrate to the macro form (drop `--raw-ffi` from `node create`) to \
             use the `--policy` flag, or set the trigger by hand at the FFI surface.",
            node_type
        )));
    }
    let arg = match policy {
        MacroPolicy::Period { period_ms } => format!("period_ms = {period_ms}"),
        MacroPolicy::Sync { window_ms } => format!("sync_window_ms = {window_ms}"),
        MacroPolicy::UnboundedSync => "unbounded_sync".to_string(),
        MacroPolicy::External => "external".to_string(),
        MacroPolicy::DataTrigger { .. } => {
            return Err(CliError::Validation(
                "`DataTrigger` is set via `#[input(trigger)]` on the input field, not via a \
                 node-level policy arg. Add the input with `-i SCHEMA NAME` and set \
                 `--policy data_trigger=NAME`."
                    .to_string(),
            ));
        }
    };
    let updated = templates::set_macro_policy_arg(&source, &arg).map_err(CliError::Validation)?;
    std::fs::write(&lib_path, updated)?;
    tracing::info!(node_type = %node_type, policy = ?policy, "policy updated");
    Ok(())
}

/// Convenience wrapper around `node_modify_set_policy` for `Period`.
pub fn node_modify_set_period(nodes_dir: &Path, node_type: &str, period_ms: u64) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    node_modify_set_policy(
        &nodes_dir,
        node_type,
        &cerulion_core::MacroPolicy::Period { period_ms },
    )
}

/// Convenience wrapper around `node_modify_set_policy` for `Sync`.
pub fn node_modify_set_sync(nodes_dir: &Path, node_type: &str, window_ms: u64) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    node_modify_set_policy(
        &nodes_dir,
        node_type,
        &cerulion_core::MacroPolicy::Sync { window_ms },
    )
}

/// Promote an existing input on a Rust macro or Python node to be the
/// data trigger and clear any conflicting node-level policy args.
///
/// Errors if the named input does not exist or if the node is raw-FFI.
pub fn node_modify_promote_input_to_trigger(
    nodes_dir: &Path,
    node_type: &str,
    input_name: &str,
) -> CliResult<()> {
    let (_lock, nodes_dir) = acquire_workspace_lock(nodes_dir)?;
    let node_dir = nodes_dir.join(node_type);
    if !node_dir.exists() {
        return Err(CliError::NodeNotFound {
            node_type: node_type.to_string(),
        });
    }
    if node_dir.join("node.py").is_file() {
        return modify_python_node(
            &nodes_dir,
            &node_dir,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&MacroPolicy::DataTrigger {
                    input_name: input_name.to_string(),
                }),
                ..PythonNodeEdit::default()
            },
        )
        .map(|_| ());
    }
    let metadata = parse_node_metadata(&node_dir)?;
    let input_exists = metadata.inputs.iter().any(|p| p.name == input_name);
    if !input_exists {
        return Err(CliError::Validation(format!(
            "input '{input_name}' does not exist on node '{node_type}'; declare it via \
             `cerulion node modify {node_type} -i SCHEMA {input_name}` first"
        )));
    }
    let lib_path = node_dir.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib_path)?;
    if !templates::is_macro_based(&source) {
        return Err(CliError::Validation(format!(
            "node '{node_type}' is a raw-FFI node; `--policy data_trigger=NAME` is only \
             supported for `#[cerulion_node]` macro nodes"
        )));
    }
    // 1. Drop `(trigger)` from any existing trigger field.
    let cleared = templates::clear_input_trigger_attr(&source).map_err(CliError::Validation)?;
    // 2. Mark the named field as the trigger.
    let promoted = templates::promote_input_field_to_trigger(&cleared, input_name)
        .map_err(CliError::Validation)?;
    // 3. Strip conflicting node-level policy args.
    let final_source =
        templates::clear_macro_policy_args(&promoted).map_err(CliError::Validation)?;
    std::fs::write(&lib_path, final_source)?;
    tracing::info!(
        node_type = %node_type,
        input = %input_name,
        "promoted input to data trigger"
    );
    Ok(())
}

/// List all node types in the workspace.
///
/// Walks each `nodes/<type>/` subdirectory and runs
/// `parse_node_metadata` against its `src/lib.rs`. Node directories
/// that don't contain a recognisable Cerulion node (no
/// `#[cerulion_node]` struct, no `// CERULION:INFO_START`
/// markers) are silently skipped — they may be in-progress
/// scaffolds or non-Cerulion crates that happen to live under
/// `nodes/`.
pub fn node_list(nodes_dir: &Path) -> CliResult<Vec<NodeMetadata>> {
    let mut result = vec![];
    if !nodes_dir.is_dir() {
        return Ok(result);
    }

    let mut entries: Vec<_> = std::fs::read_dir(nodes_dir)?
        .filter_map(|e| e.ok())
        .filter(|e| e.path().is_dir())
        .collect();
    entries.sort_by_key(|e| e.file_name());

    for entry in entries {
        // Best-effort: if a directory's lib.rs is unparseable or
        // missing markers, skip it rather than fail the whole list.
        if let Ok(metadata) = parse_node_metadata(&entry.path()) {
            result.push(metadata);
        }
    }
    Ok(result)
}

/// Get info about a specific node type.
pub fn node_info(nodes_dir: &Path, node_type: &str) -> CliResult<NodeMetadata> {
    let node_dir = nodes_dir.join(node_type);
    let mut metadata = parse_node_metadata(&node_dir)?;
    let source = std::fs::read_to_string(node_dir.join("src/lib.rs"))?;
    let Some(start) = source.find("static INFO_BYTES: &[u8] = b\"") else {
        return Ok(metadata);
    };
    let after_open = start + "static INFO_BYTES: &[u8] = b\"".len();
    let Some(close) = source[after_open..].find("\\0\"") else {
        return Ok(metadata);
    };
    let literal = syn::parse_str::<syn::LitByteStr>(&format!(
        "b\"{}\"",
        &source[after_open..after_open + close]
    ))
    .map_err(|error| {
        CliError::Validation(format!(
            "node '{}' INFO_BYTES literal failed to parse: {}",
            node_type, error
        ))
    })?;
    let info: serde_json::Value = serde_json::from_slice(&literal.value()).map_err(|error| {
        CliError::Validation(format!(
            "node '{}' INFO_BYTES JSON failed to parse: {}",
            node_type, error
        ))
    })?;
    let schemas =
        crate::graph_cmd::build_workspace_schema_hashes(nodes_dir.parent().unwrap_or(nodes_dir));
    let schema_name = |hash: Option<u64>| {
        hash.and_then(|hash| {
            schemas
                .iter()
                .filter(|(name, candidate)| **candidate == hash && name.contains('/'))
                .map(|(name, _)| name.clone())
                .next()
                .or_else(|| {
                    schemas
                        .iter()
                        .find_map(|(name, candidate)| (*candidate == hash).then(|| name.clone()))
                })
        })
    };
    for (port, value) in metadata.inputs.iter_mut().zip(
        info.get("inputs")
            .and_then(serde_json::Value::as_array)
            .into_iter()
            .flatten(),
    ) {
        if port.schema.is_none() {
            port.schema = schema_name(value.get("schema_hash").and_then(|v| v.as_u64()));
        }
    }
    for (port, value) in metadata.outputs.iter_mut().zip(
        info.get("outputs")
            .and_then(serde_json::Value::as_array)
            .into_iter()
            .flatten(),
    ) {
        if port.schema.is_none() {
            port.schema = schema_name(value.get("schema_hash").and_then(|v| v.as_u64()));
        }
    }
    Ok(metadata)
}

/// What a build did about the node's optional SYSTEM dependencies,
/// alongside cargo's own output.
///
/// [`Self::notice`] has ALREADY been handed to `node_build_with_reporter`'s
/// sink by the time this is returned (before cargo ran — see that function).
/// It is repeated here for programmatic consumers; a caller that also used the
/// sink must not print it twice.
#[derive(Debug)]
pub struct NodeBuildOutcome {
    /// Cargo's captured output.
    pub output: std::process::Output,
    /// The per-dep verdicts (empty for a node that declares none).
    pub system_deps: system_deps::SystemDepReport,
    /// The rendered notice, or `None` when the node declares no optional
    /// system deps and there is correctly nothing to say.
    pub notice: Option<String>,
}

/// The exact `cargo` argv `node_build` runs, given the resolved feature set.
///
/// Extracted so the ONE thing the whole optional-system-deps mechanism exists
/// to do — get `--features <resolved>` onto the cargo invocation — is
/// assertable without spawning cargo and without a machine that happens to
/// have the library. Without this seam, deleting the `--features` append leaves the entire
/// suite green while producing a capability-less artifact.
pub fn cargo_build_args(node_type: &str, release: bool, features: &[String]) -> Vec<String> {
    let mut args = vec!["build".to_string(), "-p".to_string(), node_type.to_string()];
    if release {
        args.push("--release".to_string());
    }
    if !features.is_empty() {
        args.push("--features".to_string());
        args.push(features.join(","));
    }
    args
}

/// Build a node crate, enabling any optional SYSTEM-dependency feature whose
/// library is actually present on this machine.
///
/// Convenience wrapper over [`node_build_with_reporter`] that DISCARDS the
/// pre-build notice. `cerulion node build` uses [`node_build_with_progress`];
/// this one exists for callers that only want the artifact (the multi-process
/// box harnesses, which build an unrelated fixture node).
pub fn node_build(
    workspace_root: &Path,
    node_type: &str,
    release: bool,
) -> CliResult<NodeBuildOutcome> {
    node_build_with_reporter(workspace_root, node_type, release, &mut |_| {})
}

/// Build a node crate, reporting the optional-system-dependency decision
/// through `on_report` BEFORE cargo is invoked.
///
/// A node declares its optional system deps in its own manifest under
/// `[package.metadata.cerulion.optional-system-deps]`; see [`system_deps`] for
/// the format and for why this probe cannot live in a `build.rs`. The build
/// ALWAYS succeeds when the code compiles: a missing system library leaves its
/// feature off and produces a loud, actionable notice rather than a failure.
/// What it must never do is leave the feature off SILENTLY, which is why a
/// malformed metadata block is a hard error.
///
/// # Why the report goes out BEFORE cargo
///
/// This function decides, on its own, to append `--features` to the cargo
/// invocation. When that build then FAILS, the user sees cargo's stderr and
/// nothing else — so the one decision this module exists to make is invisible
/// in the failure it caused, and the plain `cargo build -p <node>` they try
/// next SUCCEEDS (the feature is off by default), which reads as "the CLI is
/// broken" rather than "the featured build does not link here". Reporting
/// first costs nothing and makes the failure self-describing.
///
/// `on_report` receives the rendered notice verbatim, exactly once, and only
/// when the node declares at least one optional system dep.
pub fn node_build_with_reporter(
    workspace_root: &Path,
    node_type: &str,
    release: bool,
    on_report: &mut dyn FnMut(&str),
) -> CliResult<NodeBuildOutcome> {
    node_build_with_progress(workspace_root, node_type, release, on_report, &mut |_| {})
}

/// The one line a user sees between typing `cerulion node build` and the
/// build finishing.
///
/// Cargo's output is captured and shown only when the build fails, so without
/// this the command prints nothing at all while cargo runs: seconds on a warm
/// tree, minutes for the first build of a workspace, which compiles the
/// Cerulion runtime from source as well as the node. A terminal that stays
/// silent that long reads as a hang. No trailing newline: the caller owns the
/// stream it goes to.
fn node_build_progress_line(node_type: &str) -> String {
    format!(
        "Building '{node_type}'. The first build of a workspace also compiles the Cerulion \
         runtime and can take a few minutes; nothing more is printed until the build finishes."
    )
}

/// [`node_build_with_reporter`], plus a progress line handed to
/// `on_cargo_start` immediately before cargo is spawned.
///
/// The line goes out only once every up-front refusal has passed (unknown
/// node, malformed metadata), so a build that was refused before reaching
/// cargo never claims to be building, and after the system-dep notice, so it
/// is the last thing printed before the silence it explains. It is a separate
/// sink from `on_report` because that one is silent for a node that declares
/// nothing, and this one speaks on every build.
pub fn node_build_with_progress(
    workspace_root: &Path,
    node_type: &str,
    release: bool,
    on_report: &mut dyn FnMut(&str),
    on_cargo_start: &mut dyn FnMut(&str),
) -> CliResult<NodeBuildOutcome> {
    node_build_with_cargo_dir(
        workspace_root,
        node_type,
        release,
        on_report,
        on_cargo_start,
        None,
    )
}

/// [`node_build_with_progress`], running `cargo` from `cargo_dir` when it is
/// `Some`: the Cargo home `bin` directory
/// [`check_rust`](crate::rust_setup::check_rust) returns after it installed
/// Rust there and `PATH` does not find it yet. That directory also goes first
/// on cargo's `PATH`, so Cargo runs the `rustc` installed beside it. `None`
/// runs the `cargo` on `PATH`, or Cargo's home `bin` directory when `PATH`
/// does not have `cargo`.
pub fn node_build_with_cargo_dir(
    workspace_root: &Path,
    node_type: &str,
    release: bool,
    on_report: &mut dyn FnMut(&str),
    on_cargo_start: &mut dyn FnMut(&str),
    cargo_dir: Option<&Path>,
) -> CliResult<NodeBuildOutcome> {
    build_node(
        workspace_root,
        node_type,
        release,
        on_report,
        on_cargo_start,
        None,
        cargo_dir,
    )
}

/// [`node_build_with_progress`] with cargo's machine-readable output handed
/// to `on_message` as it is produced, one `--message-format=json` line per
/// call, instead of captured and shown only on failure.
///
/// This is what `cerulion-wsd`'s `node.build` streams to Studio. Everything
/// before cargo runs is the same function as the CLI's build: the unknown-node
/// and malformed-metadata refusals, the optional-system-dependency probe and
/// notice, and Cargo toolchain selection. `on_cargo_start` is called exactly
/// once, as soon as cargo has been spawned (a spawn that fails never calls
/// it), so a caller can tell a build
/// that was refused up front (an `Err` before the call) from one that ran and
/// failed (an `Err` after it).
///
/// Setting `cancel` (from any thread; Unix hosts) kills cargo and everything
/// it spawned within a fraction of a second, whether or not cargo is printing, and the
/// call returns [`CliError::BuildFailed`] with a `reason` of `cancelled`. On a
/// cargo failure the `reason` is cargo's own stderr (status lines and errors
/// that are not compiler messages; the compiler messages went to
/// `on_message`), capped at 1 MiB.
pub fn node_build_streaming(
    workspace_root: &Path,
    node_type: &str,
    release: bool,
    on_report: &mut dyn FnMut(&str),
    on_cargo_start: &mut dyn FnMut(&str),
    on_message: &mut dyn FnMut(&str),
    cancel: &std::sync::atomic::AtomicBool,
) -> CliResult<NodeBuildOutcome> {
    build_node(
        workspace_root,
        node_type,
        release,
        on_report,
        on_cargo_start,
        Some((on_message, cancel)),
        None,
    )
}

/// Cargo's stderr is kept only for the failure reason (its LAST bytes, where a
/// failure is reported); the streaming build reads it on its own thread so a
/// full pipe can never stall cargo.
const STREAMING_STDERR_CAP: usize = 1024 * 1024;
/// The longest stdout line kept; a longer one is dropped whole and replaced
/// by [`DROPPED_MESSAGE_LINE`], so the client is told it is missing one.
const STREAMING_LINE_CAP: usize = 1024 * 1024;
/// How every compiler message line of `cargo --message-format=json` begins.
const COMPILER_MESSAGE_HEAD: &[u8] = br#"{"reason":"compiler-message""#;
/// What `on_message` gets in place of a cargo line over the cap: a compiler
/// message in cargo's own JSON shape, with no span, saying what happened.
pub const DROPPED_MESSAGE_LINE: &str = r#"{"reason":"compiler-message","message":{"level":"warning","message":"a compiler message over 1 MiB was left out; run `cerulion node build` for the full output","spans":[],"children":[],"code":null,"rendered":null}}"#;

/// One stdout line from [`for_each_capped_line`].
enum CappedLine<'a> {
    Whole(&'a [u8]),
    /// A line over the cap: only its first bytes are kept.
    Dropped {
        head: &'a [u8],
    },
}

/// How much of a dropped line is kept, enough to read cargo's `reason` key.
const DROPPED_HEAD_BYTES: usize = 64;

/// Call `on_line` for each `\n` terminated line of `reader`, holding at most
/// `cap` bytes of one line. A longer line is read to its end without being
/// kept; `on_line` gets `Dropped` once for it, with its first bytes. A final
/// line with no newline is delivered. Stops at the first read error.
fn for_each_capped_line(
    mut reader: impl std::io::BufRead,
    cap: usize,
    on_line: &mut dyn FnMut(CappedLine<'_>),
) {
    let mut line: Vec<u8> = Vec::new();
    let mut overflowed = false;
    loop {
        let available = match reader.fill_buf() {
            Ok(bytes) => bytes,
            Err(error) if error.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(_) => return,
        };
        if available.is_empty() {
            if overflowed {
                on_line(CappedLine::Dropped { head: &line });
            } else if !line.is_empty() {
                on_line(CappedLine::Whole(&line));
            }
            return;
        }
        let (piece, ends_line, consumed) = match available.iter().position(|b| *b == b'\n') {
            Some(at) => (&available[..at], true, at + 1),
            None => (available, false, available.len()),
        };
        if overflowed || line.len() + piece.len() > cap {
            overflowed = true;
            // Past the cap only the head keeps growing, up to its own bound.
            let room = DROPPED_HEAD_BYTES.saturating_sub(line.len());
            line.extend_from_slice(&piece[..piece.len().min(room)]);
            line.truncate(DROPPED_HEAD_BYTES);
        } else {
            line.extend_from_slice(piece);
        }
        reader.consume(consumed);
        if ends_line {
            if overflowed {
                on_line(CappedLine::Dropped { head: &line });
            } else {
                on_line(CappedLine::Whole(&line));
            }
            line.clear();
            overflowed = false;
        }
    }
}

/// The message sink and cancel flag of a streaming build.
type StreamingBuild<'a> = (&'a mut dyn FnMut(&str), &'a std::sync::atomic::AtomicBool);

fn build_node(
    workspace_root: &Path,
    node_type: &str,
    release: bool,
    on_report: &mut dyn FnMut(&str),
    on_cargo_start: &mut dyn FnMut(&str),
    streaming: Option<StreamingBuild<'_>>,
    cargo_dir: Option<&Path>,
) -> CliResult<NodeBuildOutcome> {
    let nodes_dir = workspace_root.join("nodes");
    let node_dir = nodes_dir.join(node_type);
    if !node_dir.exists() {
        return Err(CliError::NodeNotFound {
            node_type: node_type.to_string(),
        });
    }

    let mut pyo3_python = None;
    if node_dir.join("node.py").is_file() {
        // A Python build rewrites `src/lib.rs` and `build.rs` from `node.py`:
        // a workspace-file write, so it holds the workspace lock across the
        // check-and-write like every other writer. The lock is released before
        // Cargo runs; a build takes minutes and writes nothing the lock guards.
        let (_lock, _) = acquire_workspace_lock(&nodes_dir)?;
        let python = resolve_python(&node_dir);
        crate::py_lint::check(&python, &node_dir.join("node.py"), node_type)?;
        regenerate_python_info_with(&node_dir, node_type, &python)?;
        let paths = query_python_paths(&python).map_err(|reason| CliError::BuildFailed {
            target: node_type.to_string(),
            reason: format!(
                "Python interpreter {} path query failed: {reason}",
                python.display()
            ),
        })?;
        regenerate_python_build_rs_with(&node_dir, node_type, &python, &paths)?;
        regenerate_python_sys_path_with(&node_dir, node_type, &paths.site_paths)?;
        pyo3_python = Some(python);
    }

    // Probe BEFORE invoking cargo: a malformed declaration must stop the build
    // rather than silently produce a feature-less artifact.
    let declared = system_deps::optional_system_deps_of_node(&node_dir).map_err(|e| {
        CliError::BuildFailed {
            target: node_type.to_string(),
            reason: e.to_string(),
        }
    })?;

    // The contract's central rule, enforced for EVERY node and not just the
    // ones in this repo (the manifest walk test can only see a cerulion
    // checkout). A gated feature left in `default` makes the system library a
    // hard prerequisite for the plain `cargo build` again — the exact breakage
    // the mechanism removes — and the probe then buys nothing. Warn, don't
    // refuse: the artifact is still correct, and a manifest smell is not
    // grounds for failing a user's build.
    warn_on_gated_default_features(&node_dir, node_type, &declared);

    // ONE tool probe before the module loop. Without it a machine that has the
    // library but not `pkg-config` is told the library is missing, and handed
    // an install command it has already run.
    let tool = system_deps::pkg_config_tool();
    let report = if tool.can_probe() {
        system_deps::evaluate(declared, &system_deps::pkg_config_probe)
    } else {
        // Nothing can resolve without the tool; spawning N doomed `pkg-config`
        // processes to learn that would only slow the build down.
        system_deps::evaluate(declared, &|_m| None)
    };
    let features = report.features_to_enable();
    let notice = system_deps::render_report(
        node_type,
        &report,
        &tool,
        system_deps::preferred_install_keys(),
    );

    // Log the enabled set + any shortfall BEFORE the build, beside the printed
    // notice, so a cargo failure cannot swallow the attribution.
    if let Some(text) = &notice {
        on_report(text);
    }
    if !features.is_empty() {
        tracing::info!(
            node_type = %node_type,
            features = %features.join(","),
            "optional system dependencies found — building with their features"
        );
    }
    if report.has_missing() {
        warn_unsatisfied_deps(node_type, &tool);
    }

    // Use an explicit `cargo_dir` when given (for example after `check_rust`
    // installed Rust there); otherwise, when `PATH` has no `cargo`, fall back
    // to Cargo's home `bin` directory if `cargo` is installed there. Putting
    // that directory first on `PATH` lets Cargo find the `rustc` installed
    // beside it. If `PATH` cannot include the directory, fall back to plain
    // `cargo`, which fails with the not-found error below.
    let path = std::env::var_os("PATH").unwrap_or_default();
    let fallback_dir = cargo_dir
        .is_none()
        .then(|| crate::rust_setup::fallback_cargo_dir(&path, workspace_root))
        .flatten();
    let effective_cargo_dir = cargo_dir.or(fallback_dir.as_deref());
    let mut cmd = match effective_cargo_dir
        .and_then(|dir| Some((dir, crate::rust_setup::path_with_front(dir, &path)?)))
    {
        Some((dir, path)) => {
            let mut cmd = std::process::Command::new(dir.join("cargo"));
            cmd.env("PATH", path);
            cmd
        }
        None => {
            // `cargo` is on `PATH` as seen from the workspace root. Spawn it
            // with each relative `PATH` entry made absolute against that
            // root, because the lookup by name uses this process's current
            // directory, which can be a subdirectory such as `graphs/`.
            let mut cmd = std::process::Command::new("cargo");
            // An unset PATH means the system default search path; leave it
            // unset so cargo installed there is still found.
            if let Some(path) = std::env::var_os("PATH") {
                cmd.env(
                    "PATH",
                    crate::rust_setup::path_absolute_from(&path, workspace_root),
                );
            }
            cmd
        }
    };
    cmd.args(cargo_build_args(node_type, release, &features));
    cmd.current_dir(workspace_root);
    if let Some(python) = &pyo3_python {
        cmd.env("PYO3_PYTHON", python);
    }

    let progress_line = node_build_progress_line(node_type);
    let spawn_failure = |e: std::io::Error| CliError::BuildFailed {
        target: node_type.to_string(),
        reason: cargo_spawn_failure_reason(&e, workspace_root, cfg!(target_os = "android")),
    };
    let output = match streaming {
        None => {
            on_cargo_start(&progress_line);
            cmd.output().map_err(spawn_failure)?
        }
        Some((on_message, cancel)) => {
            cmd.arg("--message-format=json");
            run_cargo_streaming(
                cmd,
                &mut || on_cargo_start(&progress_line),
                on_message,
                cancel,
                node_type,
                spawn_failure,
            )?
        }
    };

    if !output.status.success() {
        return Err(CliError::BuildFailed {
            target: node_type.to_string(),
            reason: String::from_utf8_lossy(&output.stderr).to_string(),
        });
    }

    tracing::info!(node_type = %node_type, release, "build succeeded");
    Ok(NodeBuildOutcome {
        output,
        system_deps: report,
        notice,
    })
}

/// Run `cmd` (stdout and stderr piped), handing each stdout line to
/// `on_message` as it arrives. The returned `Output` carries cargo's stderr
/// and an EMPTY stdout: the lines already went to the callback. `on_spawned`
/// runs once cargo has actually started. `cancel` kills cargo's whole process
/// group.
fn run_cargo_streaming(
    mut cmd: std::process::Command,
    on_spawned: &mut dyn FnMut(),
    on_message: &mut dyn FnMut(&str),
    cancel: &std::sync::atomic::AtomicBool,
    node_type: &str,
    spawn_failure: impl FnOnce(std::io::Error) -> CliError,
) -> CliResult<std::process::Output> {
    use std::io::{BufReader, Read};
    use std::process::Stdio;
    use std::sync::atomic::{AtomicBool, Ordering};

    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    // Cargo gets its own process group so a cancel ends it and every compiler
    // it spawned with one signal.
    #[cfg(unix)]
    std::os::unix::process::CommandExt::process_group(&mut cmd, 0);
    let mut child = cmd.spawn().map_err(spawn_failure)?;
    on_spawned();
    let stdout = child.stdout.take().expect("stdout was piped");
    let mut stderr = child.stderr.take().expect("stderr was piped");
    let pid = child.id();
    let output_closed = AtomicBool::new(false);

    let (status, stderr) = std::thread::scope(|scope| {
        // Its own thread, so a full stderr pipe can never stall cargo. Reading
        // continues past the cap; only the last STREAMING_STDERR_CAP bytes
        // are kept.
        let stderr_reader = scope.spawn(move || {
            let mut kept = Vec::new();
            let mut chunk = [0u8; 8192];
            while let Ok(read) = stderr.read(&mut chunk) {
                if read == 0 {
                    break;
                }
                kept.extend_from_slice(&chunk[..read]);
                // Trim in batches, so a long log costs one copy per cap's worth.
                if kept.len() > 2 * STREAMING_STDERR_CAP {
                    kept.drain(..kept.len() - STREAMING_STDERR_CAP);
                }
            }
            if kept.len() > STREAMING_STDERR_CAP {
                kept.drain(..kept.len() - STREAMING_STDERR_CAP);
            }
            kept
        });
        // Cargo may be silent for minutes (a long compile, a build script), so
        // the stdout loop below cannot be the one to notice a cancel.
        let watcher = scope.spawn(|| {
            while !output_closed.load(Ordering::Acquire) {
                if cancel.load(Ordering::Acquire) {
                    kill_process_group(pid);
                    return;
                }
                std::thread::sleep(std::time::Duration::from_millis(25));
            }
        });
        for_each_capped_line(
            BufReader::new(stdout),
            STREAMING_LINE_CAP,
            &mut |line| match line {
                CappedLine::Whole(line) => on_message(&String::from_utf8_lossy(line)),
                // Cargo writes `reason` first. Only a compiler message is
                // worth saying was left out; an oversized artifact or
                // build-script record carried nothing the client shows.
                CappedLine::Dropped { head } if head.starts_with(COMPILER_MESSAGE_HEAD) => {
                    on_message(DROPPED_MESSAGE_LINE)
                }
                CappedLine::Dropped { .. } => {}
            },
        );
        // Closed stdout does not mean cargo is done (it can close the pipe and
        // keep running), so cancel is still honoured until the child is
        // reaped. The watcher stops first, so only one thread ever signals,
        // and nothing signals a reaped pid.
        output_closed.store(true, Ordering::Release);
        let _ = watcher.join();
        let status = loop {
            match child.try_wait() {
                Ok(Some(status)) => break Ok(status),
                Ok(None) => {
                    if cancel.load(Ordering::Acquire) {
                        kill_process_group(pid);
                        break child.wait();
                    }
                    std::thread::sleep(std::time::Duration::from_millis(25));
                }
                Err(error) => {
                    // No signal here: after this error the pid may no longer
                    // be ours (an ignored SIGCHLD reaps it for us, and the id
                    // can be reused), and a group kill could hit an unrelated
                    // process. Reaping waits for cargo to end by itself, so
                    // the failure is reported after the build, not during it.
                    let _ = child.wait();
                    break Err(error);
                }
            }
        };
        (status, stderr_reader.join().unwrap_or_default())
    });
    let status = status?;
    if cancel.load(Ordering::Acquire) {
        return Err(CliError::BuildFailed {
            target: node_type.to_string(),
            reason: "cancelled".to_string(),
        });
    }
    Ok(std::process::Output {
        status,
        stdout: Vec::new(),
        stderr,
    })
}

#[cfg(unix)]
fn kill_process_group(pid: u32) {
    // SAFETY: `killpg` takes a process-group id and touches no memory; the
    // group is the one `process_group(0)` made for this child.
    unsafe {
        libc::killpg(pid as libc::pid_t, libc::SIGKILL);
    }
}

#[cfg(not(unix))]
fn kill_process_group(_pid: u32) {}

/// Map a `cargo` spawn failure to the CLI's `BuildFailed` `reason` text.
///
/// A missing toolchain is the single most common way this spawn fails on a
/// fresh machine (`cerulion node build` spawns the user's own `cargo`; the
/// CLI ships no toolchain), and the raw [`std::io::Error`] text
/// ("No such file or directory (os error 2)") names none of that: it reads
/// like a build artifact went missing, not the toolchain that would have
/// produced it. Once the `node_dir.exists()` guard above has run (it lies
/// under `workspace_root`, the spawn's `current_dir`), an
/// `ErrorKind::NotFound` from `Command::output()` means the executable was
/// not located on `PATH` — BUT std reports a missing `current_dir` through
/// the same `NotFound` kind, and the `node_dir.exists()` guard ran earlier,
/// so a workspace removed between that check and this spawn (a TOCTOU race)
/// would otherwise be blamed on a missing toolchain. Guard against it here:
/// the dedicated toolchain message is used only when `workspace_root` still
/// resolves to a directory; if it has vanished, the raw `io::Error` is
/// preserved so the user sees the filesystem failure, not an irrelevant
/// reinstall remedy. ENOENT for a missing interpreter/loader still lands in
/// the toolchain arm (the workspace is intact there), where installing the
/// toolchain is the fix. Every other spawn error (permissions, resource
/// limits, …) keeps today's `io::Error` text verbatim, since those are not
/// toolchain-shaped problems.
/// The version floor is read off the manifest's `rust-version`
/// (`CARGO_PKG_RUST_VERSION`, workspace-inherited) so an MSRV bump cannot
/// leave this text advertising a toolchain that is too old; the unit
/// test pins the literal floor separately (not re-derived from the same
/// macro), so a bump trips it and the user-facing number is re-confirmed by
/// hand rather than tracking through unread. Pure and side-effect-free
/// so the NotFound/other split is a plain unit test, never
/// a process spawn.
fn cargo_spawn_failure_reason(
    err: &std::io::Error,
    workspace_root: &Path,
    is_android: bool,
) -> String {
    if err.kind() == std::io::ErrorKind::NotFound && workspace_root.is_dir() {
        if is_android {
            "`cargo` was not found on PATH. Node libraries cannot be built on the device; \
             cross-build the workspace on the host with `cargo ndk -t <abi> --platform 30 \
             build`, then push the workspace and its node libraries to the device"
                .to_string()
        } else {
            concat!(
                "`cargo` was not found on PATH. `cerulion node build` compiles the node with the ",
                "Rust toolchain: install Rust ",
                env!("CARGO_PKG_RUST_VERSION"),
                "+ from https://rustup.rs (plus a C linker: build-essential on Ubuntu/Debian, ",
                "Xcode Command Line Tools on macOS) and retry"
            )
            .to_string()
        }
    } else {
        err.to_string()
    }
}

/// Warn that at least one declared dep did not resolve — with the SAME
/// diagnosis the printed notice carries.
///
/// The split is the whole point. When `pkg-config` could not run, NOTHING was
/// probed, so "the dependencies are missing" is a claim about libraries this
/// build never looked at. The notice already says so verbatim ("NOT PROVEN …
/// this is not evidence that the library is missing"); a structured log
/// contradicting it one line later is worse than no log at all — it is exactly
/// the inverted diagnosis [`system_deps::PkgConfigTool`] exists to remove,
/// re-emitted at the surface tooling greps. It also matters MORE than the
/// notice for a scripted run: `node build` is a one-shot verb, so the CLI's
/// default filter is `cerulion=warn`, and this line can be the only record the
/// run leaves in a log.
fn warn_unsatisfied_deps(node_type: &str, tool: &system_deps::PkgConfigTool) {
    if tool.can_probe() {
        tracing::warn!(
            node_type = %node_type,
            "one or more optional system dependencies are missing — the node is \
             being built without them (see the printed notice for the install command)"
        );
    } else {
        tracing::warn!(
            node_type = %node_type,
            "`pkg-config` is not usable on this machine, so one or more optional \
             system dependencies are UNPROVEN — the node is being built without them, \
             but this is NOT evidence that those libraries are absent. Install \
             pkg-config first (the printed notice carries the command for this \
             platform), then re-run"
        );
    }
}

/// Warn once per offender when a gated feature is ALSO in the crate's
/// `default` list. A manifest that cannot be re-read is not an error here — the
/// parse that produced `declared` already succeeded, so an unreadable file at
/// this point is a race, and the guard is advisory.
fn warn_on_gated_default_features(
    node_dir: &Path,
    node_type: &str,
    declared: &[system_deps::OptionalSystemDep],
) {
    if declared.is_empty() {
        return;
    }
    let manifest = node_dir.join("Cargo.toml");
    let Ok(text) = std::fs::read_to_string(&manifest) else {
        return;
    };
    let Ok(defaults) =
        system_deps::declared_default_features(&manifest.display().to_string(), &text)
    else {
        return;
    };
    for feature in system_deps::gated_features_in_default(declared, &defaults) {
        tracing::warn!(
            node_type = %node_type,
            feature = %feature,
            manifest = %manifest.display(),
            "`{feature}` is declared as an optional SYSTEM dependency but is also in \
             this crate's `default` features — so a plain `cargo build` still REQUIRES \
             the system library on every machine, which is the breakage the declaration \
             exists to remove. Remove `{feature}` from `default`; `cerulion node build` \
             turns it on whenever the library is present."
        );
    }
}

// ─── Internal helpers ────────────────────────────────────────

/// Derive the workspace `schemas/` directory from `nodes_dir`.
///
/// `workspace_create` lays out `nodes/` and `schemas/` as siblings
/// under the workspace root, so port-schema resolution reads
/// `nodes_dir.parent()/schemas`. A missing directory is fine —
/// `resolve_port_schema` treats it as an empty workspace and
/// resolves against built-ins only. The degenerate no-parent case
/// (`nodes_dir` at the filesystem root) falls back to a child path
/// no workspace tooling ever creates, which resolves the same way.
fn workspace_schemas_dir(nodes_dir: &Path) -> std::path::PathBuf {
    match nodes_dir.parent() {
        Some(parent) => parent.join("schemas"),
        None => nodes_dir.join("schemas"),
    }
}

/// Replace the `cerulion_node_info()` block between marker comments.
fn update_info_fn(source: &str, metadata: &NodeMetadata) -> CliResult<String> {
    let start_marker = "// CERULION:INFO_START";
    let end_marker = "// CERULION:INFO_END";

    if let (Some(start), Some(end)) = (source.find(start_marker), source.find(end_marker)) {
        let end = end + end_marker.len();
        let mut result = String::with_capacity(source.len());
        result.push_str(&source[..start]);
        result.push_str(&templates::generate_info_fn(metadata));
        // Skip trailing newline from marker if present
        let rest_start = if source[end..].starts_with('\n') {
            end + 1
        } else {
            end
        };
        result.push_str(&source[rest_start..]);
        Ok(result)
    } else {
        // Fallback: replace using regex on the info function pattern
        let re = regex::Regex::new(
            r#"(?s)(static INFO_BYTES:.*?\n\n)?#\[no_mangle\]\s*pub extern "C" fn cerulion_node_info\(\).*?\}\n"#,
        )
        .map_err(|e| CliError::Validation(format!("regex error: {}", e)))?;

        if re.is_match(source) {
            let replaced = re.replace(source, templates::generate_info_fn(metadata).as_str());
            Ok(replaced.to_string())
        } else {
            Err(CliError::Validation(
                "could not find cerulion_node_info() function in lib.rs".to_string(),
            ))
        }
    }
}

/// Replace the embedded Python INFO_BYTES marker block with freshly generated
/// declaration metadata.
pub fn regenerate_info_block(source: &str, json: &str) -> CliResult<String> {
    regenerate_info_block_with_port_schemas(source, json, None)
}

fn regenerate_info_block_with_port_schemas(
    source: &str,
    json: &str,
    port_schemas: Option<&str>,
) -> CliResult<String> {
    regenerate_info_block_with_host_spec(source, json, port_schemas, None)
}

fn regenerate_info_block_with_host_spec(
    source: &str,
    json: &str,
    port_schemas: Option<&str>,
    host_spec: Option<&str>,
) -> CliResult<String> {
    let start_marker = "// CERULION:INFO_START";
    let end_marker = "// CERULION:INFO_END";
    let start = source
        .find(start_marker)
        .ok_or_else(|| CliError::Validation("missing CERULION:INFO_START marker".to_string()))?;
    let end_rel = source[start..]
        .find(end_marker)
        .ok_or_else(|| CliError::Validation("missing CERULION:INFO_END marker".to_string()))?;
    let end = start + end_rel + end_marker.len();
    let escaped = json.replace('\\', "\\\\").replace('"', "\\\"");
    let has_host_spec_arg = source.contains("host_spec: HOST_SPEC");
    let emit_host_spec = host_spec.is_some() || has_host_spec_arg;
    let host_spec_line = if emit_host_spec {
        let spec_escaped = host_spec
            .unwrap_or("")
            .replace('\\', "\\\\")
            .replace('"', "\\\"");
        format!("static HOST_SPEC: &[u8] = b\"{spec_escaped}\\0\";\n")
    } else {
        String::new()
    };
    let schemas_line = port_schemas
        .map(|schemas| format!("{PORT_SCHEMAS_MARKER}{schemas}\n"))
        .unwrap_or_default();
    let block = format!(
        "// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"{escaped}\\0\";\n{host_spec_line}{schemas_line}// CERULION:INFO_END"
    );
    let mut result = String::with_capacity(source.len() + block.len() + 32);
    result.push_str(&source[..start]);
    result.push_str(&block);
    let tail = &source[end..];
    if emit_host_spec && !has_host_spec_arg {
        if let Some(rewritten) = wire_host_spec_into_export(tail) {
            result.push_str(&rewritten);
        } else if host_spec.is_some() {
            return Err(CliError::Validation(
                "cannot wire `host_spec: HOST_SPEC` into `export_node!` in src/lib.rs; \
                 add `host_spec: HOST_SPEC` to `cerulion_pynode::export_node!`"
                    .to_string(),
            ));
        } else {
            result.push_str(tail);
        }
    } else {
        result.push_str(tail);
    }
    Ok(result)
}

fn wire_host_spec_into_export(tail: &str) -> Option<String> {
    let export_start = tail.find("export_node!")?;
    let brace_open = tail[export_start..].find('{')? + export_start;
    let brace_close = tail[brace_open..].find('}')? + brace_open;
    let body = &tail[brace_open + 1..brace_close];
    let info_rel = body.find("info:")?;
    let after_info = &body[info_rel + "info:".len()..];
    let trimmed_ws = after_info.trim_start_matches([' ', '\t']);
    let rest_after_ident = trimmed_ws.strip_prefix("INFO_BYTES")?;
    let ident_end_in_body =
        info_rel + "info:".len() + (after_info.len() - trimmed_ws.len()) + "INFO_BYTES".len();
    let after_ident_trimmed = rest_after_ident.trim_start();
    let (comma_consumed, remaining_after_comma) = match after_ident_trimmed.strip_prefix(',') {
        Some(rest) => (true, rest),
        None => (false, after_ident_trimmed),
    };
    if !remaining_after_comma.trim().is_empty() {
        return None;
    }
    let line_start = body[..info_rel].rfind('\n').map_or(0, |idx| idx + 1);
    let indent: String = body[line_start..info_rel]
        .chars()
        .take_while(|c| *c == ' ' || *c == '\t')
        .collect();
    let trailing_comma = if comma_consumed { "," } else { "" };
    let insert_at = brace_open + 1 + ident_end_in_body;
    let mut out = String::with_capacity(tail.len() + 32);
    out.push_str(&tail[..insert_at]);
    out.push(',');
    out.push('\n');
    out.push_str(&indent);
    out.push_str("host_spec: HOST_SPEC");
    out.push_str(trailing_comma);
    out.push('\n');
    out.push_str(&tail[brace_close..]);
    Some(out)
}

/// Why a Python node declaration that carries `publisher_for_every_output` is
/// refused: only the `#[cerulion_node]` macro sets that key.
const PYTHON_PUBLISHER_KEY_REFUSAL: &str = "`publisher_for_every_output` is set by the \
     `#[cerulion_node]` macro and cannot appear in a Python node declaration";

/// The refusal of a Python node declaration that sets a key only the
/// `#[cerulion_node]` macro sets, or `None` when it sets none.
fn python_declaration_refusal(value: &serde_json::Value) -> Option<String> {
    value
        .get("publisher_for_every_output")
        .map(|_| PYTHON_PUBLISHER_KEY_REFUSAL.to_string())
}

/// Moves each port's `schema` name out of the Python info document: the
/// runtime reads the rest as INFO_BYTES, `node_metadata` reads the names from
/// the `CERULION:PORT_SCHEMAS` line.
fn split_port_schemas(mut value: serde_json::Value) -> Result<(String, Option<String>), String> {
    let mut schemas = serde_json::Map::new();
    for section in ["inputs", "outputs"] {
        let mut names = serde_json::Map::new();
        if let Some(ports) = value
            .get_mut(section)
            .and_then(serde_json::Value::as_array_mut)
        {
            for port in ports {
                let Some(object) = port.as_object_mut() else {
                    continue;
                };
                let Some(schema) = object.remove("schema") else {
                    continue;
                };
                let name = object
                    .get("name")
                    .and_then(serde_json::Value::as_str)
                    .ok_or_else(|| format!("{section} entry with a schema has no string name"))?;
                if !schema.is_string() {
                    return Err(format!("{section} port '{name}' schema is not a string"));
                }
                if names.insert(name.to_string(), schema).is_some() {
                    return Err(format!("{section} port '{name}' is declared twice"));
                }
            }
        }
        if !names.is_empty() {
            schemas.insert(section.to_string(), serde_json::Value::Object(names));
        }
    }
    let info = serde_json::to_string(&value).map_err(|error| error.to_string())?;
    if schemas.is_empty() {
        return Ok((info, None));
    }
    let schemas = serde_json::to_string(&serde_json::Value::Object(schemas))
        .map_err(|error| error.to_string())?;
    Ok((info, Some(schemas)))
}

struct RemoveOnDrop(PathBuf);

impl Drop for RemoveOnDrop {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

#[derive(Debug)]
struct PythonInterpreterPaths {
    libdir: String,
    site_paths: Vec<String>,
}

fn query_python_paths(python: &Path) -> Result<PythonInterpreterPaths, String> {
    let output = std::process::Command::new(python)
        .args([
            "-c",
            // The user site (`pip install --user`) is baked only when this
            // interpreter enables it; the host otherwise never sees packages
            // the build's own import of `node.py` resolved.
            "import json, site, sysconfig; print(json.dumps({'libdir': sysconfig.get_config_var('LIBDIR') or '', 'purelib': sysconfig.get_path('purelib') or '', 'platlib': sysconfig.get_path('platlib') or '', 'usersite': (site.getusersitepackages() or '') if site.ENABLE_USER_SITE else ''}))",
        ])
        .output()
        .map_err(|error| format!("interpreter query failed: {error}"))?;
    if !output.status.success() {
        let stdout = String::from_utf8_lossy(&output.stdout);
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!("interpreter query failed: {stderr}{stdout}"));
    }
    let paths: serde_json::Value = serde_json::from_slice(&output.stdout)
        .map_err(|error| format!("interpreter query returned invalid JSON: {error}"))?;
    let libdir = paths
        .get("libdir")
        .and_then(serde_json::Value::as_str)
        .unwrap_or_default()
        .to_string();
    let mut site_paths = Vec::new();
    for key in ["purelib", "platlib", "usersite"] {
        let Some(path) = paths.get(key).and_then(serde_json::Value::as_str) else {
            continue;
        };
        if path.is_empty() || !Path::new(path).is_dir() || site_paths.iter().any(|p| p == path) {
            continue;
        }
        site_paths.push(path.to_string());
    }
    Ok(PythonInterpreterPaths { libdir, site_paths })
}

/// A `CERULION_PYTHON` value as the interpreter path the build uses.
///
/// Anchored to the CLI's `cwd` BEFORE any subprocess is launched: the
/// metadata query runs with `current_dir(node_dir)`, so a relative value such
/// as `./.venv/bin/python` that resolves in the workspace root would otherwise
/// be looked up under `nodes/<TYPE>` and fail there. `None` when the anchored
/// path is not a file, which falls through to the workspace venv and `python3`.
fn python_override(value: &std::ffi::OsStr, cwd: &Path) -> Option<PathBuf> {
    let path = PathBuf::from(value);
    let path = if path.is_absolute() {
        path
    } else {
        cwd.join(path)
    };
    path.is_file().then_some(path)
}

fn resolve_python(node_dir: &Path) -> PathBuf {
    std::env::var_os("CERULION_PYTHON")
        .and_then(|value| {
            let cwd = std::env::current_dir().ok()?;
            python_override(&value, &cwd)
        })
        .or_else(|| {
            let path = node_dir
                .ancestors()
                .nth(2)
                .map(|root| root.join(".venv/bin/python"))?;
            path.is_file().then_some(path)
        })
        .unwrap_or_else(|| std::path::PathBuf::from("python3"))
}

fn python_paths_for_new_node(
    node_dir: &Path,
    node_type: &str,
) -> CliResult<PythonInterpreterPaths> {
    let python = resolve_python(node_dir);
    query_python_paths(&python).map_err(|reason| {
        CliError::Validation(format!(
            "Python interpreter {} path query failed for node '{}': {reason}",
            python.display(),
            node_type
        ))
    })
}

fn regenerate_python_info_with(node_dir: &Path, node_type: &str, python: &Path) -> CliResult<()> {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
    let info_path = node_dir.join(format!(
        ".cerulion_info.{}.{}.json",
        std::process::id(),
        seq
    ));
    let host_spec_path = node_dir.join(format!(
        ".cerulion_host_spec.{}.{}.json",
        std::process::id(),
        seq
    ));
    for path in [&info_path, &host_spec_path] {
        let file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .map_err(|error| CliError::BuildFailed {
                target: node_type.to_string(),
                reason: format!("python metadata temp file {}: {error}", path.display()),
            })?;
        drop(file);
    }
    // The import path the embedded host resolves at run time, so the build
    // imports `node.py` against the same modules the node will: a file beside
    // `node.py` first (the host's node-directory finder outranks every path
    // entry), then `CERULION_PY_PATH`, then the interpreter's own path. A
    // `helpers.py` on `CERULION_PY_PATH` must not supply the build a period or
    // schema the host then reads from the node's own `helpers.py`: the baked
    // metadata would fail the host's stale-metadata check at init. The same
    // process then writes the workspace's `cerulion.msgs` type stubs to
    // `<workspace>/.cerulion/python/cerulion-stubs/` for editors (skipped by
    // a `cerulion` that predates them; a failure to write them is a warning,
    // never a failed build).
    let script = r#"
import importlib.util
import os
import pathlib
import sys
for entry in reversed([p for p in os.environ.get("CERULION_PY_PATH", "").split(os.pathsep) if p]):
    sys.path.insert(0, entry)
root = pathlib.Path.cwd()
sys.path.insert(0, str(root))
spec = importlib.util.spec_from_file_location("node", root / "node.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
classes = [value for value in vars(module).values()
           if isinstance(value, type) and hasattr(value, "__cerulion_info__")]
if len(classes) != 1:
    raise RuntimeError("expected exactly one decorated node class")
pathlib.Path(sys.argv[1]).write_text(classes[0].__cerulion_info__(), encoding="utf-8")
host_spec = getattr(classes[0], "__cerulion_host_spec__", None)
pathlib.Path(sys.argv[2]).write_text(
    host_spec() if callable(host_spec) else "",
    encoding="utf-8",
)
try:
    from cerulion.msgs._stubs import write_workspace_stubs
except ImportError:
    write_workspace_stubs = None
if write_workspace_stubs is not None:
    try:
        write_workspace_stubs(os.path.join(os.environ["CERULION_WORKSPACE"], ".cerulion", "python"))
    except Exception as error:
        print(f"warning: the workspace type stubs were not written: {error}", file=sys.stderr)
"#;
    let _remove_info = RemoveOnDrop(info_path.clone());
    let _remove_host_spec = RemoveOnDrop(host_spec_path.clone());
    let output = std::process::Command::new(python)
        .arg("-c")
        .arg(script)
        .arg(&info_path)
        .arg(&host_spec_path)
        .current_dir(node_dir)
        .env(
            "CERULION_WORKSPACE",
            node_dir.parent().and_then(Path::parent).unwrap_or(node_dir),
        )
        .output()
        .map_err(|error| CliError::BuildFailed {
            target: node_type.to_string(),
            reason: format!("python metadata generation failed: {error}"),
        })?;
    if !output.status.success() {
        let stdout = String::from_utf8_lossy(&output.stdout);
        let stderr = String::from_utf8_lossy(&output.stderr);
        let reason = if stderr.contains("No module named 'cerulion'") {
            format!(
                "{stderr}{stdout}Python interpreter {} cannot import cerulion; install it with `{} -m pip install cerulion`",
                python.display(),
                python.display()
            )
        } else {
            format!("{stderr}{stdout}")
        };
        return Err(CliError::BuildFailed {
            target: node_type.to_string(),
            reason: format!("python metadata generation failed: {reason}"),
        });
    }
    let json = std::fs::read_to_string(&info_path).map_err(|error| CliError::BuildFailed {
        target: node_type.to_string(),
        reason: format!("python metadata generation produced invalid JSON: {error}"),
    })?;
    let mut documents = serde_json::Deserializer::from_str(&json).into_iter::<serde_json::Value>();
    let first = documents
        .next()
        .transpose()
        .map_err(|error| CliError::BuildFailed {
            target: node_type.to_string(),
            reason: format!("python metadata generation produced invalid JSON: {error}"),
        })?;
    let value = match (first, documents.next()) {
        (Some(value), None) => value,
        _ => {
            return Err(CliError::BuildFailed {
                target: node_type.to_string(),
                reason:
                    "python metadata generation produced invalid JSON: expected exactly one document"
                        .to_string(),
            });
        }
    };
    if !value.is_object()
        || !value.get("inputs").is_some_and(serde_json::Value::is_array)
        || !value
            .get("outputs")
            .is_some_and(serde_json::Value::is_array)
    {
        return Err(CliError::BuildFailed {
            target: node_type.to_string(),
            reason: "python metadata generation produced invalid JSON: expected object with inputs and outputs arrays"
                .to_string(),
        });
    }
    if let Some(reason) = python_declaration_refusal(&value) {
        return Err(CliError::BuildFailed {
            target: node_type.to_string(),
            reason,
        });
    }
    let (info_json, port_schemas) =
        split_port_schemas(value).map_err(|reason| CliError::BuildFailed {
            target: node_type.to_string(),
            reason: format!("python metadata generation produced invalid JSON: {reason}"),
        })?;
    let host_spec_raw =
        std::fs::read_to_string(&host_spec_path).map_err(|error| CliError::BuildFailed {
            target: node_type.to_string(),
            reason: format!("python host spec generation failed: {error}"),
        })?;
    let host_spec_json = if host_spec_raw.trim().is_empty() {
        None
    } else {
        let mut docs =
            serde_json::Deserializer::from_str(&host_spec_raw).into_iter::<serde_json::Value>();
        let doc = docs
            .next()
            .transpose()
            .map_err(|error| CliError::BuildFailed {
                target: node_type.to_string(),
                reason: format!("python host spec generation produced invalid JSON: {error}"),
            })?;
        match (doc, docs.next()) {
            (Some(val), None) if val.is_object() => Some(serde_json::to_string(&val).map_err(
                |error| CliError::BuildFailed {
                    target: node_type.to_string(),
                    reason: format!("python host spec serialization failed: {error}"),
                },
            )?),
            _ => {
                return Err(CliError::BuildFailed {
                    target: node_type.to_string(),
                    reason:
                        "python host spec generation produced invalid JSON: expected one object"
                            .to_string(),
                });
            }
        }
    };
    let lib_path = node_dir.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib_path)?;
    let updated = regenerate_info_block_with_host_spec(
        &source,
        &info_json,
        port_schemas.as_deref(),
        host_spec_json.as_deref(),
    )?;
    std::fs::write(lib_path, updated)?;
    Ok(())
}

fn regenerate_python_build_rs_with(
    node_dir: &Path,
    node_type: &str,
    python: &Path,
    paths: &PythonInterpreterPaths,
) -> CliResult<()> {
    let libdir = paths.libdir.as_str();
    if libdir.is_empty() {
        tracing::warn!(
            python = %python.display(),
            "Python interpreter LIBDIR is empty; the node cdylib will not carry a libpython rpath"
        );
    }

    let build_path = node_dir.join("build.rs");
    let source = std::fs::read_to_string(&build_path).unwrap_or_default();
    let start_marker = "// CERULION:LIBDIR_START";
    let end_marker = "// CERULION:LIBDIR_END";
    let updated = if let Some(start) = source.find(start_marker) {
        let end_rel = source[start..].find(end_marker).ok_or_else(|| {
            CliError::Validation("missing CERULION:LIBDIR_END marker".to_string())
        })?;
        let end = start + end_rel + end_marker.len();
        let replacement = templates::generate_python_build_rs(libdir);
        let replacement_start = replacement
            .find(start_marker)
            .expect("Python build template must have a LIBDIR start marker");
        let replacement_end = replacement
            .find(end_marker)
            .expect("Python build template must have a LIBDIR end marker")
            + end_marker.len();
        let mut result = String::with_capacity(source.len() + replacement.len());
        result.push_str(&source[..start]);
        result.push_str(&replacement[replacement_start..replacement_end]);
        result.push_str(&source[end..]);
        result
    } else {
        templates::generate_python_build_rs(libdir)
    };
    std::fs::write(build_path, updated).map_err(|error| CliError::BuildFailed {
        target: node_type.to_string(),
        reason: format!("Python build script generation failed: {error}"),
    })?;
    Ok(())
}

fn regenerate_python_sys_path_with(
    node_dir: &Path,
    node_type: &str,
    site_paths: &[String],
) -> CliResult<()> {
    let lib_path = node_dir.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib_path)?;
    let block =
        templates::generate_python_sys_path_block(&node_dir.display().to_string(), site_paths);
    let updated = if let Some(start) = source.find("// CERULION:SYSPATH_START") {
        let end_rel = source[start..]
            .find("// CERULION:SYSPATH_END")
            .ok_or_else(|| {
                CliError::Validation("missing CERULION:SYSPATH_END marker".to_string())
            })?;
        let end = start + end_rel + "// CERULION:SYSPATH_END".len();
        let block_start = block
            .find("// CERULION:SYSPATH_START")
            .expect("Python sys.path template must have a start marker");
        let block_end = block
            .find("// CERULION:SYSPATH_END")
            .expect("Python sys.path template must have an end marker")
            + "// CERULION:SYSPATH_END".len();
        let mut result = String::with_capacity(source.len() + block.len());
        result.push_str(&source[..start]);
        result.push_str(&block[block_start..block_end]);
        result.push_str(&source[end..]);
        result
    } else {
        let start = source
            .find("    sys_path: [")
            .ok_or_else(|| CliError::Validation("missing Python sys_path list".to_string()))?;
        let end = start
            + source[start..].find("    ],").ok_or_else(|| {
                CliError::Validation("missing Python sys_path list end".to_string())
            })?
            + "    ],".len();
        let replacement = format!("{block},");
        let mut result = String::with_capacity(source.len() + replacement.len());
        result.push_str(&source[..start]);
        result.push_str(&replacement);
        result.push_str(&source[end..]);
        result
    };
    std::fs::write(&lib_path, updated).map_err(|error| CliError::BuildFailed {
        target: node_type.to_string(),
        reason: format!("Python sys.path generation failed: {error}"),
    })?;
    Ok(())
}

/// Add a `use` import for a schema type if not already present.
fn add_import_if_needed(source: &str, schema: &str) -> String {
    let import = templates::schema_to_import(schema);
    let use_line = format!("use {};", import);

    if source.contains(&use_line) {
        return source.to_string();
    }

    // Insert after the last `use` line
    let mut lines: Vec<&str> = source.lines().collect();
    let mut last_use_idx = None;
    for (i, line) in lines.iter().enumerate() {
        if line.starts_with("use ") {
            last_use_idx = Some(i);
        }
    }

    if let Some(idx) = last_use_idx {
        lines.insert(idx + 1, &use_line);
    } else {
        lines.insert(0, &use_line);
    }

    let mut result = lines.join("\n");
    if source.ends_with('\n') {
        result.push('\n');
    }
    result
}

/// Add a node crate to workspace `Cargo.toml` members.
pub(crate) fn add_workspace_member(cargo_toml: &Path, node_type: &str) -> CliResult<()> {
    let content = std::fs::read_to_string(cargo_toml)?;
    let member_entry = format!("\"nodes/{}\"", node_type);

    if content.contains(&member_entry) {
        return Ok(());
    }

    // Replace `members = [...]` with updated list
    let re = regex::Regex::new(r#"members\s*=\s*\[([^\]]*)\]"#)
        .map_err(|e| CliError::Validation(format!("regex error: {}", e)))?;

    let updated = if let Some(captures) = re.captures(&content) {
        let existing = captures.get(1).unwrap().as_str().trim();
        let new_members = if existing.is_empty() || existing == "\"nodes/*\"" {
            // Glob pattern or empty — keep as-is since we use glob
            return Ok(());
        } else {
            format!("{}, {}", existing.trim_end_matches(','), member_entry)
        };
        re.replace(&content, format!("members = [{}]", new_members))
            .to_string()
    } else {
        content
    };

    std::fs::write(cargo_toml, updated)?;
    Ok(())
}

/// Remove a node crate from workspace `Cargo.toml` members.
fn remove_workspace_member(cargo_toml: &Path, node_type: &str) -> CliResult<()> {
    let content = std::fs::read_to_string(cargo_toml)?;
    let member_entry = format!("\"nodes/{}\"", node_type);

    if !content.contains(&member_entry) {
        return Ok(());
    }

    // Remove the specific member entry (with optional trailing comma/whitespace)
    let pattern = format!(r#",?\s*"nodes/{}"\s*,?"#, regex::escape(node_type));
    let re = regex::Regex::new(&pattern)
        .map_err(|e| CliError::Validation(format!("regex error: {}", e)))?;
    let updated = re.replace(&content, "").to_string();

    std::fs::write(cargo_toml, updated)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn modifying_raw_ports_keeps_author_logic_and_updates_stable_wire_facts() {
        let mut metadata = crate::node_metadata::NodeMetadata::new("raw_ffi_template", None);
        let original = crate::templates::generate_lib_rs(&metadata)
            .replace("wrapping_add(1)", "wrapping_add(100)");
        metadata.inputs.push(crate::node_metadata::PortDef {
            name: "velocity".into(),
            schema: Some("geometry_msgs/Vector3".into()),
            schema_alternatives: vec![],
            trigger: false,
            backpressure: cerulion_core::graph::node::BackpressurePolicy::DropOldest,
        });
        metadata.outputs.push(crate::node_metadata::PortDef {
            name: "text".into(),
            schema: Some("std_msgs/String".into()),
            schema_alternatives: vec![],
            trigger: false,
            backpressure: cerulion_core::graph::node::BackpressurePolicy::DropOldest,
        });
        let first = super::update_info_fn(&original, &metadata).unwrap();
        let second = super::update_info_fn(&original, &metadata).unwrap();
        assert_eq!(first, second);
        assert_eq!(
            first.split("// CERULION:INFO_START").next(),
            original.split("// CERULION:INFO_START").next()
        );
        assert!(first.contains("wrapping_add(100)"));
        assert!(
            first.contains("HostClient::request::<native_ros2_messages::geometry_msgs::Vector3>()")
        );
        assert!(first.contains("HostClient::request::<native_ros2_messages::std_msgs::String>()"));
        syn::parse_file(&first).expect("modified raw source remains valid Rust");
    }

    /// Run `f` with `CERULION_PY_PATH` set to `value`, then put the previous
    /// value back. The variable is process-wide and the library tests run in
    /// parallel, so every test that sets it takes this one lock: without it
    /// one test's `remove_var` can land before another's interpreter starts.
    fn with_cerulion_py_path<T>(value: &std::path::Path, f: impl FnOnce() -> T) -> T {
        static PY_PATH_ENV: std::sync::Mutex<()> = std::sync::Mutex::new(());
        let _guard = PY_PATH_ENV
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let previous = std::env::var_os("CERULION_PY_PATH");
        std::env::set_var("CERULION_PY_PATH", value);
        let result = f();
        match previous {
            Some(previous) => std::env::set_var("CERULION_PY_PATH", previous),
            None => std::env::remove_var("CERULION_PY_PATH"),
        }
        result
    }

    #[test]
    fn python_metadata_generation_imports_through_cerulion_py_path() {
        // `node.py` imports a helper that lives only on `CERULION_PY_PATH`,
        // exactly as the embedded host would resolve it at run time; the
        // regenerated INFO block carries the metadata that helper supplied.
        let temp = tempfile::tempdir().expect("tempdir");
        let extra = temp.path().join("extra");
        std::fs::create_dir_all(&extra).expect("extra dir");
        std::fs::write(
            extra.join("py_path_shim.py"),
            "INFO = '{\"inputs\":[],\"outputs\":[],\"policy\":{\"period_ms\":7}}'\n",
        )
        .expect("shim");
        let node_dir = temp.path().join("nodes/probe");
        std::fs::create_dir_all(node_dir.join("src")).expect("node dir");
        std::fs::write(
            node_dir.join("node.py"),
            "import py_path_shim\n\n\nclass Probe:\n    __cerulion_info__ = staticmethod(lambda: py_path_shim.INFO)\n",
        )
        .expect("node.py");
        std::fs::write(
            node_dir.join("src/lib.rs"),
            "// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"{}\\0\";\n// CERULION:INFO_END\n",
        )
        .expect("lib.rs");
        let python = std::process::Command::new("python3")
            .arg("--version")
            .output()
            .map(|output| output.status.success())
            .unwrap_or(false);
        if !python {
            eprintln!("python3 is not available; skipping");
            return;
        }

        with_cerulion_py_path(&extra, || {
            super::regenerate_python_info_with(&node_dir, "probe", Path::new("python3"))
        })
        .expect("metadata regenerates through CERULION_PY_PATH");
        let source = std::fs::read_to_string(node_dir.join("src/lib.rs")).expect("lib.rs");
        assert!(
            source.contains(r#"\"period_ms\":7"#),
            "the shim's metadata must reach INFO_BYTES: {source}"
        );
    }

    #[test]
    fn python_metadata_generation_prefers_a_sibling_over_cerulion_py_path() {
        // The same helper name beside `node.py` and on `CERULION_PY_PATH`: the
        // embedded host serves the sibling, so the build must read its
        // metadata from the sibling too, or the baked INFO disagrees with the
        // node the host runs and init fails the stale-metadata check.
        let temp = tempfile::tempdir().expect("tempdir");
        let extra = temp.path().join("extra");
        std::fs::create_dir_all(&extra).expect("extra dir");
        std::fs::write(
            extra.join("py_path_shim.py"),
            "INFO = '{\"inputs\":[],\"outputs\":[],\"policy\":{\"period_ms\":7}}'\n",
        )
        .expect("path shim");
        let node_dir = temp.path().join("nodes/probe");
        std::fs::create_dir_all(node_dir.join("src")).expect("node dir");
        std::fs::write(
            node_dir.join("py_path_shim.py"),
            "INFO = '{\"inputs\":[],\"outputs\":[],\"policy\":{\"period_ms\":5}}'\n",
        )
        .expect("sibling shim");
        std::fs::write(
            node_dir.join("node.py"),
            "import py_path_shim\n\n\nclass Probe:\n    __cerulion_info__ = staticmethod(lambda: py_path_shim.INFO)\n",
        )
        .expect("node.py");
        std::fs::write(
            node_dir.join("src/lib.rs"),
            "// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"{}\\0\";\n// CERULION:INFO_END\n",
        )
        .expect("lib.rs");
        let python = std::process::Command::new("python3")
            .arg("--version")
            .output()
            .map(|output| output.status.success())
            .unwrap_or(false);
        if !python {
            eprintln!("python3 is not available; skipping");
            return;
        }

        with_cerulion_py_path(&extra, || {
            super::regenerate_python_info_with(&node_dir, "probe", Path::new("python3"))
        })
        .expect("metadata regenerates");
        let source = std::fs::read_to_string(node_dir.join("src/lib.rs")).expect("lib.rs");
        assert!(
            source.contains(r#"\"period_ms\":5"#) && !source.contains(r#"\"period_ms\":7"#),
            "the sibling's metadata must win over CERULION_PY_PATH: {source}"
        );
    }

    #[test]
    fn relative_python_override_is_anchored_to_the_cli_cwd() {
        // `CERULION_PYTHON=./.venv/bin/python` names a file under the cwd;
        // the build must hand its subprocesses an absolute path, because the
        // metadata query runs from the node directory where `./.venv` is not.
        let temp = tempfile::tempdir().expect("tempdir");
        let cwd = temp.path();
        std::fs::create_dir_all(cwd.join(".venv/bin")).expect("venv dir");
        std::fs::write(cwd.join(".venv/bin/python"), b"").expect("python");

        let resolved = super::python_override(std::ffi::OsStr::new("./.venv/bin/python"), cwd)
            .expect("an existing relative interpreter resolves");
        assert!(resolved.is_absolute(), "{}", resolved.display());
        assert_eq!(resolved, cwd.join("./.venv/bin/python"));

        // An absolute value is taken as given; a missing file is no override.
        let absolute = cwd.join(".venv/bin/python");
        assert_eq!(
            super::python_override(absolute.as_os_str(), Path::new("/nowhere")),
            Some(absolute)
        );
        assert_eq!(
            super::python_override(std::ffi::OsStr::new("./missing/python"), cwd),
            None
        );
    }

    /// Each delivered line, with the head of one that was dropped as `Err`.
    fn capped_lines(input: &[u8], cap: usize) -> Vec<Result<Vec<u8>, Vec<u8>>> {
        let out = std::cell::RefCell::new(Vec::new());
        // A one byte buffer forces the line to span many fill_buf calls.
        for_each_capped_line(std::io::BufReader::with_capacity(1, input), cap, &mut |l| {
            out.borrow_mut().push(match l {
                CappedLine::Whole(bytes) => Ok(bytes.to_vec()),
                CappedLine::Dropped { head } => Err(head.to_vec()),
            })
        });
        out.into_inner()
    }

    #[test]
    fn capped_lines_split_on_newline_and_keep_a_final_unterminated_line() {
        let ok = |bytes: &[u8]| Ok(bytes.to_vec());
        assert_eq!(
            capped_lines(b"ab\n\ncd\nef", 16),
            vec![ok(b"ab"), ok(b""), ok(b"cd"), ok(b"ef")]
        );
        assert!(capped_lines(b"", 16).is_empty());
    }

    #[test]
    fn capped_lines_report_an_over_long_line_with_its_head_and_keep_its_neighbours() {
        let ok = |bytes: &[u8]| Ok(bytes.to_vec());
        let dropped = |bytes: &[u8]| Err(bytes.to_vec());
        assert_eq!(
            capped_lines(b"ok\n0123456789\nnext\n", 4),
            vec![ok(b"ok"), dropped(b"0123456789"), ok(b"next")]
        );
        // Exactly at the cap is kept; one past is reported.
        assert_eq!(capped_lines(b"abcd\n", 4), vec![ok(b"abcd")]);
        assert_eq!(capped_lines(b"abcde\n", 4), vec![dropped(b"abcde")]);
        // An over-long unterminated tail is reported too.
        assert_eq!(capped_lines(b"abcde", 4), vec![dropped(b"abcde")]);
        // The head is bounded.
        let long = vec![b'z'; 1000];
        let got = capped_lines(&long, 4);
        assert_eq!(got, vec![Err(vec![b'z'; DROPPED_HEAD_BYTES])]);
    }

    #[test]
    fn the_head_kept_of_a_dropped_line_tells_a_compiler_message_from_an_artifact() {
        let message = br#"{"reason":"compiler-message","package_id":"x","message":{}}"#;
        let artifact = br#"{"reason":"compiler-artifact","package_id":"x"}"#;
        assert!(message.starts_with(COMPILER_MESSAGE_HEAD));
        assert!(!artifact.starts_with(COMPILER_MESSAGE_HEAD));
        assert!(DROPPED_HEAD_BYTES >= COMPILER_MESSAGE_HEAD.len());
    }

    #[test]
    fn the_stand_in_for_a_dropped_line_is_a_compiler_message() {
        let value: serde_json::Value = serde_json::from_str(DROPPED_MESSAGE_LINE).unwrap();
        assert_eq!(value["reason"], "compiler-message");
        assert_eq!(value["message"]["level"], "warning");
        assert!(value["message"]["message"]
            .as_str()
            .unwrap()
            .contains("1 MiB"));
    }

    use super::*;

    fn setup_workspace() -> (tempfile::TempDir, std::path::PathBuf, std::path::PathBuf) {
        let tmp = tempfile::tempdir().unwrap();
        let ws = crate::workspace::workspace_create(tmp.path(), "test_ws").unwrap();
        let nodes_dir = ws.nodes_dir.clone();
        let cargo_toml = ws.root.join("Cargo.toml");
        (tmp, nodes_dir, cargo_toml)
    }

    #[test]
    fn test_regenerate_info_block_bakes_host_spec_and_upgrades_three_arg_export() {
        let legacy = "// SPDX-License-Identifier: AGPL-3.0-only\n// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"{}\\0\";\n// CERULION:INFO_END\n\ncerulion_pynode::export_node! {\n    module: \"node\",\n    sys_path: [],\n    info: INFO_BYTES\n}\n";
        let spec = r#"{"class_name":"S","state_fields":[],"custom_state":false,"accumulate_caps":[],"external":false}"#;
        let updated = regenerate_info_block_with_host_spec(
            legacy,
            r#"{"inputs":[],"outputs":[]}"#,
            None,
            Some(spec),
        )
        .unwrap();
        assert!(updated.contains("static HOST_SPEC: &[u8] = b\"{\\\"class_name\\\":\\\"S\\\""));
        assert!(updated.contains("    info: INFO_BYTES,\n    host_spec: HOST_SPEC\n}"));
        let second = regenerate_info_block_with_host_spec(
            &updated,
            r#"{"inputs":[],"outputs":[]}"#,
            None,
            Some(spec),
        )
        .unwrap();
        assert_eq!(second, updated);

        let trailing = "// SPDX-License-Identifier: AGPL-3.0-only\n// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"{}\\0\";\n// CERULION:INFO_END\n\ncerulion_pynode::export_node! {\n    module: \"node\",\n    sys_path: [],\n    info: INFO_BYTES,\n}\n";
        let upgraded_trailing = regenerate_info_block_with_host_spec(
            trailing,
            r#"{"inputs":[],"outputs":[]}"#,
            None,
            Some(spec),
        )
        .unwrap();
        assert!(upgraded_trailing.contains("    info: INFO_BYTES,\n    host_spec: HOST_SPEC,\n}"));

        let custom = "// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"{}\\0\";\n// CERULION:INFO_END\nfn custom() {}\n";
        assert!(regenerate_info_block_with_host_spec(
            custom,
            r#"{"inputs":[],"outputs":[]}"#,
            None,
            Some(spec),
        )
        .is_err());
    }

    #[test]
    fn test_node_create_source_has_prelude() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        assert!(src.contains("use cerulion_core::prelude::*;"));
        // macro is bare or carries trigger hints; the
        // node type comes from the folder name, not from `type_name = ...`.
        assert!(src.contains("#[cerulion_node"));
        assert!(src.contains("#[cerulion_node_impl]"));
        assert!(src.contains("fn tick("));
        assert!(!src.contains("type_name"));
    }

    #[test]
    fn test_node_create_files_exist() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();

        assert!(nodes_dir.join("camera/Cargo.toml").exists());
        assert!(nodes_dir.join("camera/src/lib.rs").exists());
    }

    #[test]
    fn python_port_schemas_move_out_of_info_bytes_and_round_trip_through_metadata() {
        let value: serde_json::Value = serde_json::from_str(
            r#"{"inputs":[{"name":"inp","schema":"std_msgs/Float64","schema_hash":7}],"outputs":[{"name":"out","schema":"geometry_msgs/Vector3","schema_hash":15293913555552287199}],"policy":{"period_ms":5}}"#,
        )
        .unwrap();
        let (info, schemas) = split_port_schemas(value).unwrap();
        assert!(!info.contains("\"schema\""), "{info}");
        assert!(info.contains("15293913555552287199"), "{info}");
        let schemas = schemas.unwrap();
        assert_eq!(
            schemas,
            r#"{"inputs":{"inp":"std_msgs/Float64"},"outputs":{"out":"geometry_msgs/Vector3"}}"#
        );
        let source = "// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"old\\0\";\n// CERULION:INFO_END\n";
        let block = regenerate_info_block_with_port_schemas(source, &info, Some(&schemas)).unwrap();
        assert_eq!(
            regenerate_info_block_with_port_schemas(&block, &info, Some(&schemas)).unwrap(),
            block
        );
        let tmp = tempfile::TempDir::new().unwrap();
        let node_dir = tmp.path().join("pyecho");
        std::fs::create_dir_all(node_dir.join("src")).unwrap();
        std::fs::write(node_dir.join("src/lib.rs"), &block).unwrap();
        let metadata = parse_node_metadata(&node_dir).unwrap();
        assert_eq!(
            metadata.inputs[0].schema.as_deref(),
            Some("std_msgs/Float64")
        );
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );
    }

    #[test]
    fn python_port_schemas_reject_non_string_and_duplicate_ports() {
        let bad: serde_json::Value =
            serde_json::from_str(r#"{"inputs":[{"name":"inp","schema":3}],"outputs":[]}"#).unwrap();
        assert!(split_port_schemas(bad)
            .unwrap_err()
            .contains("not a string"));
        let dup: serde_json::Value = serde_json::from_str(
            r#"{"inputs":[],"outputs":[{"name":"o","schema":"a/B"},{"name":"o","schema":"a/B"}]}"#,
        )
        .unwrap();
        assert!(split_port_schemas(dup)
            .unwrap_err()
            .contains("declared twice"));
        let none: serde_json::Value =
            serde_json::from_str(r#"{"inputs":["inp"],"outputs":[]}"#).unwrap();
        assert_eq!(split_port_schemas(none).unwrap().1, None);
    }

    #[test]
    fn a_python_declaration_that_sets_publisher_for_every_output_is_refused() {
        let declaration = |key: &str| {
            serde_json::from_str::<serde_json::Value>(&format!(
                r#"{{"inputs":[],"outputs":[{{"name":"out","schema_hash":7}}]{key}}}"#
            ))
            .unwrap()
        };
        let refusal = "`publisher_for_every_output` is set by the `#[cerulion_node]` macro and \
                       cannot appear in a Python node declaration";
        for set in [
            r#","publisher_for_every_output":true"#,
            r#","publisher_for_every_output":false"#,
        ] {
            assert_eq!(
                python_declaration_refusal(&declaration(set)).as_deref(),
                Some(refusal),
                "{set}"
            );
        }
        assert_eq!(python_declaration_refusal(&declaration("")), None);
    }

    #[test]
    fn python_info_block_replacement_is_idempotent_and_requires_markers() {
        let source = "before\n// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"old\\0\";\n// CERULION:INFO_END\nafter\n";
        let json = r#"{"inputs":[],"outputs":[],"policy":{"period_ms":1}}"#;
        let replaced = regenerate_info_block(source, json).unwrap();
        assert!(replaced.contains(r#"static INFO_BYTES: &[u8] = b"{\"inputs\":[],\"outputs\":[],\"policy\":{\"period_ms\":1}}\0";"#));
        assert_eq!(regenerate_info_block(&replaced, json).unwrap(), replaced);
        assert!(regenerate_info_block("no markers", json).is_err());
    }

    #[test]
    fn python_node_create_rejects_unusable_port_sets_before_writing() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let port = |name: &str| ("geometry_msgs/Vector3".to_string(), name.to_string());
        let cases = [
            (
                NodeCreateOptions {
                    inputs: vec![port("inp")],
                    trigger: Some("missing".to_string()),
                    language: NodeLanguage::Python,
                    ..NodeCreateOptions::default()
                },
                None,
                "trigger 'missing' does not name an input port",
            ),
            (
                NodeCreateOptions {
                    inputs: vec![port("same")],
                    outputs: vec![port("same")],
                    language: NodeLanguage::Python,
                    ..NodeCreateOptions::default()
                },
                Some(cerulion_core::MacroPolicy::Period { period_ms: 10 }),
                "port name 'same' is declared as both an input and an output",
            ),
            (
                NodeCreateOptions {
                    inputs: vec![port("only")],
                    language: NodeLanguage::Python,
                    ..NodeCreateOptions::default()
                },
                Some(cerulion_core::MacroPolicy::Sync { window_ms: 10 }),
                "a sync_window_ms Python node aligns two or more inputs",
            ),
        ];
        for (options, policy, expected) in cases {
            let err = node_create_with_options(&nodes_dir, &cargo_toml, "bad", policy, &options)
                .unwrap_err();
            assert!(err.to_string().contains(expected), "{err}");
            assert!(!nodes_dir.join("bad").exists());
        }
    }

    #[test]
    fn python_node_create_writes_scaffold() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let options = NodeCreateOptions {
            outputs: vec![("geometry_msgs/Vector3".to_string(), "out".to_string())],
            inputs: vec![("geometry_msgs/Vector3".to_string(), "inp".to_string())],
            language: NodeLanguage::Python,
            ..NodeCreateOptions::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "camera",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &options,
        )
        .unwrap();
        let root = nodes_dir.join("camera");
        assert!(std::fs::read_to_string(root.join("Cargo.toml"))
            .unwrap()
            .contains("cerulion_pynode"));
        assert!(std::fs::read_to_string(root.join("src/lib.rs"))
            .unwrap()
            .contains("export_node!"));
        let build_rs = std::fs::read_to_string(root.join("build.rs")).unwrap();
        assert!(build_rs.contains("// CERULION:LIBDIR_START"));
        assert!(build_rs.contains("cargo:rustc-link-arg=-Wl,-rpath,"));
        assert!(build_rs.contains("cargo:rerun-if-changed=build.rs"));
        assert!(std::fs::read_to_string(root.join("node.py"))
            .unwrap()
            .contains("cerulion"));
        // The schema names are readable before the first `node build`, so a
        // `node stage` straight after `node create` stages them, not blanks.
        let metadata = parse_node_metadata(&root).unwrap();
        assert_eq!(
            metadata.inputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );
    }

    #[test]
    fn python_node_without_policy_or_trigger_is_rejected_before_write() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let options = NodeCreateOptions {
            inputs: vec![("geometry_msgs/Vector3".to_string(), "inp".to_string())],
            outputs: vec![("geometry_msgs/Vector3".to_string(), "out".to_string())],
            language: NodeLanguage::Python,
            ..NodeCreateOptions::default()
        };
        let err =
            node_create_with_options(&nodes_dir, &cargo_toml, "missing_policy", None, &options)
                .unwrap_err();
        assert_eq!(
            err.to_string(),
            "Python nodes need a trigger policy: pass -T SCHEMA NAME or --policy SPEC"
        );
        assert!(!nodes_dir.join("missing_policy").exists());
    }

    #[test]
    fn python_node_trigger_without_policy_emits_data_trigger() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let options = NodeCreateOptions {
            inputs: vec![("geometry_msgs/Vector3".to_string(), "inp".to_string())],
            outputs: vec![("geometry_msgs/Vector3".to_string(), "out".to_string())],
            trigger: Some("inp".to_string()),
            language: NodeLanguage::Python,
            ..NodeCreateOptions::default()
        };
        node_create_with_options(&nodes_dir, &cargo_toml, "triggered", None, &options).unwrap();
        let root = nodes_dir.join("triggered");
        let lib = std::fs::read_to_string(root.join("src/lib.rs")).unwrap();
        let source = std::fs::read_to_string(root.join("node.py")).unwrap();
        assert!(lib.contains(r#"\"data_trigger\":{\"input_name\":\"inp\"}"#));
        assert!(source.contains(r#"@cerulion.node(trigger="inp")"#));
        assert!(source.contains("inp = cerulion.input(Vector3, trigger=True)"));
    }

    #[test]
    fn python_node_data_trigger_policy_must_name_the_trigger_input_before_write() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let policy = || {
            Some(MacroPolicy::DataTrigger {
                input_name: "missing".to_string(),
            })
        };
        let mut options = NodeCreateOptions {
            inputs: vec![("geometry_msgs/Vector3".to_string(), "inp".to_string())],
            language: NodeLanguage::Python,
            ..NodeCreateOptions::default()
        };
        let err = node_create_with_options(&nodes_dir, &cargo_toml, "unknown", policy(), &options)
            .unwrap_err();
        assert_eq!(
            err.to_string(),
            "data_trigger policy input 'missing' does not name an input port"
        );
        options
            .inputs
            .push(("geometry_msgs/Vector3".to_string(), "missing".to_string()));
        options.trigger = Some("inp".to_string());
        let err = node_create_with_options(&nodes_dir, &cargo_toml, "conflict", policy(), &options)
            .unwrap_err();
        assert_eq!(
            err.to_string(),
            "trigger 'inp' conflicts with data_trigger policy input 'missing'"
        );
        assert!(!nodes_dir.join("unknown").exists());
        assert!(!nodes_dir.join("conflict").exists());
    }

    #[test]
    fn python_template_quotes_a_schema_no_import_can_name() {
        // A leaf no Python import can spell keeps the quoted-name escape
        // hatch, escaped as a Python literal; a nameable one is imported.
        let inputs = vec![("inp".to_string(), "pkg/Q\"uo\\te\nd".to_string())];
        let outputs = vec![
            ("out".to_string(), "pkg/Plain".to_string()),
            ("kw".to_string(), "pkg/class".to_string()),
            ("deep".to_string(), "a/b/C".to_string()),
        ];
        let source = templates::generate_python_node_py(
            &inputs,
            &outputs,
            &MacroPolicy::Period { period_ms: 1 },
            &[],
        );
        assert!(source.contains("    inp = cerulion.input(\"pkg/Q\\\"uo\\\\te\\nd\")\n"));
        assert!(source.contains("from cerulion.msgs.pkg import Plain\n"));
        assert!(source.contains("    out = cerulion.output(Plain)\n"));
        assert!(source.contains("    kw = cerulion.output(\"pkg/class\")\n"));
        assert!(source.contains("    deep = cerulion.output(\"a/b/C\")\n"));
    }

    #[test]
    fn python_template_reaches_a_leaf_a_port_rebinds_through_its_module() {
        // A port named like an imported class rebinds that name in the class
        // body, so every later port reaches the class through its module.
        let inputs = vec![
            ("Header".to_string(), "std_msgs/Header".to_string()),
            ("Reading".to_string(), "Reading".to_string()),
        ];
        let outputs = vec![
            ("out".to_string(), "std_msgs/Header".to_string()),
            ("raw".to_string(), "Reading".to_string()),
        ];
        let source = templates::generate_python_node_py(
            &inputs,
            &outputs,
            &MacroPolicy::Period { period_ms: 1 },
            &[],
        );
        assert_eq!(
            source.split("\n\n\n").next().unwrap(),
            "import cerulion\n\
             from cerulion import msgs\n\
             from cerulion.msgs import std_msgs"
        );
        for line in [
            "    Header = cerulion.input(std_msgs.Header)\n",
            "    Reading = cerulion.input(msgs.Reading)\n",
            "    out = cerulion.output(std_msgs.Header)\n",
            "    raw = cerulion.output(msgs.Reading)\n",
        ] {
            assert!(source.contains(line), "missing {line:?} in:\n{source}");
        }
    }

    #[test]
    fn python_template_reaches_a_shared_leaf_through_its_module() {
        let inputs = vec![
            ("a".to_string(), "geometry_msgs/Pose2D".to_string()),
            ("b".to_string(), "vision_msgs/Pose2D".to_string()),
            ("c".to_string(), "my-pkg/Node".to_string()),
            ("d".to_string(), "Reading".to_string()),
            ("e".to_string(), "std_msgs/Int32".to_string()),
        ];
        let source = templates::generate_python_node_py(
            &inputs,
            &[],
            &MacroPolicy::Period { period_ms: 1 },
            &[],
        );
        assert_eq!(
            source.split("\n\n\n").next().unwrap(),
            "import cerulion\n\
             from cerulion.msgs import Reading\n\
             from cerulion.msgs import geometry_msgs, my_pkg, vision_msgs\n\
             from cerulion.msgs.std_msgs import Int32"
        );
        for line in [
            "    a = cerulion.input(geometry_msgs.Pose2D)\n",
            "    b = cerulion.input(vision_msgs.Pose2D)\n",
            "    c = cerulion.input(my_pkg.Node)\n",
            "    d = cerulion.input(Reading)\n",
            "    e = cerulion.input(Int32)\n",
        ] {
            assert!(source.contains(line), "{line:?} in {source}");
        }
    }

    #[test]
    fn python_node_rejects_raw_ffi_before_any_write() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let options = NodeCreateOptions {
            language: NodeLanguage::Python,
            raw_ffi: true,
            ..NodeCreateOptions::default()
        };
        let err = node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "python_raw",
            Some(MacroPolicy::Period { period_ms: 1 }),
            &options,
        )
        .unwrap_err();
        assert_eq!(
            err.to_string(),
            "--raw-ffi applies to Rust nodes only; Python nodes always use the embedded-CPython template"
        );
        assert!(!nodes_dir.join("python_raw").exists());
    }

    #[test]
    fn python_port_names_are_validated_before_any_write() {
        let cases = [
            ("1abc", "is not a valid Python identifier"),
            ("with-dash", "is not a valid Python identifier"),
            ("class", "is a Python keyword"),
            ("None", "is a Python keyword"),
            ("loan", "is reserved by the Python node runtime"),
            ("tick", "is reserved by the Python node runtime"),
        ];
        for (index, (name, expected)) in cases.into_iter().enumerate() {
            for position in ["input", "output", "trigger"] {
                let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
                let mut options = NodeCreateOptions {
                    language: NodeLanguage::Python,
                    ..NodeCreateOptions::default()
                };
                match position {
                    "input" => options
                        .inputs
                        .push(("geometry_msgs/Vector3".to_string(), name.to_string())),
                    "output" => options
                        .outputs
                        .push(("geometry_msgs/Vector3".to_string(), name.to_string())),
                    "trigger" => options.trigger = Some(name.to_string()),
                    _ => unreachable!(),
                }
                let node_type = format!("bad_{index}_{position}");
                let err = node_create_with_options(
                    &nodes_dir,
                    &cargo_toml,
                    &node_type,
                    Some(MacroPolicy::Period { period_ms: 1 }),
                    &options,
                )
                .unwrap_err();
                assert!(
                    err.to_string().contains(expected),
                    "{name} ({position}) produced: {err}"
                );
                assert!(!nodes_dir.join(node_type).exists());
            }
        }
    }

    #[test]
    fn python_sync_and_external_policies_emit_their_declarations() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let port = |name: &str| ("geometry_msgs/Vector3".to_string(), name.to_string());
        for (node, policy, decorator, inputs) in [
            (
                "bounded",
                MacroPolicy::Sync { window_ms: 25 },
                "sync_window_ms=25",
                vec![port("left"), port("right")],
            ),
            (
                "unbounded",
                MacroPolicy::UnboundedSync,
                "unbounded_sync=True",
                vec![port("left"), port("right")],
            ),
            (
                "ingress",
                MacroPolicy::External,
                "external=True",
                vec![port("left")],
            ),
        ] {
            let external = matches!(policy, MacroPolicy::External);
            let options = NodeCreateOptions {
                inputs,
                language: NodeLanguage::Python,
                ..NodeCreateOptions::default()
            };
            node_create_with_options(
                &nodes_dir,
                &cargo_toml,
                node,
                Some(policy.clone()),
                &options,
            )
            .unwrap();
            let dir = nodes_dir.join(node);
            let source = std::fs::read_to_string(dir.join("node.py")).unwrap();
            assert!(source.contains(&format!("@cerulion.node({decorator})")));
            assert_eq!(
                source.matches("trigger=True").count(),
                if external { 0 } else { 2 }
            );
            assert_eq!(
                source.contains("def external_source(self):\n        return cerulion.ExternalSource.host_driven()"),
                external
            );
            assert_eq!(parse_node_metadata(&dir).unwrap().policy, Some(policy));
        }
        for (policy, trigger, expected) in [
            (
                MacroPolicy::UnboundedSync,
                None,
                "aligns two or more inputs",
            ),
            (
                MacroPolicy::External,
                Some("left".to_string()),
                "-T declares a data-trigger input",
            ),
        ] {
            let options = NodeCreateOptions {
                inputs: vec![port("left")],
                trigger,
                language: NodeLanguage::Python,
                ..NodeCreateOptions::default()
            };
            let err =
                node_create_with_options(&nodes_dir, &cargo_toml, "bad", Some(policy), &options)
                    .unwrap_err();
            assert!(err.to_string().contains(expected), "{err}");
            assert!(!nodes_dir.join("bad").exists());
        }
    }

    #[test]
    fn python_node_with_no_ports_and_period_policy_scaffolds_empty_class() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let options = NodeCreateOptions {
            language: NodeLanguage::Python,
            ..NodeCreateOptions::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "empty_python",
            Some(MacroPolicy::Period { period_ms: 1 }),
            &options,
        )
        .unwrap();
        let source = std::fs::read_to_string(nodes_dir.join("empty_python/node.py")).unwrap();
        assert!(source.contains("class Node:"));
        assert!(source.contains("        return\n"));
        assert!(!source.contains("Vector3"));
    }

    #[test]
    fn python_modify_applies_ports_and_policy_as_one_transaction() {
        let (_tmp, nodes_dir, _) = setup_workspace();
        let node_dir = nodes_dir.join("python_node");
        std::fs::create_dir_all(&node_dir).unwrap();
        let py_path = node_dir.join("node.py");
        let original = b"import cerulion\n@cerulion.node(period_ms=20)\nclass Node:\n    def tick(self): pass\n";
        std::fs::write(&py_path, original).unwrap();
        let inputs = [("Vector3".to_string(), "reading".to_string())];
        let outputs = [("Vector3".to_string(), "result".to_string())];
        let duplicate = [("Vector3".to_string(), "reading".to_string())];
        let sync = MacroPolicy::UnboundedSync;
        for (outputs, policy, expected) in [
            (&duplicate[..], PythonPolicyEdit::Keep, "already exists"),
            (&outputs[..], PythonPolicyEdit::Set(&sync), "at least two"),
        ] {
            let err = node_modify_python(
                &nodes_dir,
                "python_node",
                PythonNodeEdit {
                    inputs: &inputs,
                    outputs,
                    policy,
                },
            )
            .unwrap_err();
            assert!(err.to_string().contains(expected), "{err}");
            assert_eq!(std::fs::read(&py_path).unwrap(), original);
        }
        assert_eq!(
            node_modify_python(
                &nodes_dir,
                "python_node",
                PythonNodeEdit {
                    inputs: &inputs,
                    outputs: &outputs,
                    policy: PythonPolicyEdit::Set(&MacroPolicy::DataTrigger {
                        input_name: "reading".to_string(),
                    }),
                },
            )
            .unwrap(),
            Some(true)
        );
        let after = std::fs::read_to_string(&py_path).unwrap();
        assert!(after.contains("from cerulion.msgs.geometry_msgs import Vector3"));
        assert!(after.contains("@cerulion.node(trigger=\"reading\")"));
        assert!(after.contains("reading = cerulion.input(Vector3, trigger=True)"));
        assert!(after.contains("result = cerulion.output(Vector3)"));
        assert!(after.ends_with("    def tick(self): pass\n"));
        assert_eq!(std::fs::read_dir(&node_dir).unwrap().count(), 1);
    }

    #[test]
    fn denied_python_build_never_imports_the_node_or_spawns_cargo() {
        let (_tmp, nodes_dir, _) = setup_workspace();
        let node_dir = nodes_dir.join("probe");
        std::fs::create_dir_all(&node_dir).unwrap();
        let sentinel = b"import time as t\nopen('was_imported', 'w').close()\n";
        let path = node_dir.join("node.py");
        let mut source = sentinel.to_vec();
        source.extend(b"t.time_ns()\n");
        std::fs::write(&path, &source).unwrap();
        let err = node_build_with_progress(
            nodes_dir.parent().unwrap(),
            "probe",
            false,
            &mut |_| {},
            &mut |_| panic!("Cargo must not be reached"),
        )
        .unwrap_err();
        assert!(matches!(err, CliError::BuildFailed { .. }));
        assert!(
            err.to_string().contains("node.py:3:1: DENY: time.time_ns"),
            "{err}"
        );
        assert!(!node_dir.join("was_imported").exists());

        std::fs::write(path, sentinel).unwrap();
        let err =
            regenerate_python_info_with(&node_dir, "probe", Path::new("python3")).unwrap_err();
        assert!(err
            .to_string()
            .contains("expected exactly one decorated node class"));
        assert!(
            node_dir.join("was_imported").exists(),
            "the metadata import must trip the sentinel"
        );
    }

    /// Writes a `/bin/sh` stub running `body` at `path`, and returns once it
    /// can be executed (see `crate::fresh_executable`).
    #[cfg(unix)]
    fn install_python_stub(path: &Path, body: &str) {
        crate::fresh_executable::install_script(path, &format!("#!/bin/sh\n{body}\n"));
    }

    #[cfg(unix)]
    #[test]
    fn regenerate_python_info_cleans_temp_file_on_every_result() {
        fn make_stub(dir: &Path, name: &str, body: &str) -> PathBuf {
            let path = dir.join(name);
            install_python_stub(&path, body);
            path
        }

        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let stub_dir = tempfile::tempdir().unwrap();
        let cases = [
            (
                "valid",
                r#"printf '%s' '{"inputs":[],"outputs":[]}' > "$3"; printf 'noise'"#,
                Some(r#"static INFO_BYTES: &[u8] = b"{\"inputs\":[],\"outputs\":[]}\0";"#),
            ),
            (
                "two",
                r#"printf '%s%s' '{"inputs":[],"outputs":[]}' '{"inputs":[],"outputs":[]}' > "$3""#,
                None,
            ),
            ("bad", r#"printf '%s' 'not json' > "$3""#, None),
            ("array", r#"printf '%s' '[]' > "$3""#, None),
            ("stderr", r#"printf '%s' 'stub stderr' >&2; exit 1"#, None),
        ];
        for (name, body, oracle) in cases {
            let node_type = format!("metadata_{name}");
            let options = NodeCreateOptions {
                language: NodeLanguage::Python,
                ..NodeCreateOptions::default()
            };
            node_create_with_options(
                &nodes_dir,
                &cargo_toml,
                &node_type,
                Some(MacroPolicy::Period { period_ms: 1 }),
                &options,
            )
            .unwrap();
            let node_dir = nodes_dir.join(&node_type);
            let stub = make_stub(stub_dir.path(), name, body);
            let result = regenerate_python_info_with(&node_dir, &node_type, &stub);
            match (name, result, oracle) {
                ("valid", Ok(()), Some(expected)) => {
                    let source = std::fs::read_to_string(node_dir.join("src/lib.rs")).unwrap();
                    assert!(
                        source.contains(expected),
                        "lib.rs lacks {expected}: {source}"
                    );
                }
                ("two", Err(err), None) => {
                    assert!(
                        err.to_string().contains("expected exactly one document"),
                        "{err}"
                    );
                }
                ("bad", Err(err), None) => {
                    assert!(err.to_string().contains("produced invalid JSON"), "{err}");
                }
                ("array", Err(err), None) => {
                    assert!(
                        err.to_string()
                            .contains("expected object with inputs and outputs arrays"),
                        "{err}"
                    );
                }
                ("stderr", Err(err), None) => {
                    assert!(err.to_string().contains("stub stderr"), "{err}");
                }
                other => panic!("unexpected metadata result: {other:?}"),
            }
            assert!(!node_dir.join(".cerulion_info.json").exists());
            let leftovers = std::fs::read_dir(&node_dir)
                .unwrap()
                .filter_map(Result::ok)
                .map(|entry| entry.file_name())
                .filter(|name| {
                    let name = name.to_string_lossy();
                    name.starts_with(".cerulion_info.") && name.ends_with(".json")
                })
                .collect::<Vec<_>>();
            assert!(
                leftovers.is_empty(),
                "metadata temp files remain: {leftovers:?}"
            );
        }

        let node_type = "metadata_unique";
        let options = NodeCreateOptions {
            language: NodeLanguage::Python,
            ..NodeCreateOptions::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            node_type,
            Some(MacroPolicy::Period { period_ms: 1 }),
            &options,
        )
        .unwrap();
        let node_dir = nodes_dir.join(node_type);
        std::fs::write(node_dir.join(".cerulion_info.json"), "preserve me").unwrap();
        let stub = make_stub(
            stub_dir.path(),
            "unique",
            r#"printf '%s\n' "$3" >> "$(dirname "$0")/paths.log"; printf '%s' '{"inputs":[],"outputs":[]}' > "$3""#,
        );
        regenerate_python_info_with(&node_dir, node_type, &stub).unwrap();
        regenerate_python_info_with(&node_dir, node_type, &stub).unwrap();
        assert_eq!(
            std::fs::read_to_string(node_dir.join(".cerulion_info.json")).unwrap(),
            "preserve me"
        );
        let paths = std::fs::read_to_string(stub_dir.path().join("paths.log")).unwrap();
        let paths = paths.lines().collect::<Vec<_>>();
        assert_eq!(paths.len(), 2);
        assert_ne!(paths[0], paths[1]);
    }

    #[cfg(unix)]
    #[test]
    fn regenerate_python_build_rs_bakes_interpreter_libdir() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let stub_dir = tempfile::tempdir().unwrap();
        let options = NodeCreateOptions {
            language: NodeLanguage::Python,
            ..NodeCreateOptions::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "rpath_node",
            Some(MacroPolicy::Period { period_ms: 1 }),
            &options,
        )
        .unwrap();
        let stub = nodes_dir.join("python-stub");
        let site = stub_dir.path().join("site");
        std::fs::create_dir(&site).unwrap();
        install_python_stub(
            &stub,
            &format!(
                "if [ \"$1\" = \"-c\" ]; then printf '%s\\n' '{{\"libdir\":\"/opt/python/lib\",\"purelib\":\"{}\",\"platlib\":\"{}\"}}'; fi",
                site.display(),
                site.display()
            ),
        );

        let node_dir = nodes_dir.join("rpath_node");
        let paths = query_python_paths(&stub).unwrap();
        regenerate_python_build_rs_with(&node_dir, "rpath_node", &stub, &paths).unwrap();
        regenerate_python_sys_path_with(&node_dir, "rpath_node", &paths.site_paths).unwrap();
        let source = std::fs::read_to_string(node_dir.join("build.rs")).unwrap();
        assert!(source.contains("// CERULION:LIBDIR_START"));
        assert!(source.contains("const PYTHON_LIBDIR: &str = \"/opt/python/lib\";"));
        assert!(source.contains("cargo:rustc-link-arg=-Wl,-rpath,"));
        assert!(source.contains("cargo:rerun-if-changed=build.rs"));
        let lib_source = std::fs::read_to_string(node_dir.join("src/lib.rs")).unwrap();
        assert!(lib_source.contains("// CERULION:SYSPATH_START"));
        assert!(lib_source.contains(&format!("{:?}", site.display().to_string())));
        assert_eq!(
            lib_source
                .matches(&format!("{:?}", site.display().to_string()))
                .count(),
            1
        );
    }

    #[test]
    fn python_templates_match_exact_snapshot() {
        let inputs = vec![("inp".to_string(), "geometry_msgs/Vector3".to_string())];
        let outputs = vec![("out".to_string(), "geometry_msgs/Vector3".to_string())];
        assert_eq!(
            templates::generate_python_cargo_toml("echo", "/checkout/cerulion_pynode"),
            "[package]\nname = \"echo\"\nversion = \"0.1.0\"\nedition = \"2021\"\n\n[lib]\ncrate-type = [\"cdylib\"]\n\n[dependencies]\ncerulion_pynode = { path = \"/checkout/cerulion_pynode\" }\n\n[profile.release]\nstrip = true\n"
        );
        assert_eq!(
            templates::generate_python_lib_rs(
                "/workspace/nodes/echo",
                &inputs,
                &outputs,
                &serde_json::json!({"period_ms": 100}),
                &[],
            )
            .unwrap(),
            "// SPDX-License-Identifier: AGPL-3.0-only\n// CERULION:INFO_START\nstatic INFO_BYTES: &[u8] = b\"{\\\"inputs\\\":[{\\\"name\\\":\\\"inp\\\",\\\"schema_hash\\\":0}],\\\"outputs\\\":[{\\\"max_slice_len_default\\\":null,\\\"name\\\":\\\"out\\\",\\\"promise_within_ms\\\":null,\\\"schema_hash\\\":0,\\\"wire_fixed_size\\\":null}],\\\"policy\\\":{\\\"period_ms\\\":100}}\\0\";\nstatic HOST_SPEC: &[u8] = b\"\\0\";\n// CERULION:PORT_SCHEMAS {\"inputs\":{\"inp\":\"geometry_msgs/Vector3\"},\"outputs\":{\"out\":\"geometry_msgs/Vector3\"}}\n// CERULION:INFO_END\n\ncerulion_pynode::export_node! {\n    module: \"node\",\n    sys_path: [\n// CERULION:SYSPATH_START\n    \"/workspace/nodes/echo\",\n// CERULION:SYSPATH_END\n    ],\n    info: INFO_BYTES,\n    host_spec: HOST_SPEC\n}\n"
        );
        // A node with no ports carries no schema line, so the block stays the
        // shape `regenerate_info_block` writes for it.
        assert!(!templates::generate_python_lib_rs(
            "/workspace/nodes/clock",
            &[],
            &[],
            &serde_json::json!({"period_ms": 100}),
            &[],
        )
        .unwrap()
        .contains("CERULION:PORT_SCHEMAS"));
        assert_eq!(
            templates::generate_python_node_py(&inputs, &outputs, &MacroPolicy::Period { period_ms: 100 }, &[]),
            "import cerulion\nfrom cerulion.msgs.geometry_msgs import Vector3\n\n\n@cerulion.node(period_ms=100)\nclass Node:\n    inp = cerulion.input(Vector3)\n    out = cerulion.output(Vector3)\n\n    def tick(self):\n        msg = self.inp\n        if msg is None:  # no frame received yet\n            return\n        out = self.out  # first touch loans the output; it is committed at tick end\n        # copy fields here, e.g. out.x = msg.x\n"
        );
    }

    #[test]
    fn python_cargo_toml_escapes_the_pynode_path() {
        let manifest =
            templates::generate_python_cargo_toml("echo", "/check\"out\\x/cerulion_pynode");
        let parsed: toml::Value = toml::from_str(&manifest).expect("manifest parses");
        assert_eq!(
            parsed["dependencies"]["cerulion_pynode"]["path"].as_str(),
            Some("/check\"out\\x/cerulion_pynode")
        );
    }

    #[test]
    fn python_sync_scaffold_marks_every_input_as_a_trigger() {
        let inputs = vec![
            ("left".to_string(), "Probe".to_string()),
            ("right".to_string(), "Probe".to_string()),
        ];
        let triggers = python_trigger_inputs(Some(&MacroPolicy::Sync { window_ms: 10 }), &inputs);
        assert_eq!(triggers, vec!["left".to_string(), "right".to_string()]);
        let source = templates::generate_python_node_py(
            &inputs,
            &[],
            &MacroPolicy::Sync { window_ms: 10 },
            &triggers,
        );
        assert!(source.contains("left = cerulion.input(Probe, trigger=True)"));
        assert!(source.contains("right = cerulion.input(Probe, trigger=True)"));
        assert_eq!(
            python_trigger_inputs(Some(&MacroPolicy::Period { period_ms: 5 }), &inputs),
            Vec::<String>::new()
        );
    }

    #[test]
    fn python_template_covers_all_ports_and_empty_sides() {
        let inputs = vec![
            ("left".to_string(), "Probe".to_string()),
            ("triggered".to_string(), "Probe".to_string()),
        ];
        let outputs = vec![
            ("first".to_string(), "Probe".to_string()),
            ("second".to_string(), "Probe".to_string()),
        ];
        let source = templates::generate_python_node_py(
            &inputs,
            &outputs,
            &MacroPolicy::DataTrigger {
                input_name: "triggered".to_string(),
            },
            &["triggered".to_string()],
        );
        assert!(source.contains("from cerulion.msgs import Probe\n"));
        assert!(source.contains("left = cerulion.input(Probe)"));
        assert!(source.contains("triggered = cerulion.input(Probe, trigger=True)"));
        assert!(source.contains("first = cerulion.output(Probe)"));
        assert!(source.contains("second = cerulion.output(Probe)"));
        assert!(templates::generate_python_node_py(
            &[],
            &[],
            &MacroPolicy::Period { period_ms: 1 },
            &[]
        )
        .contains("        return\n"));
        assert!(templates::generate_python_node_py(
            &inputs,
            &[],
            &MacroPolicy::Period { period_ms: 1 },
            &[]
        )
        .contains("msg = self.left"));
        assert!(templates::generate_python_node_py(
            &[],
            &outputs,
            &MacroPolicy::Period { period_ms: 1 },
            &[]
        )
        .contains("out = self.first"));
    }

    #[test]
    fn test_node_create_already_exists() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();
        let result = node_create(&nodes_dir, &cargo_toml, "camera", None);
        assert!(result.is_err());
        assert!(result.unwrap_err().to_string().contains("already exists"));
    }

    #[test]
    fn test_node_modify_add_output() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();
        node_modify_add_port(
            &nodes_dir,
            "camera",
            "image",
            Some("sensor_msgs::Image"),
            true,
            false,
        )
        .unwrap();

        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("camera")).unwrap();
        assert_eq!(metadata.outputs.len(), 1);
        assert_eq!(metadata.outputs[0].name, "image");

        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        // The macro line and tick body are preserved; only the schema
        // import is added so the user can wire the matching
        // `#[output]` field manually.
        assert!(src.contains("use native_ros2_messages::sensor_msgs::Image;"));
    }

    #[test]
    fn test_node_modify_add_input() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "detector", None).unwrap();
        node_modify_add_port(
            &nodes_dir,
            "detector",
            "image",
            Some("sensor_msgs::Image"),
            false,
            false,
        )
        .unwrap();

        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("detector")).unwrap();
        assert_eq!(metadata.inputs.len(), 1);
        assert_eq!(metadata.inputs[0].name, "image");

        let src = std::fs::read_to_string(nodes_dir.join("detector/src/lib.rs")).unwrap();
        // Schema import still added; legacy `inputs(image)` arg is gone.
        assert!(src.contains("use native_ros2_messages::sensor_msgs::Image;"));
    }

    #[test]
    fn test_node_modify_duplicate_port_rejected() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();
        node_modify_add_port(&nodes_dir, "camera", "image", None, true, false).unwrap();
        let result = node_modify_add_port(&nodes_dir, "camera", "image", None, true, false);
        assert!(result.is_err());
        assert!(result.unwrap_err().to_string().contains("already exists"));
    }

    #[test]
    fn test_node_delete_removes_type() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();
        assert!(nodes_dir.join("camera").exists());

        node_delete(&nodes_dir, &cargo_toml, "camera").unwrap();
        assert!(!nodes_dir.join("camera").exists());
    }

    #[test]
    fn test_node_delete_not_found() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let result = node_delete(&nodes_dir, &cargo_toml, "nonexistent");
        assert!(result.is_err());
        assert!(result.unwrap_err().to_string().contains("not found"));
    }

    #[test]
    fn test_node_list() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();
        node_create(&nodes_dir, &cargo_toml, "detector", None).unwrap();

        let nodes = node_list(&nodes_dir).unwrap();
        assert_eq!(nodes.len(), 2);
        let types: Vec<&str> = nodes.iter().map(|n| n.node_type.as_str()).collect();
        assert!(types.contains(&"camera"));
        assert!(types.contains(&"detector"));
    }

    #[test]
    fn test_node_info() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(
            &nodes_dir,
            &cargo_toml,
            "camera",
            Some(cerulion_core::MacroPolicy::External),
        )
        .unwrap();

        let info = node_info(&nodes_dir, "camera").unwrap();
        assert_eq!(info.node_type, "camera");
        assert_eq!(info.policy, Some(cerulion_core::MacroPolicy::External));
    }

    #[test]
    fn test_node_info_not_found() {
        let (_tmp, nodes_dir, _cargo_toml) = setup_workspace();
        let result = node_info(&nodes_dir, "nonexistent");
        assert!(result.is_err());
    }

    // ─── `node_modify_ext_trigger` round-trip coverage ───────────

    #[test]
    fn test_node_modify_ext_trigger_enables_on_macro_node() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();
        node_modify_ext_trigger(&nodes_dir, "camera", true).unwrap();
        // Round-trip oracle: parse_node_metadata sees policy = External.
        let info = node_info(&nodes_dir, "camera").unwrap();
        assert_eq!(info.policy, Some(cerulion_core::MacroPolicy::External));
        // Source-level oracle: the macro line carries `external`.
        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        assert!(
            src.contains("external"),
            "source must carry the `external` token, got:\n{}",
            src
        );
    }

    #[test]
    fn test_node_modify_ext_trigger_disables_on_macro_node() {
        // Disable the sole `external` arg on a node with no
        // `#[input(trigger)]` field. Note
        // that pure-bare `#[cerulion_node]` would fail macro
        // expansion (no trigger policy hint); the fix-up falls
        // back to `period_ms = 100` so the source stays buildable.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(
            &nodes_dir,
            &cargo_toml,
            "camera",
            Some(cerulion_core::MacroPolicy::External),
        )
        .unwrap();
        node_modify_ext_trigger(&nodes_dir, "camera", false).unwrap();
        let info = node_info(&nodes_dir, "camera").unwrap();
        assert!(
            !matches!(info.policy, Some(cerulion_core::MacroPolicy::External)),
            "after disabling ext_trigger, policy must not be External; got {:?}",
            info.policy
        );
        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        assert!(
            !src.contains("#[cerulion_node()]"),
            "must NOT emit empty-parens form; got:\n{}",
            src
        );
        assert!(
            src.contains("#[cerulion_node(period_ms = 100)]"),
            "must fall back to period_ms = 100 when no trigger field exists; got:\n{}",
            src
        );
        syn::parse_file(&src).expect("source must parse after disable");
    }

    #[test]
    fn test_node_modify_ext_trigger_errors_on_raw_ffi_node() {
        // Raw-FFI nodes have no `#[cerulion_node]` macro to mutate;
        // the function must error rather than silently no-op.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            raw_ffi: true,
            ..Default::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "raw_cam",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();
        let err = node_modify_ext_trigger(&nodes_dir, "raw_cam", true).unwrap_err();
        let msg = err.to_string();
        assert!(
            msg.contains("raw-FFI"),
            "error must mention raw-FFI; got: {}",
            msg
        );
        assert!(
            msg.contains("macro"),
            "error must point to the macro form; got: {}",
            msg
        );
    }

    #[test]
    fn test_node_modify_ext_trigger_errors_on_missing_node() {
        let (_tmp, nodes_dir, _cargo_toml) = setup_workspace();
        let err = node_modify_ext_trigger(&nodes_dir, "ghost", true).unwrap_err();
        assert!(matches!(err, CliError::NodeNotFound { .. }));
    }

    // ─── `-T/--trigger-input` flag coverage ──────────────────────

    #[test]
    fn test_node_modify_add_input_with_trigger_clears_period_ms_and_marks_field() {
        // Fresh source node (period_ms = 100) → add an input
        // designated as the trigger. Result: macro args lose
        // period_ms, the new field carries `#[input(trigger)]`.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "detector", None).unwrap();
        node_modify_add_port(
            &nodes_dir,
            "detector",
            "image",
            Some("sensor_msgs::Image"),
            false, // is_output
            true,  // is_trigger
        )
        .unwrap();
        let src = std::fs::read_to_string(nodes_dir.join("detector/src/lib.rs")).unwrap();
        assert!(
            !src.contains("period_ms"),
            "period_ms must be cleared; got:\n{}",
            src
        );
        assert!(
            src.contains("#[input(trigger)]"),
            "new field must carry `#[input(trigger)]`; got:\n{}",
            src
        );
        assert!(src.contains("image: Image,"));
        assert!(src.contains("use native_ros2_messages::sensor_msgs::Image;"));
        // Source must parse as Rust.
        syn::parse_file(&src).expect("post-trigger source must parse");
    }

    #[test]
    #[tracing_test::traced_test]
    fn test_node_modify_add_input_warns_when_existing_trigger_present() {
        // Scenario: node already has `#[input(trigger)] foo: T`
        // (its policy is `MacroPolicy::DataTrigger { input_name:
        // "foo" }`). The user runs `cerulion node modify -i
        // bar_schema bar` — adds a REGULAR input. The new input
        // does NOT fire the node; only the existing trigger does.
        // `node_modify_add_port` must emit a `tracing::warn!`
        // surfacing this semantic gap so the user notices.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "consumer", None).unwrap();
        // Establish the trigger first.
        node_modify_add_port(
            &nodes_dir,
            "consumer",
            "primary",
            Some("sensor_msgs::Image"),
            false, // is_output
            true,  // is_trigger
        )
        .unwrap();
        // Sanity: the node's policy is now DataTrigger.
        let md = parse_node_metadata(&nodes_dir.join("consumer")).unwrap();
        assert_eq!(
            md.policy,
            Some(cerulion_core::MacroPolicy::DataTrigger {
                input_name: "primary".to_string(),
            }),
        );
        // Add a regular (non-trigger) input to a node that already
        // has a trigger — the warn condition.
        node_modify_add_port(
            &nodes_dir,
            "consumer",
            "secondary",
            Some("sensor_msgs::Imu"),
            false, // is_output
            false, // is_trigger
        )
        .unwrap();
        // The warn must mention both the new input and the
        // existing trigger by name so the user can disambiguate.
        assert!(
            logs_contain("will NOT fire the node"),
            "expected warn about non-firing input; tracing logs did not match"
        );
        assert!(logs_contain("secondary"), "warn must name new input");
        assert!(logs_contain("primary"), "warn must name existing trigger");
        // The modify still succeeds — this is a warn, not an error.
        let src = std::fs::read_to_string(nodes_dir.join("consumer/src/lib.rs")).unwrap();
        assert!(src.contains("#[input(trigger)]"));
        assert!(src.contains("primary: Image"));
        assert!(src.contains("secondary: Imu"));
    }

    #[test]
    #[tracing_test::traced_test]
    fn test_node_modify_add_input_no_warn_when_no_existing_trigger() {
        // Inverse: a node with no `#[input(trigger)]` field gets
        // a new regular input. No warn — there's no semantic gap
        // to flag.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "consumer", None).unwrap();
        node_modify_add_port(
            &nodes_dir,
            "consumer",
            "first",
            Some("sensor_msgs::Image"),
            false,
            false,
        )
        .unwrap();
        assert!(
            !logs_contain("will NOT fire the node"),
            "must NOT warn when node has no existing trigger"
        );
    }

    #[test]
    #[tracing_test::traced_test]
    fn test_node_modify_add_input_no_warn_when_new_input_is_trigger() {
        // When the new input is itself marked `is_trigger=true`,
        // it replaces the existing trigger — the firing rule
        // changes but explicitly, so no warn is needed.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "consumer", None).unwrap();
        node_modify_add_port(
            &nodes_dir,
            "consumer",
            "primary",
            Some("sensor_msgs::Image"),
            false,
            true,
        )
        .unwrap();
        // Replace the trigger with a second `-T`-equivalent call.
        node_modify_add_port(
            &nodes_dir,
            "consumer",
            "replacement",
            Some("sensor_msgs::Imu"),
            false,
            true, // new input IS the trigger
        )
        .unwrap();
        assert!(
            !logs_contain("will NOT fire the node"),
            "must NOT warn when the new input is itself the trigger"
        );
    }

    #[test]
    fn test_node_modify_add_output_with_trigger_errors() {
        // `-T/--trigger-input` only applies to inputs.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();
        let err = node_modify_add_port(
            &nodes_dir,
            "camera",
            "image",
            Some("sensor_msgs::Image"),
            true, // is_output
            true, // is_trigger — invalid combination
        )
        .unwrap_err();
        let msg = err.to_string();
        assert!(
            msg.contains("input") && msg.contains("trigger"),
            "error must explain the constraint; got: {}",
            msg
        );
    }

    #[test]
    fn test_node_modify_add_input_with_trigger_on_raw_ffi_errors() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            raw_ffi: true,
            ..Default::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "raw_camera",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();
        let err = node_modify_add_port(
            &nodes_dir,
            "raw_camera",
            "image",
            Some("sensor_msgs::Image"),
            false,
            true,
        )
        .unwrap_err();
        let msg = err.to_string();
        assert!(
            msg.contains("raw-FFI"),
            "error must explain raw-FFI limitation; got: {}",
            msg
        );
    }

    #[test]
    fn test_node_modify_clear_trigger_demotes_field_and_inserts_period_ms() {
        // Node with `#[input(trigger)]` → clear-trigger →
        // `#[input]` (no trigger) AND macro args carry
        // `period_ms = 100`.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "detector", None).unwrap();
        node_modify_add_port(
            &nodes_dir,
            "detector",
            "image",
            Some("sensor_msgs::Image"),
            false,
            true,
        )
        .unwrap();
        // Sanity: pre-clear has no period_ms and the trigger attr.
        let src = std::fs::read_to_string(nodes_dir.join("detector/src/lib.rs")).unwrap();
        assert!(src.contains("#[input(trigger)]"));
        assert!(!src.contains("period_ms"));

        node_modify_clear_trigger(&nodes_dir, "detector").unwrap();
        let src = std::fs::read_to_string(nodes_dir.join("detector/src/lib.rs")).unwrap();
        assert!(
            !src.contains("#[input(trigger)]"),
            "trigger attr must be removed; got:\n{}",
            src
        );
        assert!(
            src.contains("#[input]\n    image: Image"),
            "field must remain as a regular #[input]; got:\n{}",
            src
        );
        assert!(
            src.contains("period_ms = 100"),
            "macro args must carry the period_ms fallback; got:\n{}",
            src
        );
        syn::parse_file(&src).expect("post-clear source must parse");
    }

    #[test]
    fn test_node_modify_clear_trigger_errors_on_raw_ffi() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            raw_ffi: true,
            ..Default::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "raw_camera",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();
        let err = node_modify_clear_trigger(&nodes_dir, "raw_camera").unwrap_err();
        assert!(err.to_string().contains("raw-FFI"));
    }

    #[test]
    fn test_node_modify_clear_trigger_errors_on_missing_node() {
        let (_tmp, nodes_dir, _) = setup_workspace();
        let err = node_modify_clear_trigger(&nodes_dir, "ghost").unwrap_err();
        assert!(matches!(err, CliError::NodeNotFound { .. }));
    }

    /// Create a macro-based node for testing (writes macro-style lib.rs).
    fn create_macro_node(nodes_dir: &Path, cargo_toml: &Path, node_type: &str) {
        // Create the node normally first (sets up dirs + Cargo.toml +
        // workspace member). The default `node_create` already
        // produces a macro-style lib.rs; we re-emit it here so any
        // future template change is explicit at the call site.
        node_create(nodes_dir, cargo_toml, node_type, None).unwrap();
        let metadata = parse_node_metadata(&nodes_dir.join(node_type)).unwrap();
        let macro_src = templates::generate_macro_lib_rs(&metadata, None);
        std::fs::write(nodes_dir.join(node_type).join("src/lib.rs"), macro_src).unwrap();
    }

    #[test]
    fn test_macro_node_modify_add_output() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        create_macro_node(&nodes_dir, &cargo_toml, "camera");

        node_modify_add_port(
            &nodes_dir,
            "camera",
            "image",
            Some("sensor_msgs::Image"),
            true,
            false,
        )
        .unwrap();

        // Metadata reflects the new port
        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("camera")).unwrap();
        assert_eq!(metadata.outputs.len(), 1);
        assert_eq!(metadata.outputs[0].name, "image");
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("sensor_msgs/Image")
        );

        // The macro line stays bare apart from any policy attribute;
        // ports are declared by `#[input]` / `#[output]` field attrs.
        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        assert!(src.contains("#[cerulion_node"));
        assert!(src.contains("use native_ros2_messages::sensor_msgs::Image;"));
        // User code preserved
        assert!(src.contains("fn tick(&mut self"));
        assert!(src.contains("self.tick_count += 1"));
    }

    #[test]
    fn test_macro_node_modify_add_input() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        create_macro_node(&nodes_dir, &cargo_toml, "detector");

        node_modify_add_port(
            &nodes_dir,
            "detector",
            "image",
            Some("sensor_msgs::Image"),
            false,
            false,
        )
        .unwrap();

        // Metadata reflects the new port
        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("detector")).unwrap();
        assert_eq!(metadata.inputs.len(), 1);
        assert_eq!(metadata.inputs[0].name, "image");

        // Source has the schema import; macro args
        // no longer enumerate ports.
        let src = std::fs::read_to_string(nodes_dir.join("detector/src/lib.rs")).unwrap();
        assert!(src.contains("use native_ros2_messages::sensor_msgs::Image;"));
    }

    #[test]
    fn test_macro_node_modify_add_multiple_ports() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        create_macro_node(&nodes_dir, &cargo_toml, "fusion");

        node_modify_add_port(&nodes_dir, "fusion", "lidar", None, false, false).unwrap();
        node_modify_add_port(&nodes_dir, "fusion", "camera", None, false, false).unwrap();
        node_modify_add_port(&nodes_dir, "fusion", "fused", None, true, false).unwrap();

        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("fusion")).unwrap();
        assert_eq!(metadata.inputs.len(), 2);
        assert_eq!(metadata.outputs.len(), 1);

        // Sidecar is the source of truth for ports; the macro line stays
        // unchanged across `node modify` calls.
    }

    #[test]
    fn test_macro_node_modify_preserves_user_code() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        create_macro_node(&nodes_dir, &cargo_toml, "camera");

        // Add custom user code after the generated source
        let lib_path = nodes_dir.join("camera/src/lib.rs");
        let mut src = std::fs::read_to_string(&lib_path).unwrap();
        src.push_str("\n// USER: custom helper\nfn my_helper() -> u32 { 42 }\n");
        std::fs::write(&lib_path, src).unwrap();

        // Modify should preserve the custom code
        node_modify_add_port(&nodes_dir, "camera", "image", None, true, false).unwrap();

        let src = std::fs::read_to_string(&lib_path).unwrap();
        // macro line is preserved verbatim; user code
        // appended after the macro stays put.
        assert!(src.contains("// USER: custom helper"));
        assert!(src.contains("fn my_helper() -> u32 { 42 }"));
    }

    #[test]
    fn test_ffi_node_modify_still_works() {
        // Ensure the existing FFI path is not broken
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            raw_ffi: true,
            ..Default::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "camera",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();

        // Verify it's FFI-based (has markers, no macro)
        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        assert!(src.contains("// CERULION:INFO_START"));
        assert!(!src.contains("#[cerulion_node("));

        // Modify
        node_modify_add_port(
            &nodes_dir,
            "camera",
            "image",
            Some("sensor_msgs::Image"),
            true,
            false,
        )
        .unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        assert!(src.contains("\\\"image\\\""));
        assert!(src.contains("use native_ros2_messages::sensor_msgs::Image;"));

        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("camera")).unwrap();
        assert_eq!(metadata.outputs.len(), 1);
        assert_eq!(metadata.outputs[0].name, "image");
    }

    #[test]
    fn test_macro_node_modify_metadata_updated() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        create_macro_node(&nodes_dir, &cargo_toml, "sensor");

        node_modify_add_port(
            &nodes_dir,
            "sensor",
            "data",
            Some("sensor_msgs::Image"),
            true,
            false,
        )
        .unwrap();
        node_modify_add_port(&nodes_dir, "sensor", "cmd", None, false, false).unwrap();

        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("sensor")).unwrap();
        assert_eq!(metadata.node_type, "sensor");
        assert_eq!(metadata.outputs.len(), 1);
        assert_eq!(metadata.outputs[0].name, "data");
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("sensor_msgs/Image")
        );
        assert_eq!(metadata.inputs.len(), 1);
        assert_eq!(metadata.inputs[0].name, "cmd");
        assert!(metadata.inputs[0].schema.is_none());
    }

    #[test]
    fn test_node_create_invalid_name_rejected() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();

        let result = node_create(&nodes_dir, &cargo_toml, "my-node", None);
        assert!(result.is_err());
        assert!(result.unwrap_err().to_string().contains("alphanumeric"));

        let result = node_create(&nodes_dir, &cargo_toml, "2camera", None);
        assert!(result.is_err());
        assert!(result.unwrap_err().to_string().contains("digit"));

        let result = node_create(&nodes_dir, &cargo_toml, "", None);
        assert!(result.is_err());
        assert!(result.unwrap_err().to_string().contains("empty"));
    }

    // ── node_create_with_options tests ─────────────────────────

    #[test]
    fn test_node_create_macro_template_default() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions::default();
        // `node_create_with_options` is the STRICT variant — it
        // requires an explicit policy when no inputs are declared.
        // Pass a 100ms period to exercise the macro template path.
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "camera",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        // macro carries period_ms hint (no type_name).
        assert!(src.contains("#[cerulion_node"));
        assert!(src.contains("#[cerulion_node_impl]"));
        assert!(!src.contains("extern \"C\""));
        assert!(!src.contains("type_name"));
    }

    #[test]
    fn test_node_create_with_options_rejects_unfirable_shape() {
        // The strict invariant: policy=None + no inputs + no
        // trigger → error. Matches the CLI's resolve_create_policy
        // 0-inputs-no-policy gate so engine + CLI contracts stay
        // aligned.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions::default();
        let err = node_create_with_options(&nodes_dir, &cargo_toml, "no_trigger", None, &opts)
            .expect_err("must reject unfirable shape");
        assert!(
            matches!(err, CliError::Validation(_)),
            "expected Validation error, got {err:?}"
        );
        assert!(
            err.to_string().contains("trigger policy"),
            "error must explain the missing trigger; got: {err}"
        );
    }

    #[test]
    fn test_node_create_rejects_duplicate_input_port_names() {
        // Engine API boundary mirror of the CLI's `-T` + `-i`
        // collision guard. Two inputs with the same `name` in
        // `NodeCreateOptions::inputs` would generate a `lib.rs`
        // declaring the field twice — invalid Rust. Reject at the
        // engine API for a clear diagnostic instead of a cargo
        // build failure on duplicate struct fields.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            inputs: vec![
                ("sensor_msgs/Image".to_string(), "foo".to_string()),
                ("sensor_msgs/Imu".to_string(), "foo".to_string()),
            ],
            ..Default::default()
        };
        let err = node_create_with_options(&nodes_dir, &cargo_toml, "dup", None, &opts)
            .expect_err("must reject duplicate input port names");
        assert!(
            matches!(err, CliError::Validation(_)),
            "expected Validation error, got {err:?}"
        );
        assert!(
            err.to_string().contains("duplicate input port name 'foo'"),
            "error must name the duplicate port; got: {err}"
        );
    }

    #[test]
    fn test_node_create_rejects_duplicate_output_and_shared_port_names() {
        // Inputs and outputs are fields of one generated struct, so a repeated
        // output name, or an output named like an input, would scaffold a node
        // that cannot build. Both are refused before anything is written.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let cases = [
            (
                NodeCreateOptions {
                    outputs: vec![
                        ("sensor_msgs/Image".to_string(), "out".to_string()),
                        ("sensor_msgs/Imu".to_string(), "out".to_string()),
                    ],
                    ..Default::default()
                },
                "duplicate output port name 'out'",
            ),
            (
                NodeCreateOptions {
                    inputs: vec![("sensor_msgs/Image".to_string(), "image".to_string())],
                    outputs: vec![("sensor_msgs/Image".to_string(), "image".to_string())],
                    ..Default::default()
                },
                "port name 'image' is declared as both an input and an output",
            ),
        ];
        for (opts, expected) in cases {
            let err = node_create_with_options(
                &nodes_dir,
                &cargo_toml,
                "dup",
                Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
                &opts,
            )
            .expect_err(expected);
            assert!(matches!(err, CliError::Validation(_)), "{err:?}");
            assert!(err.to_string().contains(expected), "got: {err}");
            assert!(!nodes_dir.join("dup").exists(), "nothing is written");
        }
        // Distinct names across both lists still scaffold.
        let ok = NodeCreateOptions {
            inputs: vec![("sensor_msgs/Image".to_string(), "image".to_string())],
            outputs: vec![("sensor_msgs/Image".to_string(), "annotated".to_string())],
            ..Default::default()
        };
        node_create_with_options(&nodes_dir, &cargo_toml, "dup", None, &ok)
            .expect("distinct names scaffold");
        // The raw-FFI template has no struct fields, so an input and an output
        // may share a name there.
        let raw = NodeCreateOptions {
            inputs: vec![("sensor_msgs/Image".to_string(), "image".to_string())],
            outputs: vec![("sensor_msgs/Image".to_string(), "image".to_string())],
            raw_ffi: true,
            ..Default::default()
        };
        node_create_with_options(&nodes_dir, &cargo_toml, "rawshared", None, &raw)
            .expect("a raw-FFI node may name an input and an output alike");
    }

    #[test]
    fn test_node_create_convenience_supplies_bootstrap_default() {
        // `node_create` (the convenience wrapper) explicitly
        // supplies `Some(Period { 100 })` when called with
        // `policy = None`. This is documented at the function
        // boundary, not hidden inside the template generator.
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "skeleton", None).unwrap();
        let src = std::fs::read_to_string(nodes_dir.join("skeleton/src/lib.rs")).unwrap();
        assert!(
            src.contains("#[cerulion_node(period_ms = 100)]"),
            "convenience `node_create(None)` must produce period_ms=100; got:\n{src}",
        );
    }

    #[test]
    fn test_node_create_raw_ffi_flag() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            raw_ffi: true,
            ..Default::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "camera",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        assert!(src.contains("extern \"C\""));
        assert!(src.contains("cerulion_node_info"));
        assert!(!src.contains("#[cerulion_node("));
    }

    #[test]
    fn test_node_create_with_output_port() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            outputs: vec![("sensor_msgs::Image".to_string(), "image".to_string())],
            ..Default::default()
        };
        // Output-only node has no inputs and no trigger; the
        // strict engine API requires an explicit policy.
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "camera",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("camera/src/lib.rs")).unwrap();
        // outputs declared as struct fields with #[output].
        assert!(src.contains("#[output]"));
        assert!(src.contains("image: Image,"));
        assert!(src.contains("use native_ros2_messages::sensor_msgs::Image;"));

        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("camera")).unwrap();
        assert_eq!(metadata.outputs.len(), 1);
        assert_eq!(metadata.outputs[0].name, "image");
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("sensor_msgs/Image")
        );
    }

    #[test]
    fn test_node_create_with_input_port() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            inputs: vec![("sensor_msgs::Image".to_string(), "image".to_string())],
            ..Default::default()
        };
        node_create_with_options(&nodes_dir, &cargo_toml, "detector", None, &opts).unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("detector/src/lib.rs")).unwrap();
        // inputs declared as struct fields with #[input].
        assert!(src.contains("#[input]"));
        assert!(src.contains("image: Image,"));
        assert!(src.contains("use native_ros2_messages::sensor_msgs::Image;"));

        let metadata =
            crate::node_metadata::parse_node_metadata(&nodes_dir.join("detector")).unwrap();
        assert_eq!(metadata.inputs.len(), 1);
        assert_eq!(metadata.inputs[0].name, "image");
    }

    #[test]
    fn test_node_create_with_trigger() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            inputs: vec![("sensor_msgs::LaserScan".to_string(), "scan".to_string())],
            trigger: Some("scan".to_string()),
            ..Default::default()
        };
        node_create_with_options(&nodes_dir, &cargo_toml, "mapper", None, &opts).unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("mapper/src/lib.rs")).unwrap();
        // trigger input emits #[input(trigger)] field.
        assert!(src.contains("#[input(trigger)]"));
        assert!(src.contains("scan: LaserScan,"));
    }

    // ─── Bare-schema resolution at the engine boundary ──

    /// Bare-schema resolution at `node create`: a BARE built-in name
    /// (`Vector3`, unique to geometry_msgs) supplied via output, input,
    /// AND trigger arms scaffolds the qualified import — never the
    /// bare `use Vector3;` (E0432).
    #[test]
    fn test_node_create_bare_builtin_schema_resolves_all_port_arms() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            outputs: vec![("Vector3".to_string(), "vec_out".to_string())],
            inputs: vec![("Vector3".to_string(), "vec_in".to_string())],
            trigger: Some("vec_in".to_string()),
            ..Default::default()
        };
        node_create_with_options(&nodes_dir, &cargo_toml, "vfilter", None, &opts).unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("vfilter/src/lib.rs")).unwrap();
        assert!(
            src.contains("use native_ros2_messages::geometry_msgs::Vector3;"),
            "bare Vector3 must scaffold the qualified import; got:\n{src}"
        );
        assert!(
            !src.contains("use Vector3;"),
            "the E0432 bare import must NOT be emitted; got:\n{src}"
        );
        assert!(src.contains("#[input(trigger)]"));
        assert!(src.contains("vec_in: Vector3,"));
        assert!(src.contains("#[output]"));
        assert!(src.contains("vec_out: Vector3,"));
        syn::parse_file(&src).expect("generated source must parse");

        // Round-trip oracle: the stored schema is the QUALIFIED name.
        let metadata = parse_node_metadata(&nodes_dir.join("vfilter")).unwrap();
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );
        assert_eq!(
            metadata.inputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );
    }

    /// The bare-schema fix at `node modify`: bare `Vector3` through the
    /// output (-o), plain input (-i), and trigger input (-T) arms all
    /// splice the qualified import into an existing node's source.
    #[test]
    fn test_node_modify_bare_builtin_schema_resolves_all_port_arms() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "vfilter", None).unwrap();
        node_modify_add_port(
            &nodes_dir,
            "vfilter",
            "vec_out",
            Some("Vector3"),
            true,
            false,
        )
        .unwrap();
        node_modify_add_port(
            &nodes_dir,
            "vfilter",
            "vec_in",
            Some("Vector3"),
            false,
            false,
        )
        .unwrap();
        node_modify_add_port(
            &nodes_dir,
            "vfilter",
            "vec_trig",
            Some("Vector3"),
            false,
            true,
        )
        .unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("vfilter/src/lib.rs")).unwrap();
        assert!(
            src.contains("use native_ros2_messages::geometry_msgs::Vector3;"),
            "bare Vector3 must splice the qualified import; got:\n{src}"
        );
        assert!(
            !src.contains("use Vector3;"),
            "the E0432 bare import must NOT be spliced; got:\n{src}"
        );
        assert!(src.contains("vec_out: Vector3,"));
        assert!(src.contains("vec_in: Vector3,"));
        assert!(src.contains("vec_trig: Vector3,"));
        assert!(src.contains("#[input(trigger)]"));
        syn::parse_file(&src).expect("post-modify source must parse");

        let metadata = parse_node_metadata(&nodes_dir.join("vfilter")).unwrap();
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );
    }

    /// Fail-BEFORE-mutation (create): an ambiguous bare name (`Pose2D`
    /// lives in geometry_msgs AND vision_msgs) errors naming both
    /// candidates, and NO node directory is created.
    #[test]
    fn test_node_create_ambiguous_bare_schema_fails_before_mkdir() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            outputs: vec![("Pose2D".to_string(), "pose".to_string())],
            ..Default::default()
        };
        let err = node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "ambig",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .expect_err("ambiguous bare schema must be rejected");
        assert!(
            matches!(err, CliError::Validation(_)),
            "expected Validation error, got {err:?}"
        );
        let msg = err.to_string();
        assert!(
            msg.contains("geometry_msgs/Pose2D") && msg.contains("vision_msgs/Pose2D"),
            "error must name both candidate packages: {msg}"
        );
        assert!(
            !nodes_dir.join("ambig").exists(),
            "a failed create must not leave a node directory behind"
        );
    }

    /// Fail-BEFORE-mutation (modify): ambiguous (`Pose2D`) and unknown
    /// (`Vectorr3`) bare names error with lib.rs BYTE-unchanged.
    #[test]
    fn test_node_modify_bad_bare_schema_leaves_source_untouched() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        node_create(&nodes_dir, &cargo_toml, "camera", None).unwrap();
        let lib_path = nodes_dir.join("camera/src/lib.rs");
        let before = std::fs::read_to_string(&lib_path).unwrap();

        let err = node_modify_add_port(&nodes_dir, "camera", "pose", Some("Pose2D"), true, false)
            .expect_err("ambiguous bare schema must be rejected");
        assert!(
            matches!(err, CliError::Validation(_)),
            "expected Validation error, got {err:?}"
        );
        let msg = err.to_string();
        assert!(
            msg.contains("geometry_msgs/Pose2D") && msg.contains("vision_msgs/Pose2D"),
            "error must name both candidate packages: {msg}"
        );

        let err = node_modify_add_port(&nodes_dir, "camera", "vec", Some("Vectorr3"), true, false)
            .expect_err("unknown bare schema must be rejected");
        assert!(
            matches!(err, CliError::SchemaNotFound { .. }),
            "expected SchemaNotFound error, got {err:?}"
        );

        let after = std::fs::read_to_string(&lib_path).unwrap();
        assert_eq!(
            before, after,
            "lib.rs must be byte-unchanged after failed modifies"
        );
    }

    /// Workspace schemas WIN over built-ins and stay BARE as the port's
    /// schema name: a workspace `schemas/Foo.yaml` supplied as `-o Foo` is
    /// imported from the message crate's root, where the workspace's
    /// generated `Foo` lives, never hijacked to a built-in package path.
    #[test]
    fn test_node_create_workspace_bare_schema_imports_the_generated_root_type() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        // `workspace_create` lays `schemas/` out as `nodes/`'s sibling.
        let schemas_dir = nodes_dir.parent().unwrap().join("schemas");
        std::fs::write(
            schemas_dir.join("Foo.yaml"),
            "schemas:\n  Foo:\n    fields:\n      uint32 a:\n",
        )
        .unwrap();
        let opts = NodeCreateOptions {
            outputs: vec![("Foo".to_string(), "foo_out".to_string())],
            ..Default::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "wsnode",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();

        let src = std::fs::read_to_string(nodes_dir.join("wsnode/src/lib.rs")).unwrap();
        assert!(
            src.contains("use native_ros2_messages::Foo;"),
            "workspace bare name imports the generated root type; got:\n{src}"
        );
        assert!(src.contains("foo_out: Foo,"));
    }

    /// Raw-FFI arm: bare `Vector3` resolves on BOTH raw-FFI paths.
    /// The INFO JSON carries port names, while the adjacent PORT_SCHEMAS
    /// anchor retains qualified schema names for subsequent modifications.
    /// Resolution also gates the raw-FFI create path: an
    /// ambiguous bare name fails with no directory created.
    #[test]
    fn test_raw_ffi_bare_schema_resolves_qualified_import() {
        let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
        let opts = NodeCreateOptions {
            outputs: vec![("Vector3".to_string(), "vec_out".to_string())],
            raw_ffi: true,
            ..Default::default()
        };
        node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "raw_vec",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .unwrap();
        // Create succeeded — the bare name resolved (the gate arm is
        // pinned below). The INFO JSON carries the port name.
        let metadata = parse_node_metadata(&nodes_dir.join("raw_vec")).unwrap();
        assert_eq!(metadata.outputs[0].name, "vec_out");
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );

        // Modify: the spliced import is the QUALIFIED schema string —
        // the raw-FFI path's observable resolution product.
        node_modify_add_port(
            &nodes_dir,
            "raw_vec",
            "vec_in",
            Some("Vector3"),
            false,
            false,
        )
        .unwrap();
        let src = std::fs::read_to_string(nodes_dir.join("raw_vec/src/lib.rs")).unwrap();
        assert!(
            src.contains("use native_ros2_messages::geometry_msgs::Vector3;"),
            "raw-FFI modify must splice the qualified import; got:\n{src}"
        );
        assert!(
            !src.contains("use Vector3;"),
            "the E0432 bare import must NOT appear; got:\n{src}"
        );
        let metadata = parse_node_metadata(&nodes_dir.join("raw_vec")).unwrap();
        assert_eq!(metadata.inputs[0].name, "vec_in");
        assert_eq!(
            metadata.inputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );
        assert_eq!(
            metadata.outputs[0].schema.as_deref(),
            Some("geometry_msgs/Vector3")
        );

        // The resolution gate applies to raw-FFI create too:
        // ambiguous bare name → Err, no node directory created.
        let opts = NodeCreateOptions {
            outputs: vec![("Pose2D".to_string(), "pose".to_string())],
            raw_ffi: true,
            ..Default::default()
        };
        let err = node_create_with_options(
            &nodes_dir,
            &cargo_toml,
            "raw_ambig",
            Some(cerulion_core::MacroPolicy::Period { period_ms: 100 }),
            &opts,
        )
        .expect_err("ambiguous bare schema must be rejected on the raw-FFI path");
        assert!(
            matches!(err, CliError::Validation(_)),
            "expected Validation error, got {err:?}"
        );
        assert!(
            !nodes_dir.join("raw_ambig").exists(),
            "a failed raw-FFI create must not leave a node directory behind"
        );
    }

    #[test]
    fn raw_modify_preserves_typed_facts_and_matches_the_linked_delivery_fixture() {
        for _ in 0..2 {
            let (_tmp, nodes_dir, cargo_toml) = setup_workspace();
            node_create_with_options(
                &nodes_dir,
                &cargo_toml,
                "raw_ffi_template",
                Some(cerulion_core::MacroPolicy::Period { period_ms: 1 }),
                &NodeCreateOptions {
                    raw_ffi: true,
                    outputs: vec![("geometry_msgs/Vector3".into(), "original".into())],
                    ..Default::default()
                },
            )
            .unwrap();
            let node = nodes_dir.join("raw_ffi_template");
            let created = parse_node_metadata(&node).unwrap();
            assert_eq!(created.outputs.len(), 1);
            assert_eq!(created.outputs[0].name, "original");
            assert_eq!(
                created.outputs[0].schema.as_deref(),
                Some("geometry_msgs/Vector3")
            );
            for name in ["first", "second"] {
                node_modify_add_port(
                    &nodes_dir,
                    "raw_ffi_template",
                    name,
                    Some("geometry_msgs/Vector3"),
                    true,
                    false,
                )
                .unwrap();
                let parsed = parse_node_metadata(&node).unwrap();
                assert!(parsed
                    .outputs
                    .iter()
                    .all(|port| port.schema.as_deref() == Some("geometry_msgs/Vector3")));
            }
            let parsed = parse_node_metadata(&node).unwrap();
            assert_eq!(
                parsed
                    .outputs
                    .iter()
                    .map(|port| port.name.as_str())
                    .collect::<Vec<_>>(),
                vec!["original", "first", "second"]
            );
            let source = std::fs::read_to_string(node.join("src/lib.rs")).unwrap();
            let fixture =
                include_str!("../../test_fixtures/test_node_modified_raw_cdylib/src/lib.rs");
            let block = |text: &str| {
                text.split_once("// CERULION:INFO_START")
                    .unwrap()
                    .1
                    .split_once("// CERULION:INFO_END")
                    .unwrap()
                    .0
                    .to_owned()
            };
            // Compare parsed bytes and request types so formatting punctuation
            // cannot obscure a changed schema, layout constructor or port order.
            let contract = |text: &str| {
                let file = syn::parse_file(text).unwrap();
                let bytes = file
                    .items
                    .iter()
                    .find_map(|item| match item {
                        syn::Item::Static(item) if item.ident == "INFO_BYTES" => {
                            let syn::Expr::Lit(value) = &*item.expr else {
                                panic!("metadata literal")
                            };
                            let syn::Lit::ByteStr(value) = &value.lit else {
                                panic!("metadata bytes")
                            };
                            Some(value.value())
                        }
                        _ => None,
                    })
                    .unwrap();
                let method = file
                    .items
                    .iter()
                    .find_map(|item| match item {
                        syn::Item::Fn(item) if item.sig.ident == "__cer_raw_wire_metadata" => {
                            Some(item)
                        }
                        _ => None,
                    })
                    .unwrap();
                let syn::Stmt::Expr(syn::Expr::MethodCall(end), _) =
                    method.block.stmts.last().unwrap()
                else {
                    panic!("raw metadata result")
                };
                let syn::Expr::Call(call) = &*end.receiver else {
                    panic!("raw metadata call")
                };
                let facts = [1, 2].map(|index| {
                    let syn::Expr::Reference(arg) = &call.args[index] else {
                        panic!("facts borrow")
                    };
                    let syn::Expr::Array(array) = &*arg.expr else {
                        panic!("facts array")
                    };
                    array
                        .elems
                        .iter()
                        .map(|fact| {
                            let syn::Expr::Call(request) = fact else {
                                panic!("typed facts required")
                            };
                            let syn::Expr::Path(path) = &*request.func else {
                                panic!("request path")
                            };
                            let last = path.path.segments.last().unwrap();
                            assert_eq!(last.ident, "request");
                            let syn::PathArguments::AngleBracketed(args) = &last.arguments else {
                                panic!("typed request")
                            };
                            let syn::GenericArgument::Type(syn::Type::Path(ty)) = &args.args[0]
                            else {
                                panic!("schema type")
                            };
                            ty.path
                                .segments
                                .iter()
                                .map(|part| part.ident.to_string())
                                .collect::<Vec<_>>()
                                .join("::")
                        })
                        .collect::<Vec<_>>()
                });
                (bytes, facts)
            };
            let actual = contract(&block(&source));
            assert_eq!(
                actual.1,
                [
                    vec![],
                    vec!["native_ros2_messages::geometry_msgs::Vector3".to_owned(); 3]
                ]
            );
            assert_eq!(
                actual,
                contract(&block(fixture)),
                "the compiled delivery fixture must contain the actual modified metadata"
            );
            let schemas = |text: &str| {
                text.lines()
                    .find(|line| line.starts_with(PORT_SCHEMAS_MARKER))
                    .unwrap()
                    .to_owned()
            };
            assert_eq!(schemas(&source), schemas(fixture));
            let before = source.clone();
            assert!(node_modify_add_port(
                &nodes_dir,
                "raw_ffi_template",
                "first",
                Some("geometry_msgs/Vector3"),
                true,
                false
            )
            .is_err());
            assert_eq!(
                std::fs::read_to_string(node.join("src/lib.rs")).unwrap(),
                before
            );
        }
    }

    // ── The unsatisfied-dep WARN must match the printed notice ──

    /// A PROBED shortfall says "missing"; an UNPROBED one must not. Both arms
    /// are driven through the production `tracing::warn!` site, so this pins
    /// the emission and not merely a string constant.
    ///
    /// Split into two `#[traced_test]` bodies because the captured log is
    /// per-test: asserting the ABSENCE of the other arm's wording is what makes
    /// each half a real discriminator, and that is only possible when one arm
    /// ran alone.
    #[tracing_test::traced_test]
    #[test]
    fn a_probed_shortfall_warns_that_the_dependency_is_missing() {
        warn_unsatisfied_deps("camera_jpeg", &system_deps::PkgConfigTool::Present);
        assert!(
            logs_contain("optional system dependencies are missing"),
            "a real probe that came back empty IS a missing library"
        );
        assert!(
            !logs_contain("UNPROVEN"),
            "the probed arm must not hedge — the modules really were looked at"
        );
        assert!(logs_contain("camera_jpeg"), "the node must be named");
    }

    /// THE contradiction pin: with `pkg-config` unusable nothing was probed, so
    /// the warn must NOT assert the libraries are missing — the notice printed
    /// microseconds earlier says, verbatim, that this is not evidence of that.
    #[tracing_test::traced_test]
    #[test]
    fn an_unprobed_shortfall_warns_about_the_tool_not_the_library() {
        warn_unsatisfied_deps("camera_jpeg", &system_deps::PkgConfigTool::NotInstalled);
        assert!(
            logs_contain("`pkg-config` is not usable"),
            "the TOOL is the diagnosis when nothing could be probed"
        );
        assert!(
            logs_contain("UNPROVEN"),
            "and the deps are unproven, not absent"
        );
        assert!(
            logs_contain("NOT evidence that those libraries are absent"),
            "the warn must carry the same disclaimer as the notice"
        );
        assert!(
            !logs_contain("dependencies are missing"),
            "the warn must NOT contradict the notice it accompanies"
        );
    }

    /// The third tool state takes the same unprobed arm — an executable that
    /// cannot run probed exactly as much as one that is absent: nothing.
    #[tracing_test::traced_test]
    #[test]
    fn an_unusable_tool_takes_the_unprobed_warn_arm() {
        warn_unsatisfied_deps(
            "camera_jpeg",
            &system_deps::PkgConfigTool::Unusable("permission denied".to_string()),
        );
        assert!(logs_contain("UNPROVEN"));
        assert!(!logs_contain("dependencies are missing"));
    }

    /// A build handed a Cargo home directory runs that directory's `cargo`,
    /// with the directory first on its PATH so the `rustc` beside it wins.
    #[cfg(unix)]
    #[test]
    fn a_build_given_a_cargo_dir_runs_its_cargo_with_it_first_on_path() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("ws");
        let node = root.join("nodes").join("probe_node");
        std::fs::create_dir_all(&node).unwrap();
        std::fs::write(
            node.join("Cargo.toml"),
            "[package]\nname = \"probe_node\"\nversion = \"0.1.0\"\n",
        )
        .unwrap();
        let dir = tmp.path().join("cargo home").join("bin");
        std::fs::create_dir_all(&dir).unwrap();
        let record = tmp.path().join("record");
        let cargo = dir.join("cargo");
        crate::fresh_executable::install_script(
            &cargo,
            &format!(
                "#!/bin/sh\nprintf '%s\\n%s\\n%s\\n' \"$0\" \"${{PATH%%:*}}\" \"$*\" > '{}'\n",
                record.display()
            ),
        );

        node_build_with_cargo_dir(
            &root,
            "probe_node",
            false,
            &mut |_| {},
            &mut |_| {},
            Some(&dir),
        )
        .unwrap();
        assert_eq!(
            std::fs::read_to_string(&record).unwrap(),
            format!(
                "{}\n{}\nbuild -p probe_node\n",
                cargo.display(),
                dir.display()
            )
        );
    }

    #[cfg(unix)]
    fn run_cargo_fallback_child(
        test_name: &str,
        mode: &str,
        root: &Path,
        path: &Path,
        home: &Path,
        cargo_home: Option<&Path>,
    ) {
        let mut cmd = std::process::Command::new(std::env::current_exe().unwrap());
        cmd.args(["--exact", test_name, "--nocapture"])
            .env("CERULION_CARGO_FALLBACK_TEST_MODE", mode)
            .env("CERULION_CARGO_FALLBACK_TEST_ROOT", root)
            .env("PATH", path)
            .env("HOME", home);
        match cargo_home {
            Some(dir) => {
                cmd.env("CARGO_HOME", dir);
            }
            None => {
                cmd.env_remove("CARGO_HOME");
            }
        }
        let output = cmd.output().unwrap();
        assert!(
            output.status.success(),
            "{test_name} child failed:\nstdout: {}\nstderr: {}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
    }

    #[cfg(unix)]
    fn maybe_run_cargo_fallback_child() -> bool {
        let Ok(mode) = std::env::var("CERULION_CARGO_FALLBACK_TEST_MODE") else {
            return false;
        };
        let root = std::path::PathBuf::from(
            std::env::var_os("CERULION_CARGO_FALLBACK_TEST_ROOT").unwrap(),
        );
        let result =
            node_build_with_cargo_dir(&root, "probe_node", false, &mut |_| {}, &mut |_| {}, None);
        match mode.as_str() {
            "ok" => {
                result.unwrap();
            }
            "missing" => match result.unwrap_err() {
                CliError::BuildFailed { target, reason } => {
                    assert_eq!(target, "probe_node");
                    assert!(
                        reason.contains("`cargo` was not found on PATH"),
                        "unexpected reason: {reason}"
                    );
                }
                other => panic!("expected BuildFailed, got {other:?}"),
            },
            other => panic!("unknown child mode {other}"),
        }
        true
    }

    #[cfg(unix)]
    #[test]
    fn a_build_without_cargo_on_path_uses_cargo_home_bin() {
        if maybe_run_cargo_fallback_child() {
            return;
        }
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("ws");
        let node = root.join("nodes").join("probe_node");
        std::fs::create_dir_all(&node).unwrap();
        std::fs::write(
            node.join("Cargo.toml"),
            "[package]\nname = \"probe_node\"\nversion = \"0.1.0\"\n",
        )
        .unwrap();
        let empty_path_dir = tmp.path().join("empty_bin");
        std::fs::create_dir_all(&empty_path_dir).unwrap();
        let fake_home = tmp.path().join("home");
        let cargo_bin = fake_home.join(".cargo").join("bin");
        std::fs::create_dir_all(&cargo_bin).unwrap();
        let record = tmp.path().join("record");
        let cargo = cargo_bin.join("cargo");
        crate::fresh_executable::install_script(
            &cargo,
            &format!(
                "#!/bin/sh\nprintf '%s\\n%s\\n%s\\n' \"$0\" \"${{PATH%%:*}}\" \"$*\" > '{}'\n",
                record.display()
            ),
        );

        run_cargo_fallback_child(
            "node_cmd::tests::a_build_without_cargo_on_path_uses_cargo_home_bin",
            "ok",
            &root,
            &empty_path_dir,
            &fake_home,
            None,
        );
        assert_eq!(
            std::fs::read_to_string(&record).unwrap(),
            format!(
                "{}\n{}\nbuild -p probe_node\n",
                cargo.display(),
                cargo_bin.display()
            )
        );
    }

    #[cfg(unix)]
    #[test]
    fn a_build_with_cargo_on_path_prefers_path_over_cargo_home_bin() {
        if maybe_run_cargo_fallback_child() {
            return;
        }
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("ws");
        let node = root.join("nodes").join("probe_node");
        std::fs::create_dir_all(&node).unwrap();
        std::fs::write(
            node.join("Cargo.toml"),
            "[package]\nname = \"probe_node\"\nversion = \"0.1.0\"\n",
        )
        .unwrap();

        let path_bin = tmp.path().join("path_bin");
        std::fs::create_dir_all(&path_bin).unwrap();
        let record = tmp.path().join("record");
        let path_cargo = path_bin.join("cargo");
        crate::fresh_executable::install_script(
            &path_cargo,
            &format!(
                "#!/bin/sh\nprintf '%s\\n%s\\n%s\\n' \"$0\" \"${{PATH%%:*}}\" \"$*\" > '{}'\n",
                record.display()
            ),
        );

        let fake_home = tmp.path().join("home");
        let cargo_bin = fake_home.join(".cargo").join("bin");
        std::fs::create_dir_all(&cargo_bin).unwrap();
        crate::fresh_executable::install_script(
            &cargo_bin.join("cargo"),
            &format!("#!/bin/sh\nprintf 'wrong\\n' > '{}'\n", record.display()),
        );

        run_cargo_fallback_child(
            "node_cmd::tests::a_build_with_cargo_on_path_prefers_path_over_cargo_home_bin",
            "ok",
            &root,
            &path_bin,
            &fake_home,
            None,
        );
        assert_eq!(
            std::fs::read_to_string(&record).unwrap(),
            format!(
                "{}\n{}\nbuild -p probe_node\n",
                path_cargo.display(),
                path_bin.display()
            )
        );
    }

    #[cfg(unix)]
    #[test]
    fn a_build_without_cargo_on_path_uses_cargo_home_override() {
        if maybe_run_cargo_fallback_child() {
            return;
        }
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("ws");
        let node = root.join("nodes").join("probe_node");
        std::fs::create_dir_all(&node).unwrap();
        std::fs::write(
            node.join("Cargo.toml"),
            "[package]\nname = \"probe_node\"\nversion = \"0.1.0\"\n",
        )
        .unwrap();

        let empty_path_dir = tmp.path().join("empty_bin");
        std::fs::create_dir_all(&empty_path_dir).unwrap();
        let custom_cargo_home = tmp.path().join("custom_cargo");
        let custom_bin = custom_cargo_home.join("bin");
        std::fs::create_dir_all(&custom_bin).unwrap();
        let record = tmp.path().join("record");
        let cargo = custom_bin.join("cargo");
        crate::fresh_executable::install_script(
            &cargo,
            &format!(
                "#!/bin/sh\nprintf '%s\\n%s\\n%s\\n' \"$0\" \"${{PATH%%:*}}\" \"$*\" > '{}'\n",
                record.display()
            ),
        );

        let fake_home = tmp.path().join("home");
        std::fs::create_dir_all(&fake_home).unwrap();

        run_cargo_fallback_child(
            "node_cmd::tests::a_build_without_cargo_on_path_uses_cargo_home_override",
            "ok",
            &root,
            &empty_path_dir,
            &fake_home,
            Some(&custom_cargo_home),
        );
        assert_eq!(
            std::fs::read_to_string(&record).unwrap(),
            format!(
                "{}\n{}\nbuild -p probe_node\n",
                cargo.display(),
                custom_bin.display()
            )
        );
    }

    #[cfg(unix)]
    #[test]
    fn a_build_without_cargo_anywhere_keeps_the_missing_toolchain_error() {
        if maybe_run_cargo_fallback_child() {
            return;
        }
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("ws");
        let node = root.join("nodes").join("probe_node");
        std::fs::create_dir_all(&node).unwrap();
        std::fs::write(
            node.join("Cargo.toml"),
            "[package]\nname = \"probe_node\"\nversion = \"0.1.0\"\n",
        )
        .unwrap();

        let empty_path_dir = tmp.path().join("empty_bin");
        let fake_home = tmp.path().join("home");
        std::fs::create_dir_all(&empty_path_dir).unwrap();
        std::fs::create_dir_all(&fake_home).unwrap();

        run_cargo_fallback_child(
            "node_cmd::tests::a_build_without_cargo_anywhere_keeps_the_missing_toolchain_error",
            "missing",
            &root,
            &empty_path_dir,
            &fake_home,
            None,
        );
    }

    /// The one spawn error worth a dedicated message: `cargo` itself is not
    /// on `PATH`, so the reason must name the toolchain and the fix rather
    /// than repeat the raw io::Error text ("No such file or directory (os
    /// error 2)"), which names a missing FILE, not a missing COMPILER. Pinned
    /// to the exact contract text (user-facing error text is a contract) with
    /// a HAND-WRITTEN version floor — never `env!`-derived, which is the same
    /// source the code under test reads — so an MSRV bump fails this on
    /// purpose and the new floor in the user-facing text is re-pinned
    /// consciously rather than drifting through unread.
    #[test]
    fn cargo_spawn_failure_reason_names_the_missing_toolchain_on_not_found() {
        // The workspace still exists, so a NotFound is a missing `cargo`.
        let ws = tempfile::tempdir().unwrap();
        let err = std::io::Error::from(std::io::ErrorKind::NotFound);
        let reason = cargo_spawn_failure_reason(&err, ws.path(), false);
        assert_eq!(
            reason,
            "`cargo` was not found on PATH. `cerulion node build` compiles the node with \
             the Rust toolchain: install Rust 1.95+ from https://rustup.rs (plus a C \
             linker: build-essential on Ubuntu/Debian, Xcode Command Line Tools on macOS) \
             and retry"
        );
        // The KIND decides, not the message: a NotFound carrying custom text
        // still names the toolchain.
        let custom = std::io::Error::new(std::io::ErrorKind::NotFound, "custom spawn text");
        assert_eq!(
            cargo_spawn_failure_reason(&custom, ws.path(), false),
            reason
        );
    }

    #[test]
    fn cargo_spawn_failure_reason_on_android_recommends_host_cross_build() {
        let ws = tempfile::tempdir().unwrap();
        let err = std::io::Error::from(std::io::ErrorKind::NotFound);
        assert_eq!(
            cargo_spawn_failure_reason(&err, ws.path(), true),
            "`cargo` was not found on PATH. Node libraries cannot be built on the device; \
             cross-build the workspace on the host with `cargo ndk -t <abi> --platform 30 \
             build`, then push the workspace and its node libraries to the device"
        );
    }

    /// A NotFound whose `current_dir` (the workspace) vanished after
    /// validation must NOT be blamed on a missing toolchain — std raises the
    /// same `ErrorKind::NotFound` for an absent working directory as for an
    /// absent executable, so the guard preserves the raw io text and never
    /// advertises a reinstall the user does not need.
    #[test]
    fn cargo_spawn_failure_reason_preserves_io_error_when_workspace_vanished() {
        let ws = tempfile::tempdir().unwrap();
        let gone = ws.path().join("removed");
        // `gone` never existed, so it stands in for a workspace removed
        // between the node_dir check and the spawn.
        let err = std::io::Error::new(
            std::io::ErrorKind::NotFound,
            "No such file or directory (os error 2)",
        );
        let reason = cargo_spawn_failure_reason(&err, &gone, false);
        assert_eq!(reason, err.to_string());
        assert!(
            !reason.contains("rustup.rs"),
            "vanished workspace must not advertise a toolchain reinstall: {reason}"
        );
    }

    /// Every OTHER spawn error (permissions, resource limits, ...) is not a
    /// toolchain problem — it keeps its io::Error text verbatim, whatever
    /// that text is. A table rather than one kind: a `!= PermissionDenied`
    /// special case passes a single-kind check while showing the rustup text
    /// for every other fork/exec failure, and a kind's default Display text
    /// says nothing about a real spawn failure's message surviving.
    #[test]
    fn cargo_spawn_failure_reason_keeps_the_io_error_text_for_other_kinds() {
        use std::io::{Error, ErrorKind};
        let errors = [
            Error::from(ErrorKind::PermissionDenied),
            Error::from(ErrorKind::WouldBlock),
            Error::from(ErrorKind::OutOfMemory),
            Error::other("fork: Resource temporarily unavailable (os error 35)"),
        ];
        let ws = tempfile::tempdir().unwrap();
        for err in &errors {
            let reason = cargo_spawn_failure_reason(err, ws.path(), false);
            assert_eq!(
                reason,
                err.to_string(),
                "{:?} must pass through verbatim",
                err.kind()
            );
            assert!(!reason.contains("rustup.rs"), "{reason}");
        }
    }

    #[cfg(unix)]
    fn sh(script: &str) -> std::process::Command {
        let mut cmd = std::process::Command::new("sh");
        cmd.args(["-c", script]);
        cmd
    }

    #[cfg(unix)]
    fn stream(
        cmd: std::process::Command,
        started: &mut bool,
        cancel: &std::sync::atomic::AtomicBool,
    ) -> CliResult<std::process::Output> {
        run_cargo_streaming(
            cmd,
            &mut || *started = true,
            &mut |_| {},
            cancel,
            "n",
            |e| CliError::BuildFailed {
                target: "n".to_string(),
                reason: e.to_string(),
            },
        )
    }

    #[cfg(unix)]
    #[test]
    fn a_streaming_build_that_cannot_spawn_never_reports_started() {
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let mut started = false;
        let result = stream(
            std::process::Command::new("cerulion-no-such-program"),
            &mut started,
            &cancel,
        );
        assert!(result.is_err());
        assert!(!started);
    }

    #[cfg(unix)]
    #[test]
    fn a_streaming_build_keeps_the_end_of_a_long_stderr() {
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let mut started = false;
        let output = stream(
            sh("head -c 3000000 /dev/zero | tr '\\0' x >&2; echo final-error >&2; exit 1"),
            &mut started,
            &cancel,
        )
        .expect("ran");
        assert!(started);
        assert!(!output.status.success());
        assert!(output.stderr.len() <= STREAMING_STDERR_CAP);
        assert!(String::from_utf8_lossy(&output.stderr)
            .trim_end()
            .ends_with("final-error"));
    }

    #[cfg(unix)]
    #[test]
    fn cancel_still_kills_a_build_that_closed_its_stdout() {
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let mut started = false;
        let began = std::time::Instant::now();
        let result = std::thread::scope(|scope| {
            scope.spawn(|| {
                std::thread::sleep(std::time::Duration::from_millis(300));
                cancel.store(true, std::sync::atomic::Ordering::Release);
            });
            stream(sh("exec 1>&-; sleep 60"), &mut started, &cancel)
        });
        assert!(matches!(
            result,
            Err(CliError::BuildFailed { ref reason, .. }) if reason == "cancelled"
        ));
        assert!(began.elapsed() < std::time::Duration::from_secs(30));
    }
}
