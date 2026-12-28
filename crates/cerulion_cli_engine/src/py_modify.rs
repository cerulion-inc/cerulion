// SPDX-License-Identifier: AGPL-3.0-only

use std::io::Write;
use std::path::Path;
use std::process::Stdio;
use std::sync::atomic::{AtomicU64, Ordering};

use cerulion_core::graph::node::{MacroPolicy, PolicyJson};

use crate::error::{CliError, CliResult};
use crate::{schema_cmd, utils};

/// Policy action in the same transaction as any new ports.
#[derive(Default)]
pub enum PythonPolicyEdit<'a> {
    #[default]
    Keep,
    Set(&'a MacroPolicy),
    ClearTrigger,
    DisableExternal,
}

/// All requested changes to one Python declaration. Port pairs are (schema, name).
#[derive(Default)]
pub struct PythonNodeEdit<'a> {
    pub inputs: &'a [(String, String)],
    pub outputs: &'a [(String, String)],
    pub policy: PythonPolicyEdit<'a>,
}

pub(crate) fn edit_file(
    python: &Path,
    node_path: &Path,
    schemas: &Path,
    edit: PythonNodeEdit<'_>,
) -> CliResult<bool> {
    let ports = |ports: &[(String, String)]| {
        ports
            .iter()
            .map(|(schema, name)| {
                utils::validate_python_identifier(name)?;
                let resolved = schema_cmd::resolve_port_schema(schemas, schema)?;
                Ok((name.clone(), resolved.schema))
            })
            .collect::<CliResult<Vec<_>>>()
    };
    let request = serde_json::json!({
        "inputs": ports(edit.inputs)?,
        "outputs": ports(edit.outputs)?,
        "policy": match edit.policy {
            PythonPolicyEdit::Keep => serde_json::Value::Null,
            PythonPolicyEdit::Set(policy) => serde_json::json!(PolicyJson::from(policy)),
            PythonPolicyEdit::ClearTrigger => serde_json::json!("clear_trigger"),
            PythonPolicyEdit::DisableExternal => serde_json::json!("disable_external"),
        },
    });
    if edit.inputs.is_empty() && edit.outputs.is_empty() && request["policy"].is_null() {
        return Ok(false);
    }
    let failure = |reason: &str| CliError::Validation(format!("{}: {reason}", node_path.display()));
    let metadata = std::fs::symlink_metadata(node_path)?;
    if !metadata.is_file() {
        return Err(failure("node modify requires a regular node.py file"));
    }
    let source = std::fs::read(node_path)?;
    let mut child = utils::isolated_python(python, include_str!("py_modify.py"))
        .arg(node_path)
        .arg(request.to_string())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|error| failure(&format!("could not start {}: {error}", python.display())))?;
    let sent = child.stdin.take().expect("piped stdin").write_all(&source);
    let output = child.wait_with_output()?;
    if !output.status.success() {
        return Err(failure(String::from_utf8_lossy(&output.stderr).trim()));
    }
    sent?;
    if output.stdout == source {
        return Ok(false);
    }
    let updated = output.stdout;
    if updated.is_empty() {
        return Err(failure("the Python editor returned no source"));
    }
    replace_source(node_path, &source, &updated, metadata.permissions())?;
    Ok(true)
}

fn replace_source(
    path: &Path,
    original: &[u8],
    updated: &[u8],
    permissions: std::fs::Permissions,
) -> CliResult<()> {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let temp = path.with_file_name(format!(
        ".node.py.{}.{}.tmp",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    ));
    let mut file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&temp)?;
    let result = (|| {
        file.set_permissions(permissions)?;
        file.write_all(updated)?;
        file.sync_all()?;
        drop(file);
        if std::fs::read(path)? != original {
            return Err(CliError::Validation(format!(
                "{} changed during node modify; retry the command",
                path.display()
            )));
        }
        std::fs::rename(&temp, path)?;
        Ok(())
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(temp);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request(path: &Path, edit: PythonNodeEdit<'_>) -> CliResult<bool> {
        edit_file(Path::new("python3"), path, path.parent().unwrap(), edit)
    }

    #[test]
    fn edits_bom_crlf_and_unicode_by_byte_span() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");
        let source = concat!(
            "\u{feff}\"\"\"Module café.\"\"\"\r\n",
            "import cerulion\r\n",
            "from cerulion.msgs.geometry_msgs import (\r\n",
            "    Vector3,  # form\r\n",
            ")\r\n\r\n",
            "@unrelated('café')\r\n",
            "@cerulion.node(\r\n",
            "    period_ms = 20,  # policy comment\r\n",
            "    tick_within_ms=3, throttle_ms=4,\r\n",
            "    allow_non_deterministic=True, uses_live_io=True,\r\n",
            ")\r\n",
            "class Node:\r\n",
            "  \"\"\"Don't rewrite me.\"\"\"\r\n\r\n",
            "  reading = cerulion.input('café/Vector3', trigger=False)  # port\r\n",
            "\r\n  @audited\r\n  def tick(self):\r\n",
            "    value = self.reading  # original body\r\n",
            "    return value\r\n",
        );
        std::fs::write(&path, source).unwrap();
        request(
            &path,
            PythonNodeEdit {
                outputs: &[("geometry_msgs/Point".to_string(), "result".to_string())],
                policy: PythonPolicyEdit::Set(&MacroPolicy::DataTrigger {
                    input_name: "reading".to_string(),
                }),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap();
        let expected = source
            .replace("Vector3,  # form", "Vector3, Point,  # form")
            .replace("period_ms = 20", "trigger = \"reading\"")
            .replace("trigger=False", "trigger=True")
            .replace(
                "# port\r\n",
                "# port\r\n  result = cerulion.output(Point)\r\n",
            );
        assert_eq!(std::fs::read(&path).unwrap(), expected.as_bytes());
    }

    #[test]
    fn policy_changes_are_valid_and_idempotent_without_importing_user_code() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");
        std::fs::write(
            &path,
            concat!(
                "raise RuntimeError('must not execute this file')\n",
                "from cerulion import node, input\n",
                "@node(10)\n",
                "class Node:\n",
                "    first = input('Vector3')\n",
                "    second = input('Vector3', depth=4)\n",
                "    stateful = input('Vector3', accumulate=True, cap=8)\n",
                "    def tick(self): pass\n",
            ),
        )
        .unwrap();
        for (policy, decorator, triggers) in [
            (
                MacroPolicy::Sync { window_ms: 6 },
                "@node(sync_window_ms=6)",
                2,
            ),
            (MacroPolicy::UnboundedSync, "@node(unbounded_sync=True)", 2),
            (
                MacroPolicy::DataTrigger {
                    input_name: "second".to_string(),
                },
                "@node(trigger=\"second\")",
                1,
            ),
            (MacroPolicy::External, "@node(external=True)", 0),
            (
                MacroPolicy::Period { period_ms: 40 },
                "@node(period_ms=40)",
                0,
            ),
        ] {
            let edit = || PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&policy),
                ..PythonNodeEdit::default()
            };
            request(&path, edit()).unwrap();
            let source = std::fs::read_to_string(&path).unwrap();
            assert!(source.contains(decorator), "{source}");
            assert_eq!(source.matches("trigger=True").count(), triggers, "{source}");
            assert!(!source.contains("external_source"));
            assert!(source.contains("depth=4"));
            assert!(source.contains("accumulate=True, cap=8"));
            assert!(!request(&path, edit()).unwrap());
            assert_eq!(std::fs::read_to_string(&path).unwrap(), source);
        }
        let policy = MacroPolicy::DataTrigger {
            input_name: "first".to_string(),
        };
        request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&policy),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap();
        request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::ClearTrigger,
                inputs: &[("Vector3".to_string(), "plain".to_string())],
                ..PythonNodeEdit::default()
            },
        )
        .unwrap();
        let source = std::fs::read_to_string(&path).unwrap();
        assert!(source.contains("@node(period_ms=100)"));
        assert!(source.contains("plain = _cerulion_cli.input(Vector3)"));
        assert!(!source.contains("trigger="));
    }

    #[test]
    fn refuses_dynamic_or_ambiguous_source_with_no_write() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");
        for (deco, body, expected) in [
            ("cerulion.node(**opts)", "pass", "**kwargs"),
            ("cerulion.node(*args)", "pass", "*args"),
            (
                "cerulion.node(period_ms=rate())",
                "pass",
                "must be a literal",
            ),
            ("factory(cerulion.node)", "pass", "computed"),
            (
                "cerulion.node(period_ms=1)",
                "a = cerulion.input(*args)",
                "*args",
            ),
            (
                "cerulion.node(period_ms=1)",
                "a = cerulion.input('Vector3')\n    a = None",
                "duplicate port",
            ),
            (
                "cerulion.node(period_ms=1)\n@cerulion.node(period_ms=2)",
                "pass",
                "expected one",
            ),
        ] {
            let source = format!("import cerulion\n@{deco}\nclass Node:\n    {body}\n");
            std::fs::write(&path, &source).unwrap();
            let err = request(
                &path,
                PythonNodeEdit {
                    policy: PythonPolicyEdit::Set(&MacroPolicy::Period { period_ms: 20 }),
                    ..PythonNodeEdit::default()
                },
            )
            .unwrap_err();
            assert!(err.to_string().contains(expected), "{err}");
            assert_eq!(std::fs::read_to_string(&path).unwrap(), source);
        }
    }

    #[test]
    fn refuses_reserved_names_and_invalid_trigger_inputs() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");
        let source =
            "import cerulion\n@cerulion.node(period_ms=1)\nclass Node:\n    def tick(self): pass\n";
        std::fs::write(&path, source).unwrap();
        for name in ["class", "loan", "external_source", "__hidden", "bad-name"] {
            assert!(matches!(
                request(
                    &path,
                    PythonNodeEdit {
                        inputs: &[("Vector3".to_string(), name.to_string())],
                        ..PythonNodeEdit::default()
                    }
                ),
                Err(CliError::Validation(_))
            ));
        }
        let err = request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&MacroPolicy::DataTrigger {
                    input_name: "absent".to_string(),
                }),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("must name an existing"), "{err}");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), source);
    }

    #[test]
    fn refuses_zero_sync_window_cr_only_and_multi_statement_port_lines() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");

        let two_inputs = concat!(
            "import cerulion\n",
            "@cerulion.node(period_ms=10)\n",
            "class Node:\n",
            "    a = cerulion.input('geometry_msgs/Vector3')\n",
            "    b = cerulion.input('geometry_msgs/Vector3')\n",
            "    def tick(self): pass\n",
        );
        std::fs::write(&path, two_inputs).unwrap();
        let err = request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&MacroPolicy::Sync { window_ms: 0 }),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("positive integer"), "{err}");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), two_inputs);

        let cr_only = "import cerulion\r@cerulion.node(period_ms=10)\rclass Node:\r    def tick(self): pass\r";
        std::fs::write(&path, cr_only).unwrap();
        let err = request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&MacroPolicy::Period { period_ms: 20 }),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("LF or CRLF"), "{err}");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), cr_only);

        let multi_stmt = concat!(
            "import cerulion\n",
            "@cerulion.node(period_ms=10)\n",
            "class Node:\n",
            "    a = cerulion.input('geometry_msgs/Vector3'); s = \"\"\"\n",
            "still string\"\"\"\n",
            "    def tick(self): pass\n",
        );
        std::fs::write(&path, multi_stmt).unwrap();
        let err = request(
            &path,
            PythonNodeEdit {
                outputs: &[("geometry_msgs/Vector3".to_string(), "out".to_string())],
                ..PythonNodeEdit::default()
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("multi-statement"), "{err}");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), multi_stmt);
    }

    #[test]
    fn leaving_external_removes_default_stub_and_refuses_custom_external_source() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");

        let scaffolded = concat!(
            "import cerulion\n",
            "from cerulion.msgs.std_msgs import Int32\n\n\n",
            "@cerulion.node(external=True)\n",
            "class Node:\n",
            "    out = cerulion.output(Int32)\n\n",
            "    def external_source(self):\n",
            "        return cerulion.ExternalSource.host_driven()\n\n",
            "    def tick(self):\n",
            "        pass\n",
        );
        std::fs::write(&path, scaffolded).unwrap();
        assert!(request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&MacroPolicy::Period { period_ms: 50 }),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap());
        let updated = std::fs::read_to_string(&path).unwrap();
        assert!(
            updated.contains("@cerulion.node(period_ms=50)"),
            "{updated}"
        );
        assert!(!updated.contains("external_source"), "{updated}");
        assert!(updated.contains("def tick(self):"), "{updated}");

        let custom = concat!(
            "import cerulion\n\n",
            "@cerulion.node(external=True)\n",
            "class Node:\n",
            "    def external_source(self):\n",
            "        return cerulion.ExternalSource.device_fd(3)\n\n",
            "    def tick(self):\n",
            "        pass\n",
        );
        std::fs::write(&path, custom).unwrap();
        let err = request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&MacroPolicy::Period { period_ms: 50 }),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("external_source"), "{err}");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), custom);
    }

    #[test]
    fn refuses_policy_edits_that_strand_consume_settings() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");

        let latest = concat!(
            "import cerulion\n",
            "@cerulion.node(trigger=\"a\")\n",
            "class Node:\n",
            "    a = cerulion.input('std_msgs/Int32', trigger=True, consume=\"latest\")\n",
            "    b = cerulion.input('std_msgs/Int32')\n",
            "    def tick(self): pass\n",
        );
        std::fs::write(&path, latest).unwrap();
        for policy in [
            PythonPolicyEdit::Set(&MacroPolicy::Period { period_ms: 50 }),
            PythonPolicyEdit::Set(&MacroPolicy::Sync { window_ms: 20 }),
            PythonPolicyEdit::ClearTrigger,
        ] {
            let err = request(
                &path,
                PythonNodeEdit {
                    policy,
                    ..PythonNodeEdit::default()
                },
            )
            .unwrap_err();
            assert!(err.to_string().contains("consume"), "{err}");
            assert_eq!(std::fs::read_to_string(&path).unwrap(), latest);
        }

        let fifo = latest.replace("consume=\"latest\"", "consume=\"fifo\"");
        std::fs::write(&path, &fifo).unwrap();
        let err = request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&MacroPolicy::DataTrigger {
                    input_name: "b".to_string(),
                }),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("consume"), "{err}");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), fifo);

        assert!(request(
            &path,
            PythonNodeEdit {
                policy: PythonPolicyEdit::Set(&MacroPolicy::Sync { window_ms: 20 }),
                ..PythonNodeEdit::default()
            },
        )
        .unwrap());
        let synced = std::fs::read_to_string(&path).unwrap();
        assert!(
            synced.contains("@cerulion.node(sync_window_ms=20)"),
            "{synced}"
        );
        assert!(synced.contains("consume=\"fifo\""), "{synced}");
    }

    #[test]
    fn refuses_new_ports_that_shadow_class_body_references() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");

        let default_ref = concat!(
            "import cerulion\n",
            "from cerulion.msgs.std_msgs import Int32\n",
            "@cerulion.node(period_ms=10)\n",
            "class Node:\n",
            "    def tick(self, expected=Int32):\n",
            "        return expected\n",
        );
        std::fs::write(&path, default_ref).unwrap();
        let err = request(
            &path,
            PythonNodeEdit {
                inputs: &[("std_msgs/Int32".to_string(), "Int32".to_string())],
                ..PythonNodeEdit::default()
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("shadow"), "{err}");
        assert_eq!(std::fs::read_to_string(&path).unwrap(), default_ref);

        let body_only_ref = concat!(
            "import cerulion\n",
            "from cerulion.msgs.std_msgs import Int32\n",
            "@cerulion.node(period_ms=10)\n",
            "class Node:\n",
            "    def tick(self):\n",
            "        return Int32\n",
        );
        std::fs::write(&path, body_only_ref).unwrap();
        assert!(request(
            &path,
            PythonNodeEdit {
                inputs: &[("std_msgs/Int32".to_string(), "Int32".to_string())],
                ..PythonNodeEdit::default()
            },
        )
        .unwrap());
        let updated = std::fs::read_to_string(&path).unwrap();
        assert!(
            updated.contains("Int32 = cerulion.input(\"std_msgs/Int32\")"),
            "{updated}"
        );
    }
}
