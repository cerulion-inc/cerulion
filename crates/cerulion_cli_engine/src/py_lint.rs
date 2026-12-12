// SPDX-License-Identifier: AGPL-3.0-only

use std::path::Path;

use serde::Deserialize;

use crate::error::{CliError, CliResult};
use crate::utils::isolated_python;

#[derive(Deserialize)]
#[serde(deny_unknown_fields, rename_all = "UPPERCASE")]
enum Severity {
    Deny,
    Warn,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Finding {
    severity: Severity,
    file: String,
    line: usize,
    column: usize,
    call: String,
    hint: String,
}

impl std::fmt::Display for Finding {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let severity = match self.severity {
            Severity::Deny => "DENY",
            Severity::Warn => "WARN",
        };
        write!(
            f,
            "{}:{}:{}: {severity}: {}: {}",
            self.file, self.line, self.column, self.call, self.hint
        )
    }
}

fn findings(python: &Path, path: &Path) -> Result<Vec<Finding>, String> {
    let output = isolated_python(python, include_str!("py_lint.py"))
        .arg(path)
        .output()
        .map_err(|error| format!("could not start {}: {error}", python.display()))?;
    if !output.status.success() {
        return Err(String::from_utf8_lossy(&output.stderr).trim().to_string());
    }
    serde_json::from_slice(&output.stdout)
        .map_err(|error| format!("invalid Python lint output: {error}"))
}

pub(crate) fn check(python: &Path, path: &Path, node_type: &str) -> CliResult<()> {
    let failed = |reason| CliError::BuildFailed {
        target: node_type.to_string(),
        reason,
    };
    let findings = findings(python, path)
        .map_err(|error| failed(format!("Python determinism lint failed: {error}")))?;
    let mut denied = Vec::new();
    for finding in findings {
        match finding.severity {
            Severity::Deny => denied.push(finding.to_string()),
            Severity::Warn => tracing::warn!(diagnostic = %finding, "Python determinism lint"),
        }
    }
    if denied.is_empty() {
        Ok(())
    } else {
        Err(failed(denied.join("\n")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lint(path: &Path) -> Vec<String> {
        findings(Path::new("python3"), path)
            .unwrap()
            .into_iter()
            .map(|finding| finding.to_string())
            .collect()
    }

    #[test]
    fn resolves_import_aliases_and_skips_shadowed_names() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");
        std::fs::write(
            &path,
            concat!(
                "import time as t\n",
                "from datetime import datetime as dt\n",
                "from concurrent.futures import ThreadPoolExecutor as Pool\n",
                "from pathlib import Path as File\n",
                "import numpy as np\n",
                "import random as r\n",
                "import secrets as s\n",
                "def shadow(t, open):\n",
                "    t.time(); open('mine')\n",
                "def rebound():\n",
                "    import time as clock\n",
                "    clock = local_clock()\n",
                "    clock.time()\n",
                "    for dt in local_dates():\n",
                "        dt.now()\n",
                "def check():\n",
                "    tag = 'café'; t.time()\n",
                "    dt.now()\n",
                "    Pool()\n",
                "    p = File('log')\n",
                "    p.read_text()\n",
                "    open('log')\n",
                "    r.Random(7).random()\n",
                "    r.choices([1, 2])\n",
                "    np.random.default_rng(13)\n",
                "    np.random.default_rng()\n",
                "    s.compare_digest(b'a', b'a')\n",
                "    s.token_bytes(8)\n",
            ),
        )
        .unwrap();
        let findings = lint(&path);
        let observed = findings
            .iter()
            .map(|line| {
                line.split_once("node.py:")
                    .unwrap()
                    .1
                    .split(": ")
                    .take(3)
                    .collect::<Vec<_>>()
                    .join(": ")
            })
            .collect::<Vec<_>>();
        assert_eq!(
            observed,
            [
                "17:19: DENY: time.time",
                "18:5: DENY: datetime.datetime.now",
                "19:5: DENY: concurrent.futures.ThreadPoolExecutor",
                "21:5: WARN: pathlib.Path.read_text",
                "22:5: WARN: builtins.open",
                "24:5: DENY: random.choices",
                "26:5: DENY: numpy.random.default_rng",
                "28:5: DENY: secrets.token_bytes",
            ]
        );
        assert!(findings[0].contains("self.now_ns()"));
        assert!(findings[3].contains("uses_live_io=True"));
    }

    #[test]
    fn scans_siblings_and_applies_the_node_opt_outs() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");
        std::fs::write(
            tmp.path().join("helpers.py"),
            concat!(
                "from more import scan\n",
                "from time import monotonic as now\n",
                "from threading import Thread\n",
                "def tick():\n",
                "    now()\n",
                "    Thread(target=scan)\n",
            ),
        )
        .unwrap();
        std::fs::write(
            tmp.path().join("more.py"),
            "from os import scandir as scan\nimport helpers\nscan('.')\n",
        )
        .unwrap();
        std::fs::write(tmp.path().join("unused.py"), "import os\nos.fork()\n").unwrap();
        for (flags, clocks, live_io) in [
            ("", true, true),
            (", uses_live_io=True", true, false),
            (", allow_non_deterministic=True", false, false),
            (", allow_non_deterministic=bool(1)", true, true),
        ] {
            let source = format!(
                "from cerulion import node as declare\nfrom helpers import tick\n@declare(period_ms=50{flags})\nclass Node:\n    def tick(self): tick()\n"
            );
            std::fs::write(&path, source).unwrap();
            let findings = lint(&path).join("\n");
            assert_eq!(
                findings.contains("helpers.py:5:5: DENY: time.monotonic"),
                clocks
            );
            assert_eq!(
                findings.contains("helpers.py:6:5: DENY: threading.Thread"),
                clocks
            );
            assert_eq!(findings.contains("more.py:3:1: WARN: os.scandir"), live_io);
            assert!(!findings.contains("unused.py"));
        }
    }

    #[test]
    #[tracing_test::traced_test]
    fn emits_live_io_warning_without_failing_the_build_gate() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");
        std::fs::write(&path, "from socket import socket as live\nlive()\n").unwrap();
        check(Path::new("python3"), &path, "test_node").unwrap();
        assert!(logs_contain("node.py:2:1: WARN: socket.socket"));
    }

    #[test]
    fn handles_nested_except_try_import_and_namespace_packages() {
        let tmp = tempfile::tempdir().unwrap();
        let ns_dir = tmp.path().join("ns");
        std::fs::create_dir_all(&ns_dir).unwrap();
        std::fs::write(ns_dir.join("sub.py"), "import time\ntime.time()\n").unwrap();
        let from_ns_dir = tmp.path().join("helpers");
        std::fs::create_dir_all(&from_ns_dir).unwrap();
        std::fs::write(
            from_ns_dir.join("clock.py"),
            "import time\ntime.perf_counter()\n",
        )
        .unwrap();
        let path = tmp.path().join("node.py");
        std::fs::write(
            &path,
            concat!(
                "import ns.sub\n",
                "from helpers import clock\n",
                "try:\n",
                "    pass\n",
                "except ValueError as e:\n",
                "    try:\n",
                "        del e\n",
                "    except KeyError as e:\n",
                "        pass\n",
                "try:\n",
                "    import time\n",
                "except ImportError:\n",
                "    time = None\n",
                "if time:\n",
                "    time.monotonic()\n",
            ),
        )
        .unwrap();
        let findings = lint(&path).join("\n");
        assert!(
            findings.contains("sub.py:2:1: DENY: time.time"),
            "{findings}"
        );
        assert!(
            findings.contains("clock.py:2:1: DENY: time.perf_counter"),
            "{findings}"
        );
        assert!(
            findings.contains("node.py:15:5: DENY: time.monotonic"),
            "{findings}"
        );
    }

    #[test]
    #[tracing_test::traced_test]
    fn deep_expression_warns_instead_of_failing_with_recursion_error() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("node.py");
        let deep = format!("X = {}\n", vec!["1"; 600].join(" + "));
        std::fs::write(&path, deep).unwrap();
        check(Path::new("python3"), &path, "test_node").unwrap();
        assert!(logs_contain("WARN: ast.recursion_limit"));
    }
}
