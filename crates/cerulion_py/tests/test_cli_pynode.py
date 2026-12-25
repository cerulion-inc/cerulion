import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import cerulion
import pytest

DYLIB = ".dylib" if sys.platform == "darwin" else ".so"


CLI = os.environ.get("CERULION_CLI_BIN")
PYTHON = sys.executable
ROOT_TARGET = os.environ.get("CERULION_ROOT_TARGET_DIR")

pytestmark = pytest.mark.skipif(
    not CLI,
    reason="set CERULION_CLI_BIN to run the CLI Python-node e2e",
)

# Every workspace in this module builds into ONE cargo build directory, so the
# runtime closure (cerulion_core, iceoryx2, zenoh, pyo3) compiles once per
# module run instead of once per test. When `CERULION_PY_CLI_BUILD_DIR` is set
# (as in CI, pointing at `crates/cerulion_py/target` already warmed by
# `cargo test -p cerulion_pynode`), the workspaces reuse that precompiled debug
# closure directly. `<ws>/target` stays each workspace's own target directory:
# the final `lib<node>` artifacts land there, and the CLI finds them on its
# default lookup, exactly as in a user's workspace.
BUILD_DIR_ENV = "CARGO_BUILD_BUILD_DIR"
PREWARMED_BUILD_DIR_ENV = "CERULION_PY_CLI_BUILD_DIR"
PY_LOCKFILE = Path(__file__).resolve().parents[1] / "Cargo.lock"

# The message crate's build script generates the vendored types plus the
# `schemas/` of the workspace named by this variable (the scaffold sets it in
# `.cargo/config.toml`).
WORKSPACE_MSGS_ENV = "CERULION_WORKSPACE_MSGS"

# Cargo identifies a workspace member by its path inside the workspace
# (`nodes/<name>`), so two workspaces building one node name into the shared
# build directory would share that unit's fingerprint, build-script dir and
# hashless `lib<name>` cdylib. Each node type is built once per build dir.
_BUILT_NODE_TYPES = {}
_LAST_MESSAGE_WORKSPACE = {}


@pytest.fixture(scope="module")
def build_dir(tmp_path_factory):
    prewarmed = os.environ.get(PREWARMED_BUILD_DIR_ENV)
    if prewarmed and os.path.isdir(prewarmed):
        path = Path(prewarmed)
    else:
        path = tmp_path_factory.mktemp("cargo-build-dir")
    _BUILT_NODE_TYPES[str(path)] = set()
    _LAST_MESSAGE_WORKSPACE.pop(str(path), None)
    return path


def _test_env(build_dir):
    env = os.environ.copy()
    env[BUILD_DIR_ENV] = str(build_dir)
    # Keep `<ws>/target` as each test workspace's artifact directory even when
    # a developer exports `CARGO_TARGET_DIR` in their outer shell.
    env.pop("CARGO_TARGET_DIR", None)
    env.pop("CERULION_PYTHON", None)
    env.pop("CERULION_PY_PATH", None)
    env.pop("LD_LIBRARY_PATH", None)
    env.pop("DYLD_LIBRARY_PATH", None)
    env["PATH"] = f"{Path(PYTHON).parent}{os.pathsep}{env.get('PATH', '')}"
    env["CERULION_LOGIN_GATE"] = "off"
    env.setdefault("CARGO_PROFILE_DEV_DEBUG", "line-tables-only")
    return env


def _seed_workspace_lockfile(workspace):
    """Seed a fresh scaffold workspace with `crates/cerulion_py/Cargo.lock` so
    Cargo resolves the exact dependency versions already compiled in `build_dir`
    instead of pulling newer crates.io patch versions and missing the cache."""
    lock = workspace / "Cargo.lock"
    if not lock.exists() and PY_LOCKFILE.is_file():
        shutil.copy2(PY_LOCKFILE, lock)


def _message_crate_dirs(build_dir):
    """Every debug build-script and fingerprint directory of the message crate."""
    return [
        path
        for pattern in (
            "debug/build/native_ros2_messages-*",
            "debug/.fingerprint/native_ros2_messages-*",
        )
        for path in build_dir.glob(pattern)
    ]


def _assert_message_crate_ran_for(workspace, build_dir):
    """The build that just finished ran the message crate's build script for
    THIS workspace: its one recorded output names the workspace variable and
    watches this workspace's `schemas/` (or, with no `schemas/`, its cargo
    config)."""
    outputs = list(build_dir.glob("debug/build/native_ros2_messages-*/output"))
    assert len(outputs) == 1, f"expected one message-crate build script run, found {outputs}"
    lines = outputs[0].read_text().splitlines()
    assert f"cargo:rerun-if-env-changed={WORKSPACE_MSGS_ENV}" in lines, lines
    schemas = workspace / "schemas"
    watched = schemas if schemas.is_dir() else workspace / ".cargo" / "config.toml"
    prefix = "cargo:rerun-if-changed="
    watched_paths = [
        os.path.realpath(line[len(prefix):]) for line in lines if line.startswith(prefix)
    ]
    assert os.path.realpath(watched) in watched_paths, (
        f"the message crate did not run for {workspace}: it watched {watched_paths}"
    )


def _node_build(node_type, *, cwd, env, check=True):
    """`cerulion node build node_type` in the workspace at `cwd`, into the
    module's shared build dir.

    When switching to a different workspace, the message crate's debug
    build-script and fingerprint dirs are deleted first so its build script
    runs into an empty out dir for this workspace and nothing a previous
    workspace generated can satisfy this build. A second node built in the
    SAME workspace reuses the message crate just compiled for that workspace."""
    build_dir = Path(env[BUILD_DIR_ENV])
    key = str(build_dir)
    built = _BUILT_NODE_TYPES[key]
    assert node_type not in built, (
        f"node type {node_type!r} is already built in this build dir"
    )
    built.add(node_type)
    _seed_workspace_lockfile(cwd)
    workspace_key = os.path.realpath(cwd)
    if _LAST_MESSAGE_WORKSPACE.get(key) != workspace_key:
        for path in _message_crate_dirs(build_dir):
            shutil.rmtree(path)
    result = _run(CLI, "node", "build", node_type, cwd=cwd, env=env, check=check)
    if result.returncode == 0:
        _assert_message_crate_ran_for(cwd, build_dir)
        _LAST_MESSAGE_WORKSPACE[key] = workspace_key
    return result


def _run(cli, *args, cwd, env, check=True):
    return subprocess.run(
        [cli, *args],
        cwd=cwd,
        env=env,
        check=check,
        capture_output=True,
        text=True,
    )


def _python_libdir():
    result = subprocess.run(
        [
            PYTHON,
            "-c",
            "import sysconfig; print(sysconfig.get_config_var('LIBDIR') or '')",
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout.strip()


def _echo_topic(topic, graph, *, cwd, env):
    """Stream ``topic echo`` for a few seconds while ``graph`` runs; return its stdout."""
    out = ""
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline and graph.poll() is None:
        echo = subprocess.Popen(
            [CLI, "topic", "echo", topic],
            cwd=cwd,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        try:
            out, _ = echo.communicate(timeout=3)
        except subprocess.TimeoutExpired:
            echo.send_signal(signal.SIGINT)
            out, _ = echo.communicate(timeout=10)
        if "x:" in out:
            return out
        time.sleep(0.2)
    return out


def test_cli_python_node_build_info_and_graph_run(tmp_path, build_dir):
    env = _test_env(build_dir)
    _run(CLI, "workspace", "create", "ws", cwd=tmp_path, env=env)
    workspace = tmp_path / "ws"

    rejected = _run(
        CLI,
        "node",
        "new",
        "--lang",
        "python",
        "echo",
        "-i",
        "geometry_msgs/Vector3",
        "inp",
        "-o",
        "geometry_msgs/Vector3",
        "out",
        cwd=workspace,
        env=env,
        check=False,
    )
    assert rejected.returncode != 0
    assert (
        "Python nodes need a trigger policy: pass -T SCHEMA NAME or --policy SPEC"
        in rejected.stderr
    )
    assert not (workspace / "nodes" / "echo").exists()

    created = _run(
        CLI,
        "node",
        "new",
        "--lang",
        "python",
        "echo",
        "-T",
        "geometry_msgs/Vector3",
        "inp",
        "-o",
        "geometry_msgs/Vector3",
        "out",
        cwd=workspace,
        env=env,
    )
    assert created.stdout == "Created node type 'echo'\n"

    node_py = workspace / "nodes" / "echo" / "node.py"
    source = node_py.read_text()
    assert '@cerulion.node(trigger="inp")' in source
    assert "from cerulion.msgs.geometry_msgs import Vector3\n" in source
    assert "inp = cerulion.input(Vector3, trigger=True)" in source
    source = source.replace(
        "        # copy fields here, e.g. out.x = msg.x",
        "        out.x = msg.x + 1.5\n        out.y = msg.y - 2.0\n        out.z = msg.z + 0.25",
    )
    node_py.write_text(source)

    built = _node_build("echo", cwd=workspace, env=env)
    assert built.returncode == 0
    lib_source = (workspace / "nodes" / "echo" / "src" / "lib.rs").read_text()
    assert r'\"schema_hash\":15293913555552287199' in lib_source
    libdir = _python_libdir()
    assert libdir
    cdylib = workspace / "target" / "debug" / ("libecho" + DYLIB)
    if sys.platform == "darwin":
        dynamic = subprocess.run(
            ["otool", "-l", str(cdylib)], check=True, capture_output=True, text=True
        ).stdout
        runpath_lines = [
            line.strip() for line in dynamic.splitlines() if line.strip().startswith("path ")
        ]
    else:
        dynamic = subprocess.run(
            ["readelf", "-d", str(cdylib)], check=True, capture_output=True, text=True
        ).stdout
        runpath_lines = [
            line for line in dynamic.splitlines() if "RUNPATH" in line or "RPATH" in line
        ]
    assert any(libdir in line for line in runpath_lines), (
        f"expected {libdir!r} in cdylib rpath, got:\n{dynamic}"
    )

    info = _run(CLI, "node", "info", "echo", cwd=workspace, env=env)
    assert info.stdout == (
        "Node type: echo\n"
        "Policy: trigger:inp\n"
        "Inputs:\n"
        "  inp (geometry_msgs/Vector3)\n"
        "Outputs:\n"
        "  out (geometry_msgs/Vector3)\n"
        "Params: none\n"
    )

    if not ROOT_TARGET:
        pytest.fail("CERULION_ROOT_TARGET_DIR is required for the Rust peer graph")
    producer_src = (
        Path(__file__).parents[3]
        / "crates/test_fixtures/test_node_macro_period_cdylib/src/lib.rs"
    )
    producer = _run(
        CLI,
        "node",
        "new",
        "producer",
        "--policy",
        "period_ms=1",
        "-o",
        "geometry_msgs/Vector3",
        "cmd",
        cwd=workspace,
        env=env,
    )
    assert producer.stdout == "Created node type 'producer'\n"
    (workspace / "nodes" / "producer" / "src" / "lib.rs").write_text(
        producer_src.read_text()
    )
    fixture_candidates = list(
        Path(ROOT_TARGET).rglob("libtest_node_macro_period_cdylib" + DYLIB)
    )
    assert fixture_candidates, "build test_node_macro_period_cdylib first"
    target_debug = workspace / "target" / "debug"
    target_debug.mkdir(parents=True, exist_ok=True)
    shutil.copy2(fixture_candidates[0], target_debug / ("libproducer" + DYLIB))

    graph = workspace / "graphs"
    graph.mkdir(exist_ok=True)
    (graph / "echo.yaml").write_text(
        """\
prefix: echo
nodes:
  - id: producer
    type: producer
    outputs:
      - name: cmd
        schema: geometry_msgs/Vector3
  - id: echo
    type: echo
    inputs:
      - name: inp
        source: producer/cmd
    outputs:
      - name: out
        schema: geometry_msgs/Vector3
"""
    )
    run = subprocess.Popen(
        [CLI, "graph", "run", "echo", "--single-process", "--network", "off"],
        cwd=workspace,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    echo = _echo_topic("/echo/echo/out", run, cwd=workspace, env=env)
    bag_path = workspace / "journey.mcap"
    recorded = None
    try:
        if run.poll() is None:
            # Recording time starts before the first frame. Leave room for a
            # stopped graph to resume within the same recording.
            recorded = subprocess.run(
                [CLI, "bag", "record", "/echo/echo/out", "-o", str(bag_path), "--duration", "10"],
                cwd=workspace,
                env=env,
                capture_output=True,
                text=True,
                timeout=60,
                check=False,
            )
    finally:
        # A recorder that hangs or fails must not leave the graph running.
        try:
            stdout, stderr = run.communicate(timeout=1)
        except subprocess.TimeoutExpired:
            run.send_signal(signal.SIGINT)
            try:
                stdout, stderr = run.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                run.kill()
                stdout, stderr = run.communicate()
    assert run.returncode in (0, -signal.SIGINT), stderr
    # The producer publishes a zero vector; only the Python tick adds the offsets.
    assert "x: 1.5" in echo and "y: -2" in echo and "z: 0.25" in echo, echo
    combined = stdout + stderr
    assert "schema 'producer'.cmd: geometry_msgs/Vector3" in combined
    assert "schema 'echo'.out: geometry_msgs/Vector3" in combined

    assert recorded is not None, "graph exited before the bag was recorded"
    assert recorded.returncode == 0, recorded.stderr
    schemas = cerulion.SchemaSet.builtins()
    vector_hash = schemas.schema_hash("geometry_msgs/Vector3")
    with cerulion.open_bag(bag_path) as bag:
        topics = bag.topics()
        records = list(bag.messages("/echo/echo/out"))
    assert len(topics) == 1
    assert topics[0][:3] == ("/echo/echo/out", "geometry_msgs/Vector3", vector_hash)
    assert topics[0].count == len(records) > 0
    sequences = [record.sequence for _, record in records]
    assert sequences == sorted(set(sequences))
    for topic, record in records:
        assert topic == "/echo/echo/out"
        assert record.schema_hash == vector_hash
        message = record.view("geometry_msgs/Vector3", schemas=schemas)
        assert (message.x, message.y, message.z) == (1.5, -2.0, 0.25)


def test_cli_python_sync_node_takes_repeated_inputs_and_rejects_one(tmp_path):
    env = os.environ.copy()
    env["CERULION_LOGIN_GATE"] = "off"
    _run(CLI, "workspace", "create", "ws", cwd=tmp_path, env=env)
    workspace = tmp_path / "ws"

    single = _run(
        CLI, "node", "create", "--lang", "python", "lonely",
        "-i", "std_msgs/Int32", "a",
        "--policy", "sync_window_ms=10",
        cwd=workspace, env=env, check=False,
    )
    assert single.returncode != 0
    assert (
        "a sync_window_ms Python node aligns two or more inputs: "
        "repeat `-i SCHEMA NAME` for each" in single.stderr
    )
    assert not (workspace / "nodes" / "lonely").exists()

    _run(
        CLI, "node", "create", "--lang", "python", "pair",
        "-i", "std_msgs/Int32", "a",
        "-i", "std_msgs/Int32", "b",
        "-o", "std_msgs/Int32", "x",
        "-o", "std_msgs/Int32", "y",
        "--policy", "sync_window_ms=10",
        cwd=workspace, env=env,
    )
    source = (workspace / "nodes" / "pair" / "node.py").read_text()
    for line in (
        "import cerulion\nfrom cerulion.msgs.std_msgs import Int32\n",
        "@cerulion.node(sync_window_ms=10)",
        "a = cerulion.input(Int32, trigger=True)",
        "b = cerulion.input(Int32, trigger=True)",
        "x = cerulion.output(Int32)",
        "y = cerulion.output(Int32)",
    ):
        assert line in source, source


def test_cli_python_node_builds_builtin_schema_without_workspace_schema(tmp_path, build_dir):
    env = _test_env(build_dir)
    _run(CLI, "workspace", "create", "ws", cwd=tmp_path, env=env)
    workspace = tmp_path / "ws"
    shutil.rmtree(workspace / "schemas")
    assert not (workspace / "schemas").exists()

    created = _run(
        CLI,
        "node",
        "new",
        "--lang",
        "python",
        "bare_echo",
        "-T",
        "geometry_msgs/Vector3",
        "inp",
        "-o",
        "geometry_msgs/Vector3",
        "out",
        cwd=workspace,
        env=env,
    )
    assert created.returncode == 0

    built = _node_build("bare_echo", cwd=workspace, env=env)
    assert built.returncode == 0, built.stderr
    lib_source = (workspace / "nodes" / "bare_echo" / "src" / "lib.rs").read_text()
    assert r'\"schema_hash\":15293913555552287199' in lib_source


def test_cli_one_msg_file_types_a_rust_and_a_python_port(tmp_path, build_dir):
    # One `.msg` file in the workspace store is the only definition of
    # `demo_pkg/Reading`: the Rust producer imports the type the message crate
    # generated from it, the Python node the class `cerulion.msgs` built from
    # it, and the graph carries frames between them.
    env = _test_env(build_dir)
    _run(CLI, "workspace", "create", "ws", cwd=tmp_path, env=env)
    workspace = tmp_path / "ws"
    store = workspace / "schemas" / "demo_pkg" / "msg"
    store.mkdir(parents=True)
    (store / "Reading.msg").write_text("float64 value\ngeometry_msgs/Point position\n")
    # YAML types the producer never uses still generate into its message
    # crate: a package-less one and a packaged one that embeds it.
    (workspace / "schemas" / "extra.yaml").write_text(
        'schemas:\n  Note:\n    fields:\n      "float64 level":\n'
        '  yam/Wrapper:\n    fields:\n      "Note inner":\n      "uint8 z":\n'
    )

    _run(
        CLI, "node", "new", "producer", "--policy", "period_ms=5",
        "-o", "demo_pkg/Reading", "cmd",
        cwd=workspace, env=env,
    )
    producer_lib = workspace / "nodes" / "producer" / "src" / "lib.rs"
    scaffold = producer_lib.read_text()
    assert "use native_ros2_messages::demo_pkg::Reading;" in scaffold, scaffold
    producer_lib.write_text(
        """\
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]

use cerulion_core::prelude::*;
use native_ros2_messages::demo_pkg::Reading;

#[cerulion_node(period_ms = 5)]
#[derive(Default)]
struct ProducerNode {
    #[output]
    cmd: Reading,
}

#[cerulion_node_impl]
impl ProducerNode {
    fn tick(&mut self) -> Result<(), NodeError> {
        self.cmd.value = 40.0;
        self.cmd.position.x = 2.0;
        Ok(())
    }
}
"""
    )

    # Create the Python relay before building `producer` so Cargo resolves one
    # unified feature graph for the workspace (`cerulion_core` + `cerulion_pynode`
    # + `native_ros2_messages`) matching the shared build dir, instead of
    # compiling the runtime closure twice under different feature sets.
    _run(
        CLI, "node", "new", "--lang", "python", "relay",
        "-T", "Reading", "inp", "-o", "demo_pkg/Reading", "out",
        cwd=workspace, env=env,
    )
    node_py = workspace / "nodes" / "relay" / "node.py"
    source = node_py.read_text()
    assert "from cerulion.msgs.demo_pkg import Reading\n" in source, source
    node_py.write_text(
        source.replace(
            "        # copy fields here, e.g. out.x = msg.x",
            "        assert isinstance(msg, Reading)\n"
            "        out.value = msg.value + 1.5\n"
            "        out.position.x = msg.position.x * 3",
        )
    )

    built = _node_build("producer", cwd=workspace, env=env, check=False)
    assert built.returncode == 0, built.stdout + built.stderr

    built = _node_build("relay", cwd=workspace, env=env, check=False)
    assert built.returncode == 0, built.stdout + built.stderr
    stub = workspace / ".cerulion" / "python" / "cerulion-stubs" / "msgs" / "demo_pkg.pyi"
    assert "class Reading(_Message):" in stub.read_text()
    assert (stub.parent.parent / "py.typed").read_text() == "partial\n"

    graph = workspace / "graphs"
    (graph / "relay.yaml").write_text(
        """\
prefix: relay
nodes:
  - id: producer
    type: producer
    outputs:
      - name: cmd
        schema: demo_pkg/Reading
  - id: relay
    type: relay
    inputs:
      - name: inp
        source: producer/cmd
    outputs:
      - name: out
        schema: demo_pkg/Reading
"""
    )
    run = subprocess.Popen(
        [CLI, "graph", "run", "relay", "--single-process", "--network", "off"],
        cwd=workspace,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        echo = ""
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and run.poll() is None and "value:" not in echo:
            echo_proc = subprocess.Popen(
                [CLI, "topic", "echo", "/relay/relay/out"],
                cwd=workspace,
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
            try:
                echo, _ = echo_proc.communicate(timeout=3)
            except subprocess.TimeoutExpired:
                echo_proc.send_signal(signal.SIGINT)
                echo, _ = echo_proc.communicate(timeout=10)
    finally:
        run.send_signal(signal.SIGINT)
        try:
            stdout, stderr = run.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            run.kill()
            stdout, stderr = run.communicate()
    assert "value: 41.5" in echo and "x: 6" in echo, echo + stdout + stderr
    assert run.returncode in (0, -signal.SIGINT), stderr

    # Delivery already proves the two hashes agree: the Python host refuses an
    # input frame whose hash differs from its class's (SchemaMismatch), so no
    # relayed value would reach the echo. The class also carries the hash its
    # node build baked.
    check = subprocess.run(
        [
            PYTHON,
            "-c",
            "from cerulion.msgs.demo_pkg import Reading; "
            "print(Reading.__cerulion_schema_hash__)",
        ],
        cwd=workspace,
        env=env,
        check=True,
        capture_output=True,
        text=True,
    )
    lib_source = (workspace / "nodes" / "relay" / "src" / "lib.rs").read_text()
    assert f'\\"schema_hash\\":{check.stdout.strip()}' in lib_source


def test_cli_python_node_modify_lint_policies_and_state(tmp_path, build_dir):
    env = _test_env(build_dir)
    _run(CLI, "workspace", "create", "ws", cwd=tmp_path, env=env)
    workspace = tmp_path / "ws"

    bad_root_env = dict(env, CERULION_SOURCE_ROOT=str(tmp_path / "no-such-checkout"))
    bad_root = _run(
        CLI,
        "node",
        "create",
        "--lang",
        "python",
        "bad_root",
        "-o",
        "std_msgs/Int32",
        "out",
        "--policy",
        "period_ms=10",
        cwd=workspace,
        env=bad_root_env,
        check=False,
    )
    assert bad_root.returncode != 0
    assert "CERULION_SOURCE_ROOT" in bad_root.stderr
    assert not (workspace / "nodes" / "bad_root").exists()

    repo_root = Path(__file__).resolve().parents[3]
    good_root_env = dict(env, CERULION_SOURCE_ROOT=str(repo_root))
    created_sync = _run(
        CLI,
        "node",
        "create",
        "--lang",
        "python",
        "sync_pair",
        "-i",
        "std_msgs/Int32",
        "a",
        "-i",
        "std_msgs/Int32",
        "b",
        "--policy",
        "unbounded_sync",
        cwd=workspace,
        env=good_root_env,
    )
    assert "#[input(trigger)]" not in created_sync.stderr
    sync_source = (workspace / "nodes" / "sync_pair" / "node.py").read_text()
    assert "@cerulion.node(unbounded_sync=True)" in sync_source
    assert "a = cerulion.input(Int32, trigger=True)" in sync_source
    assert "b = cerulion.input(Int32, trigger=True)" in sync_source

    _run(CLI, "node", "modify", "sync_pair", "--no-trigger", cwd=workspace, env=env)
    cleared_sync = (workspace / "nodes" / "sync_pair" / "node.py").read_text()
    assert "@cerulion.node(period_ms=100)" in cleared_sync
    assert "trigger=True" not in cleared_sync

    _run(
        CLI,
        "node",
        "create",
        "--lang",
        "python",
        "ext_drv",
        "-o",
        "std_msgs/Int32",
        "out",
        "--policy",
        "external",
        cwd=workspace,
        env=env,
    )
    ext_source = (workspace / "nodes" / "ext_drv" / "node.py").read_text()
    assert "@cerulion.node(external=True)" in ext_source
    assert "def external_source(self):" in ext_source

    _run(
        CLI,
        "node",
        "create",
        "--lang",
        "python",
        "stateful_cli",
        "-i",
        "std_msgs/Int32",
        "inp",
        "-o",
        "std_msgs/Int32",
        "out",
        "--policy",
        "period_ms=50",
        cwd=workspace,
        env=env,
    )
    node_py = workspace / "nodes" / "stateful_cli" / "node.py"
    original = "# preserve this header comment\n" + node_py.read_text()
    node_py.write_text(original)

    _run(
        CLI,
        "node",
        "modify",
        "stateful_cli",
        "-T",
        "std_msgs/Int32",
        "cmd",
        "-i",
        "std_msgs/Int32",
        "aux",
        "-o",
        "std_msgs/Int32",
        "dbg",
        cwd=workspace,
        env=env,
    )
    modified = node_py.read_text()
    assert modified.startswith("# preserve this header comment\n")
    assert '@cerulion.node(trigger="cmd")' in modified
    assert "cmd = cerulion.input(Int32, trigger=True)" in modified
    assert "aux = cerulion.input(Int32)" in modified
    assert "dbg = cerulion.output(Int32)" in modified

    dup = _run(
        CLI,
        "node",
        "modify",
        "stateful_cli",
        "-i",
        "std_msgs/Int32",
        "aux",
        "-o",
        "std_msgs/Int32",
        "extra",
        cwd=workspace,
        env=env,
        check=False,
    )
    assert dup.returncode != 0
    assert "aux" in dup.stderr
    assert node_py.read_text() == modified

    sentinel = workspace / "nodes" / "stateful_cli" / "imported.sentinel"
    node_py.write_text(
        "import pathlib\n"
        "import time\n"
        "import cerulion\n"
        "from cerulion.msgs.std_msgs import Int32\n"
        f"pathlib.Path({str(sentinel)!r}).write_text('ran')\n"
        "\n"
        '@cerulion.node(trigger="cmd")\n'
        "class Node:\n"
        "    inp = cerulion.input(Int32)\n"
        "    cmd = cerulion.input(Int32, trigger=True)\n"
        "    aux = cerulion.input(Int32)\n"
        "    out = cerulion.output(Int32)\n"
        "    dbg = cerulion.output(Int32)\n"
        "    total = cerulion.state('u32', default=7)\n"
        "\n"
        "    def tick(self):\n"
        "        _ = time.time_ns()\n"
    )
    lint_denied = _run(
        CLI,
        "node",
        "build",
        "stateful_cli",
        cwd=workspace,
        env=env,
        check=False,
    )
    assert lint_denied.returncode != 0
    assert "DENY" in lint_denied.stderr and "time.time_ns" in lint_denied.stderr
    assert not sentinel.exists(), "AST lint must reject before importing node.py"

    node_py.write_text(
        "# preserve this header comment\n"
        "import cerulion\n"
        "from cerulion.msgs.std_msgs import Int32\n"
        "\n"
        '@cerulion.node(trigger="cmd")\n'
        "class Node:\n"
        "    inp = cerulion.input(Int32)\n"
        "    cmd = cerulion.input(Int32, trigger=True)\n"
        "    aux = cerulion.input(Int32)\n"
        "    out = cerulion.output(Int32)\n"
        "    dbg = cerulion.output(Int32)\n"
        '    total = cerulion.state("u32", default=7)\n'
        "\n"
        "    def tick(self):\n"
        "        self.total += 1\n"
        "        self.out.data = self.total\n"
    )
    built = _node_build("stateful_cli", cwd=workspace, env=env)
    assert built.returncode == 0, built.stderr
    lib_source = (workspace / "nodes" / "stateful_cli" / "src" / "lib.rs").read_text()
    assert "static HOST_SPEC: &[u8] =" in lib_source
    assert r'\"name\":\"total\"' in lib_source
    assert "host_spec: HOST_SPEC" in lib_source

    info = _run(CLI, "node", "info", "stateful_cli", cwd=workspace, env=env)
    assert "Policy: trigger:cmd\n" in info.stdout
    assert "  aux (std_msgs/Int32)\n" in info.stdout
    assert "  dbg (std_msgs/Int32)\n" in info.stdout
