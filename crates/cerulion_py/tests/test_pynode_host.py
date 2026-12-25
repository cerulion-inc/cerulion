import ctypes
import json
import os
import select
import struct
import subprocess
import sys
import sysconfig
import time

import pytest

DYLIB = ".dylib" if sys.platform == "darwin" else ".so"


FIXTURE = os.environ.get("CERULION_PY_FIXTURE")
_DEFAULT_PYNODE_DIR = os.path.join(os.path.dirname(__file__), "..", "target")
_LEGACY_PYNODE_DIR = os.path.join(_DEFAULT_PYNODE_DIR, "pynodes")
PYNODE_DIR = os.environ.get("CERULION_PYNODE_DIR") or (
    _DEFAULT_PYNODE_DIR
    if os.path.isfile(os.path.join(_DEFAULT_PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB))
    else (_LEGACY_PYNODE_DIR if os.path.isdir(_LEGACY_PYNODE_DIR) else None)
)


pytestmark = pytest.mark.skipif(
    not FIXTURE or not PYNODE_DIR,
    reason="set CERULION_PY_FIXTURE and build the fixtures/pynodes crates into "
    "target/pynodes (or set CERULION_PYNODE_DIR) to run embedded pynode fixtures",
)


def test_host_pynode_harness_is_deterministic():
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    env = _node_env("counter")
    first = subprocess.run(
        [FIXTURE, "host-pynode", counter, "2"],
        check=True,
        capture_output=True,
        text=True,
        env=env,
    )
    second = subprocess.run(
        [FIXTURE, "host-pynode", counter, "2"],
        check=True,
        capture_output=True,
        text=True,
        env=env,
    )
    first_ticks = [line for line in first.stdout.splitlines() if line.startswith("tick=")]
    second_ticks = [line for line in second.stdout.splitlines() if line.startswith("tick=")]
    assert first_ticks == second_ticks == [
        "tick=0 code=0 out=0100000000000000",
        "tick=1 code=0 out=0300000000000000",
    ]


def test_host_pynode_continues_a_restored_output_sequence():
    # A restored replay seeds each output publisher; the Python node's first
    # frame must carry the seed, the next seed + 1, exactly as a Rust node's.
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", counter, "2", "--seed", "41"],
        check=True,
        capture_output=True,
        text=True,
        env=_node_env("counter"),
    )
    assert [line for line in result.stdout.splitlines() if line.startswith("tick=")] == [
        "tick=0 code=0 out=0100000000000000 seq=41",
        "tick=1 code=0 out=0300000000000000 seq=42",
    ]


@pytest.mark.parametrize(
    "extra, message",
    [
        (["--also"], "--also requires a node path"),
        (["--seed"], "--seed requires a sequence number"),
        (["--seed", "-1"], "--seed:"),
        (["--bogus"], "unknown host-pynode option '--bogus'"),
    ],
)
def test_host_pynode_refuses_malformed_options(extra, message):
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", counter, "1", *extra],
        capture_output=True,
        text=True,
        env=_node_env("counter"),
    )
    assert result.returncode != 0
    assert message in result.stderr
    assert "node_info=" not in result.stdout


def test_host_pynode_loans_builtin_output_without_workspace_schemas():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_builtin" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", path, "1"],
        check=True,
        capture_output=True,
        text=True,
        env=_node_env("builtin"),
    )
    lines = result.stdout.splitlines()
    assert json.loads(lines[0].removeprefix("node_info=")) == {
        "inputs": [],
        "outputs": [{"name": "out", "schema_hash": 15293913555552287199,
                     "max_slice_len_default": 64, "promise_within_ms": None,
                     "wire_fixed_size": 24}],
        "policy": {"period_ms": 1},
    }
    assert lines[1:] == [
        "tick=0 code=0 out=000000000000f83f00000000000000c0000000000000d03f",
        "shutdown code=0",
    ]


def _node_env(name):
    env = os.environ.copy()
    env["CERULION_WORKSPACE"] = os.path.join(
        os.path.dirname(__file__), "..", "fixtures", "pynodes", name
    )
    env["CERULION_PY_PATH"] = os.pathsep.join(
        [sysconfig.get_path("purelib")]
    )
    libdir = sysconfig.get_config_var("LIBDIR")
    if libdir:
        var = "DYLD_LIBRARY_PATH" if sys.platform == "darwin" else "LD_LIBRARY_PATH"
        env[var] = os.pathsep.join(value for value in (libdir, env.get(var)) if value)
    return env


def _run(name, case, ticks=1):
    path = os.path.join(PYNODE_DIR, "release", f"libcerulion_pynode_{name}{DYLIB}")
    env = _node_env(name)
    env["CERULION_PYNODE_CASE"] = case
    env.pop("CERULION_PYNODE_ABSENT_KEY", None)
    return subprocess.run(
        [FIXTURE, "host-pynode", path, str(ticks)],
        capture_output=True,
        text=True,
        env=env,
    )


def test_tick_exception_reports_traceback():
    result = _run("errors", "tick_exception")
    assert result.returncode == 0
    assert "tick=0 code=1 err=" in result.stdout
    assert "RuntimeError: fixture tick failure" in result.stdout
    assert "Traceback" in result.stdout


def test_loan_rejects_non_integer_variable_lengths():
    result = _run("errors", "loan_length_type")
    assert result.returncode == 0, result.stderr
    assert "tick=0 code=0" in result.stdout


def test_env_returns_none_for_an_absent_key_without_default():
    result = _run("errors", "env_lookup")
    assert result.returncode == 0, result.stderr
    assert "tick=0 code=0" in result.stdout


def test_import_failure_is_an_init_error():
    result = _run("errors", "import_error")
    assert result.returncode != 0
    assert "init failed: " in result.stderr
    assert "ImportError: fixture import failure" in result.stderr


def test_missing_tick_is_a_decorator_error():
    result = _run("errors", "missing_tick")
    assert result.returncode != 0
    assert "init failed: " in result.stderr
    assert "TypeError" in result.stderr


def test_retained_input_view_is_rejected_and_next_tick_survives():
    result = _run("errors", "retain_view", ticks=2)
    assert result.returncode == 0
    lines = [line for line in result.stdout.splitlines() if line.startswith("tick=")]
    assert lines[0].startswith(
        "tick=0 code=1 err=retained view of input 'inp' escaped tick()"
    )
    assert lines[1].startswith("tick=1 code=1 err=")


def test_retained_loan_export_is_rejected():
    result = _run("errors", "retain_loan", ticks=2)
    assert result.returncode == 0
    assert "tick=0 code=1 err=output loan 'out' retained" in result.stdout
    assert "tick=1 code=0 out=01000000" in result.stdout


def test_retained_tick_is_inert_after_tick_end():
    result = _run("errors", "retained_tick", ticks=2)
    assert result.returncode == 0
    assert "tick=1 code=1 err=" in result.stdout
    assert "tick is no longer active" in result.stdout


def test_retained_tick_loan_is_inert_after_failed_tick():
    result = _run("errors", "retained_tick_loan_after_error", ticks=3)
    assert result.returncode == 0
    assert "tick=1 code=1 err=" in result.stdout
    assert "fixture retained tick loan failure" in result.stdout
    assert "tick=2 code=1 err=" in result.stdout
    assert "tick is no longer active" in result.stdout


def test_retained_input_after_failed_tick_pins_view():
    result = _run("errors", "retain_then_raise")
    assert result.returncode == 0
    assert "RuntimeError: fixture retained input then raised" in result.stdout
    assert "input view retained across a failed tick" in result.stdout


def test_retaining_second_output_publishes_nothing():
    result = _run("errors", "retain_second_output")
    assert result.returncode == 0
    assert "output loan 'out2' retained" in result.stdout
    assert "out_frames=0" in result.stdout


def test_wrong_metadata_is_rejected_at_init():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_wrongmeta" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", path, "1"],
        capture_output=True,
        text=True,
        env=_node_env("wrongmeta"),
    )
    assert result.returncode != 0
    assert (
        "node metadata is stale for output 'out': INFO schema_hash "
        "5093796653891464802, declaration 5093796653891464803; run `cerulion node build`"
        in result.stderr
    )


def test_two_node_types_share_one_process():
    # Both fixtures import a sibling `helpers.py` of their own inside tick();
    # the doubler's lines below are its own helper's arithmetic, so a host that
    # served the counter's cached `helpers` to the doubler would print 1 and 3.
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_shared_counter" + DYLIB)
    doubler = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_shared_doubler" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", counter, "2", "--also", doubler],
        check=True,
        capture_output=True,
        text=True,
        env=_shared_node_env(),
    )
    ticks = [line for line in result.stdout.splitlines() if line.startswith("tick=")]
    assert ticks == [
        "tick=0 code=0 out=0100000000000000",
        "tick=1 code=0 out=0300000000000000",
        "tick=0 code=0 out=00000000",
        "tick=1 code=0 out=02000000",
    ]


def test_host_pynode_ticks_on_a_thread_other_than_the_initializing_one():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    env = _node_env("counter")
    env["CERULION_PYNODE_TICK_THREAD"] = "1"
    result = subprocess.run(
        [FIXTURE, "host-pynode", path, "2"],
        check=True,
        capture_output=True,
        text=True,
        env=env,
        timeout=60,
    )
    assert [line for line in result.stdout.splitlines() if line.startswith("tick=")] == [
        "tick=0 code=0 out=0100000000000000",
        "tick=1 code=0 out=0300000000000000",
    ]


def test_node_context_is_usable_from_a_tick_on_another_thread():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_errors" + DYLIB)
    env = _node_env("errors")
    env["CERULION_PYNODE_CASE"] = "ctx_in_tick"
    env["CERULION_PYNODE_TICK_THREAD"] = "1"
    result = subprocess.run(
        [FIXTURE, "host-pynode", path, "2"],
        capture_output=True,
        text=True,
        env=env,
        timeout=60,
    )
    assert result.returncode == 0, result.stderr
    ticks = [line for line in result.stdout.splitlines() if line.startswith("tick=")]
    assert [line.split(" out=")[0] for line in ticks] == ["tick=0 code=0", "tick=1 code=0"]


def test_extra_thread_warning_is_latched():
    result = _run("errors", "spawn_thread", ticks=3)
    assert result.returncode == 0
    assert result.stderr.count("additional threads") == 1


def test_stable_python_adapter_delivers_oracle_frames_and_host_sequences():
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    expected = [
        "tick=0 code=0 out=0100000000000000 seq=41",
        "tick=1 code=0 out=0300000000000000 seq=42",
        "tick=2 code=0 out=0500000000000000 seq=43",
    ]
    for _ in range(2):
        result = subprocess.run([FIXTURE, "host-pynode", counter, "3", "--seed", "41"],
                                capture_output=True, text=True, check=True, env=_node_env("counter"))
        metadata = _bootstrap_metadata("counter")
        assert metadata["inputs"][0]["schema_hash"] == 15583965953746584896
        assert metadata["inputs"][0]["wire_fixed_size"] == 8
        assert metadata["inputs"][0]["variable_count"] == 0
        assert metadata["inputs"][0]["alignment"] == 8
        assert [line for line in result.stdout.splitlines() if line.startswith("tick=")] == expected


class _Status(ctypes.Structure):
    _fields_ = [("error", ctypes.c_uint64), ("code", ctypes.c_uint32), ("kind", ctypes.c_uint32)]


class _TableHeader(ctypes.Structure):
    _fields_ = [("layout_id", ctypes.c_uint64), ("size_bytes", ctypes.c_uint32), ("major", ctypes.c_uint32)]


class _Bytes(ctypes.Structure):
    _fields_ = [("ptr", ctypes.c_void_p), ("len", ctypes.c_uint64)]


class _NodeApi(ctypes.Structure):
    _fields_ = [("header", _TableHeader), ("metadata", _Bytes),
                ("required", ctypes.c_uint64), ("capabilities", ctypes.c_uint64)] + [
                    (name, ctypes.c_void_p) for name in
                    ("create", "tick", "shutdown", "destroy", "copy_error", "query_extension", "state", "external")]


def _bootstrap_metadata(name, env=None):
    # A fresh process resolves workspace schemas before the metadata OnceLock
    # is initialized; the in-process ctypes tests deliberately have no workspace.
    path = os.path.join(PYNODE_DIR, "release", f"libcerulion_pynode_{name}{DYLIB}")
    script = """
import ctypes, runpy, sys
namespace = runpy.run_path(sys.argv[1])
library = ctypes.CDLL(sys.argv[2])
library.cerulion_node_api_v1.restype = ctypes.POINTER(namespace["_NodeApi"])
api = library.cerulion_node_api_v1().contents
assert api.header.major == 1
assert api.header.size_bytes == ctypes.sizeof(namespace["_NodeApi"])
print(ctypes.string_at(api.metadata.ptr, api.metadata.len).decode())
"""
    result = subprocess.run([sys.executable, "-c", script, __file__, path],
                            check=True, capture_output=True, text=True,
                            env=env or _node_env(name), timeout=60)
    return json.loads(result.stdout)


def _shared_node_env():
    env = _node_env("shared")
    for name, schema_hash, fixed_size in (
        ("shared_counter", 15583965953746584896, 8),
        ("shared_doubler", 9549963880961276720, 4),
        ("shared_errors", 9549963880961276720, 4),
    ):
        metadata = _bootstrap_metadata(name, env)
        for direction in ("inputs", "outputs"):
            for port in metadata[direction]:
                assert (port["schema_hash"], port["wire_fixed_size"],
                        port["variable_count"], port["alignment"]) == (
                            schema_hash, fixed_size, 0, 8
                        ), (name, direction, port)
    return env


def test_python_maintenance_exports_are_absent():
    library = _counter_library()
    for name in ("pump_history", "set_snapshot_inputs", "snapshot_inputs",
                 "drain_trigger_input", "refill_trigger_input", "sync_head_op"):
        assert not hasattr(library, f"cerulion_node_{name}")


def test_stable_python_bootstrap_refuses_null_host_and_stale_handles():
    library = _counter_library()
    library.cerulion_node_api_v1_stabbied_v3_report.restype = ctypes.c_void_p
    assert library.cerulion_node_api_v1_stabbied_v3_report()
    assert library.cerulion_node_api_v1_stabbied_v3
    library.cerulion_node_api_v1.restype = ctypes.POINTER(_NodeApi)
    pointer = library.cerulion_node_api_v1()
    assert pointer
    api = pointer.contents
    assert api.header.major == 1
    assert api.header.size_bytes == ctypes.sizeof(_NodeApi)
    assert api.header.layout_id != 0
    assert api.capabilities == 1
    assert api.required == 0
    assert api.state is not None and api.external is None
    raw_metadata = ctypes.string_at(api.metadata.ptr, api.metadata.len)
    assert b"\0" not in raw_metadata
    metadata = json.loads(raw_metadata)
    assert metadata["retain_process"] is True
    assert metadata["inline_safe"] is True
    assert [port["accumulate_cap"] for port in metadata["inputs"]] == [None]
    create = ctypes.CFUNCTYPE(_Status, ctypes.c_void_p, ctypes.c_uint64, _Bytes,
                              ctypes.POINTER(ctypes.c_uint64))(api.create)
    handle = ctypes.c_uint64(999)
    assert create(None, 1, _Bytes(None, 0), ctypes.byref(handle)).code == 5
    assert handle.value == 0
    for name in ("tick", "shutdown", "destroy"):
        operation = ctypes.CFUNCTYPE(_Status, ctypes.c_uint64)(getattr(api, name))
        assert operation(0).code == operation(999).code == 4


def _counter_library():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    library = ctypes.CDLL(path)
    library.cerulion_node_init.argtypes = [ctypes.c_void_p]
    library.cerulion_node_init.restype = ctypes.c_uint64
    for name in ("cerulion_node_tick", "cerulion_node_shutdown"):
        function = getattr(library, name)
        function.argtypes = [ctypes.c_uint64]
        function.restype = ctypes.c_int
    library.cerulion_take_last_error.restype = ctypes.c_void_p
    library.cerulion_free_error.argtypes = [ctypes.c_void_p]
    return library


def _last_error(library):
    pointer = library.cerulion_take_last_error()
    assert pointer
    try:
        return ctypes.string_at(pointer).decode()
    finally:
        library.cerulion_free_error(pointer)


def test_counter_abi_error_arms_report_stable_codes_and_errors():
    library = _counter_library()
    assert library.cerulion_node_tick(999) == 4
    assert _last_error(library).startswith("handle 999 not found")
    assert library.cerulion_node_init(None) == 0
    assert _last_error(library).startswith("cerulion_node_init: NodeContext pointer was null")
    assert library.cerulion_node_shutdown(999) == 4
    assert _last_error(library).startswith("handle 999 not found")


def test_shutdown_exception_reports_error_code():
    result = _run("errors", "shutdown_exception")
    assert result.returncode != 0
    assert "shutdown code=1 err=" in result.stdout
    assert "RuntimeError: fixture shutdown failure" in result.stdout


def test_interleaved_node_types_each_import_their_own_helpers():
    # Ticks alternate between the two node types, as a single-process graph
    # schedules them, and each tick imports `helpers` afresh: the counter's
    # tick after the doubler's must still get the counter's helper (2n+1), the
    # doubler's after the counter's its own (2n).
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_shared_counter" + DYLIB)
    doubler = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_shared_doubler" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", counter, "2", "--also", doubler, "--interleave"],
        check=True,
        capture_output=True,
        text=True,
        env=_shared_node_env(),
    )
    assert [line for line in result.stdout.splitlines() if line.startswith("tick=")] == [
        "tick=0 code=0 out=0100000000000000",
        "tick=0 code=0 out=00000000",
        "tick=1 code=0 out=0300000000000000",
        "tick=1 code=0 out=02000000",
    ]


def test_shutdown_runs_with_the_node_types_own_helpers():
    # Shutdown comes after every node has ticked, so the node type that ticked
    # last is the one whose helpers are in `sys.modules`. Each fixture's
    # `shutdown()` imports `helpers` and raises unless it is the very module
    # object its ticks used: the other type's helper, or a fresh copy of its
    # own without its state, fails the run. Interleaved, the doubler ticks
    # last and the counter shuts down first. The harness prints one
    # `shutdown` line per node, so two `code=0` lines prove both hooks ran
    # and returned.
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_shared_counter" + DYLIB)
    doubler = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_shared_doubler" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", counter, "2", "--also", doubler, "--interleave"],
        capture_output=True,
        text=True,
        env=_shared_node_env(),
    )
    assert result.returncode == 0, result.stdout + result.stderr
    lines = result.stdout.splitlines()
    assert [line for line in lines if line.startswith("shutdown ")] == [
        "shutdown code=0",
        "shutdown code=0",
    ], result.stdout
    assert [line for line in lines if line.startswith("tick=")] == [
        "tick=0 code=0 out=0100000000000000",
        "tick=0 code=0 out=00000000",
        "tick=1 code=0 out=0300000000000000",
        "tick=1 code=0 out=02000000",
    ]


def test_variable_length_output_is_written_through_element_counts():
    # `self.loan("out", name=5, samples=3)` reserves five characters and three
    # doubles. Hand-written oracle for the `Samples` body: two offset-table
    # entries (offset, length) at 0..16, "laser" at 16 padded to the 8-byte
    # boundary, then 1.5, -2.0 and 0.25 as little-endian doubles at 24..48.
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_varlen" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", path, "1"],
        check=True,
        capture_output=True,
        text=True,
        env=_node_env("varlen"),
    )
    lines = result.stdout.splitlines()
    assert '"schema_hash":3245531966109359144' in lines[0]
    assert lines[1:] == [
        "tick=0 code=0 out="
        "1000000005000000"
        "1800000018000000"
        "6c61736572000000"
        "000000000000f83f"
        "00000000000000c0"
        "000000000000d03f",
        "shutdown code=0",
    ]


def test_host_snapshots_hold_the_last_input_on_quiet_ticks():
    # The scheduler freezes a periodic node's inputs at every step boundary
    # through host-owned snapshots; with one input frame and three ticks the
    # node reads that frame on every tick. Without the freeze (the control
    # run) the quiet ticks read None and publish nothing.
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    env = _node_env("counter")
    held = subprocess.run(
        [FIXTURE, "host-pynode", counter, "3", "--snapshot", "--input-ticks", "1"],
        check=True,
        capture_output=True,
        text=True,
        env=env,
    )
    assert [line for line in held.stdout.splitlines() if line.startswith("tick=")] == [
        "tick=0 code=0 out=0100000000000000",
        "tick=1 code=0 out=0100000000000000",
        "tick=2 code=0 out=0100000000000000",
    ]
    live = subprocess.run(
        [FIXTURE, "host-pynode", counter, "3", "--input-ticks", "1"],
        check=True,
        capture_output=True,
        text=True,
        env=env,
    )
    assert [line for line in live.stdout.splitlines() if line.startswith("tick=")] == [
        "tick=0 code=0 out=0100000000000000",
        "tick=1 code=0 out=",
        "tick=2 code=0 out=",
    ]


def test_host_sync_heads_fill_and_probe_each_input():
    # Host-owned trigger drain and Sync head operations inspect each port:
    # a boundary fill on a tick with a new frame answers Head and the
    # tick reads that frame; a quiet tick answers Nothing and reads nothing.
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", counter, "2", "--sync-probe", "--input-ticks", "1"],
        check=True,
        capture_output=True,
        text=True,
        env=_node_env("counter"),
    )
    assert result.stdout.splitlines()[1:] == [
        "sync_head_ops=true unified_drain=true",
        "sync=inp fill=Head probe=Nothing",
        "tick=0 code=0 out=0100000000000000",
        "sync=inp fill=Nothing probe=Nothing",
        "tick=1 code=0 out=",
        "shutdown code=0",
    ]


def test_two_instances_of_one_node_type_share_its_helpers():
    # The counter imports `helpers` in init() and keeps it; its ticks and its
    # shutdown raise unless the import returns that very module. A second
    # instance of the same type (the same cdylib loaded for a second node)
    # must not evict the first instance's helpers as a rebuilt node would:
    # both instances run on the one module the running type already uses.
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    result = subprocess.run(
        [FIXTURE, "host-pynode", counter, "2", "--also", counter, "--interleave"],
        capture_output=True,
        text=True,
        env=_node_env("counter"),
    )
    assert result.returncode == 0, result.stdout + result.stderr
    lines = result.stdout.splitlines()
    ticks = [line for line in lines if line.startswith("tick=")]
    # Every tick ran on the shared helpers (a reloaded one raises, code=1).
    # Both instances share the harness topics, so only the first tick's
    # value is pinned: later ticks read whichever instance's feed won.
    assert len(ticks) == 4 and all(" code=0 " in line for line in ticks), result.stdout
    assert ticks[:2] == ["tick=0 code=0 out=0100000000000000"] * 2, result.stdout
    assert [line for line in lines if line.startswith("shutdown ")] == [
        "shutdown code=0",
        "shutdown code=0",
    ], result.stdout


def test_a_cached_foreign_module_does_not_shadow_a_node_types_sibling(tmp_path):
    # The errors fixture ships no helpers.py: with CERULION_PY_PATH pointing at
    # a directory that has one, its init() caches a FOREIGN `helpers` in
    # `sys.modules`, which the import system consults before any finder. The
    # counter, loaded next, ships its own helpers.py (2n+1): served the cached
    # foreign module it would publish 1000n. Interleaved, the errors node then
    # gets its foreign module back on every one of its ticks.
    foreign = tmp_path / "foreign"
    foreign.mkdir()
    (foreign / "helpers.py").write_text("def transform(value):\n    return value * 1000\n")
    errors = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_shared_errors" + DYLIB)
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_shared_counter" + DYLIB)
    env = _shared_node_env()
    env["CERULION_PYNODE_CASE"] = "import_foreign_helpers"
    env["CERULION_PY_PATH"] = os.pathsep.join([str(foreign), env["CERULION_PY_PATH"]])
    result = subprocess.run(
        [FIXTURE, "host-pynode", errors, "2", "--also", counter, "--interleave"],
        capture_output=True,
        text=True,
        env=env,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    lines = result.stdout.splitlines()
    ticks = [line for line in lines if line.startswith("tick=")]
    assert len(ticks) == 4 and all(" code=0 " in line for line in ticks), result.stdout
    assert ticks[1] == "tick=0 code=0 out=0100000000000000", result.stdout
    assert ticks[3] == "tick=1 code=0 out=0300000000000000", result.stdout
    assert [line for line in lines if line.startswith("shutdown ")] == [
        "shutdown code=0",
        "shutdown code=0",
    ], result.stdout


def test_failed_init_invalidates_a_retained_context():
    # The first load keeps its context handle and fails init; the second load
    # calls through that handle and must get "no longer alive", then run.
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_errors" + DYLIB)
    env = _node_env("errors")
    env["CERULION_PYNODE_CASE"] = "leak_ctx_then_fail"
    result = subprocess.run(
        [FIXTURE, "host-pynode", path, "1", "--also", path],
        capture_output=True,
        text=True,
        env=env,
    )
    assert result.returncode != 0
    # One init failed (the loader's wrapper repeats the phrase inside the
    # message, so count report lines, not occurrences): the first load's.
    failures = [line for line in result.stderr.splitlines() if line.startswith("init failed: ")]
    assert len(failures) == 1, result.stderr
    assert "RuntimeError: fixture init failure" in result.stderr
    assert "stale context answered" not in result.stderr
    assert "tick=0 code=0 out=00000000" in result.stdout, result.stdout


def test_escaped_python_memoryview_survives_destroy_and_never_reuses_its_lease():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_errors" + DYLIB)
    env = _node_env("errors")
    env["CERULION_PYNODE_CASE"] = "retain_after_destroy"
    result = subprocess.run([FIXTURE, "host-pynode-pinned", path],
                            capture_output=True, text=True,
                            env=env, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "pinned after_destroy=1 outstanding=1 refused=9" in result.stdout
    assert "pinned after_unload=1 bytes=d4c3b2a1 outstanding=1" in result.stdout


def test_python_node_error_reason_crosses_the_stable_slot_exactly():
    result = _run("errors", "retain_loan", ticks=1)
    assert result.returncode == 0, result.stderr
    assert [line for line in result.stdout.splitlines() if line.startswith("tick=")] == [
        "tick=0 code=1 err=output loan 'out' retained a buffer export at tick end out_frames=0"
    ]


def test_baked_node_directory_finds_workspace_schemas_without_the_variable():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_errors" + DYLIB)
    env = _node_env("errors")
    env.pop("CERULION_WORKSPACE", None)
    env["CERULION_PYNODE_CASE"] = "workspace_fallback"
    for _ in range(2):
        result = subprocess.run([FIXTURE, "host-pynode", path, "2"],
                                capture_output=True, text=True, env=env, timeout=60)
        assert result.returncode == 0, result.stdout + result.stderr
        assert [line for line in result.stdout.splitlines() if line.startswith("tick=")] == [
            "tick=0 code=0 out=00000000", "tick=1 code=0 out=01000000"
        ]
        assert "panicked" not in result.stderr


def test_stale_metadata_uses_the_init_diagnostic_without_a_bootstrap_panic():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_wrongmeta" + DYLIB)
    result = subprocess.run([FIXTURE, "host-pynode", path, "1"],
                            capture_output=True, text=True, env=_node_env("wrongmeta"), timeout=60)
    assert result.returncode != 0
    assert ("node metadata is stale for output 'out': INFO schema_hash "
            "5093796653891464802, declaration 5093796653891464803; run `cerulion node build`"
            in result.stderr)
    assert "panicked" not in result.stderr


def test_unwired_python_outputs_allow_init_and_two_graph_ticks():
    path = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_errors" + DYLIB)
    env = _node_env("errors")
    env["CERULION_PYNODE_CASE"] = "unwired_output"
    result = subprocess.run([FIXTURE, "host-pynode", path, "2", "--unwired-outputs"],
                            capture_output=True, text=True, env=env, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "unwired publisher_none=1" in result.stdout
    assert [line for line in result.stdout.splitlines() if line.startswith("tick=")] == [
        "tick=0 code=0 out=", "tick=1 code=0 out="
    ]
    assert "shutdown code=0" in result.stdout


PARITY = os.path.join(os.path.dirname(__file__), "..", "fixtures", "pynodes", "parity")
SAMPLE_HASH = 2394649507090274483


def _parity_env(case=None):
    env = _node_env("parity")
    env.pop("CERULION_PYNODE_CASE", None)
    if case is not None:
        env["CERULION_PYNODE_CASE"] = case
    return env


def _parity_path(name):
    return os.path.join(PYNODE_DIR, "release", f"libcerulion_pynode_parity_{name}{DYLIB}")


def _run_core(*options, ticks=1, case=None):
    return subprocess.run(
        [FIXTURE, "host-pynode", _parity_path("core"), str(ticks), *options],
        capture_output=True,
        text=True,
        env=_parity_env(case),
        timeout=60,
    )


def _decode(schema, body_hex):
    """A message body as the harness prints it, read field by field through
    the parity workspace's layout: the fixed section, then each variable
    field through its (offset, length) entry after it."""
    import numpy as np

    import cerulion

    body = bytes.fromhex(body_hex)
    layout = cerulion.SchemaSet.from_workspace(PARITY).layout(schema)
    record = np.frombuffer(body, dtype=layout.dtype, count=1)[0]
    values = {name: record[name].item() for name in layout.dtype.names}
    for index, field in enumerate(layout.variable_fields):
        offset, length = struct.unpack_from("<II", body, layout.fixed_size + 8 * index)
        values[field.name] = body[offset : offset + length].decode()
    return values


def _core_echo(result):
    assert result.returncode == 0, result.stdout + result.stderr
    ticks = [line for line in result.stdout.splitlines() if line.startswith("tick=")]
    assert ticks and all(" code=0 out=" in line for line in ticks), result.stdout
    return [_decode("CoreEcho", line.split(" out=")[1]) for line in ticks]


def _params_of(echo):
    return {key: echo[key] for key in (
        "count", "count_at_construction", "gain", "ratio_read", "offset", "enabled", "frozen", "label"
    )}


def test_params_run_with_their_declared_defaults():
    [echo] = _core_echo(_run_core())
    # 0.1 as the f32 a Rust `#[param] ratio: f32` field holds.
    assert _params_of(echo) == {
        "count": 50, "count_at_construction": 50, "gain": 1.5,
        "ratio_read": 0.10000000149011612, "offset": -3, "enabled": True,
        "frozen": 1, "label": "left",
    }


def test_host_params_override_the_defaults_before_any_user_code_runs():
    params = '{"count": 7, "gain": 2.5, "ratio": 0.5, "offset": 100, "enabled": false, "label": "right"}'
    [echo] = _core_echo(_run_core("--params", params))
    assert _params_of(echo) == {
        "count": 7, "count_at_construction": 7, "gain": 2.5, "ratio_read": 0.5,
        "offset": 100, "enabled": False, "frozen": 1, "label": "right",
    }


@pytest.mark.parametrize(
    ("params", "message"),
    [
        ('{"count": 2000}', "node 'Python node': param 'count' = 2000 is outside [1, 1000]"),
        ('{"count": 0}', "node 'Python node': param 'count' = 0 is outside [1, 1000]"),
        ('{"offset": 200}', "node 'Python node': param 'offset' expects i8, got integer 200; the value does not fit i8"),
        ('{"gain": 2}', "node 'Python node': param 'gain' expects f64, got integer 2; a float param takes a float value, for example 2.0"),
        ('{"enabled": 1}', "node 'Python node': param 'enabled' expects bool, got integer 1"),
        ('{"gian": 2.0}', "node 'Python node': unknown param 'gian' (did you mean 'gain'?)"),
    ],
)
def test_host_params_outside_the_declaration_refuse_the_node(params, message):
    result = _run_core("--params", params)
    assert result.returncode != 0
    assert "init failed: " in result.stderr
    assert message in result.stderr
    assert "tick=" not in result.stdout


@pytest.mark.parametrize(
    ("options", "clocks"),
    [
        (["--virt-ns", "5000"], {"now": 5000, "virt": 5000, "ext": -1, "ctx_now": 5000, "ctx_virt": 5000, "ctx_ext": -1}),
        (["--ext-ns", "77"], {"now": 77, "virt": -1, "ext": 77, "ctx_now": 77, "ctx_virt": -1, "ctx_ext": 77}),
    ],
)
def test_every_clock_reads_the_hosts_active_source(options, clocks):
    [echo] = _core_echo(_run_core(*options))
    assert {key: echo[key] for key in clocks} == clocks
    assert (echo["real_ok"], echo["ctx_protocol"]) == (1, 1)


def test_the_real_clock_names_no_virtual_or_external_source():
    [echo] = _core_echo(_run_core())
    assert (echo["virt"], echo["ext"], echo["ctx_virt"], echo["ctx_ext"]) == (-1, -1, -1, -1)
    assert echo["now"] > 0 and echo["real_ok"] == 1


def test_the_harness_takes_one_active_clock():
    result = _run_core("--virt-ns", "1", "--ext-ns", "2")
    assert result.returncode != 0
    assert "--virt-ns and --ext-ns each name the one active clock" in result.stderr


def test_an_input_reads_the_wire_header_its_publisher_stamped():
    echoes = _core_echo(_run_core("--input-stamp", "100,9000", ticks=2))
    # Sample = int64 value + int32 inner.x padded to 8: a 16-byte body.
    assert [
        {key: echo[key] for key in (
            "schema_hash", "total_size", "sequence", "timestamp_ns", "step_tag",
            "wire_sequence", "wire_timestamp_ns", "header_type_ok", "value",
        )}
        for echo in echoes
    ] == [
        {"schema_hash": SAMPLE_HASH, "total_size": 56, "sequence": 100, "timestamp_ns": 9000,
         "step_tag": 0, "wire_sequence": 100, "wire_timestamp_ns": 9000, "header_type_ok": 1,
         "value": 0},
        {"schema_hash": SAMPLE_HASH, "total_size": 56, "sequence": 101, "timestamp_ns": 9001,
         "step_tag": 0, "wire_sequence": 101, "wire_timestamp_ns": 9001, "header_type_ok": 1,
         "value": 1},
    ]
    assert all((echo["nested_refused"], echo["loan_refused"]) == (1, 1) for echo in echoes)


@pytest.mark.parametrize(
    ("case", "kind", "exception"),
    [
        ("logic", 1, "LogicNodeError"),
        ("invalid_input", 2, "InvalidInputError"),
        ("fatal", 3, "FatalNodeError"),
        ("custom", 4, "NodeError"),
        ("transport", 5, "TransportNodeError"),
        ("io", 6, "IoNodeError"),
    ],
)
def test_a_typed_node_error_reaches_the_stable_status_with_its_kind(case, kind, exception):
    result = _run_core(case=case)
    assert result.returncode == 0, result.stderr
    [line] = [line for line in result.stdout.splitlines() if line.startswith("tick=")]
    assert line.startswith(f"tick=0 code=1 kind={kind} err=Traceback (most recent call last):")
    assert f"cerulion._errors.{exception}: fixture tick {case}" in result.stdout
    assert result.stdout.rstrip().endswith("shutdown code=0")


def test_an_untyped_exception_keeps_its_traceback_and_no_kind():
    result = _run_core(case="untyped")
    assert result.returncode == 0, result.stderr
    assert "tick=0 code=1 err=Traceback (most recent call last):" in result.stdout
    assert "kind=" not in result.stdout
    assert "RuntimeError: fixture tick untyped" in result.stdout


def test_a_typed_error_from_init_and_shutdown_keeps_its_kind():
    init = _run_core(case="init_fatal")
    assert init.returncode != 0
    [failure] = [line for line in init.stderr.splitlines() if line.startswith("init failed: ")]
    assert failure.startswith("init failed: kind=3 ")
    assert "FatalNodeError: fixture init init_fatal" in init.stderr
    shutdown = _run_core(case="shutdown_io")
    assert shutdown.returncode != 0
    assert "shutdown code=1 kind=6 err=" in shutdown.stdout
    assert "IoNodeError: fixture shutdown shutdown_io" in shutdown.stdout


@pytest.mark.parametrize(
    ("extra", "message"),
    [
        (["--params"], "--params requires a JSON object"),
        (["--params", "[1]"], "--params: "),
        (["--virt-ns", "soon"], "--virt-ns: "),
        (["--input-stamp", "7"], "--input-stamp requires <sequence>,<timestamp_ns>"),
    ],
)
def test_host_pynode_refuses_malformed_parity_options(extra, message):
    result = _run_core(*extra)
    assert result.returncode != 0
    assert message in result.stderr
    assert "node_info=" not in result.stdout


def _run_graph(tmp_path, graph, steps, step_ms, nodes, watch, case=None, extra=()):
    path = tmp_path / "graph.yaml"
    path.write_text(graph)
    argv = [FIXTURE, "host-pynode-graph", str(path), str(steps), str(step_ms)]
    for node_id, library in nodes.items():
        argv += ["--node", f"{node_id}={_parity_path(library)}"]
    for topic in watch:
        argv += ["--watch", topic]
    return subprocess.run([*argv, *extra], capture_output=True, text=True,
                          env=_parity_env(case), timeout=120)


def _frames(result, topic):
    """`(step, sequence, body hex)` of every frame the run saw on `topic`."""
    frames = []
    for line in result.stdout.splitlines():
        if not line.startswith("step="):
            continue
        fields = dict(part.split("=", 1) for part in line.split(" "))
        if fields["topic"] == topic:
            frames.append((int(fields["step"]), int(fields["seq"]), fields["out"]))
    return frames


def _values(result, topic):
    return [_decode("Sample", body)["value"] for _, _, body in _frames(result, topic)]


def _core_graph(prefix, params=""):
    return f"""prefix: {prefix}
nodes:
  - id: fast
    type: parity_fast
    outputs:
      - {{name: out, schema: Sample}}
  - id: core
    type: parity_core
    inputs:
      - {{name: inp, source: fast/out}}
    outputs:
      - {{name: out, schema: CoreEcho}}
{params}"""


def test_graph_params_reach_the_python_node(tmp_path):
    graph = _core_graph("pgp", "    params: {count: 9, gain: 3.25, label: centre}\n")
    result = _run_graph(tmp_path, graph, 2, 1, {"fast": "fast", "core": "core"}, ["/pgp/core/out"])
    assert result.returncode == 0, result.stdout + result.stderr
    echoes = [_decode("CoreEcho", body) for _, _, body in _frames(result, "/pgp/core/out")]
    assert echoes and all(
        (echo["count"], echo["count_at_construction"], echo["gain"], echo["label"]) == (9, 9, 3.25, "centre")
        for echo in echoes
    ), result.stdout


def test_graph_params_outside_the_declaration_refuse_the_graph(tmp_path):
    graph = _core_graph("pgr", "    params: {count: 0}\n")
    result = _run_graph(tmp_path, graph, 2, 1, {"fast": "fast", "core": "core"}, [])
    assert result.returncode != 0
    assert "build code=1 err=" in result.stdout
    assert "node 'core': param 'count' = 0 is outside [1, 1000]" in result.stdout
    assert "step=" not in result.stdout


def test_a_fatal_node_error_stops_only_that_node(tmp_path):
    result = _run_graph(tmp_path, _core_graph("pgf"), 8, 1, {"fast": "fast", "core": "core"},
                        ["/pgf/fast/out", "/pgf/core/out"], case="fatal_third")
    assert result.returncode == 0, result.stdout + result.stderr
    # The producer publishes on every step; the node published on its first
    # two ticks, raised FatalNodeError on its third and never ran again.
    assert _values(result, "/pgf/fast/out") == list(range(1, 9))
    assert [_decode("CoreEcho", body)["value"] for _, _, body in _frames(result, "/pgf/core/out")] == [1, 2]
    lines = result.stdout.splitlines()
    assert "node=fast stopped=false" in lines and "node=core stopped=true" in lines
    [fatal] = [line for line in lines if line.startswith("fatal=")]
    assert fatal.startswith("fatal=core err=")
    assert "FatalNodeError: fixture third tick" in result.stdout


def _events_graph(prefix):
    return f"""prefix: {prefix}
nodes:
  - id: slow
    type: parity_slow
    outputs:
      - {{name: out, schema: Sample}}
  - id: fast
    type: parity_fast
    outputs:
      - {{name: out, schema: Sample}}
  - id: dut
    type: parity_events
    inputs:
      - {{name: trig, source: slow/out}}
      - {{name: samp, source: fast/out}}
      - {{name: live, source: /{prefix}_ext/live}}
    outputs:
      - {{name: out, schema: EventLog}}
"""


def _run_events(tmp_path, prefix, case=None):
    """260 steps of 5 ms: `trig` arrives every 100 ms against a 20 ms window
    and the node publishes every 100 ms against a 25 ms promise; `samp`
    arrives every 1 ms against a 150 ms sample gate on the shared virtual
    clock; a raw publisher joins `live` at step 10 and leaves at step 120,
    both seen by the 250 ms liveliness sweep."""
    result = _run_graph(
        tmp_path, _events_graph(prefix), 260, 5,
        {"slow": "slow", "fast": "fast", "dut": "events"}, [f"/{prefix}/dut/out"], case=case,
        extra=["--attach", f"/{prefix}_ext/live@10", "--detach", f"/{prefix}_ext/live@120"],
    )
    assert result.returncode == 0, result.stdout + result.stderr
    logs = [_decode("EventLog", body) for _, _, body in _frames(result, f"/{prefix}/dut/out")]
    assert logs, result.stdout
    return result, logs


def _digits(order):
    return [int(digit) for digit in str(order)] if order else []


def _dispatched_after(logs, field):
    """The tick after which the handler counting `field` first ran: the log a
    tick publishes holds the handler calls of the ticks before it."""
    return next(log["ticks"] for log in logs if log[field]) - 1


def test_every_qos_event_reaches_its_handler_in_declaration_order(tmp_path):
    result, logs = _run_events(tmp_path, "pev")
    final = logs[-1]
    assert final["bad"] == 0, final
    assert final["bp"] >= 1 and final["expect"] >= 1 and final["promise"] >= 1, final
    assert (final["alive"], final["lost"]) == (1, 1), final
    rounds = [_digits(log["last_order"]) for log in logs]
    # Before the first `trig` frame the input was silent past its window and
    # the output published nothing: the first round polls expect, then promise.
    assert rounds[1] == [2, 4], rounds
    assert all(batch == sorted(set(batch)) for batch in rounds), rounds
    assert "node=dut stopped=false" in result.stdout.splitlines()
    again, _ = _run_events(tmp_path, "pev")
    assert again.stdout == result.stdout


def test_a_failed_tick_polls_no_handler(tmp_path):
    # The sweep sees the joined publisher at 250 ms, between ticks 2 and 3.
    _, control = _run_events(tmp_path, "pec")
    assert _dispatched_after(control, "alive") == 3
    _, logs = _run_events(tmp_path, "pef", case="fail_ticks")
    final = logs[-1]
    assert final["failed_mask"] == 1 << 3 | 1 << 4, final
    assert final["dispatched_mask"] & final["failed_mask"] == 0, final
    assert _dispatched_after(logs, "alive") == 5
    assert [log["ticks"] for log in logs if log["ticks"] in (3, 4)] == []


def test_a_raising_handler_ends_the_round_and_later_kinds_wait(tmp_path):
    _, control = _run_events(tmp_path, "pha")
    result, logs = _run_events(tmp_path, "peh", case="handler_raises")
    # The expect handler raises after tick 3, which the control polls as [2, 3, 4]:
    # neither liveliness (which has no new transition on the next tick) nor promise
    # is polled, and both wait for the following tick's poll.
    assert _digits(control[3]["last_order"]) == [2, 3, 4], control[3]
    assert (logs[3]["last_order"], logs[3]["raise_order"]) == (2, 2), logs[3]
    assert logs[3]["alive"] == 0 and logs[3]["promise"] == control[3]["promise"] - 1, logs[3]
    assert logs[4]["alive"] == 1 and _digits(logs[4]["last_order"]) == [1, 2, 3, 4], logs[3:5]
    assert logs[-1]["bad"] == 0, logs[-1]
    assert "node=dut stopped=false" in result.stdout.splitlines()


def test_a_fatal_handler_error_stops_the_node(tmp_path):
    result, _ = _run_events(tmp_path, "pex", case="handler_fatal")
    lines = result.stdout.splitlines()
    assert "node=dut stopped=true" in lines
    assert "node=fast stopped=false" in lines and "node=slow stopped=false" in lines
    assert "FatalNodeError: fixture handler fatal" in result.stdout


def test_consume_latest_fires_once_on_the_newest_frame_and_fifo_on_each(tmp_path):
    graph = """prefix: pcl
nodes:
  - id: fast
    type: parity_fast
    outputs:
      - {name: out, schema: Sample}
  - id: latest
    type: parity_latest
    inputs:
      - {name: inp, source: fast/out}
    outputs:
      - {name: out, schema: Sample}
  - id: fifo
    type: parity_fifo
    inputs:
      - {name: inp, source: fast/out}
    outputs:
      - {name: out, schema: Sample}
"""
    result = _run_graph(tmp_path, graph, 4, 5, {"fast": "fast", "latest": "latest", "fifo": "fifo"},
                        ["/pcl/fast/out", "/pcl/latest/out", "/pcl/fifo/out"])
    assert result.returncode == 0, result.stdout + result.stderr
    produced = _frames(result, "/pcl/fast/out")
    newest = {}
    for step, _, body in produced:
        newest[step] = _decode("Sample", body)["value"]
    assert _values(result, "/pcl/fifo/out") == [_decode("Sample", body)["value"] for _, _, body in produced]
    assert _values(result, "/pcl/latest/out") == [newest[step] for step in sorted(newest)]
    assert len(produced) > len(newest), "the producer must burst several frames per step"


def test_unbounded_sync_fires_once_per_complete_set(tmp_path):
    graph = """prefix: pus
nodes:
  - id: fast
    type: parity_fast
    outputs:
      - {name: out, schema: Sample}
  - id: slow
    type: parity_slow
    outputs:
      - {name: out, schema: Sample}
  - id: pair
    type: parity_unbounded
    inputs:
      - {name: left, source: fast/out}
      - {name: right, source: slow/out}
    outputs:
      - {name: out, schema: Pair}
"""
    # 400 ms: the slow producer publishes at 100, 200, 300 and 400 ms, the
    # fast one every 1 ms.
    result = _run_graph(tmp_path, graph, 80, 5, {"fast": "fast", "slow": "slow", "pair": "unbounded"},
                        ["/pus/fast/out", "/pus/slow/out", "/pus/pair/out"])
    assert result.returncode == 0, result.stdout + result.stderr
    pairs = [_decode("Pair", body) for _, _, body in _frames(result, "/pus/pair/out")]
    # Each slow frame completes exactly one set, in order, however many fast
    # frames arrived; every set takes a newer fast frame than the one before.
    assert _values(result, "/pus/fast/out") == list(range(1, 401))
    assert [pair["right"] for pair in pairs] == _values(result, "/pus/slow/out") == [1, 2, 3, 4]
    lefts = [pair["left"] for pair in pairs]
    assert lefts == sorted(set(lefts)), pairs


def test_node_publish_dict_loan_prefill_and_bad_varlen_in_real_cdylib():
    params = '{"count": 77, "label": "front"}'
    for case in ("publish_dict", "publish_retry_in_except", "loan_prefill"):
        [echo] = _core_echo(_run_core("--params", params, case=case))
        assert echo["count"] == 77, case
        assert echo["label"] == "front", case
    bad = _run_core(case="loan_bad_varlen")
    assert bad.returncode == 0, bad.stderr
    assert "tick=0 code=0" in bad.stdout


def test_node_publish_nested_fixed_retry_in_except_in_real_cdylib():
    result = subprocess.run(
        [FIXTURE, "host-pynode", _parity_path("fifo"), "1"],
        capture_output=True,
        text=True,
        env=_parity_env("publish_nested_retry_in_except"),
        timeout=60,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    ticks = [line for line in result.stdout.splitlines() if line.startswith("tick=")]
    assert ticks and " code=0 out=" in ticks[0], result.stdout
    decoded = _decode("Sample", ticks[0].split(" out=", 1)[1])
    assert decoded["value"] == 9
    assert decoded["inner"] == (3,)


def _run_state(library, script, case=None, env=None):
    path = (
        library
        if os.path.isabs(library)
        else _parity_path(library)
    )
    return subprocess.run(
        [FIXTURE, "host-pynode-state", path, script],
        capture_output=True,
        text=True,
        env=env or _parity_env(case),
        timeout=120,
    )


def _state_lines(result):
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout.splitlines()


def _steps(lines, prefix):
    return [line for line in lines if line.startswith(prefix)]


def _captures(lines):
    return [line.split(" hex=")[1] for line in _steps(lines, "capture code=0")]


def _ticks(lines, schema):
    ticks = {}
    for line in _steps(lines, "tick="):
        head, body = line.split(" out=")
        assert " code=0" in head, line
        ticks.setdefault(int(head.split()[0].removeprefix("tick=")), []).append(
            _decode(schema, body)
        )
    return ticks


def _without(echo, *keys):
    return {key: value for key, value in echo.items() if key not in keys}


def _text(value):
    return struct.pack("<I", len(value)) + value.encode()


def _stateful_after_three_ticks():
    """The canonical bytes of the `stateful` fixture after inputs 0, 100 and
    200, written field by field from the Rust codec's rules: fixed-width
    little-endian scalars, a u32 count before each string, byte string, list,
    map and set, none before a fixed array, map keys and set elements in
    sorted order, a 0/1 tag before an optional, an ndarray as its C-order
    elements, and nothing for the reconstruct handle."""
    return b"".join(
        [
            b"\x01",
            struct.pack("<I", 3),
            struct.pack("<q", 300),
            struct.pack("<f", 1.5),
            struct.pack("<d", 12.0),
            _text("t3"),
            struct.pack("<I", 1) + b"\x03",
            struct.pack("<I3d", 3, 0.0, 100.0, 200.0),
            struct.pack("<3H", 3, 6, 9),
            struct.pack("<I", 3) + _text("t3"),
            struct.pack("<I", 5)
            + _text("alpha") + struct.pack("<q", 1)
            + _text("k1") + struct.pack("<q", 0)
            + _text("k2") + struct.pack("<q", 100)
            + _text("k3") + struct.pack("<q", 200)
            + _text("zeta") + struct.pack("<q", 26),
            struct.pack("<I3H", 3, 1, 2, 4),
            b"\x01" + struct.pack("<d", 75.0),
            struct.pack("<4d", 6.0, 6.0, 6.0, 6.0),
        ]
    )


def test_a_stateless_python_node_has_an_empty_inline_state_boundary():
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    runs = [
        _state_lines(
            _run_state(
                counter,
                "tick:1,capture,restore:hex:,restore:hex:00,probe",
                env=_node_env("counter"),
            )
        )
        for _ in range(2)
    ]
    assert runs[0] == runs[1]
    lines = runs[0]
    [declared] = _steps(lines, "state_type ")
    shape = int(declared.split()[1].removeprefix("shape="))
    assert shape != 0
    assert declared == f"state_type shape={shape} inline_safe=true"
    assert _steps(lines, "state shape=") == [f"state shape={shape} inline_safe=true probe=true"]
    assert _steps(lines, "capture") == ["capture code=0 len=0 hex="]
    restores = _steps(lines, "restore")
    assert restores[0] == "restore code=0"
    assert restores[1].startswith("restore code=1 err=")
    assert "1 trailing byte(s) after decode" in restores[1]
    assert _steps(lines, "probe=") == ["probe=true inline_safe=true"]


def test_stateful_capture_is_the_hand_written_canonical_encoding():
    lines = _state_lines(_run_state("stateful", "tick:3,capture"))
    oracle = _stateful_after_three_ticks()
    assert _steps(lines, "capture") == [f"capture code=0 len={len(oracle)} hex={oracle.hex()}"]
    [declared] = _steps(lines, "state_type ")
    [live] = _steps(lines, "state shape=")
    assert declared.split()[1] == live.split()[1] != "shape=none"
    assert live.endswith("inline_safe=true probe=true")


def test_a_mid_run_anchor_restores_and_replays_byte_for_byte():
    lines = _state_lines(
        _run_state("stateful", "tick:4,capture,tick:3,restore:anchor,rewind:4,tick:3,capture")
    )
    straight = _state_lines(_run_state("stateful", "tick:7,capture"))
    assert _steps(lines, "restore") == ["restore code=0"]
    live, replay = {}, {}
    for tick, echoes in _ticks(lines, "StateEcho").items():
        live[tick] = echoes[0]
        if len(echoes) > 1:
            replay[tick] = echoes[1]
    assert sorted(replay) == [4, 5, 6]
    for tick in replay:
        assert _without(replay[tick], "handle_uses") == _without(live[tick], "handle_uses")
    # The reconstruct handle is the live one: restore neither replaced nor
    # rewound it, so its use count keeps rising across the resume.
    assert [live[t]["handle_uses"] for t in range(7)] == [1, 2, 3, 4, 5, 6, 7]
    assert [replay[t]["handle_uses"] for t in (4, 5, 6)] == [8, 9, 10]
    assert {echo["handle_id"] for echo in [*live.values(), *replay.values()]} == {1}
    first, after_replay = _captures(lines)
    assert _captures(straight) == [after_replay] != [first]
    assert live[6]["label"] == "t7" and live[6]["count"] == 7


def test_a_fresh_instance_resumes_from_another_process_anchor():
    original = _state_lines(_run_state("stateful", "tick:4,capture,tick:3"))
    [anchor] = _captures(original)
    resumed = _state_lines(_run_state("stateful", f"restore:hex:{anchor},rewind:4,tick:3"))
    assert _steps(resumed, "restore") == ["restore code=0"]
    live = _ticks(original, "StateEcho")
    again = _ticks(resumed, "StateEcho")
    assert sorted(again) == [4, 5, 6]
    for tick in again:
        assert _without(again[tick][0], "handle_uses") == _without(live[tick][0], "handle_uses")
    # The fresh process built its own handle in init; the anchor carries none.
    assert [again[t][0]["handle_uses"] for t in (4, 5, 6)] == [1, 2, 3]


def test_state_above_the_inline_budget_is_refused_whole_without_a_partial_write():
    result = _run_state("stateful", "tick:1,bounded:65536,capture,bounded:131072", case="big")
    lines = _state_lines(result)
    refused, fits = _steps(lines, "bounded")
    assert refused.startswith("bounded cap=65536 code=1 written=0 err=")
    assert "the host sink refused the bytes" in refused
    [capture] = _steps(lines, "capture")
    length = int(capture.split()[2].removeprefix("len="))
    assert 70000 < length < 131072
    assert fits.startswith(f"bounded cap=131072 code=0 written={length} hex=")
    assert fits.split(" hex=")[1] == capture.split(" hex=")[1]


def test_corrupt_anchors_are_refused_and_change_no_state():
    oracle = _stateful_after_three_ticks()
    flag_bad = b"\x02" + oracle[1:]
    option_at = len(oracle) - 32 - 9
    assert oracle[option_at] == 1
    option_bad = oracle[:option_at] + b"\x07" + oracle[option_at + 1 :]
    map_at = oracle.index(_text("alpha")) - 4
    duplicate_key = (
        oracle[:map_at]
        + struct.pack("<I", 2)
        + _text("k1") + struct.pack("<q", 0)
        + _text("k1") + struct.pack("<q", 1)
        + oracle[oracle.index(b"\x03\x00\x00\x00\x01\x00\x02\x00\x04\x00") :]
    )
    samples_at = oracle.index(struct.pack("<I3d", 3, 0.0, 100.0, 200.0))
    count_unjustified = oracle[:samples_at] + struct.pack("<I", 0x7FFFFFFF) + oracle[samples_at + 4 :]
    variants = {
        "truncated": oracle[:-1],
        "trailing": oracle + b"\x00",
        "invalid bool": flag_bad,
        "invalid option tag": option_bad,
        "duplicate map key": duplicate_key,
        "unjustified count": count_unjustified,
        # The anchor of a build that declared the grid (3, 3): its extra five
        # elements are bytes this build's (2, 2) grid never reads.
        "ndarray shape mismatch": oracle + struct.pack("<5d", 6.0, 6.0, 6.0, 6.0, 6.0),
    }
    script = ",".join(
        ["tick:2", "capture"]
        + [f"restore:hex:{blob.hex()}" for blob in variants.values()]
        + ["capture", "tick:1"]
    )
    lines = _state_lines(_run_state("stateful", script))
    restores = _steps(lines, "restore")
    assert len(restores) == len(variants)
    expected = {
        "truncated": "state blob truncated",
        "trailing": "trailing byte(s) after decode",
        "invalid bool": "bool",
        "invalid option tag": "Option",
        "duplicate map key": "repeats a `BTreeMap` key",
        "unjustified count": "the count is not justified by the blob",
        "ndarray shape mismatch": "40 trailing byte(s) after decode",
    }
    for (name, needle), line in zip(expected.items(), restores):
        assert line.startswith("restore code=1 err="), (name, line)
        assert needle in line, (name, line)
    before, after = _captures(lines)
    assert before == after
    clean = _state_lines(_run_state("stateful", "tick:3,capture"))
    assert _captures(clean) == [oracle.hex()]
    assert _ticks(lines, "StateEcho")[2] == _ticks(clean, "StateEcho")[2]


def test_a_declaration_whose_state_differs_from_the_baked_host_spec_is_refused_at_init():
    result = _run_state("stateful", "tick:1", case="stale_spec")
    assert result.returncode != 0
    [init] = _steps(result.stdout.splitlines(), "init code=1 err=")
    assert "node metadata is stale: compiled state_fields " in init
    assert "run `cerulion node build`" in init
    assert not _steps(result.stdout.splitlines(), "tick=")


def test_a_value_its_type_cannot_hold_fails_the_tick_and_refuses_capture_until_fixed():
    result = _run_state("stateful", "tick:2,capture,tick:1,capture", case="bad_f32")
    lines = _state_lines(result)
    ticks = _steps(lines, "tick=")
    assert ticks[0].startswith("tick=0 code=0")
    assert ticks[1].startswith("tick=1 code=1 err=state checkpoint after tick failed")
    assert (
        "ValueError: state field 'ratio': 0.1 is not exactly representable as f32"
    ) in result.stdout
    assert ticks[2].startswith("tick=2 code=0")
    captures = _steps(lines, "capture")
    assert captures[0].startswith("capture code=1 err=")
    assert "the node's last state checkpoint failed" in captures[0]
    assert captures[1].startswith("capture code=0")


def test_a_param_the_node_changed_refuses_capture_with_the_rust_diagnostic():
    lines = _state_lines(_run_state("stateful", "tick:2,capture", case="mutate_param"))
    [capture] = _steps(lines, "capture")
    assert capture.startswith("capture code=1 err=")
    assert (
        "param 'scale' changed after the graph set it. A param is fixed for the run and an "
        "anchor does not carry it, so a resume would run on the graph's value. Fix: keep a "
        "value the node changes in a cerulion.state field, not a cerulion.param"
    ) in capture


def test_custom_state_hooks_round_trip_and_leave_the_reconstruct_field():
    short = struct.pack("<I", 4) + b"abcd"
    result = _run_state(
        "custom",
        f"tick:2,capture,tick:2,restore:anchor,rewind:2,tick:2,restore:hex:{short.hex()},capture",
    )
    lines = _state_lines(result)
    first, last = _captures(lines)
    assert first == (struct.pack("<I", 14) + struct.pack("<qI", 100, 2) + b"n2").hex()
    restores = _steps(lines, "restore")
    assert restores[0] == "restore code=0"
    assert restores[1].startswith("restore code=1 err=")
    assert "the Python node refused the restored state" in restores[1]
    assert "ValueError: custom state needs at least 12 bytes, got 4" in result.stdout
    pairs = _ticks(lines, "Pair")
    assert [pair["left"] for pair in pairs[2]] == [300, 300]
    assert [pair["left"] for pair in pairs[3]] == [600, 600]
    # The socket counts every send, so the replay shows it was never restored.
    assert [pair["right"] for pair in pairs[2]] == [3003, 3005]
    assert [pair["right"] for pair in pairs[3]] == [4004, 4006]
    assert last == (struct.pack("<I", 14) + struct.pack("<qI", 600, 4) + b"n4").hex()


def test_an_accumulated_batch_serves_every_frame_in_arrival_order():
    lines = _state_lines(_run_state("accumulate", "frames:3,tick:2"))
    ticks = _ticks(lines, "GatherEcho")
    assert [ticks[0][0][key] for key in ("count", "first", "last", "sum")] == [3, 0, 2, 3]
    assert [ticks[1][0][key] for key in ("count", "first", "last", "sum")] == [3, 100, 102, 303]
    assert [ticks[t][0]["in_order"] for t in (0, 1)] == [1, 1]
    assert [ticks[t][0]["first_sequence"] for t in (0, 1)] == [0, 100]
    assert [ticks[t][0]["last_timestamp_ns"] for t in (0, 1)] == [2, 1002]
    assert [ticks[t][0]["seen"] for t in (0, 1)] == [3, 6]


def test_frames_beyond_the_cap_drop_oldest_first_and_count_as_dropped():
    lines = _state_lines(_run_state("accumulate", "frames:12,tick:1,frames:3,tick:1,frames:0,tick:1"))
    ticks = _ticks(lines, "GatherEcho")
    assert [ticks[0][0][key] for key in ("count", "first", "last", "dropped", "dropped_total")] == [
        8, 4, 11, 4, 4,
    ]
    assert [ticks[1][0][key] for key in ("count", "first", "dropped", "dropped_total")] == [
        3, 100, 0, 4,
    ]
    assert [ticks[2][0][key] for key in ("count", "first", "last", "dropped")] == [0, -1, 102, 0]


def _accumulate_prefix(seen, last):
    return struct.pack("<Iq", seen, last)


def _accumulate_record(dropped_total, pending, frames):
    record = struct.pack("<I", 3) + b"inp" + struct.pack("<QQI", dropped_total, pending, len(frames))
    return record + b"".join(struct.pack("<I", len(frame)) + frame for frame in frames)


def _held_values(tail):
    """The `value` of each held frame in a one-input accumulate tail: after
    the input count, the name, both drop counters and the frame count, each
    frame is a u32 length and a whole wire frame (header, then payload)."""
    import cerulion

    (count,) = struct.unpack_from("<I", tail, 27)
    at, values = 31, []
    for _ in range(count):
        (length,) = struct.unpack_from("<I", tail, at)
        frame = tail[at + 4 : at + 4 + length]
        values.append(struct.unpack_from("<q", frame, cerulion.WIRE_HEADER_SIZE)[0])
        at += 4 + length
    assert at == len(tail)
    return values


def test_each_python_node_type_folds_its_own_state_shape():
    counter = os.path.join(PYNODE_DIR, "release", "libcerulion_pynode_counter" + DYLIB)
    shapes = {
        _steps(_state_lines(_run_state(counter, "probe", env=_node_env("counter"))), "state shape=")[0].split()[1]
    }
    for library in ("stateful", "custom", "accumulate"):
        [declared] = _steps(_state_lines(_run_state(library, "probe")), "state_type ")
        shapes.add(declared.split()[1])
    assert len(shapes) == 4 and "shape=none" not in shapes


def test_an_accumulate_anchor_carries_drop_counters_and_held_frames_and_replays():
    lines = _state_lines(
        _run_state(
            "accumulate",
            "frames:12,tick:1,frames:10,publish,capture,frames:1,tick:1,restore:anchor,rewind:2,tick:1",
        )
    )
    [anchor] = _captures(lines)
    anchor = bytes.fromhex(anchor)
    # After tick 0 dropped 4 of 12 frames, 10 more arrived unserved: the cap of 8
    # keeps 102 to 109, 2 count as dropped since the last fire, 6 in total.
    head = _accumulate_prefix(8, 11) + struct.pack("<I", 1)
    assert anchor.startswith(head)
    tail = anchor[len(head) - 4 :]
    assert tail[4:31] == struct.pack("<I", 3) + b"inp" + struct.pack("<QQI", 6, 2, 8)
    assert _held_values(tail) == list(range(102, 110))
    live, replay = _ticks(lines, "GatherEcho")[2]
    assert [live[key] for key in ("count", "first", "last", "dropped", "dropped_total")] == [
        8, 103, 200, 3, 7,
    ]
    assert replay == live
    assert _steps(lines, "restore") == ["restore code=0"]


def test_an_accumulate_anchor_carries_user_state_and_held_frames_and_replays():
    lines = _state_lines(
        _run_state(
            "accumulate",
            "frames:3,tick:2,publish,capture,tick:1,restore:anchor,rewind:3,tick:1",
        )
    )
    [anchor] = _captures(lines)
    anchor = bytes.fromhex(anchor)
    head = _accumulate_prefix(6, 102) + struct.pack("<I", 1)
    assert anchor.startswith(head)
    tail = anchor[len(head) - 4 :]
    assert tail[4:31] == struct.pack("<I", 3) + b"inp" + struct.pack("<QQI", 0, 0, 3)
    assert _held_values(tail) == [200, 201, 202]
    ticks = _ticks(lines, "GatherEcho")
    live, replay = ticks[3]
    assert [live[key] for key in ("count", "first", "last", "seen")] == [6, 200, 302, 12]
    assert replay == live
    assert _steps(lines, "restore") == ["restore code=0"]


def test_a_corrupt_accumulate_tail_rolls_back_the_user_state_too():
    lines = _state_lines(_run_state("accumulate", "frames:3,tick:2,capture"))
    [anchor] = _captures(lines)
    anchor = bytes.fromhex(anchor)
    user = _accumulate_prefix(6, 102)
    assert anchor == user + struct.pack("<I", 1) + _accumulate_record(0, 0, [])
    bad_hash_frame = struct.pack("<QIIIIQQqii", 0xDEAD, 56, 56, 0, 1, 1, 0, 7, 1, 0)
    variants = {
        "wrong input": user + struct.pack("<I", 1) + struct.pack("<I", 3) + b"inq" + anchor[len(user) + 11 :],
        "above the cap": user + struct.pack("<I", 1) + _accumulate_record(0, 0, [b"\0" * 8] * 9),
        "truncated tail": anchor[:-1],
        "trailing byte": anchor + b"\x00",
        "two inputs": user + struct.pack("<I", 2) + anchor[len(user) + 4 :],
        "bad frame hash": user + struct.pack("<I", 1) + _accumulate_record(0, 0, [bad_hash_frame]),
    }
    script = ",".join(
        ["frames:3", "tick:3", "capture"]
        + [f"restore:hex:{blob.hex()}" for blob in variants.values()]
        + ["capture"]
    )
    lines = _state_lines(_run_state("accumulate", script))
    restores = _steps(lines, "restore")
    assert len(restores) == len(variants)
    for (name, _), line in zip(variants.items(), restores):
        assert line.startswith("restore code=1 err="), (name, line)
    assert "names input `inq` in its place" in restores[0]
    assert "above the cap of 8" in restores[1]
    before, after = _captures(lines)
    assert before == after
    assert bytes.fromhex(after).startswith(_accumulate_prefix(9, 202))


def test_an_accumulated_batch_and_its_views_end_with_the_tick():
    escape = _ticks(_state_lines(_run_state("accumulate", "frames:2,tick:2", case="escape")), "GatherEcho")
    assert [escape[t][0]["refused"] for t in (0, 1)] == [0, 1]
    retain = _state_lines(_run_state("accumulate", "frames:2,tick:2", case="retain"))
    ticks = _steps(retain, "tick=")
    assert ticks[0].startswith("tick=0 code=1 err=retained view of input 'inp' escaped tick()")


def test_an_accumulate_library_requires_the_host_capability_and_exports_state():
    env = _parity_env()
    metadata = _bootstrap_metadata("parity_accumulate", env)
    assert metadata["inputs"][0]["accumulate_cap"] == 8
    assert metadata["inputs"][0]["depth"] == 8
    assert metadata["inline_safe"] is True and metadata["retain_process"] is True
    script = """
import ctypes, runpy, sys
namespace = runpy.run_path(sys.argv[1])
library = ctypes.CDLL(sys.argv[2])
library.cerulion_node_api_v1.restype = ctypes.POINTER(namespace["_NodeApi"])
api = library.cerulion_node_api_v1().contents
print(api.capabilities, api.required, api.state is not None, api.external is None)
"""
    result = subprocess.run(
        [sys.executable, "-c", script, __file__, _parity_path("accumulate")],
        check=True, capture_output=True, text=True, env=env, timeout=60,
    )
    assert result.stdout.split() == ["1", "4", "True", "True"]


def _run_external(tmp_path, case, pipe=None, ring=b""):
    assert FIXTURE is not None
    prefix = f"py-external-{case}"
    graph = tmp_path / "external.yaml"
    graph.write_text(f"""prefix: {prefix}
nodes:
  - id: ext
    type: parity_external
    outputs:
      - {{name: out, schema: geometry_msgs/Vector3}}
""")
    env = _parity_env(case)
    topic = f"/{prefix}/ext/out"
    if case in ("raw", "raw_init_fail"):
        topic = f"/{prefix}/ingress"
        env["CERULION_TEST_RAW_TOPIC"] = topic
    argv = [FIXTURE, "host-pynode-external", _parity_path("external"), str(graph), case, topic]
    if pipe is None:
        return subprocess.run(argv, env=env, capture_output=True, text=True, timeout=30)

    read_fd, write_fd = pipe
    env["CERULION_TEST_EXTERNAL_FD"] = str(read_fd)
    env["CERULION_LIVE_SPIN_US"] = "0"
    env["CERULION_MONITOR_WAIT"] = "0"
    with subprocess.Popen(
        argv, env=env, pass_fds=(read_fd,), stdout=subprocess.PIPE, stderr=subprocess.PIPE
    ) as child:
        assert child.stdout is not None
        ready = b""
        deadline = time.monotonic() + 30
        try:
            while b"waitset_ready\n" not in ready:
                remaining = max(deadline - time.monotonic(), 0)
                if not select.select([child.stdout], [], [], remaining)[0]:
                    raise TimeoutError("fixture did not attach its WaitSet")
                chunk = os.read(child.stdout.fileno(), 4096)
                if not chunk:
                    break
                ready += chunk
            else:
                assert os.write(write_fd, ring) == len(ring)
            # Longer than the fixture's 30 s step, so its own error names a missed wake.
            out, err = child.communicate(timeout=60)
        finally:
            if child.poll() is None:
                child.kill()
                child.wait()
    return subprocess.CompletedProcess(argv, child.returncode, (ready + out).decode(), err.decode())


def _external_frames(result, source):
    assert result.returncode == 0, (result.stderr, result.stdout)
    lines = result.stdout.splitlines()
    assert lines[:3] == ["external capability=true table=true", f"source={source}", f"source={source}"]
    return [bytes.fromhex(line.split(" raw=")[1]) for line in lines if line.startswith("step=0 raw=")]


def test_nonexternal_python_table_has_no_external_extension():
    assert FIXTURE is not None
    result = subprocess.run(
        [FIXTURE, "host-pynode-external", _parity_path("core"), "-", "table", "-"],
        env=_parity_env(),
        capture_output=True,
        text=True,
        timeout=30,
        check=True,
    )
    assert result.stdout.splitlines() == ["external capability=false table=false"]


def test_python_host_driven_source_delivers_on_graph_trigger(tmp_path):
    result = _run_external(tmp_path, "host")
    [frame] = _external_frames(result, "host_driven")
    assert struct.unpack_from("<ddd", frame, 40) == (1.0, 0.0, 0.0)


@pytest.mark.parametrize(
    ("case", "source", "ring", "value"),
    [("device", "device_fd", b"\x27", 39.0), ("doorbell", "doorbell_fd", b"\x27\x31", 1.0)],
)
def test_python_fd_source_wakes_the_real_live_waitset(tmp_path, case, source, ring, value):
    read_fd, write_fd = os.pipe()
    try:
        result = _run_external(tmp_path, case, (read_fd, write_fd), ring)
    finally:
        os.close(write_fd)
        os.close(read_fd)
    [frame] = _external_frames(result, source)
    assert struct.unpack_from("<ddd", frame, 40) == (value, 0.0, 0.0)
    assert "waitset_ready" in result.stdout
    assert "step=1 raw=" not in result.stdout


def test_python_raw_ingress_delivers_exact_frames_and_closes_at_shutdown(tmp_path):
    result = _run_external(tmp_path, "raw")
    frames = _external_frames(result, "host_driven")

    def wire(seq, ts, values):
        return struct.pack("<QIIIIQQddd", 15293913555552287199, 64, 64, 0, seq, ts, 0, *values)

    assert frames == [
        wire(41, 97, (1.0, 2.0, 3.0)),
        wire(73, 101, (-4.0, 5.0, 6.0)),
        wire(42, 1_000_000, (7.0, 8.0, 9.0)),
    ]
    assert "shutdown_raw_published=1" in result.stdout
    assert "raw_publishers_after_shutdown=0" in result.stdout
    assert "shutdown_publishers_after_shutdown=0" in result.stdout
    assert "escaped_handles_refused=true" in result.stdout


def test_python_raw_ingress_closes_publishers_when_init_fails(tmp_path):
    result = _run_external(tmp_path, "raw_init_fail")
    assert result.returncode == 0, (result.stderr, result.stdout)
    assert "raw_publishers_after_init_failure=0" in result.stdout


@pytest.mark.parametrize(
    ("case", "message"),
    [("negative", "fd must be in"), ("invalid", "must return an ExternalSource")],
)
def test_invalid_external_source_refuses_live_graph_launch(tmp_path, case, message):
    result = _run_external(tmp_path, case)
    assert result.returncode != 0
    assert result.stdout.splitlines()[:3] == [
        "external capability=true table=true", "source=none", "source=none",
    ]
    assert message in result.stderr
    assert "external" in result.stderr.lower() and "launch" in result.stderr.lower()
