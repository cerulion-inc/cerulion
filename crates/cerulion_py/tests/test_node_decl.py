import json
import ctypes
import importlib.util
import os
import re
import sys
from pathlib import Path

import pytest

import cerulion

DYLIB = ".dylib" if sys.platform == "darwin" else ".so"


def _schema_set():
    schemas = cerulion.SchemaSet()
    assert schemas.add_yaml(
        """\
schemas:
  Probe:
    fields:
      uint32 value: {}
"""
    ) == []
    return schemas


def test_declarations_preserve_port_order_and_emit_compact_metadata():
    schemas = _schema_set()

    @cerulion.node(period_ms=10)
    class Counter:
        first = cerulion.input("Probe", depth=1)
        result = cerulion.output("Probe")

        def tick(self):
            pass

    document = json.loads(Counter.__cerulion_info__(schemas))
    assert [port["name"] for port in document["inputs"]] == ["first"]
    assert [port["name"] for port in document["outputs"]] == ["result"]
    assert document["policy"] == {"period_ms": 10}
    assert document["inputs"][0]["depth"] == 1
    assert document["outputs"][0]["promise_within_ms"] is None


def test_two_input_one_output_metadata_matches_handwritten_oracle():
    schemas = _schema_set()

    @cerulion.node(period_ms=25)
    class Mixer:
        left = cerulion.input("Probe", depth=1, backpressure="drop_oldest")
        right = cerulion.input("Probe", depth=2, backpressure="block")
        result = cerulion.output("Probe")

        def tick(self):
            self.result.value = self.left.value + self.right.value

    assert json.loads(Mixer.__cerulion_info__(schemas)) == {
        "inputs": [
            {
                "name": "left",
                "schema": "Probe",
                "schema_hash": 5093796653891464803,
                "depth": 1,
                "backpressure": "drop_oldest",
            },
            {
                "name": "right",
                "schema": "Probe",
                "schema_hash": 5093796653891464803,
                "depth": 2,
                "backpressure": "block",
            },
        ],
        "outputs": [
            {
                "name": "result",
                "schema": "Probe",
                "schema_hash": 5093796653891464803,
                "max_slice_len_default": 44,
                "promise_within_ms": None,
                "wire_fixed_size": 4,
            }
        ],
        "policy": {"period_ms": 25},
    }


@pytest.mark.parametrize("kwargs", [{"period_ms": 1, "trigger": "x"}, {"period_ms": 1, "sync_window_ms": 2}])
def test_invalid_policy_combination_is_rejected(kwargs):
    with pytest.raises((TypeError, ValueError)):
        decorator = cerulion.node(**kwargs)
        @decorator
        class Invalid:
            def tick(self):
                pass


def test_no_policy_without_trigger_is_rejected():
    with pytest.raises(
        TypeError,
        match=(
            r"^no trigger policy: mark an input with trigger=True, or specify "
            r"period_ms or sync_window_ms$"
        ),
    ):

        @cerulion.node()
        class External:
            inp = cerulion.input("Probe")

            def tick(self):
                pass


def test_single_trigger_input_infers_data_policy():
    @cerulion.node()
    class Triggered:
        inp = cerulion.input("Probe", trigger=True)

        def tick(self):
            pass

    assert Triggered.__cerulion_policy__ == {
        "data_trigger": {"input_name": "inp"}
    }


def test_node_imports_are_private_to_the_active_node_directory(tmp_path, monkeypatch):
    from cerulion import _node

    isolation = _node._NodeImports()
    monkeypatch.setattr(_node, "_IMPORTS", isolation)
    monkeypatch.delitem(sys.modules, "helpers", raising=False)
    monkeypatch.delitem(sys.modules, "helpers.sub", raising=False)
    first = tmp_path / "first"
    second = tmp_path / "second"
    # The first type's helper is a PACKAGE with a submodule; the second's a
    # plain module of the same top-level name.
    (first / "helpers").mkdir(parents=True)
    (first / "helpers" / "__init__.py").write_text("VALUE = 1\n")
    (first / "helpers" / "sub.py").write_text("VALUE = 10\n")
    second.mkdir()
    (second / "helpers.py").write_text("VALUE = 2\n")
    # Neither directory is on sys.path: the active node directory alone
    # resolves a sibling import, ahead of every path entry.
    try:
        assert _node._activate_node_dir(str(first)) == []
        import helpers as first_helpers
        import helpers.sub as first_sub

        assert (first_helpers.VALUE, first_sub.VALUE) == (1, 10)
        assert isolation.names[str(first)] == {"helpers"}

        # The switch stashes the first type's package AND its submodule, and
        # the second type's import loads its own file, not the cached one.
        assert _node._activate_node_dir(str(second)) == []
        assert "helpers" not in sys.modules and "helpers.sub" not in sys.modules
        import helpers as second_helpers

        assert second_helpers.VALUE == 2

        # Switching back restores the first type's module objects themselves.
        isolation.activate(str(first))
        import helpers as again
        import helpers.sub as again_sub

        assert again is first_helpers and again_sub is first_sub

        # Loading the first type afresh forgets its modules, the submodule
        # too: the next import reads the files again.
        assert _node._activate_node_dir(str(first)) == ["helpers", "helpers.sub"]
        import helpers as reloaded

        assert reloaded is not first_helpers and reloaded.VALUE == 1
    finally:
        if isolation.installed:
            sys.meta_path.remove(isolation)
        monkeypatch.delitem(sys.modules, "helpers", raising=False)
        monkeypatch.delitem(sys.modules, "helpers.sub", raising=False)


def test_a_further_instance_of_a_node_type_keeps_its_modules(tmp_path, monkeypatch):
    from cerulion import _node

    isolation = _node._NodeImports()
    monkeypatch.setattr(_node, "_IMPORTS", isolation)
    monkeypatch.delitem(sys.modules, "helpers", raising=False)
    node_dir = tmp_path / "node"
    node_dir.mkdir()
    (node_dir / "helpers.py").write_text("VALUE = 1\n")
    try:
        assert _node._activate_node_dir(str(node_dir)) == []
        import helpers as first_instance

        # A second instance of the running type (forget=False) imports the
        # module the first one holds; the next first instance reloads it.
        assert _node._activate_node_dir(str(node_dir), False) == []
        import helpers as second_instance

        assert second_instance is first_instance
        assert _node._activate_node_dir(str(node_dir)) == ["helpers"]
        import helpers as reloaded

        assert reloaded is not first_instance
    finally:
        if isolation.installed:
            sys.meta_path.remove(isolation)
        monkeypatch.delitem(sys.modules, "helpers", raising=False)


def test_a_cached_foreign_module_is_displaced_while_a_sibling_shadows_it(
    tmp_path, monkeypatch
):
    from cerulion import _node

    isolation = _node._NodeImports()
    monkeypatch.setattr(_node, "_IMPORTS", isolation)
    monkeypatch.delitem(sys.modules, "helpers", raising=False)
    monkeypatch.delitem(sys.modules, "helpers.sub", raising=False)
    monkeypatch.delitem(sys.modules, "nothing", raising=False)
    # `helpers` is cached by other code before any node runs: a package with
    # a submodule, from a directory that is NOT a node directory.
    elsewhere = tmp_path / "elsewhere"
    (elsewhere / "helpers").mkdir(parents=True)
    (elsewhere / "helpers" / "__init__.py").write_text("VALUE = 'foreign'\n")
    (elsewhere / "helpers" / "sub.py").write_text("VALUE = 'foreign sub'\n")
    monkeypatch.syspath_prepend(str(elsewhere))
    import helpers as foreign
    import helpers.sub as foreign_sub

    node_dir = tmp_path / "node"
    node_dir.mkdir()
    (node_dir / "helpers.py").write_text("VALUE = 'own'\n")
    # A bare directory beside node.py is a namespace portion, which a cached
    # regular module outranks: it displaces nothing.
    (node_dir / "nothing").mkdir()
    monkeypatch.setitem(sys.modules, "nothing", foreign)
    try:
        assert _node._activate_node_dir(str(node_dir)) == []
        assert "helpers" not in sys.modules and "helpers.sub" not in sys.modules
        assert sys.modules["nothing"] is foreign
        import helpers as own

        assert own.VALUE == "own" and own is not foreign

        # Deactivating gives the cached foreign package and submodule back.
        isolation.activate(str(tmp_path / "other"))
        import helpers as restored
        import helpers.sub as restored_sub

        assert restored is foreign and restored_sub is foreign_sub

        # Back on the node, its own module is the one in place again, and
        # away from it the foreign one comes back a second time: the stash
        # never overwrote it.
        isolation.activate(str(node_dir))
        import helpers as own_again

        assert own_again is own
        isolation.activate(str(tmp_path / "other"))
        import helpers as restored_again

        assert restored_again is foreign

        # Forgetting the node while it is active (a reload) drops its own
        # stash and leaves the restored foreign module alone: away from the
        # node the very same object is still cached.
        isolation.activate(str(node_dir))
        assert _node._activate_node_dir(str(node_dir)) == ["helpers"]
        import helpers as reloaded

        assert reloaded is not own and reloaded.VALUE == "own"
        isolation.activate(str(tmp_path / "other"))
        import helpers as foreign_after_reload

        assert foreign_after_reload is foreign
    finally:
        if isolation.installed:
            sys.meta_path.remove(isolation)
        monkeypatch.delitem(sys.modules, "helpers", raising=False)
        monkeypatch.delitem(sys.modules, "helpers.sub", raising=False)


def test_sync_policy_requires_two_trigger_inputs():
    with pytest.raises(
        TypeError,
        match=(
            r"^sync_window_ms aligns two or more inputs: mark each one with "
            r"input\(trigger=True\)$"
        ),
    ):

        @cerulion.node(sync_window_ms=10)
        class Lonely:
            left = cerulion.input("Probe", trigger=True)
            right = cerulion.input("Probe")

            def tick(self):
                pass

    @cerulion.node(sync_window_ms=10)
    class Pair:
        left = cerulion.input("Probe", trigger=True)
        right = cerulion.input("Probe", trigger=True)

        def tick(self):
            pass

    assert Pair.__cerulion_policy__ == {"sync_window_ms": 10}


def test_multiple_trigger_inputs_require_sync_policy():
    with pytest.raises(
        TypeError, match=r"^multiple trigger inputs require sync_window_ms$"
    ):

        @cerulion.node()
        class Synchronized:
            left = cerulion.input("Probe", trigger=True)
            right = cerulion.input("Probe", trigger=True)

            def tick(self):
                pass


@pytest.mark.parametrize("value", ["false", 1, 0, None])
def test_input_trigger_must_be_a_bool(value):
    with pytest.raises(TypeError) as error:
        cerulion.input("Probe", trigger=value)
    assert str(error.value) == f"trigger must be True or False, got {value!r}"


def test_trigger_inputs_are_rejected_under_a_period_policy():
    with pytest.raises(TypeError) as error:

        @cerulion.node(period_ms=10)
        class Mixed:
            inp = cerulion.input("Probe", trigger=True)

            def tick(self):
                pass

    assert str(error.value) == (
        "cannot combine input(trigger=True) with period_ms: trigger inputs "
        "define a data-driven policy, which conflicts with a time-driven one"
    )


def test_explicit_trigger_conflicting_with_a_marked_input_is_rejected():
    with pytest.raises(TypeError) as error:

        @cerulion.node(trigger="left")
        class Conflicting:
            left = cerulion.input("Probe")
            right = cerulion.input("Probe", trigger=True)

            def tick(self):
                pass

    assert str(error.value) == (
        "node(trigger='left') conflicts with input(trigger=True) on right"
    )


def test_missing_tick_and_reserved_host_methods_are_rejected():
    with pytest.raises(TypeError):

        @cerulion.node(period_ms=1)
        class Missing:
            pass

    with pytest.raises(TypeError):

        @cerulion.node(period_ms=1)
        class Reserved:
            def tick(self):
                pass

            def now_ns(self):
                pass


@pytest.mark.parametrize("depth", [0, 65, True, "1"])
def test_depth_validation(depth):
    with pytest.raises(ValueError):
        cerulion.input("Probe", depth=depth)


def test_depth_64_is_accepted():
    port = cerulion.input("Probe", depth=64)

    @cerulion.node(period_ms=1)
    class Deep:
        inp = port

        def tick(self):
            pass

    assert json.loads(Deep.__cerulion_info__(_schema_set()))["inputs"][0]["depth"] == 64


def test_runtime_reserved_port_names_are_rejected():
    for name in ("_cer_ctx", "__cerulion_ports__", "__", "___"):
        with pytest.raises(TypeError, match=rf"reserved port name: {name}"):
            cerulion.node(period_ms=1)(
                type(
                    "Reserved",
                    (),
                    {name: cerulion.input("Probe"), "tick": lambda self: None},
                )
            )

    cerulion.node(period_ms=1)(
        type(
            "Normal",
            (),
            {"normal": cerulion.input("Probe"), "tick": lambda self: None},
        )
    )


@pytest.mark.parametrize(
    ("factory", "argument", "name"),
    [
        (cerulion.node, "period_ms", "period_ms"),
        (cerulion.node, "sync_window_ms", "sync_window_ms"),
        (cerulion.node, "tick_within_ms", "tick_within_ms"),
        (cerulion.node, "throttle_ms", "throttle_ms"),
        (cerulion.input, "expect_within_ms", "expect_within_ms"),
        (cerulion.output, "promise_within_ms", "promise_within_ms"),
    ],
)
@pytest.mark.parametrize("value", [0, -1, True, 1.5])
def test_timing_values_must_be_positive_integers(factory, argument, name, value):
    with pytest.raises(ValueError, match=f"{name} must be a positive integer"):
        factory("Probe", **{argument: value}) if factory is not cerulion.node else factory(**{argument: value})


def test_timing_values_round_trip():
    schemas = _schema_set()

    @cerulion.node(period_ms=1, tick_within_ms=2, throttle_ms=3)
    class Timed:
        inp = cerulion.input("Probe", expect_within_ms=4)
        out = cerulion.output("Probe", promise_within_ms=5)

        def tick(self):
            pass

    document = json.loads(Timed.__cerulion_info__(schemas))
    assert document["inputs"][0]["expect_within_ms"] == 4
    assert document["outputs"][0]["promise_within_ms"] == 5
    assert document["policy"] == {"period_ms": 1}
    assert document["tick_within_ms"] == 2
    assert document["throttle_ms"] == 3


def test_backpressure_validation():
    with pytest.raises(ValueError):
        cerulion.input("Probe", backpressure="unknown")


def test_workspace_fallback_requires_explicit_schema_set(monkeypatch):
    monkeypatch.delenv("CERULION_WORKSPACE", raising=False)

    @cerulion.node(period_ms=1)
    class NoWorkspace:
        inp = cerulion.input("Probe")

        def tick(self):
            pass

    with pytest.raises(RuntimeError, match="pass a SchemaSet"):
        NoWorkspace.__cerulion_info__()


def test_rust_period_node_metadata_matches_python_declaration():
    target_dir = os.environ.get("CERULION_ROOT_TARGET_DIR")
    if not target_dir:
        pytest.skip("set CERULION_ROOT_TARGET_DIR to run Rust/Python metadata parity")
    candidates = list(Path(target_dir).rglob("libtest_node_macro_period_cdylib" + DYLIB))
    if not candidates:
        pytest.skip(
            "libtest_node_macro_period_cdylib" + DYLIB + " not found; build it with "
            "cargo build -p test_node_macro_period_cdylib"
        )

    library = ctypes.CDLL(str(candidates[0]))
    library.cerulion_node_info.restype = ctypes.c_char_p
    rust_info = json.loads(library.cerulion_node_info().decode("utf-8"))

    schemas = cerulion.SchemaSet()
    assert schemas.add_rosmsg(
        "float64 x\nfloat64 y\nfloat64 z\n", "geometry_msgs/Vector3"
    ) == []

    @cerulion.node(period_ms=50)
    class PeriodNode:
        cmd = cerulion.output(
            "geometry_msgs/Vector3", max_slice_len_default=64
        )

        def tick(self):
            pass

    python_info = json.loads(PeriodNode.__cerulion_info__(schemas))
    assert python_info["outputs"][0].pop("schema") == "geometry_msgs/Vector3"
    # Only a #[cerulion_node] (macro) node needs a publisher for every output;
    # a Python node takes one only when it writes, so its info omits the key.
    assert rust_info.pop("publisher_for_every_output") is True
    assert "publisher_for_every_output" not in python_info
    assert rust_info == python_info


def test_fixture_info_bytes_match_python_declarations(monkeypatch):
    root = Path(__file__).parents[1] / "fixtures" / "pynodes"
    fixtures = [
        (name, root / name, root / name, root / name)
        for name in ("counter", "doubler", "wrongmeta", "varlen")
    ]
    fixtures.append(("errors", root / "errors", root / "errors",
                     root / "errors" / "nodes" / "errors"))
    fixtures.extend(
        (f"shared_{name}", root / "shared", root / "shared" / "nodes" / name,
         root / "shared" / "nodes" / name)
        for name in ("counter", "doubler", "errors")
    )
    fixtures.extend(
        (f"parity_{name}", root / "parity", root / "parity" / "nodes" / name,
         root / "parity" / "nodes" / name)
        for name in (
            "core", "events", "fast", "fifo", "latest", "slow", "unbounded",
            "stateful", "custom", "accumulate",
        )
    )
    for name, workspace, crate_dir, node_dir in fixtures:
        monkeypatch.setenv("CERULION_WORKSPACE", str(workspace))
        # A fixture's `node.py` imports its sibling `helpers.py` the way the
        # embedded host and `node build` resolve it: from the node directory.
        # Each fixture has its own, so the previous one's must not be served.
        monkeypatch.syspath_prepend(str(node_dir))
        monkeypatch.delitem(sys.modules, "helpers", raising=False)
        source = (crate_dir / "src/lib.rs").read_text()
        match = re.search(r'static INFO_BYTES: &\[u8\] = b"((?:\\.|[^"])*)\\0";', source)
        assert match, name
        info_text = match.group(1).replace(r"\"", '"').replace(r"\\", "\\")
        info = json.loads(info_text)
        marker = re.search(r"^// CERULION:PORT_SCHEMAS (.+)$", source, re.MULTILINE)
        assert marker, name
        port_schemas = json.loads(marker.group(1))
        for section in ("inputs", "outputs"):
            for port in info[section]:
                port["schema"] = port_schemas[section][port["name"]]

        spec = importlib.util.spec_from_file_location(
            f"fixture_node_{name}", node_dir / "node.py"
        )
        module = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        # As the embedded host loads a node: its node directory active and
        # `cerulion.msgs` bound to its workspace before `node.py` runs, so
        # each fixture's `Probe` is its own workspace's.
        cerulion._node._activate_node_dir(str(node_dir))
        try:
            cerulion.msgs._bind_workspace(str(workspace))
            spec.loader.exec_module(module)
        finally:
            cerulion._node._IMPORTS.forget(str(node_dir))
        classes = [
            value
            for value in vars(module).values()
            if isinstance(value, type) and hasattr(value, "__cerulion_info__")
        ]
        assert len(classes) == 1
        declared = json.loads(classes[0].__cerulion_info__())
        # The baked host spec is the declaration's, byte for byte; a library
        # built without one declares no state and no accumulate input.
        host_spec = re.search(r'static HOST_SPEC: &\[u8\] = b"((?:\\.|[^"])*)\\0";', source)
        if host_spec:
            baked = host_spec.group(1).replace(r"\"", '"').replace(r"\\", "\\")
            assert baked == classes[0].__cerulion_host_spec__(), name
        else:
            assert json.loads(classes[0].__cerulion_host_spec__())["state_fields"] == [], name
        if name == "wrongmeta":
            stale_hash = info["outputs"][0]["schema_hash"]
            info["outputs"][0]["schema_hash"] = declared["outputs"][0]["schema_hash"]
            assert info == declared
            assert stale_hash != declared["outputs"][0]["schema_hash"]
        else:
            assert info == declared


def test_output_limit_smaller_than_the_fixed_frame_is_rejected():
    schemas = cerulion.SchemaSet()
    assert schemas.add_rosmsg(
        "float64 x\nfloat64 y\nfloat64 z\n", "geometry_msgs/Vector3"
    ) == []

    @cerulion.node(period_ms=50)
    class TooSmall:
        cmd = cerulion.output("geometry_msgs/Vector3", max_slice_len_default=63)

        def tick(self):
            pass

    with pytest.raises(ValueError) as error:
        TooSmall.__cerulion_info__(schemas)
    assert str(error.value) == (
        "output 'cmd': max_slice_len_default 63 is smaller than the 64-byte "
        "geometry_msgs/Vector3 frame"
    )


def test_output_limit_counts_alignment_padding_before_variable_fields():
    """uint32 id + uint64[] v: 40 header + 4 fixed + 8 offset entry = 52,
    padded to the 8-byte element boundary = 56 bytes even with `v` empty."""
    schemas = cerulion.SchemaSet()
    assert schemas.add_rosmsg("uint32 id\nuint64[] v\n", "pkg/Padded") == []

    def declare(limit):
        @cerulion.node(period_ms=50)
        class Padded:
            out = cerulion.output("pkg/Padded", max_slice_len_default=limit)

            def tick(self):
                pass

        return Padded

    with pytest.raises(ValueError) as error:
        declare(55).__cerulion_info__(schemas)
    assert str(error.value) == (
        "output 'out': max_slice_len_default 55 is smaller than the 56-byte "
        "pkg/Padded frame"
    )
    info = json.loads(declare(56).__cerulion_info__(schemas))
    assert info["outputs"][0]["max_slice_len_default"] == 56


class _Clocks:
    """A host context stand-in for declaration tests that build a node
    runtime without a host: fixed clocks, no environment."""

    def now_ns(self):
        return 7

    def virt_ns(self):
        return 7

    def ext_ns(self):
        return None

    def real_ns(self):
        return 11

    def env(self, name, default=None):
        return default

    def request_shutdown(self):
        return None


def _declare_params():
    @cerulion.node(period_ms=10)
    class Tuned:
        count = cerulion.param("u32", default=50, min=1, max=1000)
        gain = cerulion.param(default=1.5, min=0.0, max=20.0)
        ratio = cerulion.param("f32", default=0.25)
        enabled = cerulion.param(default=True)
        label = cerulion.param(default="left", description="which side")
        big = cerulion.param(default=-5)

        def __init__(self):
            self.count_in_init = self.count

        def init(self, ctx):
            self.count_in_node_init = self.count

        def tick(self):
            pass

    return Tuned


def test_params_emit_param_specs_and_infer_their_types():
    document = json.loads(_declare_params().__cerulion_info__(_schema_set()))
    assert document["params"] == [
        {"name": "count", "type": "u32", "default": 50, "min": 1, "max": 1000},
        {"name": "gain", "type": "f64", "default": 1.5, "min": 0.0, "max": 20.0},
        {"name": "ratio", "type": "f32", "default": 0.25},
        {"name": "enabled", "type": "bool", "default": True},
        {"name": "label", "type": "String", "default": "left", "description": "which side"},
        {"name": "big", "type": "i64", "default": -5},
    ]


def test_a_node_without_params_emits_no_params_key():
    @cerulion.node(period_ms=10)
    class Plain:
        def tick(self):
            pass

    assert "params" not in json.loads(Plain.__cerulion_info__(_schema_set()))


def test_runtime_binds_host_values_before_the_class_init_and_refuses_assignment():
    Tuned = _declare_params()
    runtime = cerulion._Runtime(Tuned, _Clocks(), _schema_set(), params={"count": 7})
    node = runtime.instance
    assert (node.count_in_init, node.count_in_node_init, node.count) == (7, 7, 7)
    assert (node.gain, node.label, node.enabled) == (1.5, "left", True)
    with pytest.raises(AttributeError, match=r"^param 'count' is fixed for the run"):
        node.count = 8
    assert node.count == 7


def test_a_node_built_outside_the_host_reads_param_defaults():
    node = _declare_params()()
    assert (node.count, node.gain, node.ratio, node.label) == (50, 1.5, 0.25, "left")
    assert isinstance(type(node).__dict__["count"], cerulion.Param)


@pytest.mark.parametrize(
    ("args", "kwargs", "error", "message"),
    [
        (("u32",), {"default": True}, TypeError, "default of a u32 param must be an int, got True"),
        ((), {"default": 2, "min": True}, TypeError, "min of a i64 param must be an int, got True"),
        (("f64",), {"default": 2}, TypeError, "default of a f64 param must be a float, got 2; write 2.0"),
        (("f64",), {"default": float("nan")}, ValueError, "default of a f64 param must be finite, got nan"),
        ((), {"default": 1.0, "max": float("inf")}, ValueError, "max of a f64 param must be finite, got inf"),
        (("u8",), {"default": 256}, ValueError, "default 256 does not fit u8 (0 to 255)"),
        (("i8",), {"default": -129}, ValueError, "default -129 does not fit i8 (-128 to 127)"),
        ((), {"default": 1 << 63}, ValueError, "does not fit i64"),
        (("f32",), {"default": 1e39}, ValueError, "default 1e+39 does not fit f32"),
        (("bool",), {"default": 1}, TypeError, "default of a bool param must be True or False, got 1"),
        (("String",), {"default": 3}, TypeError, "default of a String param must be a str, got 3"),
        ((), {"default": True, "min": False}, TypeError, "`min` is not accepted on a bool param"),
        ((), {"default": "a", "max": "b"}, TypeError, "`max` is not accepted on a String param"),
        ((), {"default": 5, "min": 9, "max": 1}, ValueError, "min 9 is greater than max 1"),
        ((), {"default": 50, "min": 1, "max": 10}, ValueError, "default 50 is outside the bounds min=1, max=10"),
        (("u33",), {"default": 1}, ValueError, "unknown param type 'u33'"),
        ((), {"default": [1]}, TypeError, "cannot infer a param type from default [1]"),
        ((), {"default": 1, "description": 5}, TypeError, "description must be a str, got 5"),
        ((), {"default": 1.0, "live": True}, TypeError, "param(live=...) is reserved for the live tier"),
        ((), {"default": 1, "unit": "m"}, TypeError, "unexpected keyword argument 'unit'"),
    ],
)
def test_param_declarations_the_graph_loader_would_refuse_are_refused(args, kwargs, error, message):
    with pytest.raises(error) as raised:
        cerulion.param(*args, **kwargs)
    assert message in str(raised.value)


def test_f32_bounds_take_the_f32_range_and_u64_takes_its_full_width():
    assert cerulion.param("f32", default=3.4028234663852886e38).default == 3.4028234663852886e38
    assert cerulion.param("u64", default=(1 << 64) - 1).default == (1 << 64) - 1


def test_reserved_param_names_are_rejected():
    with pytest.raises(TypeError, match=r"^reserved param name: _cer_gain$"):
        cerulion.node(period_ms=1)(
            type("Reserved", (), {"_cer_gain": cerulion.param(default=1.0), "tick": lambda self: None})
        )


def test_consume_is_emitted_beside_the_trigger_mark():
    schemas = _schema_set()

    @cerulion.node()
    class Marked:
        cam = cerulion.input("Probe", trigger=True, consume="latest")

        def tick(self):
            pass

    @cerulion.node(trigger="cam")
    class Named:
        cam = cerulion.input("Probe", consume="fifo")

        def tick(self):
            pass

    for cls, consume in ((Marked, "latest"), (Named, "fifo")):
        document = json.loads(cls.__cerulion_info__(schemas))
        assert document["inputs"] == [
            {
                "name": "cam",
                "schema": "Probe",
                "schema_hash": 5093796653891464803,
                "trigger": True,
                "consume": consume,
            }
        ]
        assert document["policy"] == {"data_trigger": {"input_name": "cam"}}


def test_consume_requires_a_trigger_input_and_latest_a_data_trigger_node():
    with pytest.raises(ValueError, match=r"^consume must be 'fifo' or 'latest', got 'lifo'$"):
        cerulion.input("Probe", consume="lifo")
    with pytest.raises(TypeError, match=r"^input 'ctx': consume applies only to a trigger input"):

        @cerulion.node(trigger="cam")
        class Plain:
            cam = cerulion.input("Probe")
            ctx = cerulion.input("Probe", consume="fifo")

            def tick(self):
                pass

    for policy in ({"sync_window_ms": 5}, {"unbounded_sync": True}):
        with pytest.raises(TypeError, match=r"^input 'left': consume='latest' applies only"):

            @cerulion.node(**policy)
            class Aligned:
                left = cerulion.input("Probe", trigger=True, consume="latest")
                right = cerulion.input("Probe", trigger=True)

                def tick(self):
                    pass

    @cerulion.node(unbounded_sync=True)
    class FifoAligned:
        left = cerulion.input("Probe", trigger=True, consume="fifo")
        right = cerulion.input("Probe", trigger=True)

        def tick(self):
            pass

    assert json.loads(FifoAligned.__cerulion_info__(_schema_set()))["inputs"][0]["consume"] == "fifo"


def test_unbounded_sync_emits_its_policy_and_aligns_two_trigger_inputs():
    @cerulion.node(unbounded_sync=True)
    class Pair:
        left = cerulion.input("Probe", trigger=True)
        right = cerulion.input("Probe", trigger=True)

        def tick(self):
            pass

    assert json.loads(Pair.__cerulion_info__(_schema_set()))["policy"] == {"unbounded_sync": True}
    with pytest.raises(
        TypeError,
        match=r"^unbounded_sync aligns two or more inputs: mark each one with input\(trigger=True\)$",
    ):

        @cerulion.node(unbounded_sync=True)
        class Lonely:
            left = cerulion.input("Probe", trigger=True)
            right = cerulion.input("Probe")

            def tick(self):
                pass


@pytest.mark.parametrize(
    "kwargs",
    [
        {"unbounded_sync": True, "period_ms": 1},
        {"unbounded_sync": True, "trigger": "left"},
        {"unbounded_sync": True, "sync_window_ms": 2},
    ],
)
def test_unbounded_sync_excludes_every_other_policy(kwargs):
    with pytest.raises(TypeError, match=r"^exactly one scheduling policy must be selected$"):
        cerulion.node(**kwargs)


@pytest.mark.parametrize("name", ["unbounded_sync", "allow_non_deterministic", "uses_live_io"])
def test_node_flags_must_be_bools(name):
    with pytest.raises(TypeError, match=rf"^{name} must be True or False, got 1$"):
        cerulion.node(period_ms=1, **{name: 1})


def test_lint_flags_mark_the_class_and_stay_out_of_the_node_info():
    @cerulion.node(period_ms=10, allow_non_deterministic=True, uses_live_io=True)
    class Live:
        def tick(self):
            pass

    @cerulion.node(period_ms=10)
    class Default:
        def tick(self):
            pass

    assert Live.__cerulion_lint_flags__ == {"allow_non_deterministic": True, "uses_live_io": True}
    assert Default.__cerulion_lint_flags__ == {"allow_non_deterministic": False, "uses_live_io": False}
    assert Live.__cerulion_info__(_schema_set()) == Default.__cerulion_info__(_schema_set())


@pytest.mark.parametrize("name", ["virt_ns", "ext_ns", "real_ns"])
def test_clock_names_are_reserved_for_the_host(name):
    with pytest.raises(TypeError, match=rf"^reserved method name: {name}$"):
        cerulion.node(period_ms=1)(type("Clocked", (), {name: lambda self: 0, "tick": lambda self: None}))
    # A port a base class declares is not in the node's own namespace, so the
    # port check, not the method check, refuses it.
    base = type("Ports", (), {name: cerulion.input("Probe")})
    with pytest.raises(TypeError, match=rf"^reserved port name: {name}$"):
        cerulion.node(period_ms=1)(type("Clocked", (base,), {"tick": lambda self: None}))


def test_every_clock_reaches_the_node_through_its_context():
    @cerulion.node(period_ms=10)
    class Clocked:
        def tick(self):
            pass

    node = cerulion._Runtime(Clocked, _Clocks(), _schema_set()).instance
    assert (node.now_ns(), node.virt_ns(), node.ext_ns(), node.real_ns()) == (7, 7, None, 11)
    assert isinstance(node._cer_ctx, cerulion.NodeContext)
    assert not isinstance(object(), cerulion.NodeContext)


def test_node_errors_map_to_the_stable_abi_kinds():
    from cerulion._errors import _error_kind

    cases = [
        (cerulion.LogicNodeError, 1),
        (cerulion.InvalidInputError, 2),
        (cerulion.FatalNodeError, 3),
        (cerulion.NodeError, 4),
        (cerulion.TransportNodeError, 5),
        (cerulion.IoNodeError, 6),
    ]
    for cls, code in cases:
        assert issubclass(cls, cerulion.CerulionError)
        assert _error_kind(cls("boom")) == code

    class Lost(cerulion.FatalNodeError, cerulion.IoNodeError):
        pass

    assert _error_kind(Lost("both")) == 3
    assert _error_kind(RuntimeError("untyped")) is None


def _wire_schemas():
    schemas = cerulion.SchemaSet()
    assert schemas.add_yaml(
        "schemas:\n  Inner:\n    fields:\n      int32 x: {}\n"
        "  Outer:\n    fields:\n      int64 value: {}\n      Inner inner: {}\n"
    ) == []
    return schemas


def test_a_record_message_reads_its_wire_header_and_a_nested_one_does_not():
    from cerulion._typed import _encode_message

    schemas = _wire_schemas()
    raw = _encode_message(schemas, "Outer", {"value": 9, "inner": {"x": 3}}, 123_456)
    raw[20:24] = (17).to_bytes(4, "little")
    record = cerulion.Record(raw)
    message = record.view("Outer", schemas=schemas)
    # 40-byte header + int64 value + int32 inner.x, padded to the int64's
    # 8-byte alignment: a 16-byte body.
    assert message.wire_header() == cerulion.WireHeader(
        schema_hash=schemas.schema_hash("Outer"),
        total_size=56,
        sequence=17,
        timestamp_ns=123_456,
        step_tag=0,
    )
    assert (message.wire_sequence(), message.wire_timestamp_ns()) == (17, 123_456)
    with pytest.raises(ValueError, match=r"^a nested message has no wire header of its own"):
        message.inner.wire_header()


def test_a_locally_encoded_message_has_no_wire_header():
    from cerulion._typed import _view

    schemas = _wire_schemas()
    layout = schemas.layout("Outer")
    message = _view(bytearray(layout.fixed_size), layout, schemas)
    with pytest.raises(ValueError, match=r"^a loaned or locally encoded message has no received wire header$"):
        message.wire_header()


def test_a_subscriber_frame_message_reads_the_publisher_stamps(session):
    from conftest import unique_topic

    schemas = _wire_schemas()
    topic = unique_topic("wire-header")
    publisher = session.publisher(topic, schema="Outer", schemas=schemas)
    subscriber = session.subscriber(topic, schema="Outer", schemas=schemas)
    publisher.publish({"value": 4, "inner": {"x": 1}}, timestamp_ns=987)
    frame = subscriber.receive(2000)
    assert frame is not None
    header = frame.view().wire_header()
    assert header == cerulion.WireHeader(
        frame.schema_hash, frame.total_size, frame.sequence, 987, frame.step_tag
    )
    frame.release()
    with pytest.raises(cerulion.ReleasedFrame):
        frame.view().wire_header()


def test_event_types_are_frozen_with_the_rust_event_fields():
    import dataclasses

    fields = {
        cerulion.BackpressureEvent: [
            "policy", "input_name", "count_total", "count_in_regime", "dropped",
            "regime_started_at_ns", "buffer_capacity",
        ],
        cerulion.ExpectWithinEvent: [
            "input_name", "expect_within_ms", "elapsed_ms", "count_total", "missed_at_ns",
        ],
        cerulion.PromiseWithinEvent: [
            "output_name", "promise_within_ms", "elapsed_ms", "count_total", "missed_at_ns",
        ],
        cerulion.LivelinessEvent: [
            "input_name", "state", "cause", "count_total", "changed_at_ns", "publisher_count",
        ],
    }
    for cls, names in fields.items():
        assert [field.name for field in dataclasses.fields(cls)] == names
        event = cls(**{name: 0 for name in names})
        with pytest.raises(dataclasses.FrozenInstanceError):
            event.count_total = 1


def _event_node(**handlers):
    namespace = {
        "trig": cerulion.input("Probe", trigger=True, expect_within_ms=20),
        "samp": cerulion.input("Probe"),
        "out": cerulion.output("Probe", promise_within_ms=25),
        "tick": lambda self: None,
    }
    namespace.update(handlers)
    return cerulion.node()(type("Reactive", (), namespace))


def test_event_handlers_are_recorded_in_declaration_order_with_their_ports():
    class Base:
        @cerulion.on_event(cerulion.LivelinessEvent, input="samp")
        def on_live(self, event):
            pass

    @cerulion.node()
    class Reactive(Base):
        trig = cerulion.input("Probe", trigger=True, expect_within_ms=20)
        samp = cerulion.input("Probe")
        out = cerulion.output("Probe", promise_within_ms=25)

        @cerulion.on_event(cerulion.PromiseWithinEvent, output="out")
        def on_promise(self, event):
            pass

        @cerulion.on_event(cerulion.BackpressureEvent, input="samp")
        def on_backpressure(self, event):
            pass

        @cerulion.on_event(cerulion.ExpectWithinEvent, input="trig")
        def on_expect(self, event):
            pass

        def tick(self):
            pass

    assert Reactive.__cerulion_event_handlers__ == (
        ("liveliness", "samp", "on_live"),
        ("promise_within", "out", "on_promise"),
        ("backpressure", "samp", "on_backpressure"),
        ("expect_within", "trig", "on_expect"),
    )


def test_runtime_dispatch_builds_the_event_the_handler_takes():
    seen = []

    @cerulion.node(period_ms=10)
    class Reactive:
        samp = cerulion.input("Probe")

        @cerulion.on_event(cerulion.LivelinessEvent, input="samp")
        def on_live(self, event):
            seen.append(event)

        def tick(self):
            pass

    runtime = cerulion._Runtime(Reactive, _Clocks(), _schema_set())
    fields = {
        "input_name": "samp", "state": "lost", "cause": "publisher_disconnected",
        "count_total": 2, "changed_at_ns": 50, "publisher_count": 0,
    }
    runtime.on_event("on_live", "liveliness", fields)
    assert seen == [cerulion.LivelinessEvent(**fields)]


@pytest.mark.parametrize(
    ("event", "kwargs", "message"),
    [
        (cerulion.BackpressureEvent, {"output": "out"}, r"^on_event\(BackpressureEvent\) takes input=, not output=$"),
        (cerulion.PromiseWithinEvent, {"input": "trig"}, r"^on_event\(PromiseWithinEvent\) takes output=, not input=$"),
        (cerulion.ExpectWithinEvent, {}, r"^on_event\(ExpectWithinEvent\) needs input='<port name>'$"),
        (cerulion.LivelinessEvent, {"input": ""}, r"^on_event\(LivelinessEvent\) needs input='<port name>'$"),
        (RuntimeError, {"input": "trig"}, r"^on_event\(\) takes BackpressureEvent"),
    ],
)
def test_on_event_refuses_a_port_on_the_wrong_side(event, kwargs, message):
    with pytest.raises(TypeError, match=message):
        cerulion.on_event(event, **kwargs)


def test_on_event_decorates_one_plain_method_taking_self_and_the_event():
    mark = cerulion.on_event(cerulion.LivelinessEvent, input="samp")
    with pytest.raises(TypeError, match=r"must take \(self, event\)$"):
        mark(lambda self: None)
    with pytest.raises(TypeError, match=r"decorates a plain method"):
        mark(staticmethod(lambda event: None))

    @mark
    def handler(self, event):
        pass

    with pytest.raises(TypeError, match=r"already carries an @on_event"):
        cerulion.on_event(cerulion.BackpressureEvent, input="samp")(handler)


@pytest.mark.parametrize(
    ("handlers", "message"),
    [
        ({"h": cerulion.on_event(cerulion.LivelinessEvent, input="nope")(lambda self, e: None)},
         r"^on_event handler 'h': 'nope' is not an input of this node$"),
        ({"h": cerulion.on_event(cerulion.LivelinessEvent, input="out")(lambda self, e: None)},
         r"^on_event handler 'h': 'out' is not an input of this node$"),
        ({"h": cerulion.on_event(cerulion.ExpectWithinEvent, input="samp")(lambda self, e: None)},
         r"^on_event handler 'h': input 'samp' declares no expect_within_ms"),
        ({"h": cerulion.on_event(cerulion.PromiseWithinEvent, output="trig")(lambda self, e: None)},
         r"^on_event handler 'h': 'trig' is not an output of this node$"),
        ({"a": cerulion.on_event(cerulion.BackpressureEvent, input="samp")(lambda self, e: None),
          "b": cerulion.on_event(cerulion.BackpressureEvent, input="samp")(lambda self, e: None)},
         r"^on_event handler 'b': a second BackpressureEvent handler for input 'samp'$"),
        ({"shutdown": cerulion.on_event(cerulion.LivelinessEvent, input="samp")(lambda self, e: None)},
         r"^on_event handler 'shutdown': shutdown\(\) cannot be an event handler$"),
    ],
)
def test_node_refuses_an_event_handler_its_ports_cannot_serve(handlers, message):
    with pytest.raises(TypeError, match=message):
        _event_node(**handlers)


def test_a_promise_handler_needs_a_promised_output():
    with pytest.raises(
        TypeError,
        match=r"^on_event handler 'on_promise': output 'out' declares no promise_within_ms",
    ):

        @cerulion.node(period_ms=10)
        class Unpromised:
            out = cerulion.output("Probe")

            @cerulion.on_event(cerulion.PromiseWithinEvent, output="out")
            def on_promise(self, event):
                pass

            def tick(self):
                pass


class _FakeHostLoan:
    def __init__(self, payload, entries):
        self._payload = payload
        self._entries = entries
        self.discarded = False
        self.exports = 0

    def __buffer__(self, flags):
        self.exports += 1
        return memoryview(self._payload)

    def __release_buffer__(self, view):
        self.exports -= 1

    def variable_entries(self):
        return self._entries

    def discard(self):
        self.discarded = True

    def _check_alive(self):
        if self.discarded:
            raise cerulion.ReleasedFrame("loan is closed")


class _FakeHostTick:
    def __init__(self, schemas, port_schemas):
        self._schemas = schemas
        self._port_schemas = port_schemas
        self.loans = []

    def loan(self, name, var_lens):
        schema_name = self._port_schemas[name]
        layout = self._schemas.layout(schema_name)
        frame = bytearray(self._schemas._native.begin_frame(schema_name, var_lens, 0))
        payload = bytearray(frame[cerulion.WIRE_HEADER_SIZE :])
        table = layout.fixed_size
        entries = []
        for index, field in enumerate(layout.variable_fields):
            start = table + index * 8
            offset = int.from_bytes(payload[start : start + 4], "little")
            length = int.from_bytes(payload[start + 4 : start + 8], "little")
            entries.append((field.name, offset, length))
        loan = _FakeHostLoan(payload, entries)
        self.loans.append((name, schema_name, frame, loan))
        return loan


def _commit_fake(schemas, schema_name, frame, loan):
    raw = bytes(frame[: cerulion.WIRE_HEADER_SIZE]) + bytes(loan._payload)
    return cerulion.Record(raw).view(schema_name, schemas=schemas)


def test_node_publish_and_value_prefill_loan_handle_complex_schemas():
    schemas = cerulion.SchemaSet.builtins()
    JointState = schemas.message_type("sensor_msgs/JointState")
    PoseArray = schemas.message_type("geometry_msgs/PoseArray")
    header = {"stamp": {"sec": 12, "nanosec": 345}, "frame_id": "base_link"}
    retry_exports = []

    @cerulion.node(period_ms=10)
    class TypedWriter:
        joints = cerulion.output(JointState)
        poses = cerulion.output(PoseArray)

        def tick(self):
            try:
                self.publish(
                    "joints",
                    {
                        "header": header,
                        "name": ["hip"],
                        "position": [1.0],
                        "velocity": [0.0],
                        "effort": ["not-a-float"],
                    },
                )
            except cerulion.EncodeError:
                retry_exports.append(tick.loans[0][3].exports)
                self.publish(
                    "joints",
                    {
                        "header": header,
                        "name": ["hip", "knee"],
                        "position": [0.25, -0.5],
                        "velocity": [0.1, -0.2],
                        "effort": [3.0, 4.0],
                    },
                )
            else:
                raise AssertionError("expected EncodeError on invalid effort")
            with pytest.raises(RuntimeError, match="already published"):
                _ = self.joints
            with pytest.raises(RuntimeError, match="already touched"):
                self.publish("joints", {})

            pose_list = [
                {
                    "position": {"x": 1.0, "y": 2.0, "z": 3.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                }
            ]
            self.loan("poses", header=header, poses=pose_list)

    runtime = cerulion._Runtime(TypedWriter, _Clocks(), schemas)
    tick = _FakeHostTick(
        schemas,
        {"joints": "sensor_msgs/JointState", "poses": "geometry_msgs/PoseArray"},
    )
    runtime.begin_tick(tick, [])
    runtime.run_tick()
    touched = runtime.end_tick()
    assert [name for name, _ in touched] == ["joints", "poses"]
    assert retry_exports == [0]
    assert tick.loans[0][3].discarded is True

    by_name = {name: loan for name, loan in touched}
    frames = {loan: (schema_name, frame) for _, schema_name, frame, loan in tick.loans}
    js = _commit_fake(schemas, *frames[by_name["joints"]], by_name["joints"])
    assert js.header.frame_id == "base_link"
    assert (js.header.stamp.sec, js.header.stamp.nanosec) == (12, 345)
    assert list(js.name) == ["hip", "knee"]
    assert list(js.position) == [0.25, -0.5]

    pa = _commit_fake(schemas, *frames[by_name["poses"]], by_name["poses"])
    assert pa.header.frame_id == "base_link"
    assert len(pa.poses) == 1
    assert (pa.poses[0].position.x, pa.poses[0].orientation.w) == (1.0, 1.0)


def test_node_publish_refuses_outside_tick_and_reserves_method_name():
    with pytest.raises(TypeError, match="reserved method name: publish"):

        @cerulion.node(period_ms=10)
        class Bad:
            def publish(self):
                pass

            def tick(self):
                pass

    @cerulion.node(period_ms=10)
    class OutOnly:
        out = cerulion.output("Probe")

        def tick(self):
            pass

    runtime = cerulion._Runtime(OutOnly, _Clocks(), _schema_set())
    with pytest.raises(RuntimeError, match="only valid inside tick"):
        runtime.instance.publish("out", {"value": 1})


def test_on_event_rejects_async_generator_and_outer_staticmethod_or_classmethod():
    mark = cerulion.on_event(cerulion.LivelinessEvent, input="samp")

    async def async_handler(self, event):
        pass

    def gen_handler(self, event):
        yield event

    async def async_gen_handler(self, event):
        yield event

    for bad in (async_handler, gen_handler, async_gen_handler):
        with pytest.raises(TypeError, match="must be a synchronous method"):
            mark(bad)

    for wrapper in (staticmethod, classmethod):
        with pytest.raises(TypeError, match="plain method"):

            @cerulion.node(period_ms=10)
            class Wrapped:
                samp = cerulion.input("Probe")

                @wrapper
                @cerulion.on_event(cerulion.LivelinessEvent, input="samp")
                def handler(self, event):
                    pass

                def tick(self):
                    pass


def test_runtime_honors_metaclass_call_init_return_check_and_closes_inputs_after_tick():
    called = []

    class Meta(type):
        def __call__(cls, *args, **kwargs):
            called.append(cls.__name__)
            return super().__call__(*args, **kwargs)

    @cerulion.node(period_ms=10)
    class Hooked(metaclass=Meta):
        inp = cerulion.input("Probe")
        gain = cerulion.param(default=1.0)

        def __init__(self):
            self.seen_gain = self.gain
            self.seen_now = self.now_ns()

        @cerulion.on_event(cerulion.LivelinessEvent, input="inp")
        def on_live(self, event):
            _ = self.inp

        def tick(self):
            pass

    runtime = cerulion._Runtime(Hooked, _Clocks(), _schema_set(), params={"gain": 4.5})
    assert called == ["Hooked"]
    assert runtime.instance.seen_gain == 4.5
    assert runtime.instance.seen_now == 7

    tick = _FakeHostTick(_schema_set(), {})
    runtime.begin_tick(tick, [None])
    assert runtime.instance.inp is None
    runtime.end_tick()
    with pytest.raises(RuntimeError, match="only valid inside tick"):
        _ = runtime.instance.inp
    with pytest.raises(RuntimeError, match="only valid inside tick"):
        runtime.on_event(
            "on_live",
            "liveliness",
            {
                "input_name": "inp",
                "state": "lost",
                "cause": "publisher_disconnected",
                "count_total": 1,
                "changed_at_ns": 10,
                "publisher_count": 0,
            },
        )

    @cerulion.node(period_ms=10)
    class BadInit:
        def __init__(self):
            return 123

        def tick(self):
            pass

    with pytest.raises(TypeError, match="__init__"):
        cerulion._Runtime(BadInit, _Clocks(), _schema_set())


def test_publish_nested_fixed_encoding_error_allows_retry_in_except():
    schemas = _wire_schemas()
    retry_exports = []

    @cerulion.node(period_ms=10)
    class NestedRetry:
        out = cerulion.output("Outer")

        def tick(self):
            try:
                self.publish("out", {"value": 9, "inner": {}})
            except cerulion.EncodeError:
                retry_exports.append(tick.loans[0][3].exports)
                self.publish("out", {"value": 9, "inner": {"x": 3}})
            else:
                raise AssertionError("expected EncodeError on missing nested field")

    runtime = cerulion._Runtime(NestedRetry, _Clocks(), schemas)
    tick = _FakeHostTick(schemas, {"out": "Outer"})
    runtime.begin_tick(tick, [])
    runtime.run_tick()
    touched = runtime.end_tick()
    assert retry_exports == [0]
    assert tick.loans[0][3].discarded is True
    assert len(touched) == 1
    out_loan = touched[0][1]
    frame = next(f for _, _, f, loan in tick.loans if loan is out_loan)
    msg = _commit_fake(schemas, "Outer", frame, out_loan)
    assert (msg.value, msg.inner.x) == (9, 3)


def test_params_collect_multiple_bases_and_skip_shadowed_descriptors():
    class Gains:
        gain = cerulion.param(default=1.5)

    class Limits:
        limit = cerulion.param("u32", default=10, min=1, max=100)

    @cerulion.node(period_ms=10)
    class Controller(Gains, Limits):
        def tick(self):
            pass

    info = json.loads(Controller.__cerulion_info__(_schema_set()))
    assert [p["name"] for p in info["params"]] == ["limit", "gain"]
    runtime = cerulion._Runtime(
        Controller, _Clocks(), _schema_set(), params={"gain": 2.5, "limit": 20}
    )
    assert (runtime.instance.gain, runtime.instance.limit) == (2.5, 20)

    @cerulion.node(period_ms=10)
    class Shadowed(Gains, Limits):
        gain = 2

        def tick(self):
            pass

    shadow_info = json.loads(Shadowed.__cerulion_info__(_schema_set()))
    assert [p["name"] for p in shadow_info["params"]] == ["limit"]
    shadow_rt = cerulion._Runtime(
        Shadowed, _Clocks(), _schema_set(), params={"limit": 30}
    )
    assert (shadow_rt.instance.gain, shadow_rt.instance.limit) == (2, 30)
