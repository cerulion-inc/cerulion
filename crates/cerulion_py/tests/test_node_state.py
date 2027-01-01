"""Python node state (``cerulion.state``) and accumulate inputs: declaration
grammar, checkpoint/restore protocol, and ``Accumulated`` runtime checks."""

import importlib.util
import json
import re
import struct
import subprocess
import sys
from typing import Any, Optional, Union

import numpy as np
import pytest

import cerulion

PROBE_HASH = 5093796653891464803


def _schema_set():
    schemas = cerulion.SchemaSet()
    assert (
        schemas.add_yaml(
            """\
schemas:
  Probe:
    fields:
      uint32 value: {}
"""
        )
        == []
    )
    return schemas


class _Clocks:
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


def _make(namespace, *, policy=None):
    """A decorated node class built from a class-body namespace."""
    body = {"tick": lambda self: None}
    body.update(namespace)
    cls = type("Probed", (), body)
    return cerulion.node(**(policy or {"period_ms": 10}))(cls)


def _spec_json(spec, **kwargs):
    cls = _make({"f": cerulion.state(spec, **kwargs)})
    return cls.__cerulion_host_spec__()


def _host_spec(type_json):
    return (
        '{"class_name":"Probed","state_fields":[{"name":"f","type":'
        + type_json
        + '}],"custom_state":false,"accumulate_caps":[],"external":false}'
    )


def _runtime(cls, **kwargs):
    return cerulion._Runtime(cls, _Clocks(), _schema_set(), **kwargs)


def _checkpointed(cls, **assigned):
    runtime = _runtime(cls)
    for name, value in assigned.items():
        setattr(runtime.instance, name, value)
    return runtime.checkpoint()




def test_host_spec_matches_the_contract_example_byte_for_byte():
    @cerulion.node(period_ms=10)
    class Stateful:
        tf = cerulion.input("Probe", depth=1)
        acc = cerulion.input("Probe", accumulate=True, cap=8)
        count = cerulion.state("u32")
        handle = cerulion.state(object, reconstruct=True)

        def tick(self):
            pass

    assert Stateful.__cerulion_host_spec__() == (
        '{"class_name":"Stateful",'
        '"state_fields":[{"name":"count","type":{"kind":"u32"}},'
        '{"name":"handle","type":{"kind":"reconstruct"}}],'
        '"custom_state":false,'
        '"accumulate_caps":[null,8],'
        '"external":false}'
    )


_GRAMMAR = [
    (bool, '{"kind":"bool"}'),
    ("bool", '{"kind":"bool"}'),
    (int, '{"kind":"i64"}'),
    ("i8", '{"kind":"i8"}'),
    ("i16", '{"kind":"i16"}'),
    ("i32", '{"kind":"i32"}'),
    ("i64", '{"kind":"i64"}'),
    ("u8", '{"kind":"u8"}'),
    ("u16", '{"kind":"u16"}'),
    ("u32", '{"kind":"u32"}'),
    ("u64", '{"kind":"u64"}'),
    (float, '{"kind":"f64"}'),
    ("f64", '{"kind":"f64"}'),
    ("f32", '{"kind":"f32"}'),
    (str, '{"kind":"string"}'),
    ("str", '{"kind":"string"}'),
    (bytes, '{"kind":"bytes"}'),
    ("bytes", '{"kind":"bytes"}'),
    (list[int], '{"kind":"list","element":{"kind":"i64"}}'),
    (list["u8"], '{"kind":"list","element":{"kind":"u8"}}'),  # pyright: ignore[reportUndefinedVariable]  # noqa: F821
    (
        cerulion.Array[float, 3],
        '{"kind":"array","element":{"kind":"f64"},"len":3}',
    ),
    (
        tuple[int, str],
        '{"kind":"tuple","elements":[{"kind":"i64"},{"kind":"string"}]}',
    ),
    (
        dict[str, list[float]],
        '{"kind":"map","key":{"kind":"string"},"value":{"kind":"list","element":{"kind":"f64"}}}',
    ),
    (
        dict[tuple[int, str], bool],
        '{"kind":"map","key":{"kind":"tuple","elements":[{"kind":"i64"},{"kind":"string"}]},'
        '"value":{"kind":"bool"}}',
    ),
    (set[int], '{"kind":"set","element":{"kind":"i64"}}'),
    (set[bytes], '{"kind":"set","element":{"kind":"bytes"}}'),
    (Optional[int], '{"kind":"option","inner":{"kind":"i64"}}'),
    (int | None, '{"kind":"option","inner":{"kind":"i64"}}'),
    (None | str, '{"kind":"option","inner":{"kind":"string"}}'),
    (Union[int, None], '{"kind":"option","inner":{"kind":"i64"}}'),
    (
        cerulion.NdArray["f64", (2, 2)],
        '{"kind":"nd_array","dtype":"f64","shape":[2,2]}',
    ),
    (cerulion.NdArray[np.float32, 3], '{"kind":"nd_array","dtype":"f32","shape":[3]}'),
    (
        cerulion.NdArray[np.dtype(">i4"), ()],
        '{"kind":"nd_array","dtype":"i32","shape":[]}',
    ),
    (cerulion.NdArray["bool", (0, 4)], '{"kind":"nd_array","dtype":"bool","shape":[0,4]}'),
    (
        list[Optional[cerulion.Array["u8", 2]]],  # noqa: F821
        '{"kind":"list","element":{"kind":"option","inner":'
        '{"kind":"array","element":{"kind":"u8"},"len":2}}}',
    ),
]


@pytest.mark.parametrize("spec,type_json", _GRAMMAR, ids=[row[1] for row in _GRAMMAR])
def test_every_grammar_row_emits_its_dynamic_type_json(spec, type_json):
    assert _spec_json(spec) == _host_spec(type_json)


def test_a_reconstruct_field_accepts_any_spec_unchecked_and_emits_the_reconstruct_kind():
    for spec in (object, "not a type", dict[float, int], tuple[int, ...]):
        assert _spec_json(spec, reconstruct=True) == _host_spec('{"kind":"reconstruct"}')


def test_state_fields_list_base_first_in_declaration_order():
    class Base:
        a = cerulion.state(int)

    @cerulion.node(period_ms=10)
    class Derived(Base):
        b = cerulion.state(str)
        c = cerulion.state(bool)

        def tick(self):
            pass

    assert [field.name for field in Derived.__cerulion_state_fields__] == ["a", "b", "c"]
    assert [item["name"] for item in json.loads(Derived.__cerulion_host_spec__())["state_fields"]] == [
        "a",
        "b",
        "c",
    ]
    assert isinstance(Derived.a, cerulion.State)


def test_info_stays_pure_node_info_and_never_carries_host_spec_keys():
    cls = _make({"f": cerulion.state(int), "acc": cerulion.input("Probe", accumulate=True)})
    document = json.loads(cls.__cerulion_info__(_schema_set()))
    assert sorted(document) == ["inputs", "outputs", "policy"]


def test_host_spec_is_deterministic_across_calls():
    cls = _make({"f": cerulion.state(dict[str, list[int]])})
    assert cls.__cerulion_host_spec__() == cls.__cerulion_host_spec__()


@pytest.mark.parametrize(
    "spec,message",
    [
        ("i128", r"unknown type name 'i128'"),
        ("float", r"unknown type name 'float'"),
        (object, r"is not a supported state type"),
        (list, r"is not a supported state type"),
        (frozenset[int], r"is not a supported state type"),
        (dict[float, int], r"a dict key type must be a bool, an int, a str, bytes or a tuple of those"),
        (dict[list[int], int], r"a dict key type must be"),
        (dict[Optional[int], int], r"a dict key type must be"),
        (dict[tuple[float, int], int], r"a dict key type must be"),
        (set[float], r"a set element type must be"),
        (tuple[int, ...], r"tuple\[T, \.\.\.\] has no fixed length; use list\[T\]"),
        (tuple[()], r"a tuple type needs at least one element"),
        (Union[int, str], r"only Optional\[T\] \(T \| None\) is supported"),
        (int | str | None, r"only Optional\[T\] \(T \| None\) is supported"),
        (cerulion.NdArray["f16", 2], r"NdArray dtype 'f16' is not one of"),
        (cerulion.NdArray[float, 2], r"NdArray dtype .* is not one of"),
        (cerulion.NdArray[np.dtype("c8"), 2], r"NdArray dtype .* is not one of"),
        (cerulion.NdArray["f64", (-1,)], r"NdArray shape \(-1,\) must be an int or a tuple of ints"),
        (cerulion.NdArray["f64", "3"], r"NdArray shape '3' must be an int"),
        (cerulion.NdArray["f64", True], r"NdArray shape True must be an int"),
        (list[float | str], r"only Optional\[T\]"),
    ],
)
def test_a_bad_type_spec_is_refused_at_declaration(spec, message):
    with pytest.raises(TypeError, match=message):
        cerulion.state(spec)


def test_array_and_ndarray_helpers_refuse_bad_subscripts_and_instantiation():
    with pytest.raises(TypeError, match=r"Array takes an element type and a length"):
        cerulion.Array[int]
    with pytest.raises(TypeError, match=r"Array length must be a non-negative int, got -1"):
        cerulion.Array[int, -1]
    with pytest.raises(TypeError, match=r"Array length must be a non-negative int, got True"):
        cerulion.Array[int, True]
    with pytest.raises(TypeError, match=r"NdArray takes a dtype and a shape"):
        cerulion.NdArray["f64"]
    with pytest.raises(TypeError, match=r"not a class to instantiate"):
        cerulion.Array()
    with pytest.raises(TypeError, match=r"not a class to instantiate"):
        cerulion.NdArray()


def test_default_and_default_factory_together_are_refused():
    with pytest.raises(TypeError, match=r"takes a default or a default_factory, not both"):
        cerulion.state(int, 3, default_factory=lambda: 3)
    with pytest.raises(TypeError, match=r"takes a default or a default_factory, not both"):
        cerulion.state(int, default=None, default_factory=int)


def test_default_factory_must_be_callable_and_reconstruct_a_bool():
    with pytest.raises(TypeError, match=r"default_factory must be callable, got 3"):
        cerulion.state(int, default_factory=3)
    with pytest.raises(TypeError, match=r"reconstruct must be True or False, got 1"):
        cerulion.state(int, reconstruct=1)


@pytest.mark.parametrize(
    "spec,default,error,message",
    [
        (int, "x", TypeError, r"^state default: expected an int for i64, got str 'x'$"),
        (int, True, TypeError, r"^state default: expected an int for i64, got bool True$"),
        ("u8", 256, ValueError, r"^state default: 256 does not fit u8 \(0 to 255\)$"),
        (list[int], (1, 2), TypeError, r"^state default: expected a list, got tuple \(1, 2\); a tuple is not a list$"),
        (list[int], [1, "a"], TypeError, r"^state default at \[1\]: expected an int for i64, got str 'a'$"),
        (cerulion.Array[int, 2], [1], ValueError, r"^state default: expected exactly 2 items, got 1$"),
        (Optional[int], "x", TypeError, r"^state default: expected an int for i64, got str 'x'$"),
    ],
)
def test_a_bad_default_is_refused_at_declaration_with_the_checkpoint_normalizer(
    spec, default, error, message
):
    with pytest.raises(error, match=message):
        cerulion.state(spec, default)


def test_a_reconstruct_default_is_not_validated():
    field = cerulion.state(int, "anything", reconstruct=True)
    assert field.reconstruct is True




def test_exactly_one_custom_hook_is_refused_either_way():
    with pytest.raises(
        TypeError,
        match=r"^capture_state\(\) needs restore_state\(\) too: define both or neither",
    ):

        @cerulion.node(period_ms=10)
        class OnlyCapture:
            def capture_state(self):
                return b""

            def tick(self):
                pass

    with pytest.raises(
        TypeError,
        match=r"^restore_state\(\) needs capture_state\(\) too: define both or neither",
    ):

        @cerulion.node(period_ms=10)
        class OnlyRestore:
            def restore_state(self, data):
                pass

            def tick(self):
                pass


def test_custom_hooks_with_a_captured_field_are_refused_but_a_reconstruct_field_may_coexist():
    with pytest.raises(
        TypeError,
        match=r"^state field 'count': capture_state\(\)/restore_state\(\) own the whole captured "
        r"state, so a cerulion.state field beside them must be reconstruct=True\.",
    ):

        @cerulion.node(period_ms=10)
        class Both:
            count = cerulion.state(int)

            def capture_state(self):
                return b""

            def restore_state(self, data):
                pass

            def tick(self):
                pass

    @cerulion.node(period_ms=10)
    class Fine:
        handle = cerulion.state(object, reconstruct=True)

        def capture_state(self):
            return b""

        def restore_state(self, data):
            pass

        def tick(self):
            pass

    assert json.loads(Fine.__cerulion_host_spec__())["custom_state"] is True
    assert json.loads(Fine.__cerulion_host_spec__())["state_fields"] == [
        {"name": "handle", "type": {"kind": "reconstruct"}}
    ]


@pytest.mark.parametrize(
    "name,message",
    [
        ("__dunder", r"^reserved state field name: __dunder$"),
        ("_cer_x", r"^reserved state field name: _cer_x$"),
        ("init", r"^reserved state field name: init$"),
        ("shutdown", r"^reserved state field name: shutdown$"),
        ("capture_state", r"^state field name 'capture_state' is reserved for the custom state hooks$"),
        ("restore_state", r"^state field name 'restore_state' is reserved for the custom state hooks$"),
    ],
)
def test_reserved_state_field_names_are_refused(name, message):
    field = cerulion.state(int)
    cls = type("Reserved", (), {"tick": lambda self: None})
    setattr(cls, name, field)
    field.__set_name__(cls, name)
    with pytest.raises(TypeError, match=message):
        cerulion.node(period_ms=10)(cls)


def test_a_state_field_cannot_share_a_port_or_param_name():
    for taker in (
        {"x": cerulion.input("Probe")},
        {"x": cerulion.output("Probe")},
        {"x": cerulion.param(default=1)},
    ):
        cls = type("Clash", (), {"tick": lambda self: None, **taker})
        base = type("StateBase", (), {"x": cerulion.state(int)})
        for bases in ((base, cls), (cls, base)):
            derived = type("Derived", bases, {"tick": lambda self: None})
            with pytest.raises(
                TypeError, match=r"^state field 'x' has the same name as a port or a param$"
            ):
                cerulion.node(period_ms=10)(derived)




def test_every_type_starts_at_its_zero_value_and_a_reconstruct_field_at_none():
    cls = _make(
        {
            "b": cerulion.state(bool),
            "i": cerulion.state(int),
            "u": cerulion.state("u16"),
            "f": cerulion.state(float),
            "g": cerulion.state("f32"),
            "s": cerulion.state(str),
            "y": cerulion.state(bytes),
            "l": cerulion.state(list[int]),
            "d": cerulion.state(dict[str, int]),
            "t": cerulion.state(set[int]),
            "o": cerulion.state(Optional[int]),
            "a": cerulion.state(cerulion.Array[int, 3]),
            "aa": cerulion.state(cerulion.Array[cerulion.Array[float, 2], 2]),
            "tu": cerulion.state(tuple[int, str, Optional[bool]]),
            "nd": cerulion.state(cerulion.NdArray["f64", (2, 2)]),
            "r": cerulion.state(object, reconstruct=True),
        }
    )
    instance = _runtime(cls).instance
    assert instance.b is False
    assert instance.i == 0 and type(instance.i) is int
    assert instance.u == 0
    assert instance.f == 0.0 and type(instance.f) is float
    assert instance.g == 0.0 and type(instance.g) is float
    assert instance.s == ""
    assert instance.y == b""
    assert instance.l == []
    assert instance.d == {}
    assert instance.t == set() and isinstance(instance.t, set)
    assert instance.o is None
    assert instance.a == [0, 0, 0]
    assert instance.aa == [[0.0, 0.0], [0.0, 0.0]]
    assert instance.aa[0] is not instance.aa[1]
    assert instance.tu == (0, "", None)
    assert isinstance(instance.nd, np.ndarray)
    assert instance.nd.dtype == np.dtype("f8") and instance.nd.shape == (2, 2)
    assert not instance.nd.any()
    assert instance.r is None


def test_a_given_default_is_deep_copied_per_instance_and_a_factory_runs_per_instance():
    calls = []

    def factory():
        calls.append(1)
        return {"k": [1]}

    cls = _make(
        {
            "given": cerulion.state(list[list[int]], [[1, 2]]),
            "made": cerulion.state(dict[str, list[int]], default_factory=factory),
        }
    )
    first = _runtime(cls).instance
    second = _runtime(cls).instance
    assert first.given == [[1, 2]] and second.given == [[1, 2]]
    assert first.given is not second.given
    assert first.given[0] is not second.given[0]
    first.given[0].append(3)
    assert second.given == [[1, 2]]
    assert first.made == {"k": [1]} and first.made is not second.made
    assert calls == [1, 1]


def test_defaults_materialize_before_init_and_an_init_assignment_wins():
    seen = {}

    def make_init(self):
        # A read before the assignment yields the default.
        seen["before"] = self.count
        self.count = 41
        self.label = "from-init"

    def init(self, ctx):
        seen["in_node_init"] = sorted(
            name for name in ("count", "label", "extra") if name in self.__dict__
        )

    cls = _make(
        {
            "count": cerulion.state("u32", 5),
            "label": cerulion.state(str, "default"),
            "extra": cerulion.state(float),
            "__init__": make_init,
            "init": init,
        }
    )
    instance = _runtime(cls).instance
    assert seen["before"] == 5
    assert seen["in_node_init"] == ["count", "extra", "label"]
    assert instance.count == 41 and instance.label == "from-init"
    assert instance.extra == 0.0


def test_a_state_field_is_a_plain_instance_attribute_after_first_touch():
    cls = _make({"count": cerulion.state(int, 3)})
    instance = cls()
    assert instance.__dict__ == {}
    assert instance.count == 3
    assert instance.__dict__ == {"count": 3}
    instance.count = 9
    assert instance.__dict__["count"] == 9 and cls().count == 3




def _checkpoint_one(spec, value, **kwargs):
    cls = _make({"f": cerulion.state(spec, **kwargs)})
    return _checkpointed(cls, f=value)[0][0]


def test_plain_values_for_every_scalar_container_and_option_form():
    assert _checkpoint_one(bool, True) is True
    assert _checkpoint_one("u8", 255) == 255
    assert _checkpoint_one("i8", -128) == -128
    assert _checkpoint_one("u64", (1 << 64) - 1) == (1 << 64) - 1
    assert _checkpoint_one("i64", -(1 << 63)) == -(1 << 63)
    assert _checkpoint_one(float, 2.0) == 2.0 and type(_checkpoint_one(float, 2.0)) is float
    assert _checkpoint_one(str, "héllo") == "héllo"
    assert _checkpoint_one(bytes, b"ab") == b"ab"
    assert _checkpoint_one(list[int], [1, 2]) == [1, 2]
    assert _checkpoint_one(cerulion.Array[int, 2], [4, 5]) == [4, 5]
    assert _checkpoint_one(tuple[int, str], (1, "a")) == (1, "a")
    assert _checkpoint_one(set[int], {3, 1}) == {1, 3}
    assert _checkpoint_one(Optional[str], None) is None
    assert _checkpoint_one(Optional[str], "x") == "x"


@pytest.mark.parametrize(
    "spec,value,message",
    [
        ("u16", np.uint16(9), r"^state field 'f': expected an int for u16, got uint16 np\.uint16\(9\); store int\(value\), the int a restore gives back$"),
        (float, np.float64(0.5), r"^state field 'f': expected a float for f64, got float64 np\.float64\(0\.5\); store float\(value\), the float a restore gives back$"),
        ("f32", np.float32(0.5), r"; store float\(value\), the float a restore gives back$"),
        (bool, np.bool_(True), r"^state field 'f': expected a bool, got bool np\.True_; store bool\(value\), the bool a restore gives back$"),
        (list[int], [np.int64(1), 2], r"^state field 'f' at \[0\]: expected an int for i64, got int64 np\.int64\(1\); store int\(value\)"),
        (float, 2, r"^state field 'f': expected a float for f64, got int 2; store float\(value\), the float a restore gives back$"),
        (bytes, bytearray(b"ab"), r"^state field 'f': expected bytes, got bytearray bytearray\(b'ab'\); store bytes\(value\), the bytes a restore gives back$"),
        (bytes, memoryview(b"ab"), r"; store bytes\(value\), the bytes a restore gives back$"),
        (set[int], frozenset({1}), r"^state field 'f': expected a set, got frozenset frozenset\(\{1\}\); store set\(value\), the set a restore gives back$"),
    ],
)
def test_a_look_alike_type_is_refused_with_the_conversion_a_restore_matches(spec, value, message):
    # A restore gives back the plain Python type, so a numpy scalar, an int in a
    # float field or a bytearray would compute differently after a resume.
    cls = _make({"f": cerulion.state(spec)})
    runtime = _runtime(cls)
    runtime.instance.f = value
    with pytest.raises(TypeError, match=message):
        runtime.checkpoint()


def test_a_checkpoint_puts_live_dicts_and_sets_in_the_order_a_restore_builds():
    cls = _make({"d": cerulion.state(dict[str, list[int]]), "s": cerulion.state(set[int])})
    runtime = _runtime(cls)
    inner = [1]
    live = {"b": inner, "a": [2]}
    runtime.instance.d = live
    # 9 and 1 share a hash slot: added 9 first, the set iterates [9, 1]; a
    # restore inserts the sorted elements and iterates [1, 9].
    members = set()
    members.add(9)
    members.add(1)
    assert list(members) == [9, 1]
    runtime.instance.s = members
    wrapped = runtime.instance.s
    assert isinstance(wrapped, set) and list(wrapped) == [1, 9]
    runtime.checkpoint()
    assert runtime.instance.d is live and list(live) == ["a", "b"] and live["b"] is inner
    assert runtime.instance.s is wrapped and list(wrapped) == [1, 9]


def test_a_map_normalizes_in_canonical_sorted_key_order():
    value = _checkpoint_one(dict[str, int], {"b": 2, "a": 1, "c": 3})
    assert list(value.items()) == [("a", 1), ("b", 2), ("c", 3)]
    value = _checkpoint_one(dict[tuple[int, str], int], {(2, "a"): 1, (1, "z"): 2, (1, "b"): 3})
    assert list(value) == [(1, "b"), (1, "z"), (2, "a")]


@pytest.mark.parametrize(
    "spec,value,error,message",
    [
        (list[int], (1, 2), TypeError, r"^state field 'f': expected a list, got tuple \(1, 2\); a tuple is not a list$"),
        (list[int], [1, True], TypeError, r"^state field 'f' at \[1\]: expected an int for i64, got bool True$"),
        (int, True, TypeError, r"^state field 'f': expected an int for i64, got bool True$"),
        (int, 1.0, TypeError, r"^state field 'f': expected an int for i64, got float 1\.0$"),
        ("u8", 256, ValueError, r"^state field 'f': 256 does not fit u8 \(0 to 255\)$"),
        ("u8", -1, ValueError, r"^state field 'f': -1 does not fit u8 \(0 to 255\)$"),
        ("i8", 128, ValueError, r"^state field 'f': 128 does not fit i8 \(-128 to 127\)$"),
        ("u64", 1 << 64, ValueError, r"does not fit u64"),
        ("i64", 1 << 63, ValueError, r"does not fit i64"),
        (float, True, TypeError, r"^state field 'f': expected a float for f64, got bool True$"),
        (float, "1.0", TypeError, r"^state field 'f': expected a float for f64, got str '1\.0'$"),
        ("f32", 0.1, ValueError, r"^state field 'f': 0\.1 is not exactly representable as f32; round it with float\(numpy\.float32\(value\)\) first, or declare the field f64$"),
        ("f32", 1e39, ValueError, r"is not exactly representable as f32"),
        ("f32", 16777217.0, ValueError, r"^state field 'f': 16777217\.0 is not exactly representable as f32; round it with"),
        (bool, 1, TypeError, r"^state field 'f': expected a bool, got int 1$"),
        (str, b"x", TypeError, r"^state field 'f': expected a str, got bytes b'x'$"),
        (bytes, "x", TypeError, r"^state field 'f': expected bytes, got str 'x'$"),
        (cerulion.Array[int, 2], [1, 2, 3], ValueError, r"^state field 'f': expected exactly 2 items, got 3$"),
        (cerulion.Array[int, 2], (1, 2), TypeError, r"expected a list, got tuple"),
        (tuple[int, str], [1, "a"], TypeError, r"^state field 'f': expected a tuple, got list \[1, 'a'\]$"),
        (tuple[int, str], (1,), ValueError, r"^state field 'f': expected a tuple of 2 items, got 1$"),
        (tuple[int, str], (1, 2), TypeError, r"^state field 'f' at \[1\]: expected a str, got int 2$"),
        (set[int], [1], TypeError, r"^state field 'f': expected a set, got list \[1\]$"),
        (set[int], {"a"}, TypeError, r"^state field 'f' at <element>: expected an int for i64, got str 'a'$"),
        (dict[str, int], [("a", 1)], TypeError, r"^state field 'f': expected a dict, got list"),
        (dict[str, int], {1: 1}, TypeError, r"^state field 'f' at <key>: expected a str, got int 1$"),
        (dict[str, int], {"a": "x"}, TypeError, r"^state field 'f' at \['a'\]: expected an int for i64, got str 'x'$"),
        (dict[str, list[int]], {"a": [1, None]}, TypeError, r"^state field 'f' at \['a'\]\[1\]: expected an int for i64, got NoneType None$"),
        (Optional[int], "x", TypeError, r"^state field 'f': expected an int for i64, got str 'x'$"),
    ],
)
def test_the_normalizer_is_strict_and_names_the_field_and_nested_path(spec, value, error, message):
    cls = _make({"f": cerulion.state(spec)})
    runtime = _runtime(cls)
    runtime.instance.f = value
    with pytest.raises(error, match=message):
        runtime.checkpoint()


def test_f32_accepts_exact_values_nan_inf_and_numpy_float32():
    assert _checkpoint_one("f32", 0.5) == 0.5
    assert _checkpoint_one("f32", 16777216.0) == 16777216.0
    assert _checkpoint_one("f32", float("inf")) == float("inf")
    assert _checkpoint_one("f32", float("nan")) != _checkpoint_one("f32", float("nan"))
    rounded = _checkpoint_one("f32", float(np.float32(0.1)))
    assert rounded == 0.10000000149011612 and type(rounded) is float
    assert _checkpoint_one(float, 0.1) == 0.1


def test_ndarray_serializes_c_order_little_endian_whatever_the_layout():
    spec = cerulion.NdArray["f64", (2, 2)]
    plain = _checkpoint_one(spec, np.array([[1.0, 2.0], [3.0, 4.0]]))
    assert plain == struct.pack("<4d", 1.0, 2.0, 3.0, 4.0)
    fortran = np.asfortranarray(np.array([[1.0, 2.0], [3.0, 4.0]]))
    assert _checkpoint_one(spec, fortran) == struct.pack("<4d", 1.0, 2.0, 3.0, 4.0)

    strided = np.arange(16, dtype="i2").reshape(4, 4)[::2, ::2]
    assert not strided.flags["C_CONTIGUOUS"]
    assert _checkpoint_one(cerulion.NdArray["i16", (2, 2)], strided) == struct.pack(
        "<4h", 0, 2, 8, 10
    )
    assert _checkpoint_one(cerulion.NdArray["bool", 3], np.array([True, False, True])) == b"\x01\x00\x01"
    assert _checkpoint_one(cerulion.NdArray["u8", (0,)], np.zeros(0, dtype="u1")) == b""


@pytest.mark.parametrize(
    "spec,value,error,message",
    [
        (cerulion.NdArray["f64", 2], np.zeros(2, dtype="f4"), TypeError, r"^state field 'f': expected dtype f64 in native byte order, got float32; convert it with \.astype\(\.\.\.\), the field never casts silently$"),
        (cerulion.NdArray["i32", 2], np.zeros(2, dtype="i8"), TypeError, r"expected dtype i32 in native byte order, got int64"),
        (cerulion.NdArray["f64", 2], np.zeros(2, dtype=">f8" if sys.byteorder == "little" else "<f8"), TypeError, r"expected dtype f64 in native byte order, got [<>]f8"),
        (cerulion.NdArray["f64", 2], np.ma.zeros(2), TypeError, r"expected a numpy\.ndarray, got MaskedArray"),
        (cerulion.NdArray["f64", (2, 2)], np.zeros(4), ValueError, r"^state field 'f': expected shape \[2, 2\], got \[4\]$"),
        (cerulion.NdArray["f64", 2], np.zeros(3), ValueError, r"^state field 'f': expected shape \[2\], got \[3\]$"),
        (cerulion.NdArray["f64", 2], [0.0, 0.0], TypeError, r"^state field 'f': expected a numpy\.ndarray, got list"),
    ],
)
def test_ndarray_dtype_and_shape_must_match_exactly(spec, value, error, message):
    cls = _make({"f": cerulion.state(spec)})
    runtime = _runtime(cls)
    runtime.instance.f = value
    with pytest.raises(error, match=message):
        runtime.checkpoint()


def test_a_default_factory_value_is_validated_at_the_next_checkpoint():
    cls = _make({"f": cerulion.state(int, default_factory=lambda: "bad")})
    runtime = _runtime(cls)
    assert runtime.instance.f == "bad"
    with pytest.raises(TypeError, match=r"^state field 'f': expected an int for i64, got str 'bad'$"):
        runtime.checkpoint()




def _full_node():
    return _make(
        {
            "count": cerulion.state("u32"),
            "ratio": cerulion.state("f32", 0.5),
            "label": cerulion.state(str, "idle"),
            "blob": cerulion.state(bytes),
            "hist": cerulion.state(list[float]),
            "pair": cerulion.state(tuple[int, str]),
            "tags": cerulion.state(set[str]),
            "table": cerulion.state(dict[str, int]),
            "maybe": cerulion.state(Optional[int]),
            "fixed": cerulion.state(cerulion.Array["u8", 3]),
            "grid": cerulion.state(cerulion.NdArray["f64", (2, 2)]),
            "handle": cerulion.state(object, "fresh", reconstruct=True),
        }
    )


def test_checkpoint_lists_non_reconstruct_values_in_declaration_order():
    runtime = _runtime(_full_node())
    instance = runtime.instance
    instance.count = 12
    instance.hist = [1.5, 2.5]
    instance.pair = (3, "x")
    instance.tags = {"b", "a"}
    instance.table = {"y": 2, "x": 1}
    instance.maybe = 4
    instance.fixed = [1, 2, 3]
    instance.grid = np.array([[1.0, 0.0], [0.0, 1.0]])
    instance.blob = b"\x00\xff"
    values, custom, param_change = runtime.checkpoint()
    assert custom is None and param_change is None
    assert values == [
        12,
        0.5,
        "idle",
        b"\x00\xff",
        [1.5, 2.5],
        (3, "x"),
        {"a", "b"},
        {"x": 1, "y": 2},
        4,
        [1, 2, 3],
        struct.pack("<4d", 1.0, 0.0, 0.0, 1.0),
    ]
    assert len(values) == 11
    assert list(values[7]) == ["x", "y"]


def test_restore_round_trips_through_a_second_runtime_and_leaves_reconstruct_fields_alone():
    cls = _full_node()
    first = _runtime(cls)
    source = first.instance
    source.count = 77
    source.ratio = 0.25
    source.label = "run"
    source.hist = [9.0]
    source.pair = (-1, "neg")
    source.tags = {"q"}
    source.table = {"k": 5}
    source.maybe = None
    source.fixed = [7, 8, 9]
    source.grid = np.array([[1.0, 2.0], [3.0, 4.0]])
    source.handle = "live-resource"
    values, custom, _ = first.checkpoint()

    second = _runtime(cls)
    target = second.instance
    target.handle = "rebuilt-by-init"
    second.restore(values, custom)
    assert target.count == 77 and target.ratio == 0.25 and target.label == "run"
    assert target.hist == [9.0] and target.pair == (-1, "neg")
    assert target.tags == {"q"} and isinstance(target.tags, set)
    assert target.table == {"k": 5} and target.maybe is None
    assert target.fixed == [7, 8, 9]
    assert target.handle == "rebuilt-by-init"
    assert np.array_equal(target.grid, np.array([[1.0, 2.0], [3.0, 4.0]]))
    assert second.checkpoint()[0] == values


def test_restore_rebuilds_an_ndarray_writable_contiguous_native_order_and_equal():
    cls = _make({"f": cerulion.state(cerulion.NdArray["i32", (2, 3)])})
    runtime = _runtime(cls)
    runtime.restore([struct.pack("<6i", 1, -2, 3, -4, 5, -6)], None)
    grid = runtime.instance.f
    assert grid.dtype == np.dtype("i4") and grid.dtype.isnative
    assert grid.shape == (2, 3)
    assert grid.flags["C_CONTIGUOUS"] and grid.flags["WRITEABLE"]
    assert grid.tolist() == [[1, -2, 3], [-4, 5, -6]]
    grid[0, 0] = 99
    assert grid[0, 0] == 99


def test_restore_orders_a_dict_sorted_and_builds_a_set():
    cls = _make(
        {
            "table": cerulion.state(dict[str, int]),
            "keys": cerulion.state(dict[tuple[int, int], str]),
            "tags": cerulion.state(set[int]),
        }
    )
    runtime = _runtime(cls)
    runtime.restore(
        [{"b": 2, "c": 3, "a": 1}, {(2, 1): "x", (1, 9): "y"}, {3, 1, 2}],
        None,
    )
    assert list(runtime.instance.table.items()) == [("a", 1), ("b", 2), ("c", 3)]
    assert list(runtime.instance.keys) == [(1, 9), (2, 1)]
    assert runtime.instance.tags == {1, 2, 3} and isinstance(runtime.instance.tags, set)


def test_restore_refuses_a_wrong_length_and_a_converted_value_leaves_no_partial_assignment():
    cls = _make({"a": cerulion.state(int, 5), "b": cerulion.state("u8", 6)})
    runtime = _runtime(cls)
    with pytest.raises(ValueError, match=r"^restore got 1 state values for 2 captured fields$"):
        runtime.restore([1], None)
    with pytest.raises(ValueError, match=r"^state field 'b': 300 does not fit u8 \(0 to 255\)$"):
        runtime.restore([1, 300], None)
    assert runtime.instance.a == 5 and runtime.instance.b == 6


def test_restore_refuses_custom_bytes_for_a_node_without_hooks_and_a_bad_ndarray_payload():
    cls = _make({"f": cerulion.state(cerulion.NdArray["f64", 2])})
    runtime = _runtime(cls)
    with pytest.raises(ValueError, match=r"custom state bytes for a node without capture_state"):
        runtime.restore([bytes(16)], b"x")
    with pytest.raises(ValueError, match=r"^state field 'f': expected 16 bytes for dtype f64 shape \[2\], got 8$"):
        runtime.restore([bytes(8)], None)
    with pytest.raises(TypeError, match=r"^state field 'f': expected bytes for an ndarray, got list"):
        runtime.restore([[0.0, 0.0]], None)


def _custom_node():
    log = []

    def capture_state(self):
        log.append("capture")
        return b"blob:" + str(self.payload).encode()

    def restore_state(self, data):
        log.append(("restore", data, self.handle))
        self.payload = int(data.split(b":")[1])

    cls = _make(
        {
            "payload": 0,
            "handle": cerulion.state(object, "h", reconstruct=True),
            "capture_state": capture_state,
            "restore_state": restore_state,
        }
    )
    return cls, log


def test_custom_hooks_round_trip_with_a_reconstruct_field_beside_them():
    cls, log = _custom_node()
    first = _runtime(cls)
    first.instance.payload = 41
    assert first.checkpoint() == ([], b"blob:41", None)
    second = _runtime(cls)
    second.instance.handle = "rebuilt"
    second.restore([], b"blob:41")
    assert second.instance.payload == 41
    assert log == ["capture", ("restore", b"blob:41", "rebuilt")]


def test_a_reconstruct_field_keeps_its_live_value_while_restore_state_runs():
    seen = []

    def capture_state(self):
        return b""

    def restore_state(self, data):
        seen.append(self.__dict__.get("r"))

    cls = _make(
        {
            "r": cerulion.state(int, reconstruct=True),
            "capture_state": capture_state,
            "restore_state": restore_state,
        }
    )
    runtime = _runtime(cls)
    runtime.instance.r = 3
    runtime.restore([], b"")
    assert seen == [3]


def _refusal(runtime):
    return runtime.checkpoint()[2]


def test_an_attribute_set_in_init_and_left_alone_keeps_capture_open():
    def init(self, ctx):
        self.ctx = ctx
        self.table = {"gain": 2.0}

    runtime = _runtime(_make({"count": cerulion.state(int), "init": init}))
    runtime.instance.count = 4
    runtime.instance.table["gain"] = 3.0
    assert _refusal(runtime) is None


@pytest.mark.parametrize(
    "change, name",
    [
        (lambda node: setattr(node, "ticks", node.ticks + 1), "ticks"),
        (lambda node: setattr(node, "late", 1), "late"),
        (lambda node: delattr(node, "ticks"), "ticks"),
    ],
)
def test_an_undeclared_attribute_changed_after_init_refuses_capture(change, name):
    def init(self, ctx):
        self.ticks = 0

    runtime = _runtime(_make({"init": init}))
    assert _refusal(runtime) is None
    change(runtime.instance)
    assert _refusal(runtime) == (
        f"attribute '{name}' changed after init, and a capture carries only cerulion.state "
        f"fields, so a resume would run without it. Fix: declare '{name}' with "
        "cerulion.state(...), or with cerulion.state(..., reconstruct=True) for a handle init "
        "rebuilds"
    )


def test_a_param_change_is_reported_before_an_undeclared_attribute():
    runtime = _runtime(_make({"gain": cerulion.param(default=1.0)}))
    runtime.instance.late = 1
    runtime.instance._cer_params["gain"] = 2.0
    assert _refusal(runtime).startswith("param 'gain' changed after the graph set it.")


def test_custom_hooks_own_every_attribute_so_rebinding_one_keeps_capture_open():
    cls = _make(
        {
            "capture_state": lambda self: b"",
            "restore_state": lambda self, data: None,
            "init": lambda self, ctx: setattr(self, "total", 0),
        }
    )
    runtime = _runtime(cls)
    runtime.instance.total = 5
    assert _refusal(runtime) is None


def test_state_fields_of_every_base_class_are_captured_in_mro_order():
    class First:
        a = cerulion.state(int, default=1)

    class Second:
        b = cerulion.state(int, default=2)

    class Both(First, Second):
        c = cerulion.state(int, default=3)

        def tick(self):
            pass

    node = cerulion.node(period_ms=10)(Both)
    assert [field.name for field in node.__cerulion_state_fields__] == ["b", "a", "c"]
    assert _runtime(node).checkpoint()[0] == [2, 1, 3]


def test_a_subclass_redeclaring_a_field_keeps_one_field_with_the_subclass_type():
    class Base:
        x = cerulion.state(int)

    class Child(Base):
        x = cerulion.state(str, default="s")

        def tick(self):
            pass

    node = cerulion.node(period_ms=10)(Child)
    assert json.loads(node.__cerulion_host_spec__())["state_fields"] == [
        {"name": "x", "type": {"kind": "string"}}
    ]


def test_custom_hook_misuse_is_refused_at_checkpoint_and_restore():
    def bad_capture(self):
        return "text"

    cls = _make({"capture_state": bad_capture, "restore_state": lambda self, data: None})
    runtime = _runtime(cls)
    with pytest.raises(TypeError, match=r"^capture_state\(\) must return bytes, got str$"):
        runtime.checkpoint()
    with pytest.raises(TypeError, match=r"^restore needs the bytes capture_state\(\) returned, got NoneType$"):
        runtime.restore([], None)
    with pytest.raises(TypeError, match=r"^capture_state\(\) must return bytes, got bytearray$"):
        cls2 = _make(
            {"capture_state": lambda self: bytearray(b"x"), "restore_state": lambda self, data: None}
        )
        _runtime(cls2).checkpoint()


def _param_node():
    return _make(
        {
            "first": cerulion.param(default=1.5),
            "second": cerulion.param("u32", default=4),
            "n": cerulion.state(int),
        }
    )


def test_param_change_is_none_while_the_host_values_hold():
    runtime = _runtime(_param_node(), params={"first": 2.5})
    assert runtime.checkpoint()[2] is None
    assert runtime.instance.first == 2.5


def test_param_change_names_the_first_changed_param_in_declaration_order_with_exact_text():
    runtime = _runtime(_param_node(), params={"first": 2.5})
    runtime.instance._cer_params["second"] = 9
    expected = (
        "param 'second' changed after the graph set it. A param is fixed for the run and "
        "an anchor does not carry it, so a resume would run on the graph's value. Fix: "
        "keep a value the node changes in a cerulion.state field, not a cerulion.param"
    )
    assert runtime.checkpoint()[2] == expected
    runtime.instance._cer_params["first"] = 3.5
    assert runtime.checkpoint()[2] == expected.replace("'second'", "'first'")


def test_param_change_is_judged_against_the_values_resolved_at_construction():
    runtime = _runtime(_param_node(), params={"second": 7})
    runtime.instance._cer_params["second"] = 8
    assert runtime.checkpoint()[2] is not None
    runtime.instance._cer_params["second"] = 7
    assert runtime.checkpoint()[2] is None


def test_checkpoints_of_equal_state_are_equal_across_runtimes():
    cls = _full_node()
    one, two = _runtime(cls), _runtime(cls)
    for runtime in (one, two):
        runtime.instance.table = {"b": 1, "a": 2}
        runtime.instance.tags = {"z", "y", "x"}
    assert one.checkpoint() == two.checkpoint()



_TAIL = (
    " With accumulate=True the accepted keys are cap=N, backpressure='drop_oldest' "
    "and expect_within_ms=N."
)


def test_an_accumulate_input_reports_its_cap_depth_and_default():
    bare = cerulion.input("Probe", accumulate=True)
    capped = cerulion.input("Probe", accumulate=True, cap=32)
    plain = cerulion.input("Probe", depth=3)
    assert bare.accumulate_cap == 10 and bare.kwargs["depth"] == 10
    assert capped.accumulate_cap == 32 and capped.kwargs["depth"] == 32
    assert plain.accumulate_cap is None


@pytest.mark.parametrize("cap", [1, 64])
def test_the_cap_bounds_are_inclusive(cap):
    assert cerulion.input("Probe", accumulate=True, cap=cap).accumulate_cap == cap


@pytest.mark.parametrize("cap", [0, 65, -3, True, False, 2.5, "4"])
def test_a_cap_outside_1_to_64_or_not_an_int_is_refused(cap):
    with pytest.raises(ValueError) as caught:
        cerulion.input("Probe", accumulate=True, cap=cap)
    assert str(caught.value) == f"cap must be in 1..=64 (got {cap})." + _TAIL


@pytest.mark.parametrize(
    "kwargs,head",
    [
        (
            {"trigger": True},
            "input(accumulate=True) cannot be combined with trigger=True: a trigger input "
            "already serves every frame, one fire per frame.",
        ),
        (
            {"backpressure": "block"},
            "input(accumulate=True) cannot be combined with backpressure='block': an "
            "accumulate input drops its oldest frames at the cap, while 'block' paces the "
            "producer instead.",
        ),
        (
            {"backpressure": {"sample": 4}},
            "input(accumulate=True) cannot be combined with backpressure={'sample': N}: "
            "decimation would drop the frames accumulate keeps.",
        ),
        (
            {"depth": 4},
            "input(accumulate=True) takes cap=N, not depth: the cap is the input's queue depth.",
        ),
        (
            {"consume": "fifo"},
            "input(accumulate=True) cannot be combined with consume=...: an accumulate input "
            "serves every frame since the last fire, so it has no consume mode.",
        ),
    ],
)
def test_every_accumulate_conflict_is_refused_with_the_accepted_keys(kwargs, head):
    with pytest.raises(TypeError) as caught:
        cerulion.input("Probe", accumulate=True, **kwargs)
    assert str(caught.value) == head + _TAIL


def test_cap_without_accumulate_and_a_non_bool_accumulate_are_refused():
    with pytest.raises(TypeError) as caught:
        cerulion.input("Probe", cap=4)
    assert str(caught.value) == (
        "cap applies only to input(accumulate=True). For the queue size of a plain input, "
        "use depth=N."
    )
    with pytest.raises(TypeError, match=r"accumulate must be True or False, got 1"):
        cerulion.input("Probe", accumulate=1)
    with pytest.raises(TypeError, match=r"^cap applies only to input\(accumulate=True\)"):
        cerulion.input("Probe", accumulate=False, cap=4)


def test_accumulate_accepts_drop_oldest_and_expect_within_ms_and_keeps_other_validation():
    port = cerulion.input("Probe", accumulate=True, backpressure="drop_oldest", expect_within_ms=5)
    assert port.kwargs["backpressure"] == "drop_oldest" and port.kwargs["expect_within_ms"] == 5
    with pytest.raises(ValueError, match=r"unknown backpressure policy: fast"):
        cerulion.input("Probe", accumulate=True, backpressure="fast")
    with pytest.raises(ValueError, match=r"expect_within_ms must be a positive integer"):
        cerulion.input("Probe", accumulate=True, expect_within_ms=0)


def test_info_json_for_an_accumulate_input_carries_depth_equal_to_the_cap():
    @cerulion.node(period_ms=10)
    class Collector:
        tf = cerulion.input(
            "Probe", accumulate=True, cap=8, expect_within_ms=5, backpressure="drop_oldest"
        )
        plain = cerulion.input("Probe", depth=2)
        bare = cerulion.input("Probe", accumulate=True)

        def tick(self):
            pass

    assert Collector.__cerulion_info__(_schema_set()) == (
        '{"inputs":['
        '{"name":"tf","schema":"Probe","schema_hash":5093796653891464803,'
        '"expect_within_ms":5,"depth":8,"backpressure":"drop_oldest"},'
        '{"name":"plain","schema":"Probe","schema_hash":5093796653891464803,"depth":2},'
        '{"name":"bare","schema":"Probe","schema_hash":5093796653891464803,"depth":10}'
        '],"outputs":[],"policy":{"period_ms":10}}'
    )
    assert Collector.__cerulion_host_spec__() == (
        '{"class_name":"Collector","state_fields":[],"custom_state":false,'
        '"accumulate_caps":[8,null,10],"external":false}'
    )


def test_host_spec_accumulate_caps_align_with_the_inputs_in_declaration_order():
    cls = _make(
        {
            "a": cerulion.input("Probe", depth=1),
            "b": cerulion.input("Probe", accumulate=True, cap=3),
            "c": cerulion.input("Probe"),
            "d": cerulion.input("Probe", accumulate=True, cap=64),
        }
    )
    info_inputs = json.loads(cls.__cerulion_info__(_schema_set()))["inputs"]
    caps = json.loads(cls.__cerulion_host_spec__())["accumulate_caps"]
    assert [item["name"] for item in info_inputs] == ["a", "b", "c", "d"]
    assert caps == [None, 3, None, 64]


def test_node_trigger_naming_an_accumulate_input_is_refused():
    with pytest.raises(TypeError) as caught:

        @cerulion.node(trigger="tf")
        class Bad:
            tf = cerulion.input("Probe", accumulate=True)

            def tick(self):
                pass

    assert str(caught.value) == (
        "node(trigger='tf') names an input(accumulate=True) input, which never fires the "
        "node. Mark a different input with trigger=True, or use period_ms."
    )


def test_the_no_trigger_policy_refusal_gains_a_tail_only_beside_an_accumulate_input():
    with pytest.raises(TypeError) as caught:

        @cerulion.node()
        class OnlyAccumulate:
            tf = cerulion.input("Probe", accumulate=True)

            def tick(self):
                pass

    assert str(caught.value) == (
        "no trigger policy: mark an input with trigger=True, or specify period_ms or "
        "sync_window_ms. An input(accumulate=True) input never fires the node: its frames "
        "are collected when the node fires for one of those reasons."
    )
    with pytest.raises(TypeError) as plain:

        @cerulion.node()
        class OnlyPlain:
            tf = cerulion.input("Probe")

            def tick(self):
                pass

    assert str(plain.value) == (
        "no trigger policy: mark an input with trigger=True, or specify period_ms or "
        "sync_window_ms"
    )


def test_an_accumulate_input_beside_a_trigger_input_infers_the_data_policy():
    @cerulion.node()
    class Mixed:
        go = cerulion.input("Probe", trigger=True)
        tf = cerulion.input("Probe", accumulate=True, cap=4)

        def tick(self):
            pass

    assert Mixed.__cerulion_policy__ == {"data_trigger": {"input_name": "go"}}
    assert json.loads(Mixed.__cerulion_host_spec__())["accumulate_caps"] == [None, 4]




def _frame_bytes(value, *, sequence, timestamp_ns, step_tag=0, schema_hash=PROBE_HASH):
    header = struct.pack("<QIIIIQQ", schema_hash, 44, 44, 0, sequence, timestamp_ns, step_tag)
    return header + struct.pack("<I", value)


class _FakeFrame:
    def __init__(self, raw, schema_hash=PROBE_HASH):
        self._raw = raw
        self.schema_hash = schema_hash

    def __buffer__(self, flags):
        return memoryview(self._raw)

    def __release_buffer__(self, view):
        pass

    def _wire_header(self):
        schema_hash, total, _, _, sequence, timestamp_ns, step_tag = struct.unpack_from(
            "<QIIIIQQ", self._raw
        )
        return (schema_hash, total, sequence, timestamp_ns, step_tag)

    def _check_alive(self):
        return None


def _batch_frames():
    return [
        _FakeFrame(_frame_bytes(10, sequence=1, timestamp_ns=1000)),
        _FakeFrame(_frame_bytes(20, sequence=2, timestamp_ns=2000, step_tag=9)),
        _FakeFrame(_frame_bytes(30, sequence=3, timestamp_ns=3000)),
    ]


def _collector(record):
    @cerulion.node(period_ms=10)
    class Collector:
        tf = cerulion.input("Probe", accumulate=True, cap=4)
        plain = cerulion.input("Probe")

        def tick(self):
            record["acc"] = self.tf
            record["views"] = list(self.tf)
            record["plain"] = self.plain

    return Collector


def test_accumulated_reads_len_bool_iter_index_dropped_and_wire_headers_inside_the_tick():
    record = {}
    runtime = _runtime(_collector(record))
    runtime.begin_tick(object(), [None, None], [(_batch_frames(), 2, 7), None])
    runtime.run_tick()
    acc = record["acc"]
    assert isinstance(acc, cerulion.Accumulated)
    assert len(acc) == 3 and bool(acc) is True
    assert [view.value for view in acc] == [10, 20, 30]
    assert acc[0].value == 10 and acc[-1].value == 30 and acc[-3].value == 10
    assert acc[1] is acc[1] and acc[1] is record["views"][1]
    assert (acc.dropped, acc.dropped_total) == (2, 7)
    assert record["plain"] is None
    assert acc[0].wire_header() == cerulion.WireHeader(PROBE_HASH, 44, 1, 1000, 0)
    assert acc[1].wire_header() == cerulion.WireHeader(PROBE_HASH, 44, 2, 2000, 9)
    assert acc[2].wire_timestamp_ns() == 3000 and acc[2].wire_sequence() == 3
    with pytest.raises(IndexError) as caught:
        acc[3]
    assert str(caught.value) == "accumulated input 'tf' index 3 out of range for 3 frames"
    with pytest.raises(IndexError, match=r"index -4 out of range for 3 frames"):
        acc[-4]
    with pytest.raises(TypeError, match=r"accumulated input 'tf' indices must be integers, not str"):
        acc["x"]
    with pytest.raises(TypeError, match=r"indices must be integers, not slice"):
        acc[0:2]
    runtime.end_tick()


def test_an_absent_or_empty_batch_reads_as_an_empty_accumulated():
    for batches in (None, [None, None], [([], 0, 4), None]):
        record = {}
        runtime = _runtime(_collector(record))
        runtime.begin_tick(object(), [None, None], batches)
        runtime.run_tick()
        acc = record["acc"]
        assert len(acc) == 0 and bool(acc) is False and list(acc) == []
        with pytest.raises(IndexError, match=r"index 0 out of range for 0 frames"):
            acc[0]
        assert acc.dropped_total == (4 if batches == [([], 0, 4), None] else 0)
        runtime.end_tick()


def test_existing_callers_keep_working_without_batches_or_frames():
    record = {}
    runtime = _runtime(_collector(record))
    runtime.begin_tick(object(), [])
    runtime.run_tick()
    assert len(record["acc"]) == 0 and record["plain"] is None
    runtime.end_tick()


def test_end_tick_detaches_every_view_and_kills_the_accumulated():
    record = {}
    runtime = _runtime(_collector(record))
    runtime.begin_tick(object(), [None, None], [(_batch_frames(), 0, 3), None])
    runtime.run_tick()
    acc, views = record["acc"], record["views"]
    runtime.end_tick()
    dead = "accumulated input 'tf' is only valid inside tick()"
    for use in (
        lambda: len(acc),
        lambda: bool(acc),
        lambda: list(acc),
        lambda: acc[0],
        lambda: acc.dropped,
        lambda: acc.dropped_total,
    ):
        with pytest.raises(RuntimeError) as caught:
            use()
        assert str(caught.value) == dead
    for view in views:
        with pytest.raises(cerulion.ReleasedFrame):
            view.value
    with pytest.raises(RuntimeError, match=r"input views are only valid inside tick\(\)"):
        runtime.instance.tf


def test_abort_tick_detaches_every_view_and_kills_the_accumulated():
    record = {}
    runtime = _runtime(_collector(record))
    runtime.begin_tick(object(), [None, None], [(_batch_frames(), 0, 0), None])
    runtime.run_tick()
    acc, views = record["acc"], record["views"]
    runtime.abort_tick()
    with pytest.raises(RuntimeError, match=r"^accumulated input 'tf' is only valid inside tick\(\)$"):
        len(acc)
    for view in views:
        with pytest.raises(cerulion.ReleasedFrame):
            view.wire_header()


def test_a_frame_of_the_wrong_schema_is_refused_and_abort_detaches_the_views_built_so_far():
    runtime = _runtime(_collector({}))
    good = _FakeFrame(_frame_bytes(1, sequence=1, timestamp_ns=1))
    bad = _FakeFrame(_frame_bytes(2, sequence=2, timestamp_ns=2), schema_hash=PROBE_HASH + 1)
    with pytest.raises(cerulion.SchemaMismatch, match=r"schema mismatch on input 'tf'"):
        runtime.begin_tick(object(), [None, None], [([good, bad], 0, 0), None])
    built = runtime.instance._cer_inputs["tf"]
    first = built[0]
    runtime.abort_tick()
    with pytest.raises(cerulion.ReleasedFrame):
        first.value
    with pytest.raises(RuntimeError, match=r"is only valid inside tick"):
        len(built)


def test_an_accumulate_view_does_not_leak_into_the_next_tick():
    record = {}
    runtime = _runtime(_collector(record))
    runtime.begin_tick(object(), [None, None], [(_batch_frames(), 1, 1), None])
    runtime.run_tick()
    first = record["acc"]
    runtime.end_tick()
    runtime.begin_tick(object(), [None, None], [(_batch_frames()[:1], 0, 1), None])
    runtime.run_tick()
    second = record["acc"]
    assert second is not first and len(second) == 1 and second[0].value == 10
    with pytest.raises(RuntimeError):
        len(first)
    runtime.end_tick()


def test_reading_an_accumulate_port_outside_a_tick_raises_like_other_inputs():
    runtime = _runtime(_collector({}))
    with pytest.raises(RuntimeError, match=r"input views are only valid inside tick\(\)"):
        runtime.instance.tf


def test_a_plain_input_beside_an_accumulate_input_still_reads_its_frame():
    record = {}
    runtime = _runtime(_collector(record))
    frame = _FakeFrame(_frame_bytes(55, sequence=4, timestamp_ns=4000))
    runtime.begin_tick(object(), [None, frame], [(_batch_frames()[:2], 0, 0), None])
    runtime.run_tick()
    assert record["plain"].value == 55
    assert [view.value for view in record["acc"]] == [10, 20]
    runtime.end_tick()




def test_pyright_types_state_fields_and_accumulate_inputs(tmp_path):
    if importlib.util.find_spec("pyright") is None:
        pytest.skip("pyright is not installed")
    (tmp_path / "check.py").write_text(
        "from typing import Optional\n"
        "from cerulion._node import input, node\n"
        "from cerulion._state import Array, NdArray, state\n"
        "from cerulion.msgs.std_msgs import Int32\n"
        "\n"
        "@node(period_ms=10)\n"
        "class N:\n"
        "    a = state(int)\n"
        "    b = state(list[float])\n"
        "    c = state('u8')\n"
        "    d = state('f32')\n"
        "    e = state('str')\n"
        "    f = state(Array[float, 3])\n"
        "    g = state(NdArray['f64', (2, 2)])\n"
        "    acc = input(Int32, accumulate=True, cap=4)\n"
        "    one = input(Int32)\n"
        "\n"
        "    def tick(self) -> None:\n"
        "        self.a = 3\n"
        "        reveal_type(self.b)\n"
        "        reveal_type(self.c)\n"
        "        reveal_type(self.d)\n"
        "        reveal_type(self.e)\n"
        "        reveal_type(self.f)\n"
        "        reveal_type(self.g)\n"
        "        reveal_type(self.acc)\n"
        "        reveal_type(self.one)\n"
        "        reveal_type(self.acc[0])\n"
    )
    result = subprocess.run(
        [sys.executable, "-m", "pyright", "--outputjson", "--pythonpath", sys.executable, "check.py"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=600,
    )
    report = json.loads(result.stdout)
    diagnostics = report["generalDiagnostics"]
    errors = [d["message"] for d in diagnostics if d["severity"] == "error"]
    assert errors == [], errors
    revealed = [d["message"] for d in diagnostics if d["severity"] == "information"]
    assert revealed == [
        'Type of "self.b" is "list[float]"',
        'Type of "self.c" is "int"',
        'Type of "self.d" is "float"',
        'Type of "self.e" is "str"',
        'Type of "self.f" is "list[Any]"',
        'Type of "self.g" is "ndarray[Any, Any]"',
        'Type of "self.acc" is "Accumulated[Int32]"',
        'Type of "self.one" is "Int32 | None"',
        'Type of "self.acc[0]" is "Int32"',
    ], revealed


def test_custom_state_hooks_reject_async_generators_and_non_methods():
    with pytest.raises(TypeError, match="synchronous method"):

        @cerulion.node(period_ms=10)
        class AsyncRestore:
            def tick(self):
                pass

            def capture_state(self):
                return b""

            async def restore_state(self, data):
                pass

    with pytest.raises(TypeError, match="synchronous method"):

        @cerulion.node(period_ms=10)
        class GenRestore:
            def tick(self):
                pass

            def capture_state(self):
                return b""

            def restore_state(self, data):
                yield data

    with pytest.raises(TypeError, match="plain synchronous method"):

        @cerulion.node(period_ms=10)
        class StaticRestore:
            def tick(self):
                pass

            def capture_state(self):
                return b""

            @staticmethod
            def restore_state(data):
                pass


def test_mutating_then_raising_restore_state_rolls_back_instance_attributes():
    @cerulion.node(period_ms=10)
    class MutatingRestore:
        def init(self, ctx):
            self.value = 10

        def tick(self):
            pass

        def capture_state(self):
            return bytes([self.value])

        def restore_state(self, data):
            self.value = 99
            raise ValueError("corrupt custom payload")

    runtime = _runtime(MutatingRestore)
    assert runtime.instance.value == 10
    with pytest.raises(ValueError, match="corrupt custom payload"):
        runtime.restore([], b"\x63")
    assert runtime.instance.value == 10


def test_set_state_iterates_in_canonical_order_across_pythonhashseed():
    import os

    script = """
import cerulion
@cerulion.node(period_ms=10)
class SetNode:
    tags = cerulion.state(set[str])
    def tick(self):
        pass
rt = cerulion._Runtime(SetNode, None, cerulion.SchemaSet.builtins())
rt.instance.tags = {"zeta", "alpha", "mid", "beta", "omega"}
live = list(rt.instance.tags)
values, custom, refusal = rt.checkpoint()
assert refusal is None
rt2 = cerulion._Runtime(SetNode, None, cerulion.SchemaSet.builtins())
rt2.restore(values, custom)
restored = list(rt2.instance.tags)
print(live, restored)
"""
    outputs = []
    for seed in ("1", "2"):
        env = dict(os.environ)
        env["PYTHONHASHSEED"] = seed
        res = subprocess.run(
            [sys.executable, "-c", script],
            check=True,
            capture_output=True,
            text=True,
            env=env,
        )
        outputs.append(res.stdout.strip())
    expected = "['alpha', 'beta', 'mid', 'omega', 'zeta'] ['alpha', 'beta', 'mid', 'omega', 'zeta']"
    assert outputs == [expected, expected]


def test_saved_accumulated_iterator_refuses_advancing_after_tick():
    class _StubView:
        def _detach(self):
            pass

    batch = cerulion.Accumulated("inp", 0, 0)
    batch._views.extend([_StubView(), _StubView()])
    it = iter(batch)
    first = next(it)
    assert first is not None
    batch._detach()
    with pytest.raises(RuntimeError, match="only valid inside tick"):
        next(it)


def test_undeclared_slots_attribute_change_refuses_capture():
    class SlottedBase:
        __slots__ = ("hidden",)

        def __init__(self):
            self.hidden = 1

    @cerulion.node(period_ms=10)
    class SlottedNode(SlottedBase):
        count = cerulion.state("u32")

        def tick(self):
            pass

    runtime = _runtime(SlottedNode)
    assert runtime.checkpoint()[2] is None
    runtime.instance.hidden = 2
    refusal = runtime.checkpoint()[2]
    assert refusal is not None and "attribute 'hidden' changed after init" in refusal


def test_undeclared_private_slot_change_refuses_capture():
    class PrivateSlotBase:
        __slots__ = ("__count",)

        def __init__(self):
            self.__count = 0

        def bump(self):
            self.__count += 1

    @cerulion.node(period_ms=10)
    class PrivateSlotNode(PrivateSlotBase):
        total = cerulion.state("u32")

        def tick(self):
            pass

    runtime = _runtime(PrivateSlotNode)
    assert runtime.checkpoint()[2] is None
    runtime.instance.bump()
    refusal = runtime.checkpoint()[2]
    assert refusal is not None and "_PrivateSlotBase__count" in refusal


def test_state_declaration_does_not_mutate_shared_default_dict():
    defaults = {"z": 1, "a": 2, "m": 3}
    cerulion.state(dict[str, int], defaults)
    assert list(defaults) == ["z", "a", "m"]


def test_nested_sets_in_tuple_and_option_iterate_canonically_after_checkpoint():
    import os
    import subprocess
    import sys

    script = """
import cerulion
from cerulion._node import _Runtime

@cerulion.node(period_ms=10)
class NestedSets:
    pair = cerulion.state(tuple[set[str], int])
    maybe = cerulion.state(set[str] | None)

    def tick(self):
        pass

rt = cerulion._Runtime(NestedSets, None, cerulion.SchemaSet.builtins())
rt.instance.pair = ({"zeta", "alpha", "mid", "beta", "omega"}, 1)
rt.instance.maybe = {"zeta", "alpha", "mid", "beta", "omega"}
values, custom, refusal = rt.checkpoint()
assert refusal is None
live_pair = list(rt.instance.pair[0])
live_maybe = list(rt.instance.maybe)
rt2 = cerulion._Runtime(NestedSets, None, cerulion.SchemaSet.builtins())
rt2.restore(values, custom)
restored_pair = list(rt2.instance.pair[0])
restored_maybe = list(rt2.instance.maybe)
print(live_pair, restored_pair, live_maybe, restored_maybe)
"""
    outputs = []
    for seed in ("1", "2"):
        env = dict(os.environ, PYTHONHASHSEED=seed)
        res = subprocess.run(
            [sys.executable, "-c", script],
            check=True,
            capture_output=True,
            text=True,
            env=env,
        )
        outputs.append(res.stdout.strip())
    expected = " ".join(["['alpha', 'beta', 'mid', 'omega', 'zeta']"] * 4)
    assert outputs == [expected, expected]
