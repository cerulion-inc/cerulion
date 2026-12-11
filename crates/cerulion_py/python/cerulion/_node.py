"""Python-authored node declarations and their host-side runtime protocol."""

from __future__ import annotations

import importlib.machinery
import inspect
import json
import math
import os
import struct
import sys
from typing import (
    TYPE_CHECKING,
    Any,
    Generic,
    Literal,
    Protocol,
    TypeVar,
    overload,
    runtime_checkable,
)

from cerulion._events import _EVENT_TYPES
from cerulion._native import WIRE_HEADER_SIZE
from cerulion._typed import (
    Message,
    SchemaSet,
    _dynamic_descriptor,
    _fill_message,
    _is_message_type,
    _plan_loan_fields,
    _plan_message,
    _schema_mismatch,
    _view,
)

M = TypeVar("M", bound=Message)
P = TypeVar("P", bool, int, float, str, covariant=True)
_PENDING_BINDING = None


@runtime_checkable
class NodeContext(Protocol):
    """Host context passed to a Python node's ``init(ctx)``. A decorated node
    reaches the same calls as ``self.now_ns()``, ``self.env(...)`` and so on.

    ``now_ns()`` is the active clock, the one the scheduler runs on: read it
    for anything that must replay byte for byte. ``virt_ns()`` and
    ``ext_ns()`` name one source and are ``None`` unless that source is the
    active clock. ``real_ns()`` is the host's monotonic clock whatever the
    active one is: a node whose outputs depend on it does not replay byte for
    byte."""

    def now_ns(self) -> int: ...

    def virt_ns(self) -> "int | None": ...

    def ext_ns(self) -> "int | None": ...

    def real_ns(self) -> int: ...

    def env(self, name: str, default: "str | None" = None) -> "str | None": ...

    def request_shutdown(self) -> None: ...


_HOST_METHODS = (
    "now_ns",
    "virt_ns",
    "ext_ns",
    "real_ns",
    "request_shutdown",
    "env",
    "loan",
    "publish",
)
_LIFECYCLE = ("tick", "init", "shutdown")


class _NodeImports:
    """Sibling modules (the files beside a node type's ``node.py``) are private
    to that node type, however many node types one interpreter hosts and
    whenever they import them.

    A meta path finder, first on ``sys.meta_path``: while a node type is
    ACTIVE (its ``init``, each of its ticks, its ``shutdown``), a top-level
    import that names a file or package in the active node directory resolves
    there, ahead of every ``sys.path`` entry, and the name is recorded as that
    node's. A recorded name owns its whole dotted subtree: ``helpers.sub``
    goes wherever ``helpers`` goes. On the switch to another node type the
    previous type's recorded modules leave ``sys.modules`` for a stash and the
    next type's stash comes back, so a cached ``helpers`` is always the active
    node's own.

    The import system answers from ``sys.modules`` before it asks any finder,
    so a module cached by OTHER code (a ``utils`` some dependency imported, a
    ``helpers`` another node type found on ``sys.path`` rather than beside
    itself) would be served for the active node's own sibling of that name.
    While a node type is active, every such cached module that one of its
    sibling files would resolve is displaced out of ``sys.modules`` and put
    back when the type deactivates; the modules themselves are untouched, so
    whoever holds them keeps working.

    The registry lives in this one ``cerulion`` package, shared by every node
    cdylib in the process, where a static in the host crate would be one per
    cdylib.
    """

    def __init__(self):
        self.active = None
        self.names = {}
        self.stashes = {}
        self.siblings = {}
        self.displaced = {}
        self.installed = False

    def find_spec(self, name, path, target=None):
        if self.active is None or path is not None or "." in name:
            return None
        spec = importlib.machinery.PathFinder.find_spec(name, [self.active])
        if spec is None:
            return None
        self.names.setdefault(self.active, set()).add(name)
        return spec

    def _owned(self, node_dir):
        """Every ``sys.modules`` key a node type's recorded names own: the
        names themselves and every submodule under them."""
        names = self.names.get(node_dir, ())
        prefixes = tuple(f"{name}." for name in names)
        return [key for key in sys.modules if key in names or key.startswith(prefixes)]

    def _sibling_names(self, node_dir):
        """The top-level module names the files and directories in
        ``node_dir`` answer to, listed once per load of the node type
        (``forget`` clears the list, so a rebuilt node is listed again)."""
        names = self.siblings.get(node_dir)
        if names is None:
            names = set()
            try:
                entries = os.listdir(node_dir)
            except OSError:
                entries = []
            for entry in entries:
                for suffix in importlib.machinery.all_suffixes():
                    if entry.endswith(suffix):
                        entry = entry[: -len(suffix)]
                        break
                if entry.isidentifier():
                    names.add(entry)
            self.siblings[node_dir] = names
        return names

    def _displace(self, node_dir):
        """Move every cached module that one of ``node_dir``'s sibling files
        would shadow out of ``sys.modules``, with its submodules, until the
        type deactivates. It runs on activation, before the type's own stash
        comes back, so whatever sits under a sibling name at that point is
        another party's. A bare directory (a namespace portion) displaces
        nothing: a regular module anywhere on ``sys.path`` outranks it in
        Python's own search too."""
        displaced = self.displaced.setdefault(node_dir, {})
        # A `cerulion.msgs.<pkg>` module in `sys.modules` now is not this
        # type's (its own are in its stash): it was built from another
        # workspace's message set, or none, so it goes aside too.
        prefix = "cerulion.msgs."
        for key in [key for key in sys.modules if key.startswith(prefix)]:
            package = key[len(prefix) :]
            if "." not in package and not package.startswith("_"):
                displaced[key] = sys.modules.pop(key)
        for name in self._sibling_names(node_dir):
            if name not in sys.modules:
                continue
            spec = importlib.machinery.PathFinder.find_spec(name, [node_dir])
            if spec is None or spec.origin is None:
                continue
            prefix = f"{name}."
            for key in [key for key in sys.modules if key == name or key.startswith(prefix)]:
                displaced[key] = sys.modules.pop(key)

    def _deactivate(self):
        """Stash the active type's own modules and give back the cached
        modules its siblings displaced."""
        stash = self.stashes.setdefault(self.active, {})
        for name in self._owned(self.active):
            stash[name] = sys.modules.pop(name)
        for name, module in self.displaced.pop(self.active, {}).items():
            sys.modules[name] = module
        self.active = None

    def activate(self, node_dir):
        """Make ``node_dir`` the active node type, swapping the private
        modules of the previous one out of ``sys.modules`` and this one's in."""
        if node_dir == self.active:
            return
        if self.active is not None:
            self._deactivate()
        self.active = node_dir
        # Displace first: a foreign module under a sibling name must be kept
        # for the deactivation that gives it back, not overwritten by the
        # stash.
        self._displace(node_dir)
        for name, module in self.stashes.pop(node_dir, {}).items():
            sys.modules[name] = module
        if not self.installed:
            sys.meta_path.insert(0, self)
            self.installed = True

    def forget(self, node_dir):
        """Drop every module recorded for ``node_dir`` so its next import
        loads the files afresh (a rebuilt node, or the same type loaded
        again). Returns the names dropped.

        A type's own modules are in ``sys.modules`` only while it is active;
        deactivating stashes them and gives back the modules its siblings
        displaced. So the drop is the stash, never a name match against
        ``sys.modules``: under a recorded name there may now sit the foreign
        module that was just restored, which is nobody's to delete."""
        if node_dir == self.active:
            self._deactivate()
        dropped = sorted(self.stashes.pop(node_dir, {}))
        self.names.pop(node_dir, None)
        self.siblings.pop(node_dir, None)
        return dropped


_IMPORTS = _NodeImports()


def _activate_node_dir(node_dir, forget=True):
    """The host's entry at ``init``. With ``forget`` (the first instance of
    the node type in this process, or one loaded after every earlier instance
    shut down) what an earlier load of this node directory imported is
    dropped first, so a rebuilt node loads afresh. Another instance of a node
    type that is still running keeps the modules the running one uses: both
    import the same ``helpers``, as two instances of one type should. Either
    way the directory becomes the active node type."""
    dropped = _IMPORTS.forget(node_dir) if forget else []
    _IMPORTS.activate(node_dir)
    return dropped


def _port_schema(schema, where):
    """``(name, cls)`` of a port's ``schema`` argument: a message class from
    ``cerulion.msgs`` (``cls`` is the class), or a schema name, the escape
    hatch for a schema with no class (``cls`` is ``None``)."""
    if _is_message_type(schema):
        return schema.__cerulion_schema__, schema
    if isinstance(schema, str):
        return schema, None
    raise TypeError(
        f"{where}() takes a message class from cerulion.msgs (for example "
        f"`from cerulion.msgs.std_msgs import Int32`), not {schema!r}"
    )


def _check_port_class(port, schema_hash):
    """Refuse a port whose class was resolved against a different set than
    the one the node runs against (another workspace, or an override)."""
    cls = port.msg_type
    if cls is not None and cls.__cerulion_schema_hash__ != schema_hash:
        raise _schema_mismatch(
            f"port {port.name!r}: {cls.__name__} carries schema hash "
            f"0x{cls.__cerulion_schema_hash__:016x}, but this node's workspace "
            f"resolves {port.schema} to 0x{schema_hash:016x}"
        )


class _Port:
    def __init__(self, schema, *, input_port, **kwargs):
        self.schema, self.msg_type = _port_schema(
            schema, "input" if input_port else "output"
        )
        self.input_port = input_port
        self.kwargs = kwargs
        self.name = None
        self.owner = None

    def __set_name__(self, owner, name):
        self.owner = owner
        self.name = name
        ports = list(getattr(owner, "__cerulion_declared_ports__", ()))
        ports.append(self)
        owner.__cerulion_declared_ports__ = ports

    def __get__(self, instance, owner=None):
        if instance is None:
            return self
        if self.input_port:
            if not hasattr(instance, "_cer_tick"):
                raise RuntimeError("input views are only valid inside tick()")
            return instance._cer_inputs.get(self.name)
        if not hasattr(instance, "_cer_tick"):
            raise RuntimeError("output views are only valid inside tick()")
        if self.name not in instance._cer_outputs:
            count = len(instance._cer_layouts[self.name].variable_fields)
            instance._cer_outputs[self.name] = instance._cer_make_output(
                self.name, [0] * count
            )
        view = instance._cer_outputs[self.name]
        if view is None:
            raise RuntimeError(f"output '{self.name}' was already published this tick")
        return view

    def __set__(self, instance, value):
        if self.input_port:
            raise AttributeError(f"cannot assign input '{self.name}'")
        raise AttributeError(f"cannot assign output '{self.name}' directly")


class Input(_Port, Generic[M]):
    """An input port: inside ``tick()`` it reads as the latest message of its
    type, or ``None`` before the first frame."""

    if TYPE_CHECKING:

        @overload
        def __get__(self, instance: None, owner: Any = None) -> "Input[M]": ...
        @overload
        def __get__(self, instance: object, owner: Any = None) -> "M | None": ...
        def __get__(self, instance, owner=None): ...


class Output(_Port, Generic[M]):
    """An output port: inside ``tick()`` it reads as the message being
    written, loaned on first touch and committed when the tick returns."""

    if TYPE_CHECKING:

        @overload
        def __get__(self, instance: None, owner: Any = None) -> "Output[M]": ...
        @overload
        def __get__(self, instance: object, owner: Any = None) -> M: ...
        def __get__(self, instance, owner=None): ...


@overload
def input(
    schema: "type[M]",
    *,
    depth: "int | None" = None,
    trigger: bool = False,
    expect_within_ms: "int | None" = None,
    backpressure: Any = None,
    consume: 'Literal["fifo", "latest"] | None' = None,
) -> "Input[M]": ...
@overload
def input(
    schema: str,
    *,
    depth: "int | None" = None,
    trigger: bool = False,
    expect_within_ms: "int | None" = None,
    backpressure: Any = None,
    consume: 'Literal["fifo", "latest"] | None' = None,
) -> "Input[Any]": ...
def input(
    schema,
    *,
    depth=None,
    trigger=False,
    expect_within_ms=None,
    backpressure=None,
    consume=None,
):
    """Declare an input port of message class ``schema`` (from
    ``cerulion.msgs``). A schema name in quotes is the escape hatch for a
    schema that has no class.

    ``consume`` applies to a trigger input: ``"fifo"`` (the default) fires
    once per queued frame, ``"latest"`` (a data-trigger node only) drains the
    queue and fires once on the newest frame."""
    if depth is not None and (
        isinstance(depth, bool) or not isinstance(depth, int) or not 1 <= depth <= 64
    ):
        raise ValueError("depth must be between 1 and 64")
    if not isinstance(trigger, bool):
        raise TypeError(f"trigger must be True or False, got {trigger!r}")
    if expect_within_ms is not None:
        _positive_int("expect_within_ms", expect_within_ms)
    if backpressure not in (None, "drop_oldest", "block") and not (
        isinstance(backpressure, dict)
        and set(backpressure) == {"sample"}
        and isinstance(backpressure["sample"], int)
        and not isinstance(backpressure["sample"], bool)
        and backpressure["sample"] > 0
    ):
        raise ValueError(f"unknown backpressure policy: {backpressure}")
    if consume not in (None, "fifo", "latest"):
        raise ValueError(f"consume must be 'fifo' or 'latest', got {consume!r}")
    return Input(
        schema,
        input_port=True,
        depth=depth,
        trigger=trigger,
        expect_within_ms=expect_within_ms,
        backpressure=backpressure,
        consume=consume,
    )


@overload
def output(
    schema: "type[M]",
    *,
    promise_within_ms: "int | None" = None,
    max_slice_len_default: "int | None" = None,
) -> "Output[M]": ...
@overload
def output(
    schema: str,
    *,
    promise_within_ms: "int | None" = None,
    max_slice_len_default: "int | None" = None,
) -> "Output[Any]": ...
def output(schema, *, promise_within_ms=None, max_slice_len_default=None):
    """Declare an output port of message class ``schema`` (from
    ``cerulion.msgs``). A schema name in quotes is the escape hatch for a
    schema that has no class."""
    if promise_within_ms is not None:
        _positive_int("promise_within_ms", promise_within_ms)
    if max_slice_len_default is not None and (
        isinstance(max_slice_len_default, bool)
        or not isinstance(max_slice_len_default, int)
        or max_slice_len_default < WIRE_HEADER_SIZE
    ):
        raise ValueError(f"max_slice_len_default must be at least {WIRE_HEADER_SIZE}")
    return Output(
        schema,
        input_port=False,
        promise_within_ms=promise_within_ms,
        max_slice_len_default=max_slice_len_default,
    )


def _positive_int(name, value):
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


def _flag(name, value):
    if not isinstance(value, bool):
        raise TypeError(f"{name} must be True or False, got {value!r}")
    return value


_INT_RANGES = {
    "i8": (-(1 << 7), (1 << 7) - 1),
    "i16": (-(1 << 15), (1 << 15) - 1),
    "i32": (-(1 << 31), (1 << 31) - 1),
    "i64": (-(1 << 63), (1 << 63) - 1),
    "u8": (0, (1 << 8) - 1),
    "u16": (0, (1 << 16) - 1),
    "u32": (0, (1 << 32) - 1),
    "u64": (0, (1 << 64) - 1),
}
_PARAM_TYPES = ("bool", *_INT_RANGES, "f32", "f64", "String")
_INFERRED_PARAM_TYPES = ((bool, "bool"), (int, "i64"), (float, "f64"), (str, "String"))


def _check_param_value(param_type, value, what):
    if param_type == "bool":
        if not isinstance(value, bool):
            raise TypeError(f"{what} of a bool param must be True or False, got {value!r}")
    elif param_type in _INT_RANGES:
        if isinstance(value, bool) or not isinstance(value, int):
            raise TypeError(f"{what} of a {param_type} param must be an int, got {value!r}")
        low, high = _INT_RANGES[param_type]
        if not low <= value <= high:
            raise ValueError(f"{what} {value} does not fit {param_type} ({low} to {high})")
    elif param_type in ("f32", "f64"):
        if not isinstance(value, float):
            hint = f"; write {value}.0" if isinstance(value, int) and not isinstance(value, bool) else ""
            raise TypeError(
                f"{what} of a {param_type} param must be a float, got {value!r}{hint}"
            )
        if not math.isfinite(value):
            raise ValueError(f"{what} of a {param_type} param must be finite, got {value!r}")
        if param_type == "f32":
            try:
                struct.pack("<f", value)
            except OverflowError:
                raise ValueError(f"{what} {value!r} does not fit f32") from None
    elif not isinstance(value, str):
        raise TypeError(f"{what} of a String param must be a str, got {value!r}")


class Param(Generic[P]):
    """A static node parameter: a typed knob fixed at graph load for the whole
    run. The graph sets it per node under ``params:``; inside the node it
    reads as a plain value and cannot be assigned."""

    def __init__(self, param_type, default, minimum, maximum, description):
        self.type = param_type
        self.default = default
        self.min = minimum
        self.max = maximum
        self.description = description
        self.name = None

    def __set_name__(self, owner, name):
        self.name = name

    if TYPE_CHECKING:

        @overload
        def __get__(self, instance: None, owner: Any = None) -> "Param[P]": ...
        @overload
        def __get__(self, instance: object, owner: Any = None) -> P: ...
        def __get__(self, instance: Any, owner: Any = None) -> Any: ...

    else:

        def __get__(self, instance, owner=None):
            if instance is None:
                return self
            # An instance the host did not build (a unit test's own
            # `Node()`) reads the declared default.
            values = instance.__dict__.get("_cer_params")
            if (
                values is None
                and _PENDING_BINDING is not None
                and isinstance(instance, _PENDING_BINDING[0])
            ):
                values = _PENDING_BINDING[1]
            return self.default if values is None else values[self.name]

    def __set__(self, instance, value):
        raise AttributeError(
            f"param {self.name!r} is fixed for the run; set it under the node's "
            f"params: in the graph"
        )

    def _spec(self):
        spec = {"name": self.name, "type": self.type, "default": self.default}
        for key in ("min", "max", "description"):
            value = getattr(self, key)
            if value is not None:
                spec[key] = value
        return spec


_IntParamType = Literal["i8", "i16", "i32", "i64", "u8", "u16", "u32", "u64"]


@overload
def param(
    type: Literal["bool"], /, *, default: bool, description: "str | None" = None
) -> "Param[bool]": ...
@overload
def param(
    type: _IntParamType,
    /,
    *,
    default: int,
    min: "int | None" = None,
    max: "int | None" = None,
    description: "str | None" = None,
) -> "Param[int]": ...
@overload
def param(
    type: Literal["f32", "f64"],
    /,
    *,
    default: float,
    min: "float | None" = None,
    max: "float | None" = None,
    description: "str | None" = None,
) -> "Param[float]": ...
@overload
def param(
    type: Literal["String"], /, *, default: str, description: "str | None" = None
) -> "Param[str]": ...
@overload
def param(*, default: bool, description: "str | None" = None) -> "Param[bool]": ...
@overload
def param(
    *,
    default: int,
    min: "int | None" = None,
    max: "int | None" = None,
    description: "str | None" = None,
) -> "Param[int]": ...
@overload
def param(
    *,
    default: float,
    min: "float | None" = None,
    max: "float | None" = None,
    description: "str | None" = None,
) -> "Param[float]": ...
@overload
def param(*, default: str, description: "str | None" = None) -> "Param[str]": ...
def param(type=None, /, *, default, min=None, max=None, description=None, **reserved):
    """Declare a static param of ``type`` (``"bool"``, ``"i8"`` to ``"i64"``,
    ``"u8"`` to ``"u64"``, ``"f32"``, ``"f64"`` or ``"String"``). Left out,
    the type follows ``default``: ``bool``, ``i64``, ``f64`` or ``String``.
    ``min`` and ``max`` are inclusive bounds on a numeric param."""
    if "live" in reserved:
        raise TypeError(
            "param(live=...) is reserved for the live tier and not yet supported; "
            "remove `live`. A static param is fixed at graph load for the whole run."
        )
    if reserved:
        raise TypeError(f"param() got an unexpected keyword argument {next(iter(reserved))!r}")
    param_type = type
    if param_type is None:
        param_type = next(
            (name for kind, name in _INFERRED_PARAM_TYPES if isinstance(default, kind)), None
        )
        if param_type is None:
            raise TypeError(
                f"cannot infer a param type from default {default!r}; pass one of "
                f"{', '.join(_PARAM_TYPES)}"
            )
    elif param_type not in _PARAM_TYPES:
        raise ValueError(
            f"unknown param type {param_type!r}; expected one of {', '.join(_PARAM_TYPES)}"
        )
    _check_param_value(param_type, default, "default")
    for label, bound in (("min", min), ("max", max)):
        if bound is None:
            continue
        if param_type in ("bool", "String"):
            raise TypeError(
                f"`{label}` is not accepted on a {param_type} param; bounds apply to "
                f"integer and float params only"
            )
        _check_param_value(param_type, bound, label)
    if min is not None and max is not None and min > max:
        raise ValueError(f"min {min!r} is greater than max {max!r}")
    if (min is not None and default < min) or (max is not None and default > max):
        raise ValueError(
            f"default {default!r} is outside the bounds min={min!r}, max={max!r}"
        )
    if description is not None and not isinstance(description, str):
        raise TypeError(f"description must be a str, got {description!r}")
    return Param(param_type, default, min, max, description)


def _policy(period_ms, trigger, sync_window_ms, unbounded_sync):
    _flag("unbounded_sync", unbounded_sync)
    selected = unbounded_sync + sum(
        value is not None for value in (period_ms, trigger, sync_window_ms)
    )
    if selected > 1:
        raise TypeError("exactly one scheduling policy must be selected")
    if selected == 0:
        return {}
    if period_ms is not None:
        return {"period_ms": _positive_int("period_ms", period_ms)}
    if trigger is not None:
        return {"data_trigger": {"input_name": trigger}}
    if unbounded_sync:
        return {"unbounded_sync": True}
    return {"sync_window_ms": _positive_int("sync_window_ms", sync_window_ms)}


def _reserved_name(name):
    return (
        name.startswith("__")
        or name.startswith("_cer_")
        or name in _HOST_METHODS
        or name in _LIFECYCLE
    )


def _declared_params(cls):
    params = []
    for klass in reversed(cls.__mro__):
        for attr, value in vars(klass).items():
            if isinstance(value, Param) and inspect.getattr_static(cls, attr) is value:
                params.append(value)
    return params


def _event_handlers(cls, inputs, outputs):
    ports = {
        "input": {port.name: port for port in inputs},
        "output": {port.name: port for port in outputs},
    }
    handlers = []
    seen = set()
    for klass in reversed(cls.__mro__):
        for attr, value in vars(klass).items():
            if inspect.getattr_static(cls, attr) is not value:
                continue
            if isinstance(value, (staticmethod, classmethod)):
                wrapped = getattr(value, "__func__", None)
                if hasattr(wrapped, "__cerulion_on_event__"):
                    raise TypeError(
                        f"on_event handler {attr!r}: @on_event decorates a plain method, "
                        f"not {type(value).__name__}"
                    )
                continue
            binding = getattr(value, "__cerulion_on_event__", None)
            if binding is None:
                continue
            where = f"on_event handler {attr!r}"
            if attr in _LIFECYCLE:
                raise TypeError(f"{where}: {attr}() cannot be an event handler")
            port = ports[binding.direction].get(binding.port)
            if port is None:
                raise TypeError(f"{where}: {binding.port!r} is not an {binding.direction} of this node")
            if binding.kind == "expect_within" and port.kwargs["expect_within_ms"] is None:
                raise TypeError(
                    f"{where}: input {binding.port!r} declares no expect_within_ms, so "
                    "it never raises an ExpectWithinEvent"
                )
            if binding.kind == "promise_within" and port.kwargs["promise_within_ms"] is None:
                raise TypeError(
                    f"{where}: output {binding.port!r} declares no promise_within_ms, so "
                    "it never raises a PromiseWithinEvent"
                )
            if (binding.kind, binding.port) in seen:
                raise TypeError(
                    f"{where}: a second {_EVENT_TYPES[binding.kind].__name__} handler for "
                    f"{binding.direction} {binding.port!r}"
                )
            seen.add((binding.kind, binding.port))
            handlers.append((binding.kind, binding.port, attr))
    return tuple(handlers)


def node(
    period_ms=None,
    *,
    trigger=None,
    sync_window_ms=None,
    unbounded_sync=False,
    tick_within_ms=None,
    throttle_ms=None,
    allow_non_deterministic=False,
    uses_live_io=False,
):
    """Declare a node class and its scheduling policy: exactly one of
    ``period_ms``, ``trigger`` (the data-trigger input), ``sync_window_ms`` or
    ``unbounded_sync`` (fire once both or all ``input(trigger=True)`` inputs
    have a new frame, however long that takes), or a single
    ``input(trigger=True)``.

    ``allow_non_deterministic`` and ``uses_live_io`` are the determinism-check
    flags of a Rust node: they mark the class and change no runtime
    behavior."""
    policy = _policy(period_ms, trigger, sync_window_ms, unbounded_sync)
    for name, value in (
        ("tick_within_ms", tick_within_ms),
        ("throttle_ms", throttle_ms),
    ):
        if value is not None:
            _positive_int(name, value)
    lint_flags = {
        "allow_non_deterministic": _flag("allow_non_deterministic", allow_non_deterministic),
        "uses_live_io": _flag("uses_live_io", uses_live_io),
    }

    def decorate(cls):
        if not callable(cls.__dict__.get("tick")):
            raise TypeError("Python node must define a callable tick method")
        for reserved in _HOST_METHODS:
            if reserved in cls.__dict__:
                raise TypeError(f"reserved method name: {reserved}")
        ports = list(getattr(cls, "__cerulion_declared_ports__", ()))
        params = _declared_params(cls)
        seen = set()
        for port in ports:
            if port.name in seen:
                raise TypeError(f"duplicate port name: {port.name}")
            seen.add(port.name)
            if _reserved_name(port.name):
                raise TypeError(f"reserved port name: {port.name}")
        for declared in params:
            if declared.name in seen:
                raise TypeError(f"duplicate port or param name: {declared.name}")
            seen.add(declared.name)
            if _reserved_name(declared.name):
                raise TypeError(f"reserved param name: {declared.name}")
        inputs = [port for port in ports if port.input_port]
        outputs = [port for port in ports if not port.input_port]
        if trigger is not None and trigger not in {port.name for port in inputs}:
            raise TypeError(f"unknown trigger input: {trigger}")
        trigger_inputs = [port.name for port in inputs if port.kwargs["trigger"]]
        if "period_ms" in policy and trigger_inputs:
            raise TypeError(
                "cannot combine input(trigger=True) with period_ms: trigger inputs "
                "define a data-driven policy, which conflicts with a time-driven one"
            )
        if "data_trigger" in policy and any(name != trigger for name in trigger_inputs):
            raise TypeError(
                f"node(trigger={trigger!r}) conflicts with input(trigger=True) on "
                f"{', '.join(name for name in trigger_inputs if name != trigger)}"
            )
        for aligned in ("sync_window_ms", "unbounded_sync"):
            if aligned in policy and len(trigger_inputs) < 2:
                raise TypeError(
                    f"{aligned} aligns two or more inputs: mark each one with "
                    "input(trigger=True)"
                )
        effective_policy = policy
        data_trigger = trigger
        if not effective_policy:
            if len(trigger_inputs) > 1:
                raise TypeError("multiple trigger inputs require sync_window_ms")
            if not trigger_inputs:
                raise TypeError(
                    "no trigger policy: mark an input with trigger=True, or specify "
                    "period_ms or sync_window_ms"
                )
            data_trigger = trigger_inputs[0]
            effective_policy = {"data_trigger": {"input_name": data_trigger}}
        for port in inputs:
            consume = port.kwargs["consume"]
            if consume is None:
                continue
            if not port.kwargs["trigger"] and port.name != data_trigger:
                raise TypeError(
                    f"input {port.name!r}: consume applies only to a trigger input; "
                    "mark it with input(trigger=True)"
                )
            if consume == "latest" and port.name != data_trigger:
                raise TypeError(
                    f"input {port.name!r}: consume='latest' applies only to the trigger "
                    "input of a data-trigger node; a node aligning several inputs fires "
                    "once per aligned set"
                )

        cls.__cerulion_ports__ = {"inputs": inputs, "outputs": outputs}
        cls.__cerulion_policy__ = effective_policy
        cls.__cerulion_params__ = params
        cls.__cerulion_event_handlers__ = _event_handlers(cls, inputs, outputs)
        cls.__cerulion_lint_flags__ = dict(lint_flags)

        def info(schemas=None):
            if schemas is None:
                workspace = os.environ.get("CERULION_WORKSPACE")
                if workspace is None:
                    raise RuntimeError("pass a SchemaSet when CERULION_WORKSPACE is unset")
                schemas = SchemaSet.from_workspace(workspace)
            input_info = []
            for port in inputs:
                schema_hash, _, _ = schemas.output_meta(port.schema)
                _check_port_class(port, schema_hash)
                input_info.append(
                    {
                        "name": port.name,
                        "schema": port.schema,
                        "schema_hash": schema_hash,
                    }
                )
                # The loader accepts `consume` only beside `"trigger":true`,
                # so a `node(trigger=...)` input that declares one carries
                # the mark too.
                if port.kwargs["trigger"] or port.kwargs["consume"] is not None:
                    input_info[-1]["trigger"] = True
                for key in ("expect_within_ms", "depth", "backpressure", "consume"):
                    value = port.kwargs[key]
                    if value is not None:
                        input_info[-1][key] = value
            output_info = []
            for port in outputs:
                schema_hash, fixed_size, max_slice = schemas.output_meta(port.schema)
                _check_port_class(port, schema_hash)
                configured_max_slice = port.kwargs["max_slice_len_default"]
                if configured_max_slice is not None:
                    smallest = schemas._native.min_frame_len(port.schema)
                    if configured_max_slice < smallest:
                        raise ValueError(
                            f"output {port.name!r}: max_slice_len_default "
                            f"{configured_max_slice} is smaller than the {smallest}-byte "
                            f"{port.schema} frame"
                        )
                output_info.append(
                    {
                        "name": port.name,
                        "schema": port.schema,
                        "schema_hash": schema_hash,
                        "max_slice_len_default": configured_max_slice
                        if configured_max_slice is not None
                        else max_slice,
                        "promise_within_ms": port.kwargs["promise_within_ms"],
                        "wire_fixed_size": fixed_size,
                    }
                )
            document = {
                "inputs": input_info,
                "outputs": output_info,
                "policy": effective_policy,
            }
            if tick_within_ms is not None:
                document["tick_within_ms"] = tick_within_ms
            if throttle_ms is not None:
                document["throttle_ms"] = throttle_ms
            if params:
                document["params"] = [declared._spec() for declared in params]
            return json.dumps(document, separators=(",", ":"))

        cls.__cerulion_info__ = staticmethod(info)

        def _node_ctx(self):
            ctx = self.__dict__.get("_cer_ctx")
            if (
                ctx is None
                and _PENDING_BINDING is not None
                and isinstance(self, _PENDING_BINDING[0])
            ):
                return _PENDING_BINDING[2]
            return ctx

        def now_ns(self):
            return _node_ctx(self).now_ns()

        def virt_ns(self):
            return _node_ctx(self).virt_ns()

        def ext_ns(self):
            return _node_ctx(self).ext_ns()

        def real_ns(self):
            return _node_ctx(self).real_ns()

        def env(self, name, default=None):
            return _node_ctx(self).env(name, default)

        def request_shutdown(self):
            return _node_ctx(self).request_shutdown()

        # The output is positional-only, so a variable field named `name` (or
        # any other parameter name) is still reachable as a keyword argument.
        def loan(self, name, /, **variable_fields):
            if not hasattr(self, "_cer_tick"):
                raise RuntimeError("output loans are only valid inside tick()")
            if name not in self._cer_layouts:
                raise KeyError(name)
            if name in self._cer_outputs:
                raise RuntimeError(f"output '{name}' was already touched this tick")
            layout = self._cer_layouts[name]
            lengths, prefilled = _plan_loan_fields(
                self._cer_schemas, layout, variable_fields
            )
            message = self._cer_make_output(name, lengths)
            try:
                for field_name, raw in prefilled.items():
                    message._write_variable_bytes(layout._variable[field_name], raw)
            except BaseException:
                message._detach()
                del message
                loan_obj = self._cer_loans.pop(name, None)
                if loan_obj is not None:
                    loan_obj.discard()
                raise
            self._cer_outputs[name] = message
            return message

        def publish(self, name, payload, /):
            if not hasattr(self, "_cer_tick"):
                raise RuntimeError("output publish is only valid inside tick()")
            if name not in self._cer_layouts:
                raise KeyError(name)
            if name in self._cer_outputs:
                raise RuntimeError(f"output '{name}' was already touched this tick")
            layout, values, encoded, var_lens = _plan_message(
                self._cer_schemas, self._cer_output_schemas[name], payload
            )
            message = self._cer_make_output(name, var_lens)
            try:
                _fill_message(message, layout, values, encoded)
            except BaseException:
                message._detach()
                del message
                loan_obj = self._cer_loans.pop(name, None)
                if loan_obj is not None:
                    loan_obj.discard()
                raise
            message._detach()
            self._cer_outputs[name] = None

        cls.now_ns = now_ns
        cls.virt_ns = virt_ns
        cls.ext_ns = ext_ns
        cls.real_ns = real_ns
        cls.env = env
        cls.request_shutdown = request_shutdown
        cls.loan = loan
        cls.publish = publish
        return cls

    return decorate


class _Runtime:
    def __init__(self, cls, ctx, schemas=None, workspace=None, node_dir=None, params=None):
        self.cls = cls
        self.ctx = ctx
        self.node_dir = node_dir
        if schemas is None:
            # The set `cerulion.msgs` hands this node's classes from: the
            # workspace the host names, else the one an import resolves.
            from cerulion.msgs import _message_set, _schemas_for

            root = workspace or ctx.env("CERULION_WORKSPACE", None)
            schemas = _schemas_for(root) if root else _message_set()
        self.schemas = schemas
        # The host's resolved values over the declared defaults, bound before
        # the class's own `__init__` so that a param reads its run value from
        # the first line of user code while still honoring standard `cls()`.
        values = {declared.name: declared.default for declared in cls.__cerulion_params__}
        values.update(params or {})
        global _PENDING_BINDING
        previous = _PENDING_BINDING
        _PENDING_BINDING = (cls, values, ctx)
        try:
            self.instance = cls()
        finally:
            _PENDING_BINDING = previous
        self.instance._cer_params = values
        self.instance._cer_ctx = ctx
        self.instance._cer_schemas = self.schemas
        self.instance._cer_output_schemas = {
            port.name: port.schema for port in cls.__cerulion_ports__["outputs"]
        }
        self.instance._cer_layouts = {
            port.name: self.schemas.layout(port.schema)
            for port in cls.__cerulion_ports__["outputs"]
        }
        self.instance._cer_make_output = self._make_output
        if hasattr(self.instance, "init"):
            self.instance.init(ctx)

    def begin_tick(self, tick_handle, frames):
        if self.node_dir is not None:
            _IMPORTS.activate(self.node_dir)
        inputs = {}
        self.instance._cer_tick = tick_handle
        self.instance._cer_outputs = {}
        self.instance._cer_loans = {}
        self.instance._cer_input_views = {}
        for port, frame in zip(self.cls.__cerulion_ports__["inputs"], frames):
            if frame is None:
                inputs[port.name] = None
                continue
            if frame.schema_hash != self.schemas.schema_hash(port.schema):
                raise _schema_mismatch(f"schema mismatch on input '{port.name}'")
            raw = memoryview(frame)
            self.instance._cer_input_views[port.name] = raw
            resolved = self.schemas._native.resolve_frame_buffer(raw, port.schema)
            payload = raw[WIRE_HEADER_SIZE:]
            layout = self.schemas.layout(port.schema)
            inputs[port.name] = _view(
                payload,
                layout,
                self.schemas,
                resolved.get("variables"),
                owner=frame,
                whole_frame=True,
            )
        self.instance._cer_inputs = inputs

    def _make_output(self, name, lengths):
        loan = self.instance._cer_tick.loan(name, lengths)
        entries = loan.variable_entries() or []
        descriptors = {}
        for field, entry in zip(self.instance._cer_layouts[name].variable_fields, entries):
            _, offset, byte_len = entry
            descriptors[field.name] = _dynamic_descriptor(
                field.field_type, offset, byte_len
            )
        message = _view(
            memoryview(loan),
            self.instance._cer_layouts[name],
            self.schemas,
            descriptors,
            owner=loan,
        )
        self.instance._cer_loans[name] = loan
        return message

    def run_tick(self):
        return self.instance.tick()

    def end_tick(self):
        touched = []
        messages = list(self.instance._cer_inputs.values()) + list(
            self.instance._cer_outputs.values()
        )
        for name in self.instance._cer_outputs:
            touched.append((name, self.instance._cer_loans[name]))
        for message in messages:
            if message is not None:
                message._detach()
        self.instance._cer_input_views.clear()
        self.instance._cer_inputs = {}
        self.instance._cer_input_views = {}
        self.instance._cer_outputs = {}
        del self.instance._cer_tick
        return touched

    def abort_tick(self):
        touched = []
        outputs = getattr(self.instance, "_cer_outputs", {})
        loans = getattr(self.instance, "_cer_loans", {})
        for name in outputs:
            loan = loans.get(name)
            if loan is not None:
                touched.append((name, loan))
        messages = list(getattr(self.instance, "_cer_inputs", {}).values()) + list(
            outputs.values()
        )
        for message in messages:
            if message is not None:
                message._detach()
        self.instance._cer_input_views = {}
        self.instance._cer_inputs = {}
        self.instance._cer_outputs = {}
        self.instance._cer_loans = {}
        if hasattr(self.instance, "_cer_tick"):
            del self.instance._cer_tick
        return touched

    def on_event(self, method, kind, fields):
        if self.node_dir is not None:
            _IMPORTS.activate(self.node_dir)
        getattr(self.instance, method)(_EVENT_TYPES[kind](**fields))

    def shutdown(self):
        # Shutdown runs after every node type in the process has ticked, so
        # the active type is whichever ticked last: switch back first, or an
        # import here resolves to that type's helpers.
        if self.node_dir is not None:
            _IMPORTS.activate(self.node_dir)
        if hasattr(self.instance, "shutdown"):
            self.instance.shutdown()
