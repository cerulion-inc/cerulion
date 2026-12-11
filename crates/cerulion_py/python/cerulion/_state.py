"""Python node state: ``cerulion.state(...)`` fields, their type grammar and
the plain-value protocol the Rust host checkpoints them through."""

from __future__ import annotations

import copy
import struct
from typing import (
    TYPE_CHECKING,
    Any,
    Callable,
    Generic,
    Literal,
    NoReturn,
    TypeVar,
    Union,
    get_args,
    get_origin,
    overload,
)
import types

import numpy as np

T = TypeVar("T")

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
_ND_DTYPES = {
    "bool": "?",
    "i8": "i1",
    "i16": "i2",
    "i32": "i4",
    "i64": "i8",
    "u8": "u1",
    "u16": "u2",
    "u32": "u4",
    "u64": "u8",
    "f32": "f4",
    "f64": "f8",
}
_SCALAR_STRINGS = {
    **{name: name for name in _INT_RANGES},
    "bool": "bool",
    "f32": "f32",
    "f64": "f64",
    "str": "string",
    "bytes": "bytes",
}
_SCALAR_TYPES = {
    bool: "bool",
    int: "i64",
    float: "f64",
    str: "string",
    bytes: "bytes",
}
_KEY_KINDS = frozenset({"bool", "string", "bytes", *_INT_RANGES})
_UNSET: Any = ...


class _Node:
    """One compiled node of a state type: its DynamicType JSON plus the parts
    the normalizer walks."""

    __slots__ = ("kind", "json", "element", "value", "elements", "length", "dtype", "shape")

    def __init__(self, kind, json_, **parts):
        self.kind = kind
        self.json = json_
        self.element = parts.get("element")
        self.value = parts.get("value")
        self.elements = parts.get("elements")
        self.length = parts.get("length")
        self.dtype = parts.get("dtype")
        self.shape = parts.get("shape")


class _ArraySpec:
    __slots__ = ("element", "length")

    def __init__(self, element, length):
        self.element = element
        self.length = length

    def __repr__(self):
        return f"Array[{self.element!r}, {self.length}]"


class _NdArraySpec:
    __slots__ = ("dtype", "shape")

    def __init__(self, dtype, shape):
        self.dtype = dtype
        self.shape = shape

    def __repr__(self):
        return f"NdArray[{self.dtype!r}, {self.shape!r}]"


class Array:
    """``Array[T, N]``: a fixed-length list of ``N`` items of type ``T``, for a
    ``cerulion.state`` type spec. A type helper, not instantiable."""

    def __new__(cls, *args, **kwargs):
        raise TypeError("Array[T, N] is a type spec for cerulion.state, not a class to instantiate")

    if TYPE_CHECKING:

        def __class_getitem__(cls, params: Any) -> "type[list[Any]]": ...

    else:

        def __class_getitem__(cls, params):
            if not isinstance(params, tuple) or len(params) != 2:
                raise TypeError("Array takes an element type and a length: Array[float, 3]")
            element, length = params
            if isinstance(length, bool) or not isinstance(length, int) or length < 0:
                raise TypeError(f"Array length must be a non-negative int, got {length!r}")
            return _ArraySpec(element, length)


class NdArray:
    """``NdArray[dtype, shape]``: a ``numpy.ndarray`` of a fixed dtype and shape,
    for a ``cerulion.state`` type spec. A type helper, not instantiable."""

    def __new__(cls, *args, **kwargs):
        raise TypeError("NdArray[dtype, shape] is a type spec for cerulion.state, not a class to instantiate")

    if TYPE_CHECKING:

        def __class_getitem__(cls, params: Any) -> "type[np.ndarray[Any, Any]]": ...

    else:

        def __class_getitem__(cls, params):
            if not isinstance(params, tuple) or len(params) != 2:
                raise TypeError("NdArray takes a dtype and a shape: NdArray['f64', (2, 2)]")
            return _NdArraySpec(*params)


def _spec_error(message):
    return TypeError(f"cerulion.state: {message}")


def _nd_dtype_name(dtype):
    if isinstance(dtype, str):
        if dtype not in _ND_DTYPES:
            raise _spec_error(
                f"NdArray dtype {dtype!r} is not one of {', '.join(map(repr, _ND_DTYPES))}"
            )
        return dtype
    if isinstance(dtype, np.dtype) or (isinstance(dtype, type) and issubclass(dtype, np.generic)):
        resolved = np.dtype(dtype)
        kind, size = resolved.kind, resolved.itemsize
        if kind == "b":
            return "bool"
        if kind in "iu":
            return f"{kind}{size * 8}"
        if kind == "f" and size in (4, 8):
            return f"f{size * 8}"
    raise _spec_error(
        f"NdArray dtype {dtype!r} is not one of {', '.join(map(repr, _ND_DTYPES))} "
        "or a numpy dtype of those"
    )


def _nd_shape(shape):
    if isinstance(shape, int) and not isinstance(shape, bool):
        shape = (shape,)
    if not isinstance(shape, tuple) or any(
        isinstance(dim, bool) or not isinstance(dim, int) or dim < 0 for dim in shape
    ):
        raise _spec_error(
            f"NdArray shape {shape!r} must be an int or a tuple of ints, each 0 or more"
        )
    return shape


def _compile_key(node, what):
    if node.kind in _KEY_KINDS:
        return
    if node.kind == "tuple" and all(item.kind in _KEY_KINDS for item in node.elements):
        return
    raise _spec_error(
        f"{what} must be a bool, an int, a str, bytes or a tuple of those (a canonical "
        f"key), not {node.kind}"
    )


def _compile(spec):
    if isinstance(spec, str):
        kind = _SCALAR_STRINGS.get(spec)
        if kind is None:
            raise _spec_error(
                f"unknown type name {spec!r}; use one of {', '.join(map(repr, _SCALAR_STRINGS))}"
            )
        return _Node(kind, {"kind": kind})
    if isinstance(spec, _ArraySpec):
        element = _compile(spec.element)
        return _Node(
            "array",
            {"kind": "array", "element": element.json, "len": spec.length},
            element=element,
            length=spec.length,
        )
    if isinstance(spec, _NdArraySpec):
        dtype = _nd_dtype_name(spec.dtype)
        shape = _nd_shape(spec.shape)
        return _Node(
            "nd_array",
            {"kind": "nd_array", "dtype": dtype, "shape": list(shape)},
            dtype=dtype,
            shape=shape,
        )
    scalar = _SCALAR_TYPES.get(spec) if isinstance(spec, type) else None
    if scalar is not None:
        return _Node(scalar, {"kind": scalar})
    origin = get_origin(spec)
    args = get_args(spec)
    if origin is list and len(args) == 1:
        element = _compile(args[0])
        return _Node("list", {"kind": "list", "element": element.json}, element=element)
    if origin is tuple:
        if len(args) == 2 and args[1] is Ellipsis:
            raise _spec_error(
                "tuple[T, ...] has no fixed length; use list[T] for a variable-length "
                "sequence, or tuple[T1, T2] for a fixed one"
            )
        if not args or args == ((),):
            raise _spec_error("a tuple type needs at least one element: tuple[int, str]")
        elements = tuple(_compile(arg) for arg in args)
        return _Node(
            "tuple",
            {"kind": "tuple", "elements": [item.json for item in elements]},
            elements=elements,
        )
    if origin is dict and len(args) == 2:
        key, value = _compile(args[0]), _compile(args[1])
        _compile_key(key, "a dict key type")
        return _Node(
            "map",
            {"kind": "map", "key": key.json, "value": value.json},
            element=key,
            value=value,
        )
    if origin is set and len(args) == 1:
        element = _compile(args[0])
        _compile_key(element, "a set element type")
        return _Node("set", {"kind": "set", "element": element.json}, element=element)
    if origin is Union or origin is types.UnionType:
        inner = [arg for arg in args if arg is not type(None)]
        if len(inner) != 1 or len(args) != 2:
            raise _spec_error(
                f"{spec!r}: only Optional[T] (T | None) is supported, not a general union"
            )
        element = _compile(inner[0])
        return _Node("option", {"kind": "option", "inner": element.json}, element=element)
    raise _spec_error(f"{spec!r} is not a supported state type")


def _show(value):
    text = repr(value)
    if len(text) > 60:
        text = text[:57] + "..."
    return f"{type(value).__name__} {text}"


class _OrderedSet(set):
    def __iter__(self):
        return iter(sorted(super().__iter__()))

    def __repr__(self):
        if not self:
            return "set()"
        return "{" + ", ".join(repr(item) for item in self) + "}"

    def copy(self):
        return _OrderedSet(super().__iter__())

    def __or__(self, other):
        result = super().__or__(other)
        return _OrderedSet(result) if isinstance(result, set) else result

    def __and__(self, other):
        result = super().__and__(other)
        return _OrderedSet(result) if isinstance(result, set) else result

    def __sub__(self, other):
        result = super().__sub__(other)
        return _OrderedSet(result) if isinstance(result, set) else result

    def __xor__(self, other):
        result = super().__xor__(other)
        return _OrderedSet(result) if isinstance(result, set) else result


class _Refusal(Exception):
    def __init__(self, error_class, message):
        super().__init__(message)
        self.error_class = error_class
        self.path: "str | None" = None


def _fail(error_class: Any, message: str) -> NoReturn:
    raise _Refusal(error_class, message)


def _exact(value, what, wanted, convert):
    if type(value) is wanted or (wanted is set and type(value) is _OrderedSet):
        return
    message = f"expected {what}, got {_show(value)}"
    if (
        isinstance(value, np.generic)
        or (wanted is float and type(value) is int)
        or (wanted is bytes and isinstance(value, (bytearray, memoryview)))
        or (wanted is set and isinstance(value, frozenset))
    ):
        message += f"; store {convert}(value), the {wanted.__name__} a restore gives back"
    _fail(TypeError, message)


def _norm_int(node, value):
    _exact(value, f"an int for {node.kind}", int, "int")
    low, high = _INT_RANGES[node.kind]
    if not low <= value <= high:
        _fail(ValueError, f"{value} does not fit {node.kind} ({low} to {high})")
    return value


def _norm_float(node, value):
    _exact(value, f"a float for {node.kind}", float, "float")
    if node.kind == "f32" and value == value:
        try:
            exact = struct.unpack("<f", struct.pack("<f", value))[0] == value
        except OverflowError:
            exact = False
        if not exact:
            _fail(
                ValueError,
                f"{value!r} is not exactly representable as f32; round it with "
                "float(numpy.float32(value)) first, or declare the field f64",
            )
    return value


def _norm(node, value, path, restoring):
    kind = node.kind
    if kind == "bool":
        _exact(value, "a bool", bool, "bool")
        return value
    if kind in _INT_RANGES:
        return _norm_int(node, value)
    if kind in ("f32", "f64"):
        return _norm_float(node, value)
    if kind == "string":
        _exact(value, "a str", str, "str")
        return value
    if kind == "bytes":
        _exact(value, "bytes", bytes, "bytes")
        return value
    if kind in ("list", "array"):
        if type(value) is not list:
            hint = "; a tuple is not a list" if isinstance(value, tuple) else ""
            _fail(TypeError, f"expected a list, got {_show(value)}{hint}")
        if kind == "array" and len(value) != node.length:
            _fail(ValueError, f"expected exactly {node.length} items, got {len(value)}")
        return [
            _norm_at(node.element, item, f"{path}[{index}]", restoring)
            for index, item in enumerate(value)
        ]
    if kind == "tuple":
        _exact(value, "a tuple", tuple, "tuple")
        if len(value) != len(node.elements):
            _fail(
                ValueError,
                f"expected a tuple of {len(node.elements)} items, got {len(value)}",
            )
        return tuple(
            _norm_at(item_node, item, f"{path}[{index}]", restoring)
            for index, (item_node, item) in enumerate(zip(node.elements, value))
        )
    if kind == "set":
        _exact(value, "a set", set, "set")
        elements = sorted(
            _norm_at(node.element, item, f"{path}<element>", restoring) for item in value
        )
        return _OrderedSet(elements)
    if kind == "map":
        _exact(value, "a dict", dict, "dict")
        plain = sorted(
            (
                (
                    _norm_at(node.element, key, f"{path}<key>", restoring),
                    _norm_at(node.value, item, f"{path}[{key!r}]", restoring),
                )
                for key, item in value.items()
            ),
            key=lambda pair: pair[0],
        )
        return dict(plain)
    if kind == "option":
        return None if value is None else _norm(node.element, value, path, restoring)
    if kind == "nd_array":
        return _norm_nd(node, value, restoring)
    raise AssertionError(kind)


def _normalize_live(node, value):
    kind = node.kind
    if kind == "set":
        return _OrderedSet(value) if type(value) is set else value
    if kind in ("list", "array"):
        for index, item in enumerate(value):
            updated = _normalize_live(node.element, item)
            if updated is not item:
                value[index] = updated
        return value
    if kind == "tuple":
        items = [_normalize_live(item_node, item) for item_node, item in zip(node.elements, value)]
        if any(new is not old for new, old in zip(items, value)):
            return tuple(items)
        return value
    if kind == "map":
        for key in list(value):
            old = value[key]
            updated = _normalize_live(node.value, old)
            if updated is not old:
                value[key] = updated
        sorted_keys = sorted(value)
        if list(value) != sorted_keys:
            live = [(key, value[key]) for key in sorted_keys]
            value.clear()
            value.update(live)
        return value
    if kind == "option":
        return None if value is None else _normalize_live(node.element, value)
    return value


def _norm_at(node, value, path, restoring):
    try:
        return _norm(node, value, path, restoring)
    except _Refusal as refusal:
        if refusal.path is None:
            refusal.path = path
        raise


def _norm_nd(node, value, restoring):
    target = np.dtype(_ND_DTYPES[node.dtype])
    wire = target.newbyteorder("<")
    if restoring:
        if not isinstance(value, (bytes, bytearray, memoryview)):
            _fail(TypeError, f"expected bytes for an ndarray, got {_show(value)}")
        count = 1
        for dim in node.shape:
            count *= dim
        if len(value) != count * target.itemsize:
            _fail(
                ValueError,
                f"expected {count * target.itemsize} bytes for dtype {node.dtype} shape "
                f"{list(node.shape)}, got {len(value)}",
            )
        return np.frombuffer(bytes(value), dtype=wire).astype(target).reshape(node.shape)
    if type(value) is not np.ndarray:
        _fail(TypeError, f"expected a numpy.ndarray, got {_show(value)}")
    if value.dtype != target:
        _fail(
            TypeError,
            f"expected dtype {node.dtype} in native byte order, got {value.dtype}; convert "
            "it with .astype(...), the field never casts silently",
        )
    if value.shape != node.shape:
        _fail(ValueError, f"expected shape {list(node.shape)}, got {list(value.shape)}")
    return np.asarray(value, dtype=wire).tobytes(order="C")


def _zero(node):
    kind = node.kind
    if kind == "bool":
        return False
    if kind in _INT_RANGES:
        return 0
    if kind in ("f32", "f64"):
        return 0.0
    if kind == "string":
        return ""
    if kind == "bytes":
        return b""
    if kind == "list":
        return []
    if kind == "array":
        return [_zero(node.element) for _ in range(node.length)]
    if kind == "tuple":
        return tuple(_zero(item) for item in node.elements)
    if kind == "map":
        return {}
    if kind == "set":
        return _OrderedSet()
    if kind == "option":
        return None
    if kind == "nd_array":
        return np.zeros(node.shape, dtype=_ND_DTYPES[node.dtype])
    raise AssertionError(kind)


def _wrap_sets(node, value):
    kind = node.kind
    if kind == "set" and type(value) is set:
        return _OrderedSet(value)
    if kind in ("list", "array") and type(value) is list:
        return [_wrap_sets(node.element, item) for item in value]
    if kind == "tuple" and type(value) is tuple:
        return tuple(_wrap_sets(n, item) for n, item in zip(node.elements, value))
    if kind == "map" and type(value) is dict:
        return {k: _wrap_sets(node.value, v) for k, v in value.items()}
    if kind == "option" and value is not None:
        return _wrap_sets(node.element, value)
    return value


def _convert(node, value, label, restoring):
    try:
        return _norm(node, value, "", restoring)
    except _Refusal as refusal:
        path = refusal.path or ""
        where = f" at {path}" if path else ""
        raise refusal.error_class(f"{label}{where}: {refusal}") from None


class State(Generic[T]):
    """A node state field: a typed attribute that lives on the instance as a
    plain attribute and that the host checkpoints at an anchor and restores on
    resume. Declare it with ``cerulion.state(type_spec)``."""

    def __init__(self, node, default, default_factory, reconstruct):
        self._node = node
        self._default = default
        self._default_factory = default_factory
        self.reconstruct = reconstruct
        self.name: str = ""

    def __set_name__(self, owner, name):
        self.name = name

    if TYPE_CHECKING:

        @overload
        def __get__(self, instance: None, owner: Any = None) -> "State[T]": ...
        @overload
        def __get__(self, instance: object, owner: Any = None) -> T: ...
        def __get__(self, instance: Any, owner: Any = None) -> Any: ...

        # Type checkers only: the runtime descriptor has no `__set__`, so an
        # assignment lands in the instance dict and shadows it at plain-attribute speed.
        def __set__(self, instance: object, value: T) -> None: ...

    else:

        def __get__(self, instance, owner=None):
            if instance is None:
                return self
            value = self._make_default()
            instance.__dict__[self.name] = value
            return value

    def _make_default(self):
        if self._default_factory is not None:
            value = self._default_factory()
            return value if self.reconstruct else _wrap_sets(self._node, value)
        if self._default is not _UNSET:
            value = copy.deepcopy(self._default)
            return value if self.reconstruct else _wrap_sets(self._node, value)
        if self.reconstruct:
            return None
        return _zero(self._node)

    def _label(self):
        return f"state field '{self.name}'"

    def _capture(self, value):
        return _convert(self._node, value, self._label(), False)

    def _normalize_live(self, value):
        return _normalize_live(self._node, value)

    def _restore(self, plain):
        return _convert(self._node, plain, self._label(), True)

    def _spec(self):
        if self.reconstruct:
            return {"name": self.name, "type": {"kind": "reconstruct"}}
        return {"name": self.name, "type": self._node.json}


class _SetState(State[T]):
    if not TYPE_CHECKING:

        def __get__(self, instance, owner=None):
            if instance is None:
                return self
            data = instance.__dict__
            if self.name not in data:
                data[self.name] = self._make_default()
            return data[self.name]

        def __set__(self, instance, value):
            instance.__dict__[self.name] = _OrderedSet(value) if type(value) is set else value


_IntSpec = Literal["i8", "i16", "i32", "i64", "u8", "u16", "u32", "u64"]


@overload
def state(
    type_spec: Literal["bool"],
    default: bool = ...,
    *,
    default_factory: "Callable[[], bool] | None" = None,
    reconstruct: bool = False,
) -> "State[bool]": ...
@overload
def state(
    type_spec: _IntSpec,
    default: int = ...,
    *,
    default_factory: "Callable[[], int] | None" = None,
    reconstruct: bool = False,
) -> "State[int]": ...
@overload
def state(
    type_spec: Literal["f32", "f64"],
    default: float = ...,
    *,
    default_factory: "Callable[[], float] | None" = None,
    reconstruct: bool = False,
) -> "State[float]": ...
@overload
def state(
    type_spec: Literal["str"],
    default: str = ...,
    *,
    default_factory: "Callable[[], str] | None" = None,
    reconstruct: bool = False,
) -> "State[str]": ...
@overload
def state(
    type_spec: Literal["bytes"],
    default: bytes = ...,
    *,
    default_factory: "Callable[[], bytes] | None" = None,
    reconstruct: bool = False,
) -> "State[bytes]": ...
@overload
def state(
    type_spec: "type[Array]",
    default: "list[Any]" = ...,
    *,
    default_factory: "Callable[[], list[Any]] | None" = None,
    reconstruct: bool = False,
) -> "State[list[Any]]": ...
@overload
def state(
    type_spec: "type[NdArray]",
    default: "np.ndarray[Any, Any]" = ...,
    *,
    default_factory: "Callable[[], np.ndarray[Any, Any]] | None" = None,
    reconstruct: bool = False,
) -> "State[np.ndarray[Any, Any]]": ...
@overload
def state(
    type_spec: "type[T]",
    default: T = ...,
    *,
    default_factory: "Callable[[], T] | None" = None,
    reconstruct: bool = False,
) -> "State[T]": ...
@overload
def state(
    type_spec: Any,
    default: Any = ...,
    *,
    default_factory: "Callable[[], Any] | None" = None,
    reconstruct: bool = False,
) -> "State[Any]": ...
def state(type_spec, default=_UNSET, *, default_factory=None, reconstruct=False):
    """Declare a node state field of ``type_spec``.

    A scalar is ``bool``, ``int`` (i64), ``float`` (f64), ``str``, ``bytes`` or a
    sized name such as ``"u32"`` or ``"f32"``. Containers are ``list[T]``,
    ``tuple[T1, T2]``, ``dict[K, V]``, ``set[T]``, ``Optional[T]``,
    ``cerulion.Array[T, N]`` and ``cerulion.NdArray[dtype, shape]``.

    The field starts at ``default`` (deep-copied per instance), at
    ``default_factory()``, or else at the type's zero value. A checkpoint
    accepts exactly the Python types a restore gives back (``float``, not a
    numpy scalar or an ``int``; ``bytes``, not ``bytearray``; ``set``, not
    ``frozenset``), keeps a ``dict`` in sorted key order in place, and backs
    ``set[T]`` with a sorted-iteration ``set`` subclass so iteration is
    deterministic across processes regardless of ``PYTHONHASHSEED``. In-place
    mutation of undeclared mutable containers or class attributes is not
    tracked: keep every mutable value in ``cerulion.state(...)``. With
    ``reconstruct=True`` the host never captures the field: a restore leaves
    it as it is, and a fresh node builds it in ``init`` (any ``type_spec`` is
    accepted, unchecked)."""
    if not isinstance(reconstruct, bool):
        raise TypeError(f"reconstruct must be True or False, got {reconstruct!r}")
    if default is not _UNSET and default_factory is not None:
        raise TypeError("cerulion.state takes a default or a default_factory, not both")
    if default_factory is not None and not callable(default_factory):
        raise TypeError(f"default_factory must be callable, got {default_factory!r}")
    node = _Node("reconstruct", {"kind": "reconstruct"}) if reconstruct else _compile(type_spec)
    if default is not _UNSET and not reconstruct:
        _convert(node, default, "state default", False)
    if not reconstruct and node.kind == "set":
        return _SetState(node, default, default_factory, reconstruct)
    return State(node, default, default_factory, reconstruct)
