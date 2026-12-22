"""Python client for Cerulion RCP and local shared-memory transport."""

from importlib import import_module as _import_module
from importlib.util import find_spec as _find_spec
from typing import TYPE_CHECKING as _TYPE_CHECKING

from cerulion import rcp, so101
from cerulion._version import __version__ as __version__
from cerulion.rcp import (
    RcpAuthError,
    RcpClient,
    RcpError,
    RcpEstopError,
    RcpLeaseLockedError,
    RcpNotification,
    RcpRefusalError,
    RcpTransportError,
)
from cerulion.so101 import (
    CerulionTopicAdapter,
    FeetechSerialBus,
    InMemoryTopicAdapter,
    JointCalibration,
    JointCommand,
    JointStateSample,
    MockSo101Bus,
    NativeTopicAdapter,
    So101Bridge,
    So101BusError,
    So101Error,
    So101ProtocolError,
    So101SafetyError,
    So101ServoBus,
    So101TeleopBridge,
    So101TorqueOffError,
    Sts3215Packet,
    default_so101_calibrations,
)

_RCP_EXPORTS = (
    "RcpAuthError",
    "RcpClient",
    "RcpError",
    "RcpEstopError",
    "RcpLeaseLockedError",
    "RcpNotification",
    "RcpRefusalError",
    "RcpTransportError",
    "rcp",
)
_SO101_EXPORTS = (
    "CerulionTopicAdapter",
    "FeetechSerialBus",
    "InMemoryTopicAdapter",
    "JointCalibration",
    "JointCommand",
    "JointStateSample",
    "MockSo101Bus",
    "NativeTopicAdapter",
    "So101Bridge",
    "So101BusError",
    "So101Error",
    "So101ProtocolError",
    "So101SafetyError",
    "So101ServoBus",
    "So101TeleopBridge",
    "So101TorqueOffError",
    "Sts3215Packet",
    "default_so101_calibrations",
    "so101",
)
_NATIVE_EXPORTS: dict[str, tuple[str, str | None]] = {
    "WIRE_HEADER_SIZE": ("cerulion._native", "WIRE_HEADER_SIZE"),
    "WIRE_HEADER_VERSION": ("cerulion._native", "WIRE_HEADER_VERSION"),
    "BagError": ("cerulion._native", "BagError"),
    "BorrowLimitExceeded": ("cerulion._native", "BorrowLimitExceeded"),
    "CerulionError": ("cerulion._native", "CerulionError"),
    "DecodeError": ("cerulion._native", "DecodeError"),
    "EncodeError": ("cerulion._native", "EncodeError"),
    "ReleasedFrame": ("cerulion._native", "ReleasedFrame"),
    "SchemaError": ("cerulion._native", "SchemaError"),
    "SchemaMismatch": ("cerulion._native", "SchemaMismatch"),
    "TfMathError": ("cerulion._native", "TfMathError"),
    "TransportError": ("cerulion._native", "TransportError"),
    "real_ns": ("cerulion._native", "real_ns"),
    "DEFAULT_MAX_PAYLOAD_LEN": ("cerulion._api", "DEFAULT_MAX_PAYLOAD_LEN"),
    "Frame": ("cerulion._api", "Frame"),
    "Loan": ("cerulion._api", "Loan"),
    "Publisher": ("cerulion._api", "Publisher"),
    "Session": ("cerulion._api", "Session"),
    "Subscriber": ("cerulion._api", "Subscriber"),
    "connect": ("cerulion._api", "connect"),
    "wait_any": ("cerulion._api", "wait_any"),
    "Bag": ("cerulion._bag", "Bag"),
    "BagWriter": ("cerulion._bag", "BagWriter"),
    "Record": ("cerulion._bag", "Record"),
    "TopicInfo": ("cerulion._bag", "TopicInfo"),
    "create_bag": ("cerulion._bag", "create_bag"),
    "open_bag": ("cerulion._bag", "open_bag"),
    "FatalNodeError": ("cerulion._errors", "FatalNodeError"),
    "InvalidInputError": ("cerulion._errors", "InvalidInputError"),
    "IoNodeError": ("cerulion._errors", "IoNodeError"),
    "LogicNodeError": ("cerulion._errors", "LogicNodeError"),
    "NodeError": ("cerulion._errors", "NodeError"),
    "TransportNodeError": ("cerulion._errors", "TransportNodeError"),
    "BackpressureEvent": ("cerulion._events", "BackpressureEvent"),
    "ExpectWithinEvent": ("cerulion._events", "ExpectWithinEvent"),
    "LivelinessEvent": ("cerulion._events", "LivelinessEvent"),
    "PromiseWithinEvent": ("cerulion._events", "PromiseWithinEvent"),
    "on_event": ("cerulion._events", "on_event"),
    "ExternalSource": ("cerulion._external", "ExternalSource"),
    "RawIngress": ("cerulion._external", "RawIngress"),
    "RawPublisher": ("cerulion._external", "RawPublisher"),
    "Accumulated": ("cerulion._node", "Accumulated"),
    "Input": ("cerulion._node", "Input"),
    "NodeContext": ("cerulion._node", "NodeContext"),
    "Output": ("cerulion._node", "Output"),
    "Param": ("cerulion._node", "Param"),
    "input": ("cerulion._node", "input"),
    "node": ("cerulion._node", "node"),
    "output": ("cerulion._node", "output"),
    "param": ("cerulion._node", "param"),
    "Array": ("cerulion._state", "Array"),
    "NdArray": ("cerulion._state", "NdArray"),
    "State": ("cerulion._state", "State"),
    "state": ("cerulion._state", "state"),
    "Layout": ("cerulion._typed", "Layout"),
    "Message": ("cerulion._typed", "Message"),
    "SchemaSet": ("cerulion._typed", "SchemaSet"),
    "WireHeader": ("cerulion._wire", "WireHeader"),
    "msgs": ("cerulion.msgs", None),
    "tf": ("cerulion.tf", None),
}
_PRIVATE_NATIVE_EXPORTS: dict[str, tuple[str, str | None]] = {
    "_Runtime": ("cerulion._node", "_Runtime"),
    "_api": ("cerulion._api", None),
    "_bag": ("cerulion._bag", None),
    "_errors": ("cerulion._errors", None),
    "_events": ("cerulion._events", None),
    "_external": ("cerulion._external", None),
    "_native": ("cerulion._native", None),
    "_node": ("cerulion._node", None),
    "_state": ("cerulion._state", None),
    "_typed": ("cerulion._typed", None),
    "_wire": ("cerulion._wire", None),
}


def _has_native_extension() -> bool:
    return _find_spec(f"{__name__}._native") is not None


__all__ = sorted((
    "__version__",
    *_RCP_EXPORTS,
    *_SO101_EXPORTS,
    *(_NATIVE_EXPORTS if _has_native_extension() else ()),
))


if not _TYPE_CHECKING:
    def __getattr__(name: str):
        target = _NATIVE_EXPORTS.get(name) or _PRIVATE_NATIVE_EXPORTS.get(name)
        if target is None:
            raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
        if not _has_native_extension():
            raise AttributeError(
                f"cerulion.{name} requires a native Cerulion wheel. "
                "This installation provides cerulion.rcp.RcpClient. "
                "See https://github.com/cerulion-inc/cerulion/blob/main/docs/python.md#install"
            )

        module_name, attr_name = target
        try:
            module = _import_module(module_name)
        except ModuleNotFoundError as exc:
            if exc.name != "numpy":
                raise
            raise ModuleNotFoundError(
                f"cerulion.{name} requires numpy>=1.26. "
                "Install it with: python -m pip install 'numpy>=1.26'",
                name="numpy",
            ) from exc

        value = module if attr_name is None else getattr(module, attr_name)
        globals()[name] = value
        return value

    def __dir__() -> list[str]:
        return sorted(set(globals()) | set(__all__))
