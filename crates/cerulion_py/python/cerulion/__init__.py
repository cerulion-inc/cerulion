"""cerulion - raw zero-copy Python client for the Cerulion transport.

One process-wide iceoryx2 shared-memory transport on the local host
lives behind ``connect()`` (cross-host zenoh is not exposed by this
client yet);
publishers and subscribers exchange whole wire frames over shared
memory. See ``docs/python.md`` for the full contract.
"""

from cerulion import rcp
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

__version__ = "0.1.0"

# Guard the compiled extension so ``from cerulion.rcp import RcpClient`` works
# in pure-Python environments where ``cerulion._native`` is not built.
_HAS_NATIVE = True
try:
    from cerulion._native import (
        WIRE_HEADER_SIZE,
        WIRE_HEADER_VERSION,
        BagError,
        BorrowLimitExceeded,
        CerulionError,
        DecodeError,
        EncodeError,
        ReleasedFrame,
        SchemaError,
        SchemaMismatch,
        TfMathError,
        TransportError,
        real_ns,
    )
except ModuleNotFoundError as _native_exc:
    if _native_exc.name != "cerulion._native":
        raise
    _HAS_NATIVE = False

if _HAS_NATIVE:
    from cerulion import msgs, tf
    from cerulion._api import (
        DEFAULT_MAX_PAYLOAD_LEN,
        Frame,
        Loan,
        Publisher,
        Session,
        Subscriber,
        connect,
        wait_any,
    )
    from cerulion._bag import Bag, BagWriter, Record, TopicInfo, create_bag, open_bag
    from cerulion._errors import (
        FatalNodeError,
        InvalidInputError,
        IoNodeError,
        LogicNodeError,
        NodeError,
        TransportNodeError,
    )
    from cerulion._events import (
        BackpressureEvent,
        ExpectWithinEvent,
        LivelinessEvent,
        PromiseWithinEvent,
        on_event,
    )
    from cerulion._external import (
        ExternalSource as ExternalSource,
        RawIngress as RawIngress,
        RawPublisher as RawPublisher,
    )
    from cerulion._node import (
        Accumulated,
        Input,
        NodeContext,
        Output,
        Param,
        input,
        node,
        output,
        param,
    )
    from cerulion._node import _Runtime as _Runtime
    from cerulion._state import Array, NdArray, State, state
    from cerulion._typed import Layout, Message, SchemaSet
    from cerulion._wire import WireHeader

    __all__ = [
        "DEFAULT_MAX_PAYLOAD_LEN",
        "WIRE_HEADER_SIZE",
        "WIRE_HEADER_VERSION",
        "Accumulated",
        "Array",
        "BackpressureEvent",
        "Bag",
        "BagError",
        "BagWriter",
        "BorrowLimitExceeded",
        "CerulionError",
        "DecodeError",
        "EncodeError",
        "ExpectWithinEvent",
        "ExternalSource",
        "FatalNodeError",
        "Frame",
        "Input",
        "InvalidInputError",
        "IoNodeError",
        "Layout",
        "LivelinessEvent",
        "Loan",
        "LogicNodeError",
        "Message",
        "NdArray",
        "NodeContext",
        "NodeError",
        "Output",
        "Param",
        "PromiseWithinEvent",
        "Publisher",
        "RawIngress",
        "RawPublisher",
        "RcpAuthError",
        "RcpClient",
        "RcpError",
        "RcpEstopError",
        "RcpLeaseLockedError",
        "RcpNotification",
        "RcpRefusalError",
        "RcpTransportError",
        "Record",
        "ReleasedFrame",
        "SchemaError",
        "SchemaMismatch",
        "SchemaSet",
        "Session",
        "State",
        "Subscriber",
        "TfMathError",
        "TopicInfo",
        "TransportError",
        "TransportNodeError",
        "WireHeader",
        "connect",
        "create_bag",
        "input",
        "msgs",
        "node",
        "on_event",
        "open_bag",
        "output",
        "param",
        "rcp",
        "real_ns",
        "state",
        "tf",
        "wait_any",
    ]
else:
    __all__ = [
        "RcpAuthError",
        "RcpClient",
        "RcpError",
        "RcpEstopError",
        "RcpLeaseLockedError",
        "RcpNotification",
        "RcpRefusalError",
        "RcpTransportError",
        "rcp",
    ]
