"""External wake sources and raw ingress publishers for Python nodes."""

from __future__ import annotations

from dataclasses import dataclass, field
from types import TracebackType
from typing import TYPE_CHECKING, Callable, Literal, Protocol

from cerulion._native import WIRE_HEADER_SIZE
from cerulion._typed import _encode_message, _schema_arg, _schema_mismatch

if TYPE_CHECKING:
    from cerulion._typed import Message, SchemaSet


class _HasFileno(Protocol):
    def fileno(self) -> int: ...


def _unsigned(name: str, value: int, bits: int) -> int:
    if not isinstance(value, int) or isinstance(value, bool):
        raise TypeError(f"{name} must be an int")
    if not 0 <= value < (1 << bits):
        raise ValueError(f"{name} must be in [0, {(1 << bits) - 1}]")
    return value


@dataclass(frozen=True)
class ExternalSource:
    """A source the host uses to wake an ``external=True`` node."""

    kind: Literal["device_fd", "doorbell_fd", "host_driven"]
    fd: int
    _owner: object | None = field(default=None, repr=False, compare=False)

    def __post_init__(self) -> None:
        if self.kind in ("device_fd", "doorbell_fd"):
            _unsigned("fd", self.fd, 31)
        elif self.kind != "host_driven" or type(self.fd) is not int or self.fd != -1:
            raise ValueError("invalid external source kind or fd")

    @staticmethod
    def device_fd(fd_or_obj: int | _HasFileno) -> ExternalSource:
        """Poll an fd without draining it. Keep the fd open while it is registered."""
        if isinstance(fd_or_obj, int):
            return ExternalSource("device_fd", fd_or_obj)
        if not callable(getattr(fd_or_obj, "fileno", None)):
            raise TypeError("device_fd expects an int or an object with fileno()")
        return ExternalSource("device_fd", fd_or_obj.fileno(), _owner=fd_or_obj)

    @staticmethod
    def doorbell_fd(fd: int) -> ExternalSource:
        """Transfer the read fd to the host, which drains and closes it.

        Keep only the writer for an external process or native helper to ring.
        Use this in place of Rust's ``ExternalSource::Blocking(FnOnce)``: the
        single embedded CPython interpreter does not run Python callbacks on a
        detached helper thread. After returning the source, do not read or close
        the transferred fd from Python.
        """
        return ExternalSource("doorbell_fd", fd)

    @staticmethod
    def host_driven() -> ExternalSource:
        """Fire only when the embedding host calls ``trigger_external``."""
        return ExternalSource("host_driven", -1)


class _HostRawPublisher(Protocol):
    def ensure_open(self) -> None: ...
    def publish_raw(self, frame: bytes) -> int: ...
    def register_egress(self) -> None: ...
    def close(self) -> None: ...


class _HostRawIngress(Protocol):
    def create_publisher(
        self, topic: str, schema_hash: int, max_slice_len: int, full_queue: str
    ) -> _HostRawPublisher: ...


class RawIngress:
    """Create dynamic publishers through a live node context."""

    def __init__(
        self, host: _HostRawIngress, schemas: SchemaSet, now_ns: Callable[[], int]
    ) -> None:
        self._host = host
        self._schemas = schemas
        self._now_ns = now_ns

    def create_publisher(
        self,
        topic: str,
        schema: str | type[Message] | None = None,
        *,
        schemas: SchemaSet | None = None,
        schema_hash: int | None = None,
        max_slice_len: int | None = None,
        full_queue: Literal["config_default", "discard"] = "config_default",
    ) -> RawPublisher:
        """Use a message class or schema name, or pass a hash and frame capacity.

        A schema name resolves in the node's schema set unless ``schemas``
        overrides it. ``max_slice_len`` counts the whole frame, including its
        header. With a schema it defaults to that schema's capacity. Pass
        ``full_queue="discard"`` for non-blocking device ingress when a slow
        subscriber must not stall the sender.
        """
        if (schema is None) == (schema_hash is None):
            raise TypeError("exactly one of schema or schema_hash is required")
        name = None
        if schema is not None:
            if isinstance(schema, str) and schemas is None:
                schemas = self._schemas
            schemas, name = _schema_arg(schema, schemas, "create_publisher()")
            assert schemas is not None and name is not None
            schema_hash, _, default_capacity = schemas.output_meta(name)
            if max_slice_len is None:
                max_slice_len = default_capacity
        elif schemas is not None:
            raise TypeError("schemas requires schema")
        if max_slice_len is None:
            raise TypeError("max_slice_len is required without a schema capacity")
        assert schema_hash is not None
        schema_hash = _unsigned("schema_hash", schema_hash, 64)
        max_slice_len = _unsigned("max_slice_len", max_slice_len, 32)
        minimum = (
            WIRE_HEADER_SIZE
            if schemas is None or name is None
            else schemas._native.min_frame_len(name)
        )
        if max_slice_len < minimum:
            raise ValueError(f"max_slice_len must hold a complete {minimum}-byte frame")
        host = self._host.create_publisher(topic, schema_hash, max_slice_len, full_queue)
        return RawPublisher(host, schemas, name, schema_hash, self._now_ns)


class RawPublisher:
    """Publish directly to a dynamic topic while the node context is alive."""

    def __init__(
        self,
        host: _HostRawPublisher,
        schemas: SchemaSet | None,
        schema: str | None,
        schema_hash: int,
        now_ns: Callable[[], int],
    ) -> None:
        self._host = host
        self._schemas = schemas
        self._schema = schema
        self._schema_hash = schema_hash
        self._now_ns = now_ns
        self._next_sequence = 0

    def publish_raw(self, frame: bytes | bytearray | memoryview) -> int:
        """Publish a complete wire frame without changing its header."""
        if isinstance(frame, bytes):
            return self._host.publish_raw(frame)
        view = memoryview(frame)
        if not view.c_contiguous or view.itemsize != 1:
            raise TypeError("frame must be a contiguous buffer of single-byte items")
        return self._host.publish_raw(view.tobytes())

    def publish(
        self,
        payload: dict | Message,
        *,
        timestamp_ns: int | None = None,
        sequence: int | None = None,
    ) -> int:
        """Encode and publish a typed frame, returning the recipient count.

        Defaults to the node's active clock and a sequence starting at zero.
        An explicit sequence restarts that counter; raw frames leave it alone.
        """
        self._host.ensure_open()
        if self._schemas is None or self._schema is None:
            raise TypeError("typed publish requires a publisher created with a schema")
        if self._schemas.schema_hash(self._schema) != self._schema_hash:
            raise _schema_mismatch(f"{self._schema!r} has changed since publisher creation")
        stamp = self._now_ns() if timestamp_ns is None else _unsigned(
            "timestamp_ns", timestamp_ns, 64
        )
        seq = self._next_sequence if sequence is None else _unsigned("sequence", sequence, 32)
        frame = _encode_message(self._schemas, self._schema, payload, stamp, seq)
        recipients = self.publish_raw(frame)
        self._next_sequence = (seq + 1) & 0xFFFFFFFF
        return recipients

    def register_egress(self) -> None:
        """Announce this dynamic topic for egress under the graph's transport policy."""
        self._host.register_egress()

    def close(self) -> None:
        """Release the publisher. Safe to call more than once."""
        self._host.close()

    def __enter__(self) -> RawPublisher:
        self._host.ensure_open()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()
