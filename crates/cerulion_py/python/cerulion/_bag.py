"""MCAP bag reading and writing facade."""

from __future__ import annotations

import numbers
import struct
from typing import Any, NamedTuple, TypeVar, overload

from cerulion import _native
from cerulion._api import Frame
from cerulion._native import BagError, WIRE_HEADER_SIZE
from cerulion._typed import (
    Message,
    SchemaSet,
    _is_message_type,
    _schema_arg,
    _view,
    _view_arguments,
)

M = TypeVar("M", bound=Message)


class TopicInfo(NamedTuple):
    name: str
    schema_name: str
    schema_hash: int
    count: int


_U64_MAX = (1 << 64) - 1


def _time_ns(name, value):
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, numbers.Integral):
        raise TypeError(f"{name} must be an int of nanoseconds, not {type(value).__name__}")
    value = int(value)
    if not 0 <= value <= _U64_MAX:
        raise ValueError(f"{name} must be in [0, 2**64), got {value}")
    return value


class Record:
    """One recorded wire frame. ``log_time_ns`` is the time the recorder
    stamped on it (the MCAP ``log_time``); a ``Record`` built from raw bytes
    alone has no recorder, so it reports the wire ``timestamp_ns``."""

    def __init__(self, raw, log_time_ns=None):
        self._raw = bytes(raw)
        if len(self._raw) < WIRE_HEADER_SIZE:
            raise BagError(
                f"bag record is {len(self._raw)} bytes, shorter than the "
                f"{WIRE_HEADER_SIZE}-byte wire header"
            )
        (
            self._schema_hash,
            self._total_size,
            _offset_table_offset,
            _offset_table_count,
            self._sequence,
            self._timestamp_ns,
            self._step_tag,
        ) = struct.unpack_from("<QIIIIQQ", self._raw)
        if self._total_size != len(self._raw):
            raise BagError(
                f"bag record total_size={self._total_size} does not match "
                f"record length {len(self._raw)}"
            )
        log_time_ns = _time_ns("log_time_ns", log_time_ns)
        self._log_time_ns = self._timestamp_ns if log_time_ns is None else log_time_ns

    def _check_alive(self):
        return None

    @property
    def schema_hash(self):
        return self._schema_hash

    @property
    def total_size(self):
        return self._total_size

    @property
    def sequence(self):
        return self._sequence

    @property
    def timestamp_ns(self):
        return self._timestamp_ns

    @property
    def log_time_ns(self):
        """The MCAP ``log_time`` of the record in nanoseconds."""
        return self._log_time_ns

    @property
    def step_tag(self):
        """The wire header's step tag as an int (0 means untagged)."""
        return self._step_tag

    @property
    def raw(self):
        return self._raw

    @property
    def payload(self):
        return memoryview(self._raw)[WIRE_HEADER_SIZE:]

    def to_bytes(self):
        return bytes(self.payload)

    @overload
    def view(self, schema: "type[M]") -> "M": ...
    @overload
    def view(self, schema: str, *, schemas: "SchemaSet | None" = None) -> Any: ...
    def view(self, schema, *extra, schemas=None):
        """The typed view of this record as ``schema``: a message class, or a
        schema name with ``schemas=``."""
        _view_arguments(extra, "view()")
        schemas, schema = _schema_arg(schema, schemas, "view()")
        descriptor = schemas._native.resolve_frame_buffer(self.raw, schema)
        layout = schemas.layout(descriptor["schema"])
        return _view(
            self.payload, layout, schemas, descriptor["variables"], self, whole_frame=True
        )


class _Messages:
    """The ``(topic, Record)`` iterator ``Bag.messages()`` returns.

    A thin shell over the native iterator rather than a generator: a finished
    generator keeps raising ``StopIteration`` on its own, so it would never
    reach the native closed-bag check and a drained public iterator would not
    report ``bag.close()`` the way the native one does.
    """

    __slots__ = ("_native",)

    def __init__(self, native):
        self._native = native

    def __iter__(self):
        return self

    def __next__(self):
        topic, raw, log_time_ns = next(self._native)
        return topic, Record(raw, log_time_ns)


class Bag:
    def __init__(self, native):
        self._native = native

    @property
    def completeness(self):
        """How the recording ended: ``"finalized"``,
        ``"truncated_at_chunk_boundary"`` (it stopped at a record boundary
        without its summary) or ``"torn_tail"`` (it stopped inside a record
        or on a bad chunk CRC). Only a bag opened with
        ``allow_unfinalized=True`` can report the last two; a bag whose
        recording the reader cannot interpret (an unsupported wire header
        version) raises ``BagError`` at open instead."""
        return self._native.completeness

    def topics(self):
        """The user topics as ``TopicInfo``. A bag that did not end cleanly has
        no summary: it lists only topics with a recovered message, with an
        empty ``schema_name`` and the ``schema_hash`` of the topic's first
        frame."""
        return [TopicInfo(*topic) for topic in self._native.topics()]

    def messages(self, topics=None, *, start_ns=None, end_ns=None):
        """``(topic, Record)`` in file order for ``topics`` (one name or an
        iterable of names; default every user topic). ``start_ns`` and
        ``end_ns`` keep only records whose MCAP ``log_time`` lies in the
        half-open window ``[start_ns, end_ns)``: ``start_ns`` is included,
        ``end_ns`` is not, so adjacent windows never repeat a record, and
        ``start_ns == end_ns`` selects nothing. An omitted ``end_ns`` leaves
        the window open, so a record at ``2**64 - 1`` is read. A record outside
        the window is skipped before it is copied."""
        if isinstance(topics, str):
            topics = [topics]
        elif topics is not None:
            topics = list(topics)
        start_ns = _time_ns("start_ns", start_ns)
        end_ns = _time_ns("end_ns", end_ns)
        if start_ns is not None and end_ns is not None and start_ns > end_ns:
            raise ValueError(f"start_ns {start_ns} is after end_ns {end_ns}")
        return _Messages(self._native.messages(topics, start_ns, end_ns))

    def metadata(self):
        """The bag's metadata records as ``(name, {key: value})`` in file
        order. Raises ``BagError`` for a bag opened with ``allow_unfinalized``
        that did not end cleanly."""
        return self._native.metadata()

    def attachments(self):
        """The bag's attachments as ``(name, media_type, data)`` in file
        order. Raises ``BagError`` for a bag opened with ``allow_unfinalized``
        that did not end cleanly."""
        return self._native.attachments()

    def close(self):
        self._native.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False


def open_bag(path, *, allow_unfinalized=False):
    """Open a bag. By default only a finalized bag opens; a bag that was cut
    short raises ``BagError``. With ``allow_unfinalized=True`` a bag a crash
    cut short opens too, over the complete messages before the cut (read
    into memory once); see ``Bag.completeness``. Such a bag has no summary, so
    ``Bag.metadata()`` and ``Bag.attachments()`` raise ``BagError``. A bag the
    reader cannot interpret (a channel at an unsupported wire header version)
    raises ``BagError`` rather than opening cut short."""
    return Bag(_native.open_bag(path, allow_unfinalized=allow_unfinalized))


def _as_bytes(value, what):
    if isinstance(value, bytes):
        return value
    try:
        view = memoryview(value)
    except TypeError:
        raise TypeError(
            f"{what} must be a bytes-like object, not {type(value).__name__}"
        ) from None
    if not view.contiguous or view.itemsize != 1:
        raise TypeError(f"{what} must be a contiguous buffer of single-byte items")
    return view.tobytes()


def _topic_schema(topic, schema, schema_hash, wire_fixed_size, where):
    if not isinstance(topic, str):
        raise TypeError(f"{where}: topic must be a str, not {type(topic).__name__}")
    if _is_message_type(schema):
        if schema_hash is not None or wire_fixed_size:
            raise TypeError(
                f"{where}: a message class carries its own schema hash and fixed size"
            )
        schemas, name = _schema_arg(schema, None, where)
        return topic, name, schemas.schema_hash(name), schemas.layout(name).fixed_size
    if isinstance(schema, str):
        if isinstance(schema_hash, bool) or not isinstance(schema_hash, numbers.Integral):
            raise TypeError(f"{where}: a schema name needs an int schema_hash")
        return topic, schema, int(schema_hash), int(wire_fixed_size)
    raise TypeError(
        f"{where}: expected a message class or a schema name, not {type(schema).__name__}"
    )


_TOPIC_KEYS = {"topic", "name", "schema", "schema_name", "schema_hash", "wire_fixed_size"}


def _topic_entry(entry):
    where = "create_bag()"
    if isinstance(entry, TopicInfo):
        return _topic_schema(entry.name, entry.schema_name, entry.schema_hash, 0, where)
    if isinstance(entry, dict):
        unknown = set(entry) - _TOPIC_KEYS
        if unknown:
            names = ", ".join(sorted(map(str, unknown)))
            raise TypeError(f"{where}: unknown topic key(s): {names}")
        return _topic_schema(
            entry.get("topic", entry.get("name")),
            entry.get("schema", entry.get("schema_name")),
            entry.get("schema_hash"),
            entry.get("wire_fixed_size", 0),
            where,
        )
    if isinstance(entry, tuple) and len(entry) == 2:
        return _topic_schema(entry[0], entry[1], None, 0, where)
    if isinstance(entry, tuple) and len(entry) == 3:
        return _topic_schema(*entry, 0, where)
    if isinstance(entry, tuple) and len(entry) == 4:
        return _topic_schema(*entry, where)
    raise TypeError(
        f"{where}: a topic is a TopicInfo, a dict, or a tuple of (topic, schema_class), "
        "(topic, schema_name, schema_hash) or (topic, schema_name, schema_hash, wire_fixed_size)"
    )


class BagWriter:
    """A bag being written; ``create_bag()`` makes one. Used as a context
    manager it finalizes on a normal exit and abandons on an exception.

    The writer reads no clock: every time it stores comes from the caller or
    from the frame's own wire header, so the same calls make the same file."""

    def __init__(self, native):
        self._native = native

    @property
    def closed(self):
        """``True`` once the writer was finalized or abandoned."""
        return self._native.closed

    def _registered_topic_schema(self, topic):
        return self._native._registered_topic_schema(topic)

    def register_topic(self, topic, schema, schema_hash=None, wire_fixed_size=0):
        """Add a topic and return its channel id: ``register_topic(topic,
        message_class)``, or ``register_topic(topic, schema_name, schema_hash,
        wire_fixed_size)``."""
        return self._native.register_topic(
            *_topic_schema(topic, schema, schema_hash, wire_fixed_size, "register_topic()")
        )

    def write_message(self, topic, frame, *, sequence=None, log_time_ns=None, publish_time_ns=None):
        """Record one complete wire frame on a registered ``topic``: a
        ``Record``, a ``Frame`` or the frame's bytes. Its length and wire
        header are checked, and its ``schema_hash`` must equal the one the
        topic was registered with. A topic that is unregistered or reserved
        (``__cerulion/``) raises ``BagError``. ``sequence`` and
        ``publish_time_ns`` default to the
        header's. ``log_time_ns`` defaults to a ``Record``'s own
        ``log_time_ns``, and for a ``Frame`` or bytes to ``publish_time_ns``."""
        if isinstance(frame, Record):
            raw = frame.raw
            if log_time_ns is None:
                log_time_ns = frame.log_time_ns
        elif isinstance(frame, Frame):
            raw = bytes(frame.raw)
        else:
            raw = _as_bytes(frame, "frame")
        self._native.write_message(
            topic,
            raw,
            sequence=sequence,
            log_time_ns=_time_ns("log_time_ns", log_time_ns),
            publish_time_ns=_time_ns("publish_time_ns", publish_time_ns),
        )

    def write_metadata(self, name, values):
        """Write a metadata record: ``values`` maps ``str`` to ``str``."""
        self._native.write_metadata(name, dict(values))

    def write_attachment(self, name, media_type, data, *, log_time_ns=0, create_time_ns=0):
        """Write an attachment; both times default to 0."""
        self._native.write_attachment(
            name,
            media_type,
            _as_bytes(data, "data"),
            log_time_ns=_time_ns("log_time_ns", log_time_ns),
            create_time_ns=_time_ns("create_time_ns", create_time_ns),
        )

    def flush(self):
        """End the open chunk now, so what was written survives a crash."""
        self._native.flush()

    def finalize(self):
        """Write the summary and close the bag."""
        self._native.finalize()

    def abandon(self):
        """Close the bag without a summary, keeping what was written (it opens
        with ``allow_unfinalized=True``). A closed writer is left alone."""
        self._native.abandon()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        if not self.closed:
            if exc_type is None:
                self.finalize()
            else:
                self.abandon()
        return False


def create_bag(path, topics=(), *, chunk_max_bytes=None, compression=None, overwrite=False):
    """Create a bag at ``path`` and return its ``BagWriter``. ``topics`` are
    registered up front, each a ``TopicInfo``, a dict (``topic``, ``schema`` or
    ``schema_name``, ``schema_hash``, ``wire_fixed_size``), or a tuple of
    ``(topic, schema_class)``, ``(topic, schema_name, schema_hash)`` or
    ``(topic, schema_name, schema_hash, wire_fixed_size)``; more can follow
    with ``BagWriter.register_topic``. ``chunk_max_bytes`` is the size at which
    a chunk ends by itself; ``compression`` is ``None``, ``"zstd"`` or
    ``("zstd", level)``.

    By default ``create_bag`` refuses an existing ``path`` so an open or saved
    recording is never truncated in place. Pass ``overwrite=True`` to write to
    a separate temporary file beside ``path`` and atomically replace ``path``
    only when ``finalize()`` succeeds."""
    if not isinstance(overwrite, bool):
        raise TypeError("overwrite must be a bool")
    if isinstance(topics, (str, bytes, dict)):
        raise TypeError("create_bag(): topics is a sequence of topics, not one topic")
    entries = [_topic_entry(entry) for entry in topics]
    if chunk_max_bytes is not None:
        if isinstance(chunk_max_bytes, bool) or not isinstance(chunk_max_bytes, numbers.Integral):
            raise TypeError("chunk_max_bytes must be an int")
        if chunk_max_bytes < 1:
            raise ValueError("chunk_max_bytes must be at least 1")
        chunk_max_bytes = int(chunk_max_bytes)
    level = None
    if isinstance(compression, tuple):
        if len(compression) != 2:
            raise TypeError('compression is None, "zstd" or ("zstd", level)')
        compression, level = compression
    if compression == "none":
        compression = None
    return BagWriter(
        _native.create_bag(path, entries, chunk_max_bytes, compression, level, overwrite)
    )
