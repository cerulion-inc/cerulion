"""The wire header of a received frame, as a typed value."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class WireHeader:
    """The header the publisher stamped on a received frame.

    ``sequence`` and ``timestamp_ns`` are the publisher's stamps, not the
    receive time, so a replayed frame reads exactly as the recorded one.
    ``step_tag`` is 0 for an untagged frame."""

    schema_hash: int
    total_size: int
    sequence: int
    timestamp_ns: int
    step_tag: int


def _message_header(message):
    message._check_alive()
    header = _received_header(message._owner)
    if header is None:
        raise ValueError("a loaned or locally encoded message has no received wire header")
    if not message._whole_frame:
        raise ValueError(
            "a nested message has no wire header of its own; read the top-level message's"
        )
    return header


def _received_header(owner):
    from cerulion._api import Frame
    from cerulion._bag import Record

    if isinstance(owner, (Frame, Record)):
        return WireHeader(
            owner.schema_hash,
            owner.total_size,
            owner.sequence,
            owner.timestamp_ns,
            owner.step_tag,
        )
    read = getattr(owner, "_wire_header", None)
    return None if read is None else WireHeader(*read())
