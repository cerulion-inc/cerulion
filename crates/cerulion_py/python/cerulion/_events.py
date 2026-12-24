"""QoS events a Python node reacts to with ``@cerulion.on_event``.

Each event mirrors the Rust one a ``#[on_event]`` handler receives. Every
field comes from the scheduler clock or wire data, never a wall-clock read,
so a replayed run delivers the same events as the recorded one.
"""

from __future__ import annotations

import inspect
from dataclasses import dataclass
from types import FunctionType
from typing import Any, Callable, Literal, Mapping, NamedTuple, TypeVar, Union


@dataclass(frozen=True)
class BackpressureEvent:
    """An input's backpressure policy acted: a ``{"sample": N}`` decimation,
    a ``"drop_oldest"`` eviction, or a ``"block"`` deferral of the producer.
    Fires once per regime. ``policy`` reads as ``input(backpressure=...)``
    takes it; ``dropped`` is the number of messages lost (0 for block)."""

    policy: Union[str, Mapping[str, int]]
    input_name: str
    count_total: int
    count_in_regime: int
    dropped: int
    regime_started_at_ns: int
    buffer_capacity: int


@dataclass(frozen=True)
class ExpectWithinEvent:
    """An input with ``expect_within_ms`` stayed silent past its window.
    Fires once per silence regime and rearms on fresh data."""

    input_name: str
    expect_within_ms: int
    elapsed_ms: int
    count_total: int
    missed_at_ns: int


@dataclass(frozen=True)
class PromiseWithinEvent:
    """An output with ``promise_within_ms`` published nothing within its
    window. Fires once per silence regime and rearms on the next publish."""

    output_name: str
    promise_within_ms: int
    elapsed_ms: int
    count_total: int
    missed_at_ns: int


@dataclass(frozen=True)
class LivelinessEvent:
    """The publisher set of an input's topic changed: a publisher connected
    (``"alive"``), or the last one disconnected (``"lost"``)."""

    input_name: str
    state: Literal["alive", "lost", "unknown"]
    cause: Literal["publisher_connected", "publisher_disconnected", "unknown"]
    count_total: int
    changed_at_ns: int
    publisher_count: int


class _Binding(NamedTuple):
    kind: str
    port: str
    direction: str


_KINDS: dict[type[Any], tuple[str, str]] = {
    BackpressureEvent: ("backpressure", "input"),
    ExpectWithinEvent: ("expect_within", "input"),
    PromiseWithinEvent: ("promise_within", "output"),
    LivelinessEvent: ("liveliness", "input"),
}
_EVENT_TYPES = {kind: event_type for event_type, (kind, _) in _KINDS.items()}

_E = TypeVar("_E", BackpressureEvent, ExpectWithinEvent, PromiseWithinEvent, LivelinessEvent)
_H = TypeVar("_H", bound=Callable[..., Any])


def on_event(
    event_type: "type[_E]", *, input: "str | None" = None, output: "str | None" = None
) -> Callable[[_H], _H]:
    """Mark a node method ``handler(self, event)`` to run when ``event_type``
    fires on a port: ``input="name"`` for a ``BackpressureEvent``,
    ``ExpectWithinEvent`` or ``LivelinessEvent``, ``output="name"`` for a
    ``PromiseWithinEvent``.

    After every tick that succeeded and committed its outputs, the host polls
    each handler's event once, in declaration order, and calls the handler
    with the event when one is pending. Ports, loans and input views are
    closed by then. A handler that raises fails that tick (a ``NodeError``
    keeps its kind) and the handlers after it are not polled."""
    entry = _KINDS.get(event_type)
    if entry is None:
        raise TypeError(
            "on_event() takes BackpressureEvent, ExpectWithinEvent, "
            f"PromiseWithinEvent or LivelinessEvent, not {event_type!r}"
        )
    kind, direction = entry
    name = event_type.__name__
    given, other = (input, output) if direction == "input" else (output, input)
    if other is not None:
        wrong = "output" if direction == "input" else "input"
        raise TypeError(f"on_event({name}) takes {direction}=, not {wrong}=")
    if not isinstance(given, str) or not given:
        raise TypeError(f"on_event({name}) needs {direction}='<port name>'")

    def mark(handler: _H) -> _H:
        if type(handler) is not FunctionType:
            raise TypeError(f"@on_event({name}) decorates a plain method, not {handler!r}")
        if (
            inspect.iscoroutinefunction(handler)
            or inspect.isgeneratorfunction(handler)
            or inspect.isasyncgenfunction(handler)
        ):
            raise TypeError(
                f"@on_event({name}) handler {handler.__qualname__} must be a synchronous method"
            )
        if hasattr(handler, "__cerulion_on_event__"):
            raise TypeError(
                f"{handler.__qualname__} already carries an @on_event: declare one "
                "handler per event"
            )
        try:
            inspect.signature(handler).bind(None, None)
        except TypeError:
            raise TypeError(
                f"on_event handler {handler.__qualname__} must take (self, event)"
            ) from None
        setattr(handler, "__cerulion_on_event__", _Binding(kind, given, direction))
        return handler

    return mark
