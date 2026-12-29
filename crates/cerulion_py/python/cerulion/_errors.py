"""Node errors the runtime acts on by kind, the Python side of a Rust node's
``NodeError``.

A node callback (``init``, ``tick``, an ``@on_event`` handler, ``shutdown``)
that raises one of these reports its kind to the runtime along with the full
traceback. Any other exception is reported with its traceback and no kind.
"""

from __future__ import annotations

from cerulion._native import CerulionError


class NodeError(CerulionError):
    """A node failure of a declared kind. Raised bare, the kind is custom."""


class LogicNodeError(NodeError):
    """The node's own logic failed. The node keeps running."""


class InvalidInputError(NodeError):
    """The node received input it cannot use. The node keeps running."""


class FatalNodeError(NodeError):
    """The node cannot continue. The runtime stops this node, ticks it no
    more, and keeps every other node running."""


class TransportNodeError(NodeError):
    """A transport operation the node depends on failed."""


class IoNodeError(NodeError):
    """An I/O operation the node depends on failed."""


# The stable node ABI's `error_kind` codes. Fatal comes first, so a class
# that inherits from two kinds stops the node.
_KINDS = (
    (FatalNodeError, 3),
    (LogicNodeError, 1),
    (InvalidInputError, 2),
    (TransportNodeError, 5),
    (IoNodeError, 6),
    (NodeError, 4),
)


def _error_kind(error):
    for cls, code in _KINDS:
        if isinstance(error, cls):
            return code
    return None
