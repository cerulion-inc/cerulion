"""Pure-Python MCP Streamable HTTP client for ``cerulion-rcpd`` and RCP gateways.

Uses only the Python 3.10+ standard library so ``from cerulion.rcp import RcpClient``
works with or without the compiled ``cerulion._native`` extension.
"""

from __future__ import annotations

import http.client
import ipaddress
import json
import math
import ssl
import threading
import time
import types
from collections.abc import Iterator
from dataclasses import dataclass, field
from typing import Any, TypedDict
from urllib.parse import urlsplit

from cerulion._version import __version__ as CLIENT_VERSION

DEFAULT_PROTOCOL_VERSION = "2025-06-18"
DEFAULT_TIMEOUT = 30.0
CLIENT_NAME = "cerulion-py"

GRAPH_URI = "robot://graph"
STATE_URI_PREFIX = "robot://state/"

SESSION_ID_HEADER = "Mcp-Session-Id"
PROTOCOL_VERSION_HEADER = "MCP-Protocol-Version"
LEASE_ID_HEADER = "x-cerulion-lease-id"
FENCING_TOKEN_HEADER = "x-cerulion-fencing-token"

_ESTOP_TOOL = "estop"

_ESTOP_ERROR_CODES = frozenset(
    {
        "estopped",
        "estop_engaged",
        "estop_overtaken",
        "estop_clear_disabled",
    }
)


class RcpError(Exception):
    """Base error for RCP client failures."""

    def __init__(
        self,
        message: str,
        *,
        code: str | int | None = None,
        status: int | None = None,
        payload: Any = None,
    ) -> None:
        super().__init__(message)
        self.message = message
        self.code = code
        self.status = status
        self.payload = payload


class RcpAuthError(RcpError):
    """Authentication or authorization failed (HTTP 401 or 403)."""


class RcpLeaseLockedError(RcpError):
    """Robot control lease is held by another caller (HTTP 423)."""

    def __init__(
        self,
        message: str,
        *,
        holder_email: str | None = None,
        holder_client: str | None = None,
        acquired_at: str | None = None,
        observe_url: str | None = None,
        code: str | int | None = "lease_locked",
        status: int = 423,
        payload: Any = None,
    ) -> None:
        super().__init__(message, code=code, status=status, payload=payload)
        self.holder_email = holder_email
        self.holder_client = holder_client
        self.acquired_at = acquired_at
        self.observe_url = observe_url


class RcpRefusalError(RcpError):
    """Server refused a tool call or JSON-RPC request."""

    def __init__(
        self,
        message: str,
        *,
        code: str | int | None = None,
        receipt: dict[str, Any] | None = None,
        safety_class: str | None = None,
        may_have_executed: bool = False,
        status: int | None = None,
        payload: Any = None,
    ) -> None:
        super().__init__(message, code=code, status=status, payload=payload)
        self.receipt = receipt
        self.safety_class = safety_class
        self.may_have_executed = may_have_executed


class RcpEstopError(RcpRefusalError):
    """Tool call was refused because the e-stop latch is engaged."""


class RcpTransportError(RcpError):
    """HTTP, socket, timeout, SSE framing, or JSON protocol error."""

    _session_expired = False


class _RcpNotificationRequired(TypedDict):
    jsonrpc: str
    method: str


class RcpNotification(_RcpNotificationRequired, total=False):
    """A decoded MCP JSON-RPC notification."""

    params: dict[str, Any]


@dataclass(frozen=True)
class _Endpoint:
    scheme: str
    host: str
    port: int | None
    target: str


@dataclass(frozen=True)
class _Lease:
    lease_id: str
    fencing_token: str


@dataclass(eq=False)
class _Session:
    """One MCP session. It is ready once the handshake sets ``initialize_result``."""

    protocol_version: str
    session_id: str | None = None
    initialize_result: dict[str, Any] | None = None
    last_event_id: str | None = None
    subscriptions: set[str] = field(default_factory=set)

    @property
    def ready(self) -> bool:
        return self.initialize_result is not None


def _validate_header_value(name: str, value: str) -> str:
    if not isinstance(value, str):
        raise TypeError(f"{name} must be a string")
    if not value or not value.strip():
        raise ValueError(f"{name} must be non-empty")
    if "\r" in value or "\n" in value:
        raise ValueError(f"{name} must not contain CR or LF characters")
    return value


def _is_loopback_host(host: str) -> bool:
    normalized = host.rstrip(".").lower()
    if normalized == "localhost" or normalized.endswith(".localhost"):
        return True
    addr = normalized.split("%", 1)[0]
    try:
        return ipaddress.ip_address(addr).is_loopback
    except ValueError:
        return False


def _parse_endpoint(base_url: str) -> _Endpoint:
    if not isinstance(base_url, str) or not base_url.strip():
        raise ValueError("base_url must be a non-empty http or https URL")
    parts = urlsplit(base_url.strip())
    scheme = parts.scheme.lower()
    if scheme not in ("http", "https"):
        raise ValueError(f"unsupported URL scheme {parts.scheme!r}: expected http or https")
    if not parts.hostname:
        raise ValueError(f"base_url has no host: {base_url!r}")
    try:
        port = parts.port
    except ValueError as exc:
        raise ValueError(f"invalid port in base_url: {base_url!r}") from exc
    if port is None and ":" in parts.hostname:
        port = 443 if scheme == "https" else 80
    path = parts.path
    if not path or path == "/":
        path = "/mcp"
    target = f"{path}?{parts.query}" if parts.query else path
    return _Endpoint(scheme=scheme, host=parts.hostname, port=port, target=target)


def _decode_json_body(raw: bytes) -> Any:
    if not raw or not raw.strip():
        return None
    try:
        return json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return None


def _extract_field(containers: list[dict[str, Any]], *names: str) -> str | None:
    for container in containers:
        for name in names:
            val = container.get(name)
            if isinstance(val, str) and val:
                return val
    return None


def _lease_locked_error(body: bytes) -> RcpLeaseLockedError:
    payload = _decode_json_body(body)
    containers: list[dict[str, Any]] = []
    if isinstance(payload, dict):
        containers.append(payload)
        for key in ("lease", "holder", "error", "detail", "data"):
            nested = payload.get(key)
            if isinstance(nested, dict):
                containers.append(nested)
    holder_email = _extract_field(containers, "holder_email", "holderEmail", "email")
    holder_client = _extract_field(containers, "holder_client", "holderClient", "client")
    acquired_at = _extract_field(containers, "acquired_at", "acquiredAt")
    observe_url = _extract_field(containers, "observe_url", "observeUrl")
    message = _extract_field(containers, "message", "detail")
    if not message:
        text = body.decode("utf-8", errors="replace").strip()
        if text and payload is None:
            message = text
        elif holder_email:
            message = f"robot lease is held by {holder_email}"
        else:
            message = "robot lease is locked (HTTP 423)"
    code = _extract_field(containers, "code") or "lease_locked"
    return RcpLeaseLockedError(
        message,
        holder_email=holder_email,
        holder_client=holder_client,
        acquired_at=acquired_at,
        observe_url=observe_url,
        code=code,
        status=423,
        payload=payload if payload is not None else body.decode("utf-8", errors="replace"),
    )


def _http_error(status: int, reason: str, body: bytes) -> RcpError:
    if status in (401, 403):
        payload = _decode_json_body(body)
        text = body.decode("utf-8", errors="replace").strip()
        message = text or f"HTTP {status} {reason}"
        if isinstance(payload, dict):
            err_obj = payload.get("error")
            if isinstance(err_obj, dict) and isinstance(err_obj.get("message"), str):
                message = err_obj["message"]
            elif isinstance(payload.get("message"), str):
                message = payload["message"]
        return RcpAuthError(
            message,
            code=status,
            status=status,
            payload=payload if payload is not None else text,
        )
    if status == 423:
        return _lease_locked_error(body)
    payload = _decode_json_body(body)
    text = body.decode("utf-8", errors="replace").strip()
    detail = f": {text}" if text else ""
    return RcpTransportError(
        f"HTTP {status} {reason}{detail}",
        code=status,
        status=status,
        payload=payload if payload is not None else text,
    )


def _media_type(content_type: str | None) -> str:
    if not content_type:
        return ""
    return content_type.split(";", 1)[0].strip().lower()


def _parse_sse_data_payload(data_lines: list[str]) -> Any:
    raw = "\n".join(data_lines).strip()
    if not raw:
        return None
    try:
        return json.loads(raw)
    except json.JSONDecodeError as exc:
        raise RcpTransportError(f"invalid JSON in SSE event: {exc}", payload=raw) from exc


class _SseNotificationParser:
    def __init__(self, last_event_id: str | None = None) -> None:
        self._data_lines: list[str] = []
        self.last_event_id: str | None = last_event_id
        self._pending_id: str | None = None
        self._has_pending_id = False

    def feed(self, raw_line: bytes) -> RcpNotification | tuple[str, Any] | None:
        try:
            line = raw_line.decode("utf-8").rstrip("\r\n")
        except UnicodeDecodeError as exc:
            raise RcpTransportError("invalid UTF-8 in SSE event") from exc
        if not line:
            return self._dispatch()
        if line.startswith(":"):
            return None
        field, sep, value = line.partition(":")
        if sep and value.startswith(" "):
            value = value[1:]
        if field == "data":
            self._data_lines.append(value)
        elif field == "id" and "\x00" not in value:
            self._pending_id = value
            self._has_pending_id = True
        return None

    def _dispatch(self) -> RcpNotification | tuple[str, Any] | None:
        data_lines, self._data_lines = self._data_lines, []
        if self._has_pending_id:
            self.last_event_id = self._pending_id
            self._pending_id = None
            self._has_pending_id = False
        message = _parse_sse_data_payload(data_lines)
        if message is None:
            return None
        if not isinstance(message, dict) or message.get("jsonrpc") != "2.0":
            raise RcpTransportError(
                "unexpected JSON-RPC notification shape in SSE", payload=message
            )
        method = message.get("method")
        if "id" in message:
            if method == "ping":
                return ("ping", message["id"])
            raise RcpTransportError(
                "unexpected JSON-RPC notification shape in SSE", payload=message
            )
        if not isinstance(method, str) or not method:
            raise RcpTransportError(
                "unexpected JSON-RPC notification shape in SSE", payload=message
            )
        notification: RcpNotification = {"jsonrpc": "2.0", "method": method}
        if "params" in message:
            params = message["params"]
            if not isinstance(params, dict):
                raise RcpTransportError(
                    "unexpected JSON-RPC notification shape in SSE", payload=message
                )
            notification["params"] = params
        return notification


def _read_sse_response(
    response: http.client.HTTPResponse,
    expected_id: int,
) -> dict[str, Any]:
    """Read an SSE stream line by line until the JSON-RPC response for expected_id arrives."""
    data_lines: list[str] = []
    while True:
        raw_line = response.readline()
        if not raw_line:
            if data_lines:
                msg = _parse_sse_data_payload(data_lines)
                if isinstance(msg, dict) and msg.get("id") == expected_id:
                    return msg
            raise RcpTransportError(
                f"SSE stream ended before JSON-RPC response for id {expected_id}"
            )
        line = raw_line.decode("utf-8", errors="replace").rstrip("\r\n")
        if line == "":
            if data_lines:
                msg = _parse_sse_data_payload(data_lines)
                data_lines = []
                if isinstance(msg, dict) and msg.get("id") == expected_id:
                    return msg
            continue
        if line.startswith(":"):
            continue
        field, sep, value = line.partition(":")
        if sep and value.startswith(" "):
            value = value[1:]
        if field == "data":
            data_lines.append(value)


def _extract_first_text(content: Any) -> str | None:
    if not isinstance(content, list):
        return None
    for block in content:
        if isinstance(block, dict) and block.get("type") == "text":
            text = block.get("text")
            if isinstance(text, str):
                return text
    return None


def _raise_rpc_error(error: Any) -> None:
    if not isinstance(error, dict):
        raise RcpRefusalError(str(error), payload=error)
    code = error.get("code")
    message = error.get("message")
    if not isinstance(message, str) or not message:
        message = f"JSON-RPC error {code}"
    data = error.get("data")
    data_code = data.get("code") if isinstance(data, dict) else None
    if isinstance(data_code, str) and data_code in _ESTOP_ERROR_CODES:
        raise RcpEstopError(message, code=data_code, payload=error)
    raise RcpRefusalError(message, code=code, payload=error)


def _raise_tool_refusal(result: dict[str, Any]) -> None:
    text = _extract_first_text(result.get("content"))
    parsed: Any = None
    if text is not None:
        try:
            parsed = json.loads(text)
        except json.JSONDecodeError:
            parsed = None
    code: str | int | None = None
    message = text or "tool call refused"
    receipt: dict[str, Any] | None = None
    safety_class: str | None = None
    may_have_executed = False
    if isinstance(parsed, dict):
        err_obj = parsed.get("error")
        if isinstance(err_obj, dict):
            raw_code = err_obj.get("code")
            if isinstance(raw_code, (str, int)):
                code = raw_code
            raw_msg = err_obj.get("message")
            if isinstance(raw_msg, str) and raw_msg:
                message = raw_msg
        if isinstance(parsed.get("receipt"), dict):
            receipt = parsed["receipt"]
        if isinstance(parsed.get("safety_class"), str):
            safety_class = parsed["safety_class"]
        if isinstance(parsed.get("may_have_executed"), bool):
            may_have_executed = parsed["may_have_executed"]
    payload = parsed if parsed is not None else result
    if isinstance(code, str) and code in _ESTOP_ERROR_CODES:
        raise RcpEstopError(
            message,
            code=code,
            receipt=receipt,
            safety_class=safety_class,
            may_have_executed=may_have_executed,
            payload=payload,
        )
    raise RcpRefusalError(
        message,
        code=code,
        receipt=receipt,
        safety_class=safety_class,
        may_have_executed=may_have_executed,
        payload=payload,
    )


class RcpClient:
    """MCP Streamable HTTP client for ``cerulion-rcpd`` and hosted RCP gateways."""

    def __init__(
        self,
        base_url: str,
        token: str | None = None,
        lease_id: str | None = None,
        fencing_token: int | str | None = None,
        protocol_version: str = DEFAULT_PROTOCOL_VERSION,
        timeout: float = DEFAULT_TIMEOUT,
        *,
        allow_insecure_http: bool = False,
        ssl_context: ssl.SSLContext | None = None,
    ) -> None:
        self._endpoint = _parse_endpoint(base_url)
        self._base_url = base_url.strip()
        if not isinstance(allow_insecure_http, bool):
            raise TypeError("allow_insecure_http must be a bool")
        self._allow_insecure_http = allow_insecure_http
        self._token = _validate_header_value("token", token) if token is not None else None
        if self._token is not None:
            self._require_secure_transport("bearer token")
        self._protocol_version = _validate_header_value("protocol_version", protocol_version)
        if not isinstance(timeout, (int, float)) or isinstance(timeout, bool) or timeout <= 0:
            raise ValueError("timeout must be a positive number")
        self._timeout = float(timeout)
        self._ssl_context = ssl_context

        self._lease: _Lease | None = None
        if lease_id is not None or fencing_token is not None:
            if lease_id is None or fencing_token is None:
                raise ValueError("lease_id and fencing_token must both be provided together")
            self.set_lease(lease_id, fencing_token)

        # Guards the fields below. Never held during network I/O, so no other
        # call can hold up an estop.
        self._lock = threading.Lock()
        self._session: _Session | None = None
        self._next_id = 0
        self._lost_subscriptions: set[str] = set()

    @property
    def base_url(self) -> str:
        return self._base_url

    @property
    def session_id(self) -> str | None:
        session = self._session
        return session.session_id if session is not None else None

    @property
    def protocol_version(self) -> str:
        session = self._session
        return session.protocol_version if session is not None else self._protocol_version

    @property
    def server_info(self) -> dict[str, Any] | None:
        session = self._session
        if session is None or session.initialize_result is None:
            return None
        info = session.initialize_result.get("serverInfo")
        return info if isinstance(info, dict) else None

    @property
    def capabilities(self) -> dict[str, Any] | None:
        session = self._session
        if session is None or session.initialize_result is None:
            return None
        caps = session.initialize_result.get("capabilities")
        return caps if isinstance(caps, dict) else None

    @property
    def lease_id(self) -> str | None:
        return self._lease.lease_id if self._lease is not None else None

    @property
    def fencing_token(self) -> str | None:
        return self._lease.fencing_token if self._lease is not None else None

    @property
    def connected(self) -> bool:
        session = self._session
        return session is not None and session.ready

    def _require_secure_transport(self, credential_kind: str) -> None:
        if (
            self._endpoint.scheme == "http"
            and not self._allow_insecure_http
            and not _is_loopback_host(self._endpoint.host)
        ):
            raise ValueError(
                f"refusing to send {credential_kind} over plain HTTP to non-loopback host "
                f"{self._endpoint.host!r}; use https:// or pass allow_insecure_http=True"
            )

    def _adopt_session(self, session: _Session) -> None:
        """Make ``session`` current unless another thread already has a ready one."""
        with self._lock:
            if self._session is None or not self._session.ready:
                self._session = session

    def _expire_session(self, session: _Session) -> None:
        """Drop ``session``, but not a newer one that has already replaced it."""
        with self._lock:
            if self._session is session:
                self._session = None

    def set_lease(self, lease_id: str, fencing_token: int | str) -> None:
        """Attach a control lease and fencing token to subsequent requests."""
        clean_lease = _validate_header_value("lease_id", lease_id)
        if isinstance(fencing_token, bool) or not isinstance(fencing_token, (int, str)):
            raise TypeError("fencing_token must be an int or string")
        clean_token = _validate_header_value("fencing_token", str(fencing_token))
        self._require_secure_transport("lease credentials")
        self._lease = _Lease(lease_id=clean_lease, fencing_token=clean_token)

    def clear_lease(self) -> None:
        """Remove any attached control lease headers from subsequent requests."""
        self._lease = None

    def connect(self) -> dict[str, Any]:
        """Perform MCP ``initialize`` and ``notifications/initialized`` handshake."""
        session = self._ensure_connected()
        assert session.initialize_result is not None
        return session.initialize_result

    def _handshake(self, *, attach_lease: bool = True) -> _Session:
        session = _Session(self._protocol_version)
        result = self._rpc_request(
            session,
            "initialize",
            {
                "protocolVersion": self._protocol_version,
                "capabilities": {},
                "clientInfo": {"name": CLIENT_NAME, "version": CLIENT_VERSION},
            },
            capture_session=True,
            attach_lease=attach_lease,
        )
        if not isinstance(result, dict):
            raise RcpTransportError("initialize returned a non-object result", payload=result)
        negotiated = result.get("protocolVersion")
        if isinstance(negotiated, str) and negotiated.strip():
            session.protocol_version = negotiated
        # Adopted before it is ready so close() can end a half-opened session.
        self._adopt_session(session)
        self._rpc_notify(session, "notifications/initialized", attach_lease=attach_lease)
        session.initialize_result = result
        self._adopt_session(session)
        return session

    def close(self) -> None:
        """Terminate the active MCP session with HTTP DELETE, if one was assigned."""
        with self._lock:
            session = self._session
            self._session = None
            self._lost_subscriptions = set()
        if session is None or session.session_id is None:
            return
        headers = self._base_headers(session)
        conn = self._open_connection()
        try:
            conn.request("DELETE", self._endpoint.target, headers=headers)
            resp = conn.getresponse()
            body = resp.read()
            if resp.status in (200, 202, 204, 404, 405):
                return
            raise _http_error(resp.status, resp.reason, body)
        except RcpError:
            raise
        except (OSError, http.client.HTTPException) as exc:
            raise RcpTransportError(f"failed to close RCP session: {exc}") from exc
        finally:
            conn.close()

    def __enter__(self) -> RcpClient:
        self.connect()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_val: BaseException | None,
        exc_tb: types.TracebackType | None,
    ) -> None:
        try:
            self.close()
        except RcpError:
            if exc_type is None:
                raise

    def read_graph(self) -> dict[str, Any]:
        """Read and parse the ``robot://graph`` JSON document."""
        text = self._read_text_resource(GRAPH_URI)
        try:
            data = json.loads(text)
        except json.JSONDecodeError as exc:
            raise RcpTransportError(
                f"resources/read for {GRAPH_URI} returned invalid JSON: {exc}",
                payload=text,
            ) from exc
        if not isinstance(data, dict):
            raise RcpTransportError(
                f"{GRAPH_URI} did not return a JSON object", payload=data
            )
        return data

    def read_state(self, name: str) -> Any:
        """Read ``robot://state/{name}``, parsing JSON when valid or returning raw text."""
        if not isinstance(name, str) or not name.strip():
            raise ValueError("state name must be a non-empty string")
        text = self._read_text_resource(f"{STATE_URI_PREFIX}{name}")
        try:
            return json.loads(text)
        except json.JSONDecodeError:
            return text

    def read_resource(self, uri: str) -> str:
        """Read the text contents of any advertised resource URI."""
        if not isinstance(uri, str) or not uri.strip():
            raise ValueError("resource URI must be a non-empty string")
        return self._read_text_resource(uri)

    def list_resources(self) -> list[dict[str, Any]]:
        """Return all resources advertised by the server, following cursors."""
        session = self._ensure_connected()
        resources: list[dict[str, Any]] = []
        cursor: str | None = None
        seen_cursors: set[str] = set()
        while True:
            params: dict[str, Any] | None = {"cursor": cursor} if cursor is not None else None
            result = self._rpc_request(session, "resources/list", params)
            if not isinstance(result, dict):
                raise RcpTransportError(
                    "resources/list returned a non-object result", payload=result
                )
            page = result.get("resources")
            if not isinstance(page, list):
                raise RcpTransportError(
                    "resources/list result missing resources list", payload=result
                )
            resources.extend(page)
            next_cursor = result.get("nextCursor")
            if not isinstance(next_cursor, str) or not next_cursor:
                break
            if next_cursor in seen_cursors:
                raise RcpTransportError(
                    f"resources/list pagination loop on cursor {next_cursor!r}"
                )
            seen_cursors.add(next_cursor)
            cursor = next_cursor
        return resources

    def list_tools(self) -> list[dict[str, Any]]:
        """Return all tools advertised by the server (following pagination cursors)."""
        session = self._ensure_connected()
        tools: list[dict[str, Any]] = []
        cursor: str | None = None
        seen_cursors: set[str] = set()
        while True:
            params: dict[str, Any] | None = {"cursor": cursor} if cursor is not None else None
            result = self._rpc_request(session, "tools/list", params)
            if not isinstance(result, dict):
                raise RcpTransportError("tools/list returned a non-object result", payload=result)
            page = result.get("tools")
            if not isinstance(page, list):
                raise RcpTransportError("tools/list result missing tools list", payload=result)
            tools.extend(page)
            next_cursor = result.get("nextCursor")
            if not isinstance(next_cursor, str) or not next_cursor:
                break
            if next_cursor in seen_cursors:
                raise RcpTransportError(f"tools/list pagination loop on cursor {next_cursor!r}")
            seen_cursors.add(next_cursor)
            cursor = next_cursor
        return tools

    def ping(self) -> dict[str, Any]:
        """Send the MCP ``ping`` request."""
        session = self._ensure_connected()
        result = self._rpc_request(session, "ping")
        if not isinstance(result, dict):
            raise RcpTransportError("ping returned a non-object result", payload=result)
        return result

    def subscribe_resource(self, uri: str) -> None:
        """Subscribe to updates for a resource URI."""
        if not isinstance(uri, str) or not uri.strip():
            raise ValueError("resource URI must be a non-empty string")
        session = self._ensure_connected()
        self._rpc_request(session, "resources/subscribe", {"uri": uri})
        with self._lock:
            session.subscriptions.add(uri)
            self._lost_subscriptions.discard(uri)

    def unsubscribe_resource(self, uri: str) -> None:
        """Unsubscribe from updates for a resource URI."""
        if not isinstance(uri, str) or not uri.strip():
            raise ValueError("resource URI must be a non-empty string")
        session = self._ensure_connected()
        self._rpc_request(session, "resources/unsubscribe", {"uri": uri})
        with self._lock:
            session.subscriptions.discard(uri)
            self._lost_subscriptions.discard(uri)

    def subscribe_graph(self) -> None:
        """Subscribe to updates for ``robot://graph``."""
        self.subscribe_resource(GRAPH_URI)

    def unsubscribe_graph(self) -> None:
        """Unsubscribe from updates for ``robot://graph``."""
        self.unsubscribe_resource(GRAPH_URI)

    def listen_notifications(
        self,
        *,
        timeout: float | None = None,
        max_events: int | None = None,
    ) -> Iterator[RcpNotification]:
        """Yield MCP notifications from the session's standalone SSE stream.

        When ``timeout`` is ``None``, each socket read uses the client's
        configured ``timeout`` rather than blocking indefinitely. Only one
        listener should be open per session at a time; ``Last-Event-ID`` is
        tracked across calls within a session so the server can replay missed
        events when resuming.

        If ``estop`` replaced an expired session that had subscriptions, the
        next listener raises ``RcpTransportError`` once, naming the lost URIs
        that have not been subscribed again.
        """
        if timeout is not None and (
            isinstance(timeout, bool)
            or not isinstance(timeout, (int, float))
            or not math.isfinite(timeout)
            or timeout < 0
        ):
            raise ValueError("timeout must be a finite non-negative number or None")
        if max_events is not None and (
            isinstance(max_events, bool) or not isinstance(max_events, int) or max_events < 0
        ):
            raise ValueError("max_events must be a non-negative integer or None")

        def stream() -> Iterator[RcpNotification]:
            self._raise_lost_subscriptions()
            if max_events == 0 or timeout == 0:
                return
            session = self._ensure_connected()
            max_socket_timeout = 86_400.0
            deadline = time.monotonic() + float(timeout) if timeout is not None else None
            conn = self._open_connection()
            response: http.client.HTTPResponse | None = None
            reading_stream = False
            try:
                headers = self._base_headers(session)
                headers["Accept"] = "text/event-stream"
                if session.last_event_id is not None:
                    headers["Last-Event-ID"] = session.last_event_id
                if timeout is not None:
                    conn.timeout = min(self._timeout, float(timeout), max_socket_timeout)
                conn.request("GET", self._endpoint.target, headers=headers)
                sock = conn.sock
                response = conn.getresponse()
                if response.status < 200 or response.status >= 300:
                    body = response.read()
                    raise self._response_error(response, body, session)
                if _media_type(response.getheader("Content-Type")) != "text/event-stream":
                    body = response.read()
                    raise RcpTransportError(
                        "notification stream response is not text/event-stream",
                        status=response.status,
                        payload=body.decode("utf-8", errors="replace"),
                    )
                reading_stream = True
                parser = _SseNotificationParser(last_event_id=session.last_event_id)
                count = 0
                while max_events is None or count < max_events:
                    if deadline is not None:
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            break
                        active_sock = conn.sock or sock
                        if active_sock is not None:
                            active_sock.settimeout(min(remaining, max_socket_timeout))
                    try:
                        raw_line = response.readline()
                    except TimeoutError:
                        if deadline is not None:
                            break
                        raise
                    if not raw_line:
                        break
                    event = parser.feed(raw_line)
                    session.last_event_id = parser.last_event_id
                    if isinstance(event, tuple):
                        try:
                            self._rpc_reply(session, event[1], {}, deadline=deadline)
                        except TimeoutError:
                            if deadline is not None:
                                break
                            raise
                    elif event is not None:
                        count += 1
                        yield event
            except RcpError:
                raise
            except (OSError, http.client.HTTPException) as exc:
                if isinstance(exc, TimeoutError) and reading_stream and deadline is not None:
                    return
                raise RcpTransportError(f"RCP notification stream failed: {exc}") from exc
            finally:
                if response is not None:
                    response.close()
                conn.close()

        return stream()

    def call_tool(self, name: str, args: dict[str, Any] | None = None) -> Any:
        """Invoke a tool by name and return its parsed result payload.

        ``estop`` carries no lease headers and is resent once if the session expired.
        """
        if not isinstance(name, str) or not name.strip():
            raise ValueError("tool name must be a non-empty string")
        if args is not None and not isinstance(args, dict):
            raise TypeError("args must be a dict or None")
        params = {"name": name, "arguments": args if args is not None else {}}
        if name == _ESTOP_TOOL:
            result = self._request_estop(params)
        else:
            session = self._ensure_connected()
            result = self._rpc_request(session, "tools/call", params)
        if not isinstance(result, dict):
            raise RcpTransportError("tools/call returned a non-object result", payload=result)
        if result.get("isError"):
            _raise_tool_refusal(result)
        text = _extract_first_text(result.get("content"))
        if text is not None:
            try:
                return json.loads(text)
            except json.JSONDecodeError:
                return text
        if "structuredContent" in result:
            return result["structuredContent"]
        return result

    def estop(self, reason: str | None = None) -> Any:
        """Engage the robot e-stop latch."""
        if reason is not None and not isinstance(reason, str):
            raise TypeError("reason must be a string or None")
        args = {"reason": reason} if reason is not None else {}
        return self.call_tool(_ESTOP_TOOL, args)

    def clear_estop(self, **kwargs: Any) -> Any:
        """Clear the robot e-stop latch via ``estop_clear``."""
        return self.call_tool("estop_clear", kwargs)

    def _request_estop(self, params: dict[str, Any]) -> Any:
        """Send estop, once more on a new session if the server lost the current one.

        An expired-session 404 means the tool handler never saw the request. The
        handshake omits the lease too, so a bad lease cannot block the stop.
        Lost subscriptions are left for the next listener to report.
        """
        failed = self._session
        try:
            return self._request_estop_once(failed, params)
        except RcpTransportError as exc:
            if not exc._session_expired:
                raise
        with self._lock:
            current = self._session
            if failed is not None:
                kept = current.subscriptions if current is not None else set()
                self._lost_subscriptions |= failed.subscriptions - kept
                failed.subscriptions = set()
        return self._request_estop_once(current, params)

    def _request_estop_once(self, session: _Session | None, params: dict[str, Any]) -> Any:
        if session is None or not session.ready:
            session = self._handshake(attach_lease=False)
        return self._rpc_request(session, "tools/call", params, attach_lease=False)

    def _raise_lost_subscriptions(self) -> None:
        with self._lock:
            uris = self._lost_subscriptions
            self._lost_subscriptions = set()
        if not uris:
            return
        lost = ", ".join(sorted(uris))
        raise RcpTransportError(
            "the RCP session was replaced while sending estop and its subscriptions "
            f"were lost; subscribe again to: {lost}"
        )

    def _ensure_connected(self) -> _Session:
        session = self._session
        if session is not None and session.ready:
            return session
        opened = self._handshake()
        session = self._session
        return session if session is not None and session.ready else opened

    def _open_connection(self) -> http.client.HTTPConnection:
        if self._endpoint.scheme == "https":
            return http.client.HTTPSConnection(
                self._endpoint.host,
                self._endpoint.port,
                timeout=self._timeout,
                context=self._ssl_context,
            )
        return http.client.HTTPConnection(
            self._endpoint.host,
            self._endpoint.port,
            timeout=self._timeout,
        )

    def _base_headers(
        self,
        session: _Session,
        *,
        attach_lease: bool = True,
    ) -> dict[str, str]:
        headers = {
            "Accept": "application/json, text/event-stream",
            PROTOCOL_VERSION_HEADER: session.protocol_version,
        }
        if self._token is not None:
            headers["Authorization"] = f"Bearer {self._token}"
        if session.session_id is not None:
            headers[SESSION_ID_HEADER] = session.session_id
        if attach_lease and self._lease is not None:
            headers[LEASE_ID_HEADER] = self._lease.lease_id
            headers[FENCING_TOKEN_HEADER] = self._lease.fencing_token
        return headers

    def _next_request_id(self) -> int:
        with self._lock:
            self._next_id += 1
            return self._next_id

    def _response_error(
        self, resp: http.client.HTTPResponse, body: bytes, session: _Session
    ) -> RcpError:
        error = _http_error(resp.status, resp.reason, body)
        if resp.status == 404 and session.session_id is not None:
            self._expire_session(session)
            if isinstance(error, RcpTransportError):
                error._session_expired = True
        return error

    def _rpc_request(
        self,
        session: _Session,
        method: str,
        params: dict[str, Any] | None = None,
        *,
        capture_session: bool = False,
        attach_lease: bool = True,
    ) -> Any:
        req_id = self._next_request_id()
        payload: dict[str, Any] = {"jsonrpc": "2.0", "id": req_id, "method": method}
        if params is not None:
            payload["params"] = params
        encoded = json.dumps(payload).encode("utf-8")
        headers = self._base_headers(session, attach_lease=attach_lease)
        headers["Content-Type"] = "application/json"

        conn = self._open_connection()
        try:
            conn.request("POST", self._endpoint.target, body=encoded, headers=headers)
            resp = conn.getresponse()
            if resp.status < 200 or resp.status >= 300:
                body = resp.read()
                raise self._response_error(resp, body, session)
            if capture_session:
                session.session_id = resp.getheader(SESSION_ID_HEADER) or None
            media = _media_type(resp.getheader("Content-Type"))
            if media == "text/event-stream":
                message = _read_sse_response(resp, req_id)
            else:
                body = resp.read()
                try:
                    message = json.loads(body.decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                    raise RcpTransportError(
                        f"invalid JSON response for {method}: {exc}",
                        status=resp.status,
                        payload=body.decode("utf-8", errors="replace"),
                    ) from exc
        except RcpError:
            raise
        except (OSError, http.client.HTTPException) as exc:
            raise RcpTransportError(f"RCP request {method} failed: {exc}") from exc
        finally:
            conn.close()

        if not isinstance(message, dict):
            raise RcpTransportError(
                f"unexpected JSON-RPC message shape for {method}", payload=message
            )
        if "error" in message and message["error"] is not None:
            _raise_rpc_error(message["error"])
        if "result" not in message:
            raise RcpTransportError(
                f"JSON-RPC response for {method} missing result", payload=message
            )
        return message["result"]

    def _rpc_reply(
        self,
        session: _Session,
        req_id: Any,
        result: dict[str, Any],
        *,
        deadline: float | None = None,
    ) -> None:
        encoded = json.dumps({"jsonrpc": "2.0", "id": req_id, "result": result}).encode("utf-8")
        headers = self._base_headers(session)
        headers["Content-Type"] = "application/json"
        max_socket_timeout = 86_400.0
        conn = self._open_connection()
        try:
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("listener deadline exceeded before ping reply")
                conn.timeout = min(self._timeout, remaining, max_socket_timeout)
            conn.request("POST", self._endpoint.target, body=encoded, headers=headers)
            sock = conn.sock
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("listener deadline exceeded during ping reply")
                if sock is not None:
                    sock.settimeout(min(self._timeout, remaining, max_socket_timeout))
            resp = conn.getresponse()
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("listener deadline exceeded reading ping reply")
                active_sock = conn.sock or sock
                if active_sock is not None:
                    active_sock.settimeout(min(self._timeout, remaining, max_socket_timeout))
            body = resp.read()
            if resp.status < 200 or resp.status >= 300:
                raise self._response_error(resp, body, session)
        except RcpError:
            raise
        except TimeoutError:
            if deadline is not None:
                raise
            raise RcpTransportError("RCP reply failed: timed out")
        except (OSError, http.client.HTTPException) as exc:
            raise RcpTransportError(f"RCP reply failed: {exc}") from exc
        finally:
            conn.close()

    def _rpc_notify(
        self,
        session: _Session,
        method: str,
        params: dict[str, Any] | None = None,
        *,
        attach_lease: bool = True,
    ) -> None:
        payload: dict[str, Any] = {"jsonrpc": "2.0", "method": method}
        if params is not None:
            payload["params"] = params
        encoded = json.dumps(payload).encode("utf-8")
        headers = self._base_headers(session, attach_lease=attach_lease)
        headers["Content-Type"] = "application/json"

        conn = self._open_connection()
        try:
            conn.request("POST", self._endpoint.target, body=encoded, headers=headers)
            resp = conn.getresponse()
            body = resp.read()
            if resp.status < 200 or resp.status >= 300:
                raise self._response_error(resp, body, session)
        except RcpError:
            raise
        except (OSError, http.client.HTTPException) as exc:
            raise RcpTransportError(f"RCP notification {method} failed: {exc}") from exc
        finally:
            conn.close()

    def _read_text_resource(self, uri: str) -> str:
        session = self._ensure_connected()
        result = self._rpc_request(session, "resources/read", {"uri": uri})
        if not isinstance(result, dict):
            raise RcpTransportError(
                f"resources/read for {uri} returned a non-object result", payload=result
            )
        contents = result.get("contents")
        if not isinstance(contents, list) or not contents:
            raise RcpTransportError(
                f"resources/read for {uri} returned empty contents", payload=result
            )
        first = contents[0]
        if not isinstance(first, dict) or not isinstance(first.get("text"), str):
            raise RcpTransportError(
                f"resources/read for {uri} returned no text content", payload=result
            )
        return first["text"]


__all__ = [
    "CLIENT_NAME",
    "CLIENT_VERSION",
    "DEFAULT_PROTOCOL_VERSION",
    "DEFAULT_TIMEOUT",
    "FENCING_TOKEN_HEADER",
    "GRAPH_URI",
    "LEASE_ID_HEADER",
    "PROTOCOL_VERSION_HEADER",
    "SESSION_ID_HEADER",
    "STATE_URI_PREFIX",
    "RcpAuthError",
    "RcpClient",
    "RcpError",
    "RcpEstopError",
    "RcpLeaseLockedError",
    "RcpNotification",
    "RcpRefusalError",
    "RcpTransportError",
]
