"""``RcpClient`` estop across a daemon restart, and estop without lease headers."""

from __future__ import annotations

import json
import re
import threading
from collections.abc import Callable, Iterator
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import pytest
from cerulion.rcp import (
    FENCING_TOKEN_HEADER,
    GRAPH_URI,
    LEASE_ID_HEADER,
    SESSION_ID_HEADER,
    RcpClient,
    RcpError,
    RcpEstopError,
    RcpRefusalError,
    RcpTransportError,
)

TOKEN = "secret-token"
LEASE_HEADERS = {LEASE_ID_HEADER, FENCING_TOKEN_HEADER}

SendEstop = Callable[[RcpClient, str], Any]
ESTOP_PATHS = [
    pytest.param(lambda client, reason: client.estop(reason=reason), id="estop"),
    pytest.param(
        lambda client, reason: client.call_tool("estop", {"reason": reason}), id="call_tool"
    ),
]


class FakeRcpd:
    """The parts of ``cerulion-rcpd`` an estop crosses: sessions, lease check, latch, graph.

    ``faults`` maps an operation (a tool name or JSON-RPC method) to answers served
    in order, one per request: an HTTP status, ``"drop"``, ``"hang"`` or
    ``"rpc_error"``. An operation with no faults left is handled normally.
    ``on_arrival`` runs in the request's own thread before the request is handled.
    """

    def __init__(self) -> None:
        self.issue_sessions = True
        self.sessions: set[str] = set()
        self.subscribed: dict[str, list[str]] = {}
        self.issued = 0
        self.latched = False
        self.graph_frames: list[tuple[str, dict[str, Any]]] = []
        self.seen: list[tuple[str, dict[str, str]]] = []
        self.faults: dict[str, list[int | str]] = {}
        self.on_arrival: Callable[[str], None] = lambda operation: None
        self.ping_listeners = False
        self.release = threading.Event()
        self._server = ThreadingHTTPServer(("127.0.0.1", 0), self._handler())
        self._thread = threading.Thread(
            target=self._server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True
        )
        self._thread.start()

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self._server.server_address[1]}/mcp"

    def restart(self) -> None:
        """Forget every session, as a new daemon process on the same port does."""
        self.sessions.clear()

    def stop(self) -> None:
        self.release.set()
        self._server.shutdown()
        self._server.server_close()
        self._thread.join(timeout=5)

    def headers_of(self, operation: str) -> list[dict[str, str]]:
        return [headers for seen, headers in self.seen if seen == operation]

    def call(self, tool: str, args: dict[str, Any], headers: dict[str, str]) -> dict[str, Any]:
        lease = headers.get(LEASE_ID_HEADER.lower())
        fence = headers.get(FENCING_TOKEN_HEADER.lower())
        if (lease, fence) != (None, None) and not (
            re.fullmatch(r"[A-Za-z0-9._:-]+", lease or "")
            and re.fullmatch(r"[1-9]\d*", fence or "")
        ):
            return {"error": {"code": -32602, "message": "the lease id header is malformed"}}
        if tool == "estop":
            self.latched = True
        elif tool == "estop_clear":
            self.latched = False
        elif self.latched:
            refusal = {"error": {"code": "estopped", "message": "the e-stop is engaged"}}
            return {
                "result": {
                    "isError": True,
                    "content": [{"type": "text", "text": json.dumps(refusal)}],
                }
            }
        self.graph_frames.append((tool, args))
        body = {"estopped": self.latched}
        return {"result": {"content": [{"type": "text", "text": json.dumps(body)}]}}

    def _handler(self) -> type[BaseHTTPRequestHandler]:
        rcpd = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:
                return

            def reply(self, status: int, body: bytes, session: str | None = None) -> None:
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                if session is not None:
                    self.send_header(SESSION_ID_HEADER, session)
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:
                """Send one update per URI this session subscribed to, then end the stream."""
                headers = {key.lower(): value for key, value in self.headers.items()}
                rcpd.seen.append(("listen", headers))
                rcpd.on_arrival("listen")
                session = headers.get(SESSION_ID_HEADER.lower(), "")
                if session not in rcpd.sessions:
                    self.reply(404, b"Not Found: Session not found")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.end_headers()
                for uri in rcpd.subscribed.get(session, []):
                    update = {
                        "jsonrpc": "2.0",
                        "method": "notifications/resources/updated",
                        "params": {"uri": uri},
                    }
                    self.wfile.write(f"data: {json.dumps(update)}\n\n".encode())
                if rcpd.ping_listeners:
                    ping = {"jsonrpc": "2.0", "id": "ping-1", "method": "ping"}
                    self.wfile.write(f"data: {json.dumps(ping)}\n\n".encode())

            def do_DELETE(self) -> None:
                rcpd.sessions.discard(self.headers.get(SESSION_ID_HEADER, ""))
                self.reply(204, b"")

            def do_POST(self) -> None:
                request = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                method = request.get("method", "ping reply")
                params = request.get("params", {})
                operation = params["name"] if method == "tools/call" else method
                headers = {key.lower(): value for key, value in self.headers.items()}
                rcpd.seen.append((operation, headers))
                rcpd.on_arrival(operation)

                presented = headers.get(SESSION_ID_HEADER.lower())
                if presented is None and rcpd.issue_sessions and method != "initialize":
                    self.reply(400, b"Bad Request: Session ID is required")
                    return
                if presented is not None and presented not in rcpd.sessions:
                    self.reply(404, b"Not Found: Session not found")
                    return
                faults = rcpd.faults.get(operation)
                fault = faults.pop(0) if faults else None
                if fault == "hang":
                    rcpd.release.wait(timeout=30)
                if fault in ("hang", "drop"):
                    return
                if isinstance(fault, int):
                    self.reply(fault, b"injected fault")
                    return

                session = None
                if fault == "rpc_error":
                    answer: dict[str, Any] = {"error": {"code": -32603, "message": "injected"}}
                elif method == "initialize":
                    if rcpd.issue_sessions:
                        rcpd.issued += 1
                        session = f"sess-{rcpd.issued}"
                        rcpd.sessions.add(session)
                    answer = {"result": {"protocolVersion": params["protocolVersion"]}}
                elif method == "tools/call":
                    answer = rcpd.call(operation, params["arguments"], headers)
                elif method == "resources/subscribe":
                    rcpd.subscribed.setdefault(presented or "", []).append(params["uri"])
                    answer = {"result": {}}
                elif method == "resources/unsubscribe":
                    rcpd.subscribed[presented or ""].remove(params["uri"])
                    answer = {"result": {}}
                elif method == "resources/read":
                    answer = {"result": {"contents": [{"uri": params["uri"], "text": "{}"}]}}
                else:
                    self.reply(202, b"")
                    return
                body = json.dumps({"jsonrpc": "2.0", "id": request["id"], **answer})
                self.reply(200, body.encode(), session)

        return Handler


@pytest.fixture
def rcpd() -> Iterator[FakeRcpd]:
    server = FakeRcpd()
    try:
        yield server
    finally:
        server.stop()


def assert_no_lease(headers: dict[str, str]) -> None:
    assert not {name.lower() for name in LEASE_HEADERS} & headers.keys()


@pytest.mark.parametrize("send", ESTOP_PATHS)
def test_first_estop_after_a_restart_latches_and_reaches_the_graph(
    rcpd: FakeRcpd, send: SendEstop
) -> None:
    client = RcpClient(rcpd.url, token=TOKEN)
    client.connect()
    assert client.session_id == "sess-1"
    rcpd.restart()

    assert send(client, "halt") == {"estopped": True}

    assert rcpd.latched is True
    assert rcpd.graph_frames == [("estop", {"reason": "halt"})]
    assert client.session_id == "sess-2"
    first, second = rcpd.headers_of("estop")
    assert first["mcp-session-id"] == "sess-1"
    assert second["mcp-session-id"] == "sess-2"
    assert second["authorization"] == f"Bearer {TOKEN}"
    with pytest.raises(RcpEstopError):
        RcpClient(rcpd.url, token=TOKEN).call_tool("arm.step")


@pytest.mark.parametrize("send", ESTOP_PATHS)
@pytest.mark.parametrize(
    ("fault", "error", "status"),
    [
        (404, RcpTransportError, 404),
        (500, RcpTransportError, 500),
        ("drop", RcpTransportError, None),
        ("rpc_error", RcpRefusalError, None),
    ],
)
def test_a_failed_resend_reaches_the_caller_without_another_resend(
    rcpd: FakeRcpd,
    send: SendEstop,
    fault: int | str,
    error: type[RcpError],
    status: int | None,
) -> None:
    client = RcpClient(rcpd.url)
    client.connect()
    rcpd.restart()
    rcpd.faults["estop"] = [fault]

    with pytest.raises(error) as caught:
        send(client, "halt")

    assert caught.value.status == status
    assert len(rcpd.headers_of("estop")) == 2
    assert rcpd.graph_frames == []


def test_a_failed_reopen_reaches_the_caller(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    client.connect()
    rcpd.restart()
    rcpd.faults["initialize"] = [503]

    with pytest.raises(RcpTransportError) as caught:
        client.estop()

    assert caught.value.status == 503
    assert len(rcpd.headers_of("initialize")) == 2
    assert len(rcpd.headers_of("estop")) == 1


def test_estop_recovers_when_a_half_opened_session_expires(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    rcpd.faults["notifications/initialized"] = ["drop"]
    with pytest.raises(RcpTransportError):
        client.connect()
    assert (client.session_id, client.connected) == ("sess-1", False)
    rcpd.restart()

    assert client.estop() == {"estopped": True}

    assert rcpd.graph_frames == [("estop", {})]


@pytest.mark.parametrize(
    ("operation", "send"),
    [
        ("arm.step", lambda client: client.call_tool("arm.step", {"q": [0.1]})),
        ("estop_clear", lambda client: client.clear_estop(reason="clear")),
        ("resources/read", lambda client: client.read_graph()),
    ],
)
def test_other_calls_are_not_resent_after_a_restart(
    rcpd: FakeRcpd, operation: str, send: Callable[[RcpClient], Any]
) -> None:
    client = RcpClient(rcpd.url)
    client.connect()
    rcpd.restart()

    with pytest.raises(RcpTransportError) as caught:
        send(client)

    assert caught.value.status == 404
    assert client.session_id is None
    assert client.connected is False
    assert len(rcpd.headers_of(operation)) == 1
    assert len(rcpd.headers_of("initialize")) == 1
    assert rcpd.graph_frames == []


@pytest.mark.parametrize("send", ESTOP_PATHS)
@pytest.mark.parametrize("state", ["connected", "restarted", "unconnected"])
@pytest.mark.parametrize("source", ["constructor", "set_lease"])
@pytest.mark.parametrize(
    ("lease_id", "fencing_token"),
    [
        pytest.param("lease-1", 7, id="valid"),
        pytest.param("lease/1", 7, id="bad-id"),
        pytest.param("lease-1", 0, id="bad-token"),
        pytest.param("lease-\u2603", 7, id="not-encodable-in-a-header"),
    ],
)
def test_estop_ignores_the_lease(
    rcpd: FakeRcpd,
    send: SendEstop,
    state: str,
    source: str,
    lease_id: str,
    fencing_token: int,
) -> None:
    if source == "constructor":
        client = RcpClient(rcpd.url, lease_id=lease_id, fencing_token=fencing_token)
    else:
        client = RcpClient(rcpd.url)
        client.set_lease(lease_id, fencing_token)
    if state != "unconnected":
        client.clear_lease()
        client.connect()
        client.set_lease(lease_id, fencing_token)
    if state == "restarted":
        rcpd.restart()

    assert send(client, "halt") == {"estopped": True}

    assert rcpd.latched is True
    assert rcpd.graph_frames == [("estop", {"reason": "halt"})]
    for _, headers in rcpd.seen:
        assert_no_lease(headers)
    assert (client.lease_id, client.fencing_token) == (lease_id, str(fencing_token))


def test_other_calls_keep_the_lease_headers_around_an_estop(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url, lease_id="lease-1", fencing_token=7)
    client.call_tool("arm.step")
    client.estop()
    client.clear_estop()
    client.read_graph()

    assert_no_lease(rcpd.headers_of("estop")[0])
    for operation in (
        "initialize",
        "notifications/initialized",
        "arm.step",
        "estop_clear",
        "resources/read",
    ):
        (headers,) = rcpd.headers_of(operation)
        assert headers[LEASE_ID_HEADER] == "lease-1"
        assert headers[FENCING_TOKEN_HEADER] == "7"


@pytest.mark.parametrize("send", ESTOP_PATHS)
@pytest.mark.parametrize("fault", [401, 423, 500, 503, "drop", "hang", "rpc_error"])
def test_other_estop_failures_are_not_retried(
    rcpd: FakeRcpd, send: SendEstop, fault: int | str
) -> None:
    client = RcpClient(rcpd.url, timeout=0.5 if fault == "hang" else 30.0)
    client.connect()
    rcpd.faults["estop"] = [fault]

    with pytest.raises(RcpError) as caught:
        send(client, "halt")

    assert caught.value.status == (fault if isinstance(fault, int) else None)
    assert len(rcpd.headers_of("estop")) == 1
    assert len(rcpd.headers_of("initialize")) == 1
    assert client.session_id == "sess-1"


def test_a_404_without_a_session_is_not_retried(rcpd: FakeRcpd) -> None:
    rcpd.issue_sessions = False
    client = RcpClient(rcpd.url)
    client.connect()
    assert client.session_id is None
    rcpd.faults["estop"] = [404]

    with pytest.raises(RcpTransportError) as caught:
        client.estop()

    assert caught.value.status == 404
    assert len(rcpd.headers_of("estop")) == 1


def test_a_refused_connection_is_not_retried(monkeypatch: pytest.MonkeyPatch) -> None:
    server = FakeRcpd()
    client = RcpClient(server.url)
    try:
        client.connect()
    finally:
        server.stop()
    opened = 0
    open_connection = client._open_connection

    def counted() -> Any:
        nonlocal opened
        opened += 1
        return open_connection()

    monkeypatch.setattr(client, "_open_connection", counted)
    with pytest.raises(RcpTransportError):
        client.estop()

    assert opened == 1


ARM = "robot://state/arm"


def updated_uris(client: RcpClient) -> list[str]:
    return [event["params"]["uri"] for event in client.listen_notifications()]


def estop_after_losing(rcpd: FakeRcpd, *uris: str) -> RcpClient:
    client = RcpClient(rcpd.url)
    client.connect()
    for uri in uris:
        client.subscribe_resource(uri)
    rcpd.restart()
    assert client.estop() == {"estopped": True}
    return client


@pytest.mark.parametrize("send", ESTOP_PATHS)
def test_the_next_listener_reports_subscriptions_lost_to_an_estop(
    rcpd: FakeRcpd, send: SendEstop
) -> None:
    client = RcpClient(rcpd.url)
    client.subscribe_graph()
    client.subscribe_resource(ARM)
    assert updated_uris(client) == [GRAPH_URI, ARM]
    rcpd.restart()
    rcpd.seen.clear()

    assert send(client, "halt") == {"estopped": True}

    assert rcpd.graph_frames == [("estop", {"reason": "halt"})]
    assert [operation for operation, _ in rcpd.seen] == [
        "estop",
        "initialize",
        "notifications/initialized",
        "estop",
    ]
    with pytest.raises(RcpTransportError, match="session was replaced") as caught:
        next(client.listen_notifications())
    assert str(caught.value).endswith(f"subscribe again to: {GRAPH_URI}, {ARM}")
    assert caught.value.status is None
    assert rcpd.headers_of("listen") == []

    assert updated_uris(client) == []
    client.subscribe_graph()
    client.subscribe_resource(ARM)
    assert updated_uris(client) == [GRAPH_URI, ARM]


def test_the_loss_is_raised_by_the_iterator_not_by_the_call(rcpd: FakeRcpd) -> None:
    client = estop_after_losing(rcpd, GRAPH_URI, ARM)
    rcpd.seen.clear()

    listener = client.listen_notifications()
    with pytest.raises(ValueError, match="timeout"):
        client.listen_notifications(timeout=-1)
    with pytest.raises(ValueError, match="max_events"):
        client.listen_notifications(max_events=-1)

    with pytest.raises(RcpTransportError) as caught:
        next(listener)
    assert str(caught.value).endswith(f"subscribe again to: {GRAPH_URI}, {ARM}")
    assert rcpd.seen == []

    client.subscribe_graph()
    assert updated_uris(client) == [GRAPH_URI]


def test_a_listener_created_before_the_estop_reports_the_loss(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    client.subscribe_graph()
    listener = client.listen_notifications()
    rcpd.restart()
    client.estop()

    with pytest.raises(RcpTransportError, match="subscriptions were lost"):
        next(listener)

    assert rcpd.headers_of("listen") == []


def test_subscribing_again_clears_the_report(rcpd: FakeRcpd) -> None:
    client = estop_after_losing(rcpd, GRAPH_URI, ARM)
    client.subscribe_graph()
    client.subscribe_resource(ARM)

    assert updated_uris(client) == [GRAPH_URI, ARM]


def test_the_report_names_only_uris_not_subscribed_again(rcpd: FakeRcpd) -> None:
    client = estop_after_losing(rcpd, GRAPH_URI, ARM)
    client.subscribe_graph()

    with pytest.raises(RcpTransportError) as caught:
        next(client.listen_notifications())

    assert str(caught.value).endswith(f"subscribe again to: {ARM}")
    assert updated_uris(client) == [GRAPH_URI]


def test_close_clears_the_report(rcpd: FakeRcpd) -> None:
    client = estop_after_losing(rcpd, GRAPH_URI)
    client.close()

    assert updated_uris(client) == []


def test_no_loss_is_reported_without_active_subscriptions(rcpd: FakeRcpd) -> None:
    assert updated_uris(estop_after_losing(rcpd)) == []

    client = RcpClient(rcpd.url)
    client.subscribe_graph()
    client.unsubscribe_graph()
    rcpd.restart()
    client.estop()
    assert updated_uris(client) == []


def test_an_estop_on_a_live_session_keeps_its_subscriptions(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    client.subscribe_graph()
    client.estop()

    assert updated_uris(client) == [GRAPH_URI]


@pytest.mark.parametrize("failing", ["initialize", "estop"])
def test_the_loss_is_still_reported_when_the_resend_fails(rcpd: FakeRcpd, failing: str) -> None:
    client = RcpClient(rcpd.url)
    client.subscribe_graph()
    rcpd.restart()
    rcpd.faults[failing] = [503]
    with pytest.raises(RcpTransportError) as caught:
        client.estop()
    assert caught.value.status == 503

    assert client.estop() == {"estopped": True}

    with pytest.raises(RcpTransportError, match="subscriptions were lost"):
        next(client.listen_notifications())
