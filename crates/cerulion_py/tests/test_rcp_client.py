"""Contract and unit tests for the pure-Python MCP Streamable HTTP ``RcpClient``."""

from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import threading
import time
import types
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Self

import cerulion
import pytest
from cerulion.rcp import (
    FENCING_TOKEN_HEADER,
    GRAPH_URI,
    LEASE_ID_HEADER,
    PROTOCOL_VERSION_HEADER,
    SESSION_ID_HEADER,
    RcpAuthError,
    RcpClient,
    RcpError,
    RcpEstopError,
    RcpLeaseLockedError,
    RcpRefusalError,
    RcpTransportError,
    _parse_endpoint,
)


@dataclass
class RecordedRequest:
    method: str
    path: str
    headers: dict[str, str]
    body: Any


@dataclass
class MockRcpState:
    expected_token: str | None = "secret-token"
    session_id: str | None = "sess-42"
    negotiated_protocol_version: str | None = None
    use_sse: bool = False
    keep_sse_open: bool = False
    sse_emit_notification: bool = False
    forced_status: int | None = None
    forced_body: Any = None
    delete_status: int = 204
    estopped: bool = False
    estop_clear_operator_only: bool = False
    graph_doc: dict[str, Any] = field(
        default_factory=lambda: {
            "robot": "spot_alpha",
            "nodes": [{"id": "arm", "type": "arm_node"}],
            "catalog": {"entries": [{"topic": "/arm/state", "publishers": 1}]},
        }
    )
    state_docs: dict[str, Any] = field(
        default_factory=lambda: {"arm": {"joints": [0.1, -0.2, 0.3], "seq": 7}}
    )
    raw_state_texts: dict[str, str] = field(default_factory=lambda: {"mode": "idle"})
    valid_session_ids: set[str] | None = None
    next_session_seq: int = 0
    tools: list[dict[str, Any]] = field(
        default_factory=lambda: [
            {"name": "arm.step", "description": "Step arm", "inputSchema": {"type": "object"}},
            {"name": "estop", "description": "Stop robot", "inputSchema": {"type": "object"}},
            {
                "name": "estop_clear",
                "description": "Clear e-stop",
                "inputSchema": {"type": "object"},
            },
        ]
    )
    tool_page_size: int | None = None
    requests: list[RecordedRequest] = field(default_factory=list)
    release_sse: threading.Event = field(default_factory=threading.Event)


class MockRcpServer:
    """In-process ``ThreadingHTTPServer`` implementing the ``cerulion-rcpd`` wire contract."""

    def __init__(self, state: MockRcpState | None = None) -> None:
        self.state = state or MockRcpState()
        self._server = ThreadingHTTPServer(("127.0.0.1", 0), self._make_handler())
        self.host, self.port = self._server.server_address
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            kwargs={"poll_interval": 0.05},
            daemon=True,
        )

    @property
    def base_url(self) -> str:
        return f"http://{self.host}:{self.port}"

    def mcp_url(self, path: str = "/mcp") -> str:
        return f"http://{self.host}:{self.port}{path}"

    def __enter__(self) -> Self:
        self._thread.start()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_val: BaseException | None,
        exc_tb: types.TracebackType | None,
    ) -> None:
        self.state.release_sse.set()
        self._server.shutdown()
        self._server.server_close()
        self._thread.join(timeout=5)

    def _make_handler(self) -> type[BaseHTTPRequestHandler]:
        state = self.state

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format: str, *args: Any) -> None:
                return

            def _record(self, raw_body: bytes) -> Any:
                parsed: Any = None
                if raw_body:
                    try:
                        parsed = json.loads(raw_body.decode("utf-8"))
                    except json.JSONDecodeError:
                        parsed = raw_body.decode("utf-8", errors="replace")
                state.requests.append(
                    RecordedRequest(
                        method=self.command,
                        path=self.path,
                        headers={k.lower(): v for k, v in self.headers.items()},
                        body=parsed,
                    )
                )
                return parsed

            def _send_bytes(
                self,
                status: int,
                body: bytes,
                content_type: str = "application/json",
                extra_headers: dict[str, str] | None = None,
            ) -> None:
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                if extra_headers:
                    for key, value in extra_headers.items():
                        self.send_header(key, value)
                self.end_headers()
                if body:
                    self.wfile.write(body)

            def _check_auth_and_forced(self) -> bool:
                if state.expected_token is not None:
                    auth = self.headers.get("Authorization")
                    if auth != f"Bearer {state.expected_token}":
                        self._send_bytes(
                            401,
                            b"unauthorized",
                            content_type="text/plain",
                            extra_headers={"WWW-Authenticate": "Bearer"},
                        )
                        return False
                if state.forced_status is not None:
                    if isinstance(state.forced_body, (dict, list)):
                        payload = json.dumps(state.forced_body).encode("utf-8")
                        ctype = "application/json"
                    elif isinstance(state.forced_body, bytes):
                        payload = state.forced_body
                        ctype = "text/plain"
                    else:
                        payload = str(state.forced_body or "").encode("utf-8")
                        ctype = "text/plain"
                    self._send_bytes(state.forced_status, payload, content_type=ctype)
                    return False
                return True

            def _send_rpc(
                self,
                message: dict[str, Any],
                extra_headers: dict[str, str] | None = None,
            ) -> None:
                if not state.use_sse:
                    self._send_bytes(
                        200,
                        json.dumps(message).encode("utf-8"),
                        content_type="application/json",
                        extra_headers=extra_headers,
                    )
                    return

                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Connection", "close")
                if extra_headers:
                    for key, value in extra_headers.items():
                        self.send_header(key, value)
                self.end_headers()
                self.wfile.write(b": keepalive\n\n")
                if state.sse_emit_notification:
                    notif = json.dumps(
                        {
                            "jsonrpc": "2.0",
                            "method": "notifications/progress",
                            "params": {"progress": 1},
                        }
                    )
                    self.wfile.write(f"event: message\ndata: {notif}\n\n".encode())
                serialized = json.dumps(message, indent=2)
                data_block = "\n".join(f"data: {line}" for line in serialized.splitlines())
                self.wfile.write(f"event: message\n{data_block}\n\n".encode())
                self.wfile.flush()
                if state.keep_sse_open:
                    state.release_sse.wait(timeout=5)
                self.close_connection = True

            def do_DELETE(self) -> None:
                self._record(b"")
                if not self._check_auth_and_forced():
                    return
                self._send_bytes(state.delete_status, b"", content_type="text/plain")

            def do_POST(self) -> None:
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b""
                payload = self._record(raw)
                if not self._check_auth_and_forced():
                    return
                if not isinstance(payload, dict):
                    self._send_bytes(400, b"invalid json", content_type="text/plain")
                    return

                method = payload.get("method")
                req_id = payload.get("id")
                params = payload.get("params") or {}

                if req_id is None:
                    self._send_bytes(202, b"", content_type="text/plain")
                    return

                if method == "initialize":
                    if state.valid_session_ids is not None:
                        state.next_session_seq += 1
                        assigned = f"sess-{state.next_session_seq}"
                        state.valid_session_ids.add(assigned)
                        extra = {SESSION_ID_HEADER: assigned}
                    else:
                        extra = {SESSION_ID_HEADER: state.session_id} if state.session_id else None
                    self._send_rpc(
                        {
                            "jsonrpc": "2.0",
                            "id": req_id,
                            "result": {
                                "protocolVersion": state.negotiated_protocol_version
                                or params.get("protocolVersion", "2025-06-18"),
                                "capabilities": {"resources": {}, "tools": {}},
                                "serverInfo": {"name": "cerulion-rcp", "version": "0.1.0"},
                            },
                        },
                        extra_headers=extra,
                    )
                    return

                if state.valid_session_ids is not None:
                    presented_sid = self.headers.get(SESSION_ID_HEADER)
                    if presented_sid not in state.valid_session_ids:
                        self._send_bytes(404, b"session not found", content_type="text/plain")
                        return

                if method == "resources/read":
                    uri = params.get("uri")
                    if uri == GRAPH_URI:
                        self._send_rpc(
                            {
                                "jsonrpc": "2.0",
                                "id": req_id,
                                "result": {
                                    "contents": [
                                        {
                                            "uri": GRAPH_URI,
                                            "mimeType": "application/json",
                                            "text": json.dumps(state.graph_doc),
                                        }
                                    ]
                                },
                            }
                        )
                        return
                    if isinstance(uri, str) and uri.startswith("robot://state/"):
                        name = uri.removeprefix("robot://state/")
                        if name in state.state_docs:
                            self._send_rpc(
                                {
                                    "jsonrpc": "2.0",
                                    "id": req_id,
                                    "result": {
                                        "contents": [
                                            {
                                                "uri": uri,
                                                "mimeType": "application/json",
                                                "text": json.dumps(state.state_docs[name]),
                                            }
                                        ]
                                    },
                                }
                            )
                            return
                        if name in state.raw_state_texts:
                            self._send_rpc(
                                {
                                    "jsonrpc": "2.0",
                                    "id": req_id,
                                    "result": {
                                        "contents": [
                                            {
                                                "uri": uri,
                                                "mimeType": "text/plain",
                                                "text": state.raw_state_texts[name],
                                            }
                                        ]
                                    },
                                }
                            )
                            return
                    self._send_rpc(
                        {
                            "jsonrpc": "2.0",
                            "id": req_id,
                            "error": {
                                "code": -32002,
                                "message": "unknown resource",
                                "data": {"uri": uri},
                            },
                        }
                    )
                    return

                if method == "tools/list":
                    if state.tool_page_size is None:
                        result = {"tools": state.tools}
                    else:
                        start = int(params.get("cursor", "0"))
                        end = start + state.tool_page_size
                        result = {"tools": state.tools[start:end]}
                        if end < len(state.tools):
                            result["nextCursor"] = str(end)
                    self._send_rpc({"jsonrpc": "2.0", "id": req_id, "result": result})
                    return

                if method == "tools/call":
                    tool_name = params.get("name")
                    args = params.get("arguments") or {}
                    self._send_rpc(
                        {
                            "jsonrpc": "2.0",
                            "id": req_id,
                            "result": _handle_tool_call(state, tool_name, args),
                        }
                    )
                    return

                self._send_rpc(
                    {
                        "jsonrpc": "2.0",
                        "id": req_id,
                        "error": {"code": -32601, "message": f"unknown method {method}"},
                    }
                )

        return Handler


def _tool_result(body: dict[str, Any], *, is_error: bool = False) -> dict[str, Any]:
    return {
        "isError": is_error,
        "content": [{"type": "text", "text": json.dumps(body)}],
    }


def _handle_tool_call(
    state: MockRcpState,
    name: str,
    args: dict[str, Any],
) -> dict[str, Any]:
    receipt = {"seq": 10, "hash": "abc123", "prev": "000000"}
    if name == "estop":
        state.estopped = True
        return _tool_result(
            {
                "call_id": 101,
                "estopped": True,
                "graph_acknowledged": True,
                "graph_error": None,
                "receipt": receipt,
                "result": {"reason": args.get("reason", "")},
            }
        )
    if name == "estop_clear":
        if state.estop_clear_operator_only:
            return _tool_result(
                {
                    "error": {
                        "code": "estop_clear_disabled",
                        "message": "limits.estop_clear is operator",
                    },
                    "receipt": receipt,
                },
                is_error=True,
            )
        was = state.estopped
        state.estopped = False
        return _tool_result(
            {
                "call_id": 102 if was else None,
                "estopped": False,
                "was_estopped": was,
                "graph_acknowledged": True if was else None,
                "graph_error": None,
                "receipt": receipt,
                "result": args,
            }
        )
    if name == "arm.step":
        if state.estopped:
            return _tool_result(
                {
                    "error": {
                        "code": "estopped",
                        "message": "the e-stop is engaged; call estop_clear",
                    },
                    "receipt": receipt,
                    "safety_class": "mutating",
                },
                is_error=True,
            )
        return _tool_result(
            {
                "call_id": 103,
                "receipt": receipt,
                "result": {"accepted": True, "args": args},
                "safety_class": "mutating",
            }
        )
    if name == "slow.timeout":
        return _tool_result(
            {
                "error": {"code": "timeout", "message": "graph did not reply"},
                "receipt": receipt,
                "may_have_executed": True,
                "safety_class": "mutating",
            },
            is_error=True,
        )
    return _tool_result(
        {
            "error": {"code": "not_in_manifest", "message": "no such tool"},
            "receipt": receipt,
        },
        is_error=True,
    )


def test_exports_and_pure_python_import_without_native(tmp_path):
    assert cerulion.RcpClient is RcpClient
    assert cerulion.RcpError is RcpError
    assert issubclass(RcpAuthError, RcpError)
    assert issubclass(RcpLeaseLockedError, RcpError)
    assert issubclass(RcpRefusalError, RcpError)
    assert issubclass(RcpEstopError, RcpRefusalError)
    assert issubclass(RcpEstopError, RcpError)
    assert issubclass(RcpTransportError, RcpError)

    py_src = Path(__file__).resolve().parents[1] / "python"
    env = dict(os.environ)
    env["PYTHONPATH"] = str(py_src)
    code = (
        "import sys\n"
        "sys.modules['cerulion._native'] = None\n"
        "from cerulion.rcp import RcpClient, RcpLeaseLockedError\n"
        "import cerulion\n"
        "assert cerulion.RcpClient is RcpClient\n"
        "assert cerulion.RcpLeaseLockedError is RcpLeaseLockedError\n"
        "print('pure-ok')\n"
    )
    proc = subprocess.run(
        [sys.executable, "-c", code],
        check=False,
        capture_output=True,
        text=True,
        cwd=tmp_path,
        env=env,
        timeout=15,
    )
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == "pure-ok"


def test_hero_sample_lists_tools(monkeypatch):
    readme = Path(__file__).resolve().parents[1] / "README.md"
    sample = readme.read_text(encoding="utf-8").split("```python\n", 1)[1].split("```", 1)[0]
    endpoint = "http://127.0.0.1:7801/mcp"
    assert sample.count(endpoint) == 1

    monkeypatch.setenv("CERULION_RCP_TOKEN", "secret-token")
    namespace = {}
    state = MockRcpState()
    with MockRcpServer(state) as server:
        exec(compile(sample.replace(endpoint, server.mcp_url()), str(readme), "exec"), namespace)

    assert [tool["name"] for tool in namespace["tools"]] == ["arm.step", "estop", "estop_clear"]
    assert state.requests[0].body["params"]["clientInfo"]["version"] == cerulion.__version__
    assert state.requests[-1].method == "DELETE"


@pytest.mark.parametrize("use_sse", [False, True], ids=["json", "sse"])
def test_session_lifecycle_graph_state_tools_and_delete(use_sse: bool):
    state = MockRcpState(use_sse=use_sse, sse_emit_notification=use_sse, tool_page_size=2)
    with MockRcpServer(state) as srv:
        with RcpClient(srv.base_url, token="secret-token") as client:
            assert client.connected is True
            assert client.session_id == "sess-42"
            assert client.server_info == {"name": "cerulion-rcp", "version": "0.1.0"}
            assert client.protocol_version == "2025-06-18"

            graph = client.read_graph()
            assert graph["robot"] == "spot_alpha"

            arm_state = client.read_state("arm")
            assert arm_state == {"joints": [0.1, -0.2, 0.3], "seq": 7}

            tools = client.list_tools()
            assert [t["name"] for t in tools] == ["arm.step", "estop", "estop_clear"]

            call_resp = client.call_tool("arm.step", {"q": [0.1, 0.2]})
            assert call_resp["call_id"] == 103
            assert call_resp["result"] == {"accepted": True, "args": {"q": [0.1, 0.2]}}

        assert client.connected is False
        assert client.session_id is None
        client.close()

    methods = [r.method for r in state.requests]
    assert methods[0] == "POST"
    assert methods[-1] == "DELETE"
    assert all(r.path == "/mcp" for r in state.requests)

    init_req = state.requests[0]
    assert init_req.body["method"] == "initialize"
    assert init_req.body["params"]["clientInfo"]["version"] == cerulion.__version__
    assert init_req.headers["authorization"] == "Bearer secret-token"
    assert "text/event-stream" in init_req.headers["accept"]
    assert SESSION_ID_HEADER.lower() not in init_req.headers

    notif_req = state.requests[1]
    assert notif_req.body == {"jsonrpc": "2.0", "method": "notifications/initialized"}
    assert notif_req.headers[SESSION_ID_HEADER.lower()] == "sess-42"
    assert notif_req.headers[PROTOCOL_VERSION_HEADER.lower()] == "2025-06-18"

    delete_req = state.requests[-1]
    assert delete_req.method == "DELETE"
    assert delete_req.headers[SESSION_ID_HEADER.lower()] == "sess-42"
    assert delete_req.headers["authorization"] == "Bearer secret-token"


def test_sse_returns_immediately_when_stream_stays_open():
    state = MockRcpState(use_sse=True, keep_sse_open=True, sse_emit_notification=True)
    with MockRcpServer(state) as srv:
        start = time.monotonic()
        with RcpClient(srv.mcp_url("/v1/robots/bot-1/mcp"), token="secret-token", timeout=5.0) as c:
            graph = c.read_graph()
        elapsed = time.monotonic() - start
        assert graph["robot"] == "spot_alpha"
        assert elapsed < 2.0
    assert all(r.path == "/v1/robots/bot-1/mcp" for r in state.requests)


def test_lease_headers_sent_updated_and_cleared():
    state = MockRcpState()
    with (
        MockRcpServer(state) as srv,
        RcpClient(
            srv.mcp_url(),
            token="secret-token",
            lease_id="lease-1",
            fencing_token=7,
        ) as client,
    ):
        assert client.lease_id == "lease-1"
        assert client.fencing_token == "7"
        client.read_graph()

        client.set_lease("lease-2", "99")
        client.read_state("arm")

        client.clear_lease()
        assert client.lease_id is None
        assert client.fencing_token is None
        client.list_tools()

    req_by_method = [
        (r.body["method"], r.headers)
        for r in state.requests
        if r.method == "POST" and isinstance(r.body, dict)
    ]
    graph_headers = dict(req_by_method[2][1])
    assert graph_headers[LEASE_ID_HEADER] == "lease-1"
    assert graph_headers[FENCING_TOKEN_HEADER] == "7"

    state_headers = dict(req_by_method[3][1])
    assert state_headers[LEASE_ID_HEADER] == "lease-2"
    assert state_headers[FENCING_TOKEN_HEADER] == "99"

    tools_headers = dict(req_by_method[4][1])
    assert LEASE_ID_HEADER not in tools_headers
    assert FENCING_TOKEN_HEADER not in tools_headers


@pytest.mark.parametrize("status", [401, 403])
def test_auth_errors_raise_rcp_auth_error(status: int):
    state = MockRcpState(expected_token=None if status == 403 else "right-token")
    if status == 403:
        state.forced_status = 403
        state.forced_body = {"error": {"message": "forbidden scope"}}
    with MockRcpServer(state) as srv:
        client = RcpClient(srv.base_url, token="wrong-token")
        with pytest.raises(RcpAuthError) as exc_info:
            client.connect()
        assert exc_info.value.status == status
        if status == 403:
            assert "forbidden scope" in str(exc_info.value)


@pytest.mark.parametrize(
    "body",
    [
        {
            "holder_email": "alice@example.com",
            "holder_client": "studio-mac",
            "acquired_at": "2026-06-01T12:00:00Z",
            "observe_url": "https://app.cerulion.com/robots/bot-1/observe",
            "message": "robot control lease is held by alice@example.com",
        },
        {
            "error": {
                "code": "lease_locked",
                "holderEmail": "alice@example.com",
                "holderClient": "studio-mac",
                "acquiredAt": "2026-06-01T12:00:00Z",
                "observeUrl": "https://app.cerulion.com/robots/bot-1/observe",
            }
        },
    ],
    ids=["flat-snake", "nested-camel"],
)
def test_423_raises_lease_locked_error_with_metadata(body: dict[str, Any]):
    state = MockRcpState(forced_status=423, forced_body=body)
    with MockRcpServer(state) as srv:
        client = RcpClient(srv.base_url, token="secret-token")
        with pytest.raises(RcpLeaseLockedError) as exc_info:
            client.connect()
        err = exc_info.value
        assert err.status == 423
        assert err.holder_email == "alice@example.com"
        assert err.holder_client == "studio-mac"
        assert err.acquired_at == "2026-06-01T12:00:00Z"
        assert err.observe_url == "https://app.cerulion.com/robots/bot-1/observe"


def test_estop_engages_refuses_motion_and_clears():
    state = MockRcpState()
    with MockRcpServer(state) as srv, RcpClient(srv.base_url, token="secret-token") as client:
        engaged = client.estop(reason="obstacle in aisle")
        assert engaged["estopped"] is True
        assert engaged["result"] == {"reason": "obstacle in aisle"}

        with pytest.raises(RcpEstopError) as exc_info:
            client.call_tool("arm.step", {"q": [0.0]})
        assert exc_info.value.code == "estopped"
        assert exc_info.value.safety_class == "mutating"
        assert exc_info.value.receipt == {"seq": 10, "hash": "abc123", "prev": "000000"}

        cleared = client.clear_estop(reason="aisle clear")
        assert cleared["estopped"] is False
        assert cleared["was_estopped"] is True
        assert cleared["result"] == {"reason": "aisle clear"}

        resumed = client.call_tool("arm.step", {"q": [0.5]})
        assert resumed["result"]["accepted"] is True

        state.estop_clear_operator_only = True
        with pytest.raises(RcpEstopError) as op_exc:
            client.clear_estop()
        assert op_exc.value.code == "estop_clear_disabled"


def test_refusal_and_jsonrpc_errors():
    state = MockRcpState()
    with MockRcpServer(state) as srv, RcpClient(srv.base_url, token="secret-token") as client:
        with pytest.raises(RcpRefusalError) as unknown_tool:
            client.call_tool("does.not.exist")
        assert not isinstance(unknown_tool.value, RcpEstopError)
        assert unknown_tool.value.code == "not_in_manifest"

        with pytest.raises(RcpRefusalError) as timeout_tool:
            client.call_tool("slow.timeout")
        assert timeout_tool.value.code == "timeout"
        assert timeout_tool.value.may_have_executed is True

        with pytest.raises(RcpRefusalError) as missing_state:
            client.read_state("missing")
        assert missing_state.value.code == -32002


def test_transport_errors_on_500_bad_json_and_connection_refused():
    state = MockRcpState(forced_status=503, forced_body="gateway unavailable")
    with MockRcpServer(state) as srv:
        client = RcpClient(srv.base_url, token="secret-token")
        with pytest.raises(RcpTransportError) as exc_info:
            client.connect()
        assert exc_info.value.status == 503

    bad_json_state = MockRcpState(forced_status=200, forced_body=b"not-json")
    with MockRcpServer(bad_json_state) as srv:
        client = RcpClient(srv.base_url, token="secret-token")
        with pytest.raises(RcpTransportError):
            client.connect()

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        unused_port = sock.getsockname()[1]
    dead_client = RcpClient(f"http://127.0.0.1:{unused_port}", timeout=2.0)
    with pytest.raises(RcpTransportError):
        dead_client.connect()


def test_context_manager_preserves_body_exception_if_close_fails():
    state = MockRcpState(delete_status=500)
    with (
        MockRcpServer(state) as srv,
        pytest.raises(RuntimeError, match="caller failure"),
        RcpClient(srv.base_url, token="secret-token"),
    ):
        raise RuntimeError("caller failure")


def test_boundary_validation_rejects_bad_inputs():
    with pytest.raises(ValueError, match="http or https"):
        RcpClient("ftp://127.0.0.1:7801/mcp")
    with pytest.raises(ValueError, match="no host"):
        RcpClient("http:///mcp")
    with pytest.raises(ValueError, match="CR or LF"):
        RcpClient("http://127.0.0.1:7801", token="bad\r\nX-Inject: 1")
    with pytest.raises(ValueError, match="together"):
        RcpClient("http://127.0.0.1:7801", lease_id="lease-only")
    with pytest.raises(ValueError, match="positive"):
        RcpClient("http://127.0.0.1:7801", timeout=0)

    client = RcpClient("http://127.0.0.1:7801")
    with pytest.raises(ValueError, match="CR or LF"):
        client.set_lease("lease\n1", 1)
    with pytest.raises(TypeError, match="int or string"):
        client.set_lease("lease-1", True)
    with pytest.raises(ValueError, match="non-empty"):
        client.read_state("")
    with pytest.raises(ValueError, match="non-empty"):
        client.call_tool("")
    with pytest.raises(TypeError, match="dict"):
        client.call_tool("arm.step", ["not", "a", "dict"])  # type: ignore[arg-type]


def test_read_state_returns_plain_text_when_not_json():
    state = MockRcpState()
    with MockRcpServer(state) as srv, RcpClient(srv.base_url, token="secret-token") as client:
        assert client.read_state("mode") == "idle"
        assert client.read_state("arm") == {"joints": [0.1, -0.2, 0.3], "seq": 7}


def test_session_404_resets_session_and_recovers_on_next_call():
    state = MockRcpState(valid_session_ids=set())
    with MockRcpServer(state) as srv:
        client = RcpClient(srv.base_url, token="secret-token")
        client.connect()
        assert client.session_id == "sess-1"
        assert client.connected is True
        assert client.server_info is not None

        # Simulate daemon restart invalidating sess-1.
        state.valid_session_ids.clear()
        with pytest.raises(RcpTransportError) as exc_info:
            client.read_graph()
        assert exc_info.value.status == 404
        assert client.connected is False
        assert client.session_id is None
        assert client.server_info is None
        assert client.protocol_version == "2025-06-18"

        # Next call re-initializes cleanly without replaying the earlier failed request.
        graph = client.read_graph()
        assert graph["robot"] == "spot_alpha"
        assert client.session_id == "sess-2"
        assert client.connected is True
        client.close()


def test_ipv6_bracketed_urls_default_port_and_open_connection():
    http_ep = _parse_endpoint("http://[::1]/mcp")
    assert http_ep.host == "::1"
    assert http_ep.port == 80
    assert http_ep.target == "/mcp"

    https_ep = _parse_endpoint("https://[2001:db8::1]/mcp")
    assert https_ep.host == "2001:db8::1"
    assert https_ep.port == 443
    assert https_ep.target == "/mcp"

    http_conn = RcpClient("http://[::1]/mcp")._open_connection()
    assert http_conn.host == "::1"
    assert http_conn.port == 80
    http_conn.close()

    https_conn = RcpClient("https://[2001:db8::1]/mcp")._open_connection()
    assert https_conn.host == "2001:db8::1"
    assert https_conn.port == 443
    https_conn.close()


def test_insecure_plain_http_credential_guard():
    for url in (
        "http://127.0.0.1:7801/mcp",
        "http://localhost:7801/mcp",
        "http://[::1]:7801/mcp",
    ):
        client = RcpClient(url, token="secret", lease_id="lease-1", fencing_token=1)
        assert client.lease_id == "lease-1"

    https_client = RcpClient(
        "https://robot.example.com/mcp",
        token="secret",
        lease_id="lease-1",
        fencing_token=1,
    )
    assert https_client.lease_id == "lease-1"

    with pytest.raises(ValueError, match="allow_insecure_http=True"):
        RcpClient("http://robot.example.com:7801/mcp", token="secret")

    with pytest.raises(ValueError, match="allow_insecure_http=True"):
        RcpClient("http://10.0.0.5:7801/mcp", lease_id="lease-1", fencing_token=1)

    unauth_remote = RcpClient("http://10.0.0.5:7801/mcp")
    with pytest.raises(ValueError, match="allow_insecure_http=True"):
        unauth_remote.set_lease("lease-1", 1)

    opted_in = RcpClient(
        "http://10.0.0.5:7801/mcp",
        token="secret",
        lease_id="lease-1",
        fencing_token=1,
        allow_insecure_http=True,
    )
    assert opted_in.lease_id == "lease-1"


def test_close_sends_negotiated_protocol_version():
    state = MockRcpState(negotiated_protocol_version="2025-03-26")
    with MockRcpServer(state) as srv:
        with RcpClient(srv.mcp_url(), token="secret-token", protocol_version="2025-06-18") as c:
            assert c.protocol_version == "2025-03-26"
            c.read_graph()
        assert c.protocol_version == "2025-06-18"

    delete_req = state.requests[-1]
    assert delete_req.method == "DELETE"
    assert delete_req.headers[SESSION_ID_HEADER.lower()] == "sess-42"
    assert delete_req.headers[PROTOCOL_VERSION_HEADER.lower()] == "2025-03-26"

