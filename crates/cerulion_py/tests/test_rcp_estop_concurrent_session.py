"""``RcpClient`` estop while other threads use the same expired session.

``FakeRcpd.on_arrival`` holds requests on events, so every order here is forced.
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator
from typing import Any

import pytest
from cerulion.rcp import GRAPH_URI, SESSION_ID_HEADER, RcpClient, RcpError, RcpTransportError
from test_rcp_estop_restart import FakeRcpd

WAIT = 20.0
LATE_CALLS = [
    pytest.param("arm.step", lambda client: client.call_tool("arm.step"), id="request"),
    pytest.param("listen", lambda client: list(client.listen_notifications()), id="listener"),
    pytest.param("ping reply", lambda client: list(client.listen_notifications()), id="ping-reply"),
]


class Call:
    """One client call on its own thread."""

    def __init__(self, send: Callable[[], Any]) -> None:
        self.result: Any = None
        self.error: RcpError | None = None
        self._send = send
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        try:
            self.result = self._send()
        except RcpError as exc:
            self.error = exc

    def finish(self) -> Call:
        self._thread.join(timeout=WAIT)
        assert not self._thread.is_alive()
        return self


class Hold:
    """Holds the first arrival of ``operation`` until ``release``."""

    def __init__(self, rcpd: FakeRcpd, operation: str) -> None:
        self._operation = operation
        self._arrived = threading.Event()
        self._released = threading.Event()
        rcpd.on_arrival = self

    def __call__(self, operation: str) -> None:
        if operation == self._operation and not self._arrived.is_set():
            self._arrived.set()
            assert self._released.wait(timeout=WAIT)

    def wait(self) -> None:
        assert self._arrived.wait(timeout=WAIT)

    def release(self) -> None:
        self._released.set()


@pytest.fixture
def rcpd() -> Iterator[FakeRcpd]:
    server = FakeRcpd()
    try:
        yield server
    finally:
        server.stop()


def assert_later_estops_work(rcpd: FakeRcpd, client: RcpClient) -> None:
    rcpd.on_arrival = lambda operation: None
    assert client.connected is True
    assert client.session_id in rcpd.sessions
    before = len(rcpd.graph_frames)
    for _ in range(3):
        assert client.estop() == {"estopped": True}
    assert len(rcpd.graph_frames) == before + 3


@pytest.mark.parametrize(("operation", "send"), LATE_CALLS)
def test_a_late_404_during_the_handshake_leaves_the_new_session_in_place(
    rcpd: FakeRcpd, operation: str, send: Callable[[RcpClient], Any]
) -> None:
    client = RcpClient(rcpd.url)
    client.connect()
    rcpd.ping_listeners = operation == "ping reply"
    hold = Hold(rcpd, operation)
    late = Call(lambda: send(client))
    hold.wait()
    rcpd.restart()

    def finish_the_late_call_first(arrived: str) -> None:
        if arrived == "notifications/initialized":
            hold.release()
            late.finish()

    rcpd.on_arrival = finish_the_late_call_first

    assert client.estop("halt") == {"estopped": True}

    assert late.error is not None
    assert late.error.status == 404
    assert rcpd.graph_frames == [("estop", {"reason": "halt"})]
    assert client.session_id == "sess-2"
    assert len(rcpd.headers_of("estop")) == 2
    assert_later_estops_work(rcpd, client)


def test_two_estops_that_both_reopen_the_session_are_both_delivered(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    client.connect()
    hold = Hold(rcpd, "estop")
    second = Call(lambda: client.estop("second"))
    hold.wait()
    rcpd.restart()
    second_reopens = threading.Event()
    first_resent = threading.Event()
    arrivals = {"initialize": 0, "notifications/initialized": 0, "estop": 0}

    def interleave(arrived: str) -> None:
        arrivals[arrived] += 1
        if arrived == "notifications/initialized" and arrivals[arrived] == 1:
            hold.release()
            assert second_reopens.wait(timeout=WAIT)
        elif arrived == "initialize" and arrivals[arrived] == 2:
            second_reopens.set()
            assert first_resent.wait(timeout=WAIT)
        elif arrived == "estop" and arrivals[arrived] == 2:
            first_resent.set()

    rcpd.on_arrival = interleave

    assert client.estop("first") == {"estopped": True}

    assert second.finish().error is None
    assert second.result == {"estopped": True}
    assert sorted(args["reason"] for _, args in rcpd.graph_frames) == ["first", "second"]
    assert len(rcpd.headers_of("estop")) == 4
    assert_later_estops_work(rcpd, client)


def test_an_estop_is_resent_on_a_session_another_estop_already_opened(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    client.connect()
    hold = Hold(rcpd, "estop")
    second = Call(lambda: client.estop("second"))
    hold.wait()
    rcpd.restart()
    assert client.estop("first") == {"estopped": True}

    hold.release()

    assert second.finish().result == {"estopped": True}
    assert rcpd.graph_frames == [("estop", {"reason": "first"}), ("estop", {"reason": "second"})]
    assert len(rcpd.headers_of("initialize")) == 2
    sent_on = [headers[SESSION_ID_HEADER.lower()] for headers in rcpd.headers_of("estop")]
    assert sent_on == ["sess-1", "sess-1", "sess-2", "sess-2"]
    assert_later_estops_work(rcpd, client)


def test_a_late_404_keeps_the_new_sessions_subscriptions(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    client.connect()
    hold = Hold(rcpd, "arm.step")
    late = Call(lambda: client.call_tool("arm.step"))
    hold.wait()
    rcpd.restart()
    client.estop()
    client.subscribe_graph()

    hold.release()
    late.finish()

    assert [event["params"]["uri"] for event in client.listen_notifications()] == [GRAPH_URI]
    rcpd.restart()
    client.estop()
    with pytest.raises(RcpTransportError, match=f"subscribe again to: {GRAPH_URI}$"):
        next(client.listen_notifications())


def test_two_estops_report_a_lost_subscription_once(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    client.subscribe_graph()
    hold = Hold(rcpd, "estop")
    second = Call(client.estop)
    hold.wait()
    rcpd.restart()
    client.estop()
    with pytest.raises(RcpTransportError, match="subscriptions were lost"):
        next(client.listen_notifications())

    hold.release()
    assert second.finish().result == {"estopped": True}

    assert list(client.listen_notifications()) == []


def test_an_estop_does_not_wait_for_another_calls_handshake(rcpd: FakeRcpd) -> None:
    client = RcpClient(rcpd.url)
    hold = Hold(rcpd, "initialize")
    other = Call(client.ping)
    hold.wait()

    assert client.estop() == {"estopped": True}

    hold.release()
    other.finish()
    assert_later_estops_work(rcpd, client)
