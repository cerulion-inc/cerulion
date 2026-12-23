import asyncio
import selectors
import signal
import statistics
import threading
import time

import pytest

import cerulion
from cerulion.msgs.geometry_msgs import Vector3

from conftest import finish_proc, spawn_fixture, unique_topic

SCHEMA_HASH = 0x1122334455667788


def make_sub(session, name, depth=4):
    return session.subscriber(unique_topic(name), depth=depth)


def make_pair(session, name, depth=4):
    topic = unique_topic(name)
    sub = session.subscriber(topic, depth=depth)
    pub = session.publisher(topic, SCHEMA_HASH, max_payload_len=64)
    return sub, pub


def receive_all(sub, count, timeout_ms=5000):
    frames = []
    for _ in range(count):
        frame = sub.receive(timeout_ms)
        assert frame is not None
        frames.append(frame)
    return frames


def wake_is_clear(sub):
    selector = selectors.DefaultSelector()
    try:
        selector.register(sub, selectors.EVENT_READ)
        return selector.select(0.05) == []
    finally:
        selector.close()


def test_fileno_is_a_selectable_wake_descriptor(session):
    sub, pub = make_pair(session, "fileno")
    fd = sub.fileno()
    assert isinstance(fd, int) and fd >= 0
    assert sub.fileno() == fd
    assert sub.drain_events() is None
    assert wake_is_clear(sub)

    pub.publish(b"wake", timestamp_ns=7)
    selector = selectors.DefaultSelector()
    selector.register(sub, selectors.EVENT_READ)
    try:
        assert [key.fileobj for key, _ in selector.select(5)] == [sub]
    finally:
        selector.close()
    sub.drain_events()
    assert wake_is_clear(sub), "a drained descriptor no longer reads as ready"
    frame = sub.try_receive()
    assert frame is not None and frame.to_bytes() == b"wake"
    frame.release()


def test_drain_events_leaves_queued_frames(session):
    sub, pub = make_pair(session, "drain-keeps")
    pub.publish(b"one")
    sub.drain_events()
    frame = sub.receive(5000)
    assert frame is not None and frame.to_bytes() == b"one"
    frame.release()


def test_wait_any_returns_the_first_queued_subscriber_in_caller_order(session):
    a, pub_a = make_pair(session, "any-order-a")
    b, pub_b = make_pair(session, "any-order-b")
    pub_a.publish(b"from-a")
    pub_b.publish(b"from-b")
    hit = cerulion.wait_any([b, a], timeout_ms=5000)
    assert hit is not None
    winner, frame = hit
    assert winner is b
    assert frame.to_bytes() == b"from-b"
    frame.release()
    assert a.try_receive().to_bytes() == b"from-a"
    assert b.try_receive() is None

    pub_a.publish(b"again-a")
    pub_b.publish(b"again-b")
    winner, frame = cerulion.wait_any((a, b), 5000)
    assert winner is a and frame.to_bytes() == b"again-a"
    frame.release()


def test_wait_any_timeouts_empty_lists_and_duplicates(session):
    a, pub_a = make_pair(session, "any-edge-a")
    b = make_sub(session, "any-edge-b")

    start = time.perf_counter()
    assert cerulion.wait_any([], None) is None
    assert cerulion.wait_any([], 5000) is None
    assert cerulion.wait_any((), timeout_ms=None) is None
    assert time.perf_counter() - start < 1.0, "an empty list answers at once, even forever"

    start = time.perf_counter()
    assert cerulion.wait_any([a, b], timeout_ms=0) is None
    assert time.perf_counter() - start < 1.0

    start = time.perf_counter()
    assert cerulion.wait_any([a, b], timeout_ms=150) is None
    elapsed = time.perf_counter() - start
    assert 0.14 <= elapsed < 2.0

    pub_a.publish(b"only")
    pub_a.publish(b"second")
    first = cerulion.wait_any([a, a, b, a], timeout_ms=5000)
    assert first is not None and first[0] is a and first[1].to_bytes() == b"only"
    first[1].release()
    second = cerulion.wait_any([a, a], timeout_ms=0)
    assert second is not None and second[1].to_bytes() == b"second"
    second[1].release()
    assert cerulion.wait_any([a, a], timeout_ms=0) is None


def test_wait_any_keeps_the_subscribers_typed_binding(session):
    topic = unique_topic("any-typed")
    typed = session.subscriber(topic, depth=2, schema=Vector3)
    raw = make_sub(session, "any-typed-raw")
    pub = session.publisher(topic, schema=Vector3)
    pub.publish({"x": 1.5, "y": -2.0, "z": 0.25})
    winner, frame = cerulion.wait_any([raw, typed], timeout_ms=5000)
    assert winner is typed
    message = frame.view()
    assert (message.x, message.y, message.z) == (1.5, -2.0, 0.25)
    del message
    frame.release()


def test_wait_any_blocks_until_a_publish_wakes_it(session):
    a = make_sub(session, "any-block-a")
    b, pub_b = make_pair(session, "any-block-b")
    fired = []

    def publish_from_the_signal_handler(signum, stack):
        fired.append(time.perf_counter())
        pub_b.publish(b"late")

    previous = signal.signal(signal.SIGALRM, publish_from_the_signal_handler)
    try:
        signal.setitimer(signal.ITIMER_REAL, 0.25)
        start = time.perf_counter()
        hit = cerulion.wait_any([a, b], timeout_ms=10000)
        returned = time.perf_counter()
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)
    assert hit is not None and hit[0] is b and hit[1].to_bytes() == b"late"
    hit[1].release()
    assert len(fired) == 1
    assert fired[0] - start >= 0.2, "the call waited for the signal rather than probing once"
    assert returned - fired[0] < 1.0


def test_wait_any_wakes_on_the_event_not_on_the_next_slice(session):
    a = make_sub(session, "any-wake-a")
    topic = unique_topic("any-wake-b")
    b = session.subscriber(topic, depth=4)
    latencies = []
    for round_index in range(7):
        stamp = {}
        done = threading.Event()

        def publish_later():
            pub = session.publisher(topic, SCHEMA_HASH, max_payload_len=64)
            time.sleep(0.15)
            stamp["at"] = time.perf_counter()
            pub.publish(b"x")
            done.wait(10)

        worker = threading.Thread(target=publish_later)
        worker.start()
        try:
            hit = cerulion.wait_any([a, b], timeout_ms=10000)
            returned = time.perf_counter()
        finally:
            done.set()
            worker.join(10)
        assert hit is not None and hit[0] is b, round_index
        hit[1].release()
        latencies.append(returned - stamp["at"])
    assert statistics.median(latencies) < 0.05, latencies
    assert max(latencies) < 0.5, latencies


def test_wait_any_wakes_on_a_publish_from_another_process(session, fixture_bin):
    a = make_sub(session, "any-proc-a")
    topic = unique_topic("any-proc-b")
    b = session.subscriber(topic, depth=4)
    proc = spawn_fixture(
        fixture_bin,
        ["publish", "--topic", topic, "--count", "2", "--size", "64",
         "--schema-hash", str(SCHEMA_HASH)],
    )
    try:
        hit = cerulion.wait_any([a, b], timeout_ms=30000)
        assert hit is not None and hit[0] is b
        assert hit[1].schema_hash == SCHEMA_HASH and hit[1].total_size == 104
        hit[1].release()
        second = cerulion.wait_any([a, b], timeout_ms=30000)
        assert second is not None and second[0] is b
        second[1].release()
    finally:
        finish_proc(proc)


def test_wait_any_lets_a_signal_interrupt_the_wait(session):
    a = make_sub(session, "any-sig-a")
    b = make_sub(session, "any-sig-b")

    def interrupt(signum, stack):
        raise KeyboardInterrupt

    previous = signal.signal(signal.SIGALRM, interrupt)
    try:
        signal.setitimer(signal.ITIMER_REAL, 0.2)
        start = time.perf_counter()
        with pytest.raises(KeyboardInterrupt):
            cerulion.wait_any([a, b], timeout_ms=None)
        assert time.perf_counter() - start < 2.0
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)


def test_wait_any_skips_a_borrow_exhausted_subscriber_for_a_later_one(session):
    a, pub_a = make_pair(session, "any-borrow-a", depth=8)
    b, pub_b = make_pair(session, "any-borrow-b")
    held = []
    try:
        for _ in range(a.max_borrowed_samples):
            pub_a.publish(b"held")
            held.append(a.receive(5000))
        pub_a.publish(b"blocked")
        pub_b.publish(b"deliverable")
        winner, frame = cerulion.wait_any([a, b], timeout_ms=5000)
        assert winner is b and frame.to_bytes() == b"deliverable"
        frame.release()

        for call in (
            lambda: cerulion.wait_any([a, b], timeout_ms=0),
            lambda: cerulion.wait_any([a, b], timeout_ms=5000),
            lambda: cerulion.wait_any([a], timeout_ms=5000),
        ):
            with pytest.raises(cerulion.BorrowLimitExceeded):
                call()

        held.pop().release()
        winner, frame = cerulion.wait_any([a, b], timeout_ms=5000)
        assert winner is a and frame.to_bytes() == b"blocked"
        frame.release()
    finally:
        for frame in held:
            frame.release()


def test_wait_any_validates_its_arguments(session):
    sub = make_sub(session, "any-args")
    with pytest.raises(TypeError, match="not one subscriber"):
        cerulion.wait_any(sub)
    with pytest.raises(TypeError, match="Subscribers"):
        cerulion.wait_any([sub, "not a subscriber"])
    with pytest.raises(TypeError, match="Subscribers"):
        cerulion.wait_any([sub._native])
    with pytest.raises(TypeError):
        cerulion.wait_any(None)
    with pytest.raises(ValueError, match="timeout_ms"):
        cerulion.wait_any([sub], timeout_ms=-1)
    with pytest.raises(TypeError, match="timeout_ms"):
        cerulion.wait_any([sub], timeout_ms=True)
    with pytest.raises(TypeError, match="timeout_ms"):
        cerulion.wait_any([sub], timeout_ms=0.5)
    with pytest.raises(ValueError, match="timeout_ms"):
        cerulion.wait_any([sub], timeout_ms=1 << 64)


def test_areceive_returns_a_queued_frame_at_once(session):
    sub, pub = make_pair(session, "async-queued")
    pub.publish(b"ready", timestamp_ns=3)

    async def scenario():
        frame = await sub.areceive(5000)
        assert frame is not None and frame.to_bytes() == b"ready"
        assert frame.timestamp_ns == 3
        frame.release()
        return await sub.areceive(0)

    assert asyncio.run(scenario()) is None


def test_areceive_wakes_on_a_publish_without_threads_or_sleeps(session, monkeypatch):
    sub, pub = make_pair(session, "async-wake")
    threads_before = threading.active_count()

    def no_sleeping(*args, **kwargs):
        raise AssertionError("areceive must not sleep-poll")

    monkeypatch.setattr(asyncio, "sleep", no_sleeping)

    async def scenario():
        loop = asyncio.get_running_loop()
        stamp = {}

        def publish():
            stamp["at"] = loop.time()
            pub.publish(b"async-frame", timestamp_ns=11)

        loop.call_later(0.2, publish)
        frame = await sub.areceive(10000)
        arrived = loop.time()
        assert threading.active_count() == threads_before
        assert frame is not None and frame.to_bytes() == b"async-frame"
        assert arrived - stamp["at"] < 0.05, "woken by the descriptor, not by a timer"
        frame.release()
        assert loop.remove_reader(sub.fileno()) is False, "the reader was removed"

    asyncio.run(scenario())


def test_areceive_times_out_and_removes_its_reader(session):
    sub = make_sub(session, "async-timeout")

    async def scenario():
        loop = asyncio.get_running_loop()
        start = loop.time()
        assert await sub.areceive(120) is None
        elapsed = loop.time() - start
        assert 0.11 <= elapsed < 2.0
        assert loop.remove_reader(sub.fileno()) is False
        assert await sub.areceive(0) is None

    asyncio.run(scenario())


def test_areceive_survives_a_stale_notification_without_spinning(session):
    sub, pub = make_pair(session, "async-stale")
    sub.drain_events()
    assert wake_is_clear(sub)
    drains = []
    drain_events = sub.drain_events
    try_receive = sub.try_receive
    stole_frame = False

    def counting_drain():
        drains.append(1)
        drain_events()
        assert wake_is_clear(sub), "drain_events must clear the wake descriptor"

    def stealing_try_receive():
        nonlocal stole_frame
        frame = try_receive()
        if frame is not None and drains and not stole_frame:
            stole_frame = True
            frame.release()
            return None
        return frame

    sub.drain_events = counting_drain
    sub.try_receive = stealing_try_receive

    async def scenario():
        loop = asyncio.get_running_loop()
        cpu_start = time.thread_time()
        loop.call_later(0.03, pub.publish, b"stale")
        assert await sub.areceive(250) is None
        return time.thread_time() - cpu_start

    assert asyncio.run(scenario()) < 0.15
    assert stole_frame is True
    assert 1 <= len(drains) <= 3, "the stale wake was drained, not spun on"
    assert wake_is_clear(sub)


def test_areceive_cancellation_removes_the_reader_and_allows_a_new_wait(session):
    sub, pub = make_pair(session, "async-cancel")

    async def scenario():
        loop = asyncio.get_running_loop()
        task = asyncio.ensure_future(sub.areceive(None))
        await asyncio.sleep(0.05)
        assert not task.done()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert loop.remove_reader(sub.fileno()) is False
        loop.call_later(0.05, pub.publish, b"after-cancel")
        frame = await sub.areceive(10000)
        assert frame is not None and frame.to_bytes() == b"after-cancel"
        frame.release()

    asyncio.run(scenario())


def test_areceive_cancellation_coinciding_with_a_wake_propagates(session):
    sub, pub = make_pair(session, "async-cancel-wake")

    async def scenario():
        loop = asyncio.get_running_loop()
        callbacks = []
        add_reader = loop.add_reader

        def spy(fd, callback, *args):
            callbacks.append(callback)
            add_reader(fd, callback, *args)

        loop.add_reader = spy
        try:
            task = asyncio.ensure_future(sub.areceive(None))
            await asyncio.sleep(0.05)
            assert len(callbacks) == 1 and not task.done()
            pub.publish(b"coincident")
            callbacks[0]()
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
            assert task.cancelled()
        finally:
            del loop.add_reader
        assert loop.remove_reader(sub.fileno()) is False
        frame = sub.try_receive()
        assert frame is not None and frame.to_bytes() == b"coincident"
        frame.release()

    asyncio.run(scenario())


def test_areceive_cancellation_during_timeout_cleanup_propagates(session, monkeypatch):
    sub, pub = make_pair(session, "async-cancel-timeout-cleanup")
    monkeypatch.delattr(asyncio, "timeout", raising=False)

    async def scenario():
        loop = asyncio.get_running_loop()
        orig_wait = asyncio.wait
        task_holder = []

        async def cancel_on_timeout(fs, *, timeout=None, **kwargs):
            done, pending = await orig_wait(fs, timeout=timeout, **kwargs)
            if not done and pending:
                pub.publish(b"must-not-be-lost")
                task_holder[0].cancel()
            return done, pending

        monkeypatch.setattr(asyncio, "wait", cancel_on_timeout)
        task = asyncio.ensure_future(sub.areceive(30))
        task_holder.append(task)
        with pytest.raises(asyncio.CancelledError):
            await task
        assert task.cancelled()
        assert loop.remove_reader(sub.fileno()) is False
        assert sub._areceiving is False
        frame = sub.try_receive()
        assert frame is not None and frame.to_bytes() == b"must-not-be-lost"
        frame.release()

    asyncio.run(scenario())


def test_areceive_refuses_a_second_waiter_even_when_a_frame_is_queued(session):
    sub, pub = make_pair(session, "async-twice-queued")

    async def scenario():
        first = asyncio.ensure_future(sub.areceive(10000))
        await asyncio.sleep(0.05)
        pub.publish(b"queued")
        for timeout_ms in (0, 10000):
            with pytest.raises(RuntimeError, match="already waiting"):
                await sub.areceive(timeout_ms)
        frame = await first
        assert frame is not None and frame.to_bytes() == b"queued"
        frame.release()

    asyncio.run(scenario())


def test_areceive_resets_its_state_when_the_reader_cannot_be_armed_or_removed(session):
    sub, pub = make_pair(session, "async-reader-failure")

    async def scenario():
        loop = asyncio.get_running_loop()
        removed = []

        def refuse(fd, callback, *args):
            raise OSError("cannot register")

        loop.add_reader = refuse
        loop.remove_reader = removed.append
        try:
            with pytest.raises(OSError, match="cannot register"):
                await sub.areceive(100)
        finally:
            del loop.add_reader
            del loop.remove_reader
        assert removed == [], "a reader that was never armed is not removed"
        assert sub._areceiving is False

        remove_reader = loop.remove_reader

        def broken_remove(fd):
            remove_reader(fd)
            raise OSError("cannot remove")

        loop.remove_reader = broken_remove
        try:
            with pytest.raises(OSError, match="cannot remove"):
                await sub.areceive(50)
        finally:
            del loop.remove_reader
        assert sub._areceiving is False
        loop.call_later(0.05, pub.publish, b"after-failures")
        frame = await sub.areceive(10000)
        assert frame is not None and frame.to_bytes() == b"after-failures"
        frame.release()

    asyncio.run(scenario())


def test_areceive_refuses_a_second_waiter_on_one_subscriber(session):
    sub, pub = make_pair(session, "async-twice")

    async def scenario():
        loop = asyncio.get_running_loop()
        first = asyncio.ensure_future(sub.areceive(10000))
        await asyncio.sleep(0.05)
        with pytest.raises(RuntimeError, match="already waiting"):
            await sub.areceive(10000)
        loop.call_later(0.05, pub.publish, b"for-the-first")
        frame = await first
        assert frame is not None and frame.to_bytes() == b"for-the-first"
        frame.release()

    asyncio.run(scenario())


def test_areceive_waits_on_several_subscribers_at_once(session):
    subs_and_pubs = [make_pair(session, f"async-many{i}") for i in range(3)]

    async def scenario():
        loop = asyncio.get_running_loop()
        for index, (_, pub) in enumerate(reversed(subs_and_pubs)):
            loop.call_later(0.05 * (index + 1), pub.publish, bytes([index]))
        frames = await asyncio.gather(*(sub.areceive(10000) for sub, _ in subs_and_pubs))
        return [frame.to_bytes() for frame in frames]

    assert asyncio.run(scenario()) == [b"\x02", b"\x01", b"\x00"]


def test_areceive_delivers_frames_in_order_and_keeps_typed_views(session):
    topic = unique_topic("async-typed")
    sub = session.subscriber(topic, depth=4, schema=Vector3)
    pub = session.publisher(topic, schema=Vector3)
    for i in range(3):
        pub.publish({"x": float(i), "y": 0.0, "z": 0.0})

    async def scenario():
        seen = []
        for _ in range(3):
            frame = await sub.areceive(5000)
            message = frame.view()
            seen.append(message.x)
            del message
            frame.release()
        return seen

    assert asyncio.run(scenario()) == [0.0, 1.0, 2.0]


def test_areceive_wakes_on_a_publish_from_another_process(session, fixture_bin):
    topic = unique_topic("async-proc")
    sub = session.subscriber(topic, depth=4)
    proc = spawn_fixture(
        fixture_bin,
        ["publish", "--topic", topic, "--count", "2", "--size", "64",
         "--schema-hash", str(SCHEMA_HASH)],
    )

    async def scenario():
        frames = []
        for _ in range(2):
            frame = await sub.areceive(30000)
            assert frame is not None
            frames.append(frame.sequence)
            frame.release()
        return frames

    try:
        assert asyncio.run(scenario()) == [0, 1]
    finally:
        finish_proc(proc)


def test_areceive_validates_its_timeout(session):
    sub = make_sub(session, "async-args")

    async def scenario():
        with pytest.raises(ValueError, match="timeout_ms"):
            await sub.areceive(-5)
        with pytest.raises(TypeError, match="timeout_ms"):
            await sub.areceive(1.5)
        with pytest.raises(TypeError, match="timeout_ms"):
            await sub.areceive(False)

    asyncio.run(scenario())
