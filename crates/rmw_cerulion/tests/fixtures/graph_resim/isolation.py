# SPDX-License-Identifier: AGPL-3.0-only
"""Observe two replay sessions from a third process in the live namespace."""

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import tempfile
import time


def counters():
    return {p: int.from_bytes(p.read_bytes()[:8], "little")
            for p in Path("/dev/shm").glob("cer_db_*")}


def exercise(root, cli, binary, run):
    import rclpy
    from std_msgs.msg import Int32

    rclpy.init(args=[])
    node = rclpy.create_node("live_observer")
    seen = []
    sub = node.create_subscription(Int32, "/stage", lambda msg: seen.append(msg.data), 8)
    pub = node.create_publisher(Int32, "/stage", 8)
    try:
        deadline = time.monotonic() + 5
        while pub.get_subscription_count() == 0:
            assert time.monotonic() < deadline, "live observer could not discover its own subscription"
            rclpy.spin_once(node, timeout_sec=0.02)
        before = counters()
        pub.publish(Int32(data=-1))
        while not seen:
            assert time.monotonic() < deadline, "live positive control was not delivered"
            rclpy.spin_once(node, timeout_sec=0.02)
        assert seen == [-1]
        after = counters()
        bells = {p: n for p, n in after.items() if n != before.get(p, 0)}
        assert len(bells) == 1, f"expected a live doorbell ring for /stage: {bells}"
        with tempfile.TemporaryDirectory(dir=root) as tmp, ThreadPoolExecutor(2) as pool:
            shared = Path(tmp)
            gate = shared / "barrier"
            gate.mkdir()
            env = {**os.environ, "GRAPH_FIXTURE_BARRIER": str(gate)}
            futures = [pool.submit(run, root, cli, binary, "plain", "explicit", fault,
                                   "rederive", 1, None, False, False, shared / fault, env)
                       for fault in ("normal", "extra")]
            try:
                deadline = time.monotonic() + 15
                while len(list(gate.iterdir())) != 2:
                    for task in futures:
                        if task.done():
                            task.result()
                            raise AssertionError("a replay graph exited before rendezvous")
                    assert time.monotonic() < deadline, "replay callbacks did not overlap"
                    rclpy.spin_once(node, timeout_sec=0.005)
                pids = [int(p.name) for p in gate.iterdir()]
                locks = {os.readlink(f"/proc/{pid}/fd/0") for pid in pids}
                assert len(locks) == 2 and all("cer_resim_" in p for p in locks), locks
            finally:
                (gate / "go").touch()
            while not all(t.done() for t in futures):
                rclpy.spin_once(node, timeout_sec=0.01)
            for task in futures:
                task.result()
        # Queue a live frame *after* both workers exited. It fences any replay
        # traffic that might have leaked into this subscription's receive queue.
        pub.publish(Int32(data=-2))
        deadline = time.monotonic() + 5
        while -2 not in seen:
            assert time.monotonic() < deadline, "final live control was not delivered"
            rclpy.spin_once(node, timeout_sec=0.01)
        assert seen == [-1, -2], seen
        final = counters()
        assert all(final.get(p) == n + 1 for p, n in bells.items()), (bells, final)
        assert all(not Path(f"/proc/{pid}").exists() for pid in pids), pids
        print("verified distinct replay leases, overlapping callbacks, no live data or doorbell rings")
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()
