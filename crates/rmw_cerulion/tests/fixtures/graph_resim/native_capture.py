# SPDX-License-Identifier: AGPL-3.0-only
"""Run the actual workspace cdylib while ROS records the same graph execution."""

import contextlib
import os
from pathlib import Path
import shutil
import signal
import struct
import subprocess

NATIVE_NODE = """  - id: increment
    type: test_node_resim_increment
    inputs:
      - {name: value, source: /plan}
    outputs:
      - {name: next, topic: /native, schema: std_msgs/Int32}
"""


@contextlib.contextmanager
def native_record(root, cli, workers, wait_for):
    ws = root / "workspace"
    graphs = ws / "graphs"
    graphs.mkdir(parents=True)
    (ws / "Cargo.toml").write_text('[workspace]\nresolver = "2"\nmembers = []\n')
    (graphs / "native-capture.yaml").write_text("nodes:\n" + NATIVE_NODE)
    crate = "test_node_resim_increment"
    source = Path(__file__).resolve().parents[4] / "test_fixtures" / crate / "src/lib.rs"
    dest = ws / "nodes" / crate / "src"
    dest.mkdir(parents=True)
    shutil.copy(source, dest / "lib.rs")
    lib = cli.parent / f"lib{crate}.so"
    target = ws / "target/debug"
    target.mkdir(parents=True)
    shutil.copy(lib, target / lib.name)
    env = {**os.environ, "CERULION_NETWORK": "off", "CERULION_RECORD_DISCOVERY_SETTLE_MS": "3000"}
    env.pop("CARGO_TARGET_DIR", None)
    bags = root / "native-bags"
    with (root / "native-capture.log").open("w") as log:
        p = subprocess.Popen([cli, "graph", "run", "native-capture",
                              f"--record={bags}"], cwd=ws, env=env, stdout=log,
                             stderr=subprocess.STDOUT, start_new_session=True)
        try:
            wait_for(lambda: "graph 'native-capture' running:" in Path(log.name).read_text(errors="replace"),
                     [*workers, p],
                     "native graph recorder and output tap")
            yield p
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
            try:
                code = p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
                raise
        if code != 0:
            raise RuntimeError(f"native recorder exited {code}; see {log.name}")


def verify_recording(root, messages, baseline):
    bag, = (root / "native-bags").glob("*.mcap")
    native = messages(bag)
    assert native["/native"] == [n + 1 for n in baseline], native
    combined = root / "mixed.mcap"
    boundaries = messages(root / "inputs.mcap", raw=True)
    observed = messages(bag, raw=True)
    assert len(boundaries) == 6 and all(observed.get(t) == frames for t, frames in boundaries.items()), (
        "the native graph recorder must observe all of the original ROS boundary frames")
    trace = "__cerulion/scheduler_trace"
    receipts = "__cerulion/output_commits"
    control = messages(bag, raw=True, topics=(trace, receipts))
    fields = struct.Struct("<QQQIIII").unpack
    fires = [(step, rank, node) for step, _, _, node, _, kind, rank in map(fields, control[trace])
             if kind == 1]
    writes = [fields(b) for b in control[receipts]]
    assert len(writes) == len(fires) == len(baseline), writes
    for index, ((step, _, counter, node, port, kind, rank), fire) in enumerate(zip(writes, fires)):
        assert (step, rank, node) == fire and port == 0 and kind == int.from_bytes(b"OutC", "little")
        assert (counter & 0xffffffff, counter >> 32) == (index, index + 1)
    assert all(fields(b)[5] in (1, 2, 3, 6, 7) for b in control[trace])
    shutil.copyfile(bag, combined)
    print("recorded native deliveries", native["/native"], "with", len(writes), "callback receipts", flush=True)
