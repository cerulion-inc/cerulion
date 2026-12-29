import os

import cerulion
from cerulion.msgs import GatherEcho, Sample

CASE = os.environ.get("CERULION_PYNODE_CASE", "")


@cerulion.node(period_ms=30)
class Gather:
    inp = cerulion.input(Sample, accumulate=True, cap=8)
    out = cerulion.output(GatherEcho)

    seen = cerulion.state("u32")
    last = cerulion.state(int, default=-1)

    def init(self, ctx):
        self.escaped = None
        self.retained = None

    def tick(self):
        batch = self.inp
        refused = 0
        if CASE == "escape":
            if self.escaped is not None:
                try:
                    len(self.escaped)
                except RuntimeError:
                    refused = 1
            self.escaped = batch
        values = [frame.value for frame in batch]
        sequences = [frame.wire_sequence() for frame in batch]
        if CASE == "retain" and batch:
            self.retained = memoryview(batch[-1]._payload)
        self.seen += len(batch)
        if values:
            self.last = values[-1]
        out = self.out
        out.count = len(batch)
        out.dropped = batch.dropped
        out.dropped_total = batch.dropped_total
        out.first = values[0] if values else -1
        out.last = self.last
        out.sum = sum(values)
        out.seen = self.seen
        out.in_order = int(values == sorted(values))
        out.first_sequence = sequences[0] if sequences else 0
        out.last_timestamp_ns = batch[-1].wire_timestamp_ns() if batch else 0
        out.refused = refused
