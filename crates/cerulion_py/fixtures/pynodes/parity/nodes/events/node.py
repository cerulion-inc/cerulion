import os

import cerulion
from cerulion.msgs import EventLog, Sample

CASE = os.environ.get("CERULION_PYNODE_CASE", "")


@cerulion.node(trigger="trig")
class Events:
    trig = cerulion.input(Sample, expect_within_ms=20)
    samp = cerulion.input(Sample, backpressure={"sample": 150})
    live = cerulion.input(Sample)
    out = cerulion.output(EventLog, promise_within_ms=25)

    def init(self, ctx):
        self.ticks = 0
        self.counts = {"bp": 0, "expect": 0, "promise": 0, "alive": 0, "lost": 0}
        self.bad = 0
        self.batch = []
        self.batch_tick = 0
        self.last_order = 0
        self.raise_order = 0
        self.dispatched_mask = 0
        self.failed_mask = 0
        self.raised = False

    def tick(self):
        self.ticks += 1
        if CASE == "fail_ticks" and self.ticks in (3, 4):
            self.failed_mask |= 1 << self.ticks
            raise cerulion.LogicNodeError(f"fixture tick {self.ticks} failure")
        out = self.out
        out.ticks = self.ticks
        for name, count in self.counts.items():
            out[name] = count
        out.bad = self.bad
        out.last_order = self.last_order
        out.raise_order = self.raise_order
        out.dispatched_mask = self.dispatched_mask
        out.failed_mask = self.failed_mask

    def record(self, code, fields_ok):
        if self.batch_tick != self.ticks:
            self.batch_tick = self.ticks
            self.batch = []
        self.batch.append(code)
        self.last_order = int("".join(str(item) for item in self.batch))
        self.dispatched_mask |= 1 << self.ticks
        if not fields_ok:
            self.bad |= 1 << code

    @cerulion.on_event(cerulion.BackpressureEvent, input="samp")
    def on_backpressure(self, event):
        self.counts["bp"] += 1
        self.record(
            1,
            event.input_name == "samp"
            and event.policy == {"sample": 150}
            and event.count_total >= 1
            and event.dropped >= 1
            and event.buffer_capacity >= 1,
        )

    @cerulion.on_event(cerulion.ExpectWithinEvent, input="trig")
    def on_expect(self, event):
        self.counts["expect"] += 1
        self.record(
            2,
            event.input_name == "trig"
            and event.expect_within_ms == 20
            and event.elapsed_ms > 20
            and event.count_total >= 1,
        )
        if CASE == "handler_raises" and not self.raised and self.ticks == 3:
            self.raised = True
            self.raise_order = self.last_order
            raise cerulion.LogicNodeError("fixture handler failure")
        if CASE == "handler_fatal":
            raise cerulion.FatalNodeError("fixture handler fatal")

    @cerulion.on_event(cerulion.LivelinessEvent, input="live")
    def on_liveliness(self, event):
        self.counts[event.state] += 1
        self.record(
            3,
            event.input_name == "live"
            and (event.state, event.cause)
            in (("alive", "publisher_connected"), ("lost", "publisher_disconnected")),
        )

    @cerulion.on_event(cerulion.PromiseWithinEvent, output="out")
    def on_promise(self, event):
        self.counts["promise"] += 1
        self.record(
            4,
            event.output_name == "out"
            and event.promise_within_ms == 25
            and event.elapsed_ms > 25
            and event.count_total >= 1,
        )
