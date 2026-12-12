import os

import cerulion
from cerulion.msgs import CoreEcho, Sample

CASE = os.environ.get("CERULION_PYNODE_CASE", "")
RAISED = {
    "logic": cerulion.LogicNodeError,
    "invalid_input": cerulion.InvalidInputError,
    "fatal": cerulion.FatalNodeError,
    "custom": cerulion.NodeError,
    "transport": cerulion.TransportNodeError,
    "io": cerulion.IoNodeError,
    "untyped": RuntimeError,
}


def absent(value):
    return -1 if value is None else value


def refused(read):
    try:
        read()
    except ValueError:
        return 1
    return 0


@cerulion.node(trigger="inp")
class Core:
    inp = cerulion.input(Sample)
    out = cerulion.output(CoreEcho, max_slice_len_default=512)

    count = cerulion.param("u32", default=50, min=1, max=1000)
    gain = cerulion.param(default=1.5, min=0.0, max=20.0)
    ratio = cerulion.param("f32", default=0.1)
    offset = cerulion.param("i8", default=-3, min=-100, max=100)
    enabled = cerulion.param(default=True)
    label = cerulion.param(default="left", description="the side this node serves")

    def __init__(self):
        self.count_at_construction = self.count

    def init(self, ctx):
        self.ctx = ctx
        self.ticks = 0
        try:
            self.gain = 99.0
        except AttributeError:
            self.frozen = 1
        else:
            self.frozen = 0
        if CASE.startswith("init_"):
            raise RAISED[CASE.removeprefix("init_")](f"fixture init {CASE}")

    def tick(self):
        self.ticks += 1
        if CASE in RAISED:
            raise RAISED[CASE](f"fixture tick {CASE}")
        if CASE == "fatal_third" and self.ticks == 3:
            raise cerulion.FatalNodeError("fixture third tick")
        if CASE == "loan_bad_varlen":
            for bad, exc in ((True, TypeError), (-1, ValueError), (1.9, cerulion.EncodeError)):
                try:
                    self.loan("out", label=bad)
                except exc:
                    pass
                else:
                    raise RuntimeError(f"loan accepted bad label={bad!r}")
            return
        if CASE in ("publish_dict", "publish_retry_in_except"):
            valid_payload = {
                "count": self.count,
                "count_at_construction": self.count_at_construction,
                "gain": self.gain,
                "ratio": self.ratio,
                "ratio_read": self.ratio,
                "offset": self.offset,
                "enabled": self.enabled,
                "frozen": self.frozen,
                "now": self.now_ns(),
                "virt": absent(self.virt_ns()),
                "ext": absent(self.ext_ns()),
                "ctx_now": self.ctx.now_ns(),
                "ctx_virt": absent(self.ctx.virt_ns()),
                "ctx_ext": absent(self.ctx.ext_ns()),
                "real_ok": 1,
                "ctx_protocol": int(isinstance(self.ctx, cerulion.NodeContext)),
                "schema_hash": 0,
                "total_size": 0,
                "sequence": 0,
                "timestamp_ns": 0,
                "step_tag": 0,
                "wire_sequence": 0,
                "wire_timestamp_ns": 0,
                "header_type_ok": 0,
                "nested_refused": 0,
                "loan_refused": 1,
                "value": self.inp.value if self.inp is not None else 0,
                "label": self.label,
            }
            if CASE == "publish_retry_in_except":
                bad_payload = dict(valid_payload, count=-1)
                try:
                    self.publish("out", bad_payload)
                except cerulion.EncodeError:
                    self.publish("out", valid_payload)
                    return
                raise RuntimeError("expected EncodeError on count=-1")
            self.publish("out", valid_payload)
            return
        if CASE == "loan_prefill":
            out = self.loan("out", label=self.label)
        else:
            out = self.loan("out", label=len(self.label.encode()))
        out.count = self.count
        out.count_at_construction = self.count_at_construction
        out.gain = self.gain
        out.ratio = self.ratio
        out.ratio_read = self.ratio
        out.offset = self.offset
        out.enabled = self.enabled
        out.frozen = self.frozen
        if CASE != "loan_prefill":
            out.label = self.label
        out.now = self.now_ns()
        out.virt = absent(self.virt_ns())
        out.ext = absent(self.ext_ns())
        out.ctx_now = self.ctx.now_ns()
        out.ctx_virt = absent(self.ctx.virt_ns())
        out.ctx_ext = absent(self.ctx.ext_ns())
        real = self.real_ns()
        out.real_ok = int(isinstance(real, int) and real > 0 and self.ctx.real_ns() >= real)
        out.ctx_protocol = int(isinstance(self.ctx, cerulion.NodeContext))
        if self.inp is not None:
            header = self.inp.wire_header()
            out.header_type_ok = int(isinstance(header, cerulion.WireHeader))
            out.schema_hash = header.schema_hash
            out.total_size = header.total_size
            out.sequence = header.sequence
            out.timestamp_ns = header.timestamp_ns
            out.step_tag = header.step_tag
            out.wire_sequence = self.inp.wire_sequence()
            out.wire_timestamp_ns = self.inp.wire_timestamp_ns()
            out.nested_refused = refused(self.inp.inner.wire_header)
            out.value = self.inp.value
        out.loan_refused = refused(out.wire_header)

    def shutdown(self):
        if CASE.startswith("shutdown_"):
            raise RAISED[CASE.removeprefix("shutdown_")](f"fixture shutdown {CASE}")
