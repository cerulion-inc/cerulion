import itertools
import os

import cerulion
from cerulion.msgs import Sample, StateEcho

CASE = os.environ.get("CERULION_PYNODE_CASE", "")
HANDLES = itertools.count(1)


class Handle:
    """A resource a resume reopens rather than restores."""

    def __init__(self):
        self.id = next(HANDLES)
        self.uses = 0


@cerulion.node(trigger="inp")
class Stateful:
    inp = cerulion.input(Sample)
    out = cerulion.output(StateEcho, max_slice_len_default=512)

    scale = cerulion.param("u32", default=1)

    flag = cerulion.state(bool)
    count = cerulion.state("u32")
    total = cerulion.state(int)
    ratio = cerulion.state("f32")
    gain = cerulion.state(float, default=1.5)
    label = cerulion.state(str, default="start")
    raw = cerulion.state(bytes)
    samples = cerulion.state(list[float])
    fixed = cerulion.state(cerulion.Array["u16", 3])
    pair = cerulion.state(tuple["u32", str], default=(0, ""))
    tags = cerulion.state(dict[str, int])
    ids = cerulion.state(set["u16"])
    maybe = cerulion.state(float | None)
    grid = cerulion.state(cerulion.NdArray["f64", (2, 2)])
    handle = cerulion.state(Handle, reconstruct=True)
    if CASE == "stale_spec":
        added = cerulion.state("u8")

    def init(self, ctx):
        self.handle = Handle()
        self.tags["zeta"] = 26
        self.tags["alpha"] = 1
        if CASE == "big":
            self.raw = bytes(70000)

    def tick(self):
        value = self.inp.value if self.inp is not None else 0
        self.handle.uses += 1
        self.count += 1
        self.flag = not self.flag
        self.total += value * self.scale
        self.ratio = self.count * 0.5
        self.gain = self.gain * 2.0
        self.label = f"t{self.count}"
        if CASE != "big":
            self.raw = bytes([self.count % 256])
        self.samples = (self.samples + [float(value)])[-3:]
        self.fixed = [self.count, self.count * 2, self.count * 3]
        self.pair = (self.count, self.label)
        self.tags[f"k{self.count}"] = value
        self.ids.add(self.count * 7 % 5)
        self.maybe = None if self.count < 2 else self.total / 4
        self.grid = self.grid + self.count
        if CASE == "bad_f32" and self.count == 2:
            self.ratio = 0.1
        if CASE == "mutate_param" and self.count == 2:
            self._cer_params["scale"] = 3
        self.publish(
            "out",
            {
                "count": self.count,
                "total": self.total,
                "ratio": self.ratio,
                "gain": self.gain,
                "flag": int(self.flag),
                "handle_id": self.handle.id,
                "handle_uses": self.handle.uses,
                "sample_sum": sum(self.samples),
                "tag_count": len(self.tags),
                "id_sum": sum(self.ids),
                "maybe": -1.0 if self.maybe is None else self.maybe,
                "grid_sum": float(self.grid.sum()),
                "fixed_sum": sum(self.fixed),
                "label": self.label,
            },
        )
