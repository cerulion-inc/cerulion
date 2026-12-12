import os
import struct

import cerulion
from cerulion.msgs import Pair, Sample

CASE = os.environ.get("CERULION_PYNODE_CASE", "")


class Socket:
    """A live connection a resume reopens; never captured."""

    def __init__(self):
        self.sends = 0


@cerulion.node(trigger="inp")
class Custom:
    inp = cerulion.input(Sample)
    out = cerulion.output(Pair)

    socket = cerulion.state(Socket, default_factory=Socket, reconstruct=True)

    def init(self, ctx):
        self.total = 0
        self.count = 0
        self.note = "fresh"

    def tick(self):
        self.count += 1
        self.total += self.inp.value if self.inp is not None else 0
        self.note = f"n{self.count}"
        self.socket.sends += 1
        out = self.out
        out.left = self.total
        out.right = self.count * 1000 + self.socket.sends

    def capture_state(self):
        return struct.pack("<qI", self.total, self.count) + self.note.encode()

    def restore_state(self, data):
        if len(data) < 12:
            raise ValueError(f"custom state needs at least 12 bytes, got {len(data)}")
        self.total, self.count = struct.unpack_from("<qI", data)
        self.note = data[12:].decode()
