"""The byte protocol between the mujoco_world node and this worker, and a PNG encoder.

Standard library only, so the tests run with any Python. The node side is
`src/proto.rs`; both carry these numbers.

Every frame, in both directions: `u32 len` (the bytes after the length field),
`u8 kind`, then the body. Little-endian; floats are IEEE 754 f64.

Worker to node: `H` hello, `J` joint state, `I` camera pair, `T` object truth,
`B` bye. Node to worker: `S` setpoints. The body of each is described at the
function that builds or reads it.
"""

import json
import math
import struct
import zlib

PROTOCOL_VERSION = 2
MAX_FRAME_LEN = 8 * 1024 * 1024
MAX_JOINTS = 32

_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


class ProtocolError(Exception):
    """The node sent bytes that break the protocol."""


def _frame(kind, body):
    return struct.pack("<IB", len(body) + 1, ord(kind)) + body


def hello(joints):
    """`u16 version`, `u8 count`, then per joint name `u8 len` + UTF-8."""
    if len(joints) > MAX_JOINTS:
        raise ValueError(f"{len(joints)} joints, the limit is {MAX_JOINTS}")
    body = struct.pack("<HB", PROTOCOL_VERSION, len(joints))
    for name in joints:
        raw = name.encode("utf-8")
        if not 0 < len(raw) < 256:
            raise ValueError(f"joint name {name!r} must be 1 to 255 bytes")
        body += struct.pack("<B", len(raw)) + raw
    return _frame("H", body)


def joints(sim_time_ns, samples):
    """`u64 sim_time_ns`, `u8 count`, then per joint `f64` position, velocity, effort."""
    body = struct.pack("<QB", sim_time_ns, len(samples))
    return _frame("J", body + b"".join(struct.pack("<3d", *s) for s in samples))


def image(sim_time_ns, camera, rgb, depth):
    """`u64 sim_time_ns`, `u8 camera`, `u32 rgb_len`, then RGB and depth PNGs.

    Camera 0 is front, 1 is wrist. The depth PNG fills the rest of the frame."""
    return _frame("I", struct.pack("<QBI", sim_time_ns, camera, len(rgb)) + rgb + depth)


def truth(sim_time_ns, poses):
    """The whole body is the `/world/truth` JSON, UTF-8:
    `{"sim_time_ns": <ns>, "objects": {"<name>": {"pos": [x, y, z], "quat": [w, x, y, z]}}}`,
    compact, objects sorted by name, a non-finite number written as null.
    `poses` maps each object's name to its x, y, z, qw, qx, qy, qz."""
    def num(x):
        return x if math.isfinite(x) else None
    objects = {name: {"pos": [num(x) for x in p[:3]], "quat": [num(x) for x in p[3:]]}
               for name, p in sorted(poses.items())}
    text = json.dumps({"sim_time_ns": sim_time_ns, "objects": objects}, separators=(",", ":"), allow_nan=False)
    return _frame("T", text.encode("utf-8"))


# The viewer window was closed. Empty body.
BYE = _frame("B", b"")


class SetpointReader:
    """Reassembles `S` frames from the node: `u8 count`, then per joint
    `u8 joint` (hello index) and `f64 position`."""

    def __init__(self, joint_count):
        self._joint_count = joint_count
        self._buf = bytearray()

    def feed(self, data):
        """Add bytes; return the setpoints of every whole frame, oldest first,
        as lists of `(joint, position)`."""
        self._buf += data
        frames = []
        while len(self._buf) >= 4:
            (length,) = struct.unpack_from("<I", self._buf, 0)
            if length == 0 or length > MAX_FRAME_LEN:
                raise ProtocolError(f"setpoint frame length {length}")
            if len(self._buf) < 4 + length:
                break
            kind, body = self._buf[4], bytes(self._buf[5:4 + length])
            del self._buf[:4 + length]
            if kind != ord("S"):
                raise ProtocolError(f"unknown frame kind 0x{kind:02x} from the node")
            if not body or len(body) != 1 + 9 * body[0]:
                raise ProtocolError(f"setpoint frame of {len(body)} bytes does not match its count")
            entries = [struct.unpack_from("<Bd", body, 1 + 9 * k) for k in range(body[0])]
            for joint, _ in entries:
                if joint >= self._joint_count:
                    raise ProtocolError(f"setpoint for joint index {joint}, the World has {self._joint_count}")
            frames.append(entries)
        return frames


def _chunk(kind, data):
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)


def _png(pixels, width, height, stride, bit_depth, colour_type, level):
    raw = b"".join(b"\x00" + pixels[y * stride:(y + 1) * stride] for y in range(height))
    ihdr = struct.pack(">IIBBBBB", width, height, bit_depth, colour_type, 0, 0, 0)
    return _PNG_SIGNATURE + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", zlib.compress(raw, level)) + _chunk(b"IEND", b"")


def png_rgb(rgb, width, height, level=6):
    """Encode packed 8-bit RGB rows (`width * height * 3` bytes, top row first) as a PNG file.

    Filter type 0 on every row, one IDAT chunk, no ancillary chunks."""
    stride = width * 3
    if len(rgb) != stride * height:
        raise ValueError(f"{len(rgb)} bytes is not a {width}x{height} RGB image")
    return _png(rgb, width, height, stride, 8, 2, level)


def png_gray16(pixels, width, height, level=6):
    """Encode 16-bit greyscale samples (big-endian, top row first)."""
    stride = width * 2
    if width <= 0 or height <= 0 or len(pixels) != stride * height:
        raise ValueError(f"{len(pixels)} bytes is not a {width}x{height} 16-bit greyscale image")
    return _png(pixels, width, height, stride, 16, 0, level)
