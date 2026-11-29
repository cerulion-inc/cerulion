"""The byte protocol between the mujoco_world node and this worker, and a PNG encoder.

Standard library only, so the tests run with any Python. The node side is
`src/proto.rs`; both carry these numbers.

Every frame, in both directions: `u32 len` (the bytes after the length field),
`u8 kind`, then the body. Little-endian; floats are IEEE 754 f64.

Worker to node: `H` hello, `J` joint state, `I` camera image, `T` object truth,
`B` bye. Node to worker: `S` setpoints. The body of each is described at the
function that builds or reads it.
"""

import struct
import zlib

PROTOCOL_VERSION = 1
MAX_FRAME_LEN = 8 * 1024 * 1024
MAX_NAMES = 32
BYE_VIEWER_CLOSED = 1

_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


class ProtocolError(Exception):
    """The node sent bytes that break the protocol."""


def _frame(kind, body):
    return struct.pack("<IB", len(body) + 1, ord(kind)) + body


def _count(items, what):
    if len(items) > MAX_NAMES:
        raise ValueError(f"{len(items)} {what}, the limit is {MAX_NAMES}")
    return struct.pack("<B", len(items))


def _names(names):
    out = [_count(names, "names")]
    for name in names:
        raw = name.encode("utf-8")
        if not raw or len(raw) > 255:
            raise ValueError(f"name {name!r} must be 1 to 255 bytes")
        out.append(struct.pack("<B", len(raw)) + raw)
    return b"".join(out)


def hello(timestep_ns, joints, cameras, objects):
    """`u16 version`, `u64 timestep_ns`, then joints, cameras and objects, each
    `u8 count` and per name `u8 len` + UTF-8."""
    body = struct.pack("<HQ", PROTOCOL_VERSION, timestep_ns)
    body += _names(joints) + _names(cameras) + _names(objects)
    return _frame("H", body)


def joints(sim_time_ns, samples):
    """`u64 sim_time_ns`, `u8 count`, then per joint `f64` position, velocity, effort."""
    body = struct.pack("<Q", sim_time_ns) + _count(samples, "joints")
    body += b"".join(struct.pack("<3d", p, v, e) for p, v, e in samples)
    return _frame("J", body)


def image(sim_time_ns, camera, width, height, png):
    """`u64 sim_time_ns`, `u8 camera`, `u32 width`, `u32 height`, then the PNG file."""
    return _frame("I", struct.pack("<QBII", sim_time_ns, camera, width, height) + png)


def truth(sim_time_ns, poses):
    """`u64 sim_time_ns`, `u8 count`, then per object `f64` x, y, z, qw, qx, qy, qz."""
    body = struct.pack("<Q", sim_time_ns) + _count(poses, "objects")
    body += b"".join(struct.pack("<7d", *pose) for pose in poses)
    return _frame("T", body)


def bye(reason):
    """`u8 reason`."""
    return _frame("B", struct.pack("<B", reason))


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
            if not body:
                raise ProtocolError("setpoint frame without a count")
            count = body[0]
            if len(body) != 1 + 9 * count:
                raise ProtocolError(f"setpoint frame of {len(body)} bytes for {count} joints")
            entries = []
            for k in range(count):
                joint, position = struct.unpack_from("<Bd", body, 1 + 9 * k)
                if joint >= self._joint_count:
                    raise ProtocolError(f"setpoint for joint index {joint}, the World has {self._joint_count}")
                entries.append((joint, position))
            frames.append(entries)
        return frames


def _chunk(kind, data):
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)


def png_rgb(rgb, width, height, level=6):
    """Encode packed 8-bit RGB rows (`width * height * 3` bytes, top row first) as a PNG file.

    Filter type 0 on every row, one IDAT chunk, no ancillary chunks."""
    stride = width * 3
    if len(rgb) != stride * height:
        raise ValueError(f"{len(rgb)} bytes is not a {width}x{height} RGB image")
    raw = b"".join(b"\x00" + rgb[y * stride:(y + 1) * stride] for y in range(height))
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return _PNG_SIGNATURE + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", zlib.compress(raw, level)) + _chunk(b"IEND", b"")
