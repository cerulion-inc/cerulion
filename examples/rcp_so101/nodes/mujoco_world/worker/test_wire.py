"""Oracle tests for wire.py: every expected byte is written by hand from the
layouts in the module docs, the same vectors `src/tests.rs` checks on the node
side.

Run from the workspace root:
    sim/.venv/bin/python -B -I -m unittest discover -s nodes/mujoco_world/worker -v
"""

import os
import sys
import unittest
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wire  # noqa: E402

# f64 bit patterns, little-endian.
F_1 = bytes([0, 0, 0, 0, 0, 0, 0xF0, 0x3F])
F_NEG_2_5 = bytes([0, 0, 0, 0, 0, 0, 0x04, 0xC0])
F_0_25 = bytes([0, 0, 0, 0, 0, 0, 0xD0, 0x3F])
F_0_5 = bytes([0, 0, 0, 0, 0, 0, 0xE0, 0x3F])
F_2 = bytes([0, 0, 0, 0, 0, 0, 0x00, 0x40])
F_NEG_1 = bytes([0, 0, 0, 0, 0, 0, 0xF0, 0xBF])

PNG_SIG = b"\x89PNG\r\n\x1a\n"


def framed(kind, body):
    return (len(body) + 1).to_bytes(4, "little") + kind + body


class WorkerFrames(unittest.TestCase):
    def test_each_frame_matches_its_hand_written_bytes(self):
        cases = [
            (wire.hello(["a", "bc"]), framed(b"H", b"\x02\x00\x02\x01a\x02bc")),
            (wire.hello(["c" * 255]), framed(b"H", b"\x02\x00\x01\xff" + b"c" * 255)),
            (wire.joints(10_000_000, [(1.0, -2.5, 0.25), (0.5, 2.0, -1.0)]),
             framed(b"J", bytes([0x80, 0x96, 0x98, 0, 0, 0, 0, 0, 2]) + F_1 + F_NEG_2_5 + F_0_25 + F_0_5 + F_2 + F_NEG_1)),
            (wire.image(200_000_000, 1, PNG_SIG + b"\xab", PNG_SIG + b"\xcd\xef"),
             framed(b"I", b"\x00\xc2\xeb\x0b\x00\x00\x00\x00\x01\x09\x00\x00\x00"
                    + PNG_SIG + b"\xab" + PNG_SIG + b"\xcd\xef")),
            (wire.truth(100_000_000, {"mug": [0.5, 1.0, 2.0, 1.0, 0.0, 0.0, 0.0], "jar": [float("nan"), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]}),
             framed(b"T", b'{"sim_time_ns":100000000,"objects":{"jar":{"pos":[null,0.0,0.0],"quat":[1.0,0.0,0.0,0.0]},'
                          b'"mug":{"pos":[0.5,1.0,2.0],"quat":[1.0,0.0,0.0,0.0]}}}')),
            (wire.truth(0, {}), framed(b"T", b'{"sim_time_ns":0,"objects":{}}')),
            (wire.BYE, b"\x01\x00\x00\x00B"),
        ]
        for got, expected in cases:
            self.assertEqual(got, expected)

    def test_a_hello_refuses_an_empty_or_long_name_and_too_many_joints(self):
        for joints in ([""], ["c" * 256], [f"j{i}" for i in range(wire.MAX_JOINTS + 1)]):
            with self.assertRaises(ValueError):
                wire.hello(joints)


SETPOINTS = b"\x14\x00\x00\x00S\x02" + b"\x00" + F_0_5 + b"\x02" + F_NEG_1


class Setpoints(unittest.TestCase):
    def test_a_frame_split_across_reads_is_reassembled(self):
        r = wire.SetpointReader(3)
        self.assertEqual(r.feed(SETPOINTS[:3]), [])
        self.assertEqual(r.feed(SETPOINTS[3:11]), [])
        self.assertEqual(r.feed(SETPOINTS[11:] + b"\x02\x00\x00\x00S\x00"), [[(0, 0.5), (2, -1.0)], []])

    def test_a_broken_frame_is_refused(self):
        cases = [
            (3, b"\x02\x00\x00\x00X\x00"),  # unknown kind
            (3, b"\x00\x00\x00\x00"),  # zero length
            (3, (wire.MAX_FRAME_LEN + 1).to_bytes(4, "little")),  # above the limit
            (3, b"\x0b\x00\x00\x00S\x02\x00" + F_0_5),  # two entries announced, one sent
            (3, b"\x01\x00\x00\x00S"),  # no count
            (2, SETPOINTS),  # joint index 2 past a two-joint World
        ]
        for joint_count, data in cases:
            with self.assertRaises(wire.ProtocolError, msg=data):
                wire.SetpointReader(joint_count).feed(data)


def chunks(png):
    """Split a PNG file after its signature into (type, data, crc bytes)."""
    out, at = [], len(PNG_SIG)
    while at < len(png):
        n = int.from_bytes(png[at:at + 4], "big")
        out.append((png[at + 4:at + 8], png[at + 8:at + 8 + n], png[at + 8 + n:at + 12 + n]))
        at += 12 + n
    return out


class Png(unittest.TestCase):
    def test_one_red_pixel(self):
        png = wire.png_rgb(b"\xff\x00\x00", 1, 1)
        self.assertEqual(png[:8], PNG_SIG)
        # IHDR: 1 x 1, 8 bits, colour type 2 (RGB); its CRC is the well-known 0x907753de.
        self.assertEqual(png[8:33], b"\x00\x00\x00\x0dIHDR\x00\x00\x00\x01\x00\x00\x00\x01\x08\x02\x00\x00\x00\x90wS\xde")
        self.assertEqual(png[-12:], b"\x00\x00\x00\x00IEND\xaeB`\x82")
        self.assertEqual(zlib.decompress(chunks(png)[1][1]), b"\x00\xff\x00\x00")

    def test_rows_each_start_with_filter_type_zero_and_every_crc_covers_its_chunk(self):
        rgb = bytes(range(12))  # 2 x 2 pixels
        parts = chunks(wire.png_rgb(rgb, 2, 2))
        self.assertEqual([p[0] for p in parts], [b"IHDR", b"IDAT", b"IEND"])
        self.assertEqual(zlib.decompress(parts[1][1]), b"\x00" + rgb[:6] + b"\x00" + rgb[6:])
        for kind, data, crc in parts:
            self.assertEqual(crc, (zlib.crc32(kind + data) & 0xFFFFFFFF).to_bytes(4, "big"), kind)

    def test_a_buffer_of_the_wrong_size_is_refused(self):
        with self.assertRaises(ValueError):
            wire.png_rgb(b"\x00\x00", 1, 1)

    def test_depth_png_has_big_endian_samples_in_top_to_bottom_rows(self):
        depths = b"\x00\x00\x01\x02\xff\xff\x00\x01"  # 0, 258 / 65535, 1 mm
        png = wire.png_gray16(depths, 2, 2)
        self.assertEqual(png[:8], PNG_SIG)
        parts = chunks(png)
        self.assertEqual([p[0] for p in parts], [b"IHDR", b"IDAT", b"IEND"])
        self.assertEqual(parts[0][1], b"\x00\x00\x00\x02\x00\x00\x00\x02\x10\x00\x00\x00\x00")
        self.assertEqual(zlib.decompress(parts[1][1]), b"\x00\x00\x00\x01\x02\x00\xff\xff\x00\x01")
        self.assertEqual(wire.png_gray16(depths, 2, 2), png)

    def test_depth_png_refuses_empty_dimensions_and_mismatched_bytes(self):
        for pixels, width, height in [(b"", 0, 1), (b"", 1, 0), (b"\x00", 1, 1)]:
            with self.subTest(width=width, height=height), self.assertRaises(ValueError):
                wire.png_gray16(pixels, width, height)


if __name__ == "__main__":
    unittest.main()
