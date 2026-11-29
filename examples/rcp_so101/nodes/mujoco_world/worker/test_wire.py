"""Oracle tests for wire.py: every expected byte is written by hand from the
layouts in the module docs, the same vectors `src/tests.rs` checks on the node
side.

Run from the workspace root:
    sim/.venv/bin/python -I -m unittest discover -s nodes/mujoco_world/worker -v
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
F_0 = bytes(8)

PNG_SIG = b"\x89PNG\r\n\x1a\n"


def framed(kind, body):
    return (len(body) + 1).to_bytes(4, "little") + kind + body


class WorkerFrames(unittest.TestCase):
    def test_hello_lists_every_name_with_its_length(self):
        body = (b"\x01\x00" + bytes([0x40, 0x4B, 0x4C, 0, 0, 0, 0, 0])
                + b"\x02\x01a\x02bc" + b"\x02\x05front\x05wrist" + b"\x01\x03jar")
        self.assertEqual(wire.hello(5_000_000, ["a", "bc"], ["front", "wrist"], ["jar"]), framed(b"H", body))

    def test_hello_refuses_an_empty_name_and_too_many_names(self):
        with self.assertRaises(ValueError):
            wire.hello(0, [""], [], [])
        with self.assertRaises(ValueError):
            wire.hello(0, [f"j{i}" for i in range(wire.MAX_NAMES + 1)], [], [])

    def test_hello_takes_a_255_byte_name_and_refuses_a_256_byte_one(self):
        frame = wire.hello(0, [], ["c" * 255], [])
        self.assertEqual(frame, framed(b"H", b"\x01\x00" + bytes(8) + b"\x00" + b"\x01\xff" + b"c" * 255 + b"\x00"))
        with self.assertRaises(ValueError):
            wire.hello(0, [], ["c" * 256], [])

    def test_joints_and_truth_refuse_more_entries_than_the_limit(self):
        with self.assertRaises(ValueError):
            wire.joints(0, [(0.0, 0.0, 0.0)] * (wire.MAX_NAMES + 1))
        with self.assertRaises(ValueError):
            wire.truth(0, [(0.0,) * 7] * (wire.MAX_NAMES + 1))

    def test_joints_carry_position_velocity_effort_per_joint(self):
        body = bytes([0x80, 0x96, 0x98, 0, 0, 0, 0, 0]) + b"\x02" + F_1 + F_NEG_2_5 + F_0_25 + F_0_5 + F_2 + F_NEG_1
        self.assertEqual(wire.joints(10_000_000, [(1.0, -2.5, 0.25), (0.5, 2.0, -1.0)]), framed(b"J", body))

    def test_image_carries_camera_size_and_the_png(self):
        png = PNG_SIG + b"\xab\xcd"
        body = bytes([0x00, 0xC2, 0xEB, 0x0B, 0, 0, 0, 0]) + b"\x01" + b"\x02\x00\x00\x00" + b"\x01\x00\x00\x00" + png
        self.assertEqual(wire.image(200_000_000, 1, 2, 1, png), framed(b"I", body))

    def test_truth_carries_position_then_quaternion(self):
        body = bytes([0x00, 0xE1, 0xF5, 0x05, 0, 0, 0, 0]) + b"\x01" + F_0_5 + F_1 + F_2 + F_1 + F_0 + F_0 + F_0
        self.assertEqual(wire.truth(100_000_000, [(0.5, 1.0, 2.0, 1.0, 0.0, 0.0, 0.0)]), framed(b"T", body))

    def test_bye_names_the_closed_viewer(self):
        self.assertEqual(wire.bye(wire.BYE_VIEWER_CLOSED), b"\x02\x00\x00\x00B\x01")

    def test_frames_are_the_same_on_every_call(self):
        self.assertEqual(wire.joints(7, [(0.1, 0.2, 0.3)]), wire.joints(7, [(0.1, 0.2, 0.3)]))


SETPOINTS = b"\x14\x00\x00\x00S\x02" + b"\x00" + F_0_5 + b"\x02" + F_NEG_1


class Setpoints(unittest.TestCase):
    def test_a_frame_gives_each_joint_and_position(self):
        self.assertEqual(wire.SetpointReader(3).feed(SETPOINTS), [[(0, 0.5), (2, -1.0)]])

    def test_a_frame_split_across_reads_is_reassembled(self):
        r = wire.SetpointReader(3)
        self.assertEqual(r.feed(SETPOINTS[:3]), [])
        self.assertEqual(r.feed(SETPOINTS[3:11]), [])
        self.assertEqual(r.feed(SETPOINTS[11:] + b"\x02\x00\x00\x00S\x00"), [[(0, 0.5), (2, -1.0)], []])

    def test_an_unknown_kind_is_refused(self):
        with self.assertRaises(wire.ProtocolError):
            wire.SetpointReader(3).feed(b"\x02\x00\x00\x00X\x00")

    def test_a_zero_or_huge_length_is_refused(self):
        with self.assertRaises(wire.ProtocolError):
            wire.SetpointReader(3).feed(b"\x00\x00\x00\x00")
        with self.assertRaises(wire.ProtocolError):
            wire.SetpointReader(3).feed((wire.MAX_FRAME_LEN + 1).to_bytes(4, "little"))

    def test_a_body_that_disagrees_with_its_count_is_refused(self):
        with self.assertRaises(wire.ProtocolError):
            wire.SetpointReader(3).feed(b"\x0b\x00\x00\x00S\x02" + b"\x00" + F_0_5)
        with self.assertRaises(wire.ProtocolError):
            wire.SetpointReader(3).feed(b"\x01\x00\x00\x00S")

    def test_a_joint_index_past_the_world_is_refused(self):
        with self.assertRaises(wire.ProtocolError):
            wire.SetpointReader(2).feed(SETPOINTS)


IEND = b"\x00\x00\x00\x00IEND\xaeB`\x82"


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
        self.assertEqual(png[-12:], IEND)
        (_, idat, _) = chunks(png)[1]
        self.assertEqual(zlib.decompress(idat), b"\x00\xff\x00\x00")

    def test_rows_each_start_with_filter_type_zero(self):
        rgb = bytes(range(12))  # 2 x 2 pixels
        (_, idat, _) = chunks(wire.png_rgb(rgb, 2, 2))[1]
        self.assertEqual(zlib.decompress(idat), b"\x00" + rgb[:6] + b"\x00" + rgb[6:])

    def test_every_chunk_crc_covers_its_type_and_data(self):
        for kind, data, crc in chunks(wire.png_rgb(bytes(48), 4, 4, level=1)):
            self.assertEqual(crc, (zlib.crc32(kind + data) & 0xFFFFFFFF).to_bytes(4, "big"), kind)
        self.assertEqual([c[0] for c in chunks(wire.png_rgb(bytes(48), 4, 4))], [b"IHDR", b"IDAT", b"IEND"])

    def test_a_buffer_of_the_wrong_size_is_refused(self):
        with self.assertRaises(ValueError):
            wire.png_rgb(b"\x00\x00", 1, 1)

    def test_the_same_pixels_give_the_same_file(self):
        rgb = bytes(range(256)) * 3
        self.assertEqual(wire.png_rgb(rgb, 16, 16), wire.png_rgb(rgb, 16, 16))


if __name__ == "__main__":
    unittest.main()
