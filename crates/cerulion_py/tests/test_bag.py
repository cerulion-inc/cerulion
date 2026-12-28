import gc
import os
import struct
import subprocess
import sys
import threading
import warnings

import pytest

import cerulion
from cerulion.msgs.geometry_msgs import Vector3


VECTOR3_MSG = "float64 x\nfloat64 y\nfloat64 z\n"
HASH_A = 0x0BADC0DE0BADC0DE
HASH_B = 0x123456789ABCDEF0


def write_bag(fixture_bin, path):
    result = subprocess.run(
        [fixture_bin, "write-bag", "--path", os.fspath(path)],
        check=True,
        capture_output=True,
        text=True,
    )
    assert result.stdout == "WROTE 9\n"


def oracle_frame(schema_hash, sequence):
    payload = bytes((sequence * 7 + i) & 0xFF for i in range(8 + sequence % 5))
    total_size = cerulion.WIRE_HEADER_SIZE + len(payload)
    header = struct.pack(
        "<QIIIIQQ",
        schema_hash,
        total_size,
        0,
        0,
        sequence,
        2_000_000_000 + sequence * 10_000_000,
        0,
    )
    return header + payload


def vector3_schemas():
    schemas = cerulion.SchemaSet()
    schemas.add_rosmsg(VECTOR3_MSG, "geometry_msgs/Vector3")
    return schemas


def test_record_validates_wire_header():
    with pytest.raises(cerulion.BagError):
        cerulion.Record(b"\x00" * 39)

    invalid = struct.pack("<QIIIIQQ", 1, 96, 0, 0, 0, 0, 0) + bytes(8)
    with pytest.raises(cerulion.BagError, match="total_size=96"):
        cerulion.Record(invalid)

    payload = bytes(range(8))
    valid = struct.pack("<QIIIIQQ", 1, 48, 0, 0, 0, 0, 0x0001_0000_0000_0003) + payload
    record = cerulion.Record(valid)
    assert bytes(record.payload) == payload
    assert record.step_tag == 0x0001_0000_0000_0003


def test_bag_topics_and_records(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    schemas = vector3_schemas()
    vector_hash = schemas.schema_hash("geometry_msgs/Vector3")

    bag = cerulion.open_bag(path)
    assert bag.topics() == [
        cerulion.TopicInfo("/py_bag/a", "py_bag/A", HASH_A, 5),
        cerulion.TopicInfo("/py_bag/b", "py_bag/B", HASH_B, 3),
        cerulion.TopicInfo("/py_bag/vec", "geometry_msgs/Vector3", vector_hash, 1),
    ]
    with cerulion.open_bag(os.fsencode(path)) as bytes_bag:
        assert bytes_bag.topics() == bag.topics()
    expected = [
        ("/py_bag/a", 0, HASH_A),
        ("/py_bag/b", 0, HASH_B),
        ("/py_bag/a", 1, HASH_A),
        ("/py_bag/a", 2, HASH_A),
        ("/py_bag/b", 1, HASH_B),
        ("/py_bag/a", 3, HASH_A),
        ("/py_bag/b", 2, HASH_B),
        ("/py_bag/a", 4, HASH_A),
    ]
    records = list(bag.messages())
    assert len(records) == 9
    assert [topic for topic, _ in records[:8]] == [topic for topic, _, _ in expected]
    for (topic, record), (_, sequence, schema_hash) in zip(records[:8], expected):
        raw = oracle_frame(schema_hash, sequence)
        assert record.schema_hash == schema_hash
        assert record.sequence == sequence
        assert record.timestamp_ns == 2_000_000_000 + sequence * 10_000_000
        assert record.total_size == len(raw)
        assert record.raw == raw
        assert bytes(record.payload) == raw[cerulion.WIRE_HEADER_SIZE :]
        assert record.payload.readonly
    topic, record = records[8]
    assert topic == "/py_bag/vec"
    message = record.view("geometry_msgs/Vector3", schemas=schemas)
    assert (message.x, message.y, message.z) == (1.5, -2.0, 0.25)
    with pytest.raises(TypeError):
        record.view(schemas)
    with pytest.raises(TypeError):
        record.view(schema="geometry_msgs/Vector3")
    bag.close()
    assert isinstance(record.raw, bytes)
    with pytest.raises(cerulion.BagError):
        bag.topics()


def test_bag_filters_and_context_manager(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    with cerulion.open_bag(path) as bag:
        assert [record.sequence for _, record in bag.messages("/py_bag/b")] == [0, 1, 2]
        assert len(list(bag.messages(["/py_bag/a", "/py_bag/b"]))) == 8
        # A repeated name selects its topic once; it is not an unknown topic.
        assert len(list(bag.messages(["/py_bag/a", "/py_bag/a"]))) == 5
        with pytest.raises(ValueError, match="unknown topic"):
            list(bag.messages("/py_bag/missing"))
    with pytest.raises(cerulion.BagError):
        bag.topics()


def test_bag_errors_and_determinism(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    second = tmp_path / "bag2.mcap"
    write_bag(fixture_bin, second)
    assert path.read_bytes() == second.read_bytes()
    bag = cerulion.open_bag(path)
    first = [(topic, record.raw) for topic, record in bag.messages()]
    second_pass = [(topic, record.raw) for topic, record in bag.messages()]
    assert first == second_pass

    with pytest.raises(cerulion.BagError):
        cerulion.open_bag(tmp_path / "missing.mcap")
    invalid = tmp_path / "invalid.mcap"
    invalid.write_bytes(b"not an mcap bag")
    with pytest.raises(cerulion.BagError):
        cerulion.open_bag(invalid)
    truncated = tmp_path / "truncated.mcap"
    truncated.write_bytes(path.read_bytes()[:-64])
    with pytest.raises(cerulion.BagError):
        cerulion.open_bag(truncated)


def test_messages_iterators_stream_independently(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    with cerulion.open_bag(path) as bag:
        every = bag.messages()
        only_b = bag.messages("/py_bag/b")
        # Each iterator keeps its own place in the bag: advancing one does not
        # move the other, and a filtered walk skips the frames between its hits.
        assert next(every)[0] == "/py_bag/a"
        assert next(only_b)[1].sequence == 0
        assert next(every)[0] == "/py_bag/b"
        assert [record.sequence for _, record in only_b] == [1, 2]
        assert [topic for topic, _ in every] == [
            "/py_bag/a",
            "/py_bag/a",
            "/py_bag/b",
            "/py_bag/a",
            "/py_bag/b",
            "/py_bag/a",
            "/py_bag/vec",
        ]
        assert next(every, None) is None
        assert next(only_b, None) is None


@pytest.mark.skipif(sys.platform == "darwin", reason="APFS rejects non-UTF-8 names")
def test_open_bag_accepts_a_non_utf8_bytes_path(fixture_bin, tmp_path):
    written = tmp_path / "bag.mcap"
    write_bag(fixture_bin, written)
    path = os.fsencode(tmp_path) + b"/bag-\xff.mcap"
    os.rename(written, path)
    with cerulion.open_bag(path) as bag:
        assert [topic.count for topic in bag.topics()] == [5, 3, 1]


def test_open_bag_rejects_an_out_of_range_summary_offset(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    data = bytearray(path.read_bytes())
    # Footer record: opcode, u64 length, summary_start, summary_offset_start,
    # summary_crc, then the closing magic. Point summary_start past the file;
    # the footer still parses, so only a value check can refuse the bag.
    summary_start = len(data) - 8 - 4 - 8 - 8
    assert data[summary_start - 9] == 0x02
    data[summary_start : summary_start + 8] = struct.pack("<Q", len(data) * 4)
    corrupted = tmp_path / "bad-footer.mcap"
    corrupted.write_bytes(bytes(data))
    with pytest.raises(cerulion.BagError, match="summary_start"):
        cerulion.open_bag(corrupted)


def test_open_bag_rejects_a_corrupted_chunk_body(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    data = bytearray(path.read_bytes())
    frame = oracle_frame(HASH_A, 0)
    offset = data.find(frame)
    assert offset > 0
    data[offset + len(frame) - 1] ^= 0xFF
    corrupted = tmp_path / "corrupted.mcap"
    corrupted.write_bytes(bytes(data))
    with pytest.raises(cerulion.BagError, match="(?i)crc"):
        cerulion.open_bag(corrupted)


def test_close_invalidates_pending_iterators_but_not_yielded_records(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    bag = cerulion.open_bag(path)
    records = bag.messages("/py_bag/a")
    native = bag._native.messages(None)
    topic, first = next(records)
    bag.close()
    with pytest.raises(cerulion.BagError, match="bag is closed"):
        next(native)
    with pytest.raises(StopIteration):
        next(native)
    # A drained PUBLIC iterator reports closure too: `messages()` is not a
    # generator (a finished generator would keep raising StopIteration on its
    # own and never reach the native closed-bag check).
    exhausted = cerulion.open_bag(path)
    empty = exhausted.messages()
    assert len(list(empty)) == 9
    exhausted.close()
    with pytest.raises(cerulion.BagError, match="bag is closed"):
        next(empty)
    with pytest.raises(StopIteration):
        next(empty)
    with pytest.raises(cerulion.BagError, match="bag is closed"):
        next(records)
    with pytest.raises(StopIteration):
        next(records)
    assert (topic, first.raw) == ("/py_bag/a", oracle_frame(HASH_A, 0))


FIXTURE_TOPICS = [
    ("/py_bag/a", "py_bag/A", HASH_A, 0),
    ("/py_bag/b", "py_bag/B", HASH_B, 0),
    ("/py_bag/vec", Vector3),
]
LOG_A = [2_000_000_000 + sequence * 10_000_000 for sequence in range(5)]
LOG_B = [2_000_000_000 + sequence * 10_000_000 for sequence in range(3)]


def message_fields(path):
    """The MCAP `(channel_id, sequence, log_time, publish_time)` of every
    message whose frame sits verbatim in an uncompressed bag, by frame bytes."""
    data = path.read_bytes()

    def fields(frame):
        at = data.find(frame)
        assert at >= 22, "frame not found in the bag bytes"
        return struct.unpack_from("<HIQQ", data, at - 22)

    return fields


def small_frame(sequence, timestamp_ns, schema_hash=HASH_A, body=b"01234567"):
    total_size = cerulion.WIRE_HEADER_SIZE + len(body)
    header = struct.pack("<QIIIIQQ", schema_hash, total_size, 0, 0, sequence, timestamp_ns, 0)
    return header + body


def test_record_log_time_defaults_to_the_wire_timestamp():
    raw = oracle_frame(HASH_A, 2)
    timestamp = 2_000_000_000 + 2 * 10_000_000
    assert cerulion.Record(raw).log_time_ns == timestamp
    assert cerulion.Record(raw, log_time_ns=None).log_time_ns == timestamp
    assert cerulion.Record(raw, 5).log_time_ns == 5
    assert cerulion.Record(raw, log_time_ns=0).log_time_ns == 0
    assert cerulion.Record(raw, (1 << 64) - 1).log_time_ns == (1 << 64) - 1
    with pytest.raises(ValueError, match="log_time_ns"):
        cerulion.Record(raw, -1)
    with pytest.raises(ValueError, match="log_time_ns"):
        cerulion.Record(raw, 1 << 64)
    with pytest.raises(TypeError, match="log_time_ns"):
        cerulion.Record(raw, True)
    with pytest.raises(TypeError, match="log_time_ns"):
        cerulion.Record(raw, 1.5)

    class Subclass(cerulion.Record):
        def __init__(self, raw, extra):
            super().__init__(raw)
            self.extra = extra

    assert Subclass(raw, 1).log_time_ns == timestamp


def test_bag_reports_completeness_and_the_recorded_log_time(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    with cerulion.open_bag(path) as bag:
        assert bag.completeness == "finalized"
        records = list(bag.messages())
        assert [record.log_time_ns for _, record in records] == [
            LOG_A[0], LOG_B[0], LOG_A[1], LOG_A[2], LOG_B[1], LOG_A[3], LOG_B[2], LOG_A[4],
            3_000_000_000,
        ]
        assert records[-1][1].timestamp_ns == 3_000_000_000
        assert bag.metadata() == []
        assert bag.attachments() == []
    assert bag.completeness == "finalized"
    with cerulion.open_bag(path, allow_unfinalized=True) as relaxed:
        assert relaxed.completeness == "finalized"
        assert [topic.count for topic in relaxed.topics()] == [5, 3, 1]
        assert relaxed.topics()[0].schema_name == "py_bag/A"


def test_messages_keep_the_records_inside_a_half_open_log_time_window(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    with cerulion.open_bag(path) as bag:

        def keys(**window):
            return [(topic, record.sequence) for topic, record in bag.messages(**window)]

        assert keys(start_ns=LOG_A[1], end_ns=LOG_A[3]) == [
            ("/py_bag/a", 1), ("/py_bag/a", 2), ("/py_bag/b", 1), ("/py_bag/b", 2),
        ]
        assert keys(start_ns=LOG_A[1] + 1, end_ns=LOG_A[3] - 1) == [
            ("/py_bag/a", 2), ("/py_bag/b", 2),
        ]
        assert keys(start_ns=LOG_A[2], end_ns=LOG_A[2]) == []
        assert keys(start_ns=LOG_A[2], end_ns=LOG_A[2] + 1) == [
            ("/py_bag/a", 2), ("/py_bag/b", 2),
        ]
        assert keys(start_ns=3_000_000_000) == [("/py_bag/vec", 0)]
        assert keys(end_ns=3_000_000_000) == keys()[:-1]
        assert keys(end_ns=LOG_A[0]) == []
        assert keys(end_ns=LOG_A[0] + 1) == [("/py_bag/a", 0), ("/py_bag/b", 0)]
        assert keys(start_ns=3_000_000_001) == []
        assert keys(start_ns=0, end_ns=(1 << 64) - 1) == keys()
        assert len(keys()) == 9
        both = [
            (topic, record.sequence)
            for topic, record in bag.messages(
                ["/py_bag/b", "/py_bag/vec"], start_ns=LOG_B[1], end_ns=3_000_000_001
            )
        ]
        assert both == [("/py_bag/b", 1), ("/py_bag/b", 2), ("/py_bag/vec", 0)]
        with pytest.raises(ValueError, match="unknown topic"):
            list(bag.messages("/py_bag/missing", start_ns=0))
        early = bag.messages(end_ns=LOG_A[1] + 1)
        late = bag.messages(start_ns=LOG_A[4])
        assert next(late)[1].sequence == 4
        assert [record.sequence for _, record in early] == [0, 0, 1, 1]
        assert len(list(bag.messages(end_ns=LOG_A[1] + 1))) == 4


def test_adjacent_windows_neither_repeat_nor_drop_a_boundary_record(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    with cerulion.open_bag(path) as bag:
        everything = [(topic, record.raw) for topic, record in bag.messages()]
        edges = [0, LOG_A[1], LOG_A[3], 3_000_000_000]
        pieces = []
        for start, end in zip(edges, edges[1:] + [None]):
            pieces.append([(t, r.raw) for t, r in bag.messages(start_ns=start, end_ns=end)])
        assert [len(piece) for piece in pieces] == [2, 4, 2, 1]
        assert sorted(sum(pieces, [])) == sorted(everything)
        assert len({raw for _, raw in sum(pieces, [])}) == len(everything)
        for edge in edges[1:]:
            before = {r.log_time_ns for _, r in bag.messages(end_ns=edge)}
            after = {r.log_time_ns for _, r in bag.messages(start_ns=edge)}
            assert before.isdisjoint(after) and max(before) < edge <= min(after)


def test_a_record_at_the_largest_log_time_is_readable_without_an_end(tmp_path):
    last = (1 << 64) - 1
    path = tmp_path / "last.mcap"
    with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)]) as writer:
        writer.write_message("/t", small_frame(0, 1), log_time_ns=5)
        writer.write_message("/t", small_frame(1, 2), log_time_ns=last)
    cut = tmp_path / "last-unfinalized.mcap"
    writer = cerulion.create_bag(cut, [("/t", "pkg/T", HASH_A, 0)])
    writer.write_message("/t", small_frame(0, 1), log_time_ns=5)
    writer.write_message("/t", small_frame(1, 2), log_time_ns=last)
    writer.flush()
    writer.abandon()
    for bag in (cerulion.open_bag(path), cerulion.open_bag(cut, allow_unfinalized=True)):
        with bag:
            assert [r.sequence for _, r in bag.messages()] == [0, 1]
            assert [r.sequence for _, r in bag.messages(start_ns=last)] == [1]
            assert [r.sequence for _, r in bag.messages(start_ns=6, end_ns=None)] == [1]
            assert [r.sequence for _, r in bag.messages(end_ns=last)] == [0]
            assert [r.sequence for _, r in bag.messages(start_ns=last, end_ns=last)] == []


def test_messages_window_arguments_are_validated(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    with cerulion.open_bag(path) as bag:
        with pytest.raises(ValueError, match="after end_ns"):
            bag.messages(start_ns=10, end_ns=9)
        with pytest.raises(ValueError, match="start_ns"):
            bag.messages(start_ns=-1)
        with pytest.raises(ValueError, match="end_ns"):
            bag.messages(end_ns=1 << 64)
        with pytest.raises(TypeError, match="start_ns"):
            bag.messages(start_ns=1.5)
        with pytest.raises(TypeError, match="end_ns"):
            bag.messages(end_ns="9")
        with pytest.raises(TypeError, match="start_ns"):
            bag.messages(start_ns=True)
        with pytest.raises(TypeError):
            bag.messages(None, 1, 2)
        assert len(list(bag.messages(start_ns=5, end_ns=5))) == 0
        with pytest.raises(ValueError):
            bag._native.messages(None, 10, 9)


def test_window_selects_by_log_time_not_file_order(tmp_path):
    path = tmp_path / "unordered.mcap"
    with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)]) as writer:
        for sequence, log_time in enumerate([500, 100, 300, 200]):
            writer.write_message(
                "/t", small_frame(sequence, 9), log_time_ns=log_time
            )
    with cerulion.open_bag(path) as bag:
        assert [r.log_time_ns for _, r in bag.messages()] == [500, 100, 300, 200]
        assert [r.sequence for _, r in bag.messages(start_ns=150, end_ns=350)] == [2, 3]
        assert [r.sequence for _, r in bag.messages(start_ns=100, end_ns=101)] == [1]
        assert [r.sequence for _, r in bag.messages(start_ns=100, end_ns=100)] == []


def test_bag_metadata_and_attachments_round_trip(tmp_path):
    path = tmp_path / "meta.mcap"
    with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)]) as writer:
        writer.write_metadata("run", {"robot": "r2", "build": "7"})
        writer.write_message("/t", small_frame(0, 5))
        writer.write_attachment("graph.yaml", "text/yaml", b"nodes: []\n")
        writer.write_attachment("blob", "application/octet-stream", bytearray(b"\x00\x01"),
                                log_time_ns=7, create_time_ns=8)
        writer.write_metadata("empty", {})
    with cerulion.open_bag(path) as bag:
        assert bag.metadata() == [("run", {"build": "7", "robot": "r2"}), ("empty", {})]
        assert list(bag.metadata()[0][1]) == ["build", "robot"]
        assert bag.attachments() == [
            ("graph.yaml", "text/yaml", b"nodes: []\n"),
            ("blob", "application/octet-stream", b"\x00\x01"),
        ]
        assert all(isinstance(data, bytes) for _, _, data in bag.attachments())
        assert len(list(bag.messages())) == 1
    with pytest.raises(cerulion.BagError, match="closed"):
        bag.metadata()
    with pytest.raises(cerulion.BagError, match="closed"):
        bag.attachments()
    with pytest.raises(cerulion.BagError, match="closed"):
        bag.messages()


def without_optional_summary_indexes(data):
    summary_start_at = len(data) - 8 - 4 - 8 - 8
    (summary_start,) = struct.unpack_from("<Q", data, summary_start_at)
    footer_start = summary_start_at - 9
    kept = []
    at = summary_start
    while at < footer_start:
        opcode, length = struct.unpack_from("<BQ", data, at)
        if opcode not in (0x0A, 0x0D, 0x0E):
            kept.append(data[at : at + 9 + length])
        at += 9 + length
    assert at == footer_start
    footer = struct.pack("<BQQQI", 0x02, 20, summary_start, 0, 0)
    return data[:summary_start] + b"".join(kept) + footer + data[-8:]


def test_metadata_and_attachments_are_read_from_a_bag_without_summary_indexes(tmp_path):
    path = tmp_path / "indexed.mcap"
    with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)]) as writer:
        writer.write_metadata("run", {"robot": "r2"})
        writer.write_message("/t", small_frame(0, 5))
        writer.write_attachment("graph.yaml", "text/yaml", b"nodes: []\n")
    stripped = tmp_path / "stripped.mcap"
    stripped.write_bytes(without_optional_summary_indexes(path.read_bytes()))
    assert stripped.stat().st_size < path.stat().st_size
    with cerulion.open_bag(stripped) as bag:
        assert bag.completeness == "finalized"
        assert bag.metadata() == [("run", {"robot": "r2"})]
        assert bag.attachments() == [("graph.yaml", "text/yaml", b"nodes: []\n")]
        assert [t.count for t in bag.topics()] == [1]
        assert len(list(bag.messages())) == 1


def test_create_bag_copy_is_byte_identical_to_the_recorder(fixture_bin, tmp_path):
    original = tmp_path / "bag.mcap"
    write_bag(fixture_bin, original)
    copy = tmp_path / "copy.mcap"
    with cerulion.open_bag(original) as bag, cerulion.create_bag(copy, FIXTURE_TOPICS) as writer:
        for topic, record in bag.messages():
            writer.write_message(topic, record)
    assert copy.read_bytes() == original.read_bytes()
    assert writer.closed

    again = tmp_path / "again.mcap"
    vector_hash = vector3_schemas().schema_hash("geometry_msgs/Vector3")
    explicit = [
        ("/py_bag/a", "py_bag/A", HASH_A, 0),
        ("/py_bag/b", "py_bag/B", HASH_B, 0),
        ("/py_bag/vec", "geometry_msgs/Vector3", vector_hash, 24),
    ]
    with cerulion.open_bag(original) as bag, cerulion.create_bag(again, explicit) as writer:
        for topic, record in bag.messages():
            writer.write_message(
                topic, record.raw, sequence=record.sequence,
                log_time_ns=record.log_time_ns, publish_time_ns=record.timestamp_ns,
            )
    assert again.read_bytes() == original.read_bytes()


def test_write_message_defaults_come_from_the_frame_and_never_a_clock(tmp_path):
    path = tmp_path / "defaults.mcap"
    frames = [small_frame(7, 1_000, body=bytes([i]) * 8) for i in range(4)]
    with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)]) as writer:
        writer.write_message("/t", frames[0])
        writer.write_message("/t", frames[1], publish_time_ns=4_000)
        writer.write_message("/t", frames[2], sequence=99, log_time_ns=5_000)
        writer.write_message(
            "/t", cerulion.Record(frames[3], 6_000), sequence=3, publish_time_ns=7_000
        )
    fields = message_fields(path)
    channel = fields(frames[0])[0]
    assert fields(frames[0]) == (channel, 7, 1_000, 1_000)
    assert fields(frames[1]) == (channel, 7, 4_000, 4_000)
    assert fields(frames[2]) == (channel, 99, 5_000, 1_000)
    assert fields(frames[3]) == (channel, 3, 6_000, 7_000)
    again = tmp_path / "again.mcap"
    with cerulion.create_bag(again, [("/t", "pkg/T", HASH_A, 0)]) as writer:
        writer.write_message("/t", frames[0])
        writer.write_message("/t", frames[1], publish_time_ns=4_000)
        writer.write_message("/t", frames[2], sequence=99, log_time_ns=5_000)
        writer.write_message(
            "/t", cerulion.Record(frames[3], 6_000), sequence=3, publish_time_ns=7_000
        )
    assert again.read_bytes() == path.read_bytes()


def test_write_message_accepts_a_received_frame(session, tmp_path):
    topic = f"/cerulion_py/bagwrite/{os.getpid()}"
    sub = session.subscriber(topic, depth=2)
    pub = session.publisher(topic, HASH_A, max_payload_len=64)
    pub.publish(b"frame-body", timestamp_ns=1234)
    frame = sub.receive(5000)
    assert frame is not None
    path = tmp_path / "frame.mcap"
    with cerulion.create_bag(path, [(topic, "pkg/T", HASH_A, 0)]) as writer:
        writer.write_message(topic, frame)
        writer.write_message(topic, frame.raw)
        writer.write_message(topic, bytearray(frame.raw))
    expected = bytes(frame.raw)
    sequence, timestamp = frame.sequence, frame.timestamp_ns
    frame.release()
    with cerulion.open_bag(path) as bag:
        records = [record for _, record in bag.messages()]
    assert [record.raw for record in records] == [expected] * 3
    assert all(record.sequence == sequence for record in records)
    assert all(record.timestamp_ns == record.log_time_ns == timestamp == 1234 for record in records)


def test_write_message_validates_the_frame_and_the_topic(tmp_path):
    path = tmp_path / "bad.mcap"
    writer = cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)])
    good = small_frame(0, 1)
    with pytest.raises(cerulion.BagError, match="shorter than the 40-byte"):
        writer.write_message("/t", good[:39])
    with pytest.raises(cerulion.BagError, match="total_size"):
        writer.write_message("/t", good + b"\x00")
    with pytest.raises(cerulion.BagError, match="total_size"):
        writer.write_message("/t", good[:-1])
    with pytest.raises(cerulion.BagError, match="not registered"):
        writer.write_message("/unregistered", good)
    with pytest.raises(TypeError, match="frame"):
        writer.write_message("/t", "text")
    with pytest.raises(TypeError, match="frame"):
        writer.write_message("/t", 12)
    with pytest.raises(TypeError, match="single-byte"):
        writer.write_message("/t", memoryview(good).cast("B").cast("H"))
    with pytest.raises(TypeError, match="log_time_ns"):
        writer.write_message("/t", good, log_time_ns=1.5)
    with pytest.raises(ValueError, match="publish_time_ns"):
        writer.write_message("/t", good, publish_time_ns=-1)
    with pytest.raises(OverflowError):
        writer.write_message("/t", good, sequence=1 << 32)
    writer.write_message("/t", good)
    writer.finalize()
    with cerulion.open_bag(path) as bag:
        assert len(list(bag.messages())) == 1


def write_two_frames(path, before_writes=None):
    writer = cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)])
    writer.register_topic("/late", "pkg/Late", HASH_B, 0)
    if before_writes is not None:
        before_writes(writer)
    writer.write_message("/t", small_frame(0, 1, HASH_A))
    writer.write_message("/late", small_frame(1, 2, HASH_B))
    writer.finalize()


def test_write_message_refuses_a_frame_whose_schema_hash_is_not_the_topics(tmp_path):
    def refuse(writer):
        with pytest.raises(cerulion.BagError, match="schema_hash") as refused:
            writer.write_message("/t", small_frame(0, 1, HASH_B))
        message = str(refused.value)
        assert f"0x{HASH_B:016x}" in message and f"0x{HASH_A:016x}" in message
        with pytest.raises(cerulion.BagError, match="schema_hash"):
            writer.write_message("/late", small_frame(0, 1, HASH_A))
        with pytest.raises(cerulion.BagError, match="schema_hash"):
            writer.write_message("/t", small_frame(0, 1, 0))

    write_two_frames(tmp_path / "refused.mcap", refuse)
    write_two_frames(tmp_path / "reference.mcap")
    assert (tmp_path / "refused.mcap").read_bytes() == (tmp_path / "reference.mcap").read_bytes()


def test_write_message_refuses_the_reserved_channels(tmp_path):
    def refuse(writer):
        for topic in (
            "__cerulion/nondeterminism",
            "__cerulion/scheduler_trace",
            "__cerulion/state",
            "__cerulion/not_a_channel",
        ):
            for schema_hash in (0, HASH_A):
                with pytest.raises(cerulion.BagError, match="reserved"):
                    writer.write_message(topic, small_frame(0, 1, schema_hash))
        with pytest.raises(cerulion.BagError, match="__cerulion/"):
            writer.register_topic("__cerulion/nondeterminism", "pkg/T", HASH_A, 0)
        with pytest.raises(cerulion.BagError, match="reserved"):
            writer.write_message("__cerulion/nondeterminism", small_frame(0, 1, HASH_A))

    write_two_frames(tmp_path / "refused.mcap", refuse)
    write_two_frames(tmp_path / "reference.mcap")
    assert (tmp_path / "refused.mcap").read_bytes() == (tmp_path / "reference.mcap").read_bytes()
    with cerulion.open_bag(tmp_path / "refused.mcap") as bag:
        assert [topic for topic, _ in bag.messages()] == ["/t", "/late"]


def test_writer_lifecycle_and_closed_state(tmp_path):
    path = tmp_path / "life.mcap"
    writer = cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)])
    assert not writer.closed
    late = writer.register_topic("/late", "pkg/Late", HASH_B, 0)
    later = writer.register_topic("/later", "pkg/Late", HASH_B, 8)
    assert isinstance(late, int) and late != later
    with pytest.raises(cerulion.BagError):
        writer.register_topic("/late", "pkg/Late", HASH_B, 0)
    with pytest.raises(cerulion.BagError, match="__cerulion/"):
        writer.register_topic("__cerulion/mine", "pkg/Late", HASH_B, 0)
    writer.write_message("/late", small_frame(0, 1, HASH_B))
    writer.flush()
    writer.finalize()
    assert writer.closed
    for call in (
        lambda: writer.finalize(),
        lambda: writer.flush(),
        lambda: writer.write_message("/t", small_frame(0, 1)),
        lambda: writer.write_metadata("m", {}),
        lambda: writer.write_attachment("a", "text/plain", b""),
        lambda: writer.register_topic("/x", "pkg/X", 1, 0),
    ):
        with pytest.raises(cerulion.BagError, match="finalized or abandoned"):
            call()
    writer.abandon()
    with cerulion.open_bag(path) as bag:
        assert bag.completeness == "finalized"
        assert {t.name: t.count for t in bag.topics()} == {"/t": 0, "/late": 1, "/later": 0}


def test_writer_context_manager_finalizes_or_abandons(tmp_path):
    ok = tmp_path / "ok.mcap"
    with cerulion.create_bag(ok, [("/t", "pkg/T", HASH_A, 0)]) as writer:
        writer.write_message("/t", small_frame(0, 1))
    assert writer.closed
    with cerulion.open_bag(ok) as bag:
        assert bag.completeness == "finalized"

    early = tmp_path / "early.mcap"
    with cerulion.create_bag(early, [("/t", "pkg/T", HASH_A, 0)]) as writer:
        writer.write_message("/t", small_frame(0, 1))
        writer.finalize()
    assert early.read_bytes() == ok.read_bytes(), "an already finalized writer is left alone"

    crashed = tmp_path / "crashed.mcap"
    with pytest.raises(RuntimeError, match="boom"):
        with cerulion.create_bag(crashed, [("/t", "pkg/T", HASH_A, 0)]) as writer:
            writer.write_message("/t", small_frame(0, 1))
            writer.flush()
            writer.write_message("/t", small_frame(1, 2))
            raise RuntimeError("boom")
    assert writer.closed
    with pytest.raises(cerulion.BagError, match="not finalized"):
        cerulion.open_bag(crashed)
    with cerulion.open_bag(crashed, allow_unfinalized=True) as bag:
        assert bag.completeness == "truncated_at_chunk_boundary"
        assert [r.sequence for _, r in bag.messages()] == [0], "only the flushed chunk survives"


def recovered_bag(tmp_path, flushed=3):
    path = tmp_path / "recovered.mcap"
    writer = cerulion.create_bag(
        path, [("/a", "pkg/A", HASH_A, 0), ("/b", "pkg/B", HASH_B, 0)]
    )
    for sequence in range(flushed):
        topic, schema_hash = ("/a", HASH_A) if sequence % 2 == 0 else ("/b", HASH_B)
        writer.write_message(
            topic, small_frame(sequence, 100 + sequence, schema_hash), log_time_ns=1_000 - sequence
        )
        writer.flush()
    writer.abandon()
    return path


def test_open_bag_allow_unfinalized_reads_a_bag_cut_at_a_chunk_boundary(tmp_path):
    path = recovered_bag(tmp_path)
    with pytest.raises(cerulion.BagError, match="not finalized"):
        cerulion.open_bag(path)
    with pytest.raises(cerulion.BagError, match="not finalized"):
        cerulion.open_bag(path, allow_unfinalized=False)
    with cerulion.open_bag(path, allow_unfinalized=True) as bag:
        assert bag.completeness == "truncated_at_chunk_boundary"
        assert bag.topics() == [
            cerulion.TopicInfo("/a", "", HASH_A, 2),
            cerulion.TopicInfo("/b", "", HASH_B, 1),
        ]
        records = list(bag.messages())
        assert [(topic, r.sequence, r.log_time_ns) for topic, r in records] == [
            ("/a", 0, 1_000), ("/b", 1, 999), ("/a", 2, 998),
        ]
        assert [r.raw for _, r in records] == [
            small_frame(0, 100, HASH_A), small_frame(1, 101, HASH_B), small_frame(2, 102, HASH_A),
        ]
        assert [r.sequence for _, r in bag.messages("/a")] == [0, 2]
        assert [r.sequence for _, r in bag.messages(["/b", "/a"])] == [0, 1, 2]
        assert [r.sequence for _, r in bag.messages(start_ns=999, end_ns=1_000)] == [1]
        assert [r.sequence for _, r in bag.messages(start_ns=999, end_ns=999)] == []
        assert [r.sequence for _, r in bag.messages("/a", start_ns=999)] == [0]
        assert [r.sequence for _, r in bag.messages("/a", end_ns=999)] == [2]
        with pytest.raises(ValueError, match="unknown topic"):
            bag.messages("/missing")
        with pytest.raises(ValueError, match="unknown topic"):
            bag.messages("__cerulion/scheduler_trace")
        assert [(t, r.raw) for t, r in bag.messages()] == [(t, r.raw) for t, r in records]
        first = bag.messages()
        second = bag.messages("/b")
        assert next(first)[0] == "/a"
        assert next(second)[0] == "/b"
        assert next(first)[0] == "/b"
        with pytest.raises(cerulion.BagError, match="no summary"):
            bag.metadata()
        with pytest.raises(cerulion.BagError, match="no summary"):
            bag.attachments()
    assert bag.completeness == "truncated_at_chunk_boundary"
    with pytest.raises(cerulion.BagError, match="closed"):
        bag.topics()
    with pytest.raises(cerulion.BagError, match="bag is closed"):
        next(first)
    with pytest.raises(StopIteration):
        next(first)
    with pytest.raises(cerulion.BagError, match="bag is closed"):
        next(second)
    with pytest.raises(cerulion.BagError, match="closed"):
        bag.messages()


def test_open_bag_allow_unfinalized_reads_a_torn_tail(tmp_path):
    path = recovered_bag(tmp_path, flushed=4)
    data = path.read_bytes()
    last = small_frame(3, 103, HASH_B)
    cut = data.find(last) + 12
    assert cut > 12
    torn = tmp_path / "torn.mcap"
    torn.write_bytes(data[:cut])
    with pytest.raises(cerulion.BagError):
        cerulion.open_bag(torn)
    with pytest.raises(cerulion.BagError):
        cerulion.open_bag(torn, allow_unfinalized=False)
    with cerulion.open_bag(torn, allow_unfinalized=True) as bag:
        assert bag.completeness == "torn_tail"
        assert [(t, r.sequence) for t, r in bag.messages()] == [
            ("/a", 0), ("/b", 1), ("/a", 2),
        ]
        assert [t.count for t in bag.topics()] == [2, 1]

    corrupted = bytearray(data)
    corrupted[data.find(last) + len(last) - 1] ^= 0xFF
    broken = tmp_path / "corrupt.mcap"
    broken.write_bytes(bytes(corrupted))
    with pytest.raises(cerulion.BagError, match="(?i)crc"):
        cerulion.open_bag(broken)
    with cerulion.open_bag(broken, allow_unfinalized=True) as bag:
        assert bag.completeness == "torn_tail"
        assert [r.sequence for _, r in bag.messages()] == [0, 1, 2]


def test_open_bag_allow_unfinalized_refuses_an_unsupported_wire_header_version(tmp_path):
    data = bytearray(recovered_bag(tmp_path).read_bytes())
    descriptor = struct.pack("<QIH", HASH_A, 0, cerulion.WIRE_HEADER_VERSION)
    assert data.count(descriptor) == 1
    version_at = data.find(descriptor) + 12
    data[version_at : version_at + 2] = struct.pack("<H", 9)
    unsupported = tmp_path / "unsupported.mcap"
    unsupported.write_bytes(bytes(data))
    with pytest.raises(cerulion.BagError, match="wire header version 9"):
        cerulion.open_bag(unsupported, allow_unfinalized=True)
    with pytest.raises(cerulion.BagError, match="not finalized"):
        cerulion.open_bag(unsupported)


def test_open_bag_allow_unfinalized_still_refuses_what_is_not_a_bag(tmp_path):
    empty = tmp_path / "empty.mcap"
    empty.write_bytes(b"")
    garbage = tmp_path / "garbage.mcap"
    garbage.write_bytes(b"not an mcap bag at all")
    for path in (empty, garbage, tmp_path / "missing.mcap"):
        with pytest.raises(cerulion.BagError):
            cerulion.open_bag(path, allow_unfinalized=True)
    magic_only = tmp_path / "magic.mcap"
    magic_only.write_bytes(recovered_bag(tmp_path).read_bytes()[:8])
    with cerulion.open_bag(magic_only, allow_unfinalized=True) as bag:
        assert bag.completeness == "truncated_at_chunk_boundary"
        assert bag.topics() == []
        assert list(bag.messages()) == []
        with pytest.raises(ValueError, match="unknown topic"):
            bag.messages("/a")
    with pytest.raises(TypeError):
        cerulion.open_bag(magic_only, True)


def test_create_bag_accepts_every_topic_form(tmp_path):
    vector_hash = cerulion.SchemaSet.builtins().schema_hash("geometry_msgs/Vector3")
    path = tmp_path / "forms.mcap"
    info = cerulion.TopicInfo("/from_info", "pkg/Info", HASH_B, 99)
    topics = [
        ("/four", "pkg/Four", HASH_A, 8),
        ("/three", "pkg/Three", HASH_A),
        ("/class", Vector3),
        info,
        {"topic": "/dict_class", "schema": Vector3},
        {"name": "/dict_name", "schema_name": "pkg/Dict", "schema_hash": HASH_B, "wire_fixed_size": 4},
    ]
    with cerulion.create_bag(path, topics):
        pass
    with cerulion.open_bag(path) as bag:
        assert [t.count for t in bag.topics()] == [0] * 6
    with cerulion.create_bag(path, topics, overwrite=True) as writer:
        writer.write_message("/class", small_frame(0, 1, vector_hash))
        writer.write_message("/dict_class", small_frame(0, 1, vector_hash))
        writer.write_message("/from_info", small_frame(0, 1, HASH_B))
        writer.write_message("/three", small_frame(0, 1, HASH_A))
        writer.write_message("/four", small_frame(0, 1, HASH_A))
        writer.write_message("/dict_name", small_frame(0, 1, HASH_B))
    with cerulion.open_bag(path) as bag:
        assert {t.name: (t.schema_name, t.schema_hash) for t in bag.topics()} == {
            "/four": ("pkg/Four", HASH_A),
            "/three": ("pkg/Three", HASH_A),
            "/class": ("geometry_msgs/Vector3", vector_hash),
            "/from_info": ("pkg/Info", HASH_B),
            "/dict_class": ("geometry_msgs/Vector3", vector_hash),
            "/dict_name": ("pkg/Dict", HASH_B),
        }
    schemas = vector3_schemas()
    with cerulion.create_bag(tmp_path / "late.mcap") as writer:
        assert isinstance(writer.register_topic("/v", Vector3), int)
        assert isinstance(writer.register_topic("/w", "pkg/W", HASH_A), int)
        assert isinstance(writer.register_topic("/x", "pkg/X", HASH_A, 16), int)
        writer.write_message("/v", small_frame(0, 1, schemas.schema_hash("geometry_msgs/Vector3")))
    class_bag = tmp_path / "class.mcap"
    with cerulion.create_bag(class_bag, [("/v", Vector3)]):
        pass
    explicit = tmp_path / "explicit.mcap"
    with cerulion.create_bag(explicit, [("/v", "geometry_msgs/Vector3", vector_hash, 24)]):
        pass
    assert class_bag.read_bytes() == explicit.read_bytes()


def test_create_bag_rejects_bad_topics_and_options(tmp_path):
    path = tmp_path / "rejects.mcap"
    for topics, error in [
        ("/not-a-list", TypeError),
        ({"topic": "/t"}, TypeError),
        ([("/only",)], TypeError),
        ([("/t", "pkg/T", HASH_A, 0, 1)], TypeError),
        ([("/t", "pkg/T")], TypeError),
        ([("/t", Vector3, HASH_A)], TypeError),
        ([("/t", Vector3, None, 24)], TypeError),
        ([("/t", 5, HASH_A)], TypeError),
        ([(5, "pkg/T", HASH_A)], TypeError),
        ([("/t", "pkg/T", True)], TypeError),
        ([("/t", "pkg/T", "hash")], TypeError),
        ([{"topic": "/t", "schema_name": "pkg/T", "schema_hash": HASH_A, "extra": 1}], TypeError),
        ([{"schema_name": "pkg/T", "schema_hash": HASH_A}], TypeError),
        ([42], TypeError),
        ([("/t", "pkg/T", HASH_A, 0), ("/t", "pkg/T", HASH_A, 0)], cerulion.BagError),
        ([("__cerulion/own", "pkg/T", HASH_A, 0)], cerulion.BagError),
        ([("/t", "pkg/T", 1 << 64, 0)], OverflowError),
        ([("/t", "pkg/T", HASH_A, 1 << 32)], OverflowError),
    ]:
        with pytest.raises(error):
            cerulion.create_bag(path, topics)
        assert not path.exists(), "a refused topic list leaves no file behind"
    ok = [("/t", "pkg/T", HASH_A, 0)]
    for kwargs, error in [
        ({"chunk_max_bytes": 0}, ValueError),
        ({"chunk_max_bytes": -5}, ValueError),
        ({"chunk_max_bytes": 1.5}, TypeError),
        ({"chunk_max_bytes": True}, TypeError),
        ({"compression": "gzip"}, ValueError),
        ({"compression": ("zstd",)}, TypeError),
        ({"compression": (None, 3)}, ValueError),
        ({"compression": ("zstd", "high")}, TypeError),
    ]:
        with pytest.raises(error):
            cerulion.create_bag(path, ok, **kwargs)
    with pytest.raises(TypeError):
        cerulion.create_bag(path, ok, 4096)
    with pytest.raises(cerulion.BagError):
        cerulion.create_bag(tmp_path / "no" / "such" / "dir" / "x.mcap", ok)


def test_create_bag_chunking_and_compression_round_trip(tmp_path):
    frames = [small_frame(i, 10 + i, body=bytes([i]) * 200) for i in range(20)]
    sizes = {}
    for label, kwargs in {
        "plain": {},
        "tiny-chunks": {"chunk_max_bytes": 64},
        "none": {"compression": "none"},
        "zstd": {"compression": "zstd"},
        "zstd-level": {"compression": ("zstd", 9)},
        "zstd-chunks": {"compression": "zstd", "chunk_max_bytes": 512},
    }.items():
        path = tmp_path / f"{label}.mcap"
        with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)], **kwargs) as writer:
            for frame in frames:
                writer.write_message("/t", frame)
        sizes[label] = path.stat().st_size
        with cerulion.open_bag(path) as bag:
            assert bag.completeness == "finalized", label
            assert [r.raw for _, r in bag.messages()] == frames, label
            assert [r.sequence for _, r in bag.messages(start_ns=15, end_ns=18)] == [5, 6, 7], label
            assert bag.topics()[0].count == 20
        with cerulion.open_bag(path, allow_unfinalized=True) as bag:
            assert bag.completeness == "finalized"
    assert sizes["plain"] == sizes["none"]
    assert sizes["zstd"] < sizes["plain"] // 2
    assert sizes["tiny-chunks"] > sizes["plain"]
    assert (tmp_path / "plain.mcap").read_bytes() == (tmp_path / "none.mcap").read_bytes()


def test_abandoned_compressed_bag_recovers_its_flushed_chunks(tmp_path):
    path = tmp_path / "zstd-abandoned.mcap"
    writer = cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)], compression="zstd")
    for sequence in range(3):
        writer.write_message("/t", small_frame(sequence, sequence))
        writer.flush()
    writer.write_message("/t", small_frame(3, 3))
    writer.abandon()
    with cerulion.open_bag(path, allow_unfinalized=True) as bag:
        assert bag.completeness == "truncated_at_chunk_boundary"
        assert [r.sequence for _, r in bag.messages()] == [0, 1, 2]


def test_writer_is_deterministic_and_reads_no_clock(tmp_path):
    def write(name):
        path = tmp_path / name
        with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)]) as writer:
            writer.write_metadata("m", {"k": "v"})
            writer.write_message("/t", small_frame(0, 1))
            writer.write_attachment("a", "text/plain", b"x")
        return path.read_bytes()

    assert write("one.mcap") == write("two.mcap")


def test_create_bag_refuses_existing_path_and_overwrites_atomically(fixture_bin, tmp_path):
    source = tmp_path / "recording.mcap"
    write_bag(fixture_bin, source)
    original_bytes = source.read_bytes()

    with cerulion.open_bag(source) as bag:
        with pytest.raises(cerulion.BagError):
            cerulion.create_bag(source, FIXTURE_TOPICS)
        assert source.read_bytes() == original_bytes
        assert len(list(bag.messages())) == 9

        # Explicit overwrite writes to a separate inode, keeping the open
        # source mmap valid until finalize swaps the path atomically.
        with cerulion.create_bag(source, [("/py_bag/b", "py_bag/B", HASH_B, 0)], overwrite=True) as writer:
            assert source.read_bytes() == original_bytes
            for topic, record in bag.messages("/py_bag/b"):
                writer.write_message(topic, record)

    with cerulion.open_bag(source) as replaced:
        assert [(t.name, t.count) for t in replaced.topics()] == [("/py_bag/b", 3)]
        assert [r.sequence for _, r in replaced.messages()] == [0, 1, 2]

    before_abort = source.read_bytes()
    with pytest.raises(RuntimeError, match="abort"):
        with cerulion.create_bag(source, [("/py_bag/a", "py_bag/A", HASH_A, 0)], overwrite=True) as writer:
            writer.write_message("/py_bag/a", small_frame(0, 1))
            raise RuntimeError("abort")
    assert source.read_bytes() == before_abort
    assert [p.name for p in tmp_path.iterdir()] == ["recording.mcap"]

    with pytest.raises(TypeError, match="overwrite"):
        cerulion.create_bag(tmp_path / "bad-flag.mcap", [], overwrite=1)


def _zstd_chunk_header_offsets(data):
    at = 8
    offsets = []
    while at + 9 <= len(data):
        opcode, length = struct.unpack_from("<BQ", data, at)
        body = at + 9
        if opcode == 0x06:
            offsets.append(body)
        at = body + length
    return offsets


def test_open_bag_allow_unfinalized_propagates_compression_limit_and_unsupported_codec(tmp_path):
    path = tmp_path / "zstd-two-chunks.mcap"
    with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)], compression="zstd") as writer:
        writer.write_message("/t", small_frame(0, 10, body=b"a" * 64))
        writer.flush()
        writer.write_message("/t", small_frame(1, 20, body=b"b" * 64))
    raw = path.read_bytes()
    chunks = _zstd_chunk_header_offsets(raw)
    assert len(chunks) == 2
    second = chunks[1]
    assert raw[second + 32 : second + 36] == b"zstd"

    # A chunk exceeding the reader's decompressed byte cap must raise BagError
    # on both open paths instead of returning the earlier chunk as torn_tail.
    over_limit = bytearray(raw)
    over_limit[second + 16 : second + 24] = struct.pack("<Q", 300 * 1024 * 1024)
    over_path = tmp_path / "over-limit.mcap"
    over_path.write_bytes(bytes(over_limit))
    with pytest.raises(cerulion.BagError, match="exceeding"):
        cerulion.open_bag(over_path)
    with pytest.raises(cerulion.BagError, match="exceeding"):
        cerulion.open_bag(over_path, allow_unfinalized=True)

    # An unsupported codec is also a reader refusal, not crash recovery.
    bad_codec = bytearray(raw)
    bad_codec[second + 32 : second + 36] = b"lz4x"
    codec_path = tmp_path / "bad-codec.mcap"
    codec_path.write_bytes(bytes(bad_codec))
    with pytest.raises(cerulion.BagError, match="unsupported compression"):
        cerulion.open_bag(codec_path, allow_unfinalized=True)

    # Corrupt compressed payload bytes on the second chunk still recover the first chunk.
    corrupt = bytearray(raw)
    corrupt[second + 44] ^= 0xFF
    corrupt[second + 45] ^= 0x55
    corrupt_path = tmp_path / "corrupt-zstd.mcap"
    corrupt_path.write_bytes(bytes(corrupt))
    with cerulion.open_bag(corrupt_path, allow_unfinalized=True) as bag:
        assert bag.completeness == "torn_tail"
        assert [r.sequence for _, r in bag.messages()] == [0]


def test_closed_recovered_bag_iterators_do_not_break_after_close(tmp_path):
    path = recovered_bag(tmp_path, flushed=3)
    bag = cerulion.open_bag(path, allow_unfinalized=True)
    active = bag.messages()
    exhausted = bag.messages("/b")
    topic, yielded = next(active)
    assert len(list(exhausted)) == 1
    bag.close()
    assert (topic, yielded.raw) == ("/a", small_frame(0, 100, HASH_A))
    for it in (active, exhausted):
        with pytest.raises(cerulion.BagError, match="bag is closed"):
            next(it)
        with pytest.raises(StopIteration):
            next(it)


def _open_fd_count():
    for fd_dir in ("/proc/self/fd", "/dev/fd"):
        if os.path.isdir(fd_dir):
            return len(os.listdir(fd_dir))
    pytest.skip("no process fd directory available")


def test_writer_drop_on_same_thread_finalizes_and_warns(tmp_path):
    path = tmp_path / "drop-same-thread.mcap"
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        writer = cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)])
        for seq in range(20):
            writer.write_message("/t", small_frame(seq, 100 + seq))
        del writer
        gc.collect()

    resource_warnings = [w for w in caught if issubclass(w.category, ResourceWarning)]
    assert len(resource_warnings) == 1
    assert str(resource_warnings[0].message) == (
        f'cerulion: bag writer for {path} was not finalized; finalized it on drop. '
        f'Use "with" or call finalize().'
    )
    with cerulion.open_bag(path) as bag:
        assert bag.completeness == "finalized"
        assert [r.sequence for _, r in bag.messages()] == list(range(20))


def test_writer_drop_on_another_thread_finalizes_without_leaking(tmp_path):
    unraisable = []
    prev_hook = sys.unraisablehook
    sys.unraisablehook = unraisable.append
    try:
        def drop_on_worker(holder):
            def worker():
                holder.clear()
                gc.collect()

            thread = threading.Thread(target=worker)
            thread.start()
            thread.join()

        # 1. overwrite=False: finalized on drop, 20 messages readable, no leaked fd.
        gc.collect()
        fds_before = _open_fd_count()
        plain = tmp_path / "other-thread.mcap"
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            holder = [cerulion.create_bag(plain, [("/t", "pkg/T", HASH_A, 0)])]
            for seq in range(20):
                holder[0].write_message("/t", small_frame(seq, 100 + seq))
            drop_on_worker(holder)
        assert _open_fd_count() == fds_before
        resource_warnings = [w for w in caught if issubclass(w.category, ResourceWarning)]
        assert len(resource_warnings) == 1
        assert str(resource_warnings[0].message) == (
            f'cerulion: bag writer for {plain} was not finalized; finalized it on drop. '
            f'Use "with" or call finalize().'
        )
        with cerulion.open_bag(plain) as bag:
            assert bag.completeness == "finalized"
            assert [r.sequence for _, r in bag.messages()] == list(range(20))

        # 2. overwrite=True: finalized and renamed on drop, 20 messages readable,
        #    no leaked fd, and no leftover temp file.
        ow_dir = tmp_path / "overwrite"
        ow_dir.mkdir()
        target = ow_dir / "target.mcap"
        target.write_bytes(b"original")
        gc.collect()
        fds_before = _open_fd_count()
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            holder = [cerulion.create_bag(target, [("/t", "pkg/T", HASH_A, 0)], overwrite=True)]
            for seq in range(20):
                holder[0].write_message("/t", small_frame(seq, 200 + seq))
            drop_on_worker(holder)
        assert _open_fd_count() == fds_before
        assert [p.name for p in ow_dir.iterdir()] == ["target.mcap"]
        resource_warnings = [w for w in caught if issubclass(w.category, ResourceWarning)]
        assert len(resource_warnings) == 1
        assert str(resource_warnings[0].message) == (
            f'cerulion: bag writer for {target} was not finalized; finalized it on drop. '
            f'Use "with" or call finalize().'
        )
        with cerulion.open_bag(target) as bag:
            assert bag.completeness == "finalized"
            assert [r.sequence for _, r in bag.messages()] == list(range(20))

        # 3. Already-finalized writer dropped on another thread emits no warning or error.
        closed_path = tmp_path / "closed-other-thread.mcap"
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            holder = [cerulion.create_bag(closed_path, [("/t", "pkg/T", HASH_A, 0)])]
            holder[0].write_message("/t", small_frame(0, 1))
            holder[0].finalize()
            drop_on_worker(holder)
        assert caught == []
        assert unraisable == []
    finally:
        sys.unraisablehook = prev_hook


def test_writer_drop_finalize_failure_warns_and_keeps_recoverable_temp_file(tmp_path):
    ro_dir = tmp_path / "ro"
    ro_dir.mkdir()
    target = ro_dir / "target.mcap"
    writer = cerulion.create_bag(target, [("/t", "pkg/T", HASH_A, 0)], overwrite=True)
    for seq in range(20):
        writer.write_message("/t", small_frame(seq, 300 + seq))
    staged_files = [p for p in ro_dir.iterdir() if ".cerulion-tmp-" in p.name]
    assert len(staged_files) == 1
    temp_path = staged_files[0]

    use_chmod = os.geteuid() != 0
    if use_chmod:
        ro_dir.chmod(0o555)
    else:
        target.mkdir()
    try:
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            del writer
            gc.collect()
    finally:
        if use_chmod:
            ro_dir.chmod(0o755)

    runtime_warnings = [w for w in caught if issubclass(w.category, RuntimeWarning)]
    assert len(runtime_warnings) == 1
    msg = str(runtime_warnings[0].message)
    assert msg.startswith(
        f"cerulion: bag writer for {temp_path} was dropped without finalize and finalizing failed ("
    )
    assert msg.endswith("); the bag may be incomplete. Open it with allow_unfinalized=True to recover.")
    assert temp_path.is_file(), "temp file must be kept on drop finalize failure"
    with cerulion.open_bag(temp_path, allow_unfinalized=True) as bag:
        assert [r.sequence for _, r in bag.messages()] == list(range(20))


def test_writer_with_block_finalizes_without_warning_and_raises_finalize_errors(tmp_path):
    path = tmp_path / "with-ok.mcap"
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        with cerulion.create_bag(path, [("/t", "pkg/T", HASH_A, 0)]) as writer:
            for seq in range(20):
                writer.write_message("/t", small_frame(seq, 400 + seq))
        del writer
        gc.collect()
    assert caught == []
    with cerulion.open_bag(path) as bag:
        assert bag.completeness == "finalized"
        assert [r.sequence for _, r in bag.messages()] == list(range(20))

    # Native PyBagWriter also implements the context manager protocol directly.
    native_path = tmp_path / "with-native.mcap"
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        with cerulion._native.create_bag(
            native_path, [("/t", "pkg/T", HASH_A, 0)]
        ) as native_writer:
            for seq in range(20):
                native_writer.write_message("/t", small_frame(seq, 500 + seq))
        del native_writer
        gc.collect()
    assert caught == []
    with cerulion.open_bag(native_path) as bag:
        assert bag.completeness == "finalized"
        assert [r.sequence for _, r in bag.messages()] == list(range(20))

    # __exit__ lets finalize errors raise (rather than swallowing them).
    ro_dir = tmp_path / "with-ro"
    ro_dir.mkdir()
    ro_target = ro_dir / "target.mcap"
    use_chmod = os.geteuid() != 0
    try:
        with pytest.raises(cerulion.BagError):
            with cerulion.create_bag(
                ro_target, [("/t", "pkg/T", HASH_A, 0)], overwrite=True
            ) as writer:
                writer.write_message("/t", small_frame(0, 1))
                if use_chmod:
                    ro_dir.chmod(0o555)
                else:
                    ro_target.mkdir()
    finally:
        if use_chmod:
            ro_dir.chmod(0o755)


def test_writer_drop_write_failure_during_flush_or_finalize_keeps_recoverable_temp_file(
    tmp_path,
):
    import resource
    import signal

    if not hasattr(resource, "RLIMIT_FSIZE"):
        pytest.skip("RLIMIT_FSIZE is unavailable on this platform")

    ow_dir = tmp_path / "fsize"
    ow_dir.mkdir()
    target = ow_dir / "target.mcap"
    gc.collect()
    fds_before = _open_fd_count()

    writer = cerulion.create_bag(target, [("/t", "pkg/T", HASH_A, 0)], overwrite=True)
    for seq in range(10):
        writer.write_message("/t", small_frame(seq, 600 + seq))
    writer.flush()
    staged_files = [p for p in ow_dir.iterdir() if ".cerulion-tmp-" in p.name]
    assert len(staged_files) == 1
    temp_path = staged_files[0]
    flushed_size = temp_path.stat().st_size

    # Buffer more messages so drop must write beyond the file-size limit during flush/finalize.
    for seq in range(10, 20):
        writer.write_message("/t", small_frame(seq, 600 + seq))

    soft, hard = resource.getrlimit(resource.RLIMIT_FSIZE)
    prev_sig = signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
    try:
        resource.setrlimit(resource.RLIMIT_FSIZE, (flushed_size, hard))
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            del writer
            gc.collect()
    finally:
        resource.setrlimit(resource.RLIMIT_FSIZE, (soft, hard))
        signal.signal(signal.SIGXFSZ, prev_sig)

    assert _open_fd_count() == fds_before
    runtime_warnings = [w for w in caught if issubclass(w.category, RuntimeWarning)]
    assert len(runtime_warnings) == 1
    msg = str(runtime_warnings[0].message)
    assert msg.startswith(
        f"cerulion: bag writer for {temp_path} was dropped without finalize and finalizing failed ("
    )
    assert msg.endswith(
        "); the bag may be incomplete. Open it with allow_unfinalized=True to recover."
    )
    assert temp_path.is_file()
    assert not target.exists()
    with pytest.raises(cerulion.BagError):
        cerulion.open_bag(temp_path)
    with cerulion.open_bag(temp_path, allow_unfinalized=True) as bag:
        assert bag.completeness != "finalized"
        assert [r.sequence for _, r in bag.messages()] == list(range(10))


def test_writer_drop_with_warnings_as_errors_falls_back_to_stderr(tmp_path):
    ok_path = tmp_path / "werror-ok.mcap"
    fail_dir = tmp_path / "werror-fail"
    fail_dir.mkdir()
    fail_target = fail_dir / "target.mcap"

    script = f"""
import gc, os, pathlib, struct, cerulion
HASH_A = {HASH_A}
payload = b"hello123"
def frame(seq, ts):
    return struct.pack("<QIIIIQQ", HASH_A, cerulion.WIRE_HEADER_SIZE + len(payload), 0, 0, seq, ts, 0) + payload

ok_path = pathlib.Path({str(ok_path)!r})
w = cerulion.create_bag(ok_path, [("/t", "pkg/T", HASH_A, 0)])
for seq in range(20):
    w.write_message("/t", frame(seq, 700 + seq))
del w
gc.collect()

fail_dir = pathlib.Path({str(fail_dir)!r})
fail_target = pathlib.Path({str(fail_target)!r})
w2 = cerulion.create_bag(fail_target, [("/t", "pkg/T", HASH_A, 0)], overwrite=True)
for seq in range(20):
    w2.write_message("/t", frame(seq, 800 + seq))
use_chmod = os.geteuid() != 0
if use_chmod:
    fail_dir.chmod(0o555)
else:
    fail_target.mkdir()
try:
    del w2
    gc.collect()
finally:
    if use_chmod:
        fail_dir.chmod(0o755)
"""
    res = subprocess.run(
        [sys.executable, "-W", "error", "-c", script],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, res.stderr
    expected_ok = (
        f'cerulion: bag writer for {ok_path} was not finalized; finalized it on drop. '
        f'Use "with" or call finalize().'
    )
    assert expected_ok in res.stderr

    staged_files = [p for p in fail_dir.iterdir() if ".cerulion-tmp-" in p.name]
    assert len(staged_files) == 1
    temp_path = staged_files[0]
    assert (
        f"cerulion: bag writer for {temp_path} was dropped without finalize and finalizing failed ("
        in res.stderr
    )
    assert (
        "); the bag may be incomplete. Open it with allow_unfinalized=True to recover."
        in res.stderr
    )

    with cerulion.open_bag(ok_path) as bag:
        assert bag.completeness == "finalized"
        assert [r.sequence for _, r in bag.messages()] == list(range(20))
    with cerulion.open_bag(temp_path, allow_unfinalized=True) as bag:
        assert [r.sequence for _, r in bag.messages()] == list(range(20))

