import gc
import struct

import numpy as np
import pytest

import cerulion
from cerulion._typed import _descriptors_from_body, _encode_message, _offset

from conftest import fnv1a64, unique_topic


def _strings(*items):
    """Canonical string[] body: u32 count, then per element u32 len + bytes."""
    out = struct.pack("<I", len(items))
    for item in items:
        out += struct.pack("<I", len(item)) + item
    return out


def _field_offset(schemas, body, *path):
    """Byte offset within ``body`` of the field ``path`` reaches
    (``layout, field, nested layout, field, ...``): a fixed field sits at
    its layout offset, a variable one where its descriptor points, so a
    test can assert a value at the exact place the frame puts it rather
    than anywhere in the body."""
    offset = 0
    for layout_name, field_name in zip(path[::2], path[1::2]):
        layout = schemas.layout(layout_name)
        fixed = next((f.offset for f in layout.fixed_fields if f.name == field_name), None)
        if fixed is not None:
            offset += fixed
        else:
            offset += _offset(_descriptors_from_body(layout, body[offset:])[field_name])
    return offset


def _hand_hash(name, fixed_size, fields):
    """A schema hash assembled from literals: the length-prefixed name, the
    fixed size, then per field its name, its type and, for a nested
    reference, the hash of the target type."""

    def prefixed(text):
        return struct.pack("<Q", len(text)) + text.encode()

    out = prefixed(name) + struct.pack("<Q", fixed_size)
    for field, ty, target in fields:
        out += prefixed(field) + prefixed(ty)
        if target is not None:
            out += struct.pack("<Q", target)
    return fnv1a64(out)


def _pair(session, schemas, schema, name):
    topic = unique_topic(name)
    pub = session.publisher(topic, schema=schema, schemas=schemas)
    sub = session.subscriber(topic, schema=schema, schemas=schemas)
    return pub, sub


def test_released_typed_views_return_their_slot_without_cyclic_gc(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml("schemas:\n  GcProbe:\n    fields:\n      uint32 id: {}\n      uint8[] values: {}\n")
    pub, sub = _pair(session, schemas, "GcProbe", "typed-gc")
    was_enabled = gc.isenabled()
    gc.disable()
    held = []
    try:
        for i in range(3 * sub.max_borrowed_samples + 1):
            pub.publish({"id": i, "values": [i, i + 1]})
            frame = sub.receive(1000)
            assert frame is not None, f"iteration {i}"
            message = frame.view()
            assert message.id == i
            assert bytes(message.values) == bytes([i, i + 1])
            frame.release()
            held.append((frame, message))
            if len(held) > sub.max_borrowed_samples:
                held.pop(0)
    finally:
        if was_enabled:
            gc.enable()


def test_release_detaches_views_from_every_schema_binding(session):
    yaml = "schemas:\n  TwoSets:\n    fields:\n      uint32 id: {}\n"
    first = cerulion.SchemaSet()
    first.add_yaml(yaml)
    second = cerulion.SchemaSet()
    second.add_yaml(yaml)
    pub, sub = _pair(session, first, "TwoSets", "typed-two-sets")
    kept = []
    for i in range(3 * sub.max_borrowed_samples + 1):
        pub.publish({"id": i})
        frame = sub.receive(1000)
        assert frame is not None, f"iteration {i}"
        views = (frame.view("TwoSets", schemas=first), frame.view("TwoSets", schemas=second))
        assert [view.id for view in views] == [i, i]
        frame.release()
        kept.append(views)
    for views in kept:
        for view in views:
            with pytest.raises(cerulion.ReleasedFrame):
                view.id


def test_view_on_a_released_frame_raises_even_when_cached(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml("schemas:\n  Cached:\n    fields:\n      uint32 id: {}\n")
    pub, sub = _pair(session, schemas, "Cached", "typed-cached")
    pub.publish({"id": 9})
    frame = sub.receive(1000)
    assert frame is not None
    message = frame.view()
    assert message.id == 9
    frame.release()
    with pytest.raises(cerulion.ReleasedFrame):
        frame.view()
    with pytest.raises(cerulion.ReleasedFrame):
        message.id


def test_bare_nested_names_resolve_like_the_core_walker(session):
    schemas = cerulion.SchemaSet()
    schemas.add_rosmsg("int32 sec\nuint32 nanosec\n", "builtin_interfaces/Time")
    schemas.add_rosmsg("Time stamp\nstring frame_id\n", "std_msgs/Header")
    schemas.add_rosmsg("Header header\nuint32 id\n", "demo/Stamped")
    pub, sub = _pair(session, schemas, "demo/Stamped", "typed-bare-nested")
    pub.publish(
        {"header": {"stamp": {"sec": -3, "nanosec": 250}, "frame_id": "map"}, "id": 7}
    )
    frame = sub.receive(1000)
    assert frame is not None
    view = frame.view()
    assert view.id == 7
    assert view.header.stamp.sec == -3
    assert view.header.stamp.nanosec == 250
    assert view.header.frame_id == "map"
    frame.release()


def test_explicit_package_never_falls_back_to_another_package():
    schemas = cerulion.SchemaSet()
    schemas.add_rosmsg("int32 sec\n", "builtin_interfaces/Time")
    schemas.add_yaml(
        "schemas:\n  Holder:\n    fields:\n      other/Time t: {}\n      string s: {}\n"
    )
    with pytest.raises(cerulion.SchemaError, match="unknown nested schema other/Time"):
        _encode_message(schemas, "Holder", {"t": {"sec": 1}, "s": "x"}, 0)


def test_string_array_with_invalid_utf8_raises_decode_error(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml("schemas:\n  Names:\n    fields:\n      string[] names: {}\n")
    pub, sub = _pair(session, schemas, "Names", "typed-names")
    pub.publish({"names": _strings(b"ok", b"hi")})
    frame = sub.receive(1000)
    assert frame is not None
    assert frame.view().names == ["ok", "hi"]
    frame.release()
    pub.publish({"names": _strings(b"ok", b"\xff")})
    frame = sub.receive(1000)
    assert frame is not None
    with pytest.raises(cerulion.DecodeError, match="invalid UTF-8"):
        frame.view().names
    frame.release()


def test_fixed_array_of_strings_publishes_and_decodes(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml("schemas:\n  Pair:\n    fields:\n      string[2] names: {}\n      uint8 tag: {}\n")
    pub, sub = _pair(session, schemas, "Pair", "typed-fixed-strings")
    for value in (_strings(b"left", b"right"), ["left", "right"]):
        pub.publish({"names": value, "tag": 4})
        frame = sub.receive(1000)
        assert frame is not None
        view = frame.view()
        assert view.names == ["left", "right"]
        assert view.tag == 4
        frame.release()
    for value in ([], ["left"], ["left", "right", "extra"], "ab", 2):
        with pytest.raises(cerulion.EncodeError):
            pub.publish({"names": value, "tag": 4})
    assert pub.sequence == 2


def test_variable_nested_array_uses_canonical_bodies_for_publish_and_loan(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  Entry:\n    fields:\n      uint8 tag: {}\n"
        "      string label: {}\n      uint64[] words: {}\n"
        "  Batch:\n    fields:\n      Entry[2] items: {}\n      Entry child: {}\n"
    )
    pub, sub = _pair(session, schemas, "Batch", "typed-counted-nested")
    entry = {"tag": 7, "label": "é", "words": [9]}
    entry_body = b"\x07" + struct.pack("<IIII", 17, 2, 24, 8) + "é".encode() + b"\0" * 5
    entry_body += struct.pack("<Q", 9)
    items = struct.pack("<I", 2) + (struct.pack("<I", 32) + entry_body) * 2
    body = struct.pack("<IIII", 16, len(items), 16 + len(items), 32) + items + entry_body
    assert schemas.encode_body("Entry", entry) == entry_body
    assert schemas.encode_body("Batch", {"items": [entry, entry], "child": entry}) == body

    pub.publish({"items": [entry, entry], "child": entry})
    first = sub.receive(1000)
    assert first is not None
    assert bytes(first.payload) == body
    view = first.view()
    assert schemas.encode_body(type(view), view) == body
    assert schemas.encode_body("Entry", view.child) == entry_body
    assert [item.label for item in view.items] == ["é", "é"]

    with pub.loan(items=(view.child, view.items[1]), child=view.child) as loan:
        assert bytes(loan.items) == items
        with pytest.raises(cerulion.EncodeError, match="requires 32 bytes"):
            loan.child = {"tag": 8, "label": "long label", "words": [10]}
        loan.items = [entry, view.child]
        loan.child = view.items[0]
    first.release()
    second = sub.receive(1000)
    assert second is not None
    assert bytes(second.payload) == body
    second.release()

    for key, value, error in (
        ("items", [entry], "requires 2 elements"),
        ("items", [entry, {"tag": 7, "words": [9]}], r"missing field\(s\): label"),
        ("items", [entry, dict(entry, unexpected=0)], r"extra field\(s\): unexpected"),
        ("child", entry | {0: None, "unexpected": None}, r"extra field\(s\): 0, unexpected"),
        ("child", {"label": "é", "words": [9]}, r"missing field\(s\): tag"),
    ):
        payload = {"items": [entry, entry], "child": entry}
        payload[key] = value
        with pytest.raises(cerulion.EncodeError, match=error):
            pub.publish(payload)
    assert pub.sequence == 2


def test_fixed_nested_elements_keep_stride_padding_and_bytes_prefill(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  Cell:\n    fields:\n      uint8 tag: {}\n      uint32 word: {}\n"
        "  Other:\n    fields:\n      uint8 tag: {}\n      uint32 word: {}\n"
        "  Packet:\n    fields:\n      Cell[] cells: {}\n      bytes blob: {}\n"
    )
    pub, sub = _pair(session, schemas, "Packet", "typed-stride")
    other, other_sub = _pair(session, schemas, "Other", "typed-stride-other")
    values = [{"tag": 9, "word": 0x12345678}, {"tag": 3, "word": 5}]
    packed_cells = struct.pack("<B3xIB3xI", 9, 0x12345678, 3, 5)
    oracle = struct.pack("<IIII", 16, 16, 32, 3) + packed_cells + b"\0\x80\xff"

    with pytest.raises(TypeError, match="must be an int"):
        pub.loan(cells=True)
    with pub.loan(cells=values, blob=memoryview(b"\0\x80\xff")) as loan:
        assert bytes(loan.cells) == packed_cells
        assert bytes(loan.blob) == b"\0\x80\xff"
        loan.cells = tuple(values)
    first = sub.receive(1000)
    assert first is not None
    assert bytes(first.payload) == oracle
    cells = first.view().cells
    assert [(cell.tag, cell.word) for cell in cells] == [(9, 0x12345678), (3, 5)]

    other.publish(values[0])
    foreign = other_sub.receive(1000)
    assert foreign is not None
    with pytest.raises(cerulion.EncodeError, match="compatible with 'Cell'"):
        pub.loan(cells=[foreign.view()], blob=b"\0\x80\xff")
    foreign.release()

    for bad_cells in (
        np.array([1, 2, 3], dtype=np.int32),
        np.array([object()], dtype=object),
    ):
        with pytest.raises(cerulion.EncodeError):
            pub.publish({"cells": bad_cells, "blob": b""})

    empty_schemas = cerulion.SchemaSet()
    empty_schemas.add_yaml(
        "schemas:\n  Empty:\n    fields: {}\n  WrapEmpty:\n    fields:\n      Empty[] items: {}\n"
    )
    empty_pub, _ = _pair(session, empty_schemas, "WrapEmpty", "typed-empty-elem")
    with pytest.raises(cerulion.EncodeError, match="zero-byte elements"):
        empty_pub.publish({"items": [{}]})

    pub.publish({"cells": cells, "blob": bytearray(b"\0\x80\xff")})
    first.release()
    second = sub.receive(1000)
    assert second is not None
    assert bytes(second.payload) == oracle
    second.release()


def test_fixed_array_inside_a_variable_nested_message_decodes(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  Inner3:\n    fields:\n      float32[3] v: {}\n      string s: {}\n"
        "  Outer3:\n    fields:\n      Inner3 n: {}\n"
    )
    pub, sub = _pair(session, schemas, "Outer3", "typed-nested-fixed-array")
    pub.publish({"n": {"v": [1.5, -2.0, 4.25], "s": "x"}})
    frame = sub.receive(1000)
    assert frame is not None
    view = frame.view()
    np.testing.assert_array_equal(view.n.v, np.array([1.5, -2.0, 4.25], dtype="<f4"))
    assert view.n.s == "x"
    frame.release()


def test_publish_frame_rejects_a_foreign_schema_hash(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  PointA:\n    fields:\n      float64 x: {}\n"
        "  PoseA:\n    fields:\n      float64 y: {}\n"
    )
    topic = unique_topic("typed-foreign-frame")
    pub = session.publisher(topic, schema="PointA", schemas=schemas)
    foreign = _encode_message(schemas, "PoseA", {"y": 1.0}, 0)
    with pytest.raises(cerulion.SchemaMismatch):
        pub.publish_frame(bytes(foreign))
    assert pub.sequence == 0


def test_fixed_nested_dict_must_be_complete_and_known():
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  V3:\n    fields:\n      float32 x: {}\n      float32 y: {}\n"
        "  Holds:\n    fields:\n      V3 v: {}\n"
    )
    with pytest.raises(cerulion.EncodeError, match="missing field\\(s\\): y"):
        _encode_message(schemas, "Holds", {"v": {"x": 1.0}}, 0)
    with pytest.raises(cerulion.EncodeError, match="extra field\\(s\\): w"):
        _encode_message(schemas, "Holds", {"v": {"x": 1.0, "y": 2.0, "w": 3.0}}, 0)
    frame = _encode_message(schemas, "Holds", {"v": {"x": 1.0, "y": 2.0}}, 0)
    assert bytes(frame[cerulion.WIRE_HEADER_SIZE:]) == struct.pack("<ff", 1.0, 2.0)


NESTED_ARRAY_SCHEMA = """\
schemas:
  Cell:
    fields:
      uint8 a: {}
      uint32 b: {}
  Grid:
    fields:
      Cell[2] cells: {}
      uint8 tag: {}
"""


def test_fixed_nested_array_values_are_validated_like_scalars(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(NESTED_ARRAY_SCHEMA)
    pub, sub = _pair(session, schemas, "Grid", "typed-nested-array-validate")
    for bad in ([[1.5, 1], [2, 2]], [[256, 1], [0, 0]], [[1, -1], [0, 0]]):
        with pytest.raises(cerulion.EncodeError, match="cells"):
            pub.publish({"cells": bad, "tag": 1})
    with pytest.raises(cerulion.EncodeError, match="shape"):
        pub.publish({"cells": [[1, 2]], "tag": 1})
    with pytest.raises(cerulion.EncodeError, match="cells"):
        with pub.loan() as message:
            message.cells = [[1.5, 1], [2, 2]]
    assert pub.sequence == 0
    pub.publish({"cells": [[255, 1], [2, 4_000_000_000]], "tag": 1})
    frame = sub.receive(1000)
    assert frame is not None
    cells = frame.view().cells
    np.testing.assert_array_equal(cells["a"], [255, 2])
    np.testing.assert_array_equal(cells["b"], [1, 4_000_000_000])
    frame.release()


def test_fixed_nested_array_accepts_copy_and_dict_forms(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(NESTED_ARRAY_SCHEMA)
    pub, sub = _pair(session, schemas, "Grid", "typed-nested-array-forms")
    pub.publish({"cells": [[1, 10], [2, 20]], "tag": 3})
    frame = sub.receive(1000)
    assert frame is not None
    received = frame.view()
    copied = received.copy()
    assert copied["cells"].dtype.names == ("a", "b")
    forwarded_frame = bytes(frame.payload)
    frame.release()
    # The structured array `copy()` returns and a list of dicts republish
    # the same bytes (one receive per publish: the subscriber depth is 1).
    for payload in (copied, {"cells": [{"a": 1, "b": 10}, {"a": 2, "b": 20}], "tag": 3}):
        pub.publish(payload)
        frame = sub.receive(1000)
        assert frame is not None
        assert bytes(frame.payload) == forwarded_frame
        frame.release()
    with pytest.raises(cerulion.EncodeError, match="missing field\\(s\\): b"):
        pub.publish({"cells": [{"a": 1}, {"a": 2, "b": 20}], "tag": 3})
    with pytest.raises(cerulion.EncodeError, match="cells.b"):
        pub.publish({"cells": [{"a": 1, "b": 1.5}, {"a": 2, "b": 20}], "tag": 3})


def test_copy_owns_fixed_nested_arrays_inside_a_variable_nested_message(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  Pt:\n    fields:\n      uint8 v: {}\n"
        "  Inner:\n    fields:\n      Pt[2] pts: {}\n      uint8[] tail: {}\n"
        "  Outer:\n    fields:\n      uint32 id: {}\n      Inner inner: {}\n"
    )
    pub, sub = _pair(session, schemas, "Outer", "typed-copy-nested-fixed-array")
    pub.publish({"id": 1, "inner": {"pts": [{"v": 11}, {"v": 22}], "tail": [9]}})
    frame = sub.receive(1000)
    assert frame is not None
    view = frame.view()
    # Inside a walker-resolved (variable) nested message a fixed array of
    # nested messages reads as a list of views over the frame.
    assert [p.v for p in view.inner.pts] == [11, 22]
    copied = view.copy()
    frame.release()
    # The copy owns every value, that list included: nothing in it
    # reaches back into the released frame.
    assert [p["v"] for p in copied["inner"]["pts"]] == [11, 22]
    assert bytes(copied["inner"]["tail"]) == bytes([9])
    assert copied["id"] == 1


def test_received_message_forwards_byte_identically(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  Vec3:\n    fields:\n      float32 x: {}\n      float32 y: {}\n"
        "      float32 z: {}\n"
        "  Inner:\n    fields:\n      uint32 a: {}\n      string s: {}\n"
        "  Bundle:\n    fields:\n      uint32 id: {}\n      Vec3[2] fixed: {}\n"
        "      string[] names: {}\n      Vec3[] pts: {}\n      Inner inner: {}\n"
        "      uint16[] words: {}\n      string label: {}\n"
    )
    pub, sub = _pair(session, schemas, "Bundle", "typed-forward-message")
    pts = struct.pack("<fff", 1.0, 2.0, 3.0) + struct.pack("<fff", 4.0, 5.0, 6.0)
    pub.publish(
        {
            "id": 11,
            "fixed": [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]],
            "names": _strings(b"left", b"right"),
            "pts": pts,
            "inner": {"a": 9, "s": "in"},
            "words": [7, 8],
            "label": "L",
        }
    )
    first = sub.receive(1000)
    assert first is not None
    original = bytes(first.payload)
    view = first.view()
    assert view.names == ["left", "right"]
    assert [p.y for p in view.pts] == [2.0, 5.0]
    # Forward the received Message as-is: string[], Vec3[] and the variable
    # nested message travel as the bytes they arrived as.
    pub.publish(view)
    first.release()
    second = sub.receive(1000)
    assert second is not None
    assert bytes(second.payload) == original
    forwarded = second.view()
    assert forwarded.id == 11
    assert forwarded.inner.s == "in"
    assert forwarded.names == ["left", "right"]
    second.release()
    with pytest.raises(cerulion.ReleasedFrame):
        pub.publish(view)


def test_loan_pre_framed_field_rejects_a_non_buffer(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml("schemas:\n  Names3:\n    fields:\n      string[] names: {}\n")
    pub, _ = _pair(session, schemas, "Names3", "typed-loan-prefamed-int")
    with pytest.raises(cerulion.EncodeError, match="bytes-like object, not int"):
        with pub.loan(names=3) as message:
            message.names = 3
    with pytest.raises(cerulion.EncodeError, match="bytes-like object, not str"):
        with pub.loan(names=3) as message:
            message.names = "abc"
    assert pub.sequence == 0


def test_empty_nested_body_fields_are_absent_not_the_parents_bytes(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  Inner4:\n    fields:\n      uint32 a: {}\n      string s: {}\n"
        "  Outer4:\n    fields:\n      uint32 id: {}\n      Inner4 inner: {}\n"
    )
    pub, sub = _pair(session, schemas, "Outer4", "typed-empty-nested")
    # `inner` left at its default zero length: nothing of Inner4 was sent.
    with pub.loan() as message:
        message.id = 7
    frame = sub.receive(1000)
    assert frame is not None
    view = frame.view()
    assert view.id == 7
    with pytest.raises(cerulion.DecodeError, match="'a' is absent"):
        view.inner.a
    with pytest.raises(cerulion.DecodeError, match="absent"):
        view.inner.copy()
    with pytest.raises(AttributeError):
        view.inner.nope
    frame.release()


def test_fields_named_like_message_attributes_are_reachable_by_item(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  Shadow:\n    fields:\n      uint32 _id: {}\n      uint32 copy: {}\n"
        "      uint8[] values: {}\n"
    )
    pub, sub = _pair(session, schemas, "Shadow", "typed-shadowed-names")
    pub.publish({"_id": 42, "copy": 7, "values": [1, 2]})
    frame = sub.receive(1000)
    assert frame is not None
    view = frame.view()
    assert view["_id"] == 42 and view._id == 42
    assert view["copy"] == 7
    assert callable(view.copy)
    copied = view.copy()
    assert copied["_id"] == 42 and copied["copy"] == 7
    with pytest.raises(AttributeError):
        view["nope"]
    frame.release()
    with pub.loan(values=1) as message:
        message["_id"] = 43
        message["copy"] = 8
        message.values[:] = [9]
    frame = sub.receive(1000)
    assert frame is not None
    assert frame.view()["_id"] == 43 and frame.view()["copy"] == 8
    frame.release()


def test_view_refuses_nested_resolution_after_a_schema_change(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  InnerG:\n    fields:\n      uint8[] data: {}\n"
        "  OuterG:\n    fields:\n      uint32 id: {}\n      InnerG n: {}\n"
    )
    pub, sub = _pair(session, schemas, "OuterG", "typed-stale-nested")
    pub.publish({"id": 1, "n": {"data": [104, 105]}})
    frame = sub.receive(1000)
    assert frame is not None
    view = frame.view()
    child = view.n
    assert view.id == 1
    assert bytes(child.data) == b"hi"
    schemas.add_yaml("schemas:\n  InnerG:\n    fields:\n      string data: {}\n")
    # Neither the open view nor a child obtained from it reads the old
    # bytes through a layout from before the change.
    for stale in (lambda: view.n, lambda: view.id, lambda: child.data, lambda: view.copy()):
        with pytest.raises(cerulion.SchemaError, match="changed after"):
            stale()
    # The hash of OuterG folds the hash of InnerG, so the change moved
    # OuterG's hash: the frame keeps the hash it was published under and a
    # fresh view against the changed set refuses it instead of reading its
    # bytes through the new layout.
    old_inner = _hand_hash("InnerG", 0, [("data", "uint8[]", None)])
    new_inner = _hand_hash("InnerG", 0, [("data", "string", None)])
    old_outer = _hand_hash("OuterG", 4, [("id", "uint32", None), ("n", "InnerG", old_inner)])
    new_outer = _hand_hash("OuterG", 4, [("id", "uint32", None), ("n", "InnerG", new_inner)])
    assert old_outer != new_outer
    assert frame.schema_hash == old_outer
    assert schemas.schema_hash("OuterG") == new_outer
    with pytest.raises(cerulion.SchemaMismatch, match="does not match layout"):
        frame.view()
    frame.release()


def test_a_fixed_nested_view_republishes_as_its_own_message(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml(
        "schemas:\n  V3n:\n    fields:\n      float32 x: {}\n      float32 y: {}\n"
        "  HoldsN:\n    fields:\n      uint32 id: {}\n      V3n v: {}\n"
    )
    pub, sub = _pair(session, schemas, "HoldsN", "typed-nested-republish-outer")
    inner_pub, inner_sub = _pair(session, schemas, "V3n", "typed-nested-republish-inner")
    pub.publish({"id": 3, "v": {"x": 1.5, "y": -2.0}})
    frame = sub.receive(1000)
    assert frame is not None
    nested = frame.view().v
    # A nested view is not the frame: it re-encodes as a V3n message
    # instead of forwarding the parent's bytes under the parent's hash.
    inner_pub.publish(nested)
    frame.release()
    inner = inner_sub.receive(1000)
    assert inner is not None
    assert inner.schema_hash == schemas.schema_hash("V3n")
    assert (inner.view().x, inner.view().y) == (1.5, -2.0)
    inner.release()


def test_forwarding_a_received_view_preserves_padding_bytes(session):
    schemas = cerulion.SchemaSet()
    schemas.add_yaml("schemas:\n  Padded:\n    fields:\n      uint8 tag: {}\n      uint64 value: {}\n")
    topic = unique_topic("typed-forward-padding")
    raw = session.publisher(topic, schema_hash=schemas.schema_hash("Padded"))
    pub = session.publisher(topic, schema="Padded", schemas=schemas)
    sub = session.subscriber(topic, schema="Padded", schemas=schemas)
    # Seven nonzero padding bytes between tag and value; no variable fields,
    # so the (empty) offset table sits right after the 16-byte fixed section,
    # at frame offset 40 + 16.
    body = bytes([1]) + b"\xaa" * 7 + struct.pack("<Q", 5)
    header = struct.pack("<QIIIIQQ", schemas.schema_hash("Padded"), 40 + len(body), 56, 0, 0, 0, 0)
    raw.publish_frame(header + body)
    frame = sub.receive(1000)
    assert frame is not None
    view = frame.view()
    assert (view.tag, view.value) == (1, 5)
    pub.publish(view)
    frame.release()
    forwarded = sub.receive(1000)
    assert forwarded is not None
    assert bytes(forwarded.payload) == body
    forwarded.release()


def test_bare_nested_names_never_match_a_slash_named_yaml_schema():
    schemas = cerulion.SchemaSet()
    # Package-less YAML: `pkg2/Leaf` is a schema NAMED "pkg2/Leaf", not a
    # `Leaf` in package `pkg2`, so bare `Leaf` must stay unresolved here
    # exactly as the core resolver leaves it.
    schemas.add_yaml(
        "schemas:\n  pkg2/Leaf:\n    fields:\n      uint8[] b: {}\n"
        "  Outer5:\n    fields:\n      uint32 id: {}\n      Leaf leaf: {}\n"
    )
    assert "pkg2/Leaf" in schemas.names()
    with pytest.raises(cerulion.SchemaError, match="unknown nested schema Leaf"):
        _encode_message(schemas, "Outer5", {"id": 1, "leaf": {"b": [1]}}, 0)
    # The same bare name resolves once a package-less `Leaf` exists, and
    # it is THAT schema (a distinct layout: `c` is not a pkg2/Leaf field).
    schemas.add_yaml("schemas:\n  Leaf:\n    fields:\n      uint16 c: {}\n      uint8[] b: {}\n")
    frame = _encode_message(schemas, "Outer5", {"id": 1, "leaf": {"c": 0x1234, "b": [9]}}, 0)
    body = bytes(frame[cerulion.WIRE_HEADER_SIZE :])
    c_offset = _field_offset(schemas, body, "Outer5", "leaf", "Leaf", "c")
    assert struct.unpack_from("<H", body, c_offset) == (0x1234,)
    assert struct.unpack_from("<I", body, _field_offset(schemas, body, "Outer5", "id")) == (1,)
    with pytest.raises(cerulion.EncodeError, match="missing field\\(s\\): c"):
        _encode_message(schemas, "Outer5", {"id": 1, "leaf": {"b": [9]}}, 0)


def test_ambiguous_bare_nested_name_is_a_schema_error():
    schemas = cerulion.SchemaSet()
    schemas.add_rosmsg("uint8 a\n", "pa/Leaf")
    schemas.add_rosmsg("uint8 a\n", "pb/Leaf")
    schemas.add_yaml("schemas:\n  Outer6:\n    fields:\n      Leaf leaf: {}\n      string s: {}\n")
    with pytest.raises(cerulion.SchemaError, match="ambiguous"):
        _encode_message(schemas, "Outer6", {"leaf": {"a": 1}, "s": "x"}, 0)


def test_a_redefined_schema_is_one_bare_candidate_and_the_later_one_wins():
    schemas = cerulion.SchemaSet()
    schemas.add_rosmsg("uint8 a\n", "pa/Leaf")
    schemas.add_rosmsg("uint16 a\n", "pa/Leaf")
    keys = schemas._native.schema_keys()
    assert [k for k in keys if k[2] == "Leaf"] == [("pa/Leaf", "pa", "Leaf")]
    schemas.add_yaml("schemas:\n  Outer7:\n    fields:\n      Leaf leaf: {}\n      string s: {}\n")
    frame = _encode_message(schemas, "Outer7", {"leaf": {"a": 0x0201}, "s": "x"}, 0)
    # The later definition (uint16 a) encodes two bytes, not one.
    body = bytes(frame[cerulion.WIRE_HEADER_SIZE :])
    a_offset = _field_offset(schemas, body, "Outer7", "leaf", "pa/Leaf", "a")
    assert struct.unpack_from("<H", body, a_offset) == (0x0201,)
    # A one-byte encoder (the earlier uint8 definition) would leave the
    # high byte of that slot at zero.
    assert body[a_offset + 1] == 0x02


def test_nested_cache_distinguishes_same_package_dynamic_arrays(session):
    from cerulion.msgs.geometry_msgs import Transform, Twist, Wrench
    from cerulion.msgs.sensor_msgs import MultiDOFJointState

    topic = unique_topic("typed-multidof-cache")
    pub = session.publisher(topic, schema=MultiDOFJointState, max_payload_len=4096)
    sub = session.subscriber(topic, schema=MultiDOFJointState)
    pub.publish(
        {
            "header": {"stamp": {"sec": 1, "nanosec": 2}, "frame_id": "base"},
            "joint_names": ["j0"],
            "transforms": [
                {
                    "translation": {"x": 1.0, "y": 2.0, "z": 3.0},
                    "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                }
            ],
            "twist": [
                {
                    "linear": {"x": 4.0, "y": 5.0, "z": 6.0},
                    "angular": {"x": 0.1, "y": 0.2, "z": 0.3},
                }
            ],
            "wrench": [
                {
                    "force": {"x": 7.0, "y": 8.0, "z": 9.0},
                    "torque": {"x": -1.0, "y": -2.0, "z": -3.0},
                }
            ],
        }
    )
    frame = sub.receive(1000)
    assert frame is not None
    try:
        view = frame.view()
        assert isinstance(view.transforms[0], Transform)
        assert isinstance(view.twist[0], Twist)
        assert isinstance(view.wrench[0], Wrench)
        assert (view.transforms[0].translation.x, view.transforms[0].rotation.w) == (1.0, 1.0)
        assert (view.twist[0].linear.x, view.twist[0].angular.z) == (4.0, 0.3)
        assert (view.wrench[0].force.y, view.wrench[0].torque.z) == (8.0, -3.0)
    finally:
        frame.release()


def test_float32_constant_matches_round_tripped_field(session):
    schemas = cerulion.SchemaSet()
    schemas.add_rosmsg(
        "float32 TARGET=0.1\nfloat64 PRECISE=0.1\nfloat32 f32\nfloat64 f64\n",
        "const_pkg/Reading",
    )
    reading_cls = schemas.message_type("const_pkg/Reading")
    assert reading_cls.TARGET != reading_cls.PRECISE
    assert reading_cls.PRECISE == 0.1
    pub, sub = _pair(session, schemas, "const_pkg/Reading", "typed-f32-const")
    pub.publish({"f32": reading_cls.TARGET, "f64": reading_cls.PRECISE})
    frame = sub.receive(1000)
    assert frame is not None
    try:
        view = frame.view()
        assert view.f32 == reading_cls.TARGET
        assert view.f64 == reading_cls.PRECISE
    finally:
        frame.release()
