"""The policy replay helper shipped in examples/policy_replay/.

Records here are built in the test (synthetic frames on made-up topics, or typed sensor_msgs messages encoded in the test) or come from
the fixture's oracle bag.
"""

import gc
import random
import struct
import sys
import warnings
import weakref
from pathlib import Path

import numpy as np
import pytest

import cerulion

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples" / "policy_replay"))
from policy_replay import RecordedSteps, ReplayResult, assert_replay_matches, recorded_steps  # noqa: E402

from test_bag import HASH_A, HASH_B, write_bag  # noqa: E402


def synthetic_record(sequence, values, dtype=np.float32):
    payload = np.asarray(values, dtype=dtype).tobytes()
    header = struct.pack(
        "<QIIIIQQ", 1, cerulion.WIRE_HEADER_SIZE + len(payload), 0, 0, sequence, 1_000 + sequence, 0
    )
    return cerulion.Record(header + payload)


def decode(record):
    return np.frombuffer(record.payload, dtype=np.float32).copy()


def synthetic_log():
    """cam and state interleaved with actions; the first action precedes any state."""
    return [
        ("/synthetic/cam", synthetic_record(0, [0.0])),
        ("/synthetic/action", synthetic_record(0, [9.0])),
        ("/synthetic/state", synthetic_record(0, [1.0])),
        ("/synthetic/action", synthetic_record(1, [1.0])),
        ("/synthetic/cam", synthetic_record(1, [2.0])),
        ("/synthetic/cam", synthetic_record(2, [3.0])),
        ("/synthetic/other", synthetic_record(0, [99.0])),
        ("/synthetic/action", synthetic_record(2, [4.0])),
    ]


def steps():
    return RecordedSteps(synthetic_log(), ["/synthetic/cam", "/synthetic/state"], "/synthetic/action")


def summed(step):
    return decode(step.observation["/synthetic/cam"]) + decode(step.observation["/synthetic/state"])


def test_steps_pair_each_action_with_the_newest_observations():
    it = steps()
    paired = list(it)
    assert it.skipped == 1
    assert [s.index for s in paired] == [0, 1]
    assert [s.action.sequence for s in paired] == [1, 2]
    assert paired[0].observation["/synthetic/cam"].sequence == 0
    assert paired[1].observation["/synthetic/cam"].sequence == 2
    assert paired[1].observation["/synthetic/state"].sequence == 0
    assert set(paired[1].observation) == {"/synthetic/cam", "/synthetic/state"}


def test_topic_arguments_are_checked():
    with pytest.raises(ValueError, match="empty"):
        RecordedSteps([], [], "/a")
    with pytest.raises(ValueError, match="both an observation topic and the action topic"):
        RecordedSteps([], ["/a", "/b"], "/a")
    assert RecordedSteps([], "/a", "/b").observation_topics == ["/a"]


def test_exact_replay_passes_and_reports_counts():
    result = assert_replay_matches(steps(), summed, decode)
    assert (result.steps, result.skipped, result.max_abs_error) == (2, 1, 0.0)


def test_exact_replay_fails_on_one_ulp():
    def nudged(step):
        out = summed(step)
        if step.index == 1:
            out = np.nextafter(out, np.float32(np.inf))
        return out

    with pytest.raises(AssertionError) as failure:
        assert_replay_matches(steps(), nudged, decode)
    message = str(failure.value)
    assert message.startswith(
        "1 of 2 replayed actions differ from the recording "
        "(byte-exact; pairing: assumed; wrong observation pairing is a possible cause):"
    )
    assert "step 1 (action sequence 2, timestamp_ns 1002)" in message


def test_exact_replay_fails_on_dtype_and_shape():
    with pytest.raises(AssertionError, match="dtype float64 != recorded float32"):
        assert_replay_matches(steps(), lambda s: summed(s).astype(np.float64), decode)
    with pytest.raises(AssertionError, match=r"shape \(2,\) != recorded \(1,\)"):
        assert_replay_matches(steps(), lambda s: np.repeat(summed(s), 2), decode)


def test_tolerance_bounds_the_error():
    def off(step):
        return summed(step) + np.float32(1e-3)

    result = assert_replay_matches(steps(), off, decode, atol=2e-3)
    assert result.max_abs_error == pytest.approx(1e-3, rel=1e-3)
    with pytest.raises(AssertionError, match="atol=0.0005 rtol=0"):
        assert_replay_matches(steps(), off, decode, atol=5e-4)
    result = assert_replay_matches(steps(), off, decode, rtol=2e-3)
    assert result.steps == 2


def test_nan_is_a_mismatch_under_a_tolerance():
    with pytest.raises(AssertionError, match="2 of 2"):
        assert_replay_matches(steps(), lambda s: np.array([np.nan], np.float32), decode, atol=1.0)


def test_too_few_steps_fails():
    with pytest.raises(AssertionError, match="replayed 0 steps, fewer than min_steps=1 .1 action records"):
        assert_replay_matches(
            RecordedSteps(synthetic_log()[:2], ["/synthetic/cam", "/synthetic/state"], "/synthetic/action"),
            summed,
            decode,
        )


def test_replay_reads_a_bag(fixture_bin, tmp_path):
    """The oracle bag logs a0 b0 a1 a2 b1 a3 b2 a4: b0, b1, b2 pair with a0, a2, a3."""
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    seen = []

    def oracle_policy(step):
        record = step.observation["/py_bag/a"]
        assert record.schema_hash == HASH_A
        seen.append(record.sequence)
        return np.frombuffer(step.action.payload, dtype=np.uint8)

    def raw_action(record):
        assert record.schema_hash == HASH_B
        return np.frombuffer(record.payload, dtype=np.uint8)

    with cerulion.open_bag(path) as bag:
        result = assert_replay_matches(recorded_steps(bag, "/py_bag/a", "/py_bag/b"), oracle_policy, raw_action)
    assert (result.steps, result.skipped) == (3, 0)
    assert seen == [0, 2, 3]

    with cerulion.open_bag(path) as bag:
        with pytest.raises(ValueError):
            list(recorded_steps(bag, "/py_bag/missing", "/py_bag/b"))


def test_recorded_steps_takes_any_iterable_of_topics(fixture_bin, tmp_path):
    path = tmp_path / "bag.mcap"
    write_bag(fixture_bin, path)
    with cerulion.open_bag(path) as bag:
        steps = recorded_steps(bag, (t for t in ["/py_bag/a"]), "/py_bag/b")
        assert steps.observation_topics == ["/py_bag/a"]
        assert len(list(steps)) == 3


def test_a_topic_named_twice_is_refused():
    with pytest.raises(ValueError, match="names a topic twice"):
        RecordedSteps([], ["/a", "/a"], "/b")


def test_equal_infinities_match_under_a_tolerance():
    inf = np.array([np.inf, -np.inf], np.float32)
    log = [("/o", synthetic_record(0, [0.0])), ("/act", synthetic_record(0, inf))]
    result = assert_replay_matches(RecordedSteps(log, "/o", "/act"), lambda s: inf.copy(), decode, atol=1e-3)
    assert result.steps == 1


def test_a_tolerance_accepts_another_dtype():
    result = assert_replay_matches(steps(), lambda s: summed(s).astype(np.float64), decode, atol=1e-6)
    assert result.steps == 2


def test_the_report_names_at_most_max_report_steps():
    log = [("/o", synthetic_record(0, [0.0]))]
    log += [("/act", synthetic_record(i, [1.0])) for i in range(7)]
    with pytest.raises(AssertionError) as failure:
        assert_replay_matches(RecordedSteps(log, "/o", "/act"), lambda s: np.float32([2.0]), decode, max_report=3)
    lines = str(failure.value).splitlines()
    assert lines[0].startswith("7 of 7 replayed actions differ")
    assert [line.split(" (")[0].strip() for line in lines[1:]] == ["step 0", "step 1", "step 2"]


class CountedRecord(cerulion.Record):
    """An action record that appends its sequence to ``reads`` on every read
    of ``sequence``; ``assert_replay_matches`` reads it to write a report line."""

    def __init__(self, raw, reads):
        super().__init__(raw)
        self.reads = reads

    @property
    def sequence(self):
        self.reads.append(super().sequence)
        return super().sequence


def fresh_frame_log(count, reads):
    """A new observation record before each of ``count`` actions, every action
    recorded as 1.0 in a ``CountedRecord`` that adds to ``reads``.

    A generator, so a record is alive only while something still refers to it."""
    for i in range(count):
        yield "/o", synthetic_record(i, [float(i)])
        yield "/act", CountedRecord(synthetic_record(i, [1.0]).raw, reads)


class FrameWatch:
    """Wraps a policy (the instance) and the decoder (``decode``). Each policy
    call registers its ``Step``, the step's observation and action records and
    the returned array; each decoder call registers its array. Before each
    policy call, ``alive`` gets the count of registered objects still alive:
    the earlier steps' objects, as ``assert_replay_matches`` calls the policy
    before the decoder on every step."""

    def __init__(self, policy):
        self.policy = policy
        self.earlier = []
        self.alive = []

    def __call__(self, step):
        gc.collect()
        self.alive.append(sum(ref() is not None for ref in self.earlier))
        self.earlier += [weakref.ref(step), weakref.ref(step.observation["/o"]), weakref.ref(step.action)]
        replayed = self.policy(step)
        self.earlier.append(weakref.ref(replayed))
        return replayed

    def decode(self, record):
        recorded = decode(record)
        self.earlier.append(weakref.ref(recorded))
        return recorded


def test_a_failing_replay_counts_every_mismatch_and_keeps_no_earlier_step():
    # Steps cycle through the three kinds of mismatch against a recorded
    # float32 [1.0]: shape (2,), dtype float64, value 2.0.
    kinds = [np.float32([1.0, 1.0]), np.float64([1.0]), np.float32([2.0])]
    expected = "\n".join(
        [
            "9 of 9 replayed actions differ from the recording "
            "(byte-exact; pairing: assumed; wrong observation pairing is a possible cause):",
            "  step 0 (action sequence 0, timestamp_ns 1000): shape (2,) != recorded (1,)",
            "  step 1 (action sequence 1, timestamp_ns 1001): dtype float64 != recorded float32",
            "  step 2 (action sequence 2, timestamp_ns 1002): max abs error 1",
            "  step 3 (action sequence 3, timestamp_ns 1003): shape (2,) != recorded (1,)",
        ]
    )
    for _ in range(2):
        reads = []
        watch = FrameWatch(lambda step: kinds[step.index % 3].copy())
        with pytest.raises(AssertionError) as failure:
            assert_replay_matches(
                RecordedSteps(fresh_frame_log(9, reads), "/o", "/act"), watch, watch.decode, max_report=4
            )
        assert str(failure.value) == expected
        assert watch.alive == [0] * 9
        assert reads == [0, 1, 2, 3]


def test_exactly_max_report_mismatches_are_all_named():
    reads = []
    watch = FrameWatch(lambda step: np.float32([2.0 if step.index in (1, 2, 4) else 1.0]))
    with pytest.raises(AssertionError) as failure:
        assert_replay_matches(RecordedSteps(fresh_frame_log(5, reads), "/o", "/act"), watch, watch.decode, max_report=3)
    assert str(failure.value) == "\n".join(
        [
            "3 of 5 replayed actions differ from the recording "
            "(byte-exact; pairing: assumed; wrong observation pairing is a possible cause):",
            "  step 1 (action sequence 1, timestamp_ns 1001): max abs error 1",
            "  step 2 (action sequence 2, timestamp_ns 1002): max abs error 1",
            "  step 4 (action sequence 4, timestamp_ns 1004): max abs error 1",
        ]
    )
    assert watch.alive == [0] * 5
    assert reads == [1, 2, 4]


def test_a_passing_replay_keeps_no_earlier_step():
    reads = []
    watch = FrameWatch(lambda step: np.float32([1.0]))
    result = assert_replay_matches(
        RecordedSteps(fresh_frame_log(5, reads), "/o", "/act"), watch, watch.decode, max_report=3
    )
    assert result == ReplayResult(steps=5, skipped=0, max_abs_error=0.0)
    assert watch.alive == [0] * 5
    assert reads == []


def test_max_report_zero_counts_the_mismatches_and_names_no_step():
    reads = []
    watch = FrameWatch(lambda step: np.float32([2.0]))
    with pytest.raises(AssertionError) as failure:
        assert_replay_matches(RecordedSteps(fresh_frame_log(4, reads), "/o", "/act"), watch, watch.decode, max_report=0)
    assert str(failure.value) == (
        "4 of 4 replayed actions differ from the recording "
        "(byte-exact; pairing: assumed; wrong observation pairing is a possible cause):"
    )
    assert watch.alive == [0] * 4
    assert reads == []


def test_a_negative_max_report_is_refused_before_the_replay():
    calls = []
    with pytest.raises(ValueError, match=r"^max_report=-1 is negative$"):
        assert_replay_matches(steps(), calls.append, decode, max_report=-1)
    assert calls == []


@pytest.mark.parametrize(
    "argument, value, message",
    [
        ("max_report", 2.5, "max_report=2.5 is not an integer"),
        ("max_report", float("nan"), "max_report=nan is not an integer"),
        ("max_report", None, "max_report=None is not an integer"),
        ("min_steps", 2.5, "min_steps=2.5 is not an integer"),
        ("min_steps", float("nan"), "min_steps=nan is not an integer"),
        ("min_steps", None, "min_steps=None is not an integer"),
    ],
)
def test_a_count_argument_that_is_not_an_integer_is_refused_before_the_replay(argument, value, message):
    calls = []
    with pytest.raises(TypeError) as failure:
        assert_replay_matches(steps(), calls.append, decode, **{argument: value})
    assert str(failure.value) == message
    assert calls == []


def test_numpy_integers_set_max_report_and_min_steps():
    with pytest.raises(AssertionError) as failure:
        assert_replay_matches(steps(), lambda s: np.float32([0.0]), decode, max_report=np.int64(1))
    assert str(failure.value) == "\n".join(
        [
            "2 of 2 replayed actions differ from the recording "
            "(byte-exact; pairing: assumed; wrong observation pairing is a possible cause):",
            "  step 0 (action sequence 1, timestamp_ns 1001): max abs error 1",
        ]
    )
    with pytest.raises(AssertionError, match=r"^replayed 2 steps, fewer than min_steps=3 "):
        assert_replay_matches(steps(), summed, decode, min_steps=np.int64(3))


def load_template():
    import importlib.util

    path = Path(__file__).resolve().parents[1] / "examples" / "policy_replay" / "test_policy_replay.py"
    spec = importlib.util.spec_from_file_location("policy_replay_template", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


HEADER = {"stamp": {"sec": 0, "nanosec": 0}, "frame_id": ""}
IMAGE_DEFAULTS = {"header": HEADER, "is_bigendian": 0}


def encoded_record(message_class, values):
    from cerulion._typed import _encode_message, _schema_arg

    schemas, name = _schema_arg(message_class, None, "encoded_record")
    return cerulion.Record(bytes(_encode_message(schemas, name, values, 0)))


def test_template_decoders_read_recorded_messages():
    template = load_template()
    from cerulion.msgs.sensor_msgs import Image, JointState

    height, width, pad = 2, 3, 4
    step = width * 3 + pad
    rows = np.arange(height * step, dtype=np.uint8).reshape(height, step)
    image = encoded_record(
        Image,
        {**IMAGE_DEFAULTS, "height": height, "width": width, "step": step, "encoding": "rgb8", "data": rows.reshape(-1)},
    )
    pixels = template.image_array(image)
    assert pixels.shape == (height, width, 3)
    assert pixels.flags.owndata and pixels.flags.writeable
    np.testing.assert_array_equal(pixels.reshape(height, width * 3), rows[:, : width * 3])

    mono = encoded_record(
        Image,
        {**IMAGE_DEFAULTS, "height": 1, "width": 1, "step": 1, "encoding": "mono8", "data": np.zeros(1, np.uint8)},
    )
    with pytest.raises(AssertionError, match="decodes rgb8, the bag has mono8"):
        template.image_array(mono)

    action = encoded_record(
        JointState, {"header": HEADER, "name": b"", "position": [0.5, -1.25], "velocity": [], "effort": []}
    )
    decoded = template.recorded_action(action)
    assert decoded.dtype == np.float64
    np.testing.assert_array_equal(decoded, [0.5, -1.25])


def test_an_infinity_matches_only_an_equal_infinity():
    inf = np.array([np.inf, np.inf], np.float32)
    log = [("/o", synthetic_record(0, [0.0])), ("/act", synthetic_record(0, inf))]
    with pytest.raises(AssertionError, match=r"(?s)1 of 1 .*max abs error inf"):
        assert_replay_matches(
            RecordedSteps(log, "/o", "/act"), lambda s: np.float32([0.0, -np.inf]), decode, rtol=1e-3
        )


def test_max_abs_error_ignores_matched_infinities():
    recorded = np.array([np.inf, 1.0], np.float32)
    log = [("/o", synthetic_record(0, [0.0])), ("/act", synthetic_record(0, recorded))]
    result = assert_replay_matches(
        RecordedSteps(log, "/o", "/act"), lambda s: np.float32([np.inf, 1.5]), decode, atol=1.0
    )
    assert result.max_abs_error == 0.5


def test_rtol_is_relative_to_the_recorded_action():
    # recorded 1.0, replayed 2.0: rtol 0.6 of the recorded value bounds the
    # error at 0.6 (a mismatch); the same rtol of the replayed value would be 1.2.
    log = [("/o", synthetic_record(0, [0.0])), ("/act", synthetic_record(0, [1.0]))]
    with pytest.raises(AssertionError, match="1 of 1"):
        assert_replay_matches(RecordedSteps(log, "/o", "/act"), lambda s: np.float32([2.0]), decode, rtol=0.6)


def test_a_mismatch_report_ignores_matched_infinities():
    recorded = np.array([np.inf, 1.0], np.float32)
    log = [("/o", synthetic_record(0, [0.0])), ("/act", synthetic_record(0, recorded))]
    with pytest.raises(AssertionError, match="max abs error 2$"):
        assert_replay_matches(
            RecordedSteps(log, "/o", "/act"), lambda s: np.float32([np.inf, 3.0]), decode, atol=1.0
        )


def test_nan_on_both_sides_is_a_mismatch_under_a_tolerance_only():
    nan = np.array([np.nan], np.float32)
    log = [("/o", synthetic_record(0, [0.0])), ("/act", synthetic_record(0, nan))]
    with pytest.raises(AssertionError, match="1 of 1"):
        assert_replay_matches(RecordedSteps(log, "/o", "/act"), lambda s: nan.copy(), decode, atol=1.0)
    result = assert_replay_matches(RecordedSteps(log, "/o", "/act"), lambda s: nan.copy(), decode)
    assert (result.steps, result.max_abs_error) == (1, 0.0)


def test_an_exact_mismatch_of_zero_magnitude_says_the_bytes_differ():
    log = [("/o", synthetic_record(0, [0.0])), ("/act", synthetic_record(0, [0.0]))]
    with pytest.raises(AssertionError, match=r"bytes differ \(max abs error 0\)"):
        assert_replay_matches(RecordedSteps(log, "/o", "/act"), lambda s: np.float32([-0.0]), decode)


def timed_record(sequence, values, log_time_ns, dtype=np.float32):
    payload = np.asarray(values, dtype=dtype).tobytes()
    header = struct.pack(
        "<QIIIIQQ", 1, cerulion.WIRE_HEADER_SIZE + len(payload), 0, 0, sequence, log_time_ns, 0
    )
    return cerulion.Record(header + payload, log_time_ns=log_time_ns)


def test_observation_arriving_during_inference_mispairs_without_delay_and_pairs_with_delay():
    # Policy is identity(obs); inference takes 30 ms.
    # t=100ms: obs0=1.0 -> policy starts computing action0=1.0
    # t=120ms: obs1=2.0 arrives while policy is still computing action0
    # t=130ms: action0=1.0 is logged (computed from obs0)
    # t=150ms: action1=2.0 is logged (computed from obs1)
    log = [
        ("/synthetic/obs", timed_record(0, [1.0], 100_000_000)),
        ("/synthetic/obs", timed_record(1, [2.0], 120_000_000)),
        ("/synthetic/action", timed_record(0, [1.0], 130_000_000)),
        ("/synthetic/action", timed_record(1, [2.0], 150_000_000)),
    ]

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        unconfigured_pairs = [
            (s.action.sequence, s.observation["/synthetic/obs"].sequence)
            for s in RecordedSteps(log, "/synthetic/obs", "/synthetic/action")
        ]
    assert len(caught) == 1
    assert unconfigured_pairs == [(0, 1), (1, 1)]

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        unconfigured = RecordedSteps(log, "/synthetic/obs", "/synthetic/action")
        assert unconfigured.pairing == "assumed"
        with pytest.raises(AssertionError) as failure:
            assert_replay_matches(unconfigured, lambda s: decode(s.observation["/synthetic/obs"]), decode)
    assert len(caught) == 1
    assert "observation_delay_ns is not set" in str(caught[0].message)
    assert "pairing: assumed" in str(caught[0].message)
    assert "wrong observation pairing is a possible cause" in str(failure.value)
    assert "step 0 (action sequence 0, timestamp_ns 130000000): max abs error 1" in str(failure.value)

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        delayed_pairs = [
            (s.action.sequence, s.observation["/synthetic/obs"].sequence)
            for s in RecordedSteps(log, "/synthetic/obs", "/synthetic/action", observation_delay_ns=30_000_000)
        ]
        delayed = RecordedSteps(log, "/synthetic/obs", "/synthetic/action", observation_delay_ns=30_000_000)
        assert delayed.pairing == "delay"
        result = assert_replay_matches(delayed, lambda s: decode(s.observation["/synthetic/obs"]), decode)
    assert caught == []
    assert delayed_pairs == [(0, 0), (1, 1)]
    assert result == ReplayResult(steps=2, skipped=0, max_abs_error=0.0, pairing="delay")


def test_observation_delay_ns_pairs_a_real_mcap_bag(tmp_path):
    path = tmp_path / "delayed.mcap"
    with cerulion.create_bag(path) as writer:
        writer.register_topic("/synthetic/obs", "synthetic/Obs", 1)
        writer.register_topic("/synthetic/action", "synthetic/Action", 1)
        writer.write_message("/synthetic/obs", timed_record(0, [1.0], 100_000_000), log_time_ns=100_000_000)
        writer.write_message("/synthetic/obs", timed_record(1, [2.0], 120_000_000), log_time_ns=120_000_000)
        writer.write_message("/synthetic/action", timed_record(0, [1.0], 130_000_000), log_time_ns=130_000_000)
        writer.write_message("/synthetic/action", timed_record(1, [2.0], 150_000_000), log_time_ns=150_000_000)

    with cerulion.open_bag(path) as bag:
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            delayed = recorded_steps(
                bag,
                ["/synthetic/obs"],
                "/synthetic/action",
                observation_delay_ns=30_000_000,
            )
            result = assert_replay_matches(delayed, lambda s: decode(s.observation["/synthetic/obs"]), decode)
    assert caught == []
    assert result == ReplayResult(steps=2, skipped=0, max_abs_error=0.0, pairing="delay")


def test_omitting_observation_delay_warns_once_and_marks_pairing_assumed():
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        it = steps()
        result = assert_replay_matches(it, summed, decode)
    assert len(caught) == 1
    assert result == ReplayResult(steps=2, skipped=1, max_abs_error=0.0, pairing="assumed")


def test_observation_delay_ns_boundary_multitopic_and_zero():
    # Exact boundary (log_time_ns == cutoff) is eligible; cutoff + 1 is not.
    # Duplicate log_time_ns picks the later record in log order.
    # When one topic has no record <= cutoff, the action is skipped.
    log = [
        ("/cam", timed_record(0, [10.0], 100)),
        ("/cam", timed_record(1, [20.0], 100)),
        ("/cam", timed_record(2, [30.0], 101)),
        ("/state", timed_record(0, [1.0], 105)),
        ("/act", timed_record(0, [0.0], 130)),  # cutoff 100: /state has none <= 100 -> skipped
        ("/act", timed_record(1, [31.0], 135)),  # cutoff 105: /cam seq 2 (101), /state seq 0 (105)
    ]
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        it = RecordedSteps(log, ["/cam", "/state"], "/act", observation_delay_ns=np.int64(30))
        paired = list(it)
    assert caught == []
    assert it.skipped == 1
    assert len(paired) == 1
    assert paired[0].observation["/cam"].sequence == 2
    assert paired[0].observation["/state"].sequence == 0

    # Exact boundary with duplicate log_time_ns when both topics are present.
    log_dup = [
        ("/cam", timed_record(0, [10.0], 100)),
        ("/cam", timed_record(1, [20.0], 100)),
        ("/cam", timed_record(2, [30.0], 101)),
        ("/act", timed_record(0, [20.0], 130)),  # cutoff 100 -> picks seq 1, not seq 0 or seq 2
    ]
    it_dup = RecordedSteps(log_dup, "/cam", "/act", observation_delay_ns=30)
    paired_dup = list(it_dup)
    assert [s.observation["/cam"].sequence for s in paired_dup] == [1]

    # observation_delay_ns=0 is explicitly configured: no warning, pairing="delay".
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        it_zero = RecordedSteps(log_dup, "/cam", "/act", observation_delay_ns=0)
        paired_zero = list(it_zero)
    assert caught == []
    assert it_zero.pairing == "delay"
    assert [s.observation["/cam"].sequence for s in paired_zero] == [2]


def test_observation_delay_ns_mismatch_message_names_wrong_pairing():
    log = [
        ("/o", timed_record(0, [1.0], 100)),
        ("/act", timed_record(0, [1.0], 130)),
    ]
    with pytest.raises(AssertionError) as failure:
        assert_replay_matches(
            RecordedSteps(log, "/o", "/act", observation_delay_ns=30),
            lambda s: np.float32([2.0]),
            decode,
        )
    assert str(failure.value) == "\n".join(
        [
            "1 of 1 replayed actions differ from the recording "
            "(byte-exact; pairing: delay; wrong observation pairing is a possible cause):",
            "  step 0 (action sequence 0, timestamp_ns 130): max abs error 1",
        ]
    )


@pytest.mark.parametrize("bad", [2.5, float("nan"), "10", True, False])
def test_non_integer_observation_delay_ns_is_refused_without_warning(bad):
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        with pytest.raises(TypeError, match="observation_delay_ns=.* is not an integer"):
            RecordedSteps([], "/o", "/act", observation_delay_ns=bad)
    assert caught == []


def test_negative_observation_delay_ns_is_refused_without_warning():
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        with pytest.raises(ValueError, match=r"^observation_delay_ns=-1 is negative$"):
            RecordedSteps([], "/o", "/act", observation_delay_ns=-1)
    assert caught == []


def test_observation_delay_ns_prunes_earlier_frames_outside_window():
    def delayed_stream(count):
        for i in range(count):
            t = (i + 1) * 100
            yield "/o", timed_record(i, [float(i)], t)
            yield "/act", timed_record(i, [float(i)], t + 30)

    watch = FrameWatch(lambda step: decode(step.observation["/o"]))
    result = assert_replay_matches(
        RecordedSteps(delayed_stream(6), "/o", "/act", observation_delay_ns=30),
        watch,
        watch.decode,
    )
    assert result == ReplayResult(steps=6, skipped=0, max_abs_error=0.0, pairing="delay")
    assert watch.alive == [0] * 6


def test_observation_delay_ns_prunes_frames_during_idle_gaps_between_actions():
    refs = []
    peak_alive = 0

    def idle_burst():
        nonlocal peak_alive
        # 20 frames spaced 10 ns apart with a 20 ns delay, and only one action at the end.
        # At any point, only the anchor at/before (t - 20) and frames in (t - 20, t] stay live (<= 3).
        for i in range(20):
            rec = timed_record(i, [float(i)], (i + 1) * 10)
            refs.append(weakref.ref(rec))
            yield "/o", rec
            del rec
            gc.collect()
            peak_alive = max(peak_alive, sum(ref() is not None for ref in refs))
        yield "/act", timed_record(0, [17.0], 200)

    paired = list(RecordedSteps(idle_burst(), "/o", "/act", observation_delay_ns=20))
    assert len(paired) == 1
    # action at t=200 with delay=20 -> cutoff=180 -> obs seq 17 (t=180)
    assert paired[0].observation["/o"].sequence == 17
    assert peak_alive <= 3


def write_timed_bag(path, rows):
    """Write ``(topic, sequence, log_time_ns)`` rows to an MCAP bag in the given file order."""
    with cerulion.create_bag(path) as writer:
        writer.register_topic("/o", "synthetic/Obs", 1)
        writer.register_topic("/a", "synthetic/Action", 1)
        for topic, sequence, log_time_ns in rows:
            writer.write_message(topic, timed_record(sequence, [float(sequence)], log_time_ns), log_time_ns=log_time_ns)


def bag_pairs(path, delay):
    with cerulion.open_bag(path) as bag:
        steps_iter = recorded_steps(bag, ["/o"], "/a", observation_delay_ns=delay)
        pairs = [
            (s.action.sequence, s.action.log_time_ns, s.observation["/o"].sequence, s.observation["/o"].log_time_ns)
            for s in steps_iter
        ]
    return pairs, steps_iter.skipped


def test_observation_delay_ns_pairs_decreasing_observation_log_times_from_a_bag(tmp_path):
    # File order /o at 200, 300, 100, then /a at 200; delay 50, cutoff 150.
    # Only seq 2 at 100 is eligible, so the action pairs it.
    path = tmp_path / "decreasing.mcap"
    write_timed_bag(path, [("/o", 0, 200), ("/o", 1, 300), ("/o", 2, 100), ("/a", 0, 200)])
    assert bag_pairs(path, 50) == ([(0, 200, 2, 100)], 0)


def test_observation_delay_ns_keeps_observations_for_an_action_logged_before_a_newer_observation(tmp_path):
    # File order /o at 100, /a at 100, /o at 150, /a at 140; delay 0.
    # Action at 140 pairs /o at 100, because /o at 150 is after its cutoff 140.
    path = tmp_path / "late_observation.mcap"
    write_timed_bag(path, [("/o", 0, 100), ("/a", 0, 100), ("/o", 1, 150), ("/a", 1, 140)])
    assert bag_pairs(path, 0) == ([(0, 100, 0, 100), (1, 140, 0, 100)], 0)


def test_observation_delay_ns_reads_back_observations_for_an_action_whose_log_time_goes_back(tmp_path):
    # Observations at 10..200 every 10, action at 200, then action at 50; delay 0.
    # The action at 200 moves the observations before 200 out of memory; the
    # action at 50 still pairs the observation at 50.
    rows = [("/o", i, (i + 1) * 10) for i in range(20)]
    rows += [("/a", 0, 200), ("/a", 1, 50)]
    path = tmp_path / "going_back.mcap"
    write_timed_bag(path, rows)
    assert bag_pairs(path, 0) == ([(0, 200, 19, 200), (1, 50, 4, 50)], 0)


def test_bool_max_report_and_min_steps_count_as_integers():
    with pytest.raises(AssertionError) as failure:
        assert_replay_matches(steps(), lambda s: np.float32([0.0]), decode, max_report=True)
    lines = str(failure.value).splitlines()
    assert lines[0].startswith("2 of 2 replayed actions differ")
    assert [line.split(" (")[0].strip() for line in lines[1:]] == ["step 0"]
    with pytest.raises(AssertionError) as failure:
        assert_replay_matches(steps(), lambda s: np.float32([0.0]), decode, max_report=False)
    assert len(str(failure.value).splitlines()) == 1
    assert assert_replay_matches(steps(), summed, decode, min_steps=True).steps == 2


def test_observation_delay_ns_out_of_order_insert_before_unspilled_boundary_spills_without_rescan():
    # Ordered prefix advances _unspilled_from; then an out-of-order observation
    # arrives before the spilled boundary, followed by ordered observations and
    # an action whose cutoff selects that out-of-order observation.
    log = [
        ("/o", timed_record(0, [0.0], 100)),
        ("/o", timed_record(1, [1.0], 200)),
        ("/o", timed_record(2, [2.0], 300)),
        ("/o", timed_record(3, [3.0], 150)),  # inserts before _unspilled_from
        ("/o", timed_record(4, [4.0], 400)),
        ("/a", timed_record(0, [3.0], 170)),  # delay 20 -> cutoff 150 -> pairs seq 3
        ("/a", timed_record(1, [4.0], 420)),  # delay 20 -> cutoff 400 -> pairs seq 4
    ]
    it = RecordedSteps(log, "/o", "/a", observation_delay_ns=20)
    paired = list(it)
    assert [(s.action.sequence, s.observation["/o"].sequence) for s in paired] == [(0, 3), (1, 4)]
    assert it._history == {}
    assert it._dropped_ns == {}
    assert it._latest == {}


def test_observation_delay_ns_ordered_replay_keeps_bounded_storage(tmp_path):
    # 2000 observations of 2 KiB, each followed by an action 300 ns later; delay 300.
    # Each action pairs the observation with the same sequence. Only the newest
    # observation stays in memory, and no temporary file is opened.
    path = tmp_path / "ordered.mcap"
    payload = [0.0] * 512
    with cerulion.create_bag(path) as writer:
        writer.register_topic("/o", "synthetic/Obs", 1)
        writer.register_topic("/a", "synthetic/Action", 1)
        for i in range(2000):
            writer.write_message("/o", timed_record(i, payload, i * 1000), log_time_ns=i * 1000)
            writer.write_message("/a", timed_record(i, [float(i)], i * 1000 + 300), log_time_ns=i * 1000 + 300)
    most_kept = 0
    pairs = []
    with cerulion.open_bag(path) as bag:
        it = recorded_steps(bag, ["/o"], "/a", observation_delay_ns=300)
        for step in it:
            pairs.append((step.action.sequence, step.observation["/o"].sequence))
            most_kept = max(most_kept, len(it._history["/o"]))
    assert pairs == [(i, i) for i in range(2000)]
    assert most_kept == 1
    assert not hasattr(it, "_spilled")


def brute_force_pairs(rows, delay):
    """Pairs from the definition: each action pairs the observation before it in
    file order with the greatest ``(log_time_ns, file position)`` at or before
    its cutoff; otherwise it is skipped."""
    seen = []
    pairs = []
    skipped = 0
    for topic, sequence, log_time_ns in rows:
        if topic == "/o":
            seen.append((log_time_ns, len(seen), sequence))
            continue
        cutoff = log_time_ns - delay
        eligible = [entry for entry in seen if entry[0] <= cutoff]
        if not eligible:
            skipped += 1
            continue
        best = max(eligible)
        pairs.append((sequence, log_time_ns, best[2], best[0]))
    return pairs, skipped


def test_observation_delay_ns_matches_brute_force_on_seeded_shuffled_bags(tmp_path):
    rng = random.Random(1676)
    for case in range(300):
        rows = []
        clock = 0
        for i in range(rng.randint(1, 40)):
            clock += rng.randint(0, 50)
            rows.append(("/o", len(rows), clock))
            if rng.random() < 0.6:
                rows.append(("/a", len(rows), max(0, clock + rng.randint(-60, 60))))
        # Shuffle file order independently of log time, keeping every row.
        rng.shuffle(rows)
        delay = rng.choice([0, 10, 30, 80])
        path = tmp_path / f"shuffled_{case}.mcap"
        write_timed_bag(path, rows)
        assert bag_pairs(path, delay) == brute_force_pairs(rows, delay), (case, rows, delay)


def test_observation_delay_ns_interleaved_backdated_action_uses_kept_window_without_reread():
    # After earlier observations are dropped, a newer observation at t=350
    # advances _horizon to 350 while keeping t=300 in _history. An interleaved
    # action at t=340 (delay 20, cutoff 320 < _horizon - delay = 330) still has
    # its exact answer (t=300 > max dropped 200) in _history, so a one-shot
    # iterator must pair it without rereading or raising ValueError.
    def one_shot():
        yield "/o", timed_record(0, [0.0], 100)
        yield "/o", timed_record(1, [1.0], 200)
        yield "/o", timed_record(2, [2.0], 300)
        yield "/o", timed_record(3, [3.0], 350)
        yield "/a", timed_record(0, [2.0], 340)

    paired = list(RecordedSteps(one_shot(), "/o", "/a", observation_delay_ns=20))
    assert [(s.action.sequence, s.observation["/o"].sequence) for s in paired] == [(0, 2)]


def test_observation_delay_ns_zero_drops_superseded_frames_on_frozen_timestamp():
    # Repeated observations sharing a frozen timestamp with zero delay must
    # drop superseded frames immediately rather than retaining every payload.
    refs = []
    peak_alive = 0

    def frozen_stream():
        nonlocal peak_alive
        for i in range(20):
            rec = timed_record(i, [float(i)], 100)
            refs.append(weakref.ref(rec))
            yield "/o", rec
            del rec
            gc.collect()
            peak_alive = max(peak_alive, sum(ref() is not None for ref in refs))
        yield "/a", timed_record(0, [19.0], 100)

    paired = list(RecordedSteps(frozen_stream(), "/o", "/a", observation_delay_ns=0))
    assert [(s.action.sequence, s.observation["/o"].sequence) for s in paired] == [(0, 19)]
    assert peak_alive == 1


GREPTILE_CLOCK_RESET = [
    ("/o", 0, 10000),
    ("/o", 1, 100),
    ("/o", 2, 200),
    ("/a", 0, 230),
    ("/o", 3, 300),
    ("/a", 1, 330),
]


def test_observation_delay_ns_pairs_after_a_clock_reset_from_a_bag(tmp_path):
    # Observations at 10000, 100, 200, action at 230, observation at 300,
    # action at 330; delay 100. The actions pair the observations at 100 and 200.
    path = tmp_path / "clock_reset.mcap"
    write_timed_bag(path, GREPTILE_CLOCK_RESET)
    assert bag_pairs(path, 100) == ([(0, 230, 1, 100), (1, 330, 2, 200)], 0)


def test_observation_delay_ns_pairs_after_a_clock_reset_from_a_generator():
    # The same records from a one-shot iterator, which cannot be read again.
    def one_shot():
        for topic, sequence, log_time_ns in GREPTILE_CLOCK_RESET:
            yield topic, timed_record(sequence, [float(sequence)], log_time_ns)

    steps_iter = RecordedSteps(one_shot(), "/o", "/a", observation_delay_ns=100)
    paired = [
        (s.action.sequence, s.action.log_time_ns, s.observation["/o"].sequence, s.observation["/o"].log_time_ns)
        for s in steps_iter
    ]
    assert paired == [(0, 230, 1, 100), (1, 330, 2, 200)]
    assert steps_iter.skipped == 0


class CountingBag:
    """Wraps an open bag and counts the calls to messages."""

    def __init__(self, bag):
        self.bag = bag
        self.calls = 0

    def messages(self, topics):
        self.calls += 1
        return self.bag.messages(topics)


def test_observation_delay_ns_reads_a_bag_once_after_a_future_dated_first_observation(tmp_path):
    # One observation dated far in the future, then 1500 ordered pairs with
    # delay 0. Each action pairs the observation with the same log time. The
    # bag is read once: no action reads earlier records again.
    rows = [("/o", 0, 10**12)]
    for i in range(1500):
        t = (i + 1) * 1000
        rows.append(("/o", i + 1, t))
        rows.append(("/a", i, t))
    path = tmp_path / "future_first.mcap"
    write_timed_bag(path, rows)
    expected = [(i, (i + 1) * 1000, i + 1, (i + 1) * 1000) for i in range(1500)]
    most_kept = 0
    with cerulion.open_bag(path) as bag:
        counting = CountingBag(bag)
        steps_iter = recorded_steps(counting, ["/o"], "/a", observation_delay_ns=0)
        pairs = []
        for s in steps_iter:
            pairs.append(
                (s.action.sequence, s.action.log_time_ns, s.observation["/o"].sequence, s.observation["/o"].log_time_ns)
            )
            most_kept = max(most_kept, len(steps_iter._history["/o"]))
    assert pairs == expected
    assert steps_iter.skipped == 0
    assert counting.calls == 1
    assert most_kept <= 2


def bag_pairs_counting(bag, delay):
    steps_iter = recorded_steps(bag, ["/o"], "/a", observation_delay_ns=delay)
    pairs = [
        (s.action.sequence, s.action.log_time_ns, s.observation["/o"].sequence, s.observation["/o"].log_time_ns)
        for s in steps_iter
    ]
    return pairs, steps_iter.skipped


def test_observation_delay_ns_reads_a_bag_again_once_for_actions_whose_log_time_goes_back(tmp_path):
    # 1500 ordered pairs, then 750 actions whose log time walks back through
    # the stream; delay 0. Earlier observations are read again once, and every
    # action pairs the observation with the same log time.
    rows = []
    for i in range(1500):
        rows.append(("/o", i, i * 1000))
        rows.append(("/a", i, i * 1000))
    back = [(1500 - 2 * j) * 1000 for j in range(750)]
    for j, t in enumerate(back):
        rows.append(("/a", 1500 + j, t))
    path = tmp_path / "going_back_many.mcap"
    write_timed_bag(path, rows)
    expected = [(i, i * 1000, i, i * 1000) for i in range(1500)]
    expected += [(1500 + j, t, min(t // 1000, 1499), min(t, 1499000)) for j, t in enumerate(back)]
    with cerulion.open_bag(path) as bag:
        counting = CountingBag(bag)
        pairs, skipped = bag_pairs_counting(counting, 0)
    assert pairs == expected
    assert skipped == 0
    # One scan answers the first backdated action, and one rebuild serves the
    # backdated actions after it.
    assert counting.calls == 3


def test_observation_delay_ns_one_shot_iterator_raises_only_for_a_released_observation():
    # Observations at 10..200 every 10, action at 200, then action at 50; delay 0.
    # The action at 200 releases the observations before 200, so the action at
    # 50 needs a released observation and raises ValueError.
    def released():
        for i in range(20):
            yield "/o", timed_record(i, [float(i)], (i + 1) * 10)
        yield "/a", timed_record(0, [0.0], 200)
        yield "/a", timed_record(1, [1.0], 50)

    with pytest.raises(ValueError, match="needs an observation that was released"):
        list(RecordedSteps(released(), "/o", "/a", observation_delay_ns=0))

    # The same stream, but the last action at 5 is before every observation.
    # No observation can pair it, so it is skipped instead of raising.
    def skipped_action():
        for i in range(20):
            yield "/o", timed_record(i, [float(i)], (i + 1) * 10)
        yield "/a", timed_record(0, [0.0], 200)
        yield "/a", timed_record(1, [1.0], 5)

    steps_iter = RecordedSteps(skipped_action(), "/o", "/a", observation_delay_ns=0)
    paired = [(s.action.sequence, s.observation["/o"].sequence) for s in steps_iter]
    assert paired == [(0, 19)]
    assert steps_iter.skipped == 1


def test_observation_delay_ns_releases_observations_again_after_a_backdated_action(tmp_path):
    # 1000 ordered pairs, one action whose log time goes back to the start, then
    # 1000 more ordered pairs; delay 300. After the backdated action, later
    # observations are released again as log times advance, so only a few
    # observations stay in memory.
    rows = []
    for i in range(1000):
        rows.append(("/o", i, i * 1000))
        rows.append(("/a", i, i * 1000 + 300))
    rows.append(("/a", 1000, 300))
    for i in range(1000, 2000):
        rows.append(("/o", i, i * 1000))
        rows.append(("/a", i + 1, i * 1000 + 300))
    path = tmp_path / "backdated_then_ordered.mcap"
    write_timed_bag(path, rows)
    most_kept = 0
    steps = 0
    with cerulion.open_bag(path) as bag:
        steps_iter = recorded_steps(bag, ["/o"], "/a", observation_delay_ns=300)
        for step in steps_iter:
            steps += 1
            assert step.observation["/o"].log_time_ns == step.action.log_time_ns - 300
            most_kept = max(most_kept, len(steps_iter._history["/o"]))
    assert steps == 2001
    assert most_kept <= 3


def test_observation_delay_ns_rebuilds_history_once_for_actions_that_keep_going_back(tmp_path):
    # 1000 ordered pairs, then actions whose log time walks back to the start;
    # delay 0. The first backdated action scans the earlier records, the next
    # rebuilds them, and the rest are answered from memory.
    rows = []
    for i in range(1000):
        rows.append(("/o", i, i * 1000))
        rows.append(("/a", i, i * 1000))
    back = [(999 - 2 * j) * 1000 for j in range(400)]
    for j, t in enumerate(back):
        rows.append(("/a", 1000 + j, t))
    path = tmp_path / "keeps_going_back.mcap"
    write_timed_bag(path, rows)
    with cerulion.open_bag(path) as bag:
        counting = CountingBag(bag)
        pairs, skipped = bag_pairs_counting(counting, 0)
    assert pairs[1000:] == [(1000 + j, t, t // 1000, t) for j, t in enumerate(back)]
    assert len(pairs) == 1400
    assert skipped == 0
    assert counting.calls == 3


def test_observation_delay_ns_handles_u64_timestamps_at_or_above_2_to_63():
    # log_time_ns is unsigned 64-bit; releasing observations at or above 2**63
    # must not overflow _dropped_ns.
    base = 1 << 63
    log = [
        ("/o", timed_record(0, [0.0], base)),
        ("/o", timed_record(1, [1.0], base + 100)),
        ("/o", timed_record(2, [2.0], base + 200)),
        ("/a", timed_record(0, [2.0], base + 250)),
    ]
    paired = list(RecordedSteps(log, "/o", "/a", observation_delay_ns=50))
    assert [(s.action.sequence, s.observation["/o"].sequence) for s in paired] == [(0, 2)]


def test_observation_delay_ns_rebuilds_history_once_for_rising_actions_after_clock_reset(tmp_path):
    # 1000 ordered pairs, then 400 actions whose log times start back near 0
    # and rise through the stream; delay 0. The first backdated action scans
    # once, the second rebuilds the history once, and the rest pair from memory
    # without rescanning the bag on every action.
    rows = []
    for i in range(1000):
        rows.append(("/o", i, i * 1000))
        rows.append(("/a", i, i * 1000))
    rising = [(2 * j) * 1000 for j in range(400)]
    for j, t in enumerate(rising):
        rows.append(("/a", 1000 + j, t))
    path = tmp_path / "rising_after_reset.mcap"
    write_timed_bag(path, rows)
    with cerulion.open_bag(path) as bag:
        counting = CountingBag(bag)
        pairs, skipped = bag_pairs_counting(counting, 0)
    assert pairs[1000:] == [(1000 + j, t, t // 1000, t) for j, t in enumerate(rising)]
    assert len(pairs) == 1400
    assert skipped == 0
    assert counting.calls == 3


def test_observation_delay_ns_reads_a_bag_again_a_bounded_number_of_times_for_alternating_backdated_actions(
    tmp_path,
):
    # 8000 ordered pairs with delay 0, and after every 10 pairs one more action
    # whose log time goes back 5 observations. The first such action scans the
    # earlier records once and the second rebuilds the history once. After the
    # rebuild, observations within that look-back stay in memory, so every later
    # backdated action is paired from memory and the bag is not read again.
    rows = []
    expected = []
    for i in range(8000):
        rows.append(("/o", i, i * 1000))
        rows.append(("/a", i, i * 1000))
        expected.append((i, i * 1000, i, i * 1000))
        if i % 10 == 9:
            t = max(0, (i - 5) * 1000)
            rows.append(("/a", 8000 + i, t))
            expected.append((8000 + i, t, t // 1000, t))
    path = tmp_path / "alternating_backdated.mcap"
    write_timed_bag(path, rows)
    most_kept = 0
    with cerulion.open_bag(path) as bag:
        counting = CountingBag(bag)
        steps_iter = recorded_steps(counting, ["/o"], "/a", observation_delay_ns=0)
        pairs = []
        for s in steps_iter:
            pairs.append(
                (s.action.sequence, s.action.log_time_ns, s.observation["/o"].sequence, s.observation["/o"].log_time_ns)
            )
            most_kept = max(most_kept, len(steps_iter._history["/o"]))
    assert pairs == expected
    assert steps_iter.skipped == 0
    assert counting.calls == 3
    # The look-back covers the 5 observations each backdated action reaches, so
    # memory stays bounded while log times advance between them.
    assert most_kept <= 20


def test_observation_delay_ns_reads_a_bag_again_once_per_doubling_of_the_look_back(tmp_path):
    # 8000 ordered pairs with delay 0, and after every 10 pairs one more action
    # backdated to near the start. Each rebuild at least doubles the look-back,
    # so the number of reads grows with the logarithm of the recording, not
    # with the number of backdated actions.
    rows = []
    for i in range(8000):
        rows.append(("/o", i, i * 1000))
        rows.append(("/a", i, i * 1000))
        if i % 10 == 9:
            rows.append(("/a", 8000 + i, 2000))
    path = tmp_path / "repeated_far_backdated.mcap"
    write_timed_bag(path, rows)
    with cerulion.open_bag(path) as bag:
        counting = CountingBag(bag)
        pairs, skipped = bag_pairs_counting(counting, 0)
    far = [p for p in pairs if p[0] >= 8000]
    assert len(far) == 800
    assert all(p[3] == 2000 for p in far)
    assert skipped == 0
    assert counting.calls <= 14


def test_observation_delay_ns_skipped_startup_action_does_not_inflate_lookback(tmp_path):
    # A skipped startup action stamped far in the future before a clock reset
    # must not anchor _drop_ref and inflate _lookback on later short backdates.
    rows = [("/a", 0, 10**12)]
    for i in range(200):
        rows.append(("/o", i, (i + 1) * 1000))
        rows.append(("/a", i + 1, (i + 1) * 1000))
        if i in (20, 40):
            rows.append(("/a", 1000 + i, (i - 4) * 1000))
    path = tmp_path / "skipped_future_action.mcap"
    write_timed_bag(path, rows)
    kept_after_recovery = 0
    with cerulion.open_bag(path) as bag:
        steps_iter = recorded_steps(bag, ["/o"], "/a", observation_delay_ns=0)
        for step in steps_iter:
            if 50 <= step.action.sequence < 1000:
                kept_after_recovery = max(kept_after_recovery, len(steps_iter._history["/o"]))
    assert steps_iter.skipped == 1
    assert kept_after_recovery <= 10


def test_observation_delay_ns_future_dated_observation_does_not_pin_the_look_back(tmp_path):
    # Observations at 10**12, 100, 200 and 300, then actions at 100 and 200,
    # delay 0, then 4000 ordered pairs. The second action rebuilds the history.
    # The look-back it needs reaches back only to 200 on the timeline that
    # follows, so the ordered tail must not stay in memory.
    rows = [("/o", 0, 10**12), ("/o", 1, 100), ("/o", 2, 200), ("/o", 3, 300)]
    rows += [("/a", 0, 100), ("/a", 1, 200)]
    for i in range(4000):
        t = 400 + i * 1000
        rows.append(("/o", 4 + i, t))
        rows.append(("/a", 2 + i, t))
    path = tmp_path / "future_first_then_backdated.mcap"
    write_timed_bag(path, rows)
    most_kept = 0
    steps = 0
    with cerulion.open_bag(path) as bag:
        steps_iter = recorded_steps(bag, ["/o"], "/a", observation_delay_ns=0)
        for step in steps_iter:
            steps += 1
            assert step.observation["/o"].log_time_ns == step.action.log_time_ns
            if step.action.sequence >= 2000:
                most_kept = max(most_kept, len(steps_iter._history["/o"]))
    assert steps == 4002
    assert steps_iter.skipped == 0
    assert most_kept <= 4


def test_observation_delay_ns_ordered_replay_bounds_dropped_timestamps(tmp_path):
    # 6000 ordered pairs, delay 0. Each action pairs the observation with the
    # same sequence. Dropped log times kept for backdated detection must stay
    # bounded too, not only the observations in memory.
    rows = []
    for i in range(6000):
        rows.append(("/o", i, i * 1000))
        rows.append(("/a", i, i * 1000))
    path = tmp_path / "ordered_dropped.mcap"
    write_timed_bag(path, rows)
    most_retained = 0
    pairs = []
    with cerulion.open_bag(path) as bag:
        it = recorded_steps(bag, ["/o"], "/a", observation_delay_ns=0)
        for step in it:
            pairs.append((step.action.sequence, step.observation["/o"].sequence))
            retained = len(it._history["/o"]) + len(it._dropped_ns["/o"])
            most_retained = max(most_retained, retained)
    assert pairs == [(i, i) for i in range(6000)]
    assert most_retained <= 8


def test_observation_delay_ns_older_observation_after_pruned_drops_pairs_from_a_bag(tmp_path):
    # Ordered observations at 10..200 every 10, action at 200, then an
    # observation at 55 logged late, then actions at 58 and 50; delay 0.
    # The action at 58 pairs the late observation at 55, which is newer than
    # the observation at 50 and older than the observation at 60. The action
    # at 50 pairs the observation at 50.
    rows = [("/o", i, (i + 1) * 10) for i in range(20)]
    rows += [("/a", 0, 200), ("/o", 20, 55), ("/a", 1, 58), ("/a", 2, 50)]
    path = tmp_path / "late_older_observation.mcap"
    write_timed_bag(path, rows)
    assert bag_pairs(path, 0) == (
        [(0, 200, 19, 200), (1, 58, 20, 55), (2, 50, 4, 50)],
        0,
    )


def test_observation_delay_ns_repeated_late_observations_do_not_reread_when_actions_pair_from_memory(
    tmp_path,
):
    # Repeated timestamp inversions on observations after dropped timestamps
    # have been pruned must not trigger prefix rereads when every action pairs
    # from memory.
    rows = [("/o", 0, 10), ("/o", 1, 20), ("/o", 2, 30), ("/o", 3, 40)]
    seq = 4
    for i in range(1, 201):
        t_high = i * 1000 + 500
        t_late = i * 1000 + 100
        rows.append(("/o", seq, t_high))
        seq += 1
        rows.append(("/o", seq, t_late))
        seq += 1
        rows.append(("/a", i, t_high))
    path = tmp_path / "repeated_late_obs.mcap"
    write_timed_bag(path, rows)
    reads = 0
    with cerulion.open_bag(path) as bag:
        class CountingBag:
            def messages(self, topics):
                nonlocal reads
                reads += 1
                return bag.messages(topics)

        steps = list(recorded_steps(CountingBag(), ["/o"], "/a", observation_delay_ns=0))
    assert len(steps) == 200
    assert reads == 1
    assert all(step.observation["/o"].log_time_ns == step.action.log_time_ns for step in steps)


def test_observation_delay_ns_pruned_dropped_observation_beats_late_older_observation(tmp_path):
    # Observations at 10..200 every 10, action at 200 (drops and prunes 10..190),
    # then a late observation at 55 followed by an action at 65; delay 0.
    # The dropped observation at 60 is newer than 55 and <= 65, so the action
    # at 65 must pair with 60, not 55.
    rows = [("/o", i, (i + 1) * 10) for i in range(20)]
    rows += [("/a", 0, 200), ("/o", 20, 55), ("/a", 1, 65)]
    path = tmp_path / "pruned_beats_late.mcap"
    write_timed_bag(path, rows)
    assert bag_pairs(path, 0) == (
        [(0, 200, 19, 200), (1, 65, 5, 60)],
        0,
    )


def test_observation_delay_ns_late_observations_that_already_pair_do_not_reload_earlier_frames(
    tmp_path,
):
    # 2000 ordered observations at 10..20000, action at 20000, then late
    # (obs 55, act 58) and (obs 56, act 59) with delay 0. Neither late action
    # needs a released observation, so neither may invoke _restore to reload
    # earlier frames into memory.
    rows = [("/o", i, (i + 1) * 10) for i in range(2000)]
    rows += [("/a", 0, 20000), ("/o", 2000, 55), ("/a", 1, 58), ("/o", 2001, 56), ("/a", 2, 59)]
    path = tmp_path / "late_no_reload.mcap"
    write_timed_bag(path, rows)
    reads = 0
    hist_lens = []
    paired = []
    with cerulion.open_bag(path) as bag:
        class CountingBag:
            def messages(self, topics):
                nonlocal reads
                reads += 1
                return bag.messages(topics)

        steps_iter = recorded_steps(CountingBag(), ["/o"], "/a", observation_delay_ns=0)
        for step in steps_iter:
            paired.append((step.action.log_time_ns, step.observation["/o"].log_time_ns))
            hist_lens.append(len(steps_iter._history["/o"]))
    assert paired == [(20000, 20000), (58, 55), (59, 56)]
    assert reads == 2
    assert max(hist_lens) <= 4


def test_observation_delay_ns_positive_delay_drops_superseded_frames_on_frozen_timestamp():
    # Repeated observations sharing a frozen timestamp with positive delay must
    # replace the superseded equal-timestamp frame immediately rather than
    # retaining every frame in _history.
    max_hist = 0
    steps_iter = None

    def frozen_stream():
        nonlocal max_hist
        for i in range(5000):
            yield "/o", timed_record(i, [float(i)], 1000)
            if steps_iter is not None:
                max_hist = max(max_hist, len(steps_iter._history["/o"]))
        yield "/a", timed_record(0, [4999.0], 1100)

    steps_iter = RecordedSteps(frozen_stream(), "/o", "/a", observation_delay_ns=100)
    paired = list(steps_iter)
    assert [(s.action.sequence, s.observation["/o"].sequence) for s in paired] == [(0, 4999)]
    assert max_hist == 1


def test_observation_delay_ns_one_shot_ordered_replay_bounds_dropped_timestamps():
    # Ordered distinct obs/act pairs on a one-shot generator with positive
    # delay must keep _dropped_ns bounded in O(1), not O(N).
    def one_shot():
        for i in range(5000):
            t = (i + 1) * 1000
            yield "/o", timed_record(i, [float(i)], t)
            yield "/a", timed_record(i, [float(i)], t + 100)

    steps_iter = RecordedSteps(one_shot(), "/o", "/a", observation_delay_ns=100)
    max_dropped_len = 0
    count = 0
    for step in steps_iter:
        count += 1
        assert step.observation["/o"].sequence == step.action.sequence
        max_dropped_len = max(max_dropped_len, len(steps_iter._dropped_ns["/o"]))
    assert count == 5000
    assert max_dropped_len <= 2


def test_observation_delay_ns_clock_reset_across_pruned_gaps_bounds_prefix_scans(tmp_path):
    # After 500 observations at 10..5000 (pruning _dropped_ns), a clock reset
    # streams 200 (obs, act) pairs landing in distinct gaps (15/18, 25/28, ...).
    # The first gap scans in O(1) memory; the second gap restores compact 8-byte
    # dropped timestamps so the remaining 198 actions pair from memory with zero
    # further rereads and no payload reload.
    rows = [("/o", i, (i + 1) * 10) for i in range(500)]
    rows.append(("/a", 0, 5000))
    for i in range(1, 201):
        rows.append(("/o", 500 + i, i * 10 + 5))
        rows.append(("/a", i, i * 10 + 8))
    path = tmp_path / "clock_reset_pruned_gaps.mcap"
    write_timed_bag(path, rows)
    reads = 0
    max_hist = 0
    steps = []
    with cerulion.open_bag(path) as bag:
        class CountingBag:
            def messages(self, topics):
                nonlocal reads
                reads += 1
                return bag.messages(topics)

        steps_iter = recorded_steps(CountingBag(), ["/o"], "/a", observation_delay_ns=0)
        for step in steps_iter:
            steps.append((step.action.log_time_ns, step.observation["/o"].log_time_ns))
            max_hist = max(max_hist, len(steps_iter._history["/o"]))
    assert len(steps) == 201
    assert steps[0] == (5000, 5000)
    assert steps[1:] == [(i * 10 + 8, i * 10 + 5) for i in range(1, 201)]
    assert reads == 3
    assert max_hist <= 3


def test_observation_delay_ns_single_late_pair_keeps_dropped_index_and_scan_memory_bounded():
    # After 20,000 ordered observations and an action at 200,000, one late
    # (obs=55, act=58) pair already in memory must verify in O(1) memory
    # without collecting prefix timestamps into Python sets or _dropped_ns.
    import tracemalloc

    n = 20_000
    records = [("/o", timed_record(i, [float(i)], (i + 1) * 10)) for i in range(n)]
    records.append(("/a", timed_record(0, [float(n)], n * 10)))
    records.append(("/o", timed_record(n, [55.0], 55)))
    records.append(("/a", timed_record(1, [55.0], 58)))
    max_dropped_len = 0
    paired = []
    tracemalloc.start()
    try:
        steps_iter = RecordedSteps(records, ["/o"], "/a", observation_delay_ns=0)
        for step in steps_iter:
            paired.append((step.action.log_time_ns, step.observation["/o"].log_time_ns))
            max_dropped_len = max(max_dropped_len, len(steps_iter._dropped_ns["/o"]))
        _, peak_bytes = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()
    assert paired == [(n * 10, n * 10), (58, 55)]
    assert max_dropped_len <= 2
    assert peak_bytes < 64 * 1024


def test_observation_delay_ns_one_shot_pairs_a_kept_observation_after_pruned_drops():
    # One-shot records, delay 80. Action 22 at 144 has cutoff 64 and pairs
    # observation 12 at 53, which is still in history. No released observation
    # is newer than 53 and at or before 64, so the replay must not raise.
    rows = [('/o', 1, 31), ('/o', 25, 174), ('/a', 18, 148), ('/o', 19, 149), ('/a', 4, 72), ('/o', 14, 93), ('/a', 28, 182), ('/o', 5, 22), ('/o', 30, 254), ('/o', 7, 71), ('/o', 26, 193), ('/a', 11, 39), ('/o', 32, 267), ('/o', 16, 142), ('/a', 15, 80), ('/a', 31, 279), ('/o', 12, 53), ('/o', 17, 171), ('/o', 24, 203), ('/o', 10, 19), ('/a', 13, 8), ('/a', 6, 0), ('/o', 0, 0), ('/a', 8, 17), ('/o', 23, 174), ('/a', 22, 144), ('/a', 20, 78), ('/o', 3, 27), ('/o', 27, 179), ('/o', 21, 197), ('/o', 9, 34), ('/o', 29, 228), ('/a', 2, 20)]

    def one_shot():
        for topic, sequence, log_time_ns in rows:
            yield topic, timed_record(sequence, [float(sequence)], log_time_ns)

    steps = list(RecordedSteps(one_shot(), "/o", "/a", observation_delay_ns=80))
    assert [(s.action.sequence, s.observation["/o"].sequence) for s in steps] == [
        (18, 1),
        (28, 14),
        (31, 26),
        (22, 12),
    ]
