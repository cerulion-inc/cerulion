"""Replay a recorded bag through a policy and compare its actions with the recorded ones.

``recorded_steps()`` walks a bag written by ``cerulion bag record`` and pairs each
action record with an observation on every observation topic. When
``observation_delay_ns`` is set, each action is paired with the newest observation
on each topic whose ``log_time_ns`` is at or before
``action.log_time_ns - observation_delay_ns``. A fixed delay is approximate when
inference time varies. When ``observation_delay_ns`` is not set, ``recorded_steps()``
pairs each action with the newest observation logged before it in log order, emits
one warning, and marks the replay result with ``pairing="assumed"``. That is the
observation the policy acted on when the robot logs a new observation only after
publishing the action for the previous one, and the recorder logged frames in the
order the policy received them. A frame logged while the policy was still computing
pairs a newer observation with that action, and the replayed action can then differ
from the recorded one (for a policy that keeps state, so can the steps after it).
``assert_replay_matches()`` feeds those observations to a policy in order and
compares each returned action with the recorded one, exactly (the default) or
within a tolerance.

Copy this file next to your tests; it needs only ``cerulion`` and NumPy.
"""

from __future__ import annotations

from bisect import bisect_right
import operator
import struct
import tempfile
from dataclasses import dataclass
from typing import Callable, Iterable, Iterator, Mapping, Sequence
import warnings

import numpy as np

import cerulion

_ASSUMED_PAIRING_WARNING = (
    "observation_delay_ns is not set; pairing each action with the newest observation "
    "logged before it (pairing: assumed). Observations logged while the policy is "
    "computing can pair the wrong observation with an action; pass observation_delay_ns "
    "based on the policy's known inference delay if observations arrive during inference."
)


@dataclass(frozen=True)
class Step:
    """One recorded action and the observation records it was paired with."""

    index: int
    observation: Mapping[str, cerulion.Record]
    action: cerulion.Record


def _checked_topics(observation_topics, action_topic):
    if isinstance(observation_topics, str):
        observation_topics = [observation_topics]
    topics = list(observation_topics)
    if not topics:
        raise ValueError("observation_topics is empty")
    if len(set(topics)) != len(topics):
        raise ValueError(f"observation_topics names a topic twice: {topics}")
    if action_topic in topics:
        raise ValueError(f"{action_topic!r} is both an observation topic and the action topic")
    return topics


class RecordedSteps:
    """Iterator of ``Step`` over ``(topic, Record)`` pairs in log order.

    When ``observation_delay_ns`` is set, each action is paired with the newest
    observation on each topic whose ``log_time_ns`` is at or before
    ``action.log_time_ns - observation_delay_ns`` (``pairing == "delay"``).
    When ``observation_delay_ns`` is ``None``, each action is paired with the
    newest observation logged before it, one warning is emitted, and
    ``pairing == "assumed"``.

    ``skipped`` counts the action records that yielded no step because some
    observation topic had no eligible record before them (the start of a
    recording). It is final once the iterator is exhausted.
    """

    def __init__(
        self,
        records: Iterable[tuple[str, cerulion.Record]],
        observation_topics: Sequence[str],
        action_topic: str,
        *,
        observation_delay_ns: int | None = None,
    ):
        self.observation_topics = _checked_topics(observation_topics, action_topic)
        self.action_topic = action_topic
        if observation_delay_ns is None:
            self.observation_delay_ns: int | None = None
            self.pairing = "assumed"
            warnings.warn(_ASSUMED_PAIRING_WARNING, UserWarning, stacklevel=2)
        else:
            delay = _integer("observation_delay_ns", observation_delay_ns, allow_bool=False)
            if delay < 0:
                raise ValueError(f"observation_delay_ns={delay} is negative")
            self.observation_delay_ns = delay
            self.pairing = "delay"
        self.skipped = 0
        self._records = iter(records)
        self._latest: dict[str, cerulion.Record] = {}
        # Delay mode keeps every observation seen so far on each topic, sorted by
        # ``(log_time_ns, file position)``, so a lookup is right whatever the file
        # order. Observations that no action logged at or after the newest
        # observation seen so far can pair move to a temporary file, which keeps
        # memory bounded, and are read back if an action with an earlier log
        # time needs one.
        self._history: dict[str, list[list]] = {topic: [] for topic in self.observation_topics}
        self._counts: dict[str, int] = {topic: 0 for topic in self.observation_topics}
        self._unspilled_from: dict[str, int] = {topic: 0 for topic in self.observation_topics}
        self._spilled: dict[str, list] = {topic: [None, 0] for topic in self.observation_topics}
        self._newest_observation_ns: int | None = None
        self._max_action_ns: int | None = None
        self._index = 0

    def __iter__(self) -> Iterator[Step]:
        return self

    def _observe(self, topic: str, record: cerulion.Record) -> None:
        history = self._history[topic]
        entry = [(record.log_time_ns, self._counts[topic]), record]
        self._counts[topic] += 1
        if history and entry[0] < history[-1][0]:
            pos = bisect_right(history, entry[0], key=lambda e: e[0])
            history.insert(pos, entry)
            if pos < self._unspilled_from[topic]:
                # Every entry before ``self._unspilled_from[topic]`` is already
                # on disk; spill this newly inserted one right away so the
                # prefix invariant holds without rescanning from 0.
                self._spill(topic, entry)
                self._unspilled_from[topic] += 1
        else:
            history.append(entry)
        if self._newest_observation_ns is None or record.log_time_ns > self._newest_observation_ns:
            self._newest_observation_ns = record.log_time_ns
        self._spill_unneeded()

    def _spill_unneeded(self) -> None:
        """Move observations that no action logged at or after the newest
        observation or action seen so far can pair to a temporary file.

        Such an action has a cutoff at or after the newest observation's
        ``log_time_ns`` minus the delay, and pairs the newest observation at or
        before its cutoff or a later one, never one before that. An action with
        an earlier log time can still pair one of them, so they are kept on
        disk rather than dropped.
        """
        assert self.observation_delay_ns is not None
        if self._newest_observation_ns is None:
            return
        horizon = self._newest_observation_ns
        if self._max_action_ns is not None:
            horizon = max(horizon, self._max_action_ns)
        cutoff = horizon - self.observation_delay_ns
        for topic, history in self._history.items():
            anchor = bisect_right(history, cutoff, key=lambda e: e[0][0]) - 1
            # The anchor only moves forward, and out-of-order inserts before
            # ``self._unspilled_from[topic]`` spill immediately on insert, so
            # entries before ``self._unspilled_from[topic]`` are already on disk.
            for index in range(self._unspilled_from[topic], anchor):
                if isinstance(history[index][1], cerulion.Record):
                    self._spill(topic, history[index])
            self._unspilled_from[topic] = max(self._unspilled_from[topic], anchor)

    def _spill(self, topic: str, entry: list) -> None:
        spill = self._spilled[topic]
        if spill[0] is None:
            spill[0] = tempfile.TemporaryFile()
        raw = entry[1].raw
        spill[0].seek(spill[1])
        spill[0].write(struct.pack("<Q", len(raw)) + raw)
        entry[1] = (spill[1], len(raw), entry[1].log_time_ns)
        spill[1] += 8 + len(raw)

    def _load(self, topic: str, stored):
        if isinstance(stored, cerulion.Record):
            return stored
        offset, size, log_time_ns = stored
        spill = self._spilled[topic][0]
        spill.seek(offset + 8)
        return cerulion.Record(spill.read(size), log_time_ns=log_time_ns)

    def _pair_with_delay(self, action: cerulion.Record) -> dict[str, cerulion.Record] | None:
        assert self.observation_delay_ns is not None
        if self._max_action_ns is None or action.log_time_ns > self._max_action_ns:
            self._max_action_ns = action.log_time_ns
        cutoff = action.log_time_ns - self.observation_delay_ns
        paired: dict[str, cerulion.Record] = {}
        for topic in self.observation_topics:
            history = self._history[topic]
            index = bisect_right(history, cutoff, key=lambda e: e[0][0]) - 1
            if index < 0:
                return None
            paired[topic] = self._load(topic, history[index][1])
        self._spill_unneeded()
        return paired

    def _close_spills(self) -> None:
        for spill in self._spilled.values():
            if spill[0] is not None:
                spill[0].close()
                spill[0] = None

    def __del__(self):
        if hasattr(self, "_spilled"):
            self._close_spills()

    def __next__(self) -> Step:
        for topic, record in self._records:
            if topic == self.action_topic:
                if self.observation_delay_ns is None:
                    if len(self._latest) < len(self.observation_topics):
                        self.skipped += 1
                        continue
                    observation = dict(self._latest)
                else:
                    observation = self._pair_with_delay(record)
                    if observation is None:
                        self.skipped += 1
                        continue
                step = Step(self._index, observation, record)
                self._index += 1
                return step
            if topic in self.observation_topics:
                if self.observation_delay_ns is None:
                    self._latest[topic] = record
                else:
                    self._observe(topic, record)
        self._close_spills()
        self._history.clear()
        self._latest.clear()
        raise StopIteration


def recorded_steps(
    bag,
    observation_topics: Sequence[str],
    action_topic: str,
    *,
    observation_delay_ns: int | None = None,
) -> RecordedSteps:
    """The recorded steps of an open ``cerulion.Bag``.

    Reads only the named topics; an unknown topic raises ``ValueError`` from
    ``Bag.messages()``.
    """
    observation_topics = _checked_topics(observation_topics, action_topic)
    topics = observation_topics + [action_topic]
    return RecordedSteps(
        bag.messages(topics),
        observation_topics,
        action_topic,
        observation_delay_ns=observation_delay_ns,
    )


@dataclass(frozen=True)
class ReplayResult:
    steps: int
    skipped: int
    max_abs_error: float
    pairing: str = "assumed"


def _integer(name, value, *, allow_bool=True):
    """``value`` as an int (``operator.index``); a ``TypeError`` naming ``name`` otherwise."""
    if isinstance(value, bool) and not allow_bool:
        raise TypeError(f"{name}={value!r} is not an integer")
    try:
        return operator.index(value)
    except TypeError:
        raise TypeError(f"{name}={value!r} is not an integer") from None


def _difference(replayed, recorded, exact, atol, rtol):
    """Why ``replayed`` does not match ``recorded`` (``None`` when it does), and
    the largest finite element error (0.0 on a shape or dtype mismatch)."""
    if replayed.shape != recorded.shape:
        return f"shape {replayed.shape} != recorded {recorded.shape}", 0.0
    if exact and replayed.dtype != recorded.dtype:
        return f"dtype {replayed.dtype} != recorded {recorded.dtype}", 0.0
    with np.errstate(invalid="ignore", over="ignore"):
        error = np.abs(replayed.astype(np.float64) - recorded.astype(np.float64))
        bound = atol + rtol * np.abs(recorded.astype(np.float64))
    equal = replayed == recorded
    if exact:
        equal |= np.isnan(replayed) & np.isnan(recorded)
    error = np.where(equal, 0.0, error)
    largest = float(np.max(error)) if error.size else 0.0
    finite_error = error[np.isfinite(error)]
    worst = float(np.max(finite_error)) if finite_error.size else 0.0
    if exact:
        ok = replayed.tobytes() == recorded.tobytes()
    else:
        finite = np.isfinite(replayed) & np.isfinite(recorded)
        ok = bool(np.all(equal | (finite & (error <= bound))))
    if ok:
        return None, worst
    return ("bytes differ (max abs error 0)" if largest == 0 else f"max abs error {largest:.6g}"), worst


def assert_replay_matches(
    steps: RecordedSteps,
    policy: Callable[[Step], np.ndarray],
    recorded_action: Callable[[cerulion.Record], np.ndarray],
    *,
    atol: float = 0.0,
    rtol: float = 0.0,
    max_report: int = 5,
    min_steps: int = 1,
) -> ReplayResult:
    """Run ``policy`` on every step in order and compare with the recorded action.

    ``policy(step)`` returns the action for that step's observation;
    ``recorded_action(record)`` decodes the recorded action record. With
    ``atol == rtol == 0`` (the default) the two must have the same dtype and
    shape and equal bytes. Otherwise they must have the same shape and each
    element must equal the recorded one or satisfy
    ``abs(replayed - recorded) <= atol + rtol * abs(recorded)``; under a
    tolerance a NaN in either array is a mismatch and an infinity matches only
    an equal infinity.

    Raises ``AssertionError`` naming the first ``max_report`` mismatching
    steps (index, sequence, timestamp, and the shape, dtype or largest error)
    and the mismatch count,
    or when fewer than ``min_steps`` steps were replayed. The check stores
    only the report line of each named step and counts the rest: while a step
    runs it holds nothing from an earlier step (the ``Step``, its records, or
    the arrays ``policy`` and ``recorded_action`` returned for it). A
    ``max_report`` or ``min_steps`` that is not an integer raises
    ``TypeError``, and a negative ``max_report`` ``ValueError``, before any
    step runs.
    """
    max_report = _integer("max_report", max_report)
    min_steps = _integer("min_steps", min_steps)
    if max_report < 0:
        raise ValueError(f"max_report={max_report} is negative")
    exact = atol == 0.0 and rtol == 0.0
    report = []
    mismatched = 0
    count = 0
    worst = 0.0
    for step in steps:
        # The arrays go straight to the comparison: the loop keeps no
        # reference to them once it returns.
        why, error = _difference(
            np.asarray(policy(step)), np.asarray(recorded_action(step.action)), exact, atol, rtol
        )
        count += 1
        worst = max(worst, error)
        if why is None:
            continue
        mismatched += 1
        if len(report) < max_report:
            report.append(
                f"  step {step.index} (action sequence {step.action.sequence}, "
                f"timestamp_ns {step.action.timestamp_ns}): {why}"
            )
    if mismatched:
        rule = "byte-exact" if exact else f"atol={atol:g} rtol={rtol:g}"
        pairing = getattr(steps, "pairing", "assumed")
        header = (
            f"{mismatched} of {count} replayed actions differ from the recording "
            f"({rule}; pairing: {pairing}; wrong observation pairing is a possible cause):"
        )
        raise AssertionError("\n".join([header, *report]))
    if count < min_steps:
        raise AssertionError(
            f"replayed {count} steps, fewer than min_steps={min_steps} "
            f"({steps.skipped} action records came before every observation topic had a record)"
        )
    pairing = getattr(steps, "pairing", "assumed")
    return ReplayResult(count, steps.skipped, worst, pairing=pairing)
