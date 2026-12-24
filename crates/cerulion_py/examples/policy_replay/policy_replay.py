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
from collections import deque
import operator
from dataclasses import dataclass
from typing import Callable, Iterable, Iterator, Mapping, Sequence
import warnings

import numpy as np

import cerulion

def _log_time(record: cerulion.Record) -> int:
    return record.log_time_ns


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
        reread: Callable[[], Iterable[tuple[str, cerulion.Record]]] | None = None,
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
        if reread is None and isinstance(records, Sequence):
            sequence = records
            reread = lambda: iter(sequence)
        self._reread = reread
        self._records = iter(records)
        self._latest: dict[str, cerulion.Record] = {}
        # Delay mode keeps, per topic, the observations seen so far sorted by
        # ``(log_time_ns, file position)``, minus those that only an action with
        # an earlier log time than every action so far could still pair. Those
        # are dropped, which keeps memory bounded on ordered replays, and are
        # found again by reading the records before the action a second time
        # when such an action arrives and the records can be read again.
        # Records from a one-shot iterator cannot be read again, so an action
        # that needs a dropped observation then raises ``ValueError``.
        self._history: dict[str, deque[cerulion.Record]] = {
            topic: deque() for topic in self.observation_topics
        }
        self._dropped_max_ns: dict[str, int | None] = {
            topic: None for topic in self.observation_topics
        }
        self._position = 0
        self._delay = self.observation_delay_ns or 0
        self._horizon = -1
        self._index = 0

    def __iter__(self) -> Iterator[Step]:
        return self

    def _observe(self, topic: str, record: cerulion.Record) -> None:
        history = self._history[topic]
        # Equal log times keep file order: a later record goes after earlier ones.
        if history and record.log_time_ns < history[-1].log_time_ns:
            history.insert(bisect_right(history, record.log_time_ns, key=_log_time), record)
        else:
            history.append(record)
        if record.log_time_ns > self._horizon:
            self._horizon = record.log_time_ns
            self._drop_unneeded(record.log_time_ns - self._delay)
        elif self._horizon >= 0:
            self._drop_topic(topic, self._horizon - self._delay)

    def _drop_topic(self, topic: str, cutoff: int) -> None:
        history = self._history[topic]
        # The second oldest is superseded once its log time is at or before the cutoff.
        if len(history) > 1 and history[1].log_time_ns <= cutoff:
            prev = self._dropped_max_ns[topic]
            while len(history) > 1 and history[1].log_time_ns <= cutoff:
                old = history.popleft()
                if prev is None or old.log_time_ns > prev:
                    prev = old.log_time_ns
            self._dropped_max_ns[topic] = prev

    def _drop_unneeded(self, cutoff: int) -> None:
        """Drop observations that only an action logged before every action so
        far, and before the newest observation, could still pair.

        An action logged at or after the newest observation and action so far
        has a cutoff at or after that time minus the delay. It pairs the newest
        observation at or before its cutoff, or a later one, never one before
        the newest observation at or before that cutoff. ``cutoff`` is that
        time minus the delay, and it never decreases.
        """
        for topic in self._history:
            self._drop_topic(topic, cutoff)

    def _pair_with_delay(
        self, action: cerulion.Record, position: int
    ) -> dict[str, cerulion.Record] | None:
        assert self.observation_delay_ns is not None
        log_time = action.log_time_ns
        cutoff = log_time - self._delay
        needs_earlier = False
        paired: dict[str, cerulion.Record] = {}
        for topic in self.observation_topics:
            history = self._history[topic]
            dropped_max = self._dropped_max_ns[topic]
            if history and history[-1].log_time_ns <= cutoff:
                candidate = history[-1]
            elif not history or cutoff < history[0].log_time_ns:
                if dropped_max is None:
                    return None
                needs_earlier = True
                continue
            else:
                candidate = history[bisect_right(history, cutoff, key=_log_time) - 1]
            # Every dropped record on ``topic`` has ``log_time_ns <= dropped_max``
            # and an earlier file position than any record still kept with
            # ``log_time_ns >= dropped_max``, so a dropped record can only beat
            # ``candidate`` when ``candidate.log_time_ns < dropped_max``.
            if dropped_max is not None and candidate.log_time_ns < dropped_max:
                needs_earlier = True
            else:
                paired[topic] = candidate
        if needs_earlier:
            earlier = self._earlier(cutoff, position)
            for topic in self.observation_topics:
                if topic not in earlier:
                    return None
            paired = earlier
        if log_time > self._horizon:
            self._horizon = log_time
            self._drop_unneeded(cutoff)
        return paired

    def _earlier(self, cutoff: int, position: int) -> dict[str, cerulion.Record]:
        """The newest observation at or before ``cutoff`` on each topic among
        the records before ``position``, for topics whose candidates were dropped."""
        if self._reread is None:
            raise ValueError(
                "an action logged before an earlier action needs an observation that "
                "recorded_steps() already released; pass a bag or a sequence of records "
                "so earlier observations can be read again"
            )
        best: dict[str, tuple[tuple[int, int], cerulion.Record]] = {}
        counts = dict.fromkeys(self.observation_topics, 0)
        for i, (topic, record) in enumerate(self._reread()):
            if i >= position:
                break
            if topic in counts:
                key = (record.log_time_ns, counts[topic])
                counts[topic] += 1
                if record.log_time_ns <= cutoff and (topic not in best or key > best[topic][0]):
                    best[topic] = (key, record)
        return {topic: entry[1] for topic, entry in best.items()}

    def __next__(self) -> Step:
        if self.observation_delay_ns is None:
            for topic, record in self._records:
                if topic == self.action_topic:
                    if len(self._latest) < len(self.observation_topics):
                        self.skipped += 1
                        continue
                    step = Step(self._index, dict(self._latest), record)
                    self._index += 1
                    return step
                if topic in self.observation_topics:
                    self._latest[topic] = record
            self._latest.clear()
            raise StopIteration
        for topic, record in self._records:
            position = self._position
            self._position += 1
            if topic == self.action_topic:
                observation = self._pair_with_delay(record, position)
                if observation is None:
                    self.skipped += 1
                    continue
                step = Step(self._index, observation, record)
                self._index += 1
                return step
            if topic in self.observation_topics:
                self._observe(topic, record)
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
        reread=lambda: bag.messages(topics),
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
