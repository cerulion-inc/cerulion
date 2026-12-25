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

from array import array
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


def _insert_observation(history: deque[cerulion.Record], record: cerulion.Record) -> None:
    if not history:
        history.append(record)
        return
    ts = record.log_time_ns
    last = history[-1].log_time_ns
    if ts > last:
        history.append(record)
    elif ts == last:
        history[-1] = record
    else:
        pos = bisect_right(history, ts, key=_log_time)
        if pos > 0 and history[pos - 1].log_time_ns == ts:
            history[pos - 1] = record
        else:
            history.insert(pos, record)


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

    In delay mode, superseded observations are released so that memory stays
    bounded when log times increase. An action whose cutoff is earlier, for
    example after the clock went back, can need a released observation. When
    the records can be read again, as with a bag or a sequence, the records
    before that action are scanned once more, and only the observation that
    pairs the action is kept. If a later action again needs a released
    observation, the records before it are read again and rebuilt into the
    history. The rebuilt history is kept whole while later cutoffs stay at or
    below the cutoff of the action that needed the rebuild, as when actions
    keep going back. Once a later cutoff passes it, observations stay in
    memory only within a look-back: from the highest cutoff seen so far back
    to the cutoff of the action that needed the rebuild. The highest cutoff
    is counted only within the current stretch of the timeline: when a cutoff
    goes back, as after a clock reset or a record dated far in the future, the
    count starts again from that cutoff. The look-back never
    shrinks, and it at least doubles whenever an action needs an observation
    older than it, which reads the records again. So the records are read
    again at most once, plus once per doubling of the look-back, however the
    backdated actions are spread out. Memory is bounded by the delay window
    until the second action that needs a released observation. After that it
    is bounded by the observations from the cutoff of the rebuilding action on
    while later cutoffs stay at or below it, and otherwise by the observations
    within the look-back. When backdated actions reach further back, the
    look-back, and with it the memory kept, grows to cover them. A one-shot
    iterator cannot be read again, so that action raises ``ValueError``. The
    error is raised when a released observation could pair the action;
    an action that no observation can pair is skipped.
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
        # ``(log_time_ns, file position)``, minus those that an action whose
        # cutoff is at or after the current cutoff could not pair. The current
        # cutoff follows the newest record read, so a record logged after a
        # clock reset moves it back. Dropped observations keep memory bounded
        # on ordered replays. When an action with an earlier cutoff needs a
        # dropped observation, the records before it are scanned again without
        # keeping them. Records from a one-shot iterator
        # cannot be read again, so that action then raises ``ValueError``.
        self._history: dict[str, deque[cerulion.Record]] = {
            topic: deque() for topic in self.observation_topics
        }
        # Log times of the observations dropped on each topic, ascending. They
        # tell whether a dropped observation could pair an action, without
        # keeping the observation itself. Stored as 8-byte integers.
        self._dropped_ns: dict[str, array[int]] = {
            topic: array("Q") for topic in self.observation_topics
        }
        self._position = 0
        self._delay = self.observation_delay_ns or 0
        # Whether an earlier action already needed a released observation and
        # was answered by scanning the prefix. The next such action rebuilds
        # the history.
        self._scanned_prefix = False
        # How far back, in log time before the cutoff of the newest record,
        # observations stay in memory. It is 0 until two actions have needed
        # released observations. Then it covers the distance from the newest
        # cutoff back to the cutoff of the action that rebuilt the history, and
        # it doubles whenever a later action needs an observation older than
        # that. A larger look-back is never reduced, so the bag is read again
        # only when the look-back grows, which happens at most once per
        # doubling.
        self._lookback = 0
        # The highest cutoff in the current stretch of the timeline. It starts
        # again when a cutoff goes back. The look-back is measured back from it.
        self._drop_ref: int | None = None
        # The cutoff of the previous noted record, to see when a cutoff goes back.
        self._last_cutoff: int | None = None
        # Set by a rebuild to the cutoff of the action that needed it. While
        # the cutoff of the newest record stays at or below it, as when actions
        # keep going back, nothing is dropped, so the rebuilt history answers
        # them. Once a cutoff passes it, the look-back bounds what is kept.
        self._hold_cutoff: int | None = None
        self._index = 0
        # Highest dropped log time pruned from _dropped_ns per topic, or None.
        # Every topic keeps the smallest dropped log time and the dropped log
        # times above the oldest kept observation. Any pruned dropped log time
        # lies strictly above dropped[0] and at or below _pruned_max[topic], so
        # an action whose kept candidate sits below both cutoff and
        # _pruned_max[topic] (with dropped[0] < cutoff) checks earlier records
        # on demand rather than keeping every dropped timestamp in memory.
        self._pruned_max: dict[str, int | None] = {
            topic: None for topic in self.observation_topics
        }
        # Open interval (lo, hi) proven by a prefix scan to contain no dropped
        # observation on each topic, invalidated if an observation inside it is
        # later dropped.
        self._clear_gap: dict[str, tuple[int, int] | None] = {
            topic: None for topic in self.observation_topics
        }
        # Set after one speculative prefix scan confirms the kept candidate in
        # O(1) memory; a second speculative scan in a different pruned gap
        # restores compact 8-byte timestamps directly into _dropped_ns.
        self._scanned_gaps = False
        # Dropped log times pruned from _dropped_ns on a one-shot iterator.
        # They stay available so pairing can tell whether a released
        # observation is still the one an action should use.
        self._oneshot_pruned: dict[str, array[int]] = {
            topic: array("Q") for topic in self.observation_topics
        }

    def __iter__(self) -> Iterator[Step]:
        return self

    def _note_record(self, cutoff: int) -> None:
        # A cutoff below the previous record's cutoff starts a new stretch of
        # the timeline, as after a clock reset or a future-dated record. The
        # reference then follows the new stretch, so one record dated far in
        # the future does not pin the retention floor.
        if self._last_cutoff is not None and cutoff < self._last_cutoff:
            self._drop_ref = cutoff
        elif self._drop_ref is None or cutoff > self._drop_ref:
            self._drop_ref = cutoff
        self._last_cutoff = cutoff

    def _retention_floor(self, cutoff: int) -> int:
        if self._hold_cutoff is not None:
            if cutoff <= self._hold_cutoff:
                return -(1 << 64)
            self._hold_cutoff = None
        if not self._lookback:
            return cutoff
        ref = cutoff if self._drop_ref is None else max(cutoff, self._drop_ref)
        return min(cutoff, ref - self._lookback)

    def _drop_topic(self, topic: str, cutoff: int) -> None:
        if self._lookback or self._hold_cutoff is not None:
            cutoff = self._retention_floor(cutoff)
        history = self._history[topic]
        # The second oldest is superseded once its log time is at or before the cutoff.
        if len(history) > 1 and history[1].log_time_ns <= cutoff:
            dropped = self._dropped_ns[topic]
            while len(history) > 1 and history[1].log_time_ns <= cutoff:
                key = history.popleft().log_time_ns
                gap = self._clear_gap[topic]
                if gap is not None and gap[0] < key < gap[1]:
                    self._clear_gap[topic] = None
                # Dropped log times leave in ascending order, except that an
                # observation inserted out of order can leave after a later one.
                if not dropped or key > dropped[-1]:
                    dropped.append(key)
                elif key < dropped[-1]:
                    pos = bisect_right(dropped, key)
                    if pos == 0 or dropped[pos - 1] != key:
                        dropped.insert(pos, key)
            self._prune_dropped(topic)

    def _prune_dropped(self, topic: str) -> None:
        history = self._history[topic]
        dropped = self._dropped_ns[topic]
        if not history or len(dropped) <= 2:
            return
        # dropped[0] stays. Entries after it that are at or below the oldest
        # kept observation are removed.
        k = bisect_right(dropped, history[0].log_time_ns)
        if k > 1:
            if self._reread is None:
                # One-shot records cannot be read again, so a pruned timestamp
                # cannot be recovered if a later, older observation is still in
                # history and needs it. Move the pruned timestamps into a
                # compact side array and keep deciding from the exact set.
                side = self._oneshot_pruned[topic]
                for ts in dropped[1:k]:
                    if not side or ts > side[-1]:
                        side.append(ts)
                    elif ts < side[-1]:
                        pos = bisect_right(side, ts)
                        if pos == 0 or side[pos - 1] != ts:
                            side.insert(pos, ts)
                del dropped[1:k]
                return
            removed_max = dropped[k - 1]
            prev = self._pruned_max[topic]
            if prev is None or removed_max > prev:
                self._pruned_max[topic] = removed_max
            del dropped[1:k]

    def _pair_with_delay(
        self, action: cerulion.Record, position: int
    ) -> dict[str, cerulion.Record] | None:
        assert self.observation_delay_ns is not None
        log_time = action.log_time_ns
        cutoff = log_time - self._delay
        needs_earlier = False
        confirmed_lost = False
        kept_times: dict[str, int | None] = {}
        paired: dict[str, cerulion.Record] = {}
        for topic in self.observation_topics:
            history = self._history[topic]
            if history and history[-1].log_time_ns <= cutoff:
                index = len(history) - 1
            elif not history or cutoff < history[0].log_time_ns:
                index = -1
            else:
                index = bisect_right(history, cutoff, key=_log_time) - 1
            # A dropped observation is eligible when its log time is at or
            # before the cutoff. It beats the kept candidate only when its log
            # time is later: a dropped observation with the same log time has
            # an earlier file position, because equal log times leave the
            # sorted history from the front first.
            dropped = self._dropped_ns[topic]
            side = self._oneshot_pruned[topic]
            if not dropped:
                confirmed = False
                maybe = False
            elif index < 0:
                confirmed = dropped[0] <= cutoff
                maybe = False
            else:
                floor = history[index].log_time_ns
                confirmed = (
                    dropped[-1] > floor
                    and bisect_right(dropped, cutoff) > bisect_right(dropped, floor)
                ) or (
                    bool(side)
                    and side[-1] > floor
                    and bisect_right(side, cutoff) > bisect_right(side, floor)
                )
                if confirmed:
                    maybe = False
                else:
                    pruned_max = self._pruned_max[topic]
                    gap = self._clear_gap[topic]
                    maybe = (
                        pruned_max is not None
                        and floor < cutoff
                        and floor < pruned_max
                        and dropped[0] < cutoff
                        and not (gap is not None and gap[0] <= floor and cutoff < gap[1])
                    )
            if confirmed or maybe:
                needs_earlier = True
                confirmed_lost = confirmed_lost or confirmed
                kept_times[topic] = None if index < 0 else history[index].log_time_ns
            elif index < 0:
                return None
            else:
                paired[topic] = history[index]
                kept_times[topic] = history[index].log_time_ns
        if needs_earlier:
            earlier = self._earlier(cutoff, position, kept_times, confirmed_lost)
            for topic in self.observation_topics:
                if topic not in earlier:
                    return None
            paired = earlier
        for topic in self._history:
            self._drop_topic(topic, cutoff)
        return paired

    def _earlier(
        self,
        cutoff: int,
        position: int,
        kept_times: dict[str, int | None],
        confirmed_lost: bool,
    ) -> dict[str, cerulion.Record]:
        """The newest observation at or before ``cutoff`` on each topic among
        the records before ``position``, for topics whose candidates were dropped."""
        if self._reread is None:
            raise ValueError(
                "pairing this action needs an observation that was released because a "
                "later record had a later log time, and these records cannot be read "
                "again; pass a bag or a sequence of records so earlier observations "
                "can be read again"
            )
        if confirmed_lost and (self._scanned_prefix or self._lookback):
            ref = cutoff if self._drop_ref is None else max(cutoff, self._drop_ref)
            reach = ref - cutoff
            self._lookback = max(reach, 2 * self._lookback, 1)
            self._restore_cutoff = cutoff
            self._restore(position)
            best: dict[str, cerulion.Record] = {}
            for topic in self.observation_topics:
                history = self._history[topic]
                index = bisect_right(history, cutoff, key=_log_time)
                if index:
                    best[topic] = history[index - 1]
            return best
        # Scan the prefix and keep only the newest eligible observation per
        # topic, so memory does not grow with the prefix. On a second
        # speculative scan in a different pruned gap, also collect dropped
        # timestamps directly into compact 8-byte arrays so later actions
        # across distinct gaps do not rescan the prefix or reload payloads.
        best_scan: dict[str, tuple[tuple[int, int], cerulion.Record]] = {}
        next_after = dict.fromkeys(self.observation_topics, 1 << 64)
        rebuild_topics = (
            [t for t in self.observation_topics if self._pruned_max[t] is not None]
            if self._scanned_gaps
            else []
        )
        kept_sets = {
            t: {r.log_time_ns for r in self._history[t]} for t in rebuild_topics
        }
        bufs = {t: array("Q") for t in rebuild_topics}
        buf_unordered = dict.fromkeys(rebuild_topics, 0)
        counts = dict.fromkeys(self.observation_topics, 0)
        for i, (topic, record) in enumerate(self._reread()):
            if i >= position:
                break
            if topic in counts:
                ts = record.log_time_ns
                key = (ts, counts[topic])
                counts[topic] += 1
                if topic in bufs and ts not in kept_sets[topic]:
                    buf = bufs[topic]
                    if not buf or ts > buf[-1]:
                        buf.append(ts)
                    elif ts < buf[-1]:
                        if buf_unordered[topic] < 64:
                            pos = bisect_right(buf, ts)
                            if pos == 0 or buf[pos - 1] != ts:
                                buf.insert(pos, ts)
                        else:
                            buf.append(ts)
                        buf_unordered[topic] += 1
                if ts <= cutoff:
                    if topic not in best_scan or key > best_scan[topic][0]:
                        best_scan[topic] = (key, record)
                elif ts < next_after[topic]:
                    next_after[topic] = ts
        for topic in rebuild_topics:
            buf = bufs[topic]
            if buf_unordered[topic] > 64:
                dedup = array("Q")
                for val in sorted(buf):
                    if not dedup or val != dedup[-1]:
                        dedup.append(val)
                buf = dedup
            self._dropped_ns[topic] = buf
            self._pruned_max[topic] = None
            self._clear_gap[topic] = None
        if rebuild_topics:
            self._scanned_gaps = False
        used_released = False
        for topic, (_, rec) in best_scan.items():
            kept_ts = kept_times.get(topic)
            if kept_ts is None or rec.log_time_ns > kept_ts:
                used_released = True
            elif rec.log_time_ns == kept_ts and topic not in bufs:
                self._clear_gap[topic] = (kept_ts, next_after[topic])
        if used_released:
            if self._scanned_prefix or self._lookback:
                ref = cutoff if self._drop_ref is None else max(cutoff, self._drop_ref)
                reach = ref - cutoff
                self._lookback = max(reach, 2 * self._lookback, 1)
                self._restore_cutoff = cutoff
                self._restore(position)
            else:
                self._scanned_prefix = True
        elif not rebuild_topics:
            self._scanned_gaps = True
        return {topic: entry[1] for topic, entry in best_scan.items()}

    def _restore(self, position: int) -> None:
        """Rebuild the observation history from the records before the action.

        The whole prefix is kept until a later record's cutoff passes the
        cutoff of the action that needed the rebuild. After that, only the
        observations within the look-back stay in memory.
        """
        history: dict[str, deque[cerulion.Record]] = {
            topic: deque() for topic in self.observation_topics
        }
        assert self._reread is not None
        for i, (topic, record) in enumerate(self._reread()):
            if i >= position:
                break
            kept = history.get(topic)
            if kept is None:
                continue
            _insert_observation(kept, record)
        self._history = history
        self._dropped_ns = {topic: array("Q") for topic in self.observation_topics}
        self._oneshot_pruned = {topic: array("Q") for topic in self.observation_topics}
        self._pruned_max = {topic: None for topic in self.observation_topics}
        self._clear_gap = {topic: None for topic in self.observation_topics}
        self._scanned_gaps = False
        self._scanned_prefix = False
        self._hold_cutoff = self._restore_cutoff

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
                self._note_record(record.log_time_ns - self._delay)
                step = Step(self._index, observation, record)
                self._index += 1
                return step
            if topic in self.observation_topics:
                history = self._history[topic]
                _insert_observation(history, record)
                cutoff = record.log_time_ns - self._delay
                self._note_record(cutoff)
                floor = (
                    self._retention_floor(cutoff)
                    if self._lookback or self._hold_cutoff is not None
                    else cutoff
                )
                if len(history) > 1 and history[1].log_time_ns <= floor:
                    self._drop_topic(topic, cutoff)
        self._history.clear()
        self._dropped_ns.clear()
        self._oneshot_pruned.clear()
        self._pruned_max.clear()
        self._clear_gap.clear()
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
