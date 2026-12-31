"""Causal time-based pairing, age validation, and gap handling for LeRobot v3 export.

Pairing rules at each output frame time ``t`` on the uniform ``fps`` Hz grid over the
shared overlap window ``[max(first_ts), min(last_ts)]``:

1. State and cameras: latest sample at or before ``t`` (never a later sample).
2. Action: first command in the half-open window ``[t + delay, t + delay + 1/fps)``.
   If no command falls in the window, hold the last command strictly before
   ``t + delay`` (subject to ``max_action_age_ms``) and count the held frame.
3. Maximum age is checked at every output frame time ``t`` (not sample-to-sample
   spacing): defaults are 100 ms for state, 150 ms for cameras, 100 ms for held action.
4. Past any age limit: stop with an error naming the stream, gap start time, and
   gap length before writing output. With ``on_gap="split"``, end the current episode
   before the gap and start a new episode at 0 after the gap; frames are never
   silently dropped mid-episode.
"""

from __future__ import annotations

from bisect import bisect_left, bisect_right
from dataclasses import dataclass
import logging
from typing import Literal
import warnings

import numpy as np
from PIL import Image as PILImage

from .reader import CameraFrameMessage, ExportError, JointStateMessage, RecordingStreams

logger = logging.getLogger(__name__)

GapMode = Literal["error", "split"]

DEFAULT_MAX_STATE_AGE_MS = 100.0
DEFAULT_MAX_CAMERA_AGE_MS = 150.0
DEFAULT_MAX_ACTION_AGE_MS = 100.0


@dataclass(frozen=True)
class PairingPolicy:
    fps: int = 30
    action_delay_ms: float = 0.0
    max_state_age_ms: float = DEFAULT_MAX_STATE_AGE_MS
    max_camera_age_ms: float = DEFAULT_MAX_CAMERA_AGE_MS
    max_action_age_ms: float = DEFAULT_MAX_ACTION_AGE_MS
    on_gap: GapMode = "error"
    state_joint_names: tuple[str, ...] | None = None
    action_joint_names: tuple[str, ...] | None = None
    include_velocity: bool = False
    include_effort: bool = False
    image_size: tuple[int, int] | None = None  # (height, width)

    def validate(self) -> None:
        if self.fps <= 0:
            raise ExportError(f"fps must be positive, got {self.fps}")
        if self.max_state_age_ms < 0:
            raise ExportError(
                f"max_state_age_ms must be non-negative, got {self.max_state_age_ms}"
            )
        if self.max_camera_age_ms < 0:
            raise ExportError(
                f"max_camera_age_ms must be non-negative, got {self.max_camera_age_ms}"
            )
        if self.max_action_age_ms < 0:
            raise ExportError(
                f"max_action_age_ms must be non-negative, got {self.max_action_age_ms}"
            )
        if self.on_gap not in ("error", "split"):
            raise ExportError(
                f"Invalid on_gap mode '{self.on_gap}'; expected 'error' or 'split'"
            )
        if self.image_size is not None:
            h, w = self.image_size
            if h <= 0 or w <= 0:
                raise ExportError(f"image_size must be positive (H, W), got {self.image_size}")


@dataclass(frozen=True)
class ResampledEpisode:
    timestamps_ns: np.ndarray  # int64, shape (T,)
    timestamps_s: np.ndarray  # float64, shape (T,), starts at 0.0
    state: np.ndarray  # float32, shape (T, Ds)
    action: np.ndarray  # float32, shape (T, Da)
    cameras: dict[str, np.ndarray]  # name -> uint8, shape (T, H, W, 3)
    state_feature_names: tuple[str, ...]
    action_feature_names: tuple[str, ...]
    state_joint_names: tuple[str, ...]
    action_joint_names: tuple[str, ...]
    held_action_frames: int
    warnings: tuple[str, ...] = ()

    @property
    def frame_count(self) -> int:
        return int(self.timestamps_ns.shape[0])


def _format_ns(ns: int) -> str:
    return f"{ns / 1_000_000_000:.6f}s"


def _format_ms(ns: int) -> str:
    return f"{ns / 1_000_000:.3f}ms"


def _ms_to_ns(ms: float) -> int:
    return int(round(ms * 1_000_000))


def _resolve_stream_joints(
    messages: tuple[JointStateMessage, ...],
    explicit_names: tuple[str, ...] | None,
    *,
    topic: str,
    stream_label: str,
) -> tuple[str, ...]:
    has_named = any(bool(m.names) for m in messages)
    has_unnamed = any(not m.names for m in messages)

    if has_named and has_unnamed:
        raise ExportError(
            f"Topic '{topic}' ({stream_label}) mixes named and unnamed joint messages; "
            "unnamed joints cannot be matched to named joints by position"
        )

    if has_unnamed:
        if explicit_names is None:
            raise ExportError(
                f"Topic '{topic}' ({stream_label}) has unnamed joints; "
                f"provide an explicit mapping (--{stream_label}-joint-names) "
                "instead of matching by position"
            )
        if len(set(explicit_names)) != len(explicit_names):
            raise ExportError(
                f"Duplicate joint names in explicit {stream_label} mapping: {explicit_names}"
            )
        expected_len = len(explicit_names)
        for msg in messages:
            if msg.position.size != expected_len:
                raise ExportError(
                    f"Unnamed {stream_label} message on topic '{topic}' at "
                    f"{_format_ns(msg.timestamp_ns)} has {msg.position.size} positions, "
                    f"expected {expected_len} for explicit mapping {explicit_names}"
                )
        return explicit_names

    # All messages are named.
    canonical = explicit_names if explicit_names is not None else messages[0].names
    if not canonical:
        raise ExportError(f"Topic '{topic}' ({stream_label}) has no joints")
    if len(set(canonical)) != len(canonical):
        raise ExportError(
            f"Duplicate joint names on {stream_label} topic '{topic}': {canonical}"
        )
    return canonical


def _extract_aligned_vectors(
    messages: tuple[JointStateMessage, ...],
    joint_names: tuple[str, ...],
    *,
    topic: str,
    stream_label: str,
    include_velocity: bool,
    include_effort: bool,
) -> tuple[np.ndarray, tuple[str, ...]]:
    n_msgs = len(messages)
    n_joints = len(joint_names)
    pos_out = np.empty((n_msgs, n_joints), dtype=np.float64)
    vel_out = np.empty((n_msgs, n_joints), dtype=np.float64) if include_velocity else None
    eff_out = np.empty((n_msgs, n_joints), dtype=np.float64) if include_effort else None

    for i, msg in enumerate(messages):
        if msg.names:
            if len(msg.names) != msg.position.size:
                raise ExportError(
                    f"Joint name count ({len(msg.names)}) != position count "
                    f"({msg.position.size}) on {stream_label} topic '{topic}' at "
                    f"{_format_ns(msg.timestamp_ns)}"
                )
            index_by_name = {name: idx for idx, name in enumerate(msg.names)}
            missing = [name for name in joint_names if name not in index_by_name]
            if missing:
                raise ExportError(
                    f"Missing joints {missing} on {stream_label} topic '{topic}' at "
                    f"{_format_ns(msg.timestamp_ns)} (available: {list(msg.names)})"
                )
            indices = [index_by_name[name] for name in joint_names]
        else:
            indices = list(range(n_joints))

        for out_j, src_j in enumerate(indices):
            val = float(msg.position[src_j])
            if not np.isfinite(val):
                raise ExportError(
                    f"Non-finite value ({val}) in {stream_label} position on topic "
                    f"'{topic}', joint '{joint_names[out_j]}', at "
                    f"{_format_ns(msg.timestamp_ns)}"
                )
            pos_out[i, out_j] = val

        if vel_out is not None:
            if msg.velocity.size == 0:
                raise ExportError(
                    f"--include-velocity requested, but {stream_label} topic '{topic}' "
                    f"has empty velocity at {_format_ns(msg.timestamp_ns)}"
                )
            for out_j, src_j in enumerate(indices):
                val = float(msg.velocity[src_j])
                if not np.isfinite(val):
                    raise ExportError(
                        f"Non-finite value ({val}) in {stream_label} velocity on topic "
                        f"'{topic}', joint '{joint_names[out_j]}', at "
                        f"{_format_ns(msg.timestamp_ns)}"
                    )
                vel_out[i, out_j] = val

        if eff_out is not None:
            if msg.effort.size == 0:
                raise ExportError(
                    f"--include-effort requested, but {stream_label} topic '{topic}' "
                    f"has empty effort at {_format_ns(msg.timestamp_ns)}"
                )
            for out_j, src_j in enumerate(indices):
                val = float(msg.effort[src_j])
                if not np.isfinite(val):
                    raise ExportError(
                        f"Non-finite value ({val}) in {stream_label} effort on topic "
                        f"'{topic}', joint '{joint_names[out_j]}', at "
                        f"{_format_ns(msg.timestamp_ns)}"
                    )
                eff_out[i, out_j] = val

    parts = [pos_out]
    feature_names: list[str] = [f"{name}.pos" for name in joint_names]
    if vel_out is not None:
        parts.append(vel_out)
        feature_names.extend(f"{name}.vel" for name in joint_names)
    if eff_out is not None:
        parts.append(eff_out)
        feature_names.extend(f"{name}.eff" for name in joint_names)

    return np.concatenate(parts, axis=1), tuple(feature_names)


def _resize_preserving_aspect(
    rgb: np.ndarray,
    target_size: tuple[int, int] | None,
    *,
    camera_name: str,
) -> np.ndarray:
    if target_size is None:
        return rgb
    target_h, target_w = target_size
    src_h, src_w = int(rgb.shape[0]), int(rgb.shape[1])
    if (src_h, src_w) == (target_h, target_w):
        return rgb
    src_ratio = src_w / src_h
    target_ratio = target_w / target_h
    if abs(target_ratio - src_ratio) / src_ratio > 1e-3:
        raise ExportError(
            f"--image-size {target_h}x{target_w} does not preserve aspect ratio of "
            f"camera '{camera_name}' ({src_h}x{src_w})"
        )
    resized = PILImage.fromarray(rgb).resize(
        (target_w, target_h), resample=PILImage.Resampling.BILINEAR
    )
    return np.asarray(resized, dtype=np.uint8)


def _check_causal_sample(
    timestamps: list[int],
    t_ns: int,
    max_age_ns: int,
    *,
    stream_desc: str,
    t_end_ns: int,
) -> tuple[int | None, str | None]:
    idx = bisect_right(timestamps, t_ns) - 1
    if idx < 0:
        next_ts = timestamps[0]
        gap_len = next_ts - t_ns
        return None, (
            f"Gap on {stream_desc}: no sample at or before {_format_ns(t_ns)} "
            f"(start={_format_ns(t_ns)}, length={_format_ms(gap_len)})"
        )
    age_ns = t_ns - timestamps[idx]
    if age_ns > max_age_ns:
        gap_start = timestamps[idx]
        gap_end = timestamps[idx + 1] if (idx + 1) < len(timestamps) else t_end_ns
        gap_len = max(age_ns, gap_end - gap_start)
        return None, (
            f"Age limit exceeded on {stream_desc}: "
            f"start={_format_ns(gap_start)}, length={_format_ms(gap_len)}, "
            f"age at {_format_ns(t_ns)} is {_format_ms(age_ns)} "
            f"(limit {_format_ms(max_age_ns)})"
        )
    return idx, None


def _check_action_sample(
    timestamps: list[int],
    t_ns: int,
    t_next_ns: int,
    delay_ns: int,
    max_held_age_ns: int,
    *,
    stream_desc: str,
    t_end_ns: int,
) -> tuple[int | None, bool, str | None]:
    win_start = t_ns + delay_ns
    win_end = t_next_ns + delay_ns
    idx = bisect_left(timestamps, win_start)
    if idx < len(timestamps) and timestamps[idx] < win_end:
        return idx, False, None

    # No command in [t + delay, t + delay + 1/fps): hold last command before window.
    prev_idx = idx - 1
    if prev_idx < 0:
        next_ts = timestamps[0]
        gap_len = max(0, next_ts - win_start)
        return None, False, (
            f"Gap on {stream_desc}: no command in window or prior command to hold at "
            f"{_format_ns(t_ns)} (start={_format_ns(win_start)}, "
            f"length={_format_ms(gap_len)})"
        )
    held_age_ns = win_start - timestamps[prev_idx]
    if held_age_ns > max_held_age_ns:
        gap_start = timestamps[prev_idx]
        gap_end = timestamps[idx] if idx < len(timestamps) else (t_end_ns + delay_ns)
        gap_len = max(held_age_ns, gap_end - gap_start)
        return None, False, (
            f"Held-action age limit exceeded on {stream_desc}: "
            f"start={_format_ns(gap_start)}, length={_format_ms(gap_len)}, "
            f"held age at {_format_ns(t_ns)} is {_format_ms(held_age_ns)} "
            f"(limit {_format_ms(max_held_age_ns)})"
        )
    return prev_idx, True, None


def resample_recording(
    streams: RecordingStreams,
    policy: PairingPolicy | None = None,
) -> list[ResampledEpisode]:
    """Pair state, action, and camera streams into one or more episodes."""
    policy = policy or PairingPolicy()
    policy.validate()

    # Validate joints and finite values upfront before any output or grid work.
    state_joints = _resolve_stream_joints(
        streams.states,
        policy.state_joint_names,
        topic=streams.state_topic,
        stream_label="state",
    )
    action_joints = _resolve_stream_joints(
        streams.actions,
        policy.action_joint_names,
        topic=streams.action_topic,
        stream_label="action",
    )

    state_values, state_feature_names = _extract_aligned_vectors(
        streams.states,
        state_joints,
        topic=streams.state_topic,
        stream_label="state",
        include_velocity=policy.include_velocity,
        include_effort=policy.include_effort,
    )
    action_values, action_feature_names = _extract_aligned_vectors(
        streams.actions,
        action_joints,
        topic=streams.action_topic,
        stream_label="action",
        include_velocity=False,
        include_effort=False,
    )

    # Validate aspect ratio of camera frames before grid pairing.
    resized_cameras: dict[str, list[np.ndarray]] = {}
    for cam_name, frames in streams.cameras.items():
        first_shape: tuple[int, int] | None = None
        cam_list: list[np.ndarray] = []
        for frame in frames:
            img = _resize_preserving_aspect(
                frame.rgb, policy.image_size, camera_name=cam_name
            )
            shape_hw = (int(img.shape[0]), int(img.shape[1]))
            if first_shape is None:
                first_shape = shape_hw
            elif shape_hw != first_shape:
                raise ExportError(
                    f"Camera '{cam_name}' changed resolution mid-recording from "
                    f"{first_shape} to {shape_hw}"
                )
            cam_list.append(img)
        resized_cameras[cam_name] = cam_list

    state_ts = [m.timestamp_ns for m in streams.states]
    action_ts = [m.timestamp_ns for m in streams.actions]
    cam_ts = {
        cam_name: [f.timestamp_ns for f in frames]
        for cam_name, frames in streams.cameras.items()
    }

    stream_spans: list[tuple[str, int, int]] = [
        (f"state ({streams.state_topic})", state_ts[0], state_ts[-1]),
        (f"action ({streams.action_topic})", action_ts[0], action_ts[-1]),
    ]
    for cam_name, ts_list in cam_ts.items():
        stream_spans.append(
            (f"camera:{cam_name} ({streams.camera_topics[cam_name]})", ts_list[0], ts_list[-1])
        )

    earliest_start_ns = min(start for _, start, _ in stream_spans)
    t_start_ns = max(start for _, start, _ in stream_spans)
    t_end_ns = min(end for _, _, end in stream_spans)

    if t_start_ns > t_end_ns:
        spans_desc = ", ".join(
            f"{name}=[{_format_ns(s)}, {_format_ns(e)}]" for name, s, e in stream_spans
        )
        raise ExportError(
            f"Streams in '{streams.source_path}' do not overlap: {spans_desc}"
        )

    collected_warnings: list[str] = []
    if t_start_ns > earliest_start_ns:
        cropped_ns = t_start_ns - earliest_start_ns
        late_streams = [name for name, start, _ in stream_spans if start == t_start_ns]
        msg = (
            f"Late-starting stream(s) {', '.join(late_streams)} cropped "
            f"{_format_ms(cropped_ns)} ({cropped_ns / 1_000_000_000:.6f}s) "
            f"from the start of '{streams.source_path.name}'"
        )
        collected_warnings.append(msg)
        warnings.warn(msg, UserWarning, stacklevel=2)
        logger.warning("%s", msg)

    delay_ns = _ms_to_ns(policy.action_delay_ms)
    max_state_age_ns = _ms_to_ns(policy.max_state_age_ms)
    max_camera_age_ns = _ms_to_ns(policy.max_camera_age_ms)
    max_action_age_ns = _ms_to_ns(policy.max_action_age_ms)

    # Generate uniform grid times t_k <= t_end_ns.
    grid_ns: list[int] = []
    k = 0
    while True:
        t_k = t_start_ns + round(k * 1_000_000_000 / policy.fps)
        if t_k > t_end_ns:
            break
        grid_ns.append(t_k)
        k += 1

    if not grid_ns:
        raise ExportError(
            f"Overlap window [{_format_ns(t_start_ns)}, {_format_ns(t_end_ns)}] "
            f"produced 0 frames at {policy.fps} fps"
        )

    episodes: list[ResampledEpisode] = []
    seg_ts: list[int] = []
    seg_state_idx: list[int] = []
    seg_action_idx: list[int] = []
    seg_cam_idx: dict[str, list[int]] = {name: [] for name in streams.cameras}
    seg_held_count = 0

    def _flush_segment() -> None:
        nonlocal seg_ts, seg_state_idx, seg_action_idx, seg_cam_idx, seg_held_count
        if not seg_ts:
            return
        t0 = seg_ts[0]
        ts_arr = np.asarray(seg_ts, dtype=np.int64)
        ts_s = (ts_arr - t0).astype(np.float64) / 1_000_000_000.0
        episodes.append(
            ResampledEpisode(
                timestamps_ns=ts_arr,
                timestamps_s=ts_s,
                state=state_values[seg_state_idx].astype(np.float32),
                action=action_values[seg_action_idx].astype(np.float32),
                cameras={
                    cam_name: np.stack(
                        [resized_cameras[cam_name][idx] for idx in idxs], axis=0
                    )
                    for cam_name, idxs in seg_cam_idx.items()
                },
                state_feature_names=state_feature_names,
                action_feature_names=action_feature_names,
                state_joint_names=state_joints,
                action_joint_names=action_joints,
                held_action_frames=seg_held_count,
                warnings=tuple(collected_warnings) if not episodes else (),
            )
        )
        seg_ts = []
        seg_state_idx = []
        seg_action_idx = []
        seg_cam_idx = {name: [] for name in streams.cameras}
        seg_held_count = 0

    for idx_k, t_k in enumerate(grid_ns):
        t_next = t_start_ns + round((idx_k + 1) * 1_000_000_000 / policy.fps)

        s_idx, s_err = _check_causal_sample(
            state_ts,
            t_k,
            max_state_age_ns,
            stream_desc=f"state ({streams.state_topic})",
            t_end_ns=t_end_ns,
        )
        if s_err is not None:
            if policy.on_gap == "error":
                raise ExportError(s_err)
            _flush_segment()
            continue

        cam_chosen: dict[str, int] = {}
        cam_err: str | None = None
        for cam_name, ts_list in cam_ts.items():
            c_idx, err = _check_causal_sample(
                ts_list,
                t_k,
                max_camera_age_ns,
                stream_desc=f"camera:{cam_name} ({streams.camera_topics[cam_name]})",
                t_end_ns=t_end_ns,
            )
            if err is not None:
                cam_err = err
                break
            assert c_idx is not None
            cam_chosen[cam_name] = c_idx

        if cam_err is not None:
            if policy.on_gap == "error":
                raise ExportError(cam_err)
            _flush_segment()
            continue

        a_idx, is_held, a_err = _check_action_sample(
            action_ts,
            t_k,
            t_next,
            delay_ns,
            max_action_age_ns,
            stream_desc=f"action ({streams.action_topic})",
            t_end_ns=t_end_ns,
        )
        if a_err is not None:
            if policy.on_gap == "error":
                raise ExportError(a_err)
            _flush_segment()
            continue

        assert s_idx is not None and a_idx is not None
        seg_ts.append(t_k)
        seg_state_idx.append(s_idx)
        seg_action_idx.append(a_idx)
        for cam_name, c_idx in cam_chosen.items():
            seg_cam_idx[cam_name].append(c_idx)
        if is_held:
            seg_held_count += 1

    _flush_segment()

    if not episodes:
        raise ExportError(
            f"No valid frames remained in '{streams.source_path}' after gap filtering"
        )
    return episodes
