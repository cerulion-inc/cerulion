"""Deterministic fixed-rate resampling for Cerulion MCAP streams.

Resampling rule
---------------
1. Shared overlap window:
   ``t_start_ns = max(stream.first_ts for stream in required_streams)``
   ``t_end_ns = min(stream.last_ts for stream in required_streams)``
   Every exported frame lies inside the time span where state, action, and all
   configured camera streams have recorded coverage (no extrapolation).
2. Uniform fixed-rate grid at integer ``fps`` Hz:
   ``t_k = t_start_ns + round(k * 1_000_000_000 / fps)`` for ``k = 0, 1, ...``
   while ``t_k <= t_end_ns``. Original recording timestamps are used only to
   sample and align the streams; LeRobot v3 stores uniform ``k / fps``
   timestamps per episode.
3. Numeric streams (``observation.state`` and ``action``):
   - ``"linear"`` (default): piecewise linear interpolation between bracketing
     samples ``t_i <= t_k <= t_{i+1}`` (exact value when ``t_i == t_k``).
   - ``"nearest"``: nearest sample by ``|t_sample - t_k|`` (ties break to the
     earlier sample for determinism).
   - ``"previous"``: zero-order hold (latest sample with ``t_sample <= t_k``).
4. Camera streams (``observation.images.<name>``):
   Always ``"nearest"`` (nearest-neighbor frame selection by ``|t_frame - t_k|``,
   ties break to the earlier frame). Images are never linearly blended.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

import numpy as np
from PIL import Image as PilImage

from cerulion_lerobot_export.reader import RecordingStreams
from cerulion_lerobot_export.wire import CameraFrameMessage, JointStateMessage

NumericResamplingMode = Literal["linear", "nearest", "previous"]
CameraResamplingMode = Literal["nearest"]

_VALID_NUMERIC_MODES = frozenset({"linear", "nearest", "previous"})


@dataclass(frozen=True)
class ResamplingPolicy:
    """Explicit fixed-rate resampling configuration."""

    fps: int = 30
    state_mode: NumericResamplingMode = "linear"
    action_mode: NumericResamplingMode = "linear"
    camera_mode: CameraResamplingMode = "nearest"
    joint_names: tuple[str, ...] | None = None
    include_velocity: bool = False
    include_effort: bool = False
    max_gap_s: float | None = None
    image_size: tuple[int, int] | None = None  # (height, width)

    def __post_init__(self) -> None:
        if isinstance(self.fps, bool) or not isinstance(self.fps, int) or self.fps <= 0:
            raise ValueError(f"fps must be a positive integer, got {self.fps!r}")
        if self.state_mode not in _VALID_NUMERIC_MODES:
            raise ValueError(f"unsupported state_mode {self.state_mode!r}")
        if self.action_mode not in _VALID_NUMERIC_MODES:
            raise ValueError(f"unsupported action_mode {self.action_mode!r}")
        if self.camera_mode != "nearest":
            raise ValueError(f"camera_mode must be 'nearest', got {self.camera_mode!r}")
        if self.max_gap_s is not None and self.max_gap_s <= 0.0:
            raise ValueError(f"max_gap_s must be positive, got {self.max_gap_s!r}")
        if self.image_size is not None:
            h, w = self.image_size
            if h <= 0 or w <= 0:
                raise ValueError(f"image_size must be positive (height, width), got {self.image_size!r}")


@dataclass(frozen=True)
class ResampledEpisode:
    """Aligned fixed-rate arrays ready to write into a LeRobot v3 episode."""

    fps: int
    num_frames: int
    joint_names: tuple[str, ...]
    state_feature_names: tuple[str, ...]
    action_feature_names: tuple[str, ...]
    states: np.ndarray  # shape (N, D_state), float32
    actions: np.ndarray  # shape (N, D_action), float32
    cameras: dict[str, list[np.ndarray]]  # name -> list of (H, W, 3) uint8
    camera_shapes: dict[str, tuple[int, int, int]]  # name -> (H, W, 3)


def _resolve_joint_order(
    states: Sequence[JointStateMessage],
    explicit_names: tuple[str, ...] | None,
) -> tuple[str, ...]:
    if explicit_names is not None:
        if len(explicit_names) == 0:
            raise ValueError("joint_names must not be empty")
        if len(set(explicit_names)) != len(explicit_names):
            raise ValueError(f"joint_names contains duplicates: {explicit_names}")
        return tuple(explicit_names)

    first = states[0]
    if first.names:
        if len(set(first.names)) != len(first.names):
            raise ValueError(f"state message contains duplicate joint names: {first.names}")
        return first.names
    return tuple(f"joint_{i}" for i in range(len(first.positions)))


def _align_joint_vector(
    msg: JointStateMessage,
    target_names: tuple[str, ...],
    *,
    field: Literal["positions", "velocities", "efforts"],
    stream_label: str,
) -> np.ndarray:
    raw = getattr(msg, field)
    if len(raw) == 0:
        raise ValueError(f"{stream_label} message at {msg.timestamp_ns}ns has empty {field}")
    if not msg.names:
        if len(raw) != len(target_names):
            raise ValueError(
                f"{stream_label} message has {len(raw)} unnamed {field}, "
                f"expected {len(target_names)}"
            )
        return np.asarray(raw, dtype=np.float64)

    if len(msg.names) != len(raw):
        raise ValueError(
            f"{stream_label} message has {len(msg.names)} names but {len(raw)} {field}"
        )
    index_by_name = {name: idx for idx, name in enumerate(msg.names)}
    if len(index_by_name) != len(msg.names):
        raise ValueError(f"{stream_label} message contains duplicate joint names: {msg.names}")

    missing = [name for name in target_names if name not in index_by_name]
    if missing:
        raise ValueError(
            f"{stream_label} message is missing required joint(s): {missing} "
            f"(available: {list(msg.names)})"
        )
    return np.asarray([raw[index_by_name[name]] for name in target_names], dtype=np.float64)


def _dedup_numeric_stream(
    timestamps_ns: Sequence[int],
    values: Sequence[np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    """Keep the last sample for any duplicate timestamp so timestamps are strictly increasing."""
    dedup_ts: list[int] = []
    dedup_vals: list[np.ndarray] = []
    for ts, val in zip(timestamps_ns, values, strict=True):
        if dedup_ts and ts == dedup_ts[-1]:
            dedup_vals[-1] = val
        else:
            dedup_ts.append(ts)
            dedup_vals.append(val)
    return np.asarray(dedup_ts, dtype=np.int64), np.vstack(dedup_vals).astype(np.float64)


def _check_max_gap(timestamps_ns: np.ndarray, max_gap_s: float | None, label: str) -> None:
    if max_gap_s is None or len(timestamps_ns) < 2:
        return
    max_gap_ns = int(round(max_gap_s * 1_000_000_000))
    diffs = np.diff(timestamps_ns)
    worst = int(diffs.max())
    if worst > max_gap_ns:
        raise ValueError(
            f"{label} stream has a gap of {worst / 1e9:.4f}s, exceeding max_gap_s={max_gap_s}"
        )


def _resample_numeric(
    src_ts: np.ndarray,
    src_vals: np.ndarray,
    grid_ts: np.ndarray,
    mode: NumericResamplingMode,
) -> np.ndarray:
    """Resample ``(M, D)`` numeric samples onto ``grid_ts`` (all within ``[src_ts[0], src_ts[-1]]``)."""
    num_frames = len(grid_ts)
    dim = src_vals.shape[1]
    out = np.empty((num_frames, dim), dtype=np.float32)

    if len(src_ts) == 1:
        out[:] = src_vals[0].astype(np.float32)
        return out

    # idx_right is the smallest index with src_ts[idx_right] >= t_k.
    idx_right = np.searchsorted(src_ts, grid_ts, side="left")
    idx_right = np.clip(idx_right, 0, len(src_ts) - 1)

    if mode == "linear":
        for k, (t_k, r) in enumerate(zip(grid_ts, idx_right, strict=True)):
            if src_ts[r] == t_k or r == 0:
                out[k] = src_vals[r].astype(np.float32)
            else:
                l = r - 1
                t0 = int(src_ts[l])
                t1 = int(src_ts[r])
                alpha = (int(t_k) - t0) / (t1 - t0)
                out[k] = ((1.0 - alpha) * src_vals[l] + alpha * src_vals[r]).astype(np.float32)
        return out

    if mode == "nearest":
        for k, (t_k, r) in enumerate(zip(grid_ts, idx_right, strict=True)):
            if src_ts[r] == t_k or r == 0:
                out[k] = src_vals[r].astype(np.float32)
            else:
                l = r - 1
                # Ties break to earlier sample (<=) for determinism.
                if (int(t_k) - int(src_ts[l])) <= (int(src_ts[r]) - int(t_k)):
                    out[k] = src_vals[l].astype(np.float32)
                else:
                    out[k] = src_vals[r].astype(np.float32)
        return out

    if mode == "previous":
        # Latest sample with src_ts[i] <= t_k.
        idx_prev = np.searchsorted(src_ts, grid_ts, side="right") - 1
        idx_prev = np.clip(idx_prev, 0, len(src_ts) - 1)
        out[:] = src_vals[idx_prev].astype(np.float32)
        return out

    raise ValueError(f"unsupported numeric resampling mode {mode!r}")


def _resample_camera(
    frames: Sequence[CameraFrameMessage],
    grid_ts: np.ndarray,
    *,
    camera_name: str,
    image_size: tuple[int, int] | None,
) -> tuple[list[np.ndarray], tuple[int, int, int]]:
    # Deduplicate identical timestamps (keep last frame at same timestamp).
    dedup_ts: list[int] = []
    dedup_imgs: list[np.ndarray] = []
    for frame in frames:
        if dedup_ts and frame.timestamp_ns == dedup_ts[-1]:
            dedup_imgs[-1] = frame.rgb
        else:
            dedup_ts.append(frame.timestamp_ns)
            dedup_imgs.append(frame.rgb)

    src_ts = np.asarray(dedup_ts, dtype=np.int64)
    idx_right = np.searchsorted(src_ts, grid_ts, side="left")
    idx_right = np.clip(idx_right, 0, len(src_ts) - 1)

    selected: list[np.ndarray] = []
    expected_shape: tuple[int, int, int] | None = None

    for t_k, r in zip(grid_ts, idx_right, strict=True):
        if src_ts[r] == t_k or r == 0:
            chosen = dedup_imgs[r]
        else:
            l = r - 1
            if (int(t_k) - int(src_ts[l])) <= (int(src_ts[r]) - int(t_k)):
                chosen = dedup_imgs[l]
            else:
                chosen = dedup_imgs[r]

        if image_size is not None and chosen.shape[:2] != image_size:
            target_h, target_w = image_size
            resized = PilImage.fromarray(chosen, mode="RGB").resize(
                (target_w, target_h), PilImage.Resampling.BILINEAR
            )
            chosen = np.asarray(resized, dtype=np.uint8)

        if chosen.ndim != 3 or chosen.shape[2] != 3 or chosen.dtype != np.uint8:
            raise ValueError(
                f"camera {camera_name!r} produced invalid image array "
                f"(shape={chosen.shape}, dtype={chosen.dtype})"
            )
        if expected_shape is None:
            expected_shape = (int(chosen.shape[0]), int(chosen.shape[1]), 3)
        elif chosen.shape != expected_shape:
            raise ValueError(
                f"camera {camera_name!r} frame shape changed from {expected_shape} "
                f"to {chosen.shape}; pass image_size=(H, W) to normalize"
            )
        selected.append(chosen)

    assert expected_shape is not None
    return selected, expected_shape


def _build_fixed_rate_grid(t_start_ns: int, t_end_ns: int, fps: int) -> np.ndarray:
    if t_end_ns < t_start_ns:
        raise ValueError(
            f"streams have no overlapping time window (t_start_ns={t_start_ns} > t_end_ns={t_end_ns})"
        )
    grid: list[int] = []
    k = 0
    while True:
        t_k = t_start_ns + round(k * 1_000_000_000 / fps)
        if t_k > t_end_ns:
            break
        grid.append(t_k)
        k += 1
    if not grid:
        raise ValueError("fixed-rate grid produced zero frames")
    return np.asarray(grid, dtype=np.int64)


def resample_episode(
    streams: RecordingStreams,
    policy: ResamplingPolicy,
) -> ResampledEpisode:
    """Resample decoded state, action, and camera streams onto a shared fixed-rate grid."""
    joint_names = _resolve_joint_order(streams.states, policy.joint_names)

    # Assemble state vectors (position + optional velocity/effort).
    state_feature_names: list[str] = [f"{name}.pos" for name in joint_names]
    if policy.include_velocity:
        state_feature_names.extend(f"{name}.vel" for name in joint_names)
    if policy.include_effort:
        state_feature_names.extend(f"{name}.eff" for name in joint_names)

    action_feature_names: tuple[str, ...] = tuple(f"{name}.pos" for name in joint_names)

    state_vectors: list[np.ndarray] = []
    for msg in streams.states:
        parts = [
            _align_joint_vector(msg, joint_names, field="positions", stream_label="state")
        ]
        if policy.include_velocity:
            parts.append(
                _align_joint_vector(msg, joint_names, field="velocities", stream_label="state")
            )
        if policy.include_effort:
            parts.append(
                _align_joint_vector(msg, joint_names, field="efforts", stream_label="state")
            )
        state_vectors.append(np.concatenate(parts))

    action_vectors = [
        _align_joint_vector(msg, joint_names, field="positions", stream_label="action")
        for msg in streams.actions
    ]

    state_ts, state_vals = _dedup_numeric_stream(
        [m.timestamp_ns for m in streams.states], state_vectors
    )
    action_ts, action_vals = _dedup_numeric_stream(
        [m.timestamp_ns for m in streams.actions], action_vectors
    )

    _check_max_gap(state_ts, policy.max_gap_s, "state")
    _check_max_gap(action_ts, policy.max_gap_s, "action")

    first_timestamps = [int(state_ts[0]), int(action_ts[0])]
    last_timestamps = [int(state_ts[-1]), int(action_ts[-1])]
    for cam_name, cam_frames in sorted(streams.cameras.items()):
        cam_ts = np.asarray([f.timestamp_ns for f in cam_frames], dtype=np.int64)
        _check_max_gap(cam_ts, policy.max_gap_s, f"camera:{cam_name}")
        first_timestamps.append(int(cam_ts[0]))
        last_timestamps.append(int(cam_ts[-1]))

    t_start_ns = max(first_timestamps)
    t_end_ns = min(last_timestamps)
    grid_ts = _build_fixed_rate_grid(t_start_ns, t_end_ns, policy.fps)

    resampled_states = _resample_numeric(state_ts, state_vals, grid_ts, policy.state_mode)
    resampled_actions = _resample_numeric(action_ts, action_vals, grid_ts, policy.action_mode)

    resampled_cameras: dict[str, list[np.ndarray]] = {}
    camera_shapes: dict[str, tuple[int, int, int]] = {}
    for cam_name in sorted(streams.cameras):
        imgs, shape = _resample_camera(
            streams.cameras[cam_name],
            grid_ts,
            camera_name=cam_name,
            image_size=policy.image_size,
        )
        resampled_cameras[cam_name] = imgs
        camera_shapes[cam_name] = shape

    return ResampledEpisode(
        fps=policy.fps,
        num_frames=len(grid_ts),
        joint_names=joint_names,
        state_feature_names=tuple(state_feature_names),
        action_feature_names=action_feature_names,
        states=resampled_states,
        actions=resampled_actions,
        cameras=resampled_cameras,
        camera_shapes=camera_shapes,
    )
