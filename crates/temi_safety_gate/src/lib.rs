// SPDX-License-Identifier: AGPL-3.0-only
//! Temi V3 teleoperation safety gate.
//!
//! Enforces three invariants on every teleop cycle:
//! 1. **300 ms monotonic deadman watchdog**: when more than 300 ms elapses
//!    without a fresh teleop heartbeat, motion is zeroed and a stop is emitted.
//! 2. **Pilot clamps**:
//!    - `skidJoy` `x` clamped to `[-0.35, 0.50]` (non-finite values safe-zeroed)
//!    - `skidJoy` `y` clamped to `[-0.50, 0.50]` (non-finite values safe-zeroed)
//!    - `smart = true` always enforced on `skidJoy`
//!    - `tiltAngle` clamped to `[-25, 50]` degrees (non-finite values safe-zeroed)
//! 3. **6-level precedence state machine** (highest to lowest):
//!    - Level 1: Physical / Hardware E-Stop
//!    - Level 2: Remote / OpsHost E-Stop latch
//!    - Level 3: Local user override (touch / screen / voice / physical interaction)
//!    - Level 4: Safety interlock (obstacle / cliff / dock-charging)
//!    - Level 5: Deadman watchdog timeout (>300 ms stale teleop heartbeat)
//!    - Level 6: Active clamped teleop command
//!
//! Canonical MCAP topics:
//! - `/teleop/cmd_requested`
//! - `/teleop/cmd_applied`
//! - `/temi/state`
//! - `/temi/safety_inputs` (recorded local safety condition updates)
//! - `/temi/remote_estop` (recorded OpsHost e-stop latch transitions)

#![forbid(unsafe_code)]
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]

use std::fmt;
use std::io::Cursor;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::prelude::*;
use cerulion_core::state::CerulionState;
use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use cerulion_core::TransportError;
use native_ros2_messages::std_msgs::String as RosString;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Canonical MCAP topic for incoming operator teleop commands.
pub const TOPIC_CMD_REQUESTED: &str = "/teleop/cmd_requested";
/// Canonical MCAP topic for post-gate clamped/zeroed commands sent to Temi.
pub const TOPIC_CMD_APPLIED: &str = "/teleop/cmd_applied";
/// Canonical MCAP topic for robot safety state and telemetry snapshots.
pub const TOPIC_TEMI_STATE: &str = "/temi/state";
/// Recorded MCAP topic carrying local physical e-stop, user override, and
/// obstacle/cliff/dock safety interlock updates into [`TemiSafetyGateNode`].
pub const TOPIC_SAFETY_INPUTS: &str = "/temi/safety_inputs";
/// Recorded MCAP topic carrying remote OpsHost e-stop latch transitions into
/// [`TemiSafetyGateNode`] so replay reproduces e-stop changes identically.
pub const TOPIC_REMOTE_ESTOP: &str = "/temi/remote_estop";

/// Deadman watchdog timeout: 300 ms on a monotonic clock.
pub const DEADMAN_TIMEOUT: Duration = Duration::from_millis(300);
/// Deadman watchdog timeout in nanoseconds.
pub const DEADMAN_TIMEOUT_NS: u64 = 300_000_000;

/// Minimum `skidJoy` linear x command (reverse).
pub const SKID_JOY_X_MIN: f64 = -0.35;
/// Maximum `skidJoy` linear x command (forward).
pub const SKID_JOY_X_MAX: f64 = 0.50;
/// Minimum `skidJoy` angular y command.
pub const SKID_JOY_Y_MIN: f64 = -0.50;
/// Maximum `skidJoy` angular y command.
pub const SKID_JOY_Y_MAX: f64 = 0.50;
/// Minimum `tiltAngle` in degrees.
pub const TILT_ANGLE_MIN_DEG: i32 = -25;
/// Maximum `tiltAngle` in degrees.
pub const TILT_ANGLE_MAX_DEG: i32 = 50;

/// Observable counter of [`TemiSafetyGateNode`] ticks executed in this process.
static NODE_TICK_COUNT: AtomicU64 = AtomicU64::new(0);

/// Number of ticks executed by [`TemiSafetyGateNode`] instances in this process.
pub fn node_tick_count() -> u64 {
    NODE_TICK_COUNT.load(Ordering::SeqCst)
}

/// Errors produced by `temi_safety_gate`.
#[derive(Debug, Error)]
pub enum SafetyGateError {
    /// Failed to parse a teleop command JSON payload.
    #[error("invalid teleop command payload: {0}")]
    InvalidPayload(#[from] serde_json::Error),
}

/// Injectable monotonic clock seam for deterministic watchdog evaluation.
pub trait MonotonicClock: Send + Sync {
    /// Current monotonic timestamp in nanoseconds.
    fn now_ns(&self) -> u64;
}

/// Production monotonic clock backed by [`std::time::Instant`].
#[derive(Debug)]
pub struct SystemMonotonicClock {
    origin: Instant,
}

impl SystemMonotonicClock {
    /// Anchor a new monotonic clock at the current instant.
    pub fn new() -> Self {
        Self {
            origin: Instant::now(),
        }
    }
}

impl Default for SystemMonotonicClock {
    fn default() -> Self {
        Self::new()
    }
}

impl MonotonicClock for SystemMonotonicClock {
    fn now_ns(&self) -> u64 {
        let elapsed = self.origin.elapsed().as_nanos();
        u64::try_from(elapsed).unwrap_or(u64::MAX)
    }
}

/// Deterministic manual clock for unit and integration tests.
#[derive(Debug, Default)]
pub struct ManualClock {
    now_ns: AtomicU64,
}

impl ManualClock {
    /// Create a manual clock initialized to `initial_ns`.
    pub fn new(initial_ns: u64) -> Self {
        Self {
            now_ns: AtomicU64::new(initial_ns),
        }
    }

    /// Advance the clock by `delta_ms` milliseconds.
    pub fn advance_ms(&self, delta_ms: u64) {
        self.advance_ns(delta_ms.saturating_mul(1_000_000));
    }

    /// Advance the clock by `delta_ns` nanoseconds.
    pub fn advance_ns(&self, delta_ns: u64) {
        self.now_ns.fetch_add(delta_ns, Ordering::SeqCst);
    }

    /// Set the clock to an exact nanosecond value.
    pub fn set_ns(&self, value_ns: u64) {
        self.now_ns.store(value_ns, Ordering::SeqCst);
    }
}

impl MonotonicClock for ManualClock {
    fn now_ns(&self) -> u64 {
        self.now_ns.load(Ordering::SeqCst)
    }
}

/// Explicit 6-level local-override and E-stop precedence state machine.
///
/// Ordered strictly from highest priority (Level 1) to lowest priority (Level 6).
/// Levels 1 through 5 always halt motion (`skid_x = 0.0`, `skid_y = 0.0`,
/// `smart = true`, `stop_movement = true`). Only Level 6 allows clamped teleop.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PrecedenceLevel {
    /// Level 1: Physical / Hardware E-Stop.
    PhysicalHardwareEstop = 1,
    /// Level 2: Remote / OpsHost E-Stop latch.
    RemoteOpsHostEstop = 2,
    /// Level 3: Local user override (touch / screen / voice / physical interaction).
    LocalUserOverride = 3,
    /// Level 4: Safety interlock (obstacle / cliff / dock-charging).
    SafetyInterlock = 4,
    /// Level 5: Deadman watchdog timeout (>300 ms stale teleop heartbeat).
    DeadmanWatchdogTimeout = 5,
    /// Level 6: Active clamped teleop command.
    ActiveClampedTeleop = 6,
}

impl PrecedenceLevel {
    /// Numeric priority rank (`1` = highest, `6` = lowest).
    pub const fn rank(self) -> u8 {
        self as u8
    }

    /// Whether this level halts robot motion.
    pub const fn halts_motion(self) -> bool {
        !matches!(self, Self::ActiveClampedTeleop)
    }
}

/// Safety input flags observed by the gate on each evaluation.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize, CerulionState)]
pub struct SafetyConditions {
    /// Level 1: Physical / hardware E-stop engaged on the robot.
    pub physical_hardware_estop: bool,
    /// Level 2: Remote / OpsHost E-stop latch engaged.
    pub remote_opshost_estop: bool,
    /// Level 3: Local user override active (touch / screen / voice / physical).
    pub local_user_override: bool,
    /// Level 4: Safety interlock active (obstacle / cliff / dock-charging).
    pub safety_interlock: bool,
}

/// Partial update published on `/temi/safety_inputs` for local robot safety
/// conditions (Levels 1, 3, and 4).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SafetyInputsUpdate {
    /// Level 1: Physical / hardware E-stop engaged on the robot.
    #[serde(default)]
    pub physical_hardware_estop: Option<bool>,
    /// Level 3: Local user override active (touch / screen / voice / physical).
    #[serde(default)]
    pub local_user_override: Option<bool>,
    /// Level 4: Safety interlock active (obstacle / cliff / dock-charging).
    #[serde(default)]
    pub safety_interlock: Option<bool>,
}

impl SafetyInputsUpdate {
    /// Whether this update carries a complete snapshot of all three local
    /// safety conditions (`physical_hardware_estop`, `local_user_override`,
    /// and `safety_interlock`).
    pub const fn is_complete_snapshot(&self) -> bool {
        self.physical_hardware_estop.is_some()
            && self.local_user_override.is_some()
            && self.safety_interlock.is_some()
    }
}

/// Remote OpsHost e-stop transition published on `/temi/remote_estop`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RemoteEstopSignal {
    /// True when the remote OpsHost e-stop latch is engaged.
    pub engaged: bool,
}

/// Raw teleop command received on `/teleop/cmd_requested`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, CerulionState)]
pub struct TeleopCommandRequested {
    /// Requested `skidJoy` linear x velocity.
    pub x: f64,
    /// Requested `skidJoy` angular y velocity.
    pub y: f64,
    /// Requested `smart` flag (the gate always enforces `true`).
    #[serde(default = "default_smart_true")]
    pub smart: bool,
    /// Optional requested head `tiltAngle` in degrees.
    #[serde(default)]
    pub tilt_angle_deg: Option<f64>,
    /// Optional tilt speed in `[0.0, 1.0]`.
    #[serde(default)]
    pub tilt_speed: Option<f64>,
    /// Monotonic sequence number from the operator.
    #[serde(default)]
    pub seq: u64,
}

fn default_smart_true() -> bool {
    true
}

/// Post-gate command emitted on `/teleop/cmd_applied`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TeleopCommandApplied {
    /// Clamped or zeroed `skidJoy` linear x velocity (`[-0.35, 0.50]`).
    pub x: f64,
    /// Clamped or zeroed `skidJoy` angular y velocity (`[-0.50, 0.50]`).
    pub y: f64,
    /// Always `true` on applied `skidJoy` commands.
    pub smart: bool,
    /// Clamped head `tiltAngle` in degrees (`[-25, 50]`), omitted when halted.
    #[serde(default)]
    pub tilt_angle_deg: Option<i32>,
    /// True when the robot driver must call `stopMovement()`.
    pub stop_movement: bool,
    /// Active precedence level that produced this output.
    pub precedence: PrecedenceLevel,
    /// Numeric rank (`1..=6`) of the active precedence level.
    pub precedence_rank: u8,
    /// Sequence number of the command that produced this output.
    pub seq: u64,
    /// Monotonic evaluation timestamp in nanoseconds.
    pub stamp_ns: u64,
}

/// Robot state snapshot emitted on `/temi/state`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TemiStateSnapshot {
    /// Active precedence level (`1..=6`).
    pub precedence: PrecedenceLevel,
    /// Numeric rank (`1..=6`) of the active precedence level.
    pub precedence_rank: u8,
    /// Active safety conditions.
    pub conditions: SafetyConditions,
    /// True when the 300 ms deadman watchdog is currently expired.
    pub deadman_expired: bool,
    /// Elapsed milliseconds since the last accepted teleop heartbeat, if any.
    pub heartbeat_age_ms: Option<u64>,
    /// Whether robot motion is currently halted.
    pub motion_halted: bool,
    /// Monotonic evaluation timestamp in nanoseconds.
    pub stamp_ns: u64,
}

/// Clamp a finite float to `[min, max]`, mapping `NaN` and `+/-Inf` to `0.0`.
pub fn clamp_finite_or_zero(value: f64, min: f64, max: f64) -> f64 {
    if !value.is_finite() {
        return 0.0;
    }
    let clamped = value.clamp(min, max);
    if clamped == 0.0 {
        0.0
    } else {
        clamped
    }
}

/// Clamp a `skidJoy` `x` value to `[-0.35, 0.50]`, safe-zeroing non-finite inputs.
pub fn clamp_skid_x(x: f64) -> f64 {
    clamp_finite_or_zero(x, SKID_JOY_X_MIN, SKID_JOY_X_MAX)
}

/// Clamp a `skidJoy` `y` value to `[-0.50, 0.50]`, safe-zeroing non-finite inputs.
pub fn clamp_skid_y(y: f64) -> f64 {
    clamp_finite_or_zero(y, SKID_JOY_Y_MIN, SKID_JOY_Y_MAX)
}

/// Clamp a `tiltAngle` in degrees to `[-25, 50]`, safe-zeroing non-finite inputs.
pub fn clamp_tilt_angle_deg(degrees: f64) -> i32 {
    if !degrees.is_finite() {
        return 0;
    }
    let clamped = degrees.clamp(f64::from(TILT_ANGLE_MIN_DEG), f64::from(TILT_ANGLE_MAX_DEG));
    clamped.round() as i32
}

/// Pure precedence decision across all 6 levels.
pub fn resolve_precedence(conditions: SafetyConditions, deadman_expired: bool) -> PrecedenceLevel {
    if conditions.physical_hardware_estop {
        PrecedenceLevel::PhysicalHardwareEstop
    } else if conditions.remote_opshost_estop {
        PrecedenceLevel::RemoteOpsHostEstop
    } else if conditions.local_user_override {
        PrecedenceLevel::LocalUserOverride
    } else if conditions.safety_interlock {
        PrecedenceLevel::SafetyInterlock
    } else if deadman_expired {
        PrecedenceLevel::DeadmanWatchdogTimeout
    } else {
        PrecedenceLevel::ActiveClampedTeleop
    }
}

/// Stateful safety gate enforcing the 300 ms deadman watchdog, pilot clamps,
/// and 6-level precedence with safe recovery.
///
/// Derives [`CerulionState`] so mid-run node snapshots capture and restore the
/// complete gate state (conditions, active command, heartbeat timestamp, latest
/// safety transition timestamp, and recovery latch) for deterministic
/// Replay = Live.
#[derive(Debug, Clone, PartialEq, CerulionState)]
pub struct SafetyGate {
    conditions: SafetyConditions,
    last_cmd: Option<TeleopCommandRequested>,
    last_heartbeat_ns: Option<u64>,
    last_safety_transition_ns: Option<u64>,
    safety_inputs_lost: bool,
    require_fresh_heartbeat: bool,
}

/// One decoded input event drained during a [`TemiSafetyGateNode`] tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GateEventKind {
    /// Local safety condition update (Levels 1, 3, 4).
    SafetyInputs(SafetyInputsUpdate),
    /// Remote OpsHost e-stop latch transition (Level 2).
    RemoteEstop(RemoteEstopSignal),
    /// Incoming operator teleop command (Level 6 / watchdog refresh).
    TeleopCmd(TeleopCommandRequested),
}

/// Input frame annotated with its wire timestamp and deterministic tie-breakers
/// so [`TemiSafetyGateNode`] processes safety transitions and teleop commands
/// in arrival order rather than clearing stops before older queued commands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimedGateEvent {
    /// Frame wire timestamp in nanoseconds (`0` when unstamped).
    pub stamp_ns: u64,
    /// Effective sort timestamp computed per tick to preserve FIFO order on
    /// inputs with mixed stamped and unstamped frames.
    sort_stamp_ns: u64,
    /// Deterministic source rank for equal timestamps:
    /// `0` = local safety inputs, `1` = remote e-stop, `2` = teleop command.
    pub kind_rank: u8,
    /// Per-input FIFO index within the tick's accumulator batch.
    pub index: u8,
    /// Decoded event payload.
    pub kind: GateEventKind,
}

impl TimedGateEvent {
    /// Create a timed local safety-inputs event.
    pub const fn safety_inputs(stamp_ns: u64, index: u8, update: SafetyInputsUpdate) -> Self {
        Self {
            stamp_ns,
            sort_stamp_ns: stamp_ns,
            kind_rank: 0,
            index,
            kind: GateEventKind::SafetyInputs(update),
        }
    }

    /// Create a timed remote OpsHost e-stop event.
    pub const fn remote_estop(stamp_ns: u64, index: u8, signal: RemoteEstopSignal) -> Self {
        Self {
            stamp_ns,
            sort_stamp_ns: stamp_ns,
            kind_rank: 1,
            index,
            kind: GateEventKind::RemoteEstop(signal),
        }
    }

    /// Create a timed teleop command event.
    pub const fn teleop_cmd(stamp_ns: u64, index: u8, cmd: TeleopCommandRequested) -> Self {
        Self {
            stamp_ns,
            sort_stamp_ns: stamp_ns,
            kind_rank: 2,
            index,
            kind: GateEventKind::TeleopCmd(cmd),
        }
    }
}

impl Default for SafetyGate {
    fn default() -> Self {
        Self::new()
    }
}

impl SafetyGate {
    /// Create a new safety gate in the safe halted state (no heartbeat yet).
    pub fn new() -> Self {
        Self {
            conditions: SafetyConditions::default(),
            last_cmd: None,
            last_heartbeat_ns: None,
            last_safety_transition_ns: None,
            safety_inputs_lost: false,
            require_fresh_heartbeat: true,
        }
    }

    /// Latch a fail-closed stop when one or more `/temi/safety_inputs` frames
    /// were dropped/overrun before `tick()` could inspect them.
    ///
    /// Motion stays halted and incoming teleop commands are refused until a
    /// complete [`SafetyInputsUpdate`] snapshot (all three local safety fields
    /// present) restores the full local safety state.
    pub fn on_safety_inputs_dropped(&mut self, stamp_ns: u64) {
        self.safety_inputs_lost = true;
        self.require_fresh_heartbeat = true;
        self.last_cmd = None;
        self.record_safety_transition(stamp_ns);
    }

    /// Whether the gate is currently latched fail-closed due to dropped
    /// `/temi/safety_inputs` frames awaiting a complete safety snapshot.
    pub fn is_safety_inputs_lost(&self) -> bool {
        self.safety_inputs_lost
    }

    fn record_safety_transition(&mut self, stamp_ns: u64) {
        if stamp_ns > 0 {
            self.last_safety_transition_ns = Some(
                self.last_safety_transition_ns
                    .map_or(stamp_ns, |prev| prev.max(stamp_ns)),
            );
        }
    }

    fn apply_condition_change(flag: &mut bool, active: bool) -> bool {
        let transitioned = active || *flag;
        *flag = active;
        transitioned
    }

    /// Update Level 1: Physical / Hardware E-Stop.
    pub fn set_physical_hardware_estop(&mut self, active: bool) {
        self.set_physical_hardware_estop_at(active, 0);
    }

    fn set_physical_hardware_estop_at(&mut self, active: bool, stamp_ns: u64) -> bool {
        let transitioned =
            Self::apply_condition_change(&mut self.conditions.physical_hardware_estop, active);
        if active {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
        }
        if transitioned {
            self.record_safety_transition(stamp_ns);
        }
        transitioned
    }

    /// Update Level 2: Remote / OpsHost E-Stop latch.
    pub fn set_remote_opshost_estop(&mut self, active: bool) {
        self.set_remote_opshost_estop_at(active, 0);
    }

    fn set_remote_opshost_estop_at(&mut self, active: bool, stamp_ns: u64) -> bool {
        let transitioned =
            Self::apply_condition_change(&mut self.conditions.remote_opshost_estop, active);
        if active {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
        }
        if transitioned {
            self.record_safety_transition(stamp_ns);
        }
        transitioned
    }

    /// Update Level 3: Local user override (touch / screen / voice / physical).
    pub fn set_local_user_override(&mut self, active: bool) {
        self.set_local_user_override_at(active, 0);
    }

    fn set_local_user_override_at(&mut self, active: bool, stamp_ns: u64) -> bool {
        let transitioned =
            Self::apply_condition_change(&mut self.conditions.local_user_override, active);
        if active {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
        }
        if transitioned {
            self.record_safety_transition(stamp_ns);
        }
        transitioned
    }

    /// Update Level 4: Safety interlock (obstacle / cliff / dock-charging).
    pub fn set_safety_interlock(&mut self, active: bool) {
        self.set_safety_interlock_at(active, 0);
    }

    fn set_safety_interlock_at(&mut self, active: bool, stamp_ns: u64) -> bool {
        let transitioned =
            Self::apply_condition_change(&mut self.conditions.safety_interlock, active);
        if active {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
        }
        if transitioned {
            self.record_safety_transition(stamp_ns);
        }
        transitioned
    }

    /// Apply a partial local safety-inputs update.
    pub fn apply_safety_inputs(&mut self, update: SafetyInputsUpdate) {
        self.apply_safety_inputs_at(update, 0);
    }

    fn apply_safety_inputs_at(&mut self, update: SafetyInputsUpdate, stamp_ns: u64) -> bool {
        let mut transitioned = false;
        if let Some(active) = update.physical_hardware_estop {
            transitioned |= self.set_physical_hardware_estop_at(active, stamp_ns);
        }
        if let Some(active) = update.local_user_override {
            transitioned |= self.set_local_user_override_at(active, stamp_ns);
        }
        if let Some(active) = update.safety_interlock {
            transitioned |= self.set_safety_interlock_at(active, stamp_ns);
        }
        if self.safety_inputs_lost {
            if update.is_complete_snapshot() {
                self.safety_inputs_lost = false;
                transitioned = true;
                self.record_safety_transition(stamp_ns);
            } else {
                // Partial update cannot restore state after dropped frames:
                // stay latched fail-closed.
                self.require_fresh_heartbeat = true;
                self.last_cmd = None;
            }
        }
        transitioned
    }

    /// Current safety conditions.
    pub fn conditions(&self) -> SafetyConditions {
        self.conditions
    }

    /// Record a freshly received teleop command at monotonic time `now_ns`.
    ///
    /// Commands received while any Level 1..=4 stop/override/interlock or
    /// dropped-safety-inputs latch is active do not arm motion for later replay.
    pub fn on_teleop_command(&mut self, cmd: TeleopCommandRequested, now_ns: u64) {
        if self.safety_inputs_lost
            || self.conditions.physical_hardware_estop
            || self.conditions.remote_opshost_estop
            || self.conditions.local_user_override
            || self.conditions.safety_interlock
        {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
            return;
        }
        self.last_cmd = Some(cmd);
        self.last_heartbeat_ns = Some(now_ns);
        self.require_fresh_heartbeat = false;
    }

    /// Process a batch of safety updates, remote e-stop transitions, and teleop
    /// commands in chronological order while preserving per-input FIFO arrival
    /// order when timestamps are missing.
    ///
    /// Rejects any command whose timestamp is not strictly after the latest
    /// stop or clear transition, and fail-safe rejects commands in the same
    /// tick as an unstamped stop/clear transition.
    pub fn process_timed_events(&mut self, events: &mut [TimedGateEvent], eval_now_ns: u64) {
        // 1. Group by input and FIFO arrival index so mixed stamped/unstamped
        //    frames on any single input preserve their arrival order.
        events.sort_unstable_by_key(|event| (event.kind_rank, event.index));
        let mut last_rank = u8::MAX;
        let mut carry_stamp = 0u64;
        for event in events.iter_mut() {
            if event.kind_rank != last_rank {
                last_rank = event.kind_rank;
                carry_stamp = 0;
            }
            let effective = if event.stamp_ns == 0 {
                carry_stamp
            } else {
                event.stamp_ns.max(carry_stamp)
            };
            event.sort_stamp_ns = effective;
            carry_stamp = effective;
        }

        // 2. Merge across inputs chronologically with deterministic tie-breakers.
        events.sort_unstable_by_key(|event| (event.sort_stamp_ns, event.kind_rank, event.index));
        let mut tick_had_unstamped_safety_transition = false;
        for event in events.iter() {
            match event.kind {
                GateEventKind::SafetyInputs(update) => {
                    if self.apply_safety_inputs_at(update, event.stamp_ns) && event.stamp_ns == 0 {
                        tick_had_unstamped_safety_transition = true;
                        self.require_fresh_heartbeat = true;
                        self.last_cmd = None;
                    }
                }
                GateEventKind::RemoteEstop(sig) => {
                    if self.set_remote_opshost_estop_at(sig.engaged, event.stamp_ns)
                        && event.stamp_ns == 0
                    {
                        tick_had_unstamped_safety_transition = true;
                        self.require_fresh_heartbeat = true;
                        self.last_cmd = None;
                    }
                }
                GateEventKind::TeleopCmd(cmd) => {
                    // Fail closed on unstamped commands: without a wire
                    // timestamp we cannot verify command age against the 300 ms
                    // deadman watchdog or safety transition ordering.
                    if event.stamp_ns == 0 {
                        continue;
                    }
                    let stale_against_safety = tick_had_unstamped_safety_transition
                        || self
                            .last_safety_transition_ns
                            .is_some_and(|safety_ts| event.stamp_ns <= safety_ts);
                    if stale_against_safety {
                        continue;
                    }
                    // Judge expiry from the command's actual wire timestamp so
                    // a graph pause (> 300 ms) cannot make an old queued
                    // command appear fresh.
                    if eval_now_ns.saturating_sub(event.stamp_ns) > DEADMAN_TIMEOUT_NS {
                        continue;
                    }
                    let heartbeat_ns = event.stamp_ns.min(eval_now_ns);
                    if self
                        .last_heartbeat_ns
                        .is_some_and(|prev| heartbeat_ns < prev)
                    {
                        continue;
                    }
                    self.on_teleop_command(cmd, heartbeat_ns);
                }
            }
        }
    }

    /// Whether the 300 ms monotonic deadman watchdog is expired at `now_ns`.
    pub fn is_deadman_expired(&self, now_ns: u64) -> bool {
        if self.require_fresh_heartbeat {
            return true;
        }
        match self.last_heartbeat_ns {
            None => true,
            Some(last_ns) => now_ns.saturating_sub(last_ns) > DEADMAN_TIMEOUT_NS,
        }
    }

    /// Evaluate the gate at monotonic time `now_ns` and produce the applied
    /// command and state snapshot.
    pub fn evaluate(&self, now_ns: u64) -> (TeleopCommandApplied, TemiStateSnapshot) {
        let deadman_expired = self.is_deadman_expired(now_ns);
        let precedence = if self.safety_inputs_lost {
            PrecedenceLevel::PhysicalHardwareEstop
        } else {
            resolve_precedence(self.conditions, deadman_expired)
        };
        let heartbeat_age_ms = self
            .last_heartbeat_ns
            .map(|last| now_ns.saturating_sub(last) / 1_000_000);

        let applied = match (precedence, self.last_cmd) {
            (PrecedenceLevel::ActiveClampedTeleop, Some(cmd)) => TeleopCommandApplied {
                x: clamp_skid_x(cmd.x),
                y: clamp_skid_y(cmd.y),
                smart: true,
                tilt_angle_deg: cmd.tilt_angle_deg.map(clamp_tilt_angle_deg),
                stop_movement: false,
                precedence,
                precedence_rank: precedence.rank(),
                seq: cmd.seq,
                stamp_ns: now_ns,
            },
            _ => TeleopCommandApplied {
                x: 0.0,
                y: 0.0,
                smart: true,
                tilt_angle_deg: None,
                stop_movement: true,
                precedence,
                precedence_rank: precedence.rank(),
                seq: self.last_cmd.map_or(0, |cmd| cmd.seq),
                stamp_ns: now_ns,
            },
        };

        let state = TemiStateSnapshot {
            precedence,
            precedence_rank: precedence.rank(),
            conditions: self.conditions,
            deadman_expired,
            heartbeat_age_ms,
            motion_halted: precedence.halts_motion(),
            stamp_ns: now_ns,
        };

        (applied, state)
    }

    /// Evaluate the gate using an injectable [`MonotonicClock`].
    pub fn evaluate_with_clock(
        &self,
        clock: &dyn MonotonicClock,
    ) -> (TeleopCommandApplied, TemiStateSnapshot) {
        self.evaluate(clock.now_ns())
    }
}

/// Thread-safe handle to a shared [`SafetyGate`] + [`MonotonicClock`].
#[derive(Clone)]
pub struct SafetyGateHandle {
    gate: Arc<Mutex<SafetyGate>>,
    clock: Arc<dyn MonotonicClock>,
}

impl SafetyGateHandle {
    /// Create a shared handle using `clock`.
    pub fn new(clock: Arc<dyn MonotonicClock>) -> Self {
        Self {
            gate: Arc::new(Mutex::new(SafetyGate::new())),
            clock,
        }
    }

    /// Create a shared handle backed by [`SystemMonotonicClock`].
    pub fn with_system_clock() -> Self {
        Self::new(Arc::new(SystemMonotonicClock::new()))
    }

    /// Update Level 1: Physical / Hardware E-Stop.
    pub fn set_physical_hardware_estop(&self, active: bool) {
        self.gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .set_physical_hardware_estop(active);
    }

    /// Update Level 2: Remote / OpsHost E-Stop latch.
    pub fn set_remote_opshost_estop(&self, active: bool) {
        self.gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .set_remote_opshost_estop(active);
    }

    /// Update Level 3: Local user override.
    pub fn set_local_user_override(&self, active: bool) {
        self.gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .set_local_user_override(active);
    }

    /// Update Level 4: Safety interlock.
    pub fn set_safety_interlock(&self, active: bool) {
        self.gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .set_safety_interlock(active);
    }

    /// Ingest a teleop command stamped by the handle's monotonic clock.
    pub fn on_teleop_command(&self, cmd: TeleopCommandRequested) {
        let now_ns = self.clock.now_ns();
        self.gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .on_teleop_command(cmd, now_ns);
    }

    /// Evaluate the gate at the handle's current monotonic time.
    pub fn evaluate(&self) -> (TeleopCommandApplied, TemiStateSnapshot) {
        let now_ns = self.clock.now_ns();
        self.gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .evaluate(now_ns)
    }

    /// Build a callback suitable for wiring into `cerulion_remoted`'s
    /// `EmbeddedTeleopProfile` E-stop hook.
    pub fn remote_estop_hook(&self) -> Arc<dyn Fn(bool) + Send + Sync> {
        let handle = self.clone();
        Arc::new(move |engaged| {
            handle.set_remote_opshost_estop(engaged);
        })
    }
}

/// Stack buffer capacity for serialized [`TeleopCommandApplied`] and
/// [`TemiStateSnapshot`] JSON outputs (steady-state payloads are <280 bytes).
const OUTPUT_JSON_BUF_BYTES: usize = 512;

/// Zero-allocation error returned by [`write_json_into_slice`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum JsonSliceError {
    BufferTooSmall,
    SerializeFailed,
}

impl fmt::Display for JsonSliceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BufferTooSmall => f.write_str("safety gate JSON output buffer too small"),
            Self::SerializeFailed => f.write_str("failed to serialize safety gate JSON output"),
        }
    }
}

impl std::error::Error for JsonSliceError {}

impl From<JsonSliceError> for NodeError {
    fn from(error: JsonSliceError) -> Self {
        let kind = match error {
            JsonSliceError::BufferTooSmall => std::io::ErrorKind::WriteZero,
            JsonSliceError::SerializeFailed => std::io::ErrorKind::InvalidData,
        };
        NodeError::Io(std::io::Error::from(kind))
    }
}

/// Serialize `value` directly into a borrowed byte slice with zero heap
/// allocations on both the steady-state and error paths.
fn write_json_into_slice<T: Serialize>(buf: &mut [u8], value: &T) -> Result<usize, JsonSliceError> {
    let mut cursor = Cursor::new(buf);
    serde_json::to_writer(&mut cursor, value).map_err(|error| {
        if error.io_error_kind() == Some(std::io::ErrorKind::WriteZero) {
            JsonSliceError::BufferTooSmall
        } else {
            JsonSliceError::SerializeFailed
        }
    })?;
    Ok(cursor.position() as usize)
}

/// Copy `src` into a loaned SHM output slice, failing closed with a
/// zero-allocation [`TransportError::ProxyBufferTooSmall`] if `dst` cannot
/// hold the complete serialized frame (never publishing truncated JSON).
fn copy_exact_into_slice(dst: &mut [u8], src: &[u8]) -> Result<usize, TransportError> {
    if dst.len() < src.len() {
        return Err(TransportError::ProxyBufferTooSmall {
            requested: src.len(),
            available: dst.len(),
        });
    }
    dst[..src.len()].copy_from_slice(src);
    Ok(src.len())
}

/// Cerulion node wrapping [`SafetyGate`] for `cerulion_android::embed_nodes!`
/// and MCAP bag recording.
///
/// All three inputs (`cmd_requested`, `safety_inputs`, `remote_estop`) use
/// `#[input(accumulate, cap = 16)]`, so:
/// - the 50 ms periodic safety timer ticks immediately on startup without
///   waiting for a first command (emitting initial halted `/teleop/cmd_applied`
///   and `/temi/state`);
/// - every newly delivered transport frame refreshes the 300 ms deadman
///   watchdog even when consecutive payloads are identical or omit `seq`;
/// - all 6 precedence levels (including remote OpsHost e-stop and local
///   physical/override/interlock stops) flow through recorded graph inputs so
///   Replay = Live reproduces identical outputs in a fresh process.
#[cerulion_node(period_ms = 50)]
pub struct TemiSafetyGateNode {
    #[input(accumulate, cap = 16)]
    cmd_requested: RosString,

    #[input(accumulate, cap = 16)]
    safety_inputs: RosString,

    #[input(accumulate, cap = 16)]
    remote_estop: RosString,

    #[output]
    cmd_applied: RosString,

    #[output]
    temi_state: RosString,

    gate: SafetyGate,

    #[cerulion(reconstruct)]
    malformed_cmd_latch: FailureRegimeLatch,

    #[cerulion(reconstruct)]
    dropped_safety_inputs_latch: FailureRegimeLatch,
}

#[cerulion_node_impl]
impl TemiSafetyGateNode {
    fn tick(&mut self) -> Result<(), NodeError> {
        const MAX_TICK_EVENTS: usize = 48; // 3 inputs x cap = 16

        NODE_TICK_COUNT.fetch_add(1, Ordering::SeqCst);
        let now_ns = self.now_ns();
        let mut events = [TimedGateEvent::remote_estop(0, 0, RemoteEstopSignal { engaged: false });
            MAX_TICK_EVENTS];
        let mut event_count = 0usize;

        // 0. If `/temi/safety_inputs` dropped/overran frames before this tick,
        //    latch fail-closed BEFORE processing surviving frames so partial
        //    updates cannot clear a lost physical stop, while a surviving
        //    complete snapshot restores the full safety state.
        let safety_inputs_dropped = self.safety_inputs.dropped();
        if safety_inputs_dropped > 0 {
            self.gate.on_safety_inputs_dropped(0);
            match self.dropped_safety_inputs_latch.on_failure() {
                RegimeDecision::Loud => {
                    tracing::warn!(
                        topic = TOPIC_SAFETY_INPUTS,
                        dropped = safety_inputs_dropped,
                        total_failures = self.dropped_safety_inputs_latch.total_failures(),
                        "safety_inputs frames dropped; latching fail-closed stop until complete snapshot"
                    );
                }
                RegimeDecision::StillFailing { total, suppressed } => {
                    tracing::warn!(
                        topic = TOPIC_SAFETY_INPUTS,
                        dropped = safety_inputs_dropped,
                        total_failures = total,
                        suppressed,
                        "safety_inputs frame drops continue"
                    );
                }
                RegimeDecision::Suppressed { suppressed } => {
                    tracing::debug!(
                        topic = TOPIC_SAFETY_INPUTS,
                        dropped = safety_inputs_dropped,
                        suppressed,
                        "suppressed repeated safety_inputs drop warning"
                    );
                }
            }
        } else if let Some(suppressed) = self.dropped_safety_inputs_latch.on_success() {
            tracing::info!(
                topic = TOPIC_SAFETY_INPUTS,
                total_failures = self.dropped_safety_inputs_latch.total_failures(),
                suppressed,
                "safety_inputs drop regime recovered"
            );
        }

        // 1. Collect recorded local safety condition updates (Levels 1, 3, 4).
        for (idx, frame) in self.safety_inputs.iter().enumerate() {
            let stamp_ns = frame.wire_timestamp_ns();
            if let Ok(raw) = frame.data() {
                let trimmed = raw.trim();
                if !trimmed.is_empty() {
                    if let Ok(update) = serde_json::from_str::<SafetyInputsUpdate>(trimmed) {
                        if event_count < MAX_TICK_EVENTS {
                            events[event_count] =
                                TimedGateEvent::safety_inputs(stamp_ns, idx as u8, update);
                            event_count += 1;
                        }
                    }
                }
            }
        }

        // 2. Collect recorded remote OpsHost e-stop transitions (Level 2).
        for (idx, frame) in self.remote_estop.iter().enumerate() {
            let stamp_ns = frame.wire_timestamp_ns();
            if let Ok(raw) = frame.data() {
                let trimmed = raw.trim();
                if !trimmed.is_empty() {
                    if let Ok(sig) = serde_json::from_str::<RemoteEstopSignal>(trimmed) {
                        if event_count < MAX_TICK_EVENTS {
                            events[event_count] =
                                TimedGateEvent::remote_estop(stamp_ns, idx as u8, sig);
                            event_count += 1;
                        }
                    }
                }
            }
        }

        // 3. Collect freshly delivered teleop commands (Level 6 / watchdog refresh).
        for (idx, frame) in self.cmd_requested.iter().enumerate() {
            let stamp_ns = frame.wire_timestamp_ns();
            if let Ok(raw) = frame.data() {
                let trimmed = raw.trim();
                if trimmed.is_empty() {
                    continue;
                }
                match serde_json::from_str::<TeleopCommandRequested>(trimmed) {
                    Ok(cmd) => {
                        if let Some(suppressed) = self.malformed_cmd_latch.on_success() {
                            tracing::info!(
                                topic = TOPIC_CMD_REQUESTED,
                                total_failures = self.malformed_cmd_latch.total_failures(),
                                suppressed,
                                "malformed teleop command regime recovered"
                            );
                        }
                        if event_count < MAX_TICK_EVENTS {
                            events[event_count] =
                                TimedGateEvent::teleop_cmd(stamp_ns, idx as u8, cmd);
                            event_count += 1;
                        }
                    }
                    Err(error) => match self.malformed_cmd_latch.on_failure() {
                        RegimeDecision::Loud => {
                            tracing::warn!(
                                topic = TOPIC_CMD_REQUESTED,
                                error = %error,
                                total_failures = self.malformed_cmd_latch.total_failures(),
                                "ignoring malformed teleop command payload"
                            );
                        }
                        RegimeDecision::StillFailing { total, suppressed } => {
                            tracing::warn!(
                                topic = TOPIC_CMD_REQUESTED,
                                error = %error,
                                total_failures = total,
                                suppressed,
                                "malformed teleop command payload continues"
                            );
                        }
                        RegimeDecision::Suppressed { suppressed } => {
                            tracing::debug!(
                                topic = TOPIC_CMD_REQUESTED,
                                suppressed,
                                "suppressed repeated malformed teleop command payload"
                            );
                        }
                    },
                }
            }
        }

        // 4. Process all collected inputs in chronological arrival order so an
        //    older command queued before/during a stop or override cannot
        //    restart motion when the stop clears in the same 50 ms tick.
        self.gate
            .process_timed_events(&mut events[..event_count], now_ns);

        let (applied, state) = self.gate.evaluate(now_ns);
        let mut applied_buf = [0u8; OUTPUT_JSON_BUF_BYTES];
        let applied_len = write_json_into_slice(&mut applied_buf, &applied)?;
        let mut state_buf = [0u8; OUTPUT_JSON_BUF_BYTES];
        let state_len = write_json_into_slice(&mut state_buf, &state)?;
        let applied_json = &applied_buf[..applied_len];
        let state_json = &state_buf[..state_len];
        self.cmd_applied
            .data
            .fill_from(|buf: &mut [u8]| copy_exact_into_slice(buf, applied_json))?;
        self.temi_state
            .data
            .fill_from(|buf: &mut [u8]| copy_exact_into_slice(buf, state_json))?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerulion_bag::{BagReader, BagWriter, BagWriterConfig, TopicSchema};
    use cerulion_core::state::{BoundedSink, StateCursor};
    use cerulion_core::wire::WireHeader;

    fn cmd(x: f64, y: f64, smart: bool, tilt: Option<f64>, seq: u64) -> TeleopCommandRequested {
        TeleopCommandRequested {
            x,
            y,
            smart,
            tilt_angle_deg: tilt,
            tilt_speed: Some(0.5),
            seq,
        }
    }

    #[test]
    fn pilot_clamps_bound_velocity_tilt_enforce_smart_and_safe_zero_non_finite() {
        let mut gate = SafetyGate::new();
        gate.on_teleop_command(cmd(2.0, -3.0, false, Some(90.0), 1), 100_000_000);
        let (applied, _) = gate.evaluate(150_000_000);
        assert_eq!(applied.x, 0.50);
        assert_eq!(applied.y, -0.50);
        assert!(applied.smart);
        assert_eq!(applied.tilt_angle_deg, Some(50));
        assert!(!applied.stop_movement);
        assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);

        // Reverse x bound [-0.35, 0.50] and negative tilt bound [-25, 50].
        gate.on_teleop_command(cmd(-1.0, 1.5, false, Some(-60.0), 2), 200_000_000);
        let (applied, _) = gate.evaluate(220_000_000);
        assert_eq!(applied.x, -0.35);
        assert_eq!(applied.y, 0.50);
        assert!(applied.smart);
        assert_eq!(applied.tilt_angle_deg, Some(-25));

        // Non-finite NaN / +Inf / -Inf safe-zeroed.
        for (x, y, tilt) in [
            (f64::NAN, f64::INFINITY, f64::NEG_INFINITY),
            (f64::NEG_INFINITY, f64::NAN, f64::NAN),
            (f64::INFINITY, -f64::INFINITY, f64::INFINITY),
        ] {
            gate.on_teleop_command(cmd(x, y, false, Some(tilt), 3), 300_000_000);
            let (applied, _) = gate.evaluate(310_000_000);
            assert_eq!(applied.x, 0.0);
            assert_eq!(applied.y, 0.0);
            assert!(applied.smart);
            assert_eq!(applied.tilt_angle_deg, Some(0));
        }
    }

    #[test]
    fn deadman_watchdog_expires_strictly_after_300ms_monotonic() {
        let clock = Arc::new(ManualClock::new(1_000_000_000));
        let handle = SafetyGateHandle::new(clock.clone());

        // Initially halted with no heartbeat.
        let (applied, state) = handle.evaluate();
        assert!(applied.stop_movement);
        assert_eq!(applied.x, 0.0);
        assert_eq!(applied.y, 0.0);
        assert!(state.deadman_expired);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        // Fresh heartbeat arms teleop.
        handle.on_teleop_command(cmd(0.4, 0.2, false, Some(10.0), 1));
        clock.advance_ms(300); // Exactly 300 ms: still active (not >300 ms).
        let (applied, state) = handle.evaluate();
        assert!(!applied.stop_movement);
        assert!(!state.deadman_expired);
        assert_eq!(applied.x, 0.4);
        assert_eq!(applied.y, 0.2);
        assert!(applied.smart);

        // 301 ms (>300 ms): watchdog expires and emits stop / zero velocity.
        clock.advance_ms(1);
        let (applied, state) = handle.evaluate();
        assert!(applied.stop_movement);
        assert!(state.deadman_expired);
        assert_eq!(applied.x, 0.0);
        assert_eq!(applied.y, 0.0);
        assert!(applied.smart);
        assert_eq!(applied.tilt_angle_deg, None);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);
    }

    #[test]
    fn six_level_precedence_is_strictly_ordered_and_recovers_safely() {
        let mut gate = SafetyGate::new();
        let t0 = 1_000_000_000u64;
        gate.on_teleop_command(cmd(0.3, 0.1, true, Some(5.0), 1), t0);

        // Engage all 4 explicit stop/override/interlock levels simultaneously.
        gate.set_safety_interlock(true);
        gate.set_local_user_override(true);
        gate.set_remote_opshost_estop(true);
        gate.set_physical_hardware_estop(true);

        // Level 1 wins over 2, 3, 4, 5, 6.
        let (a, s) = gate.evaluate(t0 + 10_000_000);
        assert_eq!(a.precedence, PrecedenceLevel::PhysicalHardwareEstop);
        assert_eq!(a.precedence_rank, 1);
        assert!(a.stop_movement && s.motion_halted);

        // Clear Level 1 -> Level 2 wins.
        gate.set_physical_hardware_estop(false);
        let (a, s) = gate.evaluate(t0 + 20_000_000);
        assert_eq!(a.precedence, PrecedenceLevel::RemoteOpsHostEstop);
        assert_eq!(a.precedence_rank, 2);
        assert!(a.stop_movement && s.motion_halted);

        // Clear Level 2 -> Level 3 wins.
        gate.set_remote_opshost_estop(false);
        let (a, s) = gate.evaluate(t0 + 30_000_000);
        assert_eq!(a.precedence, PrecedenceLevel::LocalUserOverride);
        assert_eq!(a.precedence_rank, 3);
        assert!(a.stop_movement && s.motion_halted);

        // Clear Level 3 -> Level 4 wins.
        gate.set_local_user_override(false);
        let (a, s) = gate.evaluate(t0 + 40_000_000);
        assert_eq!(a.precedence, PrecedenceLevel::SafetyInterlock);
        assert_eq!(a.precedence_rank, 4);
        assert!(a.stop_movement && s.motion_halted);

        // Clear Level 4 -> safe recovery requires a fresh heartbeat, so Level 5
        // (DeadmanWatchdogTimeout) holds instead of replaying stale commands.
        gate.set_safety_interlock(false);
        let (a, s) = gate.evaluate(t0 + 50_000_000);
        assert_eq!(a.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);
        assert_eq!(a.precedence_rank, 5);
        assert!(a.stop_movement && s.motion_halted);

        // Fresh heartbeat after all stops cleared -> Level 6 active clamped teleop.
        gate.on_teleop_command(cmd(0.25, -0.1, false, Some(15.0), 2), t0 + 60_000_000);
        let (a, s) = gate.evaluate(t0 + 70_000_000);
        assert_eq!(a.precedence, PrecedenceLevel::ActiveClampedTeleop);
        assert_eq!(a.precedence_rank, 6);
        assert!(!a.stop_movement && !s.motion_halted);
        assert_eq!(a.x, 0.25);
        assert_eq!(a.y, -0.1);
        assert!(a.smart);
        assert_eq!(a.tilt_angle_deg, Some(15));
    }

    #[test]
    fn safety_gate_state_snapshot_and_restore_round_trips_bit_identically() {
        let mut gate = SafetyGate::new();
        gate.on_teleop_command(cmd(0.35, -0.25, false, Some(12.0), 42), 5_000_000_000);
        gate.set_local_user_override(false);

        let mut buf = [0u8; 4096];
        let mut sink = BoundedSink::new(&mut buf);
        gate.cer_capture(&mut sink)
            .expect("capture SafetyGate state");
        let len = sink.written().len();

        let mut cursor = StateCursor::new(&buf[..len]);
        let restored = SafetyGate::cer_read(&mut cursor).expect("restore SafetyGate state");
        assert_eq!(restored, gate);
        assert_eq!(
            restored.evaluate(5_100_000_000),
            gate.evaluate(5_100_000_000)
        );
        assert_eq!(
            restored.evaluate(5_400_000_000),
            gate.evaluate(5_400_000_000)
        );
    }

    #[test]
    fn old_command_queued_during_same_tick_override_or_estop_cannot_restart_motion() {
        // Case 1: Stamped movement command arrives during a local override that
        // clears before the next 50 ms tick. Must NOT restart motion.
        let mut gate = SafetyGate::new();
        let mut batch = [
            TimedGateEvent::safety_inputs(
                1_000_000_100,
                0,
                SafetyInputsUpdate {
                    local_user_override: Some(true),
                    ..Default::default()
                },
            ),
            TimedGateEvent::safety_inputs(
                1_000_000_120,
                1,
                SafetyInputsUpdate {
                    local_user_override: Some(false),
                    ..Default::default()
                },
            ),
            TimedGateEvent::teleop_cmd(1_000_000_110, 0, cmd(0.4, 0.1, true, Some(5.0), 10)),
        ];
        gate.process_timed_events(&mut batch, 1_000_000_150);
        let (applied, state) = gate.evaluate(1_000_000_150);
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.x, 0.0);
        assert_eq!(applied.y, 0.0);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        // Case 2: Command with missing timestamp (0) queued in the same tick as
        // a remote e-stop engage + clear must NOT restart motion.
        let mut gate = SafetyGate::new();
        let mut batch = [
            TimedGateEvent::remote_estop(2_000_000_100, 0, RemoteEstopSignal { engaged: true }),
            TimedGateEvent::remote_estop(2_000_000_120, 1, RemoteEstopSignal { engaged: false }),
            TimedGateEvent::teleop_cmd(0, 0, cmd(0.3, -0.2, true, None, 11)),
        ];
        gate.process_timed_events(&mut batch, 2_000_000_150);
        let (applied, state) = gate.evaluate(2_000_000_150);
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        // Case 3: Unstamped override engage + clear in the same tick as a
        // stamped command must NOT restart motion.
        let mut gate = SafetyGate::new();
        let mut batch = [
            TimedGateEvent::safety_inputs(
                0,
                0,
                SafetyInputsUpdate {
                    local_user_override: Some(true),
                    ..Default::default()
                },
            ),
            TimedGateEvent::safety_inputs(
                0,
                1,
                SafetyInputsUpdate {
                    local_user_override: Some(false),
                    ..Default::default()
                },
            ),
            TimedGateEvent::teleop_cmd(3_000_000_110, 0, cmd(0.35, 0.0, true, None, 12)),
        ];
        gate.process_timed_events(&mut batch, 3_000_000_150);
        let (applied, state) = gate.evaluate(3_000_000_150);
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        // Case 4: Delayed command arriving in a subsequent tick with a
        // timestamp <= the latest clear is rejected; a strictly newer command
        // after the clear resumes clamped motion.
        let mut gate = SafetyGate::new();
        let mut tick1 = [
            TimedGateEvent::remote_estop(4_000_000_100, 0, RemoteEstopSignal { engaged: true }),
            TimedGateEvent::remote_estop(4_000_000_120, 1, RemoteEstopSignal { engaged: false }),
        ];
        gate.process_timed_events(&mut tick1, 4_000_000_150);

        let mut tick2_stale = [
            TimedGateEvent::teleop_cmd(4_000_000_110, 0, cmd(0.4, 0.0, true, None, 13)),
            TimedGateEvent::teleop_cmd(4_000_000_120, 1, cmd(0.4, 0.0, true, None, 14)),
        ];
        gate.process_timed_events(&mut tick2_stale, 4_000_000_200);
        let (applied, state) = gate.evaluate(4_000_000_200);
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        let mut tick3_fresh = [TimedGateEvent::teleop_cmd(
            4_000_000_121,
            0,
            cmd(0.25, -0.1, false, Some(10.0), 15),
        )];
        gate.process_timed_events(&mut tick3_fresh, 4_000_000_250);
        let (applied, state) = gate.evaluate(4_000_000_250);
        assert!(!applied.stop_movement && !state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);
        assert_eq!(applied.x, 0.25);
        assert_eq!(applied.y, -0.1);
        assert!(applied.smart);
        assert_eq!(applied.seq, 15);
    }

    #[test]
    fn write_json_into_slice_returns_buffer_too_small_and_valid_json() {
        let mut gate = SafetyGate::new();
        gate.on_teleop_command(cmd(0.4, -0.2, false, Some(15.0), 7), 1_000_000_000);
        let (applied, state) = gate.evaluate(1_050_000_000);

        let mut tiny = [0u8; 16];
        assert_eq!(
            write_json_into_slice(&mut tiny, &applied),
            Err(JsonSliceError::BufferTooSmall)
        );
        assert_eq!(
            write_json_into_slice(&mut tiny, &state),
            Err(JsonSliceError::BufferTooSmall)
        );

        let mut applied_buf = [0u8; OUTPUT_JSON_BUF_BYTES];
        let applied_len = write_json_into_slice(&mut applied_buf, &applied)
            .expect("TeleopCommandApplied fits in OUTPUT_JSON_BUF_BYTES");
        let decoded_applied: TeleopCommandApplied =
            serde_json::from_slice(&applied_buf[..applied_len]).expect("valid applied JSON");
        assert_eq!(decoded_applied, applied);

        let mut state_buf = [0u8; OUTPUT_JSON_BUF_BYTES];
        let state_len = write_json_into_slice(&mut state_buf, &state)
            .expect("TemiStateSnapshot fits in OUTPUT_JSON_BUF_BYTES");
        let decoded_state: TemiStateSnapshot =
            serde_json::from_slice(&state_buf[..state_len]).expect("valid state JSON");
        assert_eq!(decoded_state, state);

        // Destination slice smaller than serialized JSON fails closed with
        // ProxyBufferTooSmall rather than silently truncating.
        let mut short_dst = [0u8; 32];
        assert!(matches!(
            copy_exact_into_slice(&mut short_dst, &applied_buf[..applied_len]),
            Err(TransportError::ProxyBufferTooSmall {
                requested,
                available: 32,
            }) if requested == applied_len
        ));
        let mut full_dst = [0u8; OUTPUT_JSON_BUF_BYTES];
        assert_eq!(
            copy_exact_into_slice(&mut full_dst, &applied_buf[..applied_len]).unwrap(),
            applied_len
        );
        assert_eq!(&full_dst[..applied_len], &applied_buf[..applied_len]);

        // Worst-case payloads (max float precision, u64::MAX stamps/seq, longest
        // precedence variant) fit comfortably within OUTPUT_JSON_BUF_BYTES (512).
        let max_applied = TeleopCommandApplied {
            x: -0.333_333_333_333_333_3,
            y: -0.499_999_999_999_999_94,
            smart: true,
            tilt_angle_deg: Some(-25),
            stop_movement: false,
            precedence: PrecedenceLevel::DeadmanWatchdogTimeout,
            precedence_rank: 6,
            seq: u64::MAX,
            stamp_ns: u64::MAX,
        };
        let max_applied_len = write_json_into_slice(&mut applied_buf, &max_applied)
            .expect("worst-case TeleopCommandApplied fits in 512 bytes");
        assert!(max_applied_len < OUTPUT_JSON_BUF_BYTES);

        let max_state = TemiStateSnapshot {
            precedence: PrecedenceLevel::DeadmanWatchdogTimeout,
            precedence_rank: 6,
            conditions: SafetyConditions {
                physical_hardware_estop: false,
                remote_opshost_estop: false,
                local_user_override: false,
                safety_interlock: false,
            },
            deadman_expired: false,
            heartbeat_age_ms: Some(u64::MAX),
            motion_halted: false,
            stamp_ns: u64::MAX,
        };
        let max_state_len = write_json_into_slice(&mut state_buf, &max_state)
            .expect("worst-case TemiStateSnapshot fits in 512 bytes");
        assert!(max_state_len < OUTPUT_JSON_BUF_BYTES);
    }

    #[test]
    fn dropped_safety_inputs_latch_suppresses_repeated_overruns_and_recovers() {
        let mut latch = FailureRegimeLatch::default();
        assert_eq!(latch.on_failure(), RegimeDecision::Loud);
        assert!(matches!(
            latch.on_failure(),
            RegimeDecision::Suppressed { suppressed: 1 }
        ));
        assert!(matches!(
            latch.on_failure(),
            RegimeDecision::Suppressed { suppressed: 2 }
        ));
        assert_eq!(latch.total_failures(), 3);
        assert_eq!(latch.on_success(), Some(2));
        assert_eq!(latch.on_success(), None);
        assert_eq!(latch.on_failure(), RegimeDecision::Loud);
    }

    #[test]
    fn dropped_safety_inputs_latch_fail_closed_until_complete_snapshot() {
        // Simulate >16 `/temi/safety_inputs` frames arriving between ticks:
        // an earlier `physical_hardware_estop: Some(true)` was evicted from the
        // 16-frame accumulator while later partial updates to other fields
        // survived, along with a fresh movement command.
        let mut gate = SafetyGate::new();
        gate.on_safety_inputs_dropped(0);
        let mut tick1 = [
            TimedGateEvent::safety_inputs(
                8_000_000_100,
                0,
                SafetyInputsUpdate {
                    local_user_override: Some(false),
                    ..Default::default()
                },
            ),
            TimedGateEvent::safety_inputs(
                8_000_000_110,
                1,
                SafetyInputsUpdate {
                    safety_interlock: Some(false),
                    ..Default::default()
                },
            ),
            TimedGateEvent::teleop_cmd(8_000_000_120, 0, cmd(0.4, 0.1, false, Some(5.0), 50)),
        ];
        gate.process_timed_events(&mut tick1, 8_000_000_150);
        let (applied, state) = gate.evaluate(8_000_000_150);
        assert!(gate.is_safety_inputs_lost());
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.x, 0.0);
        assert_eq!(applied.y, 0.0);
        assert_eq!(applied.precedence, PrecedenceLevel::PhysicalHardwareEstop);

        // A fresh movement command on a subsequent tick is still refused while
        // only partial updates have arrived.
        let mut tick2 = [TimedGateEvent::teleop_cmd(
            8_000_000_200,
            0,
            cmd(0.35, 0.0, false, None, 51),
        )];
        gate.process_timed_events(&mut tick2, 8_000_000_220);
        let (applied, state) = gate.evaluate(8_000_000_220);
        assert!(gate.is_safety_inputs_lost());
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::PhysicalHardwareEstop);

        // CerulionState snapshot/restore preserves `safety_inputs_lost`.
        let mut buf = [0u8; 4096];
        let mut sink = BoundedSink::new(&mut buf);
        gate.cer_capture(&mut sink).expect("capture state");
        let len = sink.written().len();
        let mut cursor = StateCursor::new(&buf[..len]);
        let restored = SafetyGate::cer_read(&mut cursor).expect("restore state");
        assert!(restored.is_safety_inputs_lost());
        assert_eq!(restored, gate);

        // A complete snapshot (all 3 fields present) restores safety state;
        // a command at/before the snapshot is still refused, and only a fresh
        // command strictly after the complete snapshot resumes clamped motion.
        let mut tick3 = [
            TimedGateEvent::teleop_cmd(8_000_000_250, 0, cmd(0.3, 0.0, false, None, 52)),
            TimedGateEvent::safety_inputs(
                8_000_000_260,
                0,
                SafetyInputsUpdate {
                    physical_hardware_estop: Some(false),
                    local_user_override: Some(false),
                    safety_interlock: Some(false),
                },
            ),
        ];
        gate.process_timed_events(&mut tick3, 8_000_000_280);
        let (applied, state) = gate.evaluate(8_000_000_280);
        assert!(!gate.is_safety_inputs_lost());
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        let mut tick4 = [TimedGateEvent::teleop_cmd(
            8_000_000_290,
            0,
            cmd(0.25, -0.1, false, Some(10.0), 53),
        )];
        gate.process_timed_events(&mut tick4, 8_000_000_300);
        let (applied, state) = gate.evaluate(8_000_000_300);
        assert!(!applied.stop_movement && !state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);
        assert_eq!(applied.x, 0.25);
        assert_eq!(applied.y, -0.1);
        assert_eq!(applied.seq, 53);

        // Also verify that when dropped frames occur and a surviving frame in
        // the SAME tick IS a complete snapshot, the snapshot restores state
        // cleanly (while still refusing pre-snapshot commands).
        let mut gate_same_tick = SafetyGate::new();
        gate_same_tick.on_safety_inputs_dropped(0);
        let mut same_tick = [
            TimedGateEvent::safety_inputs(
                9_000_000_100,
                0,
                SafetyInputsUpdate {
                    physical_hardware_estop: Some(false),
                    local_user_override: Some(false),
                    safety_interlock: Some(false),
                },
            ),
            TimedGateEvent::teleop_cmd(9_000_000_120, 0, cmd(0.3, 0.0, false, None, 54)),
        ];
        gate_same_tick.process_timed_events(&mut same_tick, 9_000_000_150);
        let (applied, state) = gate_same_tick.evaluate(9_000_000_150);
        assert!(!gate_same_tick.is_safety_inputs_lost());
        assert!(!applied.stop_movement && !state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);
        assert_eq!(applied.x, 0.3);
        assert_eq!(applied.seq, 54);
    }

    #[test]
    fn expired_queued_command_after_graph_pause_is_refused_and_preserves_true_age() {
        // Case 1: Movement command arrives at t = 1_000 ms, then the graph
        // pauses for 301 ms before ticking at t = 1_301 ms. The queued command
        // is already expired (> 300 ms old) and must be refused with stop/zero.
        let mut gate = SafetyGate::new();
        let mut batch = [TimedGateEvent::teleop_cmd(
            1_000_000_000,
            0,
            cmd(0.4, 0.2, false, Some(10.0), 40),
        )];
        gate.process_timed_events(&mut batch, 1_301_000_000);
        let (applied, state) = gate.evaluate(1_301_000_000);
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.x, 0.0);
        assert_eq!(applied.y, 0.0);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        // Case 2: Command stamped at t = 2_000 ms, tick runs at t = 2_200 ms
        // (200 ms old -> still fresh). Heartbeat must record 2_000 ms (not
        // 2_200 ms), so the watchdog expires at t = 2_301 ms (301 ms after
        // command creation) instead of granting a fresh 300 ms window.
        let mut gate = SafetyGate::new();
        let mut batch = [TimedGateEvent::teleop_cmd(
            2_000_000_000,
            0,
            cmd(0.3, -0.1, false, None, 41),
        )];
        gate.process_timed_events(&mut batch, 2_200_000_000);
        let (applied, state) = gate.evaluate(2_200_000_000);
        assert!(!applied.stop_movement && !state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);
        assert_eq!(state.heartbeat_age_ms, Some(200));

        // Exactly 300 ms after command stamp (2_300 ms): still active.
        let (applied, state) = gate.evaluate(2_300_000_000);
        assert!(!applied.stop_movement && !state.motion_halted);
        assert_eq!(state.heartbeat_age_ms, Some(300));

        // 301 ms after command stamp (2_301 ms): watchdog expires.
        let (applied, state) = gate.evaluate(2_301_000_000);
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.x, 0.0);
        assert_eq!(applied.y, 0.0);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        // Case 3: Unstamped command (stamp_ns == 0) fails closed so an
        // unverified-age frame cannot arm motion.
        let mut gate = SafetyGate::new();
        let mut batch = [TimedGateEvent::teleop_cmd(
            0,
            0,
            cmd(0.35, 0.0, true, None, 42),
        )];
        gate.process_timed_events(&mut batch, 3_000_000_000);
        let (applied, state) = gate.evaluate(3_000_000_000);
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);
    }

    #[test]
    fn mixed_stamped_and_unstamped_safety_updates_preserve_arrival_order() {
        // Case A: Unstamped engage followed by stamped clear in one tick must
        // end cleared (not reversed into clear-then-engage), reject any command
        // queued in that same tick, and allow a fresh post-clear command next tick.
        let mut gate = SafetyGate::new();
        let mut tick1 = [
            TimedGateEvent::remote_estop(0, 0, RemoteEstopSignal { engaged: true }),
            TimedGateEvent::remote_estop(6_000_000_120, 1, RemoteEstopSignal { engaged: false }),
            TimedGateEvent::teleop_cmd(6_000_000_110, 0, cmd(0.4, 0.0, true, None, 30)),
        ];
        gate.process_timed_events(&mut tick1, 6_000_000_150);
        let (applied, state) = gate.evaluate(6_000_000_150);
        assert!(
            !state.conditions.remote_opshost_estop,
            "unstamped engage + stamped clear must leave remote e-stop cleared"
        );
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        let mut tick2 = [TimedGateEvent::teleop_cmd(
            6_000_000_160,
            0,
            cmd(0.3, -0.1, false, None, 31),
        )];
        gate.process_timed_events(&mut tick2, 6_000_000_200);
        let (applied, state) = gate.evaluate(6_000_000_200);
        assert!(!applied.stop_movement && !state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);
        assert_eq!(applied.x, 0.3);
        assert_eq!(applied.seq, 31);

        // Case B: Stamped engage followed by unstamped clear in one tick must
        // also preserve FIFO arrival order, end cleared, reject same-tick
        // commands, and allow a fresh post-clear command on the next tick.
        let mut gate = SafetyGate::new();
        let mut tick1 = [
            TimedGateEvent::remote_estop(7_000_000_100, 0, RemoteEstopSignal { engaged: true }),
            TimedGateEvent::remote_estop(0, 1, RemoteEstopSignal { engaged: false }),
            TimedGateEvent::teleop_cmd(7_000_000_110, 0, cmd(0.4, 0.0, true, None, 32)),
        ];
        gate.process_timed_events(&mut tick1, 7_000_000_150);
        let (applied, state) = gate.evaluate(7_000_000_150);
        assert!(
            !state.conditions.remote_opshost_estop,
            "stamped engage + unstamped clear must leave remote e-stop cleared"
        );
        assert!(applied.stop_movement && state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::DeadmanWatchdogTimeout);

        let mut tick2 = [TimedGateEvent::teleop_cmd(
            7_000_000_160,
            0,
            cmd(0.25, 0.05, false, None, 33),
        )];
        gate.process_timed_events(&mut tick2, 7_000_000_200);
        let (applied, state) = gate.evaluate(7_000_000_200);
        assert!(!applied.stop_movement && !state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);
        assert_eq!(applied.x, 0.25);
        assert_eq!(applied.seq, 33);
    }

    #[test]
    fn redundant_false_safety_status_frames_do_not_disrupt_active_teleop() {
        let mut gate = SafetyGate::new();
        let mut batch = [
            TimedGateEvent::safety_inputs(
                0,
                0,
                SafetyInputsUpdate {
                    physical_hardware_estop: Some(false),
                    local_user_override: Some(false),
                    safety_interlock: Some(false),
                },
            ),
            TimedGateEvent::remote_estop(0, 0, RemoteEstopSignal { engaged: false }),
            TimedGateEvent::teleop_cmd(5_000_000_100, 0, cmd(0.3, 0.1, true, None, 20)),
        ];
        gate.process_timed_events(&mut batch, 5_000_000_150);
        let (applied, state) = gate.evaluate(5_000_000_150);
        assert!(!applied.stop_movement && !state.motion_halted);
        assert_eq!(applied.precedence, PrecedenceLevel::ActiveClampedTeleop);
        assert_eq!(applied.x, 0.3);
        assert_eq!(applied.y, 0.1);
    }

    #[test]
    fn deterministic_evaluation_produces_identical_outputs() {
        let run = || {
            let mut gate = SafetyGate::new();
            gate.on_teleop_command(cmd(0.8, -0.9, false, Some(60.0), 7), 500_000_000);
            let a1 = gate.evaluate(600_000_000);
            let a2 = gate.evaluate(900_000_000);
            (a1, a2)
        };
        assert_eq!(run(), run());
    }

    #[test]
    fn three_mcap_topics_write_and_read_back_deterministically() {
        let dir = tempfile::tempdir().unwrap();
        let bag_path = dir.path().join("temi_teleop.mcap");
        let schema_hash = 0x5445_4d49_0000_0001u64;
        let topics = [
            TopicSchema {
                topic: TOPIC_CMD_REQUESTED.into(),
                schema_name: "std_msgs/String".into(),
                schema_hash,
                wire_fixed_size: 0,
            },
            TopicSchema {
                topic: TOPIC_CMD_APPLIED.into(),
                schema_name: "std_msgs/String".into(),
                schema_hash,
                wire_fixed_size: 0,
            },
            TopicSchema {
                topic: TOPIC_TEMI_STATE.into(),
                schema_name: "std_msgs/String".into(),
                schema_hash,
                wire_fixed_size: 0,
            },
        ];
        let mut writer =
            BagWriter::create_new(&bag_path, BagWriterConfig::default(), &topics).unwrap();

        let mut gate = SafetyGate::new();
        let requested = cmd(0.42, -0.15, false, Some(12.0), 1);
        let t_ns = 2_000_000_000u64;
        gate.on_teleop_command(requested, t_ns);
        let (applied, state) = gate.evaluate(t_ns + 10_000_000);

        let wrap_frame = |payload: &[u8], seq: u32, stamp: u64| {
            let mut hdr = WireHeader::new(schema_hash, seq, stamp);
            hdr.total_size = (WireHeader::SIZE + payload.len()) as u32;
            let mut buf = Vec::with_capacity(WireHeader::SIZE + payload.len());
            buf.extend_from_slice(hdr.as_bytes());
            buf.extend_from_slice(payload);
            buf
        };

        let req_bytes = serde_json::to_vec(&requested).unwrap();
        let app_bytes = serde_json::to_vec(&applied).unwrap();
        let state_bytes = serde_json::to_vec(&state).unwrap();

        let req_frame = wrap_frame(&req_bytes, 0, t_ns);
        let app_frame = wrap_frame(&app_bytes, 0, t_ns + 10_000_000);
        let state_frame = wrap_frame(&state_bytes, 0, t_ns + 10_000_000);

        writer
            .write_message(TOPIC_CMD_REQUESTED, 0, t_ns, t_ns, &[&req_frame])
            .unwrap();
        writer
            .write_message(
                TOPIC_CMD_APPLIED,
                0,
                t_ns + 10_000_000,
                t_ns + 10_000_000,
                &[&app_frame],
            )
            .unwrap();
        writer
            .write_message(
                TOPIC_TEMI_STATE,
                0,
                t_ns + 10_000_000,
                t_ns + 10_000_000,
                &[&state_frame],
            )
            .unwrap();
        writer.finalize().unwrap();

        let reader = BagReader::open(&bag_path).unwrap();
        let mut topics: Vec<String> = reader
            .channels()
            .unwrap()
            .into_iter()
            .map(|c| c.topic)
            .filter(|t| !t.starts_with("__cerulion/"))
            .collect();
        topics.sort();
        assert_eq!(
            topics,
            vec![
                TOPIC_CMD_APPLIED.to_string(),
                TOPIC_CMD_REQUESTED.to_string(),
                TOPIC_TEMI_STATE.to_string(),
            ]
        );

        let mut counts = std::collections::BTreeMap::new();
        for msg in reader.messages().unwrap() {
            let msg = msg.unwrap();
            *counts.entry(msg.topic.clone()).or_insert(0usize) += 1;
            let body = &msg.data[WireHeader::SIZE..];
            if msg.topic == TOPIC_CMD_APPLIED {
                let decoded: TeleopCommandApplied = serde_json::from_slice(body).unwrap();
                assert_eq!(decoded, applied);
            } else if msg.topic == TOPIC_TEMI_STATE {
                let decoded: TemiStateSnapshot = serde_json::from_slice(body).unwrap();
                assert_eq!(decoded, state);
            }
        }
        assert_eq!(counts.get(TOPIC_CMD_REQUESTED), Some(&1));
        assert_eq!(counts.get(TOPIC_CMD_APPLIED), Some(&1));
        assert_eq!(counts.get(TOPIC_TEMI_STATE), Some(&1));
    }
}
