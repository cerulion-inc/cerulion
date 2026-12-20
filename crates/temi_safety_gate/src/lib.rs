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

#![forbid(unsafe_code)]
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::prelude::*;
use native_ros2_messages::std_msgs::String as RosString;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Canonical MCAP topic for incoming operator teleop commands.
pub const TOPIC_CMD_REQUESTED: &str = "/teleop/cmd_requested";
/// Canonical MCAP topic for post-gate clamped/zeroed commands sent to Temi.
pub const TOPIC_CMD_APPLIED: &str = "/teleop/cmd_applied";
/// Canonical MCAP topic for robot safety state and telemetry snapshots.
pub const TOPIC_TEMI_STATE: &str = "/temi/state";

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

/// Process-wide remote E-stop flag bridged from an embedded OpsHost profile
/// (`engage-estop` / `clear-estop`) into [`TemiSafetyGateNode`].
static REMOTE_ESTOP_ENGAGED: AtomicBool = AtomicBool::new(false);

/// Observable counter of [`TemiSafetyGateNode`] ticks executed in this process.
static NODE_TICK_COUNT: AtomicU64 = AtomicU64::new(0);

/// Set the process-wide remote E-stop flag observed by [`TemiSafetyGateNode`].
pub fn set_remote_estop_engaged(engaged: bool) {
    REMOTE_ESTOP_ENGAGED.store(engaged, Ordering::SeqCst);
}

/// Read the process-wide remote E-stop flag.
pub fn is_remote_estop_engaged() -> bool {
    REMOTE_ESTOP_ENGAGED.load(Ordering::SeqCst)
}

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
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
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

/// Raw teleop command received on `/teleop/cmd_requested`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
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
#[derive(Debug, Clone)]
pub struct SafetyGate {
    conditions: SafetyConditions,
    last_cmd: Option<TeleopCommandRequested>,
    last_heartbeat_ns: Option<u64>,
    require_fresh_heartbeat: bool,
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
            require_fresh_heartbeat: true,
        }
    }

    /// Update Level 1: Physical / Hardware E-Stop.
    pub fn set_physical_hardware_estop(&mut self, active: bool) {
        if active {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
        }
        self.conditions.physical_hardware_estop = active;
    }

    /// Update Level 2: Remote / OpsHost E-Stop latch.
    pub fn set_remote_opshost_estop(&mut self, active: bool) {
        if active {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
        }
        self.conditions.remote_opshost_estop = active;
    }

    /// Update Level 3: Local user override (touch / screen / voice / physical).
    pub fn set_local_user_override(&mut self, active: bool) {
        if active {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
        }
        self.conditions.local_user_override = active;
    }

    /// Update Level 4: Safety interlock (obstacle / cliff / dock-charging).
    pub fn set_safety_interlock(&mut self, active: bool) {
        if active {
            self.require_fresh_heartbeat = true;
            self.last_cmd = None;
        }
        self.conditions.safety_interlock = active;
    }

    /// Current safety conditions.
    pub fn conditions(&self) -> SafetyConditions {
        self.conditions
    }

    /// Record a freshly received teleop command at monotonic time `now_ns`.
    ///
    /// Commands received while any Level 1..=4 stop/override/interlock is active
    /// do not arm motion for later replay.
    pub fn on_teleop_command(&mut self, cmd: TeleopCommandRequested, now_ns: u64) {
        if self.conditions.physical_hardware_estop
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
        let precedence = resolve_precedence(self.conditions, deadman_expired);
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
            set_remote_estop_engaged(engaged);
        })
    }
}

/// Cerulion node wrapping [`SafetyGate`] for `cerulion_android::embed_nodes!`
/// and MCAP bag recording.
///
/// Reads JSON-encoded [`TeleopCommandRequested`] messages on `cmd_requested`
/// (wired to `/teleop/cmd_requested`), ticks at 50 ms so the 300 ms deadman
/// watchdog fires even when no new commands arrive, and publishes JSON-encoded
/// [`TeleopCommandApplied`] on `cmd_applied` (`/teleop/cmd_applied`) and
/// [`TemiStateSnapshot`] on `temi_state` (`/temi/state`).
#[cerulion_node(period_ms = 50)]
pub struct TemiSafetyGateNode {
    #[input]
    cmd_requested: RosString,

    #[output]
    cmd_applied: RosString,

    #[output]
    temi_state: RosString,

    #[cerulion(reconstruct)]
    gate: SafetyGate,
    has_last_seen_seq: bool,
    last_seen_seq: u64,
}

#[cerulion_node_impl]
impl TemiSafetyGateNode {
    fn tick(&mut self) -> Result<(), NodeError> {
        NODE_TICK_COUNT.fetch_add(1, Ordering::SeqCst);
        let now_ns = self.now_ns();
        self.gate
            .set_remote_opshost_estop(is_remote_estop_engaged());

        if let Ok(raw) = self.cmd_requested.data() {
            let trimmed = raw.trim();
            if !trimmed.is_empty() {
                match serde_json::from_str::<TeleopCommandRequested>(trimmed) {
                    Ok(cmd) => {
                        if !self.has_last_seen_seq || self.last_seen_seq != cmd.seq {
                            self.has_last_seen_seq = true;
                            self.last_seen_seq = cmd.seq;
                            self.gate.on_teleop_command(cmd, now_ns);
                        }
                    }
                    Err(error) => {
                        tracing::warn!(
                            topic = TOPIC_CMD_REQUESTED,
                            error = %error,
                            "ignoring malformed teleop command payload"
                        );
                    }
                }
            }
        }

        let (applied, state) = self.gate.evaluate(now_ns);
        let applied_json = serde_json::to_string(&applied)
            .map_err(|error| NodeError::Logic(format!("serialize cmd_applied: {error}")))?;
        let state_json = serde_json::to_string(&state)
            .map_err(|error| NodeError::Logic(format!("serialize temi_state: {error}")))?;

        self.cmd_applied.data = applied_json.as_str();
        self.temi_state.data = state_json.as_str();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cerulion_bag::{BagReader, BagWriter, BagWriterConfig, TopicSchema};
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
