// SPDX-License-Identifier: AGPL-3.0-only
package com.cerulion.android.temi;

import java.util.Collections;
import java.util.Locale;
import java.util.Objects;
import java.util.Set;
import java.util.function.LongSupplier;

/**
 * Android / Temi V3 teleoperation adapter enforcing the 300 ms monotonic
 * deadman watchdog, pilot velocity/tilt clamps, 6-level local-override /
 * E-stop precedence, and paired-only transport posture.
 */
public final class TemiRobotAdapter {
    public static final String TOPIC_CMD_REQUESTED = "/teleop/cmd_requested";
    public static final String TOPIC_CMD_APPLIED = "/teleop/cmd_applied";
    public static final String TOPIC_TEMI_STATE = "/temi/state";

    public static final long DEADMAN_TIMEOUT_NS = 300_000_000L;

    public static final float SKID_JOY_X_MIN = -0.35f;
    public static final float SKID_JOY_X_MAX = 0.50f;
    public static final float SKID_JOY_Y_MIN = -0.50f;
    public static final float SKID_JOY_Y_MAX = 0.50f;
    public static final int TILT_ANGLE_MIN_DEG = -25;
    public static final int TILT_ANGLE_MAX_DEG = 50;

    /** Strict 6-level precedence order from highest (1) to lowest (6). */
    public enum PrecedenceLevel {
        PHYSICAL_HARDWARE_ESTOP(1, "physical_hardware_estop"),
        REMOTE_OPSHOST_ESTOP(2, "remote_ops_host_estop"),
        LOCAL_USER_OVERRIDE(3, "local_user_override"),
        SAFETY_INTERLOCK(4, "safety_interlock"),
        DEADMAN_WATCHDOG_TIMEOUT(5, "deadman_watchdog_timeout"),
        ACTIVE_CLAMPED_TELEOP(6, "active_clamped_teleop");

        private final int rank;
        private final String serdeName;

        PrecedenceLevel(int rank, String serdeName) {
            this.rank = rank;
            this.serdeName = serdeName;
        }

        public int rank() {
            return rank;
        }

        /**
         * The name the Rust gate's {@code temi_safety_gate::PrecedenceLevel} is
         * written and read as in JSON payloads.
         */
        public String serdeName() {
            return serdeName;
        }

        public boolean haltsMotion() {
            return this != ACTIVE_CLAMPED_TELEOP;
        }
    }

    /**
     * Post-gate command applied to {@link TemiRobotDriver}. {@link #toJson()}
     * writes the Rust gate's {@code TeleopCommandApplied} payload for
     * {@link #TOPIC_CMD_APPLIED}: the same field names, nesting and types.
     */
    public static final class AppliedCommand {
        public final float x;
        public final float y;
        public final boolean smart;
        public final Integer tiltAngleDeg;
        public final boolean stopMovement;
        public final PrecedenceLevel precedence;
        public final long seq;
        public final long stampNs;

        public AppliedCommand(
                float x,
                float y,
                boolean smart,
                Integer tiltAngleDeg,
                boolean stopMovement,
                PrecedenceLevel precedence,
                long seq,
                long stampNs) {
            this.x = x;
            this.y = y;
            this.smart = smart;
            this.tiltAngleDeg = tiltAngleDeg;
            this.stopMovement = stopMovement;
            this.precedence = precedence;
            this.seq = seq;
            this.stampNs = stampNs;
        }

        /**
         * The {@code TeleopCommandApplied} JSON. {@code seq} is an unsigned
         * 64-bit field there and is written unsigned; {@code stamp_ns} is
         * written as read, so a negative clock reading fails the Rust reader
         * instead of decoding as a huge stamp.
         */
        public String toJson() {
            String tilt = tiltAngleDeg == null ? "null" : Integer.toString(tiltAngleDeg);
            return String.format(
                    Locale.ROOT,
                    "{\"x\":%.4f,\"y\":%.4f,\"smart\":%b,\"tilt_angle_deg\":%s,"
                            + "\"stop_movement\":%b,\"precedence\":\"%s\",\"precedence_rank\":%d,"
                            + "\"seq\":%s,\"stamp_ns\":%d}",
                    x,
                    y,
                    smart,
                    tilt,
                    stopMovement,
                    precedence.serdeName(),
                    precedence.rank(),
                    Long.toUnsignedString(seq),
                    stampNs);
        }
    }

    /**
     * Telemetry snapshot emitted on {@link #TOPIC_TEMI_STATE}. {@link #toJson()}
     * writes the Rust gate's {@code TemiStateSnapshot} payload (the same field
     * names, nesting and types) followed by {@code battery_level} and
     * {@code charging_on_dock}, which Rust readers ignore.
     */
    public static final class TemiState {
        public final PrecedenceLevel precedence;
        public final boolean physicalEstop;
        public final boolean remoteEstop;
        public final boolean localOverride;
        public final boolean safetyInterlock;
        public final boolean deadmanExpired;
        /**
         * Whole milliseconds since the last accepted teleop heartbeat, or
         * {@code null} before the first one.
         */
        public final Long heartbeatAgeMs;
        public final boolean motionHalted;
        public final int batteryLevel;
        public final boolean chargingOnDock;
        public final long stampNs;

        public TemiState(
                PrecedenceLevel precedence,
                boolean physicalEstop,
                boolean remoteEstop,
                boolean localOverride,
                boolean safetyInterlock,
                boolean deadmanExpired,
                Long heartbeatAgeMs,
                int batteryLevel,
                boolean chargingOnDock,
                long stampNs) {
            this.precedence = precedence;
            this.physicalEstop = physicalEstop;
            this.remoteEstop = remoteEstop;
            this.localOverride = localOverride;
            this.safetyInterlock = safetyInterlock;
            this.deadmanExpired = deadmanExpired;
            this.heartbeatAgeMs = heartbeatAgeMs;
            this.motionHalted = precedence.haltsMotion();
            this.batteryLevel = batteryLevel;
            this.chargingOnDock = chargingOnDock;
            this.stampNs = stampNs;
        }

        /**
         * The {@code TemiStateSnapshot} JSON, then the two Temi fields;
         * {@code stamp_ns} is written as read, as in {@link AppliedCommand}.
         */
        public String toJson() {
            String heartbeatAge = heartbeatAgeMs == null ? "null" : Long.toString(heartbeatAgeMs);
            return String.format(
                    Locale.ROOT,
                    "{\"precedence\":\"%s\",\"precedence_rank\":%d,\"conditions\":{"
                            + "\"physical_hardware_estop\":%b,\"remote_opshost_estop\":%b,"
                            + "\"local_user_override\":%b,\"safety_interlock\":%b},"
                            + "\"deadman_expired\":%b,\"heartbeat_age_ms\":%s,\"motion_halted\":%b,"
                            + "\"stamp_ns\":%d,\"battery_level\":%d,\"charging_on_dock\":%b}",
                    precedence.serdeName(),
                    precedence.rank(),
                    physicalEstop,
                    remoteEstop,
                    localOverride,
                    safetyInterlock,
                    deadmanExpired,
                    heartbeatAge,
                    motionHalted,
                    stampNs,
                    batteryLevel,
                    chargingOnDock);
        }
    }

    /** Outcome of one adapter control cycle. */
    public static final class TickResult {
        public final AppliedCommand applied;
        public final TemiState state;

        public TickResult(AppliedCommand applied, TemiState state) {
            this.applied = applied;
            this.state = state;
        }
    }

    private final TemiRobotDriver driver;
    private final LongSupplier nanoClock;
    private final Set<String> allowlistedTopics;

    private boolean remoteOpsHostEstop;
    private boolean requireFreshHeartbeat = true;
    private long lastHeartbeatNs;
    private boolean hasHeartbeat;
    private float pendingX;
    private float pendingY;
    private Float pendingTiltDeg;
    private float pendingTiltSpeed = 0.5f;
    private long pendingSeq;

    public TemiRobotAdapter(TemiRobotDriver driver) {
        this(driver, System::nanoTime, Collections.singleton(TOPIC_CMD_REQUESTED));
    }

    public TemiRobotAdapter(
            TemiRobotDriver driver, LongSupplier nanoClock, Set<String> allowlistedTopics) {
        this.driver = Objects.requireNonNull(driver, "driver");
        this.nanoClock = Objects.requireNonNull(nanoClock, "nanoClock");
        this.allowlistedTopics =
                Collections.unmodifiableSet(
                        Objects.requireNonNull(allowlistedTopics, "allowlistedTopics"));
    }

    /**
     * Validate that an Android fleet app config forbids {@code lan_access: open}
     * and enables authenticated paired teleop over canonical topics.
     */
    public static void validatePairedTeleopConfig(
            String lanAccess, boolean remoteEnabled, Set<String> allowedTopics) {
        if (!"paired".equals(lanAccess)) {
            throw new IllegalArgumentException(
                    "remote.teleop requires lan_access \"paired\"; got \"" + lanAccess + "\"");
        }
        if (!remoteEnabled) {
            throw new IllegalArgumentException("remote.teleop requires remote.enabled = true");
        }
        if (allowedTopics == null || allowedTopics.isEmpty()) {
            throw new IllegalArgumentException(
                    "remote.teleop.allowed_topics must name at least one canonical topic");
        }
        for (String topic : allowedTopics) {
            if (topic == null
                    || !topic.startsWith("/")
                    || topic.equals("/")
                    || topic.startsWith("/__cerulion")) {
                throw new IllegalArgumentException("invalid teleop topic: " + topic);
            }
        }
    }

    /** Check whether a remote OpsHost verb is permitted under the embedded teleop profile. */
    public static boolean isOpsHostVerbAllowed(String verb) {
        return "engage-estop".equals(verb)
                || "clear-estop".equals(verb)
                || "topic-publish".equals(verb);
    }

    /** Check whether a topic publish target is permitted under this adapter's allowlist. */
    public boolean isPublishTopicAllowed(String topic) {
        return topic != null && allowlistedTopics.contains(topic);
    }

    public static float clampFiniteOrZero(float value, float min, float max) {
        if (!Float.isFinite(value)) {
            return 0.0f;
        }
        float clamped = Math.max(min, Math.min(max, value));
        return clamped == 0.0f ? 0.0f : clamped;
    }

    public static float clampSkidX(float x) {
        return clampFiniteOrZero(x, SKID_JOY_X_MIN, SKID_JOY_X_MAX);
    }

    public static float clampSkidY(float y) {
        return clampFiniteOrZero(y, SKID_JOY_Y_MIN, SKID_JOY_Y_MAX);
    }

    public static int clampTiltAngleDeg(float degrees) {
        if (!Float.isFinite(degrees)) {
            return 0;
        }
        float clamped = Math.max(TILT_ANGLE_MIN_DEG, Math.min(TILT_ANGLE_MAX_DEG, degrees));
        return Math.round(clamped);
    }

    /** Engage or clear Level 2 (Remote / OpsHost E-Stop latch). */
    public synchronized void setRemoteOpsHostEstop(boolean engaged) {
        if (engaged) {
            requireFreshHeartbeat = true;
            driver.stopMovement();
        }
        remoteOpsHostEstop = engaged;
    }

    public synchronized boolean isRemoteOpsHostEstopEngaged() {
        return remoteOpsHostEstop;
    }

    /**
     * Ingest a teleop command received on an allowlisted topic.
     *
     * @throws SecurityException if the topic is not allowlisted or remote E-stop is engaged
     */
    public synchronized void onTeleopCommand(
            String topic,
            float x,
            float y,
            boolean smart,
            Float tiltAngleDeg,
            float tiltSpeed,
            long seq) {
        if (!isPublishTopicAllowed(topic)) {
            throw new SecurityException("topic not allowlisted for teleop: " + topic);
        }
        if (remoteOpsHostEstop) {
            throw new SecurityException("remote e-stop is engaged; teleop publish refused");
        }
        boolean safetyInterlock =
                driver.isObstacleDetected()
                        || driver.isCliffDetected()
                        || driver.isChargingOnDock();
        if (driver.isPhysicalEstopEngaged()
                || driver.isLocalUserInteracting()
                || safetyInterlock) {
            requireFreshHeartbeat = true;
            return;
        }
        // `smart` is intentionally ignored as false; tick() always enforces smart=true.
        pendingX = x;
        pendingY = y;
        pendingTiltDeg = tiltAngleDeg;
        pendingTiltSpeed = clampFiniteOrZero(tiltSpeed, 0.0f, 1.0f);
        pendingSeq = seq;
        lastHeartbeatNs = nanoClock.getAsLong();
        hasHeartbeat = true;
        requireFreshHeartbeat = false;
    }

    /** Evaluate precedence + 300 ms watchdog and drive {@link TemiRobotDriver}. */
    public synchronized TickResult tick() {
        long nowNs = nanoClock.getAsLong();
        boolean physicalEstop = driver.isPhysicalEstopEngaged();
        boolean remoteEstop = remoteOpsHostEstop;
        boolean localOverride = driver.isLocalUserInteracting();
        boolean safetyInterlock =
                driver.isObstacleDetected()
                        || driver.isCliffDetected()
                        || driver.isChargingOnDock();

        if (physicalEstop || remoteEstop || localOverride || safetyInterlock) {
            requireFreshHeartbeat = true;
        }

        boolean deadmanExpired =
                requireFreshHeartbeat
                        || !hasHeartbeat
                        || (nowNs - lastHeartbeatNs) > DEADMAN_TIMEOUT_NS;

        PrecedenceLevel precedence =
                resolvePrecedence(
                        physicalEstop,
                        remoteEstop,
                        localOverride,
                        safetyInterlock,
                        deadmanExpired);

        AppliedCommand applied;
        if (precedence == PrecedenceLevel.ACTIVE_CLAMPED_TELEOP) {
            float clampedX = clampSkidX(pendingX);
            float clampedY = clampSkidY(pendingY);
            Integer clampedTilt =
                    pendingTiltDeg == null ? null : clampTiltAngleDeg(pendingTiltDeg);
            driver.skidJoy(clampedX, clampedY, true);
            if (clampedTilt != null) {
                driver.tiltAngle(clampedTilt, pendingTiltSpeed);
            }
            applied =
                    new AppliedCommand(
                            clampedX,
                            clampedY,
                            true,
                            clampedTilt,
                            false,
                            precedence,
                            pendingSeq,
                            nowNs);
        } else {
            driver.stopMovement();
            driver.skidJoy(0.0f, 0.0f, true);
            applied =
                    new AppliedCommand(
                            0.0f, 0.0f, true, null, true, precedence, pendingSeq, nowNs);
        }

        // The Rust gate's age: saturating nanoseconds since the last accepted
        // heartbeat, in whole milliseconds; none before the first.
        Long heartbeatAgeMs =
                hasHeartbeat ? Math.max(0L, nowNs - lastHeartbeatNs) / 1_000_000L : null;
        TemiState state =
                new TemiState(
                        precedence,
                        physicalEstop,
                        remoteEstop,
                        localOverride,
                        safetyInterlock,
                        deadmanExpired,
                        heartbeatAgeMs,
                        driver.getBatteryLevel(),
                        driver.isChargingOnDock(),
                        nowNs);
        return new TickResult(applied, state);
    }

    public static PrecedenceLevel resolvePrecedence(
            boolean physicalEstop,
            boolean remoteEstop,
            boolean localOverride,
            boolean safetyInterlock,
            boolean deadmanExpired) {
        if (physicalEstop) {
            return PrecedenceLevel.PHYSICAL_HARDWARE_ESTOP;
        }
        if (remoteEstop) {
            return PrecedenceLevel.REMOTE_OPSHOST_ESTOP;
        }
        if (localOverride) {
            return PrecedenceLevel.LOCAL_USER_OVERRIDE;
        }
        if (safetyInterlock) {
            return PrecedenceLevel.SAFETY_INTERLOCK;
        }
        if (deadmanExpired) {
            return PrecedenceLevel.DEADMAN_WATCHDOG_TIMEOUT;
        }
        return PrecedenceLevel.ACTIVE_CLAMPED_TELEOP;
    }
}
