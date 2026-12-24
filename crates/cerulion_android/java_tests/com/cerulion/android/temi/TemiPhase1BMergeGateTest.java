// SPDX-License-Identifier: AGPL-3.0-only
package com.cerulion.android.temi;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicLong;

/**
 * JVM test suite exercising all 8 merge-gating invariants against
 * {@link MockTemiRobot} and {@link TemiRobotAdapter}, plus the payload
 * contract with the Rust gate.
 *
 * <p>Run it from the repository root, or pass the payload fixture's path as the
 * first argument.
 */
public final class TemiPhase1BMergeGateTest {
    /**
     * Default path, from the repository root, of the payload fixture: the
     * adapter's exact JSON for each canonical payload case, which the Rust test
     * {@code crates/temi_safety_gate/tests/java_adapter_payloads_test.rs}
     * decodes as {@code TeleopCommandApplied} and {@code TemiStateSnapshot}.
     */
    private static final String DEFAULT_PAYLOAD_FIXTURE =
            "crates/temi_safety_gate/tests/fixtures/java_adapter_payloads.txt";

    /** The fixture test 9 reads: the first argument, or the default path. */
    private static Path payloadFixture = Paths.get(DEFAULT_PAYLOAD_FIXTURE);

    private static void assertTrue(boolean cond, String msg) {
        if (!cond) {
            throw new AssertionError("Assertion failed: " + msg);
        }
    }

    private static void assertEquals(Object expected, Object actual, String msg) {
        if (expected == null ? actual != null : !expected.equals(actual)) {
            throw new AssertionError(msg + " (expected=" + expected + ", actual=" + actual + ")");
        }
    }

    private static void assertFloatEquals(float expected, float actual, String msg) {
        if (Float.compare(expected, actual) != 0) {
            throw new AssertionError(msg + " (expected=" + expected + ", actual=" + actual + ")");
        }
    }

    // 1. Authenticated paired teleop happy path
    private static void test1PairedTeleopHappyPath() {
        MockTemiRobot robot = new MockTemiRobot();
        AtomicLong clock = new AtomicLong(1_000_000_000L);
        Set<String> allowed = Collections.singleton(TemiRobotAdapter.TOPIC_CMD_REQUESTED);
        TemiRobotAdapter.validatePairedTeleopConfig("paired", true, allowed);
        TemiRobotAdapter adapter = new TemiRobotAdapter(robot, clock::get, allowed);

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, 0.30f, -0.20f, false, 15.0f, 0.6f, 1L);
        clock.addAndGet(20_000_000L);
        TemiRobotAdapter.TickResult res = adapter.tick();

        assertEquals(
                TemiRobotAdapter.PrecedenceLevel.ACTIVE_CLAMPED_TELEOP,
                res.applied.precedence,
                "happy path precedence");
        assertTrue(!res.applied.stopMovement, "happy path should not stop");
        MockTemiRobot.SkidJoyCall skid = robot.lastSkidJoy();
        assertTrue(skid != null, "skidJoy invoked");
        assertFloatEquals(0.30f, skid.x, "skidJoy x");
        assertFloatEquals(-0.20f, skid.y, "skidJoy y");
        assertTrue(skid.smart, "smart=true always enforced");
        MockTemiRobot.TiltAngleCall tilt = robot.lastTiltAngle();
        assertTrue(tilt != null, "tiltAngle invoked");
        assertEquals(15, tilt.degrees, "tiltAngle degrees");
    }

    // 2. lan_access: open rejected at config/startup
    private static void test2OpenLanAccessRejected() {
        Set<String> allowed = Collections.singleton(TemiRobotAdapter.TOPIC_CMD_REQUESTED);
        boolean rejectedOpen = false;
        try {
            TemiRobotAdapter.validatePairedTeleopConfig("open", true, allowed);
        } catch (IllegalArgumentException expected) {
            rejectedOpen = true;
        }
        assertTrue(rejectedOpen, "lan_access: open must be rejected");

        boolean rejectedDisabledRemote = false;
        try {
            TemiRobotAdapter.validatePairedTeleopConfig("paired", false, allowed);
        } catch (IllegalArgumentException expected) {
            rejectedDisabledRemote = true;
        }
        assertTrue(rejectedDisabledRemote, "remote.enabled=false must be rejected for teleop");
    }

    // 3. Pilot clamps + NaN/Inf safe-zeroed
    private static void test3PilotClampsAndNonFiniteSafeZero() {
        MockTemiRobot robot = new MockTemiRobot();
        AtomicLong clock = new AtomicLong(1_000_000_000L);
        TemiRobotAdapter adapter =
                new TemiRobotAdapter(
                        robot,
                        clock::get,
                        Collections.singleton(TemiRobotAdapter.TOPIC_CMD_REQUESTED));

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, 2.0f, -2.5f, false, 80.0f, 1.5f, 1L);
        TemiRobotAdapter.TickResult high = adapter.tick();
        assertFloatEquals(0.50f, high.applied.x, "x max clamp");
        assertFloatEquals(-0.50f, high.applied.y, "y min clamp");
        assertTrue(high.applied.smart, "smart=true enforced");
        assertEquals(50, high.applied.tiltAngleDeg, "tilt max clamp");

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, -1.5f, 1.5f, false, -70.0f, -0.5f, 2L);
        TemiRobotAdapter.TickResult low = adapter.tick();
        assertFloatEquals(-0.35f, low.applied.x, "x min clamp");
        assertFloatEquals(0.50f, low.applied.y, "y max clamp");
        assertEquals(-25, low.applied.tiltAngleDeg, "tilt min clamp");

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED,
                Float.NaN,
                Float.POSITIVE_INFINITY,
                false,
                Float.NEGATIVE_INFINITY,
                Float.NaN,
                3L);
        TemiRobotAdapter.TickResult nonFinite = adapter.tick();
        assertFloatEquals(0.0f, nonFinite.applied.x, "NaN x safe-zeroed");
        assertFloatEquals(0.0f, nonFinite.applied.y, "Inf y safe-zeroed");
        assertEquals(0, nonFinite.applied.tiltAngleDeg, "-Inf tilt safe-zeroed");
        assertTrue(nonFinite.applied.smart, "smart=true on non-finite");
    }

    // 4. 300 ms monotonic deadman watchdog expiry
    private static void test4DeadmanWatchdog300ms() {
        MockTemiRobot robot = new MockTemiRobot();
        AtomicLong clock = new AtomicLong(5_000_000_000L);
        TemiRobotAdapter adapter =
                new TemiRobotAdapter(
                        robot,
                        clock::get,
                        Collections.singleton(TemiRobotAdapter.TOPIC_CMD_REQUESTED));

        TemiRobotAdapter.TickResult beforeAny = adapter.tick();
        assertEquals(null, beforeAny.state.heartbeatAgeMs, "no heartbeat age before the first");

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, 0.40f, 0.10f, true, 10.0f, 0.5f, 1L);
        clock.addAndGet(300_000_000L); // exactly 300 ms: still alive
        TemiRobotAdapter.TickResult at300 = adapter.tick();
        assertTrue(!at300.applied.stopMovement, "at 300 ms still active");
        assertFloatEquals(0.40f, at300.applied.x, "at 300 ms x preserved");
        assertEquals(300L, at300.state.heartbeatAgeMs, "heartbeat age at 300 ms");

        clock.addAndGet(1_000_000L); // 301 ms: expired
        TemiRobotAdapter.TickResult at301 = adapter.tick();
        assertTrue(at301.applied.stopMovement, "at 301 ms must stop");
        assertTrue(at301.state.deadmanExpired, "deadmanExpired=true");
        assertEquals(301L, at301.state.heartbeatAgeMs, "heartbeat age keeps counting when expired");
        assertEquals(
                TemiRobotAdapter.PrecedenceLevel.DEADMAN_WATCHDOG_TIMEOUT,
                at301.applied.precedence,
                "precedence level 5");
        assertFloatEquals(0.0f, robot.lastSkidJoy().x, "zero x on timeout");
        assertFloatEquals(0.0f, robot.lastSkidJoy().y, "zero y on timeout");
        assertTrue(robot.getStopMovementCount() >= 1, "stopMovement called");
    }

    // 5. 6-level local-override / E-stop precedence
    private static void test5SixLevelPrecedence() {
        MockTemiRobot robot = new MockTemiRobot();
        AtomicLong clock = new AtomicLong(10_000_000_000L);
        TemiRobotAdapter adapter =
                new TemiRobotAdapter(
                        robot,
                        clock::get,
                        Collections.singleton(TemiRobotAdapter.TOPIC_CMD_REQUESTED));

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, 0.30f, 0.10f, true, null, 0.5f, 1L);

        robot.setPhysicalEstopEngaged(true);
        adapter.setRemoteOpsHostEstop(true);
        robot.setLocalUserInteracting(true);
        robot.setObstacleDetected(true);

        assertEquals(1, adapter.tick().applied.precedence.rank(), "Level 1 physical estop wins");

        robot.setPhysicalEstopEngaged(false);
        assertEquals(2, adapter.tick().applied.precedence.rank(), "Level 2 remote estop wins");

        adapter.setRemoteOpsHostEstop(false);
        assertEquals(3, adapter.tick().applied.precedence.rank(), "Level 3 local override wins");

        robot.setLocalUserInteracting(false);
        assertEquals(4, adapter.tick().applied.precedence.rank(), "Level 4 safety interlock wins");

        robot.setObstacleDetected(false);
        assertEquals(
                5,
                adapter.tick().applied.precedence.rank(),
                "Level 5 deadman holds until fresh heartbeat after clear");

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, 0.25f, 0.0f, true, null, 0.5f, 2L);
        assertEquals(6, adapter.tick().applied.precedence.rank(), "Level 6 active teleop resumes");
    }

    // 6. Remote OpsHost engage-estop / clear-estop round-trip
    private static void test6RemoteEstopEngageClearRoundTrip() {
        MockTemiRobot robot = new MockTemiRobot();
        AtomicLong clock = new AtomicLong(20_000_000_000L);
        TemiRobotAdapter adapter =
                new TemiRobotAdapter(
                        robot,
                        clock::get,
                        Collections.singleton(TemiRobotAdapter.TOPIC_CMD_REQUESTED));

        adapter.setRemoteOpsHostEstop(true);
        assertTrue(robot.getStopMovementCount() >= 1, "engage-estop halts immediately");

        boolean refused = false;
        try {
            adapter.onTeleopCommand(
                    TemiRobotAdapter.TOPIC_CMD_REQUESTED, 0.2f, 0.0f, true, null, 0.5f, 1L);
        } catch (SecurityException expected) {
            refused = true;
        }
        assertTrue(refused, "teleop publish refused while remote e-stop engaged");

        adapter.setRemoteOpsHostEstop(false);
        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, 0.2f, 0.0f, true, null, 0.5f, 2L);
        TemiRobotAdapter.TickResult afterClear = adapter.tick();
        assertEquals(6, afterClear.applied.precedence.rank(), "teleop allowed after clear-estop");
        assertFloatEquals(0.2f, afterClear.applied.x, "x applied after clear");
    }

    // 7. Three teleop/state topic names and JSON payload serialization
    //    (JVM only; real MCAP recording and frame decoding are verified by
    //    crates/cerulion_android_remote/tests/teleop_merge_gates_test.rs).
    private static void test7ThreeTopicJsonPayloadSerialization() {
        assertEquals(
                "/teleop/cmd_requested",
                TemiRobotAdapter.TOPIC_CMD_REQUESTED,
                "canonical cmd_requested topic");
        assertEquals(
                "/teleop/cmd_applied",
                TemiRobotAdapter.TOPIC_CMD_APPLIED,
                "canonical cmd_applied topic");
        assertEquals("/temi/state", TemiRobotAdapter.TOPIC_TEMI_STATE, "canonical temi state topic");

        MockTemiRobot robot = new MockTemiRobot();
        AtomicLong clock = new AtomicLong(30_000_000_000L);
        TemiRobotAdapter adapter =
                new TemiRobotAdapter(
                        robot,
                        clock::get,
                        Collections.singleton(TemiRobotAdapter.TOPIC_CMD_REQUESTED));

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, 0.20f, 0.05f, false, 5.0f, 0.5f, 9L);
        TemiRobotAdapter.TickResult res = adapter.tick();

        assertEquals(
                "{\"x\":0.2000,\"y\":0.0500,\"smart\":true,\"tilt_angle_deg\":5,"
                        + "\"stop_movement\":false,\"precedence\":\"active_clamped_teleop\","
                        + "\"precedence_rank\":6,\"seq\":9,\"stamp_ns\":30000000000}",
                res.applied.toJson(),
                "applied JSON is the TeleopCommandApplied payload");
        assertEquals(
                "{\"precedence\":\"active_clamped_teleop\",\"precedence_rank\":6,"
                        + "\"conditions\":{\"physical_hardware_estop\":false,"
                        + "\"remote_opshost_estop\":false,\"local_user_override\":false,"
                        + "\"safety_interlock\":false},\"deadman_expired\":false,"
                        + "\"heartbeat_age_ms\":0,\"motion_halted\":false,"
                        + "\"stamp_ns\":30000000000,\"battery_level\":88,"
                        + "\"charging_on_dock\":false}",
                res.state.toJson(),
                "state JSON is the TemiStateSnapshot payload plus the Temi fields");
    }

    // 8. Non-allowlisted OpsHost verbs and topics refused
    private static void test8NonAllowlistedVerbsAndTopicsRefused() {
        assertTrue(TemiRobotAdapter.isOpsHostVerbAllowed("engage-estop"), "engage-estop allowed");
        assertTrue(TemiRobotAdapter.isOpsHostVerbAllowed("clear-estop"), "clear-estop allowed");
        assertTrue(TemiRobotAdapter.isOpsHostVerbAllowed("topic-publish"), "topic-publish allowed");
        assertTrue(!TemiRobotAdapter.isOpsHostVerbAllowed("restart"), "restart refused");
        assertTrue(!TemiRobotAdapter.isOpsHostVerbAllowed("service-call"), "service-call refused");
        assertTrue(!TemiRobotAdapter.isOpsHostVerbAllowed("shell"), "shell refused");

        MockTemiRobot robot = new MockTemiRobot();
        TemiRobotAdapter adapter = new TemiRobotAdapter(robot);
        boolean topicRefused = false;
        try {
            adapter.onTeleopCommand("/unauthorized/cmd", 0.2f, 0.0f, true, null, 0.5f, 1L);
        } catch (SecurityException expected) {
            topicRefused = true;
        }
        assertTrue(topicRefused, "non-allowlisted topic publish must be refused");
    }

    /**
     * The canonical payload cases, one fixture line each:
     * {@code <applied|state> <case> <json>}. Every precedence level appears in
     * both kinds, with and without tilt and heartbeat age, and at the unsigned
     * 64-bit edge of {@code seq}.
     */
    static List<String> canonicalPayloadLines() {
        TemiRobotAdapter.PrecedenceLevel[] levels = TemiRobotAdapter.PrecedenceLevel.values();
        List<String> lines = new ArrayList<>();
        lines.add(
                "applied active_with_tilt "
                        + new TemiRobotAdapter.AppliedCommand(
                                        0.50f,
                                        -0.50f,
                                        true,
                                        50,
                                        false,
                                        TemiRobotAdapter.PrecedenceLevel.ACTIVE_CLAMPED_TELEOP,
                                        7L,
                                        30_000_000_000L)
                                .toJson());
        lines.add(
                "applied active_without_tilt "
                        + new TemiRobotAdapter.AppliedCommand(
                                        -0.35f,
                                        0.25f,
                                        true,
                                        null,
                                        false,
                                        TemiRobotAdapter.PrecedenceLevel.ACTIVE_CLAMPED_TELEOP,
                                        8L,
                                        30_050_000_000L)
                                .toJson());
        lines.add(
                "applied active_at_the_largest_seq "
                        + new TemiRobotAdapter.AppliedCommand(
                                        0.10f,
                                        0.0f,
                                        true,
                                        -25,
                                        false,
                                        TemiRobotAdapter.PrecedenceLevel.ACTIVE_CLAMPED_TELEOP,
                                        -1L,
                                        Long.MAX_VALUE)
                                .toJson());
        for (TemiRobotAdapter.PrecedenceLevel level : levels) {
            if (!level.haltsMotion()) {
                continue;
            }
            lines.add(
                    "applied halted_by_"
                            + level.serdeName()
                            + " "
                            + new TemiRobotAdapter.AppliedCommand(
                                            0.0f,
                                            0.0f,
                                            true,
                                            null,
                                            true,
                                            level,
                                            9L,
                                            30_100_000_000L + level.rank())
                                    .toJson());
        }
        lines.add(
                "state active "
                        + new TemiRobotAdapter.TemiState(
                                        TemiRobotAdapter.PrecedenceLevel.ACTIVE_CLAMPED_TELEOP,
                                        false,
                                        false,
                                        false,
                                        false,
                                        false,
                                        20L,
                                        88,
                                        false,
                                        31_000_000_000L)
                                .toJson());
        lines.add(
                "state every_stop_engaged "
                        + new TemiRobotAdapter.TemiState(
                                        TemiRobotAdapter.PrecedenceLevel.PHYSICAL_HARDWARE_ESTOP,
                                        true,
                                        true,
                                        true,
                                        true,
                                        true,
                                        1_500L,
                                        40,
                                        true,
                                        31_000_000_001L)
                                .toJson());
        lines.add(
                "state remote_estop "
                        + new TemiRobotAdapter.TemiState(
                                        TemiRobotAdapter.PrecedenceLevel.REMOTE_OPSHOST_ESTOP,
                                        false,
                                        true,
                                        false,
                                        false,
                                        true,
                                        40L,
                                        87,
                                        false,
                                        31_000_000_002L)
                                .toJson());
        lines.add(
                "state local_override_before_any_heartbeat "
                        + new TemiRobotAdapter.TemiState(
                                        TemiRobotAdapter.PrecedenceLevel.LOCAL_USER_OVERRIDE,
                                        false,
                                        false,
                                        true,
                                        false,
                                        true,
                                        null,
                                        86,
                                        false,
                                        31_000_000_003L)
                                .toJson());
        lines.add(
                "state docked_interlock "
                        + new TemiRobotAdapter.TemiState(
                                        TemiRobotAdapter.PrecedenceLevel.SAFETY_INTERLOCK,
                                        false,
                                        false,
                                        false,
                                        true,
                                        true,
                                        5_000L,
                                        100,
                                        true,
                                        31_000_000_004L)
                                .toJson());
        lines.add(
                "state deadman_before_any_heartbeat "
                        + new TemiRobotAdapter.TemiState(
                                        TemiRobotAdapter.PrecedenceLevel.DEADMAN_WATCHDOG_TIMEOUT,
                                        false,
                                        false,
                                        false,
                                        false,
                                        true,
                                        null,
                                        85,
                                        false,
                                        31_000_000_005L)
                                .toJson());
        lines.add(
                "state deadman_after_a_stale_heartbeat "
                        + new TemiRobotAdapter.TemiState(
                                        TemiRobotAdapter.PrecedenceLevel.DEADMAN_WATCHDOG_TIMEOUT,
                                        false,
                                        false,
                                        false,
                                        false,
                                        true,
                                        301L,
                                        84,
                                        false,
                                        31_000_000_006L)
                                .toJson());
        return lines;
    }

    // 9. The JSON on /teleop/cmd_applied and /temi/state is the Rust gate's
    //    payload: every case matches the fixture the Rust test decodes.
    private static void test9PayloadsMatchTheRustDecodedFixture() {
        String[][] serdeNames = {
            {"PHYSICAL_HARDWARE_ESTOP", "physical_hardware_estop"},
            {"REMOTE_OPSHOST_ESTOP", "remote_ops_host_estop"},
            {"LOCAL_USER_OVERRIDE", "local_user_override"},
            {"SAFETY_INTERLOCK", "safety_interlock"},
            {"DEADMAN_WATCHDOG_TIMEOUT", "deadman_watchdog_timeout"},
            {"ACTIVE_CLAMPED_TELEOP", "active_clamped_teleop"},
        };
        assertEquals(
                serdeNames.length,
                TemiRobotAdapter.PrecedenceLevel.values().length,
                "every precedence level has a Rust name");
        for (String[] pair : serdeNames) {
            assertEquals(
                    pair[1],
                    TemiRobotAdapter.PrecedenceLevel.valueOf(pair[0]).serdeName(),
                    "Rust name of " + pair[0]);
        }

        List<String> fixture;
        try {
            fixture = new ArrayList<>();
            for (String line : Files.readAllLines(payloadFixture, StandardCharsets.UTF_8)) {
                if (!line.isEmpty() && !line.startsWith("#")) {
                    fixture.add(line);
                }
            }
        } catch (IOException e) {
            throw new AssertionError(
                    "cannot read the payload fixture "
                            + payloadFixture.toAbsolutePath()
                            + "; run from the repository root or pass its path: "
                            + e);
        }
        List<String> emitted = canonicalPayloadLines();
        for (int i = 0; i < Math.max(fixture.size(), emitted.size()); i++) {
            String want = i < fixture.size() ? fixture.get(i) : "<no line>";
            String got = i < emitted.size() ? emitted.get(i) : "<no line>";
            if (!want.equals(got)) {
                throw new AssertionError(
                        "payload line "
                                + (i + 1)
                                + " differs from "
                                + payloadFixture
                                + "\n  fixture: "
                                + want
                                + "\n  adapter: "
                                + got
                                + "\nThe adapter now writes:\n"
                                + String.join("\n", emitted));
            }
        }
    }

    public static void main(String[] args) {
        if (args.length > 0) {
            payloadFixture = Paths.get(args[0]);
        }
        Runnable[] tests =
                new Runnable[] {
                    TemiPhase1BMergeGateTest::test1PairedTeleopHappyPath,
                    TemiPhase1BMergeGateTest::test2OpenLanAccessRejected,
                    TemiPhase1BMergeGateTest::test3PilotClampsAndNonFiniteSafeZero,
                    TemiPhase1BMergeGateTest::test4DeadmanWatchdog300ms,
                    TemiPhase1BMergeGateTest::test5SixLevelPrecedence,
                    TemiPhase1BMergeGateTest::test6RemoteEstopEngageClearRoundTrip,
                    TemiPhase1BMergeGateTest::test7ThreeTopicJsonPayloadSerialization,
                    TemiPhase1BMergeGateTest::test8NonAllowlistedVerbsAndTopicsRefused,
                    TemiPhase1BMergeGateTest::test9PayloadsMatchTheRustDecodedFixture,
                };
        for (int i = 0; i < tests.length; i++) {
            tests[i].run();
            System.out.println("PASS [" + (i + 1) + "/" + tests.length + "]");
        }
        System.out.println("ALL " + tests.length + " JVM MERGE-GATING TESTS PASSED");
    }
}
