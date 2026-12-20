// SPDX-License-Identifier: AGPL-3.0-only
package com.cerulion.android.temi;

import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.atomic.AtomicLong;

/**
 * JVM test suite exercising all 8 merge-gating invariants against
 * {@link MockTemiRobot} and {@link TemiRobotAdapter}.
 */
public final class TemiPhase1BMergeGateTest {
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

        adapter.onTeleopCommand(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED, 0.40f, 0.10f, true, 10.0f, 0.5f, 1L);
        clock.addAndGet(300_000_000L); // exactly 300 ms: still alive
        TemiRobotAdapter.TickResult at300 = adapter.tick();
        assertTrue(!at300.applied.stopMovement, "at 300 ms still active");
        assertFloatEquals(0.40f, at300.applied.x, "at 300 ms x preserved");

        clock.addAndGet(1_000_000L); // 301 ms: expired
        TemiRobotAdapter.TickResult at301 = adapter.tick();
        assertTrue(at301.applied.stopMovement, "at 301 ms must stop");
        assertTrue(at301.state.deadmanExpired, "deadmanExpired=true");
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

    // 7. 3 MCAP topic contracts and JSON payloads
    private static void test7ThreeMcapTopicsAndPayloads() {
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

        Map<String, String> mcapFrameByTopic = new LinkedHashMap<>();
        mcapFrameByTopic.put(
                TemiRobotAdapter.TOPIC_CMD_REQUESTED,
                "{\"x\":0.20,\"y\":0.05,\"smart\":false,\"tilt_angle_deg\":5.0,\"seq\":9}");
        mcapFrameByTopic.put(TemiRobotAdapter.TOPIC_CMD_APPLIED, res.applied.toJson());
        mcapFrameByTopic.put(TemiRobotAdapter.TOPIC_TEMI_STATE, res.state.toJson());

        List<String> expectedTopics =
                Arrays.asList("/teleop/cmd_requested", "/teleop/cmd_applied", "/temi/state");
        for (String topic : expectedTopics) {
            assertTrue(mcapFrameByTopic.containsKey(topic), "missing MCAP topic " + topic);
            assertTrue(
                    mcapFrameByTopic.get(topic).startsWith("{")
                            && mcapFrameByTopic.get(topic).endsWith("}"),
                    "valid JSON payload on " + topic);
        }
        assertTrue(
                mcapFrameByTopic.get(TemiRobotAdapter.TOPIC_CMD_APPLIED).contains("\"smart\":true"),
                "applied payload enforces smart=true");
        assertTrue(
                mcapFrameByTopic.get(TemiRobotAdapter.TOPIC_TEMI_STATE).contains("\"battery_level\":88"),
                "state payload includes battery telemetry");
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

    public static void main(String[] args) {
        Runnable[] tests =
                new Runnable[] {
                    TemiPhase1BMergeGateTest::test1PairedTeleopHappyPath,
                    TemiPhase1BMergeGateTest::test2OpenLanAccessRejected,
                    TemiPhase1BMergeGateTest::test3PilotClampsAndNonFiniteSafeZero,
                    TemiPhase1BMergeGateTest::test4DeadmanWatchdog300ms,
                    TemiPhase1BMergeGateTest::test5SixLevelPrecedence,
                    TemiPhase1BMergeGateTest::test6RemoteEstopEngageClearRoundTrip,
                    TemiPhase1BMergeGateTest::test7ThreeMcapTopicsAndPayloads,
                    TemiPhase1BMergeGateTest::test8NonAllowlistedVerbsAndTopicsRefused,
                };
        for (int i = 0; i < tests.length; i++) {
            tests[i].run();
            System.out.println("PASS [" + (i + 1) + "/8]");
        }
        System.out.println("ALL 8 JVM MERGE-GATING TESTS PASSED");
    }
}
