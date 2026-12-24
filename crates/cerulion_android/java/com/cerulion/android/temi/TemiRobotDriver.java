// SPDX-License-Identifier: AGPL-3.0-only
package com.cerulion.android.temi;

/**
 * Hardware abstraction matching the Temi V3 Android SDK surface needed for
 * teleoperation and safety telemetry, allowing deterministic JVM testing
 * without proprietary Temi AARs.
 */
public interface TemiRobotDriver {
    /**
     * Command differential drive velocity.
     *
     * @param x linear velocity in [-0.35, 0.50] after safety gate clamping
     * @param y angular velocity in [-0.50, 0.50] after safety gate clamping
     * @param smart obstacle avoidance flag (always enforced true by the safety gate)
     */
    void skidJoy(float x, float y, boolean smart);

    /**
     * Command head tilt angle.
     *
     * @param degrees target tilt angle in [-25, 50] after safety gate clamping
     * @param speed tilt speed in [0.0, 1.0]
     */
    void tiltAngle(int degrees, float speed);

    /** Immediately halt base motion. */
    void stopMovement();

    /** Battery percentage in [0, 100]. */
    int getBatteryLevel();

    /** True when the robot is docked / charging. */
    boolean isChargingOnDock();

    /** True when an obstacle interlock is active. */
    boolean isObstacleDetected();

    /** True when a cliff interlock is active. */
    boolean isCliffDetected();

    /** True when a local user is interacting via touch, screen, voice, or physical push. */
    boolean isLocalUserInteracting();

    /** True when the physical / hardware E-stop is engaged. */
    boolean isPhysicalEstopEngaged();
}
