// SPDX-License-Identifier: AGPL-3.0-only
package com.cerulion.android.temi;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Deterministic JVM mock of {@link TemiRobotDriver} for testing the Temi V3
 * teleop adapter without proprietary Temi AARs or physical robot hardware.
 */
public final class MockTemiRobot implements TemiRobotDriver {
    public static final class SkidJoyCall {
        public final float x;
        public final float y;
        public final boolean smart;

        public SkidJoyCall(float x, float y, boolean smart) {
            this.x = x;
            this.y = y;
            this.smart = smart;
        }
    }

    public static final class TiltAngleCall {
        public final int degrees;
        public final float speed;

        public TiltAngleCall(int degrees, float speed) {
            this.degrees = degrees;
            this.speed = speed;
        }
    }

    private final List<SkidJoyCall> skidJoyCalls = new ArrayList<>();
    private final List<TiltAngleCall> tiltAngleCalls = new ArrayList<>();
    private int stopMovementCount;

    private int batteryLevel = 88;
    private boolean chargingOnDock;
    private boolean obstacleDetected;
    private boolean cliffDetected;
    private boolean localUserInteracting;
    private boolean physicalEstopEngaged;

    @Override
    public void skidJoy(float x, float y, boolean smart) {
        skidJoyCalls.add(new SkidJoyCall(x, y, smart));
    }

    @Override
    public void tiltAngle(int degrees, float speed) {
        tiltAngleCalls.add(new TiltAngleCall(degrees, speed));
    }

    @Override
    public void stopMovement() {
        stopMovementCount++;
    }

    @Override
    public int getBatteryLevel() {
        return batteryLevel;
    }

    @Override
    public boolean isChargingOnDock() {
        return chargingOnDock;
    }

    @Override
    public boolean isObstacleDetected() {
        return obstacleDetected;
    }

    @Override
    public boolean isCliffDetected() {
        return cliffDetected;
    }

    @Override
    public boolean isLocalUserInteracting() {
        return localUserInteracting;
    }

    @Override
    public boolean isPhysicalEstopEngaged() {
        return physicalEstopEngaged;
    }

    public void setBatteryLevel(int batteryLevel) {
        this.batteryLevel = batteryLevel;
    }

    public void setChargingOnDock(boolean chargingOnDock) {
        this.chargingOnDock = chargingOnDock;
    }

    public void setObstacleDetected(boolean obstacleDetected) {
        this.obstacleDetected = obstacleDetected;
    }

    public void setCliffDetected(boolean cliffDetected) {
        this.cliffDetected = cliffDetected;
    }

    public void setLocalUserInteracting(boolean localUserInteracting) {
        this.localUserInteracting = localUserInteracting;
    }

    public void setPhysicalEstopEngaged(boolean physicalEstopEngaged) {
        this.physicalEstopEngaged = physicalEstopEngaged;
    }

    public List<SkidJoyCall> getSkidJoyCalls() {
        return Collections.unmodifiableList(skidJoyCalls);
    }

    public List<TiltAngleCall> getTiltAngleCalls() {
        return Collections.unmodifiableList(tiltAngleCalls);
    }

    public SkidJoyCall lastSkidJoy() {
        if (skidJoyCalls.isEmpty()) {
            return null;
        }
        return skidJoyCalls.get(skidJoyCalls.size() - 1);
    }

    public TiltAngleCall lastTiltAngle() {
        if (tiltAngleCalls.isEmpty()) {
            return null;
        }
        return tiltAngleCalls.get(tiltAngleCalls.size() - 1);
    }

    public int getStopMovementCount() {
        return stopMovementCount;
    }
}
