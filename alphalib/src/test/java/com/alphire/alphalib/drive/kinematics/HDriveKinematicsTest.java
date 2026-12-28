package com.alphire.alphalib.drive.kinematics;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class HDriveKinematicsTest {

    private static final double EPS = 1e-9;

    @Test
    public void pureForwardDrivesLeftAndRightOnly() {
        HDriveKinematics.WheelSpeeds s = HDriveKinematics.calculate(0.7, 0.0, 0.0, 1.0);
        assertEquals(0.7, s.left, EPS);
        assertEquals(0.7, s.right, EPS);
        assertEquals(0.0, s.strafe, EPS);
    }

    @Test
    public void pureStrafeDrivesCenterPodOnly() {
        HDriveKinematics.WheelSpeeds s = HDriveKinematics.calculate(0.0, 0.6, 0.0, 1.0);
        assertEquals(0.0, s.left, EPS);
        assertEquals(0.0, s.right, EPS);
        assertEquals(0.6, s.strafe, EPS);
    }

    @Test
    public void pureTurnCcwTurnsLeftBackwardRightForward() {
        HDriveKinematics.WheelSpeeds s = HDriveKinematics.calculate(0.0, 0.0, 0.5, 1.0);
        assertEquals(-0.5, s.left, EPS);
        assertEquals(0.5, s.right, EPS);
        assertEquals(0.0, s.strafe, EPS);
    }

    @Test
    public void combinedMotionNormalizesAllThreeAxes() {
        HDriveKinematics.WheelSpeeds s = HDriveKinematics.calculate(1.0, 1.0, 1.0, 0.8);
        // raw: left = 0, right = 2, strafe = 1 -> peak = 2, scaled to 0.8
        assertEquals(0.0, s.left, EPS);
        assertEquals(0.8, s.right, EPS);
        assertEquals(0.4, s.strafe, EPS);
    }

    @Test
    public void strafeMultiplierAffectsStrafeAndNormalization() {
        HDriveKinematics.WheelSpeeds s = HDriveKinematics.calculate(0.5, 1.0, 0.0, 2.0, 1.0);
        // raw: left = 0.5, right = 0.5, strafe = 2.0 -> peak = 2.0, scaled to 1.0
        assertEquals(0.25, s.left, EPS);
        assertEquals(0.25, s.right, EPS);
        assertEquals(1.0, s.strafe, EPS);
    }
}
