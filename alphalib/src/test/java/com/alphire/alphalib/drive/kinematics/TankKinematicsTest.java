package com.alphire.alphalib.drive.kinematics;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class TankKinematicsTest {

    private static final double EPS = 1e-9;

    @Test
    public void arcadeForwardAndTurnCcw() {
        TankKinematics.WheelSpeeds forward = TankKinematics.fromArcade(0.6, 0.0, 1.0);
        assertEquals(0.6, forward.left, EPS);
        assertEquals(0.6, forward.right, EPS);

        TankKinematics.WheelSpeeds turn = TankKinematics.fromArcade(0.0, 0.5, 1.0);
        assertEquals(-0.5, turn.left, EPS);
        assertEquals(0.5, turn.right, EPS);
    }

    @Test
    public void arcadeNormalizesAboveMaxSpeed() {
        TankKinematics.WheelSpeeds s = TankKinematics.fromArcade(1.0, 1.0, 0.8);
        assertEquals(0.0, s.left, EPS);
        assertEquals(0.8, s.right, EPS);
    }

    @Test
    public void tankDirectAndNormalized() {
        TankKinematics.WheelSpeeds s = TankKinematics.fromTank(0.4, -0.8, 1.0);
        assertEquals(0.4, s.left, EPS);
        assertEquals(-0.8, s.right, EPS);

        TankKinematics.WheelSpeeds capped = TankKinematics.fromTank(1.0, -0.5, 0.5);
        assertEquals(0.5, capped.left, EPS);
        assertEquals(-0.25, capped.right, EPS);
    }
}
