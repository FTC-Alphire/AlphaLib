package com.alphire.alphalib.drive.kinematics;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class MecanumKinematicsTest {

    private static final double EPS = 1e-9;

    @Test
    public void pureForwardDrivesAllWheelsForward() {
        MecanumKinematics.WheelSpeeds s = MecanumKinematics.calculate(0.8, 0.0, 0.0, 1.0);
        assertEquals(0.8, s.fl, EPS);
        assertEquals(0.8, s.fr, EPS);
        assertEquals(0.8, s.bl, EPS);
        assertEquals(0.8, s.br, EPS);
    }

    @Test
    public void pureStrafeLeftMatchesStandardConvention() {
        MecanumKinematics.WheelSpeeds s = MecanumKinematics.calculate(0.0, 1.0, 0.0, 1.0);
        assertEquals(-1.0, s.fl, EPS);
        assertEquals(1.0, s.fr, EPS);
        assertEquals(1.0, s.bl, EPS);
        assertEquals(-1.0, s.br, EPS);
    }

    @Test
    public void pureTurnCcwMatchesStandardConvention() {
        MecanumKinematics.WheelSpeeds s = MecanumKinematics.calculate(0.0, 0.0, 1.0, 1.0);
        assertEquals(-1.0, s.fl, EPS);
        assertEquals(1.0, s.fr, EPS);
        assertEquals(-1.0, s.bl, EPS);
        assertEquals(1.0, s.br, EPS);
    }

    @Test
    public void combinedMotionNormalizesProportionally() {
        MecanumKinematics.WheelSpeeds s = MecanumKinematics.calculate(1.0, 1.0, 1.0, 0.8);
        // raw: fl = -1, fr = 3, bl = 1, br = 1 -> peak = 3, scaled to 0.8
        assertEquals(-0.8 / 3.0, s.fl, EPS);
        assertEquals(0.8, s.fr, EPS);
        assertEquals(0.8 / 3.0, s.bl, EPS);
        assertEquals(0.8 / 3.0, s.br, EPS);
    }

    @Test
    public void strafeMultiplierScalesVyBeforeNormalization() {
        MecanumKinematics.WheelSpeeds s = MecanumKinematics.calculate(0.0, 0.4, 0.0, 1.5, 1.0);
        assertEquals(-0.6, s.fl, EPS);
        assertEquals(0.6, s.fr, EPS);
        assertEquals(0.6, s.bl, EPS);
        assertEquals(-0.6, s.br, EPS);
    }
}
