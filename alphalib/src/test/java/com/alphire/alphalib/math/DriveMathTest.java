package com.alphire.alphalib.math;

import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

public class DriveMathTest {

    private static final double EPS = 1e-9;

    @Test
    public void clampRespectsBounds() {
        assertEquals(0.5, DriveMath.clamp(0.5, 0.0, 1.0), EPS);
        assertEquals(0.0, DriveMath.clamp(-0.2, 0.0, 1.0), EPS);
        assertEquals(1.0, DriveMath.clamp(1.7, 0.0, 1.0), EPS);
    }

    @Test(expected = IllegalArgumentException.class)
    public void clampRejectsInvertedBounds() {
        DriveMath.clamp(0.5, 1.0, 0.0);
    }

    @Test
    public void applyDeadbandScalesAndPreservesSign() {
        assertEquals(0.0, DriveMath.applyDeadband(0.05, 0.1), EPS);
        assertEquals(0.0, DriveMath.applyDeadband(-0.09, 0.1), EPS);
        assertEquals(1.0, DriveMath.applyDeadband(1.0, 0.1), EPS);
        assertEquals(-1.0, DriveMath.applyDeadband(-1.0, 0.1), EPS);
        assertEquals(0.5, DriveMath.applyDeadband(0.55, 0.1), EPS);
        assertEquals(-0.5, DriveMath.applyDeadband(-0.55, 0.1), EPS);
    }

    @Test
    public void applyDeadbandHandlesBoundaryThresholds() {
        assertEquals(0.4, DriveMath.applyDeadband(0.4, 0.0), EPS);
        assertEquals(0.0, DriveMath.applyDeadband(1.0, 1.0), EPS);
        assertEquals(0.0, DriveMath.applyDeadband(-0.5, 1.2), EPS);
    }

    @Test
    public void applyDeadbandAndCurveAppliesExponent() {
        assertEquals(0.0, DriveMath.applyDeadbandAndCurve(0.05, 0.1, 2.0), EPS);
        assertEquals(0.25, DriveMath.applyDeadbandAndCurve(0.55, 0.1, 2.0), EPS);
        assertEquals(-0.25, DriveMath.applyDeadbandAndCurve(-0.55, 0.1, 2.0), EPS);
        assertEquals(0.25, DriveMath.applyDeadbandAndCurve(0.5, 0.0, 2.0), EPS);
        assertEquals(0.0, DriveMath.applyDeadbandAndCurve(0.8, 1.0, 2.0), EPS);
    }

    @Test
    public void normalizeScalesOnlyWhenPeakExceedsMaxSpeed() {
        double[] unchanged = {0.4, -0.6, 0.2};
        DriveMath.normalize(unchanged, 1.0);
        assertArrayEquals(new double[]{0.4, -0.6, 0.2}, unchanged, EPS);

        double[] scaled = {2.0, -1.0, 0.5};
        DriveMath.normalize(scaled, 1.0);
        assertArrayEquals(new double[]{1.0, -0.5, 0.25}, scaled, EPS);

        double[] capped = {1.0, -0.5, 0.0};
        DriveMath.normalize(capped, 0.5);
        assertArrayEquals(new double[]{0.5, -0.25, 0.0}, capped, EPS);

        double[] zeroed = {0.8, -0.3};
        DriveMath.normalize(zeroed, 0.0);
        assertArrayEquals(new double[]{0.0, 0.0}, zeroed, EPS);
    }

    @Test
    public void fieldToRobotRotatesByHeadingCcw() {
        // Heading 0: robot frame matches field frame
        assertArrayEquals(new double[]{1.0, 0.0}, DriveMath.fieldToRobot(1.0, 0.0, 0.0), EPS);
        // Robot facing +90 deg CCW (field left): field forward (+vx) is robot right (-vy)
        assertArrayEquals(new double[]{0.0, -1.0}, DriveMath.fieldToRobot(1.0, 0.0, Math.PI / 2.0), EPS);
        // Robot facing +90 deg CCW: field left (+vy) is robot forward (+vx)
        assertArrayEquals(new double[]{1.0, 0.0}, DriveMath.fieldToRobot(0.0, 1.0, Math.PI / 2.0), EPS);
        // Robot facing 180 deg: both axes inverted
        assertArrayEquals(new double[]{-1.0, -0.5}, DriveMath.fieldToRobot(1.0, 0.5, Math.PI), EPS);
    }
}
