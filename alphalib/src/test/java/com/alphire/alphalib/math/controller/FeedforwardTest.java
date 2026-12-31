package com.alphire.alphalib.math.controller;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class FeedforwardTest {

    private static final double EPS = 1e-9;

    @Test
    public void simpleFeedforwardComputesSignedStaticVelocityAndAcceleration() {
        Feedforward ff = Feedforward.simple(0.6, 0.002, 0.0005);

        assertEquals(0.0, ff.calculate(0.0), EPS);
        assertEquals(0.6 + 0.002 * 1000.0, ff.calculate(1000.0), EPS);
        assertEquals(-0.6 - 0.002 * 1000.0, ff.calculate(-1000.0), EPS);
        assertEquals(0.6 + 0.002 * 1000.0 + 0.0005 * 200.0, ff.calculate(1000.0, 200.0), EPS);
    }

    @Test
    public void elevatorFeedforwardIncludesConstantGravity() {
        Feedforward ff = Feedforward.elevator(0.4, 0.9, 0.05);

        // Zero velocity still holds gravity
        assertEquals(0.9, ff.calculate(0.0), EPS);
        // Upward motion adds kS + kG + kV * v
        assertEquals(0.4 + 0.9 + 0.5, ff.calculate(10.0), EPS);
        // Downward motion subtracts kS and kV * |v| while still compensating kG
        assertEquals(-0.4 + 0.9 - 0.5, ff.calculate(-10.0), EPS);
    }

    @Test
    public void armFeedforwardIncludesCosineGravityAndAngleOffset() {
        Feedforward ff = Feedforward.arm(0.3, 1.2, 0.5, 0.1);

        // Horizontal (0 rad) -> full kCos
        assertEquals(1.2, ff.calculate(0.0, 0.0, 0.0), EPS);
        // Vertical (pi/2) -> zero cosine gravity
        assertEquals(0.0, ff.calculate(Math.PI / 2.0, 0.0, 0.0), 1e-9);
        // Full moving arm
        double expected = 0.3 + 1.2 * Math.cos(Math.PI / 3.0) + 0.5 * 2.0 + 0.1 * 1.0;
        assertEquals(expected, ff.calculate(Math.PI / 3.0, 2.0, 1.0), 1e-9);

        // With angle offset of +pi/2, position 0 becomes vertical
        ff.setAngleOffsetRadians(Math.PI / 2.0);
        assertEquals(0.0, ff.calculateGravity(0.0), 1e-9);
        assertEquals(1.2, ff.calculateGravity(-Math.PI / 2.0), 1e-9);

        // Degree scaling: scale = pi / 180, offset = 0
        ff.setAngleOffsetRadians(0.0);
        ff.setAngleToRadiansScale(Math.PI / 180.0);
        assertEquals(Math.PI / 180.0, ff.getAngleToRadiansScale(), 1e-12);
        assertEquals(1.2, ff.calculateGravity(0.0), 1e-9);
        assertEquals(0.0, ff.calculateGravity(90.0), 1e-9);
        assertEquals(0.6, ff.calculateGravity(60.0), 1e-9);
    }

    @Test
    public void settersAndNonFiniteSafetyWorkCleanly() {
        Feedforward ff = Feedforward.simple(1.0, 2.0);
        ff.setKS(Double.NaN);
        assertEquals(0.0, ff.getKS(), EPS);
        ff.setKV(3.0);
        assertEquals(3.0, ff.getKV(), EPS);
        ff.setKA(4.0);
        assertEquals(4.0, ff.getKA(), EPS);
        ff.setKG(5.0);
        assertEquals(5.0, ff.getKG(), EPS);
        ff.setKCos(6.0);
        assertEquals(6.0, ff.getKCos(), EPS);

        assertEquals(0.0, ff.calculateStatic(Double.NaN), EPS);
        assertEquals(0.0, ff.calculateVelocity(Double.POSITIVE_INFINITY), EPS);
        assertEquals(0.0, ff.calculateAcceleration(Double.NEGATIVE_INFINITY), EPS);
        assertEquals(5.0, ff.calculateGravity(Double.NaN), EPS);
    }
}
