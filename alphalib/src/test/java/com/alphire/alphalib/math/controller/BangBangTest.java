package com.alphire.alphalib.math.controller;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class BangBangTest {

    private static final double EPS = 1e-9;

    @Test
    public void unidirectionalModeAppliesToleranceAndHysteresis() {
        BangBang bb = BangBang.unidirectional(1.0, 0.2, 80.0, 10.0);

        // Above enter threshold -> HIGH
        assertEquals(1.0, bb.calculate(0.0, 100.0), EPS);
        assertEquals(BangBang.State.HIGH, bb.getState());
        assertTrue(bb.isHigh());
        assertTrue(bb.isActive());

        // Inside hysteresis hold band (error = 75, between 70 and 80) -> stays HIGH
        assertEquals(1.0, bb.calculate(25.0, 100.0), EPS);
        assertEquals(BangBang.State.HIGH, bb.getState());

        // At exit threshold (error = 70) -> transitions to NEUTRAL (lowOutput)
        assertEquals(0.2, bb.calculate(30.0, 100.0), EPS);
        assertEquals(BangBang.State.NEUTRAL, bb.getState());
        assertTrue(bb.atSetpoint());
        assertFalse(bb.isActive());

        // Entering back into 75 while NEUTRAL stays NEUTRAL until > 80
        assertEquals(0.2, bb.calculate(25.0, 100.0), EPS);
        assertEquals(BangBang.State.NEUTRAL, bb.getState());

        // Exceeds enter threshold again -> HIGH
        assertEquals(1.0, bb.calculate(19.0, 100.0), EPS);
        assertEquals(BangBang.State.HIGH, bb.getState());
    }

    @Test
    public void symmetricBidirectionalModeUsesSameThresholdAndHysteresis() {
        BangBang bb = BangBang.bidirectional(1.0, -1.0, 50.0, 10.0);

        // Positive high error
        assertEquals(1.0, bb.calculate(0.0, 60.0), EPS);
        assertEquals(BangBang.State.HIGH, bb.getState());

        // Exit positive at error = 40
        assertEquals(0.0, bb.calculate(60.0, 100.0), EPS);
        assertEquals(BangBang.State.NEUTRAL, bb.getState());

        // Negative high error
        assertEquals(-1.0, bb.calculate(160.0, 100.0), EPS);
        assertEquals(BangBang.State.LOW, bb.getState());

        // Hysteresis hold at error = -45
        assertEquals(-1.0, bb.calculate(145.0, 100.0), EPS);
        assertEquals(BangBang.State.LOW, bb.getState());

        // Exit negative at error = -40
        assertEquals(0.0, bb.calculate(140.0, 100.0), EPS);
        assertEquals(BangBang.State.NEUTRAL, bb.getState());
    }

    @Test
    public void asymmetricCoastBandSeparatesOvershootFromReverseBraking() {
        BangBang bb = BangBang.bidirectionalWithCoast(1.0, -1.0, 0.0, 80.0, 250.0, 5.0);

        // Spin-up: error = +100
        assertEquals(1.0, bb.calculate(0.0, 100.0), EPS);
        assertEquals(BangBang.State.HIGH, bb.getState());

        // In-range: error = +70 (<= 75 exit)
        assertEquals(0.0, bb.calculate(30.0, 100.0), EPS);
        assertEquals(BangBang.State.NEUTRAL, bb.getState());

        // Moderate overshoot: error = -120 -> COAST
        assertEquals(0.0, bb.calculate(220.0, 100.0), EPS);
        assertEquals(BangBang.State.COAST, bb.getState());
        assertTrue(bb.isCoast());
        assertFalse(bb.isActive());

        // Coast hysteresis hold: error = -78 (between -80 and -75) -> stays COAST
        assertEquals(0.0, bb.calculate(178.0, 100.0), EPS);
        assertEquals(BangBang.State.COAST, bb.getState());

        // Coast exit: error = -75 -> NEUTRAL
        assertEquals(0.0, bb.calculate(175.0, 100.0), EPS);
        assertEquals(BangBang.State.NEUTRAL, bb.getState());

        // Large overshoot: error = -300 -> LOW
        assertEquals(-1.0, bb.calculate(400.0, 100.0), EPS);
        assertEquals(BangBang.State.LOW, bb.getState());

        // Decel hysteresis hold: error = -248 (< -245) -> stays LOW
        assertEquals(-1.0, bb.calculate(348.0, 100.0), EPS);
        assertEquals(BangBang.State.LOW, bb.getState());

        // Decel exit into coast band: error = -240 -> COAST
        assertEquals(0.0, bb.calculate(340.0, 100.0), EPS);
        assertEquals(BangBang.State.COAST, bb.getState());
    }

    @Test
    public void infiniteDecelThresholdDisablesReverseBraking() {
        BangBang bb = BangBang.bidirectionalWithCoast(
                1.0, -1.0, 0.0, 80.0, Double.POSITIVE_INFINITY, 5.0);

        assertEquals(0.0, bb.calculate(10000.0, 100.0), EPS);
        assertEquals(BangBang.State.COAST, bb.getState());
    }

    @Test
    public void continuousInputWrapsErrorAcrossBoundary() {
        BangBang bb = BangBang.bidirectional(1.0, -1.0, 0.2, 0.0);
        bb.enableContinuousInput(-Math.PI, Math.PI);

        // From +3.0 to -3.0 is +0.283 rad (CCW shortest path), so HIGH (+1.0)
        assertEquals(1.0, bb.calculate(3.0, -3.0), EPS);
        assertEquals(BangBang.State.HIGH, bb.getState());

        // From -3.0 to +3.0 is -0.283 rad (CW shortest path), so LOW (-1.0)
        assertEquals(-1.0, bb.calculate(-3.0, 3.0), EPS);
        assertEquals(BangBang.State.LOW, bb.getState());

        bb.disableContinuousInput();
        assertFalse(bb.isContinuousInputEnabled());
        assertEquals(-1.0, bb.calculate(3.0, -3.0), EPS);
    }

    @Test
    public void nonFiniteInputsDoNotCorruptStateAndResetClears() {
        BangBang bb = BangBang.bidirectional(1.0, -1.0, 10.0, 0.0);
        assertEquals(1.0, bb.calculate(0.0, 20.0), EPS);
        assertEquals(BangBang.State.HIGH, bb.getState());

        assertEquals(0.0, bb.calculate(Double.NaN, 20.0), EPS);
        assertEquals(0.0, bb.calculate(0.0, Double.POSITIVE_INFINITY), EPS);
        assertEquals(BangBang.State.HIGH, bb.getState());

        bb.reset();
        assertEquals(BangBang.State.NEUTRAL, bb.getState());
        assertEquals(0.0, bb.getLastError(), EPS);
        assertEquals(0.0, bb.getLastOutput(), EPS);
    }
}
