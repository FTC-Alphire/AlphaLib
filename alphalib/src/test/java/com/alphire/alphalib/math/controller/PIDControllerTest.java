package com.alphire.alphalib.math.controller;

import org.junit.Test;

import java.util.concurrent.atomic.AtomicLong;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class PIDControllerTest {

    private static final double EPS = 1e-9;

    @Test
    public void computesPIDWithExplicitDtAndAntiWindup() {
        PIDController pid = new PIDController(2.0, 1.0, 0.5);
        pid.setIZone(5.0);
        pid.setMaxIntegralOutput(1.5);

        // First call: error = 10 > iZone (5), no previous sample -> D = 0, I = 0
        assertEquals(20.0, pid.calculate(0.0, 10.0, 0.1), EPS);
        assertEquals(0.0, pid.getLastI(), EPS);
        assertEquals(0.0, pid.getLastD(), EPS);

        // Error = 4 (within iZone), dt = 0.5 -> P = 8, I = 1 * 4 * 0.5 = 2 clamped to 1.5
        // dError = (4 - 10) / 0.5 = -12 -> D = 0.5 * (-12) = -6
        assertEquals(8.0 + 1.5 - 6.0, pid.calculate(6.0, 10.0, 0.5), EPS);
        assertEquals(1.5, pid.getLastI(), EPS);
        assertEquals(-6.0, pid.getLastD(), EPS);

        // Leaving iZone resets accumulated integral immediately
        assertEquals(12.0 + 0.0 + 0.5 * ((6.0 - 4.0) / 0.1), pid.calculate(4.0, 10.0, 0.1), EPS);
        assertEquals(0.0, pid.getLastI(), EPS);
    }

    @Test
    public void derivativeOnMeasurementAvoidsSetpointKick() {
        PIDController onError = new PIDController(0.0, 0.0, 1.0);
        PIDController onMeas = new PIDController(0.0, 0.0, 1.0);
        onMeas.setDerivativeOnMeasurement(true);

        onError.calculate(5.0, 10.0, 0.1);
        onMeas.calculate(5.0, 10.0, 0.1);

        // Sudden setpoint jump from 10 to 20 while measurement stays at 5
        assertEquals(100.0, onError.calculate(5.0, 20.0, 0.1), EPS);
        assertEquals(0.0, onMeas.calculate(5.0, 20.0, 0.1), EPS);

        // Measurement moves from 5 to 7 -> -dMeas/dt = -(2)/0.1 = -20
        assertEquals(-20.0, onMeas.calculate(7.0, 20.0, 0.1), EPS);
    }

    @Test
    public void derivativeLowPassFilterSmoothsDerivative() {
        PIDController pid = new PIDController(0.0, 0.0, 1.0);
        pid.setDerivativeFilterAlpha(0.5);

        pid.calculate(0.0, 10.0, 0.1);
        // First valid derivative seeds filter to -10.0
        assertEquals(-10.0, pid.calculate(1.0, 10.0, 0.1), EPS);
        // Next raw derivative is -30.0 -> filtered = 0.5 * (-10) + 0.5 * (-30) = -20.0
        assertEquals(-20.0, pid.calculate(4.0, 10.0, 0.1), EPS);
    }

    @Test
    public void continuousInputWrapsErrorAndDerivative() {
        PIDController pid = new PIDController(1.0, 0.0, 0.1);
        pid.enableContinuousInput(-Math.PI, Math.PI);

        // From +3.0 to -3.0: shortest error = +0.283185...
        double expectedErr = Controller.wrapError(-6.0, -Math.PI, Math.PI);
        assertEquals(expectedErr, pid.calculate(3.0, -3.0, 0.1), EPS);

        // Measurement moves across boundary to -3.1 -> tiny negative error change
        double out = pid.calculate(-3.1, -3.0, 0.1);
        assertEquals(0.1, pid.getLastError(), 1e-6);
        assertTrue(Math.abs(out) < 1.0);
    }

    @Test
    public void outputRangeClampsAndToleranceTracksAtSetpoint() {
        PIDController pid = new PIDController(2.0, 0.0, 0.0);
        pid.setOutputRange(-1.0, 1.0);
        pid.setTolerance(0.5);

        assertFalse(pid.atSetpoint());
        assertEquals(1.0, pid.calculate(0.0, 10.0, 0.02), EPS);
        assertFalse(pid.atSetpoint());
        assertEquals(-1.0, pid.calculate(10.0, 0.0, 0.02), EPS);
        assertEquals(0.8, pid.calculate(9.6, 10.0, 0.02), EPS);
        assertTrue(pid.atSetpoint());
    }

    @Test
    public void clockBasedCalculateGuardsAgainstStalls() {
        AtomicLong clockNs = new AtomicLong(1_000_000_000L);
        PIDController pid = new PIDController(1.0, 2.0, 0.5, clockNs::get);

        // First call: dt = 0
        assertEquals(5.0, pid.calculate(5.0, 10.0), EPS);
        assertEquals(0.0, pid.getLastI(), EPS);

        // Normal 20 ms step
        clockNs.addAndGet(20_000_000L);
        pid.calculate(6.0, 10.0);
        assertEquals(2.0 * 4.0 * 0.02, pid.getLastI(), 1e-9);
        assertEquals(0.5 * (-1.0 / 0.02), pid.getLastD(), 1e-9);

        // Stall of 600 ms (>= 0.5s): I holds previous value, D skipped (0.0)
        double prevI = pid.getLastI();
        clockNs.addAndGet(600_000_000L);
        pid.calculate(8.0, 10.0);
        assertEquals(prevI, pid.getLastI(), EPS);
        assertEquals(0.0, pid.getLastD(), EPS);

        pid.reset();
        assertEquals(0.0, pid.getLastOutput(), EPS);
        assertFalse(pid.atSetpoint());
    }

    @Test
    public void nonFiniteInputsReturnZeroAndDoNotCorruptState() {
        PIDController pid = new PIDController(1.0, 1.0, 0.0);
        pid.calculate(0.0, 2.0, 0.5);
        assertEquals(1.0, pid.getLastI(), EPS);

        assertEquals(0.0, pid.calculate(Double.NaN, 2.0, 0.5), EPS);
        assertEquals(0.0, pid.calculate(0.0, Double.POSITIVE_INFINITY, 0.5), EPS);
        assertEquals(1.0, pid.getLastI(), EPS);
    }
}
