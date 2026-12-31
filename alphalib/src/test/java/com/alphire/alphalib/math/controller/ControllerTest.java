package com.alphire.alphalib.math.controller;

import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.Assert.assertEquals;

public class ControllerTest {

    private static final double EPS = 1e-9;

    @Test
    public void calculateSafeSkipsNonFiniteInputsWithoutCallingCalculate() {
        AtomicInteger calls = new AtomicInteger();
        Controller controller = (measurement, setpoint) -> {
            calls.incrementAndGet();
            return setpoint - measurement;
        };

        assertEquals(0.0, controller.calculateSafe(Double.NaN, 10.0), EPS);
        assertEquals(0.0, controller.calculateSafe(5.0, Double.NaN), EPS);
        assertEquals(0.0, controller.calculateSafe(Double.POSITIVE_INFINITY, 10.0), EPS);
        assertEquals(0.0, controller.calculateSafe(5.0, Double.NEGATIVE_INFINITY), EPS);
        assertEquals(0, calls.get());

        assertEquals(5.0, controller.calculateSafe(5.0, 10.0), EPS);
        assertEquals(1, calls.get());
    }

    @Test
    public void calculateSafeFallsBackWhenImplementationReturnsNonFinite() {
        Controller nanController = (measurement, setpoint) -> Double.NaN;
        Controller infController = (measurement, setpoint) -> Double.POSITIVE_INFINITY;

        assertEquals(0.0, nanController.calculateSafe(1.0, 2.0), EPS);
        assertEquals(0.0, infController.calculateSafe(1.0, 2.0), EPS);
    }

    @Test
    public void sanitizeFiniteReturnsFallbackOrZero() {
        assertEquals(3.5, Controller.sanitizeFinite(3.5, -1.0), EPS);
        assertEquals(-1.0, Controller.sanitizeFinite(Double.NaN, -1.0), EPS);
        assertEquals(-1.0, Controller.sanitizeFinite(Double.POSITIVE_INFINITY, -1.0), EPS);
        assertEquals(0.0, Controller.sanitizeFinite(Double.NaN, Double.POSITIVE_INFINITY), EPS);
    }

    @Test
    public void wrapErrorFindsShortestSignedPath() {
        assertEquals(0.0, Controller.wrapError(0.0, -Math.PI, Math.PI), EPS);
        assertEquals(-Math.PI, Controller.wrapError(Math.PI, -Math.PI, Math.PI), EPS);
        assertEquals(-Math.PI, Controller.wrapError(-Math.PI, -Math.PI, Math.PI), EPS);
        assertEquals(-0.5 * Math.PI, Controller.wrapError(1.5 * Math.PI, -Math.PI, Math.PI), EPS);
        assertEquals(0.5 * Math.PI, Controller.wrapError(-1.5 * Math.PI, -Math.PI, Math.PI), EPS);
        assertEquals(0.2, Controller.wrapError(-359.8, 0.0, 360.0), 1e-6);
        assertEquals(-20.0, Controller.wrapError(700.0, -180.0, 180.0), 1e-6);

        assertEquals(0.0, Controller.wrapError(Double.NaN, -Math.PI, Math.PI), EPS);
        assertEquals(42.0, Controller.wrapError(42.0, 10.0, 10.0), EPS);
        assertEquals(42.0, Controller.wrapError(42.0, 10.0, 5.0), EPS);
    }
}
