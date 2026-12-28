package com.alphire.alphalib.math.filter;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class HighPassFilterTest {

    private static final double EPS = 1e-9;

    @Test
    public void stepResponseDecaysExponentially() {
        HighPassFilter filter = new HighPassFilter(0.5);

        assertEquals(0.5, filter.estimate(1.0), EPS);
        assertEquals(0.25, filter.estimate(1.0), EPS);
        assertEquals(0.125, filter.estimate(1.0), EPS);
        assertEquals(0.0625, filter.estimate(1.0), EPS);
    }

    @Test
    public void constantInputDecaysToZero() {
        HighPassFilter filter = new HighPassFilter(0.8);
        double estimate = 0.0;
        for (int i = 0; i < 100; i++) {
            estimate = filter.estimate(10.0);
        }
        assertEquals(0.0, estimate, 1e-6);
    }

    @Test
    public void zeroAlphaAlwaysOutputsZero() {
        HighPassFilter filter = new HighPassFilter(0.0);

        assertEquals(0.0, filter.estimate(5.0), EPS);
        assertEquals(0.0, filter.estimate(-3.0), EPS);
        assertEquals(0.0, filter.estimate(100.0), EPS);
    }

    @Test
    public void unitAlphaPassesChangeFromInitialZero() {
        HighPassFilter filter = new HighPassFilter(1.0);

        assertEquals(4.0, filter.estimate(4.0), EPS);
        assertEquals(-2.0, filter.estimate(-2.0), EPS);
        assertEquals(-2.0, filter.estimate(-2.0), EPS);
    }

    @Test
    public void respondsToPositiveAndNegativeJumps() {
        HighPassFilter filter = new HighPassFilter(0.5);

        assertEquals(1.0, filter.estimate(2.0), EPS);
        assertEquals(0.5, filter.estimate(2.0), EPS);
        // Step down by 4.0: 0.5 * (0.5 + (-2.0 - 2.0)) = -1.75
        assertEquals(-1.75, filter.estimate(-2.0), EPS);
    }

    @Test
    public void clampsOutOfRangeAlpha() {
        HighPassFilter negativeAlpha = new HighPassFilter(-0.5);
        assertEquals(0.0, negativeAlpha.estimate(4.0), EPS);

        HighPassFilter highAlpha = new HighPassFilter(1.5);
        assertEquals(4.0, highAlpha.estimate(4.0), EPS);
        assertEquals(4.0, highAlpha.estimate(4.0), EPS);
    }

    @Test
    public void nonFiniteAlphaFallsBackToZeroOutput() {
        assertEquals(0.0, new HighPassFilter(Double.NaN).estimate(7.5), EPS);
        assertEquals(0.0, new HighPassFilter(Double.POSITIVE_INFINITY).estimate(7.5), EPS);
        assertEquals(0.0, new HighPassFilter(Double.NEGATIVE_INFINITY).estimate(7.5), EPS);
    }

    @Test
    public void nonFiniteMeasurementsHoldStateAndRecover() {
        HighPassFilter filter = new HighPassFilter(0.5);

        assertEquals(1.0, filter.estimate(2.0), EPS);
        assertEquals(1.0, filter.estimate(Double.NaN), EPS);
        assertEquals(1.0, filter.estimate(Double.POSITIVE_INFINITY), EPS);
        assertEquals(1.0, filter.estimate(Double.NEGATIVE_INFINITY), EPS);
        assertEquals(1.0, filter.estimateSafe(Double.NaN), EPS);
        // Recovers from last valid estimate (1.0) and last valid measurement (2.0)
        assertEquals(0.5, filter.estimate(2.0), EPS);
    }

    @Test
    public void handlesOverflowingDeltaWithoutPoisoningState() {
        HighPassFilter filter = new HighPassFilter(0.5);

        assertEquals(-Double.MAX_VALUE * 0.5, filter.estimate(-Double.MAX_VALUE), EPS);
        // Delta Double.MAX_VALUE - (-Double.MAX_VALUE) overflows to +Infinity
        assertEquals(-Double.MAX_VALUE * 0.5, filter.estimate(Double.MAX_VALUE), EPS);
    }

    @Test
    public void recoversFromCorruptedInternalState() {
        HighPassFilter filter = new HighPassFilter(0.5);
        filter.alpha = Double.NaN;
        filter.lastEstimate = Double.NaN;
        filter.lastMeasurement = Double.NEGATIVE_INFINITY;

        assertEquals(0.0, filter.estimate(5.0), EPS);
    }
}
