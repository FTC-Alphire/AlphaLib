package com.alphire.alphalib.math.filter;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class LowPassFilterTest {

    private static final double EPS = 1e-9;

    @Test
    public void stepResponseMatchesExponentialAverage() {
        LowPassFilter filter = new LowPassFilter(0.5);

        assertEquals(0.5, filter.estimate(1.0), EPS);
        assertEquals(0.75, filter.estimate(1.0), EPS);
        assertEquals(0.875, filter.estimate(1.0), EPS);
        assertEquals(0.9375, filter.estimate(1.0), EPS);
    }

    @Test
    public void convergesToConstantInput() {
        LowPassFilter filter = new LowPassFilter(0.8);
        double estimate = 0.0;
        for (int i = 0; i < 100; i++) {
            estimate = filter.estimate(10.0);
        }
        assertEquals(10.0, estimate, 1e-6);
    }

    @Test
    public void zeroAlphaPassesThroughMeasurements() {
        LowPassFilter filter = new LowPassFilter(0.0);

        assertEquals(3.5, filter.estimate(3.5), EPS);
        assertEquals(-2.0, filter.estimate(-2.0), EPS);
        assertEquals(0.0, filter.estimate(0.0), EPS);
    }

    @Test
    public void unitAlphaHoldsInitialEstimate() {
        LowPassFilter filter = new LowPassFilter(1.0);

        assertEquals(0.0, filter.estimate(5.0), EPS);
        assertEquals(0.0, filter.estimate(-10.0), EPS);
    }

    @Test
    public void attenuatesAlternatingSignal() {
        LowPassFilter filter = new LowPassFilter(0.9);
        double maxAbs = 0.0;
        for (int i = 0; i < 20; i++) {
            double measurement = (i % 2 == 0) ? 1.0 : -1.0;
            maxAbs = Math.max(maxAbs, Math.abs(filter.estimate(measurement)));
        }
        assertTrue("Expected alternating signal to be attenuated, got peak " + maxAbs, maxAbs < 0.2);
    }

    @Test
    public void clampsOutOfRangeAlpha() {
        LowPassFilter negativeAlpha = new LowPassFilter(-0.5);
        assertEquals(4.0, negativeAlpha.estimate(4.0), EPS);

        LowPassFilter highAlpha = new LowPassFilter(1.5);
        assertEquals(0.0, highAlpha.estimate(4.0), EPS);
    }

    @Test
    public void nonFiniteAlphaFallsBackToPassThrough() {
        assertEquals(7.5, new LowPassFilter(Double.NaN).estimate(7.5), EPS);
        assertEquals(7.5, new LowPassFilter(Double.POSITIVE_INFINITY).estimate(7.5), EPS);
        assertEquals(7.5, new LowPassFilter(Double.NEGATIVE_INFINITY).estimate(7.5), EPS);
    }

    @Test
    public void nonFiniteMeasurementsHoldLastEstimateAndRecover() {
        LowPassFilter filter = new LowPassFilter(0.5);

        assertEquals(2.0, filter.estimate(4.0), EPS);
        assertEquals(2.0, filter.estimate(Double.NaN), EPS);
        assertEquals(2.0, filter.estimate(Double.POSITIVE_INFINITY), EPS);
        assertEquals(2.0, filter.estimate(Double.NEGATIVE_INFINITY), EPS);
        assertEquals(2.0, filter.estimateSafe(Double.NaN), EPS);
        assertEquals(3.0, filter.estimate(4.0), EPS);
    }

    @Test
    public void recoversFromCorruptedInternalState() {
        LowPassFilter filter = new LowPassFilter(0.5);
        filter.alpha = Double.NaN;
        filter.lastEstimate = Double.POSITIVE_INFINITY;

        assertEquals(5.0, filter.estimate(5.0), EPS);
    }

    @Test
    public void supportsAlphaGetterSetterAndResetHelpers() {
        LowPassFilter filter = new LowPassFilter(0.5);
        assertEquals(0.5, filter.getAlpha(), EPS);
        assertEquals(0.0, filter.getLastEstimate(), EPS);

        assertEquals(5.0, filter.estimate(10.0), EPS);
        assertEquals(5.0, filter.getLastEstimate(), EPS);

        filter.reset();
        assertEquals(0.0, filter.getLastEstimate(), EPS);

        filter.reset(12.0);
        assertEquals(12.0, filter.getLastEstimate(), EPS);
        assertEquals(10.0, filter.estimate(8.0), EPS);

        filter.reset(Double.NaN);
        assertEquals(0.0, filter.getLastEstimate(), EPS);

        filter.setAlpha(2.0);
        assertEquals(1.0, filter.getAlpha(), EPS);
        filter.setAlpha(Double.NEGATIVE_INFINITY);
        assertEquals(0.0, filter.getAlpha(), EPS);
    }
}
