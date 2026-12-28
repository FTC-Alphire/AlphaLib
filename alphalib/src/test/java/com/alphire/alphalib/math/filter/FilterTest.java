package com.alphire.alphalib.math.filter;

import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.Assert.assertEquals;

public class FilterTest {

    private static final double EPS = 1e-9;

    @Test
    public void sanitizeAlphaClampsOutOfRangeAndFallsBackOnNonFinite() {
        assertEquals(0.0, Filter.sanitizeAlpha(-0.5), EPS);
        assertEquals(0.0, Filter.sanitizeAlpha(0.0), EPS);
        assertEquals(0.35, Filter.sanitizeAlpha(0.35), EPS);
        assertEquals(1.0, Filter.sanitizeAlpha(1.0), EPS);
        assertEquals(1.0, Filter.sanitizeAlpha(2.5), EPS);

        assertEquals(0.0, Filter.sanitizeAlpha(Double.NaN), EPS);
        assertEquals(0.0, Filter.sanitizeAlpha(Double.POSITIVE_INFINITY), EPS);
        assertEquals(0.0, Filter.sanitizeAlpha(Double.NEGATIVE_INFINITY), EPS);
    }

    @Test
    public void sanitizeFiniteReturnsFallbackWhenNonFinite() {
        assertEquals(4.2, Filter.sanitizeFinite(4.2, -1.0), EPS);
        assertEquals(-1.0, Filter.sanitizeFinite(Double.NaN, -1.0), EPS);
        assertEquals(-1.0, Filter.sanitizeFinite(Double.POSITIVE_INFINITY, -1.0), EPS);
        assertEquals(-1.0, Filter.sanitizeFinite(Double.NEGATIVE_INFINITY, -1.0), EPS);
        assertEquals(0.0, Filter.sanitizeFinite(Double.NaN, Double.NaN), EPS);
        assertEquals(0.0, Filter.sanitizeFinite(Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY), EPS);
    }

    @Test
    public void estimateSafeSkipsNonFiniteInputsWithoutCallingEstimate() {
        AtomicInteger calls = new AtomicInteger();
        Filter filter = measurement -> {
            calls.incrementAndGet();
            return measurement * 2.0;
        };

        assertEquals(0.0, filter.estimateSafe(Double.NaN), EPS);
        assertEquals(0.0, filter.estimateSafe(Double.POSITIVE_INFINITY), EPS);
        assertEquals(0.0, filter.estimateSafe(Double.NEGATIVE_INFINITY), EPS);
        assertEquals(0, calls.get());

        assertEquals(6.0, filter.estimateSafe(3.0), EPS);
        assertEquals(1, calls.get());
    }

    @Test
    public void estimateSafeFallsBackWhenImplementationReturnsNonFinite() {
        Filter nanFilter = measurement -> Double.NaN;
        Filter infFilter = measurement -> Double.POSITIVE_INFINITY;

        assertEquals(0.0, nanFilter.estimateSafe(5.0), EPS);
        assertEquals(0.0, infFilter.estimateSafe(5.0), EPS);
    }
}
