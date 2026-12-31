package com.alphire.alphalib.math.interpolation;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

public class InterpolationTest {

    private static final double EPS = 1e-9;

    @Test
    public void lookupTableReturnsClosestExistingOutputOnly() {
        LookupTable table = new LookupTable()
                .add(10.0, 100.0)
                .add(20.0, 200.0)
                .add(40.0, 400.0);

        // Exact matches
        assertEquals(100.0, table.interpolate(10.0), EPS);
        assertEquals(200.0, table.get(20.0), EPS);

        // Closest existing output (never creates intermediate values)
        assertEquals(100.0, table.interpolate(14.9), EPS);
        assertEquals(200.0, table.interpolate(15.1), EPS);
        // Tie breaks toward lower key
        assertEquals(100.0, table.interpolate(15.0), EPS);
        assertEquals(200.0, table.interpolate(29.0), EPS);
        assertEquals(400.0, table.interpolate(31.0), EPS);

        // Boundary clamping
        assertEquals(100.0, table.interpolate(-100.0), EPS);
        assertEquals(400.0, table.interpolate(999.0), EPS);

        assertEquals(3, table.size());
        assertFalse(table.isEmpty());
        assertEquals(10.0, table.minInput(), EPS);
        assertEquals(40.0, table.maxInput(), EPS);
    }

    @Test
    public void lookupTableGuardsEmptyNonFiniteAndMutation() {
        LookupTable table = new LookupTable();
        assertTrue(table.isEmpty());
        assertEquals(42.0, table.interpolate(5.0, 42.0), EPS);
        assertTrue(Double.isNaN(table.minInput()));

        table.add(Double.NaN, 10.0).add(5.0, Double.POSITIVE_INFINITY);
        assertTrue(table.isEmpty());

        table.add(5.0, 50.0).add(10.0, 100.0);
        assertEquals(-1.0, table.interpolate(Double.NaN, -1.0), EPS);
        assertEquals(-1.0, table.interpolate(Double.NEGATIVE_INFINITY, -1.0), EPS);

        assertEquals(50.0, table.remove(5.0), EPS);
        assertEquals(1, table.size());
        table.clear();
        assertTrue(table.isEmpty());
    }

    @Test
    public void cubicSplinePassesThroughAllKnotsAndUsesAllPoints() {
        Interpolation interp = new Interpolation()
                .add(0.0, 0.0)
                .add(1.0, 1.0)
                .add(2.0, 4.0);

        // Passes exactly through every knot
        assertEquals(0.0, interp.interpolate(0.0), EPS);
        assertEquals(1.0, interp.interpolate(1.0), EPS);
        assertEquals(4.0, interp.interpolate(2.0), EPS);

        // Smooth value between 0 and 1
        double before = interp.interpolate(0.5);
        assertTrue(before > 0.0 && before < 1.0);

        // Adding a 4th point invalidates spline cache and changes curvature globally
        interp.add(3.0, 20.0);
        double after = interp.interpolate(0.5);
        assertNotEquals(before, after, 1e-4);
        assertEquals(20.0, interp.interpolate(3.0), EPS);
    }

    @Test
    public void cubicSplineHandlesOneTwoPointsAndExtrapolation() {
        Interpolation single = Interpolation.spline().add(10.0, 500.0);
        assertEquals(500.0, single.interpolate(0.0), EPS);
        assertEquals(500.0, single.interpolate(20.0), EPS);

        Interpolation two = Interpolation.spline().add(0.0, 0.0).add(10.0, 100.0);
        assertEquals(25.0, two.interpolate(2.5), EPS);
        assertEquals(0.0, two.interpolate(-5.0), EPS);
        assertEquals(100.0, two.interpolate(15.0), EPS);

        // Extrapolation on 3+ points
        Interpolation clamped = Interpolation.spline()
                .add(0.0, 0.0)
                .add(1.0, 1.0)
                .add(2.0, 2.0); // collinear -> slope 1.0 everywhere
        assertEquals(0.0, clamped.interpolate(-2.0), EPS);
        assertEquals(2.0, clamped.interpolate(4.0), EPS);

        clamped.setExtrapolate(true);
        assertEquals(-2.0, clamped.interpolate(-2.0), 1e-6);
        assertEquals(4.0, clamped.interpolate(4.0), 1e-6);
    }

    @Test
    public void linearAndNearestModesWorkAsExpected() {
        Interpolation linear = Interpolation.linear()
                .add(0.0, 0.0)
                .add(10.0, 100.0)
                .add(20.0, 300.0);

        assertEquals(50.0, linear.interpolate(5.0), EPS);
        assertEquals(200.0, linear.interpolate(15.0), EPS);
        assertEquals(0.0, linear.interpolate(-5.0), EPS);
        assertEquals(300.0, linear.interpolate(25.0), EPS);

        linear.setExtrapolate(true);
        assertEquals(-50.0, linear.interpolate(-5.0), EPS);
        assertEquals(400.0, linear.interpolate(25.0), EPS);

        linear.setMode(Interpolation.Mode.NEAREST);
        assertEquals(0.0, linear.interpolate(4.0), EPS);
        assertEquals(100.0, linear.interpolate(6.0), EPS);
        assertEquals(300.0, linear.interpolate(16.0), EPS);
    }

    @Test
    public void staticMathHelpersWork() {
        assertEquals(25.0, Interpolation.lerp(0.0, 100.0, 0.25), EPS);
        assertEquals(0.25, Interpolation.inverseLerp(0.0, 100.0, 25.0), EPS);
        assertEquals(0.0, Interpolation.inverseLerp(5.0, 5.0, 10.0), EPS);
        assertEquals(50.0, Interpolation.remap(5.0, 0.0, 10.0, 0.0, 100.0), EPS);
    }
}
