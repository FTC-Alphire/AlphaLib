package com.alphire.alphalib.math.interpolation;

import java.util.Arrays;
import java.util.Collections;
import java.util.Map;
import java.util.Objects;
import java.util.TreeMap;

/**
 * Continuous interpolation table mapping calibrated {@code (input, output)} points
 * using a smooth natural cubic spline across all table values by default, or
 * piecewise-linear / nearest-neighbor evaluation.
 *
 * <pre>{@code
 * Interpolation shooterRpm = new Interpolation()
 *     .add(24.0, 2950.0)
 *     .add(40.0, 3550.0)
 *     .add(60.0, 4200.0)
 *     .add(80.0, 4850.0);
 *
 * double rpm = shooterRpm.interpolate(52.0); // smooth cubic spline using all points
 * }</pre>
 *
 * <p>Out-of-range inputs are clamped to boundary outputs by default for FTC safety.
 * Enable {@link #setExtrapolate(boolean)} to allow tangent (spline) or linear
 * extrapolation outside {@code [minInput(), maxInput()]}.
 */
public class Interpolation implements Interpolator {

    /**
     * Curve evaluation strategy used by {@link #interpolate(double, double)}.
     */
    public enum Mode {
        /** Smooth C2 natural cubic spline fit across all points in the table. */
        CUBIC_SPLINE,
        /** Piecewise linear interpolation between bracketing points. */
        LINEAR,
        /** Nearest-neighbor lookup returning the closest stored output. */
        NEAREST
    }

    private final TreeMap<Double, Double> table = new TreeMap<>();
    private Mode mode;
    private boolean extrapolate = false;

    // Cached natural cubic spline coefficients (invalidated on table mutation)
    private boolean splineDirty = true;
    private double[] xs;
    private double[] a;
    private double[] b;
    private double[] c;
    private double[] d;

    /**
     * Creates an {@link Interpolation} table using {@link Mode#CUBIC_SPLINE}.
     */
    public Interpolation() {
        this(Mode.CUBIC_SPLINE);
    }

    /**
     * Creates an {@link Interpolation} table with the specified {@link Mode}.
     *
     * @param mode interpolation mode
     */
    public Interpolation(Mode mode) {
        this.mode = Objects.requireNonNull(mode, "mode must not be null");
    }

    /**
     * Creates a natural cubic spline interpolation table across all stored points.
     */
    public static Interpolation spline() {
        return new Interpolation(Mode.CUBIC_SPLINE);
    }

    /**
     * Creates a piecewise-linear interpolation table.
     */
    public static Interpolation linear() {
        return new Interpolation(Mode.LINEAR);
    }

    /**
     * Creates a nearest-neighbor interpolation table.
     */
    public static Interpolation nearest() {
        return new Interpolation(Mode.NEAREST);
    }

    /**
     * Adds or replaces a calibrated {@code (input, output)} point.
     * Non-finite inputs or outputs are ignored so bad data cannot poison the curve.
     *
     * @param input  input key
     * @param output output value at {@code input}
     * @return {@code this} for fluent chaining
     */
    public Interpolation add(double input, double output) {
        if (Double.isFinite(input) && Double.isFinite(output)) {
            table.put(input, output);
            splineDirty = true;
        }
        return this;
    }

    /**
     * Alias for {@link #add(double, double)}.
     *
     * @param input  input key
     * @param output output value at {@code input}
     * @return {@code this} for fluent chaining
     */
    public Interpolation put(double input, double output) {
        return add(input, output);
    }

    @Override
    public double interpolate(double input) {
        return interpolate(input, 0.0);
    }

    @Override
    public double interpolate(double input, double fallback) {
        double safeFallback = Double.isFinite(fallback) ? fallback : 0.0;
        if (table.isEmpty() || !Double.isFinite(input)) {
            return safeFallback;
        }
        if (table.size() == 1) {
            return table.firstEntry().getValue();
        }

        switch (mode) {
            case NEAREST:
                return evalNearest(input);
            case LINEAR:
                return evalLinear(input);
            case CUBIC_SPLINE:
            default:
                if (table.size() == 2) {
                    return evalLinear(input);
                }
                return evalCubicSpline(input);
        }
    }

    private double evalNearest(double input) {
        Double exact = table.get(input);
        if (exact != null) {
            return exact;
        }
        Map.Entry<Double, Double> lower = table.floorEntry(input);
        Map.Entry<Double, Double> upper = table.ceilingEntry(input);
        if (lower == null) {
            return upper.getValue();
        }
        if (upper == null) {
            return lower.getValue();
        }
        return (input - lower.getKey()) <= (upper.getKey() - input)
                ? lower.getValue()
                : upper.getValue();
    }

    private double evalLinear(double input) {
        Double exact = table.get(input);
        if (exact != null) {
            return exact;
        }

        Map.Entry<Double, Double> lower = table.floorEntry(input);
        Map.Entry<Double, Double> upper = table.ceilingEntry(input);

        if (lower == null) {
            if (!extrapolate) {
                return upper.getValue();
            }
            Map.Entry<Double, Double> first = table.firstEntry();
            Map.Entry<Double, Double> second = table.higherEntry(first.getKey());
            double t = inverseLerp(first.getKey(), second.getKey(), input);
            return lerp(first.getValue(), second.getValue(), t);
        }
        if (upper == null) {
            if (!extrapolate) {
                return lower.getValue();
            }
            Map.Entry<Double, Double> last = table.lastEntry();
            Map.Entry<Double, Double> prev = table.lowerEntry(last.getKey());
            double t = inverseLerp(prev.getKey(), last.getKey(), input);
            return lerp(prev.getValue(), last.getValue(), t);
        }

        double t = inverseLerp(lower.getKey(), upper.getKey(), input);
        return lerp(lower.getValue(), upper.getValue(), t);
    }

    private double evalCubicSpline(double input) {
        if (splineDirty) {
            buildNaturalCubicSpline();
        }

        int lastIdx = xs.length - 1;
        if (input <= xs[0]) {
            if (!extrapolate) {
                return a[0];
            }
            return a[0] + b[0] * (input - xs[0]);
        }
        if (input >= xs[lastIdx]) {
            if (!extrapolate) {
                return a[lastIdx];
            }
            double hLast = xs[lastIdx] - xs[lastIdx - 1];
            double slopeEnd = b[lastIdx - 1]
                    + 2.0 * c[lastIdx - 1] * hLast
                    + 3.0 * d[lastIdx - 1] * hLast * hLast;
            return a[lastIdx] + slopeEnd * (input - xs[lastIdx]);
        }

        int idx = Arrays.binarySearch(xs, input);
        if (idx >= 0) {
            return a[idx];
        }
        int seg = (-idx - 1) - 1;
        if (seg < 0) {
            seg = 0;
        } else if (seg >= lastIdx) {
            seg = lastIdx - 1;
        }
        double dx = input - xs[seg];
        return a[seg] + b[seg] * dx + c[seg] * dx * dx + d[seg] * dx * dx * dx;
    }

    private void buildNaturalCubicSpline() {
        int n = table.size();
        xs = new double[n];
        a = new double[n];
        int k = 0;
        for (Map.Entry<Double, Double> entry : table.entrySet()) {
            xs[k] = entry.getKey();
            a[k] = entry.getValue();
            k++;
        }

        int segs = n - 1;
        double[] h = new double[segs];
        for (int i = 0; i < segs; i++) {
            h[i] = xs[i + 1] - xs[i];
        }

        double[] alpha = new double[segs];
        for (int i = 1; i < segs; i++) {
            alpha[i] = (3.0 / h[i]) * (a[i + 1] - a[i])
                    - (3.0 / h[i - 1]) * (a[i] - a[i - 1]);
        }

        double[] l = new double[n];
        double[] mu = new double[n];
        double[] z = new double[n];
        l[0] = 1.0;
        mu[0] = 0.0;
        z[0] = 0.0;

        for (int i = 1; i < segs; i++) {
            l[i] = 2.0 * (xs[i + 1] - xs[i - 1]) - h[i - 1] * mu[i - 1];
            mu[i] = h[i] / l[i];
            z[i] = (alpha[i] - h[i - 1] * z[i - 1]) / l[i];
        }

        l[segs] = 1.0;
        z[segs] = 0.0;

        b = new double[segs];
        c = new double[n];
        d = new double[segs];
        c[segs] = 0.0;

        for (int j = segs - 1; j >= 0; j--) {
            c[j] = z[j] - mu[j] * c[j + 1];
            b[j] = (a[j + 1] - a[j]) / h[j] - h[j] * (c[j + 1] + 2.0 * c[j]) / 3.0;
            d[j] = (c[j + 1] - c[j]) / (3.0 * h[j]);
        }

        splineDirty = false;
    }

    /**
     * Removes the point for {@code input}, if present.
     */
    public Double remove(double input) {
        Double removed = table.remove(input);
        if (removed != null) {
            splineDirty = true;
        }
        return removed;
    }

    /**
     * Clears all stored points.
     */
    public void clear() {
        table.clear();
        splineDirty = true;
    }

    public int size() {
        return table.size();
    }

    public boolean isEmpty() {
        return table.isEmpty();
    }

    public double minInput() {
        return table.isEmpty() ? Double.NaN : table.firstKey();
    }

    public double maxInput() {
        return table.isEmpty() ? Double.NaN : table.lastKey();
    }

    public Mode getMode() {
        return mode;
    }

    public void setMode(Mode mode) {
        this.mode = Objects.requireNonNull(mode, "mode must not be null");
    }

    public boolean isExtrapolate() {
        return extrapolate;
    }

    /**
     * Controls behavior outside {@code [minInput(), maxInput()]}.
     * When {@code false} (default), outputs clamp to the boundary values.
     * When {@code true}, outputs extrapolate using the end slope.
     */
    public Interpolation setExtrapolate(boolean extrapolate) {
        this.extrapolate = extrapolate;
        return this;
    }

    /**
     * Returns an unmodifiable sorted view of all stored {@code (input, output)} points.
     */
    public Map<Double, Double> getPoints() {
        return Collections.unmodifiableMap(table);
    }

    /**
     * Linearly interpolates between {@code a} and {@code b} at parameter {@code t}.
     */
    public static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }

    /**
     * Returns the normalized fraction {@code t} of {@code value} between {@code a} and {@code b},
     * or {@code 0.0} when {@code a == b}.
     */
    public static double inverseLerp(double a, double b, double value) {
        if (a == b) {
            return 0.0;
        }
        return (value - a) / (b - a);
    }

    /**
     * Remaps {@code value} from {@code [inMin, inMax]} into {@code [outMin, outMax]}.
     */
    public static double remap(double value, double inMin, double inMax, double outMin, double outMax) {
        return lerp(outMin, outMax, inverseLerp(inMin, inMax, value));
    }
}
