package com.alphire.alphalib.math.interpolation;

/**
 * Common contract for scalar lookup tables and continuous interpolators mapping
 * numeric inputs (for example target distance) to numeric outputs (for example
 * shooter RPM or hood angle).
 */
public interface Interpolator {

    /**
     * Evaluates the output for {@code input}, returning {@code 0.0} if empty or
     * if {@code input} is non-finite.
     *
     * @param input query input value
     * @return looked-up or interpolated output value
     */
    double interpolate(double input);

    /**
     * Evaluates the output for {@code input}, returning {@code fallback} (or
     * {@code 0.0} if {@code fallback} is non-finite) if empty or if
     * {@code input} is non-finite.
     *
     * @param input    query input value
     * @param fallback fallback value when empty or input is non-finite
     * @return looked-up or interpolated output value
     */
    double interpolate(double input, double fallback);

    /**
     * Convenience alias for {@link #interpolate(double)}.
     *
     * @param input query input value
     * @return looked-up or interpolated output value
     */
    default double get(double input) {
        return interpolate(input);
    }
}
