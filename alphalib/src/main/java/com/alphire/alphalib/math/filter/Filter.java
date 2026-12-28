package com.alphire.alphalib.math.filter;

import com.alphire.alphalib.math.DriveMath;

/**
 * Common interface for scalar discrete-time signal filters.
 *
 * <p>Provides shared fallback helpers for sanitizing filter coefficients and
 * non-finite values so invalid inputs cannot destabilize or poison filter state.
 */
public interface Filter {

    /**
     * Processes a new input sample and returns the filtered estimate.
     *
     * @param measurement raw input value
     * @return filtered estimate
     */
    double estimate(double measurement);

    /**
     * Processes a new input sample with fallback protection against non-finite
     * inputs and outputs. If {@code measurement} is {@code NaN} or infinite,
     * {@code 0.0} is returned without invoking {@link #estimate(double)}. If
     * {@link #estimate(double)} produces a non-finite result, {@code 0.0} is
     * returned.
     *
     * @param measurement raw input value
     * @return finite filtered estimate, or {@code 0.0} as a safe fallback
     */
    default double estimateSafe(double measurement) {
        if (!Double.isFinite(measurement)) {
            return 0.0;
        }
        return sanitizeFinite(estimate(measurement), 0.0);
    }

    /**
     * Clamps a filter coefficient {@code alpha} into {@code [0.0, 1.0]}, falling
     * back to {@code 0.0} when {@code alpha} is {@code NaN} or infinite.
     *
     * @param alpha raw filter coefficient
     * @return finite coefficient guaranteed to be in {@code [0.0, 1.0]}
     */
    static double sanitizeAlpha(double alpha) {
        if (!Double.isFinite(alpha)) {
            return 0.0;
        }
        return DriveMath.clamp(alpha, 0.0, 1.0);
    }

    /**
     * Returns {@code value} when finite, otherwise returns {@code fallback}
     * (or {@code 0.0} if {@code fallback} is also non-finite).
     *
     * @param value    candidate value
     * @param fallback value to return when {@code value} is non-finite
     * @return a guaranteed finite value
     */
    static double sanitizeFinite(double value, double fallback) {
        if (Double.isFinite(value)) {
            return value;
        }
        return Double.isFinite(fallback) ? fallback : 0.0;
    }
}
