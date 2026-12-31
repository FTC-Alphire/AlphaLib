package com.alphire.alphalib.math.controller;

/**
 * Common interface for scalar discrete-time feedback controllers.
 *
 * <p>Uses the {@code (measurement, setpoint)} parameter order and provides
 * shared helpers for finite-value sanitization and continuous angular error
 * wrapping so invalid inputs cannot destabilize or corrupt controller state.
 */
public interface Controller {

    /**
     * Computes the control output for the given measurement and setpoint.
     *
     * @param measurement current process variable reading
     * @param setpoint    desired target value
     * @return control output
     */
    double calculate(double measurement, double setpoint);

    /**
     * Computes the control output with fallback protection against non-finite
     * inputs and outputs. If either {@code measurement} or {@code setpoint} is
     * {@code NaN} or infinite, {@code 0.0} is returned without invoking
     * {@link #calculate(double, double)}. If {@link #calculate(double, double)}
     * produces a non-finite result, {@code 0.0} is returned.
     *
     * @param measurement current process variable reading
     * @param setpoint    desired target value
     * @return finite control output, or {@code 0.0} as a safe fallback
     */
    default double calculateSafe(double measurement, double setpoint) {
        if (!Double.isFinite(measurement) || !Double.isFinite(setpoint)) {
            return 0.0;
        }
        return sanitizeFinite(calculate(measurement, setpoint), 0.0);
    }

    /**
     * Resets any internal state maintained by the controller.
     */
    default void reset() {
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

    /**
     * Wraps {@code error} into the shortest signed distance in
     * {@code [-modulus / 2, +modulus / 2)} where {@code modulus = maxInput - minInput}.
     *
     * <p>If {@code error} is non-finite, {@code 0.0} is returned. If the input range
     * is non-finite or non-positive, {@code error} is returned unchanged.
     *
     * @param error    raw error ({@code setpoint - measurement})
     * @param minInput lower bound of the continuous range
     * @param maxInput upper bound of the continuous range
     * @return wrapped error in {@code [-modulus / 2, +modulus / 2)}
     */
    static double wrapError(double error, double minInput, double maxInput) {
        if (!Double.isFinite(error)) {
            return 0.0;
        }
        double modulus = maxInput - minInput;
        if (!Double.isFinite(modulus) || modulus <= 0.0) {
            return error;
        }
        double half = modulus * 0.5;
        double wrapped = (error + half) % modulus;
        if (wrapped < 0.0) {
            wrapped += modulus;
        }
        double result = wrapped - half;
        if (result >= half) {
            result -= modulus;
        }
        return result;
    }
}
