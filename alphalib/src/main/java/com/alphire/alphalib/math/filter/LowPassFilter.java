package com.alphire.alphalib.math.filter;

/**
 * First-order discrete low-pass filter (exponential moving average) that smooths
 * high-frequency noise while preserving slower trends in a signal.
 *
 * <p>Each update computes:
 * {@code estimate = alpha * lastEstimate + (1 - alpha) * measurement}.
 */
public class LowPassFilter implements Filter{

    double alpha;
    double lastEstimate;

    /**
     * Creates a low-pass filter with the given smoothing coefficient.
     *
     * <p>Values outside {@code [0.0, 1.0]} are clamped to the nearest bound, and
     * {@code NaN} or infinite values fall back to {@code 0.0}.
     *
     * @param alpha weight given to the previous estimate
     *              (closer to {@code 1.0} produces stronger smoothing;
     *              {@code 0.0} passes measurements through unchanged)
     */
    public LowPassFilter(double alpha){
        this.alpha = Filter.sanitizeAlpha(alpha);
    }

    /**
     * Processes a new input sample and returns the smoothed output.
     *
     * <p>Non-finite measurements or calculations that overflow leave the internal
     * state unchanged and return the last valid estimate (or {@code 0.0} if the
     * stored state was corrupted).
     *
     * @param measurement raw input value
     * @return finite low-pass filtered estimate
     */
    @Override
    public double estimate(double measurement){
        double effectiveAlpha = Filter.sanitizeAlpha(alpha);
        double safeLastEstimate = Filter.sanitizeFinite(lastEstimate, 0.0);

        if (!Double.isFinite(measurement)) {
            lastEstimate = safeLastEstimate;
            return safeLastEstimate;
        }

        double estimate = (effectiveAlpha * safeLastEstimate) + ((1.0 - effectiveAlpha) * measurement);
        if (!Double.isFinite(estimate)) {
            lastEstimate = safeLastEstimate;
            return safeLastEstimate;
        }

        lastEstimate = estimate;
        return estimate;
    }

    /**
     * Delegates to {@link #estimate(double)}, which already guards against
     * non-finite inputs and preserves the last valid estimate.
     */
    @Override
    public double estimateSafe(double measurement) {
        return estimate(measurement);
    }

    /**
     * Returns the current smoothing coefficient {@code alpha} in {@code [0.0, 1.0]}.
     *
     * @return smoothing coefficient
     */
    public double getAlpha() {
        return Filter.sanitizeAlpha(alpha);
    }

    /**
     * Updates the smoothing coefficient {@code alpha}.
     *
     * <p>Values outside {@code [0.0, 1.0]} are clamped and non-finite values fall
     * back to {@code 0.0} (pass-through).
     *
     * @param alpha weight given to the previous estimate
     */
    public void setAlpha(double alpha) {
        this.alpha = Filter.sanitizeAlpha(alpha);
    }

    /**
     * Returns the most recent filtered estimate (or {@code 0.0} if corrupted).
     *
     * @return last valid estimate
     */
    public double getLastEstimate() {
        return Filter.sanitizeFinite(lastEstimate, 0.0);
    }

    /**
     * Resets the stored estimate to {@code 0.0}.
     */
    public void reset() {
        lastEstimate = 0.0;
    }

    /**
     * Resets the stored estimate to {@code initialEstimate} (or {@code 0.0} if non-finite).
     *
     * @param initialEstimate seed estimate value
     */
    public void reset(double initialEstimate) {
        lastEstimate = Filter.sanitizeFinite(initialEstimate, 0.0);
    }
}
