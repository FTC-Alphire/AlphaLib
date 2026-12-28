package com.alphire.alphalib.math.filter;

/**
 * First-order discrete high-pass filter that passes rapid changes in a signal
 * and attenuates slow drifts or constant (DC) offsets.
 *
 * <p>Each update computes:
 * {@code estimate = alpha * (lastEstimate + measurement - lastMeasurement)}.
 */
public class HighPassFilter implements Filter{

    double alpha;
    double lastMeasurement;
    double lastEstimate;

    /**
     * Creates a high-pass filter with the given smoothing coefficient.
     *
     * <p>Values outside {@code [0.0, 1.0]} are clamped to the nearest bound, and
     * {@code NaN} or infinite values fall back to {@code 0.0}.
     *
     * @param alpha filter coefficient controlling attenuation and decay rate
     *              (closer to {@code 1.0} passes more low-frequency content and decays slower;
     *              {@code 0.0} always outputs {@code 0.0})
     */
    public HighPassFilter(double alpha){
        this.alpha = Filter.sanitizeAlpha(alpha);
    }

    /**
     * Processes a new input sample and returns the filtered output.
     *
     * <p>Non-finite measurements or calculations that overflow leave the internal
     * state unchanged and return the last valid estimate (or {@code 0.0} if the
     * stored state was corrupted).
     *
     * @param measurement raw input value
     * @return finite high-pass filtered estimate
     */
    @Override
    public double estimate(double measurement){
        double effectiveAlpha = Filter.sanitizeAlpha(alpha);
        double safeLastEstimate = Filter.sanitizeFinite(lastEstimate, 0.0);
        double safeLastMeasurement = Filter.sanitizeFinite(lastMeasurement, 0.0);

        if (!Double.isFinite(measurement)) {
            lastEstimate = safeLastEstimate;
            lastMeasurement = safeLastMeasurement;
            return safeLastEstimate;
        }

        double delta = measurement - safeLastMeasurement;
        double estimate = effectiveAlpha * (safeLastEstimate + delta);
        if (!Double.isFinite(estimate)) {
            lastEstimate = safeLastEstimate;
            lastMeasurement = safeLastMeasurement;
            return safeLastEstimate;
        }

        lastMeasurement = measurement;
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

}
