package com.alphire.alphalib.math.filter;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;


//TODO Test
//Worked at regional, should work.


/**
 * Limits the rate of change of an input signal using positive and negative per-second limits.
 */
public class SlewRateLimiter {

    private double positiveRateLimit;
    private double negativeRateLimit;
    private final ElapsedTime timer;
    private double prevVal;
    private double prevTime;

    /**
     * Creates a slew rate limiter with independent positive and negative rate limits.
     *
     * @param positiveRateLimit maximum positive rate of change in units per second
     * @param negativeRateLimit maximum negative rate of change in units per second (typically negative)
     * @param initialValue      initial output value
     */
    public SlewRateLimiter(double positiveRateLimit, double negativeRateLimit, double initialValue) {
        this.positiveRateLimit = positiveRateLimit;
        this.negativeRateLimit = negativeRateLimit;
        this.prevVal = initialValue;
        this.prevTime = 0.0;
        this.timer = new ElapsedTime();
    }

    /**
     * Creates a symmetric slew rate limiter with an initial output value.
     *
     * @param rateLimit    maximum magnitude of rate of change in units per second
     * @param initialValue initial output value
     */
    public SlewRateLimiter(double rateLimit, double initialValue) {
        this(Math.abs(rateLimit), -Math.abs(rateLimit), initialValue);
    }

    /**
     * Creates a symmetric slew rate limiter starting at {@code 0.0}.
     *
     * @param rateLimit maximum magnitude of rate of change in units per second
     */
    public SlewRateLimiter(double rateLimit) {
        this(rateLimit, 0.0);
    }

    /**
     * Updates both positive and negative rate limits symmetrically.
     *
     * @param rateLimit new maximum magnitude of rate of change in units per second
     */
    public void updateRateLimit(double rateLimit) {
        this.positiveRateLimit = Math.abs(rateLimit);
        this.negativeRateLimit = -Math.abs(rateLimit);
    }

    /**
     * Filters the input value so its rate of change remains within the configured limits.
     *
     * @param input target value
     * @return rate-limited value
     */
    public double calculate(double input) {
        double currentTime = timer.seconds();
        double elapsedTime = currentTime - prevTime;
        prevVal += Range.clip(
                input - prevVal,
                negativeRateLimit * elapsedTime,
                positiveRateLimit * elapsedTime
        );
        prevTime = currentTime;
        return prevVal;
    }

    /**
     * Resets the limiter's stored output value and timestamp.
     *
     * @param value new stored output value
     */
    public void reset(double value) {
        prevVal = value;
        prevTime = timer.seconds();
    }
}

