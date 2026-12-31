package com.alphire.alphalib.math.controller;

/**
 * Unit-agnostic Bang-Bang controller supporting unidirectional, symmetric
 * bidirectional, and asymmetric bidirectional-with-coast regimes with
 * hysteresis and optional continuous-input wrapping.
 *
 * <p>Error is computed as {@code setpoint - measurement}.
 * <ul>
 *     <li><b>Unidirectional ({@code bidirectional = false}):</b> outputs {@code highOutput}
 *         when {@code error > tolerance} (held until {@code error <= tolerance - hysteresis}),
 *         otherwise enters {@link State#NEUTRAL} and outputs {@code lowOutput}.</li>
 *     <li><b>Bidirectional ({@code bidirectional = true}):</b> outputs {@code highOutput}
 *         when {@code error > tolerance}, {@code lowOutput} when {@code error < -decelTolerance},
 *         {@code coastOutput} when {@code -decelTolerance <= error < -tolerance} (when a coast
 *         band exists), and {@code neutralOutput} inside the deadband.</li>
 * </ul>
 */
public class BangBang implements Controller {

    /**
     * Active operating state of the Bang-Bang controller.
     */
    public enum State {
        NEUTRAL,
        HIGH,
        COAST,
        LOW
    }

    private double highOutput;
    private double lowOutput;
    private double neutralOutput;
    private double coastOutput;
    private double tolerance;
    private double decelTolerance;
    private double hysteresis;
    private boolean bidirectional;

    private boolean continuousInput;
    private double minInput = -Math.PI;
    private double maxInput = Math.PI;

    private State state = State.NEUTRAL;
    private double lastError = 0.0;
    private double lastOutput = 0.0;

    /**
     * Creates a unidirectional Bang-Bang controller with outputs {@code 1.0}/{@code 0.0}
     * and zero tolerance.
     */
    public BangBang() {
        this(1.0, 0.0, 0.0, 0.0);
    }

    /**
     * Creates a unidirectional Bang-Bang controller with outputs {@code 1.0}/{@code 0.0}
     * and the given error tolerance.
     *
     * @param tolerance error threshold above which {@code highOutput} is engaged
     */
    public BangBang(double tolerance) {
        this(1.0, 0.0, tolerance, 0.0);
    }

    /**
     * Creates a unidirectional Bang-Bang controller with custom outputs and tolerance.
     *
     * @param highOutput output when {@code error > tolerance}
     * @param lowOutput  output when inside tolerance / neutral
     * @param tolerance  error threshold above which {@code highOutput} is engaged
     */
    public BangBang(double highOutput, double lowOutput, double tolerance) {
        this(highOutput, lowOutput, tolerance, 0.0);
    }

    /**
     * Creates a unidirectional Bang-Bang controller with custom outputs, tolerance, and hysteresis.
     *
     * @param highOutput output when {@code error > tolerance}
     * @param lowOutput  output when inside tolerance / neutral
     * @param tolerance  error threshold above which {@code highOutput} is engaged
     * @param hysteresis hysteresis band subtracted from {@code tolerance} on exit
     */
    public BangBang(double highOutput, double lowOutput, double tolerance, double hysteresis) {
        this.highOutput = Controller.sanitizeFinite(highOutput, 1.0);
        this.lowOutput = Controller.sanitizeFinite(lowOutput, 0.0);
        this.neutralOutput = 0.0;
        this.coastOutput = 0.0;
        this.tolerance = sanitizeNonNegative(tolerance, 0.0);
        this.decelTolerance = Double.NaN;
        this.hysteresis = sanitizeNonNegative(hysteresis, 0.0);
        this.bidirectional = false;
    }

    /**
     * Creates a unidirectional Bang-Bang controller with default outputs {@code 1.0}/{@code 0.0}.
     *
     * @param tolerance positive error threshold to engage {@code 1.0}
     * @return new unidirectional controller
     */
    public static BangBang unidirectional(double tolerance) {
        return new BangBang(1.0, 0.0, tolerance, 0.0);
    }

    /**
     * Creates a unidirectional Bang-Bang controller with custom outputs, tolerance, and hysteresis.
     *
     * @param highOutput output when {@link State#HIGH}
     * @param lowOutput  output when {@link State#NEUTRAL}
     * @param tolerance  positive error threshold to enter {@link State#HIGH}
     * @param hysteresis hysteresis band for exiting {@link State#HIGH}
     * @return new unidirectional controller
     */
    public static BangBang unidirectional(
            double highOutput, double lowOutput, double tolerance, double hysteresis) {
        return new BangBang(highOutput, lowOutput, tolerance, hysteresis);
    }

    /**
     * Creates a symmetric bidirectional Bang-Bang controller with outputs {@code +1.0}/{@code -1.0}
     * and {@code 0.0} neutral output.
     *
     * @param tolerance symmetric error threshold
     * @return new bidirectional controller
     */
    public static BangBang bidirectional(double tolerance) {
        return bidirectional(1.0, -1.0, tolerance, 0.0);
    }

    /**
     * Creates a symmetric bidirectional Bang-Bang controller with custom high/low outputs,
     * tolerance, and hysteresis.
     *
     * @param highOutput output when {@code error > tolerance}
     * @param lowOutput  output when {@code error < -tolerance}
     * @param tolerance  symmetric error threshold
     * @param hysteresis hysteresis band for exiting {@link State#HIGH} or {@link State#LOW}
     * @return new bidirectional controller
     */
    public static BangBang bidirectional(
            double highOutput, double lowOutput, double tolerance, double hysteresis) {
        BangBang bb = new BangBang(highOutput, lowOutput, tolerance, hysteresis);
        bb.bidirectional = true;
        bb.neutralOutput = 0.0;
        bb.coastOutput = 0.0;
        bb.decelTolerance = Double.NaN;
        return bb;
    }

    /**
     * Creates a bidirectional Bang-Bang controller with an asymmetric coast band between
     * {@code -decelThreshold} and {@code -threshold}.
     *
     * <p>Pass {@code Double.POSITIVE_INFINITY} for {@code decelThreshold} to disable
     * reverse braking while retaining coasting on negative errors beyond {@code -threshold}.
     *
     * @param highOutput     output when {@code error > threshold}
     * @param lowOutput      output when {@code error < -decelThreshold}
     * @param coastOutput    output when {@code -decelThreshold <= error < -threshold}
     * @param threshold      positive error threshold (also start of coast band on negative side)
     * @param decelThreshold negative-side error magnitude threshold to engage {@code lowOutput}
     * @param hysteresis     hysteresis band for exiting active states
     * @return new bidirectional controller with coast band
     */
    public static BangBang bidirectionalWithCoast(
            double highOutput,
            double lowOutput,
            double coastOutput,
            double threshold,
            double decelThreshold,
            double hysteresis) {
        BangBang bb = bidirectional(highOutput, lowOutput, threshold, hysteresis);
        bb.coastOutput = Controller.sanitizeFinite(coastOutput, 0.0);
        bb.setDecelTolerance(decelThreshold);
        return bb;
    }

    /**
     * Enables continuous-input error wrapping over {@code [minInput, maxInput]}.
     *
     * @param minInput lower bound of the continuous range
     * @param maxInput upper bound of the continuous range
     */
    public void enableContinuousInput(double minInput, double maxInput) {
        if (!Double.isFinite(minInput) || !Double.isFinite(maxInput) || maxInput <= minInput) {
            throw new IllegalArgumentException(
                    "Continuous input bounds must be finite with maxInput > minInput");
        }
        this.minInput = minInput;
        this.maxInput = maxInput;
        this.continuousInput = true;
    }

    /**
     * Disables continuous-input error wrapping.
     */
    public void disableContinuousInput() {
        this.continuousInput = false;
    }

    /**
     * Returns whether continuous-input wrapping is enabled.
     *
     * @return {@code true} if continuous wrapping is enabled
     */
    public boolean isContinuousInputEnabled() {
        return continuousInput;
    }

    @Override
    public double calculate(double measurement, double setpoint) {
        if (!Double.isFinite(measurement) || !Double.isFinite(setpoint)) {
            return bidirectional ? neutralOutput : lowOutput;
        }

        double error = setpoint - measurement;
        if (continuousInput) {
            error = Controller.wrapError(error, minInput, maxInput);
        }
        lastError = error;

        double enter = Math.max(0.0, tolerance);
        double hyst = Math.max(0.0, hysteresis);
        double exit = Math.max(0.0, enter - hyst);

        if (!bidirectional) {
            if (error > enter) {
                state = State.HIGH;
            } else if (state == State.HIGH && error <= exit) {
                state = State.NEUTRAL;
            } else if (state != State.HIGH) {
                state = State.NEUTRAL;
            }
            lastOutput = (state == State.HIGH) ? highOutput : lowOutput;
            return lastOutput;
        }

        double decelEnter = Double.isNaN(decelTolerance) ? enter : Math.max(enter, decelTolerance);
        boolean hasCoastBand = decelEnter > enter;
        double decelExit;
        if (Double.isInfinite(decelEnter)) {
            decelExit = Double.POSITIVE_INFINITY;
        } else if (hasCoastBand) {
            decelExit = Math.max(enter, decelEnter - hyst);
        } else {
            decelExit = Math.max(0.0, decelEnter - hyst);
        }

        if (error > enter) {
            state = State.HIGH;
        } else if (error < -decelEnter) {
            state = State.LOW;
        } else if (hasCoastBand && error < -enter) {
            if (state == State.LOW && error < -decelExit) {
                state = State.LOW;
            } else {
                state = State.COAST;
            }
        } else {
            if (state == State.HIGH && error <= exit) {
                state = State.NEUTRAL;
            } else if (state == State.LOW && error >= -decelExit) {
                state = State.NEUTRAL;
            } else if (state == State.COAST && error >= -exit) {
                state = State.NEUTRAL;
            }
        }

        switch (state) {
            case HIGH:
                lastOutput = highOutput;
                break;
            case LOW:
                lastOutput = lowOutput;
                break;
            case COAST:
                lastOutput = coastOutput;
                break;
            case NEUTRAL:
            default:
                lastOutput = neutralOutput;
                break;
        }
        return lastOutput;
    }

    @Override
    public void reset() {
        state = State.NEUTRAL;
        lastError = 0.0;
        lastOutput = 0.0;
    }

    public State getState() {
        return state;
    }

    public boolean isHigh() {
        return state == State.HIGH;
    }

    public boolean isLow() {
        return state == State.LOW;
    }

    public boolean isCoast() {
        return state == State.COAST;
    }

    public boolean isNeutral() {
        return state == State.NEUTRAL;
    }

    public boolean isActive() {
        return state == State.HIGH || state == State.LOW;
    }

    public boolean atSetpoint() {
        return state == State.NEUTRAL;
    }

    public double getLastError() {
        return lastError;
    }

    public double getLastOutput() {
        return lastOutput;
    }

    public double getHighOutput() {
        return highOutput;
    }

    public void setHighOutput(double highOutput) {
        this.highOutput = Controller.sanitizeFinite(highOutput, this.highOutput);
    }

    public double getLowOutput() {
        return lowOutput;
    }

    public void setLowOutput(double lowOutput) {
        this.lowOutput = Controller.sanitizeFinite(lowOutput, this.lowOutput);
    }

    public double getNeutralOutput() {
        return neutralOutput;
    }

    public void setNeutralOutput(double neutralOutput) {
        this.neutralOutput = Controller.sanitizeFinite(neutralOutput, this.neutralOutput);
    }

    public double getCoastOutput() {
        return coastOutput;
    }

    public void setCoastOutput(double coastOutput) {
        this.coastOutput = Controller.sanitizeFinite(coastOutput, this.coastOutput);
    }

    public double getTolerance() {
        return tolerance;
    }

    public void setTolerance(double tolerance) {
        this.tolerance = sanitizeNonNegative(tolerance, this.tolerance);
    }

    public double getDecelTolerance() {
        return decelTolerance;
    }

    /**
     * Sets the negative-side threshold magnitude for bidirectional deceleration.
     * Pass {@code Double.NaN} to mirror {@link #getTolerance()}, or
     * {@code Double.POSITIVE_INFINITY} to disable {@link State#LOW}.
     *
     * @param decelTolerance deceleration threshold magnitude
     */
    public void setDecelTolerance(double decelTolerance) {
        if (Double.isNaN(decelTolerance) || Double.isInfinite(decelTolerance) && decelTolerance > 0.0) {
            this.decelTolerance = decelTolerance;
        } else if (Double.isFinite(decelTolerance)) {
            this.decelTolerance = Math.max(0.0, decelTolerance);
        }
    }

    public double getHysteresis() {
        return hysteresis;
    }

    public void setHysteresis(double hysteresis) {
        this.hysteresis = sanitizeNonNegative(hysteresis, this.hysteresis);
    }

    public boolean isBidirectional() {
        return bidirectional;
    }

    public void setBidirectional(boolean bidirectional) {
        this.bidirectional = bidirectional;
    }

    private static double sanitizeNonNegative(double value, double fallback) {
        if (Double.isFinite(value)) {
            return Math.max(0.0, value);
        }
        if (Double.isInfinite(value) && value > 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        return Double.isFinite(fallback) ? Math.max(0.0, fallback) : 0.0;
    }
}
