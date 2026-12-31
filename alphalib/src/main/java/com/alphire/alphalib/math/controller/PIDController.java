package com.alphire.alphalib.math.controller;

import com.alphire.alphalib.math.DriveMath;
import com.alphire.alphalib.math.filter.LowPassFilter;

import java.util.Objects;
import java.util.function.LongSupplier;

/**
 * Pure-Java discrete PID controller supporting P, PI, PD, and PID configurations
 * with bounded integral anti-windup ({@code iZone} and {@code maxIntegralOutput}),
 * optional derivative-on-measurement, derivative low-pass filtering, continuous-input
 * wrapping, output clamping, and an injectable nanosecond clock for deterministic testing.
 *
 * <p>Derivative filtering uses AlphaLib's {@link LowPassFilter} convention where
 * {@code alpha = 0.0} is pass-through (unfiltered) and larger {@code alpha} values
 * produce stronger smoothing.
 */
public class PIDController implements Controller {

    private static final double MIN_DT_SEC = 0.0;
    private static final double MAX_CLOCK_DT_SEC = 0.5;

    private double kP;
    private double kI;
    private double kD;

    private double iZone = Double.POSITIVE_INFINITY;
    private double maxIntegralOutput = Double.POSITIVE_INFINITY;

    private boolean derivativeOnMeasurement = false;
    private final LowPassFilter derivativeFilter;
    private boolean derivativeFilterInitialized = false;

    private boolean continuousInput = false;
    private double minInput = -Math.PI;
    private double maxInput = Math.PI;

    private double minOutput = Double.NEGATIVE_INFINITY;
    private double maxOutput = Double.POSITIVE_INFINITY;
    private double tolerance = 0.0;

    private final LongSupplier nanoClock;
    private boolean hasPrevTimestamp = false;
    private long prevTimestampNs = 0L;

    private boolean hasPrevSample = false;
    private double prevError = 0.0;
    private double prevMeasurement = 0.0;
    private double integralOutput = 0.0;

    private double lastError = 0.0;
    private double lastP = 0.0;
    private double lastI = 0.0;
    private double lastD = 0.0;
    private double lastOutput = 0.0;

    /**
     * Creates a PID controller backed by {@link System#nanoTime()}.
     *
     * @param kP proportional gain
     * @param kI integral gain
     * @param kD derivative gain
     */
    public PIDController(double kP, double kI, double kD) {
        this(kP, kI, kD, System::nanoTime);
    }

    /**
     * Creates a PID controller with an injectable nanosecond clock.
     *
     * @param kP        proportional gain
     * @param kI        integral gain
     * @param kD        derivative gain
     * @param nanoClock monotonic nanosecond clock supplier
     */
    public PIDController(double kP, double kI, double kD, LongSupplier nanoClock) {
        this.kP = Controller.sanitizeFinite(kP, 0.0);
        this.kI = Controller.sanitizeFinite(kI, 0.0);
        this.kD = Controller.sanitizeFinite(kD, 0.0);
        this.nanoClock = Objects.requireNonNull(nanoClock, "nanoClock must not be null");
        this.derivativeFilter = new LowPassFilter(0.0);
    }

    /**
     * Computes the PID control output using the configured nanosecond clock.
     *
     * <p>Integral and derivative updates are skipped on the first call or if the
     * elapsed time is non-positive or {@code >= 0.5 s} (loop stall guard).
     *
     * @param measurement current process variable reading
     * @param setpoint    desired target value
     * @return control output
     */
    @Override
    public double calculate(double measurement, double setpoint) {
        if (!Double.isFinite(measurement) || !Double.isFinite(setpoint)) {
            return 0.0;
        }
        long nowNs = nanoClock.getAsLong();
        double dtSec = 0.0;
        if (hasPrevTimestamp) {
            double rawDt = (nowNs - prevTimestampNs) * 1.0e-9;
            if (rawDt > MIN_DT_SEC && rawDt < MAX_CLOCK_DT_SEC) {
                dtSec = rawDt;
            }
        }
        prevTimestampNs = nowNs;
        hasPrevTimestamp = true;
        return compute(measurement, setpoint, dtSec);
    }

    /**
     * Computes the PID control output using an explicit time step in seconds.
     *
     * <p>If {@code dtSeconds} is non-finite or {@code <= 0.0}, integral and derivative
     * terms are skipped for this step while the proportional term still updates.
     *
     * @param measurement current process variable reading
     * @param setpoint    desired target value
     * @param dtSeconds   elapsed time step in seconds
     * @return control output
     */
    public double calculate(double measurement, double setpoint, double dtSeconds) {
        if (!Double.isFinite(measurement) || !Double.isFinite(setpoint)) {
            return 0.0;
        }
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > 0.0) ? dtSeconds : 0.0;
        return compute(measurement, setpoint, safeDt);
    }

    private double compute(double measurement, double setpoint, double dtSec) {
        double error = setpoint - measurement;
        if (continuousInput) {
            error = Controller.wrapError(error, minInput, maxInput);
        }
        lastError = error;

        double pTerm = kP * error;

        double iTerm;
        if (kI == 0.0 || Math.abs(error) > iZone) {
            integralOutput = 0.0;
            iTerm = 0.0;
        } else {
            if (dtSec > 0.0) {
                double candidate = integralOutput + (kI * error * dtSec);
                if (Double.isFinite(candidate)) {
                    integralOutput = clampIntegral(candidate);
                }
            } else {
                integralOutput = clampIntegral(integralOutput);
            }
            iTerm = integralOutput;
        }

        double dTerm = 0.0;
        if (hasPrevSample && dtSec > 0.0) {
            double rawDeriv;
            if (derivativeOnMeasurement) {
                double deltaMeas = measurement - prevMeasurement;
                if (continuousInput) {
                    deltaMeas = Controller.wrapError(deltaMeas, minInput, maxInput);
                }
                rawDeriv = -deltaMeas / dtSec;
            } else {
                double deltaErr = error - prevError;
                if (continuousInput) {
                    deltaErr = Controller.wrapError(deltaErr, minInput, maxInput);
                }
                rawDeriv = deltaErr / dtSec;
            }

            if (Double.isFinite(rawDeriv)) {
                double filteredDeriv;
                if (!derivativeFilterInitialized) {
                    derivativeFilter.reset(rawDeriv);
                    derivativeFilterInitialized = true;
                    filteredDeriv = rawDeriv;
                } else {
                    filteredDeriv = derivativeFilter.estimate(rawDeriv);
                }
                dTerm = kD * filteredDeriv;
            }
        }

        prevError = error;
        prevMeasurement = measurement;
        hasPrevSample = true;

        lastP = Controller.sanitizeFinite(pTerm, 0.0);
        lastI = Controller.sanitizeFinite(iTerm, 0.0);
        lastD = Controller.sanitizeFinite(dTerm, 0.0);

        double output = lastP + lastI + lastD;
        if (!Double.isFinite(output)) {
            output = 0.0;
        }
        if (Double.isFinite(minOutput) || Double.isFinite(maxOutput)) {
            output = DriveMath.clamp(output, minOutput, maxOutput);
        }
        lastOutput = output;
        return output;
    }

    private double clampIntegral(double value) {
        if (Double.isInfinite(maxIntegralOutput)) {
            return value;
        }
        return DriveMath.clamp(value, -maxIntegralOutput, maxIntegralOutput);
    }

    @Override
    public void reset() {
        hasPrevTimestamp = false;
        prevTimestampNs = 0L;
        hasPrevSample = false;
        prevError = 0.0;
        prevMeasurement = 0.0;
        integralOutput = 0.0;
        derivativeFilter.reset();
        derivativeFilterInitialized = false;
        lastError = 0.0;
        lastP = 0.0;
        lastI = 0.0;
        lastD = 0.0;
        lastOutput = 0.0;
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

    public boolean isContinuousInputEnabled() {
        return continuousInput;
    }

    /**
     * Sets inclusive output clamp bounds (may be {@code -Infinity} / {@code +Infinity} for unbounded).
     *
     * @param minOutput minimum allowed output
     * @param maxOutput maximum allowed output
     */
    public void setOutputRange(double minOutput, double maxOutput) {
        if (Double.isNaN(minOutput) || Double.isNaN(maxOutput) || minOutput > maxOutput) {
            throw new IllegalArgumentException(
                    "Output range must be non-NaN with minOutput <= maxOutput");
        }
        this.minOutput = minOutput;
        this.maxOutput = maxOutput;
    }

    /**
     * Updates {@code kP}, {@code kI}, and {@code kD} simultaneously.
     */
    public void setPID(double kP, double kI, double kD) {
        setKP(kP);
        setKI(kI);
        setKD(kD);
    }

    public double getKP() {
        return kP;
    }

    public void setKP(double kP) {
        this.kP = Controller.sanitizeFinite(kP, 0.0);
    }

    public double getKI() {
        return kI;
    }

    public void setKI(double kI) {
        this.kI = Controller.sanitizeFinite(kI, 0.0);
        if (this.kI == 0.0) {
            this.integralOutput = 0.0;
        }
    }

    public double getKD() {
        return kD;
    }

    public void setKD(double kD) {
        this.kD = Controller.sanitizeFinite(kD, 0.0);
    }

    public double getIZone() {
        return iZone;
    }

    /**
     * Sets the integral accumulation zone magnitude. Pass {@code Double.POSITIVE_INFINITY}
     * to disable zone limiting.
     */
    public void setIZone(double iZone) {
        if (Double.isNaN(iZone)) {
            this.iZone = Double.POSITIVE_INFINITY;
        } else {
            this.iZone = Math.max(0.0, iZone);
        }
    }

    public double getMaxIntegralOutput() {
        return maxIntegralOutput;
    }

    /**
     * Sets the maximum magnitude of the integral output contribution.
     * Pass {@code Double.POSITIVE_INFINITY} for unbounded integral output.
     */
    public void setMaxIntegralOutput(double maxIntegralOutput) {
        if (Double.isNaN(maxIntegralOutput)) {
            this.maxIntegralOutput = Double.POSITIVE_INFINITY;
        } else {
            this.maxIntegralOutput = Math.max(0.0, maxIntegralOutput);
            this.integralOutput = clampIntegral(this.integralOutput);
        }
    }

    public boolean isDerivativeOnMeasurement() {
        return derivativeOnMeasurement;
    }

    public void setDerivativeOnMeasurement(boolean derivativeOnMeasurement) {
        this.derivativeOnMeasurement = derivativeOnMeasurement;
    }

    public double getDerivativeFilterAlpha() {
        return derivativeFilter.getAlpha();
    }

    /**
     * Sets the derivative low-pass smoothing coefficient ({@code 0.0} = unfiltered,
     * higher values toward {@code 1.0} = stronger smoothing).
     */
    public void setDerivativeFilterAlpha(double derivativeFilterAlpha) {
        this.derivativeFilter.setAlpha(derivativeFilterAlpha);
    }

    public double getTolerance() {
        return tolerance;
    }

    public void setTolerance(double tolerance) {
        this.tolerance = Double.isFinite(tolerance) ? Math.max(0.0, tolerance) : 0.0;
    }

    public boolean atSetpoint() {
        return hasPrevSample && Math.abs(lastError) <= tolerance;
    }

    public double getLastError() {
        return lastError;
    }

    public double getLastP() {
        return lastP;
    }

    public double getLastI() {
        return lastI;
    }

    public double getLastD() {
        return lastD;
    }

    public double getLastOutput() {
        return lastOutput;
    }
}
