package com.alphire.alphalib.math.controller;

import com.alphire.alphalib.math.DriveMath;
import com.alphire.alphalib.math.controller.AlphaHybridConfig.ControlMode;
import com.alphire.alphalib.math.filter.Filter;
import com.alphire.alphalib.math.filter.LowPassFilter;

import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

/**
 * Generalized AlphaHybrid controller composing a {@link BangBang} high-error
 * controller, a physics-based {@link Feedforward} model, an in-range feedback
 * {@link Controller} (default {@link PIDController} or user-supplied), optional
 * measurement and battery {@link LowPassFilter}s, asymmetric slew-rate limiting,
 * coast-idle mode, and disturbance kick-forward pulses.
 *
 * <p>Supports three {@link ControlMode}s:
 * <ul>
 *     <li>{@link ControlMode#UNIDIRECTIONAL_VELOCITY}: flywheels/shooters with
 *         optional coast-overshoot band, reverse braking toggle, and zero-setpoint stop.</li>
 *     <li>{@link ControlMode#BIDIRECTIONAL_VELOCITY}: rollers, intakes, or wheels with
 *         signed {@code kS}/{@code kV} and symmetric Bang-Bang.</li>
 *     <li>{@link ControlMode#POSITION}: linear slides/elevators ({@code kG}), pivoting
 *         arms ({@code kCos}), and continuous-angle turrets.</li>
 * </ul>
 */
public class AlphaHybrid implements Controller {

    private static final double MIN_CLOCK_DT_SEC = 0.0005;
    private static final double MAX_CLOCK_DT_SEC = 0.5;
    private static final double FALLBACK_SLEW_DT_SEC = 0.020;

    /**
     * Active control phase reported by telemetry.
     */
    public enum ControlPhase {
        IDLE,
        BANG_BANG_POSITIVE,
        BANG_BANG_NEGATIVE,
        COAST_OVERSHOOT,
        IN_RANGE
    }

    private final ControlMode mode;
    private final BangBang bangBang;
    private final Feedforward feedforward;
    private final Controller feedbackController;
    private final PIDController defaultPid;

    private final Filter measurementFilter;
    private final LowPassFilter defaultMeasurementFilter;
    private boolean measurementFilterInitialized = false;

    private final LowPassFilter batteryFilter;
    private boolean batteryFilterInitialized = false;
    private final LowPassFilter rateDerivativeFilter;
    private boolean rateDerivInitialized = false;

    private final LongSupplier nanoClock;
    private DoubleSupplier batteryVoltageSupplier;

    private boolean useBatteryCompensation;
    private double nominalBatteryVoltage;
    private double minOutput;
    private double maxOutput;
    private double targetTolerance;
    private double targetChangeResetThreshold;
    private boolean stopAtZeroSetpoint;
    private boolean allowReverseBraking;
    private double configuredDecelThreshold;

    private boolean continuousInput;
    private double minInput;
    private double maxInput;

    private double forwardSlewRatePerSec;
    private double inversionSlewRatePerSec;

    private boolean enableKickForward;
    private double kickOutput;
    private double kickDurationSeconds;
    private double kickCooldownSeconds;
    private double kickDropRateThreshold;
    private double kickMinError;

    // Timing & state tracking
    private boolean hasPrevTimestamp = false;
    private long prevTimestampNs = 0L;
    private double elapsedSeconds = 0.0;
    private double lastDtSec = 0.0;

    private double rawMeasurement = 0.0;
    private double filteredMeasurement = 0.0;
    private boolean hasPrevFilteredMeasurement = false;
    private double prevFilteredMeasurement = 0.0;
    private double measurementDerivative = 0.0;

    private double filteredBatteryVoltage;
    private double lastBatteryVoltage;

    private boolean hasLastSetpoint = false;
    private double lastSetpoint = 0.0;
    private boolean reachedTarget = false;
    private boolean inIdleMode = false;
    private boolean inIdleCoastOvershoot = false;

    // Kick-forward state
    private boolean kickActive = false;
    private double kickStartTimeSec = 0.0;
    private double lastKickTriggerTimeSec = Double.NEGATIVE_INFINITY;
    private boolean lastTriggerActive = false;

    // Telemetry snapshot
    private ControlPhase currentPhase = ControlPhase.IDLE;
    private double lastError = 0.0;
    private double lastStaticOutput = 0.0;
    private double lastVelocityFFOutput = 0.0;
    private double lastGravityOutput = 0.0;
    private double lastFFOutput = 0.0;
    private double lastFeedbackOutput = 0.0;
    private double lastKickOutput = 0.0;
    private double lastRawDesiredOutput = 0.0;
    private double lastOutput = 0.0;
    private double lastOutputVoltage = 0.0;

    /**
     * Creates an {@link AlphaHybrid} controller from a validated {@link AlphaHybridConfig}.
     *
     * @param config configuration instance (validated before constructing components)
     */
    public AlphaHybrid(AlphaHybridConfig config) {
        Objects.requireNonNull(config, "config must not be null");
        config.validate();

        this.mode = config.mode.get();
        this.nanoClock = config.nanoClock.get() != null ? config.nanoClock.get() : System::nanoTime;
        this.batteryVoltageSupplier = config.batteryVoltageSupplier.get();

        this.useBatteryCompensation = config.useBatteryCompensation.get();
        this.nominalBatteryVoltage = config.nominalBatteryVoltage.get();
        this.filteredBatteryVoltage = this.nominalBatteryVoltage;
        this.lastBatteryVoltage = this.nominalBatteryVoltage;

        this.minOutput = config.minOutput.get();
        this.maxOutput = config.maxOutput.get();
        this.targetTolerance = config.targetTolerance.get();
        this.targetChangeResetThreshold = config.targetChangeResetThreshold.get();
        this.allowReverseBraking = config.allowReverseBraking.get();

        Boolean stopZero = config.stopAtZeroSetpoint.get();
        this.stopAtZeroSetpoint = stopZero != null
                ? stopZero
                : (this.mode == ControlMode.UNIDIRECTIONAL_VELOCITY);

        this.continuousInput = config.continuousInput.get();
        this.minInput = config.minInput.get();
        this.maxInput = config.maxInput.get();

        this.forwardSlewRatePerSec = config.forwardSlewRatePerSec.get();
        this.inversionSlewRatePerSec = config.inversionSlewRatePerSec.get();

        this.enableKickForward = config.enableKickForward.get();
        this.kickOutput = config.kickOutput.get();
        this.kickDurationSeconds = config.kickDurationSeconds.get();
        this.kickCooldownSeconds = config.kickCooldownSeconds.get();
        this.kickDropRateThreshold = config.kickDropRateThreshold.get();
        this.kickMinError = config.kickMinError.get();

        double threshold = config.bangBangThreshold.get();
        Double decelCfg = config.bangBangDecelThreshold.get();
        this.configuredDecelThreshold = decelCfg != null
                ? decelCfg
                : (this.mode == ControlMode.UNIDIRECTIONAL_VELOCITY ? threshold * 3.0 : threshold);
        double effectiveDecel = resolveEffectiveDecelThreshold(threshold, this.configuredDecelThreshold);

        this.bangBang = BangBang.bidirectionalWithCoast(
                config.bangBangHighOutput.get(),
                config.bangBangLowOutput.get(),
                config.coastOutput.get(),
                threshold,
                effectiveDecel,
                config.bangBangHysteresis.get()
        );
        if (this.continuousInput) {
            this.bangBang.enableContinuousInput(this.minInput, this.maxInput);
        }

        this.feedforward = new Feedforward(
                config.kS.get(),
                config.kV.get(),
                config.kA.get(),
                config.kG.get(),
                config.kCos.get()
        );
        this.feedforward.setAngleToRadiansScale(config.angleToRadiansScale.get());
        this.feedforward.setAngleOffsetRadians(config.angleOffsetRadians.get());

        Controller customFeedback = config.feedbackController.get();
        if (customFeedback != null) {
            this.feedbackController = customFeedback;
            this.defaultPid = null;
        } else {
            PIDController pid = new PIDController(
                    config.kP.get(),
                    config.kI.get(),
                    config.kD.get(),
                    this.nanoClock
            );
            pid.setIZone(config.iZone.get());
            pid.setMaxIntegralOutput(config.maxIntegralOutput.get());
            pid.setDerivativeFilterAlpha(config.derivativeFilterAlpha.get());
            pid.setDerivativeOnMeasurement(config.derivativeOnMeasurement.get());
            pid.setTolerance(this.targetTolerance);
            if (this.continuousInput) {
                pid.enableContinuousInput(this.minInput, this.maxInput);
            }
            this.defaultPid = pid;
            this.feedbackController = pid;
        }

        Filter customFilter = config.measurementFilter.get();
        if (customFilter != null) {
            this.measurementFilter = customFilter;
            this.defaultMeasurementFilter = null;
        } else {
            LowPassFilter lpf = new LowPassFilter(config.measurementFilterAlpha.get());
            this.defaultMeasurementFilter = lpf;
            this.measurementFilter = lpf;
        }

        this.batteryFilter = new LowPassFilter(config.batteryFilterAlpha.get());
        this.rateDerivativeFilter = new LowPassFilter(config.rateDerivativeFilterAlpha.get());
    }

    /**
     * Creates an {@link AlphaHybrid} controller configured via a lambda DSL.
     *
     * @param configurator callback configuring a new {@link AlphaHybridConfig}
     */
    public AlphaHybrid(Consumer<AlphaHybridConfig> configurator) {
        this(new AlphaHybridConfig(configurator));
    }

    /** Creates an {@link AlphaHybrid} configured with the flywheel preset. */
    public static AlphaHybrid flywheel(double kS, double kV, double kP, double bangBangThreshold) {
        return new AlphaHybrid(AlphaHybridConfig.flywheel(kS, kV, kP, bangBangThreshold));
    }

    /** Creates an {@link AlphaHybrid} configured with a customized flywheel preset. */
    public static AlphaHybrid flywheel(
            double kS, double kV, double kP, double bangBangThreshold, Consumer<AlphaHybridConfig> customizer) {
        return new AlphaHybrid(AlphaHybridConfig.flywheel(kS, kV, kP, bangBangThreshold, customizer));
    }

    /** Creates an {@link AlphaHybrid} configured with the bidirectional velocity preset. */
    public static AlphaHybrid bidirectionalVelocity(
            double kS, double kV, double kP, double bangBangThreshold) {
        return new AlphaHybrid(AlphaHybridConfig.bidirectionalVelocity(kS, kV, kP, bangBangThreshold));
    }

    /** Creates an {@link AlphaHybrid} configured with a customized bidirectional velocity preset. */
    public static AlphaHybrid bidirectionalVelocity(
            double kS, double kV, double kP, double bangBangThreshold, Consumer<AlphaHybridConfig> customizer) {
        return new AlphaHybrid(AlphaHybridConfig.bidirectionalVelocity(kS, kV, kP, bangBangThreshold, customizer));
    }

    /** Creates an {@link AlphaHybrid} configured with the elevator/slide position preset. */
    public static AlphaHybrid elevator(
            double kS, double kG, double kP, double kD, double bangBangThreshold) {
        return new AlphaHybrid(AlphaHybridConfig.elevator(kS, kG, kP, kD, bangBangThreshold));
    }

    /** Creates an {@link AlphaHybrid} configured with a customized elevator/slide position preset. */
    public static AlphaHybrid elevator(
            double kS, double kG, double kP, double kD, double bangBangThreshold,
            Consumer<AlphaHybridConfig> customizer) {
        return new AlphaHybrid(AlphaHybridConfig.elevator(kS, kG, kP, kD, bangBangThreshold, customizer));
    }

    /** Creates an {@link AlphaHybrid} configured with the pivoting arm position preset. */
    public static AlphaHybrid arm(
            double kS, double kCos, double kP, double kD, double bangBangThreshold) {
        return new AlphaHybrid(AlphaHybridConfig.arm(kS, kCos, kP, kD, bangBangThreshold));
    }

    /** Creates an {@link AlphaHybrid} configured with a customized pivoting arm position preset. */
    public static AlphaHybrid arm(
            double kS, double kCos, double kP, double kD, double bangBangThreshold,
            Consumer<AlphaHybridConfig> customizer) {
        return new AlphaHybrid(AlphaHybridConfig.arm(kS, kCos, kP, kD, bangBangThreshold, customizer));
    }

    /** Creates an {@link AlphaHybrid} configured with the continuous-angle turret preset. */
    public static AlphaHybrid turret(
            double kS, double kP, double kD, double bangBangThreshold, double minAngle, double maxAngle) {
        return new AlphaHybrid(AlphaHybridConfig.turret(kS, kP, kD, bangBangThreshold, minAngle, maxAngle));
    }

    /** Creates an {@link AlphaHybrid} configured with a customized continuous-angle turret preset. */
    public static AlphaHybrid turret(
            double kS, double kP, double kD, double bangBangThreshold, double minAngle, double maxAngle,
            Consumer<AlphaHybridConfig> customizer) {
        return new AlphaHybrid(AlphaHybridConfig.turret(
                kS, kP, kD, bangBangThreshold, minAngle, maxAngle, customizer));
    }

    @Override
    public double calculate(double measurement, double setpoint) {
        return calculateInternal(measurement, setpoint, Double.NaN, Double.NaN);
    }

    /**
     * Computes the control output with an explicit battery voltage reading (in volts).
     */
    public double calculate(double measurement, double setpoint, double batteryVoltage) {
        return calculateInternal(measurement, setpoint, batteryVoltage, Double.NaN);
    }

    /**
     * Computes the control output with explicit battery voltage and time step (in seconds).
     */
    public double calculate(double measurement, double setpoint, double batteryVoltage, double dtSeconds) {
        return calculateInternal(measurement, setpoint, batteryVoltage, dtSeconds);
    }

    /**
     * Computes low-energy idle output without Bang-Bang spin-up or reverse braking.
     * Lets the mechanism coast down from speeds above {@code setpoint + tolerance} and applies
     * only baseline feedforward inside the {@code +/- tolerance} deadband.
     */
    public double calculateIdle(double measurement, double setpoint, double tolerance) {
        return calculateIdleInternal(measurement, setpoint, tolerance, Double.NaN, Double.NaN);
    }

    /**
     * Computes low-energy idle output with an explicit battery voltage reading (in volts).
     */
    public double calculateIdle(
            double measurement, double setpoint, double tolerance, double batteryVoltage) {
        return calculateIdleInternal(measurement, setpoint, tolerance, batteryVoltage, Double.NaN);
    }

    /**
     * Computes low-energy idle output with explicit battery voltage and time step (in seconds).
     */
    public double calculateIdle(
            double measurement, double setpoint, double tolerance, double batteryVoltage, double dtSeconds) {
        return calculateIdleInternal(measurement, setpoint, tolerance, batteryVoltage, dtSeconds);
    }

    private double calculateInternal(
            double measurement, double setpoint, double batteryVoltage, double dtSeconds) {
        if (!Double.isFinite(measurement) || !Double.isFinite(setpoint)) {
            return 0.0;
        }
        if (stopAtZeroSetpoint && setpoint <= 0.0) {
            reset();
            return 0.0;
        }

        boolean useBatteryForCall = useBatteryCompensation
                || (Double.isFinite(batteryVoltage) && batteryVoltage > 1.0);
        if (useBatteryForCall) {
            updateBatteryFilter(batteryVoltage);
        }

        double dtSec = advanceTimeAndFilterMeasurement(measurement, dtSeconds);

        if (inIdleMode || shouldResetForTargetJump(setpoint)) {
            inIdleMode = false;
            inIdleCoastOvershoot = false;
            reachedTarget = false;
            bangBang.reset();
            feedbackController.reset();
            lastSetpoint = setpoint;
            hasLastSetpoint = true;
        }

        double error = computeError(filteredMeasurement, setpoint);
        lastError = error;

        if (Math.abs(error) <= targetTolerance) {
            reachedTarget = true;
        }

        updateKickForward(error);
        computeFeedforwardTerms(setpoint, error);

        bangBang.calculate(filteredMeasurement, setpoint);
        BangBang.State bbState = bangBang.getState();

        double rawDesiredOutput;
        if (bbState == BangBang.State.HIGH) {
            feedbackController.reset();
            lastFeedbackOutput = 0.0;
            lastKickOutput = 0.0;
            currentPhase = ControlPhase.BANG_BANG_POSITIVE;
            rawDesiredOutput = DriveMath.clamp(bangBang.getHighOutput(), minOutput, maxOutput);
        } else if (bbState == BangBang.State.LOW) {
            feedbackController.reset();
            lastFeedbackOutput = 0.0;
            lastKickOutput = 0.0;
            currentPhase = ControlPhase.BANG_BANG_NEGATIVE;
            rawDesiredOutput = DriveMath.clamp(bangBang.getLowOutput(), minOutput, maxOutput);
        } else if (bbState == BangBang.State.COAST) {
            feedbackController.reset();
            lastFeedbackOutput = 0.0;
            lastKickOutput = 0.0;
            currentPhase = ControlPhase.COAST_OVERSHOOT;
            rawDesiredOutput = DriveMath.clamp(bangBang.getCoastOutput(), minOutput, maxOutput);
        } else {
            double feedbackOut;
            if (defaultPid != null) {
                feedbackOut = defaultPid.calculate(filteredMeasurement, setpoint, dtSec);
            } else {
                feedbackOut = feedbackController.calculateSafe(filteredMeasurement, setpoint);
            }
            lastFeedbackOutput = Controller.sanitizeFinite(feedbackOut, 0.0);
            lastKickOutput = (enableKickForward && kickActive) ? kickOutput : 0.0;

            double rawCommand = lastFFOutput + lastFeedbackOutput + lastKickOutput;
            double normalized = useBatteryForCall
                    ? (rawCommand / filteredBatteryVoltage)
                    : rawCommand;

            if (mode == ControlMode.UNIDIRECTIONAL_VELOCITY && normalized <= 0.0) {
                currentPhase = ControlPhase.COAST_OVERSHOOT;
                rawDesiredOutput = 0.0;
            } else {
                currentPhase = ControlPhase.IN_RANGE;
                double lower = (mode == ControlMode.UNIDIRECTIONAL_VELOCITY)
                        ? Math.max(0.0, minOutput)
                        : minOutput;
                if (lower > maxOutput) {
                    lower = minOutput;
                }
                rawDesiredOutput = DriveMath.clamp(normalized, lower, maxOutput);
            }
        }

        lastRawDesiredOutput = rawDesiredOutput;
        lastOutput = applySlewRateLimit(rawDesiredOutput, dtSec);
        lastOutputVoltage = useBatteryForCall
                ? (lastOutput * filteredBatteryVoltage)
                : (lastOutput * nominalBatteryVoltage);
        return lastOutput;
    }

    private double calculateIdleInternal(
            double measurement,
            double setpoint,
            double tolerance,
            double batteryVoltage,
            double dtSeconds) {
        if (!Double.isFinite(measurement) || !Double.isFinite(setpoint)) {
            return 0.0;
        }
        if (stopAtZeroSetpoint && setpoint <= 0.0) {
            reset();
            return 0.0;
        }

        boolean useBatteryForCall = useBatteryCompensation
                || (Double.isFinite(batteryVoltage) && batteryVoltage > 1.0);
        if (useBatteryForCall) {
            updateBatteryFilter(batteryVoltage);
        }

        double dtSec = advanceTimeAndFilterMeasurement(measurement, dtSeconds);
        double safeTol = (Double.isFinite(tolerance) && tolerance >= 0.0) ? tolerance : 0.0;

        boolean enteringIdle = !inIdleMode || shouldResetForTargetJump(setpoint);
        if (enteringIdle) {
            inIdleMode = true;
            reachedTarget = false;
            bangBang.reset();
            feedbackController.reset();
            double initialError = computeError(filteredMeasurement, setpoint);
            inIdleCoastOvershoot = (initialError < 0.0);
            lastSetpoint = setpoint;
            hasLastSetpoint = true;
        }
        kickActive = false;

        double error = computeError(filteredMeasurement, setpoint);
        lastError = error;

        if (Math.abs(error) <= safeTol) {
            reachedTarget = true;
        }

        if (error < -safeTol) {
            inIdleCoastOvershoot = true;
        } else if (inIdleCoastOvershoot && error >= 0.0) {
            inIdleCoastOvershoot = false;
        }

        computeFeedforwardTerms(setpoint, error);
        lastKickOutput = 0.0;

        double rawDesiredOutput;
        if (inIdleCoastOvershoot) {
            lastFeedbackOutput = 0.0;
            currentPhase = ControlPhase.COAST_OVERSHOOT;
            rawDesiredOutput = DriveMath.clamp(bangBang.getCoastOutput(), minOutput, maxOutput);
        } else {
            double feedbackOut = 0.0;
            if (error > safeTol) {
                if (defaultPid != null) {
                    feedbackOut = defaultPid.calculate(filteredMeasurement, setpoint, dtSec);
                } else {
                    feedbackOut = feedbackController.calculateSafe(filteredMeasurement, setpoint);
                }
            }
            lastFeedbackOutput = Controller.sanitizeFinite(feedbackOut, 0.0);

            double rawCommand = lastFFOutput + lastFeedbackOutput;
            double normalized = useBatteryForCall
                    ? (rawCommand / filteredBatteryVoltage)
                    : rawCommand;

            if (mode == ControlMode.UNIDIRECTIONAL_VELOCITY && normalized <= 0.0) {
                currentPhase = ControlPhase.COAST_OVERSHOOT;
                rawDesiredOutput = 0.0;
            } else {
                currentPhase = ControlPhase.IN_RANGE;
                double lower = (mode == ControlMode.UNIDIRECTIONAL_VELOCITY)
                        ? Math.max(0.0, minOutput)
                        : minOutput;
                if (lower > maxOutput) {
                    lower = minOutput;
                }
                rawDesiredOutput = DriveMath.clamp(normalized, lower, maxOutput);
            }
        }

        lastRawDesiredOutput = rawDesiredOutput;
        lastOutput = applySlewRateLimit(rawDesiredOutput, dtSec);
        lastOutputVoltage = useBatteryForCall
                ? (lastOutput * filteredBatteryVoltage)
                : (lastOutput * nominalBatteryVoltage);
        return lastOutput;
    }

    /**
     * Triggers a disturbance kick-forward pulse starting immediately.
     */
    public void triggerKick() {
        kickActive = true;
        kickStartTimeSec = elapsedSeconds;
        lastKickTriggerTimeSec = elapsedSeconds;
    }

    /**
     * Tracks an external trigger signal (such as a feeder or intake motor) and fires a
     * kick-forward pulse on the rising edge when kick-forward is enabled.
     *
     * @param active whether the external disturbance trigger is currently active
     */
    public void updateTriggerState(boolean active) {
        if (enableKickForward && active && !lastTriggerActive) {
            triggerKick();
        }
        lastTriggerActive = active;
    }

    @Override
    public void reset() {
        bangBang.reset();
        feedbackController.reset();
        if (defaultMeasurementFilter != null) {
            defaultMeasurementFilter.reset();
        }
        measurementFilterInitialized = false;
        batteryFilter.reset();
        batteryFilterInitialized = false;
        rateDerivativeFilter.reset();
        rateDerivInitialized = false;

        hasPrevTimestamp = false;
        prevTimestampNs = 0L;
        elapsedSeconds = 0.0;
        lastDtSec = 0.0;

        rawMeasurement = 0.0;
        filteredMeasurement = 0.0;
        hasPrevFilteredMeasurement = false;
        prevFilteredMeasurement = 0.0;
        measurementDerivative = 0.0;

        filteredBatteryVoltage = nominalBatteryVoltage;
        lastBatteryVoltage = nominalBatteryVoltage;

        hasLastSetpoint = false;
        lastSetpoint = 0.0;
        reachedTarget = false;
        inIdleMode = false;
        inIdleCoastOvershoot = false;

        kickActive = false;
        kickStartTimeSec = 0.0;
        lastKickTriggerTimeSec = Double.NEGATIVE_INFINITY;
        lastTriggerActive = false;

        currentPhase = ControlPhase.IDLE;
        lastError = 0.0;
        lastStaticOutput = 0.0;
        lastVelocityFFOutput = 0.0;
        lastGravityOutput = 0.0;
        lastFFOutput = 0.0;
        lastFeedbackOutput = 0.0;
        lastKickOutput = 0.0;
        lastRawDesiredOutput = 0.0;
        lastOutput = 0.0;
        lastOutputVoltage = 0.0;
    }

    private void updateBatteryFilter(double explicitVoltage) {
        double safeBatteryV = resolveBatteryVoltage(explicitVoltage);
        lastBatteryVoltage = safeBatteryV;
        if (!batteryFilterInitialized) {
            batteryFilter.reset(safeBatteryV);
            batteryFilterInitialized = true;
            filteredBatteryVoltage = safeBatteryV;
        } else {
            filteredBatteryVoltage = batteryFilter.estimate(safeBatteryV);
        }
        if (!Double.isFinite(filteredBatteryVoltage) || filteredBatteryVoltage <= 1.0) {
            filteredBatteryVoltage = nominalBatteryVoltage;
        }
    }

    private double resolveBatteryVoltage(double explicitVoltage) {
        if (Double.isFinite(explicitVoltage) && explicitVoltage > 1.0) {
            return explicitVoltage;
        }
        if (batteryVoltageSupplier != null) {
            double supplied = batteryVoltageSupplier.getAsDouble();
            if (Double.isFinite(supplied) && supplied > 1.0) {
                return supplied;
            }
        }
        return nominalBatteryVoltage;
    }

    private double advanceTimeAndFilterMeasurement(double measurement, double explicitDtSeconds) {
        double dtSec = 0.0;
        if (!Double.isNaN(explicitDtSeconds)) {
            if (Double.isFinite(explicitDtSeconds) && explicitDtSeconds > 0.0) {
                dtSec = explicitDtSeconds;
                elapsedSeconds += dtSec;
            }
            hasPrevTimestamp = false;
        } else {
            long nowNs = nanoClock.getAsLong();
            if (hasPrevTimestamp) {
                double rawDt = (nowNs - prevTimestampNs) * 1.0e-9;
                if (rawDt > 0.0) {
                    elapsedSeconds += rawDt;
                }
                if (rawDt > MIN_CLOCK_DT_SEC && rawDt < MAX_CLOCK_DT_SEC) {
                    dtSec = rawDt;
                }
            }
            prevTimestampNs = nowNs;
            hasPrevTimestamp = true;
        }
        lastDtSec = dtSec;

        rawMeasurement = measurement;
        if (defaultMeasurementFilter != null) {
            if (!measurementFilterInitialized) {
                defaultMeasurementFilter.reset(measurement);
                measurementFilterInitialized = true;
                filteredMeasurement = measurement;
            } else {
                filteredMeasurement = defaultMeasurementFilter.estimate(measurement);
            }
        } else {
            filteredMeasurement = measurementFilter.estimateSafe(measurement);
        }

        if (!hasPrevFilteredMeasurement) {
            prevFilteredMeasurement = filteredMeasurement;
            hasPrevFilteredMeasurement = true;
            measurementDerivative = 0.0;
        } else if (dtSec > 0.0) {
            double delta = filteredMeasurement - prevFilteredMeasurement;
            if (continuousInput) {
                delta = Controller.wrapError(delta, minInput, maxInput);
            }
            double rawDeriv = delta / dtSec;
            if (Double.isFinite(rawDeriv)) {
                if (!rateDerivInitialized) {
                    rateDerivativeFilter.reset(rawDeriv);
                    rateDerivInitialized = true;
                    measurementDerivative = rawDeriv;
                } else {
                    measurementDerivative = rateDerivativeFilter.estimate(rawDeriv);
                }
            }
            prevFilteredMeasurement = filteredMeasurement;
        } else {
            prevFilteredMeasurement = filteredMeasurement;
        }

        return dtSec;
    }

    private boolean shouldResetForTargetJump(double setpoint) {
        if (!hasLastSetpoint) {
            return true;
        }
        if (targetChangeResetThreshold <= 0.0) {
            return false;
        }
        double diff = continuousInput
                ? Controller.wrapError(setpoint - lastSetpoint, minInput, maxInput)
                : (setpoint - lastSetpoint);
        return Math.abs(diff) > targetChangeResetThreshold;
    }

    private double computeError(double measurement, double setpoint) {
        double error = setpoint - measurement;
        if (continuousInput) {
            error = Controller.wrapError(error, minInput, maxInput);
        }
        return error;
    }

    private void updateKickForward(double error) {
        if (enableKickForward && lastTriggerActive && !kickActive && reachedTarget) {
            boolean cooldownReady = (elapsedSeconds - lastKickTriggerTimeSec) >= kickCooldownSeconds;
            if (cooldownReady
                    && measurementDerivative <= -kickDropRateThreshold
                    && error > kickMinError) {
                triggerKick();
            }
        }
        if (kickActive && (elapsedSeconds - kickStartTimeSec) >= kickDurationSeconds) {
            kickActive = false;
        }
    }

    private void computeFeedforwardTerms(double setpoint, double error) {
        if (mode == ControlMode.POSITION) {
            lastStaticOutput = (Math.abs(error) > targetTolerance)
                    ? feedforward.calculateStatic(error)
                    : 0.0;
            lastVelocityFFOutput = 0.0;
            lastGravityOutput = feedforward.calculateGravity(filteredMeasurement);
        } else {
            lastStaticOutput = feedforward.calculateStatic(setpoint);
            lastVelocityFFOutput = feedforward.calculateVelocity(setpoint);
            lastGravityOutput = feedforward.calculateGravity(filteredMeasurement);
        }
        lastFFOutput = Controller.sanitizeFinite(
                lastStaticOutput + lastVelocityFFOutput + lastGravityOutput, 0.0);
    }

    private double applySlewRateLimit(double rawDesiredOutput, double dtSec) {
        double effectiveDt = (dtSec > MIN_CLOCK_DT_SEC && dtSec < MAX_CLOCK_DT_SEC)
                ? dtSec
                : FALLBACK_SLEW_DT_SEC;

        boolean involvesInversion = (mode == ControlMode.UNIDIRECTIONAL_VELOCITY)
                ? (rawDesiredOutput < 0.0 || lastOutput < 0.0)
                : (rawDesiredOutput * lastOutput < 0.0);

        double lowerBound = (mode == ControlMode.UNIDIRECTIONAL_VELOCITY && !allowReverseBraking)
                ? Math.max(0.0, minOutput)
                : minOutput;
        if (lowerBound > maxOutput) {
            lowerBound = minOutput;
        }

        if (involvesInversion && inversionSlewRatePerSec > 0.0) {
            double maxDelta = inversionSlewRatePerSec * effectiveDt;
            double delta = DriveMath.clamp(rawDesiredOutput - lastOutput, -maxDelta, maxDelta);
            return DriveMath.clamp(lastOutput + delta, lowerBound, maxOutput);
        }

        if (!involvesInversion && forwardSlewRatePerSec > 0.0) {
            double maxDelta = forwardSlewRatePerSec * effectiveDt;
            double delta = DriveMath.clamp(rawDesiredOutput - lastOutput, -maxDelta, maxDelta);
            return DriveMath.clamp(lastOutput + delta, lowerBound, maxOutput);
        }

        return DriveMath.clamp(rawDesiredOutput, lowerBound, maxOutput);
    }

    private double resolveEffectiveDecelThreshold(double threshold, double decelThreshold) {
        if (mode == ControlMode.UNIDIRECTIONAL_VELOCITY && !allowReverseBraking) {
            return Double.POSITIVE_INFINITY;
        }
        return decelThreshold;
    }

    // ---- Component accessors ----

    public ControlMode getMode() {
        return mode;
    }

    public BangBang getBangBang() {
        return bangBang;
    }

    public Feedforward getFeedforward() {
        return feedforward;
    }

    public Controller getFeedbackController() {
        return feedbackController;
    }

    public Filter getMeasurementFilter() {
        return measurementFilter;
    }

    public LowPassFilter getBatteryFilter() {
        return batteryFilter;
    }

    // ---- Runtime live-tuning setters ----

    public void setKS(double kS) {
        feedforward.setKS(kS);
    }

    public void setKV(double kV) {
        feedforward.setKV(kV);
    }

    public void setKA(double kA) {
        feedforward.setKA(kA);
    }

    public void setKG(double kG) {
        feedforward.setKG(kG);
    }

    public void setKCos(double kCos) {
        feedforward.setKCos(kCos);
    }

    public void setAngleToRadiansScale(double scale) {
        feedforward.setAngleToRadiansScale(scale);
    }

    public void setAngleOffsetRadians(double offsetRadians) {
        feedforward.setAngleOffsetRadians(offsetRadians);
    }

    public void setKP(double kP) {
        if (defaultPid != null) {
            defaultPid.setKP(kP);
        }
    }

    public void setKI(double kI) {
        if (defaultPid != null) {
            defaultPid.setKI(kI);
        }
    }

    public void setKD(double kD) {
        if (defaultPid != null) {
            defaultPid.setKD(kD);
        }
    }

    public void setIZone(double iZone) {
        if (defaultPid != null) {
            defaultPid.setIZone(iZone);
        }
    }

    public void setMaxIntegralOutput(double maxIntegralOutput) {
        if (defaultPid != null) {
            defaultPid.setMaxIntegralOutput(maxIntegralOutput);
        }
    }

    public void setBangBangThreshold(double threshold) {
        bangBang.setTolerance(threshold);
    }

    public void setBangBangDecelThreshold(double decelThreshold) {
        if (Double.isNaN(decelThreshold) || decelThreshold >= 0.0) {
            this.configuredDecelThreshold = decelThreshold;
            bangBang.setDecelTolerance(resolveEffectiveDecelThreshold(
                    bangBang.getTolerance(), this.configuredDecelThreshold));
        }
    }

    public void setBangBangHysteresis(double hysteresis) {
        bangBang.setHysteresis(hysteresis);
    }

    public void setAllowReverseBraking(boolean allowReverseBraking) {
        this.allowReverseBraking = allowReverseBraking;
        bangBang.setDecelTolerance(resolveEffectiveDecelThreshold(
                bangBang.getTolerance(), this.configuredDecelThreshold));
    }

    public void setForwardSlewRatePerSec(double forwardSlewRatePerSec) {
        if (Double.isFinite(forwardSlewRatePerSec)) {
            this.forwardSlewRatePerSec = Math.max(0.0, forwardSlewRatePerSec);
        }
    }

    public void setInversionSlewRatePerSec(double inversionSlewRatePerSec) {
        if (Double.isFinite(inversionSlewRatePerSec)) {
            this.inversionSlewRatePerSec = Math.max(0.0, inversionSlewRatePerSec);
        }
    }

    public void setMeasurementFilterAlpha(double alpha) {
        if (defaultMeasurementFilter != null) {
            defaultMeasurementFilter.setAlpha(alpha);
        }
    }

    public void setBatteryFilterAlpha(double alpha) {
        batteryFilter.setAlpha(alpha);
    }

    public void setTargetTolerance(double targetTolerance) {
        if (Double.isFinite(targetTolerance)) {
            this.targetTolerance = Math.max(0.0, targetTolerance);
            if (defaultPid != null) {
                defaultPid.setTolerance(this.targetTolerance);
            }
        }
    }

    public void setTargetChangeResetThreshold(double threshold) {
        if (Double.isFinite(threshold)) {
            this.targetChangeResetThreshold = Math.max(0.0, threshold);
        }
    }

    public void setUseBatteryCompensation(boolean useBatteryCompensation) {
        this.useBatteryCompensation = useBatteryCompensation;
    }

    public void setBatteryVoltageSupplier(DoubleSupplier batteryVoltageSupplier) {
        this.batteryVoltageSupplier = batteryVoltageSupplier;
    }

    public void setOutputRange(double minOutput, double maxOutput) {
        if (Double.isFinite(minOutput) && Double.isFinite(maxOutput) && minOutput <= maxOutput) {
            this.minOutput = minOutput;
            this.maxOutput = maxOutput;
        }
    }

    public void setEnableKickForward(boolean enableKickForward) {
        this.enableKickForward = enableKickForward;
        if (!enableKickForward) {
            this.kickActive = false;
        }
    }

    public void setKickOutput(double kickOutput) {
        if (Double.isFinite(kickOutput)) {
            this.kickOutput = kickOutput;
        }
    }

    public void setKickDurationSeconds(double kickDurationSeconds) {
        if (Double.isFinite(kickDurationSeconds)) {
            this.kickDurationSeconds = Math.max(0.0, kickDurationSeconds);
        }
    }

    public void setKickCooldownSeconds(double kickCooldownSeconds) {
        if (Double.isFinite(kickCooldownSeconds)) {
            this.kickCooldownSeconds = Math.max(0.0, kickCooldownSeconds);
        }
    }

    public void setKickDropRateThreshold(double kickDropRateThreshold) {
        if (Double.isFinite(kickDropRateThreshold)) {
            this.kickDropRateThreshold = Math.max(0.0, kickDropRateThreshold);
        }
    }

    public void setKickMinError(double kickMinError) {
        if (Double.isFinite(kickMinError)) {
            this.kickMinError = Math.max(0.0, kickMinError);
        }
    }

    // ---- Telemetry getters ----

    public ControlPhase getCurrentPhase() {
        return currentPhase;
    }

    public double getRawMeasurement() {
        return rawMeasurement;
    }

    public double getFilteredMeasurement() {
        return filteredMeasurement;
    }

    public double getMeasurementDerivative() {
        return measurementDerivative;
    }

    public double getLastDtSec() {
        return lastDtSec;
    }

    public double getLastError() {
        return lastError;
    }

    public double getLastSetpoint() {
        return lastSetpoint;
    }

    public boolean isReachedTarget() {
        return reachedTarget;
    }

    public boolean isKickActive() {
        return enableKickForward && kickActive;
    }

    public boolean isInBangBang() {
        return currentPhase == ControlPhase.BANG_BANG_POSITIVE
                || currentPhase == ControlPhase.BANG_BANG_NEGATIVE;
    }

    public double getLastStaticOutput() {
        return lastStaticOutput;
    }

    public double getLastVelocityFFOutput() {
        return lastVelocityFFOutput;
    }

    public double getLastGravityOutput() {
        return lastGravityOutput;
    }

    public double getLastFFOutput() {
        return lastFFOutput;
    }

    public double getLastFeedbackOutput() {
        return lastFeedbackOutput;
    }

    public double getLastKickOutput() {
        return lastKickOutput;
    }

    public double getLastBatteryVoltage() {
        return lastBatteryVoltage;
    }

    public double getFilteredBatteryVoltage() {
        return filteredBatteryVoltage;
    }

    public double getLastRawDesiredOutput() {
        return lastRawDesiredOutput;
    }

    public double getLastOutput() {
        return lastOutput;
    }

    public double getLastOutputVoltage() {
        return lastOutputVoltage;
    }

    public boolean isAllowReverseBraking() {
        return allowReverseBraking;
    }

    public double getForwardSlewRatePerSec() {
        return forwardSlewRatePerSec;
    }

    public double getInversionSlewRatePerSec() {
        return inversionSlewRatePerSec;
    }

    public double getTargetTolerance() {
        return targetTolerance;
    }
}
