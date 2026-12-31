package com.alphire.alphalib.math.controller;

import com.alphire.alphalib.drive.config.ConfigValue;
import com.alphire.alphalib.math.filter.Filter;

import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

/**
 * Lambda-DSL configuration for {@link AlphaHybrid}, matching AlphaLib's drivetrain
 * configuration style ({@code MecanumConfig}, {@code TankConfig}, {@code HDriveConfig}).
 *
 * <pre>{@code
 * AlphaHybrid shooter = new AlphaHybrid(AlphaHybridConfig.flywheel(0.60, 0.00196, 0.0013, 80.0, c -> {
 *     c.targetTolerance.set(75.0);
 *     c.batteryVoltageSupplier.set(robot::getBatteryVoltage);
 * }));
 * }</pre>
 *
 * <p>All low-pass filter coefficients follow AlphaLib's
 * {@link com.alphire.alphalib.math.filter.LowPassFilter} convention: {@code 0.0} is
 * pass-through (no smoothing) and values closer to {@code 1.0} produce stronger smoothing.
 */
public class AlphaHybridConfig {

    /**
     * Operating mode controlling feedforward semantics, zero-setpoint stopping,
     * and slew-rate inversion detection.
     */
    public enum ControlMode {
        /** Unidirectional velocity control (e.g., shooter/flywheel) with optional coast band. */
        UNIDIRECTIONAL_VELOCITY,
        /** Bidirectional velocity control (e.g., rollers, drivetrain wheels, intake). */
        BIDIRECTIONAL_VELOCITY,
        /** Position control (e.g., slides/elevators with {@code kG}, arms with {@code kCos}, turrets). */
        POSITION
    }

    /** Control mode for feedforward and output behavior. */
    public final ConfigValue<ControlMode> mode = new ConfigValue<>(ControlMode.UNIDIRECTIONAL_VELOCITY);

    // Feedforward gains
    /** Static friction feedforward gain. */
    public final ConfigValue<Double> kS = new ConfigValue<>(0.0);
    /** Velocity feedforward gain (output per unit velocity). */
    public final ConfigValue<Double> kV = new ConfigValue<>(0.0);
    /** Acceleration feedforward gain (output per unit acceleration). */
    public final ConfigValue<Double> kA = new ConfigValue<>(0.0);
    /** Constant gravity compensation gain (elevators / linear slides). */
    public final ConfigValue<Double> kG = new ConfigValue<>(0.0);
    /** Cosine gravity compensation gain (pivoting arms). */
    public final ConfigValue<Double> kCos = new ConfigValue<>(0.0);
    /** Multiplier converting position units into radians before evaluating {@code cos(...)}. */
    public final ConfigValue<Double> angleToRadiansScale = new ConfigValue<>(1.0);
    /** Angle offset in radians added before evaluating {@code cos(angle * scale + offset)}. */
    public final ConfigValue<Double> angleOffsetRadians = new ConfigValue<>(0.0);

    // Feedback gains & optional custom controller
    /** Proportional gain for the default in-range {@link PIDController}. */
    public final ConfigValue<Double> kP = new ConfigValue<>(0.0);
    /** Integral gain for the default in-range {@link PIDController}. */
    public final ConfigValue<Double> kI = new ConfigValue<>(0.0);
    /** Derivative gain for the default in-range {@link PIDController}. */
    public final ConfigValue<Double> kD = new ConfigValue<>(0.0);
    /** Integral accumulation zone magnitude ({@code +Infinity} disables zone limiting). */
    public final ConfigValue<Double> iZone = new ConfigValue<>(Double.POSITIVE_INFINITY);
    /** Maximum integral output contribution magnitude ({@code +Infinity} is unbounded). */
    public final ConfigValue<Double> maxIntegralOutput = new ConfigValue<>(Double.POSITIVE_INFINITY);
    /** Low-pass smoothing coefficient for the PID derivative term ({@code 0.0} = unfiltered). */
    public final ConfigValue<Double> derivativeFilterAlpha = new ConfigValue<>(0.0);
    /** Whether the default PID computes derivative on measurement instead of error. */
    public final ConfigValue<Boolean> derivativeOnMeasurement = new ConfigValue<>(false);
    /** Optional custom in-range feedback controller replacing the default {@link PIDController}. */
    public final ConfigValue<Controller> feedbackController = new ConfigValue<>(null);

    // Bang-Bang regime settings
    /** Error threshold above which Bang-Bang takes over from in-range control. */
    public final ConfigValue<Double> bangBangThreshold = new ConfigValue<>(Double.POSITIVE_INFINITY);
    /**
     * Negative-side error magnitude threshold to engage reverse Bang-Bang braking.
     * When {@code null}, defaults to {@code 3 * bangBangThreshold} in
     * {@link ControlMode#UNIDIRECTIONAL_VELOCITY} and {@code bangBangThreshold} otherwise.
     */
    public final ConfigValue<Double> bangBangDecelThreshold = new ConfigValue<>(null);
    /** Hysteresis band subtracted from thresholds when exiting active Bang-Bang/coast states. */
    public final ConfigValue<Double> bangBangHysteresis = new ConfigValue<>(0.0);
    /** Bang-Bang output for positive high error ({@code error > bangBangThreshold}). */
    public final ConfigValue<Double> bangBangHighOutput = new ConfigValue<>(1.0);
    /** Bang-Bang output for negative high error ({@code error < -bangBangDecelThreshold}). */
    public final ConfigValue<Double> bangBangLowOutput = new ConfigValue<>(-1.0);
    /** Output commanded while in the coast-overshoot band. */
    public final ConfigValue<Double> coastOutput = new ConfigValue<>(0.0);
    /**
     * Whether reverse Bang-Bang braking is allowed in
     * {@link ControlMode#UNIDIRECTIONAL_VELOCITY}. When {@code false}, overshoots coast.
     */
    public final ConfigValue<Boolean> allowReverseBraking = new ConfigValue<>(true);

    // Output & setpoint settings
    /** Minimum allowed final output command. */
    public final ConfigValue<Double> minOutput = new ConfigValue<>(-1.0);
    /** Maximum allowed final output command. */
    public final ConfigValue<Double> maxOutput = new ConfigValue<>(1.0);
    /** Error tolerance used for {@code isReachedTarget()} and position static-friction gating. */
    public final ConfigValue<Double> targetTolerance = new ConfigValue<>(0.0);
    /**
     * Setpoint change magnitude that resets Bang-Bang, target-reached flag, and feedback state.
     * {@code 0.0} disables setpoint-jump resets after initialization.
     */
    public final ConfigValue<Double> targetChangeResetThreshold = new ConfigValue<>(0.0);
    /**
     * Whether {@code setpoint <= 0.0} immediately resets the controller and returns {@code 0.0}.
     * When {@code null}, defaults to {@code true} in {@link ControlMode#UNIDIRECTIONAL_VELOCITY}
     * and {@code false} otherwise.
     */
    public final ConfigValue<Boolean> stopAtZeroSetpoint = new ConfigValue<>(null);

    // Continuous input wrapping
    /** Enables continuous angular error wrapping over {@code [minInput, maxInput]}. */
    public final ConfigValue<Boolean> continuousInput = new ConfigValue<>(false);
    /** Lower bound of continuous input range. */
    public final ConfigValue<Double> minInput = new ConfigValue<>(-Math.PI);
    /** Upper bound of continuous input range. */
    public final ConfigValue<Double> maxInput = new ConfigValue<>(Math.PI);

    // Battery voltage compensation
    /** Normalizes voltage-domain feedforward + feedback commands by filtered battery voltage. */
    public final ConfigValue<Boolean> useBatteryCompensation = new ConfigValue<>(false);
    /** Fallback battery voltage (V) when no valid reading is supplied. */
    public final ConfigValue<Double> nominalBatteryVoltage = new ConfigValue<>(12.0);
    /** Optional supplier queried by {@code calculate(measurement, setpoint)}. */
    public final ConfigValue<DoubleSupplier> batteryVoltageSupplier = new ConfigValue<>(null);
    /** Low-pass smoothing coefficient for battery voltage ({@code 0.0} = unfiltered). */
    public final ConfigValue<Double> batteryFilterAlpha = new ConfigValue<>(0.75);

    // Measurement filtering
    /** Low-pass smoothing coefficient for the default measurement filter ({@code 0.0} = pass-through). */
    public final ConfigValue<Double> measurementFilterAlpha = new ConfigValue<>(0.0);
    /** Optional custom measurement filter replacing the default {@link com.alphire.alphalib.math.filter.LowPassFilter}. */
    public final ConfigValue<Filter> measurementFilter = new ConfigValue<>(null);
    /** Low-pass smoothing coefficient for measurement rate-of-change estimation ({@code 0.0} = unfiltered). */
    public final ConfigValue<Double> rateDerivativeFilterAlpha = new ConfigValue<>(0.5);

    // Asymmetric slew-rate limiting
    /** Maximum output rate of change (units/sec) for same-sign motion ({@code 0.0} disables). */
    public final ConfigValue<Double> forwardSlewRatePerSec = new ConfigValue<>(0.0);
    /** Maximum output rate of change (units/sec) when crossing/involving negative power ({@code 0.0} disables). */
    public final ConfigValue<Double> inversionSlewRatePerSec = new ConfigValue<>(0.0);

    // Disturbance kick-forward pulse
    /** Enables anticipatory / drop-rate-triggered kick-forward pulses. */
    public final ConfigValue<Boolean> enableKickForward = new ConfigValue<>(false);
    /** Additive kick output (in volts when battery-compensated, else output units). */
    public final ConfigValue<Double> kickOutput = new ConfigValue<>(0.0);
    /** Duration of each kick pulse in seconds. */
    public final ConfigValue<Double> kickDurationSeconds = new ConfigValue<>(0.060);
    /** Minimum cooldown between automatic kick triggers in seconds. */
    public final ConfigValue<Double> kickCooldownSeconds = new ConfigValue<>(0.120);
    /** Minimum negative measurement rate ({@code d(meas)/dt <= -threshold}) to auto-trigger a kick. */
    public final ConfigValue<Double> kickDropRateThreshold = new ConfigValue<>(0.0);
    /** Minimum positive error required to auto-trigger a kick pulse. */
    public final ConfigValue<Double> kickMinError = new ConfigValue<>(0.0);

    // Timing
    /** Optional monotonic nanosecond clock supplier for deterministic testing. */
    public final ConfigValue<LongSupplier> nanoClock = new ConfigValue<>(null);

    /**
     * Creates an {@link AlphaHybridConfig} with default values.
     */
    public AlphaHybridConfig() {
    }

    /**
     * Creates an {@link AlphaHybridConfig} and customizes it via {@code configurator}.
     *
     * @param configurator callback receiving this configuration instance
     */
    public AlphaHybridConfig(Consumer<AlphaHybridConfig> configurator) {
        Objects.requireNonNull(configurator, "configurator must not be null");
        configurator.accept(this);
    }

    /**
     * Preset for a unidirectional flywheel/shooter matching RegionalSP2026's AlphaHybrid defaults
     * converted to AlphaLib's {@link com.alphire.alphalib.math.filter.LowPassFilter} convention.
     */
    public static AlphaHybridConfig flywheel(double kS, double kV, double kP, double bangBangThreshold) {
        return flywheel(kS, kV, kP, bangBangThreshold, null);
    }

    /**
     * Preset for a unidirectional flywheel/shooter with optional customization callback.
     */
    public static AlphaHybridConfig flywheel(
            double kS,
            double kV,
            double kP,
            double bangBangThreshold,
            Consumer<AlphaHybridConfig> customizer) {
        AlphaHybridConfig cfg = new AlphaHybridConfig(c -> {
            c.mode.set(ControlMode.UNIDIRECTIONAL_VELOCITY);
            c.kS.set(kS);
            c.kV.set(kV);
            c.kP.set(kP);
            c.bangBangThreshold.set(bangBangThreshold);
            c.bangBangDecelThreshold.set(bangBangThreshold * 3.0);
            c.bangBangHysteresis.set(bangBangThreshold * 0.0625);
            c.useBatteryCompensation.set(true);
            c.measurementFilterAlpha.set(0.25);
            c.batteryFilterAlpha.set(0.75);
            c.forwardSlewRatePerSec.set(15.0);
            c.inversionSlewRatePerSec.set(15.0);
            c.stopAtZeroSetpoint.set(true);
            c.allowReverseBraking.set(true);
        });
        if (customizer != null) {
            customizer.accept(cfg);
        }
        return cfg;
    }

    /**
     * Preset for bidirectional velocity mechanisms (e.g., rollers, intakes, drivetrain wheels).
     */
    public static AlphaHybridConfig bidirectionalVelocity(
            double kS, double kV, double kP, double bangBangThreshold) {
        return bidirectionalVelocity(kS, kV, kP, bangBangThreshold, null);
    }

    /**
     * Preset for bidirectional velocity mechanisms with optional customization callback.
     */
    public static AlphaHybridConfig bidirectionalVelocity(
            double kS,
            double kV,
            double kP,
            double bangBangThreshold,
            Consumer<AlphaHybridConfig> customizer) {
        AlphaHybridConfig cfg = new AlphaHybridConfig(c -> {
            c.mode.set(ControlMode.BIDIRECTIONAL_VELOCITY);
            c.kS.set(kS);
            c.kV.set(kV);
            c.kP.set(kP);
            c.bangBangThreshold.set(bangBangThreshold);
            c.bangBangDecelThreshold.set(bangBangThreshold);
            c.stopAtZeroSetpoint.set(false);
        });
        if (customizer != null) {
            customizer.accept(cfg);
        }
        return cfg;
    }

    /**
     * Preset for linear elevators or slides with constant gravity compensation ({@code kG}).
     */
    public static AlphaHybridConfig elevator(
            double kS, double kG, double kP, double kD, double bangBangThreshold) {
        return elevator(kS, kG, kP, kD, bangBangThreshold, null);
    }

    /**
     * Preset for linear elevators or slides with optional customization callback.
     */
    public static AlphaHybridConfig elevator(
            double kS,
            double kG,
            double kP,
            double kD,
            double bangBangThreshold,
            Consumer<AlphaHybridConfig> customizer) {
        AlphaHybridConfig cfg = new AlphaHybridConfig(c -> {
            c.mode.set(ControlMode.POSITION);
            c.kS.set(kS);
            c.kG.set(kG);
            c.kP.set(kP);
            c.kD.set(kD);
            c.bangBangThreshold.set(bangBangThreshold);
            c.bangBangDecelThreshold.set(bangBangThreshold);
            c.stopAtZeroSetpoint.set(false);
        });
        if (customizer != null) {
            customizer.accept(cfg);
        }
        return cfg;
    }

    /**
     * Preset for pivoting arms with cosine gravity compensation ({@code kCos}).
     */
    public static AlphaHybridConfig arm(
            double kS, double kCos, double kP, double kD, double bangBangThreshold) {
        return arm(kS, kCos, kP, kD, bangBangThreshold, null);
    }

    /**
     * Preset for pivoting arms with optional customization callback.
     */
    public static AlphaHybridConfig arm(
            double kS,
            double kCos,
            double kP,
            double kD,
            double bangBangThreshold,
            Consumer<AlphaHybridConfig> customizer) {
        AlphaHybridConfig cfg = new AlphaHybridConfig(c -> {
            c.mode.set(ControlMode.POSITION);
            c.kS.set(kS);
            c.kCos.set(kCos);
            c.kP.set(kP);
            c.kD.set(kD);
            c.bangBangThreshold.set(bangBangThreshold);
            c.bangBangDecelThreshold.set(bangBangThreshold);
            c.stopAtZeroSetpoint.set(false);
        });
        if (customizer != null) {
            customizer.accept(cfg);
        }
        return cfg;
    }

    /**
     * Preset for continuous-angle turrets wrapping across {@code [minAngle, maxAngle]}.
     */
    public static AlphaHybridConfig turret(
            double kS,
            double kP,
            double kD,
            double bangBangThreshold,
            double minAngle,
            double maxAngle) {
        return turret(kS, kP, kD, bangBangThreshold, minAngle, maxAngle, null);
    }

    /**
     * Preset for continuous-angle turrets with optional customization callback.
     */
    public static AlphaHybridConfig turret(
            double kS,
            double kP,
            double kD,
            double bangBangThreshold,
            double minAngle,
            double maxAngle,
            Consumer<AlphaHybridConfig> customizer) {
        AlphaHybridConfig cfg = new AlphaHybridConfig(c -> {
            c.mode.set(ControlMode.POSITION);
            c.kS.set(kS);
            c.kP.set(kP);
            c.kD.set(kD);
            c.bangBangThreshold.set(bangBangThreshold);
            c.bangBangDecelThreshold.set(bangBangThreshold);
            c.continuousInput.set(true);
            c.minInput.set(minAngle);
            c.maxInput.set(maxAngle);
            c.stopAtZeroSetpoint.set(false);
        });
        if (customizer != null) {
            customizer.accept(cfg);
        }
        return cfg;
    }

    /**
     * Validates all configuration values.
     *
     * @throws IllegalArgumentException if any required field is null, non-finite, or out of range
     */
    public void validate() {
        requireNonNull("mode", mode.get());
        requireFinite("kS", kS.get());
        requireFinite("kV", kV.get());
        requireFinite("kA", kA.get());
        requireFinite("kG", kG.get());
        requireFinite("kCos", kCos.get());
        double angleScale = requireFinite("angleToRadiansScale", angleToRadiansScale.get());
        if (angleScale <= 0.0) {
            throw new IllegalArgumentException(
                    "angleToRadiansScale must be > 0.0, got " + angleScale);
        }
        requireFinite("angleOffsetRadians", angleOffsetRadians.get());

        requireFinite("kP", kP.get());
        requireFinite("kI", kI.get());
        requireFinite("kD", kD.get());
        requireNonNegativeAllowInf("iZone", iZone.get());
        requireNonNegativeAllowInf("maxIntegralOutput", maxIntegralOutput.get());
        requireAlpha("derivativeFilterAlpha", derivativeFilterAlpha.get());
        requireNonNull("derivativeOnMeasurement", derivativeOnMeasurement.get());

        requireNonNegativeAllowInf("bangBangThreshold", bangBangThreshold.get());
        if (bangBangDecelThreshold.get() != null) {
            requireNonNegativeAllowInf("bangBangDecelThreshold", bangBangDecelThreshold.get());
        }
        requireNonNegativeFinite("bangBangHysteresis", bangBangHysteresis.get());
        requireFinite("bangBangHighOutput", bangBangHighOutput.get());
        requireFinite("bangBangLowOutput", bangBangLowOutput.get());
        requireFinite("coastOutput", coastOutput.get());
        requireNonNull("allowReverseBraking", allowReverseBraking.get());

        double minOut = requireFinite("minOutput", minOutput.get());
        double maxOut = requireFinite("maxOutput", maxOutput.get());
        if (minOut > maxOut) {
            throw new IllegalArgumentException(
                    "minOutput (" + minOut + ") must be <= maxOutput (" + maxOut + ")");
        }

        requireNonNegativeFinite("targetTolerance", targetTolerance.get());
        requireNonNegativeFinite("targetChangeResetThreshold", targetChangeResetThreshold.get());

        boolean isContinuous = requireNonNull("continuousInput", continuousInput.get());
        double minIn = requireFinite("minInput", minInput.get());
        double maxIn = requireFinite("maxInput", maxInput.get());
        if (isContinuous && maxIn <= minIn) {
            throw new IllegalArgumentException(
                    "Continuous input requires maxInput (" + maxIn + ") > minInput (" + minIn + ")");
        }

        requireNonNull("useBatteryCompensation", useBatteryCompensation.get());
        double nomV = requireFinite("nominalBatteryVoltage", nominalBatteryVoltage.get());
        if (nomV <= 1.0) {
            throw new IllegalArgumentException(
                    "nominalBatteryVoltage must be > 1.0, got " + nomV);
        }
        requireAlpha("batteryFilterAlpha", batteryFilterAlpha.get());
        requireAlpha("measurementFilterAlpha", measurementFilterAlpha.get());
        requireAlpha("rateDerivativeFilterAlpha", rateDerivativeFilterAlpha.get());

        requireNonNegativeFinite("forwardSlewRatePerSec", forwardSlewRatePerSec.get());
        requireNonNegativeFinite("inversionSlewRatePerSec", inversionSlewRatePerSec.get());

        requireNonNull("enableKickForward", enableKickForward.get());
        requireFinite("kickOutput", kickOutput.get());
        requireNonNegativeFinite("kickDurationSeconds", kickDurationSeconds.get());
        requireNonNegativeFinite("kickCooldownSeconds", kickCooldownSeconds.get());
        requireNonNegativeFinite("kickDropRateThreshold", kickDropRateThreshold.get());
        requireNonNegativeFinite("kickMinError", kickMinError.get());
    }

    private static <T> T requireNonNull(String name, T value) {
        if (value == null) {
            throw new IllegalArgumentException(name + " must not be null");
        }
        return value;
    }

    private static double requireFinite(String name, Double value) {
        requireNonNull(name, value);
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException(name + " must be finite, got " + value);
        }
        return value;
    }

    private static double requireNonNegativeFinite(String name, Double value) {
        double v = requireFinite(name, value);
        if (v < 0.0) {
            throw new IllegalArgumentException(name + " must be >= 0.0, got " + v);
        }
        return v;
    }

    private static double requireNonNegativeAllowInf(String name, Double value) {
        requireNonNull(name, value);
        if (Double.isNaN(value) || value < 0.0) {
            throw new IllegalArgumentException(
                    name + " must be non-NaN and >= 0.0, got " + value);
        }
        return value;
    }

    private static void requireAlpha(String name, Double value) {
        double v = requireFinite(name, value);
        if (v < 0.0 || v > 1.0) {
            throw new IllegalArgumentException(
                    name + " must be in [0.0, 1.0], got " + v);
        }
    }
}
