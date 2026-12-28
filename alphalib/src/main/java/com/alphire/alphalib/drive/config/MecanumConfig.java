package com.alphire.alphalib.drive.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.Objects;
import java.util.function.Consumer;

/**
 * Configuration for a 4-motor mecanum drivetrain using a lambda DSL.
 *
 * <pre>{@code
 * public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
 *     c.frontLeftName.set("frontLeft");
 *     c.frontRightName.set("frontRight");
 *     c.backLeftName.set("backLeft");
 *     c.backRightName.set("backRight");
 *     c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
 *     c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
 *     c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
 *     c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
 * });
 * }</pre>
 */
public class MecanumConfig {

    /** HardwareMap name of the front-left motor. */
    public final ConfigValue<String> frontLeftName = new ConfigValue<>("frontLeft");
    /** HardwareMap name of the front-right motor. */
    public final ConfigValue<String> frontRightName = new ConfigValue<>("frontRight");
    /** HardwareMap name of the back-left motor. */
    public final ConfigValue<String> backLeftName = new ConfigValue<>("backLeft");
    /** HardwareMap name of the back-right motor. */
    public final ConfigValue<String> backRightName = new ConfigValue<>("backRight");

    /** Direction of the front-left motor. */
    public final ConfigValue<DcMotorSimple.Direction> frontLeftDirection =
            new ConfigValue<>(DcMotorSimple.Direction.REVERSE);
    /** Direction of the front-right motor. */
    public final ConfigValue<DcMotorSimple.Direction> frontRightDirection =
            new ConfigValue<>(DcMotorSimple.Direction.FORWARD);
    /** Direction of the back-left motor. */
    public final ConfigValue<DcMotorSimple.Direction> backLeftDirection =
            new ConfigValue<>(DcMotorSimple.Direction.REVERSE);
    /** Direction of the back-right motor. */
    public final ConfigValue<DcMotorSimple.Direction> backRightDirection =
            new ConfigValue<>(DcMotorSimple.Direction.FORWARD);

    /** Zero-power behavior applied to all four drive motors. */
    public final ConfigValue<DcMotor.ZeroPowerBehavior> zeroPowerBehavior =
            new ConfigValue<>(DcMotor.ZeroPowerBehavior.BRAKE);
    /** Run mode applied to all four drive motors. */
    public final ConfigValue<DcMotor.RunMode> runMode =
            new ConfigValue<>(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    /** Maximum normalized motor speed in {@code [0.0, 1.0]}. */
    public final ConfigValue<Double> maxSpeed = new ConfigValue<>(1.0);
    /** Scaling factor applied to strafe velocity {@code vy} before normalization ({@code > 0.0}). */
    public final ConfigValue<Double> strafeMultiplier = new ConfigValue<>(1.0);

    /**
     * Creates a mecanum configuration with default values.
     */
    public MecanumConfig() {
    }

    /**
     * Creates a mecanum configuration and customizes it via {@code configurator}.
     *
     * @param configurator callback receiving this config instance
     */
    public MecanumConfig(Consumer<MecanumConfig> configurator) {
        Objects.requireNonNull(configurator, "configurator must not be null");
        configurator.accept(this);
    }

    /**
     * Returns the motor count for a mecanum drivetrain (always {@code 4}).
     *
     * @return {@code 4}
     */
    public int getMotorCount() {
        return 4;
    }

    /**
     * Validates all configuration values.
     *
     * @throws IllegalArgumentException if any required field is missing or out of range
     */
    public void validate() {
        requireNonBlank("frontLeftName", frontLeftName.get());
        requireNonBlank("frontRightName", frontRightName.get());
        requireNonBlank("backLeftName", backLeftName.get());
        requireNonBlank("backRightName", backRightName.get());

        requireNonNullValue("frontLeftDirection", frontLeftDirection.get());
        requireNonNullValue("frontRightDirection", frontRightDirection.get());
        requireNonNullValue("backLeftDirection", backLeftDirection.get());
        requireNonNullValue("backRightDirection", backRightDirection.get());

        requireNonNullValue("zeroPowerBehavior", zeroPowerBehavior.get());
        requireNonNullValue("runMode", runMode.get());

        validateMaxSpeed(maxSpeed.get());
        validateStrafeMultiplier(strafeMultiplier.get());
    }

    static void requireNonBlank(String fieldName, String value) {
        if (value == null || value.trim().isEmpty()) {
            throw new IllegalArgumentException(fieldName + " must not be null or blank");
        }
    }

    static void requireNonNullValue(String fieldName, Object value) {
        if (value == null) {
            throw new IllegalArgumentException(fieldName + " must not be null");
        }
    }

    static void validateMaxSpeed(Double value) {
        if (value == null || !Double.isFinite(value) || value < 0.0 || value > 1.0) {
            throw new IllegalArgumentException("maxSpeed must be finite and in [0.0, 1.0]");
        }
    }

    static void validateStrafeMultiplier(Double value) {
        if (value == null || !Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException("strafeMultiplier must be finite and > 0.0");
        }
    }
}
