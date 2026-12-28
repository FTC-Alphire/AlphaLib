package com.alphire.alphalib.drive.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.Objects;
import java.util.function.Consumer;

/**
 * Configuration for a 2-motor or 4-motor tank (differential) drivetrain using a lambda DSL.
 *
 * <p>Leave {@link #backLeftName} and {@link #backRightName} as {@code null} for a 2-motor
 * tank drive, or set both to enable a 4-motor tank drive. Setting only one of them is invalid.
 */
public class TankConfig {

    /** HardwareMap name of the left (or front-left) motor. */
    public final ConfigValue<String> frontLeftName = new ConfigValue<>("frontLeft");
    /** HardwareMap name of the right (or front-right) motor. */
    public final ConfigValue<String> frontRightName = new ConfigValue<>("frontRight");
    /** Optional HardwareMap name of the back-left motor ({@code null} for 2-motor mode). */
    public final ConfigValue<String> backLeftName = new ConfigValue<>(null);
    /** Optional HardwareMap name of the back-right motor ({@code null} for 2-motor mode). */
    public final ConfigValue<String> backRightName = new ConfigValue<>(null);

    /** Direction of the left (or front-left) motor. */
    public final ConfigValue<DcMotorSimple.Direction> frontLeftDirection =
            new ConfigValue<>(DcMotorSimple.Direction.REVERSE);
    /** Direction of the right (or front-right) motor. */
    public final ConfigValue<DcMotorSimple.Direction> frontRightDirection =
            new ConfigValue<>(DcMotorSimple.Direction.FORWARD);
    /** Direction of the optional back-left motor. */
    public final ConfigValue<DcMotorSimple.Direction> backLeftDirection =
            new ConfigValue<>(DcMotorSimple.Direction.REVERSE);
    /** Direction of the optional back-right motor. */
    public final ConfigValue<DcMotorSimple.Direction> backRightDirection =
            new ConfigValue<>(DcMotorSimple.Direction.FORWARD);

    /** Zero-power behavior applied to all drive motors. */
    public final ConfigValue<DcMotor.ZeroPowerBehavior> zeroPowerBehavior =
            new ConfigValue<>(DcMotor.ZeroPowerBehavior.BRAKE);
    /** Run mode applied to all drive motors. */
    public final ConfigValue<DcMotor.RunMode> runMode =
            new ConfigValue<>(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    /** Maximum normalized motor speed in {@code [0.0, 1.0]}. */
    public final ConfigValue<Double> maxSpeed = new ConfigValue<>(1.0);

    /**
     * Creates a tank configuration with default 2-motor values.
     */
    public TankConfig() {
    }

    /**
     * Creates a tank configuration and customizes it via {@code configurator}.
     *
     * @param configurator callback receiving this config instance
     */
    public TankConfig(Consumer<TankConfig> configurator) {
        Objects.requireNonNull(configurator, "configurator must not be null");
        configurator.accept(this);
    }

    /**
     * Returns whether both back motors are configured (4-motor mode).
     *
     * @return {@code true} if both {@link #backLeftName} and {@link #backRightName} are non-null
     */
    public boolean isFourMotor() {
        return backLeftName.get() != null && backRightName.get() != null;
    }

    /**
     * Returns the configured motor count ({@code 2} or {@code 4}).
     *
     * @return {@code 4} for 4-motor mode, {@code 2} for 2-motor mode
     * @throws IllegalArgumentException if only one back motor name is set
     */
    public int getMotorCount() {
        validateBackMotorSymmetry();
        return isFourMotor() ? 4 : 2;
    }

    /**
     * Validates all configuration values.
     *
     * @throws IllegalArgumentException if any required field is missing, asymmetric, or out of range
     */
    public void validate() {
        MecanumConfig.requireNonBlank("frontLeftName", frontLeftName.get());
        MecanumConfig.requireNonBlank("frontRightName", frontRightName.get());

        MecanumConfig.requireNonNullValue("frontLeftDirection", frontLeftDirection.get());
        MecanumConfig.requireNonNullValue("frontRightDirection", frontRightDirection.get());

        validateBackMotorSymmetry();
        if (isFourMotor()) {
            MecanumConfig.requireNonBlank("backLeftName", backLeftName.get());
            MecanumConfig.requireNonBlank("backRightName", backRightName.get());
            MecanumConfig.requireNonNullValue("backLeftDirection", backLeftDirection.get());
            MecanumConfig.requireNonNullValue("backRightDirection", backRightDirection.get());
        }

        MecanumConfig.requireNonNullValue("zeroPowerBehavior", zeroPowerBehavior.get());
        MecanumConfig.requireNonNullValue("runMode", runMode.get());

        MecanumConfig.validateMaxSpeed(maxSpeed.get());
    }

    private void validateBackMotorSymmetry() {
        if ((backLeftName.get() == null) != (backRightName.get() == null)) {
            throw new IllegalArgumentException(
                    "TankDrive supports only 2 or 4 motors: set both backLeftName and backRightName, or leave both null");
        }
    }
}
