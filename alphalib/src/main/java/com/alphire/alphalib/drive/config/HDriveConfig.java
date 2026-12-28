package com.alphire.alphalib.drive.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.Objects;
import java.util.function.Consumer;

/**
 * Configuration for a 3-motor or 4-motor H-Drive drivetrain using a lambda DSL.
 *
 * <p>Leave {@link #secondStrafeName} as {@code null} for a standard 3-motor H-Drive
 * ({@code left}, {@code right}, {@code strafe}), or set it to enable a 4-motor H-Drive
 * with two strafe motors.
 */
public class HDriveConfig {

    /** HardwareMap name of the left drive motor. */
    public final ConfigValue<String> leftName = new ConfigValue<>("left");
    /** HardwareMap name of the right drive motor. */
    public final ConfigValue<String> rightName = new ConfigValue<>("right");
    /** HardwareMap name of the primary center strafe motor. */
    public final ConfigValue<String> strafeName = new ConfigValue<>("strafe");
    /** Optional HardwareMap name of the second strafe motor ({@code null} for 3-motor mode). */
    public final ConfigValue<String> secondStrafeName = new ConfigValue<>(null);

    /** Direction of the left drive motor. */
    public final ConfigValue<DcMotorSimple.Direction> leftDirection =
            new ConfigValue<>(DcMotorSimple.Direction.REVERSE);
    /** Direction of the right drive motor. */
    public final ConfigValue<DcMotorSimple.Direction> rightDirection =
            new ConfigValue<>(DcMotorSimple.Direction.FORWARD);
    /** Direction of the primary strafe motor. */
    public final ConfigValue<DcMotorSimple.Direction> strafeDirection =
            new ConfigValue<>(DcMotorSimple.Direction.FORWARD);
    /** Direction of the optional second strafe motor. */
    public final ConfigValue<DcMotorSimple.Direction> secondStrafeDirection =
            new ConfigValue<>(DcMotorSimple.Direction.FORWARD);

    /** Zero-power behavior applied to all drive motors. */
    public final ConfigValue<DcMotor.ZeroPowerBehavior> zeroPowerBehavior =
            new ConfigValue<>(DcMotor.ZeroPowerBehavior.BRAKE);
    /** Run mode applied to all drive motors. */
    public final ConfigValue<DcMotor.RunMode> runMode =
            new ConfigValue<>(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    /** Maximum normalized motor speed in {@code [0.0, 1.0]}. */
    public final ConfigValue<Double> maxSpeed = new ConfigValue<>(1.0);
    /** Scaling factor applied to strafe velocity {@code vy} before normalization ({@code > 0.0}). */
    public final ConfigValue<Double> strafeMultiplier = new ConfigValue<>(1.0);

    /**
     * Creates an H-Drive configuration with default 3-motor values.
     */
    public HDriveConfig() {
    }

    /**
     * Creates an H-Drive configuration and customizes it via {@code configurator}.
     *
     * @param configurator callback receiving this config instance
     */
    public HDriveConfig(Consumer<HDriveConfig> configurator) {
        Objects.requireNonNull(configurator, "configurator must not be null");
        configurator.accept(this);
    }

    /**
     * Returns whether a second strafe motor is configured (4-motor mode).
     *
     * @return {@code true} if {@link #secondStrafeName} is non-null
     */
    public boolean hasSecondStrafeMotor() {
        return secondStrafeName.get() != null;
    }

    /**
     * Returns the configured motor count ({@code 3} or {@code 4}).
     *
     * @return {@code 4} when {@link #secondStrafeName} is set, otherwise {@code 3}
     */
    public int getMotorCount() {
        return hasSecondStrafeMotor() ? 4 : 3;
    }

    /**
     * Validates all configuration values.
     *
     * @throws IllegalArgumentException if any required field is missing or out of range
     */
    public void validate() {
        MecanumConfig.requireNonBlank("leftName", leftName.get());
        MecanumConfig.requireNonBlank("rightName", rightName.get());
        MecanumConfig.requireNonBlank("strafeName", strafeName.get());

        MecanumConfig.requireNonNullValue("leftDirection", leftDirection.get());
        MecanumConfig.requireNonNullValue("rightDirection", rightDirection.get());
        MecanumConfig.requireNonNullValue("strafeDirection", strafeDirection.get());

        if (hasSecondStrafeMotor()) {
            MecanumConfig.requireNonBlank("secondStrafeName", secondStrafeName.get());
            MecanumConfig.requireNonNullValue("secondStrafeDirection", secondStrafeDirection.get());
        }

        MecanumConfig.requireNonNullValue("zeroPowerBehavior", zeroPowerBehavior.get());
        MecanumConfig.requireNonNullValue("runMode", runMode.get());

        MecanumConfig.validateMaxSpeed(maxSpeed.get());
        MecanumConfig.validateStrafeMultiplier(strafeMultiplier.get());
    }
}
