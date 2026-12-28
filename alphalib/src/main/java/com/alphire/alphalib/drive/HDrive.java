package com.alphire.alphalib.drive;

import com.alphire.alphalib.drive.config.HDriveConfig;
import com.alphire.alphalib.drive.kinematics.HDriveKinematics;
import com.alphire.alphalib.math.DriveMath;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Objects;

/**
 * Concrete 3-motor or 4-motor H-Drive drivetrain implementation.
 *
 * <p>Supports a standard 3-motor layout ({@code left}, {@code right}, {@code strafe}) and a
 * 4-motor layout with an additional parallel strafe motor ({@code secondStrafe}).
 */
public class HDrive implements HolonomicDrivetrain {

    private final DcMotorEx left;
    private final DcMotorEx right;
    private final DcMotorEx strafe;
    private final DcMotorEx secondStrafe;

    private double maxSpeed = 1.0;
    private double strafeMultiplier = 1.0;

    /**
     * Creates a 3-motor H-Drive drivetrain.
     *
     * @param left   left drive motor
     * @param right  right drive motor
     * @param strafe center strafe motor
     */
    public HDrive(DcMotorEx left, DcMotorEx right, DcMotorEx strafe) {
        this.left = Objects.requireNonNull(left, "left must not be null");
        this.right = Objects.requireNonNull(right, "right must not be null");
        this.strafe = Objects.requireNonNull(strafe, "strafe must not be null");
        this.secondStrafe = null;
    }

    /**
     * Creates a 4-motor H-Drive drivetrain with two strafe motors.
     *
     * @param left         left drive motor
     * @param right        right drive motor
     * @param strafe       primary center strafe motor
     * @param secondStrafe secondary center strafe motor
     */
    public HDrive(DcMotorEx left, DcMotorEx right, DcMotorEx strafe, DcMotorEx secondStrafe) {
        this.left = Objects.requireNonNull(left, "left must not be null");
        this.right = Objects.requireNonNull(right, "right must not be null");
        this.strafe = Objects.requireNonNull(strafe, "strafe must not be null");
        this.secondStrafe = Objects.requireNonNull(secondStrafe, "secondStrafe must not be null");
    }

    /**
     * Creates and configures a 3- or 4-motor H-Drive from a {@link HardwareMap} and config.
     *
     * @param hardwareMap FTC robot hardware map
     * @param config      H-Drive configuration
     */
    public HDrive(HardwareMap hardwareMap, HDriveConfig config) {
        Objects.requireNonNull(hardwareMap, "hardwareMap must not be null");
        Objects.requireNonNull(config, "config must not be null");
        config.validate();

        this.left = hardwareMap.get(DcMotorEx.class, config.leftName.get());
        this.right = hardwareMap.get(DcMotorEx.class, config.rightName.get());
        this.strafe = hardwareMap.get(DcMotorEx.class, config.strafeName.get());
        this.secondStrafe = config.hasSecondStrafeMotor()
                ? hardwareMap.get(DcMotorEx.class, config.secondStrafeName.get())
                : null;

        if (this.secondStrafe != null) {
            setDirections(
                    config.leftDirection.get(),
                    config.rightDirection.get(),
                    config.strafeDirection.get(),
                    config.secondStrafeDirection.get()
            );
        } else {
            setDirections(
                    config.leftDirection.get(),
                    config.rightDirection.get(),
                    config.strafeDirection.get()
            );
        }
        setZeroPowerBehavior(config.zeroPowerBehavior.get());
        setMode(config.runMode.get());
        setMaxSpeed(config.maxSpeed.get());
        setStrafeMultiplier(config.strafeMultiplier.get());
    }

    @Override
    public void drive(double vx, double vy, double omega) {
        HDriveKinematics.WheelSpeeds speeds =
                HDriveKinematics.calculate(vx, vy, omega, strafeMultiplier, maxSpeed);
        left.setPower(speeds.left);
        right.setPower(speeds.right);
        strafe.setPower(speeds.strafe);
        if (secondStrafe != null) {
            secondStrafe.setPower(speeds.strafe);
        }
    }

    @Override
    public void stop() {
        left.setPower(0.0);
        right.setPower(0.0);
        strafe.setPower(0.0);
        if (secondStrafe != null) {
            secondStrafe.setPower(0.0);
        }
    }

    /**
     * Sets the maximum allowed wheel speed magnitude, clamped to {@code [0.0, 1.0]}.
     *
     * @param maxSpeed maximum speed scale
     */
    public void setMaxSpeed(double maxSpeed) {
        this.maxSpeed = DriveMath.clamp(maxSpeed, 0.0, 1.0);
    }

    /**
     * Returns the current maximum wheel speed magnitude.
     *
     * @return maximum speed in {@code [0.0, 1.0]}
     */
    public double getMaxSpeed() {
        return maxSpeed;
    }

    /**
     * Sets the multiplier applied to strafe velocity {@code vy} before normalization.
     *
     * @param strafeMultiplier positive, finite multiplier
     */
    public void setStrafeMultiplier(double strafeMultiplier) {
        if (!Double.isFinite(strafeMultiplier) || strafeMultiplier <= 0.0) {
            throw new IllegalArgumentException("strafeMultiplier must be finite and > 0.0");
        }
        this.strafeMultiplier = strafeMultiplier;
    }

    /**
     * Returns the current strafe velocity multiplier.
     *
     * @return strafe multiplier
     */
    public double getStrafeMultiplier() {
        return strafeMultiplier;
    }

    /**
     * Applies the given zero-power behavior to all motors (3 or 4).
     *
     * @param behavior zero-power behavior
     */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        Objects.requireNonNull(behavior, "behavior must not be null");
        left.setZeroPowerBehavior(behavior);
        right.setZeroPowerBehavior(behavior);
        strafe.setZeroPowerBehavior(behavior);
        if (secondStrafe != null) {
            secondStrafe.setZeroPowerBehavior(behavior);
        }
    }

    /**
     * Applies the given run mode to all motors (3 or 4).
     *
     * @param mode motor run mode
     */
    public void setMode(DcMotor.RunMode mode) {
        Objects.requireNonNull(mode, "mode must not be null");
        left.setMode(mode);
        right.setMode(mode);
        strafe.setMode(mode);
        if (secondStrafe != null) {
            secondStrafe.setMode(mode);
        }
    }

    /**
     * Sets motor directions for left, right, and strafe motors.
     * In 4-motor mode, {@code strafeDir} is also applied to {@code secondStrafe}.
     *
     * @param leftDir   left motor direction
     * @param rightDir  right motor direction
     * @param strafeDir strafe motor direction
     */
    public void setDirections(
            DcMotorSimple.Direction leftDir,
            DcMotorSimple.Direction rightDir,
            DcMotorSimple.Direction strafeDir) {
        left.setDirection(Objects.requireNonNull(leftDir, "leftDir must not be null"));
        right.setDirection(Objects.requireNonNull(rightDir, "rightDir must not be null"));
        DcMotorSimple.Direction checkedStrafeDir =
                Objects.requireNonNull(strafeDir, "strafeDir must not be null");
        strafe.setDirection(checkedStrafeDir);
        if (secondStrafe != null) {
            secondStrafe.setDirection(checkedStrafeDir);
        }
    }

    /**
     * Sets motor directions independently for all four motors in a 4-motor H-Drive.
     *
     * @param leftDir         left motor direction
     * @param rightDir        right motor direction
     * @param strafeDir       primary strafe motor direction
     * @param secondStrafeDir secondary strafe motor direction
     * @throws IllegalStateException if this H-Drive is configured with only 3 motors
     */
    public void setDirections(
            DcMotorSimple.Direction leftDir,
            DcMotorSimple.Direction rightDir,
            DcMotorSimple.Direction strafeDir,
            DcMotorSimple.Direction secondStrafeDir) {
        if (secondStrafe == null) {
            throw new IllegalStateException(
                    "Cannot set secondStrafeDirection on a 3-motor HDrive");
        }
        left.setDirection(Objects.requireNonNull(leftDir, "leftDir must not be null"));
        right.setDirection(Objects.requireNonNull(rightDir, "rightDir must not be null"));
        strafe.setDirection(Objects.requireNonNull(strafeDir, "strafeDir must not be null"));
        secondStrafe.setDirection(
                Objects.requireNonNull(secondStrafeDir, "secondStrafeDir must not be null"));
    }

    /**
     * Returns the number of motors owned by this drivetrain ({@code 3} or {@code 4}).
     *
     * @return {@code 4} if a second strafe motor is attached, otherwise {@code 3}
     */
    public int getMotorCount() {
        return secondStrafe != null ? 4 : 3;
    }
}
