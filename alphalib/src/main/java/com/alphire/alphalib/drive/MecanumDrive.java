package com.alphire.alphalib.drive;

import com.alphire.alphalib.drive.config.MecanumConfig;
import com.alphire.alphalib.drive.kinematics.MecanumKinematics;
import com.alphire.alphalib.math.DriveMath;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Objects;

/**
 * Concrete 4-motor mecanum drivetrain implementation.
 *
 * <p>Delegates all velocity math to {@link MecanumKinematics} and owns only hardware references
 * and motor configuration state.
 */
public class MecanumDrive implements HolonomicDrivetrain {

    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;

    private double maxSpeed = 1.0;
    private double strafeMultiplier = 1.0;

    /**
     * Creates a 4-motor mecanum drivetrain from existing motor references.
     *
     * @param frontLeft  front-left drive motor
     * @param frontRight front-right drive motor
     * @param backLeft   back-left drive motor
     * @param backRight  back-right drive motor
     */
    public MecanumDrive(
            DcMotorEx frontLeft,
            DcMotorEx frontRight,
            DcMotorEx backLeft,
            DcMotorEx backRight) {
        this.frontLeft = Objects.requireNonNull(frontLeft, "frontLeft must not be null");
        this.frontRight = Objects.requireNonNull(frontRight, "frontRight must not be null");
        this.backLeft = Objects.requireNonNull(backLeft, "backLeft must not be null");
        this.backRight = Objects.requireNonNull(backRight, "backRight must not be null");
    }

    /**
     * Creates and configures a 4-motor mecanum drivetrain from a {@link HardwareMap} and config.
     *
     * @param hardwareMap FTC robot hardware map
     * @param config      mecanum configuration
     */
    public MecanumDrive(HardwareMap hardwareMap, MecanumConfig config) {
        Objects.requireNonNull(hardwareMap, "hardwareMap must not be null");
        Objects.requireNonNull(config, "config must not be null");
        config.validate();

        this.frontLeft = hardwareMap.get(DcMotorEx.class, config.frontLeftName.get());
        this.frontRight = hardwareMap.get(DcMotorEx.class, config.frontRightName.get());
        this.backLeft = hardwareMap.get(DcMotorEx.class, config.backLeftName.get());
        this.backRight = hardwareMap.get(DcMotorEx.class, config.backRightName.get());

        setDirections(
                config.frontLeftDirection.get(),
                config.frontRightDirection.get(),
                config.backLeftDirection.get(),
                config.backRightDirection.get()
        );
        setZeroPowerBehavior(config.zeroPowerBehavior.get());
        setMode(config.runMode.get());
        setMaxSpeed(config.maxSpeed.get());
        setStrafeMultiplier(config.strafeMultiplier.get());
    }

    @Override
    public void drive(double vx, double vy, double omega) {
        MecanumKinematics.WheelSpeeds speeds =
                MecanumKinematics.calculate(vx, vy, omega, strafeMultiplier, maxSpeed);
        frontLeft.setPower(speeds.fl);
        frontRight.setPower(speeds.fr);
        backLeft.setPower(speeds.bl);
        backRight.setPower(speeds.br);
    }

    @Override
    public void stop() {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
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
     * Applies the given zero-power behavior to all four motors.
     *
     * @param behavior zero-power behavior
     */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        Objects.requireNonNull(behavior, "behavior must not be null");
        frontLeft.setZeroPowerBehavior(behavior);
        frontRight.setZeroPowerBehavior(behavior);
        backLeft.setZeroPowerBehavior(behavior);
        backRight.setZeroPowerBehavior(behavior);
    }

    /**
     * Applies the given run mode to all four motors.
     *
     * @param mode motor run mode
     */
    public void setMode(DcMotor.RunMode mode) {
        Objects.requireNonNull(mode, "mode must not be null");
        frontLeft.setMode(mode);
        frontRight.setMode(mode);
        backLeft.setMode(mode);
        backRight.setMode(mode);
    }

    /**
     * Sets the direction for each of the four drive motors.
     *
     * @param frontLeftDir  front-left motor direction
     * @param frontRightDir front-right motor direction
     * @param backLeftDir   back-left motor direction
     * @param backRightDir  back-right motor direction
     */
    public void setDirections(
            DcMotorSimple.Direction frontLeftDir,
            DcMotorSimple.Direction frontRightDir,
            DcMotorSimple.Direction backLeftDir,
            DcMotorSimple.Direction backRightDir) {
        frontLeft.setDirection(Objects.requireNonNull(frontLeftDir, "frontLeftDir must not be null"));
        frontRight.setDirection(Objects.requireNonNull(frontRightDir, "frontRightDir must not be null"));
        backLeft.setDirection(Objects.requireNonNull(backLeftDir, "backLeftDir must not be null"));
        backRight.setDirection(Objects.requireNonNull(backRightDir, "backRightDir must not be null"));
    }

    /**
     * Returns the number of motors owned by this drivetrain (always {@code 4}).
     *
     * @return {@code 4}
     */
    public int getMotorCount() {
        return 4;
    }
}
