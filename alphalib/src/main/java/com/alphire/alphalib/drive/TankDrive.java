package com.alphire.alphalib.drive;

import com.alphire.alphalib.drive.config.TankConfig;
import com.alphire.alphalib.drive.kinematics.TankKinematics;
import com.alphire.alphalib.math.DriveMath;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Objects;

/**
 * Concrete 2-motor or 4-motor differential (tank) drivetrain implementation.
 *
 * <p>Implements {@link Drivetrain}; the {@code vy} component in {@link #drive(double, double, double)}
 * is ignored because a tank drive is non-holonomic.
 */
public class TankDrive implements Drivetrain {

    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;

    private double maxSpeed = 1.0;

    /**
     * Creates a 2-motor tank drivetrain.
     *
     * @param left  left drive motor
     * @param right right drive motor
     */
    public TankDrive(DcMotorEx left, DcMotorEx right) {
        this.frontLeft = Objects.requireNonNull(left, "left must not be null");
        this.frontRight = Objects.requireNonNull(right, "right must not be null");
        this.backLeft = null;
        this.backRight = null;
    }

    /**
     * Creates a 4-motor tank drivetrain.
     *
     * @param frontLeft  front-left drive motor
     * @param frontRight front-right drive motor
     * @param backLeft   back-left drive motor
     * @param backRight  back-right drive motor
     */
    public TankDrive(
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
     * Creates and configures a 2- or 4-motor tank drivetrain from a {@link HardwareMap} and config.
     *
     * @param hardwareMap FTC robot hardware map
     * @param config      tank configuration
     */
    public TankDrive(HardwareMap hardwareMap, TankConfig config) {
        Objects.requireNonNull(hardwareMap, "hardwareMap must not be null");
        Objects.requireNonNull(config, "config must not be null");
        config.validate();

        this.frontLeft = hardwareMap.get(DcMotorEx.class, config.frontLeftName.get());
        this.frontRight = hardwareMap.get(DcMotorEx.class, config.frontRightName.get());
        if (config.isFourMotor()) {
            this.backLeft = hardwareMap.get(DcMotorEx.class, config.backLeftName.get());
            this.backRight = hardwareMap.get(DcMotorEx.class, config.backRightName.get());
            setDirections(
                    config.frontLeftDirection.get(),
                    config.frontRightDirection.get(),
                    config.backLeftDirection.get(),
                    config.backRightDirection.get()
            );
        } else {
            this.backLeft = null;
            this.backRight = null;
            setDirections(
                    config.frontLeftDirection.get(),
                    config.frontRightDirection.get()
            );
        }
        setZeroPowerBehavior(config.zeroPowerBehavior.get());
        setMode(config.runMode.get());
        setMaxSpeed(config.maxSpeed.get());
    }

    @Override
    public void drive(double vx, double vy, double omega) {
        arcadeDrive(vx, omega);
    }

    /**
     * Drives the robot using arcade inputs ({@code vx} forward, {@code omega} CCW).
     *
     * @param vx    forward/backward velocity ({@code +} forward)
     * @param omega rotational velocity ({@code +} CCW)
     */
    public void arcadeDrive(double vx, double omega) {
        applyWheelSpeeds(TankKinematics.fromArcade(vx, omega, maxSpeed));
    }

    /**
     * Drives the robot with direct left and right side commands.
     *
     * @param leftSpeed  left side velocity
     * @param rightSpeed right side velocity
     */
    public void tankDrive(double leftSpeed, double rightSpeed) {
        applyWheelSpeeds(TankKinematics.fromTank(leftSpeed, rightSpeed, maxSpeed));
    }

    private void applyWheelSpeeds(TankKinematics.WheelSpeeds speeds) {
        frontLeft.setPower(speeds.left);
        frontRight.setPower(speeds.right);
        if (backLeft != null && backRight != null) {
            backLeft.setPower(speeds.left);
            backRight.setPower(speeds.right);
        }
    }

    @Override
    public void stop() {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        if (backLeft != null && backRight != null) {
            backLeft.setPower(0.0);
            backRight.setPower(0.0);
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
     * Applies the given zero-power behavior to all motors (2 or 4).
     *
     * @param behavior zero-power behavior
     */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        Objects.requireNonNull(behavior, "behavior must not be null");
        frontLeft.setZeroPowerBehavior(behavior);
        frontRight.setZeroPowerBehavior(behavior);
        if (backLeft != null && backRight != null) {
            backLeft.setZeroPowerBehavior(behavior);
            backRight.setZeroPowerBehavior(behavior);
        }
    }

    /**
     * Applies the given run mode to all motors (2 or 4).
     *
     * @param mode motor run mode
     */
    public void setMode(DcMotor.RunMode mode) {
        Objects.requireNonNull(mode, "mode must not be null");
        frontLeft.setMode(mode);
        frontRight.setMode(mode);
        if (backLeft != null && backRight != null) {
            backLeft.setMode(mode);
            backRight.setMode(mode);
        }
    }

    /**
     * Sets left and right motor directions. In 4-motor mode, applies the same directions to
     * {@code backLeft} and {@code backRight}.
     *
     * @param leftDir  left side motor direction
     * @param rightDir right side motor direction
     */
    public void setDirections(DcMotorSimple.Direction leftDir, DcMotorSimple.Direction rightDir) {
        DcMotorSimple.Direction checkedLeft =
                Objects.requireNonNull(leftDir, "leftDir must not be null");
        DcMotorSimple.Direction checkedRight =
                Objects.requireNonNull(rightDir, "rightDir must not be null");
        frontLeft.setDirection(checkedLeft);
        frontRight.setDirection(checkedRight);
        if (backLeft != null && backRight != null) {
            backLeft.setDirection(checkedLeft);
            backRight.setDirection(checkedRight);
        }
    }

    /**
     * Sets motor directions independently for all four motors in a 4-motor tank drive.
     *
     * @param frontLeftDir  front-left motor direction
     * @param frontRightDir front-right motor direction
     * @param backLeftDir   back-left motor direction
     * @param backRightDir  back-right motor direction
     * @throws IllegalStateException if this tank drive is configured with only 2 motors
     */
    public void setDirections(
            DcMotorSimple.Direction frontLeftDir,
            DcMotorSimple.Direction frontRightDir,
            DcMotorSimple.Direction backLeftDir,
            DcMotorSimple.Direction backRightDir) {
        if (backLeft == null || backRight == null) {
            throw new IllegalStateException(
                    "Cannot set back motor directions on a 2-motor TankDrive");
        }
        frontLeft.setDirection(Objects.requireNonNull(frontLeftDir, "frontLeftDir must not be null"));
        frontRight.setDirection(Objects.requireNonNull(frontRightDir, "frontRightDir must not be null"));
        backLeft.setDirection(Objects.requireNonNull(backLeftDir, "backLeftDir must not be null"));
        backRight.setDirection(Objects.requireNonNull(backRightDir, "backRightDir must not be null"));
    }

    /**
     * Returns the number of motors owned by this drivetrain ({@code 2} or {@code 4}).
     *
     * @return {@code 4} for 4-motor mode, otherwise {@code 2}
     */
    public int getMotorCount() {
        return backLeft != null ? 4 : 2;
    }
}
