package com.alphire.alphalib.math;

import java.util.Arrays;

/**
 * Stateless math utilities for drivetrain input conditioning, velocity normalization,
 * and field-to-robot frame rotation.
 *
 * <p>All angular quantities use radians with counter-clockwise (CCW) positive.
 * Linear velocities follow {@code +vx} forward and {@code +vy} left.
 */
public final class DriveMath {

    private DriveMath() {
    }

    /**
     * Clamps {@code value} to the inclusive range {@code [min, max]}.
     *
     * @param value input value
     * @param min   lower bound
     * @param max   upper bound
     * @return clamped value
     */
    public static double clamp(double value, double min, double max) {
        if (min > max) {
            throw new IllegalArgumentException("min (" + min + ") must be <= max (" + max + ")");
        }
        return Math.max(min, Math.min(max, value));
    }

    /**
     * Applies a linear deadband to an input expected in {@code [-1.0, 1.0]}.
     * Inputs with magnitude strictly less than {@code deadband} become {@code 0.0};
     * remaining values are linearly rescaled to cover {@code [0.0, 1.0]} while preserving sign.
     *
     * @param input    raw input value
     * @param deadband deadband threshold
     * @return deadband-adjusted input
     */
    public static double applyDeadband(double input, double deadband) {
        if (deadband >= 1.0) {
            return 0.0;
        }
        if (deadband <= 0.0) {
            return input;
        }
        double absInput = Math.abs(input);
        if (absInput < deadband) {
            return 0.0;
        }
        double scaled = (absInput - deadband) / (1.0 - deadband);
        return Math.copySign(scaled, input);
    }

    /**
     * Applies a deadband followed by an exponential response curve while preserving sign.
     *
     * @param input    raw input value
     * @param deadband deadband threshold
     * @param exponent curve exponent (for example {@code 2.0} for squared inputs)
     * @return conditioned input
     */
    public static double applyDeadbandAndCurve(double input, double deadband, double exponent) {
        if (deadband >= 1.0) {
            return 0.0;
        }
        double absInput = Math.abs(input);
        if (absInput < deadband) {
            return 0.0;
        }
        double scaled = deadband <= 0.0 ? absInput : (absInput - deadband) / (1.0 - deadband);
        return Math.copySign(Math.pow(scaled, exponent), input);
    }

    /**
     * Proportionally scales {@code speeds} in place so that no element exceeds {@code maxSpeed}
     * in magnitude. If {@code maxSpeed <= 0.0}, all elements are set to {@code 0.0}.
     *
     * @param speeds   array of wheel speeds to normalize in place
     * @param maxSpeed maximum allowed magnitude
     */
    public static void normalize(double[] speeds, double maxSpeed) {
        if (maxSpeed <= 0.0) {
            Arrays.fill(speeds, 0.0);
            return;
        }
        double peak = 0.0;
        for (double s : speeds) {
            peak = Math.max(peak, Math.abs(s));
        }
        if (peak > maxSpeed && peak > 0.0) {
            for (int i = 0; i < speeds.length; i++) {
                speeds[i] = (speeds[i] / peak) * maxSpeed;
            }
        }
    }

    /**
     * Rotates field-relative translational velocities into the robot frame.
     *
     * <p>Convention: {@code +vx} forward, {@code +vy} left, {@code headingRadians} positive CCW
     * from field-forward.
     *
     * @param vxField        field-relative forward velocity
     * @param vyField        field-relative left velocity
     * @param headingRadians robot heading in radians (CCW positive)
     * @return two-element array {@code {vxRobot, vyRobot}}
     */
    public static double[] fieldToRobot(double vxField, double vyField, double headingRadians) {
        double cos = Math.cos(headingRadians);
        double sin = Math.sin(headingRadians);
        double vxRobot = vxField * cos + vyField * sin;
        double vyRobot = -vxField * sin + vyField * cos;
        return new double[]{vxRobot, vyRobot};
    }
}
