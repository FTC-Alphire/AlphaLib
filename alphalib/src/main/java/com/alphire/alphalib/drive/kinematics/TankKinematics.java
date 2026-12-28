package com.alphire.alphalib.drive.kinematics;

import com.alphire.alphalib.math.DriveMath;

import java.util.Objects;

/**
 * Pure kinematic calculations for a differential (tank) drivetrain.
 *
 * <p>Coordinate convention: {@code +vx} forward, {@code +omega} CCW.
 */
public final class TankKinematics {

    private TankKinematics() {
    }

    /**
     * Immutable normalized left/right wheel speeds for a tank drivetrain.
     */
    public static final class WheelSpeeds {
        /** Left side wheel speed. */
        public final double left;
        /** Right side wheel speed. */
        public final double right;

        /**
         * Creates a wheel-speed pair for a tank drivebase.
         *
         * @param left  left side wheel speed
         * @param right right side wheel speed
         */
        public WheelSpeeds(double left, double right) {
            this.left = left;
            this.right = right;
        }

        /**
         * Returns the speeds as a 2-element array ordered {@code {left, right}}.
         *
         * @return copy of wheel speeds
         */
        public double[] toArray() {
            return new double[]{left, right};
        }

        @Override
        public boolean equals(Object o) {
            if (this == o) {
                return true;
            }
            if (!(o instanceof WheelSpeeds)) {
                return false;
            }
            WheelSpeeds that = (WheelSpeeds) o;
            return Double.compare(that.left, left) == 0
                    && Double.compare(that.right, right) == 0;
        }

        @Override
        public int hashCode() {
            return Objects.hash(left, right);
        }

        @Override
        public String toString() {
            return "WheelSpeeds{left=" + left + ", right=" + right + "}";
        }
    }

    /**
     * Computes normalized wheel speeds from arcade inputs ({@code vx} forward, {@code omega} CCW).
     *
     * @param vx       forward/backward velocity ({@code +} forward)
     * @param omega    rotational velocity ({@code +} CCW)
     * @param maxSpeed maximum allowed wheel speed magnitude
     * @return normalized left and right wheel speeds
     */
    public static WheelSpeeds fromArcade(double vx, double omega, double maxSpeed) {
        double[] raw = {
                vx - omega, // Left
                vx + omega  // Right
        };
        DriveMath.normalize(raw, maxSpeed);
        return new WheelSpeeds(raw[0], raw[1]);
    }

    /**
     * Computes normalized wheel speeds from direct left and right tank commands.
     *
     * @param leftSpeed  desired left side speed
     * @param rightSpeed desired right side speed
     * @param maxSpeed   maximum allowed wheel speed magnitude
     * @return normalized left and right wheel speeds
     */
    public static WheelSpeeds fromTank(double leftSpeed, double rightSpeed, double maxSpeed) {
        double[] raw = {
                leftSpeed,
                rightSpeed
        };
        DriveMath.normalize(raw, maxSpeed);
        return new WheelSpeeds(raw[0], raw[1]);
    }
}
