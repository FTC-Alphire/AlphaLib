package com.alphire.alphalib.drive.kinematics;

import com.alphire.alphalib.math.DriveMath;

import java.util.Objects;

/**
 * Pure kinematic calculations for an H-Drive (differential left/right plus center strafe pod).
 *
 * <p>Coordinate convention: {@code +vx} forward, {@code +vy} left, {@code +omega} CCW.
 */
public final class HDriveKinematics {

    private HDriveKinematics() {
    }

    /**
     * Immutable normalized wheel speeds for an H-Drive drivetrain.
     */
    public static final class WheelSpeeds {
        /** Left drive wheel speed. */
        public final double left;
        /** Right drive wheel speed. */
        public final double right;
        /** Center strafe wheel speed. */
        public final double strafe;

        /**
         * Creates a wheel-speed tuple for an H-Drive.
         *
         * @param left   left wheel speed
         * @param right  right wheel speed
         * @param strafe center strafe wheel speed
         */
        public WheelSpeeds(double left, double right, double strafe) {
            this.left = left;
            this.right = right;
            this.strafe = strafe;
        }

        /**
         * Returns the speeds as a 3-element array ordered {@code {left, right, strafe}}.
         *
         * @return copy of wheel speeds
         */
        public double[] toArray() {
            return new double[]{left, right, strafe};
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
                    && Double.compare(that.right, right) == 0
                    && Double.compare(that.strafe, strafe) == 0;
        }

        @Override
        public int hashCode() {
            return Objects.hash(left, right, strafe);
        }

        @Override
        public String toString() {
            return "WheelSpeeds{left=" + left + ", right=" + right + ", strafe=" + strafe + "}";
        }
    }

    /**
     * Computes normalized H-Drive wheel speeds with a unit strafe multiplier ({@code 1.0}).
     *
     * @param vx       forward/backward velocity ({@code +} forward)
     * @param vy       strafe velocity ({@code +} left)
     * @param omega    rotational velocity ({@code +} CCW)
     * @param maxSpeed maximum allowed wheel speed magnitude
     * @return normalized wheel speeds
     */
    public static WheelSpeeds calculate(double vx, double vy, double omega, double maxSpeed) {
        return calculate(vx, vy, omega, 1.0, maxSpeed);
    }

    /**
     * Computes normalized H-Drive wheel speeds with a configurable strafe multiplier.
     *
     * @param vx               forward/backward velocity ({@code +} forward)
     * @param vy               strafe velocity ({@code +} left)
     * @param omega            rotational velocity ({@code +} CCW)
     * @param strafeMultiplier scaling factor applied to {@code vy} before normalization
     * @param maxSpeed         maximum allowed wheel speed magnitude
     * @return normalized wheel speeds
     */
    public static WheelSpeeds calculate(
            double vx, double vy, double omega, double strafeMultiplier, double maxSpeed) {
        double[] raw = {
                vx - omega,            // Left
                vx + omega,            // Right
                vy * strafeMultiplier  // Strafe
        };
        DriveMath.normalize(raw, maxSpeed);
        return new WheelSpeeds(raw[0], raw[1], raw[2]);
    }
}
