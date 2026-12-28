package com.alphire.alphalib.drive.kinematics;

import com.alphire.alphalib.math.DriveMath;

import java.util.Objects;

/**
 * Pure kinematic calculations for a 4-motor mecanum drivetrain.
 *
 * <p>Coordinate convention: {@code +vx} forward, {@code +vy} left, {@code +omega} CCW.
 */
public final class MecanumKinematics {

    private MecanumKinematics() {
    }

    /**
     * Immutable normalized wheel speeds for a mecanum drivetrain.
     */
    public static final class WheelSpeeds {
        /** Front-left wheel speed. */
        public final double fl;
        /** Front-right wheel speed. */
        public final double fr;
        /** Back-left wheel speed. */
        public final double bl;
        /** Back-right wheel speed. */
        public final double br;

        /**
         * Creates a wheel-speed tuple for a mecanum drivebase.
         *
         * @param fl front-left wheel speed
         * @param fr front-right wheel speed
         * @param bl back-left wheel speed
         * @param br back-right wheel speed
         */
        public WheelSpeeds(double fl, double fr, double bl, double br) {
            this.fl = fl;
            this.fr = fr;
            this.bl = bl;
            this.br = br;
        }

        /**
         * Returns the speeds as a 4-element array ordered {@code {fl, fr, bl, br}}.
         *
         * @return copy of wheel speeds
         */
        public double[] toArray() {
            return new double[]{fl, fr, bl, br};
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
            return Double.compare(that.fl, fl) == 0
                    && Double.compare(that.fr, fr) == 0
                    && Double.compare(that.bl, bl) == 0
                    && Double.compare(that.br, br) == 0;
        }

        @Override
        public int hashCode() {
            return Objects.hash(fl, fr, bl, br);
        }

        @Override
        public String toString() {
            return "WheelSpeeds{fl=" + fl + ", fr=" + fr + ", bl=" + bl + ", br=" + br + "}";
        }
    }

    /**
     * Computes normalized mecanum wheel speeds with a unit strafe multiplier ({@code 1.0}).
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
     * Computes normalized mecanum wheel speeds with a configurable strafe multiplier.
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
        double strafe = vy * strafeMultiplier;
        double[] raw = {
                vx - strafe - omega, // Front Left
                vx + strafe + omega, // Front Right
                vx + strafe - omega, // Back Left
                vx - strafe + omega  // Back Right
        };
        DriveMath.normalize(raw, maxSpeed);
        return new WheelSpeeds(raw[0], raw[1], raw[2], raw[3]);
    }
}
