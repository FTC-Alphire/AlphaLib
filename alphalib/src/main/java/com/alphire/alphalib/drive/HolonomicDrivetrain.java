package com.alphire.alphalib.drive;

import com.alphire.alphalib.math.DriveMath;

/**
 * Contract for holonomic drivetrains (such as Mecanum and H-Drive) that can translate
 * along both the forward and lateral axes independently of heading.
 */
public interface HolonomicDrivetrain extends Drivetrain {

    /**
     * Drives the robot using field-relative normalized velocities.
     *
     * @param vx             field-relative forward velocity ({@code +} field-forward)
     * @param vy             field-relative lateral velocity ({@code +} field-left)
     * @param omega          rotational velocity ({@code +} CCW)
     * @param headingRadians robot heading in radians ({@code +} CCW from field-forward)
     */
    default void driveFieldCentric(double vx, double vy, double omega, double headingRadians) {
        double[] robotVel = DriveMath.fieldToRobot(vx, vy, headingRadians);
        drive(robotVel[0], robotVel[1], omega);
    }
}
