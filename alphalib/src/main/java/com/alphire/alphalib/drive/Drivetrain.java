package com.alphire.alphalib.drive;

/**
 * Minimal contract for any robot drivetrain.
 *
 * <p>Coordinate convention:
 * <ul>
 *     <li>{@code +vx}: forward</li>
 *     <li>{@code +vy}: left (ignored by non-holonomic drivetrains)</li>
 *     <li>{@code +omega}: counter-clockwise (CCW) rotation</li>
 * </ul>
 */
public interface Drivetrain {

    /**
     * Drives the robot using normalized velocities in {@code [-1.0, 1.0]}.
     *
     * @param vx    forward/backward velocity ({@code +} forward)
     * @param vy    strafe velocity ({@code +} left; ignored by non-holonomic drives)
     * @param omega rotational velocity ({@code +} CCW)
     */
    void drive(double vx, double vy, double omega);

    /**
     * Immediately sets all drive motor powers to zero.
     */
    void stop();
}
