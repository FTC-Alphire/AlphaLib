package com.alphire.alphalib.math.controller;

/**
 * Generalized physics-based feedforward model supporting simple DC motors/flywheels
 * ({@code kS, kV, kA}), linear elevators/slides ({@code + kG}), and pivoting arms
 * ({@code + kCos * cos(positionRadians + angleOffsetRadians)}).
 *
 * <p>All gains and inputs are sanitized against non-finite values.
 */
public class Feedforward {

    private double kS;
    private double kV;
    private double kA;
    private double kG;
    private double kCos;
    private double angleToRadiansScale = 1.0;
    private double angleOffsetRadians;

    /**
     * Creates a simple feedforward model with static friction and velocity gains.
     *
     * @param kS static friction voltage/output gain
     * @param kV velocity gain (output per unit velocity)
     */
    public Feedforward(double kS, double kV) {
        this(kS, kV, 0.0, 0.0, 0.0);
    }

    /**
     * Creates a simple feedforward model with static, velocity, and acceleration gains.
     *
     * @param kS static friction gain
     * @param kV velocity gain
     * @param kA acceleration gain
     */
    public Feedforward(double kS, double kV, double kA) {
        this(kS, kV, kA, 0.0, 0.0);
    }

    /**
     * Creates a full feedforward model including constant and cosine gravity terms.
     *
     * @param kS   static friction gain
     * @param kV   velocity gain
     * @param kA   acceleration gain
     * @param kG   constant gravity compensation gain (elevators/slides)
     * @param kCos cosine gravity compensation gain (pivoting arms)
     */
    public Feedforward(double kS, double kV, double kA, double kG, double kCos) {
        this.kS = Controller.sanitizeFinite(kS, 0.0);
        this.kV = Controller.sanitizeFinite(kV, 0.0);
        this.kA = Controller.sanitizeFinite(kA, 0.0);
        this.kG = Controller.sanitizeFinite(kG, 0.0);
        this.kCos = Controller.sanitizeFinite(kCos, 0.0);
        this.angleOffsetRadians = 0.0;
    }

    /**
     * Creates a simple motor/flywheel feedforward model with {@code kS} and {@code kV}.
     */
    public static Feedforward simple(double kS, double kV) {
        return new Feedforward(kS, kV);
    }

    /**
     * Creates a simple motor/flywheel feedforward model with {@code kS}, {@code kV}, and {@code kA}.
     */
    public static Feedforward simple(double kS, double kV, double kA) {
        return new Feedforward(kS, kV, kA);
    }

    /**
     * Creates a linear elevator/slide feedforward model with {@code kS}, {@code kG}, and {@code kV}.
     */
    public static Feedforward elevator(double kS, double kG, double kV) {
        return new Feedforward(kS, kV, 0.0, kG, 0.0);
    }

    /**
     * Creates a linear elevator/slide feedforward model with {@code kS}, {@code kG}, {@code kV}, and {@code kA}.
     */
    public static Feedforward elevator(double kS, double kG, double kV, double kA) {
        return new Feedforward(kS, kV, kA, kG, 0.0);
    }

    /**
     * Creates a pivoting arm feedforward model with {@code kS}, {@code kCos}, and {@code kV}.
     */
    public static Feedforward arm(double kS, double kCos, double kV) {
        return new Feedforward(kS, kV, 0.0, 0.0, kCos);
    }

    /**
     * Creates a pivoting arm feedforward model with {@code kS}, {@code kCos}, {@code kV}, and {@code kA}.
     */
    public static Feedforward arm(double kS, double kCos, double kV, double kA) {
        return new Feedforward(kS, kV, kA, 0.0, kCos);
    }

    /**
     * Computes feedforward output for a velocity target (zero acceleration).
     *
     * @param velocity desired velocity
     * @return feedforward output
     */
    public double calculate(double velocity) {
        return calculate(velocity, 0.0);
    }

    /**
     * Computes feedforward output for a velocity and acceleration target (including {@code kG}).
     *
     * @param velocity     desired velocity
     * @param acceleration desired acceleration
     * @return feedforward output
     */
    public double calculate(double velocity, double acceleration) {
        return calculateStatic(velocity)
                + Controller.sanitizeFinite(kG, 0.0)
                + calculateVelocity(velocity)
                + calculateAcceleration(acceleration);
    }

    /**
     * Computes full feedforward output including angle-dependent cosine gravity compensation.
     *
     * @param positionRadians mechanism angle in radians (horizontal = {@code 0} before offset)
     * @param velocity        desired velocity
     * @param acceleration    desired acceleration
     * @return feedforward output
     */
    public double calculate(double positionRadians, double velocity, double acceleration) {
        return calculateStatic(velocity)
                + calculateGravity(positionRadians)
                + calculateVelocity(velocity)
                + calculateAcceleration(acceleration);
    }

    /**
     * Computes signed static friction output {@code kS * signum(direction)}
     * (or {@code 0.0} when {@code direction} is zero or non-finite).
     *
     * @param direction desired motion direction or velocity
     * @return signed static friction term
     */
    public double calculateStatic(double direction) {
        if (!Double.isFinite(direction) || direction == 0.0) {
            return 0.0;
        }
        return Controller.sanitizeFinite(kS, 0.0) * Math.signum(direction);
    }

    /**
     * Computes total gravity compensation
     * {@code kG + kCos * cos(position * angleToRadiansScale + angleOffsetRadians)}.
     *
     * @param position mechanism angle (in radians by default, or scaled via {@link #setAngleToRadiansScale(double)})
     * @return gravity compensation term
     */
    public double calculateGravity(double position) {
        double safeKg = Controller.sanitizeFinite(kG, 0.0);
        double safeKCos = Controller.sanitizeFinite(kCos, 0.0);
        if (safeKCos == 0.0 || !Double.isFinite(position)) {
            return safeKg;
        }
        double scale = Controller.sanitizeFinite(angleToRadiansScale, 1.0);
        double offset = Controller.sanitizeFinite(angleOffsetRadians, 0.0);
        double cosTerm = safeKCos * Math.cos((position * scale) + offset);
        return Controller.sanitizeFinite(safeKg + cosTerm, safeKg);
    }

    /**
     * Computes velocity feedforward {@code kV * velocity}.
     *
     * @param velocity desired velocity
     * @return velocity term
     */
    public double calculateVelocity(double velocity) {
        if (!Double.isFinite(velocity)) {
            return 0.0;
        }
        return Controller.sanitizeFinite(kV * velocity, 0.0);
    }

    /**
     * Computes acceleration feedforward {@code kA * acceleration}.
     *
     * @param acceleration desired acceleration
     * @return acceleration term
     */
    public double calculateAcceleration(double acceleration) {
        if (!Double.isFinite(acceleration)) {
            return 0.0;
        }
        return Controller.sanitizeFinite(kA * acceleration, 0.0);
    }

    public double getKS() {
        return kS;
    }

    public void setKS(double kS) {
        this.kS = Controller.sanitizeFinite(kS, 0.0);
    }

    public double getKV() {
        return kV;
    }

    public void setKV(double kV) {
        this.kV = Controller.sanitizeFinite(kV, 0.0);
    }

    public double getKA() {
        return kA;
    }

    public void setKA(double kA) {
        this.kA = Controller.sanitizeFinite(kA, 0.0);
    }

    public double getKG() {
        return kG;
    }

    public void setKG(double kG) {
        this.kG = Controller.sanitizeFinite(kG, 0.0);
    }

    public double getKCos() {
        return kCos;
    }

    public void setKCos(double kCos) {
        this.kCos = Controller.sanitizeFinite(kCos, 0.0);
    }

    public double getAngleToRadiansScale() {
        return angleToRadiansScale;
    }

    /**
     * Sets the multiplier converting position units into radians before evaluating
     * {@code cos(position * angleToRadiansScale + angleOffsetRadians)}.
     * Non-finite or non-positive values fall back to {@code 1.0}.
     *
     * @param angleToRadiansScale scale factor (e.g., {@code Math.PI / 180.0} for degrees)
     */
    public void setAngleToRadiansScale(double angleToRadiansScale) {
        if (Double.isFinite(angleToRadiansScale) && angleToRadiansScale > 0.0) {
            this.angleToRadiansScale = angleToRadiansScale;
        } else {
            this.angleToRadiansScale = 1.0;
        }
    }

    public double getAngleOffsetRadians() {
        return angleOffsetRadians;
    }

    public void setAngleOffsetRadians(double angleOffsetRadians) {
        this.angleOffsetRadians = Controller.sanitizeFinite(angleOffsetRadians, 0.0);
    }
}
