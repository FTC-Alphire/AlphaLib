package com.alphire.alphalib.tuning.controller;

import java.util.Locale;

/**
 * Engineering units for controller tuning setpoints, limits, and telemetry.
 */
public enum MechanismUnit {
    INCHES("in", false),
    MM("mm", false),
    CM("cm", false),
    DEGREES("deg", true),
    RADIANS("rad", true),
    ROTATIONS("rot", true),
    TICKS("ticks", false),
    RPM("RPM", false);

    private final String symbol;
    private final boolean angular;

    MechanismUnit(String symbol, boolean angular) {
        this.symbol = symbol;
        this.angular = angular;
    }

    public String getSymbol() {
        return symbol;
    }

    public boolean isAngular() {
        return angular;
    }

    public boolean isLinear() {
        return this == INCHES || this == MM || this == CM;
    }

    /**
     * Returns the scale factor converting a value in this angular unit to radians.
     */
    public double toRadiansScale() {
        switch (this) {
            case DEGREES:
                return Math.PI / 180.0;
            case ROTATIONS:
                return 2.0 * Math.PI;
            case RADIANS:
            default:
                return 1.0;
        }
    }

    public static MechanismUnit parse(String raw) {
        if (raw == null) {
            throw new IllegalArgumentException("unit must not be null");
        }
        return MechanismUnit.valueOf(raw.trim().toUpperCase(Locale.US));
    }
}
