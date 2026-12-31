package com.alphire.alphalib.tuning.controller;

/**
 * Supported closed-loop controller types exposed by AlphaTune.
 */
public enum ControllerType {
    ALPHA_HYBRID("alphahybrid", "AlphaHybrid Controller",
            "Bang-Bang + Feedforward + PID fusion with slew limiting, battery compensation, and live graphing."),
    PID("pid", "PID Controller",
            "Proportional-Integral-Derivative feedback tuning with anti-windup, derivative filtering, and live graphing."),
    FEEDFORWARD("feedforward", "Feedforward Controller",
            "Physics-based kS/kV/kA/kG/kCos feedforward tuning with gravity hold and velocity tests."),
    BANG_BANG("bangbang", "Bang-Bang Controller",
            "High-authority on/off and asymmetric coast-band tuning with hysteresis and live graphing.");

    private final String id;
    private final String displayName;
    private final String description;

    ControllerType(String id, String displayName, String description) {
        this.id = id;
        this.displayName = displayName;
        this.description = description;
    }

    public String getId() {
        return id;
    }

    public String getDisplayName() {
        return displayName;
    }

    public String getDescription() {
        return description;
    }

    public static ControllerType fromId(String id) {
        if (id == null) {
            return null;
        }
        String norm = id.trim().toLowerCase(java.util.Locale.US);
        for (ControllerType type : values()) {
            if (type.id.equals(norm) || type.name().toLowerCase(java.util.Locale.US).equals(norm)) {
                return type;
            }
        }
        return null;
    }
}
