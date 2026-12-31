package com.alphire.alphalib.tuning.controller;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Mechanism categories supported by AlphaTune controller tuners.
 */
public enum MechanismType {
    ELEVATOR("Elevator / Linear Slide", true, MechanismUnit.INCHES,
            Arrays.asList(MechanismUnit.INCHES, MechanismUnit.MM, MechanismUnit.CM,
                    MechanismUnit.ROTATIONS, MechanismUnit.TICKS)),
    ARM("Arm / Pivot", true, MechanismUnit.DEGREES,
            Arrays.asList(MechanismUnit.DEGREES, MechanismUnit.RADIANS, MechanismUnit.ROTATIONS)),
    TURRET("Turret", true, MechanismUnit.DEGREES,
            Arrays.asList(MechanismUnit.DEGREES, MechanismUnit.RADIANS, MechanismUnit.ROTATIONS)),
    GENERAL_POSITION("General Position", true, MechanismUnit.DEGREES,
            Arrays.asList(MechanismUnit.DEGREES, MechanismUnit.RADIANS,
                    MechanismUnit.ROTATIONS, MechanismUnit.TICKS)),
    SHOOTER("Shooter / Flywheel", false, MechanismUnit.RPM,
            Collections.singletonList(MechanismUnit.RPM)),
    VELOCITY("Roller / Intake / Wheel", false, MechanismUnit.RPM,
            Collections.singletonList(MechanismUnit.RPM));

    private final String displayName;
    private final boolean positionMechanism;
    private final MechanismUnit defaultUnit;
    private final List<MechanismUnit> allowedUnits;

    MechanismType(
            String displayName,
            boolean positionMechanism,
            MechanismUnit defaultUnit,
            List<MechanismUnit> allowedUnits) {
        this.displayName = displayName;
        this.positionMechanism = positionMechanism;
        this.defaultUnit = defaultUnit;
        this.allowedUnits = Collections.unmodifiableList(allowedUnits);
    }

    public String getDisplayName() {
        return displayName;
    }

    public boolean isPositionMechanism() {
        return positionMechanism;
    }

    public MechanismUnit getDefaultUnit() {
        return defaultUnit;
    }

    public List<MechanismUnit> getAllowedUnits() {
        return allowedUnits;
    }

    public boolean supportsUnit(MechanismUnit unit) {
        return unit != null && allowedUnits.contains(unit);
    }

    public static MechanismType parse(String raw) {
        if (raw == null) {
            throw new IllegalArgumentException("mechanismType must not be null");
        }
        return MechanismType.valueOf(raw.trim().toUpperCase(Locale.US));
    }
}
