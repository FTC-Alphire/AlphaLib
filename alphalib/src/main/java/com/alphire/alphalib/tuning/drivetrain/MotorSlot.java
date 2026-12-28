package com.alphire.alphalib.tuning.drivetrain;

import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Immutable descriptor for a physical motor slot on a robot drivetrain.
 */
public final class MotorSlot {

    /** Expected motion when positive power is applied to a wheel driving forward. */
    public static final String MOTION_FORWARD = "forward";
    /** Expected motion when positive power is applied to a center strafe wheel. */
    public static final String MOTION_STRAFE_LEFT = "strafe_left";

    private final String id;
    private final String label;
    private final String expectedMotion;
    private final boolean optional;

    /**
     * Creates a motor slot descriptor.
     *
     * @param id             slot identifier (for example {@code "frontLeft"})
     * @param label          human-readable label (for example {@code "Front Left"})
     * @param expectedMotion expected positive motion ({@link #MOTION_FORWARD} or {@link #MOTION_STRAFE_LEFT})
     * @param optional       whether the slot can be omitted depending on motor count
     */
    public MotorSlot(String id, String label, String expectedMotion, boolean optional) {
        this.id = id;
        this.label = label;
        this.expectedMotion = expectedMotion;
        this.optional = optional;
    }

    /**
     * Returns the slot identifier.
     *
     * @return slot ID
     */
    public String getId() {
        return id;
    }

    /**
     * Returns the human-readable slot label.
     *
     * @return slot label
     */
    public String getLabel() {
        return label;
    }

    /**
     * Returns the expected robot motion for positive motor output.
     *
     * @return expected motion key
     */
    public String getExpectedMotion() {
        return expectedMotion;
    }

    /**
     * Returns whether this slot is optional.
     *
     * @return {@code true} if optional
     */
    public boolean isOptional() {
        return optional;
    }

    /**
     * Serializes this slot and its live runtime status into a JSON object for the web UI.
     *
     * @param motorName      configured HardwareMap motor name (may be {@code null})
     * @param direction      configured direction
     * @param active         whether this slot is enabled for the current motor count
     * @param spinning       whether this slot is currently being driven
     * @param commandedPower current commanded motor power
     * @param tickDelta      encoder tick delta since start of last pulse, or {@code null}
     * @return JSON representation
     */
    public JsonObject toJson(
            String motorName,
            DcMotorSimple.Direction direction,
            boolean active,
            boolean spinning,
            double commandedPower,
            Integer tickDelta) {
        JsonObject obj = new JsonObject();
        obj.addProperty("id", id);
        obj.addProperty("label", label);
        if (motorName != null) {
            obj.addProperty("name", motorName);
        } else {
            obj.addProperty("name", "");
        }
        obj.addProperty("direction", direction != null ? direction.name() : DcMotorSimple.Direction.FORWARD.name());
        obj.addProperty("expectedMotion", expectedMotion);
        obj.addProperty("optional", optional);
        obj.addProperty("active", active);
        obj.addProperty("spinning", spinning);
        obj.addProperty("commandedPower", commandedPower);
        if (tickDelta != null) {
            obj.addProperty("tickDelta", tickDelta);
        }
        return obj;
    }
}
