package com.alphire.alphalib.tuning.drivetrain;

import com.alphire.alphalib.math.DriveMath;
import com.alphire.alphalib.tuning.procedure.TunerContext;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;
import java.util.Locale;

/**
 * Shared safety bounds, hardware helpers, JSON parsing, and Java formatting utilities used by
 * the built-in drivetrain tuning procedures.
 */
public final class DrivetrainTunerSupport {

    /** Maximum absolute power allowed during a single-motor spin test. */
    public static final double MAX_SINGLE_MOTOR_TEST_POWER = 0.6;
    /** Default absolute power used during a single-motor spin test. */
    public static final double DEFAULT_SINGLE_MOTOR_TEST_POWER = 0.3;
    /** Minimum allowed pulse duration in milliseconds. */
    public static final long MIN_DURATION_MS = 100L;
    /** Maximum allowed pulse duration in milliseconds. */
    public static final long MAX_DURATION_MS = 3000L;
    /** Default single-motor spin duration in milliseconds. */
    public static final long DEFAULT_SPIN_DURATION_MS = 1200L;
    /** Default full-drivetrain test pulse duration in milliseconds. */
    public static final long DEFAULT_DRIVE_DURATION_MS = 600L;

    private DrivetrainTunerSupport() {
    }

    static double clampSpinPower(double power) {
        if (!Double.isFinite(power)) {
            throw new IllegalArgumentException("power must be finite");
        }
        return DriveMath.clamp(power, -MAX_SINGLE_MOTOR_TEST_POWER, MAX_SINGLE_MOTOR_TEST_POWER);
    }

    static long clampDurationMs(long durationMs) {
        return Math.max(MIN_DURATION_MS, Math.min(MAX_DURATION_MS, durationMs));
    }

    static double clampUnitVelocity(double value, String fieldName) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException(fieldName + " must be finite");
        }
        return DriveMath.clamp(value, -1.0, 1.0);
    }

    static double validateMaxSpeed(double value) {
        if (!Double.isFinite(value) || value < 0.0 || value > 1.0) {
            throw new IllegalArgumentException("maxSpeed must be finite and in [0.0, 1.0]");
        }
        return value;
    }

    static double validateStrafeMultiplier(double value) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException("strafeMultiplier must be finite and > 0.0");
        }
        return value;
    }

    static void requireHardwareReady(TunerContext context) {
        if (context == null || !context.isHardwareReady()) {
            throw new IllegalStateException(
                    "AlphaTune OpMode is not running. Start the OpMode from the web UI or Driver Station first.");
        }
    }

    static DcMotorEx getMotor(HardwareMap hardwareMap, String name) {
        if (name == null || name.trim().isEmpty()) {
            throw new IllegalArgumentException("Motor name must not be blank");
        }
        return hardwareMap.get(DcMotorEx.class, name.trim());
    }

    static void safeStopMotor(DcMotorEx motor) {
        if (motor == null) {
            return;
        }
        try {
            motor.setPower(0.0);
        } catch (RuntimeException ignored) {
            // Keep stopping remaining motors even if one hardware call throws.
        }
    }

    static Integer safeGetTicks(DcMotorEx motor) {
        if (motor == null) {
            return null;
        }
        try {
            return motor.getCurrentPosition();
        } catch (RuntimeException ignored) {
            return null;
        }
    }

    static String getString(JsonObject obj, String key, String fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        return obj.get(key).getAsString();
    }

    static String requireNonBlankString(JsonObject obj, String key) {
        String value = getString(obj, key, null);
        if (value == null || value.trim().isEmpty()) {
            throw new IllegalArgumentException(key + " must not be null or blank");
        }
        return value.trim();
    }

    static double getDouble(JsonObject obj, String key, double fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        JsonElement el = obj.get(key);
        return el.getAsDouble();
    }

    static int getInt(JsonObject obj, String key, int fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        return obj.get(key).getAsInt();
    }

    static long getLong(JsonObject obj, String key, long fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        return obj.get(key).getAsLong();
    }

    static boolean getBoolean(JsonObject obj, String key, boolean fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        return obj.get(key).getAsBoolean();
    }

    static DcMotorSimple.Direction flipDirection(DcMotorSimple.Direction direction) {
        return direction == DcMotorSimple.Direction.REVERSE
                ? DcMotorSimple.Direction.FORWARD
                : DcMotorSimple.Direction.REVERSE;
    }

    static DcMotorSimple.Direction parseDirection(String value) {
        if (value == null) {
            throw new IllegalArgumentException("direction must not be null");
        }
        return DcMotorSimple.Direction.valueOf(value.trim().toUpperCase(Locale.US));
    }

    static DcMotor.ZeroPowerBehavior parseZeroPowerBehavior(String value) {
        if (value == null) {
            throw new IllegalArgumentException("zeroPowerBehavior must not be null");
        }
        return DcMotor.ZeroPowerBehavior.valueOf(value.trim().toUpperCase(Locale.US));
    }

    static DcMotor.RunMode parseRunMode(String value) {
        if (value == null) {
            throw new IllegalArgumentException("runMode must not be null");
        }
        return DcMotor.RunMode.valueOf(value.trim().toUpperCase(Locale.US));
    }

    static JsonArray intArray(int... values) {
        JsonArray arr = new JsonArray();
        for (int v : values) {
            arr.add(v);
        }
        return arr;
    }

    static JsonArray stringList(List<String> values) {
        JsonArray arr = new JsonArray();
        for (String v : values) {
            arr.add(v);
        }
        return arr;
    }

    static String formatDouble(double value) {
        double rounded = Math.round(value * 100.0) / 100.0;
        if (rounded == (long) rounded) {
            return String.format(Locale.US, "%.1f", rounded);
        }
        String formatted = String.format(Locale.US, "%.2f", rounded);
        while (formatted.endsWith("0") && !formatted.endsWith(".0")) {
            formatted = formatted.substring(0, formatted.length() - 1);
        }
        return formatted;
    }

    static String escapeJavaString(String s) {
        if (s == null) {
            return "";
        }
        return s.replace("\\", "\\\\").replace("\"", "\\\"");
    }

    static JsonObject buildActiveTestJson(
            String mode, String activeSlot, double vx, double vy, double omega) {
        JsonObject activeTest = new JsonObject();
        activeTest.addProperty("mode", mode);
        if (activeSlot != null) {
            activeTest.addProperty("activeSlot", activeSlot);
        }
        activeTest.addProperty("vx", vx);
        activeTest.addProperty("vy", vy);
        activeTest.addProperty("omega", omega);
        return activeTest;
    }
}
