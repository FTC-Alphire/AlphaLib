package com.alphire.alphalib.tuning.drivetrain;

import com.alphire.alphalib.drive.HDrive;
import com.alphire.alphalib.drive.config.HDriveConfig;
import com.alphire.alphalib.drive.kinematics.HDriveKinematics;
import com.alphire.alphalib.tuning.procedure.TunerContext;
import com.alphire.alphalib.tuning.procedure.TunerProcedure;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Interactive AlphaTune procedure for calibrating a 3- or 4-motor H-Drive drivetrain and exporting
 * a ready-to-paste {@link HDriveConfig} lambda DSL snippet.
 */
public class HDriveTuner implements TunerProcedure {

    private static final String SLOT_LEFT = "left";
    private static final String SLOT_RIGHT = "right";
    private static final String SLOT_STRAFE = "strafe";
    private static final String SLOT_SECOND_STRAFE = "secondStrafe";

    private static final List<MotorSlot> SLOTS = Collections.unmodifiableList(Arrays.asList(
            new MotorSlot(SLOT_LEFT, "Left", MotorSlot.MOTION_FORWARD, false),
            new MotorSlot(SLOT_RIGHT, "Right", MotorSlot.MOTION_FORWARD, false),
            new MotorSlot(SLOT_STRAFE, "Center Strafe", MotorSlot.MOTION_STRAFE_LEFT, false),
            new MotorSlot(SLOT_SECOND_STRAFE, "Second Strafe", MotorSlot.MOTION_STRAFE_LEFT, true)
    ));

    private HDriveConfig config;
    private String testMode = "idle";
    private String activeSlot;
    private boolean activeRawDirection;
    private double testVx;
    private double testVy;
    private double testOmega;
    private long deadlineNanos;
    private DcMotorEx activeMotor;
    private HDrive activeDrive;
    private Integer spinStartTicks;

    private final Map<String, Double> commandedPowers = new HashMap<>();
    private final Map<String, Integer> tickDeltas = new HashMap<>();

    /**
     * Creates an H-Drive tuner initialized with default 3-motor {@link HDriveConfig} values.
     */
    public HDriveTuner() {
        this(new HDriveConfig());
    }

    /**
     * Creates an H-Drive tuner pre-populated from an existing {@link HDriveConfig}.
     *
     * @param initialConfig initial configuration values (copied defensively)
     */
    public HDriveTuner(HDriveConfig initialConfig) {
        this.config = copyConfig(initialConfig != null ? initialConfig : new HDriveConfig());
    }

    @Override
    public String getId() {
        return "hdrive";
    }

    @Override
    public String getDisplayName() {
        return "H-Drive Drivetrain";
    }

    @Override
    public String getCategory() {
        return "Drivetrain";
    }

    @Override
    public String getDescription() {
        return "3- or 4-motor H-Drive setup, direction calibration, verification drive, and HDriveConfig export.";
    }

    @Override
    public synchronized JsonObject getState(TunerContext context) {
        updateActiveTickDelta();

        JsonObject state = new JsonObject();
        state.addProperty("id", getId());
        state.addProperty("displayName", getDisplayName());
        state.addProperty("category", getCategory());
        state.addProperty("description", getDescription());
        state.addProperty("drivetrainType", "hdrive");
        state.addProperty("holonomic", true);
        state.addProperty("motorCount", config.getMotorCount());
        state.add("supportedMotorCounts", DrivetrainTunerSupport.intArray(3, 4));

        JsonObject cfg = new JsonObject();
        cfg.addProperty("leftName", config.leftName.get());
        cfg.addProperty("rightName", config.rightName.get());
        cfg.addProperty("strafeName", config.strafeName.get());
        cfg.addProperty("secondStrafeName", config.secondStrafeName.get() != null ? config.secondStrafeName.get() : "");
        cfg.addProperty("leftDirection", config.leftDirection.get().name());
        cfg.addProperty("rightDirection", config.rightDirection.get().name());
        cfg.addProperty("strafeDirection", config.strafeDirection.get().name());
        cfg.addProperty("secondStrafeDirection", config.secondStrafeDirection.get().name());
        cfg.addProperty("zeroPowerBehavior", config.zeroPowerBehavior.get().name());
        cfg.addProperty("runMode", config.runMode.get().name());
        cfg.addProperty("maxSpeed", config.maxSpeed.get());
        cfg.addProperty("strafeMultiplier", config.strafeMultiplier.get());
        state.add("config", cfg);

        JsonArray slotsJson = new JsonArray();
        for (MotorSlot slot : SLOTS) {
            String id = slot.getId();
            boolean active = isSlotActive(id);
            boolean spinning = active && (("spin".equals(testMode) && id.equals(activeSlot))
                    || ("drive".equals(testMode) && Math.abs(getCommandedPower(id)) > 1e-6));
            slotsJson.add(slot.toJson(
                    getSlotName(id),
                    getSlotDirection(id),
                    active,
                    spinning,
                    active ? getCommandedPower(id) : 0.0,
                    active ? tickDeltas.get(id) : null
            ));
        }
        state.add("slots", slotsJson);
        JsonObject activeTest = DrivetrainTunerSupport.buildActiveTestJson(
                testMode, activeSlot, testVx, testVy, testOmega);
        if ("spin".equals(testMode)) {
            activeTest.addProperty("rawDirection", activeRawDirection);
        }
        state.add("activeTest", activeTest);
        state.addProperty("javaCode", generateJavaCode());
        state.addProperty("hardwareReady", context != null && context.isHardwareReady());
        state.add("availableMotors", DrivetrainTunerSupport.stringList(
                context != null ? context.getAvailableMotorNames() : Collections.emptyList()));
        return state;
    }

    @Override
    public synchronized JsonObject handleAction(String action, JsonObject payload, TunerContext context) {
        if (action == null || action.trim().isEmpty()) {
            throw new IllegalArgumentException("action must not be blank");
        }
        JsonObject p = payload != null ? payload : new JsonObject();
        switch (action) {
            case "configure":
                handleConfigure(p, context);
                break;
            case "spinMotor":
                handleSpinMotor(p, context);
                break;
            case "toggleDirection":
                handleToggleDirection(p, context);
                break;
            case "setDirection":
                handleSetDirection(p, context);
                break;
            case "testDrive":
                handleTestDrive(p, context);
                break;
            case "updateTuning":
                handleUpdateTuning(p, context);
                break;
            case "stopMotors":
                stop(context);
                break;
            case "keepAlive":
                handleKeepAlive(p, context);
                break;
            case "reset":
                stop(context);
                config = new HDriveConfig();
                commandedPowers.clear();
                tickDeltas.clear();
                if (context != null) {
                    context.log("H-Drive tuner reset to defaults");
                }
                break;
            default:
                throw new IllegalArgumentException("Unknown action for hdrive tuner: " + action);
        }
        return getState(context);
    }

    @Override
    public synchronized void loop(TunerContext context) {
        if (!"idle".equals(testMode) && context != null && context.nowNanos() >= deadlineNanos) {
            stop(context);
        }
    }

    @Override
    public synchronized void stop(TunerContext context) {
        updateActiveTickDelta();
        if (activeDrive != null) {
            try {
                activeDrive.stop();
            } catch (RuntimeException ignored) {
                // Continue cleanup.
            }
            activeDrive = null;
        }
        if (activeMotor != null) {
            DrivetrainTunerSupport.safeStopMotor(activeMotor);
            activeMotor = null;
        }
        testMode = "idle";
        activeSlot = null;
        activeRawDirection = false;
        testVx = 0.0;
        testVy = 0.0;
        testOmega = 0.0;
        deadlineNanos = 0L;
        spinStartTicks = null;
        commandedPowers.clear();
    }

    /**
     * Generates the copy-ready {@link HDriveConfig} Java lambda DSL snippet.
     *
     * @return Java source snippet
     */
    public synchronized String generateJavaCode() {
        StringBuilder sb = new StringBuilder();
        sb.append("public static HDriveConfig drivetrainConfig = new HDriveConfig(c -> {\n");
        sb.append("    c.leftName.set(\"").append(DrivetrainTunerSupport.escapeJavaString(config.leftName.get())).append("\");\n");
        sb.append("    c.rightName.set(\"").append(DrivetrainTunerSupport.escapeJavaString(config.rightName.get())).append("\");\n");
        sb.append("    c.strafeName.set(\"").append(DrivetrainTunerSupport.escapeJavaString(config.strafeName.get())).append("\");\n");
        if (config.hasSecondStrafeMotor()) {
            sb.append("    c.secondStrafeName.set(\"").append(DrivetrainTunerSupport.escapeJavaString(config.secondStrafeName.get())).append("\");\n");
        }
        sb.append("    c.leftDirection.set(DcMotorSimple.Direction.").append(config.leftDirection.get().name()).append(");\n");
        sb.append("    c.rightDirection.set(DcMotorSimple.Direction.").append(config.rightDirection.get().name()).append(");\n");
        sb.append("    c.strafeDirection.set(DcMotorSimple.Direction.").append(config.strafeDirection.get().name()).append(");\n");
        if (config.hasSecondStrafeMotor()) {
            sb.append("    c.secondStrafeDirection.set(DcMotorSimple.Direction.").append(config.secondStrafeDirection.get().name()).append(");\n");
        }
        sb.append("    c.zeroPowerBehavior.set(DcMotor.ZeroPowerBehavior.").append(config.zeroPowerBehavior.get().name()).append(");\n");
        sb.append("    c.runMode.set(DcMotor.RunMode.").append(config.runMode.get().name()).append(");\n");
        sb.append("    c.maxSpeed.set(").append(DrivetrainTunerSupport.formatDouble(config.maxSpeed.get())).append(");\n");
        sb.append("    c.strafeMultiplier.set(").append(DrivetrainTunerSupport.formatDouble(config.strafeMultiplier.get())).append(");\n");
        sb.append("});");
        return sb.toString();
    }

    /**
     * Returns a defensive copy of the current tuned {@link HDriveConfig}.
     *
     * @return current configuration
     */
    public synchronized HDriveConfig getConfig() {
        return copyConfig(config);
    }

    private void handleConfigure(JsonObject p, TunerContext context) {
        stop(context);
        HDriveConfig next = copyConfig(config);
        int requestedCount = DrivetrainTunerSupport.getInt(p, "motorCount", next.getMotorCount());
        if (requestedCount != 3 && requestedCount != 4) {
            throw new IllegalArgumentException("H-Drive supports only 3 or 4 motors");
        }

        if (p.has("leftName")) {
            next.leftName.set(DrivetrainTunerSupport.requireNonBlankString(p, "leftName"));
        }
        if (p.has("rightName")) {
            next.rightName.set(DrivetrainTunerSupport.requireNonBlankString(p, "rightName"));
        }
        if (p.has("strafeName")) {
            next.strafeName.set(DrivetrainTunerSupport.requireNonBlankString(p, "strafeName"));
        }

        if (requestedCount == 3) {
            next.secondStrafeName.set(null);
            tickDeltas.remove(SLOT_SECOND_STRAFE);
        } else {
            String secondName = DrivetrainTunerSupport.getString(p, "secondStrafeName", next.secondStrafeName.get());
            if (secondName == null || secondName.trim().isEmpty()) {
                secondName = "secondStrafe";
            }
            next.secondStrafeName.set(secondName.trim());
        }

        applySharedTuning(next, p);
        next.validate();
        config = next;
        if (context != null) {
            context.log("H-Drive setup saved (" + config.getMotorCount() + " motors)");
        }
    }

    private void handleUpdateTuning(JsonObject p, TunerContext context) {
        HDriveConfig next = copyConfig(config);
        applySharedTuning(next, p);
        next.validate();
        config = next;
        if (activeDrive != null) {
            activeDrive.setMaxSpeed(config.maxSpeed.get());
            activeDrive.setStrafeMultiplier(config.strafeMultiplier.get());
            activeDrive.setZeroPowerBehavior(config.zeroPowerBehavior.get());
            activeDrive.setMode(config.runMode.get());
        }
        if (context != null) {
            context.log("H-Drive tuning updated: maxSpeed=" + DrivetrainTunerSupport.formatDouble(config.maxSpeed.get())
                    + ", strafeMultiplier=" + DrivetrainTunerSupport.formatDouble(config.strafeMultiplier.get()));
        }
    }

    private void applySharedTuning(HDriveConfig target, JsonObject p) {
        if (p.has("zeroPowerBehavior")) {
            target.zeroPowerBehavior.set(DrivetrainTunerSupport.parseZeroPowerBehavior(
                    DrivetrainTunerSupport.getString(p, "zeroPowerBehavior", null)));
        }
        if (p.has("runMode")) {
            target.runMode.set(DrivetrainTunerSupport.parseRunMode(
                    DrivetrainTunerSupport.getString(p, "runMode", null)));
        }
        if (p.has("maxSpeed")) {
            target.maxSpeed.set(DrivetrainTunerSupport.validateMaxSpeed(
                    DrivetrainTunerSupport.getDouble(p, "maxSpeed", target.maxSpeed.get())));
        }
        if (p.has("strafeMultiplier")) {
            target.strafeMultiplier.set(DrivetrainTunerSupport.validateStrafeMultiplier(
                    DrivetrainTunerSupport.getDouble(p, "strafeMultiplier", target.strafeMultiplier.get())));
        }
    }

    private void handleSpinMotor(JsonObject p, TunerContext context) {
        DrivetrainTunerSupport.requireHardwareReady(context);
        String slot = DrivetrainTunerSupport.requireNonBlankString(p, "slot");
        validateActiveSlot(slot);

        double power = DrivetrainTunerSupport.clampSpinPower(
                DrivetrainTunerSupport.getDouble(p, "power", DrivetrainTunerSupport.DEFAULT_SINGLE_MOTOR_TEST_POWER));
        long durationMs = DrivetrainTunerSupport.clampDurationMs(
                DrivetrainTunerSupport.getLong(p, "durationMs", DrivetrainTunerSupport.DEFAULT_SPIN_DURATION_MS));
        boolean rawDirection = DrivetrainTunerSupport.getBoolean(p, "rawDirection", false);

        stop(context);
        DcMotorEx motor = DrivetrainTunerSupport.getMotor(context.getHardwareMap(), getSlotName(slot));
        motor.setDirection(rawDirection ? DcMotorSimple.Direction.FORWARD : getSlotDirection(slot));
        motor.setZeroPowerBehavior(config.zeroPowerBehavior.get());
        motor.setMode(config.runMode.get());
        spinStartTicks = DrivetrainTunerSupport.safeGetTicks(motor);
        tickDeltas.put(slot, 0);
        motor.setPower(power);

        activeMotor = motor;
        activeSlot = slot;
        activeRawDirection = rawDirection;
        testMode = "spin";
        deadlineNanos = context.nowNanos() + durationMs * 1_000_000L;
        commandedPowers.clear();
        commandedPowers.put(slot, power);
        context.log("Spinning " + slot + " (" + getSlotName(slot) + ")"
                + (rawDirection ? " [raw FORWARD]" : "")
                + " at " + DrivetrainTunerSupport.formatDouble(power) + " for " + durationMs + "ms");
    }

    private void handleKeepAlive(JsonObject p, TunerContext context) {
        if (!"idle".equals(testMode) && context != null && context.isHardwareReady()) {
            long durationMs = DrivetrainTunerSupport.clampDurationMs(
                    DrivetrainTunerSupport.getLong(p, "durationMs", 1500L));
            deadlineNanos = context.nowNanos() + durationMs * 1_000_000L;
        }
    }

    private void handleToggleDirection(JsonObject p, TunerContext context) {
        String slot = DrivetrainTunerSupport.requireNonBlankString(p, "slot");
        validateActiveSlot(slot);
        stop(context);
        DcMotorSimple.Direction flipped = DrivetrainTunerSupport.flipDirection(getSlotDirection(slot));
        setSlotDirection(slot, flipped);
        if (context != null) {
            context.log("Flipped " + slot + " direction to " + flipped.name());
        }
    }

    private void handleSetDirection(JsonObject p, TunerContext context) {
        String slot = DrivetrainTunerSupport.requireNonBlankString(p, "slot");
        validateActiveSlot(slot);
        DcMotorSimple.Direction dir = DrivetrainTunerSupport.parseDirection(
                DrivetrainTunerSupport.requireNonBlankString(p, "direction"));
        stop(context);
        setSlotDirection(slot, dir);
        if (context != null) {
            context.log("Set " + slot + " direction to " + dir.name());
        }
    }

    private void handleTestDrive(JsonObject p, TunerContext context) {
        DrivetrainTunerSupport.requireHardwareReady(context);
        double vx = DrivetrainTunerSupport.clampUnitVelocity(DrivetrainTunerSupport.getDouble(p, "vx", 0.0), "vx");
        double vy = DrivetrainTunerSupport.clampUnitVelocity(DrivetrainTunerSupport.getDouble(p, "vy", 0.0), "vy");
        double omega = DrivetrainTunerSupport.clampUnitVelocity(DrivetrainTunerSupport.getDouble(p, "omega", 0.0), "omega");
        long durationMs = DrivetrainTunerSupport.clampDurationMs(
                DrivetrainTunerSupport.getLong(p, "durationMs", DrivetrainTunerSupport.DEFAULT_DRIVE_DURATION_MS));

        stop(context);
        HDrive drive = new HDrive(context.getHardwareMap(), config);
        HDriveKinematics.WheelSpeeds speeds = HDriveKinematics.calculate(
                vx, vy, omega, config.strafeMultiplier.get(), config.maxSpeed.get());
        drive.drive(vx, vy, omega);

        activeDrive = drive;
        testMode = "drive";
        testVx = vx;
        testVy = vy;
        testOmega = omega;
        deadlineNanos = context.nowNanos() + durationMs * 1_000_000L;
        commandedPowers.clear();
        commandedPowers.put(SLOT_LEFT, speeds.left);
        commandedPowers.put(SLOT_RIGHT, speeds.right);
        commandedPowers.put(SLOT_STRAFE, speeds.strafe);
        if (config.hasSecondStrafeMotor()) {
            commandedPowers.put(SLOT_SECOND_STRAFE, speeds.strafe);
        }
        context.log("H-Drive test: vx=" + DrivetrainTunerSupport.formatDouble(vx)
                + ", vy=" + DrivetrainTunerSupport.formatDouble(vy)
                + ", omega=" + DrivetrainTunerSupport.formatDouble(omega));
    }

    private void updateActiveTickDelta() {
        if ("spin".equals(testMode) && activeMotor != null && activeSlot != null && spinStartTicks != null) {
            Integer now = DrivetrainTunerSupport.safeGetTicks(activeMotor);
            if (now != null) {
                tickDeltas.put(activeSlot, now - spinStartTicks);
            }
        }
    }

    private double getCommandedPower(String slot) {
        Double value = commandedPowers.get(slot);
        return value != null ? value : 0.0;
    }

    private boolean isSlotActive(String slot) {
        if (SLOT_SECOND_STRAFE.equals(slot)) {
            return config.hasSecondStrafeMotor();
        }
        return SLOT_LEFT.equals(slot) || SLOT_RIGHT.equals(slot) || SLOT_STRAFE.equals(slot);
    }

    private void validateActiveSlot(String slot) {
        if (!isSlotActive(slot)) {
            throw new IllegalArgumentException("Motor slot is not active for this H-Drive configuration: " + slot);
        }
    }

    private String getSlotName(String slot) {
        switch (slot) {
            case SLOT_LEFT:
                return config.leftName.get();
            case SLOT_RIGHT:
                return config.rightName.get();
            case SLOT_STRAFE:
                return config.strafeName.get();
            case SLOT_SECOND_STRAFE:
                return config.secondStrafeName.get();
            default:
                throw new IllegalArgumentException("Unknown H-Drive motor slot: " + slot);
        }
    }

    private DcMotorSimple.Direction getSlotDirection(String slot) {
        switch (slot) {
            case SLOT_LEFT:
                return config.leftDirection.get();
            case SLOT_RIGHT:
                return config.rightDirection.get();
            case SLOT_STRAFE:
                return config.strafeDirection.get();
            case SLOT_SECOND_STRAFE:
                return config.secondStrafeDirection.get();
            default:
                throw new IllegalArgumentException("Unknown H-Drive motor slot: " + slot);
        }
    }

    private void setSlotDirection(String slot, DcMotorSimple.Direction direction) {
        switch (slot) {
            case SLOT_LEFT:
                config.leftDirection.set(direction);
                break;
            case SLOT_RIGHT:
                config.rightDirection.set(direction);
                break;
            case SLOT_STRAFE:
                config.strafeDirection.set(direction);
                break;
            case SLOT_SECOND_STRAFE:
                config.secondStrafeDirection.set(direction);
                break;
            default:
                throw new IllegalArgumentException("Unknown H-Drive motor slot: " + slot);
        }
    }

    private static HDriveConfig copyConfig(HDriveConfig src) {
        return new HDriveConfig(c -> {
            c.leftName.set(src.leftName.get());
            c.rightName.set(src.rightName.get());
            c.strafeName.set(src.strafeName.get());
            c.secondStrafeName.set(src.secondStrafeName.get());
            c.leftDirection.set(src.leftDirection.get());
            c.rightDirection.set(src.rightDirection.get());
            c.strafeDirection.set(src.strafeDirection.get());
            c.secondStrafeDirection.set(src.secondStrafeDirection.get());
            c.zeroPowerBehavior.set(src.zeroPowerBehavior.get());
            c.runMode.set(src.runMode.get());
            c.maxSpeed.set(src.maxSpeed.get());
            c.strafeMultiplier.set(src.strafeMultiplier.get());
        });
    }
}
