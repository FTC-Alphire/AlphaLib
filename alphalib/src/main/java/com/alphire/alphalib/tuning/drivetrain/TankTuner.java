package com.alphire.alphalib.tuning.drivetrain;

import com.alphire.alphalib.drive.TankDrive;
import com.alphire.alphalib.drive.config.TankConfig;
import com.alphire.alphalib.drive.kinematics.TankKinematics;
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
 * Interactive AlphaTune procedure for calibrating a 2- or 4-motor tank (differential) drivetrain
 * and exporting a ready-to-paste {@link TankConfig} lambda DSL snippet.
 */
public class TankTuner implements TunerProcedure {

    private static final String SLOT_FL = "frontLeft";
    private static final String SLOT_FR = "frontRight";
    private static final String SLOT_BL = "backLeft";
    private static final String SLOT_BR = "backRight";

    private static final List<MotorSlot> SLOTS = Collections.unmodifiableList(Arrays.asList(
            new MotorSlot(SLOT_FL, "Front Left", MotorSlot.MOTION_FORWARD, false),
            new MotorSlot(SLOT_FR, "Front Right", MotorSlot.MOTION_FORWARD, false),
            new MotorSlot(SLOT_BL, "Back Left", MotorSlot.MOTION_FORWARD, true),
            new MotorSlot(SLOT_BR, "Back Right", MotorSlot.MOTION_FORWARD, true)
    ));

    private TankConfig config;
    private String testMode = "idle";
    private String activeSlot;
    private boolean activeRawDirection;
    private double testVx;
    private double testVy;
    private double testOmega;
    private long deadlineNanos;
    private DcMotorEx activeMotor;
    private TankDrive activeDrive;
    private Integer spinStartTicks;

    private final Map<String, Double> commandedPowers = new HashMap<>();
    private final Map<String, Integer> tickDeltas = new HashMap<>();

    /**
     * Creates a tank tuner initialized with default 2-motor {@link TankConfig} values.
     */
    public TankTuner() {
        this(new TankConfig());
    }

    /**
     * Creates a tank tuner pre-populated from an existing {@link TankConfig}.
     *
     * @param initialConfig initial configuration values (copied defensively)
     */
    public TankTuner(TankConfig initialConfig) {
        this.config = copyConfig(initialConfig != null ? initialConfig : new TankConfig());
    }

    @Override
    public String getId() {
        return "tank";
    }

    @Override
    public String getDisplayName() {
        return "Tank Drivetrain";
    }

    @Override
    public String getCategory() {
        return "Drivetrain";
    }

    @Override
    public String getDescription() {
        return "2- or 4-motor differential tank setup, direction calibration, verification drive, and TankConfig export.";
    }

    @Override
    public synchronized JsonObject getState(TunerContext context) {
        updateActiveTickDelta();

        JsonObject state = new JsonObject();
        state.addProperty("id", getId());
        state.addProperty("displayName", getDisplayName());
        state.addProperty("category", getCategory());
        state.addProperty("description", getDescription());
        state.addProperty("drivetrainType", "tank");
        state.addProperty("holonomic", false);
        state.addProperty("motorCount", config.getMotorCount());
        state.add("supportedMotorCounts", DrivetrainTunerSupport.intArray(2, 4));

        JsonObject cfg = new JsonObject();
        cfg.addProperty("frontLeftName", config.frontLeftName.get());
        cfg.addProperty("frontRightName", config.frontRightName.get());
        cfg.addProperty("backLeftName", config.backLeftName.get() != null ? config.backLeftName.get() : "");
        cfg.addProperty("backRightName", config.backRightName.get() != null ? config.backRightName.get() : "");
        cfg.addProperty("frontLeftDirection", config.frontLeftDirection.get().name());
        cfg.addProperty("frontRightDirection", config.frontRightDirection.get().name());
        cfg.addProperty("backLeftDirection", config.backLeftDirection.get().name());
        cfg.addProperty("backRightDirection", config.backRightDirection.get().name());
        cfg.addProperty("zeroPowerBehavior", config.zeroPowerBehavior.get().name());
        cfg.addProperty("runMode", config.runMode.get().name());
        cfg.addProperty("maxSpeed", config.maxSpeed.get());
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
                config = new TankConfig();
                commandedPowers.clear();
                tickDeltas.clear();
                if (context != null) {
                    context.log("Tank tuner reset to defaults");
                }
                break;
            default:
                throw new IllegalArgumentException("Unknown action for tank tuner: " + action);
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
     * Generates the copy-ready {@link TankConfig} Java lambda DSL snippet.
     *
     * @return Java source snippet
     */
    public synchronized String generateJavaCode() {
        StringBuilder sb = new StringBuilder();
        sb.append("public static TankConfig drivetrainConfig = new TankConfig(c -> {\n");
        sb.append("    c.frontLeftName.set(\"").append(DrivetrainTunerSupport.escapeJavaString(config.frontLeftName.get())).append("\");\n");
        sb.append("    c.frontRightName.set(\"").append(DrivetrainTunerSupport.escapeJavaString(config.frontRightName.get())).append("\");\n");
        if (config.isFourMotor()) {
            sb.append("    c.backLeftName.set(\"").append(DrivetrainTunerSupport.escapeJavaString(config.backLeftName.get())).append("\");\n");
            sb.append("    c.backRightName.set(\"").append(DrivetrainTunerSupport.escapeJavaString(config.backRightName.get())).append("\");\n");
        }
        sb.append("    c.frontLeftDirection.set(DcMotorSimple.Direction.").append(config.frontLeftDirection.get().name()).append(");\n");
        sb.append("    c.frontRightDirection.set(DcMotorSimple.Direction.").append(config.frontRightDirection.get().name()).append(");\n");
        if (config.isFourMotor()) {
            sb.append("    c.backLeftDirection.set(DcMotorSimple.Direction.").append(config.backLeftDirection.get().name()).append(");\n");
            sb.append("    c.backRightDirection.set(DcMotorSimple.Direction.").append(config.backRightDirection.get().name()).append(");\n");
        }
        sb.append("    c.zeroPowerBehavior.set(DcMotor.ZeroPowerBehavior.").append(config.zeroPowerBehavior.get().name()).append(");\n");
        sb.append("    c.runMode.set(DcMotor.RunMode.").append(config.runMode.get().name()).append(");\n");
        sb.append("    c.maxSpeed.set(").append(DrivetrainTunerSupport.formatDouble(config.maxSpeed.get())).append(");\n");
        sb.append("});");
        return sb.toString();
    }

    /**
     * Returns a defensive copy of the current tuned {@link TankConfig}.
     *
     * @return current configuration
     */
    public synchronized TankConfig getConfig() {
        return copyConfig(config);
    }

    private void handleConfigure(JsonObject p, TunerContext context) {
        stop(context);
        TankConfig next = copyConfig(config);
        int requestedCount = DrivetrainTunerSupport.getInt(p, "motorCount", next.getMotorCount());
        if (requestedCount != 2 && requestedCount != 4) {
            throw new IllegalArgumentException("TankDrive supports only 2 or 4 motors");
        }

        if (p.has("frontLeftName")) {
            next.frontLeftName.set(DrivetrainTunerSupport.requireNonBlankString(p, "frontLeftName"));
        }
        if (p.has("frontRightName")) {
            next.frontRightName.set(DrivetrainTunerSupport.requireNonBlankString(p, "frontRightName"));
        }

        if (requestedCount == 2) {
            next.backLeftName.set(null);
            next.backRightName.set(null);
            tickDeltas.remove(SLOT_BL);
            tickDeltas.remove(SLOT_BR);
        } else {
            String blName = DrivetrainTunerSupport.getString(p, "backLeftName", next.backLeftName.get());
            String brName = DrivetrainTunerSupport.getString(p, "backRightName", next.backRightName.get());
            if (blName == null || blName.trim().isEmpty()) {
                blName = "backLeft";
            }
            if (brName == null || brName.trim().isEmpty()) {
                brName = "backRight";
            }
            next.backLeftName.set(blName.trim());
            next.backRightName.set(brName.trim());
        }

        applySharedTuning(next, p);
        next.validate();
        config = next;
        if (context != null) {
            context.log("Tank setup saved (" + config.getMotorCount() + " motors)");
        }
    }

    private void handleUpdateTuning(JsonObject p, TunerContext context) {
        TankConfig next = copyConfig(config);
        applySharedTuning(next, p);
        next.validate();
        config = next;
        if (activeDrive != null) {
            activeDrive.setMaxSpeed(config.maxSpeed.get());
            activeDrive.setZeroPowerBehavior(config.zeroPowerBehavior.get());
            activeDrive.setMode(config.runMode.get());
        }
        if (context != null) {
            context.log("Tank tuning updated: maxSpeed=" + DrivetrainTunerSupport.formatDouble(config.maxSpeed.get()));
        }
    }

    private void applySharedTuning(TankConfig target, JsonObject p) {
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
        String driveMode = DrivetrainTunerSupport.getString(p, "driveMode", "arcade");
        long durationMs = DrivetrainTunerSupport.clampDurationMs(
                DrivetrainTunerSupport.getLong(p, "durationMs", DrivetrainTunerSupport.DEFAULT_DRIVE_DURATION_MS));

        stop(context);
        TankDrive drive = new TankDrive(context.getHardwareMap(), config);
        TankKinematics.WheelSpeeds speeds;
        if ("tank".equalsIgnoreCase(driveMode)) {
            double left = DrivetrainTunerSupport.clampUnitVelocity(DrivetrainTunerSupport.getDouble(p, "left", 0.0), "left");
            double right = DrivetrainTunerSupport.clampUnitVelocity(DrivetrainTunerSupport.getDouble(p, "right", 0.0), "right");
            speeds = TankKinematics.fromTank(left, right, config.maxSpeed.get());
            drive.tankDrive(left, right);
            testVx = (left + right) * 0.5;
            testOmega = (right - left) * 0.5;
            context.log("Tank direct test: left=" + DrivetrainTunerSupport.formatDouble(left)
                    + ", right=" + DrivetrainTunerSupport.formatDouble(right));
        } else {
            double vx = DrivetrainTunerSupport.clampUnitVelocity(DrivetrainTunerSupport.getDouble(p, "vx", 0.0), "vx");
            double omega = DrivetrainTunerSupport.clampUnitVelocity(DrivetrainTunerSupport.getDouble(p, "omega", 0.0), "omega");
            speeds = TankKinematics.fromArcade(vx, omega, config.maxSpeed.get());
            drive.arcadeDrive(vx, omega);
            testVx = vx;
            testOmega = omega;
            context.log("Tank arcade test: vx=" + DrivetrainTunerSupport.formatDouble(vx)
                    + ", omega=" + DrivetrainTunerSupport.formatDouble(omega));
        }

        activeDrive = drive;
        testMode = "drive";
        testVy = 0.0;
        deadlineNanos = context.nowNanos() + durationMs * 1_000_000L;
        commandedPowers.clear();
        commandedPowers.put(SLOT_FL, speeds.left);
        commandedPowers.put(SLOT_FR, speeds.right);
        if (config.isFourMotor()) {
            commandedPowers.put(SLOT_BL, speeds.left);
            commandedPowers.put(SLOT_BR, speeds.right);
        }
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
        if (SLOT_BL.equals(slot) || SLOT_BR.equals(slot)) {
            return config.isFourMotor();
        }
        return SLOT_FL.equals(slot) || SLOT_FR.equals(slot);
    }

    private void validateActiveSlot(String slot) {
        if (!isSlotActive(slot)) {
            throw new IllegalArgumentException("Motor slot is not active for this Tank configuration: " + slot);
        }
    }

    private String getSlotName(String slot) {
        switch (slot) {
            case SLOT_FL:
                return config.frontLeftName.get();
            case SLOT_FR:
                return config.frontRightName.get();
            case SLOT_BL:
                return config.backLeftName.get();
            case SLOT_BR:
                return config.backRightName.get();
            default:
                throw new IllegalArgumentException("Unknown tank motor slot: " + slot);
        }
    }

    private DcMotorSimple.Direction getSlotDirection(String slot) {
        switch (slot) {
            case SLOT_FL:
                return config.frontLeftDirection.get();
            case SLOT_FR:
                return config.frontRightDirection.get();
            case SLOT_BL:
                return config.backLeftDirection.get();
            case SLOT_BR:
                return config.backRightDirection.get();
            default:
                throw new IllegalArgumentException("Unknown tank motor slot: " + slot);
        }
    }

    private void setSlotDirection(String slot, DcMotorSimple.Direction direction) {
        switch (slot) {
            case SLOT_FL:
                config.frontLeftDirection.set(direction);
                break;
            case SLOT_FR:
                config.frontRightDirection.set(direction);
                break;
            case SLOT_BL:
                config.backLeftDirection.set(direction);
                break;
            case SLOT_BR:
                config.backRightDirection.set(direction);
                break;
            default:
                throw new IllegalArgumentException("Unknown tank motor slot: " + slot);
        }
    }

    private static TankConfig copyConfig(TankConfig src) {
        return new TankConfig(c -> {
            c.frontLeftName.set(src.frontLeftName.get());
            c.frontRightName.set(src.frontRightName.get());
            c.backLeftName.set(src.backLeftName.get());
            c.backRightName.set(src.backRightName.get());
            c.frontLeftDirection.set(src.frontLeftDirection.get());
            c.frontRightDirection.set(src.frontRightDirection.get());
            c.backLeftDirection.set(src.backLeftDirection.get());
            c.backRightDirection.set(src.backRightDirection.get());
            c.zeroPowerBehavior.set(src.zeroPowerBehavior.get());
            c.runMode.set(src.runMode.get());
            c.maxSpeed.set(src.maxSpeed.get());
        });
    }
}
