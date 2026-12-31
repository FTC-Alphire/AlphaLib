package com.alphire.alphalib.tuning.controller;

import com.alphire.alphalib.math.DriveMath;
import com.alphire.alphalib.math.controller.AlphaHybrid;
import com.alphire.alphalib.math.controller.AlphaHybridConfig;
import com.alphire.alphalib.math.controller.BangBang;
import com.alphire.alphalib.math.controller.Controller;
import com.alphire.alphalib.math.controller.Feedforward;
import com.alphire.alphalib.math.controller.PIDController;
import com.alphire.alphalib.math.filter.LowPassFilter;
import com.alphire.alphalib.tuning.controller.CotsHardwareCatalog.ActuatorKind;
import com.alphire.alphalib.tuning.controller.CotsHardwareCatalog.EncoderKind;
import com.alphire.alphalib.tuning.controller.CotsHardwareCatalog.ExternalEncoderSpec;
import com.alphire.alphalib.tuning.controller.CotsHardwareCatalog.MotorSpec;
import com.alphire.alphalib.tuning.procedure.TunerContext;
import com.alphire.alphalib.tuning.procedure.TunerProcedure;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Deque;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;

/**
 * Interactive AlphaTune procedure for configuring, calibrating, live-tuning, graphing,
 * and exporting Java code for {@link AlphaHybrid}, {@link PIDController},
 * {@link Feedforward}, and {@link BangBang} controllers.
 */
public class ControllerTuner implements TunerProcedure {

    private static final int MAX_ACTUATORS = 4;
    private static final int MAX_TELEMETRY_SAMPLES = 240;
    private static final long MIN_SAMPLE_INTERVAL_NS = 20_000_000L; // ~50 Hz max
    private static final double DEFAULT_SPIN_POWER = 0.25;
    private static final double MAX_SPIN_POWER = 0.50;
    private static final double MAX_JOG_POWER = 0.45;
    private static final long DEFAULT_PULSE_DURATION_MS = 1200L;
    private static final long DEFAULT_JOG_DURATION_MS = 600L;
    private static final long DEFAULT_TUNING_KEEPALIVE_MS = 2500L;
    private static final long MAX_TUNING_KEEPALIVE_MS = 5000L;

    /** Configurable motor or continuous-rotation servo slot. */
    private static final class ActuatorSlot {
        ActuatorKind actuatorKind = ActuatorKind.DC_MOTOR;
        String name = "motor1";
        DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
        String modelId = CotsHardwareCatalog.DEFAULT_MOTOR_ID;
        double customCpr = 28.0;
        double customFreeSpeedRpm = 6000.0;
        double motorToMechanismRatio = 1.0;

        ActuatorSlot copy() {
            ActuatorSlot c = new ActuatorSlot();
            c.actuatorKind = actuatorKind;
            c.name = name;
            c.direction = direction;
            c.modelId = modelId;
            c.customCpr = customCpr;
            c.customFreeSpeedRpm = customFreeSpeedRpm;
            c.motorToMechanismRatio = motorToMechanismRatio;
            return c;
        }

        double effectiveCpr() {
            if (actuatorKind == ActuatorKind.CR_SERVO) {
                return 0.0;
            }
            if (CotsHardwareCatalog.CUSTOM_MOTOR_ID.equals(modelId)) {
                return customCpr;
            }
            MotorSpec spec = CotsHardwareCatalog.getMotorById(modelId);
            return spec != null ? spec.cpr : 28.0;
        }

        double effectiveFreeSpeedRpm() {
            if (CotsHardwareCatalog.CUSTOM_MOTOR_ID.equals(modelId)
                    || CotsHardwareCatalog.CUSTOM_CR_SERVO_ID.equals(modelId)) {
                return customFreeSpeedRpm;
            }
            MotorSpec spec = CotsHardwareCatalog.getMotorById(modelId);
            return spec != null ? spec.freeSpeedRpm : 100.0;
        }
    }

    /** Single timestamped telemetry sample for live graphing. */
    private static final class TelemetrySample {
        final double t;
        final double target;
        final double measured;
        final double error;
        final double output;
        final String phase;
        final String limitStop;

        TelemetrySample(
                double t, double target, double measured, double error,
                double output, String phase, String limitStop) {
            this.t = t;
            this.target = target;
            this.measured = measured;
            this.error = error;
            this.output = output;
            this.phase = phase;
            this.limitStop = limitStop;
        }

        JsonObject toJson() {
            JsonObject obj = new JsonObject();
            obj.addProperty("t", round4(t));
            obj.addProperty("target", round4(target));
            obj.addProperty("measured", round4(measured));
            obj.addProperty("error", round4(error));
            obj.addProperty("output", round4(output));
            obj.addProperty("phase", phase);
            obj.addProperty("limitStop", limitStop);
            return obj;
        }
    }

    private final ControllerType controllerType;

    // Mechanism & encoder configuration
    private MechanismType mechanismType;
    private MechanismUnit unit;
    private boolean useSpoolDiameter = true;
    private double spoolDiameter = 1.5;
    private double travelPerRev = 1.5 * Math.PI;
    private boolean allowReverseBraking = true;

    private final List<ActuatorSlot> actuators = new ArrayList<>();

    private EncoderKind encoderKind = EncoderKind.MOTOR_INTERNAL;
    private String internalEncoderSlot = "ALL_ACTIVE";
    private String externalEncoderName = "";
    private String externalEncoderModelId = CotsHardwareCatalog.DEFAULT_QUAD_ENCODER_ID;
    private double externalCustomCpr = 8192.0;
    private double analogMaxVoltage = 3.3;
    private double externalEncoderRatio = 1.0;
    private boolean externalEncoderReversed = false;

    // Position calibration (Zero + Limit 1 + Limit 2)
    private boolean hasZero = false;
    private double zeroOffsetRawUnits = 0.0;
    private boolean hasLimit1 = false;
    private double limit1 = 0.0;
    private boolean hasLimit2 = false;
    private double limit2 = 0.0;
    private boolean calibrationHoldBrake = false;

    // Tunable controller gains & settings
    private double kP = 0.0;
    private double kI = 0.0;
    private double kD = 0.0;
    private double iZone = 0.0;
    private double maxIntegralOutput = 0.0;
    private double derivativeFilterAlpha = 0.0;
    private boolean derivativeOnMeasurement = false;

    private double kS = 0.0;
    private double kV = 0.0;
    private double kA = 0.0;
    private double kG = 0.0;
    private double kCos = 0.0;
    private double angleOffset = 0.0;
    private String ffPositionMode = "GRAVITY_HOLD"; // GRAVITY_HOLD | VELOCITY_TEST

    private double bangBangThreshold = 0.0;
    private double bangBangDecelThreshold = 0.0;
    private double bangBangHysteresis = 0.0;
    private double bangBangHighOutput = 0.0;
    private double bangBangLowOutput = 0.0;
    private double coastOutput = 0.0;

    private double forwardSlewRatePerSec = 0.0;
    private double inversionSlewRatePerSec = 0.0;
    private double measurementFilterAlpha = 0.0;
    private double batteryFilterAlpha = 0.0;
    private double tolerance = 0.0;
    private double maxOutput = 1.0;
    private boolean useBatteryCompensation = false;
    private double target = 0.0;

    // Runtime execution state
    private String activeMode = "idle"; // idle | pulse | jog | tuning
    private int pulseSlotIndex = -1;
    private long deadlineNanos = 0L;
    private long lastLoopNanos = 0L;
    private long tuningStartNanos = 0L;
    private long lastSampleNanos = 0L;

    // Hardware handles (bound while running or reading sensors)
    private final Map<Integer, DcMotorEx> activeMotors = new HashMap<>();
    private final Map<Integer, CRServo> activeCrServos = new HashMap<>();
    private DcMotorEx externalQuadHandle;
    private AnalogInput externalAnalogHandle;

    // Sensor tracking & analog unwrapping
    private boolean analogInitialized = false;
    private double analogPrevNorm = 0.0;
    private double analogUnwrappedRevs = 0.0;
    private boolean hasPrevSensorRev = false;
    private double prevSensorRev = 0.0;
    private final LowPassFilter externalVelocityFilter = new LowPassFilter(0.5);

    private double lastRawPositionUnits = 0.0;
    private double lastMeasuredPosition = 0.0;
    private double lastMeasuredRpm = 0.0;
    private double lastRawTicks = 0.0;
    private double lastAnalogVoltage = 0.0;
    private double lastBatteryVoltage = 12.0;
    private double lastOutput = 0.0;
    private double lastError = 0.0;
    private String lastPhase = "IDLE";
    private String activeLimitStop = "NONE"; // NONE | MIN | MAX
    private String sensorWarning = "";

    // Active closed-loop controller instances
    private AlphaHybrid activeHybrid;
    private PIDController activePid;
    private Feedforward activeFeedforward;
    private BangBang activeBangBang;

    private final Deque<TelemetrySample> telemetryHistory = new ArrayDeque<>();

    /**
     * Creates a {@link ControllerTuner} for the specified {@link ControllerType}.
     *
     * @param controllerType controller type to tune
     */
    public ControllerTuner(ControllerType controllerType) {
        this.controllerType = Objects.requireNonNull(controllerType, "controllerType must not be null");
        resetToDefaults();
    }

    @Override
    public String getId() {
        return controllerType.getId();
    }

    @Override
    public String getDisplayName() {
        return controllerType.getDisplayName();
    }

    @Override
    public String getCategory() {
        return "Controllers";
    }

    @Override
    public String getDescription() {
        return controllerType.getDescription();
    }

    public ControllerType getControllerType() {
        return controllerType;
    }

    @Override
    public synchronized JsonObject getState(TunerContext context) {
        if (context != null && context.getHardwareMap() != null && !"tuning".equals(activeMode)) {
            refreshSensorSnapshot(context, 0.0);
        }

        JsonObject state = new JsonObject();
        state.addProperty("id", getId());
        state.addProperty("displayName", getDisplayName());
        state.addProperty("category", getCategory());
        state.addProperty("description", getDescription());
        state.addProperty("controllerType", controllerType.name());
        state.addProperty("hardwareReady", context != null && context.isHardwareReady());
        state.addProperty("batteryVoltage", round4(context != null ? context.getBatteryVoltage() : lastBatteryVoltage));

        // Hardware discovery lists
        state.add("availableMotors", toJsonStringArray(
                context != null ? context.getAvailableMotorNames() : Collections.emptyList()));
        state.add("availableCrServos", toJsonStringArray(
                context != null ? context.getAvailableCrServoNames() : Collections.emptyList()));
        state.add("availableAnalogInputs", toJsonStringArray(
                context != null ? context.getAvailableAnalogInputNames() : Collections.emptyList()));

        // Mechanism & encoder config
        JsonObject mech = new JsonObject();
        mech.addProperty("mechanismType", mechanismType.name());
        mech.addProperty("mechanismDisplayName", mechanismType.getDisplayName());
        mech.addProperty("isPosition", mechanismType.isPositionMechanism());
        mech.addProperty("unit", unit.name());
        mech.addProperty("unitSymbol", unit.getSymbol());
        mech.addProperty("useSpoolDiameter", useSpoolDiameter);
        mech.addProperty("spoolDiameter", spoolDiameter);
        mech.addProperty("travelPerRev", effectiveTravelPerRev());
        mech.addProperty("allowReverseBraking", allowReverseBraking);
        state.add("mechanism", mech);

        JsonArray actArr = new JsonArray();
        for (int i = 0; i < actuators.size(); i++) {
            ActuatorSlot slot = actuators.get(i);
            JsonObject ao = new JsonObject();
            ao.addProperty("index", i);
            ao.addProperty("actuatorKind", slot.actuatorKind.name());
            ao.addProperty("name", slot.name);
            ao.addProperty("direction", slot.direction.name());
            ao.addProperty("modelId", slot.modelId);
            ao.addProperty("customCpr", slot.customCpr);
            ao.addProperty("customFreeSpeedRpm", slot.customFreeSpeedRpm);
            ao.addProperty("effectiveCpr", slot.effectiveCpr());
            ao.addProperty("effectiveFreeSpeedRpm", slot.effectiveFreeSpeedRpm());
            ao.addProperty("motorToMechanismRatio", slot.motorToMechanismRatio);
            ao.addProperty("pulsing", "pulse".equals(activeMode) && pulseSlotIndex == i);
            actArr.add(ao);
        }
        state.add("actuators", actArr);

        JsonObject enc = new JsonObject();
        enc.addProperty("encoderKind", encoderKind.name());
        enc.addProperty("internalEncoderSlot", internalEncoderSlot);
        enc.addProperty("externalEncoderName", externalEncoderName);
        enc.addProperty("externalEncoderModelId", externalEncoderModelId);
        enc.addProperty("externalCustomCpr", externalCustomCpr);
        enc.addProperty("effectiveExternalCpr", effectiveExternalCpr());
        enc.addProperty("analogMaxVoltage", analogMaxVoltage);
        enc.addProperty("externalEncoderRatio", externalEncoderRatio);
        enc.addProperty("externalEncoderReversed", externalEncoderReversed);
        state.add("encoder", enc);

        // Calibration limits
        JsonObject cal = new JsonObject();
        cal.addProperty("hasZero", hasZero);
        cal.addProperty("zeroOffsetRawUnits", round4(zeroOffsetRawUnits));
        cal.addProperty("hasLimit1", hasLimit1);
        cal.addProperty("limit1", round4(limit1));
        cal.addProperty("hasLimit2", hasLimit2);
        cal.addProperty("limit2", round4(limit2));
        boolean hasRange = hasLimit1 && hasLimit2 && (Math.abs(limit2 - limit1) > 1e-6);
        cal.addProperty("minLimit", hasRange ? round4(getMinLimit()) : 0.0);
        cal.addProperty("maxLimit", hasRange ? round4(getMaxLimit()) : 0.0);
        cal.addProperty("limitsReady", isLimitsReady());
        cal.addProperty("holdBrake", calibrationHoldBrake);
        state.add("calibration", cal);

        // Tunable gains
        state.add("gains", buildGainsJson());

        // Live telemetry snapshot
        JsonObject live = new JsonObject();
        live.addProperty("activeMode", activeMode);
        live.addProperty("target", round4(mechanismType.isPositionMechanism() && isLimitsReady()
                ? clampTargetToLimits(target) : target));
        live.addProperty("rawPositionUnits", round4(lastRawPositionUnits));
        live.addProperty("measuredPosition", round4(lastMeasuredPosition));
        live.addProperty("measuredRpm", round4(lastMeasuredRpm));
        live.addProperty("measured", round4(mechanismType.isPositionMechanism()
                ? lastMeasuredPosition : lastMeasuredRpm));
        live.addProperty("rawTicks", round4(lastRawTicks));
        live.addProperty("analogVoltage", round4(lastAnalogVoltage));
        live.addProperty("error", round4(lastError));
        live.addProperty("output", round4(lastOutput));
        live.addProperty("phase", lastPhase);
        live.addProperty("limitStop", activeLimitStop);
        live.addProperty("batteryVoltage", round4(lastBatteryVoltage));
        live.addProperty("sensorWarning", sensorWarning);
        state.add("live", live);

        // Telemetry history for graphing
        JsonArray hist = new JsonArray();
        for (TelemetrySample sample : telemetryHistory) {
            hist.add(sample.toJson());
        }
        state.add("telemetryHistory", hist);

        // Catalog & Java code
        state.add("catalog", CotsHardwareCatalog.toCatalogJson());
        state.addProperty("javaCode", generateJavaCode());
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
            case "spinActuator":
                handleSpinActuator(p, context);
                break;
            case "enterCalibration":
                handleEnterCalibration(p, context);
                break;
            case "setCalibrationBrake":
                handleSetCalibrationBrake(p, context);
                break;
            case "jog":
                handleJog(p, context);
                break;
            case "setZero":
                handleSetZero(context);
                break;
            case "setLimit1":
                handleSetLimit(1, context);
                break;
            case "setLimit2":
                handleSetLimit(2, context);
                break;
            case "clearLimits":
                handleClearLimits(context);
                break;
            case "updateGains":
                handleUpdateGains(p, context);
                break;
            case "setTarget":
                handleSetTarget(p);
                break;
            case "startTuning":
                handleStartTuning(p, context);
                break;
            case "keepAlive":
                handleKeepAlive(p, context);
                break;
            case "stopMotors":
                stop(context);
                break;
            case "clearTelemetry":
                telemetryHistory.clear();
                break;
            case "reset":
                stop(context);
                resetToDefaults();
                if (context != null) {
                    context.log(getDisplayName() + " reset to defaults");
                }
                break;
            default:
                throw new IllegalArgumentException("Unknown action for " + getId() + " tuner: " + action);
        }
        return getState(context);
    }

    @Override
    public synchronized void loop(TunerContext context) {
        if ("idle".equals(activeMode) || context == null) {
            return;
        }
        long nowNs = context.nowNanos();
        if (nowNs >= deadlineNanos) {
            if ("tuning".equals(activeMode)) {
                context.log(getDisplayName() + " watchdog expired — stopping actuators");
            }
            stop(context);
            return;
        }

        if ("tuning".equals(activeMode)) {
            stepTuning(context, nowNs);
        } else if ("jog".equals(activeMode) && mechanismType.isPositionMechanism() && isLimitsReady()) {
            double dtSec = lastLoopNanos > 0L ? Math.max(0.0, (nowNs - lastLoopNanos) * 1.0e-9) : 0.02;
            lastLoopNanos = nowNs;
            refreshSensorSnapshot(context, dtSec);
            if ((lastMeasuredPosition <= getMinLimit() && lastOutput < 0.0)
                    || (lastMeasuredPosition >= getMaxLimit() && lastOutput > 0.0)) {
                activeLimitStop = lastOutput < 0.0 ? "MIN" : "MAX";
                applyOutputToAll(0.0);
                lastOutput = 0.0;
            }
        }
    }

    @Override
    public synchronized void stop(TunerContext context) {
        for (DcMotorEx motor : activeMotors.values()) {
            safeStopMotor(motor);
        }
        for (CRServo servo : activeCrServos.values()) {
            safeStopServo(servo);
        }
        activeMode = "idle";
        pulseSlotIndex = -1;
        deadlineNanos = 0L;
        lastLoopNanos = 0L;
        lastOutput = 0.0;
        lastPhase = "IDLE";
        activeLimitStop = "NONE";
    }

    /**
     * Generates copy-ready Java configuration and instantiation code for this tuned controller.
     *
     * @return Java source snippet
     */
    public synchronized String generateJavaCode() {
        StringBuilder sb = new StringBuilder();
        sb.append("// ").append(getDisplayName()).append(" - ").append(mechanismType.getDisplayName())
                .append(" (").append(unit.getSymbol()).append(")\n");
        sb.append("// Configured by AlphaTune\n\n");

        // Actuator constants & setup notes
        sb.append("// Actuators:\n");
        for (int i = 0; i < actuators.size(); i++) {
            ActuatorSlot slot = actuators.get(i);
            MotorSpec spec = CotsHardwareCatalog.getMotorById(slot.modelId);
            String modelLabel = spec != null ? spec.displayName : slot.modelId;
            sb.append("//   [").append(i).append("] ").append(slot.actuatorKind.name())
                    .append(" \"").append(escapeJava(slot.name)).append("\" | ")
                    .append(modelLabel).append(" | ")
                    .append(slot.direction.name()).append(" | ratio ")
                    .append(fmt(slot.motorToMechanismRatio)).append(":1\n");
        }

        // Encoder & conversion constants
        if (encoderKind == EncoderKind.MOTOR_INTERNAL) {
            double cpr = firstDcMotorCpr();
            double ratio = firstDcMotorRatio();
            double ticksPerMechRev = cpr * ratio;
            sb.append("public static final double ENCODER_CPR = ").append(fmt(cpr)).append(";\n");
            sb.append("public static final double MOTOR_TO_MECH_RATIO = ").append(fmt(ratio)).append(";\n");
            sb.append("public static final double TICKS_PER_MECH_REV = ").append(fmt(ticksPerMechRev)).append(";\n");
        } else if (encoderKind == EncoderKind.EXTERNAL_QUAD) {
            double extCpr = effectiveExternalCpr();
            sb.append("public static final String EXTERNAL_ENCODER_NAME = \"").append(escapeJava(externalEncoderName)).append("\";\n");
            sb.append("public static final double EXTERNAL_ENCODER_CPR = ").append(fmt(extCpr)).append(";\n");
            sb.append("public static final double EXTERNAL_ENCODER_RATIO = ").append(fmt(externalEncoderRatio)).append(";\n");
            sb.append("public static final boolean EXTERNAL_ENCODER_REVERSED = ").append(externalEncoderReversed).append(";\n");
            sb.append("public static final double TICKS_PER_MECH_REV = ").append(fmt(extCpr * externalEncoderRatio)).append(";\n");
        } else {
            sb.append("public static final String ANALOG_ENCODER_NAME = \"").append(escapeJava(externalEncoderName)).append("\";\n");
            sb.append("public static final double ANALOG_MAX_VOLTAGE = ").append(fmt(analogMaxVoltage)).append(";\n");
            sb.append("public static final double EXTERNAL_ENCODER_RATIO = ").append(fmt(externalEncoderRatio)).append(";\n");
            sb.append("public static final boolean EXTERNAL_ENCODER_REVERSED = ").append(externalEncoderReversed).append(";\n");
        }

        if (mechanismType == MechanismType.ELEVATOR && unit.isLinear()) {
            sb.append("public static final double TRAVEL_PER_MECH_REV = ").append(fmt(effectiveTravelPerRev()))
                    .append("; // ").append(unit.getSymbol()).append("\n");
        }

        if (mechanismType.isPositionMechanism() && isLimitsReady()) {
            sb.append("public static final double ZERO_OFFSET = ").append(fmt(zeroOffsetRawUnits))
                    .append("; // ").append(unit.getSymbol()).append("\n");
            sb.append("public static final double MIN_LIMIT = ").append(fmt(getMinLimit()))
                    .append("; // ").append(unit.getSymbol()).append("\n");
            sb.append("public static final double MAX_LIMIT = ").append(fmt(getMaxLimit()))
                    .append("; // ").append(unit.getSymbol()).append("\n");
        }

        sb.append("\n");

        // Controller instantiation
        if (controllerType == ControllerType.ALPHA_HYBRID) {
            AlphaHybridConfig.ControlMode cm = resolveControlMode();
            sb.append("public static final AlphaHybrid controller = new AlphaHybrid(c -> {\n");
            sb.append("    c.mode.set(AlphaHybridConfig.ControlMode.").append(cm.name()).append(");\n");
            sb.append("    c.kS.set(").append(fmt(kS)).append(");\n");
            sb.append("    c.kV.set(").append(fmt(kV)).append(");\n");
            sb.append("    c.kA.set(").append(fmt(kA)).append(");\n");
            if (mechanismType == MechanismType.ELEVATOR || kG != 0.0) {
                sb.append("    c.kG.set(").append(fmt(kG)).append(");\n");
            }
            if (mechanismType == MechanismType.ARM || kCos != 0.0) {
                sb.append("    c.kCos.set(").append(fmt(kCos)).append(");\n");
                sb.append("    c.angleToRadiansScale.set(").append(fmt(unit.isAngular() ? unit.toRadiansScale() : 1.0)).append(");\n");
                sb.append("    c.angleOffsetRadians.set(").append(fmt(angleOffsetToRadians())).append(");\n");
            }
            sb.append("    c.kP.set(").append(fmt(kP)).append(");\n");
            sb.append("    c.kI.set(").append(fmt(kI)).append(");\n");
            sb.append("    c.kD.set(").append(fmt(kD)).append(");\n");
            if (iZone > 0.0) {
                sb.append("    c.iZone.set(").append(fmt(iZone)).append(");\n");
            }
            if (maxIntegralOutput > 0.0) {
                sb.append("    c.maxIntegralOutput.set(").append(fmt(maxIntegralOutput)).append(");\n");
            }
            sb.append("    c.derivativeFilterAlpha.set(").append(fmt(derivativeFilterAlpha)).append(");\n");
            sb.append("    c.derivativeOnMeasurement.set(").append(derivativeOnMeasurement).append(");\n");
            sb.append("    c.bangBangThreshold.set(").append(fmt(bangBangThreshold)).append(");\n");
            sb.append("    c.bangBangDecelThreshold.set(").append(fmt(bangBangDecelThreshold)).append(");\n");
            sb.append("    c.bangBangHysteresis.set(").append(fmt(bangBangHysteresis)).append(");\n");
            sb.append("    c.bangBangHighOutput.set(").append(fmt(bangBangHighOutput)).append(");\n");
            sb.append("    c.bangBangLowOutput.set(").append(fmt(bangBangLowOutput)).append(");\n");
            sb.append("    c.coastOutput.set(").append(fmt(coastOutput)).append(");\n");
            sb.append("    c.allowReverseBraking.set(").append(allowReverseBraking).append(");\n");
            sb.append("    c.forwardSlewRatePerSec.set(").append(fmt(forwardSlewRatePerSec)).append(");\n");
            sb.append("    c.inversionSlewRatePerSec.set(").append(fmt(inversionSlewRatePerSec)).append(");\n");
            sb.append("    c.measurementFilterAlpha.set(").append(fmt(measurementFilterAlpha)).append(");\n");
            sb.append("    c.batteryFilterAlpha.set(").append(fmt(batteryFilterAlpha)).append(");\n");
            sb.append("    c.useBatteryCompensation.set(").append(useBatteryCompensation).append(");\n");
            sb.append("    c.targetTolerance.set(").append(fmt(tolerance)).append(");\n");
            sb.append("    c.minOutput.set(").append(fmt(-maxOutput)).append(");\n");
            sb.append("    c.maxOutput.set(").append(fmt(maxOutput)).append(");\n");
            sb.append("});\n");
        } else if (controllerType == ControllerType.PID) {
            sb.append("public static final PIDController controller = new PIDController(")
                    .append(fmt(kP)).append(", ").append(fmt(kI)).append(", ").append(fmt(kD)).append(");\n");
            sb.append("static {\n");
            if (iZone > 0.0) {
                sb.append("    controller.setIZone(").append(fmt(iZone)).append(");\n");
            }
            if (maxIntegralOutput > 0.0) {
                sb.append("    controller.setMaxIntegralOutput(").append(fmt(maxIntegralOutput)).append(");\n");
            }
            sb.append("    controller.setDerivativeFilterAlpha(").append(fmt(derivativeFilterAlpha)).append(");\n");
            sb.append("    controller.setDerivativeOnMeasurement(").append(derivativeOnMeasurement).append(");\n");
            sb.append("    controller.setTolerance(").append(fmt(tolerance)).append(");\n");
            sb.append("    controller.setOutputRange(").append(fmt(-maxOutput)).append(", ").append(fmt(maxOutput)).append(");\n");
            sb.append("}\n");
        } else if (controllerType == ControllerType.FEEDFORWARD) {
            if (mechanismType == MechanismType.ELEVATOR) {
                sb.append("public static final Feedforward controller = Feedforward.elevator(")
                        .append(fmt(kS)).append(", ").append(fmt(kG)).append(", ")
                        .append(fmt(kV)).append(", ").append(fmt(kA)).append(");\n");
            } else if (mechanismType == MechanismType.ARM) {
                sb.append("public static final Feedforward controller = Feedforward.arm(")
                        .append(fmt(kS)).append(", ").append(fmt(kCos)).append(", ")
                        .append(fmt(kV)).append(", ").append(fmt(kA)).append(");\n");
                sb.append("static {\n");
                sb.append("    controller.setAngleToRadiansScale(").append(fmt(unit.isAngular() ? unit.toRadiansScale() : 1.0)).append(");\n");
                sb.append("    controller.setAngleOffsetRadians(").append(fmt(angleOffsetToRadians())).append(");\n");
                sb.append("}\n");
            } else {
                sb.append("public static final Feedforward controller = Feedforward.simple(")
                        .append(fmt(kS)).append(", ").append(fmt(kV)).append(", ").append(fmt(kA)).append(");\n");
            }
        } else {
            if (mechanismType == MechanismType.SHOOTER) {
                sb.append("public static final BangBang controller = BangBang.bidirectionalWithCoast(")
                        .append(fmt(bangBangHighOutput)).append(", ")
                        .append(fmt(bangBangLowOutput)).append(", ")
                        .append(fmt(coastOutput)).append(", ")
                        .append(fmt(tolerance)).append(", ")
                        .append(allowReverseBraking ? fmt(bangBangDecelThreshold) : "Double.POSITIVE_INFINITY").append(", ")
                        .append(fmt(bangBangHysteresis)).append(");\n");
            } else {
                sb.append("public static final BangBang controller = BangBang.bidirectional(")
                        .append(fmt(bangBangHighOutput)).append(", ")
                        .append(fmt(bangBangLowOutput)).append(", ")
                        .append(fmt(tolerance)).append(", ")
                        .append(fmt(bangBangHysteresis)).append(");\n");
            }
        }

        // Conversion & safety helpers
        sb.append("\n");
        if (mechanismType.isPositionMechanism()) {
            double scaleFromMechRev = unitToMechRevScale();
            sb.append("public static double ticksToUnits(double ticks) {\n");
            sb.append("    return ((ticks / TICKS_PER_MECH_REV) * ").append(fmt(scaleFromMechRev)).append(") - ZERO_OFFSET;\n");
            sb.append("}\n");
            if (isLimitsReady()) {
                sb.append("\npublic static double applySafetyLimits(double measured, double power) {\n");
                sb.append("    if (measured <= MIN_LIMIT && power < 0.0) return 0.0;\n");
                sb.append("    if (measured >= MAX_LIMIT && power > 0.0) return 0.0;\n");
                sb.append("    return power;\n");
                sb.append("}\n");
            }
        } else {
            sb.append("public static double ticksPerSecToRpm(double ticksPerSec) {\n");
            sb.append("    return (ticksPerSec / TICKS_PER_MECH_REV) * 60.0;\n");
            sb.append("}\n");
        }
        return sb.toString();
    }

    // ---- Action handlers ----

    private void handleConfigure(JsonObject p, TunerContext context) {
        stop(context);
        MechanismType nextMech = mechanismType;
        MechanismUnit nextUnit = unit;
        boolean mechOrUnitChanged = false;

        if (p.has("mechanismType")) {
            nextMech = MechanismType.parse(requireString(p, "mechanismType"));
            if (nextMech != mechanismType) {
                mechOrUnitChanged = true;
                nextUnit = nextMech.getDefaultUnit();
            }
        }
        if (p.has("unit")) {
            MechanismUnit requested = MechanismUnit.parse(requireString(p, "unit"));
            if (!nextMech.supportsUnit(requested)) {
                throw new IllegalArgumentException(
                        "Unit " + requested.name() + " is not valid for mechanism " + nextMech.name());
            }
            if (requested != unit) {
                mechOrUnitChanged = true;
                nextUnit = requested;
            }
        }

        boolean nextUseSpool = getBool(p, "useSpoolDiameter", useSpoolDiameter);
        double nextSpool = getDouble(p, "spoolDiameter", spoolDiameter);
        double nextTravel = getDouble(p, "travelPerRev", travelPerRev);
        if (!Double.isFinite(nextSpool) || nextSpool <= 0.0) {
            throw new IllegalArgumentException("spoolDiameter must be finite and > 0");
        }
        if (!Double.isFinite(nextTravel) || nextTravel <= 0.0) {
            throw new IllegalArgumentException("travelPerRev must be finite and > 0");
        }
        boolean nextAllowReverseBraking = getBool(p, "allowReverseBraking", allowReverseBraking);

        // Actuators
        List<ActuatorSlot> nextActuators = new ArrayList<>();
        if (p.has("actuators") && p.get("actuators").isJsonArray()) {
            JsonArray arr = p.getAsJsonArray("actuators");
            if (arr.size() < 1 || arr.size() > MAX_ACTUATORS) {
                throw new IllegalArgumentException("actuators count must be between 1 and " + MAX_ACTUATORS);
            }
            for (int i = 0; i < arr.size(); i++) {
                JsonObject ao = arr.get(i).getAsJsonObject();
                ActuatorSlot slot = i < actuators.size() ? actuators.get(i).copy() : new ActuatorSlot();
                if (ao.has("actuatorKind")) {
                    slot.actuatorKind = ActuatorKind.parse(requireString(ao, "actuatorKind"));
                }
                slot.name = requireString(ao, "name");
                if (ao.has("direction")) {
                    slot.direction = parseDirection(requireString(ao, "direction"));
                }
                if (ao.has("modelId")) {
                    String modelId = requireString(ao, "modelId");
                    MotorSpec spec = CotsHardwareCatalog.getMotorById(modelId);
                    if (spec == null) {
                        throw new IllegalArgumentException("Unknown motor/CRServo modelId: " + modelId);
                    }
                    slot.modelId = modelId;
                    slot.actuatorKind = spec.actuatorKind;
                } else {
                    MotorSpec cur = CotsHardwareCatalog.getMotorById(slot.modelId);
                    if (cur == null || cur.actuatorKind != slot.actuatorKind) {
                        slot.modelId = slot.actuatorKind == ActuatorKind.CR_SERVO
                                ? CotsHardwareCatalog.DEFAULT_CR_SERVO_ID
                                : CotsHardwareCatalog.DEFAULT_MOTOR_ID;
                    }
                }
                double cCpr = getDouble(ao, "customCpr", slot.customCpr);
                double cRpm = getDouble(ao, "customFreeSpeedRpm", slot.customFreeSpeedRpm);
                double ratio = getDouble(ao, "motorToMechanismRatio", slot.motorToMechanismRatio);
                if (!Double.isFinite(cCpr) || cCpr < 0.0) {
                    throw new IllegalArgumentException("customCpr must be finite and >= 0");
                }
                if (slot.actuatorKind == ActuatorKind.DC_MOTOR
                        && CotsHardwareCatalog.CUSTOM_MOTOR_ID.equals(slot.modelId) && cCpr <= 0.0) {
                    throw new IllegalArgumentException("Custom DC motor CPR must be > 0");
                }
                if (!Double.isFinite(cRpm) || cRpm <= 0.0) {
                    throw new IllegalArgumentException("customFreeSpeedRpm must be finite and > 0");
                }
                if (!Double.isFinite(ratio) || ratio <= 0.0) {
                    throw new IllegalArgumentException("motorToMechanismRatio must be finite and > 0");
                }
                slot.customCpr = cCpr;
                slot.customFreeSpeedRpm = cRpm;
                slot.motorToMechanismRatio = ratio;
                nextActuators.add(slot);
            }
        } else {
            for (ActuatorSlot existing : actuators) {
                nextActuators.add(existing.copy());
            }
        }

        // Encoder
        EncoderKind nextEncKind = p.has("encoderKind")
                ? EncoderKind.parse(requireString(p, "encoderKind"))
                : encoderKind;
        boolean hasDcMotor = false;
        for (ActuatorSlot slot : nextActuators) {
            if (slot.actuatorKind == ActuatorKind.DC_MOTOR) {
                hasDcMotor = true;
                break;
            }
        }
        if (!hasDcMotor && nextEncKind == EncoderKind.MOTOR_INTERNAL && getBool(p, "requireEncoderReady", true)) {
            throw new IllegalArgumentException(
                    "Continuous rotation servos have no built-in encoder. Select an external Quadrature or Analog Absolute encoder.");
        }

        String nextInternalSlot = getString(p, "internalEncoderSlot", internalEncoderSlot);
        String nextExtName = getString(p, "externalEncoderName", externalEncoderName);
        String nextExtModelId = getString(p, "externalEncoderModelId", externalEncoderModelId);
        double nextExtCustomCpr = getDouble(p, "externalCustomCpr", externalCustomCpr);
        double nextAnalogMaxV = getDouble(p, "analogMaxVoltage", analogMaxVoltage);
        double nextExtRatio = getDouble(p, "externalEncoderRatio", externalEncoderRatio);
        boolean nextExtRev = getBool(p, "externalEncoderReversed", externalEncoderReversed);

        boolean requireEncoderReady = getBool(p, "requireEncoderReady", false);
        if (nextEncKind != EncoderKind.MOTOR_INTERNAL) {
            if (requireEncoderReady && (nextExtName == null || nextExtName.trim().isEmpty())) {
                throw new IllegalArgumentException("externalEncoderName must not be blank when using an external encoder");
            }
            ExternalEncoderSpec spec = CotsHardwareCatalog.getExternalEncoderById(nextExtModelId);
            if (spec == null || spec.encoderKind != nextEncKind) {
                nextExtModelId = nextEncKind == EncoderKind.EXTERNAL_ANALOG
                        ? CotsHardwareCatalog.DEFAULT_ANALOG_ENCODER_ID
                        : CotsHardwareCatalog.DEFAULT_QUAD_ENCODER_ID;
            }
        }
        if (!Double.isFinite(nextExtCustomCpr) || nextExtCustomCpr <= 0.0) {
            throw new IllegalArgumentException("externalCustomCpr must be finite and > 0");
        }
        if (!Double.isFinite(nextAnalogMaxV) || nextAnalogMaxV <= 0.1) {
            throw new IllegalArgumentException("analogMaxVoltage must be finite and > 0.1 V");
        }
        if (!Double.isFinite(nextExtRatio) || nextExtRatio <= 0.0) {
            throw new IllegalArgumentException("externalEncoderRatio must be finite and > 0");
        }

        boolean encoderChanged = nextEncKind != encoderKind
                || !Objects.equals(nextExtName, externalEncoderName)
                || !Objects.equals(nextExtModelId, externalEncoderModelId)
                || Math.abs(nextExtRatio - externalEncoderRatio) > 1e-9
                || nextExtRev != externalEncoderReversed
                || Math.abs(nextAnalogMaxV - analogMaxVoltage) > 1e-9;

        // Commit state
        mechanismType = nextMech;
        unit = nextUnit;
        useSpoolDiameter = nextUseSpool;
        spoolDiameter = nextSpool;
        travelPerRev = nextTravel;
        allowReverseBraking = nextAllowReverseBraking;

        actuators.clear();
        actuators.addAll(nextActuators);

        encoderKind = nextEncKind;
        internalEncoderSlot = nextInternalSlot != null && !nextInternalSlot.trim().isEmpty()
                ? nextInternalSlot.trim() : "ALL_ACTIVE";
        externalEncoderName = nextExtName != null ? nextExtName.trim() : "";
        externalEncoderModelId = nextExtModelId;
        externalCustomCpr = nextExtCustomCpr;
        analogMaxVoltage = nextAnalogMaxV;
        externalEncoderRatio = nextExtRatio;
        externalEncoderReversed = nextExtRev;

        releaseHardwareHandles();
        if (mechOrUnitChanged || encoderChanged) {
            clearLimitState();
            analogInitialized = false;
            hasPrevSensorRev = false;
            externalVelocityFilter.reset();
            telemetryHistory.clear();
        }
        if (mechOrUnitChanged) {
            target = 0.0;
            applyAlphaHybridDefaultsForMechanism();
        }

        if (context != null) {
            context.log(getDisplayName() + " configured: " + mechanismType.getDisplayName()
                    + " (" + unit.getSymbol() + "), " + actuators.size() + " actuator(s), encoder=" + encoderKind.name());
        }
    }

    private void handleSpinActuator(JsonObject p, TunerContext context) {
        requireHardwareReady(context);
        int idx = getInt(p, "index", 0);
        if (idx < 0 || idx >= actuators.size()) {
            throw new IllegalArgumentException("Invalid actuator index: " + idx);
        }
        double power = DriveMath.clamp(getDouble(p, "power", DEFAULT_SPIN_POWER), -MAX_SPIN_POWER, MAX_SPIN_POWER);
        long durationMs = clampLong(getLong(p, "durationMs", DEFAULT_PULSE_DURATION_MS), 100L, 2000L);

        stop(context);
        bindHardwareHandles(context.getHardwareMap(), false);
        ActuatorSlot slot = actuators.get(idx);
        if (slot.actuatorKind == ActuatorKind.DC_MOTOR) {
            DcMotorEx motor = activeMotors.get(idx);
            if (motor != null) {
                motor.setDirection(slot.direction);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                motor.setPower(power);
            }
        } else {
            CRServo servo = activeCrServos.get(idx);
            if (servo != null) {
                servo.setDirection(slot.direction);
                servo.setPower(power);
            }
        }
        activeMode = "pulse";
        pulseSlotIndex = idx;
        lastOutput = power;
        lastPhase = "PULSE";
        deadlineNanos = context.nowNanos() + durationMs * 1_000_000L;
        context.log("Pulse test actuator[" + idx + "] (" + slot.name + ") power=" + fmt(power));
    }

    private void handleEnterCalibration(JsonObject p, TunerContext context) {
        stop(context);
        calibrationHoldBrake = getBool(p, "holdBrake", false);
        if (context != null && context.isHardwareReady()) {
            bindHardwareHandles(context.getHardwareMap(), calibrationHoldBrake);
            applyZeroPowerBehavior(calibrationHoldBrake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
            applyOutputToAll(0.0);
            refreshSensorSnapshot(context, 0.0);
        }
        lastPhase = "CALIBRATING";
    }

    private void handleSetCalibrationBrake(JsonObject p, TunerContext context) {
        calibrationHoldBrake = getBool(p, "holdBrake", calibrationHoldBrake);
        if (context != null && context.isHardwareReady()) {
            bindHardwareHandles(context.getHardwareMap(), calibrationHoldBrake);
            applyZeroPowerBehavior(calibrationHoldBrake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    private void handleJog(JsonObject p, TunerContext context) {
        requireHardwareReady(context);
        double power = DriveMath.clamp(getDouble(p, "power", 0.0), -MAX_JOG_POWER, MAX_JOG_POWER);
        long durationMs = clampLong(getLong(p, "durationMs", DEFAULT_JOG_DURATION_MS), 100L, 1500L);

        stop(context);
        bindHardwareHandles(context.getHardwareMap(), false);
        refreshSensorSnapshot(context, 0.0);

        // Enforce calibrated limits if already set
        if (mechanismType.isPositionMechanism() && isLimitsReady()) {
            if ((lastMeasuredPosition <= getMinLimit() && power < 0.0)
                    || (lastMeasuredPosition >= getMaxLimit() && power > 0.0)) {
                activeLimitStop = power < 0.0 ? "MIN" : "MAX";
                applyOutputToAll(0.0);
                lastOutput = 0.0;
                return;
            }
        }

        applyOutputToAll(power);
        activeMode = "jog";
        lastOutput = power;
        lastPhase = "JOG";
        lastLoopNanos = context.nowNanos();
        deadlineNanos = lastLoopNanos + durationMs * 1_000_000L;
    }

    private void handleSetZero(TunerContext context) {
        if (context != null && context.getHardwareMap() != null) {
            refreshSensorSnapshot(context, 0.0);
        }
        double oldZero = zeroOffsetRawUnits;
        double newZero = lastRawPositionUnits;
        if (hasZero && hasLimit1) {
            limit1 += (oldZero - newZero);
        }
        if (hasZero && hasLimit2) {
            limit2 += (oldZero - newZero);
        }
        zeroOffsetRawUnits = newZero;
        hasZero = true;
        lastMeasuredPosition = 0.0;
        if (context != null) {
            context.log(getDisplayName() + " zeroed at raw=" + fmt(zeroOffsetRawUnits) + " " + unit.getSymbol());
        }
    }

    private void handleSetLimit(int index, TunerContext context) {
        if (context != null && context.getHardwareMap() != null) {
            refreshSensorSnapshot(context, 0.0);
        }
        double val = lastRawPositionUnits - zeroOffsetRawUnits;
        if (index == 1) {
            limit1 = val;
            hasLimit1 = true;
        } else {
            limit2 = val;
            hasLimit2 = true;
        }
        if (isLimitsReady()) {
            target = clampTargetToLimits(target);
        }
        if (context != null) {
            context.log(getDisplayName() + " limit " + index + " set to " + fmt(val) + " " + unit.getSymbol());
        }
    }

    private void handleClearLimits(TunerContext context) {
        clearLimitState();
        if (context != null) {
            context.log(getDisplayName() + " limits cleared");
        }
    }

    private void handleUpdateGains(JsonObject p, TunerContext context) {
        kP = sanitizeFinite(getDouble(p, "kP", kP), kP);
        kI = sanitizeFinite(getDouble(p, "kI", kI), kI);
        kD = sanitizeFinite(getDouble(p, "kD", kD), kD);
        iZone = Math.max(0.0, sanitizeFinite(getDouble(p, "iZone", iZone), iZone));
        maxIntegralOutput = Math.max(0.0, sanitizeFinite(getDouble(p, "maxIntegralOutput", maxIntegralOutput), maxIntegralOutput));
        derivativeFilterAlpha = DriveMath.clamp(
                sanitizeFinite(getDouble(p, "derivativeFilterAlpha", derivativeFilterAlpha), derivativeFilterAlpha), 0.0, 1.0);
        derivativeOnMeasurement = getBool(p, "derivativeOnMeasurement", derivativeOnMeasurement);

        kS = sanitizeFinite(getDouble(p, "kS", kS), kS);
        kV = sanitizeFinite(getDouble(p, "kV", kV), kV);
        kA = sanitizeFinite(getDouble(p, "kA", kA), kA);
        kG = sanitizeFinite(getDouble(p, "kG", kG), kG);
        kCos = sanitizeFinite(getDouble(p, "kCos", kCos), kCos);
        angleOffset = sanitizeFinite(getDouble(p, "angleOffset", angleOffset), angleOffset);
        if (p.has("ffPositionMode")) {
            String mode = getString(p, "ffPositionMode", ffPositionMode);
            if ("GRAVITY_HOLD".equalsIgnoreCase(mode) || "VELOCITY_TEST".equalsIgnoreCase(mode)) {
                ffPositionMode = mode.toUpperCase(Locale.US);
            }
        }

        bangBangThreshold = Math.max(0.0, sanitizeFinite(getDouble(p, "bangBangThreshold", bangBangThreshold), bangBangThreshold));
        bangBangDecelThreshold = Math.max(0.0, sanitizeFinite(getDouble(p, "bangBangDecelThreshold", bangBangDecelThreshold), bangBangDecelThreshold));
        bangBangHysteresis = Math.max(0.0, sanitizeFinite(getDouble(p, "bangBangHysteresis", bangBangHysteresis), bangBangHysteresis));
        bangBangHighOutput = DriveMath.clamp(sanitizeFinite(getDouble(p, "bangBangHighOutput", bangBangHighOutput), bangBangHighOutput), -1.0, 1.0);
        bangBangLowOutput = DriveMath.clamp(sanitizeFinite(getDouble(p, "bangBangLowOutput", bangBangLowOutput), bangBangLowOutput), -1.0, 1.0);
        coastOutput = DriveMath.clamp(sanitizeFinite(getDouble(p, "coastOutput", coastOutput), coastOutput), -1.0, 1.0);
        allowReverseBraking = getBool(p, "allowReverseBraking", allowReverseBraking);

        forwardSlewRatePerSec = Math.max(0.0, sanitizeFinite(getDouble(p, "forwardSlewRatePerSec", forwardSlewRatePerSec), forwardSlewRatePerSec));
        inversionSlewRatePerSec = Math.max(0.0, sanitizeFinite(getDouble(p, "inversionSlewRatePerSec", inversionSlewRatePerSec), inversionSlewRatePerSec));
        measurementFilterAlpha = DriveMath.clamp(
                sanitizeFinite(getDouble(p, "measurementFilterAlpha", measurementFilterAlpha), measurementFilterAlpha), 0.0, 1.0);
        batteryFilterAlpha = DriveMath.clamp(
                sanitizeFinite(getDouble(p, "batteryFilterAlpha", batteryFilterAlpha), batteryFilterAlpha), 0.0, 1.0);
        tolerance = Math.max(0.0, sanitizeFinite(getDouble(p, "tolerance", tolerance), tolerance));
        maxOutput = DriveMath.clamp(sanitizeFinite(getDouble(p, "maxOutput", maxOutput), maxOutput), 0.01, 1.0);
        useBatteryCompensation = getBool(p, "useBatteryCompensation", useBatteryCompensation);

        if (p.has("target")) {
            setTargetValue(getDouble(p, "target", target));
        }

        syncActiveControllerGains();
    }

    private void handleSetTarget(JsonObject p) {
        if (p.has("target")) {
            setTargetValue(getDouble(p, "target", target));
        }
    }

    private void setTargetValue(double rawTarget) {
        double safe = sanitizeFinite(rawTarget, 0.0);
        if (mechanismType.isPositionMechanism() && isLimitsReady()) {
            safe = clampTargetToLimits(safe);
        }
        target = safe;
        updateLiveErrorSnapshot();
    }

    private void updateLiveErrorSnapshot() {
        boolean isPos = mechanismType.isPositionMechanism();
        double measured = isPos ? lastMeasuredPosition : lastMeasuredRpm;
        double effectiveTarget = isPos ? clampTargetToLimits(target) : target;
        if (mechanismType == MechanismType.SHOOTER && effectiveTarget < 0.0) {
            effectiveTarget = 0.0;
        }
        lastError = effectiveTarget - measured;
    }

    private void handleStartTuning(JsonObject p, TunerContext context) {
        requireHardwareReady(context);
        if (encoderKind != EncoderKind.MOTOR_INTERNAL && externalEncoderName.isEmpty()) {
            throw new IllegalStateException("Select an external encoder device before starting tuning.");
        }
        if (mechanismType.isPositionMechanism() && !isLimitsReady()) {
            throw new IllegalStateException(
                    "Position mechanism requires Zero, Limit 1, and Limit 2 calibration before starting tuning.");
        }
        if (p.has("target")) {
            setTargetValue(getDouble(p, "target", target));
        }

        stop(context);
        bindHardwareHandles(context.getHardwareMap(), false);
        applyZeroPowerBehavior(mechanismType.isPositionMechanism()
                ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);

        buildActiveController(context);
        telemetryHistory.clear();
        activeMode = "tuning";
        long nowNs = context.nowNanos();
        tuningStartNanos = nowNs;
        lastLoopNanos = nowNs;
        lastSampleNanos = 0L;
        deadlineNanos = nowNs + DEFAULT_TUNING_KEEPALIVE_MS * 1_000_000L;
        context.log("Started live " + getDisplayName() + " tuning (target=" + fmt(target) + " " + unit.getSymbol() + ")");
    }

    private void handleKeepAlive(JsonObject p, TunerContext context) {
        if (!"idle".equals(activeMode) && context != null && context.isHardwareReady()) {
            long requested = getLong(p, "durationMs", DEFAULT_TUNING_KEEPALIVE_MS);
            long ms = clampLong(requested, 300L, MAX_TUNING_KEEPALIVE_MS);
            deadlineNanos = context.nowNanos() + ms * 1_000_000L;
        }
    }

    // ---- Closed-loop control step ----

    private void stepTuning(TunerContext context, long nowNs) {
        double dtSec = lastLoopNanos > 0L ? (nowNs - lastLoopNanos) * 1.0e-9 : 0.02;
        if (!Double.isFinite(dtSec) || dtSec <= 0.0 || dtSec >= 0.5) {
            dtSec = 0.02;
        }
        lastLoopNanos = nowNs;

        refreshSensorSnapshot(context, dtSec);
        double batteryV = context.getBatteryVoltage();
        lastBatteryVoltage = batteryV;

        boolean isPos = mechanismType.isPositionMechanism();
        double measured = isPos ? lastMeasuredPosition : lastMeasuredRpm;
        double effectiveTarget = isPos ? clampTargetToLimits(target) : target;
        if (mechanismType == MechanismType.SHOOTER && effectiveTarget < 0.0) {
            effectiveTarget = 0.0;
        }

        double output = 0.0;
        String phase = "IN_RANGE";

        if (controllerType == ControllerType.ALPHA_HYBRID) {
            if (activeHybrid == null) {
                buildActiveController(context);
            }
            output = activeHybrid.calculate(measured, effectiveTarget, batteryV, dtSec);
            phase = activeHybrid.getCurrentPhase().name();
        } else if (controllerType == ControllerType.PID) {
            if (activePid == null) {
                buildActiveController(context);
            }
            double raw = activePid.calculate(measured, effectiveTarget, dtSec);
            output = useBatteryCompensation ? (raw / batteryV) : raw;
            phase = activePid.atSetpoint() ? "AT_SETPOINT" : "PID";
        } else if (controllerType == ControllerType.FEEDFORWARD) {
            if (activeFeedforward == null) {
                buildActiveController(context);
            }
            double raw;
            if (isPos && "GRAVITY_HOLD".equals(ffPositionMode)) {
                raw = activeFeedforward.calculateGravity(measured);
                phase = "GRAVITY_HOLD";
            } else {
                raw = activeFeedforward.calculate(measured, effectiveTarget, 0.0);
                phase = isPos ? "VELOCITY_TEST" : "FEEDFORWARD";
            }
            output = useBatteryCompensation ? (raw / batteryV) : raw;
        } else {
            if (activeBangBang == null) {
                buildActiveController(context);
            }
            output = activeBangBang.calculate(measured, effectiveTarget);
            phase = activeBangBang.getState().name();
        }

        double lowerBound = (mechanismType == MechanismType.SHOOTER && !allowReverseBraking)
                ? 0.0 : -maxOutput;
        output = DriveMath.clamp(sanitizeFinite(output, 0.0), lowerBound, maxOutput);

        // Hard-limit safety guard for position mechanisms
        activeLimitStop = "NONE";
        if (isPos && isLimitsReady()) {
            double minLim = getMinLimit();
            double maxLim = getMaxLimit();
            if (measured <= minLim && output < 0.0) {
                output = 0.0;
                activeLimitStop = "MIN";
            } else if (measured >= maxLim && output > 0.0) {
                output = 0.0;
                activeLimitStop = "MAX";
            }
        }

        applyOutputToAll(output);
        lastOutput = output;
        lastError = effectiveTarget - measured;
        lastPhase = phase;

        if (lastSampleNanos == 0L || (nowNs - lastSampleNanos) >= MIN_SAMPLE_INTERVAL_NS) {
            lastSampleNanos = nowNs;
            double tSec = Math.max(0.0, (nowNs - tuningStartNanos) * 1.0e-9);
            if (telemetryHistory.size() >= MAX_TELEMETRY_SAMPLES) {
                telemetryHistory.removeFirst();
            }
            telemetryHistory.addLast(new TelemetrySample(
                    tSec, effectiveTarget, measured, lastError, output, phase, activeLimitStop));
        }
    }

    private void buildActiveController(TunerContext context) {
        if (controllerType == ControllerType.ALPHA_HYBRID) {
            AlphaHybridConfig cfg = new AlphaHybridConfig(c -> {
                c.mode.set(resolveControlMode());
                c.kS.set(kS);
                c.kV.set(kV);
                c.kA.set(kA);
                c.kG.set(kG);
                c.kCos.set(kCos);
                c.angleToRadiansScale.set(unit.isAngular() ? unit.toRadiansScale() : 1.0);
                c.angleOffsetRadians.set(angleOffsetToRadians());
                c.kP.set(kP);
                c.kI.set(kI);
                c.kD.set(kD);
                c.iZone.set(iZone > 0.0 ? iZone : Double.POSITIVE_INFINITY);
                c.maxIntegralOutput.set(maxIntegralOutput > 0.0 ? maxIntegralOutput : Double.POSITIVE_INFINITY);
                c.derivativeFilterAlpha.set(derivativeFilterAlpha);
                c.derivativeOnMeasurement.set(derivativeOnMeasurement);
                c.bangBangThreshold.set(bangBangThreshold);
                c.bangBangDecelThreshold.set(bangBangDecelThreshold);
                c.bangBangHysteresis.set(bangBangHysteresis);
                c.bangBangHighOutput.set(bangBangHighOutput);
                c.bangBangLowOutput.set(bangBangLowOutput);
                c.coastOutput.set(coastOutput);
                c.allowReverseBraking.set(allowReverseBraking);
                c.forwardSlewRatePerSec.set(forwardSlewRatePerSec);
                c.inversionSlewRatePerSec.set(inversionSlewRatePerSec);
                c.measurementFilterAlpha.set(measurementFilterAlpha);
                c.batteryFilterAlpha.set(batteryFilterAlpha);
                c.useBatteryCompensation.set(useBatteryCompensation);
                c.targetTolerance.set(tolerance);
                c.minOutput.set(-maxOutput);
                c.maxOutput.set(maxOutput);
                if (context != null) {
                    c.batteryVoltageSupplier.set(context::getBatteryVoltage);
                }
            });
            activeHybrid = new AlphaHybrid(cfg);
            activePid = null;
            activeFeedforward = null;
            activeBangBang = null;
        } else if (controllerType == ControllerType.PID) {
            PIDController pid = new PIDController(kP, kI, kD);
            pid.setIZone(iZone > 0.0 ? iZone : Double.POSITIVE_INFINITY);
            pid.setMaxIntegralOutput(maxIntegralOutput > 0.0 ? maxIntegralOutput : Double.POSITIVE_INFINITY);
            pid.setDerivativeFilterAlpha(derivativeFilterAlpha);
            pid.setDerivativeOnMeasurement(derivativeOnMeasurement);
            pid.setTolerance(tolerance);
            pid.setOutputRange(useBatteryCompensation ? Double.NEGATIVE_INFINITY : -maxOutput,
                    useBatteryCompensation ? Double.POSITIVE_INFINITY : maxOutput);
            activePid = pid;
            activeHybrid = null;
            activeFeedforward = null;
            activeBangBang = null;
        } else if (controllerType == ControllerType.FEEDFORWARD) {
            Feedforward ff = new Feedforward(kS, kV, kA, kG, kCos);
            ff.setAngleToRadiansScale(unit.isAngular() ? unit.toRadiansScale() : 1.0);
            ff.setAngleOffsetRadians(angleOffsetToRadians());
            activeFeedforward = ff;
            activeHybrid = null;
            activePid = null;
            activeBangBang = null;
        } else {
            BangBang bb;
            if (mechanismType == MechanismType.SHOOTER) {
                bb = BangBang.bidirectionalWithCoast(
                        bangBangHighOutput,
                        bangBangLowOutput,
                        coastOutput,
                        tolerance,
                        allowReverseBraking ? Math.max(tolerance, bangBangDecelThreshold) : Double.POSITIVE_INFINITY,
                        bangBangHysteresis);
            } else {
                bb = BangBang.bidirectional(
                        bangBangHighOutput,
                        bangBangLowOutput,
                        tolerance,
                        bangBangHysteresis);
            }
            activeBangBang = bb;
            activeHybrid = null;
            activePid = null;
            activeFeedforward = null;
        }
    }

    private void syncActiveControllerGains() {
        if (activeHybrid != null) {
            activeHybrid.setKS(kS);
            activeHybrid.setKV(kV);
            activeHybrid.setKA(kA);
            activeHybrid.setKG(kG);
            activeHybrid.setKCos(kCos);
            activeHybrid.setAngleToRadiansScale(unit.isAngular() ? unit.toRadiansScale() : 1.0);
            activeHybrid.setAngleOffsetRadians(angleOffsetToRadians());
            activeHybrid.setKP(kP);
            activeHybrid.setKI(kI);
            activeHybrid.setKD(kD);
            activeHybrid.setIZone(iZone > 0.0 ? iZone : Double.POSITIVE_INFINITY);
            activeHybrid.setMaxIntegralOutput(maxIntegralOutput > 0.0 ? maxIntegralOutput : Double.POSITIVE_INFINITY);
            activeHybrid.setBangBangThreshold(bangBangThreshold);
            activeHybrid.setBangBangDecelThreshold(bangBangDecelThreshold);
            activeHybrid.setBangBangHysteresis(bangBangHysteresis);
            activeHybrid.getBangBang().setHighOutput(bangBangHighOutput);
            activeHybrid.getBangBang().setLowOutput(bangBangLowOutput);
            activeHybrid.getBangBang().setCoastOutput(coastOutput);
            activeHybrid.setAllowReverseBraking(allowReverseBraking);
            activeHybrid.setForwardSlewRatePerSec(forwardSlewRatePerSec);
            activeHybrid.setInversionSlewRatePerSec(inversionSlewRatePerSec);
            activeHybrid.setMeasurementFilterAlpha(measurementFilterAlpha);
            activeHybrid.setBatteryFilterAlpha(batteryFilterAlpha);
            activeHybrid.setUseBatteryCompensation(useBatteryCompensation);
            activeHybrid.setTargetTolerance(tolerance);
            activeHybrid.setOutputRange(-maxOutput, maxOutput);
        }
        if (activePid != null) {
            activePid.setPID(kP, kI, kD);
            activePid.setIZone(iZone > 0.0 ? iZone : Double.POSITIVE_INFINITY);
            activePid.setMaxIntegralOutput(maxIntegralOutput > 0.0 ? maxIntegralOutput : Double.POSITIVE_INFINITY);
            activePid.setDerivativeFilterAlpha(derivativeFilterAlpha);
            activePid.setDerivativeOnMeasurement(derivativeOnMeasurement);
            activePid.setTolerance(tolerance);
            activePid.setOutputRange(useBatteryCompensation ? Double.NEGATIVE_INFINITY : -maxOutput,
                    useBatteryCompensation ? Double.POSITIVE_INFINITY : maxOutput);
        }
        if (activeFeedforward != null) {
            activeFeedforward.setKS(kS);
            activeFeedforward.setKV(kV);
            activeFeedforward.setKA(kA);
            activeFeedforward.setKG(kG);
            activeFeedforward.setKCos(kCos);
            activeFeedforward.setAngleToRadiansScale(unit.isAngular() ? unit.toRadiansScale() : 1.0);
            activeFeedforward.setAngleOffsetRadians(angleOffsetToRadians());
        }
        if (activeBangBang != null) {
            activeBangBang.setHighOutput(bangBangHighOutput);
            activeBangBang.setLowOutput(bangBangLowOutput);
            activeBangBang.setCoastOutput(coastOutput);
            activeBangBang.setTolerance(tolerance);
            activeBangBang.setHysteresis(bangBangHysteresis);
            if (mechanismType == MechanismType.SHOOTER) {
                activeBangBang.setDecelTolerance(allowReverseBraking
                        ? Math.max(tolerance, bangBangDecelThreshold) : Double.POSITIVE_INFINITY);
            }
        }
    }

    // ---- Hardware binding & sensor reading ----

    private void bindHardwareHandles(HardwareMap map, boolean preserveBrake) {
        releaseHardwareHandles();
        if (map == null) {
            return;
        }
        for (int i = 0; i < actuators.size(); i++) {
            ActuatorSlot slot = actuators.get(i);
            if (slot.actuatorKind == ActuatorKind.DC_MOTOR) {
                DcMotorEx motor = map.get(DcMotorEx.class, slot.name);
                motor.setDirection(slot.direction);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                if (preserveBrake) {
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                }
                activeMotors.put(i, motor);
            } else {
                CRServo servo = map.get(CRServo.class, slot.name);
                servo.setDirection(slot.direction);
                activeCrServos.put(i, servo);
            }
        }

        if (encoderKind == EncoderKind.EXTERNAL_QUAD && !externalEncoderName.isEmpty()) {
            // Reuse actuator handle if sharing a motor port
            for (int i = 0; i < actuators.size(); i++) {
                ActuatorSlot slot = actuators.get(i);
                if (slot.actuatorKind == ActuatorKind.DC_MOTOR && externalEncoderName.equals(slot.name)) {
                    externalQuadHandle = activeMotors.get(i);
                    break;
                }
            }
            if (externalQuadHandle == null) {
                externalQuadHandle = map.get(DcMotorEx.class, externalEncoderName);
            }
        } else if (encoderKind == EncoderKind.EXTERNAL_ANALOG && !externalEncoderName.isEmpty()) {
            externalAnalogHandle = map.get(AnalogInput.class, externalEncoderName);
        }
    }

    private void releaseHardwareHandles() {
        activeMotors.clear();
        activeCrServos.clear();
        externalQuadHandle = null;
        externalAnalogHandle = null;
    }

    private void applyZeroPowerBehavior(DcMotor.ZeroPowerBehavior zpb) {
        for (DcMotorEx motor : activeMotors.values()) {
            try {
                motor.setZeroPowerBehavior(zpb);
            } catch (RuntimeException ignored) {
                // Ignore unsupported devices in tests.
            }
        }
    }

    private void applyOutputToAll(double output) {
        for (DcMotorEx motor : activeMotors.values()) {
            try {
                motor.setPower(output);
            } catch (RuntimeException ignored) {
                // Continue stopping/writing remaining actuators.
            }
        }
        for (CRServo servo : activeCrServos.values()) {
            try {
                servo.setPower(output);
            } catch (RuntimeException ignored) {
                // Continue stopping/writing remaining actuators.
            }
        }
    }

    private void refreshSensorSnapshot(TunerContext context, double dtSec) {
        sensorWarning = "";
        if (context == null || context.getHardwareMap() == null) {
            return;
        }
        HardwareMap map = context.getHardwareMap();
        lastBatteryVoltage = context.getBatteryVoltage();

        try {
            double mechRevs = 0.0;
            double mechRpm = 0.0;
            double rawTicks = 0.0;

            if (encoderKind == EncoderKind.MOTOR_INTERNAL) {
                int posCount = 0;
                double posSum = 0.0;
                double tickSum = 0.0;
                int activeVelCount = 0;
                double velSum = 0.0;
                int fallbackVelCount = 0;
                double fallbackVelSum = 0.0;

                boolean specific = !"ALL_ACTIVE".equalsIgnoreCase(internalEncoderSlot);
                int targetIdx = -1;
                if (specific) {
                    try {
                        targetIdx = Integer.parseInt(internalEncoderSlot);
                    } catch (NumberFormatException ignored) {
                        specific = false;
                    }
                }

                for (int i = 0; i < actuators.size(); i++) {
                    if (specific && i != targetIdx) {
                        continue;
                    }
                    ActuatorSlot slot = actuators.get(i);
                    if (slot.actuatorKind != ActuatorKind.DC_MOTOR) {
                        continue;
                    }
                    DcMotorEx motor = activeMotors.get(i);
                    if (motor == null) {
                        motor = map.get(DcMotorEx.class, slot.name);
                    }
                    double ticksPerRev = slot.effectiveCpr() * slot.motorToMechanismRatio;
                    if (ticksPerRev <= 0.0) {
                        continue;
                    }
                    double posTicks = motor.getCurrentPosition();
                    double velTps = motor.getVelocity();
                    posSum += posTicks / ticksPerRev;
                    tickSum += posTicks;
                    posCount++;

                    double slotRpm = (velTps / ticksPerRev) * 60.0;
                    fallbackVelSum += slotRpm;
                    fallbackVelCount++;
                    if (Math.abs(velTps) > 5.0) {
                        velSum += slotRpm;
                        activeVelCount++;
                    }
                }

                if (posCount > 0) {
                    mechRevs = posSum / posCount;
                    rawTicks = tickSum / posCount;
                }
                if (activeVelCount > 0) {
                    mechRpm = velSum / activeVelCount;
                } else if (fallbackVelCount > 0) {
                    mechRpm = fallbackVelSum / fallbackVelCount;
                }
            } else if (encoderKind == EncoderKind.EXTERNAL_QUAD) {
                if (externalEncoderName.isEmpty()) {
                    sensorWarning = "Select an external quadrature encoder port.";
                    return;
                }
                DcMotorEx enc = externalQuadHandle;
                if (enc == null) {
                    enc = map.get(DcMotorEx.class, externalEncoderName);
                }
                double sign = externalEncoderReversed ? -1.0 : 1.0;
                double ticksPerMechRev = effectiveExternalCpr() * externalEncoderRatio;
                rawTicks = sign * enc.getCurrentPosition();
                double velTps = sign * enc.getVelocity();
                mechRevs = rawTicks / ticksPerMechRev;
                mechRpm = (velTps / ticksPerMechRev) * 60.0;
            } else {
                if (externalEncoderName.isEmpty()) {
                    sensorWarning = "Select an analog absolute encoder input.";
                    return;
                }
                AnalogInput analog = externalAnalogHandle;
                if (analog == null) {
                    analog = map.get(AnalogInput.class, externalEncoderName);
                }
                double v = analog.getVoltage();
                lastAnalogVoltage = v;
                double norm = DriveMath.clamp(v / analogMaxVoltage, 0.0, 1.0);
                if (externalEncoderReversed) {
                    norm = 1.0 - norm;
                }
                if (!analogInitialized) {
                    analogPrevNorm = norm;
                    analogUnwrappedRevs = norm;
                    analogInitialized = true;
                } else {
                    double delta = Controller.wrapError(norm - analogPrevNorm, -0.5, 0.5);
                    analogUnwrappedRevs += delta;
                    analogPrevNorm = norm;
                }
                mechRevs = analogUnwrappedRevs / externalEncoderRatio;
                rawTicks = mechRevs;
                if (hasPrevSensorRev && dtSec > 0.0) {
                    double rawRpm = ((mechRevs - prevSensorRev) / dtSec) * 60.0;
                    mechRpm = externalVelocityFilter.estimate(rawRpm);
                }
                prevSensorRev = mechRevs;
                hasPrevSensorRev = true;
            }

            lastRawTicks = rawTicks;
            lastRawPositionUnits = mechRevsToUnits(mechRevs);
            lastMeasuredPosition = lastRawPositionUnits - zeroOffsetRawUnits;
            lastMeasuredRpm = mechRpm;
            updateLiveErrorSnapshot();
        } catch (RuntimeException e) {
            sensorWarning = e.getMessage() != null ? e.getMessage() : "Unable to read encoder";
        }
    }

    // ---- Defaults & helpers ----

    private void resetToDefaults() {
        actuators.clear();
        ActuatorSlot first = new ActuatorSlot();
        if (controllerType == ControllerType.PID) {
            mechanismType = MechanismType.ELEVATOR;
            unit = MechanismUnit.INCHES;
            first.name = "elevatorMotor";
            first.modelId = "gobilda_19_2";
        } else {
            mechanismType = MechanismType.SHOOTER;
            unit = MechanismUnit.RPM;
            first.name = "shooterLeft";
            first.modelId = "gobilda_bare";
        }
        actuators.add(first);

        encoderKind = EncoderKind.MOTOR_INTERNAL;
        internalEncoderSlot = "ALL_ACTIVE";
        externalEncoderName = "";
        externalEncoderModelId = CotsHardwareCatalog.DEFAULT_QUAD_ENCODER_ID;
        externalCustomCpr = 8192.0;
        analogMaxVoltage = 3.3;
        externalEncoderRatio = 1.0;
        externalEncoderReversed = false;

        useSpoolDiameter = true;
        spoolDiameter = 1.5;
        travelPerRev = 1.5 * Math.PI;
        allowReverseBraking = true;

        clearLimitState();
        kP = 0.0;
        kI = 0.0;
        kD = 0.0;
        iZone = 0.0;
        maxIntegralOutput = 0.0;
        derivativeFilterAlpha = 0.0;
        derivativeOnMeasurement = false;
        kS = 0.0;
        kV = 0.0;
        kA = 0.0;
        kG = 0.0;
        kCos = 0.0;
        angleOffset = 0.0;
        ffPositionMode = "GRAVITY_HOLD";
        bangBangThreshold = 0.0;
        bangBangDecelThreshold = 0.0;
        bangBangHysteresis = 0.0;
        bangBangHighOutput = 0.0;
        bangBangLowOutput = 0.0;
        coastOutput = 0.0;
        forwardSlewRatePerSec = 0.0;
        inversionSlewRatePerSec = 0.0;
        measurementFilterAlpha = 0.0;
        batteryFilterAlpha = 0.0;
        tolerance = 0.0;
        maxOutput = 1.0;
        useBatteryCompensation = (controllerType == ControllerType.ALPHA_HYBRID
                || controllerType == ControllerType.FEEDFORWARD)
                && mechanismType == MechanismType.SHOOTER;
        target = 0.0;

        if (controllerType == ControllerType.ALPHA_HYBRID) {
            applyAlphaHybridDefaultsForMechanism();
        }
        telemetryHistory.clear();
    }

    private void applyAlphaHybridDefaultsForMechanism() {
        if (controllerType != ControllerType.ALPHA_HYBRID) {
            return;
        }
        double thresh;
        double decel;
        double hyst = 0.0;
        switch (mechanismType) {
            case SHOOTER:
                thresh = 170.0;
                decel = 510.0;
                hyst = 10.0;
                break;
            case VELOCITY:
                thresh = 170.0;
                decel = 170.0;
                hyst = 10.0;
                break;
            case ELEVATOR:
                if (unit == MechanismUnit.MM) {
                    thresh = 150.0;
                } else if (unit == MechanismUnit.CM) {
                    thresh = 15.0;
                } else if (unit == MechanismUnit.ROTATIONS) {
                    thresh = 1.0;
                } else if (unit == MechanismUnit.TICKS) {
                    thresh = 500.0;
                } else {
                    thresh = 6.0;
                }
                decel = thresh;
                break;
            case ARM:
            case TURRET:
                if (unit == MechanismUnit.RADIANS) {
                    thresh = 0.45;
                } else if (unit == MechanismUnit.ROTATIONS) {
                    thresh = 0.07;
                } else {
                    thresh = 25.0;
                }
                decel = thresh;
                break;
            case GENERAL_POSITION:
            default:
                if (unit == MechanismUnit.RADIANS) {
                    thresh = 0.45;
                } else if (unit == MechanismUnit.ROTATIONS) {
                    thresh = 0.25;
                } else if (unit == MechanismUnit.TICKS) {
                    thresh = 250.0;
                } else {
                    thresh = 25.0;
                }
                decel = thresh;
                break;
        }
        bangBangThreshold = thresh;
        bangBangDecelThreshold = decel;
        bangBangHysteresis = hyst;
        bangBangHighOutput = 1.0;
        bangBangLowOutput = -1.0;
        forwardSlewRatePerSec = 15.0;
        inversionSlewRatePerSec = 15.0;
        useBatteryCompensation = (mechanismType == MechanismType.SHOOTER);
    }

    private void clearLimitState() {
        hasZero = false;
        zeroOffsetRawUnits = 0.0;
        hasLimit1 = false;
        limit1 = 0.0;
        hasLimit2 = false;
        limit2 = 0.0;
        activeLimitStop = "NONE";
    }

    private boolean isLimitsReady() {
        return !mechanismType.isPositionMechanism()
                || (hasZero && hasLimit1 && hasLimit2 && Math.abs(limit2 - limit1) > 1e-6);
    }

    private double getMinLimit() {
        return Math.min(limit1, limit2);
    }

    private double getMaxLimit() {
        return Math.max(limit1, limit2);
    }

    private double clampTargetToLimits(double raw) {
        if (!isLimitsReady() || !mechanismType.isPositionMechanism()) {
            return raw;
        }
        return DriveMath.clamp(raw, getMinLimit(), getMaxLimit());
    }

    private AlphaHybridConfig.ControlMode resolveControlMode() {
        if (mechanismType.isPositionMechanism()) {
            return AlphaHybridConfig.ControlMode.POSITION;
        }
        if (mechanismType == MechanismType.SHOOTER) {
            return AlphaHybridConfig.ControlMode.UNIDIRECTIONAL_VELOCITY;
        }
        return AlphaHybridConfig.ControlMode.BIDIRECTIONAL_VELOCITY;
    }

    private double effectiveTravelPerRev() {
        return useSpoolDiameter ? (Math.PI * spoolDiameter) : travelPerRev;
    }

    private double effectiveExternalCpr() {
        if (CotsHardwareCatalog.CUSTOM_QUAD_ENCODER_ID.equals(externalEncoderModelId)) {
            return externalCustomCpr;
        }
        ExternalEncoderSpec spec = CotsHardwareCatalog.getExternalEncoderById(externalEncoderModelId);
        return spec != null && spec.cpr > 0.0 ? spec.cpr : externalCustomCpr;
    }

    private double firstDcMotorCpr() {
        for (ActuatorSlot slot : actuators) {
            if (slot.actuatorKind == ActuatorKind.DC_MOTOR) {
                return slot.effectiveCpr();
            }
        }
        return 28.0;
    }

    private double firstDcMotorRatio() {
        for (ActuatorSlot slot : actuators) {
            if (slot.actuatorKind == ActuatorKind.DC_MOTOR) {
                return slot.motorToMechanismRatio;
            }
        }
        return 1.0;
    }

    private double unitToMechRevScale() {
        switch (unit) {
            case DEGREES:
                return 360.0;
            case RADIANS:
                return 2.0 * Math.PI;
            case INCHES:
            case MM:
            case CM:
                return effectiveTravelPerRev();
            case TICKS:
                return encoderKind == EncoderKind.EXTERNAL_QUAD
                        ? (effectiveExternalCpr() * externalEncoderRatio)
                        : (firstDcMotorCpr() * firstDcMotorRatio());
            case ROTATIONS:
            case RPM:
            default:
                return 1.0;
        }
    }

    private double mechRevsToUnits(double mechRevs) {
        return mechRevs * unitToMechRevScale();
    }

    private double angleOffsetToRadians() {
        return unit.isAngular() ? (angleOffset * unit.toRadiansScale()) : angleOffset;
    }

    private JsonObject buildGainsJson() {
        JsonObject g = new JsonObject();
        g.addProperty("kP", kP);
        g.addProperty("kI", kI);
        g.addProperty("kD", kD);
        g.addProperty("iZone", iZone);
        g.addProperty("maxIntegralOutput", maxIntegralOutput);
        g.addProperty("derivativeFilterAlpha", derivativeFilterAlpha);
        g.addProperty("derivativeOnMeasurement", derivativeOnMeasurement);
        g.addProperty("kS", kS);
        g.addProperty("kV", kV);
        g.addProperty("kA", kA);
        g.addProperty("kG", kG);
        g.addProperty("kCos", kCos);
        g.addProperty("angleOffset", angleOffset);
        g.addProperty("ffPositionMode", ffPositionMode);
        g.addProperty("bangBangThreshold", bangBangThreshold);
        g.addProperty("bangBangDecelThreshold", bangBangDecelThreshold);
        g.addProperty("bangBangHysteresis", bangBangHysteresis);
        g.addProperty("bangBangHighOutput", bangBangHighOutput);
        g.addProperty("bangBangLowOutput", bangBangLowOutput);
        g.addProperty("coastOutput", coastOutput);
        g.addProperty("forwardSlewRatePerSec", forwardSlewRatePerSec);
        g.addProperty("inversionSlewRatePerSec", inversionSlewRatePerSec);
        g.addProperty("measurementFilterAlpha", measurementFilterAlpha);
        g.addProperty("batteryFilterAlpha", batteryFilterAlpha);
        g.addProperty("tolerance", tolerance);
        g.addProperty("maxOutput", maxOutput);
        g.addProperty("useBatteryCompensation", useBatteryCompensation);
        g.addProperty("target", target);
        return g;
    }

    private static void requireHardwareReady(TunerContext context) {
        if (context == null || !context.isHardwareReady()) {
            throw new IllegalStateException(
                    "AlphaTune OpMode is not running. Start the OpMode from the web UI or Driver Station first.");
        }
    }

    private static void safeStopMotor(DcMotorEx motor) {
        if (motor == null) {
            return;
        }
        try {
            motor.setPower(0.0);
        } catch (RuntimeException ignored) {
            // Keep stopping remaining actuators.
        }
    }

    private static void safeStopServo(CRServo servo) {
        if (servo == null) {
            return;
        }
        try {
            servo.setPower(0.0);
        } catch (RuntimeException ignored) {
            // Keep stopping remaining actuators.
        }
    }

    private static DcMotorSimple.Direction parseDirection(String raw) {
        return DcMotorSimple.Direction.valueOf(raw.trim().toUpperCase(Locale.US));
    }

    private static String getString(JsonObject obj, String key, String fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        return obj.get(key).getAsString();
    }

    private static String requireString(JsonObject obj, String key) {
        String val = getString(obj, key, null);
        if (val == null || val.trim().isEmpty()) {
            throw new IllegalArgumentException(key + " must not be null or blank");
        }
        return val.trim();
    }

    private static double getDouble(JsonObject obj, String key, double fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        JsonElement el = obj.get(key);
        return el.getAsDouble();
    }

    private static int getInt(JsonObject obj, String key, int fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        return obj.get(key).getAsInt();
    }

    private static long getLong(JsonObject obj, String key, long fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        return obj.get(key).getAsLong();
    }

    private static boolean getBool(JsonObject obj, String key, boolean fallback) {
        if (obj == null || !obj.has(key) || obj.get(key).isJsonNull()) {
            return fallback;
        }
        return obj.get(key).getAsBoolean();
    }

    private static double sanitizeFinite(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }

    private static long clampLong(long value, long min, long max) {
        return Math.max(min, Math.min(max, value));
    }

    private static double round4(double v) {
        if (!Double.isFinite(v)) {
            return 0.0;
        }
        return Math.round(v * 10000.0) / 10000.0;
    }

    private static String fmt(double v) {
        if (!Double.isFinite(v)) {
            return "0.0";
        }
        if (v == (long) v) {
            return String.format(Locale.US, "%.1f", v);
        }
        String s = String.format(Locale.US, "%.6f", v);
        while (s.endsWith("0") && !s.endsWith(".0")) {
            s = s.substring(0, s.length() - 1);
        }
        return s;
    }

    private static String escapeJava(String s) {
        if (s == null) {
            return "";
        }
        return s.replace("\\", "\\\\").replace("\"", "\\\"");
    }

    private static JsonArray toJsonStringArray(List<String> list) {
        JsonArray arr = new JsonArray();
        for (String s : list) {
            arr.add(s);
        }
        return arr;
    }
}
