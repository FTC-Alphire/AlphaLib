package com.alphire.alphalib.tuning;

import com.alphire.alphalib.drive.FakeDcMotorEx;
import com.alphire.alphalib.tuning.controller.ControllerTuner;
import com.alphire.alphalib.tuning.controller.ControllerType;
import com.alphire.alphalib.tuning.controller.CotsHardwareCatalog;
import com.alphire.alphalib.tuning.procedure.TunerContext;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;
import java.util.SortedSet;
import java.util.TreeSet;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

public class ControllerTunerTest {

    private static final double EPS = 1e-4;

    @Test
    public void cotsCatalogContainsMotorsServosAndEncoders() {
        assertNotNull(CotsHardwareCatalog.getMotorById("gobilda_19_2"));
        assertNotNull(CotsHardwareCatalog.getMotorById("rev_up_20"));
        assertNotNull(CotsHardwareCatalog.getMotorById("neverest_40"));
        assertNotNull(CotsHardwareCatalog.getMotorById("tetrix_tn_40"));
        assertNotNull(CotsHardwareCatalog.getMotorById("studica_mav_61"));
        assertNotNull(CotsHardwareCatalog.getMotorById("axon_max_cr"));
        assertNotNull(CotsHardwareCatalog.getExternalEncoderById("rev_through_bore_quad"));
        assertNotNull(CotsHardwareCatalog.getExternalEncoderById("rev_through_bore_analog"));
        assertTrue(CotsHardwareCatalog.getMotors().size() >= 40);
        assertTrue(CotsHardwareCatalog.getExternalEncoders().size() >= 12);
    }

    @Test
    public void initialDefaultsStartAtZeroExceptAlphaHybridThresholdAndSlew() {
        ControllerTuner pid = new ControllerTuner(ControllerType.PID);
        JsonObject pg = pid.getState(new TunerContext()).getAsJsonObject("gains");
        assertEquals(0.0, pg.get("kP").getAsDouble(), EPS);
        assertEquals(0.0, pg.get("kI").getAsDouble(), EPS);
        assertEquals(0.0, pg.get("kD").getAsDouble(), EPS);
        assertEquals(0.0, pg.get("target").getAsDouble(), EPS);

        ControllerTuner hybrid = new ControllerTuner(ControllerType.ALPHA_HYBRID);
        JsonObject hg = hybrid.getState(new TunerContext()).getAsJsonObject("gains");
        assertEquals(0.0, hg.get("kP").getAsDouble(), EPS);
        assertEquals(0.0, hg.get("kS").getAsDouble(), EPS);
        assertEquals(0.0, hg.get("kV").getAsDouble(), EPS);
        assertEquals(0.0, hg.get("target").getAsDouble(), EPS);
        assertTrue(hg.get("bangBangThreshold").getAsDouble() > 0.0);
        assertTrue(hg.get("forwardSlewRatePerSec").getAsDouble() > 0.0);
        assertTrue(hg.get("inversionSlewRatePerSec").getAsDouble() > 0.0);

        ControllerTuner ff = new ControllerTuner(ControllerType.FEEDFORWARD);
        JsonObject fg = ff.getState(new TunerContext()).getAsJsonObject("gains");
        assertEquals(0.0, fg.get("kS").getAsDouble(), EPS);
        assertEquals(0.0, fg.get("kV").getAsDouble(), EPS);

        ControllerTuner bb = new ControllerTuner(ControllerType.BANG_BANG);
        JsonObject bg = bb.getState(new TunerContext()).getAsJsonObject("gains");
        assertEquals(0.0, bg.get("bangBangHighOutput").getAsDouble(), EPS);
        assertEquals(0.0, bg.get("bangBangLowOutput").getAsDouble(), EPS);
        assertEquals(0.0, bg.get("tolerance").getAsDouble(), EPS);
    }

    @Test(expected = IllegalArgumentException.class)
    public void crServoOnlyRejectsInternalEncoder() {
        ControllerTuner tuner = new ControllerTuner(ControllerType.PID);
        JsonObject cfg = new JsonObject();
        JsonArray acts = new JsonArray();
        JsonObject s = new JsonObject();
        s.addProperty("actuatorKind", "CR_SERVO");
        s.addProperty("name", "servo1");
        s.addProperty("modelId", "axon_max_cr");
        acts.add(s);
        cfg.add("actuators", acts);
        cfg.addProperty("encoderKind", "MOTOR_INTERNAL");
        tuner.handleAction("configure", cfg, new TunerContext());
    }

    @Test
    public void positionCalibrationAndHardLimitSafetyGuard() {
        AtomicLong clock = new AtomicLong(1_000_000_000L);
        TunerContext context = new TunerContext(clock::get);

        FakeDcMotorEx elev = new FakeDcMotorEx();
        Map<String, DcMotorEx> motors = new HashMap<>();
        motors.put("elevatorMotor", elev.motor());
        context.attachHardware(createMap(motors, new HashMap<>(), new HashMap<>()), true);

        ControllerTuner tuner = new ControllerTuner(ControllerType.PID);
        // Default PID mechanism is ELEVATOR (position) -> startTuning must be blocked until limits set
        boolean blocked = false;
        try {
            tuner.handleAction("startTuning", new JsonObject(), context);
        } catch (IllegalStateException expected) {
            blocked = true;
        }
        assertTrue("Expected startTuning to require zero + limits", blocked);

        // Configure 1 motor (gobilda_19_2, 537.7 CPR, ratio 1.0, ROTATIONS)
        JsonObject cfg = new JsonObject();
        cfg.addProperty("mechanismType", "ELEVATOR");
        cfg.addProperty("unit", "ROTATIONS");
        JsonArray acts = new JsonArray();
        JsonObject a0 = new JsonObject();
        a0.addProperty("name", "elevatorMotor");
        a0.addProperty("modelId", "gobilda_19_2");
        a0.addProperty("direction", "FORWARD");
        a0.addProperty("motorToMechanismRatio", 1.0);
        acts.add(a0);
        cfg.add("actuators", acts);
        tuner.handleAction("configure", cfg, context);

        // Calibrate zero at 100 ticks, limit1 at +2.0 rev, limit2 at 0.0 rev (reverse order -> auto-ordered [0, 2])
        elev.currentPosition = 100;
        tuner.handleAction("setZero", new JsonObject(), context);
        elev.currentPosition = 100 + (int) Math.round(2.0 * 537.7);
        tuner.handleAction("setLimit1", new JsonObject(), context);
        elev.currentPosition = 100;
        JsonObject state = tuner.handleAction("setLimit2", new JsonObject(), context);

        JsonObject cal = state.getAsJsonObject("calibration");
        assertTrue(cal.get("limitsReady").getAsBoolean());
        assertEquals(0.0, cal.get("minLimit").getAsDouble(), 0.01);
        assertEquals(2.0, cal.get("maxLimit").getAsDouble(), 0.01);

        // Set kP = 1.0 and try to drive past MAX limit (commanded target clamped to 2.0)
        JsonObject gains = new JsonObject();
        gains.addProperty("kP", 1.0);
        gains.addProperty("target", 5.0);
        tuner.handleAction("updateGains", gains, context);
        assertEquals(2.0, tuner.getState(context).getAsJsonObject("live").get("target").getAsDouble(), 0.01);
        tuner.handleAction("startTuning", new JsonObject(), context);

        // At max limit (2.05 rev), clamped target (2.0) produces inward recovery power (< 0.0)
        elev.currentPosition = 100 + (int) Math.round(2.05 * 537.7);
        clock.addAndGet(30_000_000L);
        tuner.loop(context);
        assertTrue("Expected negative recovery power when past max limit, got " + elev.power, elev.power < 0.0);

        // Also test outward power blocking directly using Feedforward gravity push at MAX/MIN limits
        ControllerTuner ffTuner = new ControllerTuner(ControllerType.FEEDFORWARD);
        ffTuner.handleAction("configure", cfg, context);
        elev.currentPosition = 100;
        ffTuner.handleAction("setZero", new JsonObject(), context);
        elev.currentPosition = 100 + (int) Math.round(2.0 * 537.7);
        ffTuner.handleAction("setLimit1", new JsonObject(), context);
        elev.currentPosition = 100;
        ffTuner.handleAction("setLimit2", new JsonObject(), context);
        JsonObject ffGains = new JsonObject();
        ffGains.addProperty("kG", 0.5);
        ffTuner.handleAction("updateGains", ffGains, context);
        ffTuner.handleAction("startTuning", new JsonObject(), context);
        elev.currentPosition = 100 + (int) Math.round(2.05 * 537.7);
        clock.addAndGet(30_000_000L);
        ffTuner.loop(context);
        assertEquals(0.0, elev.power, EPS);
        assertEquals("MAX", ffTuner.getState(context).getAsJsonObject("live").get("limitStop").getAsString());
        ffTuner.stop(context);

        // Inward recovery (target = 0.0) while at 2.05 rev must be ALLOWED (negative power)
        elev.currentPosition = 100 + (int) Math.round(2.05 * 537.7);
        JsonObject tgt0 = new JsonObject();
        tgt0.addProperty("target", 0.0);
        tuner.handleAction("setTarget", tgt0, context);
        clock.addAndGet(30_000_000L);
        tuner.loop(context);
        assertTrue("Expected negative recovery power, got " + elev.power, elev.power < 0.0);

        // Export code contains calibrated limits and safety helper
        String java = tuner.generateJavaCode();
        assertTrue(java.contains("new PIDController("));
        assertTrue(java.contains("MIN_LIMIT"));
        assertTrue(java.contains("MAX_LIMIT"));
        assertTrue(java.contains("applySafetyLimits"));
        tuner.stop(context);
    }

    @Test
    public void analogEncoderSupportsCrServoAndMultiTurnUnwrap() {
        TunerContext context = new TunerContext();
        final double[] voltage = {3.0};
        final double[] servoPower = {0.0};
        final DcMotorSimple.Direction[] servoDir = {DcMotorSimple.Direction.FORWARD};

        CRServo servo = (CRServo) Proxy.newProxyInstance(
                CRServo.class.getClassLoader(),
                new Class<?>[]{CRServo.class},
                (obj, m, args) -> {
                    if ("setPower".equals(m.getName())) { servoPower[0] = (Double) args[0]; return null; }
                    if ("getPower".equals(m.getName())) return servoPower[0];
                    if ("setDirection".equals(m.getName())) { servoDir[0] = (DcMotorSimple.Direction) args[0]; return null; }
                    if ("getDirection".equals(m.getName())) return servoDir[0];
                    return null;
                });

        AnalogInput analog = new AnalogInput(null, 0) {
            @Override
            public double getVoltage() {
                return voltage[0];
            }

            @Override
            public double getMaxVoltage() {
                return 3.3;
            }
        };

        Map<String, CRServo> servos = new HashMap<>();
        servos.put("turretCrServo", servo);
        Map<String, AnalogInput> analogs = new HashMap<>();
        analogs.put("absTurret", analog);
        context.attachHardware(createMap(new HashMap<>(), servos, analogs), true);

        ControllerTuner tuner = new ControllerTuner(ControllerType.ALPHA_HYBRID);
        JsonObject cfg = new JsonObject();
        cfg.addProperty("mechanismType", "TURRET");
        cfg.addProperty("unit", "DEGREES");
        cfg.addProperty("encoderKind", "EXTERNAL_ANALOG");
        cfg.addProperty("externalEncoderName", "absTurret");
        cfg.addProperty("externalEncoderModelId", "rev_through_bore_analog");
        cfg.addProperty("externalEncoderRatio", 1.0);
        JsonArray acts = new JsonArray();
        JsonObject a0 = new JsonObject();
        a0.addProperty("actuatorKind", "CR_SERVO");
        a0.addProperty("name", "turretCrServo");
        a0.addProperty("modelId", "axon_max_cr");
        acts.add(a0);
        cfg.add("actuators", acts);
        tuner.handleAction("configure", cfg, context);

        // Zero at 3.0V, then wrap across 3.3V -> 0.3V (~+65.45 degrees)
        tuner.handleAction("setZero", new JsonObject(), context);
        voltage[0] = 0.3;
        JsonObject st = tuner.getState(context);
        double posDeg = st.getAsJsonObject("live").get("measuredPosition").getAsDouble();
        assertEquals(65.45, posDeg, 0.5);

        String java = tuner.generateJavaCode();
        assertTrue(java.contains("new AlphaHybrid(c -> {"));
        assertTrue(java.contains("ANALOG_ENCODER_NAME = \"absTurret\""));
        assertFalse(java.isEmpty());
    }

    @Test
    public void pidElevatorInchesClampsTargetAndRunsContinuously() {
        AtomicLong clock = new AtomicLong(1_000_000_000L);
        TunerContext context = new TunerContext(clock::get);

        FakeDcMotorEx elev = new FakeDcMotorEx();
        Map<String, DcMotorEx> motors = new HashMap<>();
        motors.put("elevatorMotor", elev.motor());
        context.attachHardware(createMap(motors, new HashMap<>(), new HashMap<>()), true);

        ControllerTuner tuner = new ControllerTuner(ControllerType.PID);
        JsonObject cfg = new JsonObject();
        cfg.addProperty("mechanismType", "ELEVATOR");
        cfg.addProperty("unit", "INCHES");
        cfg.addProperty("spoolDiameter", 1.5);
        cfg.addProperty("useSpoolDiameter", true);
        tuner.handleAction("configure", cfg, context);

        // Zero at 0 ticks, Limit 1 at +0.5 rev (~2.356 in), Limit 2 at +0.1 rev (~0.471 in)
        elev.currentPosition = 0;
        tuner.handleAction("setZero", new JsonObject(), context);
        elev.currentPosition = 269;
        tuner.handleAction("setLimit1", new JsonObject(), context);
        elev.currentPosition = 54;
        JsonObject limState = tuner.handleAction("setLimit2", new JsonObject(), context);

        // Since 0 is outside [minLimit, maxLimit], target must clamp to minLimit automatically
        double minLim = limState.getAsJsonObject("calibration").get("minLimit").getAsDouble();
        double maxLim = limState.getAsJsonObject("calibration").get("maxLimit").getAsDouble();
        assertEquals(minLim, limState.getAsJsonObject("gains").get("target").getAsDouble(), 0.01);
        assertEquals(minLim, limState.getAsJsonObject("live").get("target").getAsDouble(), 0.01);

        // Set kP = 0.2 and target = 1.5 in, start tuning and run 15 loops (300ms)
        JsonObject gains = new JsonObject();
        gains.addProperty("kP", 0.2);
        gains.addProperty("target", 1.5);
        tuner.handleAction("updateGains", gains, context);
        tuner.handleAction("startTuning", new JsonObject(), context);

        for (int i = 0; i < 15; i++) {
            clock.addAndGet(20_000_000L);
            tuner.loop(context);
            elev.currentPosition += (int) Math.round(elev.power * 20.0);
        }

        JsonObject after = tuner.getState(context);
        assertEquals("tuning", after.getAsJsonObject("live").get("activeMode").getAsString());
        assertTrue(after.getAsJsonArray("telemetryHistory").size() >= 10);
        assertTrue(maxLim > minLim);
        tuner.stop(context);
    }

    private static HardwareMap createMap(
            Map<String, DcMotorEx> motors,
            Map<String, CRServo> servos,
            Map<String, AnalogInput> analogs) {
        return new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> cls, String name) {
                if (cls == DcMotorEx.class || cls == DcMotor.class) {
                    return cls.cast(motors.get(name));
                }
                if (cls == CRServo.class) {
                    return cls.cast(servos.get(name));
                }
                if (cls == AnalogInput.class) {
                    return cls.cast(analogs.get(name));
                }
                throw new UnsupportedOperationException("Unexpected class: " + cls);
            }

            @Override
            public SortedSet<String> getAllNames(Class<? extends HardwareDevice> cls) {
                SortedSet<String> names = new TreeSet<>();
                if (cls == DcMotorEx.class || cls == DcMotor.class) names.addAll(motors.keySet());
                else if (cls == CRServo.class) names.addAll(servos.keySet());
                else if (cls == AnalogInput.class) names.addAll(analogs.keySet());
                return names;
            }
        };
    }
}
