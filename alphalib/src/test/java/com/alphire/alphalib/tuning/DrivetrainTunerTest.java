package com.alphire.alphalib.tuning;

import com.alphire.alphalib.drive.FakeDcMotorEx;
import com.alphire.alphalib.tuning.drivetrain.HDriveTuner;
import com.alphire.alphalib.tuning.drivetrain.MecanumTuner;
import com.alphire.alphalib.tuning.drivetrain.TankTuner;
import com.alphire.alphalib.tuning.procedure.TunerContext;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.junit.Test;

import java.util.HashMap;
import java.util.Map;
import java.util.SortedSet;
import java.util.TreeSet;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class DrivetrainTunerTest {

    private static final double EPS = 1e-9;

    @Test
    public void mecanumTunerConfigureSpinWatchdogAndCodeExport() {
        AtomicLong clock = new AtomicLong(1_000_000L);
        TunerContext context = new TunerContext(clock::get);

        FakeDcMotorEx fl = new FakeDcMotorEx();
        FakeDcMotorEx fr = new FakeDcMotorEx();
        FakeDcMotorEx bl = new FakeDcMotorEx();
        FakeDcMotorEx br = new FakeDcMotorEx();
        Map<String, DcMotorEx> devices = new HashMap<>();
        devices.put("mFL", fl.motor());
        devices.put("mFR", fr.motor());
        devices.put("mBL", bl.motor());
        devices.put("mBR", br.motor());
        context.attachHardware(createHardwareMap(devices), true);

        MecanumTuner tuner = new MecanumTuner();
        JsonObject cfgPayload = new JsonObject();
        cfgPayload.addProperty("frontLeftName", "mFL");
        cfgPayload.addProperty("frontRightName", "mFR");
        cfgPayload.addProperty("backLeftName", "mBL");
        cfgPayload.addProperty("backRightName", "mBR");
        cfgPayload.addProperty("maxSpeed", 0.8);
        cfgPayload.addProperty("strafeMultiplier", 1.1);
        tuner.handleAction("configure", cfgPayload, context);

        // Spin motor with power clamped to MAX_SINGLE_MOTOR_TEST_POWER (0.6)
        fl.currentPosition = 100;
        JsonObject spin = new JsonObject();
        spin.addProperty("slot", "frontLeft");
        spin.addProperty("power", 0.95);
        spin.addProperty("durationMs", 500);
        tuner.handleAction("spinMotor", spin, context);
        assertEquals(0.6, fl.power, EPS);
        assertEquals(DcMotorSimple.Direction.REVERSE, fl.direction);

        // Advance encoder ticks and trigger safety watchdog via loop()
        fl.currentPosition = 240;
        clock.addAndGet(501_000_000L);
        tuner.loop(context);
        assertEquals(0.0, fl.power, EPS);

        JsonObject afterWatchdog = tuner.getState(context);
        assertEquals("idle", afterWatchdog.getAsJsonObject("activeTest").get("mode").getAsString());
        JsonArray slots = afterWatchdog.getAsJsonArray("slots");
        assertEquals(140, slots.get(0).getAsJsonObject().get("tickDelta").getAsInt());

        // Toggle direction
        JsonObject flip = new JsonObject();
        flip.addProperty("slot", "frontLeft");
        tuner.handleAction("toggleDirection", flip, context);
        assertEquals(DcMotorSimple.Direction.FORWARD, tuner.getConfig().frontLeftDirection.get());

        // Test drive strafe left (+vy) scaled by maxSpeed 0.8 and strafeMultiplier 1.1
        JsonObject drive = new JsonObject();
        drive.addProperty("vx", 0.0);
        drive.addProperty("vy", 1.0);
        drive.addProperty("omega", 0.0);
        drive.addProperty("durationMs", 400);
        tuner.handleAction("testDrive", drive, context);
        assertEquals(-0.8, fl.power, EPS);
        assertEquals(0.8, fr.power, EPS);
        assertEquals(0.8, bl.power, EPS);
        assertEquals(-0.8, br.power, EPS);

        tuner.stop(context);
        assertEquals(0.0, fr.power, EPS);

        String code = tuner.generateJavaCode();
        assertTrue(code.contains("new MecanumConfig(c -> {"));
        assertTrue(code.contains("c.frontLeftName.set(\"mFL\");"));
        assertTrue(code.contains("c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);"));
        assertTrue(code.contains("c.maxSpeed.set(0.8);"));
        assertTrue(code.contains("c.strafeMultiplier.set(1.1);"));
    }

    @Test(expected = IllegalStateException.class)
    public void mecanumSpinRejectsWhenHardwareNotReady() {
        TunerContext context = new TunerContext();
        MecanumTuner tuner = new MecanumTuner();
        JsonObject spin = new JsonObject();
        spin.addProperty("slot", "frontLeft");
        tuner.handleAction("spinMotor", spin, context);
    }

    @Test
    public void hDriveTunerSupportsThreeAndFourMotors() {
        TunerContext context = new TunerContext();
        FakeDcMotorEx l = new FakeDcMotorEx();
        FakeDcMotorEx r = new FakeDcMotorEx();
        FakeDcMotorEx s1 = new FakeDcMotorEx();
        FakeDcMotorEx s2 = new FakeDcMotorEx();
        Map<String, DcMotorEx> devices = new HashMap<>();
        devices.put("left", l.motor());
        devices.put("right", r.motor());
        devices.put("strafe", s1.motor());
        devices.put("strafe2", s2.motor());
        context.attachHardware(createHardwareMap(devices), true);

        HDriveTuner tuner = new HDriveTuner();
        String code3 = tuner.generateJavaCode();
        assertTrue(code3.contains("new HDriveConfig(c -> {"));
        assertFalse(code3.contains("secondStrafeName"));

        JsonObject cfg4 = new JsonObject();
        cfg4.addProperty("motorCount", 4);
        cfg4.addProperty("secondStrafeName", "strafe2");
        tuner.handleAction("configure", cfg4, context);

        JsonObject drive = new JsonObject();
        drive.addProperty("vx", 0.4);
        drive.addProperty("vy", 0.5);
        drive.addProperty("omega", 0.1);
        tuner.handleAction("testDrive", drive, context);
        assertEquals(0.3, l.power, EPS);
        assertEquals(0.5, r.power, EPS);
        assertEquals(0.5, s1.power, EPS);
        assertEquals(0.5, s2.power, EPS);

        String code4 = tuner.generateJavaCode();
        assertTrue(code4.contains("c.secondStrafeName.set(\"strafe2\");"));
        assertTrue(code4.contains("c.secondStrafeDirection.set(DcMotorSimple.Direction.FORWARD);"));
        tuner.stop(context);
    }

    @Test
    public void tankTunerSupportsTwoAndFourMotorsAndDirectTankDrive() {
        TunerContext context = new TunerContext();
        FakeDcMotorEx fl = new FakeDcMotorEx();
        FakeDcMotorEx fr = new FakeDcMotorEx();
        FakeDcMotorEx bl = new FakeDcMotorEx();
        FakeDcMotorEx br = new FakeDcMotorEx();
        Map<String, DcMotorEx> devices = new HashMap<>();
        devices.put("frontLeft", fl.motor());
        devices.put("frontRight", fr.motor());
        devices.put("backLeft", bl.motor());
        devices.put("backRight", br.motor());
        context.attachHardware(createHardwareMap(devices), true);

        TankTuner tuner = new TankTuner();
        String code2 = tuner.generateJavaCode();
        assertTrue(code2.contains("new TankConfig(c -> {"));
        assertFalse(code2.contains("backLeftName"));

        JsonObject cfg4 = new JsonObject();
        cfg4.addProperty("motorCount", 4);
        cfg4.addProperty("backLeftName", "backLeft");
        cfg4.addProperty("backRightName", "backRight");
        cfg4.addProperty("zeroPowerBehavior", DcMotor.ZeroPowerBehavior.FLOAT.name());
        tuner.handleAction("configure", cfg4, context);

        JsonObject driveTank = new JsonObject();
        driveTank.addProperty("driveMode", "tank");
        driveTank.addProperty("left", 0.5);
        driveTank.addProperty("right", -0.5);
        tuner.handleAction("testDrive", driveTank, context);
        assertEquals(0.5, fl.power, EPS);
        assertEquals(-0.5, fr.power, EPS);
        assertEquals(0.5, bl.power, EPS);
        assertEquals(-0.5, br.power, EPS);

        String code4 = tuner.generateJavaCode();
        assertTrue(code4.contains("c.backLeftName.set(\"backLeft\");"));
        assertTrue(code4.contains("c.backRightName.set(\"backRight\");"));
        assertTrue(code4.contains("c.zeroPowerBehavior.set(DcMotor.ZeroPowerBehavior.FLOAT);"));
        tuner.stop(context);
    }

    @Test
    public void spinMotorSupportsRawDirectionAndKeepAliveWatchdogExtension() {
        AtomicLong clock = new AtomicLong(1_000_000L);
        TunerContext context = new TunerContext(clock::get);

        FakeDcMotorEx fl = new FakeDcMotorEx();
        FakeDcMotorEx fr = new FakeDcMotorEx();
        FakeDcMotorEx bl = new FakeDcMotorEx();
        FakeDcMotorEx br = new FakeDcMotorEx();
        Map<String, DcMotorEx> devices = new HashMap<>();
        devices.put("frontLeft", fl.motor());
        devices.put("frontRight", fr.motor());
        devices.put("backLeft", bl.motor());
        devices.put("backRight", br.motor());
        context.attachHardware(createHardwareMap(devices), true);

        MecanumTuner tuner = new MecanumTuner();
        // Default frontLeft direction is REVERSE; rawDirection=true must command FORWARD physically
        JsonObject spin = new JsonObject();
        spin.addProperty("slot", "frontLeft");
        spin.addProperty("power", 0.3);
        spin.addProperty("durationMs", 600);
        spin.addProperty("rawDirection", true);
        JsonObject spinningState = tuner.handleAction("spinMotor", spin, context);
        assertEquals(DcMotorSimple.Direction.FORWARD, fl.direction);
        assertEquals(0.3, fl.power, EPS);
        assertTrue(spinningState.getAsJsonObject("activeTest").get("rawDirection").getAsBoolean());

        // Advance 400ms and send keepAlive for 1000ms -> should stay spinning past original 600ms mark
        clock.addAndGet(400_000_000L);
        JsonObject keepAlive = new JsonObject();
        keepAlive.addProperty("durationMs", 1000);
        tuner.handleAction("keepAlive", keepAlive, context);

        clock.addAndGet(400_000_000L); // 800ms elapsed total, 600ms left on keepAlive
        tuner.loop(context);
        assertEquals(0.3, fl.power, EPS);

        // Advance past keepAlive deadline -> watchdog stops motor safely
        clock.addAndGet(650_000_000L);
        tuner.loop(context);
        assertEquals(0.0, fl.power, EPS);
    }

    static HardwareMap createHardwareMap(Map<String, DcMotorEx> devices) {
        return new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> classOrInterface, String deviceName) {
                if (classOrInterface == DcMotorEx.class) {
                    DcMotorEx motor = devices.get(deviceName);
                    if (motor == null) {
                        throw new IllegalArgumentException("Device not found: " + deviceName);
                    }
                    return classOrInterface.cast(motor);
                }
                throw new UnsupportedOperationException("Unexpected class: " + classOrInterface);
            }

            @Override
            public SortedSet<String> getAllNames(Class<? extends HardwareDevice> classOrInterface) {
                SortedSet<String> names = new TreeSet<>();
                if (classOrInterface == DcMotorEx.class || classOrInterface == DcMotor.class) {
                    names.addAll(devices.keySet());
                }
                return names;
            }
        };
    }
}
