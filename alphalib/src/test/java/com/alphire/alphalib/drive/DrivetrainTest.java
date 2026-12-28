package com.alphire.alphalib.drive;

import com.alphire.alphalib.drive.config.HDriveConfig;
import com.alphire.alphalib.drive.config.MecanumConfig;
import com.alphire.alphalib.drive.config.TankConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.junit.Test;

import java.util.HashMap;
import java.util.Map;

import static org.junit.Assert.assertEquals;

public class DrivetrainTest {

    private static final double EPS = 1e-9;

    @Test
    public void mecanumDriveControlsFourMotorsAndFieldCentric() {
        FakeDcMotorEx fl = new FakeDcMotorEx();
        FakeDcMotorEx fr = new FakeDcMotorEx();
        FakeDcMotorEx bl = new FakeDcMotorEx();
        FakeDcMotorEx br = new FakeDcMotorEx();

        MecanumDrive drive = new MecanumDrive(fl.motor(), fr.motor(), bl.motor(), br.motor());
        assertEquals(4, drive.getMotorCount());

        drive.setMaxSpeed(0.8);
        drive.drive(0.0, 1.0, 0.0);
        assertEquals(-0.8, fl.power, EPS);
        assertEquals(0.8, fr.power, EPS);
        assertEquals(0.8, bl.power, EPS);
        assertEquals(-0.8, br.power, EPS);

        // Heading +90 deg CCW: field forward becomes robot right (vy = -1)
        drive.setMaxSpeed(1.0);
        drive.driveFieldCentric(1.0, 0.0, 0.0, Math.PI / 2.0);
        assertEquals(1.0, fl.power, EPS);
        assertEquals(-1.0, fr.power, EPS);
        assertEquals(-1.0, bl.power, EPS);
        assertEquals(1.0, br.power, EPS);

        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        drive.setDirections(
                DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.FORWARD
        );
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, fl.zeroPowerBehavior);
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, br.mode);
        assertEquals(DcMotorSimple.Direction.REVERSE, bl.direction);
        assertEquals(DcMotorSimple.Direction.FORWARD, fr.direction);

        drive.stop();
        assertEquals(0.0, fl.power, EPS);
        assertEquals(0.0, fr.power, EPS);
        assertEquals(0.0, bl.power, EPS);
        assertEquals(0.0, br.power, EPS);
    }

    @Test
    public void mecanumDriveFromHardwareMapAndConfig() {
        FakeDcMotorEx fl = new FakeDcMotorEx();
        FakeDcMotorEx fr = new FakeDcMotorEx();
        FakeDcMotorEx bl = new FakeDcMotorEx();
        FakeDcMotorEx br = new FakeDcMotorEx();

        Map<String, DcMotorEx> devices = new HashMap<>();
        devices.put("fl", fl.motor());
        devices.put("fr", fr.motor());
        devices.put("bl", bl.motor());
        devices.put("br", br.motor());
        HardwareMap hw = createHardwareMap(devices);

        MecanumConfig config = new MecanumConfig(c -> {
            c.frontLeftName.set("fl");
            c.frontRightName.set("fr");
            c.backLeftName.set("bl");
            c.backRightName.set("br");
            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.zeroPowerBehavior.set(DcMotor.ZeroPowerBehavior.FLOAT);
            c.runMode.set(DcMotor.RunMode.RUN_USING_ENCODER);
            c.maxSpeed.set(0.75);
            c.strafeMultiplier.set(1.2);
        });

        MecanumDrive drive = new MecanumDrive(hw, config);
        assertEquals(DcMotorSimple.Direction.REVERSE, fl.direction);
        assertEquals(DcMotorSimple.Direction.FORWARD, fr.direction);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, bl.zeroPowerBehavior);
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, br.mode);
        assertEquals(0.75, drive.getMaxSpeed(), EPS);
        assertEquals(1.2, drive.getStrafeMultiplier(), EPS);
    }

    @Test
    public void hDriveThreeAndFourMotors() {
        FakeDcMotorEx left = new FakeDcMotorEx();
        FakeDcMotorEx right = new FakeDcMotorEx();
        FakeDcMotorEx strafe = new FakeDcMotorEx();
        FakeDcMotorEx secondStrafe = new FakeDcMotorEx();

        HDrive drive3 = new HDrive(left.motor(), right.motor(), strafe.motor());
        assertEquals(3, drive3.getMotorCount());
        drive3.drive(0.5, 0.4, 0.2);
        assertEquals(0.3, left.power, EPS);
        assertEquals(0.7, right.power, EPS);
        assertEquals(0.4, strafe.power, EPS);

        drive3.setDirections(
                DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.REVERSE
        );
        assertEquals(DcMotorSimple.Direction.REVERSE, strafe.direction);

        drive3.stop();
        assertEquals(0.0, left.power, EPS);
        assertEquals(0.0, right.power, EPS);
        assertEquals(0.0, strafe.power, EPS);

        HDrive drive4 = new HDrive(left.motor(), right.motor(), strafe.motor(), secondStrafe.motor());
        assertEquals(4, drive4.getMotorCount());
        drive4.driveFieldCentric(1.0, 0.0, 0.0, Math.PI / 2.0);
        assertEquals(0.0, left.power, EPS);
        assertEquals(0.0, right.power, EPS);
        assertEquals(-1.0, strafe.power, EPS);
        assertEquals(-1.0, secondStrafe.power, EPS);

        drive4.setDirections(
                DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.REVERSE
        );
        assertEquals(DcMotorSimple.Direction.FORWARD, strafe.direction);
        assertEquals(DcMotorSimple.Direction.REVERSE, secondStrafe.direction);

        drive4.stop();
        assertEquals(0.0, secondStrafe.power, EPS);
    }

    @Test(expected = IllegalStateException.class)
    public void hDriveThreeMotorRejectsFourArgSetDirections() {
        HDrive drive3 = new HDrive(
                new FakeDcMotorEx().motor(),
                new FakeDcMotorEx().motor(),
                new FakeDcMotorEx().motor()
        );
        drive3.setDirections(
                DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.REVERSE
        );
    }

    @Test
    public void hDriveFromHardwareMapAndConfig() {
        FakeDcMotorEx left = new FakeDcMotorEx();
        FakeDcMotorEx right = new FakeDcMotorEx();
        FakeDcMotorEx strafe1 = new FakeDcMotorEx();
        FakeDcMotorEx strafe2 = new FakeDcMotorEx();

        Map<String, DcMotorEx> devices = new HashMap<>();
        devices.put("l", left.motor());
        devices.put("r", right.motor());
        devices.put("s1", strafe1.motor());
        devices.put("s2", strafe2.motor());
        HardwareMap hw = createHardwareMap(devices);

        HDriveConfig config = new HDriveConfig(c -> {
            c.leftName.set("l");
            c.rightName.set("r");
            c.strafeName.set("s1");
            c.secondStrafeName.set("s2");
            c.secondStrafeDirection.set(DcMotorSimple.Direction.REVERSE);
        });

        HDrive drive = new HDrive(hw, config);
        assertEquals(4, drive.getMotorCount());
        assertEquals(DcMotorSimple.Direction.FORWARD, strafe1.direction);
        assertEquals(DcMotorSimple.Direction.REVERSE, strafe2.direction);
    }

    @Test
    public void tankDriveTwoAndFourMotors() {
        FakeDcMotorEx fl = new FakeDcMotorEx();
        FakeDcMotorEx fr = new FakeDcMotorEx();
        FakeDcMotorEx bl = new FakeDcMotorEx();
        FakeDcMotorEx br = new FakeDcMotorEx();

        TankDrive drive2 = new TankDrive(fl.motor(), fr.motor());
        assertEquals(2, drive2.getMotorCount());
        // vy is ignored on tank drive
        drive2.drive(0.6, 0.9, 0.2);
        assertEquals(0.4, fl.power, EPS);
        assertEquals(0.8, fr.power, EPS);

        drive2.tankDrive(-0.5, 0.5);
        assertEquals(-0.5, fl.power, EPS);
        assertEquals(0.5, fr.power, EPS);

        drive2.stop();
        assertEquals(0.0, fl.power, EPS);
        assertEquals(0.0, fr.power, EPS);

        TankDrive drive4 = new TankDrive(fl.motor(), fr.motor(), bl.motor(), br.motor());
        assertEquals(4, drive4.getMotorCount());
        drive4.arcadeDrive(0.5, -0.2);
        assertEquals(0.7, fl.power, EPS);
        assertEquals(0.3, fr.power, EPS);
        assertEquals(0.7, bl.power, EPS);
        assertEquals(0.3, br.power, EPS);

        drive4.setDirections(DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD);
        assertEquals(DcMotorSimple.Direction.REVERSE, bl.direction);
        assertEquals(DcMotorSimple.Direction.FORWARD, br.direction);

        drive4.stop();
        assertEquals(0.0, bl.power, EPS);
        assertEquals(0.0, br.power, EPS);
    }

    @Test(expected = IllegalStateException.class)
    public void tankDriveTwoMotorRejectsFourArgSetDirections() {
        TankDrive drive2 = new TankDrive(
                new FakeDcMotorEx().motor(),
                new FakeDcMotorEx().motor()
        );
        drive2.setDirections(
                DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.FORWARD
        );
    }

    @Test
    public void tankDriveFromHardwareMapAndConfig() {
        FakeDcMotorEx fl = new FakeDcMotorEx();
        FakeDcMotorEx fr = new FakeDcMotorEx();

        Map<String, DcMotorEx> devices = new HashMap<>();
        devices.put("leftMotor", fl.motor());
        devices.put("rightMotor", fr.motor());
        HardwareMap hw = createHardwareMap(devices);

        TankConfig config = new TankConfig(c -> {
            c.frontLeftName.set("leftMotor");
            c.frontRightName.set("rightMotor");
            c.maxSpeed.set(0.6);
        });

        TankDrive drive = new TankDrive(hw, config);
        assertEquals(2, drive.getMotorCount());
        assertEquals(0.6, drive.getMaxSpeed(), EPS);
    }

    @Test(expected = IllegalArgumentException.class)
    public void mecanumRejectsNonPositiveStrafeMultiplier() {
        MecanumDrive drive = new MecanumDrive(
                new FakeDcMotorEx().motor(),
                new FakeDcMotorEx().motor(),
                new FakeDcMotorEx().motor(),
                new FakeDcMotorEx().motor()
        );
        drive.setStrafeMultiplier(0.0);
    }

    private static HardwareMap createHardwareMap(Map<String, DcMotorEx> devices) {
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
        };
    }
}
