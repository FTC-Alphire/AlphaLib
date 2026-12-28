package com.alphire.alphalib.drive.config;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class DriveConfigTest {

    @Test
    public void mecanumConfigSupportsLambdaDsl() {
        MecanumConfig config = new MecanumConfig(c -> {
            c.frontLeftName.set("frontLeft");
            c.frontRightName.set("frontRight");
            c.backLeftName.set("backLeft");
            c.backRightName.set("backRight");
            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        });

        config.validate();
        assertEquals(4, config.getMotorCount());
        assertEquals("frontLeft", config.frontLeftName.get());
        assertTrue(config.frontLeftName.isSet());
        assertFalse(config.maxSpeed.isSet());
    }

    @Test(expected = IllegalArgumentException.class)
    public void mecanumConfigRejectsBlankMotorName() {
        MecanumConfig config = new MecanumConfig(c -> c.frontLeftName.set("   "));
        config.validate();
    }

    @Test(expected = IllegalArgumentException.class)
    public void mecanumConfigRejectsOutOfRangeMaxSpeed() {
        MecanumConfig config = new MecanumConfig(c -> c.maxSpeed.set(1.5));
        config.validate();
    }

    @Test(expected = IllegalArgumentException.class)
    public void mecanumConfigRejectsNonPositiveStrafeMultiplier() {
        MecanumConfig config = new MecanumConfig(c -> c.strafeMultiplier.set(0.0));
        config.validate();
    }

    @Test
    public void hDriveConfigSupportsThreeAndFourMotors() {
        HDriveConfig threeMotor = new HDriveConfig();
        threeMotor.validate();
        assertFalse(threeMotor.hasSecondStrafeMotor());
        assertEquals(3, threeMotor.getMotorCount());

        HDriveConfig fourMotor = new HDriveConfig(c -> c.secondStrafeName.set("strafe2"));
        fourMotor.validate();
        assertTrue(fourMotor.hasSecondStrafeMotor());
        assertEquals(4, fourMotor.getMotorCount());
    }

    @Test(expected = IllegalArgumentException.class)
    public void hDriveConfigRejectsBlankSecondStrafeName() {
        HDriveConfig config = new HDriveConfig(c -> c.secondStrafeName.set(" "));
        config.validate();
    }

    @Test
    public void tankConfigSupportsTwoAndFourMotors() {
        TankConfig twoMotor = new TankConfig();
        twoMotor.validate();
        assertFalse(twoMotor.isFourMotor());
        assertEquals(2, twoMotor.getMotorCount());

        TankConfig fourMotor = new TankConfig(c -> {
            c.backLeftName.set("backLeft");
            c.backRightName.set("backRight");
        });
        fourMotor.validate();
        assertTrue(fourMotor.isFourMotor());
        assertEquals(4, fourMotor.getMotorCount());
    }

    @Test(expected = IllegalArgumentException.class)
    public void tankConfigRejectsAsymmetricBackMotorsLeftOnly() {
        TankConfig config = new TankConfig(c -> c.backLeftName.set("backLeft"));
        config.validate();
    }

    @Test(expected = IllegalArgumentException.class)
    public void tankConfigRejectsAsymmetricBackMotorsRightOnly() {
        TankConfig config = new TankConfig(c -> c.backRightName.set("backRight"));
        config.validate();
    }
}
