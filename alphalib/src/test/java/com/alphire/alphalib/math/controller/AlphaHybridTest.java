package com.alphire.alphalib.math.controller;

import com.alphire.alphalib.math.filter.Filter;

import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class AlphaHybridTest {

    private static final double EPS = 1e-6;

    @Test(expected = IllegalArgumentException.class)
    public void configRejectsNegativeBangBangThreshold() {
        new AlphaHybridConfig(c -> c.bangBangThreshold.set(-1.0)).validate();
    }

    @Test(expected = IllegalArgumentException.class)
    public void configRejectsInvertedOutputRange() {
        new AlphaHybridConfig(c -> {
            c.minOutput.set(0.8);
            c.maxOutput.set(0.2);
        }).validate();
    }

    @Test(expected = IllegalArgumentException.class)
    public void configRejectsLowNominalBatteryVoltage() {
        new AlphaHybridConfig(c -> c.nominalBatteryVoltage.set(0.5)).validate();
    }

    @Test(expected = IllegalArgumentException.class)
    public void configRejectsInvalidContinuousInputBounds() {
        new AlphaHybridConfig(c -> {
            c.continuousInput.set(true);
            c.minInput.set(5.0);
            c.maxInput.set(5.0);
        }).validate();
    }

    @Test(expected = IllegalArgumentException.class)
    public void configRejectsOutOfRangeFilterAlpha() {
        new AlphaHybridConfig(c -> c.measurementFilterAlpha.set(1.2)).validate();
    }

    @Test
    public void flywheelTransitionsThroughSpinupInRangeCoastAndDecel() {
        AlphaHybrid shooter = AlphaHybrid.flywheel(0.60, 0.002, 0.001, 80.0, c -> {
            c.measurementFilterAlpha.set(0.0);
            c.batteryFilterAlpha.set(0.0);
            c.forwardSlewRatePerSec.set(0.0);
            c.inversionSlewRatePerSec.set(0.0);
            c.targetTolerance.set(10.0);
        });

        // High positive error -> BANG_BANG_POSITIVE (+1.0)
        assertEquals(1.0, shooter.calculate(0.0, 2000.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.BANG_BANG_POSITIVE, shooter.getCurrentPhase());
        assertTrue(shooter.isInBangBang());

        // Hysteresis hold: threshold=80, hyst=5 -> exit=75; error=78 stays in bang-bang
        assertEquals(1.0, shooter.calculate(1922.0, 2000.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.BANG_BANG_POSITIVE, shooter.getCurrentPhase());

        // In-range: error = 20 (<= 75) -> (kS + kV*target + kP*error) / 12.0
        double expected = (0.60 + 0.002 * 2000.0 + 0.001 * 20.0) / 12.0;
        assertEquals(expected, shooter.calculate(1980.0, 2000.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.IN_RANGE, shooter.getCurrentPhase());
        assertFalse(shooter.isInBangBang());

        // Battery sag from 12V to 10V increases normalized power proportionally
        double expectedSag = (0.60 + 0.002 * 2000.0 + 0.001 * 5.0) / 10.0;
        assertEquals(expectedSag, shooter.calculate(1995.0, 2000.0, 10.0, 0.02), EPS);
        assertTrue(shooter.isReachedTarget());

        // Moderate overshoot: error = -150 (between -240 and -80) -> COAST_OVERSHOOT (0.0)
        assertEquals(0.0, shooter.calculate(2150.0, 2000.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.COAST_OVERSHOOT, shooter.getCurrentPhase());

        // Large step-down: error = -300 (< -240) -> BANG_BANG_NEGATIVE (-1.0)
        assertEquals(-1.0, shooter.calculate(2300.0, 2000.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.BANG_BANG_NEGATIVE, shooter.getCurrentPhase());

        // Zero setpoint stops and resets controller immediately
        assertEquals(0.0, shooter.calculate(2000.0, 0.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.IDLE, shooter.getCurrentPhase());
        assertFalse(shooter.isReachedTarget());
    }

    @Test
    public void flywheelWithReverseBrakingDisabledCoastsOnLargeOvershoot() {
        AlphaHybrid shooter = AlphaHybrid.flywheel(0.60, 0.002, 0.001, 80.0, c -> {
            c.allowReverseBraking.set(false);
            c.measurementFilterAlpha.set(0.0);
            c.forwardSlewRatePerSec.set(0.0);
            c.inversionSlewRatePerSec.set(0.0);
        });

        assertEquals(0.0, shooter.calculate(5000.0, 2000.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.COAST_OVERSHOOT, shooter.getCurrentPhase());
    }

    @Test
    public void asymmetricInversionSlewRateLimitsReversal() {
        AlphaHybrid shooter = AlphaHybrid.flywheel(0.60, 0.002, 0.001, 80.0, c -> {
            c.measurementFilterAlpha.set(0.0);
            c.forwardSlewRatePerSec.set(50.0);
            c.inversionSlewRatePerSec.set(10.0);
        });

        // Ramp up quickly to +1.0 with forward slew (50 * 0.02 = 1.0)
        assertEquals(1.0, shooter.calculate(0.0, 2000.0, 12.0, 0.02), EPS);

        // Command -1.0 -> inversion slew limits delta to -10 * 0.02 = -0.20 per step
        assertEquals(0.8, shooter.calculate(2500.0, 2000.0, 12.0, 0.02), EPS);
        assertEquals(0.6, shooter.calculate(2500.0, 2000.0, 12.0, 0.02), EPS);
    }

    @Test
    public void calculateIdleCoastsDownAndAppliesDeadband() {
        AlphaHybrid shooter = AlphaHybrid.flywheel(0.60, 0.002, 0.001, 80.0, c -> {
            c.measurementFilterAlpha.set(0.0);
            c.batteryFilterAlpha.set(0.0);
            c.forwardSlewRatePerSec.set(0.0);
            c.inversionSlewRatePerSec.set(0.0);
        });

        // Above target + tol -> coast (0.0)
        assertEquals(0.0, shooter.calculateIdle(2200.0, 2000.0, 50.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.COAST_OVERSHOOT, shooter.getCurrentPhase());

        // Still descending above target (error = -20) -> keeps coasting
        assertEquals(0.0, shooter.calculateIdle(2020.0, 2000.0, 50.0, 12.0, 0.02), EPS);

        // Inside deadband at target -> pure feedforward (no feedback term)
        double ffOnly = (0.60 + 0.002 * 2000.0) / 12.0;
        assertEquals(ffOnly, shooter.calculateIdle(2000.0, 2000.0, 50.0, 12.0, 0.02), EPS);
        assertEquals(0.0, shooter.getLastFeedbackOutput(), EPS);

        // Below target - tol -> feedforward + feedback (no bang-bang)
        double withP = (0.60 + 0.002 * 2000.0 + 0.001 * 500.0) / 12.0;
        assertEquals(withP, shooter.calculateIdle(1500.0, 2000.0, 50.0, 12.0, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.IN_RANGE, shooter.getCurrentPhase());
    }

    @Test
    public void bidirectionalVelocityHandlesPositiveAndNegativeTargets() {
        AlphaHybrid roller = AlphaHybrid.bidirectionalVelocity(0.1, 0.001, 0.002, 100.0);

        // Negative target does not stop at zero
        assertEquals(-1.0, roller.calculate(0.0, -500.0, Double.NaN, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.BANG_BANG_NEGATIVE, roller.getCurrentPhase());

        // In-range negative target uses signed kS and kV
        double expectedNeg = -0.1 - 0.001 * 500.0 + 0.002 * (-20.0);
        assertEquals(expectedNeg, roller.calculate(-480.0, -500.0, Double.NaN, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.IN_RANGE, roller.getCurrentPhase());

        // Positive in-range target
        double expectedPos = 0.1 + 0.001 * 500.0 + 0.002 * 20.0;
        assertEquals(expectedPos, roller.calculate(480.0, 500.0, Double.NaN, 0.02), EPS);
    }

    @Test
    public void elevatorHoldsGravityAndGatesStaticFrictionInsideTolerance() {
        AlphaHybrid elevator = AlphaHybrid.elevator(0.05, 0.15, 0.02, 0.001, 10.0, c -> {
            c.targetTolerance.set(0.5);
        });

        // Far below target -> BANG_BANG_POSITIVE
        assertEquals(1.0, elevator.calculate(0.0, 20.0, Double.NaN, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.BANG_BANG_POSITIVE, elevator.getCurrentPhase());

        // Near target, outside tolerance (error = 2.0) -> kS + kG + kP*2.0
        double out = elevator.calculate(18.0, 20.0, Double.NaN, 0.02);
        assertEquals(0.05 + 0.15 + 0.02 * 2.0, out, EPS);

        // Inside tolerance (error = 0.2) -> kS turns off, kG holds
        double hold = elevator.calculate(19.8, 20.0, Double.NaN, 0.02);
        assertEquals(0.15 + 0.02 * 0.2 + 0.001 * ((0.2 - 2.0) / 0.02), hold, EPS);
        assertEquals(0.0, elevator.getLastStaticOutput(), EPS);
    }

    @Test
    public void armUsesCosineGravityCompensation() {
        AlphaHybrid arm = AlphaHybrid.arm(0.04, 0.20, 0.5, 0.0, 1.0, c -> {
            c.targetTolerance.set(0.05);
        });

        // Horizontal (0 rad) at setpoint -> full kCos
        assertEquals(0.20, arm.calculate(0.0, 0.0, Double.NaN, 0.02), EPS);
        // Vertical (pi/2) at setpoint -> zero gravity
        assertEquals(0.0, arm.calculate(Math.PI / 2.0, Math.PI / 2.0, Double.NaN, 0.02), EPS);
    }

    @Test
    public void turretWrapsAcrossContinuousBoundary() {
        AlphaHybrid turret = AlphaHybrid.turret(0.0, 0.5, 0.0, 0.5, -Math.PI, Math.PI);

        // From +3.0 to -3.0: shortest error = +0.283 rad (in-range, positive)
        double expectedErr = Controller.wrapError(-6.0, -Math.PI, Math.PI);
        assertEquals(0.5 * expectedErr, turret.calculate(3.0, -3.0, Double.NaN, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.IN_RANGE, turret.getCurrentPhase());

        // From +2.0 to -2.0: shortest error = +2.283 rad -> BANG_BANG_POSITIVE
        assertEquals(1.0, turret.calculate(2.0, -2.0, Double.NaN, 0.02), EPS);
        assertEquals(AlphaHybrid.ControlPhase.BANG_BANG_POSITIVE, turret.getCurrentPhase());
    }

    @Test
    public void delegatesToCustomFeedbackControllerAndMeasurementFilter() {
        AtomicInteger filterCalls = new AtomicInteger();
        AtomicInteger controllerCalls = new AtomicInteger();

        Filter customFilter = measurement -> {
            filterCalls.incrementAndGet();
            return measurement + 1.0;
        };
        Controller customFeedback = (measurement, setpoint) -> {
            controllerCalls.incrementAndGet();
            return (setpoint - measurement) * 0.1;
        };

        AlphaHybrid hybrid = new AlphaHybrid(c -> {
            c.mode.set(AlphaHybridConfig.ControlMode.POSITION);
            c.bangBangThreshold.set(50.0);
            c.measurementFilter.set(customFilter);
            c.feedbackController.set(customFeedback);
        });

        // Filtered measurement = 10 + 1 = 11; error = 20 - 11 = 9 -> feedback = 0.9
        assertEquals(0.9, hybrid.calculate(10.0, 20.0, Double.NaN, 0.02), EPS);
        assertEquals(1, filterCalls.get());
        assertEquals(1, controllerCalls.get());
    }

    @Test
    public void kickForwardSupportsManualRisingEdgeAndDropRateTriggers() {
        AlphaHybrid shooter = AlphaHybrid.flywheel(0.0, 0.0, 0.0, 500.0, c -> {
            c.enableKickForward.set(true);
            c.kickOutput.set(2.4);
            c.kickDurationSeconds.set(0.060);
            c.kickCooldownSeconds.set(0.120);
            c.kickDropRateThreshold.set(500.0);
            c.kickMinError.set(10.0);
            c.targetTolerance.set(20.0);
            c.measurementFilterAlpha.set(0.0);
            c.batteryFilterAlpha.set(0.0);
            c.rateDerivativeFilterAlpha.set(0.0);
            c.forwardSlewRatePerSec.set(0.0);
            c.inversionSlewRatePerSec.set(0.0);
        });

        // Rising edge trigger fires kick (2.4V / 12V = 0.2)
        shooter.updateTriggerState(true);
        assertTrue(shooter.isKickActive());
        assertEquals(0.2, shooter.calculate(2000.0, 2000.0, 12.0, 0.02), EPS);
        assertEquals(0.2, shooter.calculate(2000.0, 2000.0, 12.0, 0.02), EPS);
        // At t = 0.06s, kick expires
        assertEquals(0.0, shooter.calculate(2000.0, 2000.0, 12.0, 0.02), EPS);
        assertFalse(shooter.isKickActive());

        // Drop during cooldown (t = 0.08s < 0.12s) must NOT re-trigger
        assertEquals(0.0, shooter.calculate(1950.0, 2000.0, 12.0, 0.02), EPS);
        assertFalse(shooter.isKickActive());

        // Advance past cooldown, then steep drop triggers automatically
        shooter.calculate(2000.0, 2000.0, 12.0, 0.05);
        assertEquals(0.2, shooter.calculate(1950.0, 2000.0, 12.0, 0.02), EPS);
        assertTrue(shooter.isKickActive());
    }

    @Test
    public void liveTuningSettersAndNonFiniteSafetyWork() {
        AlphaHybrid hybrid = AlphaHybrid.elevator(0.0, 0.1, 0.01, 0.0, 50.0);
        assertEquals(0.2, hybrid.calculate(10.0, 20.0, Double.NaN, 0.02), EPS);

        hybrid.setKG(0.3);
        hybrid.setKP(0.02);
        assertEquals(0.5, hybrid.calculate(10.0, 20.0, Double.NaN, 0.02), EPS);

        assertEquals(0.0, hybrid.calculate(Double.NaN, 20.0, 12.0, 0.02), EPS);
        assertEquals(0.0, hybrid.calculate(10.0, Double.POSITIVE_INFINITY, 12.0, 0.02), EPS);
        // State remains valid
        assertEquals(0.5, hybrid.calculate(10.0, 20.0, Double.NaN, 0.02), EPS);
    }
}
