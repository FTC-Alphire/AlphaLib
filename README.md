<div align="center">

# α AlphaLib

**Modern drivetrains, composable closed-loop controllers, signal filters, and an embedded 3D web auto-tuner for *FIRST* Tech Challenge.**

[![CI](https://github.com/FTC-Alphire/AlphaLib/actions/workflows/ci.yml/badge.svg)](https://github.com/FTC-Alphire/AlphaLib/actions/workflows/ci.yml)
[![FTC SDK](https://img.shields.io/badge/FTC%20SDK-12.0.0-dc2626?style=for-the-badge)](https://github.com/FIRST-Tech-Challenge/FtcRobotController)
[![Java 8](https://img.shields.io/badge/Java-8-111827?style=for-the-badge&logo=openjdk&logoColor=white)](alphalib/build.gradle)
[![Android minSdk](https://img.shields.io/badge/Android-minSdk%2024%20%7C%20compileSdk%2035-16a34a?style=for-the-badge&logo=android&logoColor=white)](alphalib/build.gradle)
[![AlphaTune](https://img.shields.io/badge/AlphaTune-%3A26456-ef4444?style=for-the-badge)](#alphatune-web-dashboard)
[![Version](https://img.shields.io/badge/com.alphire%3Aalphalib-0.1.0--SNAPSHOT-3b82f6?style=for-the-badge)](alphalib/build.gradle)

Built by **FTC Team Alphire #26456**

[Features](#-features) • [Installation](#-installation) • [Drivetrains](#-drivetrains) • [Controllers](#-controllers) • [Filters](#-signal-filters) • [AlphaTune](#-alphatune-web-dashboard) • [Playground](#-alphatune-playground) • [Building & Testing](#-building--testing)

</div>

---

## ✨ Features

- **Ready-to-drive chassis abstractions** — `MecanumDrive`, `TankDrive` (2- or 4-motor), and `HDrive` (3- or 4-motor) with clean lambda-DSL configs (`MecanumConfig`, `TankConfig`, `HDriveConfig`), kinematics helpers, and field-relative rotation.
- **Pure-Java composable controller suite** — Built on a shared `Controller` interface with `calculate(measurement, setpoint)`, non-finite guards, and continuous angular wrapping:
  - **`AlphaHybrid`** — High-error Bang-Bang + in-range Feedforward + PID fusion with coast-overshoot band, battery voltage compensation, asymmetric forward/inversion slew-rate limiting, `calculateIdle(...)`, and disturbance kick-forward pulses.
  - **`PIDController`** — P/PI/PD/PID with `iZone` and `maxIntegralOutput` anti-windup, derivative-on-measurement, derivative low-pass filtering, continuous input wrapping, and clock stall guards.
  - **`Feedforward`** — `kS`, `kV`, `kA`, constant gravity `kG` (elevators/slides), and cosine gravity `kCos` (pivoting arms with `angleToRadiansScale` and `angleOffsetRadians`).
  - **`BangBang`** — Unidirectional, symmetric bidirectional, and asymmetric bidirectional-with-coast regimes with hysteresis and continuous wrapping.
- **Signal conditioning, lookup tables & drive math** — `LowPassFilter`, `HighPassFilter`, `SlewRateLimiter`, `LookupTable` (nearest-neighbor), `Interpolation` (natural cubic spline / linear / nearest), and stateless `DriveMath` utilities.
- **AlphaTune embedded web tuner (`:26456`)** — Hosted directly on your Robot Controller with zero external internet required:
  - **Drivetrain tab**: interactive 3D robot canvas for direction calibration, live verification drive pad, `maxSpeed` / `strafeMultiplier` sliders, and Java DSL export.
  - **Controllers tab**: tune `AlphaHybrid`, `PID`, `Feedforward`, and `Bang-Bang` with multi-motor & `CRServo` support, a full FTC COTS motor/servo/external-encoder catalog, per-actuator & external gear ratios, mandatory **Zero + Limit 1 + Limit 2** calibration with hard-limit safety enforcement, live **Target vs. Current + Power** graph, **`How to Tune`** modal guide, and copy-ready Java export.
- **Desktop simulator (`alphatune-playground`)** — Test the entire AlphaTune dashboard without a robot or Control Hub.

---

## 🗂️ Package Architecture

```mermaid
flowchart LR
    subgraph drive["com.alphire.alphalib.drive"]
        D1["MecanumDrive / TankDrive / HDrive"]
        D2["config: MecanumConfig, TankConfig, HDriveConfig, ConfigValue"]
        D3["kinematics: MecanumKinematics, TankKinematics, HDriveKinematics"]
    end

    subgraph math["com.alphire.alphalib.math"]
        M1["DriveMath"]
        C1["controller: Controller, AlphaHybrid, AlphaHybridConfig,\nPIDController, Feedforward, BangBang"]
        F1["filter: Filter, LowPassFilter, HighPassFilter, SlewRateLimiter"]
    end

    subgraph tuning["com.alphire.alphalib.tuning"]
        T1["AlphaTune + AlphaTuneOpMode + AlphaTuneServer (:26456)"]
        T2["drivetrain: MecanumTuner, HDriveTuner, TankTuner"]
        T3["controller: ControllerTuner, CotsHardwareCatalog,\nControllerType, MechanismType, MechanismUnit"]
        T4["procedure: @Tuner, TunerProcedure, TunerRegistry, TunerContext"]
    end

    D1 --> D2
    D1 --> D3
    D3 --> M1
    C1 --> M1
    C1 --> F1
    T1 --> T2
    T1 --> T3
    T2 --> D1
    T3 --> C1
```

| Package | Responsibility |
| :--- | :--- |
| `com.alphire.alphalib.drive` | `Drivetrain`, `HolonomicDrivetrain`, `MecanumDrive`, `HDrive`, `TankDrive` |
| `com.alphire.alphalib.drive.config` | Lambda-DSL config classes and `ConfigValue<T>` |
| `com.alphire.alphalib.drive.kinematics` | Pure-Java inverse kinematics for Mecanum, H-Drive, and Tank |
| `com.alphire.alphalib.math` | `DriveMath` (clamp, deadband, curve, normalize, `fieldToRobot`) |
| `com.alphire.alphalib.math.controller` | `Controller`, `AlphaHybrid`, `AlphaHybridConfig`, `PIDController`, `Feedforward`, `BangBang` |
| `com.alphire.alphalib.math.filter` | `Filter`, `LowPassFilter`, `HighPassFilter`, `SlewRateLimiter` |
| `com.alphire.alphalib.math.interpolation` | `Interpolator`, `LookupTable`, `Interpolation` (`CUBIC_SPLINE`, `LINEAR`, `NEAREST`) |
| `com.alphire.alphalib.tuning` | `AlphaTune` coordinator, `AlphaTuneOpMode`, `AlphaTuneServer` (embedded NanoHTTPD) |
| `com.alphire.alphalib.tuning.drivetrain` | Built-in 3D-guided drivetrain tuners |
| `com.alphire.alphalib.tuning.controller` | Built-in controller tuners + COTS hardware catalog |
| `com.alphire.alphalib.tuning.procedure` | `@Tuner` auto-discovery, `TunerProcedure`, `TunerRegistry`, `TunerContext` |

---

## 📦 Installation

### Option 1: Publish to Maven Local

```bash
./gradlew :alphalib:publishToMavenLocal
```

Then in your FTC project's `settings.gradle`:

```groovy
dependencyResolutionManagement {
    repositories {
        mavenLocal()
        google()
        mavenCentral()
    }
}
```

And in `TeamCode/build.gradle`:

```groovy
dependencies {
    implementation 'com.alphire:alphalib:0.1.0-SNAPSHOT'
}
```

### Option 2: Include as a local module

Copy or add `alphalib/` to your FTC workspace, include it in `settings.gradle`, and add `implementation project(':alphalib')` to `TeamCode/build.gradle`.

> **Compatibility:** Compiled with Java 8 (`minSdk 24`, `compileSdk 35`) against FTC SDK `12.0.0`. All classes under `math.controller` and `drive.kinematics` are pure Java with zero Android/FTC runtime dependencies for fast JVM unit testing.

---

## 🚗 Drivetrains

All drivetrains use a consistent **lambda-DSL config** (`ConfigValue<T>`) with built-in `.validate()`, and follow standard FTC conventions: `+vx` forward, `+vy` left, `+omega` CCW (radians).

### Mecanum Drive

```java
public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
    c.frontLeftName.set("frontLeft");
    c.frontRightName.set("frontRight");
    c.backLeftName.set("backLeft");
    c.backRightName.set("backRight");
    c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
    c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
    c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
    c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    c.zeroPowerBehavior.set(DcMotor.ZeroPowerBehavior.BRAKE);
    c.runMode.set(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    c.maxSpeed.set(1.0);
    c.strafeMultiplier.set(1.0);
});

// In your OpMode:
MecanumDrive drive = new MecanumDrive(hardwareMap, drivetrainConfig);
drive.drive(vx, vy, omega);                           // Robot-relative
drive.driveFieldRelative(vxField, vyField, omega, headingRadians);
```

### Tank Drive (2- or 4-motor) & H-Drive (3- or 4-motor)

```java
// 4-motor Tank (omit backLeftName/backRightName for 2-motor)
TankConfig tankConfig = new TankConfig(c -> {
    c.frontLeftName.set("frontLeft");
    c.frontRightName.set("frontRight");
    c.backLeftName.set("backLeft");
    c.backRightName.set("backRight");
});
TankDrive tank = new TankDrive(hardwareMap, tankConfig);
tank.tankDrive(leftPower, rightPower);

// 4-motor H-Drive (omit secondStrafeName for 3-motor)
HDriveConfig hConfig = new HDriveConfig(c -> {
    c.leftName.set("left");
    c.rightName.set("right");
    c.strafeName.set("strafe");
    c.secondStrafeName.set("strafe2");
});
HDrive hDrive = new HDrive(hardwareMap, hConfig);
hDrive.drive(vx, vy, omega);
```

### `DriveMath` Utilities

- `DriveMath.clamp(value, min, max)` — inclusive range clamping
- `DriveMath.applyDeadband(input, deadband)` — linear rescaling deadband
- `DriveMath.applyDeadbandAndCurve(input, deadband, exponent)` — deadband + response curve
- `DriveMath.normalize(speeds, maxSpeed)` — proportional in-place wheel normalization
- `DriveMath.fieldToRobot(vxField, vyField, headingRadians)` — field-to-robot frame rotation

---

## 🎯 Controllers

Every feedback controller implements `Controller`:

```java
public interface Controller {
    double calculate(double measurement, double setpoint);
    default double calculateSafe(double measurement, double setpoint) { /* non-finite guard */ }
    default void reset() {}
    static double sanitizeFinite(double value, double fallback) { ... }
    static double wrapError(double error, double minInput, double maxInput) { ... }
}
```

### `AlphaHybrid` — Bang-Bang + Feedforward + PID Fusion

Adapted from Team Alphire's `RegionalSP2026` shooter controller and generalized to be **unit-agnostic across FTC mechanisms**:

- **High error** (`error > bangBangThreshold`): commands full `BangBang` authority (`+1.0`) for rapid spin-up or recovery.
- **Moderate overshoot** (`UNIDIRECTIONAL_VELOCITY`): optional `COAST_OVERSHOOT` band (`0.0`) to prevent braking ping-pong.
- **Large negative error** (`error < -bangBangDecelThreshold`): commands `-1.0` reverse braking (or coasts if `allowReverseBraking` is `false`).
- **In range**: hands smoothly to `Feedforward` (`kS`, `kV`, `kA`, `kG`, `kCos`) + default `PIDController` (or any custom `Controller`).
- **Extras**: battery voltage compensation, asymmetric forward/inversion slew-rate limiting, `calculateIdle(...)` coast-idle mode, and manual/rising-edge/drop-rate disturbance kick-forward pulses.

```java
// Flywheel / Shooter (unidirectional velocity, coast band, battery comp, slew limiting)
AlphaHybrid shooter = AlphaHybrid.flywheel(0.60, 0.00196, 0.0013, 80.0, c -> {
    c.targetTolerance.set(75.0);
    c.batteryVoltageSupplier.set(this::getBatteryVoltage);
});
double power = shooter.calculate(currentRpm, targetRpm);

// Elevator / Linear Slide (constant gravity kG)
AlphaHybrid elevator = AlphaHybrid.elevator(0.05, 0.15, 0.02, 0.001, 10.0, c -> {
    c.targetTolerance.set(0.5);
});

// Pivoting Arm (cosine gravity kCos, scaled from Degrees to Radians)
AlphaHybrid arm = AlphaHybrid.arm(0.04, 0.20, 0.05, 0.002, 25.0, c -> {
    c.angleToRadiansScale.set(Math.PI / 180.0);
});

// Continuous-Angle Turret (shortest-path wrapping in [-pi, pi])
AlphaHybrid turret = AlphaHybrid.turret(0.04, 0.5, 0.02, 0.5, -Math.PI, Math.PI);

// Bidirectional Velocity (rollers, intakes, drivetrain wheels)
AlphaHybrid roller = AlphaHybrid.bidirectionalVelocity(0.1, 0.001, 0.002, 100.0);
```

### Standalone Controllers

```java
// PIDController (with iZone, maxIntegralOutput, derivative filtering & continuous wrapping)
PIDController pid = new PIDController(0.02, 0.001, 0.0005);
pid.setIZone(5.0);
pid.setMaxIntegralOutput(0.3);
pid.setDerivativeOnMeasurement(true);
pid.setDerivativeFilterAlpha(0.3);
pid.setOutputRange(-1.0, 1.0);
double out = pid.calculate(measured, target);

// Feedforward (simple, elevator, arm)
Feedforward ffSimple = Feedforward.simple(0.6, 0.002);
Feedforward ffElev   = Feedforward.elevator(0.4, 0.9, 0.05);
Feedforward ffArm    = Feedforward.arm(0.3, 1.2, 0.5);
ffArm.setAngleToRadiansScale(Math.PI / 180.0);

// BangBang (unidirectional, bidirectional, bidirectionalWithCoast)
BangBang bb = BangBang.bidirectionalWithCoast(1.0, -1.0, 0.0, 80.0, 250.0, 5.0);
```

---

## 〰️ Signal Filters

All scalar filters implement `Filter` (`estimate(double)`, `estimateSafe(double)` with non-finite protection):

- **`LowPassFilter(alpha)`** — `estimate = alpha * lastEstimate + (1 - alpha) * measurement` (includes `getAlpha()`, `setAlpha()`, `getLastEstimate()`, `reset()`, `reset(seed)`).
- **`HighPassFilter(alpha)`** — `estimate = alpha * (lastEstimate + measurement - lastMeasurement)`.
- **`SlewRateLimiter`** — asymmetric positive/negative per-second rate limiter using `ElapsedTime`.

> **Smoothing convention:** In AlphaLib's `LowPassFilter`, `alpha = 0.0` is pass-through (no smoothing) and values closer to `1.0` apply stronger smoothing.

---

## 📈 Lookup Table & Interpolation

AlphaLib provides two table types under `com.alphire.alphalib.math.interpolation`, both implementing `Interpolator` (`interpolate(input)` and `interpolate(input, fallback)`):

- **`LookupTable` (Nearest-Neighbor)** — Always returns the exact output from the closest stored `(input, output)` entry. Never invents an intermediate value (ties break toward the lower key).
- **`Interpolation` (Continuous Curve)** — Fits a smooth **natural cubic spline** across **all** points in the table by default (`Mode.CUBIC_SPLINE`), or switches to `Mode.LINEAR` / `Mode.NEAREST`. Clamps to boundary values by default; call `.setExtrapolate(true)` to enable end-slope extrapolation. Also includes `lerp`, `inverseLerp`, and `remap` helpers.

```java
// 1. LookupTable: returns the closest stored output verbatim
LookupTable presets = new LookupTable()
    .add(20.0, 2200.0)
    .add(40.0, 3100.0)
    .add(60.0, 3900.0);
double exactRpm = presets.interpolate(46.0); // 3100.0 (closest key is 40.0)

// 2. Interpolation: smooth natural cubic spline using all table values
Interpolation shooterRpm = new Interpolation()
    .add(24.0, 2950.0)
    .add(40.0, 3550.0)
    .add(60.0, 4200.0)
    .add(80.0, 4850.0);
double smoothRpm = shooterRpm.interpolate(52.0); // smooth C2 spline curve

// Piecewise linear option
Interpolation linearTable = Interpolation.linear()
    .add(0.0, 0.0)
    .add(10.0, 100.0);
```

---

## 🌐 AlphaTune Web Dashboard

AlphaTune starts automatically with your FTC Robot Controller via `@OnCreate` and registers the **`AlphaTune`** OpMode (group **`AlphaLib`**) on the Driver Station.

Connect your laptop or phone to the Robot Controller Wi-Fi and open:

```
http://192.168.43.1:26456
```

### 1. Drivetrain Tab
- Built-in tuners for **Mecanum (4 motors)**, **H-Drive (3 or 4 motors)**, and **Tank (2 or 4 motors)**.
- Auto-discovers `HardwareMap` motor names.
- Interactive **3D robot canvas** with glowing direction arrows and click-to-spin calibration.
- Live **verification drive pad**, `maxSpeed` / `strafeMultiplier` sliders, **E-STOP** button (`Space` / `Esc`), and **Values / Java** export.

### 2. Controllers Tab
Tune **`AlphaHybrid`**, **`PID`**, **`Feedforward`**, and **`Bang-Bang`** through a guided workflow:
1. **Actuators & Mechanism** — Choose position (`Elevator / Linear Slide`, `Arm / Pivot`, `Turret`, `General Position`) or velocity/RPM (`Shooter / Flywheel`, `Roller / Intake / Wheel`) mechanisms, units (`in`, `mm`, `cm`, `deg`, `rad`, `rot`, `ticks`, `RPM`), and `1–4` actuators (**DC Motors** or **CR Servos**) with individual `FORWARD`/`REVERSE` toggles and pulse tests.
   - **COTS Catalog included:** goBILDA Yellow Jacket (Bare–`188:1`), REV HD/Core/UltraPlanetary (`3:1`–`100:1`), AndyMark NeveRest, TETRIX TorqueNADO/MAX, Studica Maverick/Matrix, Axon Max+/Mini+ CR, goBILDA 2000 CR, REV SRS CR, Studica Multi-Mode CR, and Custom.
2. **Encoder & Gear Ratios** — Individual `motor : mech` ratios, built-in averaged/single motor encoders (with unplugged-encoder guard), or **External Quadrature** (`REV Through Bore`, `goBILDA`, `CTRE SRX Mag`, `US Digital E4T/E8T/S4T`, `AndyMark E4P`, `Bourns`, Custom) and **Analog Absolute (0–3.3V)** (`REV Analog`, `Axon`, `US Digital MA3`, Potentiometer, Custom) with a separate external gear ratio and polarity toggle.
3. **Zero & Physical Limits** *(position mechanisms)* — `FLOAT` (hand move) or `BRAKE` + gentle Hold-to-Jog buttons. Calibrate `Zero`, `Limit 1`, and `Limit 2`; AlphaTune auto-orders `[min, max]`, blocks tuning until all three are set, clamps targets to `[min, max]`, and cuts outward motor power past either limit while allowing inward recovery.
4. **Live Tuning & Graphing** — Real-time **Target vs. Current + Output Power** `<canvas>` chart with dashed limit lines, live KPI readouts, `How to Tune` modal guide (`Esc` closes cleanly), and live-editable parameters (all starting at `0`, except `AlphaHybrid` pre-populates threshold & slew defaults for the selected mechanism/unit).
5. **Export Code** — Copy-ready Java setup including actuators, ratios, conversions, calibrated limits, `applySafetyLimits(...)`, and controller instantiation.

### 3. Custom `@Tuner` Procedures

Register your own tuner or pre-populate defaults from your existing `Constants`:

```java
@Tuner(name = "Robot Mecanum")
public static TunerProcedure myMecanum() {
    return new MecanumTuner(Constants.drivetrainConfig);
}
```

---

## 💻 AlphaTune Playground

Test the entire AlphaTune dashboard on your desktop **with no robot required**! The playground ships with simulated drivetrain motors, mechanism motors (`shooterLeft`, `shooterRight`, `elevatorMotor`, `armMotor`, `turretMotor`, `extQuadEncoder`), CR servos (`intakeCrServo`, `turretCrServo`), analog absolute encoders (`absArmEncoder`, `absTurretEncoder`), and a `12.4 V` battery sensor running a 50 Hz loop.

```powershell
powershell -ExecutionPolicy Bypass -File alphatune-playground\run.ps1
```

Then open **http://127.0.0.1:26456**. Optional flags: `-Port 26457` and `-SmokeTest`.

---

## 🛠️ Building & Testing

```powershell
# Run all unit tests (118 tests across drive, kinematics, controllers, filters, and AlphaTune)
.\gradlew.bat :alphalib:testDebugUnitTest

# Compile library AAR debug classes
.\gradlew.bat :alphalib:compileDebugJavaWithJavac
```

> On Windows without `JAVA_HOME` set, point it to Android Studio's JBR:
> ```powershell
> $env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"
> .\gradlew.bat :alphalib:testDebugUnitTest
> ```

---

<div align="center">

Made with ❤️ by **FTC Team Alphire #26456**

</div>
