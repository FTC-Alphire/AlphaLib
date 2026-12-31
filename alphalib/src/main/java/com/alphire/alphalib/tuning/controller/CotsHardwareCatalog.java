package com.alphire.alphalib.tuning.controller;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Catalog of common FTC COTS DC motors, continuous-rotation servos, and external encoders
 * with published encoder counts per output revolution (CPR) and free speeds.
 */
public final class CotsHardwareCatalog {

    /** Actuator hardware class. */
    public enum ActuatorKind {
        DC_MOTOR,
        CR_SERVO;

        public static ActuatorKind parse(String raw) {
            if (raw == null) {
                throw new IllegalArgumentException("actuatorKind must not be null");
            }
            return ActuatorKind.valueOf(raw.trim().toUpperCase(Locale.US));
        }
    }

    /** Feedback encoder source class. */
    public enum EncoderKind {
        MOTOR_INTERNAL,
        EXTERNAL_QUAD,
        EXTERNAL_ANALOG;

        public static EncoderKind parse(String raw) {
            if (raw == null) {
                throw new IllegalArgumentException("encoderKind must not be null");
            }
            return EncoderKind.valueOf(raw.trim().toUpperCase(Locale.US));
        }
    }

    /** Specification for a COTS DC motor or continuous-rotation servo. */
    public static final class MotorSpec {
        public final String id;
        public final String brand;
        public final String displayName;
        public final ActuatorKind actuatorKind;
        public final double cpr;
        public final double freeSpeedRpm;

        public MotorSpec(
                String id,
                String brand,
                String displayName,
                ActuatorKind actuatorKind,
                double cpr,
                double freeSpeedRpm) {
            this.id = id;
            this.brand = brand;
            this.displayName = displayName;
            this.actuatorKind = actuatorKind;
            this.cpr = cpr;
            this.freeSpeedRpm = freeSpeedRpm;
        }

        public JsonObject toJson() {
            JsonObject obj = new JsonObject();
            obj.addProperty("id", id);
            obj.addProperty("brand", brand);
            obj.addProperty("displayName", displayName);
            obj.addProperty("actuatorKind", actuatorKind.name());
            obj.addProperty("cpr", cpr);
            obj.addProperty("freeSpeedRpm", freeSpeedRpm);
            return obj;
        }
    }

    /** Specification for a COTS external quadrature or analog absolute encoder. */
    public static final class ExternalEncoderSpec {
        public final String id;
        public final EncoderKind encoderKind;
        public final String displayName;
        public final double cpr;
        public final double defaultMaxVoltage;

        public ExternalEncoderSpec(
                String id,
                EncoderKind encoderKind,
                String displayName,
                double cpr,
                double defaultMaxVoltage) {
            this.id = id;
            this.encoderKind = encoderKind;
            this.displayName = displayName;
            this.cpr = cpr;
            this.defaultMaxVoltage = defaultMaxVoltage;
        }

        public JsonObject toJson() {
            JsonObject obj = new JsonObject();
            obj.addProperty("id", id);
            obj.addProperty("encoderKind", encoderKind.name());
            obj.addProperty("displayName", displayName);
            obj.addProperty("cpr", cpr);
            obj.addProperty("defaultMaxVoltage", defaultMaxVoltage);
            return obj;
        }
    }

    public static final String DEFAULT_MOTOR_ID = "gobilda_19_2";
    public static final String DEFAULT_CR_SERVO_ID = "axon_max_cr";
    public static final String CUSTOM_MOTOR_ID = "custom_motor";
    public static final String CUSTOM_CR_SERVO_ID = "custom_cr_servo";
    public static final String DEFAULT_QUAD_ENCODER_ID = "rev_through_bore_quad";
    public static final String DEFAULT_ANALOG_ENCODER_ID = "rev_through_bore_analog";
    public static final String CUSTOM_QUAD_ENCODER_ID = "custom_quad";
    public static final String CUSTOM_ANALOG_ENCODER_ID = "custom_analog";

    private static final List<MotorSpec> MOTORS;
    private static final Map<String, MotorSpec> MOTOR_MAP;
    private static final List<ExternalEncoderSpec> EXTERNAL_ENCODERS;
    private static final Map<String, ExternalEncoderSpec> ENCODER_MAP;

    static {
        List<MotorSpec> motors = new ArrayList<>();
        // goBILDA 5202/5203/5204 Yellow Jacket
        motors.add(new MotorSpec("gobilda_bare", "goBILDA Yellow Jacket", "Yellow Jacket Bare (1:1, 6000 RPM)", ActuatorKind.DC_MOTOR, 28.0, 6000.0));
        motors.add(new MotorSpec("gobilda_3_7", "goBILDA Yellow Jacket", "Yellow Jacket 3.7:1 (1620 RPM)", ActuatorKind.DC_MOTOR, 103.8, 1620.0));
        motors.add(new MotorSpec("gobilda_5_2", "goBILDA Yellow Jacket", "Yellow Jacket 5.2:1 (1150 RPM)", ActuatorKind.DC_MOTOR, 145.1, 1150.0));
        motors.add(new MotorSpec("gobilda_13_7", "goBILDA Yellow Jacket", "Yellow Jacket 13.7:1 (435 RPM)", ActuatorKind.DC_MOTOR, 384.5, 435.0));
        motors.add(new MotorSpec("gobilda_19_2", "goBILDA Yellow Jacket", "Yellow Jacket 19.2:1 (312 RPM)", ActuatorKind.DC_MOTOR, 537.7, 312.0));
        motors.add(new MotorSpec("gobilda_26_9", "goBILDA Yellow Jacket", "Yellow Jacket 26.9:1 (223 RPM)", ActuatorKind.DC_MOTOR, 751.8, 223.0));
        motors.add(new MotorSpec("gobilda_50_9", "goBILDA Yellow Jacket", "Yellow Jacket 50.9:1 (117 RPM)", ActuatorKind.DC_MOTOR, 1425.1, 117.0));
        motors.add(new MotorSpec("gobilda_71_2", "goBILDA Yellow Jacket", "Yellow Jacket 71.2:1 (84 RPM)", ActuatorKind.DC_MOTOR, 1992.6, 84.0));
        motors.add(new MotorSpec("gobilda_99_5", "goBILDA Yellow Jacket", "Yellow Jacket 99.5:1 (60 RPM)", ActuatorKind.DC_MOTOR, 2786.2, 60.0));
        motors.add(new MotorSpec("gobilda_139", "goBILDA Yellow Jacket", "Yellow Jacket 139:1 (43 RPM)", ActuatorKind.DC_MOTOR, 3895.9, 43.0));
        motors.add(new MotorSpec("gobilda_188", "goBILDA Yellow Jacket", "Yellow Jacket 188:1 (30 RPM)", ActuatorKind.DC_MOTOR, 5281.1, 30.0));

        // REV Robotics
        motors.add(new MotorSpec("rev_hd_bare", "REV Robotics", "HD Hex Bare (1:1, 6000 RPM)", ActuatorKind.DC_MOTOR, 28.0, 6000.0));
        motors.add(new MotorSpec("rev_hd_20", "REV Robotics", "HD Hex 20:1 Spur (300 RPM)", ActuatorKind.DC_MOTOR, 560.0, 300.0));
        motors.add(new MotorSpec("rev_hd_40", "REV Robotics", "HD Hex 40:1 Spur (150 RPM)", ActuatorKind.DC_MOTOR, 1120.0, 150.0));
        motors.add(new MotorSpec("rev_core_hex", "REV Robotics", "Core Hex (125 RPM)", ActuatorKind.DC_MOTOR, 288.0, 125.0));
        motors.add(new MotorSpec("rev_up_3", "REV Robotics", "UltraPlanetary 3:1 (2071 RPM)", ActuatorKind.DC_MOTOR, 81.1, 2071.0));
        motors.add(new MotorSpec("rev_up_4", "REV Robotics", "UltraPlanetary 4:1 (1658 RPM)", ActuatorKind.DC_MOTOR, 101.3, 1658.0));
        motors.add(new MotorSpec("rev_up_5", "REV Robotics", "UltraPlanetary 5:1 (1147 RPM)", ActuatorKind.DC_MOTOR, 146.5, 1147.0));
        motors.add(new MotorSpec("rev_up_9", "REV Robotics", "UltraPlanetary 9:1 (715 RPM)", ActuatorKind.DC_MOTOR, 235.0, 715.0));
        motors.add(new MotorSpec("rev_up_12", "REV Robotics", "UltraPlanetary 12:1 (572 RPM)", ActuatorKind.DC_MOTOR, 293.6, 572.0));
        motors.add(new MotorSpec("rev_up_15", "REV Robotics", "UltraPlanetary 15:1 (396 RPM)", ActuatorKind.DC_MOTOR, 424.3, 396.0));
        motors.add(new MotorSpec("rev_up_16", "REV Robotics", "UltraPlanetary 16:1 (458 RPM)", ActuatorKind.DC_MOTOR, 366.7, 458.0));
        motors.add(new MotorSpec("rev_up_20", "REV Robotics", "UltraPlanetary 20:1 (317 RPM)", ActuatorKind.DC_MOTOR, 530.1, 317.0));
        motors.add(new MotorSpec("rev_up_60", "REV Robotics", "UltraPlanetary 60:1 (109 RPM)", ActuatorKind.DC_MOTOR, 1535.5, 109.0));
        motors.add(new MotorSpec("rev_up_80", "REV Robotics", "UltraPlanetary 80:1 (88 RPM)", ActuatorKind.DC_MOTOR, 1918.5, 88.0));
        motors.add(new MotorSpec("rev_up_100", "REV Robotics", "UltraPlanetary 100:1 (61 RPM)", ActuatorKind.DC_MOTOR, 2772.7, 61.0));

        // AndyMark NeveRest
        motors.add(new MotorSpec("neverest_bare", "AndyMark NeveRest", "NeveRest Bare (1:1, 6600 RPM)", ActuatorKind.DC_MOTOR, 28.0, 6600.0));
        motors.add(new MotorSpec("neverest_orb_3_7", "AndyMark NeveRest", "NeveRest Orbital 3.7:1 (1780 RPM)", ActuatorKind.DC_MOTOR, 103.6, 1780.0));
        motors.add(new MotorSpec("neverest_orb_20", "AndyMark NeveRest", "NeveRest Orbital 20:1 (340 RPM)", ActuatorKind.DC_MOTOR, 537.6, 340.0));
        motors.add(new MotorSpec("neverest_20", "AndyMark NeveRest", "NeveRest Classic 20:1 (330 RPM)", ActuatorKind.DC_MOTOR, 560.0, 330.0));
        motors.add(new MotorSpec("neverest_40", "AndyMark NeveRest", "NeveRest Classic 40:1 (160 RPM)", ActuatorKind.DC_MOTOR, 1120.0, 160.0));
        motors.add(new MotorSpec("neverest_60", "AndyMark NeveRest", "NeveRest Classic 60:1 (105 RPM)", ActuatorKind.DC_MOTOR, 1680.0, 105.0));

        // TETRIX
        motors.add(new MotorSpec("tetrix_tn_20", "TETRIX", "TorqueNADO 20:1 (300 RPM)", ActuatorKind.DC_MOTOR, 480.0, 300.0));
        motors.add(new MotorSpec("tetrix_tn_40", "TETRIX", "TorqueNADO 40:1 (150 RPM)", ActuatorKind.DC_MOTOR, 960.0, 150.0));
        motors.add(new MotorSpec("tetrix_tn_60", "TETRIX", "TorqueNADO 60:1 (100 RPM)", ActuatorKind.DC_MOTOR, 1440.0, 100.0));
        motors.add(new MotorSpec("tetrix_max", "TETRIX", "MAX DC Motor (152 RPM)", ActuatorKind.DC_MOTOR, 1440.0, 152.0));

        // Studica / Matrix
        motors.add(new MotorSpec("studica_mav_bare", "Studica / Matrix", "Studica Maverick Bare (6100 RPM)", ActuatorKind.DC_MOTOR, 28.0, 6100.0));
        motors.add(new MotorSpec("studica_mav_61", "Studica / Matrix", "Studica Maverick 61:1 (100 RPM)", ActuatorKind.DC_MOTOR, 1708.0, 100.0));
        motors.add(new MotorSpec("matrix_12v", "Studica / Matrix", "Matrix 12V Motor (200 RPM)", ActuatorKind.DC_MOTOR, 757.12, 200.0));

        // Custom DC Motor
        motors.add(new MotorSpec(CUSTOM_MOTOR_ID, "Custom", "Custom DC Motor", ActuatorKind.DC_MOTOR, 28.0, 6000.0));

        // Continuous Rotation Servos (CR_SERVO)
        motors.add(new MotorSpec("axon_max_cr", "CR Servo", "Axon Max+ CR (100 RPM)", ActuatorKind.CR_SERVO, 0.0, 100.0));
        motors.add(new MotorSpec("axon_mini_cr", "CR Servo", "Axon Mini+ CR (125 RPM)", ActuatorKind.CR_SERVO, 0.0, 125.0));
        motors.add(new MotorSpec("gobilda_2000_torque_cr", "CR Servo", "goBILDA 2000 Torque CR (65 RPM)", ActuatorKind.CR_SERVO, 0.0, 65.0));
        motors.add(new MotorSpec("gobilda_2000_speed_cr", "CR Servo", "goBILDA 2000 Speed CR (150 RPM)", ActuatorKind.CR_SERVO, 0.0, 150.0));
        motors.add(new MotorSpec("gobilda_2000_super_cr", "CR Servo", "goBILDA 2000 Super Speed CR (312 RPM)", ActuatorKind.CR_SERVO, 0.0, 312.0));
        motors.add(new MotorSpec("rev_srs_cr", "CR Servo", "REV Smart Robot Servo CR (92 RPM)", ActuatorKind.CR_SERVO, 0.0, 92.0));
        motors.add(new MotorSpec("studica_mm_cr", "CR Servo", "Studica Multi-Mode Servo CR (75 RPM)", ActuatorKind.CR_SERVO, 0.0, 75.0));
        motors.add(new MotorSpec(CUSTOM_CR_SERVO_ID, "Custom", "Custom CR Servo", ActuatorKind.CR_SERVO, 0.0, 100.0));

        MOTORS = Collections.unmodifiableList(motors);
        Map<String, MotorSpec> motorMap = new LinkedHashMap<>();
        for (MotorSpec spec : motors) {
            motorMap.put(spec.id, spec);
        }
        MOTOR_MAP = Collections.unmodifiableMap(motorMap);

        List<ExternalEncoderSpec> encoders = new ArrayList<>();
        // Quadrature external encoders (read via DcMotorEx port)
        encoders.add(new ExternalEncoderSpec("rev_through_bore_quad", EncoderKind.EXTERNAL_QUAD, "REV Through Bore (8192 CPR)", 8192.0, 0.0));
        encoders.add(new ExternalEncoderSpec("gobilda_odometry_pod", EncoderKind.EXTERNAL_QUAD, "goBILDA 4-Bar / Odometry Pod (2000 CPR)", 2000.0, 0.0));
        encoders.add(new ExternalEncoderSpec("gobilda_rotary_2000", EncoderKind.EXTERNAL_QUAD, "goBILDA Rotary / Pinpoint Pod (2000 CPR)", 2000.0, 0.0));
        encoders.add(new ExternalEncoderSpec("srx_mag_quad", EncoderKind.EXTERNAL_QUAD, "CTRE SRX Mag Encoder (4096 CPR)", 4096.0, 0.0));
        encoders.add(new ExternalEncoderSpec("us_digital_e4t", EncoderKind.EXTERNAL_QUAD, "US Digital E4T (1440 CPR)", 1440.0, 0.0));
        encoders.add(new ExternalEncoderSpec("us_digital_e8t", EncoderKind.EXTERNAL_QUAD, "US Digital E8T-360 (1440 CPR)", 1440.0, 0.0));
        encoders.add(new ExternalEncoderSpec("us_digital_s4t", EncoderKind.EXTERNAL_QUAD, "US Digital S4T (1440 CPR)", 1440.0, 0.0));
        encoders.add(new ExternalEncoderSpec("andymark_e4p", EncoderKind.EXTERNAL_QUAD, "AndyMark E4P-250 (1000 CPR)", 1000.0, 0.0));
        encoders.add(new ExternalEncoderSpec("bourns_1024", EncoderKind.EXTERNAL_QUAD, "Bourns EMS22Q (1024 CPR)", 1024.0, 0.0));
        encoders.add(new ExternalEncoderSpec(CUSTOM_QUAD_ENCODER_ID, EncoderKind.EXTERNAL_QUAD, "Custom Quadrature Encoder", 8192.0, 0.0));

        // Analog absolute encoders (read via AnalogInput 0-3.3V)
        encoders.add(new ExternalEncoderSpec("rev_through_bore_analog", EncoderKind.EXTERNAL_ANALOG, "REV Through Bore Analog (0-3.3V)", 0.0, 3.3));
        encoders.add(new ExternalEncoderSpec("axon_analog", EncoderKind.EXTERNAL_ANALOG, "Axon Servo Analog Feedback (0-3.3V)", 0.0, 3.3));
        encoders.add(new ExternalEncoderSpec("us_digital_ma3", EncoderKind.EXTERNAL_ANALOG, "US Digital MA3 Analog (0-3.3V)", 0.0, 3.3));
        encoders.add(new ExternalEncoderSpec("analog_pot", EncoderKind.EXTERNAL_ANALOG, "Analog Potentiometer (0-3.3V)", 0.0, 3.3));
        encoders.add(new ExternalEncoderSpec(CUSTOM_ANALOG_ENCODER_ID, EncoderKind.EXTERNAL_ANALOG, "Custom Analog Absolute (0-3.3V)", 0.0, 3.3));

        EXTERNAL_ENCODERS = Collections.unmodifiableList(encoders);
        Map<String, ExternalEncoderSpec> encMap = new LinkedHashMap<>();
        for (ExternalEncoderSpec spec : encoders) {
            encMap.put(spec.id, spec);
        }
        ENCODER_MAP = Collections.unmodifiableMap(encMap);
    }

    private CotsHardwareCatalog() {
    }

    public static List<MotorSpec> getMotors() {
        return MOTORS;
    }

    public static MotorSpec getMotorById(String id) {
        return id != null ? MOTOR_MAP.get(id) : null;
    }

    public static List<ExternalEncoderSpec> getExternalEncoders() {
        return EXTERNAL_ENCODERS;
    }

    public static ExternalEncoderSpec getExternalEncoderById(String id) {
        return id != null ? ENCODER_MAP.get(id) : null;
    }

    public static JsonObject toCatalogJson() {
        JsonObject root = new JsonObject();
        JsonArray motorsArr = new JsonArray();
        for (MotorSpec spec : MOTORS) {
            motorsArr.add(spec.toJson());
        }
        root.add("motors", motorsArr);

        JsonArray encArr = new JsonArray();
        for (ExternalEncoderSpec spec : EXTERNAL_ENCODERS) {
            encArr.add(spec.toJson());
        }
        root.add("externalEncoders", encArr);

        JsonArray mechsArr = new JsonArray();
        for (MechanismType mt : MechanismType.values()) {
            JsonObject m = new JsonObject();
            m.addProperty("id", mt.name());
            m.addProperty("displayName", mt.getDisplayName());
            m.addProperty("isPosition", mt.isPositionMechanism());
            m.addProperty("defaultUnit", mt.getDefaultUnit().name());
            JsonArray units = new JsonArray();
            for (MechanismUnit u : mt.getAllowedUnits()) {
                JsonObject uo = new JsonObject();
                uo.addProperty("id", u.name());
                uo.addProperty("symbol", u.getSymbol());
                uo.addProperty("isLinear", u.isLinear());
                uo.addProperty("isAngular", u.isAngular());
                units.add(uo);
            }
            m.add("allowedUnits", units);
            mechsArr.add(m);
        }
        root.add("mechanisms", mechsArr);
        return root;
    }
}
