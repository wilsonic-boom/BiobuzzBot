package org.firstinspires.ftc.teamcode.Shooter;

/**
 * ALL the numbers you will ever want to change for the shooter live in this file:
 * hardware names, directions, gear ratios, limits and the PIDF gains.
 *
 * The test OpModes let you tune the values live; when you are happy, type the final numbers in here.
 * (Fields are plain "public static" so you can add FTC Dashboard's @Config later with no other changes.)
 */
public final class ShooterConfig {
    private ShooterConfig() {}

    // =====================================================================================
    //  TURRET  -  2 goBILDA 2000-series dual-mode servos (300 deg) running in CONTINUOUS mode,
    //             geared 40:100, + 1 external encoder geared 20:100
    // =====================================================================================
    public static final class TurretConfig {
        private TurretConfig() {}

        // ---- Hardware map names (must match the Robot Configuration on the Control Hub) ----
        // goBILDA dual-mode servos must be switched to CONTINUOUS mode with the goBILDA Servo Programmer first,
        // then set up in the Robot Configuration as "Continuous Rotation Servo".
        public static String SERVO_A_NAME = "turretServoA";
        public static String SERVO_B_NAME = "turretServoB";
        /** The encoder is read through a MOTOR port, so configure that port as a motor (nothing attached to power). */
        public static String ENCODER_NAME = "turretEncoder";

        // ---- Directions. Positive turret angle = positive servo power. Fix with the test OpMode warnings. ----
        public static boolean SERVO_A_REVERSED = false;
        public static boolean SERVO_B_REVERSED = false;       // flip if the servos fight each other
        public static boolean ENCODER_REVERSED = false;       // flip if "+power" makes the angle go negative

        // ---- Gear ratios (teeth). Change these and everything else follows. ----
        /** Teeth on the gear attached to each servo. */
        public static double SERVO_GEAR_TEETH = 40;
        /** Teeth on the gear attached to the encoder. */
        public static double ENCODER_GEAR_TEETH = 20;
        /** Teeth on the big turret gear that both of the above mesh with. */
        public static double TURRET_GEAR_TEETH = 100;

        /** Counts per encoder-shaft revolution as seen by the hub (quadrature). 8192 is typical for
         *  through-bore style encoders - CHECK YOUR ENCODER'S DATASHEET. */
        public static double ENCODER_TICKS_PER_REV = 8192;
        /** Servo no-load speed in RPM - check your exact goBILDA servo's datasheet (torque and speed versions
         *  differ a lot). Only used for info telemetry and to cap the jog speed. */
        public static double SERVO_NO_LOAD_RPM = 50;

        /** goBILDA servos expect a 500-2500 us pulse range (the SDK default is narrower, which loses some
         *  speed/torque). Set SET_SERVO_PWM_RANGE = false if the servos behave strangely. */
        public static boolean SET_SERVO_PWM_RANGE = true;
        public static double SERVO_PWM_MIN_US = 500;
        public static double SERVO_PWM_MAX_US = 2500;

        // ---- Travel limits, measured from where the turret is when you press INIT (0 = start position) ----
        public static double MIN_ANGLE_DEG = -180.0;
        public static double MAX_ANGLE_DEG = 180.0;

        // ---- Position PIDF (output = servo power per degree of error) ----
        public static double kP = 0.015;
        public static double kI = 0.0;
        public static double kD = 0.0008;
        /** Static-friction feed-forward: smallest power that gets the turret moving. Applied in direction of error. */
        public static double kS = 0.04;
        /** Servo power is clamped to +/- this. Start LOW (0.3-0.6) when first testing! */
        public static double MAX_POWER = 0.6;
        public static double DERIVATIVE_FILTER_ALPHA = 0.5;

        public static double POSITION_TOLERANCE_DEG = 1.0;
        public static double VELOCITY_TOLERANCE_DEG_PER_SEC = 10.0;
    }

    // =====================================================================================
    //  FLYWHEEL  -  2 goBILDA 5203 (Yellow Jacket) motors, pulleyed to the flywheel at 1 : 3
    // =====================================================================================
    public static final class FlywheelConfig {
        private FlywheelConfig() {}

        public static String MOTOR_A_NAME = "flywheelA";
        public static String MOTOR_B_NAME = "flywheelB";
        /** Usually the two motors face each other, so one is reversed. The test warns you if they fight. */
        public static boolean MOTOR_A_REVERSED = false;
        public static boolean MOTOR_B_REVERSED = true;
        /** If only motor A has its encoder plugged in, set this to false. */
        public static boolean USE_BOTH_ENCODERS = true;

        /** Encoder ticks per MOTOR output-shaft revolution and free speed.
         *  Defaults are for the 1:1 bare-motor goBILDA 5203-2402-0001 (6000 RPM, 28 ticks/rev).
         *  If yours has a gearbox, use its output-shaft numbers (e.g. 5203-2402-0003 -> 3.7:1, 1620 RPM, 103.8 ticks/rev). */
        public static double TICKS_PER_MOTOR_REV = 28;
        public static double MOTOR_FREE_SPEED_RPM = 6000;
        /** Pulley ratio, motor : flywheel = 1 : 3  ->  flywheelRPM = motorRPM * MOTOR_PULLEY_RATIO / FLYWHEEL_PULLEY_RATIO
         *  (so 6000 RPM at the motor = 2000 RPM at the flywheel). You can use tooth counts instead (e.g. 20 and 60).
         *  If your flywheel actually spins FASTER than the motor, swap the two numbers. */
        public static double MOTOR_PULLEY_RATIO = 1;
        public static double FLYWHEEL_PULLEY_RATIO = 3;

        // ---- Velocity PIDF. Units: RPM at the FLYWHEEL. Output = motor power 0..1 ----
        public static double kP = 0.0008;
        public static double kI = 0.0;
        public static double kD = 0.0;
        /** Feed-forward: power per RPM (starting guess is 1.1 / theoretical max RPM; tune with the test). */
        public static double kV = 1.1 / (MOTOR_FREE_SPEED_RPM * MOTOR_PULLEY_RATIO / FLYWHEEL_PULLEY_RATIO);
        /** Static feed-forward: power needed just to overcome friction. */
        public static double kS = 0.02;

        /** Scales the feed-forward by NOMINAL_VOLTAGE / battery voltage so shots stay consistent as the battery drains. */
        public static boolean VOLTAGE_COMPENSATION = true;
        public static double NOMINAL_VOLTAGE = 12.0;

        /** 1.0 = raw velocity, smaller = smoother (but laggier) velocity estimate. */
        public static double VELOCITY_FILTER_ALPHA = 0.5;

        // ---- "Ready to shoot" detection ----
        public static double READY_TOLERANCE_RPM = 40;
        public static double READY_TOLERANCE_PERCENT = 0.02;   // whichever of the two is larger is used
        public static double READY_HOLD_SECONDS = 0.20;        // must stay in tolerance this long
        /** Below this |acceleration| the speed is considered steady (used by the kV capture helper). */
        public static double STEADY_ACCEL_RPM_PER_SEC = 150;
    }

    // =====================================================================================
    //  HOOD  -  1 positional servo, linear map between two calibration points
    // =====================================================================================
    public static final class HoodConfig {
        private HoodConfig() {}

        public static String SERVO_NAME = "hoodServo";
        public static boolean SERVO_REVERSED = false;

        // ---- Two calibration points: servo position <-> real hood angle you measured there ----
        public static double START_POS = 0.20;          // servo position (0..1) at the START of the hood's range
        public static double END_POS = 0.80;            // servo position (0..1) at the END of the hood's range
        public static double START_ANGLE_DEG = 20.0;    // measured hood angle when the servo is at START_POS
        public static double END_ANGLE_DEG = 60.0;      // measured hood angle when the servo is at END_POS

        /** Absolute safety clamp on whatever position is sent to the servo. */
        public static double POS_MIN_LIMIT = 0.0;
        public static double POS_MAX_LIMIT = 1.0;
        /** Time the servo needs to sweep its full 0..1 range (used only to estimate "settled"). */
        public static double FULL_TRAVEL_SECONDS = 0.5;
    }

    // =====================================================================================
    //  SHOT PRESETS (used by ShooterTest; flywheel max is 2000 RPM with the 1:3 pulleys; hood angles must be inside the calibrated range)
    // =====================================================================================
    public static final class ShotPreset {
        public final String name;
        public final double flywheelRpm;
        public final double hoodAngleDeg;

        public ShotPreset(String name, double flywheelRpm, double hoodAngleDeg) {
            this.name = name;
            this.flywheelRpm = flywheelRpm;
            this.hoodAngleDeg = hoodAngleDeg;
        }
    }

    public static ShotPreset[] PRESETS = {
            new ShotPreset("Close", 1000, 55),
            new ShotPreset("Mid", 1400, 40),
            new ShotPreset("Far", 1800, 28),
    };
}
