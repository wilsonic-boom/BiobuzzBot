package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.PIDFController;

/**
 * Turret driven by two goBILDA dual-mode servos in continuous mode, position measured by an external encoder.
 *
 * Because continuous servos have no feedback, the encoder angle is the source of truth. A PIDF loop turns
 * "target angle" into a servo power, which is sent identically to both servos (directions are set in the config).
 *
 * The angle is zeroed when this class is constructed (INIT), so 0 deg = wherever the turret is at INIT and it can
 * never be commanded beyond MIN/MAX_ANGLE_DEG (default -180..+180). A hard limit also cuts power if the
 * turret ever physically passes a limit, so the cables can't wrap more than half a turn each way.
 *
 * Typical use:   turret.setTargetAngle(45);  ...  turret.update();   // every loop
 */
public class Turret {
    public enum Mode { OFF, POSITION, MANUAL }
    public enum DriveSelect { BOTH, A_ONLY, B_ONLY }

    private final CRServo servoA, servoB;
    private final DcMotorEx encoder;
    private final PIDFController pid = new PIDFController(TurretConfig.kP, TurretConfig.kI, TurretConfig.kD, 0.0);

    private double kS = TurretConfig.kS;
    private double maxPower = TurretConfig.MAX_POWER;

    private Mode mode = Mode.OFF;
    private DriveSelect driveSelect = DriveSelect.BOTH;
    private double targetDeg = 0.0;
    private double manualPower = 0.0;

    private int encoderTicks;
    private double angleDeg, velocityDegPerSec, appliedPower;
    private boolean limitCut;
    private double directionMismatchSeconds, stallSeconds;
    private long lastNanos = 0;

    public Turret(HardwareMap hw) {
        servoA = hw.get(CRServo.class, TurretConfig.SERVO_A_NAME);
        servoB = hw.get(CRServo.class, TurretConfig.SERVO_B_NAME);
        encoder = hw.get(DcMotorEx.class, TurretConfig.ENCODER_NAME);

        servoA.setDirection(TurretConfig.SERVO_A_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        servoB.setDirection(TurretConfig.SERVO_B_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        encoder.setDirection(TurretConfig.ENCODER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // goBILDA servos use a 500-2500 us pulse range
        if (TurretConfig.SET_SERVO_PWM_RANGE) {
            PwmControl.PwmRange range = new PwmControl.PwmRange(TurretConfig.SERVO_PWM_MIN_US, TurretConfig.SERVO_PWM_MAX_US);
            if (servoA instanceof PwmControl) ((PwmControl) servoA).setPwmRange(range);
            if (servoB instanceof PwmControl) ((PwmControl) servoB).setPwmRange(range);
        }

        pid.setOutputLimits(-maxPower, maxPower);
        pid.setIntegralLimit(0.2);
        pid.setDerivativeAlpha(TurretConfig.DERIVATIVE_FILTER_ALPHA);

        zeroAngle();
    }

    // ------------------------------------------------------------------ conversions (static, config-driven)

    /** Encoder ticks -> turret degrees, using ENCODER_GEAR_TEETH / TURRET_GEAR_TEETH. */
    public static double encoderTicksToTurretDeg(double ticks) {
        return ticks / TurretConfig.ENCODER_TICKS_PER_REV * 360.0
                * (TurretConfig.ENCODER_GEAR_TEETH / TurretConfig.TURRET_GEAR_TEETH);
    }

    /** Turret degrees per 1 degree of servo shaft rotation (default 40/100 = 0.4). */
    public static double servoToTurretRatio() {
        return TurretConfig.SERVO_GEAR_TEETH / TurretConfig.TURRET_GEAR_TEETH;
    }

    /** How many degrees each servo shaft has turned for a given turret angle. */
    public static double turretDegToServoDeg(double turretDeg) {
        return turretDeg / servoToTurretRatio();
    }

    /** Theoretical top turret speed from the servo's no-load RPM and the gear ratio. */
    public static double maxTurretSpeedDegPerSec() {
        return TurretConfig.SERVO_NO_LOAD_RPM * 360.0 / 60.0 * servoToTurretRatio();
    }

    // ------------------------------------------------------------------ commands

    /** Declares the CURRENT physical position to be 0 degrees. */
    public void zeroAngle() {
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        angleDeg = 0.0;
        encoderTicks = 0;
        targetDeg = 0.0;
        pid.reset();
    }

    /** Closed-loop move to an angle (clamped to the travel limits). */
    public void setTargetAngle(double deg) {
        setMode(Mode.POSITION);
        targetDeg = Range.clip(deg, TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG);
    }

    /** Nudge the target (used for joystick jogging). */
    public void jogTarget(double deltaDeg) {
        setTargetAngle(targetDeg + deltaDeg);
    }

    /** Switch to closed-loop and hold wherever the turret is right now. */
    public void holdPosition() {
        setMode(Mode.POSITION);
        targetDeg = Range.clip(angleDeg, TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG);
    }

    /** Open-loop power (still limited by MAX_POWER and the angle limits). Mostly for testing/direction checks. */
    public void setManualPower(double power) {
        setMode(Mode.MANUAL);
        manualPower = Range.clip(power, -1.0, 1.0);
    }

    public void stop() {
        setMode(Mode.OFF);
        applyPower(0.0);
    }

    public void setGains(double kP, double kI, double kD, double kS) {
        pid.setGains(kP, kI, kD, 0.0);
        this.kS = kS;
    }

    public void setMaxPower(double maxPower) {
        this.maxPower = Range.clip(maxPower, 0.0, 1.0);
        pid.setOutputLimits(-this.maxPower, this.maxPower);
    }

    /** Drive only servo A or only servo B (to check each servo's direction against the encoder). */
    public void cycleDriveSelect() {
        DriveSelect[] all = DriveSelect.values();
        driveSelect = all[(driveSelect.ordinal() + 1) % all.length];
    }

    private void setMode(Mode newMode) {
        if (newMode != mode) {
            pid.reset();
            mode = newMode;
        }
    }

    // ------------------------------------------------------------------ the control loop

    /** Call once per loop(). Reads the encoder, runs the control law, and sets the servo powers. */
    public void update() {
        long nowNanos = System.nanoTime();
        double dt = (lastNanos == 0) ? 0.0 : (nowNanos - lastNanos) * 1e-9;
        lastNanos = nowNanos;

        // 1) Sensors
        encoderTicks = encoder.getCurrentPosition();
        angleDeg = encoderTicksToTurretDeg(encoderTicks);
        velocityDegPerSec = encoderTicksToTurretDeg(encoder.getVelocity());

        // 2) Control law
        double power;
        switch (mode) {
            case POSITION: {
                double error = targetDeg - angleDeg;
                double staticFriction = Math.abs(error) > TurretConfig.POSITION_TOLERANCE_DEG ? kS * Math.signum(error) : 0.0;
                power = pid.calculate(targetDeg, angleDeg, dt, staticFriction);
                break;
            }
            case MANUAL:
                power = Range.clip(manualPower, -maxPower, maxPower);
                break;
            default:
                power = 0.0;
                break;
        }

        // 3) Hard travel limits: never push further past a limit
        limitCut = false;
        if (power > 0.0 && angleDeg >= TurretConfig.MAX_ANGLE_DEG) {
            power = 0.0;
            limitCut = true;
        } else if (power < 0.0 && angleDeg <= TurretConfig.MIN_ANGLE_DEG) {
            power = 0.0;
            limitCut = true;
        }

        // 4) Diagnostics
        boolean moving = Math.abs(velocityDegPerSec) > 5.0;
        if (mode == Mode.MANUAL && Math.abs(power) > 0.15 && moving
                && Math.signum(power) != Math.signum(velocityDegPerSec)) {
            directionMismatchSeconds += dt;
        } else {
            directionMismatchSeconds = 0.0;
        }
        if (mode != Mode.OFF && !limitCut && Math.abs(power) > 0.35 && Math.abs(velocityDegPerSec) < 1.0) {
            stallSeconds += dt;
        } else {
            stallSeconds = 0.0;
        }

        // 5) Output
        applyPower(power);
    }

    private void applyPower(double power) {
        appliedPower = power;
        servoA.setPower(driveSelect == DriveSelect.B_ONLY ? 0.0 : power);
        servoB.setPower(driveSelect == DriveSelect.A_ONLY ? 0.0 : power);
    }

    // ------------------------------------------------------------------ state

    public Mode getMode() { return mode; }
    public DriveSelect getDriveSelect() { return driveSelect; }
    public double getTargetDeg() { return targetDeg; }
    public double getAngleDeg() { return angleDeg; }
    public double getErrorDeg() { return targetDeg - angleDeg; }
    public double getVelocityDegPerSec() { return velocityDegPerSec; }
    public double getAppliedPower() { return appliedPower; }
    public double getMaxPower() { return maxPower; }
    public int getEncoderTicks() { return encoderTicks; }
    public boolean isLimitCut() { return limitCut; }
    public PIDFController getPid() { return pid; }

    public boolean isAtTarget() {
        return mode == Mode.POSITION
                && Math.abs(getErrorDeg()) <= TurretConfig.POSITION_TOLERANCE_DEG
                && Math.abs(velocityDegPerSec) <= TurretConfig.VELOCITY_TOLERANCE_DEG_PER_SEC;
    }

    /** @return a human-readable problem description, or null if nothing looks wrong. */
    public String getWarning() {
        if (directionMismatchSeconds > 0.25) {
            return "Turret moves OPPOSITE to the commanded power -> flip ENCODER_REVERSED (or both SERVO_x_REVERSED)";
        }
        if (stallSeconds > 0.6) {
            return "Power applied but turret not moving -> servos fighting? (flip SERVO_B_REVERSED) or mechanical jam";
        }
        return null;
    }
}
