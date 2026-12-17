package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.FlywheelConfig;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.PIDFController;

/**
 * Two motors, pulleyed to one flywheel, held at a target RPM (measured AT THE FLYWHEEL).
 *
 *   power = ( kV * targetRPM  +  kS )  * (nominalVolts / batteryVolts)      <- feed-forward does ~all the work
 *         + kP*error + kI*integral(error) - kD*d(rpm)/dt                      <- feedback cleans up the rest
 *
 * Both motors always get the same power. Power is limited to 0..1 so the loop never "brakes" with reverse power
 * (the flywheel just coasts down, which is gentler on belts and motors).
 *
 * Typical use:   flywheel.setTargetRpm(1500);  ...  flywheel.update();  ...  if (flywheel.isReady()) shoot();
 */
public class Flywheel {
    public enum Mode { OFF, VELOCITY, OPEN_LOOP }

    private final DcMotorEx motorA, motorB;
    private final VoltageSensor voltageSensor;
    private final PIDFController pid = new PIDFController(FlywheelConfig.kP, FlywheelConfig.kI, FlywheelConfig.kD, 0.0);

    private double kV = FlywheelConfig.kV;
    private double kS = FlywheelConfig.kS;

    private Mode mode = Mode.OFF;
    private double targetRpm = 0.0;
    private double openLoopPower = 0.0;

    private double rpmA, rpmB, rawRpm, rpm, lastRpm, accelRpmPerSec;
    private boolean rpmPrimed = false;
    private double appliedPower;
    private double voltage = FlywheelConfig.NOMINAL_VOLTAGE;
    private double voltageScale = 1.0;
    private long lastNanos = 0, lastVoltageNanos = 0;

    private boolean inBand = false;
    private long inBandSinceNanos = 0;

    public Flywheel(HardwareMap hw) {
        motorA = hw.get(DcMotorEx.class, FlywheelConfig.MOTOR_A_NAME);
        motorB = hw.get(DcMotorEx.class, FlywheelConfig.MOTOR_B_NAME);

        motorA.setDirection(FlywheelConfig.MOTOR_A_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motorB.setDirection(FlywheelConfig.MOTOR_B_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{motorA, motorB}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);          // we do our own velocity control
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // let the flywheel coast
        }

        voltageSensor = hw.voltageSensor.iterator().next();
        voltage = voltageSensor.getVoltage();

        pid.setOutputLimits(0.0, 1.0);
        pid.setIntegralLimit(0.3);
        pid.setDerivativeAlpha(0.3);
    }

    // ------------------------------------------------------------------ conversions

    /** Motor encoder ticks/sec -> flywheel RPM. */
    public static double ticksPerSecToFlywheelRpm(double ticksPerSec) {
        return ticksPerSec / FlywheelConfig.TICKS_PER_MOTOR_REV * 60.0
                * (FlywheelConfig.MOTOR_PULLEY_RATIO / FlywheelConfig.FLYWHEEL_PULLEY_RATIO);
    }

    /** Theoretical top flywheel RPM (motor free speed through the pulley ratio). */
    public static double maxRpm() {
        return FlywheelConfig.MOTOR_FREE_SPEED_RPM
                * (FlywheelConfig.MOTOR_PULLEY_RATIO / FlywheelConfig.FLYWHEEL_PULLEY_RATIO);
    }

    // ------------------------------------------------------------------ commands

    /** Closed-loop: hold this flywheel RPM. 0 = coast to a stop. */
    public void setTargetRpm(double rpm) {
        if (mode != Mode.VELOCITY) pid.reset();
        mode = Mode.VELOCITY;
        targetRpm = Range.clip(rpm, 0.0, maxRpm());
    }

    /** Open-loop power 0..1 (used by the test to find kS and kV). */
    public void setOpenLoopPower(double power) {
        if (mode != Mode.OPEN_LOOP) pid.reset();
        mode = Mode.OPEN_LOOP;
        openLoopPower = Range.clip(power, 0.0, 1.0);
        targetRpm = 0.0;
    }

    public void stop() {
        mode = Mode.OFF;
        targetRpm = 0.0;
        openLoopPower = 0.0;
        pid.reset();
        applyPower(0.0);
    }

    public void setGains(double kP, double kI, double kD, double kV, double kS) {
        pid.setGains(kP, kI, kD, 0.0); // kF is refreshed every update() from kV and the battery voltage
        this.kV = kV;
        this.kS = kS;
    }

    // ------------------------------------------------------------------ the control loop

    /** Call once per loop(). */
    public void update() {
        long now = System.nanoTime();
        double dt = (lastNanos == 0) ? 0.0 : (now - lastNanos) * 1e-9;
        lastNanos = now;

        // Battery voltage (read ~10x per second is plenty)
        if (now - lastVoltageNanos > 100_000_000L) {
            voltage = voltageSensor.getVoltage();
            lastVoltageNanos = now;
            voltageScale = (FlywheelConfig.VOLTAGE_COMPENSATION && voltage > 6.0)
                    ? FlywheelConfig.NOMINAL_VOLTAGE / voltage : 1.0;
        }

        // Velocity
        rpmA = ticksPerSecToFlywheelRpm(motorA.getVelocity());
        rpmB = ticksPerSecToFlywheelRpm(motorB.getVelocity());
        rawRpm = FlywheelConfig.USE_BOTH_ENCODERS ? 0.5 * (rpmA + rpmB) : rpmA;
        if (!rpmPrimed) {
            rpm = rawRpm;
            lastRpm = rpm;
            rpmPrimed = true;
        } else {
            rpm += FlywheelConfig.VELOCITY_FILTER_ALPHA * (rawRpm - rpm);
        }
        if (dt > 1e-4) {
            double accel = (rpm - lastRpm) / dt;
            accelRpmPerSec += 0.1 * (accel - accelRpmPerSec);
        }
        lastRpm = rpm;

        // Control law
        double power;
        switch (mode) {
            case VELOCITY:
                if (targetRpm <= 0.0) {
                    power = 0.0;
                    pid.reset();
                } else {
                    pid.kF = kV * voltageScale;
                    power = pid.calculate(targetRpm, rpm, dt, kS * voltageScale);
                }
                break;
            case OPEN_LOOP:
                power = openLoopPower;
                break;
            default:
                power = 0.0;
                break;
        }
        applyPower(power);

        // "At speed" detection (must stay in the band for READY_HOLD_SECONDS)
        boolean nowInBand = mode == Mode.VELOCITY && targetRpm > 0.0
                && Math.abs(targetRpm - rpm) <= getReadyToleranceRpm();
        if (nowInBand && !inBand) inBandSinceNanos = now;
        inBand = nowInBand;
    }

    private void applyPower(double power) {
        appliedPower = power;
        motorA.setPower(power);
        motorB.setPower(power);
    }

    // ------------------------------------------------------------------ state

    public Mode getMode() { return mode; }
    public double getTargetRpm() { return targetRpm; }
    public double getRpm() { return rpm; }
    public double getRpmA() { return rpmA; }
    public double getRpmB() { return rpmB; }
    public double getRawRpm() { return rawRpm; }
    public double getErrorRpm() { return targetRpm - rpm; }
    public double getAccelerationRpmPerSec() { return accelRpmPerSec; }
    public double getAppliedPower() { return appliedPower; }
    public double getVoltage() { return voltage; }
    public double getVoltageScale() { return voltageScale; }
    public PIDFController getPid() { return pid; }

    public double getReadyToleranceRpm() {
        return Math.max(FlywheelConfig.READY_TOLERANCE_RPM, FlywheelConfig.READY_TOLERANCE_PERCENT * targetRpm);
    }

    /** True once the flywheel has been inside the tolerance band for READY_HOLD_SECONDS. */
    public boolean isReady() {
        return inBand && (System.nanoTime() - inBandSinceNanos) * 1e-9 >= FlywheelConfig.READY_HOLD_SECONDS;
    }

    /** Is the speed steady enough to trust a kV measurement? */
    public boolean isSteady() {
        return rpm > 300.0 && Math.abs(accelRpmPerSec) < FlywheelConfig.STEADY_ACCEL_RPM_PER_SEC;
    }

    /**
     * kV estimate from the present open-loop power and speed (valid when steady).
     * Model: power = (kV*rpm + kS) * voltageScale   ->   kV = (power/voltageScale - kS) / rpm
     */
    public double estimateKv() {
        if (mode != Mode.OPEN_LOOP || rpm < 300.0) return Double.NaN;
        return (appliedPower / voltageScale - kS) / rpm;
    }

    /** @return a description of a wiring/direction problem, or null if nothing looks wrong. */
    public String getWarning() {
        if (appliedPower < 0.15) return null;
        if (rpm < -200.0) return "Flywheel spinning BACKWARDS -> flip BOTH MOTOR_x_REVERSED flags";
        if (!FlywheelConfig.USE_BOTH_ENCODERS) return null;

        boolean aMoving = Math.abs(rpmA) > 200.0, bMoving = Math.abs(rpmB) > 200.0;
        if (aMoving && bMoving && Math.signum(rpmA) != Math.signum(rpmB)) {
            return "Motor A and B velocities have OPPOSITE signs -> flip ONE of the MOTOR_x_REVERSED flags";
        }
        double hi = Math.max(Math.abs(rpmA), Math.abs(rpmB));
        double lo = Math.min(Math.abs(rpmA), Math.abs(rpmB));
        if (hi > 500.0 && lo < 0.5 * hi) {
            return String.format(java.util.Locale.US,
                    "Motor speeds differ a lot (A=%.0f, B=%.0f) -> check belt, encoder cable or motor direction", rpmA, rpmB);
        }
        return null;
    }
}
