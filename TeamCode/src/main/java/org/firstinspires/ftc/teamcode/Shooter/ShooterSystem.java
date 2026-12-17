package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.ShotPreset;

/**
 * Turret + Flywheel + Hood bundled into one object with a tiny API:
 *
 *     shooter.setTurretAngle(30);   shooter.setHoodAngle(45);   shooter.setFlywheelRpm(1500);
 *     shooter.setFlywheelEnabled(true);
 *     ...every loop:   shooter.update();   if (shooter.isReadyToShoot()) { feed a ball }
 *
 * The three subsystems are public so OpModes can still reach into them for telemetry or fine control.
 */
public class ShooterSystem {
    public final Turret turret;
    public final Flywheel flywheel;
    public final Hood hood;

    private boolean flywheelEnabled = false;
    private double desiredRpm = 0.0;

    public ShooterSystem(HardwareMap hw) {
        turret = new Turret(hw);
        flywheel = new Flywheel(hw);
        hood = new Hood(hw);
    }

    /** Call from start(): turns the turret loop on, holding wherever it is. */
    public void start() {
        turret.holdPosition();
    }

    /** Call once per loop(). */
    public void update() {
        turret.update();
        flywheel.update();
        // The hood servo needs no periodic update.
    }

    // ------------------------------------------------------------------ setters

    public void setTurretAngle(double deg) { turret.setTargetAngle(deg); }

    public void jogTurret(double deltaDeg) { turret.jogTarget(deltaDeg); }

    public void setHoodAngle(double deg) { hood.setAngle(deg); }

    /** Sets the RPM to use whenever the flywheel is enabled (spins immediately if it already is). */
    public void setFlywheelRpm(double rpm) {
        desiredRpm = Range.clip(rpm, 0.0, Flywheel.maxRpm());
        if (flywheelEnabled) flywheel.setTargetRpm(desiredRpm);
    }

    public void setFlywheelEnabled(boolean enabled) {
        flywheelEnabled = enabled;
        if (enabled) flywheel.setTargetRpm(desiredRpm);
        else flywheel.stop();
    }

    public void applyPreset(ShotPreset preset) {
        setFlywheelRpm(preset.flywheelRpm);
        setHoodAngle(preset.hoodAngleDeg);
    }

    /** Stops the flywheel and the turret; the hood keeps its last position. */
    public void stopAll() {
        flywheelEnabled = false;
        flywheel.stop();
        turret.stop();
    }

    // ------------------------------------------------------------------ state

    public boolean isFlywheelEnabled() { return flywheelEnabled; }
    public double getDesiredRpm() { return desiredRpm; }

    public boolean isReadyToShoot() {
        return flywheelEnabled && turret.isAtTarget() && flywheel.isReady() && hood.isSettled();
    }

    /** "READY" or a list of what we are still waiting on. */
    public String getReadyStatus() {
        if (isReadyToShoot()) return "READY TO SHOOT";
        StringBuilder sb = new StringBuilder("waiting on:");
        if (!flywheelEnabled) sb.append(" [flywheel off]");
        else if (!flywheel.isReady()) sb.append(" [flywheel speed]");
        if (!turret.isAtTarget()) sb.append(" [turret]");
        if (!hood.isSettled()) sb.append(" [hood]");
        return sb.toString();
    }
}
