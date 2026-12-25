package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.ShotPreset;
import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.GamepadEdges;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.GamepadEdges.Button;

/**
 * SHOOTER TEST  (gamepad 1) - turret + flywheel + hood together, using the gains and calibration from ShooterConfig.
 * Tune each part first with TurretTest / FlywheelTest / HoodTest, copy the numbers into ShooterConfig, then use this.
 *
 *   Left stick X   jog turret (closed loop)      Y          turret back to 0 deg
 *   A              flywheel on / off             dpad U/D   flywheel target RPM +/-50
 *   LB / RB        previous / next preset        dpad L/R   hood angle -/+ 1 deg
 *   BACK           stop everything               LT / RT    held: x0.1 / x10 on the dpad steps
 *
 * "READY TO SHOOT" appears once the turret is on target, the flywheel is at speed and the hood has settled.
 */
@TeleOp(name = "Shooter Test", group = "Shooter Tests")
public class ShooterTest extends OpMode {

    private static final double JOG_RATE_DEG_PER_SEC = 90.0;
    private static final double STICK_DEADBAND = 0.05;
    private static final double RPM_STEP = 50.0;
    private static final double HOOD_STEP_DEG = 1.0;

    private ShooterSystem shooter;
    private GamepadEdges edges;
    private int presetIndex = 0;
    private double lastLoopSec = 0.0, loopHz = 0.0;

    @Override
    public void init() {
        ShooterTools.enableBulkReads(hardwareMap);
        shooter = new ShooterSystem(hardwareMap);   // turret zeroed here: 0 deg = position at INIT
        edges = new GamepadEdges(gamepad1);
        telemetry.setMsTransmissionInterval(50);
    }

    @Override
    public void init_loop() {
        shooter.turret.update();    // OFF mode: read-only
        shooter.flywheel.update();  // OFF mode: read-only
        telemetry.addLine("=== SHOOTER TEST: INIT ===");
        telemetry.addLine("Center the turret before pressing INIT (0 deg = center).");
        telemetry.addData("Turret angle", "%.1f deg", shooter.turret.getAngleDeg());
        telemetry.addData("Battery", "%.2f V", shooter.flywheel.getVoltage());
        addControlsHelp();
    }

    @Override
    public void start() {
        shooter.start();                                              // turret holds position
        shooter.applyPreset(ShooterConfig.PRESETS[presetIndex]);     // hood moves, RPM armed (flywheel still off)
        lastLoopSec = ShooterTools.seconds();
    }

    @Override
    public void loop() {
        double now = ShooterTools.seconds();
        double dt = now - lastLoopSec;
        lastLoopSec = now;
        if (dt > 0) loopHz += 0.1 * (1.0 / dt - loopHz);

        edges.update();
        handleInput(dt);
        shooter.update();
        showTelemetry();
    }

    @Override
    public void stop() {
        shooter.stopAll();
    }

    // ------------------------------------------------------------------ input

    private void handleInput(double dt) {
        double scale = edges.stepScale();

        if (edges.pressed(Button.BACK)) {
            shooter.stopAll();
            shooter.turret.holdPosition();   // re-arm the turret hold after the stop
        }

        // Turret
        double stick = ShooterTools.deadband(gamepad1.left_stick_x, STICK_DEADBAND);
        if (stick != 0.0) {
            double rate = Math.min(JOG_RATE_DEG_PER_SEC, 0.8 * Turret.maxTurretSpeedDegPerSec());
            shooter.jogTurret(stick * rate * dt);
        }
        if (edges.pressed(Button.Y)) shooter.setTurretAngle(0.0);

        // Flywheel
        if (edges.pressed(Button.A)) shooter.setFlywheelEnabled(!shooter.isFlywheelEnabled());
        if (edges.pressed(Button.DPAD_UP)) shooter.setFlywheelRpm(shooter.getDesiredRpm() + RPM_STEP * scale);
        if (edges.pressed(Button.DPAD_DOWN)) shooter.setFlywheelRpm(shooter.getDesiredRpm() - RPM_STEP * scale);

        // Hood
        if (edges.pressed(Button.DPAD_RIGHT)) shooter.setHoodAngle(shooter.hood.getTargetAngleDeg() + HOOD_STEP_DEG * scale);
        if (edges.pressed(Button.DPAD_LEFT)) shooter.setHoodAngle(shooter.hood.getTargetAngleDeg() - HOOD_STEP_DEG * scale);

        // Presets
        int n = ShooterConfig.PRESETS.length;
        if (edges.pressed(Button.RIGHT_BUMPER)) {
            presetIndex = (presetIndex + 1) % n;
            shooter.applyPreset(ShooterConfig.PRESETS[presetIndex]);
        }
        if (edges.pressed(Button.LEFT_BUMPER)) {
            presetIndex = (presetIndex - 1 + n) % n;
            shooter.applyPreset(ShooterConfig.PRESETS[presetIndex]);
        }
    }

    // ------------------------------------------------------------------ telemetry

    private void showTelemetry() {
        telemetry.addLine("=== SHOOTER TEST ===");
        telemetry.addLine((shooter.isReadyToShoot() ? ">>> " : "... ") + shooter.getReadyStatus() + "   (" + Math.round(loopHz) + " Hz)");

        String turretWarning = shooter.turret.getWarning();
        String flywheelWarning = shooter.flywheel.getWarning();
        if (turretWarning != null) telemetry.addLine("!! TURRET: " + turretWarning);
        if (flywheelWarning != null) telemetry.addLine("!! FLYWHEEL: " + flywheelWarning);
        if (shooter.turret.isLimitCut()) telemetry.addLine("!! TURRET at travel limit");

        ShotPreset preset = ShooterConfig.PRESETS[presetIndex];
        telemetry.addData("Preset", "%d/%d  %s  (%.0f RPM, hood %.0f deg)", presetIndex + 1, ShooterConfig.PRESETS.length,
                preset.name, preset.flywheelRpm, preset.hoodAngleDeg);

        telemetry.addLine("--- Turret ---");
        telemetry.addData("Target / Angle", "%.1f / %.1f deg   (limits %.0f..%.0f)", shooter.turret.getTargetDeg(),
                shooter.turret.getAngleDeg(), TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG);
        telemetry.addData("Error / on target", "%+.2f deg / %s", shooter.turret.getErrorDeg(), shooter.turret.isAtTarget() ? "YES" : "no");
        telemetry.addData("Power", "%+.3f", shooter.turret.getAppliedPower());

        telemetry.addLine("--- Flywheel ---");
        telemetry.addData("Enabled", shooter.isFlywheelEnabled() ? "ON" : "off");
        telemetry.addData("Target / Actual", "%.0f / %.0f RPM", shooter.isFlywheelEnabled() ? shooter.flywheel.getTargetRpm() : shooter.getDesiredRpm(),
                shooter.flywheel.getRpm());
        telemetry.addData("Error / at speed", "%+.0f RPM / %s", shooter.flywheel.getErrorRpm(), shooter.flywheel.isReady() ? "YES" : "no");
        telemetry.addData("Power / Battery", "%.3f / %.2f V", shooter.flywheel.getAppliedPower(), shooter.flywheel.getVoltage());

        telemetry.addLine("--- Hood ---");
        telemetry.addData("Angle target", "%.1f deg  (range %.1f..%.1f)", shooter.hood.getTargetAngleDeg(),
                shooter.hood.getMinAngleDeg(), shooter.hood.getMaxAngleDeg());
        telemetry.addData("Servo pos / settled", "%.3f / %s", shooter.hood.getCommandedPosition(), shooter.hood.isSettled() ? "YES" : "moving");
    }

    private void addControlsHelp() {
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("L-stick X = jog turret | Y = turret to 0 | A = flywheel on/off");
        telemetry.addLine("dpad U/D = RPM +/-50 | dpad L/R = hood +/-1 deg | LB/RB = preset prev/next");
        telemetry.addLine("BACK = stop all (then re-holds turret) | LT x0.1 / RT x10 on the steps");
    }
}
