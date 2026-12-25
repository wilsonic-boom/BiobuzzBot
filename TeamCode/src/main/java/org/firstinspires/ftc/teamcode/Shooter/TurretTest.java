package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.GamepadEdges;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.GamepadEdges.Button;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.LiveTuner;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.StepResponseTracker;

/**
 * TURRET TEST  (gamepad 1)
 *
 * Checks directions, limits and lets you tune the position PIDF.
 *
 *  FIRST RUN CHECKLIST
 *   1. Center the turret, press INIT (this zeroes the angle). In INIT, turn it by hand and confirm the angle changes.
 *   2. Press BACK to go to MANUAL mode, push the stick gently. Angle should go + for stick right.
 *      If a warning appears, fix the matching *_REVERSED flag in ShooterConfig.TurretConfig.
 *   3. In MANUAL, press X to drive servo A only / servo B only / both - each should move the turret the same way.
 *   4. Back to POSITION mode (BACK) and tune: ping-pong (A) shows rise time / overshoot / settle time.
 */
@TeleOp(name = "Turret Test", group = "Shooter Tests")
public class TurretTest extends OpMode {

    // ---- test settings ----
    private static final double JOG_RATE_DEG_PER_SEC = 90.0;
    private static final double STICK_DEADBAND = 0.05;
    private static final double PRESET_DEG = 90.0;
    private static final double JOG_BUTTON_DEG = 10.0;
    private static final double PING_PONG_DEG = 90.0;
    private static final double PING_PONG_PAUSE_SEC = 0.75;
    private static final double PING_PONG_TIMEOUT_SEC = 5.0;
    private static final double STEP_DETECT_DEG = 3.0;

    // tuner indices
    private static final int KP = 0, KI = 1, KD = 2, KS = 3, MAX_POWER = 4;

    private Turret turret;
    private GamepadEdges edges;
    private LiveTuner tuner;
    private final StepResponseTracker step = new StepResponseTracker(0.3);

    private boolean pingPong = false;
    private int pingDir = 1;
    private double pingStartedAt = 0.0, pingReachedAt = -1.0;
    private double lastTarget = Double.NaN;
    private double lastLoopSec = 0.0, loopHz = 0.0;

    @Override
    public void init() {
        ShooterTools.enableBulkReads(hardwareMap);
        turret = new Turret(hardwareMap);          // also zeroes the angle: 0 deg = position at INIT
        edges = new GamepadEdges(gamepad1);

        tuner = new LiveTuner()
                .add("kP", TurretConfig.kP, 0.001, 0.0, 1.0, 5)
                .add("kI", TurretConfig.kI, 0.0001, 0.0, 1.0, 5)
                .add("kD", TurretConfig.kD, 0.0002, 0.0, 1.0, 5)
                .add("kS", TurretConfig.kS, 0.005, 0.0, 0.5, 4)
                .add("maxPower", TurretConfig.MAX_POWER, 0.05, 0.05, 1.0, 3);

        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("Turret initialised. Angle zeroed at current position.");
    }

    @Override
    public void init_loop() {
        turret.update(); // mode is OFF so this only READS the encoder - nothing moves
        telemetry.addLine("=== TURRET TEST: INIT ===");
        telemetry.addData("Angle (turn by hand to check)", "%.2f deg   [%d ticks]", turret.getAngleDeg(), turret.getEncoderTicks());
        telemetry.addData("Limits", "%.0f .. %.0f deg", TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG);
        telemetry.addData("Gear ratios", "servo %.0f:%.0f (x%.2f), encoder %.0f:%.0f",
                TurretConfig.SERVO_GEAR_TEETH, TurretConfig.TURRET_GEAR_TEETH, Turret.servoToTurretRatio(),
                TurretConfig.ENCODER_GEAR_TEETH, TurretConfig.TURRET_GEAR_TEETH);
        telemetry.addData("Max theoretical slew", "%.0f deg/s", Turret.maxTurretSpeedDegPerSec());
        addControlsHelp();
    }

    @Override
    public void start() {
        turret.holdPosition();
        lastLoopSec = ShooterTools.seconds();
    }

    @Override
    public void loop() {
        double now = ShooterTools.seconds();
        double dt = now - lastLoopSec;
        lastLoopSec = now;
        if (dt > 0) loopHz += 0.1 * (1.0 / dt - loopHz);

        edges.update();
        handleTuning();
        handleControls(dt, now);

        turret.update();

        updatePingPong(now);
        updateStepTracker(now);
        showTelemetry();
    }

    @Override
    public void stop() {
        turret.stop();
    }

    // ------------------------------------------------------------------ input

    private void handleTuning() {
        double scale = edges.stepScale();
        if (edges.pressed(Button.DPAD_LEFT)) tuner.selectPrev();
        if (edges.pressed(Button.DPAD_RIGHT)) tuner.selectNext();
        if (edges.pressed(Button.LEFT_BUMPER)) tuner.adjustSelected(-1, scale);
        if (edges.pressed(Button.RIGHT_BUMPER)) tuner.adjustSelected(+1, scale);

        turret.setGains(tuner.get(KP), tuner.get(KI), tuner.get(KD), tuner.get(KS));
        turret.setMaxPower(tuner.get(MAX_POWER));
    }

    private void handleControls(double dt, double now) {
        double scale = edges.stepScale();

        // Re-zero: press both stick buttons (turret must be centered!)
        if ((edges.pressed(Button.LEFT_STICK_BUTTON) && edges.held(Button.RIGHT_STICK_BUTTON))
                || (edges.pressed(Button.RIGHT_STICK_BUTTON) && edges.held(Button.LEFT_STICK_BUTTON))) {
            pingPong = false;
            turret.zeroAngle();
            turret.holdPosition();
        }

        // Switch between closed-loop and manual
        if (edges.pressed(Button.BACK)) {
            pingPong = false;
            if (turret.getMode() == Turret.Mode.MANUAL) turret.holdPosition();
            else turret.setManualPower(0.0);
        }

        double stick = ShooterTools.deadband(gamepad1.left_stick_x, STICK_DEADBAND);

        if (turret.getMode() == Turret.Mode.MANUAL) {
            turret.setManualPower(stick);
            if (edges.pressed(Button.X)) turret.cycleDriveSelect();
            return;
        }

        // ---- POSITION mode ----
        if (stick != 0.0) {
            pingPong = false;
            double rate = Math.min(JOG_RATE_DEG_PER_SEC, 0.8 * Turret.maxTurretSpeedDegPerSec());
            turret.jogTarget(stick * rate * dt);
        }
        if (edges.pressed(Button.X)) goTo(-PRESET_DEG);
        if (edges.pressed(Button.Y)) goTo(0.0);
        if (edges.pressed(Button.B)) goTo(+PRESET_DEG);
        if (edges.pressed(Button.DPAD_UP)) { pingPong = false; turret.jogTarget(+JOG_BUTTON_DEG * scale); }
        if (edges.pressed(Button.DPAD_DOWN)) { pingPong = false; turret.jogTarget(-JOG_BUTTON_DEG * scale); }

        if (edges.pressed(Button.A)) {
            pingPong = !pingPong;
            if (pingPong) {
                pingDir = +1;
                pingReachedAt = -1.0;
                pingStartedAt = now;
                turret.setTargetAngle(pingDir * PING_PONG_DEG);
            }
        }
    }

    private void goTo(double deg) {
        pingPong = false;
        turret.setTargetAngle(deg);
    }

    /** Repeated +/- step moves: the best way to see the effect of each gain. */
    private void updatePingPong(double now) {
        if (!pingPong || turret.getMode() != Turret.Mode.POSITION) return;

        if (turret.isAtTarget()) {
            if (pingReachedAt < 0) pingReachedAt = now;
        } else {
            pingReachedAt = -1.0;
        }

        boolean pausedLongEnough = pingReachedAt >= 0 && now - pingReachedAt >= PING_PONG_PAUSE_SEC;
        boolean timedOut = now - pingStartedAt >= PING_PONG_TIMEOUT_SEC;
        if (pausedLongEnough || timedOut) {
            pingDir = -pingDir;
            pingReachedAt = -1.0;
            pingStartedAt = now;
            turret.setTargetAngle(pingDir * PING_PONG_DEG);
        }
    }

    private void updateStepTracker(double now) {
        if (turret.getMode() != Turret.Mode.POSITION) {
            lastTarget = Double.NaN;
            return;
        }
        double target = turret.getTargetDeg();
        if (!Double.isNaN(lastTarget) && Math.abs(target - lastTarget) > STEP_DETECT_DEG) {
            step.begin(target, turret.getAngleDeg(), now);
        }
        lastTarget = target;
        step.update(turret.getAngleDeg(), now, TurretConfig.POSITION_TOLERANCE_DEG);
    }

    // ------------------------------------------------------------------ telemetry

    private void showTelemetry() {
        Turret.Mode mode = turret.getMode();
        telemetry.addLine("=== TURRET TEST ===");
        telemetry.addData("Mode", "%s%s  (%.0f Hz)", mode, pingPong ? "  [PING-PONG +/-" + (int) PING_PONG_DEG + "]" : "", loopHz);

        String warning = turret.getWarning();
        if (warning != null) telemetry.addLine("!! " + warning);
        if (turret.isLimitCut()) telemetry.addLine("!! TRAVEL LIMIT REACHED - power cut in that direction");

        telemetry.addLine("--- Position ---");
        if (mode == Turret.Mode.POSITION) {
            telemetry.addData("Target", "%.1f deg", turret.getTargetDeg());
        }
        telemetry.addData("Angle", "%.2f deg   (limits %.0f..%.0f)", turret.getAngleDeg(), TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG);
        if (mode == Turret.Mode.POSITION) {
            telemetry.addData("Error", "%+.2f deg   at target: %s", turret.getErrorDeg(), turret.isAtTarget() ? "YES" : "no");
        }
        telemetry.addData("Velocity", "%+.1f deg/s", turret.getVelocityDegPerSec());

        telemetry.addLine("--- Output ---");
        telemetry.addData("Power -> servos", "%+.3f   (max %.2f, drive: %s)", turret.getAppliedPower(), turret.getMaxPower(), turret.getDriveSelect());
        if (mode == Turret.Mode.POSITION) {
            telemetry.addData("P / I / D / kS", "%+.3f / %+.3f / %+.3f / %+.3f",
                    turret.getPid().getPTerm(), turret.getPid().getITerm(), turret.getPid().getDTerm(), turret.getPid().getFTerm());
        }

        telemetry.addLine("--- Mechanics ---");
        telemetry.addData("Encoder ticks", turret.getEncoderTicks());
        telemetry.addData("Servo shaft equiv.", "%.1f deg each (ratio %.0f:%.0f)", Turret.turretDegToServoDeg(turret.getAngleDeg()),
                TurretConfig.SERVO_GEAR_TEETH, TurretConfig.TURRET_GEAR_TEETH);

        telemetry.addLine("--- Last step response ---");
        if (step.isActive()) {
            telemetry.addData("Rise (90%)", "%s s", ShooterTools.fmt(step.getRiseTime(), "%.2f"));
            telemetry.addData("Overshoot", "%.2f deg (%.1f%%)", step.getOvershoot(), step.getOvershootPercent());
            telemetry.addData("Settled in", "%s s", ShooterTools.fmt(step.getSettleTime(), "%.2f"));
        } else {
            telemetry.addLine("(make a move > 3 deg, or press A for ping-pong)");
        }

        tuner.addTelemetry(telemetry);
        telemetry.addLine("COPY -> " + tuner.toCodeString());
        telemetry.addLine("Controls: see INIT screen. BACK = manual/position");
    }

    private void addControlsHelp() {
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("POSITION: L-stick X jog | X/Y/B = -90/0/+90 | dpad U/D = +/-10 | A = ping-pong");
        telemetry.addLine("MANUAL:   L-stick X = power | X = cycle servo A/B/both");
        telemetry.addLine("BACK = switch mode | both stick buttons = re-zero here");
        telemetry.addLine("Tuning: dpad L/R select, LB/RB -/+, LT x0.1, RT x10 (also scales dpad U/D)");
    }
}
