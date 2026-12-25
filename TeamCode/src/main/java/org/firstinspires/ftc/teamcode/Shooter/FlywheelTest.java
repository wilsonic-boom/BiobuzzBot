package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.FlywheelConfig;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.GamepadEdges;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.GamepadEdges.Button;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.LiveTuner;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.StepResponseTracker;

/**
 * FLYWHEEL TEST  (gamepad 1)
 *
 * Calibration recipe (do the steps in order):
 *   1. kS  - OPEN-LOOP mode (B). Press A, then raise power with dpad UP in tiny steps (LT = x0.1).
 *            The power where the flywheel JUST starts turning is kS. Set it with the tuner.
 *   2. kV  - Still OPEN-LOOP: raise power to ~50-70%. When "steady: YES" shows, press X to capture kV
 *            automatically (do it at 2 different powers - the answers should agree).
 *   3. kP  - CLOSED-LOOP (B again). Pick a target with dpad UP/DOWN or Y. With kP = 0 the feed-forward alone
 *            should land within ~5-10%. Raise kP until it settles quickly; if it oscillates, back off.
 *   4. kD  - only if there is overshoot/ringing (tiny values). 5. kI - last, only to remove a steady offset.
 *   6. Check recovery: spin up, then watch the RPM when a ball is fed / the battery sags.
 *   Then copy the "COPY ->" line into ShooterConfig.FlywheelConfig.
 */
@TeleOp(name = "Flywheel Test", group = "Shooter Tests")
public class FlywheelTest extends OpMode {

    private static final double[] TEST_RPMS = {500, 1000, 1500, 2000};
    private static final double DEFAULT_TARGET_RPM = 1200;
    private static final double RPM_STEP = 50;
    private static final double POWER_STEP = 0.05;

    // tuner indices
    private static final int KP = 0, KI = 1, KD = 2, KV = 3, KS = 4;

    private Flywheel flywheel;
    private GamepadEdges edges;
    private LiveTuner tuner;
    private final StepResponseTracker step = new StepResponseTracker(0.4);

    private boolean spinning = false;
    private boolean openLoop = false;
    private double desiredRpm = DEFAULT_TARGET_RPM;
    private double openLoopPower = 0.30;
    private int presetIndex = 0;
    private double lastTarget = 0.0;
    private double lastLoopSec = 0.0, loopHz = 0.0;
    private String lastAction = "";

    @Override
    public void init() {
        ShooterTools.enableBulkReads(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        edges = new GamepadEdges(gamepad1);

        tuner = new LiveTuner()
                .add("kP", FlywheelConfig.kP, 0.0001, 0.0, 0.1, 7)
                .add("kI", FlywheelConfig.kI, 0.00005, 0.0, 0.1, 7)
                .add("kD", FlywheelConfig.kD, 0.000005, 0.0, 0.1, 8)
                .add("kV", FlywheelConfig.kV, 0.00001, 0.0, 0.01, 8)
                .add("kS", FlywheelConfig.kS, 0.005, 0.0, 0.5, 4);

        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("Flywheel initialised (not spinning).");
    }

    @Override
    public void init_loop() {
        flywheel.update(); // OFF mode: just reads sensors
        telemetry.addLine("=== FLYWHEEL TEST: INIT ===");
        telemetry.addData("Ratio", "pulley ratio motor %.0f : flywheel %.0f   -> max %.0f RPM at the flywheel",
                FlywheelConfig.MOTOR_PULLEY_RATIO, FlywheelConfig.FLYWHEEL_PULLEY_RATIO, Flywheel.maxRpm());
        telemetry.addData("Battery", "%.2f V", flywheel.getVoltage());
        telemetry.addData("Start gains", tuner.toCodeString());
        addControlsHelp();
    }

    @Override
    public void start() {
        lastLoopSec = ShooterTools.seconds();
    }

    @Override
    public void loop() {
        double now = ShooterTools.seconds();
        double dt = now - lastLoopSec;
        lastLoopSec = now;
        if (dt > 0) loopHz += 0.1 * (1.0 / dt - loopHz);

        edges.update();
        handleInput();

        flywheel.setGains(tuner.get(KP), tuner.get(KI), tuner.get(KD), tuner.get(KV), tuner.get(KS));
        flywheel.update();

        updateStepTracker(now);
        showTelemetry();
    }

    @Override
    public void stop() {
        flywheel.stop();
    }

    // ------------------------------------------------------------------ input

    private void handleInput() {
        double scale = edges.stepScale();

        // tuner
        if (edges.pressed(Button.DPAD_LEFT)) tuner.selectPrev();
        if (edges.pressed(Button.DPAD_RIGHT)) tuner.selectNext();
        if (edges.pressed(Button.LEFT_BUMPER)) tuner.adjustSelected(-1, scale);
        if (edges.pressed(Button.RIGHT_BUMPER)) tuner.adjustSelected(+1, scale);
        if (edges.pressed(Button.BACK)) tuner.resetAll();

        // spin on/off
        if (edges.pressed(Button.A)) {
            spinning = !spinning;
            applyCommand();
        }

        // open loop <-> closed loop
        if (edges.pressed(Button.B)) {
            openLoop = !openLoop;
            applyCommand();
        }

        // setpoint up/down (RPM in closed loop, power in open loop)
        if (edges.pressed(Button.DPAD_UP)) changeSetpoint(+1, scale);
        if (edges.pressed(Button.DPAD_DOWN)) changeSetpoint(-1, scale);

        // cycle through preset RPMs
        if (edges.pressed(Button.Y)) {
            presetIndex = (presetIndex + 1) % TEST_RPMS.length;
            desiredRpm = TEST_RPMS[presetIndex];
            openLoop = false;
            spinning = true;
            applyCommand();
        }

        // capture kV from the current steady open-loop run
        if (edges.pressed(Button.X)) {
            double kv = flywheel.estimateKv();
            if (openLoop && flywheel.isSteady() && !Double.isNaN(kv) && kv > 0.0) {
                tuner.set(KV, kv);
                lastAction = String.format(java.util.Locale.US, "kV set to %.8f from %.0f RPM @ %.2f power", tuner.get(KV), flywheel.getRpm(), flywheel.getAppliedPower());
            } else {
                lastAction = "kV capture ignored: need OPEN-LOOP mode, spinning > 300 RPM and steady";
            }
        }
    }

    private void changeSetpoint(int direction, double scale) {
        if (openLoop) {
            openLoopPower = Range.clip(openLoopPower + direction * POWER_STEP * scale, 0.0, 1.0);
        } else {
            desiredRpm = Range.clip(desiredRpm + direction * RPM_STEP * scale, 0.0, Flywheel.maxRpm());
        }
        applyCommand();
    }

    private void applyCommand() {
        if (!spinning) flywheel.stop();
        else if (openLoop) flywheel.setOpenLoopPower(openLoopPower);
        else flywheel.setTargetRpm(desiredRpm);
    }

    private void updateStepTracker(double now) {
        double target = flywheel.getMode() == Flywheel.Mode.VELOCITY ? flywheel.getTargetRpm() : 0.0;
        if (target > 0.0 && Math.abs(target - lastTarget) > 50.0) {
            step.begin(target, flywheel.getRpm(), now);
        }
        lastTarget = target;
        if (target > 0.0) step.update(flywheel.getRpm(), now, flywheel.getReadyToleranceRpm());
    }

    // ------------------------------------------------------------------ telemetry

    private void showTelemetry() {
        telemetry.addLine("=== FLYWHEEL TEST ===");
        telemetry.addData("State", "%s | %s   (%.0f Hz)", spinning ? "SPINNING" : "stopped",
                openLoop ? "OPEN-LOOP power" : "CLOSED-LOOP velocity", loopHz);

        String warning = flywheel.getWarning();
        if (warning != null) telemetry.addLine("!! " + warning);
        if (!lastAction.isEmpty()) telemetry.addLine(lastAction);

        telemetry.addLine("--- Speed (flywheel RPM) ---");
        if (openLoop) {
            telemetry.addData("Commanded power", "%.2f", openLoopPower);
        } else {
            telemetry.addData("Target", "%.0f RPM%s", desiredRpm, spinning ? "" : "  (not running)");
        }
        telemetry.addData("Actual", "%.0f RPM", flywheel.getRpm());
        if (!openLoop && spinning) {
            telemetry.addData("Error", "%+.0f RPM   READY: %s", flywheel.getErrorRpm(), flywheel.isReady() ? "YES" : "no");
        }
        telemetry.addData("Motor A / B", "%.0f / %.0f RPM", flywheel.getRpmA(), flywheel.getRpmB());
        telemetry.addData("Acceleration", "%+.0f RPM/s   steady: %s", flywheel.getAccelerationRpmPerSec(), flywheel.isSteady() ? "YES" : "no");

        telemetry.addLine("--- Output ---");
        telemetry.addData("Power -> motors", "%.3f", flywheel.getAppliedPower());
        if (!openLoop && spinning) {
            telemetry.addData("P / I / D / F(kV+kS)", "%+.3f / %+.3f / %+.3f / %+.3f",
                    flywheel.getPid().getPTerm(), flywheel.getPid().getITerm(), flywheel.getPid().getDTerm(), flywheel.getPid().getFTerm());
        }
        telemetry.addData("Battery", "%.2f V  (feed-forward x%.3f)", flywheel.getVoltage(), flywheel.getVoltageScale());

        if (openLoop) {
            double kv = flywheel.estimateKv();
            telemetry.addLine("--- kV helper ---");
            telemetry.addData("kV estimate", "%s   (press X when steady)", ShooterTools.fmt(kv, "%.8f"));
        } else {
            telemetry.addLine("--- Last step response ---");
            if (step.isActive()) {
                telemetry.addData("Rise (90%)", "%s s", ShooterTools.fmt(step.getRiseTime(), "%.2f"));
                telemetry.addData("Overshoot", "%.0f RPM (%.1f%%)", step.getOvershoot(), step.getOvershootPercent());
                telemetry.addData("Settled in", "%s s", ShooterTools.fmt(step.getSettleTime(), "%.2f"));
            } else {
                telemetry.addLine("(change the target by > 50 RPM to measure)");
            }
        }

        tuner.addTelemetry(telemetry);
        telemetry.addLine("COPY -> " + tuner.toCodeString());
    }

    private void addControlsHelp() {
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("A = spin on/off | B = open-loop <-> closed-loop | Y = next preset RPM");
        telemetry.addLine("dpad U/D = target RPM +/-50 (open loop: power +/-0.05)  [LT x0.1, RT x10]");
        telemetry.addLine("X = capture kV (open-loop, steady) | BACK = reset gains");
        telemetry.addLine("Tuning: dpad L/R select, LB/RB -/+");
    }
}
