package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.HoodConfig;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.GamepadEdges;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.GamepadEdges.Button;
import org.firstinspires.ftc.teamcode.Shooter.ShooterTools.LiveTuner;

import java.util.Locale;

/**
 * HOOD TEST  (gamepad 1)
 *
 * Two modes (BACK toggles):
 *
 *  RAW mode   - calibration. dpad U/D moves the servo position directly. Find the two ends of the hood's range:
 *               move to the START end, press A (records START pos), measure the hood angle with a protractor / phone
 *               level and enter it as startAngle in the tuner. Do the same at the other end with B / endAngle.
 *
 *  ANGLE mode - what the robot will actually do. dpad U/D sets the hood angle in degrees; the servo position comes
 *               from the two calibration points. Use A/B/X/Y to jump to the ends/middle or sweep to check the
 *               angle matches reality in between (if it doesn't, the linkage is non-linear - see notes).
 *
 * The four calibration numbers can be edited live; the "COPY ->" line shows what to type into ShooterConfig.HoodConfig.
 */
@TeleOp(name = "Hood Test", group = "Shooter Tests")
public class HoodTest extends OpMode {

    private static final double ANGLE_STEP_DEG = 1.0;
    private static final double RAW_STEP = 0.01;
    private static final double SWEEP_PERIOD_SEC = 4.0;

    // tuner indices
    private static final int START_POS = 0, END_POS = 1, START_ANGLE = 2, END_ANGLE = 3;

    private enum Mode { ANGLE, RAW }

    private Hood hood;
    private GamepadEdges edges;
    private LiveTuner tuner;

    private Mode mode = Mode.ANGLE;
    private double targetAngle = HoodConfig.START_ANGLE_DEG;
    private double rawPos = HoodConfig.START_POS;
    private boolean sweeping = false;
    private double sweepStart = 0.0;
    private String lastAction = "";

    @Override
    public void init() {
        hood = new Hood(hardwareMap);
        edges = new GamepadEdges(gamepad1);

        tuner = new LiveTuner()
                .add("startPos", HoodConfig.START_POS, 0.005, 0.0, 1.0, 4)
                .add("endPos", HoodConfig.END_POS, 0.005, 0.0, 1.0, 4)
                .add("startAngle", HoodConfig.START_ANGLE_DEG, 1.0, -90.0, 180.0, 2)
                .add("endAngle", HoodConfig.END_ANGLE_DEG, 1.0, -90.0, 180.0, 2);

        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("Hood initialised. The servo will move when you press START.");
    }

    @Override
    public void init_loop() {
        telemetry.addLine("=== HOOD TEST: INIT ===");
        telemetry.addData("Calibration", tuner.toCodeString());
        addControlsHelp();
    }

    @Override
    public void start() {
        applyCalibration();
        targetAngle = hood.getMinAngleDeg();
        hood.setAngle(targetAngle);
    }

    @Override
    public void loop() {
        double now = ShooterTools.seconds();
        edges.update();
        handleInput(now);

        applyCalibration();
        if (mode == Mode.ANGLE) {
            if (sweeping) {
                double phase = ((now - sweepStart) % SWEEP_PERIOD_SEC) / SWEEP_PERIOD_SEC;   // 0..1
                double tri = phase < 0.5 ? phase * 2.0 : (1.0 - phase) * 2.0;                  // 0..1..0
                targetAngle = hood.getMinAngleDeg() + tri * (hood.getMaxAngleDeg() - hood.getMinAngleDeg());
            }
            targetAngle = Range.clip(targetAngle, hood.getMinAngleDeg(), hood.getMaxAngleDeg());
            hood.setAngle(targetAngle);
        } else {
            hood.setRawPosition(rawPos);
        }

        showTelemetry();
    }

    // ------------------------------------------------------------------ input

    private void applyCalibration() {
        hood.setCalibration(tuner.get(START_POS), tuner.get(END_POS), tuner.get(START_ANGLE), tuner.get(END_ANGLE));
    }

    private void handleInput(double now) {
        double scale = edges.stepScale();

        if (edges.pressed(Button.DPAD_LEFT)) tuner.selectPrev();
        if (edges.pressed(Button.DPAD_RIGHT)) tuner.selectNext();
        if (edges.pressed(Button.LEFT_BUMPER)) tuner.adjustSelected(-1, scale);
        if (edges.pressed(Button.RIGHT_BUMPER)) tuner.adjustSelected(+1, scale);

        if (edges.pressed(Button.BACK)) {
            sweeping = false;
            if (mode == Mode.ANGLE) {
                mode = Mode.RAW;
                rawPos = Double.isNaN(hood.getCommandedPosition()) ? tuner.get(START_POS) : hood.getCommandedPosition();
            } else {
                mode = Mode.ANGLE;
                targetAngle = Range.clip(hood.positionToAngle(rawPos), hood.getMinAngleDeg(), hood.getMaxAngleDeg());
            }
        }

        if (mode == Mode.ANGLE) {
            if (edges.pressed(Button.DPAD_UP)) { sweeping = false; targetAngle += ANGLE_STEP_DEG * scale; }
            if (edges.pressed(Button.DPAD_DOWN)) { sweeping = false; targetAngle -= ANGLE_STEP_DEG * scale; }
            if (edges.pressed(Button.A)) { sweeping = false; targetAngle = tuner.get(START_ANGLE); }
            if (edges.pressed(Button.B)) { sweeping = false; targetAngle = tuner.get(END_ANGLE); }
            if (edges.pressed(Button.X)) { sweeping = false; targetAngle = 0.5 * (tuner.get(START_ANGLE) + tuner.get(END_ANGLE)); }
            if (edges.pressed(Button.Y)) {
                sweeping = !sweeping;
                sweepStart = now;
            }
        } else {
            if (edges.pressed(Button.DPAD_UP)) rawPos = Range.clip(rawPos + RAW_STEP * scale, 0.0, 1.0);
            if (edges.pressed(Button.DPAD_DOWN)) rawPos = Range.clip(rawPos - RAW_STEP * scale, 0.0, 1.0);
            if (edges.pressed(Button.A)) {
                tuner.set(START_POS, rawPos);
                lastAction = String.format(Locale.US, "startPos recorded = %.4f", tuner.get(START_POS));
            }
            if (edges.pressed(Button.B)) {
                tuner.set(END_POS, rawPos);
                lastAction = String.format(Locale.US, "endPos recorded = %.4f", tuner.get(END_POS));
            }
            if (edges.pressed(Button.X)) rawPos = tuner.get(START_POS);
            if (edges.pressed(Button.Y)) rawPos = tuner.get(END_POS);
        }
    }

    // ------------------------------------------------------------------ telemetry

    private void showTelemetry() {
        telemetry.addLine("=== HOOD TEST ===");
        telemetry.addData("Mode", "%s%s", mode, sweeping ? "  [SWEEPING]" : "");
        if (!lastAction.isEmpty()) telemetry.addLine(lastAction);

        telemetry.addLine("--- Hood ---");
        if (mode == Mode.ANGLE) {
            telemetry.addData("Target angle", "%.1f deg   (range %.1f..%.1f)", targetAngle, hood.getMinAngleDeg(), hood.getMaxAngleDeg());
        } else {
            telemetry.addData("Raw servo position", "%.4f", rawPos);
            telemetry.addData("= hood angle (by calibration)", "%.1f deg", hood.positionToAngle(rawPos));
        }
        telemetry.addData("Servo position sent", "%.4f", hood.getCommandedPosition());
        telemetry.addData("Settled (estimate)", hood.isSettled() ? "YES" : "moving...");

        telemetry.addLine("--- Calibration map ---");
        telemetry.addData("Start", "pos %.3f  <->  %.1f deg", hood.getStartPos(), hood.getStartAngleDeg());
        telemetry.addData("End", "pos %.3f  <->  %.1f deg", hood.getEndPos(), hood.getEndAngleDeg());
        if (Math.abs(hood.getEndAngleDeg() - hood.getStartAngleDeg()) < 1e-6) {
            telemetry.addLine("!! startAngle == endAngle - the map is degenerate");
        }

        tuner.addTelemetry(telemetry);
        telemetry.addLine("COPY -> " + tuner.toCodeString());
        telemetry.addLine(mode == Mode.ANGLE
                ? "ANGLE: dpad U/D angle | A/B/X = start/end/mid | Y = sweep | BACK = raw mode"
                : "RAW: dpad U/D position | A/B = record start/end pos | X/Y = jump | BACK = angle mode");
    }

    private void addControlsHelp() {
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("BACK = switch ANGLE <-> RAW mode");
        telemetry.addLine("RAW:   dpad U/D = servo pos +/-0.01 | A = record START pos | B = record END pos | X/Y = jump to them");
        telemetry.addLine("ANGLE: dpad U/D = angle +/-1 deg | A/B/X = start/end/mid | Y = auto sweep");
        telemetry.addLine("Tuning: dpad L/R select value, LB/RB -/+ (LT x0.1, RT x10)");
    }
}
