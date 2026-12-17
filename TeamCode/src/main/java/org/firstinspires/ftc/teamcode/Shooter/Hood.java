package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Shooter.ShooterConfig.HoodConfig;

/**
 * Adjustable hood on a normal positional servo.
 *
 * You give two calibration points - (startPos, startAngle) and (endPos, endAngle) - and the hood maps any
 * requested angle to the right servo position with a straight line between them:
 *
 *     pos = startPos + (angle - startAngle) / (endAngle - startAngle) * (endPos - startPos)
 *
 * Requested angles are clamped to the calibrated range, so the hood never goes past your end points.
 */
public class Hood {
    private final Servo servo;

    private double startPos = HoodConfig.START_POS;
    private double endPos = HoodConfig.END_POS;
    private double startAngleDeg = HoodConfig.START_ANGLE_DEG;
    private double endAngleDeg = HoodConfig.END_ANGLE_DEG;

    private double targetAngleDeg = HoodConfig.START_ANGLE_DEG;
    private double commandedPos = Double.NaN;
    private double settleAtSeconds = 0.0;

    public Hood(HardwareMap hw) {
        servo = hw.get(Servo.class, HoodConfig.SERVO_NAME);
        servo.setDirection(HoodConfig.SERVO_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    /** Change the calibration at any time (the test OpMode does this live). */
    public void setCalibration(double startPos, double endPos, double startAngleDeg, double endAngleDeg) {
        this.startPos = startPos;
        this.endPos = endPos;
        this.startAngleDeg = startAngleDeg;
        this.endAngleDeg = endAngleDeg;
    }

    // ------------------------------------------------------------------ mapping

    public double angleToPosition(double angleDeg) {
        double span = endAngleDeg - startAngleDeg;
        if (Math.abs(span) < 1e-9) return startPos;
        double t = (angleDeg - startAngleDeg) / span;
        return Range.clip(startPos + t * (endPos - startPos), HoodConfig.POS_MIN_LIMIT, HoodConfig.POS_MAX_LIMIT);
    }

    public double positionToAngle(double pos) {
        double span = endPos - startPos;
        if (Math.abs(span) < 1e-9) return startAngleDeg;
        return startAngleDeg + (pos - startPos) / span * (endAngleDeg - startAngleDeg);
    }

    public double getMinAngleDeg() { return Math.min(startAngleDeg, endAngleDeg); }
    public double getMaxAngleDeg() { return Math.max(startAngleDeg, endAngleDeg); }

    // ------------------------------------------------------------------ commands

    /** Move the hood to a real-world angle (clamped to the calibrated range). */
    public void setAngle(double angleDeg) {
        targetAngleDeg = Range.clip(angleDeg, getMinAngleDeg(), getMaxAngleDeg());
        moveTo(angleToPosition(targetAngleDeg));
    }

    /** Bypass the angle mapping and command a raw servo position (used while calibrating). */
    public void setRawPosition(double pos) {
        double clipped = Range.clip(pos, HoodConfig.POS_MIN_LIMIT, HoodConfig.POS_MAX_LIMIT);
        targetAngleDeg = positionToAngle(clipped);
        moveTo(clipped);
    }

    private void moveTo(double pos) {
        if (!Double.isNaN(commandedPos) && Math.abs(pos - commandedPos) < 1e-6) return; // nothing changed

        double travel = Double.isNaN(commandedPos) ? 1.0 : Math.abs(pos - commandedPos);
        settleAtSeconds = ShooterTools.seconds() + travel * HoodConfig.FULL_TRAVEL_SECONDS;
        commandedPos = pos;
        servo.setPosition(pos);
    }

    // ------------------------------------------------------------------ state

    public double getTargetAngleDeg() { return targetAngleDeg; }
    public double getCommandedPosition() { return commandedPos; }
    public double getStartPos() { return startPos; }
    public double getEndPos() { return endPos; }
    public double getStartAngleDeg() { return startAngleDeg; }
    public double getEndAngleDeg() { return endAngleDeg; }

    /** Servos give no feedback, so this is an estimate based on how far the servo had to travel. */
    public boolean isSettled() {
        return !Double.isNaN(commandedPos) && ShooterTools.seconds() >= settleAtSeconds;
    }
}
