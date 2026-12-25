package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class MecanumAutoDrive {
    private DcMotor frontLeft, backLeft, frontRight, backRight;
    private GoBildaPinpointDriver pinpoint;

    public static double KP_XY = 0.05;
    public static double KP_HEADING = 1.2;
    public static double POS_TOLERANCE_IN = 1.5;
    public static double HEADING_TOLERANCE_DEG = 3.0;
    public MecanumAutoDrive(HardwareMap hw) {
        frontLeft = hw.get(DcMotor.class, "front_left_motor");
        backLeft = hw.get(DcMotor.class, "back_left_motor");
        frontRight = hw.get(DcMotor.class, "front_right_motor");
        backRight = hw.get(DcMotor.class, "back_right_motor");
        pinpoint = hw.get(GoBildaPinpointDriver.class, "pinpoint");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pinpoint.setOffsets(0.0, 0.0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        pinpoint.resetPosAndIMU();
    }
    public void update() {
        pinpoint.update();
    }

    public double getX() {
        return pinpoint.getPosition().getX(DistanceUnit.INCH);
    }

    public double getY() {
        return pinpoint.getPosition().getY(DistanceUnit.INCH);
    }

    public double getHeadingRad() {
        double h = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        if (Double.isNaN(h)) {
            return 0.0;
        }
        return h;
    }

    public void stop() {
        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
    }
    public void setRobotPowers(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double bl = forward - strafe + turn;
        double fr = forward - strafe - turn;
        double br = forward + strafe - turn;

        double max = Math.max(1.0, Math.abs(fl));
        max = Math.max(max, Math.abs(bl));
        max = Math.max(max, Math.abs(fr));
        max = Math.max(max, Math.abs(br));

        frontLeft.setPower(fl / max);
        backLeft.setPower(bl / max);
        frontRight.setPower(fr / max);
        backRight.setPower(br / max);
    }
    public boolean driveStep(double targetX, double targetY, double targetHeadingDeg, double maxSpeed) {
        update();
        double x = getX();
        double y = getY();
        double heading = getHeadingRad();

        double errX = targetX - x;
        double errY = targetY - y;
        double targetHeadingRad = Math.toRadians(targetHeadingDeg);
        double errH = AngleUnit.normalizeRadians(targetHeadingRad - heading);

        double headingTolRad = Math.toRadians(HEADING_TOLERANCE_DEG);
        if (Math.abs(errX) < POS_TOLERANCE_IN && Math.abs(errY) < POS_TOLERANCE_IN && Math.abs(errH) < headingTolRad) {
            stop();
            return true;
        }

        double robotFwd = errX * Math.cos(heading) + errY * Math.sin(heading);
        double robotStrafe = errX * Math.sin(heading) - errY * Math.cos(heading);

        double fwdCmd = Range.clip(KP_XY * robotFwd, -maxSpeed, maxSpeed);
        double strCmd = Range.clip(KP_XY * robotStrafe, -maxSpeed, maxSpeed);
        double turnCmd = Range.clip(-KP_HEADING * errH, -maxSpeed, maxSpeed);

        setRobotPowers(fwdCmd, strCmd, turnCmd);
        return false;
    }
}
