package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Auto Test", group = "Test")
public class AutoTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        MecanumAutoDrive drive = new MecanumAutoDrive(hardwareMap);
        ElapsedTime timer = new ElapsedTime();
        //pushing the robot by hand before pressing play
        while (!isStarted() && !isStopRequested()) {
            drive.update();
            telemetry.addLine("Push robot by hand to check Pinpoint:");
            telemetry.addData("X (in)", "%.2f", drive.getX());
            telemetry.addData("Y (in)", "%.2f", drive.getY());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(drive.getHeadingRad()));
            telemetry.update();
        }

        if (isStopRequested()) {
            return;
        }
        //one safe test move (24 in forward at 40% speed, maximum 4 seconds
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 4.0) {
            boolean arrived = drive.driveStep(24, 0, 0, 0.4);

            telemetry.addData("X (in)", "%.2f", drive.getX());
            telemetry.addData("Y (in)", "%.2f", drive.getY());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(drive.getHeadingRad()));
            telemetry.addData("Time (s)", "%.2f", timer.seconds());
            telemetry.update();

            if (arrived) {
                break;
            }
        }
        drive.stop();
        //compare with tape measure
        while (opModeIsActive()) {
            drive.update();
            telemetry.addLine("Finished! Measure final position:");
            telemetry.addData("Final X (in)", "%.2f", drive.getX());
            telemetry.addData("Final Y (in)", "%.2f", drive.getY());
            telemetry.addData("Final Heading (deg)", "%.1f", Math.toDegrees(drive.getHeadingRad()));
            telemetry.update();
        }
    }
}