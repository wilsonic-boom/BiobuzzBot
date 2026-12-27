package org.firstinspires.ftc.teamcode.Auto;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Shooter.ShooterSystem;

@Autonomous(name = "BioBuzz Auto", group = "Comp")
public class BiobuzzAuto extends LinearOpMode {


    private final ElapsedTime matchTimer = new ElapsedTime();
    private MecanumAutoDrive drive;
    private ShooterSystem shooter;

    private Command driveTo(double x, double y, double headingDeg, double maxSpeed) {
        return waitUntil(() -> drive.driveStep(x, y, headingDeg, maxSpeed));
    }

    private Command shootRoutine() {
        return sequential(
                instant(() -> shooter.setFlywheelEnabled(true)),
                waitUntil(() -> shooter.isReadyToShoot()),
                // TODO: turn ON feeder/transfer here
                waitMs(3000)
                // TODO: turn OFF feeder/transfer here
        );
    }

    private Command intakeFlowerRoutine() {
        return sequential(
                driveTo(48, 24, 0, 0.5),
                instant(() -> {
                    // TODO: turn ON intake here (e.g., intake.setPower(1.0);)
                }),
                waitMs(2000),
                instant(() -> {
                    // TODO: turn OFF intake here (e.g., intake.setPower(0.0);)
                })
        );
    }

    private Command parkRoutine() {
        return sequential(
                instant(() -> {
                    shooter.setFlywheelEnabled(false);
                    // TODO: turn OFF intake and feeder here
                }),
                driveTo(12, 36, 0, 0.6),
                instant(() -> drive.stop())
        );
    }

    @Override
    public void runOpMode() {
        drive = new MecanumAutoDrive(hardwareMap);
        shooter = new ShooterSystem(hardwareMap);

        // Wait on Init (keeps Pinpoint reading live & robot still)
        while (!isStarted() && !isStopRequested()) {
            drive.update();
            telemetry.addData("X", "%.1f", drive.getX());
            telemetry.addData("Y", "%.1f", drive.getY());
            telemetry.addData("Heading", "%.1f", Math.toDegrees(drive.getHeadingRad()));
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        // Match starts!
        matchTimer.reset();
        shooter.start();

        Scheduler.reset(); // Important! Clears leftover commands from previous runs

        Command autoRoutine = sequential(
                parallel(
                        driveTo(24, 0, 0, 0.5),
                        instant(() -> {
                            shooter.setTurretAngle(0);
                            shooter.setHoodAngle(45);
                            shooter.setFlywheelRpm(1500);
                            shooter.setFlywheelEnabled(true);
                        })
                ),
                shootRoutine(),
                intakeFlowerRoutine(),
                driveTo(24, 0, 0, 0.5),
                shootRoutine(),
                parkRoutine()
        );

        schedule(autoRoutine);

        while (opModeIsActive()) {
            shooter.update();
            drive.update();
            Scheduler.execute();

            telemetry.addData("Match Time", "%.1f", matchTimer.seconds());
            telemetry.addData("Shooter", shooter.getReadyStatus());
            telemetry.addData("Pose", "X=%.1f Y=%.1f H=%.1f",
                    drive.getX(), drive.getY(), Math.toDegrees(drive.getHeadingRad()));
            telemetry.update();
        }
        drive.stop();
        shooter.stopAll();
    }
}