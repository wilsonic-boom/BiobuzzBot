package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Shooter.ShooterSystem;

@Autonomous(name = "BioBuzz Auto", group = "Comp")
public class BiobuzzAuto extends LinearOpMode {

    enum State {
        DRIVE_TO_SHOOT,
        WAIT_TO_SHOOT,
        SHOOT_PRELOADS,
        DRIVE_TO_FLOWER,
        INTAKE_FLOWER,
        RETURN_TO_SHOOT,
        WAIT_TO_SHOOT_2,
        SHOOT_FLOWER,
        PARK,
        DONE
    }

    private State state = State.DRIVE_TO_SHOOT;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();

    private void goToState(State next) {
        state = next;
        stateTimer.reset();
    }
    @Override
    public void runOpMode() {
        MecanumAutoDrive drive = new MecanumAutoDrive(hardwareMap);
        ShooterSystem shooter = new ShooterSystem(hardwareMap);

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
        stateTimer.reset();
        shooter.start();

        // Replace these placeholder numbers with Thajan's real values later
        shooter.setTurretAngle(0);
        shooter.setHoodAngle(45);
        shooter.setFlywheelRpm(1500);
        shooter.setFlywheelEnabled(true);

        while (opModeIsActive()) {
            shooter.update();

            //if under 5s left in Auto, drop everything and go park
            if (matchTimer.seconds() > 25.0 && state != State.PARK && state != State.DONE) {
                // TODO: turn OFF intake and feeder here
                shooter.setFlywheelEnabled(false);
                goToState(State.PARK);
            }

            switch (state) {
                case DRIVE_TO_SHOOT:
                    // Placeholder waypoint: 24 in forward, facing 0 deg
                    boolean atShoot = drive.driveStep(24, 0, 0, 0.5);
                    if (atShoot || stateTimer.seconds() > 3.5) {
                        drive.stop();
                        goToState(State.WAIT_TO_SHOOT);
                    }
                    break;

                case WAIT_TO_SHOOT:
                    drive.stop();
                    drive.update();
                    if (shooter.isReadyToShoot() || stateTimer.seconds() > 3.0) {
                        goToState(State.SHOOT_PRELOADS);
                    }
                    break;

                case SHOOT_PRELOADS:
                    drive.stop();
                    drive.update();
                    // TODO: turn ON your feeder/transfer here once teammate confirms config name
                    if (stateTimer.seconds() > 3.0) {
                        // TODO: turn OFF feeder/transfer here
                        shooter.setFlywheelEnabled(false);
                        goToState(State.DRIVE_TO_FLOWER);
                    }
                    break;

                case DRIVE_TO_FLOWER:
                    // TODO: turn ON intake here
                    // Placeholder waypoint for Flower (measure real coordinates later)
                    boolean atFlower = drive.driveStep(48, 24, 0, 0.5);
                    if (atFlower || stateTimer.seconds() > 3.5) {
                        drive.stop();
                        goToState(State.INTAKE_FLOWER);
                    }
                    break;

                case INTAKE_FLOWER:
                    // Stop (or later creep slowly into the Flower) while intaking
                    drive.stop();
                    drive.update();
                    // TODO: keep intake ON (later, also stop early when break-beam counts 4!)
                    if (stateTimer.seconds() > 2.0) {
                        // TODO: turn OFF intake here (or leave slow hold if needed)
                        goToState(State.RETURN_TO_SHOOT);
                    }
                    break;

                case RETURN_TO_SHOOT:
                    // Ensure flywheel is spinning while driving back (saves time!)
                    shooter.setFlywheelEnabled(true);
                    boolean backAtShoot = drive.driveStep(24, 0, 0, 0.5);
                    if (backAtShoot || stateTimer.seconds() > 3.5) {
                        drive.stop();
                        goToState(State.WAIT_TO_SHOOT_2);
                    }
                    break;

                case WAIT_TO_SHOOT_2:
                    drive.stop();
                    drive.update();
                    if (shooter.isReadyToShoot() || stateTimer.seconds() > 2.5) {
                        goToState(State.SHOOT_FLOWER);
                    }
                    break;

                case SHOOT_FLOWER:
                    drive.stop();
                    drive.update();
                    // TODO: turn ON feeder/transfer here
                    if (stateTimer.seconds() > 3.0) {
                        // TODO: turn OFF feeder/transfer here
                        shooter.setFlywheelEnabled(false);
                        goToState(State.PARK);
                    }
                    break;

                case PARK:
                    // Placeholder waypoint: drive to Loading Zone
                    boolean atPark = drive.driveStep(12, 36, 0, 0.6);
                    if (atPark || stateTimer.seconds() > 4.0) {
                        drive.stop();
                        goToState(State.DONE);
                    }
                    break;

                case DONE:
                    drive.stop();
                    drive.update();
                    shooter.stopAll();
                    break;
            }

            telemetry.addData("State", state);
            telemetry.addData("Match Time", "%.1f", matchTimer.seconds());
            telemetry.addData("Shooter", shooter.getReadyStatus());
            telemetry.addData("Pose", "X=%.1f Y=%.1f H=%.1f",
                    drive.getX(), drive.getY(), Math.toDegrees(drive.getHeadingRad()));
            telemetry.update();
        }
    }
}