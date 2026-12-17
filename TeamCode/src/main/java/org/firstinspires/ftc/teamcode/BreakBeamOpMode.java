package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="Break beam testing 2")
public class BreakBeamOpMode extends LinearOpMode {
    private DigitalChannel entryBeam = hardwareMap.get(DigitalChannel.class, "entryBeam");
    private DigitalChannel exitBeam = hardwareMap.get(DigitalChannel.class, "exitBeam");


    public int pieces = 0;
    public boolean entryBeamBroken = false;
    public boolean exitBeamBroken = false;

    private boolean lastEntryBroken = false;
    private boolean lastExitBroken = false;

    private final ElapsedTime entryTimer = new ElapsedTime();
    private final ElapsedTime exitTimer = new ElapsedTime();
    private final double DEBOUNCE_MS = 150.0;

    @Override
    public void runOpMode() {
        entryBeam.setMode(DigitalChannel.Mode.INPUT);
        exitBeam.setMode(DigitalChannel.Mode.INPUT);

        waitForStart();
        while (opModeIsActive()) {
            entryBeamBroken = !entryBeam.getState();
            exitBeamBroken = !exitBeam.getState();

            if (entryBeamBroken && lastEntryBroken && entryTimer.milliseconds() > DEBOUNCE_MS) {
                pieces += 1;
                entryTimer.reset();
            }

            if (exitBeamBroken && lastExitBroken && exitTimer.milliseconds() > DEBOUNCE_MS) {
                pieces = Math.max(0, pieces-1);
                exitTimer.reset();
            }

            if (gamepad1.aWasPressed()) {
                pieces = 0;
            }

            lastEntryBroken = entryBeamBroken;
            lastExitBroken = exitBeamBroken;

            telemetry.addData("Pieces: ", pieces);
            telemetry.addData("Entry broken: ", entryBeamBroken);
            telemetry.addData("Exit broken: ", exitBeamBroken);
            telemetry.addData("Entry timer: ", entryTimer.milliseconds());
            telemetry.addData("Exit timer: ", exitTimer.milliseconds());

            telemetry.update();



        }
    }
}
