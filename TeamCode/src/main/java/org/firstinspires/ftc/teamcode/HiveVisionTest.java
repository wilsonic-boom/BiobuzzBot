// Hive Vision Test: shows pollen and AprilTag distances and angles on the Driver Station
package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

@TeleOp(name = "Hive Vision Test", group = "Vision")
public class HiveVisionTest extends LinearOpMode {
    // Camera tilt up from level in degrees (measure on the robot)
    static final double CAMERA_TILT_UP_DEG = 0;
    @Override
    public void runOpMode() {
        // Start the camera with Hive Vision
        HiveVision vision = new HiveVision();
        vision.setCameraTiltUpDeg(CAMERA_TILT_UP_DEG);
        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(vision)
                .enableLiveView(true)
                .build();
        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();

        // Show pollen, tags and camera speed until stopped
        while (opModeIsActive()) {
            BallBlobPipeline.BallBlob p = vision.pollen();
            if (p == null) {
                telemetry.addData("Pollen", "none");
            } else if (p.tooClose) {
                telemetry.addData("Pollen", "TOO CLOSE");
            } else {
                telemetry.addData("Pollen", "%.1f cm straight line, %.1f deg from horizontal%s",
                        p.straightLineCm, p.elevationDeg, p.held ? " (held)" : "");
                telemetry.addData("Pollen horizontal", "%.1f cm, %.1f deg left/right", p.distanceCm, p.angleDeg);
            }
            if (vision.getTags().isEmpty()) telemetry.addData("AprilTags", "none");
            for (HiveVision.Tag t : vision.getTags()) {
                telemetry.addData((t.hiveTag ? "HIVE tag " : "Tag ") + t.id,
                        "%.1f cm straight line, %.1f deg from horizontal", t.straightLineCm, t.elevationDeg);
            }
            telemetry.addData("Camera", portal.getCameraState());
            telemetry.addData("Camera FPS", "%.1f", portal.getFps());
            telemetry.addData("Pollen vision time", "%.1f ms per frame", vision.balls.getLastFrameMs());
            telemetry.update();
            sleep(20);
        }
        portal.close();
    }
}
