// Hive Vision (WilSonic Boom custom version), based on Hive Vision v2.0.0 (github.com/hivevisionftc/Hive-Vision, MIT licence)
package org.firstinspires.ftc.teamcode;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Scalar;
public class BallDetectorPipeline extends BallBlobPipeline {
    // HSV colour ranges (OpenCV: H 0-180, S and V 0-255)
    public Scalar yellowLo = new Scalar(20, 90, 45);
    public Scalar yellowHi = new Scalar(31, 255, 255);
    public Scalar redLoA = new Scalar(0, 100, 45);
    public Scalar redHiA = new Scalar(10, 255, 255);
    public Scalar redLoB = new Scalar(170, 100, 45);
    public Scalar redHiB = new Scalar(180, 255, 255);
    public Scalar blueLo = new Scalar(102, 80, 45);
    public Scalar blueHi = new Scalar(128, 255, 255);

    // Ball sizes
    public double pollenDiameterCm = 7.1;
    public double nectarDiameterCm = 9.1;
    private final Mat redB = new Mat();

    // Constructors: no telemetry on the robot, telemetry in VisionBench
    public BallDetectorPipeline() {
        super();
    }
    public BallDetectorPipeline(Telemetry telemetry) {
        super(telemetry);
    }

    // Pixels of a ball colour
    @Override
    protected void colourMask(Mat hsv, BallColor c, Mat mask) {
        switch (c) {
            case YELLOW:
                Core.inRange(hsv, yellowLo, yellowHi, mask);
                break;
            case RED:
                Core.inRange(hsv, redLoA, redHiA, mask);
                Core.inRange(hsv, redLoB, redHiB, redB);
                Core.bitwise_or(mask, redB, mask);
                break;
            default:
                Core.inRange(hsv, blueLo, blueHi, mask);
                break;
        }
    }

    // Real ball diameter for each colour
    @Override
    protected double diameterCm(BallColor c) {
        return c == BallColor.YELLOW ? pollenDiameterCm : nectarDiameterCm;
    }
}
