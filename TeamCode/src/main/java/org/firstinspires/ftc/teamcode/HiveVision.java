// Hive Vision (WilSonic Boom custom version): POLLEN + AprilTag detection in one VisionProcessor
package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;

import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class HiveVision implements VisionProcessor {
    // One detected AprilTag: distances in cm, angles in degrees
    public static class Tag {
        public final int id;
        public final boolean hiveTag;
        public final double straightLineCm;
        public final double elevationDeg;
        public final double horizontalCm;
        public final double heightCm;
        public final double bearingDeg;
        public final double yawDeg;
        public final double centreX, centreY;
        Tag(int id, double straight, double elevation, double horizontal, double height,
            double bearing, double yaw, double cx, double cy) {
            this.id = id;
            hiveTag = id >= 30 && id <= 45;
            straightLineCm = straight;
            elevationDeg = elevation;
            horizontalCm = horizontal;
            heightCm = height;
            bearingDeg = bearing;
            yawDeg = yaw;
            centreX = cx;
            centreY = cy;
        }
    }

    // BIOBUZZ tag size (3.25 in)
    public static final double TAG_SIZE_CM = 8.255;

    // Lens (C270 values when the SDK gives no calibration) and tag pose working space
    public double fxAt640 = 822.317, fyAt640 = 822.317, cxAt640 = 319.495, cyAt640 = 242.502;
    private static final double[] C270_DISTORTION = {-0.0449369, 1.17277, 0, 0, -3.63244};
    public boolean correctLensDistortion = true;
    private final Mat cameraMatrix = new Mat(3, 3, CvType.CV_64F);
    private MatOfDouble distortion = new MatOfDouble(0, 0, 0, 0, 0);
    private MatOfPoint3f tagCorners3d;
    private final Mat rvec = new Mat(), tvec = new Mat();
    private final MatOfDouble noDistortion = new MatOfDouble(0, 0, 0, 0, 0);
    public boolean drawTags = true;
    private final List<AprilTagDetection> drawDetections = new ArrayList<>();
    private final List<double[]> drawPoses = new ArrayList<>();
    private final List<Tag> drawTagsInfo = new ArrayList<>();

    // Tag search size: adaptive (full picture while searching, half once all tags are big)
    private float tagDecimation = 1;
    private boolean adaptiveDecimation = true;
    private float currentDecimation = 1;

    private static final double BIG_TAG_SIDE_PX = 90;

    // Pollen detector, AprilTag detector and latest results
    public final BallDetectorPipeline balls;
    private AprilTagProcessor tags;
    private final Telemetry telemetry;
    private double cameraTiltUpDeg = 0;
    private volatile List<Tag> latestTags = new ArrayList<>();

    // Constructors: no telemetry on the robot, telemetry in VisionBench
    public HiveVision() { this(null); }
    public HiveVision(Telemetry telemetry) {
        this.telemetry = telemetry;
        balls = telemetry != null ? new BallDetectorPipeline(telemetry) : new BallDetectorPipeline();
    }

    // Settings: camera tilt up from level, tag decimation
    public void setCameraTiltUpDeg(double deg) {
        cameraTiltUpDeg = deg;
        balls.cameraTiltUpDeg = deg;
    }
    public double getCameraTiltUpDeg() { return cameraTiltUpDeg; }
    public void setTagDecimation(float d) {
        tagDecimation = d;
        adaptiveDecimation = false;
        currentDecimation = d;
        if (tags != null) tags.setDecimation(d);
    }
    public void setAdaptiveTagDecimation() {
        adaptiveDecimation = true;
    }

    // Results: locked pollen ball and visible tags
    public BallBlobPipeline.BallBlob pollen() { return balls.bestOf(BallBlobPipeline.BallColor.YELLOW); }
    public List<Tag> getTags() { return latestTags; }

    public Tag getTag(int id) {
        for (Tag t : latestTags) if (t.id == id) return t;
        return null;
    }

    public Tag closestTag() {
        Tag best = null;
        for (Tag t : latestTags) if (best == null || t.straightLineCm < best.straightLineCm) best = t;
        return best;
    }

    // Set up: tag library (all 36h11 IDs at BIOBUZZ size), lens values, tag and pollen detectors
    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        AprilTagLibrary.Builder lib = new AprilTagLibrary.Builder();
        for (int id = 0; id <= 586; id++) {
            String name = id >= 30 && id <= 45 ? "HIVE " + id : "Tag " + id;
            lib.addTag(id, name, TAG_SIZE_CM, DistanceUnit.CM);
        }
        AprilTagProcessor.Builder b = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(lib.build())
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .setDrawTagOutline(false)
                .setDrawTagID(false)
                .setDrawAxes(false)
                .setDrawCubeProjection(false);
        double fx, fy, cx, cy;
        double[] dist;
        if (calibration == null || calibration.isDegenerate() || calibration.focalLengthX <= 0) {
            double sx = width / 640.0;
            fx = fxAt640 * sx;
            fy = fyAt640 * sx;
            cx = cxAt640 * sx;
            cy = cyAt640 * height / 480.0;
            dist = C270_DISTORTION;
            b.setLensIntrinsics(fx, fy, cx, cy);
        } else {
            fx = calibration.focalLengthX;
            fy = calibration.focalLengthY;
            cx = calibration.principalPointX;
            cy = calibration.principalPointY;
            float[] d = calibration.distortionCoefficients;
            dist = new double[5];
            for (int i = 0; i < 5 && d != null && i < d.length; i++) dist[i] = d[i];
        }
        cameraMatrix.put(0, 0, fx, 0, cx, 0, fy, cy, 0, 0, 1);
        distortion = new MatOfDouble(dist);
        double h = TAG_SIZE_CM / 2;
        tagCorners3d = new MatOfPoint3f(new Point3(-h, h, 0), new Point3(h, h, 0), new Point3(h, -h, 0), new Point3(-h, -h, 0));
        tags = b.build();
        tags.init(width, height, calibration);
        currentDecimation = adaptiveDecimation ? 1 : tagDecimation;
        tags.setDecimation(currentDecimation);
        balls.init(width, height, calibration);
    }

    // Each frame: find tags, choose next decimation, telemetry, find pollen, draw tags
    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        Object tagContext = tags.processFrame(frame, captureTimeNanos);
        List<Tag> found = new ArrayList<>();
        drawDetections.clear();
        drawPoses.clear();
        drawTagsInfo.clear();
        for (AprilTagDetection d : tags.getDetections()) {
            if (d.ftcPose == null) continue;
            double[] pose = poseFromCorners(d.corners);
            Tag t = toTag(d, pose);
            found.add(t);
            drawDetections.add(d);
            drawPoses.add(pose);
            drawTagsInfo.add(t);
        }
        latestTags = found;
        if (adaptiveDecimation) {
            double minSide = Double.MAX_VALUE;
            for (AprilTagDetection d : drawDetections) {
                Point[] c = d.corners;
                if (c == null || c.length != 4) { minSide = 0; break; }
                for (int i = 0; i < 4; i++) minSide = Math.min(minSide, Math.hypot(c[i].x - c[(i + 1) % 4].x, c[i].y - c[(i + 1) % 4].y));
            }
            float next = !drawDetections.isEmpty() && minSide * 640.0 / frame.cols() >= BIG_TAG_SIDE_PX ? 2 : 1;
            if (next != currentDecimation) {
                currentDecimation = next;
                tags.setDecimation(next);
            }
        }
        if (telemetry != null) {
            if (found.isEmpty()) telemetry.addData("AprilTags", "none");
            for (Tag t : found) {
                telemetry.addData((t.hiveTag ? "HIVE tag " : "Tag ") + t.id,
                        "%.1f cm straight line, %.1f deg from horizontal (horizontal %.1f cm, height %+.1f cm)",
                        t.straightLineCm, t.elevationDeg, t.horizontalCm, t.heightCm);
            }
        }
        Object ballContext = balls.processFrame(frame, captureTimeNanos);
        if (drawTags) {
            for (int i = 0; i < drawDetections.size(); i++) drawTag(frame, drawDetections.get(i), drawPoses.get(i), drawTagsInfo.get(i));
        }
        return new Object[]{tagContext, ballContext};
    }

    // Tag position to straight line, horizontal distance, height and angle from horizontal
    private Tag toTag(AprilTagDetection d, double[] pose) {
        double x = d.ftcPose.x, y = d.ftcPose.y, z = d.ftcPose.z;
        double straight = d.ftcPose.range;
        if (correctLensDistortion && pose != null) {
            x = pose[3];
            y = pose[5];
            z = -pose[4];
            straight = Math.sqrt(x * x + y * y + z * z);
        }
        double t = Math.toRadians(cameraTiltUpDeg);
        double forward = y * Math.cos(t) - z * Math.sin(t);
        double up = y * Math.sin(t) + z * Math.cos(t);
        double horizontal = Math.hypot(x, forward);
        double elevation = Math.toDegrees(Math.atan2(up, horizontal));
        return new Tag(d.id, straight, elevation, horizontal, up, d.ftcPose.bearing, d.ftcPose.yaw,
                d.center.x, d.center.y);
    }

    // Tag pose from its 4 corners with the lens distortion taken out
    private double[] poseFromCorners(Point[] corners) {
        if (corners == null || corners.length != 4 || tagCorners3d == null) return null;
        try {
            MatOfPoint2f img = new MatOfPoint2f(corners);
            boolean ok = Calib3d.solvePnP(tagCorners3d, img, cameraMatrix, correctLensDistortion ? distortion : noDistortion,
                    rvec, tvec, false, Calib3d.SOLVEPNP_IPPE_SQUARE);
            img.release();
            if (!ok) return null;
            double[] p = new double[6];
            for (int i = 0; i < 3; i++) {
                p[i] = rvec.get(i, 0)[0];
                p[3 + i] = tvec.get(i, 0)[0];
            }
            if (!(p[5] > 0)) return null;
            return p;
        } catch (Exception e) {
            return null;
        }
    }

    // Drawing colours
    private static final Scalar GREEN = new Scalar(40, 255, 40, 255);
    private static final Scalar CUBE_BLUE = new Scalar(70, 190, 255, 255);
    private static final Scalar AXIS_RED = new Scalar(255, 40, 40, 255);
    private static final Scalar AXIS_GREEN = new Scalar(40, 255, 40, 255);
    private static final Scalar AXIS_BLUE = new Scalar(40, 90, 255, 255);
    private static final Scalar WHITE = new Scalar(255, 255, 255, 255);

    // Draw box, cube, axes and label on a tag
    private void drawTag(Mat frame, AprilTagDetection d, double[] pose, Tag t) {
        int th = Math.max(2, (int) Math.round(frame.cols() / 320.0));
        Point[] c = d.corners;
        if (c == null || c.length != 4) return;
        if (pose != null) {
            double h = TAG_SIZE_CM / 2, s = TAG_SIZE_CM;
            Mat R = new Mat();
            Calib3d.Rodrigues(new MatOfDouble(pose[0], pose[1], pose[2]), R);
            double zTowardsCamera = R.get(2, 2)[0] > 0 ? -1 : 1;
            R.release();
            double zs = zTowardsCamera * s;
            MatOfPoint3f obj = new MatOfPoint3f(
                    new Point3(-h, h, 0), new Point3(h, h, 0), new Point3(h, -h, 0), new Point3(-h, -h, 0),
                    new Point3(-h, h, zs), new Point3(h, h, zs), new Point3(h, -h, zs), new Point3(-h, -h, zs),
                    new Point3(0, 0, 0), new Point3(h, 0, 0), new Point3(0, h, 0), new Point3(0, 0, zTowardsCamera * h));
            MatOfPoint2f img = new MatOfPoint2f();
            Calib3d.projectPoints(obj, new MatOfDouble(pose[0], pose[1], pose[2]), new MatOfDouble(pose[3], pose[4], pose[5]),
                    cameraMatrix, correctLensDistortion ? distortion : noDistortion, img);
            Point[] p = img.toArray();
            img.release();
            obj.release();
            for (int i = 0; i < 4; i++) {
                Imgproc.line(frame, p[i], p[4 + i], CUBE_BLUE, th, Imgproc.LINE_AA);
                Imgproc.line(frame, p[4 + i], p[4 + (i + 1) % 4], GREEN, th, Imgproc.LINE_AA);
            }
            Imgproc.line(frame, p[8], p[9], AXIS_RED, th, Imgproc.LINE_AA);
            Imgproc.line(frame, p[8], p[10], AXIS_GREEN, th, Imgproc.LINE_AA);
            Imgproc.line(frame, p[8], p[11], AXIS_BLUE, th, Imgproc.LINE_AA);
        }
        for (int i = 0; i < 4; i++) Imgproc.line(frame, c[i], c[(i + 1) % 4], GREEN, th, Imgproc.LINE_AA);
        Imgproc.circle(frame, d.center, th + 1, WHITE, -1, Imgproc.LINE_AA);
        double minY = Math.min(Math.min(c[0].y, c[1].y), Math.min(c[2].y, c[3].y));
        double minX = Math.min(Math.min(c[0].x, c[1].x), Math.min(c[2].x, c[3].x));
        String label = String.format("ID %d  %.1f cm  %+.1f deg", t.id, t.straightLineCm, Math.abs(t.elevationDeg) < 0.05 ? 0.0 : t.elevationDeg);
        double scale = 0.5 * frame.cols() / 640.0;
        Point at = new Point(Math.max(2, minX), Math.max(14 * scale * 2, minY - 6));
        Imgproc.putText(frame, label, at, Imgproc.FONT_HERSHEY_SIMPLEX, scale, new Scalar(0, 0, 0, 255), th + 2, Imgproc.LINE_AA);
        Imgproc.putText(frame, label, at, Imgproc.FONT_HERSHEY_SIMPLEX, scale, GREEN, Math.max(1, th / 2), Imgproc.LINE_AA);
    }

    // Screen drawing handed on to the two detectors
    @Override
    public void onDrawFrame(android.graphics.Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        Object[] ctx = userContext instanceof Object[] ? (Object[]) userContext : new Object[2];
        tags.onDrawFrame(canvas, onscreenWidth, onscreenHeight, scaleBmpPxToCanvasPx, scaleCanvasDensity, ctx[0]);
        balls.onDrawFrame(canvas, onscreenWidth, onscreenHeight, scaleBmpPxToCanvasPx, scaleCanvasDensity, ctx[1]);
    }
}
