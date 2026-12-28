// Hive Vision (WilSonic Boom custom version), based on Hive Vision v2.0.0 (github.com/hivevisionftc/Hive-Vision, MIT licence)
package org.firstinspires.ftc.teamcode;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumMap;
import java.util.List;
import java.util.Random;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfInt;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
public abstract class BallBlobPipeline implements VisionProcessor {
    // Ball colours: YELLOW = POLLEN, RED/BLUE = NECTAR
    public enum BallColor { YELLOW, RED, BLUE }

    // One detected ball: position in the picture, distances in cm, angles in degrees
    public static class BallBlob {
        public final BallColor color;
        public final Rect   rect;
        public final double area;
        public final double cx, cy;
        public double cxNorm = 0, cyNorm = 0, wNorm = 0, hNorm = 0;
        public final double radiusPx;
        public final double distanceCm;
        public double straightLineCm;
        public double forwardCm;
        public double sidewaysCm;
        public double heightCm;
        public double elevationDeg;
        public final double angleDeg;
        public final boolean touchingEdge;
        public final boolean tooClose;
        public final boolean held;
        public final double saturation;
        BallBlob(BallColor c, double cx, double cy, double r, double distCm, double angleDeg,
                 boolean edge, boolean tooClose, boolean held, double saturation, int frameW, int frameH) {
            color = c;
            this.saturation = saturation;
            this.cx = cx;
            this.cy = cy;
            radiusPx = r;
            int x0 = (int) Math.max(0, Math.floor(cx - r)), y0 = (int) Math.max(0, Math.floor(cy - r));
            int x1 = (int) Math.min(frameW, Math.ceil(cx + r)), y1 = (int) Math.min(frameH, Math.ceil(cy + r));
            rect = new Rect(x0, y0, Math.max(1, x1 - x0), Math.max(1, y1 - y0));
            area = Math.PI * r * r;
            distanceCm = distCm;
            this.angleDeg = angleDeg;
            touchingEdge = edge;
            this.tooClose = tooClose;
            this.held = held;
            cxNorm = cx / frameW;
            cyNorm = cy / frameH;
            wNorm = rect.width / (double) frameW;
            hNorm = rect.height / (double) frameH;
        }
        BallBlob asHeld(int frameW, int frameH) {
            BallBlob b = new BallBlob(color, cx, cy, radiusPx, distanceCm, angleDeg, touchingEdge, tooClose, true, saturation, frameW, frameH);
            b.straightLineCm = straightLineCm;
            b.forwardCm = forwardCm;
            b.sidewaysCm = sidewaysCm;
            b.heightCm = heightCm;
            b.elevationDeg = elevationDeg;
            return b;
        }
    }

    // Colour ranges and ball sizes come from BallDetectorPipeline
    protected abstract void colourMask(Mat hsv, BallColor c, Mat mask);

    protected abstract double diameterCm(BallColor c);

    // Settings (shown in VisionBench's variable tuner)
    public double focalLengthPxAt640 = 822.317;
    public double cameraTiltUpDeg = 0;
    public String snapshotFolder = System.getProperty("user.home") + "/Downloads/VisionBench/detections";
    public int snapshotEveryFrames = 90;
    public double minDistanceCm = 5;
    public double maxDistanceCm = 250;
    public double minReliableCm = 12;
    public int lockFrames = 3;
    public int holdFrames = 10;
    public int smoothingFrames = 25;
    public double changeThreshold = 0.03;
    public int changeFrames = 5;
    public boolean showMask = false;
    public BallColor maskColour = BallColor.YELLOW;
    public boolean preciseEdges = true;
    public boolean recoverGlare = true;
    public double glareMinV = 190;
    public double glareMaxS = 90;
    public boolean drawOverlay = true;

    // Check limits for a ball, and Control Hub time limits
    private static final double LOCK_EDGE = 0.55, KEEP_EDGE = 0.35;
    private static final double LOCK_FILL = 0.70, KEEP_FILL = 0.50;
    private static final double LOCK_OUTSIDE = 0.40, KEEP_OUTSIDE = 0.60;
    private static final double LOCK_OTHER = 0.12, KEEP_OTHER = 0.25;
    private static final double MIN_BALL_SATURATION = 60;
    private static final double REFLECTION_SATURATION = 0.85;
    private static final double MIN_RADIUS_PX_AT_640 = 8;
    private static final int RANSAC_TRIES = 150;
    private static final int MAX_EDGE_POINTS = 360;
    private static final int MAX_BLOBS_PER_COLOUR = 8;
    private static final int MAX_CIRCLES_PER_BLOB = 4;

    // State, latest results and reused images
    private volatile boolean suspend = false;
    private volatile boolean detect  = true;
    private volatile EnumMap<BallColor, Boolean> enabled = onlyYellow();
    private final Object lock = new Object();
    private final EnumMap<BallColor, BallBlob> latest = new EnumMap<>(BallColor.class);
    private volatile double lastFrameMs = 0;
    private final EnumMap<BallColor, Tracker> trackers = new EnumMap<>(BallColor.class);
    private final Telemetry telemetry;
    private int frameW, frameH;
    private double minRadiusPx;
    private final Mat rgb = new Mat();
    private final Mat hsv = new Mat();
    private final Mat mask = new Mat();
    private final Mat hierarchy = new Mat();
    private final Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(5, 5));
    private final Mat snapshot = new Mat();
    private int snapshotsSaved = 0, framesSinceSnapshot = 0;
    private final Mat glare = new Mat();
    private final Mat notColour = new Mat();
    private final Mat near = new Mat();
    private final Mat dist = new Mat();
    private static final double GROUP_PX_AT_640 = 30;
    private final Mat ballOrWhite = new Mat();

    // Constructors: no telemetry on the robot, telemetry in VisionBench
    protected BallBlobPipeline() { this(null); }
    protected BallBlobPipeline(Telemetry telemetry) {
        this.telemetry = telemetry;
        for (BallColor c : BallColor.values()) trackers.put(c, new Tracker(c));
    }
    private static EnumMap<BallColor, Boolean> onlyYellow() {
        EnumMap<BallColor, Boolean> m = new EnumMap<>(BallColor.class);
        for (BallColor c : BallColor.values()) m.put(c, c == BallColor.YELLOW);
        return m;
    }

    // Public API (same as stock Hive Vision)
    public BallBlob bestOf(BallColor color) {
        synchronized (lock) { return latest.get(color); }
    }
    public List<BallBlob> getDetections() {
        synchronized (lock) { return new ArrayList<>(latest.values()); }
    }
    public void suspendDetection() { detect = false; }
    public void resumeDetection()  { detect = true; }
    public void suspend()          { suspend = true; }
    public void resume()           { suspend = false; }

    public void setColors(BallColor... colours) {
        EnumMap<BallColor, Boolean> m = new EnumMap<>(BallColor.class);
        for (BallColor c : BallColor.values()) m.put(c, false);
        for (BallColor c : colours) m.put(c, true);
        enabled = m;
    }

    public double getLastFrameMs() { return lastFrameMs; }

    // Set up: picture size and lens (SDK calibration, else C270 values)
    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameW = width;
        frameH = height;
        minRadiusPx = MIN_RADIUS_PX_AT_640 * width / 640.0;
        if (calibration != null && !calibration.isDegenerate() && calibration.focalLengthX > 0) {
            lensF = calibration.focalLengthX;
            lensCx = calibration.principalPointX;
            lensCy = calibration.principalPointY;
            float[] d = calibration.distortionCoefficients;
            lensK1 = d != null && d.length > 0 ? d[0] : 0;
            lensK2 = d != null && d.length > 1 ? d[1] : 0;
            lensK3 = d != null && d.length > 4 ? d[4] : 0;
        } else {
            lensF = focalLengthPxAt640 * width / 640.0;
            lensCx = LENS_CX * width / 640.0;
            lensCy = LENS_CY * height / 480.0;
            lensK1 = K1;
            lensK2 = K2;
            lensK3 = K3;
        }
    }

    // Each frame: colour mask for each colour, then find and track the ball
    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (suspend) return null;
        long t0 = System.nanoTime();
        EnumMap<BallColor, BallBlob> results = new EnumMap<>(BallColor.class);

        if (detect) {
            if (frame.channels() == 4) Imgproc.cvtColor(frame, rgb, Imgproc.COLOR_RGBA2RGB);
            else frame.copyTo(rgb);
            Imgproc.cvtColor(rgb, hsv, Imgproc.COLOR_RGB2HSV);
            EnumMap<BallColor, Boolean> on = enabled;
            for (BallColor c : BallColor.values()) {
                if (!on.get(c)) {
                    trackers.get(c).reset();
                    continue;
                }
                colourMask(hsv, c, mask);
                Core.inRange(hsv, new Scalar(0, 0, glareMinV), new Scalar(180, glareMaxS, 255), ballOrWhite);
                Core.bitwise_or(ballOrWhite, mask, ballOrWhite);
                if (recoverGlare) addGlareNearColour(mask);
                Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, kernel);
                Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, kernel);
                if (showMask && c == maskColour) {
                    Imgproc.cvtColor(mask, frame, frame.channels() == 4 ? Imgproc.COLOR_GRAY2RGBA : Imgproc.COLOR_GRAY2RGB);
                }
                BallBlob b = trackers.get(c).update(mask, frame);
                if (b != null) results.put(c, b);
            }
        }

        // VisionBench only: save a picture when a ball locks and every few seconds while locked
        if (telemetry != null && snapshotFolder != null && !snapshotFolder.isEmpty() && snapshotsSaved < 500) {
            boolean save = false;
            boolean anyLocked = false;
            for (BallColor c : BallColor.values()) {
                Tracker t = trackers.get(c);
                if (t.lockedThisFrame) save = true;
                t.lockedThisFrame = false;
                if (t.locked) anyLocked = true;
            }
            if (anyLocked && ++framesSinceSnapshot >= snapshotEveryFrames) save = true;
            if (save) {
                framesSinceSnapshot = 0;
                try {
                    Imgproc.cvtColor(frame, snapshot, frame.channels() == 4 ? Imgproc.COLOR_RGBA2BGR : Imgproc.COLOR_RGB2BGR);
                    int y = snapshot.rows() - 12;
                    for (BallColor c : BallColor.values()) {
                        BallBlob b = results.get(c);
                        Tracker t = trackers.get(c);
                        if (b == null) continue;
                        Imgproc.putText(snapshot, String.format("%s: horizontal %.1f, straight %.1f, this frame %.1f, edge pts %d, lock changes %d",
                                c, b.distanceCm, b.straightLineCm, t.lastRawCm, t.lastFitPoints, t.lockChanges),
                                new Point(8, y), Imgproc.FONT_HERSHEY_SIMPLEX, 0.42, new Scalar(255, 255, 255), 1);
                        y -= 16;
                    }
                    String name = snapshotFolder + "/" + System.currentTimeMillis() + ".png";
                    if (org.opencv.imgcodecs.Imgcodecs.imwrite(name, snapshot)) snapshotsSaved++;
                    else snapshotsSaved = 500;
                } catch (Exception e) {
                    snapshotsSaved = 500;
                }
            }
        }

        // Publish results, then telemetry
        synchronized (lock) {
            latest.clear();
            latest.putAll(results);
        }
        lastFrameMs = (System.nanoTime() - t0) / 1e6;
        if (telemetry != null) {
            for (BallColor c : BallColor.values()) {
                if (!enabled.get(c)) continue;
                BallBlob b = results.get(c);
                String name = c == BallColor.YELLOW ? "Pollen" : c.name().charAt(0) + c.name().substring(1).toLowerCase() + " nectar";
                Tracker t = trackers.get(c);
                if (b == null && t.candFrames > 0 && t.candInfo != null) {
                    Circle ci = t.candInfo;
                    telemetry.addData(name, "checking %d/%d  (edge %.2f, filled %.2f, outside %.2f, other colour %.2f)",
                            t.candFrames, 2 * lockFrames, ci.edge, ci.fill, ci.outside, ci.other);
                } else if (b == null) telemetry.addData(name, "none");
                else if (b.tooClose) telemetry.addData(name, "TOO CLOSE (< %.0f cm)", minReliableCm);
                else {
                    telemetry.addData(name, "%.1f cm straight line, %.1f deg from horizontal%s", b.straightLineCm, b.elevationDeg, b.held ? " (hidden, held)" : "");
                    telemetry.addData(name + " horizontal", "%.1f cm", b.distanceCm);
                    telemetry.addData(name + " detail", "this frame %.1f, %.1f deg left/right, edge points %d/72, lock changes %d",
                            t.lastRawCm, b.angleDeg, t.lastFitPoints, t.lockChanges);
                }
            }
            telemetry.addData("Frame time", "%.1f ms", lastFrameMs);
            telemetry.update();
        }
        return null;
    }

    // Count blown-out white as ball only inside the outline of nearby ball colour
    private void addGlareNearColour(Mat m) {
        if (Core.countNonZero(m) == 0) return;
        double reach = GROUP_PX_AT_640 * frameW / 640.0;
        Core.bitwise_not(m, notColour);
        Imgproc.distanceTransform(notColour, dist, Imgproc.DIST_L2, 3);
        Imgproc.threshold(dist, near, reach, 255, Imgproc.THRESH_BINARY_INV);
        near.convertTo(near, CvType.CV_8U);
        List<MatOfPoint> groups = new ArrayList<>();
        Imgproc.findContours(near, groups, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
        List<MatOfPoint> hulls = new ArrayList<>();
        for (MatOfPoint g : groups) {
            MatOfInt idx = new MatOfInt();
            Imgproc.convexHull(g, idx);
            Point[] pts = g.toArray();
            int[] ii = idx.toArray();
            Point[] hp = new Point[ii.length];
            for (int k = 0; k < ii.length; k++) hp[k] = pts[ii[k]];
            hulls.add(new MatOfPoint(hp));
            idx.release();
            g.release();
        }
        near.setTo(new Scalar(0));
        if (!hulls.isEmpty()) Imgproc.fillPoly(near, hulls, new Scalar(255));
        for (MatOfPoint h : hulls) h.release();
        Imgproc.distanceTransform(near, dist, Imgproc.DIST_L2, 3);
        Imgproc.threshold(dist, near, reach, 255, Imgproc.THRESH_BINARY);
        near.convertTo(near, CvType.CV_8U);

        Core.inRange(hsv, new Scalar(0, 0, glareMinV), new Scalar(180, glareMaxS, 255), glare);
        Core.bitwise_and(glare, near, glare);
        Core.bitwise_or(m, glare, m);
    }

    // Overlay is drawn onto the picture in processFrame instead
    @Override
    public void onDrawFrame(android.graphics.Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }

    // A possible ball and its check scores
    private static class Circle {
        double x, y, r, edge, fill, outside, saturation;
        double other;
        boolean cutOff;
        boolean nearlyStrict() {
            return other <= 0.08 && edge >= 0.30 && fill >= 0.65 && outside <= 0.30;
        }

        boolean strict() {
            return other <= LOCK_OTHER
                    && ((edge >= LOCK_EDGE && fill >= LOCK_FILL && outside <= LOCK_OUTSIDE)
                        || (edge >= 0.40 && fill >= 0.75 && outside <= 0.20));
        }
    }

    // Lock-on tracker for one colour: checks, locking, holding and distance smoothing
    private class Tracker {
        final BallColor colour;
        boolean locked = false;
        double lockX, lockY, lockR;
        int missed = 0;
        BallBlob last = null;
        double shownDistance = 0;
        final double[] history = new double[60];
        int historyCount = 0, historyNext = 0;
        double candX, candY, candR;
        int candFrames = 0, candMisses = 0;
        Circle candInfo = null;
        double lastLockX, lastLockY, lastLockR;
        int lockChanges = 0;
        int outlierRun = 0;
        double lastRawCm = 0;
        int lastFitPoints = 0;
        int changeRun = 0;
        double[] shownGeom = null;
        boolean lockedThisFrame = false;
        Tracker(BallColor c) { colour = c; }
        void reset() {
            shownGeom = null;
            locked = false;
            missed = 0;
            last = null;
            historyCount = 0;
            shownDistance = 0;
            candFrames = 0;
            candMisses = 0;
        }

        // Find circles in the colour blobs (biggest blobs only)
        BallBlob update(Mat m, Mat frame) {
            double f = lensF;
            double ballCm = diameterCm(colour);
            List<MatOfPoint> contours = new ArrayList<>();
            Imgproc.findContours(m, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_NONE);
            double[] areas = new double[contours.size()];
            double hugeBlobArea = 0;
            for (int i = 0; i < contours.size(); i++) {
                areas[i] = Imgproc.contourArea(contours.get(i));
                if (areas[i] > 0.45 * frameW * frameH) {
                    Rect bb = Imgproc.boundingRect(contours.get(i));
                    int sides = (bb.x <= 1 ? 1 : 0) + (bb.y <= 1 ? 1 : 0)
                            + (bb.x + bb.width >= frameW - 1 ? 1 : 0) + (bb.y + bb.height >= frameH - 1 ? 1 : 0);
                    if (sides >= 2) hugeBlobArea = Math.max(hugeBlobArea, areas[i]);
                }
            }
            double[] sorted = areas.clone();
            Arrays.sort(sorted);
            double cutoff = sorted.length > MAX_BLOBS_PER_COLOUR ? sorted[sorted.length - MAX_BLOBS_PER_COLOUR] : 0;
            double minArea = Math.PI * minRadiusPx * minRadiusPx * 0.5;
            List<Circle> circles = new ArrayList<>();
            for (int i = 0; i < contours.size(); i++) {
                if (areas[i] >= minArea && areas[i] >= cutoff) {
                    findCircles(contours.get(i).toArray(), m, f, ballCm, circles);
                }
                contours.get(i).release();
            }

            // Biggest first; drop circles inside bigger ones and duller smaller copies (reflections)
            java.util.Collections.sort(circles, new java.util.Comparator<Circle>() {
                @Override
                public int compare(Circle a, Circle b) { return Double.compare(b.r, a.r); }
            });
            List<Circle> kept = new ArrayList<>();
            for (Circle c : circles) {
                boolean inside = false;
                for (Circle big : kept) {
                    if (Math.hypot(c.x - big.x, c.y - big.y) < big.r) { inside = true; break; }
                }
                if (!inside) kept.add(c);
            }
            circles = kept;
            kept = new ArrayList<>();
            for (Circle c : circles) {
                boolean reflection = false;
                for (Circle big : kept) {
                    if (big.r > c.r * 1.1 && big.fill >= LOCK_FILL
                            && c.saturation < REFLECTION_SATURATION * big.saturation) { reflection = true; break; }
                }
                if (!reflection) kept.add(c);
            }
            circles = kept;

            kept = new ArrayList<>();
            for (Circle c : circles) {
                // Drop a circle just below a ball and no bigger than it (floor reflection)
                boolean below = false;
                for (Circle o : circles) {
                    if (o != c && c.y > o.y && Math.abs(c.x - o.x) < 0.5 * Math.max(c.r, o.r)
                            && c.y - o.y < 1.15 * (c.r + o.r)
                            && c.r <= 1.15 * o.r) { below = true; break; }
                }
                if (!below) kept.add(c);
            }
            circles = kept;

            // Picture almost all ball colour: ball against the lens
            boolean explained = false;
            for (Circle c : circles) {
                if (c.strict() && c.r >= 0.5 * Math.sqrt(hugeBlobArea / Math.PI)) { explained = true; break; }
            }
            if (hugeBlobArea > 0 && !explained) {
                reset();
                double d = ballCm * f / Math.min(frameW, frameH);
                BallBlob b = new BallBlob(colour, frameW / 2.0, frameH / 2.0, Math.min(frameW, frameH) / 2.0,
                        d, 0, true, true, false, 0, frameW, frameH);
                if (drawOverlay) {
                    Imgproc.putText(frame, "TOO CLOSE " + label(), new Point(20, 40 + 30 * colour.ordinal()),
                            Imgproc.FONT_HERSHEY_SIMPLEX, 0.8, drawColour(), 2);
                }
                return b;
            }

            // The locked ball: the circle that moved least since last frame
            Circle match = null;
            if (locked) {
                double bestMove = Double.MAX_VALUE;
                for (Circle c : circles) {
                    double move = Math.hypot(c.x - lockX, c.y - lockY);
                    if (move < Math.max(lockR, 15) && Math.abs(c.r - lockR) < 0.3 * lockR && move < bestMove) {
                        bestMove = move;
                        match = c;
                    }
                }
            }

            // A new candidate must pass the checks and have a real round edge
            Circle cand = null;
            int tries = 0;
            for (int pass = 0; pass < 2 && cand == null; pass++) {
                if (pass == 1 && locked) break;
                for (Circle c : circles) {
                    if (c == match) continue;
                    if (pass == 0 ? !c.strict() : !c.nearlyStrict()) continue;
                    if (locked && c.r < 1.15 * lockR) continue;
                    if (preciseEdges) {
                        if (++tries > 3) break;
                        double[] fine = refineEdge(c, colour);
                        if (!roundEnough(fine, 1.0)) continue;
                        int warnings = 0;
                        if (c.fill < 0.86) warnings++;
                        if (c.other > 0.07) warnings++;
                        if (fine[4] > 0.005 && fine[4] * fine[2] > 0.33) warnings++;
                        boolean excellentEdge = fine[3] >= 50 && fine[4] * fine[2] <= 0.25;
                        if (warnings >= 2 && !excellentEdge) continue;
                    }
                    cand = c;
                    break;
                }
            }

            // Lock after enough frames in a row on the same candidate
            Circle checking = null;
            int needed = 2 * lockFrames;
            if (cand != null) {
                boolean same = candFrames > 0 && Math.hypot(cand.x - candX, cand.y - candY) < Math.max(candR * 0.6, 10)
                        && Math.abs(cand.r - candR) < 0.3 * candR;
                int points = cand.strict() ? 2 : 1;
                candFrames = same ? candFrames + points : points;
                candMisses = 0;
                candX = cand.x;
                candY = cand.y;
                candR = cand.r;
                candInfo = cand;
                checking = cand;
                if (candFrames >= needed) {
                    Circle strictNewLocked = cand;
                    boolean sameBall = lastLockR > 0
                            && Math.hypot(cand.x - lastLockX, cand.y - lastLockY) < Math.max(lastLockR, 15)
                            && Math.abs(cand.r - lastLockR) < 0.2 * lastLockR;
                    int keepCount = historyCount, keepNext = historyNext;
                    double keepShown = shownDistance;
                    reset();
                    if (sameBall) {
                        historyCount = keepCount;
                        historyNext = keepNext;
                        shownDistance = keepShown;
                    } else {
                        lockChanges++;
                    }
                    lockedThisFrame = true;
                    locked = true;
                    match = strictNewLocked;
                    checking = null;
                }
            } else if (candFrames > 0 && ++candMisses > 1) {
                candFrames = 0;
                candMisses = 0;
            }

            // Locked ball must keep a real round edge (else counts as not seen)
            double[] fine = null;
            if (locked && match != null && preciseEdges) {
                fine = refineEdge(match, colour);
                if (!roundEnough(fine, 2.0)) {
                    fine = null;
                    match = null;
                    lastFitPoints = 0;
                }
            }

            // Distance from the exact edge fit, smoothed; result with geometry, or held reading
            BallBlob result;
            if (locked && match != null) {
                missed = 0;
                lockX = match.x;
                lockY = match.y;
                lockR = match.r;
                lastLockX = match.x;
                lastLockY = match.y;
                lastLockR = match.r;
                double mx = fine != null ? fine[0] : match.x, my = fine != null ? fine[1] : match.y;
                double mr = fine != null ? fine[2] : match.r;
                lastFitPoints = fine != null ? (int) fine[3] : 0;
                double[] dir = new double[3];
                double dEq;
                if (fine != null) {
                    dir[0] = fine[7]; dir[1] = fine[8]; dir[2] = fine[9];
                    dEq = 2 * f * fine[10];
                } else {
                    ray(mx, my, f, dir);
                    dEq = mr * 2 / offAxisFactor(mx, my, f);
                }
                lastRawCm = ballCm * f / dEq;
                double dist = ballCm * f / addAndMedian(dEq);
                boolean update = false;
                if (shownDistance == 0) {
                    update = true;
                } else if (Math.abs(dist - shownDistance) > changeThreshold * shownDistance) {
                    update = ++changeRun >= changeFrames;
                } else {
                    changeRun = 0;
                }
                if (update || shownGeom == null) {
                    if (update) shownDistance = dist;
                    changeRun = 0;
                    shownGeom = geometry(shownDistance, dir);
                }
                double angle = Math.toDegrees(Math.atan2(dir[0], dir[2]));
                result = new BallBlob(colour, mx, my, mr, shownGeom[0], angle,
                        match.cutOff, shownDistance < minReliableCm, false, match.saturation, frameW, frameH);
                result.straightLineCm = shownDistance;
                result.forwardCm = shownGeom[1];
                result.sidewaysCm = shownGeom[2];
                result.heightCm = shownGeom[3];
                result.elevationDeg = Math.toDegrees(Math.atan2(shownGeom[3], shownGeom[0]));
            } else if (locked && ++missed <= holdFrames && last != null) {
                result = last.held ? last : last.asHeld(frameW, frameH);
            } else {
                int keepCand = candFrames, keepMiss = candMisses;
                reset();
                candFrames = keepCand;
                candMisses = keepMiss;
                result = null;
            }
            last = result;

            if (drawOverlay) {
                // Draw the circle, cross and distance on the picture
                if (checking != null) {
                    Imgproc.circle(frame, new Point(checking.x, checking.y), (int) Math.round(checking.r),
                            new Scalar(160, 160, 160), 1);
                }
                if (result != null) {
                    Scalar col = result.tooClose ? new Scalar(255, 140, 0) : drawColour();
                    Point c = new Point(result.cx, result.cy);
                    Imgproc.circle(frame, c, (int) Math.round(result.radiusPx), col, result.held ? 1 : 3);
                    Imgproc.drawMarker(frame, c, col, Imgproc.MARKER_CROSS, 16, 2);
                    double lx = Math.min(Math.max(c.x - 50, 5), frameW - 170);
                    double ly = Math.min(Math.max(c.y - result.radiusPx - 8, 22), frameH - 10);
                    Imgproc.putText(frame, String.format("%s %.1f cm", label(), result.distanceCm), new Point(lx, ly),
                            Imgproc.FONT_HERSHEY_SIMPLEX, 0.6, col, 2);
                }
            }
            return result;
        }

        // Label text and drawing colour
        String label() {
            return colour == BallColor.YELLOW ? "POLLEN" : colour.name() + " NECTAR";
        }
        Scalar drawColour() {
            switch (colour) {
                case YELLOW: return new Scalar(0, 255, 0);
                case RED:    return new Scalar(255, 60, 60);
                default:     return new Scalar(60, 160, 255);
            }
        }

        // Smoothing: ignore odd frames, average the middle half of recent frames
        double addAndMedian(double diameterPx) {
            int n = Math.max(1, Math.min(smoothingFrames, history.length));
            if (historyCount >= 5) {
                double med = median(n);
                if (Math.abs(diameterPx - med) > 0.15 * med && ++outlierRun < 5) return med;
            }
            outlierRun = 0;
            historyNext %= n;
            history[historyNext] = diameterPx;
            historyNext = (historyNext + 1) % n;
            historyCount = Math.min(historyCount + 1, n);
            return median(n);
        }
        double median(int n) {
            double[] recent = new double[historyCount];
            for (int i = 0; i < historyCount; i++) recent[i] = history[(historyNext - 1 - i + n) % n];
            Arrays.sort(recent);
            int lo = historyCount / 4, hi = historyCount - historyCount / 4;
            if (hi <= lo) return recent[historyCount / 2];
            double sum = 0;
            for (int i = lo; i < hi; i++) sum += recent[i];
            return sum / (hi - lo);
        }
    }

    // Off-centre size correction, used only when there is no precise edge
    private double offAxisFactor(double px, double py, double f) {
        double dx = px - lensCx, dy = py - lensCy;
        double cos = f / Math.sqrt(dx * dx + dy * dy + f * f);
        return 0.5 * (1 / cos + 1 / (cos * cos));
    }

    // Straight line + direction to horizontal, forward, sideways and height (camera tilt)
    private double[] geometry(double straightCm, double[] dir) {
        double x = straightCm * dir[0], y = straightCm * dir[1], z = straightCm * dir[2];
        double th = Math.toRadians(-cameraTiltUpDeg);
        double forward = z * Math.cos(th) - y * Math.sin(th);
        double down = z * Math.sin(th) + y * Math.cos(th);
        return new double[]{Math.hypot(x, forward), forward, x, -down};
    }

    // Precise edge: settings and working space
    public Mat dbgFrame;
    private final Mat labRoi = new Mat();
    private final Mat chan8 = new Mat();
    private final Mat chanF = new Mat();
    private float[] chanBuf = new float[0];
    private static final int RAYS = 72;
    private static final int MIN_EDGE_POINTS = 22;
    private static final double MAX_EDGE_RMS = 0.01;

    // Precise edge: two passes, keep the better one
    private double[] refineEdge(Circle c, BallColor colour) {
        double[] first = refinePass(c.x, c.y, c.r, colour);
        if (first == null) return null;
        double[] second = refinePass(first[0], first[1], first[2], colour);
        double[] out = first;
        if (second != null && (second[4] * second[2] < first[4] * first[2] * 0.9
                || (second[4] * second[2] <= first[4] * first[2] * 1.1 && second[3] > first[3]))) out = second;
        if (Math.abs(out[2] - c.r) > 0.2 * c.r || Math.hypot(out[0] - c.x, out[1] - c.y) > 0.3 * c.r) return null;
        return out;
    }

    // Precise edge: find the ball's edge along 72 rays to a fraction of a pixel
    private double[] refinePass(double ccx, double ccy, double r, BallColor colour) {
        double reach = 1.55 * r;
        int x0 = (int) Math.max(0, Math.floor(ccx - reach - 3)), y0 = (int) Math.max(0, Math.floor(ccy - reach - 3));
        int x1 = (int) Math.min(frameW, Math.ceil(ccx + reach + 3)), y1 = (int) Math.min(frameH, Math.ceil(ccy + reach + 3));
        if (x1 - x0 < 10 || y1 - y0 < 10) return null;
        Mat roi = rgb.submat(y0, y1, x0, x1);
        Imgproc.cvtColor(roi, labRoi, Imgproc.COLOR_RGB2Lab);
        roi.release();
        int ch = colour == BallColor.RED ? 1 : 2;
        double sign = colour == BallColor.BLUE ? -1 : 1;
        Core.extractChannel(labRoi, chan8, ch);
        chan8.convertTo(chanF, CvType.CV_32F, sign, -sign * 128);
        double blur = Math.max(1.0, Math.min(2.5, r / 50));
        Imgproc.GaussianBlur(chanF, chanF, new Size(0, 0), blur);
        int w = chanF.cols(), h = chanF.rows();
        if (chanBuf.length < w * h) chanBuf = new float[w * h];
        chanF.get(0, 0, chanBuf);
        double cx = ccx - x0, cy = ccy - y0;
        double step = Math.max(0.4, r / 120);
        double tMin = 0.7 * r, tMax = 1.3 * r, tEnd = 1.5 * r;
        int n = (int) ((tEnd - tMin) / step) + 1;
        int nSearch = (int) ((tMax - tMin) / step);
        double[] v = new double[n];
        double[] px = new double[RAYS], py = new double[RAYS];
        int count = 0;
        double probe = Math.max(3, 0.05 * r);
        int probeSteps = (int) Math.ceil(probe / step);
        int afterSteps = (int) Math.ceil(0.15 * r / step);
        for (int k = 0; k < RAYS; k++) {
            double ang = 2 * Math.PI * k / RAYS, dx = Math.cos(ang), dy = Math.sin(ang);
            double ex = ccx + dx * tMax, ey = ccy + dy * tMax;
            if (ex < 2 || ey < 2 || ex > frameW - 3 || ey > frameH - 3) continue;
            for (int j = 0; j < n; j++) {
                double t = tMin + j * step;
                v[j] = sample(chanBuf, w, h, cx + dx * t, cy + dy * t);
            }
            int best = -1;
            for (int j = Math.min(nSearch, n - 2); j >= 1; j--) {
                double d = v[j + 1] - v[j - 1];
                if (-d / (2 * step) < 2.0) continue;
                if (j + 2 < n && v[j + 2] - v[j] < d) continue;
                if (j - 2 >= 0 && v[j] - v[j - 2] < d) continue;
                int ji = Math.max(0, j - probeSteps), jo = Math.min(n - 1, j + probeSteps);
                double inside = v[ji], outside = v[jo];
                if (inside < 18 || inside - outside < 12) continue;
                double maxAfter = -1e9;
                for (int q = jo; q < Math.min(n, jo + afterSteps); q++) maxAfter = Math.max(maxAfter, v[q]);
                if (maxAfter > outside + 0.5 * (inside - outside)) continue;
                best = j;
                break;
            }
            if (best < 1) continue;
            double dm = v[best] - v[Math.max(0, best - 2)], d0 = v[best + 1] - v[best - 1];
            double dp = v[Math.min(n - 1, best + 2)] - v[best];
            double den = dm - 2 * d0 + dp;
            double off = Math.abs(den) > 1e-6 ? 0.5 * (dm - dp) / den : 0;
            off = Math.max(-1, Math.min(1, off));
            double t = tMin + (best + off) * step;
            px[count] = ccx + dx * t;
            py[count] = ccy + dy * t;
            count++;
        }
        if (System.getProperty("hvdebug") != null && dbgFrame != null) {
            for (int i = 0; i < count; i++) Imgproc.circle(dbgFrame, new Point(px[i], py[i]), 2, new Scalar(255, 0, 255), -1);
            System.out.printf("  refine: start (%.0f,%.0f) r=%.1f, edge points %d%n", ccx, ccy, r, count);
        }

        // Exact fit: edge directions (lens distortion removed) fitted with a cone
        if (count < 18) return null;
        double f = lensF;
        if (rayX.length < count) { rayX = new double[count]; rayY = new double[count]; rayZ = new double[count]; }
        for (int i = 0; i < count; i++) {
            ray(px[i], py[i], f, tmp3);
            rayX[i] = tmp3[0]; rayY[i] = tmp3[1]; rayZ[i] = tmp3[2];
        }
        double betaStart = Math.atan(r / f);
        double thr = Math.max(1.0 / r, 0.01) * betaStart;
        boolean[] use = new boolean[count];
        int bestIn = -1;
        double[] best = null;
        ray(ccx, ccy, f, tmp3);
        double sx0 = tmp3[0], sy0 = tmp3[1], sz0 = tmp3[2];
        for (int it = 0; it < EDGE_RANSAC_TRIES; it++) {
            int i1 = edgeRnd.nextInt(count), i2 = edgeRnd.nextInt(count), i3 = edgeRnd.nextInt(count);
            if (i1 == i2 || i2 == i3 || i1 == i3) continue;
            double[] cone = coneThrough(i1, i2, i3);
            if (cone == null || Math.abs(cone[3] - betaStart) > 0.3 * betaStart
                    || Math.acos(Math.min(1, cone[0] * sx0 + cone[1] * sy0 + cone[2] * sz0)) > 0.35 * betaStart) continue;
            double lo = Math.cos(cone[3] + thr), hi = Math.cos(Math.max(0, cone[3] - thr));
            int in = 0;
            for (int i = 0; i < count; i++) {
                double d = cone[0] * rayX[i] + cone[1] * rayY[i] + cone[2] * rayZ[i];
                if (d >= lo && d <= hi) in++;
            }
            if (in > bestIn) { bestIn = in; best = cone; }
        }
        if (bestIn < 3) return null;
        double[] cone = best;
        int used = 0;
        for (int round = 0; round < 2; round++) {
            used = 0;
            for (int i = 0; i < count; i++) {
                use[i] = Math.abs(coneError(cone, i)) <= thr;
                if (use[i]) used++;
            }
            if (used < 15) return null;
            double[] fit = coneFit(use, count);
            if (fit == null) return null;
            cone = fit;
        }
        used = 0;
        double ss = 0;
        double[] all = new double[count];
        for (int i = 0; i < count; i++) {
            double e = coneError(cone, i);
            use[i] = Math.abs(e) <= thr;
            if (use[i]) { used++; ss += e * e; }
            all[i] = Math.abs(e);
        }
        if (used < 3) return null;
        double rmsRel = Math.sqrt(ss / used) / cone[3];
        Arrays.sort(all);
        double medRel = all[count / 2] / cone[3];
        double[] circ = kasa(px, py, use, count);
        if (circ == null) return null;
        if (System.getProperty("hvdebug") != null) System.out.printf("  refine: fit (%.1f,%.1f) r=%.1f using %d%n", circ[0], circ[1], circ[2], used);
        return new double[]{circ[0], circ[1], circ[2], used, rmsRel, used / (double) count, medRel,
                cone[0], cone[1], cone[2], Math.sin(cone[3])};
    }

    // Lens: C270 values from the FTC SDK built-in calibration
    public boolean correctLensDistortion = true;
    private static final double LENS_CX = 319.495, LENS_CY = 242.502;
    private static final double K1 = -0.0449369, K2 = 1.17277, K3 = -3.63244;
    private double lensF = 822.317, lensCx = LENS_CX, lensCy = LENS_CY, lensK1 = K1, lensK2 = K2, lensK3 = K3;
    private double[] rayX = new double[0], rayY = new double[0], rayZ = new double[0];
    private final double[] tmp3 = new double[3];

    // Pixel to direction from the lens, with the distortion taken out
    private void ray(double px, double py, double f, double[] out) {
        double xd = (px - lensCx) / f, yd = (py - lensCy) / f;
        double x = xd, y = yd;
        if (correctLensDistortion) {
            for (int k = 0; k < 10; k++) {
                double r2 = x * x + y * y;
                double sc = 1 + r2 * (lensK1 + r2 * (lensK2 + r2 * lensK3));
                x = xd / sc;
                y = yd / sc;
            }
        }
        double n = Math.sqrt(x * x + y * y + 1);
        out[0] = x / n; out[1] = y / n; out[2] = 1 / n;
    }

    // Cone maths: direction to the ball and its angular radius
    private static double[] coneFromW(double wx, double wy, double wz) {
        double n = Math.sqrt(wx * wx + wy * wy + wz * wz);
        if (!(n > 1.0000001) || wz <= 0) return null;
        return new double[]{wx / n, wy / n, wz / n, Math.acos(1 / n)};
    }
    private double[] coneThrough(int a, int b, int c) {
        double a1 = rayX[a], b1 = rayY[a], c1 = rayZ[a];
        double a2 = rayX[b], b2 = rayY[b], c2 = rayZ[b];
        double a3 = rayX[c], b3 = rayY[c], c3 = rayZ[c];
        double det = a1 * (b2 * c3 - b3 * c2) - b1 * (a2 * c3 - a3 * c2) + c1 * (a2 * b3 - a3 * b2);
        if (Math.abs(det) < 1e-12) return null;
        double wx = ((b2 * c3 - b3 * c2) - b1 * (c3 - c2) + c1 * (b3 - b2)) / det;
        double wy = (a1 * (c3 - c2) - (a2 * c3 - a3 * c2) + c1 * (a2 - a3)) / det;
        double wz = (a1 * (b2 - b3) - b1 * (a2 - a3) + (a2 * b3 - a3 * b2)) / det;
        return coneFromW(wx, wy, wz);
    }
    private double[] coneFit(boolean[] use, int count) {
        double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0, bx = 0, by = 0, bz = 0;
        for (int i = 0; i < count; i++) {
            if (!use[i]) continue;
            double x = rayX[i], y = rayY[i], z = rayZ[i];
            sxx += x * x; sxy += x * y; sxz += x * z; syy += y * y; syz += y * z; szz += z * z;
            bx += x; by += y; bz += z;
        }
        double det = sxx * (syy * szz - syz * syz) - sxy * (sxy * szz - syz * sxz) + sxz * (sxy * syz - syy * sxz);
        if (Math.abs(det) < 1e-18) return null;
        double wx = (bx * (syy * szz - syz * syz) - sxy * (by * szz - syz * bz) + sxz * (by * syz - syy * bz)) / det;
        double wy = (sxx * (by * szz - syz * bz) - bx * (sxy * szz - syz * sxz) + sxz * (sxy * bz - by * sxz)) / det;
        double wz = (sxx * (syy * bz - by * syz) - sxy * (sxy * bz - by * sxz) + bx * (sxy * syz - syy * sxz)) / det;
        return coneFromW(wx, wy, wz);
    }
    private double coneError(double[] cone, int i) {
        double d = cone[0] * rayX[i] + cone[1] * rayY[i] + cone[2] * rayZ[i];
        return Math.acos(Math.max(-1, Math.min(1, d))) - cone[3];
    }

    // Is the edge round enough to be a ball?
    private static boolean roundEnough(double[] fine, double slack) {
        if (fine == null || fine[3] < MIN_EDGE_POINTS) return false;
        double r = fine[2], rmsPx = fine[4] * r;
        return rmsPx <= slack * Math.max(MAX_EDGE_RMS * r, 0.6);
    }

    // Fixed random seed: same picture gives the same answer
    private final Random edgeRnd = new Random(7);
    private static final int EDGE_RANSAC_TRIES = 120;

    // Geometry helpers: circle through 3 points, image sampling, least-squares circle
    private static double[] circleThrough(double x1, double y1, double x2, double y2, double x3, double y3) {
        double d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2));
        if (Math.abs(d) < 1e-9) return null;
        double s1 = x1 * x1 + y1 * y1, s2 = x2 * x2 + y2 * y2, s3 = x3 * x3 + y3 * y3;
        double ux = (s1 * (y2 - y3) + s2 * (y3 - y1) + s3 * (y1 - y2)) / d;
        double uy = (s1 * (x3 - x2) + s2 * (x1 - x3) + s3 * (x2 - x1)) / d;
        return new double[]{ux, uy, Math.hypot(x1 - ux, y1 - uy)};
    }
    private static double sample(float[] b, int w, int h, double x, double y) {
        if (x < 0) x = 0;
        if (y < 0) y = 0;
        if (x > w - 1.001) x = w - 1.001;
        if (y > h - 1.001) y = h - 1.001;
        int ix = (int) x, iy = (int) y;
        double ax = x - ix, ay = y - iy;
        int i = iy * w + ix;
        return (b[i] * (1 - ax) + b[i + 1] * ax) * (1 - ay) + (b[i + w] * (1 - ax) + b[i + w + 1] * ax) * ay;
    }
    private static double[] kasa(double[] xs, double[] ys, boolean[] use, int count) {
        double mx = 0, my = 0;
        int m = 0;
        for (int i = 0; i < count; i++) if (use[i]) { mx += xs[i]; my += ys[i]; m++; }
        if (m < 3) return null;
        mx /= m; my /= m;
        double suu = 0, svv = 0, suv = 0, suuu = 0, svvv = 0, suvv = 0, svuu = 0;
        for (int i = 0; i < count; i++) {
            if (!use[i]) continue;
            double u = xs[i] - mx, v = ys[i] - my;
            suu += u * u; svv += v * v; suv += u * v;
            suuu += u * u * u; svvv += v * v * v; suvv += u * v * v; svuu += v * u * u;
        }
        double det = suu * svv - suv * suv;
        if (Math.abs(det) < 1e-9) return null;
        double b1 = 0.5 * (suuu + suvv), b2 = 0.5 * (svvv + svuu);
        double uc = (b1 * svv - b2 * suv) / det, vc = (suu * b2 - suv * b1) / det;
        double r = Math.sqrt(uc * uc + vc * vc + (suu + svv) / m);
        return new double[]{uc + mx, vc + my, r};
    }

    // Rough circles on a blob outline and their check scores
    private void findCircles(Point[] contour, Mat m, double f, double ballCm, List<Circle> out) {
        Random random = new Random(20261220L + contour.length);
        int step = Math.max(1, contour.length / MAX_EDGE_POINTS);
        List<Point> pts = new ArrayList<>();
        for (int i = 0; i < contour.length; i += step) {
            Point p = contour[i];
            if (p.x > 1 && p.y > 1 && p.x < frameW - 2 && p.y < frameH - 2) pts.add(p);
        }
        double pointSpacing = step;
        int accepted = 0;
        for (int attempt = 0; attempt < MAX_CIRCLES_PER_BLOB + 2 && accepted < MAX_CIRCLES_PER_BLOB
                && pts.size() >= 10; attempt++) {
            double[] fit = ransacCircle(pts, random, pointSpacing);
            if (fit == null) return;
            Circle c = new Circle();
            c.x = fit[0];
            c.y = fit[1];
            c.r = fit[2] + 0.5;

            double visible = visibleFraction(c.x, c.y, c.r);
            c.edge = countInliers(pts, c.x, c.y, c.r) * pointSpacing / (2 * Math.PI * c.r * visible);
            c.cutOff = visible < 0.98;
            double dist = ballCm * f / (2 * c.r);
            boolean ok = c.r >= minRadiusPx && visible >= 0.25 && c.edge >= KEEP_EDGE
                    && dist >= minDistanceCm && dist <= maxDistanceCm;
            if (ok) {
                c.fill = fractionInRing(m, c.x, c.y, 0, c.r);
                ok = c.fill >= KEEP_FILL;
            }
            if (ok) {
                c.outside = fractionInRing(m, c.x, c.y, c.r * 1.08 + 2, c.r * 1.25 + 3);
                ok = c.outside <= KEEP_OUTSIDE;
            }
            if (ok) {
                c.saturation = meanSaturation(m, c.x, c.y, c.r);
                ok = c.saturation >= MIN_BALL_SATURATION;
            }
            if (ok) {
                c.other = 1 - fractionInRing(ballOrWhite, c.x, c.y, 0, c.r);
                ok = c.other <= KEEP_OTHER;
            }
            double tol = tolerance(c.r);
            List<Point> rest = new ArrayList<>();
            if (ok) {
                out.add(c);
                accepted++;
                for (Point p : pts) if (Math.hypot(p.x - c.x, p.y - c.y) > c.r + tol) rest.add(p);
            } else {
                for (Point p : pts) if (Math.abs(Math.hypot(p.x - c.x, p.y - c.y) - c.r) > tol) rest.add(p);
                if (rest.size() == pts.size()) return;
            }
            pts = rest;
        }
    }

    // RANSAC circle fitting helpers
    private static double tolerance(double r) {
        return Math.max(2.0, Math.min(0.03 * r, 5.0));
    }

    private double[] ransacCircle(List<Point> pts, Random random, double pointSpacing) {
        int n = pts.size();
        double[] best = null;
        int bestCount = 0;
        double maxR = 2.0 * Math.max(frameW, frameH);
        for (int t = 0; t < RANSAC_TRIES; t++) {
            Point a = pts.get(random.nextInt(n));
            Point b = pts.get(random.nextInt(n));
            Point c = pts.get(random.nextInt(n));
            double[] circ = circleFrom3(a, b, c);
            if (circ == null || circ[2] < minRadiusPx || circ[2] > maxR) continue;
            int count = countInliers(pts, circ[0], circ[1], circ[2]);
            if (count <= bestCount) continue;
            double vis = visibleFraction(circ[0], circ[1], circ[2]);
            if (vis < 0.25 || count * pointSpacing / (2 * Math.PI * circ[2] * vis) < KEEP_EDGE) continue;
            bestCount = count;
            best = circ;
        }
        if (best == null) return null;
        for (int k = 0; k < 3; k++) {
            List<Point> in = new ArrayList<>();
            double tol = tolerance(best[2]);
            for (Point p : pts) if (Math.abs(Math.hypot(p.x - best[0], p.y - best[1]) - best[2]) <= tol) in.add(p);
            double[] refined = leastSquaresCircle(in);
            if (refined == null || refined[2] > maxR) break;
            best = refined;
        }
        return best;
    }
    private static int countInliers(List<Point> pts, double cx, double cy, double r) {
        double tol = tolerance(r);
        int count = 0;
        for (int i = 0, n = pts.size(); i < n; i++) {
            Point p = pts.get(i);
            double dx = p.x - cx, dy = p.y - cy;
            if (Math.abs(Math.sqrt(dx * dx + dy * dy) - r) <= tol) count++;
        }
        return count;
    }
    private static double[] circleFrom3(Point a, Point b, Point c) {
        double d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
        if (Math.abs(d) < 1e-6) return null;
        double a2 = a.x * a.x + a.y * a.y, b2 = b.x * b.x + b.y * b.y, c2 = c.x * c.x + c.y * c.y;
        double ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
        double uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
        return new double[]{ux, uy, Math.hypot(a.x - ux, a.y - uy)};
    }
    private static double[] leastSquaresCircle(List<Point> pts) {
        int n = pts.size();
        if (n < 3) return null;
        double mx = 0, my = 0;
        for (Point p : pts) { mx += p.x; my += p.y; }
        mx /= n;
        my /= n;
        double suu = 0, svv = 0, suv = 0, suuu = 0, svvv = 0, suvv = 0, svuu = 0;
        for (Point p : pts) {
            double u = p.x - mx, v = p.y - my;
            suu += u * u; svv += v * v; suv += u * v;
            suuu += u * u * u; svvv += v * v * v;
            suvv += u * v * v; svuu += v * u * u;
        }
        double det = suu * svv - suv * suv;
        if (Math.abs(det) < 1e-9) return null;
        double rhs1 = 0.5 * (suuu + suvv), rhs2 = 0.5 * (svvv + svuu);
        double uc = (rhs1 * svv - rhs2 * suv) / det;
        double vc = (rhs2 * suu - rhs1 * suv) / det;
        return new double[]{uc + mx, vc + my, Math.sqrt(uc * uc + vc * vc + (suu + svv) / n)};
    }

    // Score helpers: part of circle in the picture, colour strength, share of ball colour
    private double visibleFraction(double cx, double cy, double r) {
        if (cx - r >= 0 && cy - r >= 0 && cx + r < frameW && cy + r < frameH) return 1.0;
        int inside = 0, samples = 72;
        for (int i = 0; i < samples; i++) {
            double ang = 2 * Math.PI * i / samples;
            double x = cx + r * Math.cos(ang), y = cy + r * Math.sin(ang);
            if (x >= 0 && y >= 0 && x < frameW && y < frameH) inside++;
        }
        return inside / (double) samples;
    }

    private double meanSaturation(Mat m, double cx, double cy, double r) {
        int x0 = (int) Math.max(0, Math.floor(cx - r)), y0 = (int) Math.max(0, Math.floor(cy - r));
        int x1 = (int) Math.min(frameW, Math.ceil(cx + r)), y1 = (int) Math.min(frameH, Math.ceil(cy + r));
        if (x1 <= x0 || y1 <= y0) return 0;
        Rect roi = new Rect(x0, y0, x1 - x0, y1 - y0);
        Mat disc = Mat.zeros(roi.height, roi.width, CvType.CV_8UC1);
        Imgproc.circle(disc, new Point(cx - x0, cy - y0), (int) Math.round(r), new Scalar(255), -1);
        Mat sub = m.submat(roi);
        Core.bitwise_and(sub, disc, disc);
        Mat hsvSub = hsv.submat(roi);
        double s = Core.mean(hsvSub, disc).val[1];
        hsvSub.release();
        sub.release();
        disc.release();
        return s;
    }
    private double fractionInRing(Mat m, double cx, double cy, double rIn, double rOut) {
        int x0 = (int) Math.max(0, Math.floor(cx - rOut)), y0 = (int) Math.max(0, Math.floor(cy - rOut));
        int x1 = (int) Math.min(frameW, Math.ceil(cx + rOut)), y1 = (int) Math.min(frameH, Math.ceil(cy + rOut));
        if (x1 <= x0 || y1 <= y0) return 0;
        Rect roi = new Rect(x0, y0, x1 - x0, y1 - y0);
        Mat ring = Mat.zeros(roi.height, roi.width, CvType.CV_8UC1);
        Point c = new Point(cx - x0, cy - y0);
        Imgproc.circle(ring, c, (int) Math.round(rOut), new Scalar(255), -1);
        if (rIn > 0) Imgproc.circle(ring, c, (int) Math.round(rIn), new Scalar(0), -1);
        int ringPx = Core.countNonZero(ring);
        Mat sub = m.submat(roi);
        Core.bitwise_and(sub, ring, ring);
        int setPx = Core.countNonZero(ring);
        sub.release();
        ring.release();
        return ringPx == 0 ? 0 : setPx / (double) ringPx;
    }
}
