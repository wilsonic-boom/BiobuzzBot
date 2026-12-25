package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Small shared helpers for the shooter code, all in one file:
 *   PIDFController, GamepadEdges (just-pressed detection), LiveTuner (edit numbers from the gamepad),
 *   StepResponseTracker (rise / overshoot / settle time), plus a few static helper methods.
 */
public final class ShooterTools {
    private ShooterTools() {}

    /** Call once in init(). Makes encoder/velocity reads cheap (one bulk read per hub per loop). */
    public static void enableBulkReads(HardwareMap hardwareMap) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    /** Monotonic time in seconds. */
    public static double seconds() {
        return System.nanoTime() * 1e-9;
    }

    public static double deadband(double value, double deadband) {
        return Math.abs(value) < deadband ? 0.0 : value;
    }

    /** Formats a number for telemetry, or "--" when it is NaN (e.g. a metric not measured yet). */
    public static String fmt(double value, String format) {
        return Double.isNaN(value) ? "--" : String.format(Locale.US, format, value);
    }

    /**
     * Generic PIDF controller used by both the turret (position) and the flywheel (velocity).
     *
     *   output = kP*error + kI*integral(error) - kD*d(measurement)/dt + kF*setpoint + extraFeedforward
     *
     * - Derivative is taken on the MEASUREMENT (no "kick" when the setpoint jumps) and can be low-pass filtered.
     * - Integral has a clamp plus conditional anti-windup (stops integrating while the output is saturated).
     * - The last value of every term is stored so the test OpModes can show it in telemetry for tuning.
     */
    public static class PIDFController {
        public double kP, kI, kD, kF;

        private double outputMin = -1.0;
        private double outputMax = 1.0;
        /** Max size of the integral term's contribution, in output units. */
        private double integralLimit = 0.25;
        /** 1.0 = no filtering. Smaller = smoother but laggier derivative. */
        private double derivativeAlpha = 1.0;

        private double integral = 0.0;
        private double lastMeasurement = 0.0;
        private double derivative = 0.0;
        private boolean hasLast = false;

        private double lastError, pTerm, iTerm, dTerm, fTerm, lastOutput;

        public PIDFController(double kP, double kI, double kD, double kF) {
            setGains(kP, kI, kD, kF);
        }

        public void setGains(double kP, double kI, double kD, double kF) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
        }

        public void setOutputLimits(double min, double max) {
            outputMin = min;
            outputMax = max;
        }

        public void setIntegralLimit(double limit) {
            integralLimit = Math.abs(limit);
        }

        public void setDerivativeAlpha(double alpha) {
            derivativeAlpha = Range.clip(alpha, 0.01, 1.0);
        }

        /** Clear all memory. Call whenever the controller has been "off" (e.g. mode change, target = 0). */
        public void reset() {
            integral = 0.0;
            derivative = 0.0;
            hasLast = false;
            pTerm = iTerm = dTerm = fTerm = lastError = lastOutput = 0.0;
        }

        public double calculate(double setpoint, double measurement, double dt) {
            return calculate(setpoint, measurement, dt, 0.0);
        }

        /**
         * @param extraFeedforward added directly to the output (e.g. kS static friction term)
         * @param dt               seconds since the previous call
         */
        public double calculate(double setpoint, double measurement, double dt, double extraFeedforward) {
            double error = setpoint - measurement;
            boolean dtOk = dt > 1e-4 && dt < 0.25;

            // Derivative of the measurement (filtered)
            if (hasLast && dtOk) {
                double raw = (measurement - lastMeasurement) / dt;
                derivative += derivativeAlpha * (raw - derivative);
            } else {
                derivative = 0.0;
            }
            lastMeasurement = measurement;
            hasLast = true;

            // Integral with clamp
            if (kI == 0.0) {
                integral = 0.0;
            } else {
                if (dtOk) integral += error * dt;
                double limit = integralLimit / Math.abs(kI);
                integral = Range.clip(integral, -limit, limit);
            }

            pTerm = kP * error;
            iTerm = kI * integral;
            dTerm = -kD * derivative;
            fTerm = kF * setpoint + extraFeedforward;

            double unsaturated = pTerm + iTerm + dTerm + fTerm;
            double output = Range.clip(unsaturated, outputMin, outputMax);

            // Anti-windup: if saturated and the error is still pushing further into saturation, undo this step.
            if (output != unsaturated && kI != 0.0 && dtOk && Math.signum(error) == Math.signum(unsaturated)) {
                integral -= error * dt;
                iTerm = kI * integral;
            }

            lastError = error;
            lastOutput = output;
            return output;
        }

        public double getLastError() { return lastError; }
        public double getPTerm() { return pTerm; }
        public double getITerm() { return iTerm; }
        public double getDTerm() { return dTerm; }
        public double getFTerm() { return fTerm; }
        public double getLastOutput() { return lastOutput; }
    }

    /**
     * Rising-edge ("just pressed") detection for gamepad buttons.
     * Call update() once at the top of every loop(), then use pressed()/held().
     */
    public static class GamepadEdges {
        public enum Button {
            A, B, X, Y,
            DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT,
            LEFT_BUMPER, RIGHT_BUMPER,
            BACK, START,
            LEFT_STICK_BUTTON, RIGHT_STICK_BUTTON
        }

        private final Gamepad gamepad;
        private final boolean[] now = new boolean[Button.values().length];
        private final boolean[] prev = new boolean[Button.values().length];

        public GamepadEdges(Gamepad gamepad) {
            this.gamepad = gamepad;
            update();
            update(); // sync prev with now so a button held during init isn't reported as a press
        }

        public void update() {
            System.arraycopy(now, 0, prev, 0, now.length);
            Button[] all = Button.values();
            for (int i = 0; i < all.length; i++) now[i] = read(all[i]);
        }

        /** True only on the loop where the button went from released to pressed. */
        public boolean pressed(Button b) {
            return now[b.ordinal()] && !prev[b.ordinal()];
        }

        public boolean held(Button b) {
            return now[b.ordinal()];
        }

        /** Step multiplier used by the tests: right trigger = x10 (coarse), left trigger = x0.1 (fine). */
        public double stepScale() {
            if (gamepad.right_trigger > 0.5f) return 10.0;
            if (gamepad.left_trigger > 0.5f) return 0.1;
            return 1.0;
        }

        private boolean read(Button b) {
            switch (b) {
                case A: return gamepad.a;
                case B: return gamepad.b;
                case X: return gamepad.x;
                case Y: return gamepad.y;
                case DPAD_UP: return gamepad.dpad_up;
                case DPAD_DOWN: return gamepad.dpad_down;
                case DPAD_LEFT: return gamepad.dpad_left;
                case DPAD_RIGHT: return gamepad.dpad_right;
                case LEFT_BUMPER: return gamepad.left_bumper;
                case RIGHT_BUMPER: return gamepad.right_bumper;
                case BACK: return gamepad.back;
                case START: return gamepad.start;
                case LEFT_STICK_BUTTON: return gamepad.left_stick_button;
                case RIGHT_STICK_BUTTON: return gamepad.right_stick_button;
                default: return false;
            }
        }
    }

    /**
     * A list of numbers (gains, servo positions, angles...) you can select and nudge from the gamepad while
     * the OpMode is running. The OpMode decides which buttons call which method; the tuner only holds the
     * values, clamps them, and prints them (including a copy-paste line for your config file).
     */
    public static class LiveTuner {

        public static class Param {
            public final String name;
            public final double initial, step, min, max;
            public final int decimals;
            public double value;

            Param(String name, double initial, double step, double min, double max, int decimals) {
                this.name = name;
                this.initial = initial;
                this.step = step;
                this.min = min;
                this.max = max;
                this.decimals = decimals;
                this.value = initial;
            }
        }

        private final List<Param> params = new ArrayList<>();
        private int selected = 0;

        /** @param decimals digits kept after rounding - use one more than the digits of (step * 0.1). */
        public LiveTuner add(String name, double initial, double step, double min, double max, int decimals) {
            params.add(new Param(name, initial, step, min, max, decimals));
            return this;
        }

        public double get(int index) { return params.get(index).value; }

        public void set(int index, double value) {
            Param p = params.get(index);
            p.value = round(Range.clip(value, p.min, p.max), p.decimals);
        }

        public void selectNext() { selected = (selected + 1) % params.size(); }
        public void selectPrev() { selected = (selected - 1 + params.size()) % params.size(); }

        /** @param direction +1 or -1; @param scale multiplier on the parameter's step (from GamepadEdges.stepScale()) */
        public void adjustSelected(int direction, double scale) {
            Param p = params.get(selected);
            set(selected, p.value + direction * p.step * scale);
        }

        public void resetSelected() { params.get(selected).value = params.get(selected).initial; }

        public void resetAll() {
            for (Param p : params) p.value = p.initial;
        }

        public void addTelemetry(Telemetry telemetry) {
            telemetry.addLine("--- TUNING (dpad L/R select, LB/RB -/+, LT x0.1, RT x10) ---");
            for (int i = 0; i < params.size(); i++) {
                Param p = params.get(i);
                String marker = (i == selected) ? ">> " : "   ";
                telemetry.addData(marker + p.name, String.format(Locale.US, "%." + p.decimals + "f", p.value));
            }
        }

        /** e.g. "kP=0.01500, kI=0.00000, kD=0.00080" - paste these values into ShooterConfig once happy. */
        public String toCodeString() {
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < params.size(); i++) {
                Param p = params.get(i);
                if (i > 0) sb.append(", ");
                sb.append(p.name).append('=').append(String.format(Locale.US, "%." + p.decimals + "f", p.value));
            }
            return sb.toString();
        }

        private static double round(double v, int decimals) {
            double f = Math.pow(10, decimals);
            return Math.round(v * f) / f;
        }
    }

    /**
     * Measures how well a controller followed a step change in its target:
     *   - rise time   : time to cover 90% of the step
     *   - overshoot   : how far past the target it went
     *   - settle time : time until it entered the tolerance band and stayed there for holdSeconds
     * Call begin() when the target jumps, then update() every loop.
     */
    public static class StepResponseTracker {
        private final double holdSeconds;

        private boolean active = false;
        private boolean settled = false;
        private double target, start, startTime, direction, stepSize, peak;
        private double lastOutOfBandTime;
        private double riseTime = Double.NaN;
        private double settleTime = Double.NaN;

        public StepResponseTracker(double holdSeconds) {
            this.holdSeconds = holdSeconds;
        }

        public void begin(double target, double currentValue, double nowSeconds) {
            this.target = target;
            this.start = currentValue;
            this.startTime = nowSeconds;
            double delta = target - currentValue;
            this.stepSize = Math.abs(delta);
            this.direction = Math.signum(delta);
            this.peak = currentValue;
            this.riseTime = Double.NaN;
            this.settleTime = Double.NaN;
            this.settled = false;
            this.lastOutOfBandTime = nowSeconds;
            this.active = stepSize > 0.0;
        }

        public void update(double value, double nowSeconds, double tolerance) {
            if (!active) return;

            if ((value - peak) * direction > 0) peak = value;

            double progress = (value - start) * direction;
            if (Double.isNaN(riseTime) && progress >= 0.9 * stepSize) riseTime = nowSeconds - startTime;

            boolean inBand = Math.abs(target - value) <= tolerance;
            if (!inBand) {
                lastOutOfBandTime = nowSeconds;
                settled = false;
                settleTime = Double.NaN;
            } else if (!settled && nowSeconds - lastOutOfBandTime >= holdSeconds) {
                settled = true;
                settleTime = lastOutOfBandTime - startTime;
            }
        }

        public boolean isActive() { return active; }
        public boolean isSettled() { return settled; }
        public double getRiseTime() { return active ? riseTime : Double.NaN; }
        public double getSettleTime() { return active ? settleTime : Double.NaN; }
        public double getOvershoot() { return active ? Math.max(0.0, (peak - target) * direction) : 0.0; }
        public double getOvershootPercent() { return active && stepSize > 0 ? 100.0 * getOvershoot() / stepSize : 0.0; }
    }
}
