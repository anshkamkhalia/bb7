package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.io.File;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * BIOBUZZ scan-and-lock turret (FTC SDK 12.0+). Camera must ride on the turret.
 *
 * Drive normally. HOLD LEFT TRIGGER to aim:
 *   1. snaps to the last locked angle (instant if the target is still there)
 *   2. otherwise sweeps the full turret range until it sees our tags
 *   3. snaps straight to the target, then makes quick PID corrections
 *   4. LOCKED -> "READY TO SHOOT" + rumble
 * Release the trigger -> idle (turret stays put). B = re-center (idle only). Bumpers = nudge (idle only).
 *
 * Gamepad 1 = RED (tags 31+32), Gamepad 2 = BLUE (tags 43+44).
 *
 * CAMERA FEED (Driver Hub): during INIT, ⋮ menu -> Camera Stream (tap image to refresh)
 *
 * TUNING (active gamepad, works in INIT and while running):
 *   Dpad up/down = select, Dpad right/left = adjust, Y/X = step x10 / /10, Back = default
 * Values auto-save to /sdcard/FIRST/settings/turret_scan_tuning.txt
 */
@TeleOp(name = "TEST: BIOBUZZ Turret Scan + Lock", group = "Test")
public class TurretScan extends LinearOpMode {

    // ===================== CONFIGURE THESE =====================

    // ---------- Tags (aim at the midpoint of the visible ones) ----------
    private static final int[] RED_TAG_IDS  = {31, 32};
    private static final int[] BLUE_TAG_IDS = {43, 44};
    /** MEASURE: edge length of one tag's black square, inches. */
    private static final double TAG_SIZE_IN = 4.0;

    // ---------- Trigger behavior ----------
    /** true = hold left trigger to aim. false = tap left trigger to start, tap again to cancel. */
    private static final boolean HOLD_TO_AIM = true;
    /** Try the last locked angle first before sweeping. */
    private static final boolean REMEMBER_LAST_LOCK = true;
    /** How long to look at the last-locked angle before giving up and sweeping (ms). */
    private static final double CHECK_LAST_WINDOW_MS = 80;

    // ---------- Camera ----------
    private static final int CAMERA_WIDTH  = 640;
    private static final int CAMERA_HEIGHT = 480;
    private static final boolean USE_MANUAL_EXPOSURE = true;   // short exposure = less motion blur while sweeping

    private static final boolean DRIVE_ENABLED = true;

    // ---------- Turret servo ----------
    private static final double SERVO_DEG_PER_US  = 0.15;    // goBILDA 2000: 300° / 2000 µs (calibrate!)
    private static final double SERVO_CENTER_US   = 1500.0;  // pulse where turret faces forward
    private static final double TURRET_GEAR_RATIO = 1.0;
    private static final double SERVO_DIRECTION   = 1.0;     // flip to -1 if it turns the wrong way

    private static final double MANUAL_NUDGE_DEG = 3.0;
    private static final double MAX_FRAME_DT = 0.25;
    private static final int HIST = 256;                      // servo position history (for lag compensation)

    // ============================================================

    private static double usToDeg(double us) {
        return (us - SERVO_CENTER_US) * SERVO_DEG_PER_US * TURRET_GEAR_RATIO * SERVO_DIRECTION;
    }

    private static double degToUs(double deg) {
        return SERVO_CENTER_US + deg / (SERVO_DEG_PER_US * TURRET_GEAR_RATIO * SERVO_DIRECTION);
    }

    // ---------------- Live-tunable parameters ----------------

    private static class Param {
        final String name;
        final double defaultValue, min, max;
        double value, step;

        Param(String name, double defaultValue, double step, double min, double max) {
            this.name = name;
            this.defaultValue = defaultValue;
            this.value = defaultValue;
            this.step = step;
            this.min = min;
            this.max = max;
        }

        void set(double v) {
            v = Math.round(v * 1e6) / 1e6;
            value = Range.clip(v, min, max);
        }
    }

    //                                       name          default  step   min    max
    private final Param kP         = new Param("kP",         0.9,    0.05,  0.0,   2.0);
    private final Param kI         = new Param("kI",         0.0,    0.05,  0.0,   10.0);
    private final Param kD         = new Param("kD",         0.0,    0.005, 0.0,   1.0);
    private final Param deadband   = new Param("deadband",   0.5,    0.25,  0.0,   5.0);    // deg, no correction inside
    private final Param maxStep    = new Param("maxStep",    60.0,   5.0,   1.0,   180.0);  // deg per correction
    private final Param lockTol    = new Param("lockTol",    1.5,    0.25,  0.25,  10.0);   // deg, counts as locked
    private final Param lockFrames = new Param("lockFrames", 2,      1,     1,     10);     // frames in tolerance to lock
    private final Param scanSpeed  = new Param("scanSpeed",  300,    25,    25,    1000);   // deg/s while sweeping
    private final Param servoSpeed = new Param("servoSpeed", 450,    25,    50,    1500);   // deg/s real servo speed
    private final Param lagMs      = new Param("lagMs",      40,     5,     0,     300);    // servo + camera delay
    private final Param lostMs     = new Param("lostMs",     300,    25,    50,    2000);   // re-scan after losing target
    private final Param expMs      = new Param("expMs",      6,      1,     1,     30);     // camera exposure
    private final Param gain       = new Param("gain",       250,    10,    0,     255);    // camera gain
    private final Param pwmMin     = new Param("pwmMin",     500,    10,    400,   1400);   // µs
    private final Param pwmMax     = new Param("pwmMax",     2500,   10,    1600,  2600);   // µs
    private final Param[] params = {kP, kI, kD, deadband, maxStep, lockTol, lockFrames,
            scanSpeed, servoSpeed, lagMs, lostMs, expMs, gain, pwmMin, pwmMax};
    private int selected = 0;

    private File tuningFile;

    // ---------------- PID state ----------------

    private double integral = 0.0;
    private double lastError = 0.0;
    private boolean hasLastError = false;
    private long lastPidFrameTime = 0;
    private double pTerm, iTerm, dTerm, lastCorrection;

    // ---------------- Turret / state machine ----------------

    private enum State { IDLE, CHECK_LAST, SCANNING, LOCKING, LOCKED }
    private State state = State.IDLE;

    private double cmdDeg = 0.0;          // where the servo is told to go
    private double estDeg = 0.0;          // where we think the servo actually is (speed-limited model)
    private boolean arrived = true;
    private long arrivedNanos = 0;
    private final long[] histT = new long[HIST];
    private final double[] histP = new double[HIST];
    private int histHead = 0, histCount = 0;

    private double turretMinDeg, turretMaxDeg;
    private int scanDir = 1;
    private long lastFrameTime = 0;
    private long lastSeenNanos = 0;
    private int goodFrames = 0;
    private boolean haveLastLock = false;
    private double lastLockDeg = 0.0;
    private double lastBearing = 0.0;
    private boolean outOfReach = false;
    private boolean readyToShoot = false;    // use this to gate your shooter later
    private long activateNanos = 0;
    private double lastLockMs = -1;
    private double lastServoPos = -1;

    private boolean active = false, lastTrigger = false;

    /** Combined result of our visible tags in one camera frame. */
    private static class Target {
        double bearing;   // deg, + = left
        double range;     // inches
        long frameTime;
        String label;
    }

    // ---------------- Hardware ----------------

    private enum Alliance { NONE, RED, BLUE }
    private Alliance alliance = Alliance.NONE;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private Servo turretServo;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private boolean lastUp, lastDown, lastLeft, lastRight, lastX, lastY, lastBack;

    @Override
    public void runOpMode() {
        tuningFile = AppUtil.getInstance().getSettingsFile("turret_scan_tuning.txt");
        loadParams();

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);  // faster loops
        }

        initHardware();
        initVision();
        applyCameraSettings(true);

        while (opModeInInit()) {
            updateAlliance();
            handleTuning(activePad());

            telemetry.addLine("Touch gamepad 1 = RED, gamepad 2 = BLUE");
            telemetry.addLine("Camera feed: ⋮ menu (top right) → Camera Stream. Tap image to refresh.");
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Turret range", "%.0f° to %.0f°", turretMinDeg, turretMaxDeg);
            Target t = getTarget();
            telemetry.addData("Tags", t == null ? "none" : String.format(Locale.US,
                    "%s  brg %.1f°  rng %.1f in", t.label, t.bearing, t.range));
            showTuning();
            telemetry.update();
        }

        long lastLoop = System.nanoTime();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = Math.min((now - lastLoop) / 1e9, 0.05);
            lastLoop = now;

            updateAlliance();
            Gamepad pad = activePad();

            if (pad != null) {
                if (DRIVE_ENABLED) drive(pad);
                handleTuning(pad);
                handleTrigger(pad, now);
                if (state == State.IDLE) handleIdleButtons(pad);
            } else {
                stopDrive();
            }

            Target target = getTarget();
            updateStateMachine(target, pad, now, dt);
            updateServoModel(now, dt);
            setTurretServo(cmdDeg);

            showStatus(target);
            showTuning();
            telemetry.update();
        }

        visionPortal.close();
    }

    // ---------------- Trigger ----------------

    private void handleTrigger(Gamepad pad, long now) {
        boolean trig = pad.left_trigger > 0.5;

        if (HOLD_TO_AIM) {
            if (trig && !active) activate(now);
            if (!trig && active) deactivate();
        } else if (trig && !lastTrigger) {
            if (active) deactivate(); else activate(now);
        }
        lastTrigger = trig;
    }

    private void activate(long now) {
        active = true;
        activateNanos = now;
        readyToShoot = false;
        goodFrames = 0;
        resetPid();
        lastSeenNanos = now;

        if (REMEMBER_LAST_LOCK && haveLastLock) {
            setCmd(lastLockDeg);
            state = State.CHECK_LAST;
        } else {
            startScan(cmdDeg >= 0 ? 1 : -1);   // nearer end first = shortest worst case
        }
    }

    private void deactivate() {
        active = false;
        state = State.IDLE;
        readyToShoot = false;
        resetPid();
    }

    private void startScan(int dir) {
        state = State.SCANNING;
        scanDir = dir;
        goodFrames = 0;
        readyToShoot = false;
        resetPid();
    }

    // ---------------- State machine ----------------

    private void updateStateMachine(Target t, Gamepad pad, long now, double dt) {
        long lag = (long) (lagMs.value * 1e6);
        if (t != null) {
            lastSeenNanos = now;
            lastBearing = t.bearing;
        }

        switch (state) {
            case IDLE:
                break;

            case CHECK_LAST:
                if (frameUsable(t, now, lag)) {
                    state = State.LOCKING;
                    handleLockFrame(t, pad, now);
                } else if (arrived && now > arrivedNanos + lag + (long) (CHECK_LAST_WINDOW_MS * 1e6)) {
                    startScan(cmdDeg >= 0 ? 1 : -1);
                }
                break;

            case SCANNING:
                if (t != null && t.frameTime != lastFrameTime) {
                    // Saw it mid-sweep: work out where the turret WAS when that frame was taken, snap there
                    lastFrameTime = t.frameTime;
                    double turretAtFrame = estAt(safeFrameTime(t, now) - lag);
                    setCmd(turretAtFrame + t.bearing);
                    state = State.LOCKING;
                    goodFrames = 0;
                    resetPid();
                } else {
                    double speed = Math.min(scanSpeed.value, servoSpeed.value);
                    double next = cmdDeg + scanDir * speed * dt;
                    if (next >= turretMaxDeg) { next = turretMaxDeg; scanDir = -1; }   // bounce
                    if (next <= turretMinDeg) { next = turretMinDeg; scanDir = 1; }
                    cmdDeg = next;
                    outOfReach = false;
                }
                break;

            case LOCKING:
            case LOCKED:
                if (frameUsable(t, now, lag)) handleLockFrame(t, pad, now);
                if (now - lastSeenNanos > lostMs.value * 1e6) {
                    startScan(lastBearing >= 0 ? 1 : -1);   // sweep toward where it was last seen
                }
                break;
        }
    }

    /** One correction from a frame taken AFTER the servo finished its last move. */
    private void handleLockFrame(Target t, Gamepad pad, long now) {
        lastFrameTime = t.frameTime;
        double error = t.bearing;   // camera on turret: bearing = remaining error

        if (Math.abs(error) < lockTol.value && !outOfReach) goodFrames++;
        else goodFrames = 0;

        if (state == State.LOCKING && goodFrames >= Math.round(lockFrames.value)) {
            state = State.LOCKED;
            readyToShoot = true;
            lastLockMs = (now - activateNanos) / 1e6;
            haveLastLock = true;
            lastLockDeg = cmdDeg;
            if (pad != null) pad.rumble(150);
        } else if (state == State.LOCKED && Math.abs(error) > 3 * lockTol.value) {
            state = State.LOCKING;
            readyToShoot = false;
            goodFrames = 0;
        }
        if (state == State.LOCKED) lastLockDeg = cmdDeg;

        double corr = pidStep(error, t.frameTime);
        if (corr != 0.0) setCmd(cmdDeg + corr);
    }

    private boolean frameUsable(Target t, long now, long lag) {
        return t != null
                && t.frameTime != lastFrameTime
                && arrived
                && safeFrameTime(t, now) >= arrivedNanos + lag;
    }

    /** Frame timestamp, or a fallback if it doesn't look like it's on the same clock. */
    private long safeFrameTime(Target t, long now) {
        if (t.frameTime > 0 && Math.abs(now - t.frameTime) < 1_000_000_000L) return t.frameTime;
        return now - 50_000_000L;
    }

    private void setCmd(double deg) {
        outOfReach = deg > turretMaxDeg + 0.5 || deg < turretMinDeg - 0.5;
        cmdDeg = Range.clip(deg, turretMinDeg, turretMaxDeg);
    }

    // ---------------- Servo model (where the servo actually is) ----------------

    private void updateServoModel(long now, double dt) {
        double maxMove = servoSpeed.value * dt;
        double diff = cmdDeg - estDeg;
        if (Math.abs(diff) <= maxMove) {
            if (diff != 0.0 || !arrived) {
                arrived = true;
                arrivedNanos = now;
            }
            estDeg = cmdDeg;
        } else {
            estDeg += Math.signum(diff) * maxMove;
            arrived = false;
        }
        histT[histHead] = now;
        histP[histHead] = estDeg;
        histHead = (histHead + 1) % HIST;
        if (histCount < HIST) histCount++;
    }

    /** Estimated servo position at time t (nanoTime). */
    private double estAt(long t) {
        double result = estDeg;
        for (int i = 0; i < histCount; i++) {
            int idx = (histHead - 1 - i + HIST) % HIST;
            result = histP[idx];
            if (histT[idx] <= t) return result;
        }
        return result;
    }

    // ---------------- PID ----------------

    private double pidStep(double error, long frameTime) {
        double dt = hasLastError ? (frameTime - lastPidFrameTime) / 1e9 : 0.0;
        lastPidFrameTime = frameTime;
        boolean fresh = !hasLastError || dt <= 0.0 || dt > MAX_FRAME_DT;

        if (Math.abs(error) < deadband.value) {
            lastError = error;
            hasLastError = true;
            pTerm = iTerm = dTerm = lastCorrection = 0.0;
            return 0.0;
        }

        if (fresh) {
            dTerm = 0.0;
        } else {
            dTerm = kD.value * (error - lastError) / dt;
            if (!outOfReach) integral += error * dt;
        }

        pTerm = kP.value * error;
        iTerm = kI.value * integral;

        lastError = error;
        hasLastError = true;

        lastCorrection = Range.clip(pTerm + iTerm + dTerm, -maxStep.value, maxStep.value);
        return lastCorrection;
    }

    private void resetPid() {
        integral = 0.0;
        hasLastError = false;
        pTerm = iTerm = dTerm = lastCorrection = 0.0;
    }

    // ---------------- Target (tags 31 + 32 or 43 + 44) ----------------

    private Target getTarget() {
        double sumX = 0, sumY = 0;
        int n = 0;
        long newest = 0;
        StringBuilder ids = new StringBuilder();

        for (AprilTagDetection d : aprilTag.getDetections()) {
            if (!(d instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection s = (AprilTagSingleDetection) d;
            if (s.ftcPose == null || !isOurTag(s.id)) continue;

            sumX += s.ftcPose.x;
            sumY += s.ftcPose.y;
            n++;
            newest = Math.max(newest, s.frameAcquisitionNanoTime);
            if (ids.length() > 0) ids.append('+');
            ids.append(s.id);
        }
        if (n == 0) return null;

        double mx = sumX / n, my = sumY / n;
        Target t = new Target();
        t.bearing = Math.toDegrees(Math.atan2(-mx, my));
        t.range = Math.hypot(mx, my);
        t.frameTime = newest;
        t.label = ids.toString();
        return t;
    }

    // ---------------- Alliance ----------------

    private void updateAlliance() {
        boolean g1 = isPadActive(gamepad1);
        boolean g2 = isPadActive(gamepad2);

        Alliance newAlliance = alliance;
        if (g1 && !g2) newAlliance = Alliance.RED;
        else if (g2 && !g1) newAlliance = Alliance.BLUE;

        if (newAlliance != alliance) {
            alliance = newAlliance;
            lastFrameTime = 0;
            haveLastLock = false;
            if (active) deactivate();
        }
    }

    private Gamepad activePad() {
        if (alliance == Alliance.RED)  return gamepad1;
        if (alliance == Alliance.BLUE) return gamepad2;
        return null;
    }

    private int[] ourTagIds() {
        if (alliance == Alliance.RED)  return RED_TAG_IDS;
        if (alliance == Alliance.BLUE) return BLUE_TAG_IDS;
        return new int[0];
    }

    private boolean isOurTag(int id) {
        for (int t : ourTagIds()) if (t == id) return true;
        return false;
    }

    private boolean isPadActive(Gamepad g) {
        final double T = 0.15;
        return Math.abs(g.left_stick_x) > T || Math.abs(g.left_stick_y) > T
                || Math.abs(g.right_stick_x) > T || Math.abs(g.right_stick_y) > T
                || g.left_trigger > T || g.right_trigger > T
                || g.a || g.b || g.x || g.y
                || g.left_bumper || g.right_bumper
                || g.dpad_up || g.dpad_down || g.dpad_left || g.dpad_right
                || g.start || g.back;
    }

    // ---------------- Servo + camera settings ----------------

    private void applyPwmRange() {
        if (turretServo instanceof PwmControl) {
            ((PwmControl) turretServo).setPwmRange(new PwmControl.PwmRange(pwmMin.value, pwmMax.value));
        } else {
            telemetry.addLine("WARNING: servo port doesn't support PWM range changes");
        }
        double a = usToDeg(pwmMin.value);
        double b = usToDeg(pwmMax.value);
        turretMinDeg = Math.min(a, b);
        turretMaxDeg = Math.max(a, b);
        cmdDeg = Range.clip(cmdDeg, turretMinDeg, turretMaxDeg);
        lastServoPos = -1;   // force a rewrite
    }

    private void setTurretServo(double angleDeg) {
        double us = degToUs(angleDeg);
        double pos = Range.clip((us - pwmMin.value) / (pwmMax.value - pwmMin.value), 0.0, 1.0);
        if (Math.abs(pos - lastServoPos) > 0.0005) {   // only write when it changes (faster loop)
            turretServo.setPosition(pos);
            lastServoPos = pos;
        }
    }

    /** Short exposure + high gain = sharp tags while the turret is moving. */
    private void applyCameraSettings(boolean waitForCamera) {
        if (!USE_MANUAL_EXPOSURE) return;

        if (waitForCamera) {
            while (!isStopRequested() && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                telemetry.addLine("Waiting for camera...");
                telemetry.update();
                sleep(20);
            }
            if (isStopRequested()) return;
        } else if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return;
        }

        try {
            ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
            if (exposure.getMode() != ExposureControl.Mode.Manual) {
                exposure.setMode(ExposureControl.Mode.Manual);
                if (waitForCamera) sleep(50);
            }
            exposure.setExposure((long) expMs.value, TimeUnit.MILLISECONDS);

            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            gainControl.setGain((int) gain.value);
        } catch (Exception e) {
            telemetry.addLine("Camera doesn't support manual exposure/gain");
        }
    }

    // ---------------- Live tuning ----------------

    private void handleTuning(Gamepad pad) {
        if (pad == null) return;

        boolean changed = false;

        if (pad.dpad_up && !lastUp)     selected = (selected - 1 + params.length) % params.length;
        if (pad.dpad_down && !lastDown) selected = (selected + 1) % params.length;
        Param p = params[selected];

        if (pad.dpad_right && !lastRight) { p.set(p.value + p.step); changed = true; }
        if (pad.dpad_left && !lastLeft)   { p.set(p.value - p.step); changed = true; }
        if (pad.back && !lastBack)        { p.set(p.defaultValue);   changed = true; }

        if (pad.y && !lastY) p.step = Math.min(p.step * 10.0, 100.0);
        if (pad.x && !lastX) p.step = Math.max(p.step / 10.0, 0.0001);

        lastUp = pad.dpad_up;
        lastDown = pad.dpad_down;
        lastRight = pad.dpad_right;
        lastLeft = pad.dpad_left;
        lastBack = pad.back;
        lastY = pad.y;
        lastX = pad.x;

        if (changed) {
            if (p == kI) integral = 0.0;
            if (p == pwmMin || p == pwmMax) applyPwmRange();
            if (p == expMs || p == gain) applyCameraSettings(false);
            saveParams();
        }
    }

    private void showTuning() {
        telemetry.addLine("--- TUNING  (dpad ↑↓ select, ←→ adjust, Y/X step ×10/÷10, Back = default) ---");
        for (int i = 0; i < params.length; i++) {
            Param p = params[i];
            telemetry.addLine(String.format(Locale.US, "%s %-10s %9.3f   step %.3f",
                    i == selected ? ">>" : "  ", p.name, p.value, p.step));
        }
    }

    private void loadParams() {
        try {
            if (!tuningFile.exists()) return;
            String text = ReadWriteFile.readFile(tuningFile);
            for (String line : text.split("\n")) {
                String[] kv = line.split("=");
                if (kv.length != 2) continue;
                for (Param p : params) {
                    if (p.name.equals(kv[0].trim())) {
                        try { p.set(Double.parseDouble(kv[1].trim())); }
                        catch (NumberFormatException ignored) { }
                    }
                }
            }
        } catch (Exception e) {
            telemetry.addLine("Could not load tuning file, using defaults");
        }
    }

    private void saveParams() {
        StringBuilder sb = new StringBuilder();
        for (Param p : params) sb.append(p.name).append('=').append(p.value).append('\n');
        try {
            ReadWriteFile.writeFile(tuningFile, sb.toString());
        } catch (Exception e) {
            telemetry.addLine("Could not save tuning file");
        }
    }

    // ---------------- Telemetry ----------------

    private void showStatus(Target t) {
        if (state == State.LOCKED) telemetry.addLine(">>>>>  LOCKED - READY TO SHOOT  <<<<<");
        else if (outOfReach && state != State.IDLE) telemetry.addLine("!!! TARGET OUT OF REACH - TURN ROBOT !!!");

        telemetry.addData("Alliance", alliance);
        telemetry.addData("State", "%s%s", state, active ? "" : "  (hold LT to aim)");
        telemetry.addData("Time to lock", lastLockMs < 0 ? "-" : String.format(Locale.US, "%.0f ms (last)", lastLockMs));
        telemetry.addData("Turret", "cmd %.1f°  est %.1f°  range %.0f° to %.0f°",
                cmdDeg, estDeg, turretMinDeg, turretMaxDeg);
        telemetry.addData("Target", t == null ? "none" : String.format(Locale.US,
                "%s  brg %.1f°  rng %.1f in", t.label, t.bearing, t.range));
        telemetry.addLine(String.format(Locale.US,
                "err %.2f°  P %.2f  I %.2f  D %.2f  -> out %.2f°  good %d",
                lastError, pTerm, iTerm, dTerm, lastCorrection, goodFrames));
    }

    // ---------------- Driving ----------------

    private void handleIdleButtons(Gamepad pad) {
        if (pad.left_bumper)  setCmd(cmdDeg + MANUAL_NUDGE_DEG);
        if (pad.right_bumper) setCmd(cmdDeg - MANUAL_NUDGE_DEG);
        if (pad.b) setCmd(0.0);
    }

    private void drive(Gamepad pad) {
        double y  = -pad.left_stick_y;
        double x  =  pad.left_stick_x * 1.1;
        double rx =  pad.right_stick_x;
        double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower((y + x + rx) / denom);
        backLeft.setPower((y - x + rx) / denom);
        frontRight.setPower((y - x - rx) / denom);
        backRight.setPower((y + x - rx) / denom);
    }

    private void stopDrive() {
        frontLeft.setPower(0); frontRight.setPower(0);
        backLeft.setPower(0);  backRight.setPower(0);
    }

    // ---------------- Setup ----------------

    private void initHardware() {
        frontLeft  = hardwareMap.get(DcMotor.class, "m3");
        frontRight = hardwareMap.get(DcMotor.class, "m1");
        backLeft   = hardwareMap.get(DcMotor.class, "m4");
        backRight  = hardwareMap.get(DcMotor.class, "m2");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        turretServo = hardwareMap.get(Servo.class, "turret");
        applyPwmRange();          // BEFORE the first position command
        setCmd(0.0);
        estDeg = 0.0;
        setTurretServo(cmdDeg);
    }

    private void initVision() {
        AprilTagLibrary.Builder lib = new AprilTagLibrary.Builder();
        for (int id : RED_TAG_IDS)  lib.addTag(id, "RED " + id,  TAG_SIZE_IN, DistanceUnit.INCH);
        for (int id : BLUE_TAG_IDS) lib.addTag(id, "BLUE " + id, TAG_SIZE_IN, DistanceUnit.INCH);

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(lib.build())
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .build();
        aprilTag.setDecimation(3);   // fast detection; lower to 2 if it misses tags far away

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .enableLiveView(true)
                .setAutoStopLiveView(true)
                .build();
    }
}